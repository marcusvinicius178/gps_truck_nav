#!/usr/bin/env python3
"""Inspect archived commissioning evidence without ROS, processes or network I/O.

This is a descriptive offline report, never a validator or an authorization.
Counts describe complete records that survived logging, not unlogged messages.
The input directory is read only; output must be a new file outside that tree.
"""

import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import re
import stat
import sys


FILES = (
    'manifest.json', 'adapter/adapter_events.jsonl', 'adapter/adapter_heartbeat.json',
    'source/source_commands.jsonl', 'source/source_heartbeat.json', 'source/source_summary.json',
    'observer/telemetry_raw.jsonl', 'observer/telemetry_summary.json',
    'guard_heartbeat.json', 'guard_fault.json', 'session_summary.json',
    'commissioning_report.json',
)
MAX_FILE_BYTES = 128 * 1024 * 1024
STAMP_KEYS = ('clock_s', 'odom_stamp_s', 'joint_stamp_s')
CALLBACK_KEYS = ('clock_callback_monotonic_s', 'odom_callback_monotonic_s',
                 'joint_callback_monotonic_s')


class AnalysisError(ValueError):
    """Evidence cannot be interpreted without inventing or mixing records."""


def finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def no_symlinks(path):
    """Reject symlink components, including a dangling final output link."""
    path = Path(os.path.abspath(path))
    for component in (*reversed(path.parents), path):
        if component.is_symlink():
            raise AnalysisError(f'Symlink is not accepted: {component}')
    return path


def unique_object(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise AnalysisError(f'Duplicate JSON key: {key}')
        result[key] = value
    return result


def load_object(text, location):
    def invalid_constant(value):
        raise AnalysisError(f'Nonfinite JSON constant at {location}: {value}')
    try:
        value = json.loads(text, object_pairs_hook=unique_object, parse_constant=invalid_constant)
    except (ValueError, TypeError) as error:
        raise AnalysisError(f'Invalid JSON at {location}: {error}') from error
    if not isinstance(value, dict):
        raise AnalysisError(f'Expected JSON object at {location}')
    def check_numbers(item):
        if isinstance(item, float) and not math.isfinite(item):
            raise AnalysisError(f'Nonfinite numeric value at {location}')
        if isinstance(item, dict):
            for nested in item.values():
                check_numbers(nested)
        elif isinstance(item, list):
            for nested in item:
                check_numbers(nested)
    check_numbers(value)
    return value


def read_archive_file(root, relative, provenance, issues):
    path = no_symlinks(root / relative)
    if not path.exists():
        issues.append({'file': relative, 'reason': 'MISSING'})
        return None
    # O_NOFOLLOW also protects the final component if replaced after the check.
    fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
    with os.fdopen(fd, 'rb') as stream:
        before = os.fstat(stream.fileno())
        if not stat.S_ISREG(before.st_mode) or before.st_size > MAX_FILE_BYTES:
            raise AnalysisError(f'Expected regular bounded archive file: {relative}')
        content = stream.read(MAX_FILE_BYTES + 1)
        after = os.fstat(stream.fileno())
    if (len(content) > MAX_FILE_BYTES or before.st_size != after.st_size
            or before.st_mtime_ns != after.st_mtime_ns or len(content) != after.st_size):
        raise AnalysisError(f'Archive file changed during read: {relative}')
    provenance.append({'file': relative, 'bytes': len(content),
                       'sha256': hashlib.sha256(content).hexdigest()})
    try:
        text = content.decode('utf-8')
    except UnicodeError as error:
        raise AnalysisError(f'Invalid UTF-8: {relative}') from error
    if not relative.endswith('.jsonl'):
        return load_object(text, relative)
    records = []
    lines = text.splitlines(keepends=True)
    for index, line in enumerate(lines, 1):
        if not line.strip():
            raise AnalysisError(f'Blank JSONL record: {relative}:{index}')
        # A torn final write is reported and excluded, never silently repaired.
        if index == len(lines) and not line.endswith('\n'):
            issues.append({'file': relative, 'line': index, 'reason': 'UNTERMINATED_FINAL_RECORD_EXCLUDED'})
            break
        records.append((index, load_object(line, f'{relative}:{index}')))
    return records


def check_identity(record, run_id, location, required=True):
    if ('run_id' in record and record['run_id'] != run_id) or (required and 'run_id' not in record):
        raise AnalysisError(f'Missing or mismatched run_id: {location}')


def number(record, field, location, nullable=False):
    value = record.get(field)
    if nullable and value is None:
        return None
    if not finite(value):
        raise AnalysisError(f'Expected finite {field}: {location}')
    return value


def snapshot(record, location):
    values = {key: number(record, key, location, nullable=True)
              for key in (*STAMP_KEYS, *CALLBACK_KEYS)}
    clock, odom, joint = (values[key] for key in STAMP_KEYS)
    values.update(
        clock_minus_odom_s=clock - odom if clock is not None and odom is not None else None,
        clock_minus_joint_s=clock - joint if clock is not None and joint is not None else None,
        motion_committed=record.get('motion_committed'),
        state=record.get('state'),
        scope='LATEST_INDEPENDENT_CALLBACK_SNAPSHOTS_NOT_A_COHERENT_TRANSACTION',
    )
    return values


def analyze(evidence_dir, run_id):
    if re.fullmatch(r'[0-9a-f]{32}', run_id or '') is None:
        raise AnalysisError('Expected an explicit 32-hex run ID')
    root = no_symlinks(evidence_dir)
    if not root.is_dir():
        raise AnalysisError('Evidence directory does not exist')
    provenance, issues = [], []
    files = {name: read_archive_file(root, name, provenance, issues) for name in FILES}
    manifest = files['manifest.json']
    if manifest is None:
        raise AnalysisError('manifest.json is required to bind this archive to its run ID')
    check_identity(manifest, run_id, 'manifest.json')
    if not isinstance(manifest.get('source', {}), dict):
        raise AnalysisError('Expected source identity object in manifest')
    for name, value in files.items():
        if value is not None and not name.endswith('.jsonl'):
            check_identity(value, run_id, name)

    commands, effective, faults, event_snapshot = [], [], [], None
    configured = False
    events = files['adapter/adapter_events.jsonl'] or []
    for line, record in events:
        location = f'adapter/adapter_events.jsonl:{line}'
        kind = record.get('event')
        if not isinstance(kind, str):
            raise AnalysisError(f'Missing event type: {location}')
        check_identity(record, run_id, location, required=kind in ('CONFIGURATION', 'COMMAND'))
        if kind == 'CONFIGURATION':
            if configured or line != 1:
                raise AnalysisError('Adapter configuration must be the first and only configuration record')
            configured = True
        elif not configured:
            raise AnalysisError('Adapter events lack an initial identity-bound configuration')
        if any(key in record for key in STAMP_KEYS):
            event_snapshot = {'record': location,
                              'record_monotonic_s': number(record, 'monotonic_s', location),
                              **snapshot(record, location)}
        if record.get('state') == 'FAULT' or record.get('fault'):
            faults.append({'record': location, 'event': kind, 'event_line': line,
                           'record_monotonic_s': number(record, 'monotonic_s', location),
                           'reason': record.get('fault') or record.get('reason'),
                           'snapshot': snapshot(record, location)
                           if event_snapshot and event_snapshot['record'] == location else None})
        if kind != 'COMMAND':
            continue
        now = number(record, 'monotonic_s', location)
        if commands and now < commands[-1]['monotonic_s']:
            raise AnalysisError(f'Command receipt monotonic time regressed: {location}')
        if type(record.get('published')) is not bool:
            raise AnalysisError(f'Expected boolean published field: {location}')
        speed = number(record, 'plugin_linear_x_mps', location)
        steering = number(record, 'plugin_angular_z_rad', location)
        item = {'record': location, 'event_line': line, 'monotonic_s': now, 'published': record['published'],
                'plugin_linear_x_mps': speed, 'plugin_angular_z_rad': steering}
        commands.append(item)
        if record['published'] and (speed != 0 or steering != 0):
            effective.append(item)

    if files['adapter/adapter_events.jsonl'] is not None and not configured:
        issues.append({'file': 'adapter/adapter_events.jsonl', 'reason': 'NO_COMPLETE_CONFIGURATION_RECORD'})

    heartbeat = files['adapter/adapter_heartbeat.json']
    heartbeat_snapshot = None
    latest = event_snapshot
    if heartbeat is not None:
        heartbeat_time = number(heartbeat, 'monotonic_s', 'adapter heartbeat', nullable=True)
        heartbeat_snapshot = {'record': 'adapter/adapter_heartbeat.json',
                              'record_monotonic_s': heartbeat_time,
                              **snapshot(heartbeat, 'adapter heartbeat')}
        if heartbeat_time is None:
            issues.append({'file': 'adapter/adapter_heartbeat.json',
                           'reason': 'MISSING_HEARTBEAT_TIME_SNAPSHOT_ORDER_UNDETERMINED'})
            latest = None
        elif event_snapshot is None or heartbeat_time > event_snapshot['record_monotonic_s']:
            latest = heartbeat_snapshot
        elif heartbeat_time == event_snapshot['record_monotonic_s']:
            issues.append({'file': 'adapter/adapter_heartbeat.json',
                           'reason': 'EQUAL_RECORD_TIMES_SNAPSHOT_ORDER_UNDETERMINED'})
            latest = None
        # A persisted heartbeat may precede the terminal event if the process
        # was killed before its next heartbeat. Keep both snapshots and select
        # by recorded monotonic provenance, never by artifact type.
        count = heartbeat.get('command_count')
        if type(count) is not int or count < 0:
            raise AnalysisError('Invalid adapter heartbeat command_count')
        if count != len(commands):
            issues.append({'file': 'adapter/adapter_heartbeat.json',
                           'reason': 'HEARTBEAT_AND_LOG_COMMAND_COUNTS_DIFFER',
                           'heartbeat_count': count, 'complete_logged_count': len(commands)})
        if not faults and (heartbeat.get('state') == 'FAULT' or heartbeat.get('fault')):
            faults.append({'record': 'adapter/adapter_heartbeat.json', 'event': 'HEARTBEAT',
                           'record_monotonic_s': number(heartbeat, 'monotonic_s', 'adapter heartbeat'),
                           'reason': heartbeat.get('fault'), 'snapshot': heartbeat_snapshot})

    source = files['source/source_commands.jsonl'] or []
    observer = files['observer/telemetry_raw.jsonl'] or []
    for name, records in (('source/source_commands.jsonl', source), ('observer/telemetry_raw.jsonl', observer)):
        for line, record in records:
            location = f'{name}:{line}'
            check_identity(record, run_id, location)
            if name.startswith('source/'):
                number(record, 'monotonic_s', location)
                number(record, 'requested_speed_mps', location)
                number(record, 'requested_yaw_rate_rps', location)
            else:
                if not isinstance(record.get('kind'), str):
                    raise AnalysisError(f'Missing telemetry kind: {location}')
                number(record, 'received_at', location)
    first_fault = faults[0] if faults else None
    nonzero_after_fault = ([item for item in effective if item['event_line'] >= first_fault['event_line']]
                          if first_fault and 'event_line' in first_fault else [])
    if nonzero_after_fault:
        issues.append({'file': 'adapter/adapter_events.jsonl', 'reason': 'NONZERO_PUBLICATION_LOGGED_AFTER_FAULT_RECORD',
                       'event_lines': [item['event_line'] for item in nonzero_after_fault]})
    delta = (first_fault['record_monotonic_s'] - effective[0]['monotonic_s']
             if first_fault and effective else None)
    if delta is not None and delta < 0:
        issues.append({'file': 'adapter/adapter_events.jsonl', 'reason': 'NONZERO_RECORD_AFTER_FIRST_RECORDED_FAULT'})
    return {
        'schema_version': 1, 'run_id': run_id, 'status': 'OFFLINE_DESCRIPTIVE_ANALYSIS',
        'root_cause_status': 'INSUFFICIENT_TO_ATTRIBUTE_PRODUCER_DDS_OR_EXECUTOR',
        'archive_complete_for_selected_files': not issues,
        'archive_issues': issues, 'inputs': provenance,
        'source_identity': {'commit': manifest.get('source', {}).get('commit'),
                            'image_id': manifest.get('image_id')},
        'adapter_commands': {
            'log_present': files['adapter/adapter_events.jsonl'] is not None,
            'complete_logged_received': len(commands) if files['adapter/adapter_events.jsonl'] is not None else None,
            'complete_logged_published': sum(item['published'] for item in commands) if files['adapter/adapter_events.jsonl'] is not None else None,
            'complete_logged_effective_nonzero': len(effective) if files['adapter/adapter_events.jsonl'] is not None else None,
            'first_effective': effective[0] if effective else None,
            'last_effective': effective[-1] if effective else None,
            'count_scope': 'COMPLETE_LOG_RECORDS_ONLY_NOT_PROOF_OF_DDS_DELIVERY_OR_VEHICLE_RESPONSE',
        },
        'first_recorded_adapter_fault': first_fault,
        'effective_nonzero_logged_after_fault_record': nonzero_after_fault,
        'first_effective_to_first_fault_record_s': delta,
        'last_logged_adapter_event_snapshot': event_snapshot,
        'adapter_heartbeat_snapshot': heartbeat_snapshot,
        'latest_adapter_snapshot': latest,
        'source_complete_logged_records': len(source) if files['source/source_commands.jsonl'] is not None else None,
        'observer_complete_logged_records': len(observer) if files['observer/telemetry_raw.jsonl'] is not None else None,
        'dynamic_validation_complete': False, 'controlled_movement_demonstrated': False,
        'motion_authorized': False, 'gate0': 'NOT_YET_VERIFIED', 'gate1': 'NOT_YET_VERIFIED',
        'limitations': [
            'The first fault record follows file order; its time is not the exact fault-latch instant. '
            'STATE records use a loop time sampled earlier than CLOCK_SYNC logging.',
            'Callbacks may update snapshots after FAULT inside the same spin_some batch.',
            'Event and heartbeat snapshots are retained separately. Latest is selected by recorded monotonic '
            'times only; a missing heartbeat time or a tie leaves latest undetermined.',
            'Sensor header stamps and /clock payload are simulation times; callback values are process monotonic times.',
            'source_timestamp_raw is middleware metadata with unverified clock domain, not sensor simulation time.',
            'The observer is a separate subscriber/executor; its callback order does not reconstruct the adapter order.',
            'No DDS-arrival, producer-publish or executor-take latency can be inferred from these snapshots alone.',
            'No displacement or controlled-motion success is inferred from command counts or millimetric motion.',
            'This report neither verifies containment nor approves R1, a gate, or a new trial.',
        ],
    }


def write_report(report, output, evidence_dir):
    root = no_symlinks(evidence_dir)
    path = no_symlinks(output)
    if path == root or root in path.parents:
        raise AnalysisError('Output must be outside the evidence directory')
    if not path.parent.is_dir():
        raise AnalysisError('Output parent directory must already exist')
    content = (json.dumps(report, indent=2, sort_keys=True, allow_nan=False) + '\n').encode()
    fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW, 0o600)
    with os.fdopen(fd, 'wb') as stream:
        stream.write(content)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--evidence-dir', type=Path, required=True)
    parser.add_argument('--run-id', required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args(argv)
    try:
        report = analyze(args.evidence_dir, args.run_id)
        write_report(report, args.output, args.evidence_dir)
    except (AnalysisError, OSError) as error:
        print(f'Offline analysis refused: {error}', file=sys.stderr)
        return 2
    print(json.dumps({'output': str(args.output), 'status': report['status'],
                      'root_cause_status': report['root_cause_status'],
                      'dynamic_validation_complete': False}))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
