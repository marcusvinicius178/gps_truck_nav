#!/usr/bin/env python3
"""Audit an extracted commissioning archive offline; never start ROS or a process.

All regular files are read and hashed. Only selected numeric diagnostics and
relative archive names enter the report: no raw environment, command argv,
authorization identifier, GID, container ID, location or log text is copied.
The output must be a new file outside the immutable input archive.
"""

import argparse
from collections import Counter, defaultdict
import hashlib
import json
import math
import os
from pathlib import Path
import re
import stat
import statistics
import sys
import xml.etree.ElementTree as ET


MAX_FILE_BYTES = 128 * 1024 * 1024
MAX_ARCHIVE_BYTES = 256 * 1024 * 1024
MAX_FILES = 1000
RUN_RE = re.compile(r'[0-9a-f]{32}')
EXPECTED_MISSING_CHECKS = ('trial/source/source_summary.json', 'trial/session_summary.json')
REQUIRED = ('trial/manifest.json', 'trial/adapter/adapter_events.jsonl',
            'trial/observer/telemetry_raw.jsonl', 'trial/source/source_commands.jsonl')
PACKAGES = ('gazebo', 'ros-iron-gazebo-ros', 'ros-iron-rclcpp', 'ros-iron-rmw-fastrtps-cpp')


class AuditError(ValueError):
    pass


def finite(value):
    if not isinstance(value, (int, float)) or isinstance(value, bool):
        return False
    try:
        return math.isfinite(value)
    except OverflowError:
        return False


def checked_path(value):
    path = Path(os.path.abspath(value))
    for component in (*reversed(path.parents), path):
        if component.is_symlink():
            raise AuditError('Symlink path is not accepted')
    return path


def require_number(value, label):
    if not finite(value):
        raise AuditError(f'Expected finite number: {label}')
    return value


def stamp_ns(value):
    require_number(value, 'simulation stamp')
    if value < 0:
        raise AuditError('Negative simulation stamp')
    nanoseconds = value * 1_000_000_000
    if not finite(nanoseconds):
        raise AuditError('Simulation stamp overflows nanosecond conversion')
    return round(nanoseconds)


def parse_json(text):
    def object_pairs(pairs):
        result = {}
        for key, value in pairs:
            if key in result:
                raise AuditError('Duplicate JSON key')
            result[key] = value
        return result

    def bad_constant(_value):
        raise AuditError('Nonfinite JSON constant')

    result = json.loads(text, object_pairs_hook=object_pairs, parse_constant=bad_constant)

    def validate(value):
        if isinstance(value, float) and not math.isfinite(value):
            raise AuditError('Nonfinite JSON numeric overflow')
        if isinstance(value, dict):
            for item in value.values():
                validate(item)
        elif isinstance(value, list):
            for item in value:
                validate(item)
    validate(result)
    return result


def inventory_archive(root, run_id):
    root = checked_path(root)
    if not root.is_dir():
        raise AuditError('Archive directory is required')
    files, inventory, issues = {}, [], []
    total = 0
    for path in sorted(root.rglob('*')):
        checked_path(path)
        if path.is_dir():
            continue
        if len(inventory) >= MAX_FILES:
            raise AuditError('Archive file count exceeds audit bound')
        relative = path.relative_to(root).as_posix()
        fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
        with os.fdopen(fd, 'rb') as stream:
            before = os.fstat(stream.fileno())
            if not stat.S_ISREG(before.st_mode) or before.st_size > MAX_FILE_BYTES:
                raise AuditError('Nonregular or excessive archive file')
            content = stream.read(MAX_FILE_BYTES + 1)
            after = os.fstat(stream.fileno())
        if (len(content) != before.st_size or before.st_size != after.st_size
                or before.st_mtime_ns != after.st_mtime_ns):
            raise AuditError('Archive changed during inspection')
        total += len(content)
        if total > MAX_ARCHIVE_BYTES:
            raise AuditError('Archive size exceeds audit bound')
        entry = {'file': relative, 'bytes': len(content),
                 'sha256': hashlib.sha256(content).hexdigest(), 'run_identity': 'NO_TOP_LEVEL_RUN_ID'}
        text = content.decode('utf-8')
        if path.suffix == '.jsonl':
            if text and not text.endswith('\n'):
                raise AuditError(f'Truncated JSONL archive: {relative}')
            value = [parse_json(line) for line in text.splitlines()]
            if not all(isinstance(item, dict) for item in value):
                raise AuditError(f'Nonobject JSONL record: {relative}')
            entry.update(format='JSONL', records=len(value))
            records = value
        elif path.suffix == '.json':
            value = parse_json(text)
            if not isinstance(value, (dict, list)):
                raise AuditError(f'Noncontainer JSON archive: {relative}')
            entry.update(format='JSON', records=1)
            records = [value] if isinstance(value, dict) else value
        elif path.suffix == '.world':
            if '<!DOCTYPE' in text or '<!ENTITY' in text:
                raise AuditError('XML declarations requiring entity expansion are not accepted')
            value = ET.fromstring(text)
            records = []
            entry.update(format='XML', elements=sum(1 for _ in value.iter()))
        else:
            value, records = text, []
            entry.update(format='UTF8_TEXT', lines=len(text.splitlines()))
        bound = 0
        for record in records:
            if not isinstance(record, dict) or 'run_id' not in record:
                continue
            if not RUN_RE.fullmatch(str(record['run_id'])):
                raise AuditError(f'Invalid run identity: {relative}')
            if relative.startswith(('trial/', 'analysis/')) and record['run_id'] != run_id:
                raise AuditError(f'Cross-run evidence: {relative}')
            bound += 1
        if bound:
            entry['run_identity'] = 'TRIAL_MATCH' if relative.startswith(('trial/', 'analysis/')) else 'INDEPENDENT_BUILD_RUN'
            entry['identity_bound_records'] = bound
        files[relative] = value
        inventory.append(entry)
    for name in REQUIRED:
        if name not in files:
            raise AuditError(f'Required archive file missing: {name}')
    if not isinstance(files['trial/manifest.json'], dict) or files['trial/manifest.json'].get('run_id') != run_id:
        raise AuditError('Trial manifest must bind the expected run ID')
    for name in REQUIRED[1:]:
        rows = files[name]
        if not isinstance(rows, list) or not rows:
            raise AuditError(f'Expected nonempty records: {name}')
        if name.endswith('adapter_events.jsonl'):
            if rows[0].get('event') != 'CONFIGURATION' or rows[0].get('run_id') != run_id:
                raise AuditError('Adapter configuration identity is missing')
        elif any(row.get('run_id') != run_id for row in rows):
            raise AuditError(f'Missing per-record run identity: {name}')
    declared = files.get('analysis/evidence_inventory.json')
    verified = []
    if declared is not None:
        if not isinstance(declared, dict):
            raise AuditError('Supplied inventory must be an object')
        claims = declared.get('included')
        if not isinstance(claims, list):
            raise AuditError('Invalid supplied inventory')
        actual = {entry['file']: entry for entry in inventory}
        for claim in claims:
            if not isinstance(claim, dict):
                raise AuditError('Supplied inventory claim must be an object')
            name = claim.get('file')
            if name in verified or name not in actual:
                raise AuditError('Missing or duplicate supplied inventory entry')
            if any(claim.get(key) != actual[name][key] for key in ('bytes', 'sha256')):
                raise AuditError(f'Supplied inventory hash or size differs: {name}')
            verified.append(name)
        for name in declared.get('missing', []):
            if name in actual:
                raise AuditError('Supplied inventory claims present file is missing')
        if declared.get('rejected'):
            issues.append('SUPPLIED_INVENTORY_REPORTS_REJECTED_INPUTS')
    digest = hashlib.sha256()
    for entry in inventory:
        digest.update((entry['file'] + '\0' + entry['sha256'] + '\0' + str(entry['bytes']) + '\n').encode())
    return files, {'files': inventory, 'file_count': len(inventory), 'total_bytes': total,
                   'tree_sha256': digest.hexdigest(), 'supplied_inventory_verified_entries': len(verified),
                   'files_not_listed_in_supplied_inventory': [x['file'] for x in inventory if x['file'] not in verified],
                   'missing_expected_summaries': [x for x in EXPECTED_MISSING_CHECKS if x not in files],
                   'issues': issues}


def percentile(values, fraction):
    values = sorted(values)
    position = (len(values) - 1) * fraction
    low, high = math.floor(position), math.ceil(position)
    return values[low] + (values[high] - values[low]) * (position - low)


def distribution(values):
    if not values:
        return {'count': 0}
    return {'count': len(values), 'min': min(values), 'max': max(values),
            'mean': math.fsum(values) / len(values), 'median': statistics.median(values),
            'p05': percentile(values, .05), 'p95': percentile(values, .95)}


def series(values):
    if not values:
        return {'samples': 0}
    for value in values:
        require_number(value, 'cadence sample')
    differences = [right - left for left, right in zip(values, values[1:])]
    span = values[-1] - values[0]
    return {'samples': len(values), 'first_s': values[0], 'last_s': values[-1], 'span_s': span,
            'rate_hz': (len(values) - 1) / span if span > 0 else None,
            'advancing_intervals': sum(value > 0 for value in differences),
            'zero_intervals': differences.count(0), 'regressions': sum(value < 0 for value in differences),
            'interval_s': distribution(differences)}


def cadence(rows, stamp_key, receipt_key):
    stamps = [row[stamp_key] for row in rows if finite(row.get(stamp_key))]
    for value in stamps:
        stamp_ns(value)
    receipts = [require_number(row.get(receipt_key), receipt_key) for row in rows]
    sim, wall = series(stamps), series(receipts)
    span = sim.get('span_s', 0)
    return {'records': len(rows), 'missing_sim_stamps': len(rows) - len(stamps),
            'simulation': sim, 'callback_or_source_monotonic': wall,
            'distinct_stamp_count': len({stamp_ns(x) for x in stamps}),
            'distinct_stamp_rate_hz': (len({stamp_ns(x) for x in stamps}) - 1) / span if span > 0 else None,
            'endpoint_sim_to_monotonic_ratio': span / wall['span_s'] if span > 0 and wall.get('span_s', 0) > 0 else None}


def signature(row, stamp_key):
    return (stamp_ns(row[stamp_key]), require_number(row.get('requested_speed_mps'), 'reference speed'),
            require_number(row.get('requested_yaw_rate_rps'), 'reference yaw'))


def duplicate_references(rows, stamp_key):
    seen, groups = {}, Counter()
    duplicates = conflicts = marked_invalid = 0
    for row in rows:
        if row.get(stamp_key) is None:
            continue
        stamp, speed, yaw = signature(row, stamp_key)
        groups[stamp] += 1
        if stamp in seen:
            duplicates += 1
            conflicts += seen[stamp] != (speed, yaw)
            marked_invalid += row.get('valid') is False
        else:
            seen[stamp] = (speed, yaw)
    return {'records': len(rows), 'unique_stamps': len(seen),
            'repeated_stamp_groups': sum(count > 1 for count in groups.values()),
            'duplicate_occurrences': duplicates, 'duplicate_same_value_occurrences': duplicates - conflicts,
            'duplicate_conflicting_value_occurrences': conflicts,
            'duplicate_occurrences_marked_invalid': marked_invalid}


def forward_mismatch(rows, kind, first_effective):
    clock = None
    pairs, before = [], []
    missing_clock = 0
    for index, row in enumerate(rows, 1):
        if row.get('kind') == 'clock':
            clock = row
        elif row.get('kind') == kind:
            if clock is None:
                missing_clock += 1
                continue
            difference_ns = stamp_ns(row['stamp_s']) - stamp_ns(clock['sim_seconds'])
            item = {'raw_line': index, 'difference_ns': difference_ns,
                    'receipt': require_number(row.get('received_at'), 'sensor receipt')}
            pairs.append(item)
            if first_effective is not None and item['receipt'] < first_effective:
                before.append(item)

    def result(items):
        return {'paired_samples': len(items), 'future_over_100ms': sum(x['difference_ns'] > 100_000_000 for x in items),
                'sensor_500ms_or_more_behind': sum(x['difference_ns'] <= -500_000_000 for x in items),
                'sensor_minus_last_logged_clock_s': distribution([x['difference_ns'] / 1e9 for x in items])}
    return {'scope': 'OBSERVER_FILE_ORDER_LAST_LOGGED_CLOCK_NOT_ADAPTER_STATE',
            'sensor_samples_before_first_logged_clock': missing_clock,
            'all': result(pairs), 'before_first_adapter_effective_monotonic': result(before)}


def audit(archive_dir, run_id):
    if RUN_RE.fullmatch(run_id or '') is None:
        raise AuditError('Explicit 32-hex run ID required')
    files, inventory = inventory_archive(archive_dir, run_id)
    manifest = files['trial/manifest.json']
    events = files['trial/adapter/adapter_events.jsonl']
    raw = files['trial/observer/telemetry_raw.jsonl']
    source = files['trial/source/source_commands.jsonl']
    for name in ('trial/observer/telemetry_summary.json', 'trial/commissioning_report.json',
                 'build/status.json', 'build/source_manifest.json', 'build/image_inspect.json',
                 'trial/containment.json', 'trial/display_cleanup.json', 'trial/adapter_parameters.json',
                 'trial/adapter/adapter_heartbeat.json'):
        if name in files and not isinstance(files[name], dict):
            raise AuditError(f'Expected archive object: {name}')
    for row in source:
        for key in ('monotonic_s', 'requested_speed_mps', 'requested_yaw_rate_rps'):
            require_number(row.get(key), key)
    grouped = defaultdict(list)
    for row in raw:
        kind = row.get('kind')
        if kind not in ('clock', 'odometry', 'joint_states', 'stamped_reference', 'unstamped_twist'):
            raise AuditError('Unknown raw telemetry kind')
        grouped[kind].append(row)
    commands = [row for row in events if row.get('event') == 'COMMAND']
    for command in commands:
        if command.get('run_id') != run_id or type(command.get('published')) is not bool:
            raise AuditError('Unbound or invalid adapter command')
        for key in ('monotonic_s', 'plugin_linear_x_mps', 'plugin_angular_z_rad'):
            require_number(command.get(key), key)
    effective = [row for row in commands if row['published'] and (row['plugin_linear_x_mps'] != 0 or row['plugin_angular_z_rad'] != 0)]
    fault = next((row for row in events if row.get('state') == 'FAULT'), None)
    first_effective = effective[0]['monotonic_s'] if effective else None
    fault_time = require_number(fault.get('monotonic_s'), 'fault record time') if fault else None
    next_clock = next((row for row in grouped['clock'] if fault_time is not None and row['received_at'] > fault_time), None)
    reference_signatures = Counter(signature(row, 'stamp_s') for row in grouped['stamped_reference'])
    source_signatures = Counter(signature(row, 'sim_seconds') for row in source if row.get('sim_seconds') is not None)
    candidate_counts = Counter(source_signatures[signature(row, 'stamp_s')] for row in grouped['stamped_reference'])
    summary = files.get('trial/observer/telemetry_summary.json', {})
    source_commits = {}
    source_manifests = []
    image_ids = {}
    for name in ('trial/manifest.json', 'trial/commissioning_report.json', 'build/status.json'):
        record = files.get(name, {})
        if not isinstance(record.get('source', {}), dict):
            raise AuditError('Expected source identity object')
        if record.get('source', {}).get('commit'):
            source_commits[name] = record['source']['commit']
            source_manifests.append(record['source'])
        if record.get('image_id'):
            image_ids[name] = record['image_id']
    if 'build/source_manifest.json' in files:
        source_commits['build/source_manifest.json'] = files['build/source_manifest.json']['commit']
        source_manifests.append(files['build/source_manifest.json'])
    if 'build/image_id.txt' in files:
        image_ids['build/image_id.txt'] = files['build/image_id.txt'].strip()
    if 'build/image_inspect.json' in files:
        image_ids['build/image_inspect.json'] = files['build/image_inspect.json']['Id']
    if len(set(source_commits.values())) > 1 or len(set(image_ids.values())) > 1:
        raise AuditError('Build/trial source or image identities disagree')
    if any(value != source_manifests[0] for value in source_manifests[1:]):
        raise AuditError('Source manifest trees or input hashes disagree')
    for value in source_commits.values():
        if not isinstance(value, str) or re.fullmatch(r'[0-9a-f]{40}', value) is None:
            raise AuditError('Invalid source commit')
    for value in image_ids.values():
        if not isinstance(value, str) or re.fullmatch(r'sha256:[0-9a-f]{64}', value) is None:
            raise AuditError('Invalid image ID')
    analysis_commit = files.get('analysis/checkout_commit.txt', '').strip() or None
    if analysis_commit is not None and re.fullmatch(r'[0-9a-f]{40}', analysis_commit) is None:
        raise AuditError('Invalid analysis commit')
    model_ids = [record['model_sha256'] for record in
                 (manifest, events[0], files.get('trial/adapter_parameters.json', {}),
                  files.get('trial/adapter/adapter_heartbeat.json', {})) if 'model_sha256' in record]
    if any(not isinstance(value, str) or re.fullmatch(r'[0-9a-f]{64}', value) is None for value in model_ids) or len(set(model_ids)) > 1:
        raise AuditError('Invalid or inconsistent model identity')
    packages = {}
    for line in files.get('build/installed-packages.tsv', '').splitlines():
        fields = line.split('\t')
        if len(fields) != 2:
            raise AuditError('Malformed installed package table')
        if fields[0] in PACKAGES:
            if fields[0] in packages:
                raise AuditError('Duplicate selected installed package')
            packages[fields[0]] = fields[1]
    world = files.get('trial/observation_world.world')
    physics = {}
    if world is not None:
        for key in ('real_time_update_rate', 'max_step_size'):
            element = world.find('.//physics/' + key)
            if element is not None:
                physics[key] = require_number(float(element.text), key)
    raw_counts = {kind: len(rows) for kind, rows in sorted(grouped.items())}
    counts = summary.get('counts', {})
    summary_checks = {kind: counts.get(kind) == count for kind, count in raw_counts.items() if kind in counts}
    synchronized = files.get('trial/observer/telemetry_synchronized.jsonl', [])
    contained = files.get('trial/containment.json', {})
    cleanup = files.get('trial/display_cleanup.json', {})
    terminal_correspondence = {}
    if fault:
        for kind, stamp_key, callback_key in (
                ('clock', 'clock_s', 'clock_callback_monotonic_s'),
                ('odometry', 'odom_stamp_s', 'odom_callback_monotonic_s'),
                ('joint_states', 'joint_stamp_s', 'joint_callback_monotonic_s')):
            if not finite(fault.get(stamp_key)):
                continue
            key = 'sim_seconds' if kind == 'clock' else 'stamp_s'
            matches = [row for row in grouped[kind] if stamp_ns(row[key]) == stamp_ns(fault[stamp_key])]
            adapter_time = fault.get(callback_key)
            terminal_correspondence[kind] = {
                'observer_records_matching_terminal_adapter_stamp': len(matches),
                'observer_received_monotonic_s': matches[0]['received_at'] if len(matches) == 1 else None,
                'adapter_callback_monotonic_s': adapter_time if finite(adapter_time) else None,
                'adapter_minus_observer_callback_s': adapter_time - matches[0]['received_at']
                if len(matches) == 1 and finite(adapter_time) else None}
    report = {
        'schema_version': 1, 'status': 'OFFLINE_ARCHIVE_CADENCE_AUDIT', 'run_id': run_id,
        'audit_script_sha256': hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        'inventory': inventory,
        'identity': {'operational_commit': next(iter(source_commits.values()), None),
                     'image_id': next(iter(image_ids.values()), None),
                     'source_identity_files_compared': len(source_commits), 'image_identity_files_compared': len(image_ids),
                     'source_manifests_identical': bool(source_manifests),
                     'model_sha256': model_ids[0] if model_ids else None, 'model_identity_records_compared': len(model_ids),
                     'analysis_commit': analysis_commit},
        'installed_packages': packages, 'effective_runtime_rmw': 'NOT_ESTABLISHED_BY_PACKAGE_INSTALLATION',
        'recorded_world_physics': physics,
        'observer_raw_counts': raw_counts, 'observer_summary_count_checks': summary_checks,
        'observer_clock_callbacks_reported': counts.get('clock_received'),
        'observer_clock_callbacks_not_in_raw': counts.get('clock_received', len(grouped['clock'])) - len(grouped['clock']),
        'cadence': {kind: cadence(grouped[kind], 'sim_seconds' if kind == 'clock' else 'stamp_s', 'received_at')
                    for kind in ('clock', 'odometry', 'joint_states', 'stamped_reference')},
        'source_cadence': cadence(source, 'sim_seconds', 'monotonic_s'),
        'observer_forward_comparison': {kind: forward_mismatch(raw, kind, first_effective)
                                        for kind in ('odometry', 'joint_states')},
        'reference_duplicates': duplicate_references(grouped['stamped_reference'], 'stamp_s'),
        'source_repeated_clock_values': duplicate_references(source, 'sim_seconds'),
        'reference_source_correspondence': {
            'comparison': 'NANOSECOND_SIM_STAMP_AND_EXACT_REQUESTED_SPEED_YAW_VALUES',
            'reference_records_by_number_of_matching_source_records': {str(n): count for n, count in sorted(candidate_counts.items())},
            'distinct_reference_signatures': len(reference_signatures),
            'distinct_source_signatures': len(source_signatures),
            'unmatched_reference_records': candidate_counts[0],
            'source_signature_occurrences_not_observed': sum(max(0, count - reference_signatures[key]) for key, count in source_signatures.items()),
            'unique_message_identity_proven': False},
        'commands': {'adapter_received_records': len(commands),
                     'adapter_published_records': sum(row['published'] for row in commands),
                     'adapter_effective_nonzero_records': len(effective),
                     'source_records': len(source),
                     'source_nonzero_records': sum(row['requested_speed_mps'] != 0 or row['requested_yaw_rate_rps'] != 0 for row in source),
                     'first_effective_monotonic_s': first_effective,
                     'last_effective_monotonic_s': effective[-1]['monotonic_s'] if effective else None},
        'terminal': {'first_fault_record_monotonic_s': fault_time,
                     'first_fault_reason': fault.get('fault') or fault.get('reason') if fault else None,
                     'adapter_clock_s': fault.get('clock_s') if fault else None,
                     'adapter_odom_stamp_s': fault.get('odom_stamp_s') if fault else None,
                     'adapter_joint_stamp_s': fault.get('joint_stamp_s') if fault else None,
                     'next_observer_clock_s': next_clock['sim_seconds'] if next_clock else None,
                     'next_observer_clock_received_monotonic_s': next_clock['received_at'] if next_clock else None,
                     'next_observer_clock_after_fault_record_s': next_clock['received_at'] - fault_time if next_clock else None,
                     'same_stamp_callback_correspondence': terminal_correspondence,
                     'fault_latch_instant_known': False},
        'telemetry': {'status_reported': summary.get('status'),
                      'reference_invalid_reported': counts.get('reference_invalid'),
                      'synchronized_records': len(synchronized),
                      'synchronized_reason_counts': dict(Counter(reason for row in synchronized for reason in row.get('reasons', [])))},
        'containment_record': {'status': contained.get('status'), 'running': contained.get('running'), 'pid': contained.get('pid'),
                               'container_identity_matches_manifest': bool(contained.get('container_id')) and contained.get('container_id') == manifest.get('container_id'),
                               'display_access_status': cleanup.get('status'), 'authorization_revoked': cleanup.get('authorization_revoked'),
                               'credentials_removed': cleanup.get('credentials_removed'), 'independently_reexecuted': False},
        'formulas': {'sample_rate_hz': '(N - 1) / (last_time - first_time), including duplicate-stamp messages',
                     'distinct_stamp_rate_hz': '(number of distinct simulation stamps - 1) / simulation-stamp span',
                     'interval_quantiles': 'Linear interpolation at rank (N - 1) * p after sorting intervals',
                     'future_mismatch': 'round(sensor_stamp_s * 1e9) - round(last_logged_clock_s * 1e9) > 100000000',
                     'pre_effective': 'observer sensor callback monotonic_s < first adapter effective command monotonic_s'},
        'limitations': [
            'Per-file hashes bind these bytes, not the authenticity or completeness of the original host archive.',
            'Observer /clock raw logging is throttled to at most one record per 50 monotonic ms; callback count comes from the summary.',
            'Cadence is received/logged cadence. It does not measure producer publication time, DDS transit or executor take time.',
            'Forward comparisons use the last clock already logged in this observer file, never a future clock or nearest match.',
            'Observer and adapter are separate executors. Cross-process monotonic comparison assumes their reported common host clock; no boot-ID proof is archived.',
            'A later observer clock cannot repair an adapter fault or authorize another command.',
            'Repeated identical references have nonunique source correspondence; matching values do not prove message identity or delivery latency.',
            'Source nonzero requests and accepted adapter targets do not establish controlled displacement.',
            'Installed package versions and world XML do not establish the live publish_rate or selected RMW.',
        ],
        'root_cause_component_established': False, 'dynamic_validation_complete': False,
        'controlled_movement_demonstrated': False, 'motion_authorized': False,
        'gate0': 'NOT_YET_VERIFIED', 'gate1': 'NOT_YET_VERIFIED',
    }
    return report


def save_report(report, output, archive_dir):
    output, root = checked_path(output), checked_path(archive_dir)
    if output == root or root in output.parents:
        raise AuditError('Output must be outside the archive')
    if not output.parent.is_dir():
        raise AuditError('Output parent must already exist')
    content = (json.dumps(report, indent=2, sort_keys=True, allow_nan=False) + '\n').encode()
    fd = os.open(output, os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW, 0o600)
    with os.fdopen(fd, 'wb') as stream:
        stream.write(content)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--archive-dir', type=Path, required=True)
    parser.add_argument('--run-id', required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args(argv)
    try:
        report = audit(args.archive_dir, args.run_id)
        save_report(report, args.output, args.archive_dir)
    except (AuditError, OSError, ValueError, KeyError, TypeError, ET.ParseError) as error:
        print(f'Offline cadence audit refused: {type(error).__name__}', file=sys.stderr)
        return 2
    print(json.dumps({'status': report['status'], 'files_audited': report['inventory']['file_count'],
                      'dynamic_validation_complete': False}))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
