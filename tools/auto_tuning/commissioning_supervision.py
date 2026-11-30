"""Wall-clock supervision shared by the host and isolated commissioning session.

These are simulator containment mechanisms, not certified brakes. No ROS import
or publisher exists here. Docker's default time namespace shares CLOCK_MONOTONIC
with the host; incompatible timestamps fail closed instead of being adjusted.
"""

import hashlib
import json
import math
import os
from pathlib import Path
import re
import tempfile
import time


HOST_LEASE_TIMEOUT = 0.75
PROCESS_HEARTBEAT_TIMEOUT = 0.75
STARTUP_TIMEOUT = 90.0
EXECUTION_WALL_LIMIT = 60.0
PREPARE_WALL_LIMIT = 180.0
# Reserve inside the existing wall bound: observer flush (2 s) plus scheduling,
# summary verification and owned-container/X11 cleanup (3 s). Not an extension.
NORMAL_COMPLETION_RESERVE = 5.0
OBSERVER_FINALIZATION_LIMIT = 2.0
ROLE = 'commissioning'


def make_deadline_plan(run_id, duration, now):
    if (not isinstance(run_id, str) or not re.fullmatch('[0-9a-f]{32}', run_id)
            or any(type(value) not in (int, float) or not math.isfinite(value)
                   for value in (duration, now)) or not 10 <= duration <= PREPARE_WALL_LIMIT or now < 0):
        raise ValueError('INVALID_DEADLINE_PLAN')
    return {'run_id': run_id, 'started_monotonic_s': now,
            'planned_completion_monotonic_s': now + duration - NORMAL_COMPLETION_RESERVE,
            'hard_deadline_monotonic_s': now + duration}


def validate_deadline_plan(manifest):
    plan = manifest.get('deadline_plan')
    if not isinstance(plan, dict):
        raise ValueError('DEADLINE_PLAN_MISSING')
    expected = make_deadline_plan(manifest['run_id'], manifest['duration_wall_s'],
                                  plan.get('started_monotonic_s'))
    if plan != expected:
        raise ValueError('DEADLINE_PLAN_MISMATCH')
    if manifest['mode'] == 'execute' and manifest['duration_wall_s'] > EXECUTION_WALL_LIMIT:
        raise ValueError('EXECUTION_WALL_DURATION_INVALID')
    return plan


def require_before_deadline(plan, now):
    if type(now) not in (int, float) or not math.isfinite(now) or now < plan['started_monotonic_s']:
        raise ValueError('MONOTONIC_DEADLINE_CLOCK_INVALID')
    if now >= plan['hard_deadline_monotonic_s']:
        raise RuntimeError('WALL_DURATION_LIMIT')


def verify_completion_timing(summary, manifest, now):
    plan = validate_deadline_plan(manifest)
    require_before_deadline(plan, now)
    timing = summary.get('completion_timing')
    if (not isinstance(timing, dict) or any(timing.get(key) != value for key, value in plan.items())
            or type(summary.get('session_exit_code')) is not int or summary['session_exit_code'] != 0
            or 'error' not in summary or summary['error'] is not None):
        raise ValueError('NORMAL_COMPLETION_TIMING_OR_EXIT_INVALID')
    keys = ('normal_completion_started_monotonic_s', 'plant_stop_requested_monotonic_s',
            'finalization_finished_monotonic_s')
    values = [timing.get(key) for key in keys]
    if (any(type(value) not in (int, float) or not math.isfinite(value) for value in values)
            or not plan['started_monotonic_s'] <= values[0] <= values[1] <= values[2] <= now
            or values[2] >= plan['hard_deadline_monotonic_s']
            or (manifest['mode'] == 'prepare' and values[0] < plan['planned_completion_monotonic_s'])):
        raise ValueError('NORMAL_COMPLETION_TIMING_INVALID')
    return timing


def check_terminal_evidence(evidence, manifest):
    """Recheck persistent terminal records after termination; never forgive FAULT.

    No freshness requirement after intentional process termination. Live receipt
    watchdogs are checked at the cutover, before waiting for the observer.
    """
    evidence = Path(evidence)
    if (evidence / 'guard_fault.json').exists():
        raise RuntimeError('TERMINAL_GUARD_FAULT_RECORDED')
    for component in ('adapter', 'source', 'observer'):
        path = evidence / component / (component + '_heartbeat.json')
        if not path.exists():
            continue
        if path.is_symlink() or not path.is_file() or path.stat().st_size > 65536:
            raise ValueError('TERMINAL_HEARTBEAT_INVALID_FILE')
        record = json.loads(path.read_text())
        if not isinstance(record, dict) or record.get('run_id') != manifest['run_id']:
            raise ValueError('TERMINAL_HEARTBEAT_IDENTITY_INVALID')
        if record.get('fault') or record.get('error') or record.get('state') in ('FAULT', 'STOPPED'):
            raise RuntimeError(component.upper() + '_TERMINAL_FAULT: ' + str(record.get('fault')))
    # A fault event can precede its atomic heartbeat replacement. Inspect it
    # after the plant kill as well, so that narrow race cannot produce success.
    events = evidence / 'adapter/adapter_events.jsonl'
    if events.exists():
        if events.is_symlink() or not events.is_file() or events.stat().st_size > 16 * 1024 * 1024:
            raise ValueError('TERMINAL_ADAPTER_EVENTS_INVALID_FILE')
        with events.open() as stream:
            for line in stream:
                record = json.loads(line)
                if not isinstance(record, dict):
                    raise ValueError('TERMINAL_ADAPTER_EVENT_INVALID')
                if record.get('state') == 'FAULT' or record.get('fault'):
                    raise RuntimeError('ADAPTER_TERMINAL_FAULT_EVENT')


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def atomic_private(path, value):
    """Replace only a session-owned artifact, retaining the bind parent's owner."""
    path = Path(path)
    parent = path.parent.stat()
    if path.is_symlink():
        raise ValueError('Refuse symbolic evidence target')
    fd, temporary = tempfile.mkstemp(prefix='.' + path.name + '.', dir=path.parent)
    try:
        current = os.fstat(fd)
        if (current.st_uid, current.st_gid) != (parent.st_uid, parent.st_gid):
            os.fchown(fd, parent.st_uid, parent.st_gid)
        os.fchmod(fd, 0o600)
        with os.fdopen(fd, 'w') as stream:
            stream.write(value if isinstance(value, str) else json.dumps(value, indent=2, allow_nan=False) + '\n')
        os.replace(temporary, path)
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)


def read_lease(path, now=None, timeout=HOST_LEASE_TIMEOUT):
    try:
        path = Path(path)
        if path.is_symlink() or not path.is_file() or path.stat().st_size > 128:
            return False
        stamp = float(path.read_text())
        now = time.monotonic() if now is None else now
        return math.isfinite(stamp) and 0 <= now - stamp < timeout
    except (OSError, ValueError):
        return False


class HeartbeatWatch:
    """Require a matching run, advancing sequence and recent monotonic stamp."""

    def __init__(self, run_id, timeout=PROCESS_HEARTBEAT_TIMEOUT):
        self.run_id, self.timeout = run_id, timeout
        self.sequence = self.stamp = self.changed_at = None

    def check(self, record, now):
        if not isinstance(record, dict) or record.get('run_id') != self.run_id:
            raise ValueError('HEARTBEAT_RUN_ID_MISMATCH')
        stamp, sequence = record.get('monotonic_s'), record.get('seq')
        if (not isinstance(stamp, (float, int)) or isinstance(stamp, bool)
                or not math.isfinite(stamp) or not 0 <= now - stamp < self.timeout
                or type(sequence) is not int or sequence < 0):
            raise ValueError('HEARTBEAT_TIMESTAMP_OR_SEQUENCE_INVALID')
        if self.sequence is not None:
            if sequence < self.sequence or stamp < self.stamp:
                raise ValueError('HEARTBEAT_REGRESSION')
            if sequence == self.sequence and stamp != self.stamp:
                raise ValueError('HEARTBEAT_STAMP_WITHOUT_PROGRESS')
            if sequence > self.sequence and stamp <= self.stamp:
                raise ValueError('HEARTBEAT_SEQUENCE_WITHOUT_TIME_PROGRESS')
        if self.sequence is None or sequence > self.sequence:
            self.changed_at = now
        if now - self.changed_at >= self.timeout:
            raise ValueError('HEARTBEAT_NOT_ADVANCING')
        self.sequence, self.stamp = sequence, stamp
        return record


def read_heartbeat(path, watch, now=None):
    path = Path(path)
    if path.is_symlink() or path.stat().st_size > 65536:
        raise ValueError('Invalid heartbeat file')
    record = json.loads(path.read_text())
    # Observe the clock after the interprocess snapshot; a concurrent writer may
    # legitimately have published after a caller's earlier loop timestamp.
    return watch.check(record, time.monotonic() if now is None else now)


def verify_container(info, state):
    labels = info.get('Config', {}).get('Labels', {}) or {}
    if (not re.fullmatch('[0-9a-f]{64}', state.get('container_id', ''))
            or info.get('Id') != state['container_id']
            or info.get('Image') != state['image_id']
            or labels.get('project') != 'nav2-phase-a'
            or labels.get('nav2.phase_a.run_id') != state['run_id']
            or labels.get('nav2.phase_a.role') != ROLE
            or info.get('HostConfig', {}).get('NetworkMode') != 'none'):
        raise ValueError('Container identity/ownership/isolation mismatch')


def verify_authorization(record, manifest, *, now_unix=None):
    """An explicit, short-lived operator record; never manufactured approval."""
    now_unix = time.time() if now_unix is None else now_unix
    exact = {'schema_version': 1, 'scope': 'SIMULATION_COMMISSIONING',
             'motion_authorized': True, 'area_confirmed_clear': True,
             'run_id': manifest['run_id'], 'source_commit': manifest['source']['commit'],
             'image_id': manifest['image_id'], 'model_sha256': manifest['model_sha256'],
             'protocol_sha256': manifest['protocol_sha256'], 'navigation_profile': 'candidate20kmh'}
    if (type(record.get('schema_version')) is not int
            or any(record.get(key) is not True for key in ('motion_authorized', 'area_confirmed_clear'))
            or any(record.get(key) != value for key, value in exact.items())):
        raise ValueError('Authorization must bind this exact prepared run, image, model and protocol')
    gui_mode = manifest.get('gui_mode', 'xvfb')
    if gui_mode not in ('xvfb', 'desktop') or record.get('gui_mode', 'xvfb') != gui_mode:
        raise ValueError('Authorization must bind the requested GUI mode')
    if gui_mode == 'desktop' and record.get('trial') != 'straight':
        raise ValueError('Desktop commissioning currently permits only the straight trial')
    expiry = record.get('expires_at_unix')
    if (not isinstance(expiry, (int, float)) or isinstance(expiry, bool)
            or not math.isfinite(expiry) or not 0 < expiry - now_unix <= 3600):
        raise ValueError('Authorization needs an explicit expiry within one hour')
    if (record.get('trial') not in ('straight', 'left', 'right')
            or any(not isinstance(record.get(k), str) or not record[k].strip()
                   for k in ('operator', 'authorization_reference'))):
        raise ValueError('Explicit trial, operator and authorization reference required')
    if record['trial'] != 'straight' and record.get('straight_trial_review_accepted') is not True:
        raise ValueError('Curves require a separately accepted straight-trial review')
    return record


def normal_telemetry_required(manifest, reason):
    return ((manifest['mode'] == 'prepare' and manifest.get('fault_drill', 'none') == 'none'
             and reason == 'DURATION_LIMIT_REACHED') or
            (manifest['mode'] == 'execute' and
             reason == 'TRIAL_COMMANDS_COMPLETE_STANDSTILL_OBSERVED'))


def validate_telemetry_summary(record, manifest):
    """Collection completeness only; never approval of dynamics or localization."""
    if (not isinstance(record, dict) or type(record.get('schema_version')) is not int
            or record['schema_version'] != 1 or record.get('run_id') != manifest['run_id']
            or record.get('trial') != manifest['trial']
            or record.get('status') != 'TELEMETRY_COLLECTED'
            or 'error' not in record or record['error'] is not None):
        raise ValueError('TELEMETRY_SUMMARY_IDENTITY_OR_STATUS_INVALID')
    counts = record.get('counts')
    required = ('clock_received', 'odometry', 'joint_states', 'synchronized_records', 'joint_matched')
    if (not isinstance(counts, dict)
            or any(type(value) is not int or value < 0 for value in counts.values())
            or any(counts.get(key, 0) <= 0 for key in required)
            or any(value for key, value in counts.items() if
                   key.endswith(('_invalid', '_invalid_stamp')) or
                   key in ('clock_regressions', 'pending_odometry_dropped'))):
        raise ValueError('TELEMETRY_COUNTS_MISSING_OR_INVALID')
    # The plant has already been killed. Final receipt ages may legitimately be
    # stale; invalid samples and clock regressions are still failures above.
    health = record.get('health_reasons')
    terminal_ages = {'CLOCK_STALLED', 'CLOCK_STALE_WALL_RECEIPT',
                     'ODOMETRY_STALE_WALL_RECEIPT', 'JOINT_STATES_STALE_WALL_RECEIPT'}
    if not isinstance(health, list) or any(reason not in terminal_ages for reason in health):
        raise ValueError('TELEMETRY_FINAL_HEALTH_INVALID')
    if manifest['mode'] == 'execute':
        stamps = (record.get('trial_start_sim_s'), record.get('anchor_stamp_s'))
        maxima = record.get('maxima')
        metrics = ('max_abs_cross_track_error_m', 'max_abs_position_error_m', 'max_abs_heading_error_rad')
        if (record.get('trajectory_status') != 'MEASURED_RELATIVE_TO_REQUEST'
                or any(not isinstance(value, (int, float)) or isinstance(value, bool)
                       or not math.isfinite(value) or value < 0 for value in stamps)
                or abs(stamps[0] - stamps[1]) > 0.05
                or any(counts.get(key, 0) <= 0 for key in
                       ('trajectory_metrics', 'trial_synchronized_records',
                        'trial_joint_request_trajectory_matched'))
                or not isinstance(maxima, dict)
                or any(not isinstance(maxima.get(key), (int, float)) or isinstance(maxima[key], bool)
                       or not math.isfinite(maxima[key]) or maxima[key] < 0 for key in metrics)):
            raise ValueError('TELEMETRY_DYNAMIC_METRICS_MISSING_OR_INVALID')
    return record


def telemetry_confirmation(evidence, manifest, observer_returncode, timed_out):
    """Called after immediate plant termination, never on the containment path."""
    if timed_out is not False:
        raise ValueError('TELEMETRY_FINALIZATION_TIMEOUT')
    if type(observer_returncode) is not int or observer_returncode != 0:
        raise ValueError('TELEMETRY_OBSERVER_EXIT_NOT_ZERO')
    path = Path(evidence) / 'observer/telemetry_summary.json'
    if path.is_symlink() or not path.is_file() or path.stat().st_size > 65536:
        raise ValueError('TELEMETRY_SUMMARY_MISSING_OR_INVALID_FILE')
    payload = path.read_bytes()
    def invalid_constant(value):
        raise ValueError('Non-finite JSON constant: ' + value)
    validate_telemetry_summary(json.loads(payload, parse_constant=invalid_constant), manifest)
    return {'schema_version': 1, 'status': 'VERIFIED', 'run_id': manifest['run_id'],
            'trial': manifest['trial'], 'observer_returncode': 0, 'timed_out': False,
            'summary_sha256': hashlib.sha256(payload).hexdigest(), 'error': None}


def verify_telemetry_confirmation(summary, manifest, evidence):
    confirmation = summary.get('telemetry_finalization')
    if not isinstance(confirmation, dict):
        raise ValueError('TELEMETRY_FINALIZATION_CONFIRMATION_MISSING')
    actual = telemetry_confirmation(evidence, manifest,
        confirmation.get('observer_returncode'), confirmation.get('timed_out'))
    if confirmation != actual:
        raise ValueError('TELEMETRY_FINALIZATION_CONFIRMATION_MISMATCH')
    return actual
