#!/usr/bin/env python3
"""Decode an archived bounded temporal trace without ROS or process execution.

The binary schema is explicit little endian, independent of native struct layout.
Checksums detect damaged records, not authenticity. A missing footer means total
loss is unknown: the valid prefix never certifies a complete or safe preparation.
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
import struct
import sys
import zlib


HEADER_BYTES = 512
RECORD_BYTES = 768
STREAM_OFFSET = HEADER_BYTES + RECORD_BYTES
MAX_FILE_BYTES = 256 * 1024 * 1024
HEADER_MAGIC = b'N2TRACE1'
RECORD_MAGIC = b'N2TRREC1'
HEADER_MARKER = 0x48445231
RECORD_MARKER = 0xC04D17ED
KINDS = {1: 'CALLBACK', 2: 'GUARD_CALL', 3: 'SPIN', 4: 'GRAPH', 5: 'LEASE',
         6: 'EVIDENCE', 7: 'HEARTBEAT', 8: 'SYNC_PENDING', 9: 'FIRST_FAULT',
         10: 'TERMINAL', 11: 'FOOTER'}
PHASES = {0: 'INSTANT', 1: 'BEGIN', 2: 'END', 3: 'TRANSITION'}
STATES = {0: 'UNKNOWN', 1: 'ARMING', 2: 'ARMED', 3: 'READY_READ_ONLY', 4: 'FAULT'}
TOPICS = {0: None, 1: '/clock', 2: '/odom', 3: '/joint_states',
          4: '/commissioning/cmd_vel', 5: '/actuation/nav2_twist',
          6: '/actuation/behavior_quarantine', 7: '/cmd_vel', 8: '/cmd_vel_nav'}
ORIGINS = {0: 'UNKNOWN', 1: 'CALLBACK', 2: 'OBSERVE_CLOCK', 3: 'OBSERVE_ODOM',
           4: 'OBSERVE_JOINTS', 5: 'COMMAND', 6: 'FAULT_INVALID_ODOM', 7: 'FAULT_JOINTS',
           8: 'QUARANTINE', 9: 'GRAPH_QUERY_INPUT', 10: 'GRAPH_QUERY_OUTPUT',
           11: 'GRAPH_QUERY_SUBSCRIBER', 12: 'GRAPH_ASSESS', 13: 'GRAPH_OBSERVE',
           14: 'GRAPH_FAULT', 15: 'POLL', 16: 'LEASE', 17: 'HEARTBEAT',
           18: 'EVIDENCE', 19: 'SPIN', 20: 'CONTEXT_STOP', 21: 'EXCEPTION',
           22: 'PLANNED_CAPTURE_END'}
RECORD_FLAGS = {'STAMP_PRESENT': 1, 'STAMP_VALID': 2, 'GID_PRESENT': 4,
                'RMW_SOURCE_PRESENT': 8, 'RMW_RECEIVED_PRESENT': 16,
                'PUBSEQ_PRESENT': 32, 'RECSEQ_PRESENT': 64, 'MOTION_COMMITTED': 128,
                'CLOCK_SYNC_PENDING': 256, 'REASON_TRUNCATED': 512,
                'GUARD_TIME_PRESENT': 1024, 'CALL_BEGIN_PRESENT': 2048,
                'CALL_END_PRESENT': 4096, 'FROM_INTRA_PROCESS': 8192,
                'INTRA_PROCESS_AVAILABLE': 16384, 'GID_TRUNCATED': 32768}
STATUS_FLAGS = {'OVERFLOW': 1, 'FILE_CAP': 2, 'WRITER_ERROR': 4,
                'CLEAN_CLOSE': 8, 'FIRST_FAULT_CAPTURED': 16, 'FIRST_FAULT_PERSISTED': 32}
META_FLAGS = {'SOURCE': 1, 'RECEIVED': 2, 'PUBLICATION_SEQUENCE': 4,
              'RECEPTION_SEQUENCE': 8, 'GID': 16}


class AnalysisError(ValueError):
    """The archive cannot be interpreted under the supported wire schema."""


def integer(data, offset, fmt):
    return struct.unpack_from('<' + fmt, data, offset)[0]


def checked_path(value):
    path = Path(os.path.abspath(value))
    for part in (*reversed(path.parents), path):
        if part.is_symlink():
            raise AnalysisError('Symlink path is not accepted')
    return path


def read_input(path):
    path = checked_path(path)
    fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
    with os.fdopen(fd, 'rb') as stream:
        before = os.fstat(stream.fileno())
        if not stat.S_ISREG(before.st_mode) or before.st_size > MAX_FILE_BYTES:
            raise AnalysisError('Trace must be a regular bounded file')
        data = stream.read(MAX_FILE_BYTES + 1)
        after = os.fstat(stream.fileno())
    if (len(data) != before.st_size or before.st_size != after.st_size
            or before.st_mtime_ns != after.st_mtime_ns):
        raise AnalysisError('Trace changed during inspection; archive it after containment')
    return path, data


def fixed_ascii(data, label):
    try:
        return data.decode('ascii')
    except UnicodeDecodeError as error:
        raise AnalysisError('Non-ASCII identity: ' + label) from error


def optional_identity(data, present, pattern, label):
    if not present:
        if any(data):
            raise AnalysisError('Nonempty identity without presence flag: ' + label)
        return None
    result = fixed_ascii(data, label)
    if not re.fullmatch(pattern, result):
        raise AnalysisError('Invalid identity: ' + label)
    return result


def header(data, expected_run_id=None):
    if len(data) < HEADER_BYTES:
        raise AnalysisError('Truncated trace header')
    if data[:8] != HEADER_MAGIC or integer(data, 8, 'I') != 1:
        raise AnalysisError('Unsupported trace magic or version')
    if integer(data, 12, 'I') != HEADER_BYTES or integer(data, 16, 'I') != RECORD_BYTES:
        raise AnalysisError('Unsupported trace frame sizes')
    if (integer(data, 508, 'I') != HEADER_MARKER
            or zlib.crc32(data[:504]) != integer(data, 504, 'I')):
        raise AnalysisError('Header checksum or commit marker is invalid')
    if any(data[304:504]):
        raise AnalysisError('Nonzero reserved header bytes')
    capacity, maximum = integer(data, 20, 'I'), integer(data, 24, 'Q')
    if capacity < 2 or capacity > 65_536 or not STREAM_OFFSET + RECORD_BYTES <= maximum <= MAX_FILE_BYTES:
        raise AnalysisError('Unsupported trace storage bounds')
    if len(data) > maximum:
        raise AnalysisError('Trace exceeds its declared file bound')
    presence = integer(data, 228, 'I')
    if presence & ~7:
        raise AnalysisError('Unknown header presence bits')
    run_id = fixed_ascii(data[48:80], 'run_id')
    if not re.fullmatch('[0-9a-f]{32}', run_id):
        raise AnalysisError('Invalid trace run ID')
    if expected_run_id is not None and run_id != expected_run_id:
        raise AnalysisError('Trace belongs to a different run')
    if integer(data, 220, 'I') != 1 or integer(data, 224, 'I') != 1:
        raise AnalysisError('Trace is not prepare-only CLOCK_MONOTONIC schema')
    rmw_bytes = data[232:296]
    rmw = rmw_bytes.split(b'\0', 1)[0]
    if len(rmw) == 64 or any(rmw_bytes[len(rmw):]):
        raise AnalysisError('RMW identity is not a terminated bounded string')
    started, pid = integer(data, 32, 'q'), integer(data, 40, 'Q')
    if started < 0 or pid == 0:
        raise AnalysisError('Invalid process or capture start identity')
    return {'schema_version': 1, 'run_id': run_id, 'mode': 'prepare',
            'clock_domain': 'CLOCK_MONOTONIC', 'capture_started_monotonic_ns': started,
            'process_id': pid, 'capacity_records': capacity, 'max_file_bytes': maximum,
            'record_bytes': RECORD_BYTES, 'worker_poll_ns': integer(data, 296, 'Q'),
            'source_commit': optional_identity(data[80:120], presence & 1, '[0-9a-f]{40}', 'commit'),
            'image_id': optional_identity(data[120:184], presence & 2, '[0-9a-f]{64}', 'image'),
            'host_boot_id': optional_identity(data[184:220], presence & 4,
                                             '[0-9a-f]{8}(?:-[0-9a-f]{4}){3}-[0-9a-f]{12}', 'boot'),
            'rmw_implementation': fixed_ascii(rmw, 'rmw') if rmw else None,
            'rmw_timestamp_domain': 'UNKNOWN_NOT_COMPARABLE_TO_MONOTONIC_WITHOUT_PROOF'}


def snapshot(data, offset):
    flags = integer(data, offset + 32, 'I')
    if flags & ~15 or integer(data, offset + 36, 'I'):
        raise AnalysisError('Unknown snapshot flags or reserved bytes')
    if flags & 2 and not flags & 1:
        raise AnalysisError('Snapshot validity without stamp presence')
    return {'stamp_ns': integer(data, offset, 'q') if flags & 1 else None,
            'stamp_valid': bool(flags & 2),
            'received_monotonic_ns': integer(data, offset + 8, 'q') if flags & 4 else None,
            'progressed_monotonic_ns': integer(data, offset + 16, 'q') if flags & 8 else None,
            'generation': integer(data, offset + 24, 'Q')}


def record(data):
    if len(data) != RECORD_BYTES:
        raise AnalysisError('Truncated trace record')
    if data[:8] != RECORD_MAGIC or integer(data, 8, 'I') != 1:
        raise AnalysisError('Invalid record magic or version')
    if (integer(data, 764, 'I') != RECORD_MARKER
            or zlib.crc32(data[:760]) != integer(data, 760, 'I')):
        raise AnalysisError('Record checksum or commit marker is invalid')
    kind, phase = integer(data, 12, 'I'), integer(data, 128, 'I')
    topic = integer(data, 124, 'I')
    before, after = integer(data, 132, 'I'), integer(data, 136, 'I')
    if kind not in KINDS or phase not in PHASES or topic not in TOPICS or before not in STATES or after not in STATES:
        raise AnalysisError('Unknown record enumeration')
    flags, support = integer(data, 140, 'I'), integer(data, 144, 'I')
    status = integer(data, 348, 'I')
    if flags & ~65535 or support & ~31 or status & ~63:
        raise AnalysisError('Unknown record flags')
    if flags & 8192 and not flags & 16384:
        raise AnalysisError('Intra-process value lacks availability declaration')
    gid_size = integer(data, 356, 'I')
    if gid_size > 24 or flags & 4 and gid_size == 0 or not flags & 4 and gid_size != 0:
        raise AnalysisError('Invalid publisher GID size or presence')
    if any(data[152 + gid_size:176]) or any(data[496:760]):
        raise AnalysisError('Nonzero reserved record bytes')
    reason_length = integer(data, 352, 'I')
    if reason_length > 128 or any(data[360 + reason_length:488]):
        raise AnalysisError('Invalid bounded reason length')
    raw_reason = data[360:360 + reason_length]
    try:
        reason = raw_reason.decode('utf-8')
        reason_utf8_valid = True
    except UnicodeDecodeError:
        reason, reason_utf8_valid = raw_reason.hex(), False
    sec, nsec = integer(data, 112, 'i'), integer(data, 116, 'I')
    if flags & 2 and (not flags & 1 or sec < 0 or nsec >= 1_000_000_000):
        raise AnalysisError('Stamp marked valid has invalid original components')
    mono = integer(data, 48, 'q')
    begin = integer(data, 56, 'q') if flags & 2048 else None
    end = integer(data, 64, 'q') if flags & 4096 else None
    if mono < 0 or begin is not None and begin < 0 or end is not None and end < 0:
        raise AnalysisError('Negative monotonic record time')
    if begin is not None and end is not None and end < begin:
        raise AnalysisError('Call end precedes its beginning')
    for bit, supported in ((8, 1), (16, 2), (32, 4), (64, 8), (4, 16)):
        if flags & bit and not support & supported:
            raise AnalysisError('Present RMW field lacks availability declaration')
    return {'schema_version': 1, 'kind': KINDS[kind], 'seq': integer(data, 16, 'Q'),
            'cycle_seq': integer(data, 24, 'Q'), 'callback_seq': integer(data, 32, 'Q'),
            'topic_seq': integer(data, 40, 'Q'), 'monotonic_ns': mono,
            'call_begin_monotonic_ns': begin, 'call_end_monotonic_ns': end,
            'guard_observation_monotonic_ns': integer(data, 72, 'q') if flags & 1024 else None,
            'rmw_source_timestamp_ns': integer(data, 80, 'q') if flags & 8 else None,
            'rmw_received_timestamp_ns': integer(data, 88, 'q') if flags & 16 else None,
            'rmw_publication_sequence': integer(data, 96, 'Q') if flags & 32 else None,
            'rmw_reception_sequence': integer(data, 104, 'Q') if flags & 64 else None,
            'stamp_sec': sec if flags & 1 else None, 'stamp_nanosec': nsec if flags & 1 else None,
            'stamp_valid': bool(flags & 2), 'origin': integer(data, 120, 'I'),
            'origin_name': ORIGINS.get(integer(data, 120, 'I'), 'UNKNOWN_ORIGIN_CODE'),
            'topic': TOPICS[topic], 'phase': PHASES[phase], 'state_before': STATES[before],
            'state_after': STATES[after], 'motion_committed': bool(flags & 128),
            'clock_sync_pending': bool(flags & 256), 'clock_sync_episode': integer(data, 296, 'Q'),
            'clock_sync_recoveries': integer(data, 488, 'Q'),
            'rmw_metadata_support': [name for name, bit in META_FLAGS.items() if support & bit],
            'rmw_clock_domain_code': integer(data, 148, 'I'),
            'rmw_timestamp_domain': 'UNKNOWN_NOT_COMPARABLE_TO_MONOTONIC_WITHOUT_PROOF',
            'publisher_gid_hex': data[152:152 + gid_size].hex() if flags & 4 else None,
            'publisher_gid_size': gid_size if flags & 4 else None,
            'publisher_gid_truncated': bool(flags & 32768),
            'from_intra_process': bool(flags & 8192) if flags & 16384 else None,
            'snapshots': {name: snapshot(data, 176 + i * 40) for i, name in enumerate(('clock', 'odom', 'joints'))},
            'reason': reason, 'reason_utf8_valid': reason_utf8_valid,
            'reason_truncated': bool(flags & 512),
            'records_attempted': integer(data, 304, 'Q'), 'records_dropped': integer(data, 312, 'Q'),
            'records_committed': integer(data, 320, 'Q'), 'first_retained_seq': integer(data, 328, 'Q'),
            'last_retained_seq': integer(data, 336, 'Q'), 'writer_error': integer(data, 344, 'I'),
            'status_flags': [name for name, bit in STATUS_FLAGS.items() if status & bit]}


def distribution(values):
    if not values:
        return {'count': 0}
    values = sorted(values)
    def percentile(fraction):
        position = (len(values) - 1) * fraction
        low, high = math.floor(position), math.ceil(position)
        return values[low] + (values[high] - values[low]) * (position - low)
    return {'count': len(values), 'min': values[0], 'max': values[-1],
            'mean': sum(values) / len(values), 'p50': percentile(.5),
            'p95': percentile(.95), 'p99': percentile(.99)}


def series(values):
    intervals = [right - left for left, right in zip(values, values[1:])]
    span = values[-1] - values[0] if values else 0
    regressions = sum(x < 0 for x in intervals)
    return {'samples': len(values), 'first_ns': values[0] if values else None,
            'last_ns': values[-1] if values else None,
            'rate_hz': (len(values) - 1) * 1e9 / span if span > 0 and not regressions else None,
            'regressions': regressions, 'repeated_intervals': intervals.count(0),
            'interval_ns': distribution(intervals)}


# These are the fixed bounds used by commissioning_adapter/guard.hpp. Simulated
# stamp differences and the monotonic reconciliation budget are separate clocks.
FUTURE_STAMP_NS = 100_000_000
STALE_STAMP_NS = 500_000_000
SYNC_BUDGET_NS = 100_000_000
MAX_REPORTED_EPISODES = 256
MAX_CALLBACKS_PER_EPISODE = 64
SENSOR_TOPICS = ('/clock', '/odom', '/joint_states')
SENSOR_ORIGINS = {'OBSERVE_CLOCK': '/clock', 'OBSERVE_ODOM': '/odom', 'OBSERVE_JOINTS': '/joint_states'}


def sync_view(item):
    snapshots = item['snapshots']
    clock = snapshots['clock']
    leads = {}
    for key in ('odom', 'joints'):
        sensor = snapshots[key]
        leads[key] = (sensor['stamp_ns'] - clock['stamp_ns']
                      if sensor['stamp_valid'] and clock['stamp_valid'] else None)
    return {'state': item['state_after'], 'pending': item['clock_sync_pending'],
            'motion_committed': item['motion_committed'],
            'recoveries': item['clock_sync_recoveries'], 'snapshots': snapshots,
            'sensor_minus_clock_ns': leads}


def stamp_window(view):
    """Classify only differences distinguishable after rounding both guard doubles to ns."""
    leads = view['sensor_minus_clock_ns'].values()
    if any(x is not None and (x > FUTURE_STAMP_NS + 1 or x < -STALE_STAMP_NS - 1) for x in leads):
        return False
    if any(x is None or abs(x - FUTURE_STAMP_NS) <= 1 or abs(x + STALE_STAMP_NS) <= 1 for x in leads):
        return None
    return True


def sync_budget_start(view):
    ahead = []
    for key, lead in view['sensor_minus_clock_ns'].items():
        if lead is None or abs(lead - FUTURE_STAMP_NS) <= 1:
            return None
        if lead > FUTURE_STAMP_NS:
            receipt = view['snapshots'][key]['received_monotonic_ns']
            if receipt is None or receipt < 0:
                return None
            ahead.append(receipt)
    return min(ahead) if ahead else None


def sync_call(begin, end):
    return {'begin_seq': begin['seq'], 'end_seq': end['seq'], 'transition_seq': None,
            'origin': end['origin_name'], 'cycle_seq': end['cycle_seq'], 'callback_seq': end['callback_seq'],
            'topic_seq': end['topic_seq'], 'topic': end['topic'], 'reason': end['reason'],
            'call_begin_monotonic_ns': begin['monotonic_ns'], 'call_end_monotonic_ns': end['monotonic_ns'],
            'guard_observation_monotonic_ns': end['guard_observation_monotonic_ns'],
            'before': sync_view(begin), 'after': sync_view(end)}


def add_episode_issue(episode, reason):
    if reason not in episode['issues']:
        episode['issues'].append(reason)


class SyncReconstruction:
    """Consume only validated original normal frames, retaining bounded evidence per episode."""
    def __init__(self, first_fault):
        self.first_fault = first_fault
        self.episodes = {}
        self.latest_callbacks = {}
        self.guard_begin = None
        self.transition = None
        self.last_seq = 0
        self.last_episode = self.last_recoveries = 0
        self.counter_issues = set()

    def episode(self, number):
        if not number:
            return None
        if number not in self.episodes and len(self.episodes) < MAX_REPORTED_EPISODES:
            self.episodes[number] = {'episode': number, 'outcome': 'UNRESOLVED', 'complete': False,
                'onset': None, 'first_coherent_clock': None, 'resolution': None,
                'sensor_callback_order': [], 'sensor_callbacks_omitted': 0,
                'budget_start_monotonic_ns': None, 'deadline_monotonic_ns': None,
                'to_first_coherent_clock_ns': None, 'to_resolution_ns': None, 'issues': []}
        return self.episodes.get(number)

    def check_transition(self, item, wire):
        """The bridge duplicates the END after changing kind, sequence, phase and CRC."""
        if self.transition is None:
            return False
        episode, role, call, previous = self.transition
        self.transition = None
        if (item['kind'] != 'SYNC_PENDING' or item['phase'] != 'TRANSITION'
                or previous[24:128] != wire[24:128] or previous[132:760] != wire[132:760]):
            add_episode_issue(episode, 'MISSING_OR_CONTRADICTORY_SYNC_TRANSITION')
            return False
        call['transition_seq'] = item['seq']
        if role == 'recovery':
            episode['resolution'] = call
            episode['outcome'] = 'RECOVERED'
        return True

    def consume(self, item, wire, active_callbacks):
        expected = self.last_seq + 1
        if self.first_fault is not None and expected == self.first_fault['seq']:
            expected += 1
        if item['seq'] != expected:
            if self.transition is not None:
                add_episode_issue(self.transition[0], 'MISSING_OR_CONTRADICTORY_SYNC_TRANSITION')
            self.transition = self.guard_begin = None
            self.latest_callbacks.clear()
            for episode in self.episodes.values():
                if episode['outcome'] == 'UNRESOLVED':
                    add_episode_issue(episode, 'SEQUENCE_GAP')
        self.last_seq = item['seq']
        matched_transition = self.check_transition(item, wire)
        number, recovered = item['clock_sync_episode'], item['clock_sync_recoveries']
        episode = self.episode(number)
        if (number not in (self.last_episode, self.last_episode + 1)
                or recovered not in (self.last_recoveries, self.last_recoveries + 1)
                or number - recovered != int(item['clock_sync_pending'])):
            self.counter_issues.add('DISCONTINUOUS_OR_INCONSISTENT_SYNC_COUNTERS')
        self.last_episode, self.last_recoveries = number, recovered
        if item['kind'] == 'SYNC_PENDING':
            if not number:
                self.counter_issues.add('SYNC_TRANSITION_WITHOUT_EPISODE')
            elif episode is not None and not matched_transition:
                add_episode_issue(episode, 'UNMATCHED_SYNC_TRANSITION')
            return
        if item['kind'] == 'CALLBACK' and item['phase'] == 'BEGIN' and item['topic'] in SENSOR_TOPICS:
            stamp = (item['stamp_sec'] * 1_000_000_000 + item['stamp_nanosec']
                     if item['stamp_valid'] else None)
            entry = {key: item[key] for key in (
                'seq', 'topic', 'cycle_seq', 'callback_seq', 'topic_seq', 'monotonic_ns',
                'publisher_gid_hex', 'publisher_gid_truncated', 'rmw_publication_sequence',
                'rmw_reception_sequence', 'rmw_source_timestamp_ns', 'rmw_received_timestamp_ns',
                'rmw_timestamp_domain', 'rmw_metadata_support')}
            entry['stamp_ns'] = stamp
            self.latest_callbacks[item['topic']] = entry
            if episode is not None and item['clock_sync_pending'] and episode['outcome'] == 'UNRESOLVED':
                if len(episode['sensor_callback_order']) < MAX_CALLBACKS_PER_EPISODE:
                    episode['sensor_callback_order'].append(entry)
                else:
                    episode['sensor_callbacks_omitted'] += 1
        if item['kind'] != 'GUARD_CALL':
            return
        if item['phase'] == 'BEGIN':
            self.guard_begin = item
            return
        if item['phase'] != 'END':
            return
        begin, self.guard_begin = self.guard_begin, None
        if episode is None or episode['outcome'] != 'UNRESOLVED':
            return
        keys = ('origin', 'cycle_seq', 'callback_seq', 'topic_seq', 'topic', 'state_before')
        if (begin is None or any(begin[k] != item[k] for k in keys)
                or begin['call_begin_monotonic_ns'] != begin['monotonic_ns']
                or begin['monotonic_ns'] != item['call_begin_monotonic_ns']
                or item['monotonic_ns'] != item['call_end_monotonic_ns']):
            add_episode_issue(episode, 'UNPAIRED_GUARD_CALL')
            return
        before_pending, after_pending = begin['clock_sync_pending'], item['clock_sync_pending']
        onset = (not before_pending and after_pending
                 and item['clock_sync_episode'] == begin['clock_sync_episode'] + 1
                 and item['clock_sync_recoveries'] == begin['clock_sync_recoveries'])
        recovery = (before_pending and not after_pending and item['origin_name'] == 'POLL'
                    and item['clock_sync_episode'] == begin['clock_sync_episode']
                    and item['clock_sync_recoveries'] == begin['clock_sync_recoveries'] + 1
                    and item['state_after'] != 'FAULT')
        first_fault = begin['state_after'] != 'FAULT' and item['state_after'] == 'FAULT'
        origin = item['origin_name']
        if onset and origin != 'POLL' and origin not in SENSOR_ORIGINS:
            add_episode_issue(episode, 'INVALID_ONSET_ORIGIN')
            return
        if origin in SENSOR_ORIGINS:
            context = active_callbacks.get(item['callback_seq'])
            if (context is None or item['topic'] != SENSOR_ORIGINS[origin]
                    or context[:3] != (item['topic'], item['topic_seq'], item['cycle_seq'])):
                add_episode_issue(episode, 'GUARD_SENSOR_CALLBACK_NOT_CORROBORATED')
                return
        if origin == 'POLL' and (item['callback_seq'] or item['topic_seq'] or item['topic'] is not None):
            add_episode_issue(episode, 'INVALID_POLL_CALLBACK_CONTEXT')
            return
        if onset:
            call = sync_call(begin, item)
            if episode['onset'] is not None:
                add_episode_issue(episode, 'DUPLICATE_ONSET')
                return
            episode['onset'] = call
            self.transition = (episode, 'onset', call, wire)
            recent = sorted(self.latest_callbacks.values(), key=lambda v: v['seq'])
            omitted = max(0, len(recent) - MAX_CALLBACKS_PER_EPISODE)
            episode['sensor_callback_order'] = recent[omitted:]
            episode['sensor_callbacks_omitted'] = omitted
            start = sync_budget_start(call['after'])
            if start is None:
                add_episode_issue(episode, 'BUDGET_ORIGIN_NOT_IDENTIFIABLE')
            else:
                episode['budget_start_monotonic_ns'] = start
                episode['deadline_monotonic_ns'] = start + SYNC_BUDGET_NS
        elif recovery:
            self.transition = (episode, 'recovery', sync_call(begin, item), wire)
        elif (before_pending and after_pending and item['origin_name'] == 'OBSERVE_CLOCK'
              and episode['first_coherent_clock'] is None and not first_fault):
            call = sync_call(begin, item)
            coherent = stamp_window(call['after'])
            if coherent is None:
                add_episode_issue(episode, 'CLOCK_STAMP_WINDOW_AMBIGUOUS')
            if (coherent and episode['onset'] is not None and 'SEQUENCE_GAP' not in episode['issues']
                    and 'CLOCK_STAMP_WINDOW_AMBIGUOUS' not in episode['issues']):
                episode['first_coherent_clock'] = call
        if first_fault and (before_pending or after_pending):
            episode['resolution'] = episode['onset'] if onset else sync_call(begin, item)
            episode['outcome'] = 'FAULT'
            if self.first_fault is not None and self.first_fault['seq'] == item['seq'] + 1:
                episode['resolution']['first_fault_seq'] = self.first_fault['seq']
            else:
                add_episode_issue(episode, 'FIRST_FAULT_SLOT_NOT_CORROBORATED')

    def report(self, observed, status):
        if self.transition is not None:
            add_episode_issue(self.transition[0], 'MISSING_OR_CONTRADICTORY_SYNC_TRANSITION')
        for episode in self.episodes.values():
            for reason in sorted(self.counter_issues):
                add_episode_issue(episode, reason)
            if status != 'TRACE_COMPLETE':
                add_episode_issue(episode, 'ARCHIVE_NOT_COMPLETE')
            if episode['onset'] is None:
                add_episode_issue(episode, 'ONSET_NOT_OBSERVED')
            if episode['resolution'] is None:
                add_episode_issue(episode, 'RESOLUTION_NOT_OBSERVED')
            if episode['outcome'] == 'RECOVERED' and episode['first_coherent_clock'] is None:
                add_episode_issue(episode, 'FIRST_COHERENT_CLOCK_NOT_IDENTIFIABLE')
            if episode['sensor_callbacks_omitted']:
                add_episode_issue(episode, 'CALLBACK_REPORT_LIMIT')
            for name, duration in (('first_coherent_clock', 'to_first_coherent_clock_ns'),
                                   ('resolution', 'to_resolution_ns')):
                call, start = episode[name], episode['budget_start_monotonic_ns']
                if call is None or start is None:
                    continue
                end = call['guard_observation_monotonic_ns']
                if end is None or end < start or end > call['call_end_monotonic_ns'] + 1:
                    add_episode_issue(episode, name.upper() + '_GUARD_TIME_UNAVAILABLE_OR_INCONSISTENT')
                    continue
                episode[duration] = end - start
            if (episode['outcome'] == 'RECOVERED' and episode['to_resolution_ns'] is not None
                    and episode['to_resolution_ns'] > SYNC_BUDGET_NS + 1):
                add_episode_issue(episode, 'RECOVERY_TIME_CONTRADICTS_BUDGET')
            episode['complete'] = not episode['issues']
        omitted = len(observed) - len(self.episodes)
        complete = (status == 'TRACE_COMPLETE' and not omitted and not self.counter_issues
                    and all(e['complete'] for e in self.episodes.values()))
        return {'coverage': 'COMPLETE' if complete else 'PARTIAL', 'observed_episode_count': len(observed),
                'episodes': list(self.episodes.values()), 'episodes_omitted': omitted,
                'counter_issues': sorted(self.counter_issues),
                'episode_limit': MAX_REPORTED_EPISODES, 'callback_limit_per_episode': MAX_CALLBACKS_PER_EPISODE,
                'scope': 'ADAPTER_PROCESSING_ORDER_IN_CAPTURE_ONLY',
                'future_stamp_tolerance_sim_ns': FUTURE_STAMP_NS, 'old_stamp_limit_sim_ns': STALE_STAMP_NS,
                'budget_duration_monotonic_ns': SYNC_BUDGET_NS,
                'timing_basis': 'Budget derived from rounded guard receipt snapshots. Elapsed times use guard observation, not DDS arrival.',
                'coherence_basis': 'Both sensor stamps within the guard window. Differences within 1 ns of a threshold remain ambiguous after rounding.',
                'callback_scope': 'Latest observed BEGIN per sensor topic at onset, then retained sensor callback entries while pending.'}


def analyze(path, expected_run_id=None, emit=None):
    """Analyze bounded archived bytes; optional emit receives each validated record.

    emit is for offline export only. Corruption ends normal-stream interpretation;
    no resynchronization is attempted that could silently hide a bad record.
    """
    path, data = read_input(path)
    info = header(data, expected_run_id)
    issues = []
    def issue(reason, offset=None, corrupt=False, detail=None):
        item = {'reason': reason, 'severity': 'CORRUPT' if corrupt else 'INCOMPLETE'}
        if offset is not None: item['byte_offset'] = offset
        if detail is not None: item['detail'] = detail
        issues.append(item)
    first_fault = None
    reserved = data[HEADER_BYTES:STREAM_OFFSET]
    if len(reserved) != RECORD_BYTES:
        issue('TRUNCATED_RESERVED_FIRST_FAULT', HEADER_BYTES)
    elif any(reserved):
        try:
            first_fault = record(reserved)
            if (first_fault['kind'] != 'FIRST_FAULT' or first_fault['seq'] == 0
                    or first_fault['state_before'] == 'FAULT' or first_fault['state_after'] != 'FAULT'
                    or first_fault['call_begin_monotonic_ns'] is None
                    or first_fault['call_end_monotonic_ns'] != first_fault['monotonic_ns']):
                raise AnalysisError('Reserved slot is not a bounded first-FAULT observation')
            first_fault['observation_scope'] = 'FIRST_WRAPPER_OBSERVATION_AFTER_GUARD_CALL_NOT_EXACT_INTERNAL_LATCH'
            if emit is not None: emit({'storage': 'RESERVED_FIRST_FAULT', **first_fault})
        except AnalysisError as error:
            first_fault = None
            issue('INVALID_RESERVED_FIRST_FAULT', HEADER_BYTES, True, str(error))
    counts, costs = Counter(), defaultdict(list)
    topic_stamps, topic_receipts = defaultdict(list), defaultdict(list)
    callback_starts, topic_last = {}, {}
    last_seq = last_mono = last_callback = 0
    sequences = []
    normal_count = 0
    footer = None
    sync_episodes = set()
    reconstruction = SyncReconstruction(first_fault)
    unmatched_ends = 0
    saw_fault_state = False
    planned_end = None
    callback_durations = []
    valid_prefix_bytes = min(len(data), STREAM_OFFSET)
    for offset in range(STREAM_OFFSET, len(data), RECORD_BYTES):
        chunk = data[offset:offset + RECORD_BYTES]
        if len(chunk) != RECORD_BYTES:
            issue('TRUNCATED_FINAL_RECORD_EXCLUDED', offset)
            break
        try:
            item = record(chunk)
            if item['kind'] == 'FOOTER':
                if item['seq'] != 0 or footer is not None:
                    raise AnalysisError('Invalid or duplicate footer')
                footer = item
                valid_prefix_bytes = offset + RECORD_BYTES
                if offset + RECORD_BYTES != len(data):
                    issue('BYTES_AFTER_FOOTER', offset + RECORD_BYTES, True)
                break
            if item['kind'] == 'FIRST_FAULT':
                raise AnalysisError('First-FAULT record outside its dedicated slot')
            if planned_end is not None:
                raise AnalysisError('Normal event after planned capture end')
            if item['seq'] <= last_seq or first_fault is not None and item['seq'] == first_fault['seq']:
                raise AnalysisError('Duplicate or out-of-order global sequence')
            if normal_count and item['monotonic_ns'] < last_mono:
                raise AnalysisError('Monotonic event time regressed in normal stream')
            if first_fault is not None:
                earlier, later = ((item, first_fault) if item['seq'] < first_fault['seq']
                                  else (first_fault, item))
                if earlier['monotonic_ns'] > later['monotonic_ns']:
                    raise AnalysisError('Reserved first FAULT chronology disagrees with normal stream')
            if item['origin_name'] == 'PLANNED_CAPTURE_END':
                if (item['kind'] != 'TERMINAL' or item['phase'] != 'INSTANT'
                        or item['topic'] is not None or item['reason'] != 'PLANNED_CAPTURE_END'
                        or item['monotonic_ns'] < info['capture_started_monotonic_ns']
                        or first_fault is not None and first_fault['seq'] >= item['seq']):
                    raise AnalysisError('Invalid planned capture end marker')
                planned_end = item['monotonic_ns']
            if item['kind'] == 'CALLBACK':
                if (item['topic'] is None or not item['callback_seq'] or not item['topic_seq']
                        or item['phase'] not in ('BEGIN', 'END')):
                    raise AnalysisError('Invalid callback identity or phase')
            if item['kind'] == 'CALLBACK' and item['phase'] == 'BEGIN':
                if item['callback_seq'] <= last_callback:
                    raise AnalysisError('Invalid callback sequence')
                if item['topic_seq'] <= topic_last.get(item['topic'], 0):
                    raise AnalysisError('Topic callback sequence did not advance')
                last_callback = item['callback_seq']
                topic_last[item['topic']] = item['topic_seq']
                callback_starts[item['callback_seq']] = (item['topic'], item['topic_seq'],
                                                         item['cycle_seq'], item['monotonic_ns'])
                topic_receipts[item['topic']].append(item['monotonic_ns'])
                if item['stamp_valid']:
                    topic_stamps[item['topic']].append(item['stamp_sec'] * 1_000_000_000 + item['stamp_nanosec'])
            if item['kind'] == 'CALLBACK' and item['phase'] == 'END':
                start = callback_starts.get(item['callback_seq'])
                if start is None:
                    unmatched_ends += 1
                else:
                    if start != (item['topic'], item['topic_seq'], item['cycle_seq'],
                                 item['call_begin_monotonic_ns']) or item['call_end_monotonic_ns'] != item['monotonic_ns']:
                        raise AnalysisError('Callback END disagrees with its retained BEGIN or event time')
                    callback_durations.append(item['monotonic_ns'] - start[3])
                    del callback_starts[item['callback_seq']]
            if 'FAULT' in (item['state_before'], item['state_after']):
                saw_fault_state = True
            if (first_fault is not None and item['kind'] == 'GUARD_CALL' and item['phase'] == 'END'
                    and item['state_before'] != 'FAULT' and item['state_after'] == 'FAULT'
                    and item['seq'] < first_fault['seq']):
                # The bridge copies this END into the reserved slot on the next
                # sequence, changing only the kind, sequence and wire checksum.
                if item['seq'] + 1 != first_fault['seq'] or chunk[24:760] != reserved[24:760]:
                    raise AnalysisError('Reserved first FAULT contradicts the observed guard transition')
            last_seq, last_mono = item['seq'], item['monotonic_ns']
            sequences.append(last_seq)
            normal_count += 1
            counts[item['kind']] += 1
            if item['phase'] == 'END' and item['call_begin_monotonic_ns'] is not None and item['call_end_monotonic_ns'] is not None:
                key = item['kind'] + ':' + item['origin_name'] + ':' + (item['topic'] or 'NONE')
                costs[key].append(item['call_end_monotonic_ns'] - item['call_begin_monotonic_ns'])
            if item['clock_sync_episode']:
                sync_episodes.add(item['clock_sync_episode'])
            reconstruction.consume(item, chunk, callback_starts)
            valid_prefix_bytes = offset + RECORD_BYTES
            if emit is not None: emit({'storage': 'NORMAL_STREAM', **item})
        except AnalysisError as error:
            issue('INVALID_NORMAL_RECORD', offset, True, str(error))
            break
    retained = sorted(sequences + ([first_fault['seq']] if first_fault else []))
    visible_missing = (retained[-1] - len(retained)) if retained else 0
    declared_drops = None
    clean_close = None
    if footer is None:
        issue('CLEAN_CLOSE_NOT_DEMONSTRATED_TOTAL_LOSS_UNKNOWN')
    else:
        flags = footer['status_flags']
        clean_close = 'CLEAN_CLOSE' in flags
        declared_drops = footer['records_dropped']
        if footer['records_committed'] != normal_count:
            issue('FOOTER_NORMAL_RECORD_COUNT_MISMATCH', corrupt=True)
        captured = int('FIRST_FAULT_CAPTURED' in flags)
        persisted = 'FIRST_FAULT_PERSISTED' in flags
        if persisted != bool(first_fault) or persisted and not captured:
            issue('FOOTER_FIRST_FAULT_PERSISTENCE_MISMATCH', corrupt=True)
        if saw_fault_state and not captured:
            issue('FOOTER_OMITS_OBSERVED_FAULT', corrupt=True)
        if footer['records_attempted'] != normal_count + declared_drops + captured:
            issue('FOOTER_ATTEMPT_ACCOUNTING_MISMATCH', corrupt=True)
        expected_first, expected_last = (retained[0], retained[-1]) if retained else (0, 0)
        if (footer['first_retained_seq'], footer['last_retained_seq']) != (expected_first, expected_last):
            issue('FOOTER_RETAINED_SEQUENCE_MISMATCH', corrupt=True)
        if expected_last > footer['records_attempted'] or visible_missing > declared_drops + captured - int(bool(first_fault)):
            issue('FOOTER_SEQUENCE_ACCOUNTING_MISMATCH', corrupt=True)
        if captured and not persisted:
            issue('FIRST_FAULT_CAPTURED_BUT_NOT_PERSISTED')
        if declared_drops or any(x in flags for x in ('OVERFLOW', 'FILE_CAP', 'WRITER_ERROR')) or footer['writer_error']:
            issue('INSTRUMENTATION_LOSS_OR_WRITER_FAILURE')
        if not clean_close:
            issue('WRITER_DID_NOT_CLOSE_CLEANLY')
        if emit is not None: emit({'storage': 'FOOTER', **footer})
    if callback_starts or unmatched_ends:
        issue('UNPAIRED_CALLBACK_BOUNDARIES')
    corrupt = any(x['severity'] == 'CORRUPT' for x in issues)
    status = 'TRACE_CORRUPT' if corrupt else 'TRACE_INCOMPLETE' if issues else 'TRACE_COMPLETE'
    return {'schema_version': 1, 'status': status,
            'input': {'filename': path.name, 'bytes': len(data), 'sha256': hashlib.sha256(data).hexdigest()},
            'header': info, 'issues': issues,
            'normal_records_decoded': normal_count, 'record_kind_counts': dict(counts),
            'valid_normal_prefix_bytes': valid_prefix_bytes,
            'normal_stream_global_order': 'STRICT_IN_FILE_ORDER_NO_SORT_OR_RESYNCHRONIZATION',
            'observed_missing_sequence_positions_through_last_retained': visible_missing,
            'records_dropped_reported': declared_drops,
            'total_loss_known': footer is not None and clean_close is True and not corrupt,
            'clean_close': clean_close, 'footer': footer, 'first_fault_observed': first_fault,
            'first_fault_absence_proven_in_capture': first_fault is None and status == 'TRACE_COMPLETE',
            'planned_capture_end_monotonic_ns': planned_end,
            'callback_boundaries': {'unmatched_begins': len(callback_starts), 'unmatched_ends': unmatched_ends},
            'callback_duration_ns': distribution(callback_durations),
            'clock_sync_episodes_observed': sorted(sync_episodes),
            'clock_sync_reconstruction': reconstruction.report(sync_episodes, status),
            'duration_ns_by_kind_origin_topic': {key: distribution(values) for key, values in sorted(costs.items())},
            'callback_cadence': {topic: {'simulation_stamp': series(topic_stamps[topic]),
                                       'processing_monotonic': series(receipts)}
                                 for topic, receipts in sorted(topic_receipts.items())},
            'limitations': [
                'Trace completeness is not operational validation or proof of no safety fault.',
                'Checksums bind record bytes, not host authenticity; capture may perturb scheduling.',
                'Callbacks measure processing time, not middleware arrival or producer publication.',
                'RMW timestamps and sequences remain raw with explicit availability; their clock domain is unproven.',
                'No DDS latency is computed by subtracting RMW and monotonic timestamps.',
                'A reserved first-FAULT record brackets the wrapper call, not the exact internal guard latch.',
                'A missing/invalid footer leaves total losses unknown, including records not submitted or persisted.',
                'SIGKILL or power loss may remove a buffered suffix or the dedicated first-fault record.',
                'Cadence and cost distributions describe only retained records; losses can bias them.'
            ], 'motion_authorized': False, 'dynamic_validation_complete': False,
            'mission_ready': False, 'gate0': 'NOT_YET_VERIFIED', 'gate1': 'NOT_YET_VERIFIED'}


def output_file(path, source):
    path, source = checked_path(path), checked_path(source)
    if path == source or path.parent == source.parent or source.parent in path.parents:
        raise AnalysisError('Output must be outside the archived input directory')
    fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW, 0o600)
    return os.fdopen(fd, 'w', encoding='utf-8')


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--trace', type=Path, required=True)
    parser.add_argument('--run-id')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--decoded-jsonl', type=Path,
                        help='Optional new offline export; reserved first fault is marked separately')
    args = parser.parse_args(argv)
    if args.run_id is not None and not re.fullmatch('[0-9a-f]{32}', args.run_id):
        parser.error('--run-id must be 32 lowercase hexadecimal characters')
    stream = None
    try:
        if args.decoded_jsonl is not None and checked_path(args.output) == checked_path(args.decoded_jsonl):
            raise AnalysisError('Summary and decoded export require different new paths')
        if args.decoded_jsonl is not None:
            stream = output_file(args.decoded_jsonl, args.trace)
        def emit(item):
            stream.write(json.dumps(item, allow_nan=False, separators=(',', ':')) + '\n')
        result = analyze(args.trace, args.run_id, emit if stream else None)
        if stream:
            stream.close()
            stream = None
        with output_file(args.output, args.trace) as output:
            json.dump(result, output, indent=2, allow_nan=False)
            output.write('\n')
        print(json.dumps({'status': result['status'], 'output': str(args.output),
                          'motion_authorized': False, 'gate0': 'NOT_YET_VERIFIED', 'gate1': 'NOT_YET_VERIFIED'}))
        return 0 if result['status'] == 'TRACE_COMPLETE' else 2
    except (AnalysisError, OSError, ValueError) as error:
        print('Temporal trace analysis failed: ' + str(error), file=sys.stderr)
        return 3
    finally:
        if stream is not None:
            stream.close()


if __name__ == '__main__':
    raise SystemExit(main())
