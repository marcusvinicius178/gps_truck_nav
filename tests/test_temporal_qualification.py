"""Exercise paired read-only qualification with saved synthetic evidence and real trace decoding."""

import copy
import json
from pathlib import Path
import shutil
import sys
import unittest
import zlib

import test_commissioning_r1_evidence as r1_fixtures
import test_temporal_trace_analysis as wire

TOOLS = Path(__file__).resolve().parents[1] / 'tools/auto_tuning'
sys.path.insert(0, str(TOOLS))
import analyze_temporal_trace as decoder
import check_temporal_qualification as qualification
import commissioning_supervision as safety


BOOT = '12345678-1234-1234-1234-123456789abc'


def read(path):
    return json.loads(path.read_text())


def write(path, value):
    path.write_text(json.dumps(value))


def shift_case(directory, shift):
    """Move all host monotonic instants together, keeping the saved deadlines valid."""
    def shifted(record):
        return {key: shifted(value) if isinstance(value, dict)
                else value + shift if key.endswith('_monotonic_s') else value
                for key, value in record.items()}
    for name in ('manifest.json', 'commissioning_report.json', 'session_summary.json'):
        path = directory / name
        if path.exists():
            write(path, shifted(read(path)))


def save_trace(directory, manifest, normal):
    header = bytearray(wire.make_header())
    plan = manifest['deadline_plan']
    epoch = plan['started_monotonic_s']
    wire.write_number(header, 32, 'q', round((epoch + 20) * 1e9))
    header[48:80] = manifest['run_id'].encode()
    header[80:120] = manifest['source']['commit'].encode()
    header[120:184] = manifest['image_id'].removeprefix('sha256:').encode()
    header[184:220] = BOOT.encode()
    wire.write_number(header, 228, 'I', 7)
    wire.write_number(header, 504, 'I', zlib.crc32(header[:504]))
    records = []
    for generation, second in enumerate((54, 110, 156), 1):
        for topic in (1, 2, 3):
            start = round((epoch + second) * 1e9) + topic * 100_000
            end = start + 20_000
            common = dict(kind=1, origin=1, callback=(generation - 1) * 3 + topic, topic=topic,
                          cycle=generation, topic_seq=generation, sec=second, nsec=topic)
            records.append(wire.make_record(len(records) + 1, phase=1, mono=start, flags=3, **common))
            records.append(wire.make_record(len(records) + 1, phase=2, mono=end, flags=6147,
                                            begin=start, end=end, **common))
    if normal:
        cutoff = round((plan['planned_completion_monotonic_s'] - 2) * 1e9)
        records.append(wire.make_record(len(records) + 1, kind=10, origin=22, mono=cutoff,
                                        reason='PLANNED_CAPTURE_END'))
        records.append(wire.make_footer(len(records), len(records)))
    # A contained drill can leave an intact prefix without a footer.
    (directory / 'adapter').mkdir(exist_ok=True)
    path = directory / 'adapter/temporal_trace.bin'
    path.write_bytes(bytes(header) + bytes(decoder.RECORD_BYTES) + b''.join(records))
    return decoder.analyze(path, manifest['run_id'])


def save_sample(directory, case, manifest):
    start = manifest['deadline_plan']['planned_completion_monotonic_s'] - 120
    end = start + 100
    events = []
    for index in range(1600):
        now = start + index / 16
        events.append({'seq': index + 1, 'producer_monotonic_s': now,
                       'sample_begin_monotonic_s': now, 'sample_end_monotonic_s': now + .001})
    subset = ('run_id', 'container_id', 'image_id', 'source', 'model_sha256', 'protocol_sha256')
    report = {field: manifest[field] for field in subset}
    report.update(status='SAMPLING_COMPLETE', case=case, errors=[], boot_id=BOOT,
                  trace_enabled=case == 'prepare-normal', planned_start_monotonic_s=start,
                  planned_end_monotonic_s=end, started_monotonic_s=start, finished_monotonic_s=end,
                  last_sample_monotonic_s=end - .01, window_edges_covered=True, sequence_gaps=[],
                  heartbeat_sequence_complete_in_observed_window=True, events=events,
                  max_heartbeat_gap_s=1 / 16, peak_summed_rss_bytes=100_000_000, sample_period_s=.01,
                  adapter_namespace_pid=4242, processes={'gzserver': 65, 'commissioning_adapter': 77},
                  process_start_ticks={'gzserver': 1531, 'commissioning_adapter': 1872},
                  docker_stats_exit=-15, cpu_mean_percent=57., cpu_sample_count=50)
    directory.mkdir(exist_ok=True)
    write(directory / 'sampling.json', report)
    (directory / 'docker-stats.stderr').write_bytes(b'')
    with (directory / 'docker-stats.jsonl').open('w') as stream:
        for i in range(50):
            row = {'container_id': manifest['container_id'], 'cpu_percent': 57.,
                   'monotonic_s': start + 2 * i + .5}
            stream.write(json.dumps(row) + '\n')
    return report


class QualificationTests(unittest.TestCase):
    def setUp(self):
        fixture = r1_fixtures.R1EvidenceTests()
        self.addCleanup(fixture.doCleanups)
        fixture.setUp()
        self.root = fixture.root
        self.analysis = self.root / 'analysis'
        normal = self.root / 'prepare-normal'
        baseline = self.root / 'baseline-normal'
        shutil.copytree(normal, baseline)
        # Give the independent baseline its own run and container everywhere,
        # including nested telemetry file hashes checked by the real R1 path.
        old = read(normal / 'manifest.json')
        for path in baseline.rglob('*.json'):
            raw = path.read_text()
            for key, new in (('run_id', 'b' * 32), ('container_id', 'b' * 64)):
                raw = raw.replace(json.dumps(old[key]), json.dumps(new))
            path.write_text(raw)
        manifest = read(baseline / 'manifest.json')
        confirmation = safety.telemetry_confirmation(baseline, manifest, 0, False)
        for name in ('session_summary', 'commissioning_report'):
            path = baseline / (name + '.json')
            record = read(path)
            record['telemetry_finalization'] = confirmation
            write(path, record)
        self.sample = {}
        cases = ('baseline-normal', 'prepare-normal', 'prepare-adapter', 'prepare-session')
        for i, case in enumerate(cases):
            directory = self.root / case
            path = directory / 'manifest.json'
            shift_case(directory, 200. * i)
            manifest = read(path)
            if case != 'baseline-normal':
                manifest['temporal_trace_enabled'] = True
                write(path, manifest)
                report_path = directory / 'commissioning_report.json'
                write(report_path, {**read(report_path), 'temporal_trace_enabled': True})
                summary = save_trace(directory, manifest, case == 'prepare-normal')
                if case == 'prepare-normal':
                    self.summary = summary
                    timing = read(directory / 'session_summary.json')['completion_timing']
                    self.plant_stop = timing['plant_stop_requested_monotonic_s']
            if case.endswith('-normal'):
                self.sample[case] = save_sample(self.root / (case + '-metrics'), case, manifest)
        self.manifest = read(normal / 'manifest.json')
        self.on = self.sample['prepare-normal']

    def check(self):
        return qualification.check(self.root, self.analysis)

    def test_complete_normal_and_truncated_drills_pass_without_authorizing_movement(self):
        result = self.check()
        self.assertEqual(result['status'], 'SCREENING_PASSED')
        self.assertFalse(result['movement_authorized'])
        self.assertEqual(result['traces']['prepare-adapter']['status'], 'TRACE_INCOMPLETE')
        self.assertEqual(result['traces']['prepare-session']['status'], 'TRACE_INCOMPLETE')

    def test_known_hole_inside_drill_is_not_an_intact_prefix(self):
        path = self.root / 'prepare-adapter/adapter/temporal_trace.bin'
        data = path.read_bytes()
        offset = decoder.STREAM_OFFSET
        # Remove a complete callback pair while leaving the next two frames and CRCs intact.
        path.write_bytes(data[:offset] + data[offset + 2 * decoder.RECORD_BYTES:])
        with self.assertRaisesRegex(ValueError, 'truncated suffix'):
            self.check()

    def test_missing_baseline_x11_revocation_blocks_the_paired_result(self):
        path = self.root / 'baseline-normal/display_cleanup.json'
        write(path, {**read(path), 'authorization_revoked': False})
        with self.assertRaises(ValueError):
            self.check()

    def test_baseline_shutdown_must_precede_on_start_even_if_sampling_windows_do_not_overlap(self):
        # Normal OFF now completes at 300.40; normal ON starts at 300.00.
        # The valid 100-second sampling windows are still disjoint.
        case = 'baseline-normal'
        directory = self.root / case
        shift_case(directory, 25.)
        save_sample(self.root / (case + '-metrics'), case, read(directory / 'manifest.json'))
        self.assertEqual(qualification.r1.check(self.root, include_baseline=True)['status'],
                         'R1_READ_ONLY_VALIDATED')
        with self.assertRaises(ValueError):
            self.check()

    def test_previous_analysis_is_preserved_and_never_used_as_input(self):
        self.analysis.mkdir()
        path = self.analysis / 'prepare-normal.json'
        write(path, self.summary)
        before = path.read_bytes()
        with self.assertRaises((ValueError, FileExistsError)):
            self.check()
        self.assertEqual(path.read_bytes(), before)

    def test_archived_normal_trace_requires_its_own_footer(self):
        binary = self.root / 'prepare-normal/adapter/temporal_trace.bin'
        binary.write_bytes(binary.read_bytes()[:-decoder.RECORD_BYTES])
        write(self.root / 'stale-complete-summary.json', self.summary)
        with self.assertRaises(ValueError):
            self.check()

    def test_mismatched_adapter_process_cannot_certify_trace_window(self):
        sample = {**self.on, 'adapter_namespace_pid': self.on['adapter_namespace_pid'] + 1}
        write(self.root / 'prepare-normal-metrics/sampling.json', sample)
        with self.assertRaises(ValueError):
            self.check()

    def test_cutoff_window_and_plant_stop_are_distinct_boundaries(self):
        end_ns = self.summary['planned_capture_end_monotonic_ns']
        sample_start = round(self.on['planned_start_monotonic_s'] * 1e9)
        sample_end = round(self.on['planned_end_monotonic_s'] * 1e9)
        for change in (
                {'planned_capture_end_monotonic_ns': None},
                {'planned_capture_end_monotonic_ns': sample_end},
                {'planned_capture_end_monotonic_ns': end_ns - 1},
                {'planned_capture_end_monotonic_ns': round(self.plant_stop * 1e9) + 1},
                {'header': {**self.summary['header'], 'capture_started_monotonic_ns': sample_start + 1}},
                {'header': {**self.summary['header'], 'host_boot_id': 'different-boot'}}):
            with self.subTest(change=change), self.assertRaises(ValueError):
                qualification.check_trace_window({**self.summary, **change}, self.manifest, self.on, self.plant_stop)

    def test_normal_capture_requires_clean_close_known_zero_loss_and_no_fault(self):
        for field, value in (('status', 'TRACE_INCOMPLETE'), ('clean_close', False),
                             ('total_loss_known', False), ('records_dropped_reported', 1),
                             ('first_fault_absence_proven_in_capture', False)):
            with self.subTest(field=field), self.assertRaises(ValueError):
                qualification.check_trace_window({**self.summary, field: value}, self.manifest, self.on, self.plant_stop)

    def test_all_three_sensor_topics_must_be_observed(self):
        for topic in ('/clock', '/odom', '/joint_states'):
            summary = copy.deepcopy(self.summary)
            del summary['callback_cadence'][topic]
            with self.subTest(topic=topic), self.assertRaises(ValueError):
                qualification.check_trace_window(summary, self.manifest, self.on, self.plant_stop)

    def test_every_limit_is_inclusive_and_each_excess_fails(self):
        off = self.sample['baseline-normal']
        on = {**self.on, 'cpu_mean_percent': off['cpu_mean_percent'] + 5,
              'peak_summed_rss_bytes': off['peak_summed_rss_bytes'] + 32 * 2**20,
              'max_heartbeat_gap_s': off['max_heartbeat_gap_s'] + .01}
        callback = {'p99': 1_000_000, 'max': 10_000_000}
        at_limits = qualification.compare_metrics(off, on, callback)
        self.assertEqual(len(at_limits), 5)
        self.assertTrue(all(row['passed'] and row['value'] == row['limit'] for row in at_limits))
        for field, excess in (('cpu_mean_percent', .01), ('peak_summed_rss_bytes', 1),
                              ('max_heartbeat_gap_s', 1e-9), ('p99', 1), ('max', 1)):
            changed_on, changed_callback = on.copy(), callback.copy()
            target = changed_on if field in on else changed_callback
            target[field] += excess
            with self.subTest(field=field):
                rows = qualification.compare_metrics(off, changed_on, changed_callback)
                self.assertEqual(sum(not row['passed'] for row in rows), 1)
