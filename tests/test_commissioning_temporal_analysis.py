"""Synthetic archive tests only. No host evidence, ROS, Docker or motion."""

import contextlib
import hashlib
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools/auto_tuning'))
import analyze_commissioning_temporal as analysis


RUN = 'a' * 32


class TemporalArchiveTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.base = Path(self.temporary.name)
        self.evidence = self.base / 'synthetic_archive'
        self.evidence.mkdir()
        self.write('manifest.json', {'run_id': RUN, 'source': {'commit': 'b' * 40},
                                     'image_id': 'synthetic-image-not-host-evidence'})
        self.config = {'event': 'CONFIGURATION', 'run_id': RUN}
        self.command = {'event': 'COMMAND', 'run_id': RUN, 'monotonic_s': 100.,
                        'published': True, 'plugin_linear_x_mps': .03,
                        'plugin_angular_z_rad': 0., 'state': 'ARMED'}
        self.fault = {'event': 'CLOCK_SYNC', 'monotonic_s': 100.61, 'state': 'FAULT',
                      'fault': 'SENSOR_STAMP_OUTSIDE_CLOCK_WINDOW', 'motion_committed': True,
                      'clock_s': 22.617738, 'odom_stamp_s': 22.731060, 'joint_stamp_s': 22.731060,
                      'clock_callback_monotonic_s': 100.52,
                      'odom_callback_monotonic_s': 100.60, 'joint_callback_monotonic_s': 100.605}
        self.events([self.config, self.command, self.fault])

    def write(self, relative, record):
        path = self.evidence / relative
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(record) + '\n')
        return path

    def events(self, records):
        path = self.evidence / 'adapter/adapter_events.jsonl'
        path.parent.mkdir(exist_ok=True)
        path.write_text(''.join(json.dumps(item) + '\n' for item in records))
        return path

    def report(self):
        return analysis.analyze(self.evidence, RUN)

    def test_counts_effective_times_and_deltas_are_descriptive(self):
        self.events([self.config, {**self.command, 'published': False}, self.command,
                     {**self.command, 'monotonic_s': 100.1, 'plugin_linear_x_mps': 0},
                     {**self.command, 'monotonic_s': 100.2, 'plugin_linear_x_mps': .04}, self.fault])
        result = self.report()
        counts = result['adapter_commands']
        self.assertEqual(counts['complete_logged_received'], 4)
        self.assertEqual(counts['complete_logged_published'], 3)
        self.assertEqual(counts['complete_logged_effective_nonzero'], 2)
        self.assertEqual(counts['first_effective']['monotonic_s'], 100.)
        self.assertEqual(counts['last_effective']['monotonic_s'], 100.2)
        self.assertAlmostEqual(result['first_effective_to_first_fault_record_s'], .61)
        self.assertAlmostEqual(result['latest_adapter_snapshot']['clock_minus_odom_s'], -.113322)
        self.assertFalse(result['controlled_movement_demonstrated'])
        self.assertFalse(result['dynamic_validation_complete'])
        self.assertFalse(result['motion_authorized'])

    def test_fault_file_order_not_sorted_by_earlier_state_loop_time(self):
        self.events([self.config, self.command, self.fault,
                     {'event': 'STATE', 'state': 'FAULT', 'monotonic_s': 100.605,
                      'reason': self.fault['fault']}])
        self.assertEqual(self.report()['first_recorded_adapter_fault']['event'], 'CLOCK_SYNC')

    def test_final_snapshot_can_change_after_fault_without_erasing_first_record(self):
        self.write('adapter/adapter_heartbeat.json', {**self.fault, 'run_id': RUN,
                   'monotonic_s': 100.62, 'clock_s': 22.74, 'command_count': 1})
        result = self.report()
        self.assertLess(result['first_recorded_adapter_fault']['snapshot']['clock_minus_odom_s'], -.1)
        self.assertGreater(result['latest_adapter_snapshot']['clock_minus_odom_s'], 0)

    def test_stale_heartbeat_does_not_replace_terminal_event_snapshot(self):
        self.write('adapter/adapter_heartbeat.json', {**self.fault, 'run_id': RUN,
                   'monotonic_s': 100.5, 'state': 'ARMED', 'fault': '',
                   'clock_s': 22.60, 'odom_stamp_s': 22.60, 'joint_stamp_s': 22.60,
                   'command_count': 1})
        result = self.report()
        self.assertEqual(result['adapter_heartbeat_snapshot']['state'], 'ARMED')
        self.assertEqual(result['last_logged_adapter_event_snapshot']['state'], 'FAULT')
        self.assertEqual(result['latest_adapter_snapshot']['state'], 'FAULT')
        self.assertAlmostEqual(result['latest_adapter_snapshot']['clock_minus_odom_s'], -.113322)

    def test_heartbeat_missing_time_preserved_without_inventing_snapshot_order(self):
        self.write('adapter/adapter_heartbeat.json', {'run_id': RUN, 'command_count': 1,
                   'state': 'ARMED', 'clock_s': 22.6})
        result = self.report()
        self.assertEqual(result['adapter_heartbeat_snapshot']['state'], 'ARMED')
        self.assertEqual(result['last_logged_adapter_event_snapshot']['state'], 'FAULT')
        self.assertIsNone(result['latest_adapter_snapshot'])
        self.assertTrue(any(item['reason'] == 'MISSING_HEARTBEAT_TIME_SNAPSHOT_ORDER_UNDETERMINED'
                            for item in result['archive_issues']))

    def test_equal_snapshot_record_times_are_not_arbitrarily_ordered(self):
        self.write('adapter/adapter_heartbeat.json', {**self.fault, 'run_id': RUN,
                   'clock_s': 22.74, 'command_count': 1})
        result = self.report()
        self.assertIsNone(result['latest_adapter_snapshot'])
        self.assertTrue(any(item['reason'] == 'EQUAL_RECORD_TIMES_SNAPSHOT_ORDER_UNDETERMINED'
                            for item in result['archive_issues']))

    def test_nonzero_after_fault_is_flagged_even_with_earlier_valid_actuation(self):
        self.events([self.config, self.command, self.fault,
                     {**self.command, 'monotonic_s': 100.62}])
        result = self.report()
        self.assertEqual(len(result['effective_nonzero_logged_after_fault_record']), 1)
        self.assertTrue(any(item['reason'] == 'NONZERO_PUBLICATION_LOGGED_AFTER_FAULT_RECORD' for item in result['archive_issues']))

    def test_contradictory_nonzero_publication_in_fault_record_itself_is_flagged(self):
        self.events([self.config, {**self.command, 'state': 'FAULT', 'reason': 'SYNTHETIC_CONTRADICTION'}])
        result = self.report()
        contradictory = result['effective_nonzero_logged_after_fault_record']
        self.assertEqual(len(contradictory), 1)
        self.assertEqual(contradictory[0]['event_line'], result['first_recorded_adapter_fault']['event_line'])

    def test_fault_without_record_time_refused(self):
        self.fault.pop('monotonic_s')
        self.events([self.config, self.command, self.fault])
        with self.assertRaises(analysis.AnalysisError):
            self.report()

    def test_missing_files_reported_and_no_zero_fabricated_for_absent_log(self):
        (self.evidence / 'adapter/adapter_events.jsonl').unlink()
        result = self.report()
        self.assertIsNone(result['adapter_commands']['complete_logged_received'])
        self.assertIsNone(result['observer_complete_logged_records'])
        self.assertFalse(result['archive_complete_for_selected_files'])
        self.assertIn({'file': 'adapter/adapter_events.jsonl', 'reason': 'MISSING'}, result['archive_issues'])

    def test_input_sha256_and_no_input_changes(self):
        path = self.evidence / 'adapter/adapter_events.jsonl'
        before = path.read_bytes()
        record = next(item for item in self.report()['inputs'] if item['file'] == 'adapter/adapter_events.jsonl')
        self.assertEqual(record['sha256'], hashlib.sha256(before).hexdigest())
        self.assertEqual(path.read_bytes(), before)

    def test_torn_last_line_is_excluded_and_reported(self):
        path = self.events([self.config, self.command])
        with path.open('a') as stream:
            stream.write('{"event":')
        result = self.report()
        self.assertEqual(result['adapter_commands']['complete_logged_received'], 1)
        self.assertTrue(any(item['reason'] == 'UNTERMINATED_FINAL_RECORD_EXCLUDED' for item in result['archive_issues']))

    def test_unterminated_valid_json_is_also_excluded(self):
        path = self.events([self.config])
        with path.open('a') as stream:
            stream.write(json.dumps(self.command))
        self.assertEqual(self.report()['adapter_commands']['complete_logged_received'], 0)

    def test_malformed_middle_and_newline_terminated_records_refused(self):
        for invalid in ('{bad}\n', '\n', '[]\n', '{"event":"X","event":"Y"}\n'):
            with self.subTest(invalid=invalid):
                path = self.events([self.config])
                with path.open('a') as stream:
                    stream.write(invalid)
                with self.assertRaises(analysis.AnalysisError):
                    self.report()

    def test_nonfinite_and_numeric_overflow_json_refused(self):
        for value in ('NaN', 'Infinity', '1e999'):
            with self.subTest(value=value):
                path = self.events([self.config])
                with path.open('a') as stream:
                    stream.write('{"event":"X","value":' + value + '}\n')
                with self.assertRaises(analysis.AnalysisError):
                    self.report()

    def test_manifest_and_per_record_identity_mismatch_refused(self):
        for relative, record in (('manifest.json', {'run_id': 'c' * 32}),
                                 ('source/source_heartbeat.json', {'run_id': 'c' * 32})):
            with self.subTest(relative=relative):
                path = self.evidence / relative
                previous = path.read_bytes() if path.exists() else None
                self.write(relative, record)
                with self.assertRaises(analysis.AnalysisError):
                    self.report()
                path.unlink() if previous is None else path.write_bytes(previous)
        self.events([self.config, {**self.command, 'run_id': 'c' * 32}])
        with self.assertRaises(analysis.AnalysisError):
            self.report()

    def test_missing_manifest_refused(self):
        (self.evidence / 'manifest.json').unlink()
        with self.assertRaises(analysis.AnalysisError):
            self.report()

    def test_missing_or_duplicate_configuration_refused(self):
        for records in ([self.command], [self.config, self.config]):
            with self.subTest(records=records):
                self.events(records)
                with self.assertRaises(analysis.AnalysisError):
                    self.report()

    def test_boolean_numbers_and_nonboolean_published_refused(self):
        for changes in ({'monotonic_s': True}, {'published': 1}, {'plugin_linear_x_mps': '0.3'}):
            with self.subTest(changes=changes):
                self.events([self.config, {**self.command, **changes}])
                with self.assertRaises(analysis.AnalysisError):
                    self.report()

    def test_command_time_regression_refused(self):
        self.events([self.config, self.command, {**self.command, 'monotonic_s': 99.}])
        with self.assertRaises(analysis.AnalysisError):
            self.report()

    def test_heartbeat_log_count_discrepancy_is_incomplete(self):
        self.write('adapter/adapter_heartbeat.json', {'run_id': RUN, 'command_count': 2})
        result = self.report()
        self.assertTrue(any(item['reason'] == 'HEARTBEAT_AND_LOG_COMMAND_COUNTS_DIFFER' for item in result['archive_issues']))

    def test_symlink_input_and_directory_refused(self):
        link = self.base / 'archive_link'
        link.symlink_to(self.evidence, target_is_directory=True)
        with self.assertRaises(analysis.AnalysisError):
            analysis.analyze(link, RUN)
        original = self.evidence / 'manifest.json'
        outside = self.base / 'copied_manifest.json'
        outside.write_bytes(original.read_bytes())
        original.unlink()
        original.symlink_to(outside)
        with self.assertRaises(analysis.AnalysisError):
            self.report()

    def test_output_inside_evidence_and_existing_output_refused(self):
        report = self.report()
        with self.assertRaises(analysis.AnalysisError):
            analysis.write_report(report, self.evidence / 'new.json', self.evidence)
        output = self.base / 'report.json'
        output.write_text('preserve')
        with self.assertRaises(FileExistsError):
            analysis.write_report(report, output, self.evidence)
        self.assertEqual(output.read_text(), 'preserve')

    def test_dangling_output_symlink_refused(self):
        output = self.base / 'report.json'
        output.symlink_to(self.base / 'absent.json')
        with self.assertRaises(analysis.AnalysisError):
            analysis.write_report(self.report(), output, self.evidence)

    def test_source_and_observer_schema_and_identity(self):
        self.write('source/source_commands.jsonl', {'run_id': RUN, 'monotonic_s': 100.,
                   'requested_speed_mps': .03, 'requested_yaw_rate_rps': 0.})
        self.write('observer/telemetry_raw.jsonl', {'run_id': RUN, 'kind': 'odometry',
                   'received_at': 100.1, 'stamp_s': None, 'valid': False})
        result = self.report()
        self.assertEqual(result['source_complete_logged_records'], 1)
        self.assertEqual(result['observer_complete_logged_records'], 1)
        self.write('observer/telemetry_raw.jsonl', {'run_id': 'c' * 32, 'kind': 'clock', 'received_at': 1.})
        with self.assertRaises(analysis.AnalysisError):
            self.report()

    def test_cli_writes_private_new_report_and_refuses_invalid_archive(self):
        output = self.base / 'report.json'
        args = ['--evidence-dir', str(self.evidence), '--run-id', RUN, '--output', str(output)]
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            self.assertEqual(analysis.main(args), 0)
            self.assertEqual(analysis.main(args), 2)
            self.assertEqual(analysis.main([*args[:-1], str(self.base / 'no_report.json'), '--run-id', 'wrong']), 2)
        self.assertEqual(output.stat().st_mode & 0o777, 0o600)
        self.assertFalse((self.base / 'no_report.json').exists())


if __name__ == '__main__':
    unittest.main()
