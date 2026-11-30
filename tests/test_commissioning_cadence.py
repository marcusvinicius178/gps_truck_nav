"""Synthetic cadence/archive regressions; no host, ROS, DDS or container calls."""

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
import audit_commissioning_cadence as cadence


RUN = 'a' * 32
COMMIT = 'b' * 40
IMAGE = 'sha256:' + 'c' * 64


def raw(kind, stamp, receipt, **extra):
    return {'kind': kind, 'run_id': RUN, 'received_at': receipt,
            'sim_seconds' if kind == 'clock' else 'stamp_s': stamp, **extra}


class CadenceMathTests(unittest.TestCase):
    def test_cadence_keeps_simulation_and_monotonic_domains_separate(self):
        rows = [raw('clock', 1., 100.), raw('clock', 1.1, 100.2), raw('clock', 1.2, 100.4)]
        result = cadence.cadence(rows, 'sim_seconds', 'received_at')
        self.assertAlmostEqual(result['simulation']['rate_hz'], 10.)
        self.assertAlmostEqual(result['callback_or_source_monotonic']['rate_hz'], 5.)
        self.assertAlmostEqual(result['endpoint_sim_to_monotonic_ratio'], .5)

    def test_interval_quantiles_use_documented_interpolation(self):
        result = cadence.distribution([1, 2, 3, 4, 5])
        self.assertEqual(result['median'], 3)
        self.assertAlmostEqual(result['p05'], 1.2)
        self.assertAlmostEqual(result['p95'], 4.8)

    def test_duplicate_stamp_does_not_count_as_temporal_progress(self):
        rows = [raw('stamped_reference', 1., 100.), raw('stamped_reference', 1., 100.05),
                raw('stamped_reference', 1.1, 100.1)]
        result = cadence.cadence(rows, 'stamp_s', 'received_at')
        self.assertEqual(result['simulation']['zero_intervals'], 1)
        self.assertEqual(result['distinct_stamp_count'], 2)
        self.assertAlmostEqual(result['simulation']['rate_hz'], 20.)
        self.assertAlmostEqual(result['distinct_stamp_rate_hz'], 10.)

    def test_forward_matching_never_borrows_a_future_clock(self):
        rows = [raw('odometry', .9, 99.), raw('clock', 1., 100.),
                raw('odometry', 1.15, 100.1), raw('clock', 1.15, 100.2),
                raw('odometry', 1.16, 100.3)]
        result = cadence.forward_mismatch(rows, 'odometry', 100.2)
        self.assertEqual(result['sensor_samples_before_first_logged_clock'], 1)
        self.assertEqual(result['all']['paired_samples'], 2)
        self.assertEqual(result['all']['future_over_100ms'], 1)
        self.assertEqual(result['before_first_adapter_effective_monotonic']['paired_samples'], 1)
        self.assertEqual(result['before_first_adapter_effective_monotonic']['future_over_100ms'], 1)

    def test_exact_100ms_boundary_uses_nanosecond_representation_without_tolerance(self):
        rows = [raw('clock', 1., 100.), raw('odometry', 1.1, 100.01),
                raw('odometry', 1.100000001, 100.02)]
        self.assertEqual(cadence.forward_mismatch(rows, 'odometry', None)['all']['future_over_100ms'], 1)

    def test_invalid_or_missing_stamp_cannot_create_a_pair(self):
        for stamp in (None, True, float('nan'), -1., 1e308, 10 ** 1000):
            with self.subTest(stamp=stamp), self.assertRaises(cadence.AuditError):
                cadence.forward_mismatch([raw('clock', 1., 1.), raw('odometry', stamp, 1.1)], 'odometry', None)

    def test_conflicting_duplicate_reference_values_are_not_silently_deduplicated(self):
        values = [raw('stamped_reference', 1., 100., requested_speed_mps=.03, requested_yaw_rate_rps=0., valid=True),
                  raw('stamped_reference', 1., 100.05, requested_speed_mps=.03, requested_yaw_rate_rps=0., valid=False),
                  raw('stamped_reference', 1., 100.1, requested_speed_mps=.04, requested_yaw_rate_rps=0., valid=False)]
        result = cadence.duplicate_references(values, 'stamp_s')
        self.assertEqual(result['duplicate_occurrences'], 2)
        self.assertEqual(result['duplicate_same_value_occurrences'], 1)
        self.assertEqual(result['duplicate_conflicting_value_occurrences'], 1)
        self.assertEqual(result['duplicate_occurrences_marked_invalid'], 2)

    def test_source_null_initial_stamp_reported_without_fabrication(self):
        rows = [{'sim_seconds': None, 'monotonic_s': 1.}, {'sim_seconds': .1, 'monotonic_s': 1.05}]
        result = cadence.cadence(rows, 'sim_seconds', 'monotonic_s')
        self.assertEqual(result['missing_sim_stamps'], 1)
        self.assertIsNone(result['simulation']['rate_hz'])


class CadenceArchiveTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.base = Path(self.temporary.name)
        self.archive = self.base / 'synthetic_archive'
        self.archive.mkdir()
        self.write('trial/manifest.json', {'run_id': RUN, 'source': {'commit': COMMIT}, 'image_id': IMAGE,
                   'authorization_id': 'PRIVATE_AUTHORIZATION_SENTINEL', 'container_id': 'PRIVATE_CONTAINER_SENTINEL'})
        self.commands = [{'event': 'CONFIGURATION', 'run_id': RUN},
                         {'event': 'COMMAND', 'run_id': RUN, 'published': True, 'monotonic_s': 100.1,
                          'plugin_linear_x_mps': .03, 'plugin_angular_z_rad': 0.},
                         {'event': 'CLOCK_SYNC', 'state': 'FAULT', 'fault': 'SENSOR_STAMP_OUTSIDE_CLOCK_WINDOW',
                          'monotonic_s': 100.3, 'clock_s': 1., 'odom_stamp_s': 1.15, 'joint_stamp_s': 1.15}]
        self.write('trial/adapter/adapter_events.jsonl', self.commands)
        reference = {'requested_speed_mps': .03, 'requested_yaw_rate_rps': 0.}
        self.rows = [raw('clock', 1., 100.), raw('odometry', 1.15, 100.2),
                     raw('joint_states', 1.15, 100.21), raw('clock', 1.16, 100.4),
                     raw('stamped_reference', 1., 100.11, valid=True, **reference),
                     raw('stamped_reference', 1., 100.16, valid=False, **reference)]
        self.write('trial/observer/telemetry_raw.jsonl', self.rows)
        self.sources = [{'run_id': RUN, 'sim_seconds': 1., 'monotonic_s': 100.1, **reference},
                        {'run_id': RUN, 'sim_seconds': 1., 'monotonic_s': 100.15, **reference}]
        self.write('trial/source/source_commands.jsonl', self.sources)

    def write(self, name, data):
        path = self.archive / name
        path.parent.mkdir(parents=True, exist_ok=True)
        if name.endswith('.jsonl'):
            text = ''.join(json.dumps(record) + '\n' for record in data)
        elif name.endswith('.json'):
            text = json.dumps(data) + '\n'
        else:
            text = data
        path.write_text(text)
        return path

    def report(self):
        return cadence.audit(self.archive, RUN)

    def test_inventory_reads_hashes_all_files_and_retains_no_private_values(self):
        path = self.write('trial/unused.log', 'PRIVATE_LOG_SENTINEL\n')
        result = self.report()
        entry = next(item for item in result['inventory']['files'] if item['file'] == 'trial/unused.log')
        self.assertEqual(entry['sha256'], hashlib.sha256(path.read_bytes()).hexdigest())
        self.assertEqual(result['inventory']['file_count'], 5)
        rendered = json.dumps(result)
        for value in ('PRIVATE_AUTHORIZATION_SENTINEL', 'PRIVATE_CONTAINER_SENTINEL', 'PRIVATE_LOG_SENTINEL'):
            self.assertNotIn(value, rendered)

    def test_next_clock_is_from_observer_after_fault_record(self):
        result = self.report()
        self.assertEqual(result['terminal']['next_observer_clock_s'], 1.16)
        self.assertAlmostEqual(result['terminal']['next_observer_clock_after_fault_record_s'], .1)
        self.assertFalse(result['terminal']['fault_latch_instant_known'])

    def test_reference_source_occurrence_matching_reports_ambiguity(self):
        result = self.report()['reference_source_correspondence']
        self.assertEqual(result['reference_records_by_number_of_matching_source_records'], {'2': 2})
        self.assertEqual(result['unmatched_reference_records'], 0)
        self.assertFalse(result['unique_message_identity_proven'])

    def test_missing_summaries_remain_missing_and_flags_never_validate(self):
        result = self.report()
        self.assertEqual(len(result['inventory']['missing_expected_summaries']), 2)
        for field in ('controlled_movement_demonstrated', 'dynamic_validation_complete', 'motion_authorized',
                      'root_cause_component_established'):
            self.assertFalse(result[field])

    def test_supplied_inventory_hashes_are_checked(self):
        path = self.archive / 'trial/manifest.json'
        item = {'file': 'trial/manifest.json', 'bytes': path.stat().st_size,
                'sha256': hashlib.sha256(path.read_bytes()).hexdigest()}
        self.write('analysis/evidence_inventory.json', {'run_id': RUN, 'included': [item], 'missing': []})
        self.assertEqual(self.report()['inventory']['supplied_inventory_verified_entries'], 1)
        item['sha256'] = '0' * 64
        self.write('analysis/evidence_inventory.json', {'run_id': RUN, 'included': [item]})
        with self.assertRaises(cadence.AuditError):
            self.report()

    def test_cross_run_raw_records_are_refused(self):
        self.rows[1]['run_id'] = 'd' * 32
        self.write('trial/observer/telemetry_raw.jsonl', self.rows)
        with self.assertRaises(cadence.AuditError):
            self.report()

    def test_build_run_can_differ_but_source_and_image_must_match(self):
        self.write('build/status.json', {'run_id': 'd' * 32, 'source': {'commit': COMMIT}, 'image_id': IMAGE})
        self.assertEqual(self.report()['identity']['image_identity_files_compared'], 2)
        self.write('build/status.json', {'run_id': 'd' * 32, 'source': {'commit': 'e' * 40}, 'image_id': IMAGE})
        with self.assertRaises(cadence.AuditError):
            self.report()

    def test_same_commit_with_different_source_input_hashes_is_refused(self):
        self.write('build/source_manifest.json', {'commit': COMMIT, 'input_sha256': {'file': '0' * 64}})
        with self.assertRaises(cadence.AuditError):
            self.report()

    def test_model_identity_disagreement_is_refused(self):
        path = self.archive / 'trial/manifest.json'
        manifest = json.loads(path.read_text())
        manifest['model_sha256'] = 'd' * 64
        self.write('trial/manifest.json', manifest)
        self.write('trial/adapter_parameters.json', {'model_sha256': 'e' * 64})
        with self.assertRaises(cadence.AuditError):
            self.report()

    def test_wrong_json_object_shape_is_refused_cleanly(self):
        for name in ('trial/manifest.json', 'build/status.json', 'trial/observer/telemetry_summary.json'):
            with self.subTest(name=name):
                path = self.archive / name
                previous = path.read_bytes() if path.exists() else None
                self.write(name, [])
                with self.assertRaises(cadence.AuditError):
                    self.report()
                path.unlink() if previous is None else path.write_bytes(previous)

    def test_initial_source_without_sim_stamp_still_requires_numeric_commands(self):
        for field, value in (('requested_speed_mps', 'bad'), ('requested_yaw_rate_rps', True)):
            with self.subTest(field=field):
                bad = {'run_id': RUN, 'sim_seconds': None, 'monotonic_s': 100.,
                       'requested_speed_mps': 0., 'requested_yaw_rate_rps': 0., field: value}
                self.write('trial/source/source_commands.jsonl', [bad, *self.sources])
                with self.assertRaises(cadence.AuditError):
                    self.report()

    def test_symlinks_and_truncated_jsonl_are_refused(self):
        link = self.archive / 'outside.log'
        external = self.base / 'external.log'
        external.write_text('external')
        link.symlink_to(external)
        with self.assertRaises(cadence.AuditError):
            self.report()
        link.unlink()
        path = self.archive / 'trial/source/source_commands.jsonl'
        path.write_text(path.read_text().rstrip('\n'))
        with self.assertRaises(cadence.AuditError):
            self.report()

    def test_duplicate_json_keys_and_nonfinite_values_are_refused(self):
        for text in ('{"a":1,"a":2}\n', '{"a":NaN}\n', '{"a":1e999}\n'):
            with self.subTest(text=text):
                self.write('trial/extra.json', {})
                (self.archive / 'trial/extra.json').write_text(text)
                with self.assertRaises(cadence.AuditError):
                    self.report()

    def test_world_physics_and_package_versions_are_selected_without_raw_content(self):
        self.write('trial/observation_world.world', '<sdf><world><physics><real_time_update_rate>300</real_time_update_rate>'
                   '<max_step_size>0.003333</max_step_size></physics><private>PRIVATE_WORLD_SENTINEL</private></world></sdf>')
        self.write('build/installed-packages.tsv', 'gazebo\t11.10.2\nros-iron-gazebo-ros\t3.7.0\nunrelated\tPRIVATE_PACKAGE_SENTINEL\n')
        result = self.report()
        self.assertEqual(result['recorded_world_physics']['real_time_update_rate'], 300.)
        self.assertEqual(result['installed_packages']['ros-iron-gazebo-ros'], '3.7.0')
        self.assertNotIn('PRIVATE_WORLD_SENTINEL', json.dumps(result))
        self.assertNotIn('PRIVATE_PACKAGE_SENTINEL', json.dumps(result))

    def test_output_cannot_overwrite_or_modify_archive(self):
        report = self.report()
        with self.assertRaises(cadence.AuditError):
            cadence.save_report(report, self.archive / 'audit.json', self.archive)
        output = self.base / 'audit.json'
        cadence.save_report(report, output, self.archive)
        before = output.read_bytes()
        with self.assertRaises(FileExistsError):
            cadence.save_report(report, output, self.archive)
        self.assertEqual(output.read_bytes(), before)

    def test_repeated_audit_is_deterministic_and_cli_reports_only_summary(self):
        self.assertEqual(self.report(), self.report())
        output = self.base / 'audit.json'
        stream = io.StringIO()
        with contextlib.redirect_stdout(stream):
            code = cadence.main(['--archive-dir', str(self.archive), '--run-id', RUN, '--output', str(output)])
        self.assertEqual(code, 0)
        self.assertEqual(json.loads(stream.getvalue())['files_audited'], 4)
        self.assertEqual(output.stat().st_mode & 0o777, 0o600)


if __name__ == '__main__':
    unittest.main()
