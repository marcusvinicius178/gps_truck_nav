"""Offline trace activation contracts; all process/container calls are fakes."""

import contextlib
import copy
import io
import json
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools/auto_tuning'))
import commissioning as host
import commissioning_session as session
import test_commissioning_host as fixtures


class TemporalTraceCLIAndEntryTests(unittest.TestCase):
    def cli(self, operation='prepare'):
        args = [operation, '--repo', '/synthetic/repo', '--build-dir', '/synthetic/build',
                '--probe-dir', '/synthetic/probe', '--output-dir', '/synthetic/output']
        if operation == 'execute':
            args += ['--prepare-dir', '/synthetic/prepare', '--watchdog-proof-dir', '/synthetic/proof',
                     '--authorization', '/synthetic/unused-authorization']
        return args

    def test_prepare_trace_requires_explicit_flag_and_defaults_off(self):
        for extra, enabled in (([], False), (['--temporal-trace'], True)):
            with self.subTest(enabled=enabled), patch.object(host, 'run', return_value=0) as run:
                self.assertEqual(host.main(self.cli() + extra), 0)
                args = run.call_args.args[0]
                self.assertIs(args.temporal_trace, enabled)
                self.assertEqual(args.operation, 'prepare')

    def test_execute_parser_rejects_trace_before_orchestration(self):
        with patch.object(host, 'run') as run, contextlib.redirect_stderr(io.StringIO()):
            with self.assertRaises(SystemExit) as error:
                host.main(self.cli('execute') + ['--temporal-trace'])
            self.assertEqual(error.exception.code, 2)
            run.assert_not_called()

    def test_default_execute_has_no_trace_selection(self):
        with patch.object(host, 'run', return_value=0) as run:
            self.assertEqual(host.main(self.cli('execute')), 0)
            self.assertFalse(getattr(run.call_args.args[0], 'temporal_trace', False))

    def test_direct_host_execute_trace_rejected_before_directory_or_docker(self):
        with tempfile.TemporaryDirectory() as tmp:
            output = Path(tmp) / 'not-created'
            args = SimpleNamespace(operation='execute', temporal_trace=True,
                                   repo=Path(tmp), output_dir=output)
            with patch.object(host.phase, 'Runner') as runner, \
                    patch.object(host.phase, 'docker_prefix') as docker, \
                    patch.object(host.safety, 'verify_authorization') as authorization:
                with self.assertRaisesRegex(host.phase.PhaseError, 'read-only preparation'):
                    host.run(args)
                runner.assert_not_called()
                docker.assert_not_called()
                authorization.assert_not_called()
            self.assertFalse(output.exists())

    def test_direct_host_rejects_nonboolean_trace_even_if_falsy(self):
        for value in (None, 0, 1, '', 'false', 'true', [], {}):
            args = SimpleNamespace(operation='prepare', temporal_trace=value)
            with self.subTest(value=value), patch.object(host.phase, 'Runner') as runner:
                with self.assertRaisesRegex(host.phase.PhaseError, 'explicit boolean'):
                    host.run(args)
                runner.assert_not_called()

    def test_manipulated_session_manifest_rejected_before_launch_or_authorization(self):
        for mode, enabled, reason in (
                ('execute', True, 'read-only preparation'),
                ('prepare', 'true', 'explicit boolean'),
                ('execute', 0, 'explicit boolean'),
                ('prepare', None, 'explicit boolean')):
            with self.subTest(mode=mode, enabled=enabled), tempfile.TemporaryDirectory() as tmp:
                path = Path(tmp) / 'synthetic-manifest.json'
                path.write_text(json.dumps({'mode': mode, 'navigation_profile': 'candidate20kmh',
                                            'temporal_trace_enabled': enabled}))
                with patch.object(sys, 'argv', ['commissioning_session.py', '--manifest', str(path)]), \
                        patch.object(session.subprocess, 'Popen') as launch, \
                        patch.object(session.safety, 'verify_authorization') as authorization, \
                        patch.object(session, 'gui_environment') as environment, \
                        patch.object(session, 'audit_model') as audit:
                    with self.assertRaisesRegex(ValueError, reason):
                        session.main()
                    launch.assert_not_called()
                    authorization.assert_not_called()
                    environment.assert_not_called()
                    audit.assert_not_called()


class TemporalTraceAdapterArgumentsTests(unittest.TestCase):
    def setUp(self):
        self.model = ROOT / host.MODEL
        self.manifest = {'mode': 'prepare', 'run_id': '1' * 32, 'duration_wall_s': 120.,
                         'model_sha256': host.safety.digest(self.model),
                         'source': {'commit': '2' * 40}, 'image_id': 'sha256:' + '3' * 64}
        self.manifest['deadline_plan'] = session.safety.make_deadline_plan('1' * 32, 120., 100.)

    def test_absent_and_explicit_false_produce_identical_default_arguments(self):
        for mode in ('prepare', 'execute'):
            manifest = {**self.manifest, 'mode': mode}
            original = session.adapter_arguments(manifest, self.model)
            disabled = session.adapter_arguments({**manifest, 'temporal_trace_enabled': False}, self.model)
            self.assertEqual(original, disabled)
            command, parameters = original
            self.assertFalse(any(key.startswith('temporal_trace') for key in parameters))
            # The unchanged rendering rule before tracing existed was JSON for
            # strings and str() for every other default parameter.
            expected = ['/opt/auto_tuning/bin/commissioning_adapter', '--ros-args']
            for key, value in parameters.items():
                expected.extend(('-p', key + ':=' + (json.dumps(value) if isinstance(value, str) else str(value))))
            self.assertEqual(command, expected)

    def test_normal_optin_appends_provenance_and_cutoff_before_plant_kill(self):
        original_command, original_parameters = session.adapter_arguments(self.manifest, self.model)
        command, parameters = session.adapter_arguments(
            {**self.manifest, 'temporal_trace_enabled': True}, self.model)
        extra = {'temporal_trace_enabled': True,
                 'temporal_trace_source_commit': '2' * 40,
                 'temporal_trace_image_id': 'sha256:' + '3' * 64,
                 'temporal_trace_cutoff_monotonic_s': 213.0}
        self.assertEqual(parameters, {**original_parameters, **extra})
        self.assertEqual(command[:len(original_command)], original_command)
        self.assertEqual(command[len(original_command):], [
            '-p', 'temporal_trace_enabled:=true',
            '-p', 'temporal_trace_source_commit:="' + '2' * 40 + '"',
            '-p', 'temporal_trace_image_id:="sha256:' + '3' * 64 + '"',
            '-p', 'temporal_trace_cutoff_monotonic_s:=213.0'])
        self.assertEqual(parameters['run_id'], self.manifest['run_id'])

    def test_normal_cutoff_requires_validated_session_deadline(self):
        for change in ({'deadline_plan': None}, {'duration_wall_s': 180.}):
            with self.subTest(change=change), self.assertRaisesRegex(ValueError, 'DEADLINE_PLAN'):
                session.temporal_trace_parameters({**self.manifest, 'temporal_trace_enabled': True, **change})

    def test_trace_drills_remain_active_until_abrupt_containment(self):
        for drill in ('adapter', 'session'):
            with self.subTest(drill=drill):
                command, parameters = session.adapter_arguments(
                    {**self.manifest, 'temporal_trace_enabled': True, 'fault_drill': drill}, self.model)
                self.assertIs(parameters['temporal_trace_enabled'], True)
                self.assertNotIn('temporal_trace_cutoff_monotonic_s', parameters)
                self.assertFalse(any('temporal_trace_cutoff' in token for token in command))

    def test_adapter_arguments_reject_execute_trace_before_model_audit(self):
        manifest = {**self.manifest, 'mode': 'execute', 'temporal_trace_enabled': True}
        with patch.object(session, 'audit_model') as audit:
            with self.assertRaisesRegex(ValueError, 'read-only preparation'):
                session.adapter_arguments(manifest, self.model)
            audit.assert_not_called()

    def test_manifest_bool_is_strict_even_when_trace_is_falsy(self):
        for value in (None, 0, 1, '', 'false', 'true', [], {}):
            with self.subTest(value=value), self.assertRaisesRegex(ValueError, 'explicit boolean'):
                session.temporal_trace_parameters({**self.manifest, 'temporal_trace_enabled': value})

    def test_trace_requires_well_formed_source_image_and_run_identity(self):
        for change in ({'source': None}, {'source': {}}, {'source': {'commit': 2}},
                       {'source': {'commit': '2' * 39}}, {'image_id': None},
                       {'image_id': '3' * 64}, {'image_id': 'sha256:' + 'G' * 64},
                       {'run_id': None}, {'run_id': '1' * 31}):
            with self.subTest(change=change), patch.object(session, 'audit_model') as audit:
                with self.assertRaisesRegex(ValueError, 'exact source, image and run identities'):
                    session.adapter_arguments({**self.manifest, 'temporal_trace_enabled': True, **change}, self.model)
                audit.assert_not_called()

    def test_default_off_does_not_add_new_provenance_requirements(self):
        manifest = {'mode': 'prepare', 'run_id': self.manifest['run_id'], 'duration_wall_s': 120.,
                    'model_sha256': self.manifest['model_sha256']}
        self.assertEqual(session.temporal_trace_parameters(manifest), {})
        command, parameters = session.adapter_arguments(manifest, self.model)
        self.assertNotIn('temporal_trace_enabled', parameters)
        self.assertFalse(any('temporal_trace' in token for token in command))


class TemporalTraceHostManifestTests(unittest.TestCase):
    setUp = fixtures.CommissioningHostTests.setUp
    args = fixtures.CommissioningHostTests.args
    run_host = fixtures.CommissioningHostTests.run_host

    def test_default_and_explicit_off_manifests_are_identical(self):
        with patch.object(host.uuid, 'uuid4', return_value=SimpleNamespace(hex='a' * 32)):
            default = self.args(output_dir=self.root / 'default')
            code, report = self.run_host(default)
            self.assertEqual(code, 0)
            self.assertNotIn('temporal_trace_enabled', report)
            original = (default.output_dir / 'manifest.json').read_bytes()
            self.clock = fixtures.Clock()
            explicit = self.args(output_dir=self.root / 'explicit-off', temporal_trace=False)
            code, report = self.run_host(explicit)
            self.assertEqual(code, 0)
            self.assertNotIn('temporal_trace_enabled', report)
            self.assertEqual((explicit.output_dir / 'manifest.json').read_bytes(), original)

    def test_trace_prepare_manifest_records_explicit_enable_without_execution(self):
        args = self.args(temporal_trace=True)
        code, report = self.run_host(args)
        self.assertEqual(code, 0)
        state = json.loads((args.output_dir / 'manifest.json').read_text())
        self.assertIs(state['temporal_trace_enabled'], True)
        self.assertIs(report['temporal_trace_enabled'], True)
        self.assertEqual(state['mode'], 'prepare')
        self.assertEqual(state['source'], fixtures.SOURCE)
        self.assertEqual(state['image_id'], fixtures.IMAGE)
        self.assertEqual(report['actuator_publishers_created'], 0)
        self.assertFalse((args.output_dir / 'authorization.json').exists())
        self.assertFalse((args.output_dir / 'operator_start.json').exists())
        commands = [argv for runner in self.runners for _, argv, _ in runner.calls]
        self.assertFalse(any('--execute' in command for command in commands))
        self.assertFalse(any('commissioning_source.py' in ' '.join(command) for command in commands))

    def test_bad_trace_provenance_fails_before_container_creation(self):
        bad_source = {**fixtures.SOURCE, 'commit': 'not-a-source-sha'}
        for path in (self.build / 'status.json', self.probe / 'status.json'):
            record = json.loads(path.read_text())
            record['source'] = copy.deepcopy(bad_source)
            path.write_text(json.dumps(record))
        with patch.object(fixtures, 'SOURCE', bad_source):
            code, report = self.run_host(self.args(temporal_trace=True))
        self.assertEqual(code, 2)
        self.assertIn('Temporal trace requires exact source and image identities', report['error'])
        self.assertFalse(any(name == 'commissioning_create' for runner in self.runners
                             for name, _, _ in runner.calls))


if __name__ == '__main__':
    unittest.main()
