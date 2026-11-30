"""Native-desktop execution contracts with synthetic, disposable fixtures only.

Every Docker process, X11 session and terminal answer is replaced in memory.
No ROS process, publisher, simulator, real display or operational authorization
is created. Synthetic approval records below cannot name a real image/model.
"""

import contextlib
import copy
import io
import json
import os
from pathlib import Path
import signal
import sys
import time
from types import ModuleType
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools/auto_tuning'))
import commissioning as host
import commissioning_session as session
import test_commissioning_host as base
import test_commissioning_desktop as desktop_fixtures


class ExecutionDocker(base.FakeDocker):
    def __init__(self, output, clock, *, events, scenario='normal', telemetry_case=None,
                 bad_identity=None, telemetry_ready=True, observations_ready=True,
                 on_after_first_loop=None):
        super().__init__(output, clock, telemetry_case=telemetry_case)
        self.events, self.scenario, self.bad_identity = events, scenario, bad_identity
        self.telemetry_ready, self.observations_ready = telemetry_ready, observations_ready
        self.on_after_first_loop = on_after_first_loop

    def write(self, name, value):
        (self.output / name).write_text(json.dumps(value))

    def run(self, name, argv, **kwargs):
        self.events.append(name)
        result = super().run(name, argv, **kwargs)
        if name == 'commissioning_create' and self.bad_identity:
            if self.bad_identity == 'Image':
                self.info['Image'] = 'sha256:' + '8' * 64
            elif self.bad_identity == 'run_id':
                self.info['Config']['Labels']['nav2.phase_a.run_id'] = '8' * 32
        if name != 'commissioning_start':
            return result
        state = json.loads((self.output / 'manifest.json').read_text())
        self.beat = json.loads((self.output / 'guard_heartbeat.json').read_text())
        self.beat.update(telemetry_ready=self.telemetry_ready, gui_mode='desktop', gui_ready=True)
        self.beat['adapter'].update(observations_ready=self.observations_ready,
                                    clock_sync_pending=False, state='WAITING_FOR_SOURCE')
        self.write('guard_heartbeat.json', self.beat)
        machine = 'arocs-' + state['run_id'][:12]
        self.runtime = {'run_id': state['run_id'], 'gui_mode': 'desktop',
            'commissioning_mode': 'execute', 'status': 'OBSERVING', 'gui_ready': True,
            'window_machine': machine, 'updated_at_unix': time.time(),
            'window_checked_monotonic_s': self.clock.now,
            'windows': {'gazebo': {'window': 1, 'pid': 11}, 'rviz': {'window': 2, 'pid': 12}}}
        self.write('runtime_status.json', self.runtime)
        finish = self.clock.after_sleep

        def after_first_loop():
            if self.on_after_first_loop:
                self.on_after_first_loop(self)
            if self.scenario == 'normal':
                # A fake session cannot claim a normal trial before manual START.
                if (self.output / 'operator_start.json').is_file():
                    finish()
            elif self.scenario == 'window_lost':
                self.write('runtime_status.json', {**self.runtime, 'gui_ready': False, 'windows': {}})
                self.write('guard_fault.json', {'run_id': state['run_id'], 'component': 'session',
                                               'reason': 'LIVE_DESKTOP_WINDOWS_LOST'})
            elif self.scenario == 'window_stale':
                self.write('runtime_status.json', {**self.runtime, 'window_checked_monotonic_s': 0.})
                self.write('guard_fault.json', {'run_id': state['run_id'], 'component': 'session',
                                               'reason': 'LIVE_DESKTOP_WINDOWS_LOST'})
            elif self.scenario == 'observer_failed':
                self.write('guard_fault.json', {'run_id': state['run_id'], 'component': 'observer',
                                               'reason': 'OBSERVER_HEARTBEAT_MISSING'})
            elif self.scenario == 'cancel':
                self.write('cancel.request.json', {'run_id': state['run_id'], 'reason': 'TEST_CANCEL'})
            elif self.scenario == 'finalizing':
                self.write('guard_heartbeat.json', {**self.beat, 'seq': 2,
                    'monotonic_s': self.clock.now, 'state': 'FINALIZING', 'ready': False})
                self.write('runtime_status.json', {**self.runtime, 'gui_ready': False, 'windows': {}})
                self.clock.after_sleep = finish
            elif self.scenario == 'wrong_summary_run':
                finish()
                summary = json.loads((self.output / 'session_summary.json').read_text())
                self.write('session_summary.json', {**summary, 'run_id': '8' * 32})
            elif self.scenario == 'wrong_summary_mode':
                finish()
                summary = json.loads((self.output / 'session_summary.json').read_text())
                self.write('session_summary.json', {**summary, 'mode': 'prepare'})
            elif self.scenario in ('heartbeat_stale', 'no_start'):
                pass
            else:
                raise AssertionError('Unknown synthetic scenario')
        self.clock.after_sleep = after_first_loop
        return result


class DesktopExecuteTests(unittest.TestCase):
    setUp = base.CommissioningHostTests.setUp
    args = base.CommissioningHostTests.args

    def create_synthetic_inputs(self):
        """Use impossible identities and temporary files, never host evidence."""
        protocol_path = self.root / 'synthetic-protocol.json'
        host.safety.atomic_private(protocol_path, host.protocol_record())
        prepared = {'run_id': 'a' * 32, 'mode': 'prepare', 'gui_mode': 'desktop',
            'navigation_profile': 'candidate20kmh', 'source': copy.deepcopy(base.SOURCE),
            'image_id': base.IMAGE, 'model_sha256': host.safety.digest(self.repo / host.MODEL),
            'protocol_sha256': host.safety.digest(protocol_path), 'container_id': base.CID}
        self.prepare, self.proof = self.root / 'prepared', self.root / 'proof'
        self.preparation_reports = []
        for directory, drill, run_id in ((self.prepare, 'adapter', prepared['run_id']),
                                         (self.proof, 'session', '9' * 32)):
            directory.mkdir()
            manifest = {**prepared, 'run_id': run_id, 'fault_drill': drill}
            cleanup = {'status': 'DESKTOP_ACCESS_REVOKED', 'run_id': run_id,
                'authorization_revoked': True, 'credentials_removed': True, 'guardian_returncode': 0}
            report = {**manifest, 'status': 'PREPARATION_COLLECTED', 'error': None,
                'read_only_ready_observed': True, 'actuator_publishers_created': 0,
                'fault_drill_triggered': True, 'fault_drill_passed': True,
                'fault_to_host_containment_wall_s': .9, 'display_cleanup': cleanup,
                'containment': {'status': 'OWNED_SIMULATOR_TERMINATED', 'running': False,
                                'pid': 0, 'container_id': base.CID}}
            (directory / 'manifest.json').write_text(json.dumps(manifest))
            (directory / 'commissioning_report.json').write_text(json.dumps(report))
            self.preparation_reports.append(report)
        self.approval = {'schema_version': 1, 'scope': 'SIMULATION_COMMISSIONING',
            'run_id': prepared['run_id'], 'source_commit': base.SOURCE['commit'],
            'image_id': base.IMAGE, 'model_sha256': prepared['model_sha256'],
            'protocol_sha256': prepared['protocol_sha256'], 'navigation_profile': 'candidate20kmh',
            'gui_mode': 'desktop', 'trial': 'straight', 'motion_authorized': True,
            'area_confirmed_clear': True, 'expires_at_unix': time.time() + 60,
            'operator': 'SYNTHETIC OFFLINE TEST',
            'authorization_reference': 'Unit-test fixture; cannot authorize a real simulator'}
        self.authorization = self.root / 'synthetic-authorization.json'
        self.authorization.write_text(json.dumps(self.approval))
        return self.args(operation='execute', gui_mode='desktop', prepare_dir=self.prepare,
                         watchdog_proof_dir=self.proof, authorization=self.authorization)

    def run_execute(self, args, *, scenario='normal', telemetry_case=None, bad_identity=None,
                    auth_error=None, guardian_error=False, cleanup_result=None,
                    answer='START', telemetry_ready=True, observations_ready=True,
                    delayed_start_loss=None):
        events, displays, prompts, pending_prompts = [], [], [], []
        class SyntheticPrompt:
            def __init__(self, message):
                prompts.append(message)
                self.ready = not delayed_start_loss
                self.closed = False
                pending_prompts.append(self)
            def poll(self):
                if self.closed or not self.ready:
                    return False
                self.closed = True
                return answer == 'START'
            def close(self):
                self.closed = True
                events.append('start_prompt_closed')
        def late_answer(fake):
            if not delayed_start_loss:
                return
            if delayed_start_loss == 'telemetry':
                fake.beat['telemetry_ready'] = False
            elif delayed_start_loss == 'adapter':
                fake.beat['adapter']['observations_ready'] = False
            elif delayed_start_loss == 'window':
                fake.write('runtime_status.json', {**fake.runtime, 'gui_ready': False, 'windows': {}})
            fake.beat.update(seq=2, monotonic_s=self.clock.now)
            fake.write('guard_heartbeat.json', fake.beat)
            if pending_prompts:
                pending_prompts.pop().ready = True
        def runner(output):
            fake = ExecutionDocker(output, self.clock, events=events, scenario=scenario,
                telemetry_case=telemetry_case, bad_identity=bad_identity,
                telemetry_ready=telemetry_ready, observations_ready=observations_ready,
                on_after_first_loop=late_answer)
            self.runners.append(fake)
            return fake
        def display_start(evidence, run_id, duration):
            if auth_error:
                raise ValueError(auth_error)
            display = desktop_fixtures.FakeDesktop(evidence, run_id, duration, events,
                                                    cleanup_result=cleanup_result)
            checks = [0]
            def health():
                checks[0] += 1
                events.append('display_health')
                if guardian_error and checks[0] >= 2:
                    raise RuntimeError('DISPLAY_GUARDIAN_EXITED')
            display.check_alive = health
            displays.append(display)
            return display
        with contextlib.ExitStack() as stack:
            stack.enter_context(patch.object(host.phase, 'Runner', side_effect=runner))
            stack.enter_context(patch.object(host.phase, 'docker_prefix', return_value=['fake-docker']))
            stack.enter_context(patch.object(host.phase, 'source_snapshot', return_value=copy.deepcopy(base.SOURCE)))
            stack.enter_context(patch.object(host.phase, 'readiness_result', return_value=({}, '0' * 64)))
            stack.enter_context(patch.object(host.phase, 'image_inspection', return_value={'Id': base.IMAGE}))
            stack.enter_context(patch.object(host.time, 'monotonic', side_effect=self.clock.monotonic))
            stack.enter_context(patch.object(host.time, 'sleep', side_effect=self.clock.sleep))
            stack.enter_context(patch.object(host.desktop_display.DesktopSession, 'start', side_effect=display_start))
            stack.enter_context(patch.object(host, 'StartPrompt', SyntheticPrompt))
            stack.enter_context(patch('builtins.input', side_effect=AssertionError('No blocking input worker')))
            browser = stack.enter_context(patch.object(host, 'HTTPServer', side_effect=AssertionError('No HTTP')))
            pixels = stack.enter_context(patch.object(host.visual, 'read_frame', side_effect=AssertionError('No pixels')))
            stack.enter_context(contextlib.redirect_stdout(io.StringIO()))
            code = host.run(args)
        browser.assert_not_called()
        pixels.assert_not_called()
        report = json.loads((args.output_dir / 'commissioning_report.json').read_text())
        return code, report, events, displays, prompts

    def assert_contained_and_revoked(self, report, events):
        self.assertEqual(report['containment']['status'], 'OWNED_SIMULATOR_TERMINATED')
        self.assertIs(report['containment']['running'], False)
        self.assertEqual(report['containment']['pid'], 0)
        self.assertLess(events.index('kill_owned_simulator'), events.index('display_close'))
        self.assertLess(events.index('stopped_identity'), events.index('display_close'))
        self.assertEqual(events.count('kill_owned_simulator'), 1)
        self.assertEqual(events.count('display_close'), 1)

    def test_desktop_trial_requires_manual_start_and_matches_artifact_identities(self):
        args = self.create_synthetic_inputs()
        code, report, events, displays, prompts = self.run_execute(args)
        self.assertEqual(code, 0, report)
        self.assertEqual(report['status'], 'TRIAL_COLLECTED')
        self.assertTrue(report['normal_telemetry_confirmed'])
        self.assertEqual(len(prompts), 1)
        self.assertIn('START', prompts[0])
        self.assertEqual(len(displays), 1)
        start = json.loads((args.output_dir / 'operator_start.json').read_text())
        summary = json.loads((args.output_dir / 'session_summary.json').read_text())
        metrics = json.loads((args.output_dir / 'observer/telemetry_summary.json').read_text())
        manifest = json.loads((args.output_dir / 'manifest.json').read_text())
        for item in (start, summary, metrics, manifest):
            self.assertEqual(item['run_id'], report['run_id'])
        self.assertEqual(start['authorization_id'], report['authorization_id'])
        self.assertEqual(report['image_id'], base.IMAGE)
        self.assertEqual(report['gui_mode'], 'desktop')
        self.assertTrue((self.prepare / 'authorization.used').is_file())
        self.assertFalse(report['mission_ready'])
        self.assertFalse(report['dynamic_validation_complete'])
        self.assert_contained_and_revoked(report, events)
        create = next(argv for runner in self.runners for name, argv, _ in runner.calls
                      if name == 'commissioning_create')
        self.assertEqual(create[create.index('--network') + 1], 'none')
        self.assertIn(base.IMAGE, create)
        self.assertIn('--hostname', create)
        self.assertNotIn('--privileged', create)
        self.assertNotIn('/var/run/docker.sock', ' '.join(create))
        self.assertNotIn('/synthetic/user/authority', ' '.join(create))

    def test_absent_authorization_never_creates_display_container_or_used_marker(self):
        args = self.create_synthetic_inputs()
        self.authorization.unlink()
        code, report, events, displays, prompts = self.run_execute(args)
        self.assertEqual(code, 2)
        self.assertEqual(report['status'], 'FAILED')
        self.assertFalse(displays)
        self.assertFalse(prompts)
        self.assertNotIn('commissioning_create', events)
        self.assertFalse((self.prepare / 'authorization.used').exists())

    def test_reuse_of_prepared_identity_never_starts_second_container(self):
        args = self.create_synthetic_inputs()
        first, _, _, _, _ = self.run_execute(args)
        self.assertEqual(first, 0)
        args.output_dir = self.root / 'second-attempt'
        code, report, events, displays, _ = self.run_execute(args)
        self.assertEqual(code, 2)
        self.assertIn('FileExistsError', report['error'])
        self.assertNotIn('commissioning_create', events)
        self.assertFalse(displays)

    def test_authentication_failure_consumes_one_use_but_never_creates_plant(self):
        args = self.create_synthetic_inputs()
        code, report, events, _, _ = self.run_execute(args, auth_error='DISPLAY_AUTHENTICATION_DENIED')
        self.assertEqual(code, 2)
        self.assertIn('DISPLAY_AUTHENTICATION_DENIED', report['error'])
        self.assertTrue((self.prepare / 'authorization.used').exists())
        self.assertNotIn('commissioning_create', events)

    def test_guardian_loss_during_trial_contains_before_revoke(self):
        args = self.create_synthetic_inputs()
        code, report, events, _, _ = self.run_execute(args, guardian_error=True)
        self.assertEqual(code, 2)
        self.assertIn('DISPLAY_GUARDIAN_EXITED', report['error'])
        self.assert_contained_and_revoked(report, events)

    def test_window_loss_or_staleness_during_trial_contains(self):
        for scenario in ('window_lost', 'window_stale'):
            with self.subTest(scenario=scenario):
                self.setUp()
                args = self.create_synthetic_inputs()
                code, report, events, _, _ = self.run_execute(args, scenario=scenario)
                self.assertEqual(code, 2)
                self.assertNotEqual(report['status'], 'TRIAL_COLLECTED')
                self.assertIn('LIVE_DESKTOP_WINDOWS_LOST', report['error'])
                self.assert_contained_and_revoked(report, events)

    def test_observer_and_guard_heartbeat_loss_remain_terminal(self):
        for scenario in ('observer_failed', 'heartbeat_stale'):
            with self.subTest(scenario=scenario):
                self.setUp()
                args = self.create_synthetic_inputs()
                code, report, events, _, _ = self.run_execute(args, scenario=scenario)
                self.assertEqual(code, 2)
                self.assertIn('HEARTBEAT', report['error'])
                self.assert_contained_and_revoked(report, events)

    def test_cancel_after_start_contains_without_claiming_trial_completion(self):
        args = self.create_synthetic_inputs()
        code, report, events, _, _ = self.run_execute(args, scenario='cancel')
        self.assertEqual(code, 130)
        self.assertEqual(report['status'], 'CANCELLED')
        self.assertEqual(report['reason'], 'OPERATOR_CANCELLED')
        self.assert_contained_and_revoked(report, events)

    def test_cancel_while_start_is_pending_closes_prompt_after_containment(self):
        args = self.create_synthetic_inputs()
        code, report, events, _, prompts = self.run_execute(args, scenario='cancel', answer='')
        self.assertEqual(code, 130)
        self.assertEqual(len(prompts), 1)
        self.assertFalse((args.output_dir / 'operator_start.json').exists())
        self.assertEqual(events.count('start_prompt_closed'), 1)
        self.assertLess(events.index('kill_owned_simulator'), events.index('start_prompt_closed'))
        self.assert_contained_and_revoked(report, events)

    def test_finalizing_can_close_windows_before_observer_flush_finishes(self):
        args = self.create_synthetic_inputs()
        code, report, events, _, _ = self.run_execute(args, scenario='finalizing')
        self.assertEqual(code, 0, report)
        self.assertTrue(report['normal_telemetry_confirmed'])
        self.assert_contained_and_revoked(report, events)

    def test_non_start_answer_does_not_create_start_record(self):
        args = self.create_synthetic_inputs()
        code, report, events, _, prompts = self.run_execute(args, scenario='no_start', answer='start')
        self.assertEqual(code, 2)
        self.assertEqual(len(prompts), 1)
        self.assertFalse((args.output_dir / 'operator_start.json').exists())
        self.assertNotEqual(report['status'], 'TRIAL_COLLECTED')
        self.assert_contained_and_revoked(report, events)

    def test_start_prompt_requires_live_telemetry_and_adapter_observations(self):
        for flags in ({'telemetry_ready': False}, {'observations_ready': False}):
            with self.subTest(flags=flags):
                self.setUp()
                args = self.create_synthetic_inputs()
                code, report, events, _, prompts = self.run_execute(args, **flags)
                self.assertEqual(code, 2)
                self.assertFalse(prompts)
                self.assertFalse((args.output_dir / 'operator_start.json').exists())
                self.assert_contained_and_revoked(report, events)

    def test_start_answer_rechecks_readiness_after_prompt_was_opened(self):
        for lost in ('telemetry', 'adapter', 'window'):
            with self.subTest(lost=lost):
                self.setUp()
                args = self.create_synthetic_inputs()
                code, report, events, _, prompts = self.run_execute(args,
                    scenario='heartbeat_stale', delayed_start_loss=lost)
                self.assertEqual(code, 2)
                self.assertEqual(len(prompts), 1)
                self.assertIn('START_READINESS_LOST', report['error'])
                self.assertFalse((args.output_dir / 'operator_start.json').exists())
                self.assert_contained_and_revoked(report, events)

    def test_desktop_authorization_binds_gui_mode_and_straight_only(self):
        for change in ({'gui_mode': 'xvfb'}, {'gui_mode': None},
                       {'trial': 'left', 'straight_trial_review_accepted': True},
                       {'trial': 'right', 'straight_trial_review_accepted': True},
                       {'motion_authorized': False}, {'area_confirmed_clear': False},
                       {'expires_at_unix': 0}):
            with self.subTest(change=change):
                self.setUp()
                args = self.create_synthetic_inputs()
                self.authorization.write_text(json.dumps({**self.approval, **change}))
                code, report, events, displays, _ = self.run_execute(args)
                self.assertEqual(code, 2)
                self.assertFalse(displays)
                self.assertNotIn('commissioning_create', events)
                self.assertFalse((self.prepare / 'authorization.used').exists())

    def test_unconfirmed_revocation_rejects_even_normally_collected_trial(self):
        args = self.create_synthetic_inputs()
        code, report, events, _, _ = self.run_execute(args, cleanup_result={
            'status': 'DESKTOP_ACCESS_REVOKED', 'authorization_revoked': False, 'credentials_removed': True})
        self.assertEqual(code, 2)
        self.assertIn('DESKTOP_AUTH_CLEANUP_FAILED', report['error'])
        self.assert_contained_and_revoked(report, events)

    def test_changed_container_image_or_owner_is_never_started_or_signalled(self):
        for identity in ('Image', 'run_id'):
            with self.subTest(identity=identity):
                self.setUp()
                args = self.create_synthetic_inputs()
                code, report, events, _, _ = self.run_execute(args, bad_identity=identity)
                self.assertEqual(code, 2)
                self.assertIn('identity', report['error'].lower())
                self.assertNotIn('commissioning_start', events)
                self.assertNotIn('kill_owned_simulator', events)
                self.assertEqual(events.count('display_close'), 1)

    def test_bad_telemetry_completion_never_becomes_trial_collected(self):
        for case in ('missing_confirmation', 'missing', 'corrupt', 'wrong_run',
                     'exit', 'timeout', 'changed_after_confirmation'):
            with self.subTest(case=case):
                self.setUp()
                args = self.create_synthetic_inputs()
                code, report, events, _, _ = self.run_execute(args, telemetry_case=case)
                self.assertEqual(code, 2)
                self.assertFalse(report['normal_telemetry_confirmed'])
                self.assertEqual(report['status'], 'FAILED')
                self.assert_contained_and_revoked(report, events)

    def test_session_log_identity_mismatch_is_rejected(self):
        for scenario in ('wrong_summary_run', 'wrong_summary_mode'):
            with self.subTest(scenario=scenario):
                self.setUp()
                args = self.create_synthetic_inputs()
                code, report, events, _, _ = self.run_execute(args, scenario=scenario)
                self.assertEqual(code, 2)
                self.assertIn('Session summary identity mismatch', report['error'])
                self.assert_contained_and_revoked(report, events)

    def test_desktop_proofs_must_match_mode_image_geometry_and_cleanup(self):
        cases = ({'gui_mode': 'xvfb'}, {'image_id': 'wrong'}, {'model_sha256': '0' * 64},
                 {'protocol_sha256': '0' * 64}, {'run_id': '8' * 32},
                 {'actuator_publishers_created': True}, {'fault_drill_triggered': False},
                 {'fault_to_host_containment_wall_s': 3.}, {'display_cleanup': {}},
                 {'containment': {'status': 'OWNED_SIMULATOR_TERMINATED', 'running': True,
                                  'pid': 1, 'container_id': base.CID}})
        for change in cases:
            with self.subTest(change=change):
                self.setUp()
                args = self.create_synthetic_inputs()
                report = {**self.preparation_reports[1], **change}
                (self.proof / 'commissioning_report.json').write_text(json.dumps(report))
                code, result, events, displays, _ = self.run_execute(args)
                self.assertEqual(code, 2)
                self.assertEqual(result['status'], 'FAILED')
                self.assertFalse(displays)
                self.assertNotIn('commissioning_create', events)
                self.assertFalse((self.prepare / 'authorization.used').exists())

    def test_default_execute_cli_remains_xvfb(self):
        arguments = ['execute', '--repo', '/synthetic/repo', '--build-dir', '/synthetic/build',
            '--probe-dir', '/synthetic/probe', '--output-dir', '/synthetic/output',
            '--prepare-dir', '/synthetic/prepared', '--watchdog-proof-dir', '/synthetic/proof',
            '--authorization', '/synthetic/not-created.json']
        with patch.object(host, 'run', return_value=0) as run:
            self.assertEqual(host.main(arguments), 0)
        self.assertEqual(run.call_args.args[0].gui_mode, 'xvfb')


class DesktopContainerSessionTests(unittest.TestCase):
    """Execute the real container guard loop, replacing every child process."""
    setUp = base.CommissioningHostTests.setUp
    args = base.CommissioningHostTests.args
    create_synthetic_inputs = DesktopExecuteTests.create_synthetic_inputs

    def run_session(self, scenario, *, allow_start=True, mode='execute'):
        args = self.create_synthetic_inputs()
        evidence = args.output_dir
        evidence.mkdir()
        manifest = json.loads((self.prepare / 'manifest.json').read_text())
        manifest.update(mode=mode, duration_wall_s=10., trial='straight', fault_drill='none',
            authorization_id='7' * 64,
            deadline_plan=host.safety.make_deadline_plan(manifest['run_id'], 10., self.clock.now),
            desktop={'display': ':1', 'machine': 'arocs-' + manifest['run_id'][:12]})
        (evidence / 'manifest.json').write_text(json.dumps(manifest))
        if mode == 'execute':
            (evidence / 'authorization.json').write_text(json.dumps(self.approval))
        if allow_start:
            (evidence / 'operator_start.json').write_text(json.dumps({
                'run_id': manifest['run_id'], 'authorization_id': manifest['authorization_id'],
                'monotonic_s': self.clock.now}))
        processes, signals, gui_holder, sequence = {}, [], [], [0]
        def write_beats():
            sequence[0] += 1
            common = {'run_id': manifest['run_id'], 'seq': sequence[0], 'monotonic_s': self.clock.now}
            adapter = {**common, 'state': 'READY_READ_ONLY' if mode == 'prepare' else 'WAITING_FOR_SOURCE',
                'observations_ready': True, 'clock_sync_pending': False, 'publisher_created': False,
                'standstill': True, 'fault': None}
            observer = {**common, 'health_reasons': [], 'valid_sync_count': 10}
            if 'source' in processes and scenario == 'telemetry_loss':
                observer['health_reasons'] = ['ODOMETRY_STALE_WALL_RECEIPT']
            for directory, name, value in (('adapter', 'adapter_heartbeat.json', adapter),
                                             ('observer', 'observer_heartbeat.json', observer)):
                path = evidence / directory
                path.mkdir(exist_ok=True)
                (path / name).write_text(json.dumps(value))
            if 'source' in processes:
                path = evidence / 'source'
                path.mkdir(exist_ok=True)
                (path / 'source_heartbeat.json').write_text(json.dumps({**common, 'state': 'RUNNING'}))
        class FakeProcess:
            def __init__(self, name, pid):
                self.name, self.pid, self.code = name, pid, None
            def poll(self):
                return self.code
            def wait(self, timeout):
                return self.code
        def popen(command, **kwargs):
            name = Path(kwargs['stdout'].name).stem
            proc = FakeProcess(name, 100 + len(processes))
            processes[name] = proc
            if name == 'observer':
                write_beats()
            return proc
        class FakeGuiThread:
            def __init__(self, target, daemon=False):
                self.target = target
            def start(self):
                cells = dict(zip(self.target.__code__.co_freevars,
                                 (cell.cell_contents for cell in self.target.__closure__)))
                gui = cells['gui']
                gui.update(gui_ready=True, checked_monotonic_s=100.,
                           windows={'gazebo': {'window': 1}, 'rviz': {'window': 2}})
                gui_holder.append(gui)
        def sleep(seconds):
            self.clock.now += seconds
            if 'source' in processes:
                if scenario == 'window_lost':
                    gui_holder[0].update(gui_ready=False, windows={}, checked_monotonic_s=self.clock.now)
                elif scenario == 'window_stale':
                    gui_holder[0]['checked_monotonic_s'] = self.clock.now - 5
                elif scenario == 'observer_exit':
                    processes['observer'].code = 3
            elif self.clock.now >= 100.2:
                (evidence / 'cancel.request.json').write_text(json.dumps({'run_id': manifest['run_id']}))
            write_beats()  # Both heartbeats remain current; failures cannot be stale-heartbeat artifacts.
        def kill(pid, sig):
            proc = next(value for value in processes.values() if value.pid == pid)
            signals.append((proc.name, sig))
            proc.code = 0 if sig == signal.SIGINT else -9
        package = ModuleType('ament_index_python.packages')
        package.get_package_share_directory = lambda _: '/synthetic/share'
        with contextlib.ExitStack() as stack:
            stack.enter_context(patch.object(session, 'EVIDENCE', evidence))
            stack.enter_context(patch.object(session, 'CONFIG', ROOT / 'config/auto_tuning'))
            stack.enter_context(patch.object(sys, 'argv', ['session', '--manifest', str(evidence / 'manifest.json')]))
            stack.enter_context(patch.dict(sys.modules, {'ament_index_python.packages': package}))
            stack.enter_context(patch.dict(os.environ, {'DISPLAY': ':1', 'XAUTHORITY': '/run/nav2-desktop.Xauthority'}))
            stack.enter_context(patch.object(session.signal, 'signal'))
            stack.enter_context(patch.object(session.subprocess, 'Popen', side_effect=popen))
            stack.enter_context(patch.object(session.os, 'killpg', side_effect=kill))
            stack.enter_context(patch.object(session.threading, 'Thread', FakeGuiThread))
            stack.enter_context(patch.object(session.time, 'monotonic', side_effect=self.clock.monotonic))
            stack.enter_context(patch.object(session.time, 'sleep', side_effect=sleep))
            stack.enter_context(patch.object(session.safety, 'read_lease', return_value=True))
            stack.enter_context(patch.object(session, 'adapter_arguments', return_value=(['fake-adapter'], {})))
            stack.enter_context(patch.object(session.visual, 'prepare_presentation_model',
                                            return_value={'presentation_model': '/synthetic/model.sdf'}))
            stack.enter_context(patch.object(session.visual, 'gazebo_asset_environment',
                                            return_value={'GAZEBO_MODEL_PATH': '/synthetic/models'}))
            stack.enter_context(patch.object(session.visual, 'visual_asset_readback', return_value={}))
            stack.enter_context(patch.object(session.visual, 'observation_world', return_value=('<sdf/>', {})))
            code = session.main()
        summary = json.loads((evidence / 'session_summary.json').read_text())
        commands = [json.loads(line) for line in (evidence / 'session_commands.jsonl').read_text().splitlines()]
        return code, summary, commands, signals, evidence

    def test_window_loss_and_staleness_after_start_fail_with_fresh_process_heartbeats(self):
        for scenario in ('window_lost', 'window_stale'):
            with self.subTest(scenario=scenario):
                self.setUp()
                code, summary, commands, signals, evidence = self.run_session(scenario)
                self.assertEqual(code, 2)
                self.assertIn('LIVE_DESKTOP_WINDOWS_LOST', summary['reason'])
                self.assertEqual(sum(command['name'] == 'source' for command in commands), 1)
                self.assertEqual(json.loads((evidence / 'guard_fault.json').read_text())['component'], 'session')
                self.assertLess(signals.index(('bringup', signal.SIGKILL)),
                                signals.index(('observer', signal.SIGINT)))

    def test_telemetry_health_loss_after_start_is_not_hidden_by_fresh_heartbeat(self):
        code, summary, commands, _, _ = self.run_session('telemetry_loss')
        self.assertEqual(code, 2)
        self.assertIn('LIVE_VISUAL_OR_TELEMETRY_LOST', summary['reason'])
        self.assertEqual(sum(command['name'] == 'source' for command in commands), 1)

    def test_observer_process_exit_after_start_causes_containment(self):
        code, summary, commands, signals, _ = self.run_session('observer_exit')
        self.assertEqual(code, 2)
        self.assertIn('REQUIRED_PROCESS_EXITED: observer', summary['reason'])
        self.assertIn(('bringup', signal.SIGKILL), signals)
        self.assertEqual(sum(command['name'] == 'source' for command in commands), 1)

    def test_source_does_not_start_without_manual_start_or_in_preparation(self):
        for mode, allow_start in (('execute', False), ('prepare', True)):
            with self.subTest(mode=mode):
                self.setUp()
                _, summary, commands, _, _ = self.run_session('no_start', mode=mode, allow_start=allow_start)
                self.assertNotIn('source', [command['name'] for command in commands])
                self.assertEqual(summary['reason'], 'OPERATOR_OR_HOST_STOP')
                adapter = next(command for command in commands if command['name'] == 'adapter')
                self.assertNotIn('--execute', adapter['argv'])


if __name__ == '__main__':
    unittest.main()
