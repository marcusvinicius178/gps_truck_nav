"""Monotonic commissioning deadlines with fake processes, clocks and telemetry.

The actual prepare session is exercised. No Docker, ROS, display, source,
publisher, operational authorization or simulator process is created.
"""

import contextlib
import copy
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
from types import ModuleType
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools/auto_tuning'))
import commissioning_session as session
import commissioning_supervision as safety
from test_commissioning_finalization import summary_fixture


RUN_ID = 'a' * 32


class DeadlinePlanTests(unittest.TestCase):
    def manifest(self, duration=180.):
        return {'run_id': RUN_ID, 'mode': 'prepare', 'duration_wall_s': duration,
                'deadline_plan': safety.make_deadline_plan(RUN_ID, duration, 100.)}

    def test_180_seconds_has_distinct_175_second_normal_target(self):
        manifest = self.manifest()
        plan = safety.validate_deadline_plan(manifest)
        self.assertEqual(plan['started_monotonic_s'], 100.)
        self.assertEqual(plan['planned_completion_monotonic_s'], 275.)
        self.assertEqual(plan['hard_deadline_monotonic_s'], 280.)
        safety.require_before_deadline(plan, 279.999999)
        for now in (280., 280.001):
            with self.subTest(now=now), self.assertRaises((ValueError, RuntimeError)):
                safety.require_before_deadline(plan, now)

    def test_corrupt_missing_wrong_run_or_extended_deadline_is_rejected(self):
        original = self.manifest()
        changes = ({'run_id': 'b' * 32}, {'started_monotonic_s': float('nan')},
                   {'planned_completion_monotonic_s': 280.},
                   {'hard_deadline_monotonic_s': 280.001})
        for change in changes:
            manifest = copy.deepcopy(original)
            manifest['deadline_plan'].update(change)
            with self.subTest(change=change), self.assertRaises((ValueError, RuntimeError)):
                safety.validate_deadline_plan(manifest)
        original.pop('deadline_plan')
        with self.assertRaises((ValueError, RuntimeError)):
            safety.validate_deadline_plan(original)

    def test_completion_evidence_cannot_extend_plan_or_finish_after_hard_deadline(self):
        manifest = self.manifest()
        timing = {**manifest['deadline_plan'], 'normal_completion_started_monotonic_s': 275.,
                  'plant_stop_requested_monotonic_s': 275.,
                  'finalization_finished_monotonic_s': 275.2}
        summary = {'run_id': RUN_ID, 'mode': 'prepare', 'reason': 'DURATION_LIMIT_REACHED',
                   'completion_timing': timing, 'session_exit_code': 0, 'error': None}
        safety.verify_completion_timing(summary, manifest, 275.3)
        for change in ({'run_id': 'b' * 32}, {'hard_deadline_monotonic_s': 281.},
                       {'normal_completion_started_monotonic_s': 274.},
                       {'plant_stop_requested_monotonic_s': 274.9},
                       {'finalization_finished_monotonic_s': 280.},
                       {'finalization_finished_monotonic_s': float('nan')}):
            with self.subTest(change=change), self.assertRaises((ValueError, RuntimeError)):
                safety.verify_completion_timing({**summary, 'completion_timing': {**timing, **change}},
                                                manifest, 275.3)
        with self.assertRaises((ValueError, RuntimeError)):
            safety.verify_completion_timing(summary, manifest, 280.)
        with self.assertRaises((ValueError, RuntimeError)):
            safety.verify_completion_timing({'run_id': RUN_ID}, manifest, 275.3)


class PreparationDeadlineTests(unittest.TestCase):
    def run_session(self, scenario='normal', *, duration=180., gui_mode='desktop'):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        evidence = Path(temporary.name)
        plan = safety.make_deadline_plan(RUN_ID, duration, 100.)
        planned = plan['planned_completion_monotonic_s']
        hard = plan['hard_deadline_monotonic_s']
        clock = [100.]
        manifest = {'schema_version': 1, 'run_id': RUN_ID, 'mode': 'prepare',
            'navigation_profile': 'candidate20kmh', 'gui_mode': gui_mode,
            'duration_wall_s': duration, 'trial': 'straight', 'fault_drill': 'none',
            'deadline_plan': plan,
            'desktop': {'display': ':1', 'machine': 'arocs-' + RUN_ID[:12]}}
        (evidence / 'manifest.json').write_text(json.dumps(manifest))
        processes, signals, beats, gui_holder = {}, [], [], []
        seq, flush_started, jumped = [0], [None], [False]
        failure_injected = [False]

        def write(name, record):
            path = evidence / name
            path.parent.mkdir(exist_ok=True)
            path.write_text(json.dumps(record))

        def terminal_adapter_fault(reason):
            path = evidence / 'adapter/adapter_heartbeat.json'
            record = json.loads(path.read_text())
            record.update(state='FAULT', fault=reason, monotonic_s=clock[0], seq=record['seq'] + 1)
            write('adapter/adapter_heartbeat.json', record)

        def write_beats():
            seq[0] += 1
            common = {'run_id': RUN_ID, 'seq': seq[0], 'monotonic_s': clock[0]}
            adapter = {**common, 'state': 'READY_READ_ONLY', 'observations_ready': True,
                'clock_sync_pending': False, 'publisher_created': False,
                'standstill': True, 'fault': None}
            if scenario == 'fault_at_target' and clock[0] >= planned:
                adapter.update(state='FAULT', fault='SENSOR_CLOCK_SYNC_TIMEOUT')
            if processes.get('adapter') and processes['adapter'].code is None:
                write('adapter/adapter_heartbeat.json', adapter)
            if processes.get('observer') and processes['observer'].code is None:
                write('observer/observer_heartbeat.json',
                      {**common, 'health_reasons': [], 'valid_sync_count': 10})
            if gui_holder:
                gui_holder[0].update(gui_ready=True, checked_monotonic_s=clock[0])

        def flush_summary():
            if scenario == 'summary_missing':
                return
            if scenario == 'summary_corrupt':
                (evidence / 'observer/telemetry_summary.json').write_text('{')
                return
            record = summary_fixture(RUN_ID)
            if scenario == 'summary_wrong_run':
                record['run_id'] = 'b' * 32
            if scenario == 'summary_fault':
                record.update(status='TELEMETRY_INCOMPLETE', error='SYNTHETIC_CALLBACK_FAILURE')
            write('observer/telemetry_summary.json', record)

        class Process:
            def __init__(self, name):
                self.name, self.pid, self.code = name, 1000 + len(processes), None
            def poll(self):
                if (self.name == 'observer' and self.code is None and flush_started[0] is not None
                        and scenario != 'observer_timeout' and clock[0] >= flush_started[0] + .15):
                    flush_summary()
                    self.code = 3 if scenario == 'observer_nonzero' else 0
                return self.code
            def wait(self, timeout):
                if self.poll() is None:
                    raise subprocess.TimeoutExpired(self.name, timeout)
                return self.code

        def popen(command, **kwargs):
            name = Path(kwargs['stdout'].name).stem
            proc = Process(name)
            processes[name] = proc
            if name == 'xvfb':
                (evidence / 'framebuffer/Xvfb_screen0').write_bytes(b'synthetic framebuffer')
            if name == 'observer':
                write_beats()
            return proc

        class GuiThread:
            def __init__(self, target, daemon=False):
                self.target = target
            def start(self):
                cells = dict(zip(self.target.__code__.co_freevars,
                                 (cell.cell_contents for cell in self.target.__closure__)))
                gui = cells['gui']
                gui.update(gui_ready=True, checked_monotonic_s=clock[0],
                           windows={'gazebo': {'window': 1}, 'rviz': {'window': 2}})
                gui_holder.append(gui)

        def sleep(seconds):
            if not jumped[0] and flush_started[0] is None:
                jumped[0] = True
                if scenario == 'schedule_past_hard':
                    clock[0] = hard + .001
                elif scenario == 'schedule_near_hard':
                    clock[0] = hard - .05
                elif scenario == 'schedule_after_target':
                    clock[0] = planned + .2
                else:
                    clock[0] = planned - .05
            else:
                clock[0] += seconds
            if scenario == 'flush_past_hard' and flush_started[0] is not None:
                clock[0] = hard + .001
            write_beats()
            if flush_started[0] is not None and not failure_injected[0]:
                if scenario == 'cancel_during_flush':
                    write('cancel.request.json', {'run_id': RUN_ID})
                    failure_injected[0] = True
                elif scenario == 'guard_fault_during_flush':
                    write('guard_fault.json', {'run_id': RUN_ID, 'component': 'adapter',
                        'reason': 'ADAPTER_FAULT: GRAPH_IDENTITY_CHANGED', 'monotonic_s': clock[0]})
                    failure_injected[0] = True

        def kill(pid, sig):
            proc = next(item for item in processes.values() if item.pid == pid)
            signals.append((proc.name, sig, clock[0]))
            if proc.name == 'observer' and sig == signal.SIGINT:
                flush_started[0] = clock[0]
                return
            if proc.name == 'adapter' and scenario == 'adapter_fault_at_stop':
                terminal_adapter_fault('WALL_DURATION_LIMIT')
            if proc.name == 'adapter' and scenario == 'adapter_fault_event_at_stop':
                (evidence / 'adapter/adapter_events.jsonl').write_text(json.dumps({
                    'run_id': RUN_ID, 'event': 'STATE', 'state': 'FAULT',
                    'fault': 'SENSOR_STAMP_OUTSIDE_CLOCK_WINDOW',
                    'monotonic_s': clock[0]}) + '\n')
            proc.code = -9 if sig == signal.SIGKILL else 0

        original_atomic = safety.atomic_private
        def atomic(path, record):
            if path.name == 'guard_heartbeat.json':
                beats.append(copy.deepcopy(record))
            return original_atomic(path, record)

        original_confirmation = safety.telemetry_confirmation
        def confirmation(*args, **kwargs):
            result = original_confirmation(*args, **kwargs)
            if scenario == 'summary_verification_past_hard':
                clock[0] = hard + .001
            elif scenario == 'fault_during_summary_verification':
                terminal_adapter_fault('PINNED_SOURCE_GID_CHANGED')
            elif scenario == 'cancel_during_summary_verification':
                write('cancel.request.json', {'run_id': RUN_ID})
            elif scenario == 'lease_lost_during_summary_verification':
                failure_injected[0] = True
            return result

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
            stack.enter_context(patch.object(session.threading, 'Thread', GuiThread))
            stack.enter_context(patch.object(session.time, 'monotonic', side_effect=lambda: clock[0]))
            stack.enter_context(patch.object(session.time, 'sleep', side_effect=sleep))
            stack.enter_context(patch.object(session.safety, 'read_lease', side_effect=lambda *_:
                not ((scenario == 'lease_lost_during_flush' and flush_started[0] is not None)
                     or (scenario == 'lease_lost_during_summary_verification' and failure_injected[0]))))
            stack.enter_context(patch.object(session.safety, 'atomic_private', side_effect=atomic))
            stack.enter_context(patch.object(session.safety, 'telemetry_confirmation', side_effect=confirmation))
            stack.enter_context(patch.object(session, 'adapter_arguments', return_value=(['fake-adapter'], {})))
            stack.enter_context(patch.object(session.visual, 'prepare_presentation_model',
                                            return_value={'presentation_model': '/synthetic/model.sdf'}))
            stack.enter_context(patch.object(session.visual, 'gazebo_asset_environment',
                                            return_value={'GAZEBO_MODEL_PATH': '/synthetic/models'}))
            stack.enter_context(patch.object(session.visual, 'visual_asset_readback', return_value={}))
            stack.enter_context(patch.object(session.visual, 'observation_world', return_value=('<sdf/>', {})))
            stack.enter_context(patch.object(session.visual, 'make_framebuffer_readable'))
            code = session.main()
        summary = json.loads((evidence / 'session_summary.json').read_text())
        commands = [json.loads(line) for line in (evidence / 'session_commands.jsonl').read_text().splitlines()]
        self.assertNotIn('source', [command['name'] for command in commands])
        self.assertFalse((evidence / 'authorization.json').exists())
        self.assertTrue(all(beat.get('adapter', {}).get('publisher_created') is not True for beat in beats))
        return code, summary, signals, beats, evidence, manifest, clock[0]

    def test_normal_180_second_prepare_stops_at_planned_time_and_verifies_flush(self):
        code, summary, signals, beats, evidence, manifest, now = self.run_session()
        self.assertEqual(code, 0, summary)
        self.assertEqual(summary['reason'], 'DURATION_LIMIT_REACHED')
        self.assertEqual(summary['telemetry_finalization']['status'], 'VERIFIED')
        safety.verify_telemetry_confirmation(summary, manifest, evidence)
        safety.verify_completion_timing(summary, manifest, now)
        plant_stop = next(at for name, sig, at in signals if name == 'bringup' and sig == signal.SIGKILL)
        observer_stop = next(at for name, sig, at in signals if name == 'observer' and sig == signal.SIGINT)
        self.assertGreaterEqual(plant_stop, 275.)
        self.assertLess(plant_stop, 275.051)
        self.assertLessEqual(plant_stop, observer_stop)
        self.assertLess(now, 280.)
        self.assertTrue(any(beat['state'] == 'FINALIZING' for beat in beats))

    def test_scheduler_delay_after_normal_target_can_finish_before_hard_deadline(self):
        code, summary, _, _, _, manifest, now = self.run_session('schedule_after_target')
        self.assertEqual(code, 0, summary)
        self.assertEqual(summary['telemetry_finalization']['status'], 'VERIFIED')
        safety.verify_completion_timing(summary, manifest, now)

    def test_scheduler_at_or_past_hard_deadline_never_reports_normal_success(self):
        for scenario in ('schedule_near_hard', 'schedule_past_hard'):
            with self.subTest(scenario=scenario):
                code, summary, signals, _, _, _, _ = self.run_session(scenario)
                self.assertEqual(code, 2, summary)
                self.assertRegex(summary['reason'], 'DEADLINE|WALL_DURATION_LIMIT|BUDGET_EXHAUSTED')
                self.assertNotEqual(summary['telemetry_finalization']['status'], 'VERIFIED')
                self.assertTrue(any(name == 'bringup' and sig == signal.SIGKILL for name, sig, _ in signals))

    def test_fault_at_target_or_racing_with_stop_remains_terminal(self):
        for scenario, reason in (('fault_at_target', 'SENSOR_CLOCK_SYNC_TIMEOUT'),
                                  ('adapter_fault_at_stop', 'WALL_DURATION_LIMIT'),
                                  ('adapter_fault_event_at_stop', 'ADAPTER_TERMINAL_FAULT_EVENT'),
                                  ('fault_during_summary_verification', 'PINNED_SOURCE_GID_CHANGED')):
            with self.subTest(scenario=scenario):
                code, summary, _, _, _, _, _ = self.run_session(scenario, duration=10.)
                self.assertEqual(code, 2, summary)
                self.assertIn(reason, summary['reason'])
                self.assertNotEqual(summary['reason'], 'DURATION_LIMIT_REACHED')

    def test_flush_or_summary_io_crossing_hard_deadline_fails_even_with_complete_telemetry(self):
        for scenario in ('flush_past_hard', 'summary_verification_past_hard'):
            with self.subTest(scenario=scenario):
                code, summary, _, _, evidence, _, _ = self.run_session(scenario, duration=10.)
                self.assertEqual(code, 2, summary)
                self.assertIn('WALL_DURATION_LIMIT', summary['reason'])
                self.assertNotEqual(summary['telemetry_finalization']['status'], 'VERIFIED')
                telemetry = json.loads((evidence / 'observer/telemetry_summary.json').read_text())
                self.assertEqual(telemetry['status'], 'TELEMETRY_COLLECTED')

    def test_fault_lease_loss_or_cancel_during_flush_cannot_become_success(self):
        for scenario in ('guard_fault_during_flush', 'lease_lost_during_flush', 'cancel_during_flush'):
            with self.subTest(scenario=scenario):
                code, summary, _, _, _, _, _ = self.run_session(scenario, duration=10.)
                self.assertNotEqual(code, 0, summary)
                self.assertNotEqual(summary['reason'], 'DURATION_LIMIT_REACHED')
                self.assertNotEqual(summary['telemetry_finalization']['status'], 'VERIFIED')

    def test_cancellation_and_host_lease_are_rechecked_after_summary_io(self):
        for scenario in ('cancel_during_summary_verification', 'lease_lost_during_summary_verification'):
            with self.subTest(scenario=scenario):
                code, summary, _, _, _, _, _ = self.run_session(scenario, duration=10.)
                self.assertNotEqual(code, 0, summary)
                self.assertRegex(summary['reason'], 'CANCEL|LEASE')
                self.assertNotEqual(summary['telemetry_finalization']['status'], 'VERIFIED')

    def test_observer_nonzero_timeout_or_bad_summary_is_never_verified(self):
        for scenario in ('observer_nonzero', 'observer_timeout', 'summary_missing',
                         'summary_corrupt', 'summary_wrong_run', 'summary_fault'):
            with self.subTest(scenario=scenario):
                code, summary, signals, _, _, manifest, now = self.run_session(scenario, duration=10.)
                self.assertEqual(code, 2, summary)
                self.assertNotEqual(summary['telemetry_finalization']['status'], 'VERIFIED')
                if scenario == 'observer_timeout':
                    self.assertIn(('observer', signal.SIGKILL), [(name, sig) for name, sig, _ in signals])
                self.assertLess(now, manifest['deadline_plan']['hard_deadline_monotonic_s'])

    def test_xvfb_preserves_early_normal_completion_and_no_source(self):
        code, summary, _, _, _, manifest, now = self.run_session(duration=10., gui_mode='xvfb')
        self.assertEqual(code, 0, summary)
        self.assertEqual(summary['gui_mode'], 'xvfb')
        self.assertEqual(summary['telemetry_finalization']['status'], 'VERIFIED')
        safety.verify_completion_timing(summary, manifest, now)


if __name__ == '__main__':
    unittest.main()
