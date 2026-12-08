"""DDS-5F offline. Resolve the real launch actions with inert ROS constructors."""

import contextlib
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

import test_commissioning_host as fixtures
from test_costmap_parameter_contract import description

host, session = fixtures.host, fixtures.session
RATE = 'gazebo_clock_rate_hz'
PREPARE = {'mode': 'prepare', 'navigation_profile': 'candidate20kmh'}
ORIGINAL = ['gzserver', '--verbose', '/evidence/observation_world.world',
            '-s', 'libgazebo_ros_init.so']
OVERRIDE = ['--ros-args', '--param', 'gazebo:publish_rate:=50.0', '--']


def resolve(value, context):
    if isinstance(value, str):
        return value
    if value.kind != 'LaunchConfiguration':
        raise AssertionError(value.kind)
    key, = value.args
    return context[key] if key in context else value.kwargs['default']


def defaults(actions, context):
    for action in actions:
        if action.kind == 'DeclareLaunchArgument':
            key, = action.args
            context.setdefault(key, action.kwargs['default_value'])
            if key == RATE:
                assert action.kwargs['choices'] == ['default', '50.0']


def simulation(context):
    actions = description('truck_simulation_launch.py').args[0]
    defaults(actions, context)
    servers = []
    for action in actions:
        if action.kind == 'OpaqueFunction':
            function = action.kwargs['function']
            if function.__name__ != 'gazebo_server':
                continue
            # Only substitute LaunchConfiguration.perform. Execute the real
            # deferred function and inspect its returned ExecuteProcess argv.
            with patch('test_costmap_parameter_contract.Captured.perform', resolve, create=True):
                servers.extend(function(context))
        elif action.kind == 'ExecuteProcess':
            if action.kwargs['cmd'] == ['gzclient', '--verbose']:
                continue
            servers.append(action)
    server, = servers
    assert server.kind == 'ExecuteProcess' and not server.kwargs.get('shell', False)
    return [resolve(token, context) for token in server.kwargs['cmd']]


def full_launch(arguments):
    actions = description('gps_waypoint_follower.launch.py').args[0]
    context = dict(token.split(':=', 1) for token in arguments)
    defaults(actions, context)
    results = []
    for action in actions:
        if action.kind == 'SetLaunchConfiguration':
            key, value = action.args
            if key == 'params_file':
                if context['use_ackermann_bt'] == 'true':
                    # RewrittenYaml produces a temporary path at runtime.
                    context[key] = '/tmp/rewritten.yaml'
            else:
                context[key] = resolve(value, context)
        if action.kind == 'IncludeLaunchDescription':
            passed = dict(action.kwargs['launch_arguments'])
            if action.args[0].args[0].endswith('/truck_simulation_launch.py'):
                results.append(simulation({k: resolve(v, context) for k, v in passed.items()}))
            else:
                assert RATE not in passed
    result, = results
    return result


class ClockLaunchTests(unittest.TestCase):
    def test_only_change_from_prepare_to_candidate_is_scoped_gazebo_override(self):
        original = session.bringup_arguments(PREPARE)
        candidate = session.bringup_arguments({**PREPARE, RATE: 50.0})
        self.assertEqual(original, [
            'ros2', 'launch', 'truck_bringup', 'gps_waypoint_follower.launch.py',
            'use_gzclient:=false', 'use_rviz:=false', 'use_mapviz:=false', 'use_gpu:=false',
            'use_xcb:=true', 'publish_legacy_cloud_tf:=false', 'use_ackermann_bt:=true',
            'actuation_routing:=isolated', 'world:=/evidence/observation_world.world',
            'localization_params_file:=/opt/auto_tuning/config/dual_ekf_navsat_gate0.yaml',
            'robot_description_file:=/opt/auto_tuning/config/plant_candidate/urdf/arocs_truck_candidate.urdf',
            'params_file:=/opt/auto_tuning/config/plant_candidate/navigation/candidate20kmh.yaml'])
        self.assertEqual(candidate, original + [RATE + ':=50.0'])
        self.assertEqual(full_launch(original[4:]), ORIGINAL)
        self.assertEqual(full_launch(candidate[4:]), ORIGINAL + OVERRIDE)
        self.assertEqual(session.bringup_arguments({**PREPARE, 'mode': 'execute'}), original)
        self.assertEqual(session.bringup_arguments({**PREPARE, 'temporal_trace_enabled': True}), original)

    def test_no_profile_inherits_override_and_other_profiles_reject_opt_in(self):
        for profile in session.phase.NAVIGATION_PROFILES:
            with self.subTest(profile=profile):
                args = session.phase.navigation_arguments(profile) + ['actuation_routing:=isolated']
                expected = ORIGINAL.copy()
                expected[2] = args[0].split(':=', 1)[1]
                self.assertEqual(full_launch(args), expected)
                if profile != 'candidate20kmh':
                    with self.assertRaises(ValueError):
                        full_launch(args + [RATE + ':=50.0'])

    def test_legacy_routing_and_lookalike_profile_cannot_select_candidate(self):
        args = session.bringup_arguments({**PREPARE, RATE: 50.0})[4:]
        for replacement in ('actuation_routing:=legacy', 'params_file:=/tmp/candidate20kmh.yaml'):
            with self.subTest(replacement=replacement), self.assertRaises(ValueError):
                full_launch(args + [replacement])

    def test_standalone_preserves_world_token_and_needs_profile_for_override(self):
        world = '/path with spaces/$(literal).world'
        self.assertEqual(simulation({'world': world}), ORIGINAL[:2] + [world] + ORIGINAL[3:])
        with self.assertRaises(ValueError):
            simulation({'world': world, RATE: '50.0'})

    def test_invalid_launch_values_never_become_argv(self):
        args = session.bringup_arguments(PREPARE)[4:]
        for value in ('', '0', '-1', '50', '50.00', 'nan', 'inf', '50.0 --remap x:=y'):
            with self.subTest(value=value), self.assertRaises(ValueError):
                full_launch(args + [RATE + ':=' + value])

    def test_session_rejects_wrong_profile_and_non_double_or_unreviewed_rate(self):
        for profile in ('canonical', '20kmh', '25kmh', 'candidate25kmh'):
            with self.assertRaises(ValueError):
                session.bringup_arguments({**PREPARE, 'navigation_profile': profile, RATE: 50.0})
        for value in (None, False, 50, '50.0', 0., -1., 49.9, float('nan'), float('inf'), []):
            with self.subTest(value=value), self.assertRaises(ValueError):
                session.bringup_arguments({**PREPARE, RATE: value})

    def test_execute_manifest_fails_before_authorization_or_process_start(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'manifest.json'
            path.write_text(json.dumps({**PREPARE, 'mode': 'execute', RATE: 50.0}))
            with patch.object(sys, 'argv', ['session', '--manifest', str(path)]), \
                    patch.object(session.subprocess, 'Popen') as start, \
                    patch.object(session.safety, 'verify_authorization') as authorize:
                with self.assertRaisesRegex(ValueError, 'DDS-5F'):
                    session.main()
                start.assert_not_called()
                authorize.assert_not_called()


class ClockHostTests(unittest.TestCase):
    setUp = fixtures.CommissioningHostTests.setUp
    args = fixtures.CommissioningHostTests.args
    run_host = fixtures.CommissioningHostTests.run_host

    def test_prepare_cli_only_accepts_reviewed_value_and_execute_has_no_option(self):
        common = ['--repo', 'repo', '--build-dir', 'build', '--probe-dir', 'probe', '--output-dir', 'out']
        execute = ['execute', *common, '--prepare-dir', 'prep', '--watchdog-proof-dir', 'proof',
                   '--authorization', 'unused']
        option = '--gazebo-clock-rate-hz'
        with patch.object(host, 'run', return_value=0) as run, contextlib.redirect_stderr(io.StringIO()):
            host.main(['prepare', *common])
            self.assertIsNone(run.call_args.args[0].gazebo_clock_rate_hz)
            host.main(['prepare', *common, option, '50.0'])
            self.assertEqual(run.call_args.args[0].gazebo_clock_rate_hz, '50.0')
            run.reset_mock()
            for argv in (execute + [option, '50.0'], ['prepare', *common, option, 'nan'],
                         ['prepare', *common, option, '10.0'], ['prepare', *common, option]):
                with self.assertRaises(SystemExit) as error:
                    host.main(argv)
                self.assertEqual(error.exception.code, 2)
            run.assert_not_called()

    def test_direct_invalid_request_fails_before_host_setup(self):
        for mode, rate in (('execute', '50.0'), ('prepare', True), ('prepare', '51.0')):
            with patch.object(host.phase, 'Runner') as runner, self.assertRaises(host.phase.PhaseError):
                host.run(self.args(operation=mode, gazebo_clock_rate_hz=rate))
            runner.assert_not_called()

    def test_manifest_to_server_with_trace_and_no_execution_proof(self):
        args = self.args(gazebo_clock_rate_hz='50.0', temporal_trace=True)
        code, report = self.run_host(args)
        self.assertEqual(code, 0)
        state = json.loads((args.output_dir / 'manifest.json').read_text())
        for record in (state, report):
            self.assertIs(type(record[RATE]), float)
            self.assertEqual(record[RATE], 50.0)
            self.assertTrue(record['temporal_trace_enabled'])
        self.assertEqual(full_launch(session.bringup_arguments(state)[4:]), ORIGINAL + OVERRIDE)
        self.assertEqual(report['actuator_publishers_created'], 0)
        self.assertFalse((args.output_dir / 'authorization.template.json').exists())
        with self.assertRaisesRegex(host.phase.PhaseError, 'Experimental clock'):
            host.verify_preparation(report, fixtures.SOURCE, fixtures.IMAGE)

    def test_default_manifest_and_report_omit_experiment(self):
        args = self.args()
        code, report = self.run_host(args)
        self.assertEqual(code, 0)
        self.assertNotIn(RATE, report)
        self.assertNotIn(RATE, json.loads((args.output_dir / 'manifest.json').read_text()))


if __name__ == '__main__':
    unittest.main()
