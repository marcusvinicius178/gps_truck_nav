"""Synthetic offline tests: no ROS, simulator, actuator or operational approval."""

import json
import math
from pathlib import Path
import signal
import sys
import tempfile
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import patch


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools/auto_tuning'))
import commissioning_source as source
from commissioning_observer import MATCH_WINDOW_S, Telemetry, closest


class ReferenceCadenceTests(unittest.TestCase):
    def test_equal_stamp_and_command_skip_reference_only(self):
        cadence = source.StampedReferenceCadence()
        stamp = cadence.prepare(10., .1, 0.)
        self.assertEqual(stamp, 10_000_000_000)
        self.assertEqual(cadence.count, 0)
        cadence.commit(stamp, .1, 0.)
        for _ in range(20):
            self.assertIsNone(cadence.prepare(10., .1, -0.))
        self.assertEqual(cadence.count, 1)
        self.assertEqual(cadence.last_stamp_ns, stamp)

    def test_serialized_stamp_identity_handles_distinct_float_collision(self):
        cadence = source.StampedReferenceCadence()
        first, second = .1, math.nextafter(.1, math.inf)
        self.assertNotEqual(first, second)
        self.assertEqual(round(first * 1e9), round(second * 1e9))
        cadence.commit(cadence.prepare(first, .1, 0.), .1, 0.)
        self.assertIsNone(cadence.prepare(second, .1, 0.))
        self.assertEqual(cadence.last_stamp_ns, 100_000_000)

    def test_distinct_real_stamp_advances_without_fabricated_increment(self):
        cadence = source.StampedReferenceCadence()
        for sim in (21.657834, 21.741159, 21.847815, 21.947805):
            stamp = cadence.prepare(sim, 0., 0.)
            self.assertEqual(stamp, round(sim * 1e9))
            cadence.commit(stamp, 0., 0.)
        self.assertEqual(cadence.count, 4)

    def test_conflicting_command_at_same_wire_stamp_fails_closed(self):
        for speed, yaw in ((.2, 0.), (.1, .001)):
            cadence = source.StampedReferenceCadence()
            cadence.commit(cadence.prepare(10., .1, 0.), .1, 0.)
            with self.assertRaisesRegex(source.SourceError, 'Conflicting reference command'):
                cadence.prepare(10., speed, yaw)
            self.assertEqual(cadence.count, 1)
            self.assertEqual(cadence.last_command, (.1, 0.))

    def test_invalid_stamps_and_wire_regression_cannot_commit(self):
        for sim in (math.nan, math.inf, -math.inf, -1., True, 1e308, 2_147_483_648.):
            cadence = source.StampedReferenceCadence()
            with self.subTest(sim=sim), self.assertRaises(source.SourceError):
                cadence.prepare(sim, 0., 0.)
            self.assertEqual(cadence.count, 0)
        cadence = source.StampedReferenceCadence()
        cadence.commit(cadence.prepare(10., 0., 0.), 0., 0.)
        with self.assertRaisesRegex(source.SourceError, 'regressed'):
            cadence.prepare(9.999999999, 0., 0.)
        self.assertEqual(cadence.last_stamp_ns, 10_000_000_000)

    def test_invalid_commands_fail_even_without_a_clock(self):
        for speed, yaw in ((math.nan, 0.), (0., math.inf), (True, 0.), (0., False)):
            with self.subTest(speed=speed, yaw=yaw), self.assertRaises(source.SourceError):
                source.StampedReferenceCadence().prepare(None, speed, yaw)
        with self.assertRaisesRegex(source.SourceError, 'requires an observed simulation clock'):
            source.StampedReferenceCadence().prepare(None, .1, 0.)
        self.assertIsNone(source.StampedReferenceCadence().prepare(None, 0., 0.))

    def test_prepare_does_not_commit_or_consume_reference(self):
        cadence = source.StampedReferenceCadence()
        self.assertEqual(cadence.prepare(10., 0., 0.), 10_000_000_000)
        self.assertIsNone(cadence.last_stamp_ns)
        self.assertIsNone(cadence.last_command)
        self.assertEqual(cadence.count, 0)

    def test_reference_filter_does_not_launder_matching_coverage(self):
        old = Telemetry('straight', 'synthetic', lambda _: None, lambda _: None)
        new = Telemetry('straight', 'synthetic', lambda _: None, lambda _: None)
        cadence = source.StampedReferenceCadence()
        for index, sim in enumerate((10., 10., 10.12, 10.12, 10.24, 10.24)):
            now = 100 + index * .05
            old.observe_reference(sim, 'rear_axle_nav', .1, 0., now)
            stamp = cadence.prepare(sim, .1, 0.)
            if stamp is not None:
                new.observe_reference(stamp / 1e9, 'rear_axle_nav', .1, 0., now)
                cadence.commit(stamp, .1, 0.)
        self.assertEqual(old.counts['reference_invalid'], 3)
        self.assertEqual(new.counts['reference_invalid'], 0)
        self.assertEqual([r['stamp_s'] for r in old.references], [r['stamp_s'] for r in new.references])
        self.assertEqual(MATCH_WINDOW_S, .05)
        for odom_stamp in (10., 10.04, 10.06, 10.12, 10.18, 10.24, 10.30):
            left, right = closest(old.references, odom_stamp), closest(new.references, odom_stamp)
            self.assertEqual(left is None, right is None)
            if left:
                self.assertEqual(left['stamp_s'], right['stamp_s'])
        self.assertIsNone(closest(new.references, 10.06))
        self.assertIsNone(closest(new.references, 10.18))
        # The receiver remains strict; it still rejects a duplicate if another
        # publisher or a future regression emits one.
        new.observe_reference(10.24, 'rear_axle_nav', .1, 0., 101.)
        self.assertEqual(new.counts['reference_invalid'], 1)
        self.assertEqual(new.counts['reference_nonadvancing_stamp'], 1)

    def test_arming_requalification_same_stamp_keeps_zero_reference(self):
        timeline = source.SourceTimeline('straight', 100.)
        cadence = source.StampedReferenceCadence()
        timeline.observe_clock(10., 100.)
        sent = 0
        for index, armed in enumerate((False, True, False, True)):
            command = timeline.tick(100. + index * .05, armed)
            self.assertEqual(command, (0., 0.))
            stamp = cadence.prepare(timeline.sim, *command)
            if stamp is not None:
                cadence.commit(stamp, *command)
                sent += 1
        self.assertEqual(sent, 1)
        self.assertFalse(timeline.motion_requested)
        self.assertEqual(timeline.started_wall, 100.)


class ReferenceRuntimeTests(unittest.TestCase):
    def run_source(self, samples, *, fail_reference_at=None, fail_twist_at=None, alter_tick=None):
        """Run the production execute path exclusively with local ROS stand-ins.

        Authorization/lease reads are replaced by test functions; no operational
        approval document, control publisher, or ROS initialization is created.
        """
        class Twist:
            def __init__(self):
                self.linear = SimpleNamespace(x=0., y=0., z=0.)
                self.angular = SimpleNamespace(x=0., y=0., z=0.)

        class TwistStamped:
            def __init__(self):
                self.header = SimpleNamespace(stamp=SimpleNamespace(sec=0, nanosec=0), frame_id='')
                self.twist = Twist()

        with tempfile.TemporaryDirectory(prefix='reference-cadence-synthetic.') as tmp:
            root = Path(tmp)
            args = SimpleNamespace(run_id='f' * 32, trial='straight', evidence_dir=root / 'source',
                                   approval_file=root / 'unused', lease_file=root / 'unused',
                                   adapter_heartbeat=root / 'adapter.json')
            args.adapter_heartbeat.touch()
            wall, callbacks, handlers = [100.], {}, {}
            state = {'index': 0, 'ok': True, 'armed': False, 'destroyed': False}
            twists, references, order = [], [], []
            attempts = {'twist': 0, 'reference': 0}
            observer = Telemetry('straight', 'synthetic', lambda _: None, lambda _: None)

            class Node:
                def create_publisher(self, _kind, topic, _qos):
                    def publish(message):
                        if topic == '/commissioning/cmd_vel':
                            attempts['twist'] += 1
                            order.append('twist_attempt')
                            if attempts['twist'] == fail_twist_at:
                                raise RuntimeError('injected Twist publication failure')
                            twists.append((wall[0], message.linear.x, message.angular.z))
                        elif topic == '/commissioning/reference':
                            attempts['reference'] += 1
                            order.append('reference_attempt')
                            if attempts['reference'] == fail_reference_at:
                                raise RuntimeError('injected reference publication failure')
                            stamp = message.header.stamp.sec + message.header.stamp.nanosec / 1e9
                            references.append((stamp, message.twist.linear.x, message.twist.angular.z))
                            observer.observe_reference(stamp, message.header.frame_id, message.twist.linear.x,
                                                       message.twist.angular.z, wall[0])
                        else:
                            raise AssertionError('Unexpected publisher topic: ' + topic)
                    return SimpleNamespace(publish=publish)

                def create_subscription(self, _kind, topic, callback, _qos):
                    callbacks[topic] = callback
                    return topic

                def destroy_node(self):
                    state['destroyed'] = True

            rclpy = ModuleType('rclpy')
            rclpy.init = lambda **_: None
            rclpy.create_node = lambda _: Node()
            rclpy.ok = lambda: state['ok']
            rclpy.shutdown = lambda: state.update(ok=False)

            def spin(_node, timeout_sec):
                self.assertEqual(timeout_sec, .01)
                index = state['index']
                self.assertLess(index, len(samples), 'Source unexpectedly retried after the last fixture')
                sim, state['armed'] = samples[index]
                wall[0] += .05
                if sim is not None:
                    sec, nano = divmod(round(sim * 1e9), 1_000_000_000)
                    callbacks['/clock'](SimpleNamespace(clock=SimpleNamespace(sec=sec, nanosec=nano)))
                state['index'] += 1
                if state['index'] == len(samples):
                    handlers[signal.SIGTERM](signal.SIGTERM, None)

            rclpy.spin_once = spin
            qos = ModuleType('rclpy.qos')
            qos.QoSProfile = lambda **kwargs: kwargs
            qos.ReliabilityPolicy = SimpleNamespace(RELIABLE=1)
            qos.DurabilityPolicy = SimpleNamespace(VOLATILE=1)
            qos.qos_profile_sensor_data = object()
            geometry = ModuleType('geometry_msgs.msg')
            geometry.Twist, geometry.TwistStamped = Twist, TwistStamped
            rosgraph = ModuleType('rosgraph_msgs.msg')
            rosgraph.Clock = object
            modules = {'rclpy': rclpy, 'rclpy.qos': qos,
                       'geometry_msgs': ModuleType('geometry_msgs'), 'geometry_msgs.msg': geometry,
                       'rosgraph_msgs': ModuleType('rosgraph_msgs'), 'rosgraph_msgs.msg': rosgraph}
            original_tick = source.SourceTimeline.tick

            def tick(timeline, now, armed):
                value = original_tick(timeline, now, armed)
                return alter_tick(state['index'], value) if alter_tick else value

            with patch.dict(sys.modules, modules), \
                    patch.object(source, 'approval_record', return_value={'fixture': 'no operational approval'}), \
                    patch.object(source, 'lease_fresh', return_value=100.), \
                    patch.object(source, 'adapter_state', side_effect=lambda *_: 'ARMED' if state['armed'] else 'ARMING'), \
                    patch.object(source.time, 'monotonic', side_effect=lambda: wall[0]), \
                    patch.object(source.signal, 'signal', side_effect=lambda sig, fn: handlers.update({sig: fn})), \
                    patch.object(source.SourceTimeline, 'tick', tick):
                status = source.execute(args)
            summary = json.loads((args.evidence_dir / 'source_summary.json').read_text())
            records = [json.loads(line) for line in
                       (args.evidence_dir / 'source_commands.jsonl').read_text().splitlines()]
            heartbeat = json.loads((args.evidence_dir / 'source_heartbeat.json').read_text())
            return SimpleNamespace(status=status, summary=summary, records=records, heartbeat=heartbeat,
                                   twists=twists, references=references, attempts=attempts, order=order,
                                   observer=observer, state=state)

    def test_20hz_twists_continue_with_10hz_advancing_reference(self):
        samples = [(10. + (index // 2) * .1, True) for index in range(40)]
        result = self.run_source(samples)
        self.assertEqual(result.status, 0)
        self.assertEqual(len(result.twists), 41)  # 40 periodic sends + existing final best-effort zero.
        self.assertEqual(len(result.references), 20)
        self.assertEqual(result.summary['command_count'], 40)
        self.assertEqual(result.summary['reference_count'], 20)
        self.assertEqual([r['reference_published'] for r in result.records], [True, False] * 20)
        self.assertEqual([r['reference_count'] for r in result.records], [i // 2 + 1 for i in range(40)])
        self.assertTrue(any(value[1] > 0 for value in result.twists))
        for previous, current in zip(result.twists[:39], result.twists[1:40]):
            self.assertAlmostEqual(current[0] - previous[0], .05)
        self.assertEqual(result.observer.counts['reference_invalid'], 0)
        self.assertEqual(result.observer.counts['stamped_reference'], 20)
        self.assertTrue(result.state['destroyed'])

    def test_missing_initial_clock_does_not_create_reference(self):
        result = self.run_source([(None, False), (10., False), (10., True), (10., False)])
        self.assertEqual(result.status, 0)
        self.assertEqual(result.summary['command_count'], 4)
        self.assertEqual(result.summary['reference_count'], 1)
        self.assertEqual([r['reference_published'] for r in result.records], [False, True, False, False])
        self.assertTrue(all(v == w == 0 for _, v, w in result.twists))

    def test_same_stamp_conflict_aborts_before_next_twist(self):
        result = self.run_source([(10., True), (10., True), (10.1, True)],
                                 alter_tick=lambda index, value: (.1, 0.) if index == 2 else value)
        self.assertEqual(result.status, 3)
        self.assertIn('Conflicting reference command', result.summary['error'])
        self.assertEqual(result.summary['command_count'], 1)
        self.assertEqual(result.summary['reference_count'], 1)
        self.assertEqual(result.state['index'], 2)
        self.assertEqual(len(result.twists), 2)  # First zero and final best-effort zero only.
        self.assertTrue(all(v == w == 0 for _, v, w in result.twists))

    def test_reference_publish_failure_aborts_without_commit_or_retry(self):
        result = self.run_source([(10., True), (10., True), (10.1, True), (10.2, True)],
                                 fail_reference_at=2)
        self.assertEqual(result.status, 3)
        self.assertIn('injected reference publication failure', result.summary['error'])
        self.assertEqual(result.state['index'], 3)
        self.assertEqual(result.attempts['reference'], 2)
        self.assertEqual(result.summary['reference_count'], 1)
        self.assertEqual(result.heartbeat['reference_count'], 1)
        self.assertEqual(result.heartbeat['state'], 'FAULT')
        self.assertEqual(result.twists[-1][1:], (0., 0.))
        self.assertFalse(result.summary['physical_stop_verified'])
        self.assertFalse(result.summary['dynamic_validation_complete'])

    def test_reference_failure_after_nonzero_twist_keeps_fault_and_completed_cycle_counts(self):
        result = self.run_source([(10., True), (10.1, True), (10.2, True), (10.3, True)],
                                 fail_reference_at=3)
        self.assertEqual(result.status, 3)
        self.assertIn('injected reference publication failure', result.summary['error'])
        self.assertEqual(result.state['index'], 3)  # No next clock/tick or publication retry.
        self.assertEqual(result.attempts['reference'], 3)
        self.assertEqual(result.attempts['twist'], 4)
        self.assertEqual(len(result.twists), 4)
        self.assertGreater(result.twists[-2][1], 0.)
        self.assertAlmostEqual(result.twists[-2][1], .02)
        self.assertEqual(result.twists[-1][1:], (0., 0.))  # Existing best-effort final zero.
        self.assertEqual(result.order[-3:], ['twist_attempt', 'reference_attempt', 'twist_attempt'])
        # These existing counters describe fully logged cycles, not a total of
        # actuator submissions or DDS deliveries. The failed cycle's nonzero
        # Twist was submitted before its reference failed and cannot be erased
        # from the safety interpretation by the smaller completed-cycle count.
        self.assertEqual(len(result.records), 2)
        self.assertEqual(result.summary['command_count'], 2)
        self.assertEqual(result.summary['reference_count'], 2)
        self.assertEqual(result.heartbeat['command_count'], 2)
        self.assertEqual(result.heartbeat['reference_count'], 2)
        self.assertEqual(len(result.references), 2)
        self.assertEqual(result.heartbeat['state'], 'FAULT')
        self.assertIn('injected reference publication failure', result.heartbeat['fault'])
        self.assertFalse(result.summary['physical_stop_verified'])
        self.assertFalse(result.summary['dynamic_validation_complete'])
        self.assertFalse(result.summary['mission_ready'])

    def test_twist_publish_failure_does_not_emit_or_commit_reference(self):
        result = self.run_source([(10., True), (10.1, True)], fail_twist_at=1)
        self.assertEqual(result.status, 3)
        self.assertIn('injected Twist publication failure', result.summary['error'])
        self.assertEqual(result.attempts['reference'], 0)
        self.assertEqual(result.summary['reference_count'], 0)
        self.assertEqual(result.summary['command_count'], 0)
        self.assertEqual(result.references, [])
        self.assertEqual(result.twists[-1][1:], (0., 0.))

    def test_clock_regression_aborts_without_another_reference(self):
        result = self.run_source([(10., True), (9.99, True), (10.1, True)])
        self.assertEqual(result.status, 3)
        self.assertIn('Simulation clock regressed', result.summary['error'])
        self.assertEqual(result.summary['reference_count'], 1)
        self.assertEqual(result.summary['command_count'], 1)


if __name__ == '__main__':
    unittest.main()
