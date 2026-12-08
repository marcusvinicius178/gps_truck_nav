"""Characterize dynamic temporal fail-safety with the actual, unchanged C++ guard.

All clocks, callbacks, commands and files in these tests are SYNTHETIC. These
tests do not initialize ROS, start Docker/Gazebo, publish commands, authorize a
session, or prove any movement or containment on the user's host.
"""

import importlib.util
import json
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]
SOURCE = r'''
#include "guard.hpp"
#include <iostream>
#include <vector>
using namespace commissioning;
#define CHECK(x) do {if (!(x)) {std::cerr << __LINE__ << ": " << #x << "\n"; return 1;}} while(0)

Geometry geometry() {
  return {6.816500073351341, 2.598120190224205, -1.299, 20,
    .4797896546711007, -.524, .524, -.524, .524};
}
std::array<double, 6> cmd(double v = 0) {return {v, 0, 0, 0, 0, 0};}
void graph(Guard & g, double t) {g.observe_graph(t, true, "source", "self", "plugin", "");}
void sample(Guard & g, double t, double s) {
  g.observe_clock(s, t); g.observe_odom(s, t, 0, 0, 0, 0);
  g.observe_joints(s, t, 0, 0); graph(g, t);
}
Guard warm(double end = 100, double sim = 20) {
  Guard g(geometry(), true, end - 1.5, 120);
  for (int i = 0; i <= 30; ++i) {
    const double elapsed = (30 - i) * .05;
    sample(g, end - elapsed, sim - elapsed);
    g.command(cmd(), "source", end - elapsed, end - elapsed);
    g.poll(end - elapsed, end - elapsed);
  }
  return g;
}
void sensor(Guard & g, int kind, double t, double s) {
  if (kind == 0) {g.observe_clock(s, t);}
  if (kind == 1) {g.observe_odom(s, t, 0, 0, 0, 0);}
  if (kind == 2) {g.observe_joints(s, t, 0, 0);}
}

int main(int argc, char ** argv) {
  if (argc != 2) {return 2;}
  const std::string test = argv[1];
  auto g = warm();
  CHECK(g.state == "ARMED" && !g.motion_committed);
  if (test == "all_24_coherent_callback_command_orders") {
    // Every intermediate snapshot, including those seen by the command,
    // remains within the unchanged window. No ROS scheduling is simulated.
    std::vector<int> order{0, 1, 2, 3};
    unsigned cases = 0;
    do {
      auto h = warm(); CHECK(h.command(cmd(.3), "source", 100, 100));
      double t = 100.001;
      for (int kind : order) {
        if (kind == 3) {CHECK(h.command(cmd(.3), "source", t, t));}
        else {sensor(h, kind, t, 20.05);}
        h.poll(t, t); CHECK(h.state == "ARMED" && h.fault_reason.empty());
        t += .001;
      }
      CHECK(h.motion_committed && h.clock.stamp == h.odom.stamp && h.odom.stamp == h.joints.stamp);
      ++cases;
    } while (std::next_permutation(order.begin(), order.end()));
    CHECK(cases == 24);
  } else if (test == "all_24_future_callback_command_orders_after_commit") {
    std::vector<int> order{0, 1, 2, 3};
    unsigned cases = 0, terminal_orders = 0;
    do {
      auto h = warm(); CHECK(h.command(cmd(.3), "source", 100, 100));
      bool clock_seen = false, fault_expected = false;
      double t = 100.001;
      for (int kind : order) {
        if (kind == 3) {
          // Before an unseen bad sample, only the previous locally observed
          // snapshot can be checked. After detection no output is permitted.
          CHECK(h.command(cmd(.3), "source", t, t) == !fault_expected);
        } else {
          if (kind != 0 && !clock_seen) {fault_expected = true;}
          sensor(h, kind, t, 20.12);
          clock_seen |= kind == 0;
        }
        h.poll(t, t);
        CHECK((h.state == "FAULT") == fault_expected);
        t += .001;
      }
      CHECK(h.clock.stamp == h.odom.stamp && h.odom.stamp == h.joints.stamp);
      CHECK(h.clock_sync_episodes == 0 && h.clock_sync_recoveries == 0 && !h.clock_sync_pending);
      if (fault_expected) {
        CHECK(h.fault_reason == "SENSOR_STAMP_OUTSIDE_CLOCK_WINDOW");
        CHECK(!h.command(cmd(), "source", t, t)); ++terminal_orders;
      }
      ++cases;
    } while (std::next_permutation(order.begin(), order.end()));
    CHECK(cases == 24 && terminal_orders == 16);
  } else if (test == "all_24_future_callback_zero_orders_before_commit") {
    std::vector<int> order{0, 1, 2, 3};
    unsigned cases = 0, requalified_orders = 0;
    do {
      auto h = warm(); double t = 100.001;
      for (int kind : order) {
        if (kind == 3) {
          const bool pending_or_requalifying = h.clock_sync_pending || h.state == "ARMING";
          const bool accepted = h.command(cmd(), "source", t, t);
          if (pending_or_requalifying) {CHECK(!accepted);}
        } else {sensor(h, kind, t, 20.12);}
        h.poll(t, t); CHECK(h.fault_reason.empty() && !h.motion_committed);
        t += .001;
      }
      CHECK(!h.clock_sync_pending);
      if (h.clock_sync_episodes) {
        CHECK(h.state == "ARMING" && h.clock_sync_recoveries == 1);
        CHECK(!h.standstill_observed(t)); ++requalified_orders;
      } else {CHECK(h.state == "ARMED");}
      ++cases;
    } while (std::next_permutation(order.begin(), order.end()));
    CHECK(cases == 24 && requalified_orders == 16);
  } else if (test == "nonzero_blocked_for_each_pending_sensor_before_commit") {
    for (int kind : {1, 2}) {
      auto h = warm(); sensor(h, kind, 100.001, 20.12);
      CHECK(h.clock_sync_pending && h.state == "ARMING");
      CHECK(!h.command(cmd(.3), "source", 100.002, 100.002));
      CHECK(h.fault_reason == "NONZERO_BEFORE_EXPLICIT_SESSION_ARMED" && !h.motion_committed);
    }
  } else if (test == "synthetic_terminal_snapshot_does_not_identify_fault_callback") {
    // User-reported terminal numbers, with a SYNTHETIC warm-up. This is not a
    // replay of the unavailable host log or a reconstruction of its 11 outputs.
    constexpr double clock_at = 27522.087154093;
    auto h = warm(clock_at, 22.617738);
    CHECK(h.command(cmd(.0273306), "source", clock_at, clock_at));
    CHECK(h.command(cmd(.0769923), "source", 27522.148661527, 27522.148661527));
    h.observe_odom(22.731060, 27522.169120482, .002618, 0, .000666, 0);
    CHECK(h.state == "FAULT" && h.fault_reason == "SENSOR_STAMP_OUTSIDE_CLOCK_WINDOW");
    CHECK(h.joints.stamp == 22.617738);  // Fault already exists before the next callback.
    h.observe_joints(22.731060, 27522.169151042, 0, 0);
    h.poll(27522.169166742, 27522.169166742);
    CHECK(h.clock.received == clock_at && h.odom.received == 27522.169120482);
    CHECK(h.joints.received == 27522.169151042 && h.motion_committed);
    CHECK(std::abs(h.clock.stamp - h.odom.stamp + .113322) < 1e-10);
    CHECK(h.clock_sync_episodes == 0 && !h.clock_sync_pending);
    CHECK(!h.command(cmd(.3), "source", 27522.170, 27522.170));
  } else if (test == "fault_snapshot_can_become_coherent_without_recovery") {
    CHECK(g.command(cmd(.3), "source", 100, 100));
    g.observe_odom(20.12, 100.001, 0, 0, 0, 0);
    CHECK(g.state == "FAULT");
    g.observe_clock(20.12, 100.002); g.observe_joints(20.12, 100.003, 0, 0);
    CHECK(g.health(100.004, 100.004).empty());
    g.poll(100.004, 100.004);
    CHECK(g.state == "FAULT" && !g.observations_ready(100.004, 100.004));
    CHECK(!g.command(cmd(.3), "source", 100.005, 100.005));
    CHECK(g.fault_reason == "SENSOR_STAMP_OUTSIDE_CLOCK_WINDOW");
  } else if (test == "first_fault_reason_survives_later_invalid_callback") {
    CHECK(g.command(cmd(.3), "source", 100, 100));
    g.observe_odom(20.12, 100.001, 0, 0, 0, 0);
    g.observe_joints(-1, 100.002, 0, 0);
    CHECK(g.state == "FAULT" && g.fault_reason == "SENSOR_STAMP_OUTSIDE_CLOCK_WINDOW");
  } else if (test == "zero_after_commit_does_not_restore_premotion_budget") {
    CHECK(g.command(cmd(.3), "source", 100, 100));
    CHECK(g.command(cmd(), "source", 100.001, 100.001));
    g.observe_joints(20.12, 100.002, 0, 0);
    CHECK(g.motion_committed && g.state == "FAULT" && !g.clock_sync_pending);
    CHECK(g.clock_sync_episodes == 0 && g.clock_sync_recoveries == 0);
  } else if (test == "future_window_inside_and_outside_on_both_sensors") {
    for (int kind : {1, 2}) {
      auto h = warm(); CHECK(h.command(cmd(.3), "source", 100, 100));
      sensor(h, kind, 100.001, 20.099999);
      CHECK(h.command(cmd(.3), "source", 100.002, 100.002));
      sensor(h, kind, 100.003, 20.100001);
      CHECK(h.state == "FAULT" && h.fault_reason == "SENSOR_STAMP_OUTSIDE_CLOCK_WINDOW");
      CHECK(!h.command(cmd(.3), "source", 100.004, 100.004));
    }
  } else if (test == "invalid_stamps_each_topic_after_commit") {
    for (int kind : {0, 1, 2}) {
      for (double value : {-1., std::numeric_limits<double>::quiet_NaN(),
          std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity()}) {
        auto h = warm(); CHECK(h.command(cmd(.3), "source", 100, 100));
        sensor(h, kind, 100.001, value);
        CHECK(h.state == "FAULT" && !h.clock_sync_pending);
        CHECK(!h.command(cmd(.3), "source", 100.002, 100.002));
      }
    }
  } else if (test == "regressed_stamps_each_topic_after_commit") {
    for (int kind : {0, 1, 2}) {
      auto h = warm(); CHECK(h.command(cmd(.3), "source", 100, 100));
      sensor(h, kind, 100.001, 19.999);
      CHECK(h.state == "FAULT" && !h.command(cmd(.3), "source", 100.002, 100.002));
    }
  } else if (test == "invalid_and_regressed_receipts_each_topic_after_commit") {
    for (int kind : {0, 1, 2}) {
      for (double t : {99.999, std::numeric_limits<double>::quiet_NaN(),
          std::numeric_limits<double>::infinity()}) {
        auto h = warm(); CHECK(h.command(cmd(.3), "source", 100, 100));
        sensor(h, kind, t, 20.01); CHECK(h.state == "FAULT");
        CHECK(!h.command(cmd(.3), "source", 100.002, 100.002));
      }
    }
  } else if (test == "lost_each_sensor_still_expires_with_fresh_commands") {
    for (int missing : {1, 2}) {
      auto h = warm(); CHECK(h.command(cmd(.3), "source", 100, 100));
      // Slow synthetic simulation progression separates wall freshness from
      // the 100 ms future window and from the 500 ms simulation-age window.
      for (int i = 1; i <= 11 && h.state != "FAULT"; ++i) {
        double t = 100 + i * .05, s = 20 + i * .005;
        h.observe_clock(s, t); sensor(h, 3 - missing, t, s); graph(h, t);
        h.command(cmd(.3), "source", t, t);
      }
      CHECK(h.fault_reason == (missing == 1 ? "ODOMETRY_STALE_OR_FROZEN" : "JOINT_STATES_STALE_OR_FROZEN"));
    }
  } else if (test == "frozen_each_sensor_still_expires_despite_fresh_receipts") {
    for (int frozen : {1, 2}) {
      auto h = warm(); CHECK(h.command(cmd(.3), "source", 100, 100));
      for (int i = 1; i <= 11 && h.state != "FAULT"; ++i) {
        double t = 100 + i * .05, s = 20 + i * .005;
        h.observe_clock(s, t); sensor(h, frozen, t, 20); sensor(h, 3 - frozen, t, s); graph(h, t);
        h.command(cmd(.3), "source", t, t);
      }
      CHECK(h.fault_reason == (frozen == 1 ? "ODOMETRY_STALE_OR_FROZEN" : "JOINT_STATES_STALE_OR_FROZEN"));
    }
  } else if (test == "lost_clock_still_expires_when_sensors_within_future_window") {
    CHECK(g.command(cmd(.3), "source", 100, 100));
    for (int i = 1; i <= 11 && g.state != "FAULT"; ++i) {
      double t = 100 + i * .05, s = 20 + i * .005;
      sensor(g, 1, t, s); sensor(g, 2, t, s); graph(g, t); g.command(cmd(.3), "source", t, t);
    }
    CHECK(g.fault_reason == "CLOCK_RECEIPT_STALE");
  } else if (test == "frozen_clock_still_expires_when_sensors_within_future_window") {
    CHECK(g.command(cmd(.3), "source", 100, 100));
    for (int i = 1; i <= 21 && g.state != "FAULT"; ++i) {
      double t = 100 + i * .05, s = 20 + i * .004;
      g.observe_clock(20, t); sensor(g, 1, t, s); sensor(g, 2, t, s); graph(g, t);
      g.command(cmd(.3), "source", t, t);
    }
    CHECK(g.fault_reason == "SIM_CLOCK_STALLED");
  } else if (test == "command_watchdog_cannot_be_revived_by_late_nonzero") {
    CHECK(g.command(cmd(.3), "source", 100, 100));
    sample(g, 100.20, 20.05); g.poll(100.20, 100.20);
    sample(g, 100.25, 20.06);
    CHECK(!g.command(cmd(.3), "source", 100.25, 100.25));
    CHECK(g.fault_reason == "COMMAND_WATCHDOG_EXPIRED");
  } else if (test == "lease_expiry_after_commit_with_coherent_snapshot") {
    CHECK(g.command(cmd(.3), "source", 100, 100)); sample(g, 100.01, 20.01);
    CHECK(!g.command(cmd(.3), "source", 100.01, 99.5));
    CHECK(g.fault_reason == "SUPERVISOR_LEASE_EXPIRED");
  } else if (test == "graph_and_message_identity_after_commit") {
    for (int check : {0, 1, 2}) {
      auto h = warm(); CHECK(h.command(cmd(.3), "source", 100, 100));
      if (check == 0) {CHECK(!h.command(cmd(.3), "rogue", 100.01, 100.01));}
      if (check == 1) {h.observe_graph(100.01, true, "other", "self", "plugin", "");}
      if (check == 2) {h.observe_graph(100.01, false, "source", "self", "plugin", "GRAPH_LOST");}
      CHECK(h.state == "FAULT" && !h.command(cmd(.3), "source", 100.02, 100.02));
    }
  } else if (test == "envelope_and_travel_limits_independent_of_temporal_coherence") {
    for (int check : {0, 1, 2, 3}) {
      auto h = warm(); CHECK(h.command(cmd(.3), "source", 100, 100));
      if (check == 0) {h.observe_odom(20.01, 100.01, .701, 0, 0, 0);}
      if (check == 1) {h.observe_odom(20.01, 100.01, 0, .051, 0, 0);}
      if (check == 2) {h.observe_odom(20.01, 100.01, 0, 0, 10.001, 0);}
      if (check == 3) {h.observe_joints(20.01, 100.01, .251, 0);}
      CHECK(h.state == "FAULT" && !h.command(cmd(.3), "source", 100.02, 100.02));
      CHECK(h.fault_reason != "SENSOR_STAMP_OUTSIDE_CLOCK_WINDOW");
    }
  } else {return 2;}
  std::cout << "PASS SYNTHETIC " << test << "\n"; return 0;
}
'''

CASES = (
    'all_24_coherent_callback_command_orders',
    'all_24_future_callback_command_orders_after_commit',
    'all_24_future_callback_zero_orders_before_commit',
    'nonzero_blocked_for_each_pending_sensor_before_commit',
    'synthetic_terminal_snapshot_does_not_identify_fault_callback',
    'fault_snapshot_can_become_coherent_without_recovery',
    'first_fault_reason_survives_later_invalid_callback',
    'zero_after_commit_does_not_restore_premotion_budget',
    'future_window_inside_and_outside_on_both_sensors',
    'invalid_stamps_each_topic_after_commit',
    'regressed_stamps_each_topic_after_commit',
    'invalid_and_regressed_receipts_each_topic_after_commit',
    'lost_each_sensor_still_expires_with_fresh_commands',
    'frozen_each_sensor_still_expires_despite_fresh_receipts',
    'lost_clock_still_expires_when_sensors_within_future_window',
    'frozen_clock_still_expires_when_sensors_within_future_window',
    'command_watchdog_cannot_be_revived_by_late_nonzero',
    'lease_expiry_after_commit_with_coherent_snapshot',
    'graph_and_message_identity_after_commit',
    'envelope_and_travel_limits_independent_of_temporal_coherence',
)


class DynamicTemporalGuardTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        compiler = shutil.which('g++')
        if not compiler:
            raise unittest.SkipTest('g++ required to test the actual C++ guard')
        directory = tempfile.TemporaryDirectory(prefix='dynamic-temporal-synthetic.')
        cls.addClassCleanup(directory.cleanup)
        path = Path(directory.name)
        (path / 'test.cpp').write_text(SOURCE)
        cls.binary = path / 'test'
        result = subprocess.run(
            [compiler, '-std=c++17', '-Wall', '-Wextra', '-Wpedantic', '-Werror',
             '-I', str(ROOT / 'tools/auto_tuning/commissioning_adapter'),
             str(path / 'test.cpp'), '-o', str(cls.binary)],
            capture_output=True, text=True, timeout=60,
        )
        if result.returncode:
            raise AssertionError(result.stdout + result.stderr)


def case(name):
    def test(self):
        result = subprocess.run([str(self.binary), name], text=True, capture_output=True, timeout=10)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
    return test


for name in CASES:
    setattr(DynamicTemporalGuardTests, 'test_' + name, case(name))


class DynamicTemporalTerminalEvidenceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        spec = importlib.util.spec_from_file_location(
            'dynamic_temporal_safety', ROOT / 'tools/auto_tuning/commissioning_supervision.py')
        cls.safety = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(cls.safety)

    def test_coherent_final_heartbeat_cannot_erase_prior_temporal_fault_event(self):
        with tempfile.TemporaryDirectory(prefix='terminal-temporal-synthetic.') as tmp:
            evidence = Path(tmp)
            (evidence / 'adapter').mkdir()
            (evidence / 'adapter/adapter_events.jsonl').write_text(json.dumps({
                'event': 'CLOCK_SYNC', 'state': 'FAULT',
                'fault': 'SENSOR_STAMP_OUTSIDE_CLOCK_WINDOW',
                'clock_s': 20, 'odom_stamp_s': 20.12, 'joint_stamp_s': 20,
            }) + '\n')
            (evidence / 'adapter/adapter_heartbeat.json').write_text(json.dumps({
                'run_id': 'synthetic', 'seq': 2, 'state': 'ARMED', 'fault': '',
                'clock_s': 20.12, 'odom_stamp_s': 20.12, 'joint_stamp_s': 20.12,
            }))
            with self.assertRaisesRegex(RuntimeError, 'ADAPTER_TERMINAL_FAULT_EVENT'):
                self.safety.check_terminal_evidence(evidence, {'run_id': 'synthetic'})

    def test_coherent_snapshot_with_fault_heartbeat_remains_terminal(self):
        with tempfile.TemporaryDirectory(prefix='terminal-temporal-synthetic.') as tmp:
            evidence = Path(tmp)
            (evidence / 'adapter').mkdir()
            (evidence / 'adapter/adapter_heartbeat.json').write_text(json.dumps({
                'run_id': 'synthetic', 'seq': 2, 'state': 'FAULT',
                'fault': 'SENSOR_STAMP_OUTSIDE_CLOCK_WINDOW',
                'clock_s': 20.12, 'odom_stamp_s': 20.12, 'joint_stamp_s': 20.12,
            }))
            with self.assertRaisesRegex(RuntimeError, 'ADAPTER_TERMINAL_FAULT'):
                self.safety.check_terminal_evidence(evidence, {'run_id': 'synthetic'})

    def test_coherent_payload_does_not_override_independent_heartbeat_watchdog(self):
        watch = self.safety.HeartbeatWatch('synthetic')
        record = {'run_id': 'synthetic', 'seq': 1, 'monotonic_s': 100,
                  'clock_s': 20, 'odom_stamp_s': 20, 'joint_stamp_s': 20}
        watch.check(record, 100)
        with self.assertRaisesRegex(ValueError, 'HEARTBEAT_TIMESTAMP_OR_SEQUENCE_INVALID'):
            watch.check(record, 100 + self.safety.PROCESS_HEARTBEAT_TIMEOUT)


if __name__ == '__main__':
    unittest.main()
