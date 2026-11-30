"""Real C++ guard with synthetic timestamps only; no ROS or actuator exists."""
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
constexpr double clock_s = 26.254041, sensor_s = 26.360697, next_clock_s = 26.367363;
Geometry geometry() {return {6.816500073351341,2.598120190224205,-1.299,20,.4797896546711007,-.524,.524,-.524,.524};}
std::array<double,6> cmd(double v=0) {return {v,0,0,0,0,0};}
void graph(Guard &g, double t) {g.observe_graph(t,true,"source","self","plugin","");}
void sample(Guard &g, double t, double s) {
  g.observe_clock(s,t); g.observe_odom(s,t,0,0,0,0); g.observe_joints(s,t,0,0); graph(g,t);
}
Guard warm() {
  Guard g(geometry(),true,98.5,120);
  // One zero before graph identity and seven accepted zeros after standstill.
  g.command(cmd(),"source",98.5,98.5);
  for(int i=0;i<=30;++i) {
    double t=98.5+i*.05;
    sample(g,t,clock_s+t-100);
    if(i>=24) g.command(cmd(),"source",t,t);
    g.poll(t,t);
  }
  return g;
}
void mismatch(Guard &g) {
  g.observe_odom(sensor_s,100.002,0,0,0,0);
  g.observe_joints(sensor_s,100.003,0,0);
}
void recover(Guard &g, double t=100.005) {g.observe_clock(next_clock_s,t); g.poll(t,t);}
int main(int argc, char **argv) {
  if(argc!=2) return 2;
  std::string test=argv[1];
  auto g=warm();
  CHECK(g.state=="ARMED" && g.command_count==8 && g.stop_count==7 && !g.motion_committed);
  if(test=="exact_106656ms_zero_callback_inhibits") {
    mismatch(g);
    CHECK(std::abs(g.clock.stamp-g.odom.stamp+.106656)<1e-10);
    CHECK(g.state=="ARMING" && g.clock_sync_pending);
    CHECK(!g.command(cmd(),"source",100.004,100.004));
    CHECK(g.stop_count==7 && g.fault_reason.empty() && !g.observations_ready(100.004,100.004));
  } else if(test=="legitimate_recovery_requires_new_dwell_and_zero") {
    mismatch(g); recover(g);
    CHECK(g.state=="ARMING" && !g.clock_sync_pending && g.clock_sync_recoveries==1);
    CHECK(!g.standstill_observed(100.005));
    for(int i=0;i<=21;++i) {
      double t=100.015+i*.05;
      sample(g,t,next_clock_s+.01+i*.05);
      bool published=g.command(cmd(),"source",t,t);
      if(i<20) CHECK(!published && g.state=="ARMING");
    }
    CHECK(g.state=="ARMED" && g.fault_reason.empty() && !g.motion_committed);
  } else if(test=="no_old_zero_credit_after_recovery") {
    mismatch(g); recover(g);
    for(int i=0;i<4;++i) {
      double t=100.01+i*.05; sample(g,t,next_clock_s+.01+i*.05); g.poll(t,t);
      CHECK(g.state=="ARMING");
    }
    sample(g,100.251,next_clock_s+.246); g.poll(100.251,100.251);
    CHECK(g.fault_reason=="COMMAND_WATCHDOG_EXPIRED");
  } else if(test=="all_cross_topic_orders_and_interleaved_zero_callbacks") {
    std::vector<int> order{0,1,2};
    do {
      auto h=warm(); double t=100.001;
      for(int kind:order) {
        if(kind==0) h.observe_clock(next_clock_s,t);
        if(kind==1) h.observe_odom(sensor_s,t,0,0,0,0);
        if(kind==2) h.observe_joints(sensor_s,t,0,0);
        bool pending=h.clock_sync_pending;
        bool output=h.command(cmd(),"source",t+.0001,t+.0001);
        if(pending) CHECK(!output);
        CHECK(h.fault_reason.empty() && !h.motion_committed);
        t+=.001;
      }
    } while(std::next_permutation(order.begin(),order.end()));
  } else if(test=="coherent_clock_before_poll_cannot_hide_mismatch") {
    mismatch(g); g.observe_clock(next_clock_s,100.005);
    CHECK(g.clock_sync_pending && g.state=="ARMING");
    CHECK(!g.command(cmd(),"source",100.006,100.006));
    CHECK(g.clock_sync_recoveries==1 && g.state=="ARMING");
  } else if(test=="late_clock_before_first_poll_still_expires") {
    mismatch(g); g.observe_clock(next_clock_s,100.103); g.poll(100.103,100.103);
    CHECK(g.fault_reason=="SENSOR_CLOCK_SYNC_TIMEOUT");
  } else if(test=="replacement_samples_do_not_renew_first_callback_deadline") {
    mismatch(g);
    for(int i=1;i<=5;++i) {
      double t=100.002+i*.02;
      g.observe_odom(sensor_s+i*.001,t,0,0,0,0); g.observe_joints(sensor_s+i*.001,t,0,0);
    }
    CHECK(g.clock_sync_started==100.002);
    g.poll(100.103,100.103); CHECK(g.fault_reason=="SENSOR_CLOCK_SYNC_TIMEOUT");
  } else if(test=="persistent_future_is_terminal_no_rearm") {
    mismatch(g); g.poll(100.103,100.103);
    CHECK(g.state=="FAULT" && g.fault_reason=="SENSOR_CLOCK_SYNC_TIMEOUT");
    recover(g,100.104); CHECK(!g.command(cmd(),"source",100.105,100.105));
    CHECK(g.state=="FAULT" && g.stop_count==7);
  } else if(test=="nonzero_pending_is_terminal") {
    mismatch(g); CHECK(!g.command(cmd(.3),"source",100.004,100.004));
    CHECK(g.fault_reason=="NONZERO_BEFORE_EXPLICIT_SESSION_ARMED");
    recover(g); CHECK(!g.command(cmd(),"source",100.006,100.006));
    CHECK(g.state=="FAULT" && !g.motion_committed);
  } else if(test=="nonzero_after_clock_but_before_requalification_is_terminal") {
    mismatch(g); recover(g);
    CHECK(!g.command(cmd(.3),"source",100.006,100.006));
    CHECK(g.fault_reason=="NONZERO_BEFORE_EXPLICIT_SESSION_ARMED");
  } else if(test=="any_prior_nonzero_output_prohibits_reconciliation_even_after_stop") {
    CHECK(g.command(cmd(.3),"source",100.,100.));
    CHECK(g.command(cmd(),"source",100.001,100.001));
    mismatch(g); CHECK(g.fault_reason=="SENSOR_STAMP_OUTSIDE_CLOCK_WINDOW");
    CHECK(g.motion_committed && !g.clock_sync_pending);
    recover(g); CHECK(!g.command(cmd(.3),"source",100.006,100.006));
  } else if(test=="observed_roll_prohibits_reconciliation") {
    g.observe_odom(sensor_s,100.002,.02,0,0,0);
    CHECK(g.fault_reason=="SENSOR_STAMP_OUTSIDE_CLOCK_WINDOW");
  } else if(test=="roll_after_pending_is_terminal") {
    mismatch(g); g.observe_odom(sensor_s+.001,100.004,.02,0,0,0); g.poll(100.004,100.004);
    CHECK(g.fault_reason=="UNEXPECTED_MOVEMENT_DURING_REQUALIFICATION");
  } else if(test=="invalid_negative_and_nan_stamps") {
    for(double value:{-1.,std::numeric_limits<double>::quiet_NaN()}) {
      auto h=warm(); h.observe_odom(value,100.002,0,0,0,0);
      CHECK(h.fault_reason=="INVALID_OR_REGRESSED_ODOMETRY");
    }
  } else if(test=="within_stream_regression_remains_terminal") {
    mismatch(g); g.observe_joints(sensor_s-.001,100.004,0,0);
    CHECK(g.fault_reason=="INVALID_OR_REGRESSED_JOINT_STATES");
  } else if(test=="clock_regression_remains_terminal") {
    mismatch(g); g.observe_clock(clock_s-.001,100.004);
    CHECK(g.fault_reason=="INVALID_OR_REGRESSED_SIM_CLOCK");
  } else if(test=="cancel_during_pending_cannot_resume") {
    mismatch(g); g.fault("OPERATOR_CANCELLED"); recover(g);
    CHECK(!g.command(cmd(),"source",100.006,100.006));
    CHECK(g.fault_reason=="OPERATOR_CANCELLED" && g.state=="FAULT");
  } else if(test=="lease_loss_remains_terminal") {
    mismatch(g); g.poll(100.004,99.);
    CHECK(g.fault_reason=="SUPERVISOR_LEASE_EXPIRED");
  } else if(test=="command_watchdog_remains_active_while_pending") {
    // Keep clock/graph and odometry fresh; start reconciliation just before command expiry.
    sample(g,100.24,clock_s+.24);
    g.observe_odom(clock_s+.35,100.241,0,0,0,0); g.observe_joints(clock_s+.35,100.242,0,0);
    CHECK(g.clock_sync_pending); g.poll(100.251,100.251);
    CHECK(g.fault_reason=="COMMAND_WATCHDOG_EXPIRED");
  } else if(test=="graph_loss_while_requalifying_is_terminal") {
    mismatch(g); g.observe_graph(100.004,false,"","self","plugin","SOURCE_LOST",true);
    CHECK(g.fault_reason=="SOURCE_LOST");
  } else if(test=="gid_change_while_requalifying_is_terminal") {
    mismatch(g); g.observe_graph(100.004,true,"other","self","plugin","");
    CHECK(g.fault_reason=="PINNED_GRAPH_IDENTITY_CHANGED");
  } else if(test=="wrong_message_gid_while_pending_is_terminal") {
    mismatch(g); CHECK(!g.command(cmd(),"other",100.004,100.004));
    CHECK(g.fault_reason=="PER_MESSAGE_PUBLISHER_GID_MISMATCH");
  } else if(test=="arming_deadline_cannot_be_renewed_by_pending") {
    Guard h(geometry(),true,0.,120.);
    // A pristine coherent graph and stationary sensors do not permit infinite ARMING.
    for(int i=0;i<=899;++i) {double t=i*.05; sample(h,t,t); h.poll(t,t);}
    CHECK(h.state=="ARMING" && h.arming_deadline()==45.);
    h.observe_odom(45.061,44.951,0,0,0,0); h.observe_joints(45.061,44.952,0,0);
    CHECK(h.clock_sync_pending); h.poll(45.,45.);
    CHECK(h.fault_reason=="ARMING_DEADLINE_EXPIRED");
  } else if(test=="coherent_arming_without_zero_has_explicit_deadline") {
    Guard h(geometry(),true,0.,120.);
    for(int i=0;i<=900;++i) {double t=i*.05; sample(h,t,t); h.poll(t,t);}
    CHECK(h.fault_reason=="ARMING_DEADLINE_EXPIRED");
  } else if(test=="all_previous_bounds_unchanged") {
    CHECK(g.limits.future_stamp_tolerance==.1 && g.limits.clock_sync_timeout==.1);
    CHECK(g.limits.command_timeout==.25 && g.limits.observation_timeout==.5 && g.limits.lease_timeout==.5);
    CHECK(g.limits.clock_stall==1 && g.limits.speed==.5 && g.limits.yaw_rate==.02);
    CHECK(g.limits.max_travel==10 && g.limits.max_displacement==10 && g.limits.standstill_dwell==1);
  } else return 2;
  std::cout<<"PASS "<<test<<"\n"; return 0;
}
'''

CASES = (
    'exact_106656ms_zero_callback_inhibits',
    'legitimate_recovery_requires_new_dwell_and_zero',
    'no_old_zero_credit_after_recovery',
    'all_cross_topic_orders_and_interleaved_zero_callbacks',
    'coherent_clock_before_poll_cannot_hide_mismatch',
    'late_clock_before_first_poll_still_expires',
    'replacement_samples_do_not_renew_first_callback_deadline',
    'persistent_future_is_terminal_no_rearm',
    'nonzero_pending_is_terminal',
    'nonzero_after_clock_but_before_requalification_is_terminal',
    'any_prior_nonzero_output_prohibits_reconciliation_even_after_stop',
    'observed_roll_prohibits_reconciliation', 'roll_after_pending_is_terminal',
    'invalid_negative_and_nan_stamps', 'within_stream_regression_remains_terminal',
    'clock_regression_remains_terminal', 'cancel_during_pending_cannot_resume',
    'lease_loss_remains_terminal', 'command_watchdog_remains_active_while_pending',
    'graph_loss_while_requalifying_is_terminal', 'gid_change_while_requalifying_is_terminal',
    'wrong_message_gid_while_pending_is_terminal', 'arming_deadline_cannot_be_renewed_by_pending',
    'coherent_arming_without_zero_has_explicit_deadline', 'all_previous_bounds_unchanged',
)


class ArmedClockTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        compiler = shutil.which('g++')
        if not compiler:
            raise unittest.SkipTest('g++ required for actual guard')
        folder = tempfile.TemporaryDirectory(prefix='armed-clock-synthetic.')
        cls.addClassCleanup(folder.cleanup)
        path = Path(folder.name)
        (path / 'test.cpp').write_text(SOURCE)
        cls.binary = path / 'test'
        result = subprocess.run([compiler, '-std=c++17', '-Wall', '-Wextra', '-Wpedantic', '-Werror',
                                 '-I', str(ROOT / 'tools/auto_tuning/commissioning_adapter'),
                                 str(path / 'test.cpp'), '-o', str(cls.binary)], capture_output=True,
                                text=True, timeout=60)
        if result.returncode:
            raise AssertionError(result.stdout + result.stderr)


def case(name):
    def test(self):
        result = subprocess.run([str(self.binary), name], text=True, capture_output=True, timeout=10)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
    return test


for name in CASES:
    setattr(ArmedClockTests, 'test_' + name, case(name))

if __name__ == '__main__':
    unittest.main()
