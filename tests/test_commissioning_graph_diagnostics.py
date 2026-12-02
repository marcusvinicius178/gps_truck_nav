"""Compile the real graph classifier/serializer without ROS or any publisher.

All endpoints, GIDs and run IDs below are synthetic. The differential oracle
copies the pre-instrumentation boolean contract, independently of the helper.
"""

import json
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]
SOURCE = r'''
#include "graph_diagnostics.hpp"
#include "guard.hpp"
#include <iostream>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

using namespace commissioning::graph;
const std::string own_gid(48, '2');
const std::string run_id(32, 'a');

Endpoint endpoint(int role, int variant=0) {
  Endpoint e{role == 0 ? "phase_a_commissioning_source" :
    role == 1 ? "phase_a_ackermann_guard" : "ackermann_drive",
    "/", "geometry_msgs/msg/Twist", std::string(48, static_cast<char>('1'+role))};
  if (variant == 1) e.name = "unauthorized_node";
  if (variant == 2) e.node_namespace = "/other";
  if (variant == 3) e.topic_type = "geometry_msgs/msg/TwistStamped";
  if (variant == 4) e.gid.clear();
  if (variant == 5) e.node_namespace.clear();
  if (variant == 6) e.gid = std::string(48, '9');
  if (variant == 7) e.name = "unknown\"\\\n\t\001";
  return e;
}

Snapshot snapshot(int ni, int no, int ns, int vi=0, int vo=0, int vs=0) {
  return {std::vector<Endpoint>(ni, endpoint(0,vi)),
    std::vector<Endpoint>(no, endpoint(1,vo)), std::vector<Endpoint>(ns, endpoint(2,vs))};
}

struct Legacy {
  bool source_valid, transport_valid, valid, terminal, source_pending;
  std::string source, actuator, destination;
};

// This is deliberately the original adapter's boolean expression, not a call
// back into the new classifier. Missing and unauthorized endpoints differ.
Legacy legacy(bool execute, const Snapshot & s, const std::string & own) {
  const auto & inputs=s.inputs;
  const auto & outputs=s.outputs;
  const auto & subscribers=s.subscribers;
  const size_t expected_inputs=execute?1:0, expected_outputs=execute?1:0;
  const auto name=[](const Endpoint & e) {
      return (e.node_namespace=="/" ? "" : e.node_namespace)+"/"+e.name;};
  bool transport_valid=outputs.size()==expected_outputs && subscribers.size()==1;
  std::string source,actuator,destination;
  if(subscribers.size()==1) {
    destination=subscribers[0].gid;
    transport_valid &= name(subscribers[0])=="/ackermann_drive" &&
      subscribers[0].topic_type=="geometry_msgs/msg/Twist" && !destination.empty();
  }
  bool source_valid=inputs.size()==expected_inputs;
  if(execute && inputs.size()==1) {
    source=inputs[0].gid;
    source_valid &= name(inputs[0])=="/phase_a_commissioning_source" &&
      inputs[0].topic_type=="geometry_msgs/msg/Twist" && !source.empty();
  }
  if(execute && outputs.size()==1) {
    actuator=outputs[0].gid;
    transport_valid &= name(outputs[0])=="/phase_a_ackermann_guard" &&
      outputs[0].topic_type=="geometry_msgs/msg/Twist" && actuator==own && !actuator.empty();
  }
  const bool valid=source_valid && transport_valid;
  const bool terminal=inputs.size()>expected_inputs || outputs.size()>expected_outputs || subscribers.size()>1 ||
    (inputs.size()==1 && !source_valid) ||
    (subscribers.size()==1 && (name(subscribers[0])!="/ackermann_drive" ||
      subscribers[0].topic_type!="geometry_msgs/msg/Twist")) ||
    (outputs.size()==1 && execute && !transport_valid && subscribers.size()==1);
  return {source_valid,transport_valid,valid,terminal,transport_valid && execute && inputs.empty(),
    source,actuator,destination};
}

bool equal(const Assessment & a, const Legacy & b) {
  return a.source_valid==b.source_valid && a.transport_valid==b.transport_valid &&
    a.valid==b.valid && a.terminal==b.terminal && a.source_pending==b.source_pending &&
    a.source==b.source && a.actuator==b.actuator && a.destination==b.destination;
}

commissioning::Geometry geometry() {
  return {6.816500073351341,2.598120190224205,-1.299,20,.4797896546711007,-.524,.524,-.524,.524};
}

// ROS-independent sequence harness. Each query uses exactly one current snapshot.
const std::string gid_a = "010f0000000000000000000000000001";
const std::string gid_b = "010f0000000000000000000000000002";

Snapshot destination(bool unknown, const std::string & gid=gid_a) {
  Snapshot graph = snapshot(0,0,1);
  graph.subscribers.front().gid = gid;
  if (unknown) {
    graph.subscribers.front().name = "_NODE_NAME_UNKNOWN_";
    graph.subscribers.front().node_namespace = "_NODE_NAMESPACE_UNKNOWN_";
  }
  return graph;
}

#define REQUIRE(condition) do { if (!(condition)) { \
  throw std::runtime_error(std::string(__func__) + ": " + #condition); } } while (false)

struct PrepareRun {
  static constexpr double start = 8.0;
  commissioning::Guard guard{geometry(),false,start,120};
  PrepareDiscovery discovery;

  auto query(double now, const Snapshot & graph) {
    const auto raw = assess_graph(false,graph,"");
    const auto decision = discovery.observe(false,guard.state=="ARMING",guard.subscriber_gid,
      graph,raw,now < guard.arming_deadline());
    if (decision.terminal) {guard.fault(decision.reason);}
    guard.observe_graph(now,decision.valid,raw.source,raw.actuator,
      decision.valid ? raw.destination : "",decision.reason,decision.source_pending);
    return decision;
  }

  void sensors(double now, double sensor_lead=0.0) {
    guard.observe_clock(now,now);
    guard.observe_odom(now+sensor_lead,now,0,0,0,0);
    guard.observe_joints(now+sensor_lead,now,0,0);
  }

  void provisional(double now) {
    const auto decision = query(now,destination(true));
    REQUIRE(std::string(decision.discovery)=="PROVISIONAL");
    REQUIRE(decision.candidate_gid==gid_a);
    REQUIRE(!decision.valid && !decision.transport_valid && !decision.source_pending && !decision.terminal);
    REQUIRE(guard.subscriber_gid.empty());
  }
};

void resolution() {
  PrepareRun run;
  auto & guard = run.guard;
  const double start = PrepareRun::start;
  REQUIRE(!run.query(start,Snapshot{}).terminal);
  for (int tick=0; tick<=9; ++tick) {
    const double now = start + tick/8.0;
    run.sensors(now);
    run.provisional(now);
    guard.poll(now,now);
    REQUIRE(guard.state=="ARMING" && !guard.observations_ready(now,now));
  }
  const double now = start+1.125;
  REQUIRE(guard.standstill_observed(now));
  const auto resolved = run.query(now,destination(false));
  REQUIRE(resolved.valid && !resolved.terminal && std::string(resolved.discovery)=="RESOLVED");
  REQUIRE(guard.subscriber_gid==gid_a);
  guard.poll(now,now);
  REQUIRE(guard.state=="READY_READ_ONLY" && guard.observations_ready(now,now));
  REQUIRE(!guard.motion_committed && guard.command_count==0);
}

void resolution_before_dwell() {
  PrepareRun run;
  auto & guard = run.guard;
  const double start = PrepareRun::start;
  run.provisional(start);
  run.sensors(start);
  REQUIRE(run.query(start,destination(false)).valid);
  guard.poll(start,start);
  REQUIRE(guard.state=="ARMING" && !guard.observations_ready(start,start));
}

void invalid_candidate() {
  const double start = PrepareRun::start;
  for (const std::string & gid : std::vector<std::string>{
      "",std::string(32,'0'),"01",std::string(31,'1'),std::string(33,'1'),
      std::string(32,'g'),std::string(32,'A')}) {
    PrepareRun fresh;
    const auto decision = fresh.query(start,destination(true,gid));
    REQUIRE(decision.terminal && !decision.valid && !decision.source_pending);
    REQUIRE(fresh.guard.state=="FAULT" && fresh.guard.subscriber_gid.empty());
  }
  for (bool partial : {false,true}) {
    PrepareRun fresh;
    auto graph = destination(true);
    graph.subscribers[0].name = partial ? "ackermann_drive" : "_CREATED_BY_BARE_DDS_APP_";
    if (!partial) {graph.subscribers[0].node_namespace = "_CREATED_BY_BARE_DDS_APP_";}
    REQUIRE(fresh.query(start,graph).terminal);
  }
  PrepareRun fresh;
  auto graph = destination(true);
  graph.subscribers[0].node_namespace = "/";
  REQUIRE(fresh.query(start,graph).terminal);
}

void lost_or_conflicting_candidate() {
  const double start = PrepareRun::start;
  auto normalized_only = destination(false);
  normalized_only.subscribers[0].node_namespace.clear();  // The legacy FQN still matches.
  auto wrong_name = destination(false);
  wrong_name.subscribers[0].name = "unexpected";
  std::vector<Snapshot> rejected{Snapshot{}, destination(true,gid_b), destination(false,gid_b),
    destination(false,""), destination(true,""), normalized_only, wrong_name};
  for (bool unknown : {true,false}) {
    auto input = destination(unknown);
    input.inputs.push_back(endpoint(0));
    auto output = destination(unknown);
    output.outputs.push_back(endpoint(1));
    auto duplicate = destination(unknown);
    duplicate.subscribers.push_back(duplicate.subscribers.front());
    auto wrong_type = destination(unknown);
    wrong_type.subscribers[0].topic_type = "geometry_msgs/msg/TwistStamped";
    for (const auto & graph : {input, output, duplicate, wrong_type}) {
      // A bad first snapshot must also fault immediately, even with both sentinel strings.
      PrepareRun fresh;
      REQUIRE(fresh.query(start,graph).terminal);
      REQUIRE(fresh.guard.subscriber_gid.empty() && fresh.guard.state=="FAULT");
      rejected.push_back(graph);
    }
  }
  for (const auto & conflicting : rejected) {
    PrepareRun fresh;
    fresh.provisional(start);
    const auto decision = fresh.query(start+.125,conflicting);
    REQUIRE(decision.terminal && !decision.valid);
    REQUIRE(fresh.guard.state=="FAULT" && fresh.guard.subscriber_gid.empty());
  }
}

void loss_after_pin() {
  PrepareRun run;
  const double start = PrepareRun::start;
  for (bool ready : {false,true}) {
    for (auto graph : {destination(true),Snapshot{},destination(false,gid_b),destination(false,"")}) {
      PrepareRun fresh;
      const int last_tick = ready ? 8 : 0;
      for (int tick=0; tick<=last_tick; ++tick) {
        const double now=start+tick/8.0;
        fresh.sensors(now);
        REQUIRE(fresh.query(now,destination(false)).valid);
        fresh.guard.poll(now,now);
      }
      REQUIRE(fresh.guard.state==(ready ? "READY_READ_ONLY" : "ARMING"));
      REQUIRE(fresh.query(start+(last_tick+1)/8.0,graph).terminal);
      REQUIRE(fresh.guard.state=="FAULT" && fresh.guard.subscriber_gid==gid_a);
    }
  }
  auto incomplete=destination(false);
  incomplete.subscribers[0].node_namespace.clear();
  REQUIRE(run.query(start,incomplete).valid);  // Legacy direct discovery accepts an empty root.
  REQUIRE(run.query(start+.125,destination(false)).valid);
  REQUIRE(run.query(start+.25,incomplete).terminal);
  REQUIRE(run.guard.state=="FAULT" && run.guard.subscriber_gid==gid_a);
}

void deadlines() {
  const double start = PrepareRun::start;
  const double deadline=start+45;
  const double before=std::nextafter(deadline,start);
  const double after=std::nextafter(deadline,deadline+1);
  for (double end : {before,deadline,after}) {
    PrepareRun late_first;
    const auto first=late_first.query(end,destination(true));
    REQUIRE(first.terminal==(end>=deadline) && late_first.guard.subscriber_gid.empty());
    for (bool resolve : {false,true}) {
      PrepareRun fresh;
      // Dwell and leases progress while the very same GID remains unresolved.
      for (int tick=0; tick<45*8; ++tick) {
        const double now=start+tick/8.0;
        fresh.sensors(now); fresh.provisional(now); fresh.guard.poll(now,now);
        REQUIRE(fresh.guard.state=="ARMING" && fresh.guard.arming_deadline()==deadline);
      }
      fresh.sensors(end);
      const auto decision=fresh.query(end,destination(!resolve));
      fresh.guard.poll(end,end);
      if (end>=deadline) {
        REQUIRE(decision.terminal && !decision.valid && fresh.guard.subscriber_gid.empty());
        REQUIRE(fresh.guard.fault_reason=="ARMING_DEADLINE_EXPIRED");
      } else {
        REQUIRE(!decision.terminal && decision.valid==resolve);
        REQUIRE(fresh.guard.state==(resolve ? "READY_READ_ONLY" : "ARMING"));
      }
    }
  }
}

void independent_faults() {
  PrepareRun run;
  auto & guard = run.guard;
  const double start = PrepareRun::start;
  for (double command_speed : {0.0,0.3}) {
    PrepareRun fresh;
    fresh.provisional(start);
    REQUIRE(!fresh.guard.command({command_speed,0,0,0,0,0},gid_a,start,start));
    REQUIRE(fresh.guard.fault_reason=="UNEXPECTED_COMMAND_IN_READ_ONLY_PREPARATION");
    REQUIRE(!fresh.guard.motion_committed && fresh.guard.subscriber_gid.empty());
  }
  run.provisional(start);
  guard.poll(start+.5,start);
  REQUIRE(guard.fault_reason=="SUPERVISOR_LEASE_EXPIRED");
  PrepareRun sensor;
  sensor.provisional(start);
  sensor.guard.observe_odom(start,start,.71,0,0,0);
  REQUIRE(!sensor.query(start,destination(false)).valid);
  REQUIRE(sensor.guard.fault_reason=="OBSERVED_MOTION_ENVELOPE_EXCEEDED");
  REQUIRE(sensor.guard.subscriber_gid.empty());
}

void execute_sentinels() {
  const auto pending = destination(true);
  const auto prepare_raw = assess_graph(false,pending,"");
  PrepareDiscovery discovery;
  REQUIRE(!discovery.observe(false,true,"",pending,prepare_raw,true).terminal);
  for (bool known : {false,true}) {
    for (bool source_present : {false,true}) {
      auto graph = destination(!known);
      graph.outputs.push_back(endpoint(1));
      if (source_present) {graph.inputs.push_back(endpoint(0));}
      const auto raw = assess_graph(true,graph,own_gid);
      REQUIRE(equal(raw,legacy(true,graph,own_gid)));
      for (bool arming : {false,true}) {
        for (bool before_deadline : {false,true}) {
          for (const auto & pinned : {std::string{},gid_b}) {
            const auto decision=discovery.observe(true,arming,pinned,graph,raw,before_deadline);
            REQUIRE(std::string(decision.discovery)=="STRICT" && decision.candidate_gid.empty());
            REQUIRE(decision.valid==raw.valid && decision.terminal==raw.terminal);
            REQUIRE(decision.source_pending==raw.source_pending && decision.transport_valid==raw.transport_valid);
            REQUIRE(details_json(true,graph,raw,own_gid,&decision)==details_json(true,graph,raw,own_gid));
          }
        }
      }
    }
  }
}

void clock_reconciliation() {
  PrepareRun run;
  auto & guard = run.guard;
  const double start = PrepareRun::start;
  run.provisional(start);
  run.sensors(start,.125);  // Outside the unchanged 100 ms future-stamp window.
  guard.poll(start,start);
  REQUIRE(!guard.clock_sync_pending && guard.clock_sync_episodes==0);
  REQUIRE(!guard.observations_ready(start,start) && guard.subscriber_gid.empty());
  const double now=start+.03125;
  REQUIRE(run.query(now,destination(false)).valid);
  guard.poll(now,now);
  REQUIRE(guard.subscriber_gid==gid_a && guard.clock_sync_pending);
  REQUIRE(guard.clock_sync_episodes==1 && !guard.observations_ready(now,now));
  guard.poll(start+.125,start+.125);
  REQUIRE(guard.fault_reason=="SENSOR_CLOCK_SYNC_TIMEOUT");
}

int main(int argc,char ** argv) {
  if(argc!=2) return 2;
  const std::string name=argv[1];
  if(name.rfind("discovery_",0)==0) {
    const std::map<std::string,void(*)()> cases{
      {"resolution", resolution},
      {"resolution_before_dwell", resolution_before_dwell},
      {"invalid_candidate", invalid_candidate},
      {"lost_or_conflicting_candidate", lost_or_conflicting_candidate},
      {"loss_after_pin", loss_after_pin},
      {"deadlines", deadlines},
      {"independent_faults", independent_faults},
      {"execute_sentinels", execute_sentinels},
      {"clock_reconciliation", clock_reconciliation}
    };
    try {cases.at(name.substr(10))();}
    catch (const std::exception & error) {std::cerr<<error.what()<<"\n"; return 1;}
    std::cout<<"{\"status\":\"PASS\"}\n"; return 0;
  }
  if(name=="differential") {
    unsigned count=0;
    for(bool execute:{false,true}) for(int ni=0;ni<=2;++ni) for(int no=0;no<=2;++no)
      for(int ns=0;ns<=2;++ns) for(int vi=0;vi<8;++vi) for(int vo=0;vo<8;++vo) for(int vs=0;vs<8;++vs) {
        const auto s=snapshot(ni,no,ns,vi,vo,vs);
        const auto a=assess_graph(execute,s,own_gid);
        if(!equal(a,legacy(execute,s,own_gid))) {
          std::cerr<<"Decision drift "<<execute<<" "<<ni<<" "<<no<<" "<<ns<<" "<<vi<<" "<<vo<<" "<<vs<<"\n";
          return 1;
        }
        if (execute) {
          PrepareDiscovery discovery;
          const auto decision=discovery.observe(true,true,"",s,a,true);
          if (decision.valid!=a.valid || decision.transport_valid!=a.transport_valid ||
              decision.source_pending!=a.source_pending || decision.terminal!=a.terminal ||
              std::string(decision.discovery)!="STRICT") return 4;
        }
        if((!a.failed_predicates.empty())==a.valid ||
           (!a.terminal_predicates.empty())!=a.terminal) return 3;
        ++count;
      }
    std::cout<<"{\"snapshots\":"<<count<<",\"status\":\"UNCHANGED\"}\n";
    return 0;
  }
  if(name=="gid_sessions") {
    auto s=snapshot(0,0,1);
    auto a=assess_graph(false,s,"");
    commissioning::Guard first(geometry(),false,0,120), second(geometry(),false,0,120);
    first.observe_graph(0,a.valid,a.source,a.actuator,a.destination,"");
    s.subscribers[0].gid=std::string(48,'7');
    a=assess_graph(false,s,"");
    second.observe_graph(0,a.valid,a.source,a.actuator,a.destination,"");
    if(!a.valid || first.state=="FAULT" || second.state=="FAULT") return 1;
    first.observe_graph(.1,a.valid,a.source,a.actuator,a.destination,"");
    if(first.fault_reason!="PINNED_DESTINATION_IDENTITY_CHANGED") return 2;
    std::cout<<"{\"different_sessions_valid\":true,\"same_session_fault\":\""<<first.fault_reason<<"\"}\n";
    return 0;
  }
  bool execute=false;
  Snapshot s=snapshot(0,0,1);
  if(name=="wrong_name") s.subscribers[0]=endpoint(2,1);
  else if(name=="wrong_namespace") s.subscribers[0]=endpoint(2,2);
  else if(name=="wrong_type") s.subscribers[0]=endpoint(2,3);
  else if(name=="empty_gid") s.subscribers[0]=endpoint(2,4);
  else if(name=="empty_namespace") s.subscribers[0]=endpoint(2,5);
  else if(name=="changed_gid") s.subscribers[0]=endpoint(2,6);
  else if(name=="escaped_identity") s.subscribers[0]=endpoint(2,7);
  else if(name=="missing_subscriber") s.subscribers.clear();
  else if(name=="multiple_subscribers") s.subscribers.push_back(endpoint(2,1));
  else if(name=="unexpected_input") s.inputs.push_back(endpoint(0));
  else if(name=="unexpected_output") s.outputs.push_back(endpoint(1));
  else if(name=="execute_good") {execute=true;s=snapshot(1,1,1);}
  else if(name=="execute_wrong_source") {execute=true;s=snapshot(1,1,1,1);}
  else if(name=="execute_wrong_output") {execute=true;s=snapshot(1,1,1,0,1);}
  else if(name=="execute_wrong_own_gid") {execute=true;s=snapshot(1,1,1,0,6);}
  else if(name=="execute_source_pending") {execute=true;s=snapshot(0,1,1);}
  else if(name=="execute_missing_output") {execute=true;s=snapshot(1,0,1);}
  else if(name=="execute_empty_destination_gid") {execute=true;s=snapshot(1,1,1,0,0,4);}
  else if(name=="all_endpoints") {execute=true;s=snapshot(2,2,2);}
  else if(name!="prepare_good") return 2;
  const auto a=assess_graph(execute,s,execute?own_gid:"");
  std::cout<<std::boolalpha<<"{\"classification\":{\"source_valid\":"<<a.source_valid
    <<",\"transport_valid\":"<<a.transport_valid<<",\"valid\":"<<a.valid
    <<",\"terminal\":"<<a.terminal<<",\"source_pending\":"<<a.source_pending
    <<"},\"diagnostic\":"<<diagnostic_json(run_id,1234.5,execute,s,a,execute?own_gid:"")<<"}\n";
  return 0;
}
'''


class GraphDiagnosticsTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        compiler = shutil.which('g++')
        if compiler is None:
            raise unittest.SkipTest('g++ required for the real C++ graph helper')
        cls.temporary = tempfile.TemporaryDirectory(prefix='commissioning-graph.')
        cls.addClassCleanup(cls.temporary.cleanup)
        folder = Path(cls.temporary.name)
        source = folder / 'graph_tests.cpp'
        source.write_text(SOURCE)
        cls.binary = folder / 'graph_tests'
        result = subprocess.run([
            compiler, '-std=c++17', '-Wall', '-Wextra', '-Wpedantic', '-Werror',
            '-I', str(ROOT / 'tools/auto_tuning/commissioning_adapter'),
            str(source), '-o', str(cls.binary)], capture_output=True, text=True,
            timeout=60, check=False)
        if result.returncode:
            raise AssertionError(result.stdout + result.stderr)

    def case(self, name):
        result = subprocess.run([str(self.binary), name], capture_output=True,
                                text=True, timeout=15, check=False)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        return json.loads(result.stdout)

    def test_same_gid_resolves_only_after_canonical_identity(self):
        self.case('discovery_resolution')

    def test_resolution_preserves_standstill_dwell(self):
        self.case('discovery_resolution_before_dwell')

    def test_only_full_sentinels_and_a_valid_gid_can_wait(self):
        self.case('discovery_invalid_candidate')

    def test_loss_replacement_or_conflict_faults_before_pin(self):
        self.case('discovery_lost_or_conflicting_candidate')

    def test_identity_loss_after_pin_faults_before_and_after_readiness(self):
        self.case('discovery_loss_after_pin')

    def test_original_deadline_excludes_exact_and_later_resolution(self):
        self.case('discovery_deadlines')

    def test_independent_lease_sensor_and_command_faults_stay_terminal(self):
        self.case('discovery_independent_faults')

    def test_provisional_gid_cannot_start_temporal_reconciliation(self):
        self.case('discovery_clock_reconciliation')

    def test_execute_retains_strict_decisions_for_unknown_and_known_readers(self):
        self.case('discovery_execute_sentinels')

    def test_exact_legacy_decisions_across_27648_graph_snapshots(self):
        self.assertEqual(self.case('differential'), {'snapshots': 27648, 'status': 'UNCHANGED'})

    def test_distinct_sessions_may_have_distinct_gids_but_pinning_still_faults(self):
        result = self.case('gid_sessions')
        self.assertTrue(result['different_sessions_valid'])
        self.assertEqual(result['same_session_fault'], 'PINNED_DESTINATION_IDENTITY_CHANGED')

    def test_prepare_observed_counts_with_wrong_name_or_namespace_or_type_are_terminal(self):
        for name in ('wrong_name', 'wrong_namespace', 'wrong_type'):
            with self.subTest(name=name):
                result = self.case(name)
                self.assertFalse(result['classification']['valid'])
                self.assertTrue(result['classification']['terminal'])

    def test_empty_gid_is_invalid_but_not_the_observed_prepare_terminal_branch(self):
        result = self.case('empty_gid')
        self.assertFalse(result['classification']['valid'])
        self.assertFalse(result['classification']['terminal'])

    def test_prepare_good_root_namespace_and_changed_session_gid_are_valid(self):
        for name in ('prepare_good', 'empty_namespace', 'changed_gid'):
            with self.subTest(name=name):
                result = self.case(name)
                self.assertTrue(result['classification']['valid'])
                self.assertFalse(result['classification']['terminal'])

    def test_missing_subscriber_is_not_silently_approved_or_reclassified(self):
        result = self.case('missing_subscriber')
        self.assertFalse(result['classification']['valid'])
        self.assertFalse(result['classification']['terminal'])

    def test_extra_publishers_or_subscribers_remain_terminal(self):
        for name in ('multiple_subscribers', 'unexpected_input', 'unexpected_output', 'all_endpoints'):
            with self.subTest(name=name):
                result = self.case(name)
                self.assertFalse(result['classification']['valid'])
                self.assertTrue(result['classification']['terminal'])

    def test_execute_accepts_only_expected_source_and_own_publisher_identity(self):
        self.assertTrue(self.case('execute_good')['classification']['valid'])
        for name in ('execute_wrong_source', 'execute_wrong_output', 'execute_wrong_own_gid',
                     'execute_empty_destination_gid'):
            with self.subTest(name=name):
                result = self.case(name)
                self.assertFalse(result['classification']['valid'])
                self.assertTrue(result['classification']['terminal'])

    def test_source_pending_qualification_remains_identical(self):
        result = self.case('execute_source_pending')['classification']
        self.assertFalse(result['valid'])
        self.assertFalse(result['terminal'])
        self.assertTrue(result['source_pending'])
        self.assertTrue(result['transport_valid'])
        result = self.case('execute_missing_output')['classification']
        self.assertFalse(result['valid'])
        self.assertFalse(result['terminal'])
        self.assertFalse(result['source_pending'])

    def test_event_is_bound_to_run_and_monotonic_snapshot(self):
        event = self.case('wrong_name')['diagnostic']
        self.assertEqual(event['event'], 'GRAPH_ENDPOINT_DIAGNOSTIC')
        self.assertEqual(event['schema_version'], 1)
        self.assertEqual(event['run_id'], 'a' * 32)
        self.assertEqual(event['monotonic_s'], 1234.5)
        self.assertIsInstance(event['graph'], dict)

    def test_observed_001_snapshot_reports_actual_and_expected_identity_and_type(self):
        graph = self.case('wrong_name')['diagnostic']['graph']
        self.assertEqual(graph['counts'], {'input_publishers': 0, 'output_publishers': 0,
                                          'output_subscribers': 1})
        self.assertEqual(graph['mode'], 'prepare')
        self.assertEqual(graph['snapshot_scope'], 'LOCAL_GRAPH_QUERIES_NOT_ATOMIC')
        self.assertEqual(graph['expected']['input_publishers'], 0)
        self.assertEqual(graph['expected']['output_publishers'], 0)
        self.assertEqual(graph['expected']['output_subscribers'], 1)
        self.assertEqual(graph['expected']['output_subscriber_node'], '/ackermann_drive')
        self.assertEqual(graph['expected']['ros_type'], 'geometry_msgs/msg/Twist')
        self.assertEqual(graph['expected']['self_publisher_gid'], '')
        self.assertEqual(graph['endpoints']['output_subscribers'], [{
            'node_name': 'unauthorized_node', 'node_namespace': '/',
            'qualified_name': '/unauthorized_node', 'ros_type': 'geometry_msgs/msg/Twist',
            'topic': '/actuation/steering_command', 'gid': '3' * 48}])

    def test_name_namespace_and_type_have_exact_failed_predicates(self):
        for case, failed, actual in (
                ('wrong_name', 'OUTPUT_SUBSCRIBER_NODE', '/unauthorized_node'),
                ('wrong_namespace', 'OUTPUT_SUBSCRIBER_NODE', '/other/ackermann_drive'),
                ('wrong_type', 'OUTPUT_SUBSCRIBER_TYPE', '/ackermann_drive')):
            with self.subTest(case=case):
                graph = self.case(case)['diagnostic']['graph']
                self.assertEqual(graph['failed_predicates'], [failed])
                self.assertEqual(graph['terminal_predicates'], [
                    'SINGLE_OUTPUT_SUBSCRIBER_IDENTITY_OR_TYPE_INVALID'])
                self.assertEqual(graph['endpoints']['output_subscribers'][0]['qualified_name'], actual)
                self.assertTrue(graph['terminal_fault'])

    def test_empty_gid_diagnostic_distinguishes_invalid_from_immediate_terminal(self):
        graph = self.case('empty_gid')['diagnostic']['graph']
        self.assertEqual(graph['failed_predicates'], ['OUTPUT_SUBSCRIBER_GID_PRESENT'])
        self.assertEqual(graph['terminal_predicates'], [])
        self.assertEqual(graph['endpoints']['output_subscribers'][0]['gid'], '')
        self.assertFalse(graph['valid'])
        self.assertFalse(graph['terminal_fault'])

    def test_multiple_endpoints_are_all_retained_with_roles_and_topics(self):
        graph = self.case('all_endpoints')['diagnostic']['graph']
        expected = {
            'input_publishers': ('/commissioning/cmd_vel', '/phase_a_commissioning_source', '1'),
            'output_publishers': ('/actuation/steering_command', '/phase_a_ackermann_guard', '2'),
            'output_subscribers': ('/actuation/steering_command', '/ackermann_drive', '3'),
        }
        for group, (topic, name, gid) in expected.items():
            with self.subTest(group=group):
                self.assertEqual(graph['counts'][group], 2)
                self.assertEqual(len(graph['endpoints'][group]), 2)
                for item in graph['endpoints'][group]:
                    self.assertEqual(item['topic'], topic)
                    self.assertEqual(item['qualified_name'], name)
                    self.assertEqual(item['gid'], gid * 48)
                    self.assertEqual(set(item), {'node_name', 'node_namespace', 'qualified_name',
                                                 'ros_type', 'topic', 'gid'})
        self.assertEqual(graph['failed_predicates'], [
            'INPUT_PUBLISHER_COUNT', 'OUTPUT_PUBLISHER_COUNT', 'OUTPUT_SUBSCRIBER_COUNT'])
        self.assertEqual(graph['terminal_predicates'], [
            'INPUT_PUBLISHER_COUNT_EXCEEDED', 'OUTPUT_PUBLISHER_COUNT_EXCEEDED',
            'OUTPUT_SUBSCRIBER_COUNT_EXCEEDED'])

    def test_source_and_self_publisher_checks_have_separate_diagnostics(self):
        source = self.case('execute_wrong_source')['diagnostic']['graph']
        self.assertEqual(source['failed_predicates'], ['INPUT_PUBLISHER_NODE'])
        self.assertEqual(source['terminal_predicates'], ['SINGLE_INPUT_PUBLISHER_INVALID'])
        own = self.case('execute_wrong_own_gid')['diagnostic']['graph']
        self.assertEqual(own['expected']['self_publisher_gid'], '2' * 48)
        self.assertEqual(own['endpoints']['output_publishers'][0]['gid'], '9' * 48)
        self.assertEqual(own['failed_predicates'], ['OUTPUT_PUBLISHER_SELF_GID_MATCH'])
        self.assertEqual(own['terminal_predicates'], [
            'SINGLE_OUTPUT_PUBLISHER_TRANSPORT_INVALID_WITH_SUBSCRIBER'])

    def test_source_pending_is_reported_without_approving_the_graph(self):
        graph = self.case('execute_source_pending')['diagnostic']['graph']
        self.assertEqual(graph['failed_predicates'], ['INPUT_PUBLISHER_COUNT'])
        self.assertEqual(graph['terminal_predicates'], [])
        self.assertTrue(graph['source_pending'])
        self.assertFalse(graph['valid'])

    def test_json_serialization_preserves_raw_metadata_without_breaking_jsonl(self):
        event = self.case('escaped_identity')['diagnostic']
        endpoint = event['graph']['endpoints']['output_subscribers'][0]
        self.assertEqual(endpoint['node_name'], 'unknown"\\\n\t\x01')
        self.assertEqual(endpoint['qualified_name'], '/unknown"\\\n\t\x01')
        self.assertEqual(event['run_id'], 'a' * 32)

    def test_adapter_records_same_snapshot_before_terminal_fault(self):
        # ROS is not installed in this offline suite. The actual classifier and
        # JSON serializer are compiled above; this narrow integration check
        # protects the ordering of the ROS wrapper and its single observation.
        adapter = (ROOT / 'tools/auto_tuning/commissioning_adapter/adapter.cpp').read_text()
        graph_loop = adapter.split('if (now >= next_graph) {', 1)[1].split(
            'next_graph = now + 0.1;', 1)[0]
        self.assertEqual(graph_loop.count('get_publishers_info_by_topic('), 2)
        self.assertEqual(graph_loop.count('get_subscriptions_info_by_topic('), 1)
        self.assertIn('assess_graph(execute, graph, own_gid)', graph_loop)
        self.assertIn('details_json(execute, graph, assessment, own_gid, &decision)', graph_loop)
        self.assertIn('evidence->event(commissioning::graph::diagnostic_json(run_id, monotonic(), diagnostic))', graph_loop)
        self.assertIn('const bool record_first = execute || decision.terminal;', graph_loop)
        record = graph_loop.index('if (record_first) {record_endpoints();}')
        terminal = graph_loop.index('guard->fault(decision.reason)')
        self.assertLess(record, terminal)
        self.assertIn('diagnostic != prior_endpoint_diagnostic || decision.terminal', graph_loop)
        observe = graph_loop.index('guard->observe_graph(now, decision.valid')
        self.assertLess(terminal, observe)
        self.assertLess(observe, graph_loop.index('if (!record_first) {record_endpoints();}'))


if __name__ == '__main__':
    unittest.main()
