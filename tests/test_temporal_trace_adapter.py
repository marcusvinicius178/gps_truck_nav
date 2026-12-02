"""Compile the actual adapter wrapper with local, typed ROS interface stand-ins.

This catches ordinary C++ integration errors and exercises the wrapper's early
mode/parameter checks and graph decisions against scripted local observations.
It is NOT an Iron build, ABI check, DDS test, simulator run, or evidence of
operational timing. All ROS/RMW functions below are local stubs. The separate
real-Iron image build/probe remains mandatory.
"""

import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import time
import unittest


ROOT = Path(__file__).resolve().parents[1]
ADAPTER = ROOT / 'tools/auto_tuning/commissioning_adapter'

STUB = r'''
#pragma once
#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <iomanip>
#include <map>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>

#define RMW_GID_STORAGE_SIZE 16
#define RMW_MESSAGE_INFO_SEQUENCE_NUMBER_UNSUPPORTED UINT64_MAX
struct rmw_gid_t {const char * implementation_identifier = "typed_ros_stub"; uint8_t data[RMW_GID_STORAGE_SIZE]{};};
using rmw_time_point_value_t = int64_t;
struct rmw_message_info_t {
  rmw_time_point_value_t source_timestamp = 0, received_timestamp = 0;
  uint64_t publication_sequence_number = 0, reception_sequence_number = 0;
  rmw_gid_t publisher_gid{};
  bool from_intra_process = false;
};
struct rmw_time_t {uint64_t sec = 0, nsec = 0;};
enum rmw_qos_history_policy_t {RMW_QOS_POLICY_HISTORY_SYSTEM_DEFAULT, RMW_QOS_POLICY_HISTORY_KEEP_LAST};
enum rmw_qos_reliability_policy_t {RMW_QOS_POLICY_RELIABILITY_SYSTEM_DEFAULT,
  RMW_QOS_POLICY_RELIABILITY_RELIABLE, RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT};
enum rmw_qos_durability_policy_t {RMW_QOS_POLICY_DURABILITY_SYSTEM_DEFAULT,
  RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL, RMW_QOS_POLICY_DURABILITY_VOLATILE};
enum rmw_qos_liveliness_policy_t {RMW_QOS_POLICY_LIVELINESS_SYSTEM_DEFAULT};
struct rmw_qos_profile_t {
  rmw_qos_history_policy_t history = RMW_QOS_POLICY_HISTORY_KEEP_LAST;
  size_t depth = 10;
  rmw_qos_reliability_policy_t reliability = RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT;
  rmw_qos_durability_policy_t durability = RMW_QOS_POLICY_DURABILITY_VOLATILE;
  rmw_time_t deadline{}, lifespan{};
  rmw_qos_liveliness_policy_t liveliness = RMW_QOS_POLICY_LIVELINESS_SYSTEM_DEFAULT;
  rmw_time_t liveliness_lease_duration{};
  bool avoid_ros_namespace_conventions = false;
};
inline const char * rmw_get_implementation_identifier() {return "typed_ros_stub";}

namespace builtin_interfaces::msg {
struct Time {int32_t sec = 0; uint32_t nanosec = 0;};
}
namespace std_msgs::msg {
struct Header {builtin_interfaces::msg::Time stamp{}; std::string frame_id;};
}
namespace geometry_msgs::msg {
struct Vector3 {double x = 0, y = 0, z = 0;};
struct Point {double x = 0, y = 0, z = 0;};
struct Quaternion {double x = 0, y = 0, z = 0, w = 1;};
struct Twist {
  using ConstSharedPtr = std::shared_ptr<const Twist>;
  Vector3 linear{}, angular{};
};
struct Pose {Point position{}; Quaternion orientation{};};
struct PoseWithCovariance {Pose pose{}; std::array<double, 36> covariance{};};
struct TwistWithCovariance {Twist twist{}; std::array<double, 36> covariance{};};
}
namespace nav_msgs::msg {
struct Odometry {
  using ConstSharedPtr = std::shared_ptr<const Odometry>;
  std_msgs::msg::Header header{}; std::string child_frame_id;
  geometry_msgs::msg::PoseWithCovariance pose{};
  geometry_msgs::msg::TwistWithCovariance twist{};
};
}
namespace sensor_msgs::msg {
struct JointState {
  using ConstSharedPtr = std::shared_ptr<const JointState>;
  std_msgs::msg::Header header{};
  std::vector<std::string> name;
  std::vector<double> position, velocity, effort;
};
}
namespace rosgraph_msgs::msg {
struct Clock {
  using ConstSharedPtr = std::shared_ptr<const Clock>;
  builtin_interfaces::msg::Time clock{};
};
}

namespace typed_ros_stub {
inline std::map<std::string, std::string> parameters;
inline bool initialized = false;
// Advance the script on actual graph queries; no test depends on spin counts.
inline std::vector<std::string> graph_script;
inline size_t completed_queries = 0;
inline std::function<void()> inject_zero_command;
inline std::atomic<int64_t> scripted_monotonic_ns{0};
inline void log(const std::string & action) {
  const char * path = std::getenv("NAV2_TYPED_ROS_STUB_LOG");
  if (path) {std::ofstream(path, std::ios::app) << action << '\n';}
}
inline std::string unquote(const std::string & value) {
  if (value.size() >= 2 && value.front() == '"' && value.back() == '"') {
    return value.substr(1, value.size() - 2);
  }
  return value;
}
}

// Override the Linux clock only inside this typed-stub executable. The real
// adapter and trace worker see the same synthetic timeline regardless of scheduling.
extern "C" int clock_gettime(clockid_t id, struct timespec * value) noexcept {
  const auto ns = typed_ros_stub::scripted_monotonic_ns.load();
  if (id == CLOCK_MONOTONIC && ns > 0) {
    value->tv_sec = ns / 1000000000;
    value->tv_nsec = ns % 1000000000;
    return 0;
  }
  return static_cast<int>(::syscall(SYS_clock_gettime, id, value));
}

namespace rclcpp {
class QoS {
public:
  explicit QoS(size_t depth) {profile_.depth = depth;}
  QoS & reliable() {profile_.reliability = RMW_QOS_POLICY_RELIABILITY_RELIABLE; return *this;}
  QoS & best_effort() {profile_.reliability = RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT; return *this;}
  QoS & durability_volatile() {profile_.durability = RMW_QOS_POLICY_DURABILITY_VOLATILE; return *this;}
  QoS & keep_last(size_t depth) {profile_.depth = depth; return *this;}
  const rmw_qos_profile_t & get_rmw_qos_profile() const {return profile_;}
private:
  rmw_qos_profile_t profile_{};
};
class SensorDataQoS : public QoS {public: SensorDataQoS() : QoS(5) {}};
class MessageInfo {
public:
  const rmw_message_info_t & get_rmw_message_info() const {return info_;}
private:
  rmw_message_info_t info_{};
};
class TopicEndpointInfo {
public:
  TopicEndpointInfo(std::string name, std::string ns, uint8_t reader_id)
  : name_(std::move(name)), namespace_(std::move(ns)) {gid_[0] = reader_id;}
  std::string node_name() const {return name_;}
  std::string node_namespace() const {return namespace_;}
  std::string topic_type() const {return "geometry_msgs/msg/Twist";}
  const std::array<uint8_t, RMW_GID_STORAGE_SIZE> & endpoint_gid() const {return gid_;}
  QoS qos_profile() const {return QoS(10);}
private:
  std::string name_, namespace_;
  std::array<uint8_t, RMW_GID_STORAGE_SIZE> gid_{};
};
template<typename Message> class Publisher {
public:
  using SharedPtr = std::shared_ptr<Publisher<Message>>;
  explicit Publisher(std::string topic) : topic_(std::move(topic)) {}
  void publish(const Message &) {typed_ros_stub::log("publish:" + topic_);}
  const char * get_topic_name() const {return topic_.c_str();}
  rmw_gid_t get_gid() const {rmw_gid_t result; result.data[0] = 3; return result;}
  QoS get_actual_qos() const {return QoS(1);}
private:
  std::string topic_;
};
template<typename Message> class Subscription {
public:
  using SharedPtr = std::shared_ptr<Subscription<Message>>;
  explicit Subscription(std::string topic) : topic_(std::move(topic)) {}
  const char * get_topic_name() const {return topic_.c_str();}
  QoS get_actual_qos() const {return QoS(10);}
private:
  std::string topic_;
};
class Node {
public:
  using SharedPtr = std::shared_ptr<Node>;
  explicit Node(const std::string &) {typed_ros_stub::log("node_created");}
  static SharedPtr make_shared(const std::string & name) {return std::make_shared<Node>(name);}
  template<typename T> T declare_parameter(const std::string & name, const T & fallback) {
    auto found = typed_ros_stub::parameters.find(name);
    if (found == typed_ros_stub::parameters.end()) {return fallback;}
    const std::string & value = found->second;
    if constexpr (std::is_same_v<T, std::string>) {return typed_ros_stub::unquote(value);}
    else if constexpr (std::is_same_v<T, bool>) {
      if (value == "true") {return true;}
      if (value == "false") {return false;}
      throw std::runtime_error("typed stub rejects non-boolean parameter: " + name);
    } else if constexpr (std::is_floating_point_v<T>) {return static_cast<T>(std::stod(value));}
    else if constexpr (std::is_integral_v<T>) {return static_cast<T>(std::stoll(value));}
    else {static_assert(!sizeof(T), "Unsupported typed stub parameter");}
  }
  template<typename Message> typename Publisher<Message>::SharedPtr create_publisher(
    const std::string & topic, const QoS &) {
    typed_ros_stub::log("publisher_created:" + topic);
    return std::make_shared<Publisher<Message>>(topic);
  }
  template<typename Message, typename Callback> typename Subscription<Message>::SharedPtr create_subscription(
    const std::string & topic, const QoS &, Callback callback) {
    static_assert(std::is_invocable_v<Callback, typename Message::ConstSharedPtr> ||
      std::is_invocable_v<Callback, typename Message::ConstSharedPtr, const MessageInfo &>,
      "Callback must accept this message type and optional MessageInfo");
    if constexpr (std::is_same_v<Message, geometry_msgs::msg::Twist>) {
      if (topic == "/commissioning/cmd_vel") {
        typed_ros_stub::inject_zero_command = [callback]() {
          callback(std::make_shared<const Message>(), MessageInfo{});
        };
      }
    }
    typed_ros_stub::log("subscription_created:" + topic);
    return std::make_shared<Subscription<Message>>(topic);
  }
  std::vector<TopicEndpointInfo> get_publishers_info_by_topic(const std::string & topic) {
    if (typed_ros_stub::unquote(typed_ros_stub::parameters.at("mode")) == "execute") {
      if (topic == "/commissioning/cmd_vel") {return {{"phase_a_commissioning_source", "/", 4}};}
      if (topic == "/actuation/steering_command") {return {{"phase_a_ackermann_guard", "/", 3}};}
    }
    return {};
  }
  std::vector<TopicEndpointInfo> get_subscriptions_info_by_topic(const std::string & topic) {
    if (topic != "/actuation/steering_command") {throw std::runtime_error("Unexpected stub query");}
    const auto & entry = typed_ros_stub::graph_script.at(typed_ros_stub::completed_queries++);
    typed_ros_stub::log("subscriber_snapshot:" + entry);
    if (entry == "absent") {return {};}
    if (entry == "unknown") {return {{"_NODE_NAME_UNKNOWN_", "_NODE_NAMESPACE_UNKNOWN_", 1}};}
    if (entry == "known_at_deadline") {
      typed_ros_stub::scripted_monotonic_ns = 46000000000;  // Started at 1 s, deadline 46 s.
      return {{"ackermann_drive", "/", 1}};
    }
    if (entry == "known") {return {{"ackermann_drive", "/", 1}};}
    if (entry == "replacement") {return {{"ackermann_drive", "/", 2}};}
    throw std::runtime_error("Unexpected graph script step: " + entry);
  }
};
inline void init(int argc, char ** argv) {
  typed_ros_stub::initialized = true;
  typed_ros_stub::log("init");
  if (const char * script = std::getenv("NAV2_TYPED_GRAPH_SCRIPT")) {
    std::istringstream entries(script);
    std::string entry;
    while (std::getline(entries, entry, ',')) {typed_ros_stub::graph_script.push_back(entry);}
    if (!typed_ros_stub::graph_script.empty()) {typed_ros_stub::scripted_monotonic_ns = 1000000000;}
  }
  for (int i = 1; i < argc; ++i) {
    if (std::string(argv[i]) != "-p") {continue;}
    if (++i >= argc) {throw std::runtime_error("Missing stub parameter");}
    const std::string item = argv[i];
    const auto split = item.find(":=");
    if (split == std::string::npos) {throw std::runtime_error("Malformed stub parameter");}
    typed_ros_stub::parameters[item.substr(0, split)] = item.substr(split + 2);
  }
}
// With no script, stop before spin to exercise the original early-reject tests.
inline bool ok() {return typed_ros_stub::completed_queries < typed_ros_stub::graph_script.size();}
inline void shutdown() {typed_ros_stub::initialized = false; typed_ros_stub::log("shutdown");}
inline void spin_some(const Node::SharedPtr &) {
  using namespace typed_ros_stub;
  // Each scripted spin advances past the wrapper's 100 ms graph refresh.
  scripted_monotonic_ns += 125000000;
  if (graph_script.at(completed_queries) == "known_at_deadline") {
    scripted_monotonic_ns = 45875000000;  // The query begins 125 ms before the deadline.
  }
  log("spin_some");
  static bool sampled_first = false;
  const bool inject = completed_queries == 1 && std::getenv("NAV2_TYPED_ZERO_AFTER_FIRST_GRAPH");
  if (completed_queries == 1 && !sampled_first) {
    sampled_first = true;
    std::ifstream heartbeat(unquote(parameters.at("evidence_dir")) + "/adapter_heartbeat.json");
    std::string line;
    std::getline(heartbeat, line);
    log("heartbeat_after_first_graph:" + line);
  }
  const double now = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
  std::ofstream(unquote(parameters.at("supervisor_lease"))) << std::setprecision(17) << now;
  if (inject) {log("injected_zero"); inject_zero_command();}
}
}
'''


class TypedAdapterTraceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        compiler = shutil.which('g++')
        if not compiler:
            raise unittest.SkipTest('g++ required for wrapper syntax validation with typed stubs')
        temporary = tempfile.TemporaryDirectory(prefix='adapter-typed-stubs.')
        cls.addClassCleanup(temporary.cleanup)
        root = Path(temporary.name)
        (root / 'typed_ros_stub.hpp').write_text(STUB)
        for header in ('geometry_msgs/msg/twist.hpp', 'nav_msgs/msg/odometry.hpp', 'rclcpp/rclcpp.hpp',
                       'rosgraph_msgs/msg/clock.hpp', 'sensor_msgs/msg/joint_state.hpp',
                       'rmw/rmw.h', 'rmw/types.h'):
            target = root / header
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_text('#pragma once\n#include "typed_ros_stub.hpp"\n')
        cls.binary = root / 'adapter_typed_stub'
        result = subprocess.run(
            [compiler, '-std=c++17', '-Wall', '-Wextra', '-Wpedantic', '-Werror', '-pthread',
             '-I', str(root), '-I', str(ADAPTER), str(ADAPTER / 'adapter.cpp'), '-o', str(cls.binary)],
            capture_output=True, text=True, timeout=60)
        if result.returncode:
            raise AssertionError('Actual adapter.cpp failed compilation against typed local stubs:\n'
                                 + result.stdout + result.stderr)

    def execute_stub(self, changes=None, *, offline=False, graph=(), zero_after_first=False):
        with tempfile.TemporaryDirectory(prefix='adapter-typed-fixture.') as tmp:
            root = Path(tmp)
            evidence = root / 'evidence'
            evidence.mkdir()
            lease = root / 'synthetic.lease'
            lease.write_text('1.0' if graph else str(time.monotonic()))
            log = root / 'stub_calls.log'
            parameters = {
                'mode': 'prepare', 'evidence_dir': str(evidence), 'supervisor_lease': str(lease),
                'run_id': 'a' * 32, 'model_sha256': 'b' * 64, 'duration_wall_s': 10.,
                'wheelbase_m': 6.816500073351341, 'track_m': 2.598120190224205,
                'rear_right_y_m': -1.299, 'plugin_max_speed_mps': 20.,
                'plugin_max_steer_rad': .4797896546711007,
                'left_lower_rad': -.524, 'left_upper_rad': .524,
                'right_lower_rad': -.524, 'right_upper_rad': .524, 'base_to_rear_x_m': -3.502,
            }
            parameters.update(changes or {})
            argv = [str(self.binary), '--offline-self-test'] if offline else [str(self.binary), '--ros-args']
            if not offline:
                for key, value in parameters.items():
                    argv += ['-p', key + ':=' + (json.dumps(value) if isinstance(value, (str, bool)) else str(value))]
            env = {**os.environ, 'NAV2_TYPED_ROS_STUB_LOG': str(log), 'NAV2_TYPED_GRAPH_SCRIPT': ','.join(graph)}
            if zero_after_first:
                env['NAV2_TYPED_ZERO_AFTER_FIRST_GRAPH'] = '1'
            else:
                env.pop('NAV2_TYPED_ZERO_AFTER_FIRST_GRAPH', None)
            result = subprocess.run(argv, env=env,
                                    capture_output=True, text=True, timeout=10)
            calls = log.read_text().splitlines() if log.exists() else []
            files = {item.name: item.read_bytes() for item in evidence.iterdir() if item.is_file()}
            return result, calls, files

    def run_prepare_graph(self, graph, *, trace=False, zero_after_first=False, duration=10.0):
        parameters = {'temporal_trace_enabled': True, 'temporal_trace_source_commit': 'c' * 40,
                      'temporal_trace_image_id': 'sha256:' + 'd' * 64} if trace else {}
        parameters['duration_wall_s'] = duration
        result, calls, files = self.execute_stub(parameters, graph=graph, zero_after_first=zero_after_first)
        self.assertEqual(result.returncode, 4, result.stderr)
        self.assertFalse(any(call.startswith(('publisher_created:', 'publish:')) for call in calls))
        self.assertEqual('temporal_trace.bin' in files, trace)
        events = [json.loads(line) for line in files['adapter_events.jsonl'].splitlines()]
        diagnostics = [event['graph'] for event in events if event['event'] == 'GRAPH_ENDPOINT_DIAGNOSTIC']
        terminal = json.loads(files['adapter_heartbeat.json'])
        self.assertFalse(terminal['publisher_created'])
        return diagnostics, events, terminal, calls

    def test_prepare_provisional_resolution_and_post_pin_loss_are_identical_with_trace_off_and_on(self):
        outcomes = []
        script = ('unknown', 'unknown', 'known', 'unknown')
        for trace in (False, True):
            with self.subTest(trace=trace):
                graphs, events, terminal, calls = self.run_prepare_graph(script, trace=trace)
                observed = [call.split(':')[1] for call in calls if call.startswith('subscriber_snapshot:')]
                self.assertEqual(observed, list(script))
                self.assertEqual([e['monotonic_s'] for e in events if e['event'] == 'GRAPH_ENDPOINT_DIAGNOSTIC'],
                                 [1.125, 1.375, 1.5])
                # A repeated snapshot with the same provisional GID is deduplicated.
                pending, resolved, lost = graphs
                gid = '01' + '00' * 15
                compact = [(event['valid'], event['subscriber_gid'])
                           for event in events if event['event'] == 'GRAPH']
                self.assertEqual(compact, [(False, ''), (True, gid), (False, '')])
                self.assertEqual(pending['failed_predicates'], ['OUTPUT_SUBSCRIBER_NODE'])
                self.assertTrue(pending['strict_assessment']['terminal_fault'])
                self.assertEqual(pending['effective_decision']['discovery'], 'PROVISIONAL')
                self.assertEqual(pending['effective_decision']['candidate_gid'], gid)
                self.assertEqual(pending['effective_decision']['reason'], 'PREPARE_SUBSCRIBER_IDENTITY_PENDING')
                self.assertTrue(all(pending[key] is False for key in
                                    ('valid', 'transport_valid', 'source_pending', 'terminal_fault')))
                self.assertEqual(resolved['effective_decision']['discovery'], 'RESOLVED')
                self.assertTrue(resolved['valid'])
                self.assertTrue(lost['terminal_fault'])
                first = next(json.loads(call.partition(':')[2]) for call in calls
                             if call.startswith('heartbeat_after_first_graph:'))
                self.assertEqual((first['state'], first['subscriber_gid']), ('ARMING', ''))
                self.assertFalse(first['observations_ready'])
                self.assertFalse(first['clock_sync_pending'])
                self.assertEqual(terminal['state'], 'FAULT')
                self.assertEqual(terminal['subscriber_gid'], gid)
                self.assertEqual(terminal['command_count'], 0)
                outcomes.append((graphs, terminal['fault']))
        self.assertEqual(outcomes[0], outcomes[1])

    def test_missing_or_replaced_prepare_candidate_never_pins_or_waits_for_later_recovery(self):
        for second in ('absent', 'replacement'):
            with self.subTest(second=second):
                graphs, _, terminal, calls = self.run_prepare_graph(('unknown', second, 'known'))
                self.assertEqual([call for call in calls if call.startswith('subscriber_snapshot:')],
                                 ['subscriber_snapshot:unknown', 'subscriber_snapshot:' + second])
                rejected = graphs[-1]
                self.assertTrue(rejected['terminal_fault'])
                self.assertFalse(rejected['valid'])
                self.assertEqual(rejected['effective_decision']['discovery'], 'REJECTED')
                self.assertEqual(rejected['strict_assessment']['valid'], second == 'replacement')
                self.assertEqual((terminal['state'], terminal['subscriber_gid'], terminal['command_count']),
                                 ('FAULT', '', 0))

    def test_same_cycle_resolution_cannot_pin_after_unexpected_prepare_command(self):
        for trace in (False, True):
            with self.subTest(trace=trace):
                _, events, terminal, calls = self.run_prepare_graph(
                    ('unknown', 'known'), trace=trace, zero_after_first=True)
                self.assertLess(calls.index('injected_zero'), calls.index('subscriber_snapshot:known'))
                command, = [row for row in events if row['event'] == 'COMMAND']
                self.assertFalse(command['published'])
                self.assertEqual(terminal['fault'], 'UNEXPECTED_COMMAND_IN_READ_ONLY_PREPARATION')
                self.assertEqual((terminal['command_count'], terminal['subscriber_gid']), (1, ''))

    def test_prepare_query_returning_canonical_gid_at_deadline_cannot_pin(self):
        graphs, events, terminal, calls = self.run_prepare_graph(
            ('unknown', 'known_at_deadline', 'known'), duration=120.0)
        self.assertNotIn('subscriber_snapshot:known', calls)
        self.assertEqual([e['monotonic_s'] for e in events if e['event'] == 'GRAPH_ENDPOINT_DIAGNOSTIC'],
                         [1.125, 46.0])
        self.assertTrue(graphs[-1]['strict_assessment']['valid'])
        self.assertFalse(graphs[-1]['valid'])
        self.assertTrue(graphs[-1]['terminal_fault'])
        self.assertEqual((terminal['fault'], terminal['subscriber_gid']), ('ARMING_DEADLINE_EXPIRED', ''))

    def test_execute_unknown_subscriber_still_faults_in_first_graph_snapshot(self):
        result, calls, files = self.execute_stub(
            {'mode': 'execute', 'authorization_id': 'synthetic-stub-only'}, graph=('unknown', 'known'))
        self.assertEqual(result.returncode, 4, result.stderr)
        self.assertNotIn('subscriber_snapshot:known', calls)
        events = [json.loads(line) for line in files['adapter_events.jsonl'].splitlines()]
        graph, = [event['graph'] for event in events if event['event'] == 'GRAPH_ENDPOINT_DIAGNOSTIC']
        self.assertEqual(graph['counts'], {'input_publishers': 1, 'output_publishers': 1, 'output_subscribers': 1})
        self.assertEqual(graph['failed_predicates'], ['OUTPUT_SUBSCRIBER_NODE'])
        self.assertTrue(graph['terminal_fault'])
        self.assertNotIn('effective_decision', graph)
        self.assertNotIn('strict_assessment', graph)
        self.assertEqual(json.loads(files['adapter_heartbeat.json'])['fault'],
                         'UNEXPECTED_OR_MULTIPLE_COMMAND_ENDPOINTS')

    def test_offline_self_test_remains_exact_and_never_initializes_ros_stub(self):
        result, calls, files = self.execute_stub(offline=True)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(json.loads(result.stdout), {'status': 'OFFLINE_CORE_PASS',
                         'ros_initialized': False, 'publishers_created': 0, 'dynamic_validated': False})
        self.assertEqual(calls, [])
        self.assertEqual(files, {})

    def test_default_prepare_creates_no_trace_or_actuator_publisher(self):
        result, calls, files = self.execute_stub()
        self.assertEqual(result.returncode, 4, result.stderr)
        self.assertFalse(any(call.startswith(('publisher_created:', 'publish:')) for call in calls))
        self.assertNotIn('spin_some', calls)
        self.assertEqual(set(files), {'adapter_events.jsonl', 'adapter_heartbeat.json'})
        heartbeat = json.loads(files['adapter_heartbeat.json'])
        self.assertFalse(heartbeat['publisher_created'])
        self.assertEqual(heartbeat['fault'], 'ROS_CONTEXT_STOPPED')

    def test_execute_trace_is_rejected_before_any_publisher_or_subscription(self):
        result, calls, files = self.execute_stub({
            'mode': 'execute', 'authorization_id': 'synthetic-not-an-operational-authorization',
            'temporal_trace_enabled': True, 'temporal_trace_source_commit': 'c' * 40,
            'temporal_trace_image_id': 'sha256:' + 'd' * 64,
        })
        self.assertEqual(result.returncode, 3, result.stderr)
        self.assertIn('TRACE', result.stderr.upper())
        self.assertFalse(any(call.startswith(('publisher_created:', 'subscription_created:', 'publish:'))
                             for call in calls))
        self.assertEqual(files, {})

    def test_explicit_trace_false_is_default_prepare_without_trace_files(self):
        result, calls, files = self.execute_stub({
            'temporal_trace_enabled': False, 'temporal_trace_source_commit': 'unused-invalid-source',
            'temporal_trace_image_id': 'unused-invalid-image',
        })
        self.assertEqual(result.returncode, 4, result.stderr)
        self.assertFalse(any(call.startswith(('publisher_created:', 'publish:')) for call in calls))
        self.assertEqual(set(files), {'adapter_events.jsonl', 'adapter_heartbeat.json'})

    def test_invalid_cutoff_rejected_before_endpoints_and_trace_creation(self):
        for enabled, cutoff in ((False, 1.0), (True, -2.0), (True, 1e-20),
                                (True, float('nan')), (True, float('inf')), (True, 1e100)):
            with self.subTest(enabled=enabled, cutoff=cutoff):
                result, calls, files = self.execute_stub({
                    'temporal_trace_enabled': enabled, 'temporal_trace_cutoff_monotonic_s': cutoff})
                self.assertEqual(result.returncode, 3, result.stderr)
                self.assertIn('cutoff', result.stderr)
                self.assertFalse(any(call.startswith(('publisher_created:', 'subscription_created:', 'publish:'))
                                     for call in calls))
                self.assertEqual(files, {})

    def test_trace_prepare_rejects_missing_provenance_before_subscriptions(self):
        result, calls, files = self.execute_stub({'temporal_trace_enabled': True})
        self.assertEqual(result.returncode, 3, result.stderr)
        self.assertIn('TRACE', result.stderr.upper())
        self.assertFalse(any(call.startswith(('publisher_created:', 'subscription_created:', 'publish:'))
                             for call in calls))
        self.assertEqual(files, {})

    def test_explicit_read_only_trace_creates_diagnostic_file_without_publishers(self):
        result, calls, files = self.execute_stub({
            'temporal_trace_enabled': True, 'temporal_trace_source_commit': 'c' * 40,
            'temporal_trace_image_id': 'sha256:' + 'd' * 64,
        })
        self.assertEqual(result.returncode, 4, result.stderr)
        self.assertFalse(any(call.startswith(('publisher_created:', 'publish:')) for call in calls))
        self.assertNotIn('spin_some', calls)
        self.assertEqual(set(files), {'adapter_events.jsonl', 'adapter_heartbeat.json', 'temporal_trace.bin'})
        self.assertGreaterEqual(len(files['temporal_trace.bin']), 512)
        heartbeat = json.loads(files['adapter_heartbeat.json'])
        self.assertFalse(heartbeat['publisher_created'])
        self.assertFalse(heartbeat['dynamic_validated'])


if __name__ == '__main__':
    unittest.main()
