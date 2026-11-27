// Snapshot classification and evidence for the existing command graph contract.
// No ROS, publishers, retries, identity normalization or pinning changes here.
#pragma once

#include <cmath>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace commissioning::graph
{
inline constexpr const char * input_topic = "/commissioning/cmd_vel";
inline constexpr const char * output_topic = "/actuation/steering_command";
inline constexpr const char * ros_type = "geometry_msgs/msg/Twist";
inline constexpr const char * input_node = "/phase_a_commissioning_source";
inline constexpr const char * output_node = "/phase_a_ackermann_guard";
inline constexpr const char * subscriber_node = "/ackermann_drive";

struct Endpoint
{
  std::string name, node_namespace, topic_type, gid;
};

struct Snapshot
{
  std::vector<Endpoint> inputs, outputs, subscribers;
};

struct Assessment
{
  size_t expected_inputs = 0, expected_outputs = 0;
  bool source_valid = false, transport_valid = false, valid = false;
  bool terminal = false, source_pending = false;
  std::string source, actuator, destination;
  std::vector<std::string> failed_predicates, terminal_predicates;
};

inline std::string qualified_name(const Endpoint & endpoint)
{
  // Intentionally identical to the original adapter rule. Retain raw fields
  // in the evidence; do not silently normalize unknown/empty namespaces.
  return (endpoint.node_namespace == "/" ? "" : endpoint.node_namespace) + "/" + endpoint.name;
}

inline Assessment assess_graph(bool execute, const Snapshot & graph, const std::string & own_gid)
{
  Assessment result;
  result.expected_inputs = execute ? 1 : 0;
  result.expected_outputs = execute ? 1 : 0;
  auto check = [&](const char * name, bool passed) {
      if (!passed) {result.failed_predicates.emplace_back(name);}
      return passed;
    };
  const bool input_count = check("INPUT_PUBLISHER_COUNT", graph.inputs.size() == result.expected_inputs);
  const bool output_count = check("OUTPUT_PUBLISHER_COUNT", graph.outputs.size() == result.expected_outputs);
  const bool subscriber_count = check("OUTPUT_SUBSCRIBER_COUNT", graph.subscribers.size() == 1);
  result.source_valid = input_count;
  result.transport_valid = output_count && subscriber_count;
  bool subscriber_identity = true, subscriber_type = true;
  if (graph.subscribers.size() == 1) {
    const auto & endpoint = graph.subscribers[0];
    result.destination = endpoint.gid;
    subscriber_identity = check("OUTPUT_SUBSCRIBER_NODE", qualified_name(endpoint) == subscriber_node);
    subscriber_type = check("OUTPUT_SUBSCRIBER_TYPE", endpoint.topic_type == ros_type);
    const bool gid_present = check("OUTPUT_SUBSCRIBER_GID_PRESENT", !result.destination.empty());
    result.transport_valid &= subscriber_identity && subscriber_type && gid_present;
  }
  if (execute && graph.inputs.size() == 1) {
    const auto & endpoint = graph.inputs[0];
    result.source = endpoint.gid;
    const bool identity = check("INPUT_PUBLISHER_NODE", qualified_name(endpoint) == input_node);
    const bool type = check("INPUT_PUBLISHER_TYPE", endpoint.topic_type == ros_type);
    const bool gid_present = check("INPUT_PUBLISHER_GID_PRESENT", !result.source.empty());
    result.source_valid &= identity && type && gid_present;
  }
  if (execute && graph.outputs.size() == 1) {
    const auto & endpoint = graph.outputs[0];
    result.actuator = endpoint.gid;
    const bool identity = check("OUTPUT_PUBLISHER_NODE", qualified_name(endpoint) == output_node);
    const bool type = check("OUTPUT_PUBLISHER_TYPE", endpoint.topic_type == ros_type);
    const bool self_gid = check("OUTPUT_PUBLISHER_SELF_GID_MATCH", result.actuator == own_gid);
    const bool gid_present = check("OUTPUT_PUBLISHER_GID_PRESENT", !result.actuator.empty());
    result.transport_valid &= identity && type && self_gid && gid_present;
  }
  result.valid = result.source_valid && result.transport_valid;
  auto terminal = [&](const char * name, bool failed) {
      if (failed) {result.terminal_predicates.emplace_back(name);}
      result.terminal |= failed;
    };
  // Preserve all original immediate-fault branches exactly. In particular,
  // an empty subscriber GID alone is not reclassified as an immediate unknown
  // endpoint during prepare; observe_graph/poll retain their existing policy.
  terminal("INPUT_PUBLISHER_COUNT_EXCEEDED", graph.inputs.size() > result.expected_inputs);
  terminal("OUTPUT_PUBLISHER_COUNT_EXCEEDED", graph.outputs.size() > result.expected_outputs);
  terminal("OUTPUT_SUBSCRIBER_COUNT_EXCEEDED", graph.subscribers.size() > 1);
  terminal("SINGLE_INPUT_PUBLISHER_INVALID", graph.inputs.size() == 1 && !result.source_valid);
  terminal("SINGLE_OUTPUT_SUBSCRIBER_IDENTITY_OR_TYPE_INVALID",
    graph.subscribers.size() == 1 && (!subscriber_identity || !subscriber_type));
  terminal("SINGLE_OUTPUT_PUBLISHER_TRANSPORT_INVALID_WITH_SUBSCRIBER",
    graph.outputs.size() == 1 && execute && !result.transport_valid && graph.subscribers.size() == 1);
  result.source_pending = result.transport_valid && execute && graph.inputs.empty();
  return result;
}

inline std::string json_quote(const std::string & value)
{
  std::ostringstream out; out << '"';
  for (unsigned char c : value) {
    if (c == '"' || c == '\\') {out << '\\' << static_cast<char>(c);}
    else if (c < 32) {out << "\\u" << std::hex << std::setw(4) << std::setfill('0') << unsigned(c) << std::dec;}
    else {out << static_cast<char>(c);}
  }
  out << '"'; return out.str();
}

inline const char * boolean(bool value) {return value ? "true" : "false";}

inline std::string strings_json(const std::vector<std::string> & values)
{
  std::string out = "[";
  for (size_t i = 0; i < values.size(); ++i) {out += (i ? "," : "") + json_quote(values[i]);}
  return out + "]";
}

inline std::string endpoints_json(const std::vector<Endpoint> & endpoints, const char * topic)
{
  std::string out = "[";
  for (size_t i = 0; i < endpoints.size(); ++i) {
    const auto & endpoint = endpoints[i];
    out += (i ? "," : "") + std::string("{\"node_name\":") + json_quote(endpoint.name) +
      ",\"node_namespace\":" + json_quote(endpoint.node_namespace) +
      ",\"qualified_name\":" + json_quote(qualified_name(endpoint)) +
      ",\"ros_type\":" + json_quote(endpoint.topic_type) +
      ",\"topic\":" + json_quote(topic) + ",\"gid\":" + json_quote(endpoint.gid) + "}";
  }
  return out + "]";
}

inline std::string details_json(bool execute, const Snapshot & graph,
  const Assessment & assessment, const std::string & own_gid)
{
  return std::string("{\"mode\":") + json_quote(execute ? "execute" : "prepare") +
    ",\"snapshot_scope\":\"LOCAL_GRAPH_QUERIES_NOT_ATOMIC\",\"counts\":{\"input_publishers\":" +
    std::to_string(graph.inputs.size()) + ",\"output_publishers\":" + std::to_string(graph.outputs.size()) +
    ",\"output_subscribers\":" + std::to_string(graph.subscribers.size()) +
    "},\"expected\":{\"input_publishers\":" + std::to_string(assessment.expected_inputs) +
    ",\"output_publishers\":" + std::to_string(assessment.expected_outputs) +
    ",\"output_subscribers\":1,\"input_node\":" + json_quote(input_node) +
    ",\"output_publisher_node\":" + json_quote(output_node) +
    ",\"output_subscriber_node\":" + json_quote(subscriber_node) +
    ",\"ros_type\":" + json_quote(ros_type) + ",\"self_publisher_gid\":" + json_quote(own_gid) +
    "},\"endpoints\":{\"input_publishers\":" + endpoints_json(graph.inputs, input_topic) +
    ",\"output_publishers\":" + endpoints_json(graph.outputs, output_topic) +
    ",\"output_subscribers\":" + endpoints_json(graph.subscribers, output_topic) +
    "},\"source_valid\":" + boolean(assessment.source_valid) +
    ",\"transport_valid\":" + boolean(assessment.transport_valid) +
    ",\"valid\":" + boolean(assessment.valid) + ",\"terminal_fault\":" + boolean(assessment.terminal) +
    ",\"source_pending\":" + boolean(assessment.source_pending) +
    ",\"failed_predicates\":" + strings_json(assessment.failed_predicates) +
    ",\"terminal_predicates\":" + strings_json(assessment.terminal_predicates) + "}";
}

inline std::string diagnostic_json(const std::string & run_id, double now, bool execute,
  const Snapshot & graph, const Assessment & assessment, const std::string & own_gid)
{
  if (!std::isfinite(now)) {throw std::invalid_argument("Nonfinite graph diagnostic timestamp");}
  std::ostringstream stamp; stamp << std::setprecision(17) << now;
  return "{\"schema_version\":1,\"event\":\"GRAPH_ENDPOINT_DIAGNOSTIC\",\"run_id\":" +
    json_quote(run_id) + ",\"monotonic_s\":" + stamp.str() + ",\"graph\":" +
    details_json(execute, graph, assessment, own_gid) + "}";
}
}  // namespace commissioning::graph
