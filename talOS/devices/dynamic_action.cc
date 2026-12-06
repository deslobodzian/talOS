#include "talOS/devices/dynamic_action.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

#include "flatbuffers/reflection.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/devices/target_detail.h"
#include "talOS/introspection/describe.h"
#include "talOS/introspection/names.h"
#include "talOS/node/access.h"
#include "talOS/node/node.h"
#include "talOS/schema/field_path.h"
#include "talOS/schema/identity.h"
#include "talOS/schema/schema_hash.h"
#include "talOS/schema/verify.h"

namespace talos {

namespace {

enum class CompareKind : std::uint8_t {
  kBool = 0,
  kInt64 = 1,
  kUint64 = 2,
  kDouble = 3,
};

struct UntilPlan {
  std::size_t watch_index{0};
  std::size_t offset{0};
  reflection::BaseType base_type{reflection::BaseType::None};
  CompareKind compare_kind{CompareKind::kBool};
  DynamicCompareOp op{DynamicCompareOp::kEquals};
  bool expected_bool{false};
  std::int64_t expected_i64{0};
  std::uint64_t expected_u64{0};
  double expected_double{0.0};
};

struct LaneEntry {
  std::string subsystem;
  std::string source;
  std::size_t lane_handle{0};
};

struct WatchEntry {
  std::string topic;
  std::size_t subscription{0};
};

struct ActionEntry {
  std::string name;
  std::size_t lane_index{0};
  std::vector<std::byte> payload;
  bool has_until{false};
  UntilPlan until;
};

constexpr bool IsOrderingOp(DynamicCompareOp op) noexcept {
  return op == DynamicCompareOp::kAtLeast || op == DynamicCompareOp::kAtMost;
}

void CheckCompareOp(DynamicCompareOp op, std::string_view where) {
  switch (op) {
    case DynamicCompareOp::kEquals:
    case DynamicCompareOp::kNotEquals:
    case DynamicCompareOp::kAtLeast:
    case DynamicCompareOp::kAtMost:
      return;
  }
  throw std::invalid_argument(std::string{where} +
                              ": unknown comparison operator " +
                              std::to_string(static_cast<unsigned>(op)));
}

void ValidateFieldPathSyntax(std::string_view path, std::string_view where) {
  if (path.empty()) {
    throw std::invalid_argument(std::string{where} + ": empty field path");
  }
  if (path.front() == '/' || path.back() == '/' ||
      path.find("//") != std::string_view::npos) {
    throw std::invalid_argument(std::string{where} + ": invalid field path '" +
                                std::string{path} + "'");
  }
}

void ValidateValueSyntax(const DynamicFieldValue& value,
                         std::string_view where) {
  if (const auto* d = std::get_if<double>(&value);
      d != nullptr && !std::isfinite(*d)) {
    throw std::invalid_argument(std::string{where} + ": value must be finite");
  }
}

void EncodeDynamicField(std::byte* message, const schema::ResolvedField& field,
                        const DynamicFieldValue& value,
                        std::string_view where) {
  if (const auto* u = std::get_if<std::uint64_t>(&value)) {
    const std::string at{where};
    if (field.base_type == reflection::BaseType::Bool) {
      throw std::invalid_argument(at + ": field '" + field.leaf_name +
                                  "' is bool but value is not a boolean");
    }
    if (field.enum_def != nullptr) {
      throw std::invalid_argument(at + ": field '" + field.leaf_name +
                                  "' is enum but value is not a string");
    }
    if (field.base_type == reflection::BaseType::ULong) {
      std::memcpy(message + field.offset, u, sizeof(*u));
      return;
    }
    if (field.base_type == reflection::BaseType::Float ||
        field.base_type == reflection::BaseType::Double) {
      schema::EncodeNumber(message + field.offset, field.base_type,
                           static_cast<double>(*u), where);
      return;
    }
    if (*u >
        static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max())) {
      throw std::invalid_argument(at + ": value " + std::to_string(*u) +
                                  " does not fit integer field");
    }
    schema::EncodeField(message, field,
                        schema::FieldValue{static_cast<std::int64_t>(*u)},
                        where);
    return;
  }
  const schema::FieldValue fv = std::visit(
      [](const auto& v) -> schema::FieldValue {
        using T = std::decay_t<decltype(v)>;
        if constexpr (std::is_same_v<T, std::uint64_t>) {
          return std::int64_t{0};  // unreachable; handled above
        } else {
          return schema::FieldValue{v};
        }
      },
      value);
  schema::EncodeField(message, field, fv, where);
}

bool ContainsSource(const std::vector<std::string>& sources,
                    std::string_view source) {
  return std::find(sources.begin(), sources.end(), source) != sources.end();
}

void RefuseIfTeleopLane(const config::RobotConfig& config,
                        std::string_view subsystem, std::string_view source,
                        std::string_view resolved_lane_topic,
                        std::string_view where) {
  const auto refuse = [&](std::string_view reason) {
    throw std::invalid_argument(
        std::string{where} + ": target lane '" +
        std::string{resolved_lane_topic} + "' " + std::string{reason} +
        " and DynamicActions has no OperatorArming; teleop-policy lanes must "
        "be opened with talos::OperatorArming (REQ-SAFE-14)");
  };

  const config::TargetPolicy& policy = config.TargetsFor(subsystem);
  if (ContainsSource(policy.teleop, source)) {
    refuse("is in " + std::string{subsystem} + "'s teleop target policy");
  }
  if (const auto parts =
          introspect::naming::TargetLaneCollisionParts(resolved_lane_topic)) {
    if (ContainsSource(config.TargetsFor(parts->subsystem).teleop,
                       parts->source)) {
      refuse("is in " + std::string{parts->subsystem} +
             "'s teleop target policy");
    }
  }
  const auto check_remapped_teleop = [&](std::string_view sub_name,
                                         const config::TargetPolicy& sub_pol) {
    for (const std::string& teleop_src : sub_pol.teleop) {
      if (config::ResolveNodeTopic(config, sub_name, "target/" + teleop_src) ==
          resolved_lane_topic) {
        refuse("is where " + std::string{sub_name} +
               "'s Target reads its teleop source '" + teleop_src + "'");
      }
    }
  };
  check_remapped_teleop(subsystem, policy);
  for (const auto& [sub_name, sub_pol] : config.subsystem_targets) {
    check_remapped_teleop(sub_name, sub_pol);
  }
  for (const auto& [sub_name, _] : config.subsystems) {
    check_remapped_teleop(sub_name, config.TargetsFor(sub_name));
  }
}

void ValidateLanePolicy(const config::RobotConfig& config,
                        std::string_view subsystem, std::string_view source,
                        std::string_view resolved_lane_topic,
                        std::string_view where) {
  const config::TargetPolicy& policy = config.TargetsFor(subsystem);
  const std::vector<std::string> all_sources = policy.Sources();
  if (!ContainsSource(all_sources, source)) {
    throw std::invalid_argument(
        std::string{where} + ": source '" + std::string{source} +
        "' is not in subsystem '" + std::string{subsystem} + "' target policy");
  }
  if (source == "auto" && !ContainsSource(policy.autonomous, "auto")) {
    throw std::invalid_argument(
        std::string{where} + ": 'auto' is missing from subsystem '" +
        std::string{subsystem} + "' autonomous target policy");
  }
  RefuseIfTeleopLane(config, subsystem, source, resolved_lane_topic, where);
}

const introspect::naming::SourceShape* FindTargetLaneReader(
    const introspect::DeclaredGraph& graph, std::string_view topic) {
  for (const auto& node_desc : graph) {
    for (const auto& src : node_desc.sources) {
      if (src.name == topic && introspect::naming::IsReader(src.kind) &&
          !src.observer()) {
        return &src;
      }
    }
  }
  return nullptr;
}

const introspect::naming::SourceShape* FindTopicPublisher(
    const introspect::DeclaredGraph& graph, std::string_view topic) {
  for (const auto& node_desc : graph) {
    for (const auto& src : node_desc.sources) {
      if (src.name == topic && introspect::naming::IsSender(src.kind)) {
        return &src;
      }
    }
  }
  return nullptr;
}

bool EvaluateUntil(const UntilPlan& until, const std::byte* message) noexcept {
  const std::byte* const data = message + until.offset;
  switch (until.compare_kind) {
    case CompareKind::kBool: {
      const bool actual = schema::ReadBool(until.base_type, data);
      return until.op == DynamicCompareOp::kEquals
                 ? (actual == until.expected_bool)
                 : (actual != until.expected_bool);
    }
    case CompareKind::kInt64: {
      const std::int64_t actual = schema::ReadInt64(until.base_type, data);
      switch (until.op) {
        case DynamicCompareOp::kEquals:
          return actual == until.expected_i64;
        case DynamicCompareOp::kNotEquals:
          return actual != until.expected_i64;
        case DynamicCompareOp::kAtLeast:
          return actual >= until.expected_i64;
        case DynamicCompareOp::kAtMost:
          return actual <= until.expected_i64;
      }
      return false;
    }
    case CompareKind::kUint64: {
      const auto actual =
          static_cast<std::uint64_t>(schema::ReadInt64(until.base_type, data));
      switch (until.op) {
        case DynamicCompareOp::kEquals:
          return actual == until.expected_u64;
        case DynamicCompareOp::kNotEquals:
          return actual != until.expected_u64;
        case DynamicCompareOp::kAtLeast:
          return actual >= until.expected_u64;
        case DynamicCompareOp::kAtMost:
          return actual <= until.expected_u64;
      }
      return false;
    }
    case CompareKind::kDouble: {
      const double actual = schema::ReadDouble(until.base_type, data);
      if (!std::isfinite(actual)) return false;
      switch (until.op) {
        case DynamicCompareOp::kEquals:
          return actual == until.expected_double;
        case DynamicCompareOp::kNotEquals:
          return actual != until.expected_double;
        case DynamicCompareOp::kAtLeast:
          return actual >= until.expected_double;
        case DynamicCompareOp::kAtMost:
          return actual <= until.expected_double;
      }
      return false;
    }
  }
  return false;
}

}  // namespace

struct DynamicActions::Impl {
  Node* node{nullptr};
  Duration timeout{};
  bool bound{false};
  std::vector<LaneEntry> lanes;
  std::vector<WatchEntry> watches;
  std::vector<ActionEntry> actions;
  std::map<std::string, std::size_t, std::less<>> action_by_name;
};

DynamicActions::DynamicActions(Node& node,
                               std::span<const DynamicActionSpec> specs)
    : impl_{std::make_unique<Impl>()} {
  using detail::NodeAccess;
  using detail::TargetAccess;

  NodeAccess::require_loop_thread(node, "DynamicActions");
  NodeAccess::check_open(node, "DynamicActions");
  impl_->node = &node;
  impl_->timeout = NodeAccess::freshness_timeout(node);

  // Empty specs: do not touch declared_graph so the node stays off Pass 2.
  if (specs.empty()) {
    return;
  }

  // Pass-1 syntax validation (runs immediately, even when declared_graph is
  // null) and metadata indexing so find_action/find_lane/lane_of/has_until work
  // in Pass 1 and Pass 2 alike.
  std::vector<LaneEntry> lanes;
  std::vector<ActionEntry> actions;
  actions.reserve(specs.size());
  std::map<std::string, std::size_t, std::less<>> action_by_name;
  std::map<std::pair<std::string, std::string>, std::size_t> lane_by_key;

  for (std::size_t i = 0; i < specs.size(); ++i) {
    const DynamicActionSpec& spec = specs[i];
    const std::string where =
        spec.name.empty() ? ("DynamicActions[" + std::to_string(i) + "]")
                          : ("DynamicActions['" + spec.name + "']");

    if (spec.name.empty()) {
      throw std::invalid_argument(where + ": action name is empty");
    }
    if (action_by_name.contains(spec.name)) {
      throw std::invalid_argument(where + ": duplicate action name '" +
                                  spec.name + "'");
    }
    if (auto problem = introspect::naming::CheckNodeName(spec.subsystem)) {
      throw std::invalid_argument(where + ": " + *problem);
    }
    if (auto problem =
            introspect::naming::CheckTargetLane(spec.subsystem, spec.source)) {
      throw std::invalid_argument(where + ": " + *problem);
    }
    if (spec.target.empty()) {
      throw std::invalid_argument(where +
                                  ": target must assign at least one field");
    }
    for (const auto& [path, value] : spec.defaults) {
      const std::string field_where = where + ".defaults." + path;
      ValidateFieldPathSyntax(path, field_where);
      ValidateValueSyntax(value, field_where);
    }
    for (const auto& [path, value] : spec.target) {
      const std::string field_where = where + ".target." + path;
      ValidateFieldPathSyntax(path, field_where);
      ValidateValueSyntax(value, field_where);
    }
    if (spec.until.has_value()) {
      const DynamicUntilSpec& until = *spec.until;
      const std::string topic =
          until.topic.empty() ? ("/" + spec.subsystem + "/state") : until.topic;
      if (auto problem = introspect::naming::CheckTopicName(topic)) {
        throw std::invalid_argument(where + ".until.topic: " + *problem);
      }
      ValidateFieldPathSyntax(until.field, where + ".until.field");
      CheckCompareOp(until.op, where + ".until.op");
      ValidateValueSyntax(until.value, where + ".until.value");
      if (IsOrderingOp(until.op) &&
          (std::holds_alternative<bool>(until.value) ||
           std::holds_alternative<std::string>(until.value))) {
        throw std::invalid_argument(
            where +
            ".until: ordering comparator is not allowed on bool or "
            "enum values");
      }
    }

    auto [lane_it, inserted] =
        lane_by_key.try_emplace({spec.subsystem, spec.source}, lanes.size());
    if (inserted) {
      lanes.push_back(LaneEntry{
          .subsystem = spec.subsystem,
          .source = spec.source,
      });
    }

    action_by_name.emplace(spec.name, actions.size());
    actions.push_back(ActionEntry{
        .name = spec.name,
        .lane_index = lane_it->second,
        .has_until = spec.until.has_value(),
    });
  }

  // Ask for the declared graph so the launcher runs Pass 2.
  const introspect::DeclaredGraph* graph = NodeAccess::declared_graph(node);
  if (graph == nullptr) {
    impl_->lanes = std::move(lanes);
    impl_->actions = std::move(actions);
    impl_->action_by_name = std::move(action_by_name);
    impl_->bound = false;
    return;
  }

  const config::RobotConfig& config = NodeAccess::robot_config(node);

  // Stage 1: validate every unique target lane's policy and resolve its reader
  // schema in DeclaredGraph before mutating the node.
  struct PendingLane {
    std::string effective_source;
    std::string resolved_topic;
    std::size_t inner_bytes{0};
    std::size_t inner_alignment{0};
    schema::Identity inner_identity;
    const reflection::Schema* schema{nullptr};
    const reflection::Object* object{nullptr};
    std::vector<std::string> scalar_paths;
  };
  std::vector<PendingLane> pending_lanes(lanes.size());
  std::set<std::string, std::less<>> seen_published_topics;

  for (std::size_t li = 0; li < lanes.size(); ++li) {
    const LaneEntry& lane = lanes[li];
    const std::string lane_where =
        "DynamicActions[" + lane.subsystem + "/" + lane.source + "]";
    const std::string raw_topic =
        introspect::naming::TargetLaneTopic(lane.subsystem, lane.source);
    const std::string target_topic = config::ResolveNodeTopic(
        config, lane.subsystem, "target/" + lane.source);

    ValidateLanePolicy(config, lane.subsystem, lane.source, raw_topic,
                       lane_where);
    if (target_topic != raw_topic) {
      RefuseIfTeleopLane(config, lane.subsystem, lane.source, target_topic,
                         lane_where);
    }

    const auto target_parts =
        introspect::naming::IsTargetLane(target_topic)
            ? introspect::naming::TargetLaneCollisionParts(target_topic)
            : std::nullopt;
    if (!target_parts.has_value() ||
        target_parts->subsystem != lane.subsystem) {
      throw std::invalid_argument(
          lane_where + ": [subsystems." + lane.subsystem +
          ".remap] moves 'target/" + lane.source + "' to '" + target_topic +
          "', which is not a target lane of '" + lane.subsystem + "'");
    }
    const std::string effective_source{target_parts->source};

    // TargetAccess::open_lane publishes TargetLaneTopic(subsystem,
    // effective_source) == target_topic, which Node::Impl::AddPublisher then
    // resolves through this node's own remap table. Verify what will actually
    // be published matches a reader in DeclaredGraph and is neither a teleop
    // lane nor moved off the target subsystem.
    const std::string published_topic =
        config::ResolveNodeTopic(config, node.name(), target_topic);
    if (published_topic != target_topic) {
      RefuseIfTeleopLane(config, lane.subsystem, lane.source, published_topic,
                         lane_where);
      const auto pub_parts =
          introspect::naming::IsTargetLane(published_topic)
              ? introspect::naming::TargetLaneCollisionParts(published_topic)
              : std::nullopt;
      if (!pub_parts.has_value() || pub_parts->subsystem != lane.subsystem) {
        throw std::invalid_argument(
            lane_where + ": [subsystems." + std::string{node.name()} +
            ".remap] moves '" + target_topic + "' to '" + published_topic +
            "', which is not a target lane of '" + lane.subsystem + "'");
      }
    }
    if (!seen_published_topics.insert(published_topic).second) {
      throw std::invalid_argument(lane_where +
                                  ": multiple target lanes resolve to '" +
                                  published_topic + "'");
    }

    const introspect::naming::SourceShape* reader =
        FindTargetLaneReader(*graph, published_topic);
    if (reader == nullptr) {
      throw std::invalid_argument(lane_where + ": no reader of '" +
                                  published_topic + "' in the graph");
    }

    const reflection::Schema* schema = schema::VerifySchema(reader->bfbs);
    if (schema == nullptr) {
      throw std::invalid_argument(lane_where +
                                  ": invalid reflection schema "
                                  "on '" +
                                  published_topic + "'");
    }
    const std::string_view inner_name = schema::EnvelopeInner(reader->schema);
    if (inner_name.empty()) {
      throw std::invalid_argument(
          lane_where +
          ": reader schema is not a target envelope: " + reader->schema);
    }
    const reflection::Object* object =
        schema->objects() != nullptr
            ? schema->objects()->LookupByKey(std::string{inner_name}.c_str())
            : nullptr;
    if (object == nullptr || !object->is_struct() || object->bytesize() <= 0 ||
        object->minalign() <= 0) {
      throw std::invalid_argument(lane_where +
                                  ": target message is not a struct in "
                                  "schema: " +
                                  std::string{inner_name});
    }

    const auto inner_bytes = static_cast<std::size_t>(object->bytesize());
    const auto inner_alignment = static_cast<std::size_t>(object->minalign());
    const std::uint64_t inner_hash = schema::struct_hash(*schema, *object);
    schema::Identity inner_identity{std::string{inner_name}, inner_hash,
                                    reader->bfbs};

    const std::size_t expected_envelope_bytes =
        detail::TargetEnvelopeBytes(inner_bytes, inner_alignment);
    if (reader->message_bytes != expected_envelope_bytes) {
      throw std::invalid_argument(lane_where + ": reader message size " +
                                  std::to_string(reader->message_bytes) +
                                  " does not match target envelope size " +
                                  std::to_string(expected_envelope_bytes));
    }
    if (schema::Envelope(inner_identity).hash != reader->schema_hash) {
      throw std::invalid_argument(
          lane_where + ": reader schema hash does not match .bfbs for '" +
          std::string{inner_name} + "'");
    }

    pending_lanes[li] = PendingLane{
        .effective_source = effective_source,
        .resolved_topic = published_topic,
        .inner_bytes = inner_bytes,
        .inner_alignment = inner_alignment,
        .inner_identity = std::move(inner_identity),
        .schema = schema,
        .object = object,
        .scalar_paths = schema::ScalarPaths(*schema, *object),
    };
  }

  // Stage 2: validate and pre-encode every action's payload (defaults, then
  // target) and verify every scalar field is assigned (fail closed).
  for (std::size_t i = 0; i < specs.size(); ++i) {
    const DynamicActionSpec& spec = specs[i];
    const std::string where = "DynamicActions['" + spec.name + "']";
    const PendingLane& pl = pending_lanes[actions[i].lane_index];

    std::vector<std::byte> payload(pl.inner_bytes, std::byte{0});
    std::set<std::string, std::less<>> assigned;

    for (const auto& [path, value] : spec.defaults) {
      const std::string field_where = where + ".defaults." + path;
      const schema::ResolvedField rf =
          schema::ResolveField(*pl.schema, *pl.object, path, field_where);
      EncodeDynamicField(payload.data(), rf, value, field_where);
      assigned.insert(path);
    }
    for (const auto& [path, value] : spec.target) {
      const std::string field_where = where + ".target." + path;
      const schema::ResolvedField rf =
          schema::ResolveField(*pl.schema, *pl.object, path, field_where);
      EncodeDynamicField(payload.data(), rf, value, field_where);
      assigned.insert(path);
    }
    for (const std::string& path : pl.scalar_paths) {
      if (!assigned.contains(path)) {
        throw std::invalid_argument(where + " (" + pl.resolved_topic +
                                    "): field '" + path +
                                    "' must be assigned in target or defaults");
      }
    }

    actions[i].payload = std::move(payload);
  }

  // Stage 3: validate every action's `until` condition and deduplicate watched
  // topics before opening any subscriptions on the node.
  struct PendingWatch {
    std::string subscribe_topic;
    std::string resolved_topic;
    std::size_t message_bytes{0};
    std::size_t alignment{kMessageAlignment};
    schema::Identity identity;
    const reflection::Schema* schema{nullptr};
    const reflection::Object* object{nullptr};
  };
  std::vector<PendingWatch> pending_watches;
  std::map<std::string, std::size_t, std::less<>> watch_by_topic;

  for (std::size_t i = 0; i < specs.size(); ++i) {
    if (!specs[i].until.has_value()) continue;
    const DynamicActionSpec& spec = specs[i];
    const DynamicUntilSpec& until = *spec.until;
    const std::string where = "DynamicActions['" + spec.name + "'].until";
    const std::string subscribe_topic =
        until.topic.empty()
            ? config::ResolveNodeTopic(config, spec.subsystem, "state")
            : until.topic;
    if (auto problem = introspect::naming::CheckTopicName(subscribe_topic)) {
      throw std::invalid_argument(where + ".topic: " + *problem);
    }
    const std::string resolved_topic =
        config::ResolveNodeTopic(config, node.name(), subscribe_topic);

    auto [watch_it, inserted] =
        watch_by_topic.try_emplace(resolved_topic, pending_watches.size());
    if (inserted) {
      const introspect::naming::SourceShape* publisher =
          FindTopicPublisher(*graph, resolved_topic);
      if (publisher == nullptr) {
        throw std::invalid_argument(where + ": no publisher of '" +
                                    resolved_topic + "' in the graph");
      }
      if (!schema::EnvelopeInner(publisher->schema).empty()) {
        throw std::invalid_argument(where +
                                    ": cannot watch target envelope topic '" +
                                    resolved_topic + "'");
      }
      const reflection::Schema* schema = schema::VerifySchema(publisher->bfbs);
      if (schema == nullptr) {
        throw std::invalid_argument(where + ": invalid reflection schema on '" +
                                    resolved_topic + "'");
      }
      const reflection::Object* object =
          schema->objects() != nullptr
              ? schema->objects()->LookupByKey(publisher->schema.c_str())
              : nullptr;
      if (object == nullptr || !object->is_struct() ||
          object->bytesize() <= 0) {
        throw std::invalid_argument(where + ": watched message '" +
                                    publisher->schema +
                                    "' is not a struct in schema");
      }
      if (static_cast<std::size_t>(object->bytesize()) !=
          publisher->message_bytes) {
        throw std::invalid_argument(where + ": publisher message size " +
                                    std::to_string(publisher->message_bytes) +
                                    " does not match schema struct size " +
                                    std::to_string(object->bytesize()));
      }
      if (schema::struct_hash(*schema, *object) != publisher->schema_hash) {
        throw std::invalid_argument(
            where + ": publisher schema hash does not match .bfbs for '" +
            publisher->schema + "'");
      }
      pending_watches.push_back(PendingWatch{
          .subscribe_topic = subscribe_topic,
          .resolved_topic = resolved_topic,
          .message_bytes = publisher->message_bytes,
          .alignment = publisher->alignment != 0 ? publisher->alignment
                                                 : kMessageAlignment,
          .identity = schema::Identity{publisher->schema,
                                       publisher->schema_hash, publisher->bfbs},
          .schema = schema,
          .object = object,
      });
    }

    const std::size_t watch_index = watch_it->second;
    const PendingWatch& pw = pending_watches[watch_index];
    const schema::ResolvedField rf =
        schema::ResolveField(*pw.schema, *pw.object, until.field, where);

    if (IsOrderingOp(until.op) && (rf.base_type == reflection::BaseType::Bool ||
                                   rf.enum_def != nullptr)) {
      throw std::invalid_argument(
          where +
          ": ordering comparator (at_least/at_most) is not allowed on "
          "bool or enum field '" +
          until.field + "'");
    }

    schema::ResolvedField zero_rf = rf;
    zero_rf.offset = 0;
    std::array<std::byte, 8> encoded{};
    EncodeDynamicField(encoded.data(), zero_rf, until.value, where);

    UntilPlan plan;
    plan.watch_index = watch_index;
    plan.offset = rf.offset;
    plan.base_type = rf.base_type;
    plan.op = until.op;
    if (rf.base_type == reflection::BaseType::Bool) {
      plan.compare_kind = CompareKind::kBool;
      plan.expected_bool = schema::ReadBool(rf.base_type, encoded.data());
    } else if (rf.base_type == reflection::BaseType::Float ||
               rf.base_type == reflection::BaseType::Double) {
      plan.compare_kind = CompareKind::kDouble;
      plan.expected_double = schema::ReadDouble(rf.base_type, encoded.data());
    } else if (rf.base_type == reflection::BaseType::ULong) {
      plan.compare_kind = CompareKind::kUint64;
      plan.expected_u64 = static_cast<std::uint64_t>(
          schema::ReadInt64(rf.base_type, encoded.data()));
    } else {
      plan.compare_kind = CompareKind::kInt64;
      plan.expected_i64 = schema::ReadInt64(rf.base_type, encoded.data());
    }
    actions[i].until = plan;
  }

  // Stage 4: all validation passed. Open one TargetLane per unique lane and
  // one latest-only subscription per unique watched topic.
  for (std::size_t li = 0; li < lanes.size(); ++li) {
    const PendingLane& pl = pending_lanes[li];
    lanes[li].lane_handle = TargetAccess::open_lane(
        node, lanes[li].subsystem, pl.effective_source, pl.inner_bytes,
        pl.inner_alignment, pl.inner_identity);
  }

  std::vector<WatchEntry> watches;
  watches.reserve(pending_watches.size());
  for (const PendingWatch& pw : pending_watches) {
    const std::size_t sub = NodeAccess::add_subscription(
        node, pw.subscribe_topic, pw.message_bytes, pw.alignment, pw.identity,
        /*optional=*/false, {});
    watches.push_back(WatchEntry{
        .topic = pw.resolved_topic,
        .subscription = sub,
    });
  }

  impl_->lanes = std::move(lanes);
  impl_->watches = std::move(watches);
  impl_->actions = std::move(actions);
  impl_->action_by_name = std::move(action_by_name);
  impl_->bound = true;
}

DynamicActions::~DynamicActions() = default;
DynamicActions::DynamicActions(DynamicActions&&) noexcept = default;
DynamicActions& DynamicActions::operator=(DynamicActions&&) noexcept = default;

bool DynamicActions::bound() const noexcept {
  return impl_ != nullptr && impl_->bound;
}

std::size_t DynamicActions::action_count() const noexcept {
  return impl_ != nullptr ? impl_->actions.size() : 0;
}

std::size_t DynamicActions::lane_count() const noexcept {
  return impl_ != nullptr ? impl_->lanes.size() : 0;
}

std::size_t DynamicActions::lane_of(std::size_t action_index) const noexcept {
  if (impl_ == nullptr || action_index >= impl_->actions.size()) {
    return std::numeric_limits<std::size_t>::max();
  }
  return impl_->actions[action_index].lane_index;
}

std::optional<std::size_t> DynamicActions::find_action(
    std::string_view name) const noexcept {
  if (impl_ == nullptr) return std::nullopt;
  const auto it = impl_->action_by_name.find(name);
  if (it == impl_->action_by_name.end()) return std::nullopt;
  return it->second;
}

std::optional<std::size_t> DynamicActions::find_lane(
    std::string_view subsystem, std::string_view source) const noexcept {
  if (impl_ == nullptr) return std::nullopt;
  for (std::size_t i = 0; i < impl_->lanes.size(); ++i) {
    if (impl_->lanes[i].subsystem == subsystem &&
        impl_->lanes[i].source == source) {
      return i;
    }
  }
  return std::nullopt;
}

bool DynamicActions::send(std::size_t action_index) noexcept {
  if (impl_ == nullptr || !impl_->bound ||
      action_index >= impl_->actions.size()) {
    return false;
  }
  const ActionEntry& action = impl_->actions[action_index];
  const LaneEntry& lane = impl_->lanes[action.lane_index];
  try {
    return detail::TargetAccess::lane_send(*impl_->node, lane.lane_handle,
                                           action.payload.data(),
                                           action.payload.size());
  } catch (...) {
    return false;
  }
}

bool DynamicActions::release_lane(std::size_t lane_index) noexcept {
  if (impl_ == nullptr || !impl_->bound || lane_index >= impl_->lanes.size()) {
    return false;
  }
  const LaneEntry& lane = impl_->lanes[lane_index];
  try {
    return detail::TargetAccess::lane_release(*impl_->node, lane.lane_handle);
  } catch (...) {
    return false;
  }
}

bool DynamicActions::release_action(std::size_t action_index) noexcept {
  if (impl_ == nullptr || !impl_->bound ||
      action_index >= impl_->actions.size()) {
    return false;
  }
  return release_lane(impl_->actions[action_index].lane_index);
}

void DynamicActions::release_all() noexcept {
  if (impl_ == nullptr || !impl_->bound) return;
  for (std::size_t i = 0; i < impl_->lanes.size(); ++i) {
    (void)release_lane(i);
  }
}

bool DynamicActions::has_until(std::size_t action_index) const noexcept {
  if (impl_ == nullptr || action_index >= impl_->actions.size()) {
    return false;
  }
  return impl_->actions[action_index].has_until;
}

bool DynamicActions::until_fresh(std::size_t action_index) const noexcept {
  if (impl_ == nullptr || !impl_->bound ||
      action_index >= impl_->actions.size()) {
    return false;
  }
  const ActionEntry& action = impl_->actions[action_index];
  if (!action.has_until) return false;
  const std::size_t sub = impl_->watches[action.until.watch_index].subscription;
  try {
    return detail::NodeAccess::subscription_fresh(*impl_->node, sub,
                                                  impl_->timeout);
  } catch (...) {
    return false;
  }
}

bool DynamicActions::until_satisfied(std::size_t action_index) const noexcept {
  if (!until_fresh(action_index)) return false;
  const ActionEntry& action = impl_->actions[action_index];
  const std::size_t sub = impl_->watches[action.until.watch_index].subscription;
  try {
    const auto* message = static_cast<const std::byte*>(
        detail::NodeAccess::subscription_value(*impl_->node, sub));
    if (message == nullptr) return false;
    return EvaluateUntil(action.until, message);
  } catch (...) {
    return false;
  }
}

}  // namespace talos
