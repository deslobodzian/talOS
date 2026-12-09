#include "talOS/introspection/names.h"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "flatbuffers/reflection.h"
#include "talOS/introspection/names_internal.h"
#include "talOS/schema/identity.h"
#include "talOS/schema/verify.h"

namespace talos::introspect::naming {

namespace {

constexpr std::size_t kTargetLaneSegments = 3;
constexpr std::size_t kMaxAlertWalkDepth = 64;
constexpr std::string_view kLeadingSlashes = "//";
constexpr std::string_view kCanonicalMainRepoPrefix = "@@//";
constexpr std::string_view kCanonicalRepoPrefix = "@@";

// A lowercase identifier: a letter, then letters, digits and single
// underscores; no abbreviation, no direction suffix.
std::optional<std::string> CheckSegment(std::string_view segment,
                                        std::string_view what) {
  const std::string quoted =
      std::string{what} + " '" + std::string{segment} + "'";
  if (segment.empty()) return std::string{what} + " is empty";
  if (segment.size() > kMaxSegmentBytes) {
    return quoted + " is " + std::to_string(segment.size()) +
           " characters; the limit is " + std::to_string(kMaxSegmentBytes);
  }
  if (segment.front() < 'a' || segment.front() > 'z') {
    return quoted + " must start with a lowercase letter";
  }
  for (const char c : segment) {
    if (!((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_')) {
      return quoted + " contains '" + std::string{c} +
             "'; segments are lowercase letters, digits and underscores";
    }
  }
  if (segment.find("__") != std::string_view::npos) {
    return quoted + " has a doubled underscore";
  }
  if (segment.back() == '_') return quoted + " ends with an underscore";
  for (const auto& [wrong, right] : kAbbreviations) {
    if (segment == wrong) {
      return quoted + " is an abbreviation; use '" + std::string{right} + "'";
    }
  }
  for (const auto suffix : kDirectionSuffixes) {
    if (segment.size() > suffix.size() && segment.ends_with(suffix)) {
      return quoted + " encodes direction in '" + std::string{suffix} +
             "'; direction belongs to the endpoint, not the name";
    }
  }
  return std::nullopt;
}

class AlertFieldWalk {
 public:
  AlertFieldWalk(const reflection::Schema& schema,
                 std::vector<detail::AlertPrefixedField>& out)
      : schema_{schema},
        out_{out},
        seen_(schema.objects() != nullptr ? schema.objects()->size() : 0) {}

  void Struct(std::size_t root_index) {
    struct Frame {
      std::size_t index;
      std::size_t field_pos;
      std::string prefix;
      std::size_t depth;
    };
    if (root_index >= seen_.size() || seen_[root_index]) return;
    seen_[root_index] = true;
    std::vector<Frame> stack;
    stack.push_back({root_index, 0, {}, 0});
    while (!stack.empty()) {
      Frame& frame = stack.back();
      const reflection::Object* object = schema_.objects()->Get(
          static_cast<flatbuffers::uoffset_t>(frame.index));
      if (object == nullptr || object->fields() == nullptr ||
          frame.field_pos >= object->fields()->size()) {
        stack.pop_back();
        continue;
      }
      const reflection::Field* field = object->fields()->Get(
          static_cast<flatbuffers::uoffset_t>(frame.field_pos++));
      if (field == nullptr || field->name() == nullptr ||
          field->type() == nullptr) {
        continue;
      }
      const std::string name = field->name()->str();
      const std::string path =
          frame.prefix.empty() ? name : frame.prefix + "." + name;
      const reflection::Type& type = *field->type();
      const bool nested = type.base_type() == reflection::BaseType::Obj ||
                          (type.base_type() == reflection::BaseType::Array &&
                           type.element() == reflection::BaseType::Obj);
      if (name.starts_with(kAlertPrefix)) {
        out_.push_back(
            {path, name, type.base_type() == reflection::BaseType::Bool});
      }
      if (nested && type.index() >= 0 && frame.depth + 1 < kMaxAlertWalkDepth) {
        const auto next_idx = static_cast<std::size_t>(type.index());
        if (next_idx < seen_.size() && !seen_[next_idx]) {
          seen_[next_idx] = true;
          stack.push_back({next_idx, 0, path, frame.depth + 1});
        }
      }
    }
  }

 private:
  const reflection::Schema& schema_;
  std::vector<detail::AlertPrefixedField>& out_;
  std::vector<bool> seen_;  // by object index: walked already
};

}  // namespace

namespace detail {

std::vector<std::string_view> Segments(std::string_view topic) {
  std::vector<std::string_view> out;
  if (topic.empty() || topic.front() != '/') return out;
  std::size_t at = 1;
  for (;;) {
    const std::size_t end = topic.find('/', at);
    out.push_back(topic.substr(at, end - at));
    if (end == std::string_view::npos) return out;
    at = end + 1;
  }
}

std::string JoinTargetLane(std::string_view subsystem,
                           std::string_view source) {
  return "/" + std::string{subsystem} + "/target/" + std::string{source};
}

AlertFieldsResult AlertPrefixedFields(std::string_view bfbs,
                                      std::string_view root) {
  AlertFieldsResult result;
  // Uses header-only //talOS/schema:verify and :identity rather than
  // :field_path: this library is part of libtalos_node.so, and a compiled
  // library in that closure is left out of every talos_cc_shared_node's own
  // link.
  const reflection::Schema* schema = schema::VerifySchema(bfbs);
  if (schema == nullptr || schema->objects() == nullptr) {
    result.error = "reflection schema (bfbs) failed verification";
    return result;
  }
  if (root.empty()) {
    result.error = "reflection schema (bfbs) has no root struct name";
    return result;
  }
  // Target lanes declare schema "talos.TargetEnvelope<M>" while their bfbs
  // describes the inner payload struct M. Unwrap non-empty envelopes so valid
  // target lanes pass and alert fields inside target payloads are checked;
  // malformed "talos.TargetEnvelope<>" leaves lookup as root and fails closed.
  const std::string_view inner = schema::EnvelopeInner(root);
  const std::string_view lookup = inner.empty() ? root : inner;
  const auto* objects = schema->objects();
  for (flatbuffers::uoffset_t i = 0; i < objects->size(); ++i) {
    const auto* obj = objects->Get(i);
    if (obj != nullptr && obj->name() != nullptr &&
        obj->name()->string_view() == lookup) {
      AlertFieldWalk{*schema, result.fields}.Struct(i);
      return result;
    }
  }
  result.error = "reflection schema (bfbs) does not contain struct '" +
                 std::string{lookup} + "'";
  return result;
}

}  // namespace detail

std::string_view Role(std::string_view topic) {
  const auto segments = detail::Segments(topic);
  return segments.size() >= kMinSegments ? segments[1] : std::string_view{};
}

std::optional<std::string> CheckSegmentName(std::string_view segment,
                                            std::string_view what) {
  return CheckSegment(segment, what);
}

std::optional<std::string> CheckNodeName(std::string_view name) {
  if (auto problem = CheckSegment(name, "node name")) return problem;
  if (detail::OneOf(kReservedOwners, name)) {
    return "node name '" + std::string{name} +
           "' is a reserved topic namespace";
  }
  return std::nullopt;
}

std::optional<std::string> CheckTopicName(std::string_view topic) {
  const std::string quoted = "topic '" + std::string{topic} + "'";
  if (topic.empty()) return std::string{"topic name is empty"};
  if (topic.front() != '/') return quoted + " must start with '/'";
  if (topic.size() > kMaxTopicBytes) {
    return quoted + " is " + std::to_string(topic.size()) +
           " characters; the limit is " + std::to_string(kMaxTopicBytes);
  }
  if (topic.back() == '/') return quoted + " ends with '/'";
  if (topic.find(kLeadingSlashes) != std::string_view::npos) {
    return quoted + " has an empty segment";
  }

  const auto segments = detail::Segments(topic);
  if (segments.size() < kMinSegments || segments.size() > kMaxSegments) {
    return quoted + " has " + std::to_string(segments.size()) +
           " segments; the form is /owner/role[/qualifier[/qualifier]]";
  }

  static constexpr std::string_view kWhat[] = {"owner", "role", "qualifier",
                                               "qualifier"};
  for (std::size_t i = 0; i < segments.size(); ++i) {
    if (auto problem = CheckSegment(segments[i], kWhat[i])) {
      return quoted + ": " + *problem;
    }
  }

  if (!detail::OneOf(kOwnerPublishedRoles, segments[1]) &&
      !detail::OneOf(kOwnerConsumedRoles, segments[1])) {
    std::string allowed;
    for (const auto role : kOwnerPublishedRoles) {
      allowed += (allowed.empty() ? "" : ", ") + std::string{role};
    }
    for (const auto role : kOwnerConsumedRoles) {
      allowed += ", " + std::string{role};
    }
    return quoted + ": role '" + std::string{segments[1]} + "' is not one of " +
           allowed;
  }
  return std::nullopt;
}

std::optional<AlertField> ParseAlertField(std::string_view field) {
  if (!field.starts_with(kAlertPrefix)) return std::nullopt;
  field.remove_prefix(kAlertPrefix.size());
  struct Spelling {
    std::string_view word;
    AlertLevel level;
  };
  static constexpr Spelling kLevels[] = {{"error_", AlertLevel::kError},
                                         {"warning_", AlertLevel::kWarning},
                                         {"info_", AlertLevel::kInfo}};
  for (const auto& [word, level] : kLevels) {
    if (!field.starts_with(word)) continue;
    const std::string_view name = field.substr(word.size());
    if (name.empty() || name.front() < 'a' || name.front() > 'z' ||
        name.back() == '_' || name.find("__") != std::string_view::npos) {
      return std::nullopt;
    }
    for (const char c : name) {
      if (!((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_')) {
        return std::nullopt;
      }
    }
    return AlertField{level, name};
  }
  return std::nullopt;
}

std::optional<std::string> CheckNodeTarget(std::string_view name,
                                           std::string_view target) {
  const std::string context = "target '" + std::string{target} +
                              "' for node '" + std::string{name} + "'";
  std::string_view repo;
  std::string_view rest = target;
  if (rest.starts_with(kCanonicalMainRepoPrefix)) {
    // Bazel 8 canonical label for the main repository (`@@//package:rule`).
    rest.remove_prefix(kCanonicalRepoPrefix.size());
  } else if (rest.starts_with("@")) {
    const std::size_t at_count = rest.starts_with(kCanonicalRepoPrefix)
                                     ? kCanonicalRepoPrefix.size()
                                     : 1;
    const std::size_t slashes = rest.find(kLeadingSlashes, at_count);
    if (slashes == std::string_view::npos) {
      return context +
             " must be an absolute Bazel label (//package:rule or "
             "@repo//package:rule)";
    }
    repo = rest.substr(at_count, slashes - at_count);
    if (repo.find_first_of("@/:") != std::string_view::npos) {
      return context +
             " must be an absolute Bazel label (//package:rule or "
             "@repo//package:rule)";
    }
    if (const std::size_t suffix = repo.find_first_of("+~");
        suffix != std::string_view::npos) {
      repo = repo.substr(0, suffix);
    }
    if (repo.empty()) {
      return context +
             " must be an absolute Bazel label (//package:rule or "
             "@repo//package:rule)";
    }
    rest.remove_prefix(slashes);
  } else if (!rest.starts_with(kLeadingSlashes)) {
    return context +
           " must be an absolute Bazel label (//package:rule or "
           "@repo//package:rule)";
  }
  const std::size_t colon = rest.find(':');
  if (colon == std::string_view::npos) {
    return context +
           " must name a rule, as //package:rule or @repo//package:rule";
  }

  const std::string_view package =
      rest.substr(kLeadingSlashes.size(), colon - kLeadingSlashes.size());
  const std::string_view rule = rest.substr(colon + 1);
  const std::size_t slash = package.rfind('/');
  const std::string_view leaf = package.empty() ? repo
                                : slash == std::string_view::npos
                                    ? package
                                    : package.substr(slash + 1);
  if (leaf == name || rule == name) return std::nullopt;
  const char* what =
      package.empty() && !repo.empty() ? "repository" : "package leaf";
  return "node '" + std::string{name} + "' is built by '" +
         std::string{target} + "'; the name must match either the " + what +
         " ('" + std::string{leaf} + "') or the rule ('" + std::string{rule} +
         "')";
}

bool IsTargetLane(std::string_view topic) {
  if (CheckTopicName(topic)) return false;
  const auto segments = detail::Segments(topic);
  return segments.size() == kTargetLaneSegments && segments[1] == "target";
}

bool ObserverReads(std::string_view topic) {
  const auto segments = detail::Segments(topic);
  return segments.size() >= kMinSegments &&
         detail::OneOf(kOwnerPublishedRoles, segments[1]);
}

bool IsHardwareRequest(std::string_view topic) {
  while (topic.size() > 1 && topic[0] == '/' && topic[1] == '/') {
    topic.remove_prefix(1);
  }
  const auto segments = detail::Segments(topic);
  if (segments.size() >= kMinSegments && segments[0] == "hw" &&
      segments[1] == "request") {
    return true;
  }
  // ShmObjectName maps interior '/' to '.', so '/hw.request...' collides with
  // '/hw/request/...' in POSIX shared memory.
  if (topic.starts_with('/')) {
    const std::string_view rest = topic.substr(1);
    if (rest == "hw.request" || rest.starts_with("hw.request.") ||
        rest.starts_with("hw.request/") || rest.starts_with("hw/request.")) {
      return true;
    }
  }
  return false;
}

bool IsDriverStationTopic(std::string_view topic) {
  if (!topic.starts_with('/')) return false;
  while (topic.starts_with('/')) topic.remove_prefix(1);
  constexpr std::string_view kHw = "hw";
  constexpr std::string_view kState = "state";
  constexpr std::string_view kDs = "driver_station";
  if (topic.size() != kHw.size() + 1 + kState.size() + 1 + kDs.size()) {
    return false;
  }
  const auto is_sep = [](char c) { return c == '/' || c == '.'; };
  return topic.starts_with(kHw) && is_sep(topic[kHw.size()]) &&
         topic.substr(kHw.size() + 1, kState.size()) == kState &&
         is_sep(topic[kHw.size() + 1 + kState.size()]) && topic.ends_with(kDs);
}

std::optional<TargetLaneParts> TargetLaneCollisionParts(
    std::string_view topic) {
  if (!topic.starts_with('/')) return std::nullopt;
  while (topic.starts_with('/')) topic.remove_prefix(1);
  const std::size_t sep1 = topic.find_first_of("/.");
  if (sep1 == std::string_view::npos || sep1 == 0) return std::nullopt;
  const std::string_view subsystem = topic.substr(0, sep1);
  const std::string_view rest = topic.substr(sep1 + 1);
  const std::size_t sep2 = rest.find_first_of("/.");
  if (sep2 == std::string_view::npos) return std::nullopt;
  if (rest.substr(0, sep2) != "target") return std::nullopt;
  const std::string_view source = rest.substr(sep2 + 1);
  if (source.empty() || source.find_first_of("/.") != std::string_view::npos) {
    return std::nullopt;
  }
  return TargetLaneParts{subsystem, source};
}

std::string HardwareRequestTopic(std::string_view node) {
  return std::string{kRequestTopicPrefix} + std::string{node};
}

std::optional<std::string> CheckTargetLane(std::string_view subsystem,
                                           std::string_view source) {
  if (auto problem = CheckSegmentName(subsystem, "target lane subsystem")) {
    return problem;
  }
  if (auto problem = CheckSegmentName(source, "target lane source")) {
    return problem;
  }
  return CheckTopicName(detail::JoinTargetLane(subsystem, source));
}

std::string TargetLaneTopic(std::string_view subsystem,
                            std::string_view source) {
  if (auto problem = CheckTargetLane(subsystem, source)) {
    throw std::invalid_argument(*problem);
  }
  return detail::JoinTargetLane(subsystem, source);
}

bool HasError(const std::vector<Diagnostic>& diagnostics) {
  return std::any_of(
      diagnostics.begin(), diagnostics.end(),
      [](const Diagnostic& d) { return d.severity == Severity::ERROR; });
}

}  // namespace talos::introspect::naming
