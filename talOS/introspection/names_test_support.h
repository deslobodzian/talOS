#pragma once

// Shared graph builders and diagnostic query helpers for the naming test
// targets (names_test, names_lint_test, and names_policy_test).

#include <algorithm>
#include <cctype>
#include <cstdint>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "talOS/events/manifest.h"
#include "talOS/introspection/names.h"

namespace talos::introspect::naming::names_test {

inline SourceShape Sender(std::string name, std::uint32_t bytes = 32,
                          std::uint32_t flags = 0) {
  return {event::SourceKind::SENDER, std::move(name), bytes, flags};
}

inline SourceShape Watcher(std::string name, std::uint32_t bytes = 32,
                           std::uint32_t flags = 0) {
  return {event::SourceKind::WATCHER, std::move(name), bytes, flags};
}

inline SourceShape Typed(SourceShape shape, std::string schema,
                         std::uint64_t hash, std::uint32_t slots,
                         std::uint32_t alignment = 8) {
  shape.schema = std::move(schema);
  shape.schema_hash = hash;
  shape.alignment = alignment;
  shape.slots = slots;
  return shape;
}

// A talos::Target's lane as its node's --describe reports it: an optional
// read of a TargetEnvelope schema, at whatever name the node resolved
// `target/<source>` to (a remap can move it).
inline SourceShape LaneRead(std::string name) {
  SourceShape shape = Watcher(std::move(name), 32, kSourceFlagOptional);
  shape.schema = "talos.TargetEnvelope<lift.LiftTarget>";
  shape.schema_hash = 0x1234;
  return shape;
}

// The bridge reads `node`'s hardware request, which `node` writes with
// `flags`, so the request itself is neither unread nor unwritten.
inline std::vector<NodeShape> ActuatorGraph(
    const std::string& node, std::uint32_t flags,
    std::vector<SourceShape> others = {}) {
  others.push_back(Sender(HardwareRequestTopic(node), 32,
                          kSourceFlagHardwareRequest | flags));
  return {{"hardware_node",
           "//talOS/bridge:hardware_node",
           {Watcher(HardwareRequestTopic(node))},
           /*hardware_bridge=*/true},
          {node, "//robot/" + node + ":node", std::move(others)}};
}

// The finding about `subject` at `severity`, if any.
inline const Diagnostic* Find(const std::vector<Diagnostic>& diagnostics,
                              Severity severity, std::string_view subject) {
  const auto it = std::find_if(diagnostics.begin(), diagnostics.end(),
                               [&](const Diagnostic& diagnostic) {
                                 return diagnostic.severity == severity &&
                                        diagnostic.subject == subject;
                               });
  return it == diagnostics.end() ? nullptr : &*it;
}

// The findings about `subject`.
inline std::vector<Diagnostic> About(const std::vector<Diagnostic>& diagnostics,
                                     std::string_view subject) {
  std::vector<Diagnostic> out;
  for (const auto& diagnostic : diagnostics) {
    if (diagnostic.subject == subject) out.push_back(diagnostic);
  }
  return out;
}

// Whether `message` names `identifier` as a whole word (a node or topic
// segment), so a test checks who a finding names, not its sentence.
inline bool Names(std::string_view message, std::string_view identifier) {
  const auto word = [](char c) {
    return std::isalnum(static_cast<unsigned char>(c)) != 0 || c == '_';
  };
  for (auto at = message.find(identifier); at != std::string_view::npos;
       at = message.find(identifier, at + 1)) {
    const auto end = at + identifier.size();
    if ((at == 0 || !word(message[at - 1])) &&
        (end == message.size() || !word(message[end]))) {
      return true;
    }
  }
  return false;
}

inline long Errors(const std::vector<Diagnostic>& diagnostics) {
  return std::count_if(diagnostics.begin(), diagnostics.end(),
                       [](const Diagnostic& diagnostic) {
                         return diagnostic.severity == Severity::ERROR;
                       });
}

inline std::string Describe(const std::vector<Diagnostic>& diagnostics) {
  std::string out;
  for (const auto& diagnostic : diagnostics) {
    out += "\n  " + diagnostic.ToString();
  }
  return out.empty() ? " (none)" : out;
}

}  // namespace talos::introspect::naming::names_test
