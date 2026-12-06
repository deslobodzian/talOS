#pragma once

// Declarative dynamic target-lane actions and completion watches for
// talos::Node (REQ-DEV-03, REQ-RT-06, REQ-SAFE-13, REQ-SAFE-14).
//
// Lets a robot node (such as a TOML-driven autonomous routine) command
// arbitrary C++ or Python subsystems on /<subsystem>/target/<source> and watch
// completion conditions on state/status topics without compiling against each
// subsystem's message headers.
//
// All reflection, DeclaredGraph lookup, schema validation, payload encoding,
// TargetLane opening, and subscription registration happen in the constructor.
// Every per-tick method is O(1), noexcept, and performs zero heap allocations.

#include <cstddef>
#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <variant>

namespace talos {

class Node;

// Scalar value for target field assignment or `until` comparison.
using DynamicFieldValue =
    std::variant<bool, std::int64_t, std::uint64_t, double, std::string>;

enum class DynamicCompareOp : std::uint8_t {
  kEquals = 0,
  kNotEquals = 1,
  kAtLeast = 2,
  kAtMost = 3,
};

struct DynamicUntilSpec {
  // Topic to observe; if empty, resolves "state" through the target
  // subsystem's remap table (typically "/<subsystem>/state").
  std::string topic;
  // Slash-separated FlatBuffers field path (talOS/schema/field_path.h).
  std::string field;
  DynamicCompareOp op{DynamicCompareOp::kEquals};
  DynamicFieldValue value{false};
};

struct DynamicActionSpec {
  std::string name;
  // Target subsystem name; publishes on /<subsystem>/target/<source>.
  std::string subsystem;
  std::string source{"auto"};
  // Non-empty map of field path -> value. Every scalar field of the target
  // struct must be assigned by `target` or `defaults` (fail closed!).
  std::map<std::string, DynamicFieldValue> target;
  std::map<std::string, DynamicFieldValue> defaults;
  std::optional<DynamicUntilSpec> until;
};

class DynamicActions {
 public:
  // Construction-only (throws std::logic_error once the node has started, even
  // when `specs` is empty). If `specs` is empty, does NOT touch declared_graph
  // (node does not become a Pass-2 graph reader). If `specs` is non-empty:
  // - Validates every spec's syntax immediately (even in Pass 1 when
  //   declared_graph is null), including non-empty unique names, valid segment
  //   names for subsystem/source, non-empty target map, valid until
  //   field/topic.
  // - Calls NodeAccess::declared_graph(node) so the launcher runs Pass 2.
  // - When declared_graph is non-null (Pass 2, runtime, testing::Sim):
  //   1. Checks `config.TargetsFor(subsystem)` includes `source` in at least
  //      one mode (and specifically in `autonomous` mode when source == "auto";
  //      and refuses `teleop`-policy lanes, original or remapped, without
  //      OperatorArming, matching REQ-SAFE-14!).
  //   2. Resolves `target/<source>` through `[subsystems.<subsystem>.remap]`
  //      (failing closed if a remap moves the lane off `<subsystem>` or onto a
  //      non-target-lane topic) and this node's own remap table, looks up the
  //      published topic's reader in DeclaredGraph, verifies its .bfbs schema &
  //      TargetEnvelope inner struct, and validates & pre-encodes `defaults` +
  //      `target` into a fixed byte buffer (refusing unknown fields,
  //      type/range/enum errors, and any struct field left unassigned by both
  //      `defaults` and `target`!).
  //   3. Opens ONE TargetLane per unique (subsystem, source) pair so multiple
  //      actions on the same subsystem share one lane (never two writers!).
  //   4. For each action with `until`: resolves `until.topic` (when empty,
  //      `"state"` through `[subsystems.<subsystem>.remap]`), finds its
  //      publisher in DeclaredGraph, verifies .bfbs, resolves `until.field`,
  //      validates comparator & value type/enum/range (refusing
  //      kAtLeast/kAtMost on bool or enum!), and opens ONE byte subscription
  //      per unique topic with freshness = command_timeout_us.
  DynamicActions(Node& node, std::span<const DynamicActionSpec> specs);
  ~DynamicActions();
  DynamicActions(DynamicActions&&) noexcept;
  DynamicActions& operator=(DynamicActions&&) noexcept;
  DynamicActions(const DynamicActions&) = delete;
  DynamicActions& operator=(const DynamicActions&) = delete;

  // True once bound against a non-null DeclaredGraph (false during Pass 1).
  bool bound() const noexcept;
  std::size_t action_count() const noexcept;
  std::size_t lane_count() const noexcept;
  std::size_t lane_of(std::size_t action_index) const noexcept;
  std::optional<std::size_t> find_action(std::string_view name) const noexcept;
  std::optional<std::size_t> find_lane(
      std::string_view subsystem,
      std::string_view source = "auto") const noexcept;

  // Allocation-free per-tick operations (noexcept; safely no-op / return false
  // when !bound()):
  bool send(std::size_t action_index) noexcept;
  bool release_lane(std::size_t lane_index) noexcept;
  bool release_action(std::size_t action_index) noexcept;
  void release_all() noexcept;

  bool has_until(std::size_t action_index) const noexcept;
  bool until_fresh(std::size_t action_index) const noexcept;
  bool until_satisfied(std::size_t action_index) const noexcept;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace talos
