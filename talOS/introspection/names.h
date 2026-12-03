#pragma once

// The naming protocol, as code. talOS/NAMING.md is the prose; this header is
// the authority.
//
// Topics are shared-memory objects addressed by exact string, so two spellings
// of one idea (`/hw/req/drive` vs `/hw/req/drivetrain`) produce a publisher and
// a subscriber that both work and never meet. The launcher runs LintGraph over
// every node's `--describe` before it spawns anything; registry.h runs the
// per-name checks when a node publishes itself.

#include <algorithm>
#include <cstdint>
#include <iterator>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "talOS/events/manifest.h"
#include "talOS/schema/identity.h"

namespace talos::introspect::naming {

// A topic name is `/owner/role[/qualifier[/qualifier]]`.
inline constexpr std::size_t kMinSegments = 2;
inline constexpr std::size_t kMaxSegments = 4;

// The transport's reader-slot limit per topic, observers included: matches
// RTMS's MAX_READERS (checked by static_assert in names_test.cc so names.h
// never pulls talOS/rtms/rtms.h into downstream compile sandboxes).
inline constexpr std::size_t kMaxTopicReaders = 32;

// The transport's limit: macOS caps a shm name at PSHMNAMLEN, which
// `rtms::ValidatePath` enforces as 30 characters after the slash. When a name
// does not fit, shorten the qualifier, not the owner or the role.
inline constexpr std::size_t kMaxTopicBytes = 31;
static_assert(kMaxTopicBytes <= event::MAX_SOURCE_NAME,
              "a name the transport accepts must also fit a registry record");

inline constexpr std::size_t kMaxSegmentBytes = 24;

// The second segment, from a closed set (see NAMING.md).
//
// The owner segment names the subject. `state`-like roles flow out of it, so
// the owner must publish them; `target`-like roles flow into it, so the owner
// must not.
inline constexpr std::string_view kOwnerPublishedRoles[] = {
    "state", "status", "event", "telemetry"};
inline constexpr std::string_view kOwnerConsumedRoles[] = {"target", "request",
                                                           "command"};

// Owners that are not nodes: the hardware bridge (`hw`), framework feeds
// (`talos`), simulation, replay, and tests (refused in a session).
inline constexpr std::string_view kReservedOwners[] = {"hw", "talos", "sim",
                                                       "replay", "test"};

struct Abbreviation {
  std::string_view wrong;
  std::string_view right;
};
inline constexpr Abbreviation kAbbreviations[] = {
    {"tgt", "target"},        {"cmd", "command"},      {"req", "request"},
    {"ds", "driver_station"}, {"st", "state"},         {"stat", "status"},
    {"pos", "position"},      {"vel", "velocity"},     {"acc", "acceleration"},
    {"dt", "drivetrain"},     {"drive", "drivetrain"}, {"tlm", "telemetry"},
    {"odom", "odometry"},     {"msg", "message"},      {"pkt", "packet"},
    {"cfg", "config"},        {"idx", "index"},        {"cnt", "count"},
};

// Direction belongs to an endpoint, not to a topic.
inline constexpr std::string_view kDirectionSuffixes[] = {
    "_in", "_out", "_pub", "_sub", "_tx", "_rx", "_topic", "_send", "_recv"};

// How a source's far end is expected to behave (SourceRecord::flags), so the
// lint can tell a designed dead end from a fault: `/hw/command` is consumed
// over UDP (external); `/drivetrain/target/auto` has no publisher yet
// (optional). An observer is a framework node reading a topic it found in the
// declared graph (telemetry, which records state and status topics and its
// configured pose topic): it is not a consumer, so the lint never names it
// among a topic's readers. A topic of a role its owner publishes (state,
// status, event, telemetry; ObserverReads) that only observers read is read
// by design, no "published but nothing subscribes to it" finding; an
// instruction (target, request, command) only observers read still is one.
//
// Each flag is `1u << ` its position in SourceFlagBit, and kSourceFlagCount
// counts the positions, so a new flag (a new position) moves kAllSourceFlags
// and fails endpoint_key.h's guard until that flag is in or out of the live
// endpoint key there; a flag written as a literal shift instead escapes that
// guard. A position never changes: the registry's shared memory and
// `--describe` carry these bits (the asserts after the last flag).
enum SourceFlagBit : std::uint32_t {
  kSourceFlagBitExternal,
  kSourceFlagBitOptional,
  kSourceFlagBitObserver,
  kSourceFlagBitLatestOnly,
  kSourceFlagBitHardwareRequest,
  kSourceFlagBitUntargetedOutputs,
  kSourceFlagBitOperatorArming,
  kSourceFlagBitInternalDriverStation,
  kSourceFlagCount,
};
inline constexpr std::uint32_t kSourceFlagExternal = 1u
                                                     << kSourceFlagBitExternal;
inline constexpr std::uint32_t kSourceFlagOptional = 1u
                                                     << kSourceFlagBitOptional;
inline constexpr std::uint32_t kSourceFlagObserver = 1u
                                                     << kSourceFlagBitObserver;
// Not about the far end: a watcher that delivers only the newest message
// (event::EventLoopBase::latest_only), whose dropped count therefore includes
// the messages it skipped by design, and whose log records at most one
// message per drain. Set from the loop (introspect::LoopSourceFlags) by the
// Reporter and by `--describe` (`"latest_only": true`), never declared by a
// node.
inline constexpr std::uint32_t kSourceFlagLatestOnly =
    1u << kSourceFlagBitLatestOnly;
// Not about the far end either: the publisher the devices layer's flush writes
// its node's hardware request on (detail::NodeAccess::add_hardware_request),
// set by the node from that registration, never declared by node code. The
// graph lint refuses a `/hw/request` writer without it (RULES.md 2). A bit of
// the existing flags word: an older registry reader ignores it, and an older
// `--describe`, which never wrote it, reads as "not the flush".
inline constexpr std::uint32_t kSourceFlagHardwareRequest =
    1u << kSourceFlagBitHardwareRequest;
// A node's hardware request whose node lifted the flush's live-target gate
// with talos::AllowUntargetedOutputs (REQ-SAFE-42), so its outputs are gated
// on robot_enabled alone. Set only together with kSourceFlagHardwareRequest.
// A bit of the existing flags word, like the two above: an older registry
// reader ignores it, and an older `--describe` reads as "targeted".
inline constexpr std::uint32_t kSourceFlagUntargetedOutputs =
    1u << kSourceFlagBitUntargetedOutputs;
// A target-lane publisher opened through TargetLane with an OperatorArming
// (detail::NodeAccess::add_target_lane_publisher, REQ-SAFE-14). Absent (0)
// means unarmed, so an older `--describe` or registry row fails closed when
// an operator producer writes a teleop-policy target lane.
inline constexpr std::uint32_t kSourceFlagOperatorArming =
    1u << kSourceFlagBitOperatorArming;
// A `/hw/state/driver_station` watcher subscribed solely by internal
// Target/TargetLane/OperatorArming plumbing, with no explicit DriverStation
// handle or direct subscription on the node. Absent (0) means an explicit
// Driver Station reader, so an older binary fails closed.
inline constexpr std::uint32_t kSourceFlagInternalDriverStation =
    1u << kSourceFlagBitInternalDriverStation;
// Every source flag: derived from the count, not listed, so a flag added
// above is in it.
inline constexpr std::uint32_t kAllSourceFlags = (1u << kSourceFlagCount) - 1u;
static_assert(kSourceFlagExternal == 0x01 && kSourceFlagOptional == 0x02 &&
                  kSourceFlagObserver == 0x04 &&
                  kSourceFlagLatestOnly == 0x08 &&
                  kSourceFlagHardwareRequest == 0x10 &&
                  kSourceFlagUntargetedOutputs == 0x20 &&
                  kSourceFlagOperatorArming == 0x40 &&
                  kSourceFlagInternalDriverStation == 0x80,
              "a source flag's bit moved: the registry's shared memory and "
              "`--describe` carry these bits; add a flag at the end instead");

// The hardware bridge's roster name: the launcher lists the bridge under it
// (launcher kHardwareNodeName), whatever binary `[robot] hardware_node` names,
// and the stock bridge describes itself by it (talOS/bridge kNodeName; both
// are held to this one). The graph lint knows the bridge by this roster name
// (NodeShape::hardware_bridge), not by the name a binary describes; no
// subsystem can take it, since Launcher::Run refuses a roster in which two
// members share a name.
inline constexpr std::string_view kHardwareBridgeNode = "hardware_node";

inline bool IsSender(event::SourceKind kind) {
  return kind == event::SourceKind::SENDER;
}
inline bool IsReader(event::SourceKind kind) {
  return kind == event::SourceKind::WATCHER ||
         kind == event::SourceKind::FETCHER;
}

namespace detail {

template <std::size_t N>
bool OneOf(const std::string_view (&set)[N], std::string_view value) {
  return std::find(std::begin(set), std::end(set), value) != std::end(set);
}

inline std::vector<std::string_view> Segments(std::string_view topic) {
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

// A lowercase identifier: a letter, then letters, digits and single
// underscores; no abbreviation, no direction suffix.
inline std::optional<std::string> CheckSegment(std::string_view segment,
                                               std::string_view what) {
  const std::string quoted =
      std::string{what} + " '" + std::string{segment} + "'";
  if (segment.empty()) return std::string{what} + " is empty";
  if (segment.size() > kMaxSegmentBytes)
    return quoted + " is " + std::to_string(segment.size()) +
           " characters; the limit is " + std::to_string(kMaxSegmentBytes);
  if (segment.front() < 'a' || segment.front() > 'z')
    return quoted + " must start with a lowercase letter";
  for (const char c : segment) {
    if (!((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_'))
      return quoted + " contains '" + std::string{c} +
             "'; segments are lowercase letters, digits and underscores";
  }
  if (segment.find("__") != std::string_view::npos)
    return quoted + " has a doubled underscore";
  if (segment.back() == '_') return quoted + " ends with an underscore";
  for (const auto& [wrong, right] : kAbbreviations) {
    if (segment == wrong)
      return quoted + " is an abbreviation; use '" + std::string{right} + "'";
  }
  for (const auto suffix : kDirectionSuffixes) {
    if (segment.size() > suffix.size() && segment.ends_with(suffix))
      return quoted + " encodes direction in '" + std::string{suffix} +
             "'; direction belongs to the endpoint, not the name";
  }
  return std::nullopt;
}

}  // namespace detail

// The role, a topic name's second segment (`status` of `/hw/status`).
// Unchecked: empty when `topic` does not start with '/' or has one segment.
inline std::string_view Role(std::string_view topic) {
  const auto segments = detail::Segments(topic);
  return segments.size() >= 2 ? segments[1] : std::string_view{};
}

// One segment of a topic name, e.g. a target lane's source
// (`/drivetrain/target/<source>`); `what` names it in the message.
inline std::optional<std::string> CheckSegmentName(std::string_view segment,
                                                   std::string_view what) {
  return detail::CheckSegment(segment, what);
}

// A node's name: its `[subsystems.<name>]` key, log stem and registry row.
inline std::optional<std::string> CheckNodeName(std::string_view name) {
  if (auto problem = detail::CheckSegment(name, "node name")) return problem;
  if (detail::OneOf(kReservedOwners, name))
    return "node name '" + std::string{name} +
           "' is a reserved topic namespace";
  return std::nullopt;
}

inline std::optional<std::string> CheckTopicName(std::string_view topic) {
  const std::string quoted = "topic '" + std::string{topic} + "'";
  if (topic.empty()) return std::string{"topic name is empty"};
  if (topic.front() != '/') return quoted + " must start with '/'";
  if (topic.size() > kMaxTopicBytes)
    return quoted + " is " + std::to_string(topic.size()) +
           " characters; the limit is " + std::to_string(kMaxTopicBytes);
  if (topic.back() == '/') return quoted + " ends with '/'";
  if (topic.find("//") != std::string_view::npos)
    return quoted + " has an empty segment";

  const auto segments = detail::Segments(topic);
  if (segments.size() < kMinSegments || segments.size() > kMaxSegments)
    return quoted + " has " + std::to_string(segments.size()) +
           " segments; the form is /owner/role[/qualifier[/qualifier]]";

  static constexpr std::string_view kWhat[] = {"owner", "role", "qualifier",
                                               "qualifier"};
  for (std::size_t i = 0; i < segments.size(); ++i) {
    if (auto problem = detail::CheckSegment(segments[i], kWhat[i]))
      return quoted + ": " + *problem;
  }

  if (!detail::OneOf(kOwnerPublishedRoles, segments[1]) &&
      !detail::OneOf(kOwnerConsumedRoles, segments[1])) {
    std::string allowed;
    for (const auto role : kOwnerPublishedRoles)
      allowed += (allowed.empty() ? "" : ", ") + std::string{role};
    for (const auto role : kOwnerConsumedRoles)
      allowed += ", " + std::string{role};
    return quoted + ": role '" + std::string{segments[1]} + "' is not one of " +
           allowed;
  }
  return std::nullopt;
}

// Alerts: a bool field of a node's own `status` message named
// `alert_<level>_<name>` is an alert, active while true (NAMING.md, the
// `status` role). ParseAlertField is the only reader of that grammar: the
// graph lint checks fields with it, the telemetry dictionary tags channels
// with its level, and every viewer reads the level from there.
inline constexpr std::string_view kAlertPrefix = "alert_";

// Ordered by severity; the values are telemetry.fbs's AlertLevel.
enum class AlertLevel : std::uint8_t { kNone, kInfo, kWarning, kError };

struct AlertField {
  AlertLevel level{AlertLevel::kNone};
  std::string_view name;  // the `<name>` part, a view into the field name
};

// `field` (a field name, not a path) as an alert: `alert_error_<name>`,
// `alert_warning_<name>` or `alert_info_<name>`, where `<name>` is a
// lowercase letter, then lowercase letters, digits and single underscores,
// not ending in one. Anything else, including an `alert_` field of another
// level or with no name, is nullopt.
inline std::optional<AlertField> ParseAlertField(std::string_view field) {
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
      if (!((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_'))
        return std::nullopt;
    }
    return AlertField{level, name};
  }
  return std::nullopt;
}

namespace detail {
// One field of a message whose name starts with kAlertPrefix.
struct AlertPrefixedField {
  std::string path;     // field names from the root struct, joined by '.'
  std::string name;     // the field's own name
  bool is_bool{false};  // a bool scalar (not an array, not a struct)
};

struct AlertFieldsResult {
  std::vector<AlertPrefixedField> fields;
  // Non-empty when `bfbs` failed reflection verification or did not contain
  // `root`: LintGraph emits Severity::ERROR so corrupt or mismatched schema
  // bytes cannot silently bypass alert checks (REQ-CONTRACT-09).
  std::string error;
};

// Every field whose name starts with kAlertPrefix in struct `root` of
// `bfbs` (a reflection.Schema), nested structs and arrays of structs
// included, each struct type visited once. Sets `error` when `bfbs` does not
// verify or does not hold `root`. In names.cc: it reads reflection.
AlertFieldsResult AlertPrefixedFields(std::string_view bfbs,
                                      std::string_view root);
}  // namespace detail

// The node name must match the target's package leaf
// (`//bench/main_processor/motor:node`), its repository when at the
// repository root (`@wrist//:node`), or its rule name
// (`//talOS/bridge:hardware_node`), so a name in a viewer traces to source.
inline std::optional<std::string> CheckNodeTarget(std::string_view name,
                                                  std::string_view target) {
  const std::string context = "target '" + std::string{target} +
                              "' for node '" + std::string{name} + "'";
  std::string_view repo;
  std::string_view rest = target;
  if (rest.starts_with("@@//")) {
    // Bazel 8 canonical label for the main repository (`@@//package:rule`).
    rest.remove_prefix(2);
  } else if (rest.starts_with("@")) {
    const std::size_t at_count = rest.starts_with("@@") ? 2 : 1;
    const std::size_t slashes = rest.find("//", at_count);
    if (slashes == std::string_view::npos)
      return context +
             " must be an absolute Bazel label (//package:rule or "
             "@repo//package:rule)";
    repo = rest.substr(at_count, slashes - at_count);
    if (repo.find_first_of("@/:") != std::string_view::npos)
      return context +
             " must be an absolute Bazel label (//package:rule or "
             "@repo//package:rule)";
    if (const std::size_t suffix = repo.find_first_of("+~");
        suffix != std::string_view::npos) {
      repo = repo.substr(0, suffix);
    }
    if (repo.empty())
      return context +
             " must be an absolute Bazel label (//package:rule or "
             "@repo//package:rule)";
    rest.remove_prefix(slashes);
  } else if (!rest.starts_with("//")) {
    return context +
           " must be an absolute Bazel label (//package:rule or "
           "@repo//package:rule)";
  }
  const std::size_t colon = rest.find(':');
  if (colon == std::string_view::npos)
    return context +
           " must name a rule, as //package:rule or @repo//package:rule";

  const std::string_view package = rest.substr(2, colon - 2);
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

// One end of one topic, as its node declared it. A `--describe` and a running
// registry are checked through the same shape. The schema and layout fields
// are what a `--describe` reports (zero/empty from the registry, which does
// not carry them): the topic's schema identity (talOS/schema/identity.h) and
// its ring layout, which the launcher creates the segment with.
struct SourceShape {
  event::SourceKind kind{event::SourceKind::SENDER};
  std::string name;
  std::uint32_t message_bytes{0};
  std::uint32_t flags{0};
  std::string schema;
  std::uint64_t schema_hash{0};
  std::uint32_t alignment{0};
  std::uint32_t slots{0};
  // The schema's reflection.Schema bytes (schema::Identity::bfbs): empty for
  // a layout without one, and never in a registry snapshot.
  std::string bfbs;

  bool external() const { return (flags & kSourceFlagExternal) != 0; }
  bool optional() const { return (flags & kSourceFlagOptional) != 0; }
  bool observer() const { return (flags & kSourceFlagObserver) != 0; }
};

struct NodeShape {
  std::string name;
  std::string target;
  std::vector<SourceShape> sources;
  // The roster's hardware bridge (the launcher marks the member named
  // kHardwareBridgeNode, whatever its binary calls itself): the one node
  // that writes the `hw` namespace, except each node's own request.
  bool hardware_bridge{false};
  // The roster's name for the node, its `[subsystems.<name>]` key (empty
  // outside a launch: then `name`). Findings print it, and `name` too when
  // the two differ (detail::ShownName); every check compares `name`.
  std::string roster_name;
};

enum class Severity { WARNING, ERROR };

struct Diagnostic {
  Severity severity{Severity::ERROR};
  std::string subject;  // The topic or node the finding is about.
  std::string message;

  std::string ToString() const {
    return std::string{severity == Severity::ERROR ? "error" : "warning"} +
           ": " + subject + ": " + message;
  }
};

// Each subsystem's target sources: every `<source>` its target policy lists
// in any mode ([robot.targets] plus its own [targets]), keyed by subsystem.
using TargetSources =
    std::map<std::string, std::vector<std::string>, std::less<>>;

// Per-mode policy sources, kept separate from the union used for lane naming.
using TargetModeSources =
    std::map<std::string,
             std::map<std::string, std::vector<std::string>, std::less<>>,
             std::less<>>;

// Where each subsystem's talos::Target reads each policy source: the
// relative `target/<source>` its node resolves through
// [subsystems.<name>.remap], keyed by subsystem, then source. A source absent
// here is read at `/<subsystem>/target/<source>`.
using TargetLanes =
    std::map<std::string, std::map<std::string, std::string, std::less<>>,
             std::less<>>;

// A target lane is `/<subsystem>/target/<source>`: a valid topic name of
// exactly three segments whose role is `target`. C++ recognises a lane only
// through IsTargetLane, and producers and test helpers build one only through
// TargetLaneTopic; a consumer (talos::Target) subscribes to the relative
// `target/<source>`, which its node resolves (and may remap). session_report.py
// and contract.bzl mirror the grammar.
inline bool IsTargetLane(std::string_view topic) {
  if (CheckTopicName(topic)) return false;
  const auto segments = detail::Segments(topic);
  return segments.size() == 3 && segments[1] == "target";
}

namespace detail {
// Unchecked: LintGraph names a policy lane even when it would be malformed.
inline std::string JoinTargetLane(std::string_view subsystem,
                                  std::string_view source) {
  return "/" + std::string{subsystem} + "/target/" + std::string{source};
}
}  // namespace detail

// Whether an observer (kSourceFlagObserver: telemetry) alone reads `topic` by
// design: its role is one its owner publishes (kOwnerPublishedRoles: state,
// status, event, telemetry). Nothing acts on an instruction (target, request,
// command) an observer only records. LintGraph's "is read only by observers"
// warning and Studio's topic health both apply this one test.
inline bool ObserverReads(std::string_view topic) {
  const auto segments = detail::Segments(topic);
  return segments.size() >= 2 &&
         detail::OneOf(kOwnerPublishedRoles, segments[1]);
}

// Whether `topic` is in the hardware request namespace: `/hw/request` or any
// topic below it, well formed or not (including multiple leading slashes or
// dot-separated spellings that ShmObjectName maps to the same POSIX shm name).
// Only a node's devices-layer flush writes there
// (detail::NodeAccess::add_hardware_request); the generic publishers refuse
// every such topic, however it was spelled or remapped.
inline bool IsHardwareRequest(std::string_view topic) {
  while (topic.size() > 1 && topic[0] == '/' && topic[1] == '/') {
    topic.remove_prefix(1);
  }
  const auto segments = detail::Segments(topic);
  if (segments.size() >= 2 && segments[0] == "hw" && segments[1] == "request") {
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

// The hardware request topic prefix (`/hw/request/<node>`): matches
// hardware::kRequestTopicPrefix (checked by static_assert in names_test.cc and
// talOS/devices/devices.cc so names.h stays independent of talOS/hardware).
inline constexpr std::string_view kRequestTopicPrefix = "/hw/request/";

// The forwarded Driver Station topic (`/hw/state/driver_station`): matches
// hardware::kDriverStationTopic (checked by static_assert in names_test.cc and
// talOS/devices/devices.cc so names.h stays independent of talOS/hardware).
inline constexpr std::string_view kDriverStationTopic =
    "/hw/state/driver_station";

// Whether `topic` maps under ShmObjectName (strip leading '/', interior '/' ->
// '.') to the same POSIX shared-memory name as `/hw/state/driver_station`,
// well formed or not (e.g. `//hw/state/driver_station`,
// `/hw.state.driver_station`, `/hw/state.driver_station`,
// `/hw.state/driver_station`). Used to enforce REQ-SAFE-14 even when
// `--allow-graph-errors` skips the graph lint.
inline bool IsDriverStationTopic(std::string_view topic) {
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

struct TargetLaneParts {
  std::string_view subsystem;
  std::string_view source;
};

// If `topic` maps under ShmObjectName (strip leading '/', interior '/' -> '.')
// to the same POSIX shared-memory name as `/<subsystem>/target/<source>`
// (three non-empty `/`- or `.`-separated parts with the second equal to
// `"target"`), returns `{subsystem, source}`; otherwise nullopt.
inline std::optional<TargetLaneParts> TargetLaneCollisionParts(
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

// The hardware request of node `node`, the one spelling the bridge also reads.
inline std::string HardwareRequestTopic(std::string_view node) {
  return std::string{kRequestTopicPrefix} + std::string{node};
}

// Why `/<subsystem>/target/<source>` is not a target lane, or nullopt.
inline std::optional<std::string> CheckTargetLane(std::string_view subsystem,
                                                  std::string_view source) {
  if (auto problem = CheckSegmentName(subsystem, "target lane subsystem"))
    return problem;
  if (auto problem = CheckSegmentName(source, "target lane source"))
    return problem;
  return CheckTopicName(detail::JoinTargetLane(subsystem, source));
}

// The lane `/<subsystem>/target/<source>`; std::invalid_argument with
// CheckTargetLane's reason when the parts do not make one.
inline std::string TargetLaneTopic(std::string_view subsystem,
                                   std::string_view source) {
  if (auto problem = CheckTargetLane(subsystem, source))
    throw std::invalid_argument(*problem);
  return detail::JoinTargetLane(subsystem, source);
}

namespace detail {
// A finding names a node by the roster's name for it (its `[subsystems.<name>]`
// key), and, when its binary describes itself otherwise, by that name too:
// the user finds the first in the config, and the check judged the second.
inline const std::string& RosterName(const NodeShape& node) {
  return node.roster_name.empty() ? node.name : node.roster_name;
}
// Empty, or ` (its binary describes itself as '<name>')`.
inline std::string DescribedAs(const NodeShape& node) {
  if (node.roster_name.empty() || node.roster_name == node.name) return {};
  return " (its binary describes itself as '" + node.name + "')";
}
// `alpha`, or `alpha (its binary describes itself as 'beta')`.
inline std::string ShownName(const NodeShape& node) {
  return RosterName(node) + DescribedAs(node);
}
// `'alpha'`, or `'alpha' (its binary describes itself as 'beta')`.
inline std::string QuotedName(const NodeShape& node) {
  return "'" + RosterName(node) + "'" + DescribedAs(node);
}

// Why `node` may not write `source`, a topic of the `hw` namespace, or
// nullopt (RULES.md 2). The bridge (NodeShape::hardware_bridge) writes the
// namespace, except the requests:
// `/hw/request/<node>` is written only by <node>'s devices-layer flush, which
// gates every output on robot_enabled and update() and applies the motor
// limits and position frames before it sends; a plain publisher would skip
// all of that.
inline std::optional<std::string> HardwareWriterProblem(
    const NodeShape& node, const SourceShape& source) {
  const std::string writer = "is written by " + QuotedName(node);
  if (!IsHardwareRequest(source.name)) {
    if (node.hardware_bridge) return std::nullopt;
    return writer + "; the hw namespace is written only by the hardware " +
           "bridge (the roster's '" + std::string{kHardwareBridgeNode} +
           "'), except each node's own " + HardwareRequestTopic("<node>");
  }
  if (source.name != HardwareRequestTopic(node.name))
    return writer + ", but the only hardware request a node writes is its " +
           "own, " + HardwareRequestTopic(node.name);
  if ((source.flags & kSourceFlagHardwareRequest) == 0)
    return writer + " outside its devices layer; a hardware request " +
           "leaves only through the devices-layer flush after update(), " +
           "which gates it on robot_enabled and applies the motor limits " +
           "(command the node's devices instead of publishing a request), " +
           "or the binary predates the hardware_request attribute; rebuild " +
           "it";
  return std::nullopt;
}
}  // namespace detail

// Maximum node hops from an operator producer to an actuator owner before
// LintGraph warns (REQ-CONTRACT-09).
inline constexpr std::size_t kMaxOperatorToActuatorHops = 2;

// Everything checkable about a whole graph, errors first.
//
// Errors cannot be correct in any configuration (two writers, a reader with no
// writer, two schemas or message sizes or ring layouts on one topic, a
// malformed name, a lane its subsystem never reads, an `hw` topic written by
// anything but the roster's bridge or, for `/hw/request/<node>`, <node>'s
// devices-layer flush, an operator producer — a non-bridge node reading
// `/hw/state/driver_station` explicitly, i.e., neither observer nor
// `kSourceFlagInternalDriverStation` — writing a `teleop`-policy target lane
// without `kSourceFlagOperatorArming`, an `alert_` field that is not a bool,
// not ParseAlertField's grammar, or outside a `status` topic). Warnings are
// normal during development or in a partial launch (an unread topic, an owner
// not in this session, a policy lane nobody writes yet, a node that writes its
// hardware request but reads no target lane of its own, a node whose hardware
// request is marked untargeted_outputs, or an operator producer whose shortest
// path to an actuator owner exceeds kMaxOperatorToActuatorHops node hops).
// Required coverage additionally rejects a target-consuming subsystem that, in
// a nonempty mode, reads no policy source's lane of that mode that has a
// writer, and makes untargeted_outputs and a Target lane a remap moved where
// it cannot be tied to its source (off the subsystem, or onto a name another
// source uses) errors; without it the latter is a warning.
// `target_lanes` says where each subsystem's Target reads each source; a lane
// a remap moved to another name under `/<subsystem>/target/` that no other
// source uses is judged as its source's by the lane policy and coverage, and
// operator arming judges every resolved `teleop`-policy lane, tied or not and
// whatever its shape.
// Timers are skipped: their names are labels, not topics.
// A subsystem absent from target_sources is not lane-checked.
inline std::vector<Diagnostic> LintGraph(
    const std::vector<NodeShape>& nodes,
    const TargetSources& target_sources = {},
    const TargetModeSources& target_mode_sources = {},
    bool require_target_coverage = false,
    const TargetLanes& target_lanes = {}) {
  std::vector<Diagnostic> out;
  const auto add = [&out](Severity severity, std::string subject,
                          std::string message) {
    out.push_back({severity, std::move(subject), std::move(message)});
  };
  const auto join = [](const std::vector<std::string>& names) {
    std::string joined;
    for (const auto& name : names)
      joined += (joined.empty() ? "" : ", ") + name;
    return joined;
  };

  // A subsystem's policy sources in any mode.
  const auto policy_sources = [&](std::string_view subsystem) {
    std::vector<std::string> all;
    const auto add_source = [&all](const std::string& source) {
      if (std::find(all.begin(), all.end(), source) == all.end())
        all.push_back(source);
    };
    if (const auto it = target_sources.find(subsystem);
        it != target_sources.end())
      for (const auto& source : it->second) add_source(source);
    if (const auto it = target_mode_sources.find(subsystem);
        it != target_mode_sources.end())
      for (const auto& [mode, sources] : it->second)
        for (const auto& source : sources) add_source(source);
    return all;
  };
  // Where `subsystem`'s Target reads `source` (TargetLanes).
  const auto effective_lane = [&target_lanes](std::string_view subsystem,
                                              std::string_view source) {
    if (const auto sub = target_lanes.find(subsystem);
        sub != target_lanes.end()) {
      if (const auto lane = sub->second.find(source); lane != sub->second.end())
        return lane->second;
    }
    return detail::JoinTargetLane(subsystem, source);
  };
  // Whether `source`'s effective lane is its own alone: its policy name, or
  // a name a remap gave it under `/<subsystem>/target/` that no other source
  // of the subsystem reads or is named by. Only such a lane is judged as the
  // source's (policy, coverage); any other cannot be tied to one source.
  const auto lane_is_sources = [&](std::string_view subsystem,
                                   std::string_view source) {
    const std::string lane = effective_lane(subsystem, source);
    if (lane == detail::JoinTargetLane(subsystem, source)) return true;
    if (!IsTargetLane(lane) || detail::Segments(lane)[0] != subsystem)
      return false;
    for (const auto& other : policy_sources(subsystem)) {
      if (other == source) continue;
      if (lane == detail::JoinTargetLane(subsystem, other) ||
          lane == effective_lane(subsystem, other))
        return false;
    }
    return true;
  };
  // Whether a remap gave `lane`, a lane of `subsystem`, to one of its policy
  // sources as that source's own.
  const auto remapped_lane = [&](std::string_view subsystem,
                                 std::string_view lane) {
    const auto all = policy_sources(subsystem);
    return std::any_of(all.begin(), all.end(), [&](const std::string& source) {
      return effective_lane(subsystem, source) == lane &&
             lane_is_sources(subsystem, source);
    });
  };

  struct TopicFacts {
    std::string name;
    std::vector<std::string> writers;
    std::vector<std::string> readers;
    // Regular readers and observers, in declaration order.
    std::vector<std::string> all_readers;
    // Readers whose end is neither optional nor external: `optional` is one
    // reader's tolerance of a missing writer, so it exempts only that reader.
    std::vector<std::string> required_readers;
    std::size_t reader_count{0};  // Observers also consume transport slots.
    bool exempt{false};           // Any end declared external or optional.
    bool external{false};         // Any end declared external.
    std::uint32_t message_bytes{0};
    std::string first_size_from;
    std::string schema;  // the first end's that declared one
    std::uint64_t schema_hash{0};
    std::string first_schema_from;
    std::uint32_t alignment{0};
    std::uint32_t slots{0};
    std::string first_layout_from;
  };
  std::vector<TopicFacts> topics;  // Declaration order, for stable output.
  const auto facts = [&topics](const std::string& name) -> TopicFacts& {
    for (auto& topic : topics)
      if (topic.name == name) return topic;
    return topics.emplace_back(TopicFacts{.name = name});
  };

  std::vector<std::string> seen_names;
  for (const auto& node : nodes) {
    const std::string& subject = detail::RosterName(node);
    if (auto problem = CheckNodeName(node.name))
      add(Severity::ERROR, subject.empty() ? "<unnamed node>" : subject,
          *problem + detail::DescribedAs(node));
    if (!node.target.empty()) {
      if (auto problem = CheckNodeTarget(node.name, node.target))
        add(Severity::ERROR, subject, *problem + detail::DescribedAs(node));
    }
    if (std::find(seen_names.begin(), seen_names.end(), node.name) !=
        seen_names.end())
      add(Severity::ERROR, subject,
          "two nodes are registered under this name; a name identifies one "
          "process" +
              detail::DescribedAs(node));
    seen_names.push_back(node.name);

    for (const auto& source : node.sources) {
      if (!IsSender(source.kind) && !IsReader(source.kind)) continue;

      if (auto problem = CheckTopicName(source.name)) {
        add(Severity::ERROR,
            source.name.empty() ? "<unnamed topic>" : source.name,
            *problem + " (declared by " + detail::ShownName(node) + ")");
        continue;
      }

      auto& topic = facts(source.name);
      topic.exempt = topic.exempt || source.external() || source.optional();
      topic.external = topic.external || source.external();
      if (IsSender(source.kind)) {
        topic.writers.push_back(detail::ShownName(node));
        // Only the writing end makes a claim about the subject.
        const auto segments = detail::Segments(source.name);
        const std::string owner{segments[0]};
        const std::string role{segments[1]};
        if (owner == "hw") {
          if (auto problem = detail::HardwareWriterProblem(node, source))
            add(Severity::ERROR, source.name, *problem);
        }
        // Alert fields, from the writer's schema (a shape without one, a
        // registry snapshot, has no fields to check). A non-empty bfbs that
        // fails verification or lacks `source.schema` is an error so corrupt
        // schema bytes cannot silently bypass alert checks (REQ-CONTRACT-09).
        if (!source.bfbs.empty()) {
          const auto alerts =
              detail::AlertPrefixedFields(source.bfbs, source.schema);
          if (!alerts.error.empty()) {
            add(Severity::ERROR, source.name,
                alerts.error + " (written by " + detail::ShownName(node) + ")");
          } else {
            for (const auto& field : alerts.fields) {
              const auto alert = ParseAlertField(field.name);
              if (!alert) {
                add(Severity::ERROR, source.name,
                    "field '" + field.path + "' (written by " +
                        detail::ShownName(node) +
                        ") starts with 'alert_' but is not "
                        "alert_<error|warning|info>_<name>");
              } else if (!field.is_bool) {
                add(Severity::ERROR, source.name,
                    "alert field '" + field.path + "' (written by " +
                        detail::ShownName(node) +
                        ") is not a bool; an alert is active "
                        "while true");
              } else if (role != "status") {
                add(Severity::ERROR, source.name,
                    "alert field '" + field.path + "' (written by " +
                        detail::ShownName(node) + ") is in a '" + role +
                        "' topic; an alert belongs to its node's 'status' "
                        "topic, the health it reports");
              }
            }
          }
        }
        if (!detail::OneOf(kReservedOwners, owner)) {
          if (detail::OneOf(kOwnerPublishedRoles, role) && owner != node.name)
            add(Severity::ERROR, source.name,
                "carries the state of '" + owner + "' but is published by " +
                    detail::QuotedName(node) + "; a '" + role +
                    "' topic is published by its own subject");
          if (detail::OneOf(kOwnerConsumedRoles, role) && owner == node.name)
            add(Severity::ERROR, source.name,
                "is published by " + detail::QuotedName(node) +
                    ", which is also its subject; a '" + role +
                    "' topic is written by whoever is asking, not by the "
                    "subsystem being asked");
          if (IsTargetLane(source.name) && owner != node.name) {
            const std::string lane_source{segments[2]};
            const auto policy = target_sources.find(owner);
            if (policy != target_sources.end() &&
                std::find(policy->second.begin(), policy->second.end(),
                          lane_source) == policy->second.end() &&
                !remapped_lane(owner, source.name))
              add(Severity::ERROR, source.name,
                  "is written by " + detail::QuotedName(node) + ", but '" +
                      lane_source + "' is in no mode of " + owner +
                      "'s target policy, so " + owner +
                      " never reads it; list it in [robot.targets] or " +
                      owner + "'s [targets]");
          }
        }
      } else if (!source.observer()) {
        topic.readers.push_back(detail::ShownName(node));
        if (!source.optional() && !source.external())
          topic.required_readers.push_back(detail::ShownName(node));
      }
      if (IsReader(source.kind)) {
        topic.all_readers.push_back(detail::ShownName(node));
        ++topic.reader_count;
      }

      // Two types on one topic: named by schema identity, which also catches
      // two same-size types a size check cannot tell apart. A shape without
      // a schema (a registry snapshot) falls back to its size alone.
      bool schema_conflict = false;
      if (!source.schema.empty()) {
        if (topic.schema.empty()) {
          topic.schema = source.schema;
          topic.schema_hash = source.schema_hash;
          topic.first_schema_from = detail::ShownName(node);
        } else if (topic.schema != source.schema ||
                   topic.schema_hash != source.schema_hash) {
          schema_conflict = true;
          add(Severity::ERROR, source.name,
              "used with two schemas: " +
                  schema::Describe(topic.schema, topic.schema_hash) + " by " +
                  topic.first_schema_from + ", " +
                  schema::Describe(source.schema, source.schema_hash) + " by " +
                  detail::ShownName(node));
        }
      }
      if (source.message_bytes != 0) {
        if (topic.message_bytes == 0) {
          topic.message_bytes = source.message_bytes;
          topic.first_size_from = detail::ShownName(node);
        } else if (topic.message_bytes != source.message_bytes &&
                   !schema_conflict) {
          add(Severity::ERROR, source.name,
              "used with two message sizes: " +
                  std::to_string(topic.message_bytes) + " bytes by " +
                  topic.first_size_from + ", " +
                  std::to_string(source.message_bytes) + " bytes by " +
                  detail::ShownName(node));
        }
      }
      // Every end opens the segment the launcher creates with the first
      // end's ring layout, so another layout could not attach to it.
      if (source.slots != 0 && !schema_conflict) {
        if (topic.slots == 0) {
          topic.alignment = source.alignment;
          topic.slots = source.slots;
          topic.first_layout_from = detail::ShownName(node);
        } else if (topic.slots != source.slots ||
                   topic.alignment != source.alignment) {
          add(Severity::ERROR, source.name,
              "used with two ring layouts: " + std::to_string(topic.slots) +
                  " slots aligned to " + std::to_string(topic.alignment) +
                  " by " + topic.first_layout_from + ", " +
                  std::to_string(source.slots) + " slots aligned to " +
                  std::to_string(source.alignment) + " by " +
                  detail::ShownName(node));
        }
      }
    }
  }

  for (const auto& topic : topics) {
    const std::string owner{detail::Segments(topic.name)[0]};
    if (!detail::OneOf(kReservedOwners, owner) &&
        std::find(seen_names.begin(), seen_names.end(), owner) ==
            seen_names.end()) {
      // A node runs under the name its binary describes itself by, so the
      // owner is judged against that; a subsystem key whose binary runs
      // under another name is named as such, not as no node at all.
      const auto keyed = std::find_if(
          nodes.begin(), nodes.end(), [&owner](const NodeShape& node) {
            return detail::RosterName(node) == owner;
          });
      add(Severity::WARNING, topic.name,
          keyed != nodes.end()
              ? "the owner segment names '" + owner +
                    "', a subsystem whose binary describes itself as '" +
                    keyed->name + "' and runs under that name, so no " +
                    "node in this session owns '/" + owner + "/...' topics"
              : "the owner segment names '" + owner +
                    "', which is not a node in this session and not a "
                    "reserved namespace");
    }
    if (owner == "test")
      add(Severity::ERROR, topic.name,
          "the 'test' namespace is for tests; a node in a session must not "
          "use it");

    if (topic.reader_count > kMaxTopicReaders) {
      add(Severity::ERROR, topic.name,
          "has " + std::to_string(topic.reader_count) +
              " readers; RTMS reader limit is " +
              std::to_string(kMaxTopicReaders) + " (including observers)");
    }
    if (topic.writers.size() > 1) {
      add(Severity::ERROR, topic.name,
          "has " + std::to_string(topic.writers.size()) + " writers (" +
              join(topic.writers) +
              "); one writer per topic is what keeps the dispatch log "
              "replayable");
    } else if (topic.writers.empty() && !topic.external &&
               (!topic.exempt || !topic.required_readers.empty())) {
      // `external` is the topic's: one end declaring it written outside the
      // graph exempts every reader. With no end optional, every end requires a
      // writer (an observer's included). With one optional, only the readers
      // that are not observers and declared neither flag do; the error names
      // them.
      add(Severity::ERROR, topic.name,
          "is read by " +
              join(topic.exempt ? topic.required_readers : topic.all_readers) +
              " but nothing publishes it; either the writer is missing or the "
              "two ends are spelled differently");
    } else if (topic.writers.empty() && !topic.readers.empty() &&
               IsTargetLane(topic.name)) {
      // The readers' own policy lane, or one a remap moved a reader to (whose
      // owner segment then names another node): either way a lane by name.
      add(Severity::WARNING, topic.name,
          "is read as a target lane by " + join(topic.readers) +
              " but nothing writes it yet");
    } else if (topic.writers.empty() && !topic.readers.empty() &&
               !topic.external &&
               detail::OneOf(kOwnerPublishedRoles,
                             detail::Segments(topic.name)[1]) &&
               std::find(seen_names.begin(), seen_names.end(), owner) !=
                   seen_names.end()) {
      // Only its owner may write a state, status, event or telemetry topic
      // (above), so an optional read of one the owner, a node here, does not
      // write is misspelled or not published in this configuration. Its owner's
      // real topic has no finding when telemetry records it (ObserverReads).
      // One end declared external is written outside the graph. Every reader
      // here declared it optional (a required one is an error, above).
      add(Severity::WARNING, topic.name,
          "is read by " + join(topic.readers) +
              ", each declaring it optional, but '" + owner +
              "' publishes no such topic; the reader misspelled it or '" +
              owner + "' does not publish it in this configuration");
    }
    // reader_count counts observers too (kSourceFlagObserver); readers does
    // not. An observer reads an owner's feed by design, but no instruction
    // is acted on by an observer alone.
    const std::string role{detail::Segments(topic.name)[1]};
    if (!topic.exempt && topic.reader_count == 0) {
      add(Severity::WARNING, topic.name,
          "is published but nothing subscribes to it");
    } else if (!topic.exempt && topic.readers.empty() &&
               !ObserverReads(topic.name)) {
      add(Severity::WARNING, topic.name,
          "is read only by observers (telemetry); nothing acts on a '" + role +
              "' topic, so its reader is missing or subscribes to a "
              "differently spelled topic");
    }
  }

  // A node's target-lane reads as its describe reports them, which is where
  // its talos::Targets resolved `target/<source>`: a lane of its own by
  // name, or any read of a TargetEnvelope schema. A [subsystems.<name>.remap]
  // entry can move a Target's lane. Moved to another name under
  // `/<node>/target/` that no other source of its policy uses, the lane is
  // its source's (TargetLanes; the lane policy, operator arming and
  // coverage judge it so). Moved off the subsystem, or onto a name another
  // source uses, it cannot be tied to one source, so it is a finding of its
  // own.
  const auto own_lane = [](const NodeShape& node, const SourceShape& s) {
    return IsTargetLane(s.name) && detail::Segments(s.name)[0] == node.name;
  };
  const auto lane_read = [&own_lane](const NodeShape& node,
                                     const SourceShape& s) {
    return IsReader(s.kind) && !s.observer() &&
           (own_lane(node, s) || !schema::EnvelopeInner(s.schema).empty());
  };
  const auto untied = [&](const NodeShape& node, std::string message) {
    message += " in [subsystems." + detail::RosterName(node) + ".remap]" +
               detail::DescribedAs(node);
    if (require_target_coverage)
      message +=
          "; [robot] require_target_coverage (which commissioned = true "
          "sets) refuses it";
    add(require_target_coverage ? Severity::ERROR : Severity::WARNING,
        detail::RosterName(node), std::move(message));
  };
  for (const auto& node : nodes) {
    bool consumes_targets = false;
    for (const auto& source : node.sources) {
      if (!lane_read(node, source)) continue;
      consumes_targets = true;
      if (own_lane(node, source)) continue;
      untied(node, "reads a target envelope at " + source.name +
                       ", which is not a lane of its own (/" + node.name +
                       "/target/<name>): a remap moved a talos::Target's "
                       "lane off its subsystem, so its target policy, its "
                       "writer and target coverage cannot judge it; move it "
                       "under /" +
                       node.name + "/target/ or remove the entry");
    }
    if (!consumes_targets) continue;
    const auto all = policy_sources(node.name);
    for (const auto& source : all) {
      const std::string lane = effective_lane(node.name, source);
      if (lane_is_sources(node.name, source) || !IsTargetLane(lane) ||
          detail::Segments(lane)[0] != node.name)
        continue;
      const bool read = std::any_of(
          node.sources.begin(), node.sources.end(), [&](const SourceShape& s) {
            return lane_read(node, s) && s.name == lane;
          });
      if (!read) continue;
      std::vector<std::string> others;
      for (const auto& other : all)
        if (other != source &&
            (lane == detail::JoinTargetLane(node.name, other) ||
             lane == effective_lane(node.name, other)))
          others.push_back(other);
      untied(node, "reads its '" + source + "' target lane at " + lane +
                       ", a name a remap gave it that its '" + join(others) +
                       "' lane also uses, so that lane cannot be tied to one "
                       "policy source and target coverage does not count it; "
                       "give each source a name of its own");
    }
  }

  // The devices flush drives a node's outputs only in a tick in which one of
  // its talos::Targets returned a target (REQ-SAFE-41), unless its
  // constructor lifted that gate (REQ-SAFE-42). Either is a finding about the
  // node: the opt-out, which coverage refuses, or outputs that never drive.
  for (const auto& node : nodes) {
    const auto request = std::find_if(
        node.sources.begin(), node.sources.end(), [](const SourceShape& s) {
          return IsSender(s.kind) &&
                 (s.flags & kSourceFlagHardwareRequest) != 0;
        });
    if (request == node.sources.end()) continue;
    if ((request->flags & kSourceFlagUntargetedOutputs) != 0) {
      std::string message =
          "drives its outputs without a live target: its constructor called "
          "AllowUntargetedOutputs, so the devices flush gates them on "
          "robot_enabled alone, and no Driver Station mode, mode generation "
          "or operator arming reaches them (RULES.md 1); for a test or bench "
          "fixture only" +
          detail::DescribedAs(node);
      if (require_target_coverage)
        message +=
            "; [robot] require_target_coverage (which commissioned = true "
            "sets) refuses it: drive the node from a talos::Target";
      add(require_target_coverage ? Severity::ERROR : Severity::WARNING,
          detail::RosterName(node), std::move(message));
      continue;
    }
    // Its own lanes, or a Target lane a remap moved (reported above): a
    // node's Target reads no other subsystem's lane.
    const bool reads_a_lane =
        std::any_of(node.sources.begin(), node.sources.end(),
                    [&](const SourceShape& s) { return lane_read(node, s); });
    if (!reads_a_lane)
      add(Severity::WARNING, detail::RosterName(node),
          "writes " + request->name +
              " but reads no target lane of its own and does not opt out, so "
              "the devices flush keeps every output neutral (RULES.md 1); "
              "set each output from the target its talos::Target's get() "
              "returns" +
              detail::DescribedAs(node));
  }

  // A mode is covered when the consumer reads one of its policy sources'
  // lanes (where its Target reads the source, TargetLanes), as its describe
  // reports, that lane is the source's alone, and it has a writer: a lane it
  // does not read (a remap moved it) covers nothing, whoever writes it.
  if (require_target_coverage) {
    for (const auto& node : nodes) {
      const bool consumes_targets =
          std::any_of(node.sources.begin(), node.sources.end(),
                      [&](const SourceShape& s) { return lane_read(node, s); });
      if (!consumes_targets) continue;
      const auto policy = target_mode_sources.find(node.name);
      if (policy == target_mode_sources.end()) continue;
      const auto reads = [&node](const std::string& lane) {
        return std::any_of(node.sources.begin(), node.sources.end(),
                           [&](const SourceShape& s) {
                             return IsReader(s.kind) && !s.observer() &&
                                    s.name == lane;
                           });
      };
      for (const auto& [mode, sources] : policy->second) {
        if (sources.empty()) continue;
        bool covered = false;
        std::vector<std::string> lanes;
        std::vector<std::string> unread;
        std::vector<std::string> untied_lanes;
        for (const auto& source : sources) {
          lanes.push_back(effective_lane(node.name, source));
          if (!reads(lanes.back())) {
            unread.push_back(lanes.back());
            continue;
          }
          if (!lane_is_sources(node.name, source)) {
            untied_lanes.push_back(lanes.back());
            continue;
          }
          const auto topic = std::find_if(topics.begin(), topics.end(),
                                          [&lanes](const TopicFacts& facts) {
                                            return facts.name == lanes.back();
                                          });
          covered =
              covered || (topic != topics.end() && !topic->writers.empty());
        }
        if (!covered) {
          std::string message = "target coverage required for mode '" + mode +
                                "', but none of its policy lanes is both "
                                "read by it and written: " +
                                join(lanes);
          if (!unread.empty())
            message += " (it does not read " + join(unread) + ")";
          if (!untied_lanes.empty())
            message += " (a remap moved " + join(untied_lanes) +
                       " where it cannot be tied to its source)";
          message += detail::DescribedAs(node);
          add(Severity::ERROR, detail::RosterName(node), std::move(message));
        }
      }
    }
  }

  // REQ-CONTRACT-09, REQ-RT-16: warn when an operator producer's shortest
  // command-flow path to an actuator owner exceeds kMaxOperatorToActuatorHops
  // node hops. Only non-/hw, non-observer command roles (`target`, `request`,
  // `command`) are traversed — never `state`/`status`/`event`/`telemetry`
  // feedback — outgoing target lanes from an operator producer must belong to
  // a subsystem's `teleop` policy, and BFS does not expand past an actuator
  // owner.
  {
    const std::size_t n = nodes.size();
    std::vector<bool> is_operator_producer(n, false);
    std::vector<bool> is_actuator_owner(n, false);
    // A configured subsystem's teleop-policy lane by its name, or the lane
    // where that subsystem's Target reads a teleop source (TargetLanes,
    // resolved through config::ResolveNodeTopic), tied to it or not and
    // whatever its shape: either carries operator input to that subsystem in
    // teleop, matching node startup's TeleopLaneReason for configured
    // subsystems (REQ-SAFE-14).
    const auto is_teleop_target_lane = [&](std::string_view topic) {
      const bool lane_shaped = IsTargetLane(topic);
      const auto segments = lane_shaped ? detail::Segments(topic)
                                        : std::vector<std::string_view>{};
      for (const auto& [subsystem, policy] : target_mode_sources) {
        const auto teleop = policy.find("teleop");
        if (teleop == policy.end()) continue;
        for (const auto& source : teleop->second) {
          if ((lane_shaped && subsystem == segments[0] &&
               source == segments[2]) ||
              effective_lane(subsystem, source) == topic)
            return true;
        }
      }
      return false;
    };
    const auto is_command_role = [](std::string_view role) {
      return role == "target" || role == "request" || role == "command";
    };
    struct TopicCommandEdges {
      bool is_target_lane{false};
      std::vector<std::size_t> writers;
      std::vector<std::size_t> teleop_writers;
      std::vector<std::size_t> readers;
    };
    std::map<std::string_view, TopicCommandEdges> topic_edges;

    for (std::size_t i = 0; i < n; ++i) {
      const auto& node = nodes[i];
      if (node.hardware_bridge) continue;
      bool reads_driver_station = false;
      bool writes_teleop_lane = false;
      for (const auto& source : node.sources) {
        if (IsSender(source.kind) &&
            (source.flags & kSourceFlagHardwareRequest) != 0) {
          is_actuator_owner[i] = true;
        }
        if (IsReader(source.kind) && !source.observer() &&
            source.name == kDriverStationTopic &&
            (source.flags & kSourceFlagInternalDriverStation) == 0) {
          reads_driver_station = true;
        }
        const bool teleop_lane =
            IsSender(source.kind) && is_teleop_target_lane(source.name);
        if (teleop_lane) writes_teleop_lane = true;
        if (!IsSender(source.kind) && !IsReader(source.kind)) continue;
        if (CheckTopicName(source.name)) continue;
        const auto segments = detail::Segments(source.name);
        if (segments[0] == "hw" || !is_command_role(segments[1])) continue;
        auto& entry = topic_edges[source.name];
        if (IsTargetLane(source.name)) entry.is_target_lane = true;
        if (IsSender(source.kind)) {
          entry.writers.push_back(i);
          if (teleop_lane) entry.teleop_writers.push_back(i);
        } else if (!source.observer()) {
          entry.readers.push_back(i);
        }
      }
      if (reads_driver_station && writes_teleop_lane) {
        is_operator_producer[i] = true;
        for (const auto& source : node.sources) {
          if (IsSender(source.kind) && is_teleop_target_lane(source.name) &&
              (source.flags & kSourceFlagOperatorArming) == 0) {
            add(Severity::ERROR, source.name,
                "is written by operator producer " + detail::QuotedName(node) +
                    " without OperatorArming; open it with a "
                    "talos::OperatorArming (talos.OperatorArming in Python) so "
                    "an input held through a disable, reboot, Driver Station "
                    "dropout or stall cannot drive until released once "
                    "(REQ-SAFE-14), or the binary predates the operator_arming "
                    "attribute; rebuild it");
          }
        }
      }
    }

    std::vector<std::vector<std::size_t>> adj(n);
    std::vector<std::vector<std::size_t>> producer_adj(n);
    const auto add_edge = [](std::vector<std::vector<std::size_t>>& graph,
                             std::size_t u, std::size_t v) {
      if (u == v) return;
      if (std::find(graph[u].begin(), graph[u].end(), v) == graph[u].end()) {
        graph[u].push_back(v);
      }
    };
    for (const auto& [topic, entry] : topic_edges) {
      for (const std::size_t u : entry.writers) {
        const bool allowed_from_producer =
            !entry.is_target_lane ||
            std::find(entry.teleop_writers.begin(), entry.teleop_writers.end(),
                      u) != entry.teleop_writers.end();
        for (const std::size_t v : entry.readers) {
          add_edge(adj, u, v);
          if (allowed_from_producer) add_edge(producer_adj, u, v);
        }
      }
    }
    for (auto& neighbors : adj) std::sort(neighbors.begin(), neighbors.end());
    for (auto& neighbors : producer_adj) {
      std::sort(neighbors.begin(), neighbors.end());
    }

    const std::size_t kUnvisited = n;
    for (std::size_t p = 0; p < n; ++p) {
      if (!is_operator_producer[p]) continue;
      std::vector<std::size_t> dist(n, kUnvisited);
      std::vector<std::size_t> parent(n, kUnvisited);
      std::vector<std::size_t> queue;
      queue.reserve(n);
      dist[p] = 0;
      queue.push_back(p);
      for (std::size_t head = 0; head < queue.size(); ++head) {
        const std::size_t u = queue[head];
        if (u != p && is_actuator_owner[u]) continue;
        const auto& neighbors = (u == p) ? producer_adj[u] : adj[u];
        for (const std::size_t v : neighbors) {
          if (dist[v] != kUnvisited) continue;
          dist[v] = dist[u] + 1;
          parent[v] = u;
          queue.push_back(v);
        }
      }
      for (std::size_t a = 0; a < n; ++a) {
        if (!is_actuator_owner[a] || dist[a] == kUnvisited ||
            dist[a] <= kMaxOperatorToActuatorHops) {
          continue;
        }
        std::vector<std::size_t> path;
        for (std::size_t cur = a; cur != kUnvisited; cur = parent[cur]) {
          path.push_back(cur);
        }
        std::reverse(path.begin(), path.end());
        std::string chain;
        for (std::size_t k = 0; k < path.size(); ++k) {
          if (k > 0) chain += " -> ";
          chain += detail::RosterName(nodes[path[k]]);
        }
        add(Severity::WARNING, detail::RosterName(nodes[p]),
            "operator producer " + detail::QuotedName(nodes[p]) +
                " reaches actuator owner " + detail::QuotedName(nodes[a]) +
                " in " + std::to_string(dist[a]) + " node hops (limit " +
                std::to_string(kMaxOperatorToActuatorHops) + "): " + chain);
      }
    }
  }

  std::stable_partition(out.begin(), out.end(), [](const Diagnostic& d) {
    return d.severity == Severity::ERROR;
  });
  return out;
}

inline bool HasError(const std::vector<Diagnostic>& diagnostics) {
  return std::any_of(
      diagnostics.begin(), diagnostics.end(),
      [](const Diagnostic& d) { return d.severity == Severity::ERROR; });
}

}  // namespace talos::introspect::naming
