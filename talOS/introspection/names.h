#pragma once

// The naming protocol, as code. talOS/NAMING.md is the prose; this header is
// the authority.
//
// Topics are shared-memory objects addressed by exact string, so two spellings
// of one idea (`/hw/req/drive` vs `/hw/req/drivetrain`) produce a publisher and
// a subscriber that both work and never meet. The launcher runs LintGraph over
// every node's `--describe` before it spawns anything; registry.h runs the
// per-name checks when a node publishes itself.

#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "talOS/events/manifest.h"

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

// SourceRecord::flags bits describing endpoint attributes and delivery/safety
// markers. Each flag is `1u <<` its position in SourceFlagBit so adding a new
// flag moves kAllSourceFlags and trips endpoint_key.h's guard until classified.
// Positions never change: shared memory and `--describe` carry these bits.
enum SourceFlagBit : std::uint32_t {
  kSourceFlagBitExternal,
  kSourceFlagBitOptional,
  kSourceFlagBitObserver,
  kSourceFlagBitLatestOnly,
  kSourceFlagBitHardwareRequest,
  kSourceFlagBitUntargetedOutputs,
  kSourceFlagBitOperatorArming,
  kSourceFlagBitInternalDriverStation,
  kSourceFlagBitRelay,
  kSourceFlagCount,
};
inline constexpr std::uint32_t kSourceFlagExternal = 1u
                                                     << kSourceFlagBitExternal;
inline constexpr std::uint32_t kSourceFlagOptional = 1u
                                                     << kSourceFlagBitOptional;
inline constexpr std::uint32_t kSourceFlagObserver = 1u
                                                     << kSourceFlagBitObserver;
// Watcher delivering only the newest message (EventLoopBase::latest_only); set
// by Reporter / `--describe` from the loop, never declared by node code.
inline constexpr std::uint32_t kSourceFlagLatestOnly =
    1u << kSourceFlagBitLatestOnly;
// Devices-layer flush `/hw/request/<node>` publisher; LintGraph refuses a
// `/hw/request` writer without it (REQ-SAFE-27).
inline constexpr std::uint32_t kSourceFlagHardwareRequest =
    1u << kSourceFlagBitHardwareRequest;
// Hardware request publisher that lifted the live-target gate via
// talos::AllowUntargetedOutputs (REQ-SAFE-42).
inline constexpr std::uint32_t kSourceFlagUntargetedOutputs =
    1u << kSourceFlagBitUntargetedOutputs;
// Target-lane publisher opened through TargetLane with OperatorArming
// (REQ-SAFE-14); absent (0) fails closed as unarmed.
inline constexpr std::uint32_t kSourceFlagOperatorArming =
    1u << kSourceFlagBitOperatorArming;
// `/hw/state/driver_station` watcher subscribed solely by internal
// Target/TargetLane/OperatorArming plumbing; absent (0) fails closed as an
// explicit Driver Station reader.
inline constexpr std::uint32_t kSourceFlagInternalDriverStation =
    1u << kSourceFlagBitInternalDriverStation;
// Relayed cross-host topic publisher (`RtmsUdpNode`): exempt from the
// owner-published-role `owner != node.name` check while still enforcing
// single writer, schema consistency, non-`/hw`, and non-target-lane rules.
inline constexpr std::uint32_t kSourceFlagRelay = 1u << kSourceFlagBitRelay;
// Derived from kSourceFlagCount so any new flag is automatically included.
inline constexpr std::uint32_t kAllSourceFlags = (1u << kSourceFlagCount) - 1u;
static_assert(kSourceFlagExternal == 0x01 && kSourceFlagOptional == 0x02 &&
                  kSourceFlagObserver == 0x04 &&
                  kSourceFlagLatestOnly == 0x08 &&
                  kSourceFlagHardwareRequest == 0x10 &&
                  kSourceFlagUntargetedOutputs == 0x20 &&
                  kSourceFlagOperatorArming == 0x40 &&
                  kSourceFlagInternalDriverStation == 0x80 &&
                  kSourceFlagRelay == 0x100,
              "a source flag's bit moved: the registry's shared memory and "
              "`--describe` carry these bits; add a flag at the end instead");

// The hardware bridge's roster name: the launcher lists the bridge under it
// (launcher kHardwareNodeName), whatever binary `[robot] hardware_node` names,
// and the stock bridge describes itself by it (talOS/bridge kNodeName).
inline constexpr std::string_view kHardwareBridgeNode = "hardware_node";

// The hardware request topic prefix (`/hw/request/<node>`) and forwarded Driver
// Station topic (`/hw/state/driver_station`), checked against talOS/hardware
// constants in names_test.cc and talOS/devices/devices.cc.
inline constexpr std::string_view kRequestTopicPrefix = "/hw/request/";
inline constexpr std::string_view kDriverStationTopic =
    "/hw/state/driver_station";

// Maximum node hops from an operator producer to an actuator owner before
// LintGraph warns (REQ-CONTRACT-09).
inline constexpr std::size_t kMaxOperatorToActuatorHops = 2;

inline bool IsSender(event::SourceKind kind) {
  return kind == event::SourceKind::SENDER;
}
inline bool IsReader(event::SourceKind kind) {
  return kind == event::SourceKind::WATCHER ||
         kind == event::SourceKind::FETCHER;
}

// The role, a topic name's second segment (`status` of `/hw/status`).
// Unchecked: empty when `topic` does not start with '/' or has one segment.
std::string_view Role(std::string_view topic);

// One segment of a topic name, e.g. a target lane's source
// (`/drivetrain/target/<source>`); `what` names it in the message.
std::optional<std::string> CheckSegmentName(std::string_view segment,
                                            std::string_view what);

// A node's name: its `[subsystems.<name>]` key, log stem and registry row.
std::optional<std::string> CheckNodeName(std::string_view name);

std::optional<std::string> CheckTopicName(std::string_view topic);

// Alerts: a bool field of a node's own `status` message named
// `alert_<level>_<name>` is an alert, active while true (NAMING.md).
inline constexpr std::string_view kAlertPrefix = "alert_";

// Ordered by severity; the values are telemetry.fbs's AlertLevel.
enum class AlertLevel : std::uint8_t { kNone, kInfo, kWarning, kError };

struct AlertField {
  AlertLevel level{AlertLevel::kNone};
  std::string_view name;  // the `<name>` part, a view into the field name
};

// Parses `alert_<error|warning|info>_<name>` (a field name, not a path), or
// returns nullopt for any other spelling.
std::optional<AlertField> ParseAlertField(std::string_view field);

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
// included, each struct type visited once.
AlertFieldsResult AlertPrefixedFields(std::string_view bfbs,
                                      std::string_view root);
}  // namespace detail

// The node name must match the target's package leaf, its repository when at
// the repository root, or its rule name, so a name in a viewer traces to
// source.
std::optional<std::string> CheckNodeTarget(std::string_view name,
                                           std::string_view target);

// One end of one topic, as its node declared it. A `--describe` and a running
// registry are checked through the same shape.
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
  bool relay() const { return (flags & kSourceFlagRelay) != 0; }
};

struct NodeShape {
  std::string name;
  std::string target;
  std::vector<SourceShape> sources;
  // The roster's hardware bridge (marked by the launcher on
  // kHardwareBridgeNode): the one node that writes `hw` except per-node
  // hardware requests.
  bool hardware_bridge{false};
  // The roster's name for the node, its `[subsystems.<name>]` key (empty
  // outside a launch: then `name`).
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

// Each subsystem's target sources across all modes, keyed by subsystem.
using TargetSources =
    std::map<std::string, std::vector<std::string>, std::less<>>;

// Per-mode policy sources, kept separate from the union used for lane naming.
using TargetModeSources =
    std::map<std::string,
             std::map<std::string, std::vector<std::string>, std::less<>>,
             std::less<>>;

// Where each subsystem's talos::Target reads each policy source after
// `[subsystems.<name>.remap]`, keyed by subsystem then source.
using TargetLanes =
    std::map<std::string, std::map<std::string, std::string, std::less<>>,
             std::less<>>;

// Whether `topic` is a valid target lane `/<subsystem>/target/<source>`.
bool IsTargetLane(std::string_view topic);

// Whether an observer (kSourceFlagObserver: telemetry) alone reads `topic` by
// design (an owner-published role: state, status, event, telemetry).
bool ObserverReads(std::string_view topic);

// Whether `topic` is in `/hw/request` or collides with it under ShmObjectName.
bool IsHardwareRequest(std::string_view topic);

// Whether `topic` maps under ShmObjectName to `/hw/state/driver_station`.
bool IsDriverStationTopic(std::string_view topic);

struct TargetLaneParts {
  std::string_view subsystem;
  std::string_view source;
};

// If `topic` maps under ShmObjectName to `/<subsystem>/target/<source>`,
// returns `{subsystem, source}`; otherwise nullopt.
std::optional<TargetLaneParts> TargetLaneCollisionParts(std::string_view topic);

// The hardware request topic of `node` (`/hw/request/<node>`).
std::string HardwareRequestTopic(std::string_view node);

// Why `/<subsystem>/target/<source>` is not a target lane, or nullopt.
std::optional<std::string> CheckTargetLane(std::string_view subsystem,
                                           std::string_view source);

// Builds `/<subsystem>/target/<source>`; throws std::invalid_argument on
// invalid parts.
std::string TargetLaneTopic(std::string_view subsystem,
                            std::string_view source);

// Whole-graph naming, schema, ownership, alert, target-lane coverage, operator
// arming, and operator-to-actuator hop lint (errors ordered before warnings).
std::vector<Diagnostic> LintGraph(
    const std::vector<NodeShape>& nodes,
    const TargetSources& target_sources = {},
    const TargetModeSources& target_mode_sources = {},
    bool require_target_coverage = false, const TargetLanes& target_lanes = {});

bool HasError(const std::vector<Diagnostic>& diagnostics);

}  // namespace talos::introspect::naming
