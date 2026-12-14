#pragma once

// Shared telemetry configuration and dictionary validation used by both
// `talos::telemetry::Telemetry` (at node construction) and the launcher's
// phase-1 graph lint (`LintTelemetryConfig`), so `--describe-only` and
// construction enforce the exact same rules for `[[subsystem.labels]]`
// (REQ-OPS-38) and `[studio] dashboard` (REQ-OPS-35, REQ-OPS-39).

#include <cstddef>
#include <functional>
#include <map>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "talOS/introspection/describe.h"
#include "talOS/telemetry/dashboard_layout.h"
#include "talOS/telemetry/frames.h"

namespace talos::config {
struct RobotConfig;
}  // namespace talos::config

namespace talos::telemetry {

// Matches `name` (with or without a leading `/`) against any shell-style glob
// in `patterns` (`*` also matches `/`).
bool MatchesAnyGlob(std::string_view name,
                    const std::vector<std::string>& patterns);

// Whether `topic` is selected by `includes` and not excluded by `excludes`.
bool MatchesGlobs(std::string_view topic,
                  const std::vector<std::string>& includes,
                  const std::vector<std::string>& excludes);

// One validated `[[subsystem.labels]]` entry (keys `labels[<i>].channel` and
// `labels[<i>].from`): `channel` is named by `from`, another subsystem's
// string-array parameter.
struct LabelSpec {
  std::string key;  // "labels[<i>]", what an error names
  std::string channel;
  std::vector<std::string> labels;
};

// Optional hooks called when `ParseLabelSpecs` reads keys from the config, so
// `Telemetry` can register the exact same `Node::param` / `Node::param_of`
// reads for `--describe` (`LintParameterKeys`).
struct LabelParamHooks {
  std::function<void(std::string_view key)> on_own_string;
  std::function<void(std::string_view key)> on_own_string_list;
  std::function<void(std::string_view subsystem, std::string_view key)>
      on_from_string_list;
};

// Parses and validates every `[[subsystem.labels]]` entry under
// `[subsystems.<subsystem>]`, resolving each `from` (`<subsystem>.<key>`)
// against `config`. Throws `std::invalid_argument` naming the key
// (`labels`, `labels[<i>]`, `labels[<i>].channel`, `labels[<i>].from`, or an
// unknown key) for malformed entries, unknown keys, missing/non-string fields,
// a `from` that is not `<subsystem>.<key>`, a missing subsystem or parameter,
// a non-string-array value, an empty array, more than `kMaxEnumLabels` labels,
// or a label longer than `kMaxDictionaryStringBytes` bytes.
std::vector<LabelSpec> ParseLabelSpecs(const config::RobotConfig& config,
                                       std::string_view subsystem,
                                       const LabelParamHooks& hooks = {});

// Attaches each `LabelSpec`'s labels to its channel in `dictionary` and clears
// `specs`. Throws `std::invalid_argument` naming `labels[<i>].channel` for a
// channel absent from `dictionary` (excluded, or no state or status topic
// holds it), not an integer (`Int` or `UInt`), or already labelled (an enum or
// an earlier entry).
void ApplyLabelSpecs(std::vector<LabelSpec>& specs,
                     std::vector<ChannelDef>& dictionary);

// Validates `layout` against `dictionary` (talOS/telemetry/README.md
// "Dashboard layout"): throws `DashboardLayoutError` naming the file and key
// for any channel absent from `dictionary`, then runs `CheckDashboardBudget`
// for the whole drive feed (every dictionary channel `DriveFeedChannels`
// carries).
void CheckDashboardAgainstDictionary(const DashboardLayout& layout,
                                     const std::vector<ChannelDef>& dictionary);

// Reads an optional string-array parameter (`include` or `exclude`) from
// `[subsystems.<subsystem>]`, returning `fallback` when absent. Throws
// `std::invalid_argument` when present with a non-string-array value.
std::vector<std::string> ReadTelemetryGlobParam(
    const config::RobotConfig& config, std::string_view subsystem,
    std::string_view key, std::vector<std::string> fallback);

// Validates and appends one channel to `dictionary` unless excluded by
// `exclude_globs` (then returns `std::numeric_limits<std::size_t>::max()`).
// Throws `std::invalid_argument` on duplicate channel name, Studio's reserved
// `derived/` prefix, or any channel name/unit/label over
// `telemetry_wire::kMaxDictionaryStringBytes`.
std::size_t AppendValidatedChannel(
    std::vector<ChannelDef>& dictionary,
    const std::vector<std::string>& exclude_globs, std::string name,
    ChannelKind kind, std::string unit = "",
    std::vector<std::string> labels = {},
    AlertLevel alert = Talos::Telemetry::AlertLevel_None);

// The 2-segment `owner/role` bucket (without a leading `/`) used to group both
// built dictionary channels and uncounted excess channels in cap refusals.
std::string ChannelSourceBucket(std::string_view name);

// Refuses a dictionary past `telemetry_wire::kMaxChannels` (including any
// `uncounted` excess channels per source bucket), throwing `std::runtime_error`
// naming the largest sources.
void CheckDictionaryChannelCap(
    const std::vector<ChannelDef>& dictionary,
    const std::map<std::string, std::size_t>& uncounted = {});

// Measures the wire pages of `dictionary` and refuses a dictionary-resend tick
// whose combined `dictionary_pages + value_pages` exceeds the
// `OVERWRITE_OLDEST` burst capacity (`telemetry_wire::slot_count - 1` pages,
// since `slot_count` pages in one tick would lap page 0), throwing
// `std::runtime_error` naming the page counts, burst limit and `slot_count`.
PageBudget CheckDictionaryPageBudget(std::span<const ChannelDef> dictionary);

// The Driver Station packet topic whose fixed channel schema is decoded by
// `DriverStationChannels()` / `ReadDriverStation()` rather than `.bfbs`.
inline constexpr std::string_view kDriverStationTopic =
    "/hw/state/driver_station";

// Visits every unique SENDER `state` or `status` topic in `graph` matching
// `include_globs` and not excluded by `exclude_globs`, in graph declaration
// order, that contributes telemetry channels (either `kDriverStationTopic` or
// a topic with non-empty `.bfbs` reflection bytes; schema-less topics such as
// `/hw/state` are skipped). Shared by `BuildTelemetryDictionary` and
// `Telemetry::Impl::BuildFromGraph`.
void ForEachTelemetryTopic(
    const introspect::DeclaredGraph& graph,
    const std::vector<std::string>& include_globs,
    const std::vector<std::string>& exclude_globs,
    const std::function<void(const introspect::naming::SourceShape&)>& visit);

// Builds the telemetry dictionary that `Telemetry::BuildFromGraph` constructs
// from `graph` under `include_globs` and `exclude_globs` (excluding
// subscriptions and pose extraction). When `uncounted` is non-null, clears it
// and accumulates excess channels past the per-topic flattening cap bucketed
// by `ChannelSourceBucket`.
std::vector<ChannelDef> BuildTelemetryDictionary(
    const introspect::DeclaredGraph& graph,
    const std::vector<std::string>& include_globs,
    const std::vector<std::string>& exclude_globs,
    std::map<std::string, std::size_t>* uncounted = nullptr);

}  // namespace talos::telemetry
