#pragma once

/*
 * What a node's shape is, before the node runs.
 *
 * Every node accepts `--describe`, builds itself on a simulated loop -- which
 * touches no shared memory, no hardware and no network -- prints the manifest
 * its constructor registered, and exits. The launcher runs that against every
 * binary in the config before spawning anything, assembles the declared graph,
 * and refuses to start a robot whose topics do not meet.
 */

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "talOS/events/manifest.h"
#include "talOS/introspection/names.h"

namespace talos::introspect {

inline constexpr int kDescribeVersion = 1;

// One parameter a node read while it was built (Node::param, or param_of
// for another subsystem's table): `key` as the node named it
// ("geometry.modules[0].x_m") in `subsystem`'s table.
struct ParamRead {
  std::string subsystem;
  std::string key;
  bool operator==(const ParamRead&) const = default;
};

// A node as `--describe` reports it: identity, plus every end it will hold.
struct Description {
  std::string name;
  std::string target;
  std::vector<naming::SourceShape> sources;

  // The node's constructor asked for the declared graph
  // (NodeAccess::declared_graph): the launcher describes it again with the
  // graph in hand.
  bool reads_graph = false;

  // The binary may be started with process::kHeldStopSignals blocked: its run
  // calls process::InstallStopHandlers before anything that can wait.
  bool holds_stop = false;

  // The node's update() is a callback through the C ABI
  // (talos_node_set_update): a Python node's, whose every tick runs the
  // interpreter.
  bool abi_update = false;

  // Every parameter key the node's constructor read, in first-read order;
  // nullopt when the describe did not report them.
  std::optional<std::vector<ParamRead>> params;
};

// The declared graph handed to a graph-reading node as `--graph`: every
// non-graph-reading node's description plus the Pass-1 static non-telemetry
// SENDER endpoints of other graph-reading nodes.
using DeclaredGraph = std::vector<Description>;

inline constexpr std::string_view kBase64Alphabet =
    "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

// RFC 4648 base64 with padding: how describe carries a schema's bfbs bytes.
std::string Base64(std::string_view bytes);

// The inverse of Base64; false on anything it did not write.
bool FromBase64(std::string_view text, std::string& out);

// Appends `value` as a JSON string literal, preserving valid RFC 3629 UTF-8
// and escaping control characters and invalid bytes as `\u00XX`.
void AppendJsonString(std::string& out, std::string_view value);

// Returns `value` as a JSON string literal (AppendJsonString).
std::string QuoteJsonString(std::string_view value);

// "0x" and 16 lowercase hex digits: how describe writes a schema hash.
std::string HexHash(std::uint64_t hash);

// Appends one SourceShape as a single-line JSON object `{...}`, emitting all 8
// source flags (always external/optional/observer, plus the 5 safety/delivery
// flags when set), schema metadata for non-TIMER sources, and base64 `bfbs`
// when `include_bfbs` is true. Shared by DescribeToJson and GraphToJson.
void AppendSourceShapeJson(std::string& out, const naming::SourceShape& source,
                           bool include_bfbs);

// Returns one SourceShape as a single-line JSON object (AppendSourceShapeJson).
std::string SourceShapeToJson(const naming::SourceShape& source,
                              bool include_bfbs);

std::string DescribeToJson(const Description& description);

// The declared graph as the launcher hands it to a graph-reading node: a JSON
// array of describe documents.
std::string DeclaredGraphToJson(const DeclaredGraph& graph);

// Endpoint attributes supplied by the node (the loop itself does not know
// external/optional/observer/safety attributes). When `source_id` is set,
// applies only to that manifest registration rather than every source sharing
// `topic`.
struct EndpointAttribute {
  std::string_view topic;
  std::uint32_t flags{0};
  std::optional<std::uint32_t> source_id{std::nullopt};
};

// What only `loop` knows about its own sources, indexed by source id:
// naming::kSourceFlagLatestOnly on each latest-only watcher.
template <class Loop>
std::vector<std::uint32_t> LoopSourceFlags(const Loop& loop) {
  std::vector<std::uint32_t> flags(loop.manifest().size(), 0u);
  for (std::size_t id = 0; id < flags.size(); ++id) {
    if (loop.latest_only(static_cast<std::uint16_t>(id))) {
      flags[id] = naming::kSourceFlagLatestOnly;
    }
  }
  return flags;
}

// Builds a Description from a loop's manifest, whose topics use `slots` slots.
Description DescribeManifest(
    std::string name, std::string target, const event::Manifest& manifest,
    std::uint32_t slots, const std::vector<EndpointAttribute>& attributes = {},
    const std::vector<std::uint32_t>& source_flags = {});

// Purpose-built parser for what DescribeToJson / DeclaredGraphToJson wrote.
// Returns false and sets `error` rather than throwing, because the launcher
// reads child stdout that may contain anything.
class DescribeReader {
 public:
  static bool Parse(std::string_view text, Description& out,
                    std::string& error);

  // Reads what DeclaredGraphToJson wrote: every describe document in `text`,
  // each starting at its "describe_version" key.
  static bool ParseGraph(std::string_view text, DeclaredGraph& out,
                         std::string& error);

  // "0x" and 16 lowercase hex digits, as HexHash writes.
  static bool ParseHex(std::string_view text, std::uint64_t& out);
};

}  // namespace talos::introspect
