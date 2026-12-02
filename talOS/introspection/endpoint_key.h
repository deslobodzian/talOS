#pragma once

// The live endpoint check's key: what of a node's endpoint the launcher holds
// its run to (Launcher::CheckEndpoints, through
// talos::launcher::EndpointMismatch), and the comparison itself. This is the
// one definition; the launcher and every test holding a binary's registry row
// to its `--describe` use it, so a field added here reaches them all.

#include <algorithm>
#include <compare>
#include <cstdint>
#include <iterator>
#include <string>
#include <vector>

#include "talOS/events/manifest.h"
#include "talOS/introspection/names.h"

namespace talos::introspect::naming {

// The flags an endpoint is compared by: the graph lint's attributes. A run
// whose end differs from its probe's in one of them ran a graph the lint
// never judged: a changed external, optional or observer turns a read the
// lint exempted into one it never checked, or the reverse; a changed
// hardware_request, untargeted_outputs, operator_arming or
// internal_driver_station hides an actuation-gating attribute.
inline constexpr std::uint32_t kEndpointKeyFlags =
    kSourceFlagExternal | kSourceFlagOptional | kSourceFlagObserver |
    kSourceFlagHardwareRequest | kSourceFlagUntargetedOutputs |
    kSourceFlagOperatorArming | kSourceFlagInternalDriverStation;
// The flags deliberately left out of the key. kSourceFlagLatestOnly is how
// the node's own loop delivers a watcher (no per-message callback, so only
// the newest message per drain): it decides drop accounting and how much the
// log records (the launcher's log budget), and the graph lint judges nothing
// by it, so a run differing from its probe in it ran the graph the lint
// judged.
inline constexpr std::uint32_t kEndpointUnkeyedFlags = kSourceFlagLatestOnly;
// Every kSourceFlag names.h declares. A flag added there is either an
// endpoint attribute the lint judges (kEndpointKeyFlags, and a word in
// detail::EndpointKeysText) or not (kEndpointUnkeyedFlags, with the reason):
// add it here and to one of the two, or the asserts below fail.
inline constexpr std::uint32_t kDeclaredSourceFlags =
    kSourceFlagExternal | kSourceFlagOptional | kSourceFlagObserver |
    kSourceFlagLatestOnly | kSourceFlagHardwareRequest |
    kSourceFlagUntargetedOutputs | kSourceFlagOperatorArming |
    kSourceFlagInternalDriverStation;
static_assert((kEndpointKeyFlags & kEndpointUnkeyedFlags) == 0,
              "a source flag is both in and out of the endpoint key: "
              "choose one");
static_assert((kEndpointKeyFlags | kEndpointUnkeyedFlags) ==
                  kDeclaredSourceFlags,
              "every declared source flag must be in kEndpointKeyFlags (an "
              "attribute the live endpoint check compares) or in "
              "kEndpointUnkeyedFlags (with the reason it is not compared)");

// One endpoint (a topic end) as compared: its topic, kind (SENDER, WATCHER,
// ...), message size, alignment and kEndpointKeyFlags. Not compared: the
// schema, schema hash and ring slots, which a registry row does not carry (a
// declared topic's session segment was created with its declared schema, so
// a live end with another one already failed at attach, and an undeclared
// topic differs by name). Ordered by name first.
struct EndpointKey {
  std::string name;
  event::SourceKind kind{event::SourceKind::SENDER};
  std::uint32_t message_bytes{0};
  std::uint32_t alignment{0};
  std::uint32_t flags{0};

  auto operator<=>(const EndpointKey&) const = default;
};

// The sorted keys of `sources`, a `--describe`'s SourceShapes or a registry
// row's SourceSnapshots. Timers are not endpoints and are left out. Sorted,
// not deduplicated: ends are compared as multisets.
template <typename Source>
std::vector<EndpointKey> EndpointKeys(const std::vector<Source>& sources) {
  std::vector<EndpointKey> out;
  out.reserve(sources.size());
  for (const auto& source : sources) {
    if (source.kind == event::SourceKind::TIMER) continue;
    out.push_back({.name = source.name,
                   .kind = source.kind,
                   .message_bytes = source.message_bytes,
                   .alignment = source.alignment,
                   .flags = source.flags & kEndpointKeyFlags});
  }
  std::sort(out.begin(), out.end());
  return out;
}

namespace detail {

inline std::string EndpointKeysText(const std::vector<EndpointKey>& ends) {
  std::string out;
  for (const auto& end : ends) {
    if (!out.empty()) out += ", ";
    out += event::to_string(end.kind);
    out += " " + end.name + " (" + std::to_string(end.message_bytes) +
           " B, align " + std::to_string(end.alignment);
    if ((end.flags & kSourceFlagExternal) != 0) out += ", external";
    if ((end.flags & kSourceFlagOptional) != 0) out += ", optional";
    if ((end.flags & kSourceFlagObserver) != 0) out += ", observer";
    if ((end.flags & kSourceFlagHardwareRequest) != 0) {
      out += ", hardware_request";
    }
    if ((end.flags & kSourceFlagUntargetedOutputs) != 0) {
      out += ", untargeted_outputs";
    }
    if ((end.flags & kSourceFlagOperatorArming) != 0) {
      out += ", operator_arming";
    }
    if ((end.flags & kSourceFlagInternalDriverStation) != 0) {
      out += ", internal_driver_station";
    }
    out += ")";
  }
  return out;
}

inline std::string EndpointKeyMismatch(const std::vector<EndpointKey>& declared,
                                       const std::vector<EndpointKey>& live,
                                       bool live_complete) {
  std::vector<EndpointKey> live_only;
  std::vector<EndpointKey> described_only;
  std::set_difference(live.begin(), live.end(), declared.begin(),
                      declared.end(), std::back_inserter(live_only));
  if (live_complete) {
    std::set_difference(declared.begin(), declared.end(), live.begin(),
                        live.end(), std::back_inserter(described_only));
  }
  std::string out;
  if (!live_only.empty()) out = "live only: " + EndpointKeysText(live_only);
  if (!described_only.empty()) {
    out += (out.empty() ? "" : "; ") + std::string{"described only: "} +
           EndpointKeysText(described_only);
  }
  return out;
}

}  // namespace detail

// How a run's live endpoints differ from what its `--describe` declared, by
// EndpointKey as multisets, or empty when they agree: "live only: <ends>",
// then "described only: <ends>", joined by "; ". `live_complete` is false
// when the live side holds only part of the node's sources (a registry row
// past kMaxSourcesPerNode): only live-only ends are reported then.
template <typename Declared, typename Live>
std::string LiveEndpointMismatch(const std::vector<Declared>& declared,
                                 const std::vector<Live>& live,
                                 bool live_complete = true) {
  return detail::EndpointKeyMismatch(EndpointKeys(declared), EndpointKeys(live),
                                     live_complete);
}

}  // namespace talos::introspect::naming
