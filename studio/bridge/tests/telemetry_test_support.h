#ifndef STUDIO_BRIDGE_TESTS_TELEMETRY_TEST_SUPPORT_H_
#define STUDIO_BRIDGE_TESTS_TELEMETRY_TEST_SUPPORT_H_

#include <gtest/gtest.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "flatbuffers/flatbuffers.h"
#include "studio/bridge/system.h"
#include "studio/bridge/telemetry.h"
#include "talOS/introspection/registry.h"
#include "talOS/telemetry/frames.h"
#include "talOS/telemetry/telemetry_generated.h"

namespace studio::telemetry_test {

inline constexpr std::uint64_t kStream = 9007199254740993ull;
inline constexpr std::uint32_t kDictionaryId = 4242;
// 2^53 + 1: no double holds it.
inline constexpr std::uint64_t kBeyondDouble = (std::uint64_t{1} << 53) + 1;

inline constexpr std::int64_t kMsNs = 1'000'000;
inline constexpr std::int64_t kSecNs = 1'000'000'000;
inline constexpr std::int64_t kTickPeriodNs = 10 * kMsNs;
inline constexpr std::int64_t kRefreshPeriodNs = 250 * kMsNs;
inline constexpr std::int64_t kStaleLimitNs = kSecNs;  // GRAPH_STALE_AFTER_MS

inline constexpr std::uint64_t kBaseTimestampNs = 123456789;
inline constexpr double kDefaultChassisXM = 1.5;
inline constexpr double kDefaultChassisYM = 2.5;
inline constexpr double kDefaultChassisYawRad = 0.5;
inline constexpr std::uint32_t kSmallChannelCount = 4;
inline constexpr std::uint64_t kSmallTickSequence = 7;

inline std::vector<talos::telemetry::ChannelDef> SmallDictionary(
    const char* third = "pose/valid") {
  return {
      {"drive/velocity", "m/s", {}, Talos::Telemetry::ChannelKind_Double},
      {"intake/inhibit",
       "",
       {"DRIVE", "TARGET_STALE"},
       Talos::Telemetry::ChannelKind_UInt},
      {third, "", {}, Talos::Telemetry::ChannelKind_Bool},
      {"hw/status/clock_boot_id", "", {}, Talos::Telemetry::ChannelKind_UInt},
  };
}

inline std::vector<talos::telemetry::ChannelDef> MakeDoubleDictionary(
    std::uint32_t channel_count,
    std::string_view prefix = "test/state/channel_") {
  std::vector<talos::telemetry::ChannelDef> dictionary;
  dictionary.reserve(channel_count);
  for (std::uint32_t i = 0; i < channel_count; ++i) {
    dictionary.push_back({std::string(prefix) + std::to_string(i),
                          "",
                          {},
                          Talos::Telemetry::ChannelKind_Double});
  }
  return dictionary;
}

inline std::vector<std::uint32_t> SequentialChannels(
    std::uint32_t channel_count) {
  std::vector<std::uint32_t> channels;
  channels.reserve(channel_count);
  for (std::uint32_t i = 0; i < channel_count; ++i) {
    channels.push_back(i);
  }
  return channels;
}

// Encodes one synthetic tick of `channel_count` double samples; channels at
// `i % change_stride == 0` change every tick and name the tick in their value.
inline std::vector<std::uint64_t> MakeTickValues(
    std::uint32_t channel_count, std::uint64_t tick,
    std::uint32_t change_stride = 1) {
  constexpr std::uint64_t kTickScale = 1000;
  std::vector<std::uint64_t> values;
  values.reserve(channel_count);
  for (std::uint32_t i = 0; i < channel_count; ++i) {
    const double sample = static_cast<double>(
        (change_stride == 1 || i % change_stride == 0) ? tick * kTickScale + i
                                                       : i);
    values.push_back(talos::telemetry::RawFromDouble(sample));
  }
  return values;
}

inline std::vector<std::string> DictionaryPages(
    const std::vector<talos::telemetry::ChannelDef>& dictionary,
    std::uint64_t stream = kStream, std::uint32_t id = kDictionaryId) {
  std::vector<std::string> pages;
  flatbuffers::FlatBufferBuilder builder;
  talos::telemetry::EncodeDictionaryPages(
      builder,
      talos::telemetry::PageHeader{
          stream, 0, 1, id, static_cast<std::uint32_t>(dictionary.size())},
      dictionary, [&](std::span<const std::uint8_t> page) {
        pages.emplace_back(reinterpret_cast<const char*>(page.data()),
                           page.size());
      });
  return pages;
}

// One producer tick (a keyframe) carrying `channels`/`values`.
inline std::vector<std::string> TickPages(
    std::uint32_t channel_count, std::uint64_t sequence,
    const std::vector<std::uint32_t>& channels,
    const std::vector<std::uint64_t>& values,
    double yaw_rad = kDefaultChassisYawRad, std::uint64_t stream = kStream,
    std::uint32_t id = kDictionaryId) {
  std::vector<std::string> pages;
  flatbuffers::FlatBufferBuilder builder;
  const Talos::Telemetry::Pose chassis{
      kDefaultChassisXM, kDefaultChassisYM, 0, 0, 0, yaw_rad};
  EXPECT_TRUE(talos::telemetry::EncodeValuePages(
      builder,
      talos::telemetry::PageHeader{
          stream, sequence, kBaseTimestampNs + sequence, id, channel_count},
      chassis, true, channels, values, {},
      [&](std::span<const std::uint8_t> page,
          const talos::telemetry::PageSpan&) {
        pages.emplace_back(reinterpret_cast<const char*>(page.data()),
                           page.size());
      }));
  return pages;
}

inline std::vector<std::string> SmallTick(
    double velocity_mps, std::uint64_t inhibit,
    double yaw_rad = kDefaultChassisYawRad) {
  return TickPages(kSmallChannelCount, kSmallTickSequence, {0, 1, 2, 3},
                   {talos::telemetry::RawFromDouble(velocity_mps), inhibit, 1,
                    kBeyondDouble},
                   yaw_rad);
}

inline bool IngestAll(TelemetryState& state,
                      const std::vector<std::string>& pages,
                      std::int64_t now_ns = 0) {
  for (const std::string& page : pages) {
    if (!IngestTelemetry(state, page, now_ns)) return false;
  }
  return true;
}

inline TelemetryState SmallState(double velocity_mps = 0.75,
                                 std::uint64_t inhibit = 1) {
  TelemetryState state;
  EXPECT_TRUE(IngestAll(state, DictionaryPages(SmallDictionary())));
  EXPECT_TRUE(IngestAll(state, SmallTick(velocity_mps, inhibit), kSecNs));
  return state;
}

// A client as Studio decodes it: dictionary pages, then value pages applied
// in order; a keyframe's first page starts from every channel absent, and an
// update is complete (a Studio snapshot) at its last page.
struct Mirror {
  std::size_t dictionary_pages{0};
  bool has_values{false};
  std::uint64_t sequence_id{0};
  std::vector<std::uint64_t> values;
  std::vector<std::uint8_t> present;
  std::size_t updates{0};
  std::size_t pages{0};

  void Apply(std::string_view bytes) {
    ++pages;
    const auto* frame = Talos::Telemetry::GetSizePrefixedFrame(bytes.data());
    if (frame->dictionary() != nullptr) {
      ++dictionary_pages;
      return;
    }
    values.resize(frame->channel_count());
    present.resize(frame->channel_count());
    if (frame->keyframe() && frame->page() == 0) {
      std::fill(present.begin(), present.end(), 0);
      has_values = true;
    }
    if (frame->channels() != nullptr) {
      for (std::size_t i = 0; i < frame->channels()->size(); ++i) {
        values[frame->channels()->Get(i)] = frame->values()->Get(i);
        present[frame->channels()->Get(i)] = 1;
      }
    }
    if (frame->absent() != nullptr) {
      for (const std::uint32_t channel : *frame->absent()) present[channel] = 0;
    }
    if (frame->page() + 1 == frame->page_count()) {
      sequence_id = frame->sequence_id();
      ++updates;
    }
  }

  bool Equals(const TelemetryState& state) const {
    if (!has_values || present != state.present) return false;
    for (std::size_t i = 0; i < present.size(); ++i) {
      if (present[i] != 0 && values[i] != state.values[i]) return false;
    }
    return true;
  }
};

// The decoded value pages one client was sent.
inline std::vector<const Talos::Telemetry::Frame*> ValuePagesOf(
    const std::vector<std::string>& sent) {
  std::vector<const Talos::Telemetry::Frame*> pages;
  for (const std::string& page : sent) {
    const auto* frame = Talos::Telemetry::GetSizePrefixedFrame(page.data());
    if (frame->dictionary() == nullptr) pages.push_back(frame);
  }
  return pages;
}

// A registry of `nodes` nodes with eight sources each, its counters as of
// `refresh`, and every node's pid as of `restarts`.
inline SystemGraphInput Registry(int nodes, std::uint64_t refresh,
                                 std::uint64_t restarts) {
  constexpr std::size_t kNodeCapacity = 64;
  constexpr std::size_t kSourceCapacity = 64;
  constexpr std::int64_t kBaseWallNs = 1'700'000'000'000'000'000;
  constexpr std::uint64_t kBasePid = 1000;
  constexpr std::uint64_t kRestartPidStride = 100;
  constexpr std::uint64_t kDispatchesPerRefresh = 25;
  constexpr std::uint16_t kSourcesPerNode = 8;
  constexpr std::uint32_t kSourceMessageBytes = 64;
  constexpr std::uint32_t kSourceAlignmentBytes = 8;
  constexpr std::int64_t kBaseLatencyNs = 1000;
  constexpr std::uint64_t kLatencyJitterMod = 7;

  SystemGraphInput input;
  input.registry_available = true;
  input.node_capacity = kNodeCapacity;
  input.source_capacity = kSourceCapacity;
  input.wall_ns =
      kBaseWallNs + static_cast<std::int64_t>(refresh) * kRefreshPeriodNs;
  input.monotonic_ns = static_cast<std::int64_t>(refresh) * kRefreshPeriodNs;
  input.bridge = {.topic = "/talos/telemetry", .clients = 1};
  for (int n = 0; n < nodes; ++n) {
    introspect::NodeSnapshot node;
    node.name = "node_" + std::to_string(n);
    node.target = "//robot/node_" + std::to_string(n) + ":node";
    node.pid =
        kBasePid + static_cast<std::uint64_t>(n) + restarts * kRestartPidStride;
    node.alive = true;
    node.heartbeat_monotonic_ns = input.monotonic_ns;
    node.dispatch_count = refresh * kDispatchesPerRefresh;
    for (std::uint16_t i = 0; i < kSourcesPerNode; ++i) {
      node.sources.push_back(
          {.id = i,
           .kind =
               i == 0 ? event::SourceKind::SENDER : event::SourceKind::WATCHER,
           .name = "/node_" + std::to_string((n + i) % nodes) + "/state",
           .message_bytes = kSourceMessageBytes,
           .alignment = kSourceAlignmentBytes,
           .events = refresh * kDispatchesPerRefresh + i,
           .sequence = refresh * kDispatchesPerRefresh,
           .last_monotonic_ns = input.monotonic_ns,
           .last_latency_ns =
               kBaseLatencyNs +
               static_cast<std::int64_t>(refresh % kLatencyJitterMod)});
    }
    input.nodes.push_back(std::move(node));
  }
  return input;
}

inline std::string_view Between(std::string_view text, std::string_view open,
                                std::string_view close) {
  const std::size_t begin = text.find(open);
  if (begin == std::string_view::npos) return {};
  const std::size_t from = begin + open.size();
  return text.substr(from, text.find(close, from) - from);
}

}  // namespace studio::telemetry_test

#endif  // STUDIO_BRIDGE_TESTS_TELEMETRY_TEST_SUPPORT_H_
