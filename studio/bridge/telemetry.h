#pragma once

/*
 * The bridge's side of the telemetry feed (talOS/telemetry/README.md):
 *
 * - IngestTelemetry assembles the producer's v3 pages into the latest
 *   complete tick and its dictionary.
 * - ClientFeed sends one WebSocket client whatever brings it to that tick:
 *   the dictionary, a keyframe when it joins, and after that only the
 *   channels whose value changed, at their exact current value. A send the
 *   egress budget cannot afford is not dropped but deferred: the client's
 *   next update carries every change since what it last received, so it never
 *   shows a stale value as current, only skips intermediate samples. Alert
 *   channels (ChannelInfo.alert != None) that rise to active and clear
 *   between ticks sent to a client are never coalesced away: the client is
 *   sent an intermediate activation update before the tick that clears them.
 * - TelemetryJson / ChannelsJson are the self-describing JSON views. Same
 *   rule as system.h: uint64 header fields leave as decimal strings, and an
 *   integer channel value past 2^53 leaves as a decimal string, because a
 *   JSON number is a double. An absent sample leaves as null.
 */

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "studio/bridge/json_format.h"
#include "studio/bridge/system.h"
#include "studio/bridge/telemetry_schedule.h"
#include "talOS/telemetry/frames.h"
#include "talOS/telemetry/telemetry_generated.h"

namespace studio {

// Upper bound on total buffered bytes across an in-progress multi-page
// dictionary (REQ-CONTRACT-28). At 16 KiB per slot, this allows 256 full
// dictionary pages (far above any robot's 2048-channel dictionary) while
// preventing unbounded buffering from malformed or adversarial multi-page
// streams.
inline constexpr std::size_t kMaxPendingDictionaryBytes = std::size_t{4} << 20;

struct TelemetryChannelInfo {
  std::string name;
  std::string unit;
  std::vector<std::string> labels;  // non-empty: enum channel
  ChannelKind kind{Talos::Telemetry::ChannelKind_Double};
  // Not None: a Bool alert channel of that level (talOS/NAMING.md).
  AlertLevel alert{Talos::Telemetry::AlertLevel_None};
  bool operator==(const TelemetryChannelInfo&) const = default;
};

struct TelemetryPose {
  double x{0}, y{0}, z{0}, roll{0}, pitch{0}, yaw{0};
  bool operator==(const TelemetryPose&) const = default;
};

// The bridge's decoded view of the feed: the latest complete dictionary (and
// its pages as received, to hand a client) and the latest complete tick.
struct TelemetryState {
  bool has_dictionary{false};
  std::vector<TelemetryChannelInfo> dictionary;
  std::uint32_t dictionary_id{0};
  std::uint64_t stream_id{0};
  std::vector<std::string> dictionary_pages;  // size-prefixed, as received

  bool has_frame{false};
  std::uint64_t sequence_id{0};
  std::uint64_t timestamp_ns{0};
  TelemetryPose chassis{};
  // Per channel: the raw 64-bit sample, read per its kind, and whether there
  // is one this tick.
  std::vector<std::uint64_t> values;
  std::vector<std::uint8_t> present;
  // Monotonic, so age_ms cannot be hidden or inflated by a wall-clock step.
  std::int64_t received_monotonic_ns{0};

  // Ticks whose pages did not all arrive (the reader was lapped mid-tick):
  // never applied, so no channel mixes two ticks.
  std::uint64_t incomplete_ticks{0};

  // For each alert channel (dictionary[channel].alert != AlertLevel_None),
  // the latest complete tick in which it was active (present and nonzero), so
  // ClientFeed never coalesces away a rise-and-clear activation between two
  // ticks it sends a client (REQ-OPS-37).
  struct AlertActivation {
    std::uint32_t channel{0};
    bool seen{false};
    std::uint64_t sequence_id{0};
    std::uint64_t timestamp_ns{0};
  };
  std::vector<AlertActivation> alerts;

  // Assembly of the dictionary and the tick in progress.
  struct {
    std::uint64_t stream_id{0};
    std::uint32_t dictionary_id{0};
    std::uint32_t page_count{0};
    std::uint32_t expected_channels{0};
    std::uint32_t received_channels{0};
    std::size_t bytes{0};
    std::vector<std::string> pages;
  } pending_dictionary;
  struct {
    bool active{false};
    std::uint64_t sequence_id{0};
    std::uint64_t timestamp_ns{0};
    bool keyframe{false};
    std::uint32_t page_count{0};
    std::uint32_t next_page{0};
    std::vector<std::uint64_t> values;
    std::vector<std::uint8_t> present;
  } pending_tick;
};

// Ingests one size-prefixed v3 page (as telemetry_wire::payload returns it).
// Returns false for invalid pages or undecodable dictionaries; such bytes
// never change the cached dictionary or latest tick.
bool IngestTelemetry(TelemetryState& state, std::string_view payload,
                     std::int64_t monotonic_ns);

// What one client has been sent, so its next update carries only what
// changed. A driver dashboard client (DriveFeed) narrows it with a channel
// mask and LimitUpdates (REQ-OPS-35).
class ClientFeed {
 public:
  static constexpr std::int64_t kHeartbeatNs =
      talos::telemetry_wire::kHeartbeatIntervalNs;

  // Updates carrying a change go at most once per `interval_ns`; 0 sends each
  // as soon as the budget affords it. Heartbeats are not limited by it.
  void LimitUpdates(std::int64_t interval_ns) {
    min_update_interval_ns_ = interval_ns;
  }

  // Refreshes present masked alert channels (ChannelInfo.alert != None) at
  // least once per `interval_ns` even when unchanged; 0 disables periodic
  // alert refreshes (change-only). Alert transitions still transmit
  // immediately on the next allowed update.
  void SetAlertRefreshInterval(std::int64_t interval_ns) {
    alert_refresh_interval_ns_ = interval_ns;
  }

  // `afford(framed_bytes)` says whether a batch may be sent now; `send(page)`
  // sends one page and returns false if it was not sent. `mask`, when given,
  // selects dictionary channels to send.
  template <class Afford, class Send>
  void Pump(const TelemetryState& state, std::int64_t now_ns, Afford&& afford,
            Send&& send, const std::vector<std::uint8_t>* mask = nullptr) {
    auto call_afford = [&afford](std::size_t bytes) -> bool {
      return afford(bytes);
    };
    auto call_send = [&send](std::string_view page) -> bool {
      return send(page);
    };
    PumpImpl(
        state, now_ns, &call_afford,
        [](void* ctx, std::size_t bytes) -> bool {
          return (*static_cast<decltype(call_afford)*>(ctx))(bytes);
        },
        &call_send,
        [](void* ctx, std::string_view page) -> bool {
          return (*static_cast<decltype(call_send)*>(ctx))(page);
        },
        mask);
  }

  std::int64_t NextDueNs() const;
  bool holds_tick() const { return has_values_; }
  bool Settled(const TelemetryState& state) const;
  bool current(const TelemetryState& state,
               const std::vector<std::uint8_t>* mask = nullptr) const;

 private:
  static constexpr std::size_t kInitialBuilderBytes = 2048;

  using AffordFn = bool (*)(void*, std::size_t);
  using SendFn = bool (*)(void*, std::string_view);

  void PumpImpl(const TelemetryState& state, std::int64_t now_ns,
                void* afford_ctx, AffordFn afford, void* send_ctx, SendFn send,
                const std::vector<std::uint8_t>* mask);
  bool PulseFits(const TelemetryState& state) const;
  bool MissedPulse(const TelemetryState& state,
                   const TelemetryState::AlertActivation& alert,
                   const std::vector<std::uint8_t>* mask) const;
  bool HasPendingAlertPulse(const TelemetryState& state,
                            const std::vector<std::uint8_t>* mask) const;
  bool CollectAlertPulse(const TelemetryState& state,
                         const std::vector<std::uint8_t>* mask,
                         std::uint64_t& pulse_seq, std::uint64_t& pulse_ts);
  void Resync(std::size_t count);
  void Apply(const talos::telemetry::PageSpan& span, bool starts_keyframe);

  bool known_{false};
  std::uint64_t stream_id_{0};
  std::uint32_t dictionary_id_{0};
  std::size_t dictionary_pages_sent_{0};
  bool has_values_{false};
  std::uint64_t sequence_id_{0};
  std::uint64_t timestamp_ns_{0};
  std::vector<std::uint64_t> values_;
  std::vector<std::uint8_t> present_;
  TelemetryPose chassis_{};
  std::int64_t last_send_ns_{0};
  std::int64_t min_update_interval_ns_{0};
  std::int64_t alert_refresh_interval_ns_{0};
  bool has_alert_refresh_{false};
  std::int64_t last_alert_refresh_ns_{0};
  bool has_masked_alerts_{false};
  bool updated_{false};
  std::int64_t last_update_ns_{0};
  bool held_{false};

  // Scratch, reused per update.
  std::vector<std::uint32_t> channels_;
  std::vector<std::uint64_t> raw_;
  std::vector<std::uint32_t> absent_;
  std::vector<std::string> pages_;
  std::vector<talos::telemetry::PageSpan> spans_;
  flatbuffers::FlatBufferBuilder builder_{kInitialBuilderBytes};
};

// One WebSocket client's two feeds under one budget. The system graph goes
// first (reserving kGraphShare of refill while waiting, throttling telemetry
// to at most one update per kHoldNs) unless `telemetry_first` prioritizes a
// waiting telemetry send.
struct ClientFeeds {
  using Feed = ClientFeedKind;

  static constexpr std::int64_t kHoldNs = 250'000'000;
  static constexpr double kGraphShare = 0.5;

  GraphFeed graph;
  ClientFeed telemetry;

  // `afford` takes `(framed_bytes, Feed, own_room)`, `(framed_bytes, Feed)`,
  // or `(framed_bytes)`.
  template <class Afford, class SendText, class SendBinary>
  void Pump(const SystemGraphDocument& document, const TelemetryState& state,
            std::int64_t now_ns, double rate, Afford&& afford,
            SendText&& send_text, SendBinary&& send_binary,
            bool telemetry_first = false, std::size_t pieces_room = 0) {
    auto call_afford = [&afford](std::size_t bytes, Feed feed,
                                 std::size_t own_room) -> bool {
      if constexpr (requires { afford(bytes, feed, own_room); }) {
        return afford(bytes, feed, own_room);
      } else if constexpr (requires { afford(bytes, feed); }) {
        return afford(bytes + own_room, feed);
      } else {
        return afford(bytes + own_room);
      }
    };
    auto call_text = [&send_text](std::string_view text) -> bool {
      return send_text(text);
    };
    auto call_binary = [&send_binary](std::string_view page) -> bool {
      return send_binary(page);
    };
    PumpImpl(
        document, state, now_ns, rate, &call_afford,
        [](void* ctx, std::size_t bytes, Feed feed,
           std::size_t own_room) -> bool {
          return (*static_cast<decltype(call_afford)*>(ctx))(bytes, feed,
                                                             own_room);
        },
        &call_text,
        [](void* ctx, std::string_view text) -> bool {
          return (*static_cast<decltype(call_text)*>(ctx))(text);
        },
        &call_binary,
        [](void* ctx, std::string_view page) -> bool {
          return (*static_cast<decltype(call_binary)*>(ctx))(page);
        },
        telemetry_first, pieces_room);
  }

  bool PiecesMayGo(const TelemetryState& state) const;
  std::int64_t NextDueNs(const SystemGraphDocument& document) const;

 private:
  using AffordFn = bool (*)(void*, std::size_t, Feed, std::size_t);
  using SendFn = bool (*)(void*, std::string_view);

  void PumpImpl(const SystemGraphDocument& document,
                const TelemetryState& state, std::int64_t now_ns, double rate,
                void* afford_ctx, AffordFn afford, void* text_ctx,
                SendFn send_text, void* binary_ctx, SendFn send_binary,
                bool telemetry_first, std::size_t pieces_room);

  std::int64_t held_since_ns_{-1};  // when the waiting graph message began
  std::int64_t held_sent_ns_{0};    // telemetry's last send while it waits
};

void AppendPose(std::string& out, const TelemetryPose& pose);
// GET /telemetry.json. Precondition: has_dictionary && has_frame.
std::string TelemetryJson(const TelemetryState& state,
                          std::int64_t now_monotonic_ns);
// GET /channels.json. Precondition: has_dictionary.
std::string ChannelsJson(const TelemetryState& state);

}  // namespace studio
