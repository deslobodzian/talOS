#pragma once

/*
 * The driver dashboard's feed, `/drive` (REQ-OPS-35; the protocol a page is
 * written against is README.md "Driver dashboard feed"):
 *
 * - EgressPlan / BridgeEgress: the bridge's 160,000 B/s, with each drive
 *   client's budget reserved out of it before programmer clients share the
 *   rest, so no programmer client can defer a drive client's send.
 * - DriveSlots: the drive clients held, outside `max_clients`; a new one
 *   evicts the oldest. Each slot owns its client's egress bucket, so a
 *   reconnect never starts from a fresh burst.
 * - DriveMask: which dictionary channels a drive client is sent.
 * - BuildDriveSummary / DriveSummaryJson: the drive summary, what the
 *   `subsystems` widget needs that channels cannot give (a dead node raises
 *   no alert), capped at telemetry_wire::kDriveSummaryMaxBytes.
 * - DriveFeed: one drive client's telemetry (masked, at most `update_hz`
 *   updates a second) and summary (on change, at most every
 *   telemetry_wire::kDriveSummaryIntervalNs).
 */

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "studio/bridge/system.h"
#include "studio/bridge/telemetry.h"
#include "talOS/introspection/registry.h"
#include "talOS/telemetry/dashboard_layout.h"
#include "talOS/telemetry/wire.h"

namespace studio {

namespace detail {

// Guards EgressBudget::wait_ns against non-finite/non-positive rates, int64
// conversion overflow on tiny rates, and now_ns + wait_ns overflow in
// WakeSchedule::Deferred.
std::int64_t SafeWaitNs(const EgressBudget& bucket, std::size_t bytes,
                        double rate, std::int64_t now_ns);

}  // namespace detail

// The egress rates, B/s
// (docs/DATA_FLOW.md#telemetry-studio-and-the-radio-boundary). Without a
// dashboard layout nothing is reserved and programmer clients share the whole
// total, as before the drive feed existed.
struct EgressPlan {
  static constexpr double kTotalBytesPerSecond = EgressBudget::kBytesPerSecond;
  // Local loopback simulation budget (--sim only; never used on a real robot).
  static constexpr double kSimTotalBytesPerSecond = 4'000'000.0;

  double programmer_bytes_per_s{kTotalBytesPerSecond};  // the shared bucket
  double programmer_client_bytes_per_s{kTotalBytesPerSecond};
  double drive_client_bytes_per_s{0};  // each drive client's own bucket
  std::size_t drive_clients{0};        // the drive slots; 0: no /drive

  // Reserves `drive_clients * drive_budget_bytes_per_s` for drive clients and
  // divides the remainder among `max_clients` programmer clients.
  static EgressPlan Of(std::size_t max_clients, std::uint32_t drive_clients,
                       std::uint32_t drive_budget_bytes_per_s,
                       double total_bytes_per_s = kTotalBytesPerSecond);
  // kSimTotalBytesPerSecond for --sim; 160,000 B/s FRC radio cap otherwise.
  static EgressPlan ForMode(bool simulation, std::size_t max_clients,
                            std::uint32_t drive_clients,
                            std::uint32_t drive_budget_bytes_per_s);
};

// Every send's budget: a programmer client's is charged to its own bucket
// and to the shared one, a drive client's to its slot's bucket only
// (DriveSlots::Budget).
class BridgeEgress {
 public:
  explicit BridgeEgress(EgressPlan plan = {}) : plan_{plan} {}

  const EgressPlan& plan() const { return plan_; }

  // Whether `framed_bytes` fit now, spending nothing. Sets `wait_ns` when
  // unaffordable (largest wait across charged buckets; kNeverNs: never).
  bool Affordable(EgressBudget& own, bool drive, std::size_t framed_bytes,
                  std::int64_t now_ns, std::int64_t& wait_ns);

  // Charges a send Affordable allowed.
  void Spend(EgressBudget& own, bool drive, std::size_t framed_bytes);

 private:
  EgressPlan plan_;
  EgressBudget shared_;
};

// Whether a programmer client may send `framed_bytes` now, spending nothing:
// the shared reservation allows it, its own bucket holds `framed_bytes` plus
// `own_room`, the shared bucket holds `framed_bytes`, and nothing is buffered.
template <class Client>
bool AffordProgrammerSend(SharedReservation<Client>& reservation,
                          BridgeEgress& egress, WakeSchedule& schedule,
                          Client client, EgressBudget& own,
                          std::size_t framed_bytes, std::size_t own_room,
                          ClientFeeds::Feed feed, std::int64_t now_ns,
                          bool buffered, std::uint64_t& held) {
  const double rate = egress.plan().programmer_client_bytes_per_s;
  if (!std::isfinite(rate) || rate <= 0.0) return false;
  if (!reservation.MaySpend(client, framed_bytes, own, rate, now_ns)) {
    return false;
  }
  if (own_room != 0) {
    if (own_room > std::numeric_limits<std::size_t>::max() - framed_bytes) {
      return false;
    }
    const std::size_t needed = framed_bytes + own_room;
    if (!own.available(needed, rate, now_ns)) {
      schedule.Deferred(now_ns, detail::SafeWaitNs(own, needed, rate, now_ns));
      return false;
    }
  }
  const bool fits_own = own.available(framed_bytes, rate, now_ns);
  std::int64_t wait_ns = 0;
  if (!egress.Affordable(own, false, framed_bytes, now_ns, wait_ns)) {
    schedule.Deferred(now_ns, wait_ns);
    if (fits_own && !buffered && wait_ns != kNeverNs) {
      reservation.BlockedOnShared(client, framed_bytes, feed);
    }
    return false;
  }
  if (buffered) {
    ++held;
    return false;
  }
  return true;
}

// The close a drive client is sent when a newer one takes its slot.
inline constexpr int kDriveEvictedCloseCode = 4000;
inline constexpr std::string_view kDriveEvictedReason =
    "replaced by a newer driver dashboard";

// The drive clients held, oldest first, each in one of `capacity` slots.
// Each slot owns the egress bucket its client is charged to so reconnecting
// never mints bytes (REQ-OPS-35).
template <class Client>
class DriveSlots {
 public:
  static constexpr std::size_t kNoSlot = static_cast<std::size_t>(-1);

  struct Admission {
    std::size_t slot{kNoSlot};      // the slot the client now holds
    std::optional<Client> evicted;  // the oldest, which lost that slot
  };

  explicit DriveSlots(std::size_t capacity = 0)
      : slots_(capacity), budgets_(capacity) {}

  Admission Admit(Client client) {
    if (slots_.empty()) return {kNoSlot, client};
    if (const std::size_t existing = SlotOf(client); existing != kNoSlot) {
      order_.erase(std::remove(order_.begin(), order_.end(), client),
                   order_.end());
      order_.push_back(client);
      return {existing, std::nullopt};
    }
    Admission admission;
    if (order_.size() == slots_.size()) {
      admission.evicted = order_.front();
      order_.erase(order_.begin());
      admission.slot = SlotOf(*admission.evicted);
    } else {
      admission.slot = static_cast<std::size_t>(
          std::find(slots_.begin(), slots_.end(), std::nullopt) -
          slots_.begin());
    }
    slots_[admission.slot] = client;
    order_.push_back(client);
    return admission;
  }

  void Remove(Client client) {
    const std::size_t slot = SlotOf(client);
    if (slot == kNoSlot) return;
    slots_[slot].reset();
    order_.erase(std::remove(order_.begin(), order_.end(), client),
                 order_.end());
  }

  EgressBudget* Budget(Client client) {
    const std::size_t slot = SlotOf(client);
    return slot == kNoSlot ? nullptr : &budgets_[slot];
  }

  const std::vector<Client>& clients() const { return order_; }

 private:
  std::size_t SlotOf(Client client) const {
    const auto at = std::find(slots_.begin(), slots_.end(), client);
    return at == slots_.end() ? kNoSlot
                              : static_cast<std::size_t>(at - slots_.begin());
  }

  std::vector<std::optional<Client>> slots_;
  std::vector<EgressBudget> budgets_;  // by slot
  std::vector<Client> order_;          // held, oldest first
};

// Which dictionary channels a drive client is sent, cached per dictionary.
class DriveMask {
 public:
  DriveMask() = default;
  explicit DriveMask(talos::telemetry::DriveChannels channels)
      : channels_{std::move(channels)} {}

  const std::vector<std::uint8_t>& For(const TelemetryState& state);

 private:
  talos::telemetry::DriveChannels channels_;
  bool known_{false};
  std::uint64_t stream_id_{0};
  std::uint32_t dictionary_id_{0};
  std::vector<std::uint8_t> mask_;
};

// Compact per-node health fault bitmask carried on DriveSummaryNode (omitted
// from JSON when 0 so healthy nodes add 0 bytes against kDriveSummaryMaxBytes).
inline constexpr std::uint32_t kDriveHealthRecorderFailed = 1u << 0;
inline constexpr std::uint32_t kDriveHealthLogGap = 1u << 1;
inline constexpr std::uint32_t kDriveHealthLogCapped = 1u << 2;
inline constexpr std::uint32_t kDriveHealthEndpointMismatch = 1u << 3;
inline constexpr std::uint32_t kDriveHealthRealtimeRefused = 1u << 4;
inline constexpr std::uint32_t kDriveHealthDeliveryLoss = 1u << 5;
inline constexpr std::uint32_t kDriveHealthCrashLoop = 1u << 6;

// One node of the drive summary.
struct DriveSummaryNode {
  std::string name;
  bool alive{false};
  bool critical{true};
  std::uint64_t restarts{0};
  bool quarantined{false};
  std::optional<std::string> drives;
  bool outputs_held{false};
  std::uint32_t health_flags{0};
};

struct DriveSummary {
  std::string session;     // "" while no source names it
  bool supervised{false};  // restarts and quarantine come from a manifest
  bool registry{false};
  bool launch_refused{false};
  std::string refusal_reason;
  std::vector<DriveSummaryNode> nodes;
};

// Minimal valid /drive/layout.json served in refusal mode when no robot
// dashboard layout is available.
inline constexpr std::string_view kRefusalDriveLayoutJson =
    R"({"title":"Drive","columns":1,"rows":1,"update_hz":5,"alerts":false,"channels":[],"widgets":[]})";

// Builds a refusal DriveSummary from the launcher's `last_refusal.json`.
DriveSummary BuildRefusalDriveSummary(std::string_view refusal_json,
                                      std::string_view fallback_reason = {});

// The name the Studio bridge goes by in the registry and launcher manifest.
inline constexpr std::string_view kStudioBridgeNodeName = "studio_bridge";

struct DriveRosterEntry {
  std::string name;
  bool critical{true};
};

// Builds the drive summary from the launcher's manifest, live registry rows
// (`nullptr` when unreadable), and the config's roster fallback.
DriveSummary BuildDriveSummary(
    const std::vector<DriveRosterEntry>& config,
    const std::vector<talos::introspect::NodeSnapshot>* registry,
    std::string_view manifest_json);

// Serializes the drive summary message capped at `max_bytes`.
std::string DriveSummaryJson(
    const DriveSummary& summary,
    std::size_t max_bytes = talos::telemetry_wire::kDriveSummaryMaxBytes);

// One drive client's summary: sent when it differs from what the client
// holds, at most once per kIntervalNs, and never past kMaxBytes.
class DriveSummaryFeed {
 public:
  static constexpr std::int64_t kIntervalNs =
      talos::telemetry_wire::kDriveSummaryIntervalNs;
  static constexpr std::size_t kMaxBytes =
      talos::telemetry_wire::kDriveSummaryMaxBytes;

  template <class Afford, class Send>
  void Pump(std::string_view summary, std::int64_t now_ns, Afford&& afford,
            Send&& send) {
    auto call_afford = [&afford](std::size_t bytes) -> bool {
      return afford(bytes);
    };
    auto call_send = [&send](std::string_view text) -> bool {
      return send(text);
    };
    PumpImpl(
        summary, now_ns, &call_afford,
        [](void* ctx, std::size_t bytes) -> bool {
          return (*static_cast<decltype(call_afford)*>(ctx))(bytes);
        },
        &call_send,
        [](void* ctx, std::string_view text) -> bool {
          return (*static_cast<decltype(call_send)*>(ctx))(text);
        });
  }

  std::int64_t NextDueNs() const;

 private:
  using AffordFn = bool (*)(void*, std::size_t);
  using SendFn = bool (*)(void*, std::string_view);

  void PumpImpl(std::string_view summary, std::int64_t now_ns, void* afford_ctx,
                AffordFn afford, void* send_ctx, SendFn send);

  std::string held_;
  bool sent_{false};
  bool pending_{false};
  std::int64_t sent_ns_{0};
};

// One /drive client: dictionary, masked telemetry at most `update_hz` updates
// a second, summary, and pre-tick heartbeats.
class DriveFeed {
 public:
  static constexpr std::string_view kHeartbeat =
      R"({"kind":"talos.drive.heartbeat"})";

  // Shortest gap between updates carrying a change, rounded up so `update_hz`
  // is never exceeded.
  static constexpr std::int64_t UpdateIntervalNs(std::uint32_t update_hz) {
    constexpr std::int64_t kSecondNs = 1'000'000'000;
    return update_hz == 0 ? kSecondNs : (kSecondNs + update_hz - 1) / update_hz;
  }

  DriveFeed();
  void Configure(std::uint32_t update_hz);

  template <class Afford, class SendText, class SendBinary>
  void Pump(std::string_view summary, const TelemetryState& state,
            const std::vector<std::uint8_t>& mask, std::int64_t now_ns,
            Afford&& afford, SendText&& send_text, SendBinary&& send_binary) {
    auto call_afford = [&afford](std::size_t bytes) -> bool {
      return afford(bytes);
    };
    auto call_text = [&send_text](std::string_view text) -> bool {
      return send_text(text);
    };
    auto call_binary = [&send_binary](std::string_view page) -> bool {
      return send_binary(page);
    };
    PumpImpl(
        summary, state, mask, now_ns, &call_afford,
        [](void* ctx, std::size_t bytes) -> bool {
          return (*static_cast<decltype(call_afford)*>(ctx))(bytes);
        },
        &call_text,
        [](void* ctx, std::string_view text) -> bool {
          return (*static_cast<decltype(call_text)*>(ctx))(text);
        },
        &call_binary,
        [](void* ctx, std::string_view page) -> bool {
          return (*static_cast<decltype(call_binary)*>(ctx))(page);
        });
  }

  std::int64_t NextDueNs() const;
  const ClientFeed& telemetry() const { return telemetry_; }

 private:
  using AffordFn = bool (*)(void*, std::size_t);
  using SendFn = bool (*)(void*, std::string_view);

  void PumpImpl(std::string_view summary, const TelemetryState& state,
                const std::vector<std::uint8_t>& mask, std::int64_t now_ns,
                void* afford_ctx, AffordFn afford, void* text_ctx,
                SendFn send_text, void* binary_ctx, SendFn send_binary);

  ClientFeed telemetry_;
  DriveSummaryFeed summary_;
  bool sent_{false};  // anything, and when
  std::int64_t sent_ns_{0};
};

// The heartbeat's cost against a drive budget, as README.md states it: 32 B
// of text and a 2-byte WebSocket header.
static_assert(EgressBudget::framed(DriveFeed::kHeartbeat.size()) == 34);

}  // namespace studio
