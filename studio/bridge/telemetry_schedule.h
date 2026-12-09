#pragma once

/*
 * Egress budgeting, programmer client rotation, shared-bucket reservation,
 * and wake/deadline scheduling for the Studio bridge (REQ-OPS-23, REQ-OPS-30,
 * REQ-OPS-36; docs/DATA_FLOW.md#telemetry-studio-and-the-radio-boundary).
 */

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

#include "studio/bridge/system.h"
#include "talOS/telemetry/wire.h"

namespace studio {

// Which feed on a programmer client is requesting egress bytes (aliased as
// ClientFeeds::Feed). kPieces is sent only while PiecesMayGo() and never
// takes the shared reservation.
enum class ClientFeedKind { kGraph, kTelemetry, kThrottledTelemetry, kPieces };

// The WebSocket egress token bucket: every send to a client is charged, with
// conservative framing overhead, against the client's own bucket and, for a
// programmer client, a shared one; kBytesPerSecond is the bridge's total,
// of which drive clients' budgets are reserved first (BridgeEgress in
// drive.h; docs/DATA_FLOW.md#telemetry-studio-and-the-radio-boundary).
struct EgressBudget {
  static constexpr double kBytesPerSecond = 160000;
  static constexpr double kBurstBytes =
      talos::telemetry_wire::kClientBurstBytes;
  // WebSocket framing is charged too, conservatively: a 2-byte header below
  // 126 payload bytes, otherwise the largest header.
  static constexpr std::size_t kShortFrameLimitBytes = 126;
  static constexpr std::size_t kMaxHeaderBytes =
      talos::telemetry_wire::kMaxWebSocketHeaderBytes;
  static constexpr std::size_t framed(std::size_t bytes) {
    return bytes + (bytes < kShortFrameLimitBytes ? 2 : kMaxHeaderBytes);
  }
  // The largest payload a client can ever afford in one send.
  static constexpr std::size_t kMaxPayloadBytes =
      talos::telemetry_wire::kClientBurstBytes - kMaxHeaderBytes;

  double tokens = kBurstBytes;
  std::int64_t updated_ns = 0;
  bool started = false;

  // Refills at `rate` B/s up to the burst; true when `bytes` fit now.
  bool available(std::size_t bytes, double rate, std::int64_t now_ns);
  void spend(std::size_t bytes) { tokens -= static_cast<double>(bytes); }
  // How long after the last available() `bytes` fit, refilling at `rate`;
  // 0 when they fit now, kNeverNs when they exceed the burst.
  std::int64_t wait_ns(std::size_t bytes, double rate) const;
};

static_assert(EgressBudget::framed(EgressBudget::kMaxPayloadBytes) <=
                      talos::telemetry_wire::kClientBurstBytes &&
                  EgressBudget::framed(EgressBudget::kMaxPayloadBytes + 1) >
                      talos::telemetry_wire::kClientBurstBytes,
              "kMaxPayloadBytes is the largest payload the burst affords");

// The kernel send buffer the bridge sets on each client (SO_SNDBUF). Sized as
// what the client's share sends in kSeconds, clamped up to kMinBytes so a
// client on a small share is not held on every update.
struct ClientSendBuffer {
  static constexpr double kSeconds = 0.25;
  static constexpr int kMinBytes = 16 * 1024;
  static int Bytes(double share_bytes_per_second);
};

// The order in which the bridge offers its clients sends, and the one place
// that offers them. Each pass starts just after the last client sent
// anything, so of the clients able to take a send, none is sent to twice
// before every other one has been sent to once.
template <class Client>
class ClientRotation {
 public:
  void Add(Client client) { clients_.push_back(client); }
  // The client owed the next turn keeps it when one ahead of it leaves.
  void Remove(Client client) {
    const auto found = std::find(clients_.begin(), clients_.end(), client);
    if (found == clients_.end()) return;
    const auto index = static_cast<std::size_t>(found - clients_.begin());
    clients_.erase(found);
    if (index < next_) --next_;
    if (next_ >= clients_.size()) next_ = 0;
  }

  // Advances the rotation so `client` is last in the next pass, as if it had
  // just been sent to during Pass().
  void AdvancePast(Client client) {
    const auto found = std::find(clients_.begin(), clients_.end(), client);
    if (found == clients_.end()) return;
    const auto index = static_cast<std::size_t>(found - clients_.begin());
    next_ = (index + 1) % clients_.size();
  }

  // Offers every client a send, starting with the one owed the next turn;
  // `send(client)` returns whether it sent that client anything.
  template <class Send>
  void Pass(Send&& send) {
    const std::size_t count = clients_.size();
    if (count == 0) return;
    const std::size_t first = next_ % count;
    for (std::size_t i = 0; i < count; ++i) {
      const std::size_t index = (first + i) % count;
      if (send(clients_[index])) next_ = (index + 1) % count;
    }
  }

  // A client's output drained, so it can take a send again: a pass, in
  // which it is offered its turn behind any client owed one before it.
  template <class Send>
  void Drained(Client /*drained*/, Send&& send) {
    Pass(std::forward<Send>(send));
  }

  const std::vector<Client>& clients() const { return clients_; }

 private:
  std::vector<Client> clients_;
  std::size_t next_ = 0;
};

// How long a programmer client whose next message fits its own bucket and the
// burst may wait specifically for the shared egress bucket before the bridge
// reserves the shared bucket for it (REQ-OPS-23;
// docs/DATA_FLOW.md#telemetry-studio-and-the-radio-boundary). 500 ms matches
// GraphFeed::kUpdateNs, sits below GraphFeed::kNoticeNs (750 ms) and Studio's
// 1 s staleness threshold, and keeps normal small-update rotation untouched.
inline constexpr std::int64_t kSharedReserveDelayNs = 500'000'000;

// Bounds how long a programmer client's waiting large message (graph,
// dictionary page or keyframe, up to EgressBudget::kBurstBytes) can be passed
// over while other clients or its own smaller feed spend the shared egress
// bucket (REQ-OPS-23).
//
// Bound for one waiting client of framed size G <= kBurstBytes at shared rate
// R: kDelayNs + G / R (independent of client count). For k simultaneously
// waiting clients (served FIFO by wait start, tie-broken by rotation order):
// kDelayNs + sum(G_i) / R <= kDelayNs + k * G / R.
template <class Client>
class SharedReservation {
 public:
  static constexpr std::int64_t kDelayNs = kSharedReserveDelayNs;

  // Drops tracking for a disconnected client and releases any reservation it
  // held so other clients are never stalled.
  void Remove(Client client) {
    EraseWaiting(client);
    if (reserved_.has_value() && *reserved_ == client) ClearReservation();
  }

  // Runs one pass over programmer clients, offering any reserved (or
  // promoted) client first while holding back other programmer sends until it
  // sends or clears.
  template <class Pump>
  void Pass(ClientRotation<Client>& rotation, std::int64_t now_ns,
            Pump&& pump) {
    if (!reserved_.has_value()) Promote(now_ns);
    std::optional<Client> skipped;
    if (reserved_.has_value()) {
      const Client holder = *reserved_;
      const bool sent = PumpOne(holder, now_ns, pump);
      if (sent) rotation.AdvancePast(holder);
      if (reserved_.has_value()) return;
      skipped = holder;
    }
    rotation.Pass([&](Client client) {
      if (skipped.has_value() && *skipped == client) return false;
      return PumpOne(client, now_ns, pump);
    });
    if (!reserved_.has_value()) Promote(now_ns);
  }

  // Whether `client` may attempt a send of `framed_bytes` now. Denies other
  // clients while a reservation is active, denies the reserved client's
  // smaller feed after its primary send blocked, and pre-reservation denies a
  // smaller send that would dip `own` below the waiting message.
  bool MaySpend(Client client, std::size_t framed_bytes, EgressBudget& own,
                double own_rate, std::int64_t now_ns) const {
    if (reserved_.has_value()) {
      if (*reserved_ != client) return false;
      return !current_blocked_;
    }
    if (in_client_ && current_client_ == client && current_blocked_) {
      const auto limit = static_cast<std::size_t>(EgressBudget::kBurstBytes);
      if (framed_bytes > limit ||
          current_blocked_bytes_ > limit - framed_bytes) {
        return false;
      }
      return own.available(current_blocked_bytes_ + framed_bytes, own_rate,
                           now_ns);
    }
    return true;
  }

  // Records that `client` was blocked specifically by the shared bucket on a
  // send of `framed_bytes` from `feed`. Messages over kBurstBytes, throttled
  // telemetry, and game pieces never reserve the bucket.
  void BlockedOnShared(Client client, std::size_t framed_bytes,
                       ClientFeedKind feed) {
    if (feed == ClientFeedKind::kThrottledTelemetry ||
        feed == ClientFeedKind::kPieces) {
      return;
    }
    if (static_cast<double>(framed_bytes) > EgressBudget::kBurstBytes) return;
    if (!in_client_ || current_client_ != client || current_blocked_) return;
    current_blocked_ = true;
    current_blocked_bytes_ = framed_bytes;
    current_blocked_feed_ = feed;
  }

  // Called when `client` completes a send. A reserved client's send fulfills
  // its reservation and clears its wait entry.
  void OnSend(Client client) {
    if (reserved_.has_value() && *reserved_ == client) {
      ClearReservation();
      EraseWaiting(client);
    }
  }

  // True when `client` is waiting on or reserved for a telemetry send, so
  // ClientFeeds pumps telemetry before a small graph update.
  bool PreferTelemetry(Client client) const {
    if (reserved_.has_value() && *reserved_ == client) {
      return reserved_feed_ == ClientFeedKind::kTelemetry;
    }
    for (const Entry& entry : waiting_) {
      if (entry.client == client) {
        return entry.feed == ClientFeedKind::kTelemetry;
      }
    }
    return false;
  }

  // Earliest instant a waiting client reaches kDelayNs and triggers a
  // reservation (kNeverNs while reserved or when nobody is waiting).
  std::int64_t NextDueNs() const {
    if (reserved_.has_value() || waiting_.empty()) return kNeverNs;
    std::int64_t earliest = kNeverNs;
    for (const Entry& entry : waiting_) {
      earliest = std::min(earliest, entry.since_ns);
    }
    return earliest + kDelayNs;
  }

  std::optional<Client> reserved() const { return reserved_; }
  std::size_t reserved_bytes() const { return reserved_bytes_; }

 private:
  struct Entry {
    Client client{};
    std::int64_t since_ns{0};
    std::size_t bytes{0};
    ClientFeedKind feed{ClientFeedKind::kGraph};
  };

  void ClearReservation() {
    reserved_.reset();
    reserved_bytes_ = 0;
    reserved_feed_ = ClientFeedKind::kGraph;
  }

  void EraseWaiting(Client client) {
    waiting_.erase(std::remove_if(waiting_.begin(), waiting_.end(),
                                  [&client](const Entry& e) {
                                    return e.client == client;
                                  }),
                   waiting_.end());
  }

  template <class Pump>
  bool PumpOne(Client client, std::int64_t now_ns, Pump&& pump) {
    in_client_ = true;
    current_client_ = client;
    current_blocked_ = false;
    current_blocked_bytes_ = 0;
    current_blocked_feed_ = ClientFeedKind::kGraph;
    const bool sent = pump(client);
    in_client_ = false;
    if (current_blocked_) {
      RecordWait(client, now_ns, current_blocked_bytes_, current_blocked_feed_);
      if (reserved_.has_value() && *reserved_ == client) {
        reserved_bytes_ = current_blocked_bytes_;
        reserved_feed_ = current_blocked_feed_;
      }
    } else {
      EraseWaiting(client);
      if (reserved_.has_value() && *reserved_ == client) ClearReservation();
    }
    return sent;
  }

  void RecordWait(Client client, std::int64_t now_ns, std::size_t bytes,
                  ClientFeedKind feed) {
    for (Entry& entry : waiting_) {
      if (entry.client == client) {
        entry.bytes = bytes;
        entry.feed = feed;
        return;
      }
    }
    waiting_.push_back({client, now_ns, bytes, feed});
  }

  void Promote(std::int64_t now_ns) {
    const Entry* best = nullptr;
    for (const Entry& entry : waiting_) {
      if (now_ns - entry.since_ns < kDelayNs) continue;
      if (best == nullptr || entry.since_ns < best->since_ns) best = &entry;
    }
    if (best == nullptr) return;
    reserved_ = best->client;
    reserved_bytes_ = best->bytes;
    reserved_feed_ = best->feed;
  }

  std::vector<Entry> waiting_;
  std::optional<Client> reserved_;
  std::size_t reserved_bytes_{0};
  ClientFeedKind reserved_feed_{ClientFeedKind::kGraph};

  bool in_client_{false};
  Client current_client_{};
  bool current_blocked_{false};
  std::size_t current_blocked_bytes_{0};
  ClientFeedKind current_blocked_feed_{ClientFeedKind::kGraph};
};

// When the bridge must next run with no socket event or publication: the
// graph refresh, the segment check, the instant a send the egress budget
// deferred becomes affordable, and each client's due update or heartbeat.
struct WakeSchedule {
  // The system graph refreshes every 250 ms, by the clock: Studio marks the
  // graph stale after GRAPH_STALE_AFTER_MS (studio/src/data/freshness.ts)
  // without one.
  static constexpr std::int64_t kSystemRefreshNs = 250'000'000;
  // How soon the loop comes back when it cannot sleep on the wake channel.
  static constexpr std::int64_t kFallbackNs = 1'000'000;

  std::int64_t refreshed_ns = 0;  // the last graph refresh
  std::int64_t check_due_ns = 0;  // the next segment check
  // The earliest instant a deferred send becomes affordable this pass,
  // kNeverNs when nothing waits for budget.
  std::int64_t retry_ns = kNeverNs;

  void BeginPass() { retry_ns = kNeverNs; }
  bool RefreshDue(std::int64_t now_ns) const {
    return now_ns - refreshed_ns >= kSystemRefreshNs;
  }
  void Deferred(std::int64_t now_ns, std::int64_t wait_ns) {
    if (wait_ns != kNeverNs) retry_ns = std::min(retry_ns, now_ns + wait_ns);
  }

  template <class ForEachFeeds>
  std::int64_t NextWakeNs(std::int64_t now_ns, bool polling,
                          const SystemGraphDocument& document,
                          ForEachFeeds&& for_each_feeds) const {
    if (polling) return now_ns + kFallbackNs;
    std::int64_t next = refreshed_ns + kSystemRefreshNs;
    const auto consider = [&next, now_ns](std::int64_t due_ns) {
      if (due_ns > now_ns && due_ns < next) next = due_ns;
    };
    consider(check_due_ns);
    consider(retry_ns);
    for_each_feeds([&](const auto& feeds) {
      if constexpr (requires { feeds.NextDueNs(document); }) {
        consider(feeds.NextDueNs(document));
      } else {
        consider(feeds.NextDueNs());
      }
    });
    return std::max(next, now_ns + 1);
  }
};

// Tracks the one-shot OS deadline timer (us_timer_set with repeat == 0) so
// an early wake (clock slack or timer coalescing firing before due_ns) never
// leaves the event loop permanently disarmed (REQ-OPS-23, REQ-OPS-30,
// REQ-OPS-36).
struct DeadlineTimer {
  std::int64_t due_ns{0};

  void OnFired() { due_ns = 0; }
  std::optional<int> ArmMs(std::int64_t now_ns, std::int64_t next_ns);
};

}  // namespace studio
