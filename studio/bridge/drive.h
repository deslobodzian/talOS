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
 *
 * Header-only, like :telemetry, so all of it is tested without a socket.
 */

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <nlohmann/json.hpp>
#include <optional>
#include <span>
#include <stdexcept>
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

// Guards EgressBudget::available against non-finite or non-positive rates,
// which would corrupt tokens or divide by zero in wait_ns.
inline bool SafeAvailable(EgressBudget& bucket, std::size_t bytes, double rate,
                          std::int64_t now_ns) {
  if (!std::isfinite(rate) || rate <= 0.0) return false;
  return bucket.available(bytes, rate, now_ns);
}

// Guards EgressBudget::wait_ns against non-finite/non-positive rates, int64
// conversion overflow on tiny rates, and now_ns + wait_ns overflow in
// WakeSchedule::Deferred.
inline std::int64_t SafeWaitNs(const EgressBudget& bucket, std::size_t bytes,
                               double rate, std::int64_t now_ns) {
  if (!std::isfinite(rate) || rate <= 0.0) return kNeverNs;
  const auto needed = static_cast<double>(bytes);
  if (needed > EgressBudget::kBurstBytes) return kNeverNs;
  if (bucket.tokens >= needed) return 0;
  const double wait = std::ceil((needed - bucket.tokens) / rate * 1e9);
  if (!std::isfinite(wait) || wait < 0.0 ||
      wait >= static_cast<double>(kNeverNs)) {
    return kNeverNs;
  }
  const auto wait_i64 =
      std::max<std::int64_t>(1, static_cast<std::int64_t>(wait));
  if (now_ns > 0 && wait_i64 > kNeverNs - now_ns) return kNeverNs;
  return wait_i64;
}

}  // namespace detail

// The egress rates, B/s
// (docs/DATA_FLOW.md#telemetry-studio-and-the-radio-boundary). Without a
// dashboard layout nothing is reserved and programmer clients share the whole
// total, as before the drive feed existed.
struct EgressPlan {
  static constexpr double kTotalBytesPerSecond = EgressBudget::kBytesPerSecond;

  double programmer_bytes_per_s{kTotalBytesPerSecond};  // the shared bucket
  double programmer_client_bytes_per_s{kTotalBytesPerSecond};
  double drive_client_bytes_per_s{0};  // each drive client's own bucket
  std::size_t drive_clients{0};        // the drive slots; 0: no /drive

  // `drive_clients` x `drive_budget_bytes_per_s` is reserved (the layout's
  // `drive_clients` and `budget_bytes_per_s`; 0 and 0 without a layout).
  // Throws std::invalid_argument when the reservation leaves programmer
  // clients nothing (the layout parser already refuses over 80,000 B/s), or
  // when drive slots are requested with a zero budget.
  static EgressPlan Of(std::size_t max_clients, std::uint32_t drive_clients,
                       std::uint32_t drive_budget_bytes_per_s) {
    const double reserved = static_cast<double>(drive_clients) *
                            static_cast<double>(drive_budget_bytes_per_s);
    if (max_clients == 0 || reserved >= kTotalBytesPerSecond) {
      throw std::invalid_argument(
          "studio_bridge: drive reservation leaves programmer clients no "
          "budget");
    }
    if (drive_clients > 0 && drive_budget_bytes_per_s == 0) {
      throw std::invalid_argument(
          "studio_bridge: drive clients require a positive budget");
    }
    EgressPlan plan;
    plan.programmer_bytes_per_s = kTotalBytesPerSecond - reserved;
    plan.programmer_client_bytes_per_s =
        plan.programmer_bytes_per_s / static_cast<double>(max_clients);
    plan.drive_client_bytes_per_s = drive_budget_bytes_per_s;
    plan.drive_clients = drive_clients;
    return plan;
  }
};

// Every send's budget: a programmer client's is charged to its own bucket
// and to the shared one, a drive client's to its slot's bucket only
// (DriveSlots::Budget). The shared
// bucket refills at the programmer share alone, so however much programmer
// clients spend, a drive client's sends wait only for its own bucket, and
// the rates add up to the total.
class BridgeEgress {
 public:
  explicit BridgeEgress(EgressPlan plan = {}) : plan_{plan} {}

  const EgressPlan& plan() const { return plan_; }

  // Whether `framed_bytes` fit now, spending nothing. When they do not,
  // `wait_ns` is how long until they will (EgressBudget::wait_ns of every
  // bucket the send is charged to, the largest; kNeverNs: never).
  bool Affordable(EgressBudget& own, bool drive, std::size_t framed_bytes,
                  std::int64_t now_ns, std::int64_t& wait_ns) {
    const double rate = drive ? plan_.drive_client_bytes_per_s
                              : plan_.programmer_client_bytes_per_s;
    const bool fits_own =
        detail::SafeAvailable(own, framed_bytes, rate, now_ns);
    wait_ns =
        fits_own ? 0 : detail::SafeWaitNs(own, framed_bytes, rate, now_ns);
    if (drive) return fits_own;
    const bool fits_shared = detail::SafeAvailable(
        shared_, framed_bytes, plan_.programmer_bytes_per_s, now_ns);
    if (!fits_shared) {
      wait_ns = std::max(
          wait_ns, detail::SafeWaitNs(shared_, framed_bytes,
                                      plan_.programmer_bytes_per_s, now_ns));
    }
    return fits_own && fits_shared;
  }

  // Charges a send Affordable allowed.
  void Spend(EgressBudget& own, bool drive, std::size_t framed_bytes) {
    own.spend(framed_bytes);
    if (!drive) shared_.spend(framed_bytes);
  }

 private:
  EgressPlan plan_;
  EgressBudget shared_;
};

// Whether a programmer client may send `framed_bytes` now, spending
// nothing: the shared reservation lets it, its own bucket holds the bytes
// and `own_room` more (the room its telemetry leaves an owed pieces message,
// ClientFeeds::Pump), the shared bucket holds the bytes, and nothing of its
// output is still `buffered`. A send short of either bucket is due again
// when both hold it (`schedule`); one short of only the shared bucket is
// recorded with the reservation at its own size, without the room, so the
// room never becomes a reservation. `held` counts sends refused for
// buffered output.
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

// The close a drive client is sent when a newer one takes its slot: a
// WebSocket close code from the application range and its reason.
inline constexpr int kDriveEvictedCloseCode = 4000;
inline constexpr std::string_view kDriveEvictedReason =
    "replaced by a newer driver dashboard";

// The drive clients held, oldest first, each in one of `capacity` slots. A
// laptop reconnecting after a Wi-Fi drop always gets in: its new connection
// evicts the oldest, which may be its own dead one that the idle timeout has
// not closed yet.
//
// Each slot owns the egress bucket its client is charged to (BridgeEgress),
// and a bucket outlives the clients that hold its slot: a connection takes
// the bucket of the slot it fills, as the evicted or departed client left
// it. So reconnecting never mints bytes, and every drive client together
// sends at most `capacity` buckets' rate and burst, however often pages
// reconnect (REQ-OPS-35).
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

  // Holds `client` as the newest, in a free slot, or else in the oldest's,
  // which is then no longer held and is returned for the caller to close.
  // Re-admitting an already-held client refreshes its recency without
  // duplicating its slot or resetting its bucket. With no slots at all,
  // `client` itself is returned and nothing is held.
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

  // Frees `client`'s slot, if it holds one; the slot's bucket stays.
  void Remove(Client client) {
    const std::size_t slot = SlotOf(client);
    if (slot == kNoSlot) return;
    slots_[slot].reset();
    order_.erase(std::remove(order_.begin(), order_.end(), client),
                 order_.end());
  }

  // The bucket `client` is charged to; nullptr when it holds no slot (it
  // was evicted), so it is sent nothing more.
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

// Which dictionary channels a drive client is sent, by the layout's
// telemetry::DriveFeedChannels: its named channels (the layout's own and the
// RoboRIO link's alert) and, with an `alerts` widget, every alert channel of
// the dictionary. A named channel the dictionary lacks is simply never sent;
// the page shows it as absent.
class DriveMask {
 public:
  DriveMask() = default;
  explicit DriveMask(talos::telemetry::DriveChannels channels)
      : channels_{std::move(channels)} {}

  // The mask for `state`'s dictionary, indexed like it: 1 for a channel the
  // client is sent. Recomputed only when the dictionary changes.
  const std::vector<std::uint8_t>& For(const TelemetryState& state) {
    if (!state.has_dictionary) {
      mask_.clear();
      known_ = false;
      return mask_;
    }
    if (known_ && stream_id_ == state.stream_id &&
        dictionary_id_ == state.dictionary_id &&
        mask_.size() == state.dictionary.size()) {
      return mask_;
    }
    mask_.assign(state.dictionary.size(), 0);
    for (std::size_t i = 0; i < state.dictionary.size(); ++i) {
      const TelemetryChannelInfo& channel = state.dictionary[i];
      mask_[i] =
          channels_.Carries(channel.name,
                            channel.alert != Talos::Telemetry::AlertLevel_None)
              ? 1
              : 0;
    }
    known_ = true;
    stream_id_ = state.stream_id;
    dictionary_id_ = state.dictionary_id;
    return mask_;
  }

 private:
  talos::telemetry::DriveChannels channels_;
  bool known_{false};
  std::uint64_t stream_id_{0};
  std::uint32_t dictionary_id_{0};
  std::vector<std::uint8_t> mask_;
};

// One node of the drive summary.
struct DriveSummaryNode {
  std::string name;
  bool alive{false};
  bool critical{true};
  std::uint64_t restarts{0};
  bool quarantined{false};
  // The target lane source its Target last selected, while it is alive;
  // nullopt when it selected none or reads no target.
  std::optional<std::string> drives;
  // True while the node is alive and its devices flush is holding back outputs
  // set with no live target (introspect::kFlagOutputsHeld; REQ-SAFE-41).
  bool outputs_held{false};
};

struct DriveSummary {
  std::string session;     // "" while no source names it
  bool supervised{false};  // restarts and quarantine come from a manifest
  // The live registry was read; when false, `alive` means unknown.
  bool registry{false};
  // Set when the launcher refused the launch in phase 1 and started the bridge
  // in refusal mode (`--refusal-file`): /drive renders LAUNCH REFUSED with
  // `refusal_reason` instead of BRIDGE LINK or stale telemetry.
  bool launch_refused{false};
  std::string refusal_reason;
  std::vector<DriveSummaryNode> nodes;
};

// Minimal valid /drive/layout.json served in refusal mode when no robot
// dashboard layout is available (e.g., a TOML parse error or early refusal),
// so /drive loads immediately with zero 404/stuck state and opens its feed.
inline constexpr std::string_view kRefusalDriveLayoutJson =
    R"({"title":"Drive","columns":1,"rows":1,"update_hz":5,"alerts":false,"channels":[],"widgets":[]})";

// Builds a refusal DriveSummary from the launcher's `last_refusal.json`
// (`{"refused":true,"reason":"...","config_path":"...","wall_ns":...}`).
// Falls back to `fallback_reason`, trimmed raw bytes, or a generic message if
// the file is unreadable or malformed so /drive always surfaces LAUNCH REFUSED.
inline DriveSummary BuildRefusalDriveSummary(
    std::string_view refusal_json, std::string_view fallback_reason = {}) {
  DriveSummary summary;
  summary.launch_refused = true;
  if (!refusal_json.empty()) {
    const nlohmann::json parsed =
        nlohmann::json::parse(refusal_json, nullptr, false);
    if (parsed.is_object() && parsed.contains("reason") &&
        parsed["reason"].is_string()) {
      summary.refusal_reason = parsed["reason"].get<std::string>();
    }
  }
  if (summary.refusal_reason.empty() && !fallback_reason.empty()) {
    summary.refusal_reason.assign(fallback_reason);
  }
  if (summary.refusal_reason.empty() && !refusal_json.empty()) {
    std::string_view trimmed = refusal_json;
    while (!trimmed.empty() &&
           (trimmed.front() == ' ' || trimmed.front() == '\t' ||
            trimmed.front() == '\r' || trimmed.front() == '\n')) {
      trimmed.remove_prefix(1);
    }
    while (!trimmed.empty() &&
           (trimmed.back() == ' ' || trimmed.back() == '\t' ||
            trimmed.back() == '\r' || trimmed.back() == '\n')) {
      trimmed.remove_suffix(1);
    }
    if (!trimmed.empty()) summary.refusal_reason.assign(trimmed);
  }
  if (summary.refusal_reason.empty()) {
    summary.refusal_reason = "launch refused; see launcher logs on the robot";
  }
  return summary;
}

// The name the Studio bridge goes by in the registry (Bridge::self) and in
// the launcher's manifest (its kStudioBridgeName).
inline constexpr std::string_view kStudioBridgeNodeName = "studio_bridge";

// A node the session's config launches: its name and whether the launcher
// treats it as critical (the subsystem's `critical`, default true). Read
// from the config only for what the launcher's manifest does not say.
struct DriveRosterEntry {
  std::string name;
  bool critical{true};
};

// The drive summary. Its nodes are the launcher's roster as its manifest
// (`manifest_json`, empty when there is none) lists them, in that order:
// every member it supervises (the sim gateway and the Studio bridge
// included), with `restarts`, `quarantined`, `critical` and `studio_bridge`
// from each entry. On legacy manifests lacking `studio_bridge` or `critical`,
// `studio_bridge` falls back to `name == kStudioBridgeNodeName` not listed in
// `config`, and `critical` falls back to `config` by name (else
// `!is_studio_bridge`). Without a manifest, or one listing no member yet, they
// are `config`'s nodes in its order. `alive`, `drives` and `outputs_held` come
// from the live registry's rows of that name (`registry`; nullptr when it could
// not be read, and the summary then says `registry: false` rather than every
// node dead as a fact); when the registry is readable, the launcher-added
// Studio bridge (`is_studio_bridge`) is always alive because it is serving this
// summary. A manifest that does not parse is treated as absent, so the summary
// says `supervised: false` rather than zero restarts as a fact; the session
// then comes from the registry.
inline DriveSummary BuildDriveSummary(
    const std::vector<DriveRosterEntry>& config,
    const std::vector<talos::introspect::NodeSnapshot>* registry,
    std::string_view manifest_json) {
  DriveSummary summary;
  summary.registry = registry != nullptr;
  const std::vector<talos::introspect::NodeSnapshot> unread;
  const auto& rows = registry != nullptr ? *registry : unread;
  nlohmann::json manifest;
  if (!manifest_json.empty()) {
    manifest = nlohmann::json::parse(manifest_json, nullptr, false);
  }
  summary.supervised = manifest.is_object();
  if (summary.supervised && manifest.contains("session_id")) {
    const auto& id = manifest["session_id"];
    if (id.is_number_unsigned()) {
      summary.session = std::to_string(id.get<std::uint64_t>());
    } else if (id.is_string()) {
      summary.session = id.get<std::string>();
    }
  }
  if (summary.session.empty()) {
    for (const auto& row : rows) {
      if (row.alive && row.session_id != 0) {
        summary.session = std::to_string(row.session_id);
        break;
      }
    }
  }
  std::vector<bool> studio_bridge_flags;
  if (summary.supervised && manifest.contains("nodes") &&
      manifest["nodes"].is_array()) {
    const auto& members = manifest["nodes"];
    summary.nodes.reserve(members.size());
    studio_bridge_flags.reserve(members.size());
    for (const auto& row : members) {
      if (!row.is_object() || !row.contains("name") ||
          !row["name"].is_string()) {
        continue;
      }
      DriveSummaryNode node;
      node.name = row["name"].get<std::string>();
      const auto listed = std::find_if(config.begin(), config.end(),
                                       [&node](const DriveRosterEntry& entry) {
                                         return entry.name == node.name;
                                       });
      const bool is_studio_bridge =
          row.contains("studio_bridge") && row["studio_bridge"].is_boolean()
              ? row["studio_bridge"].get<bool>()
              : (node.name == kStudioBridgeNodeName && listed == config.end());
      if (row.contains("critical") && row["critical"].is_boolean()) {
        node.critical = row["critical"].get<bool>();
      } else if (listed != config.end()) {
        node.critical = listed->critical;
      } else {
        node.critical = !is_studio_bridge;
      }
      if (row.contains("restart_count") &&
          row["restart_count"].is_number_unsigned()) {
        node.restarts = row["restart_count"].get<std::uint64_t>();
      }
      if (row.contains("quarantined") && row["quarantined"].is_boolean()) {
        node.quarantined = row["quarantined"].get<bool>();
      }
      summary.nodes.push_back(std::move(node));
      studio_bridge_flags.push_back(is_studio_bridge);
    }
  }
  if (summary.nodes.empty()) {
    summary.nodes.reserve(config.size());
    studio_bridge_flags.assign(config.size(), false);
    for (const DriveRosterEntry& entry : config) {
      DriveSummaryNode node;
      node.name = entry.name;
      node.critical = entry.critical;
      summary.nodes.push_back(std::move(node));
    }
  }
  for (std::size_t i = 0; i < summary.nodes.size(); ++i) {
    DriveSummaryNode& node = summary.nodes[i];
    for (const auto& row : rows) {
      if (row.name != node.name || !row.alive) continue;
      node.alive = true;
      node.outputs_held = row.outputs_held();
      for (const auto& selection : row.selections) {
        if (auto source = selection.selected_source()) {
          node.drives = std::move(*source);
          break;
        }
      }
      break;
    }
    if (summary.registry && studio_bridge_flags[i]) {
      node.alive = true;
    }
  }
  return summary;
}

namespace detail {

inline void AppendDriveNode(std::string& out, const DriveSummaryNode& node) {
  out += "{\"name\":";
  AppendEscaped(out, node.name);
  out += node.alive ? ",\"alive\":true" : ",\"alive\":false";
  out += node.critical ? ",\"critical\":true" : ",\"critical\":false";
  out += ",\"restarts\":";
  out += std::to_string(node.restarts);
  out += node.quarantined ? ",\"quarantined\":true" : ",\"quarantined\":false";
  out += ",\"drives\":";
  if (node.drives) {
    AppendEscaped(out, *node.drives);
  } else {
    out += "null";
  }
  if (node.outputs_held) {
    out += ",\"outputs_held\":true";
  }
  out += '}';
}

}  // namespace detail

// The drive summary message (README.md "Driver dashboard feed"), at most
// `max_bytes`: when every node does not fit, the nodes at the end that do
// not are left out and counted in "omitted". When `summary.launch_refused` is
// true, carries `"launch_refused":true,"refusal_reason":...` (truncating the
// reason cleanly at a UTF-8 code-point boundary if needed to fit `max_bytes`).
inline std::string DriveSummaryJson(
    const DriveSummary& summary,
    std::size_t max_bytes = talos::telemetry_wire::kDriveSummaryMaxBytes) {
  std::string head = "{\"kind\":\"talos.drive.summary\",\"session\":";
  AppendEscaped(head, summary.session);
  head += summary.supervised ? ",\"supervised\":true" : ",\"supervised\":false";
  head += summary.registry ? ",\"registry\":true" : ",\"registry\":false";
  if (summary.launch_refused) {
    head += ",\"launch_refused\":true,\"refusal_reason\":";
    const std::string suffix = ",\"nodes\":[],\"omitted\":0}";
    const std::string_view reason = summary.refusal_reason;
    // Fast path: only escape the whole reason when its unescaped length can
    // still fit inside max_bytes (escaped length >= reason.size() + 2).
    if (head.size() + suffix.size() + 2 <= max_bytes &&
        reason.size() <= max_bytes - head.size() - suffix.size() - 2) {
      std::string escaped;
      AppendEscaped(escaped, reason);
      if (head.size() + escaped.size() + suffix.size() <= max_bytes) {
        head += escaped;
        head += suffix;
        return head;
      }
    }
    // Truncate at a UTF-8 code-point boundary with "..." in a single
    // O(max_bytes) pass so a large refusal file (up to 1 MiB) cannot stall.
    constexpr std::size_t kQuotesAndEllipsis = 5;  // '"' + "..." + '"'
    if (head.size() + suffix.size() + kQuotesAndEllipsis <= max_bytes) {
      const std::size_t budget =
          max_bytes - head.size() - suffix.size() - kQuotesAndEllipsis;
      const auto escaped_byte_len = [](unsigned char c) -> std::size_t {
        if (c == '"' || c == '\\' || c == '\n' || c == '\r' || c == '\t') {
          return 2;
        }
        return c < 0x20 ? 6 : 1;
      };
      std::size_t kept = 0;
      std::size_t used = 0;
      while (kept < reason.size()) {
        // Group one lead byte with up to 3 trailing UTF-8 continuation bytes
        // (0x80..0xBF) so a valid multi-byte code point is never split.
        std::size_t step = 1;
        while (kept + step < reason.size() && step < 4 &&
               (static_cast<unsigned char>(reason[kept + step]) & 0xC0) ==
                   0x80) {
          ++step;
        }
        std::size_t cost = 0;
        for (std::size_t i = 0; i < step; ++i) {
          cost +=
              escaped_byte_len(static_cast<unsigned char>(reason[kept + i]));
        }
        if (used + cost > budget) break;
        used += cost;
        kept += step;
      }
      std::string escaped;
      AppendEscaped(escaped, std::string(reason.substr(0, kept)) + "...");
      head += escaped;
      head += suffix;
      return head;
    }
    head += "\"\"";
    head += suffix;
    return head;
  }
  head += ",\"nodes\":[";
  std::vector<std::string> nodes;
  nodes.reserve(summary.nodes.size());
  for (const DriveSummaryNode& node : summary.nodes) {
    std::string fragment;
    detail::AppendDriveNode(fragment, node);
    nodes.push_back(std::move(fragment));
  }
  const auto tail = [](std::size_t omitted) {
    return "],\"omitted\":" + std::to_string(omitted) + "}";
  };
  // The first `kept` nodes, separated by commas, then the tail counting
  // the rest: the most that fit.
  std::size_t kept = nodes.size();
  std::size_t body = 0;
  for (std::size_t i = 0; i < nodes.size(); ++i) {
    body += nodes[i].size() + (i == 0 ? 0 : 1);
  }
  while (kept > 0 &&
         head.size() + body + tail(nodes.size() - kept).size() > max_bytes) {
    --kept;
    body -= nodes[kept].size() + (kept == 0 ? 0 : 1);
  }
  std::string out = std::move(head);
  out.reserve(out.size() + body + 32);
  for (std::size_t i = 0; i < kept; ++i) {
    if (i != 0) out += ',';
    out += nodes[i];
  }
  out += tail(nodes.size() - kept);
  return out;
}

// One drive client's summary: sent when it differs from what the client
// holds, at most once per kIntervalNs, and never past kMaxBytes.
class DriveSummaryFeed {
 public:
  static constexpr std::int64_t kIntervalNs =
      talos::telemetry_wire::kDriveSummaryIntervalNs;
  static constexpr std::size_t kMaxBytes =
      talos::telemetry_wire::kDriveSummaryMaxBytes;

  // `afford(framed_bytes)` and `send(text)` as in ClientFeed. A summary the
  // budget or the socket refuses waits and is retried; a newer one replaces
  // it.
  template <class Afford, class Send>
  void Pump(std::string_view summary, std::int64_t now_ns, Afford&& afford,
            Send&& send) {
    pending_ = !summary.empty() && summary.size() <= kMaxBytes &&
               (!sent_ || summary != held_);
    if (!pending_ || (sent_ && now_ns - sent_ns_ < kIntervalNs)) return;
    if (!afford(EgressBudget::framed(summary.size())) || !send(summary)) {
      return;
    }
    held_.assign(summary);
    sent_ = true;
    sent_ns_ = now_ns;
    pending_ = false;
  }

  // The end of the interval while a changed summary waits for it;
  // kNeverNs otherwise (one waiting only for budget is the caller's retry).
  std::int64_t NextDueNs() const {
    return pending_ && sent_ ? sent_ns_ + kIntervalNs : kNeverNs;
  }

 private:
  std::string held_;
  bool sent_{false};
  bool pending_{false};
  std::int64_t sent_ns_{0};
};

// One /drive client: the dictionary, then the masked telemetry at most
// `update_hz` updates a second, then the summary. It is sent no system graph.
// Until it holds a telemetry tick (no telemetry yet, or a new dictionary
// awaiting its keyframe or the budget for its pages), kHeartbeat goes
// whenever nothing else has for ClientFeed::kHeartbeatNs and the budget
// affords it, so the page tells a bridge that is up but has no telemetry
// from a link that is down.
class DriveFeed {
 public:
  static constexpr std::string_view kHeartbeat =
      R"({"kind":"talos.drive.heartbeat"})";

  // The shortest gap between updates carrying a change, in whole
  // nanoseconds, rounded up so `update_hz` is never exceeded.
  static constexpr std::int64_t UpdateIntervalNs(std::uint32_t update_hz) {
    constexpr std::int64_t kSecondNs = 1'000'000'000;
    return update_hz == 0 ? kSecondNs : (kSecondNs + update_hz - 1) / update_hz;
  }

  void Configure(std::uint32_t update_hz) {
    telemetry_.LimitUpdates(UpdateIntervalNs(update_hz));
  }

  // `afford(framed_bytes)` as in ClientFeed; `send_text` sends a summary,
  // `send_binary` a telemetry page.
  template <class Afford, class SendText, class SendBinary>
  void Pump(std::string_view summary, const TelemetryState& state,
            const std::vector<std::uint8_t>& mask, std::int64_t now_ns,
            Afford&& afford, SendText&& send_text, SendBinary&& send_binary) {
    const auto sent = [this, now_ns](bool ok) {
      if (ok) {
        sent_ = true;
        sent_ns_ = now_ns;
      }
      return ok;
    };
    telemetry_.Pump(
        state, now_ns, afford,
        [&](std::string_view page) { return sent(send_binary(page)); }, &mask);
    summary_.Pump(summary, now_ns, afford,
                  [&](std::string_view text) { return sent(send_text(text)); });
    if (telemetry_.holds_tick() ||
        (sent_ && now_ns - sent_ns_ < ClientFeed::kHeartbeatNs)) {
      return;
    }
    if (afford(EgressBudget::framed(kHeartbeat.size()))) {
      sent(send_text(kHeartbeat));
    }
  }

  // The earliest instant Pump, with nothing new published, may send.
  std::int64_t NextDueNs() const {
    const std::int64_t heartbeat = telemetry_.holds_tick() || !sent_
                                       ? kNeverNs
                                       : sent_ns_ + ClientFeed::kHeartbeatNs;
    return std::min({telemetry_.NextDueNs(), summary_.NextDueNs(), heartbeat});
  }

  const ClientFeed& telemetry() const { return telemetry_; }

 private:
  ClientFeed telemetry_;
  DriveSummaryFeed summary_;
  bool sent_{false};  // anything, and when
  std::int64_t sent_ns_{0};
};

// The heartbeat's cost against a drive budget, as README.md states it: 32 B
// of text and a 2-byte WebSocket header.
static_assert(EgressBudget::framed(DriveFeed::kHeartbeat.size()) == 34);

}  // namespace studio
