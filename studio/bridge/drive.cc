#include "studio/bridge/drive.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <nlohmann/json.hpp>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "studio/bridge/json_format.h"
#include "studio/bridge/system.h"
#include "studio/bridge/telemetry.h"
#include "talOS/introspection/registry.h"
#include "talOS/telemetry/telemetry_generated.h"

namespace studio {
namespace {

constexpr double kNsPerSecond = 1e9;
constexpr std::size_t kQuotesAndEllipsisBytes = 5;  // '"' + "..." + '"'
constexpr std::size_t kControlCharEscapeBytes = 6;  // "\u00XX"
constexpr unsigned char kControlCharThreshold = 0x20;
constexpr std::size_t kUtf8MaxSequenceBytes = 4;
constexpr unsigned char kUtf8ContinuationMask = 0xC0;
constexpr unsigned char kUtf8ContinuationPrefix = 0x80;
constexpr std::size_t kSummaryTailReserveBytes = 32;

// Guards EgressBudget::available against non-finite or non-positive rates,
// which would corrupt tokens or divide by zero in wait_ns.
bool SafeAvailable(EgressBudget& bucket, std::size_t bytes, double rate,
                   std::int64_t now_ns) {
  if (!std::isfinite(rate) || rate <= 0.0) return false;
  return bucket.available(bytes, rate, now_ns);
}

void AppendDriveNode(std::string& out, const DriveSummaryNode& node) {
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
  if (node.health_flags != 0) {
    out += ",\"health_flags\":";
    out += std::to_string(node.health_flags);
  }
  out += '}';
}

std::uint32_t ExtractHealthFlags(const nlohmann::json& row) {
  const auto flag_true = [&row](const char* key) -> bool {
    return row.contains(key) && row[key].is_boolean() && row[key].get<bool>();
  };
  const auto positive_count = [&row](const char* key) -> bool {
    if (!row.contains(key)) return false;
    const auto& value = row[key];
    if (value.is_number_unsigned()) return value.get<std::uint64_t>() > 0;
    if (value.is_number_integer()) return value.get<std::int64_t>() > 0;
    return false;
  };
  std::uint32_t flags = 0;
  if (flag_true("recorder_failed")) flags |= kDriveHealthRecorderFailed;
  if (flag_true("log_gap")) flags |= kDriveHealthLogGap;
  if (flag_true("log_capped")) flags |= kDriveHealthLogCapped;
  if (flag_true("endpoint_mismatch")) flags |= kDriveHealthEndpointMismatch;
  if (row.contains("realtime") && row["realtime"].is_string()) {
    const std::string& rt = row["realtime"].get_ref<const std::string&>();
    if (rt == "refused" || rt == "partial") {
      flags |= kDriveHealthRealtimeRefused;
    }
  }
  if (row.contains("realtime_refused") && row["realtime_refused"].is_string() &&
      !row["realtime_refused"].get_ref<const std::string&>().empty()) {
    flags |= kDriveHealthRealtimeRefused;
  }
  if (positive_count("wake_failures") || positive_count("stalled_arms") ||
      positive_count("wake_fallbacks") || positive_count("requests_skipped")) {
    flags |= kDriveHealthDeliveryLoss;
  }
  if (flag_true("crash_loop")) flags |= kDriveHealthCrashLoop;
  return flags;
}

}  // namespace

namespace detail {

std::int64_t SafeWaitNs(const EgressBudget& bucket, std::size_t bytes,
                        double rate, std::int64_t now_ns) {
  if (!std::isfinite(rate) || rate <= 0.0) return kNeverNs;
  const auto needed = static_cast<double>(bytes);
  if (needed > EgressBudget::kBurstBytes) return kNeverNs;
  if (bucket.tokens >= needed) return 0;
  const double wait = std::ceil((needed - bucket.tokens) / rate * kNsPerSecond);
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

EgressPlan EgressPlan::Of(std::size_t max_clients, std::uint32_t drive_clients,
                          std::uint32_t drive_budget_bytes_per_s,
                          double total_bytes_per_s) {
  const double reserved = static_cast<double>(drive_clients) *
                          static_cast<double>(drive_budget_bytes_per_s);
  if (max_clients == 0 || !std::isfinite(total_bytes_per_s) ||
      total_bytes_per_s <= 0.0 || reserved >= total_bytes_per_s) {
    throw std::invalid_argument(
        "studio_bridge: drive reservation leaves programmer clients no "
        "budget");
  }
  if (drive_clients > 0 && drive_budget_bytes_per_s == 0) {
    throw std::invalid_argument(
        "studio_bridge: drive clients require a positive budget");
  }
  EgressPlan plan;
  plan.programmer_bytes_per_s = total_bytes_per_s - reserved;
  plan.programmer_client_bytes_per_s =
      plan.programmer_bytes_per_s / static_cast<double>(max_clients);
  plan.drive_client_bytes_per_s = drive_budget_bytes_per_s;
  plan.drive_clients = drive_clients;
  return plan;
}

EgressPlan EgressPlan::ForMode(bool simulation, std::size_t max_clients,
                               std::uint32_t drive_clients,
                               std::uint32_t drive_budget_bytes_per_s) {
  return Of(max_clients, drive_clients, drive_budget_bytes_per_s,
            simulation ? kSimTotalBytesPerSecond : kTotalBytesPerSecond);
}

bool BridgeEgress::Affordable(EgressBudget& own, bool drive,
                              std::size_t framed_bytes, std::int64_t now_ns,
                              std::int64_t& wait_ns) {
  const double rate = drive ? plan_.drive_client_bytes_per_s
                            : plan_.programmer_client_bytes_per_s;
  const bool fits_own = SafeAvailable(own, framed_bytes, rate, now_ns);
  wait_ns = fits_own ? 0 : detail::SafeWaitNs(own, framed_bytes, rate, now_ns);
  if (drive) return fits_own;
  const bool fits_shared = SafeAvailable(shared_, framed_bytes,
                                         plan_.programmer_bytes_per_s, now_ns);
  if (!fits_shared) {
    wait_ns = std::max(
        wait_ns, detail::SafeWaitNs(shared_, framed_bytes,
                                    plan_.programmer_bytes_per_s, now_ns));
  }
  return fits_own && fits_shared;
}

void BridgeEgress::Spend(EgressBudget& own, bool drive,
                         std::size_t framed_bytes) {
  own.spend(framed_bytes);
  if (!drive) shared_.spend(framed_bytes);
}

const std::vector<std::uint8_t>& DriveMask::For(const TelemetryState& state) {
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

DriveSummary BuildRefusalDriveSummary(std::string_view refusal_json,
                                      std::string_view fallback_reason) {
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

DriveSummary BuildDriveSummary(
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
      node.health_flags = ExtractHealthFlags(row);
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

std::string DriveSummaryJson(const DriveSummary& summary,
                             std::size_t max_bytes) {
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
    if (head.size() + suffix.size() + kQuotesAndEllipsisBytes <= max_bytes) {
      const std::size_t budget =
          max_bytes - head.size() - suffix.size() - kQuotesAndEllipsisBytes;
      const auto escaped_byte_len = [](unsigned char c) -> std::size_t {
        if (c == '"' || c == '\\' || c == '\n' || c == '\r' || c == '\t') {
          return 2;
        }
        return c < kControlCharThreshold ? kControlCharEscapeBytes : 1;
      };
      std::size_t kept = 0;
      std::size_t used = 0;
      while (kept < reason.size()) {
        // Group one lead byte with up to 3 trailing UTF-8 continuation bytes
        // (0x80..0xBF) so a valid multi-byte code point is never split.
        std::size_t step = 1;
        while (kept + step < reason.size() && step < kUtf8MaxSequenceBytes &&
               (static_cast<unsigned char>(reason[kept + step]) &
                kUtf8ContinuationMask) == kUtf8ContinuationPrefix) {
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
    AppendDriveNode(fragment, node);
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
  out.reserve(out.size() + body + kSummaryTailReserveBytes);
  for (std::size_t i = 0; i < kept; ++i) {
    if (i != 0) out += ',';
    out += nodes[i];
  }
  out += tail(nodes.size() - kept);
  return out;
}

void DriveSummaryFeed::PumpImpl(std::string_view summary, std::int64_t now_ns,
                                void* afford_ctx, AffordFn afford,
                                void* send_ctx, SendFn send) {
  pending_ = !summary.empty() && summary.size() <= kMaxBytes &&
             (!sent_ || summary != held_);
  if (!pending_ || (sent_ && now_ns - sent_ns_ < kIntervalNs)) return;
  if (!afford(afford_ctx, EgressBudget::framed(summary.size())) ||
      !send(send_ctx, summary)) {
    return;
  }
  held_.assign(summary);
  sent_ = true;
  sent_ns_ = now_ns;
  pending_ = false;
}

std::int64_t DriveSummaryFeed::NextDueNs() const {
  return pending_ && sent_ ? sent_ns_ + kIntervalNs : kNeverNs;
}

DriveFeed::DriveFeed() {
  telemetry_.SetAlertRefreshInterval(
      talos::telemetry::kDriveAlertRefreshIntervalNs);
}

void DriveFeed::Configure(std::uint32_t update_hz) {
  telemetry_.LimitUpdates(UpdateIntervalNs(update_hz));
  telemetry_.SetAlertRefreshInterval(
      talos::telemetry::kDriveAlertRefreshIntervalNs);
}

void DriveFeed::PumpImpl(std::string_view summary, const TelemetryState& state,
                         const std::vector<std::uint8_t>& mask,
                         std::int64_t now_ns, void* afford_ctx, AffordFn afford,
                         void* text_ctx, SendFn send_text, void* binary_ctx,
                         SendFn send_binary) {
  const auto sent = [this, now_ns](bool ok) {
    if (ok) {
      sent_ = true;
      sent_ns_ = now_ns;
    }
    return ok;
  };
  const auto check_afford = [afford_ctx, afford](std::size_t framed_bytes) {
    return afford(afford_ctx, framed_bytes);
  };
  telemetry_.Pump(
      state, now_ns, check_afford,
      [&](std::string_view page) {
        return sent(send_binary(binary_ctx, page));
      },
      &mask);
  summary_.Pump(summary, now_ns, check_afford, [&](std::string_view text) {
    return sent(send_text(text_ctx, text));
  });
  if (telemetry_.holds_tick() ||
      (sent_ && now_ns - sent_ns_ < ClientFeed::kHeartbeatNs)) {
    return;
  }
  if (afford(afford_ctx, EgressBudget::framed(kHeartbeat.size()))) {
    sent(send_text(text_ctx, kHeartbeat));
  }
}

std::int64_t DriveFeed::NextDueNs() const {
  const std::int64_t heartbeat = telemetry_.holds_tick() || !sent_
                                     ? kNeverNs
                                     : sent_ns_ + ClientFeed::kHeartbeatNs;
  return std::min({telemetry_.NextDueNs(), summary_.NextDueNs(), heartbeat});
}

}  // namespace studio
