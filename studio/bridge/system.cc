#include "studio/bridge/system.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <map>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "studio/bridge/json_format.h"
#include "talOS/introspection/names.h"
#include "talOS/introspection/registry.h"

namespace studio {
namespace {

constexpr std::size_t kInitialGraphJsonBytes = 4096;
constexpr std::uint64_t kFnv1aOffsetBasis = 14695981039346656037ull;
constexpr std::uint64_t kFnv1aPrime = 1099511628211ull;
constexpr unsigned char kFastSpanMarkerByte = 0xff;
constexpr std::size_t kStructureIdBufferBytes = 17;

}  // namespace

const char* KindName(event::SourceKind kind) { return event::to_string(kind); }

bool IsSubscriber(event::SourceKind kind) {
  return kind == event::SourceKind::WATCHER ||
         kind == event::SourceKind::FETCHER;
}

const char* HealthName(TopicHealth health) {
  switch (health) {
    case TopicHealth::ORPHANED:
      return "orphaned";
    case TopicHealth::UNREAD:
      return "unread";
    case TopicHealth::BRIDGED:
      return "bridged";
    case TopicHealth::UNCONNECTED:
      return "unconnected";
    case TopicHealth::LOSSY:
      return "lossy";
    case TopicHealth::IDLE:
      return "idle";
    case TopicHealth::OK:
      break;
  }
  return "ok";
}

TopicHealth HealthOf(const TopicRow& row) {
  // An observer counts as a reader here exactly where the launcher's lint
  // counts it (naming::ObserverReads); it counts for nothing else, and stays
  // listed apart from subscribers.
  const bool read = !row.subscribers.empty() ||
                    (!row.observers.empty() && naming::ObserverReads(row.name));
  if (row.publishers.empty() || !read) {
    // A missing end is a fault only when both ends were meant to be here.
    // EXTERNAL is checked first because it is the more specific statement: it
    // says where the far end actually is, not merely that it may be absent.
    // Matching naming::LintGraph: `external` excuses the whole topic; with no
    // publisher, `optional` excuses only the reader that declared it (and
    // observers when another end is optional), so any required subscriber
    // still makes the topic orphaned.
    if (row.external) return TopicHealth::BRIDGED;
    if (row.publishers.empty()) {
      return (row.optional && !row.required_reader) ? TopicHealth::UNCONNECTED
                                                    : TopicHealth::ORPHANED;
    }
    return row.optional ? TopicHealth::UNCONNECTED : TopicHealth::UNREAD;
  }
  if (row.dropped != 0) return TopicHealth::LOSSY;
  if (row.published == 0) return TopicHealth::IDLE;
  return TopicHealth::OK;
}

std::vector<TopicRow> TopicsOf(
    const std::vector<introspect::NodeSnapshot>& nodes) {
  std::map<std::string, TopicRow> rows;

  for (const introspect::NodeSnapshot& node : nodes) {
    for (const introspect::SourceSnapshot& source : node.sources) {
      // A timer is not a topic: it has a name, but nothing is on the other end.
      if (source.kind == event::SourceKind::TIMER) {
        continue;
      }

      TopicRow& row = rows[source.name];
      row.name = source.name;
      row.message_bytes = std::max(row.message_bytes, source.message_bytes);
      if (!source.latest_only()) row.dropped += source.dropped;
      row.external = row.external || source.external();
      row.optional = row.optional || source.optional();

      if (source.kind == event::SourceKind::SENDER) {
        row.publishers.push_back(node.name);
        row.published += source.events;
      } else if (source.observer()) {
        row.observers.push_back(node.name);
        row.received += source.events;
      } else {
        row.subscribers.push_back(node.name);
        row.received += source.events;
        if (!source.optional() && !source.external()) {
          row.required_reader = true;
        }
      }
    }
  }

  std::vector<TopicRow> out;
  out.reserve(rows.size());
  for (auto& [name, row] : rows) {
    out.push_back(std::move(row));
  }
  return out;
}

void AppendSource(std::string& out, const introspect::SourceSnapshot& source,
                  FastSpans* fast) {
  out += "{\"id\":";
  out += std::to_string(source.id);
  out += ",\"kind\":";
  AppendEscaped(out, KindName(source.kind));
  out += ",\"name\":";
  AppendEscaped(out, source.name);
  out += ",\"message_bytes\":";
  out += std::to_string(source.message_bytes);
  out += ",\"alignment\":";
  out += std::to_string(source.alignment);
  out += ",\"external\":";
  out += source.external() ? "true" : "false";
  out += ",\"optional\":";
  out += source.optional() ? "true" : "false";
  out += ",\"observer\":";
  out += source.observer() ? "true" : "false";
  // Not a version bump: not a fast value, and a reader that predates it
  // ignores it. Its absence means an older bridge, whose topic `dropped`
  // still counts latest-only skips.
  out += ",\"latest_only\":";
  out += source.latest_only() ? "true" : "false";
  out += ",\"period_ns\":";
  AppendI64(out, source.period_ns);
  out += ",\"events\":";
  AppendFast(out, fast, [&] { AppendU64(out, source.events); });
  out += ",\"dropped\":";
  AppendFast(out, fast, [&] { AppendU64(out, source.dropped); });
  out += ",\"sequence\":";
  AppendFast(out, fast, [&] { AppendU64(out, source.sequence); });
  out += ",\"last_monotonic_ns\":";
  AppendFast(out, fast, [&] { AppendI64(out, source.last_monotonic_ns); });
  out += ",\"last_latency_ns\":";
  AppendFast(out, fast, [&] { AppendI64(out, source.last_latency_ns); });
  out += ",\"max_latency_ns\":";
  AppendFast(out, fast, [&] { AppendI64(out, source.max_latency_ns); });
  out += '}';
}

void AppendNames(std::string& out, const std::vector<std::string>& names) {
  out += '[';
  for (std::size_t i = 0; i < names.size(); ++i) {
    if (i != 0) out += ',';
    AppendEscaped(out, names[i]);
  }
  out += ']';
}

void AppendSelection(std::string& out,
                     const introspect::SelectionSnapshot& selection,
                     FastSpans* fast) {
  out += "{\"sources\":";
  AppendNames(out, selection.sources);
  out += ",\"selected\":";
  AppendFast(out, fast, [&] {
    if (const auto source = selection.selected_source()) {
      AppendEscaped(out, *source);
    } else {
      out += "null";
    }
  });
  out += '}';
}

void AppendNode(std::string& out, const introspect::NodeSnapshot& node,
                std::int64_t wall_ns, std::int64_t monotonic_ns,
                FastSpans* fast) {
  out += "{\"name\":";
  AppendEscaped(out, node.name);
  out += ",\"target\":";
  AppendEscaped(out, node.target);
  out += ",\"slot\":";
  out += std::to_string(node.slot);
  out += ",\"pid\":";
  AppendU64(out, node.pid);
  out += ",\"session_id\":";
  AppendU64(out, node.session_id);
  out += ",\"generation\":";
  AppendU64(out, node.generation);
  out += ",\"start_wall_ns\":";
  AppendI64(out, node.start_wall_ns);
  out += ",\"heartbeat_wall_ns\":";
  // Keep the public JSON field in the wall epoch. Liveness itself is decided
  // from monotonic time in the registry, never from this display timestamp.
  AppendFast(out, fast, [&] {
    AppendI64(out, wall_ns - (monotonic_ns - node.heartbeat_monotonic_ns));
  });
  out += ",\"dispatch_count\":";
  AppendFast(out, fast, [&] { AppendU64(out, node.dispatch_count); });
  out += ",\"declared_sources\":";
  out += std::to_string(node.declared_source_count);
  out += ",\"alive\":";
  AppendFast(out, fast, [&] { out += node.alive ? "true" : "false"; });
  // What the node lost of what it should have been woken for or delivered,
  // each normally 0 (introspect::DeliveryLoss). Fast values
  // (kSystemGraphVersion).
  const introspect::DeliveryLoss loss = node.delivery_loss();
  out += ",\"delivery\":{";
  const char* separator = "";
  const std::array<std::pair<const char*, std::uint64_t>, 4> counts = {{
      {"wake_failures", loss.wake_failures},
      {"stalled_arms", loss.stalled_arms},
      {"wake_fallbacks", loss.wake_fallbacks},
      {"requests_skipped", loss.requests_skipped},
  }};
  for (const auto& count : counts) {
    out += separator;
    out += '"';
    out += count.first;
    out += "\":";
    AppendFast(out, fast, [&] { AppendU64(out, count.second); });
    separator = ",";
  }
  out += '}';
  out += ",\"simulation\":";
  out += (node.flags & introspect::kFlagSimulation) ? "true" : "false";
  out += ",\"replay\":";
  out += (node.flags & introspect::kFlagReplay) ? "true" : "false";
  out += ",\"sources\":[";
  for (std::size_t i = 0; i < node.sources.size(); ++i) {
    if (i != 0) out += ',';
    AppendSource(out, node.sources[i], fast);
  }
  out += ']';
  out += ",\"selections\":[";
  for (std::size_t i = 0; i < node.selections.size(); ++i) {
    if (i != 0) out += ',';
    AppendSelection(out, node.selections[i], fast);
  }
  out += ']';
  // The devices flush is holding back outputs the node set: nobody drives
  // and the node is trying (introspect::kFlagOutputsHeld). A fast value
  // (kSystemGraphVersion).
  out += ",\"outputs_held\":";
  AppendFast(out, fast, [&] { out += node.outputs_held() ? "true" : "false"; });
  out += '}';
}

void AppendTopic(std::string& out, const TopicRow& row, FastSpans* fast) {
  out += "{\"name\":";
  AppendEscaped(out, row.name);
  out += ",\"message_bytes\":";
  out += std::to_string(row.message_bytes);
  out += ",\"publishers\":";
  AppendNames(out, row.publishers);
  out += ",\"subscribers\":";
  AppendNames(out, row.subscribers);
  out += ",\"observers\":";
  AppendNames(out, row.observers);
  out += ",\"published\":";
  AppendFast(out, fast, [&] { AppendU64(out, row.published); });
  out += ",\"received\":";
  AppendFast(out, fast, [&] { AppendU64(out, row.received); });
  out += ",\"dropped\":";
  AppendFast(out, fast, [&] { AppendU64(out, row.dropped); });
  out += ",\"external\":";
  out += row.external ? "true" : "false";
  out += ",\"optional\":";
  out += row.optional ? "true" : "false";
  // Derived, and sent anyway: every consumer -- viewer, agent, `curl` -- would
  // otherwise reimplement the ordering, and a second implementation is a second
  // chance to call a bridged topic broken.
  out += ",\"health\":";
  AppendFast(out, fast, [&] { AppendEscaped(out, HealthName(HealthOf(row))); });
  out += '}';
}

SystemGraphDocument BuildSystemGraph(const SystemGraphInput& input) {
  std::string out;
  out.reserve(kInitialGraphJsonBytes);
  FastSpans fast;

  out += "{\"kind\":\"talos.system_graph\",\"version\":";
  out += std::to_string(kSystemGraphVersion);
  out += ",\"wall_ns\":";
  AppendFast(out, &fast, [&] { AppendI64(out, input.wall_ns); });

  out += ",\"registry\":{\"available\":";
  out += input.registry_available ? "true" : "false";
  out += ",\"node_capacity\":";
  out += std::to_string(input.node_capacity);
  out += ",\"source_capacity\":";
  out += std::to_string(input.source_capacity);
  out += ",\"liveness_timeout_ns\":";
  AppendI64(out, std::chrono::duration_cast<std::chrono::nanoseconds>(
                     introspect::kLivenessTimeout)
                     .count());
  out += '}';

  out += ",\"bridge\":{\"topic\":";
  AppendEscaped(out, input.bridge.topic);
  out += ",\"clients\":";
  AppendFast(out, &fast, [&] { out += std::to_string(input.bridge.clients); });
  out += ",\"frames_forwarded\":";
  AppendFast(out, &fast,
             [&] { AppendU64(out, input.bridge.frames_forwarded); });
  out += ",\"invalid\":";
  AppendFast(out, &fast, [&] { AppendU64(out, input.bridge.invalid); });
  out += ",\"ws_drops\":";
  AppendFast(out, &fast, [&] { AppendU64(out, input.bridge.ws_drops); });
  out += ",\"refused\":";
  AppendFast(out, &fast, [&] { AppendU64(out, input.bridge.refused); });
  out += ",\"egress_bytes\":";
  AppendFast(out, &fast, [&] { AppendU64(out, input.bridge.egress_bytes); });
  out += '}';

  out += ",\"nodes\":[";
  for (std::size_t i = 0; i < input.nodes.size(); ++i) {
    if (i != 0) out += ',';
    AppendNode(out, input.nodes[i], input.wall_ns, input.monotonic_ns, &fast);
  }
  out += ']';

  const std::vector<TopicRow> topics = TopicsOf(input.nodes);
  out += ",\"topics\":[";
  for (std::size_t i = 0; i < topics.size(); ++i) {
    if (i != 0) out += ',';
    AppendTopic(out, topics[i], &fast);
  }
  out += ']';

  // FNV-1a 64 over the document with every fast value cut out; a marker
  // byte stands in for each, so moving a value cannot alias its neighbours.
  std::uint64_t hash = kFnv1aOffsetBasis;
  const auto mix = [&hash](unsigned char byte) {
    hash = (hash ^ byte) * kFnv1aPrime;
  };
  SystemGraphDocument document;
  document.values = "[";
  std::size_t at = 0;
  for (const auto& [begin, end] : fast) {
    for (; at < begin; ++at) mix(static_cast<unsigned char>(out[at]));
    mix(kFastSpanMarkerByte);
    if (document.values.size() > 1) document.values += ',';
    document.values.append(out, begin, end - begin);
    at = end;
  }
  for (; at < out.size(); ++at) mix(static_cast<unsigned char>(out[at]));
  document.values += ']';

  std::array<char, kStructureIdBufferBytes> id{};
  std::snprintf(id.data(), id.size(), "%016llx",
                static_cast<unsigned long long>(hash));
  document.structure = id.data();
  // Not a version bump: not a fast value, and a reader that predates it
  // ignores it.
  out += ",\"structure\":\"";
  out += document.structure;
  out += "\"}";
  document.json = std::move(out);
  document.fast = std::move(fast);
  return document;
}

std::string SystemGraphJson(const SystemGraphInput& input) {
  return BuildSystemGraph(input).json;
}

bool GraphFeed::PumpImpl(const SystemGraphDocument& document,
                         std::int64_t now_ns, std::size_t max_bytes,
                         void* afford_ctx, AffordFn afford, void* send_ctx,
                         SendFn send) {
  // What was started is finished first, even if the structure has changed
  // since: the client then holds a graph, and the newer one follows it.
  if (transfer_) {
    return PumpParts(now_ns, max_bytes, afford_ctx, afford, send_ctx, send);
  }
  if (document.json.empty()) return false;
  std::string update;
  std::string_view message;
  const bool whole = structure_ != document.structure;
  if (whole) {
    if (!structure_.empty() && now_ns - whole_ns_ < kResendNs) {
      Notice(now_ns, afford_ctx, afford, send_ctx, send);
      return false;
    }
    message = document.json;
  } else if (values_ != document.values && now_ns - updated_ns_ >= kUpdateNs) {
    update = "{\"kind\":\"talos.system_graph.update\",\"structure\":\"";
    update += document.structure;
    update += "\",\"values\":";
    update += document.values;
    update += '}';
    message = update;
  } else {
    return false;
  }
  if (message.size() > max_bytes) {
    if (!whole) return false;
    transfer_ = Transfer{.json = document.json,
                         .structure = document.structure,
                         .values = document.values};
    return PumpParts(now_ns, max_bytes, afford_ctx, afford, send_ctx, send);
  }
  if (afford(afford_ctx, message.size())) {
    if (!send(send_ctx, message)) {
      // Whatever the client holds now is unknown: start it over.
      structure_.clear();
      return false;
    }
    structure_ = document.structure;
    values_ = document.values;
    updated_ns_ = sent_ns_ = now_ns;
    if (whole) whole_ns_ = now_ns;
    return false;
  }
  Notice(now_ns, afford_ctx, afford, send_ctx, send);
  return true;
}

// Sends the next part, or returns true when the budget holds it back.
bool GraphFeed::PumpParts(std::int64_t now_ns, std::size_t max_bytes,
                          void* afford_ctx, AffordFn afford, void* send_ctx,
                          SendFn send) {
  Transfer& transfer = *transfer_;
  std::size_t end =
      std::min(transfer.sent_bytes + kPartBytes, transfer.json.size());
  // Never split a UTF-8 character: each part is a text message of its own.
  while (end < transfer.json.size() && end > transfer.sent_bytes + 1 &&
         (static_cast<unsigned char>(transfer.json[end]) & 0xC0u) == 0x80u) {
    --end;
  }
  const bool last = end == transfer.json.size();
  std::string part = "{\"kind\":\"talos.system_graph.part\",\"structure\":\"";
  part += transfer.structure;
  part += "\",\"offset\":";
  part += std::to_string(transfer.sent_bytes);
  part += ",\"last\":";
  part += last ? "true" : "false";
  part += ",\"text\":";
  AppendEscaped(part, std::string_view{transfer.json}.substr(
                          transfer.sent_bytes, end - transfer.sent_bytes));
  part += '}';
  if (part.size() > max_bytes) {
    transfer_.reset();
    return false;
  }
  transfer.waiting = !afford(afford_ctx, part.size());
  if (transfer.waiting) {
    Notice(now_ns, afford_ctx, afford, send_ctx, send);
    return true;
  }
  if (!send(send_ctx, part)) {
    transfer_.reset();
    structure_.clear();
    return false;
  }
  transfer.sent_bytes = end;
  sent_ns_ = now_ns;
  if (last) {
    structure_ = std::move(transfer.structure);
    values_ = std::move(transfer.values);
    updated_ns_ = whole_ns_ = now_ns;
    transfer_.reset();
  }
  return false;
}

std::int64_t GraphFeed::NextDueNs(const SystemGraphDocument& document) const {
  if (transfer_) {
    // The next part is due at once, or when the budget refills, which the
    // caller tracks.
    if (!transfer_->waiting) return sent_ns_;
    return structure_.empty() ? kNeverNs : sent_ns_ + kNoticeNs;
  }
  if (document.json.empty() || structure_.empty()) return kNeverNs;
  const bool whole = structure_ != document.structure;
  if (!whole && values_ == document.values) return kNeverNs;
  return std::min(whole ? whole_ns_ + kResendNs : updated_ns_ + kUpdateNs,
                  sent_ns_ + kNoticeNs);
}

void GraphFeed::Notice(std::int64_t now_ns, void* afford_ctx, AffordFn afford,
                       void* send_ctx, SendFn send) {
  if (structure_.empty() || now_ns - sent_ns_ < kNoticeNs) return;
  const std::string notice =
      "{\"kind\":\"talos.system_graph.deferred\",\"structure\":\"" +
      structure_ + "\"}";
  if (afford(afford_ctx, notice.size()) && send(send_ctx, notice)) {
    sent_ns_ = now_ns;
  }
}

}  // namespace studio
