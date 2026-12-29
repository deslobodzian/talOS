#pragma once

/*
 * The system graph: every node, every topic, and who is on which end.
 *
 * Telemetry frames are FlatBuffers because they are high rate and fixed shape.
 * This is the opposite: a few times a second, structure-heavy, and read by
 * people and agents as much as by the viewer. So it is JSON -- no generated
 * code, no hand-written offset verifier on the receiving end, and `curl
 * localhost:5800/system.json` answers "what is running" without a build step.
 *
 * uint64 values are decimal strings, the same rule the telemetry timestamps
 * follow: JSON numbers are doubles, and a sequence counter or a nanosecond
 * timestamp silently loses precision past 2^53. Values that cannot approach
 * that -- byte counts, capacities, client counts -- stay numbers.
 */

#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "talOS/introspection/names.h"
#include "talOS/introspection/registry.h"

namespace studio {

namespace event = talos::event;
namespace introspect = talos::introspect;
namespace naming = talos::introspect::naming;

// A deadline that never comes: nothing is due.
inline constexpr std::int64_t kNeverNs =
    std::numeric_limits<std::int64_t>::max();

// The graph's version, which Studio's page checks (studio/src/system.ts,
// SYSTEM_GRAPH_VERSION) and refuses, naming both, when it is not its own.
// Bumped when a reader of the old version would draw the wrong conclusion:
// version 2 when sources began stating their far ends (`external`,
// `optional`) and topics their `health`, without which a reader calls
// `/hw/command` orphaned; and whenever the update's value list changes (a fast
// value added, removed or moved), since a page writes an update's values over
// its fast fields by position. //studio/bridge:system_test pins each version's
// value list. A field that is not a fast value, and that a reader may ignore,
// is not a bump.
inline constexpr int kSystemGraphVersion = 3;

// What the bridge itself is doing. It is a participant in the system, not a
// neutral observer: it holds a reader slot on the telemetry topic and it is
// where frames go missing when a client cannot keep up.
struct BridgeStats {
  std::string topic;
  std::size_t clients{0};
  std::uint64_t frames_forwarded{0};
  std::uint64_t invalid{0};
  std::uint64_t ws_drops{0};
  std::uint64_t refused{0};
  std::uint64_t egress_bytes{0};
};

// Where the document's fast values sit: the counters, heartbeats and verdicts
// that change from one refresh to the next. Everything else is the graph's
// structure (see SystemGraphDocument).
using FastSpans = std::vector<std::pair<std::size_t, std::size_t>>;

// Appends one fast value with `append`, recording where it landed.
template <class Append>
void AppendFast(std::string& out, FastSpans* fast, Append&& append) {
  const std::size_t begin = out.size();
  append();
  if (fast != nullptr) fast->emplace_back(begin, out.size());
}

const char* KindName(event::SourceKind kind);
bool IsSubscriber(event::SourceKind kind);

// One row per topic, gathered across every node. This is the view that answers
// the questions worth asking: is anything publishing this, is anyone reading
// it, and is the traffic moving.
struct TopicRow {
  std::string name;
  std::uint32_t message_bytes{0};
  std::vector<std::string> publishers;
  std::vector<std::string> subscribers;
  std::vector<std::string> observers;
  std::uint64_t published{0};
  std::uint64_t received{0};

  // Messages lost: the dropped counts of every end except latest-only
  // watchers (naming::kSourceFlagLatestOnly). A latest-only watcher's count
  // mixes its skips by design with its torn and slot-lost reads in one
  // counter, so none of it is loss this row can claim; its own source entry
  // still carries the whole count.
  std::uint64_t dropped{0};

  // True when any end of this topic said so. `external` applies to the whole
  // topic: the sender of `/hw/command` is the only party that knows its
  // subscriber lives across a UDP link. `optional` exempts only the reader
  // that declared it (and observers when another end is optional), matching
  // naming::LintGraph: `required_reader` tracks whether any non-observer
  // subscriber declared neither `optional` nor `external`.
  bool external{false};
  bool optional{false};
  bool required_reader{false};
};

// What is worth flagging about a topic, in the order a person cares about it.
//
// BRIDGED and UNCONNECTED exist so this list can be honest. `/hw/command` is
// consumed by the RoboRIO over UDP and will never have a shared-memory
// subscriber, and an optional end may be absent by design. Reporting a designed
// dead-end as a fault trains people to ignore the report -- which is worse than
// not having one.
enum class TopicHealth {
  OK,
  ORPHANED,     // Subscribed, and nothing in this system publishes it.
  UNREAD,       // Published, and nothing in this system reads or observes it.
  BRIDGED,      // The absent end is outside talOS; there is nothing to find.
  UNCONNECTED,  // The absent end is declared optional; absence is the design.
  // A non-latest-only end lost messages (TopicRow::dropped).
  LOSSY,
  IDLE,
};

const char* HealthName(TopicHealth health);
TopicHealth HealthOf(const TopicRow& row);
std::vector<TopicRow> TopicsOf(
    const std::vector<introspect::NodeSnapshot>& nodes);

void AppendSource(std::string& out, const introspect::SourceSnapshot& source,
                  FastSpans* fast = nullptr);
void AppendNames(std::string& out, const std::vector<std::string>& names);
void AppendSelection(std::string& out,
                     const introspect::SelectionSnapshot& selection,
                     FastSpans* fast = nullptr);
void AppendNode(std::string& out, const introspect::NodeSnapshot& node,
                std::int64_t wall_ns, std::int64_t monotonic_ns,
                FastSpans* fast = nullptr);
void AppendTopic(std::string& out, const TopicRow& row,
                 FastSpans* fast = nullptr);

struct SystemGraphInput {
  std::vector<introspect::NodeSnapshot> nodes;
  BridgeStats bridge;
  bool registry_available{false};
  std::uint32_t node_capacity{0};
  std::uint32_t source_capacity{0};
  std::int64_t wall_ns{0};
  std::int64_t monotonic_ns{0};
};

// One refresh of the system graph, split so a client can be kept current
// without being re-sent the whole document. `structure` identifies everything
// but the fast values (names, endpoints, pids, capacities: what changes only
// when a node starts, stops or restarts); `values` is the fast values (wall
// time, counters, heartbeats, liveness, selected sources, held outputs, topic
// verdicts) in document order, as a JSON array of the same JSON values the
// document holds.
// A client holding a document of the same structure becomes current by
// writing `values` over its fast fields in that order.
struct SystemGraphDocument {
  std::string json;       // the whole document, with its "structure" id
  std::string structure;  // 16 hex digits
  std::string values;     // "[...]"
  FastSpans fast;         // where in `json` each of `values` sits
};

SystemGraphDocument BuildSystemGraph(const SystemGraphInput& input);
std::string SystemGraphJson(const SystemGraphInput& input);

// What one client has of the system graph, so it is sent the whole document
// only on connect and when the structure changes, and otherwise only the fast
// values, at most every kUpdateNs and only when they changed. A whole
// document goes at most every kResendNs after the first: a node restarting
// faster than that (a crash loop) would otherwise keep the client's budget
// on resending the whole graph; the structure changes in between coalesce
// into the next one. A message the budget cannot afford waits and coalesces:
// the next one carries the latest values. While the client's graph is behind
// and it has heard nothing for kNoticeNs, a small notice tells it its graph
// is deferred, not lost, so it does not mark it stale.
//
// A whole document larger than one send may be goes as consecutive
// `talos.system_graph.part` messages, each a slice of the same refresh's
// document, which the client joins: a robot with many nodes must not lose
// its node list for being large. One part goes per Pump, so the client's
// telemetry takes its turn between parts.
class GraphFeed {
 public:
  // Document bytes per part. Escaped into JSON a part is at most about twice
  // this, so it fits the client's burst and leaves telemetry room beside it.
  static constexpr std::size_t kPartBytes = 16'000;
  static constexpr std::int64_t kUpdateNs = 500'000'000;
  static constexpr std::int64_t kResendNs = 2'000'000'000;
  // Past the update interval, so an update only briefly held (the usual case
  // beside telemetry) arrives without a notice; under Studio's one-second
  // GRAPH_STALE_AFTER_MS, so a rate-deferred graph does not read as stale
  // while notices can spend from the shared bucket (REQ-OPS-36).
  static constexpr std::int64_t kNoticeNs = 750'000'000;

  // `afford(bytes)` says whether a message of that many payload bytes may be
  // sent now; `send(text)` sends one and returns false if it was not sent.
  // A whole document over `max_bytes` goes in parts. Any other message over
  // it can never be afforded: it is not sent, the client gets no notice, and
  // its graph goes stale, which is the truth.
  // Returns true while a message waits for budget, so the caller holds the
  // client's lower-priority traffic and the budget refills for this one.
  template <class Afford, class Send>
  bool Pump(const SystemGraphDocument& document, std::int64_t now_ns,
            std::size_t max_bytes, Afford&& afford, Send&& send) {
    auto call_afford = [&afford](std::size_t bytes) -> bool {
      return afford(bytes);
    };
    auto call_send = [&send](std::string_view text) -> bool {
      return send(text);
    };
    return PumpImpl(
        document, now_ns, max_bytes, &call_afford,
        [](void* ctx, std::size_t bytes) -> bool {
          return (*static_cast<decltype(call_afford)*>(ctx))(bytes);
        },
        &call_send,
        [](void* ctx, std::string_view text) -> bool {
          return (*static_cast<decltype(call_send)*>(ctx))(text);
        });
  }

  // The earliest instant Pump would send something `document` holds that it
  // has not, once a waiting interval ends (whole resend, update, notice);
  // kNeverNs when the client holds it. A message deferred only for budget
  // is due when the budget refills, which the caller tracks.
  std::int64_t NextDueNs(const SystemGraphDocument& document) const;

 private:
  using AffordFn = bool (*)(void*, std::size_t);
  using SendFn = bool (*)(void*, std::string_view);

  bool PumpImpl(const SystemGraphDocument& document, std::int64_t now_ns,
                std::size_t max_bytes, void* afford_ctx, AffordFn afford,
                void* send_ctx, SendFn send);
  bool PumpParts(std::int64_t now_ns, std::size_t max_bytes, void* afford_ctx,
                 AffordFn afford, void* send_ctx, SendFn send);
  void Notice(std::int64_t now_ns, void* afford_ctx, AffordFn afford,
              void* send_ctx, SendFn send);

  // A whole document being sent in parts: a copy, since the bridge rebuilds
  // its own each refresh and every part must come from the same one.
  struct Transfer {
    std::string json;
    std::string structure;
    std::string values;
    std::size_t sent_bytes{0};
    bool waiting{false};  // the budget held the next part back
  };
  std::optional<Transfer> transfer_;
  std::string structure_;  // empty until the client holds a document
  std::string values_;
  std::int64_t updated_ns_{0};
  std::int64_t sent_ns_{0};
  std::int64_t whole_ns_{0};
};

}  // namespace studio
