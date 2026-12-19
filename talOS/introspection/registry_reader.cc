#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <exception>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "talOS/events/manifest.h"
#include "talOS/introspection/names.h"
#include "talOS/introspection/registry.h"
#include "talOS/process/realtime_outcome.h"
#include "talOS/rtms/process_liveness.h"

namespace talos::introspect {

namespace {

constexpr std::int64_t kLivenessTimeoutNs =
    std::chrono::nanoseconds{kLivenessTimeout}.count();
constexpr int kRowStabilityAttempts = 2;
constexpr int kSeqlockMaxAttempts = 4;

struct StableRow {
  NodeSnapshot node;
  std::uint64_t claimant{0};
};

NodeSnapshot CopyNodeRecord(const NodeRecord& record, std::size_t slot) {
  NodeSnapshot node;
  node.slot = slot;
  node.name = read_name(record.name, kMaxNameBytes);
  node.target = read_name(record.target, kMaxTargetBytes);
  node.pid = record.pid.load(std::memory_order_relaxed);
  node.session_id = record.session_id;
  node.start_wall_ns = record.start_wall_ns;
  // Acquire pairs with activate() (clearing kFlagConstructing after publish()
  // and publish_selections()) and mark_quiesced(), so readers observing those
  // transitions also observe the published heartbeat, sources, and selections.
  node.flags = record.flags.load(std::memory_order_acquire);
  node.heartbeat_monotonic_ns =
      record.heartbeat_monotonic_ns.load(std::memory_order_relaxed);
  node.dispatch_count = record.dispatch_count.load(std::memory_order_relaxed);
  node.declared_source_count =
      record.declared_source_count.load(std::memory_order_relaxed);
  node.wake_failures = record.wake_failures.load(std::memory_order_relaxed);
  node.stalled_arms = record.stalled_arms.load(std::memory_order_relaxed);
  node.wake_fallbacks = record.wake_fallbacks.load(std::memory_order_relaxed);

  // Acquire pairs with publish(): a visible count means the records it
  // describes are visible too.
  const std::uint32_t count =
      record.source_count.load(std::memory_order_acquire);
  const std::uint32_t bounded =
      count > kMaxSourcesPerNode
          ? static_cast<std::uint32_t>(kMaxSourcesPerNode)
          : count;

  node.sources.reserve(bounded);
  for (std::uint32_t s = 0; s < bounded; ++s) {
    const SourceRecord& source = record.sources[s];
    SourceSnapshot out;
    out.id = source.id;
    out.kind = static_cast<event::SourceKind>(source.kind);
    out.name = read_name(source.name, kMaxNameBytes);
    out.message_bytes = source.message_bytes;
    out.alignment = source.alignment;
    out.flags = source.flags;
    out.period_ns = source.period_ns;
    out.events = source.events.load(std::memory_order_relaxed);
    out.dropped = source.dropped.load(std::memory_order_relaxed);
    out.sequence = source.sequence.load(std::memory_order_relaxed);
    out.last_monotonic_ns =
        source.last_monotonic_ns.load(std::memory_order_relaxed);
    out.last_latency_ns =
        source.last_latency_ns.load(std::memory_order_relaxed);
    out.max_latency_ns = source.max_latency_ns.load(std::memory_order_relaxed);
    out.last_exec_ns = source.last_exec_ns.load(std::memory_order_relaxed);
    out.max_exec_ns = source.max_exec_ns.load(std::memory_order_relaxed);
    out.timer_overrun_count =
        source.timer_overrun_count.load(std::memory_order_relaxed);
    node.sources.push_back(std::move(out));
  }

  // Acquire pairs with publish_selections(), as source_count does above.
  const std::uint32_t selections =
      record.selection_count.load(std::memory_order_acquire);
  const std::uint32_t held =
      selections > kMaxSelectionsPerNode
          ? static_cast<std::uint32_t>(kMaxSelectionsPerNode)
          : selections;
  node.declared_selection_count =
      record.declared_selection_count.load(std::memory_order_relaxed);
  node.selections.reserve(held);
  for (std::uint32_t t = 0; t < held; ++t) {
    const SelectionRecord& selection = record.selections[t];
    SelectionSnapshot out;
    const std::uint32_t names =
        selection.source_count > kMaxSelectionSources
            ? static_cast<std::uint32_t>(kMaxSelectionSources)
            : selection.source_count;
    out.sources.reserve(names);
    for (std::uint32_t s = 0; s < names; ++s) {
      out.sources.push_back(read_name(selection.sources[s], kMaxNameBytes));
    }
    out.declared_source_count = selection.declared_source_count;
    out.selected = selection.selected.load(std::memory_order_relaxed);
    node.selections.push_back(std::move(out));
  }
  return node;
}

// Seqlock read of one slot: an odd sequence means a refresh is landing, and a
// sequence that moved across the copy means one landed mid-copy. Bounded
// retries degrade to one plain copy so a writer that died mid-sample never
// wedges a viewer.
std::optional<NodeSnapshot> CopyStable(const NodeRecord& record,
                                       std::size_t slot) {
  if (record.state.load(std::memory_order_acquire) !=
      static_cast<std::uint64_t>(SlotState::ACTIVE)) {
    return std::nullopt;
  }
  const auto generation = record.generation.load(std::memory_order_acquire);
  const int last_attempt = kSeqlockMaxAttempts - 1;
  for (int attempt = 0; attempt < kSeqlockMaxAttempts; ++attempt) {
    const std::uint32_t before =
        record.sample_seq.load(std::memory_order_acquire);
    // Retain the bounded plain-copy fallback for a stalled sample writer.
    if ((before & 1u) != 0u && attempt < last_attempt) continue;
    NodeSnapshot node = CopyNodeRecord(record, slot);
    std::atomic_thread_fence(std::memory_order_acquire);
    if (record.state.load(std::memory_order_acquire) !=
            static_cast<std::uint64_t>(SlotState::ACTIVE) ||
        record.generation.load(std::memory_order_acquire) != generation) {
      return std::nullopt;
    }
    if (attempt == last_attempt ||
        record.sample_seq.load(std::memory_order_relaxed) == before) {
      return node;
    }
  }
  return std::nullopt;
}

// Generation-verified, seqlock-copied snapshot of one ACTIVE slot together
// with its claimant process word.
std::optional<StableRow> ReadStableRow(const NodeRecord& record,
                                       std::size_t slot) {
  for (int attempt = 0; attempt < kRowStabilityAttempts; ++attempt) {
    if (record.state.load(std::memory_order_acquire) !=
        static_cast<std::uint64_t>(SlotState::ACTIVE)) {
      return std::nullopt;
    }
    const std::uint64_t generation =
        record.generation.load(std::memory_order_acquire);
    auto node = CopyStable(record, slot);
    const std::uint64_t claimant =
        (record.pid_start.load(std::memory_order_relaxed) << kProcessPidBits) |
        record.pid.load(std::memory_order_relaxed);
    std::atomic_thread_fence(std::memory_order_acquire);
    if (!node ||
        record.state.load(std::memory_order_acquire) !=
            static_cast<std::uint64_t>(SlotState::ACTIVE) ||
        record.generation.load(std::memory_order_acquire) != generation) {
      continue;
    }
    node->generation = generation;
    return StableRow{std::move(*node), claimant};
  }
  return std::nullopt;
}

}  // namespace

bool SourceSnapshot::latest_only() const {
  return (flags & naming::kSourceFlagLatestOnly) != 0;
}

std::optional<std::string> SelectionSnapshot::selected_source() const {
  if (selected < 0) return std::nullopt;
  const auto index = static_cast<std::size_t>(selected);
  if (index < sources.size()) return sources[index];
  return "#" + std::to_string(index);
}

bool DeliveryLoss::any() const {
  return (wake_failures | stalled_arms | wake_fallbacks | requests_skipped) !=
         0;
}

bool IsRequestRead(event::SourceKind kind, std::string_view name) {
  return (kind == event::SourceKind::FETCHER ||
          kind == event::SourceKind::WATCHER) &&
         naming::IsHardwareRequest(name);
}

DeliveryLoss DeliveryLossOf(const NodeRecord& record) {
  DeliveryLoss loss{
      .wake_failures = record.wake_failures.load(std::memory_order_relaxed),
      .stalled_arms = record.stalled_arms.load(std::memory_order_relaxed),
      .wake_fallbacks = record.wake_fallbacks.load(std::memory_order_relaxed)};
  const std::uint32_t count =
      record.source_count.load(std::memory_order_acquire);
  for (std::uint32_t s = 0; s < count && s < kMaxSourcesPerNode; ++s) {
    const SourceRecord& source = record.sources[s];
    if (IsRequestRead(
            static_cast<event::SourceKind>(source.kind),
            std::string_view{source.name,
                             ::strnlen(source.name, kMaxNameBytes)})) {
      loss.requests_skipped += source.dropped.load(std::memory_order_relaxed);
    }
  }
  return loss;
}

std::optional<process::RealtimeOutcome> NodeSnapshot::realtime() const {
  return RealtimeOf(flags);
}

DeliveryLoss NodeSnapshot::delivery_loss() const {
  DeliveryLoss loss{.wake_failures = wake_failures,
                    .stalled_arms = stalled_arms,
                    .wake_fallbacks = wake_fallbacks};
  for (const SourceSnapshot& source : sources) {
    if (IsRequestRead(source.kind, source.name)) {
      loss.requests_skipped += source.dropped;
    }
  }
  return loss;
}

RegistryReader::RegistryReader(std::string_view path)
    : mapping_{path, /*read_only=*/true} {}

std::optional<RegistryReader> RegistryReader::open(std::string_view path) {
  try {
    return RegistryReader{path};
  } catch (const std::exception&) {
    return std::nullopt;
  }
}

std::uint32_t RegistryReader::node_capacity() const {
  return mapping_.header()->node_capacity;
}

std::uint32_t RegistryReader::source_capacity() const {
  return mapping_.header()->source_capacity;
}

std::vector<NodeSnapshot> RegistryReader::held_rows() const {
  std::vector<NodeSnapshot> out;
  const RegistryHeader* header = mapping_.header();
  const std::int64_t now = monotonic_now_ns();
  for (std::size_t i = 0; i < kMaxNodes; ++i) {
    auto row = ReadStableRow(header->nodes[i], i);
    if (!row) continue;
    if (now - row->node.heartbeat_monotonic_ns >= kLivenessTimeoutNs ||
        !talos::ProcessWordAlive(row->claimant)) {
      continue;
    }
    row->node.alive = (row->node.flags & kFlagConstructing) == 0;
    out.push_back(std::move(row->node));
  }
  return out;
}

std::vector<NodeSnapshot> RegistryReader::nodes() const {
  std::vector<NodeSnapshot> out;
  const RegistryHeader* header = mapping_.header();
  const std::int64_t now = monotonic_now_ns();
  for (std::size_t i = 0; i < kMaxNodes; ++i) {
    auto row = ReadStableRow(header->nodes[i], i);
    if (!row) continue;
    // A crashed owner's heartbeat stays fresh for kLivenessTimeout, so its
    // process is checked too, matching the claim sweep.
    row->node.alive =
        now - row->node.heartbeat_monotonic_ns < kLivenessTimeoutNs &&
        (row->node.flags & kFlagConstructing) == 0 &&
        talos::ProcessWordAlive(row->claimant);
    out.push_back(std::move(row->node));
  }
  return out;
}

}  // namespace talos::introspect
