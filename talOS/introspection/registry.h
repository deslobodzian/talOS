#pragma once

// Live node registry: one shared-memory segment holding fixed NodeRecord slots.
// Nodes claim a slot at startup and publish manifests, heartbeats, counters,
// Target selections, wake loss, and flags. Readers map read-only without locks,
// using generation + sample_seq seqlocks. Layout version is in kRegistryPath.

#if !defined(_WIN32)
#include <sys/stat.h>
#endif

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "talOS/events/manifest.h"
#include "talOS/introspection/names.h"
#include "talOS/process/realtime_outcome.h"

namespace talos::introspect {

// Bumped on any shared-memory layout change; encoded in kRegistryPath.
inline constexpr std::uint32_t kRegistryVersion = 7;
inline constexpr const char* kRegistryPath = "/talos_registry.7";
inline constexpr unsigned int kRegistryMode = 0666;
inline constexpr std::uint64_t kMagic = 0x74616c4f53726567ull;  // "talOSreg"

inline constexpr std::size_t kMaxNodes = 32;
inline constexpr std::size_t kMaxSourcesPerNode = 64;
inline constexpr std::size_t kMaxSelectionsPerNode = 4;
inline constexpr std::size_t kMaxSelectionSources = 8;
inline constexpr std::size_t kMaxNameBytes = event::MAX_SOURCE_NAME + 1;
inline constexpr std::size_t kMaxTargetBytes = 128;
inline constexpr std::size_t kNodeRecordAlignBytes = 64;

inline constexpr std::chrono::seconds kLivenessTimeout{5};
inline constexpr std::chrono::seconds kConstructionTimeout{30};
inline constexpr std::chrono::milliseconds kRegistryLockWait{5000};

enum class SlotState : std::uint64_t { FREE = 0, CLAIMING = 1, ACTIVE = 2 };

// NodeRecord::flags bit layout (verified by static_assert in registry.cc).
inline constexpr std::uint32_t kFlagSimulation = 1u << 0;
inline constexpr std::uint32_t kFlagReplay = 1u << 1;
inline constexpr std::uint32_t kFlagConstructing = 1u << 2;
inline constexpr std::uint32_t kFlagRecorderFailed = 1u << 3;
inline constexpr std::uint32_t kFlagLogCapped = 1u << 4;
inline constexpr std::uint32_t kFlagRealtimeShift = 5;
inline constexpr std::uint32_t kFlagRealtimeMask = 0xFFu << kFlagRealtimeShift;
inline constexpr std::uint32_t kFlagOutputsHeld = 1u << 13;
inline constexpr std::uint32_t kFlagLogGap = 1u << 14;
inline constexpr std::uint32_t kFlagQuiesced = 1u << 15;

// Encodes/decodes process::RealtimeOutcome in kFlagRealtimeMask.
std::uint32_t RealtimeFlags(const process::RealtimeOutcome& outcome);
std::optional<process::RealtimeOutcome> RealtimeOf(std::uint32_t flags);

// One registered event source; descriptive fields are immutable once ACTIVE.
struct SourceRecord {
  std::uint16_t id;
  std::uint16_t kind;  // event::SourceKind
  std::uint32_t message_bytes;
  std::uint32_t alignment;
  std::uint32_t flags;  // naming::kSourceFlag*
  std::int64_t period_ns;
  char name[kMaxNameBytes];
  std::atomic<std::uint64_t> events;
  std::atomic<std::uint64_t> dropped;
  std::atomic<std::uint64_t> sequence;
  std::atomic<std::int64_t> last_monotonic_ns;
  std::atomic<std::int64_t> last_latency_ns;
  std::atomic<std::int64_t> max_latency_ns;
  std::atomic<std::int64_t> last_exec_ns;
  std::atomic<std::int64_t> max_exec_ns;
  std::atomic<std::uint64_t> timer_overrun_count;
};

// One talos::Target's policy sources and last selected index (-1 for none).
struct SelectionRecord {
  std::uint32_t source_count;
  std::uint32_t declared_source_count;
  char sources[kMaxSelectionSources][kMaxNameBytes];
  std::atomic<std::int32_t> selected;
};

// One node slot, cache-line aligned to avoid false sharing across nodes.
struct alignas(kNodeRecordAlignBytes) NodeRecord {
  std::atomic<std::uint64_t> state;
  std::atomic<std::uint64_t> generation;
  std::atomic<std::int64_t> heartbeat_monotonic_ns;
  std::atomic<std::uint32_t> source_count;
  std::atomic<std::uint32_t> flags;
  // Updated from the loop thread at every dispatch, outside sample_seq.
  std::atomic<std::uint64_t> dispatch_count;
  std::atomic<std::uint32_t> declared_source_count;
  // Seqlock bracketing each refresh sample (odd while landing, even stable).
  std::atomic<std::uint32_t> sample_seq;
  std::int64_t start_wall_ns;
  std::atomic<std::uint64_t> pid;
  // Process word above kProcessPidBits (start time + pid namespace).
  std::atomic<std::uint64_t> pid_start;
  std::uint64_t session_id;
  char name[kMaxNameBytes];
  char target[kMaxTargetBytes];
  SourceRecord sources[kMaxSourcesPerNode];
  std::atomic<std::uint32_t> selection_count;
  std::atomic<std::uint32_t> declared_selection_count;
  SelectionRecord selections[kMaxSelectionsPerNode];
  // Cumulative wake-channel loss since claim (REQ-OPS-43).
  std::atomic<std::uint64_t> wake_failures;
  std::atomic<std::uint64_t> stalled_arms;
  std::atomic<std::uint64_t> wake_fallbacks;
};

struct RegistryHeader {
  // Initialized under RegistryLock; kMagic is release-stored last.
  std::atomic<std::uint64_t> magic;
  std::uint32_t version;
  std::uint32_t node_capacity;
  std::uint32_t source_capacity;
  std::uint32_t node_record_bytes;
  std::uint32_t source_record_bytes;
  std::uint32_t reserved;
  NodeRecord nodes[kMaxNodes];
};

std::int64_t wall_now_ns();
std::int64_t monotonic_now_ns();
void copy_name(char* destination, std::size_t capacity, std::string_view value);
std::string read_name(const char* value, std::size_t capacity);

// Startup-only fault-injection seams (null in production).
struct RegistryTestHooks {
  void (*initializing)(RegistryHeader*){nullptr};
  void (*mapped)(RegistryHeader*){nullptr};
  void (*claiming)(NodeRecord*){nullptr};
  void (*lock_file_opened)(){nullptr};
  void (*releasing)(NodeRecord*){nullptr};
};

// Serializes registry writers (readers never lock; launcher locks enclose it).
class RegistryLock {
 public:
  explicit RegistryLock(const std::string& mapped_path);
  RegistryLock(const std::string& mapped_path,
               std::optional<std::chrono::milliseconds> wait,
               const RegistryTestHooks* test_hooks = nullptr);
  ~RegistryLock();
  RegistryLock(const RegistryLock&) = delete;
  RegistryLock& operator=(const RegistryLock&) = delete;

 private:
  int fd_{-1};
};
class RegistryMapping {
 public:
  explicit RegistryMapping(std::string_view path = kRegistryPath,
                           bool read_only = false,
                           const RegistryTestHooks* test_hooks = nullptr);
  RegistryMapping(std::string_view path, const RegistryLock& held,
                  const RegistryTestHooks* test_hooks = nullptr);
  ~RegistryMapping();
  RegistryMapping(const RegistryMapping&) = delete;
  RegistryMapping& operator=(const RegistryMapping&) = delete;
  RegistryMapping(RegistryMapping&& other) noexcept;
  RegistryMapping& operator=(RegistryMapping&& other) noexcept;
  RegistryHeader* header() const { return header_; }
  const std::string& path() const { return path_; }
  static void unlink(std::string_view path = kRegistryPath);

 private:
  void map(bool read_only, const RegistryTestHooks* test_hooks);
  std::string path_;
  RegistryHeader* header_{nullptr};
#if defined(_WIN32)
  void* mapping_handle_{nullptr};
#endif
};

void PrepareRegistry(std::string_view path = kRegistryPath,
                     std::chrono::milliseconds lock_wait = kRegistryLockWait);
bool RemoveRegistryUnlessHeld(std::uint64_t session_id,
                              std::string_view path = kRegistryPath);

// One node's RAII claim on a registry slot.
class NodeRegistration {
 public:
  struct Identity {
    std::string name;
    std::string target;
    std::uint64_t session_id{0};
    std::uint32_t flags{0};
  };

  explicit NodeRegistration(Identity identity,
                            std::string_view path = kRegistryPath,
                            const RegistryTestHooks* test_hooks = nullptr);
  ~NodeRegistration();
  NodeRegistration(const NodeRegistration&) = delete;
  NodeRegistration& operator=(const NodeRegistration&) = delete;

  void publish(const event::Manifest& manifest);

  // Templated on the attribute range so registry.h does not depend on
  // describe.h (elements carry `.topic`, `.flags`, and optional `.source_id`).
  template <typename Attributes>
  void publish(const event::Manifest& manifest, const Attributes& attributes,
               std::span<const std::uint32_t> source_flags = {}) {
    std::array<std::uint32_t, kMaxSourcesPerNode> resolved{};
    const std::size_t n = std::min(manifest.size(), kMaxSourcesPerNode);
    for (std::size_t i = 0; i < n; ++i) {
      std::uint32_t f = i < source_flags.size() ? source_flags[i] : 0u;
      for (const auto& a : attributes) {
        if constexpr (requires { a.source_id; }) {
          if (a.source_id.has_value()) {
            if (*a.source_id == manifest[i].id) f |= a.flags;
            continue;
          }
        }
        if (a.topic == manifest[i].name) f |= a.flags;
      }
      resolved[i] = f;
    }
    write_sources(manifest, {resolved.data(), n});
  }

  // Templated on the selection range so registry.h does not depend on
  // reporter.h (elements carry `.sources`).
  template <typename Selections>
  void publish_selections(const Selections& selections) {
    if (!owns_slot()) return;
    std::uint32_t total = 0;
    for (const auto& selection : selections) {
      if (total < kMaxSelectionsPerNode) {
        SelectionRecord& rec = record_->selections[total];
        std::uint32_t declared = 0;
        for (const auto& source : selection.sources) {
          if (declared < kMaxSelectionSources) {
            copy_name(rec.sources[declared], kMaxNameBytes, source);
          }
          ++declared;
        }
        finish_selection(rec, declared);
      }
      ++total;
    }
    commit_selections(total);
  }

  void begin_sample();
  void end_sample();
  void heartbeat();
  void set_dispatch_count(std::uint64_t count);
  void set_source(std::uint32_t index, std::uint64_t events,
                  std::uint64_t dropped, std::uint64_t sequence,
                  std::int64_t last_monotonic_ns, std::int64_t last_latency_ns,
                  std::int64_t max_latency_ns, std::int64_t last_exec_ns = 0,
                  std::int64_t max_exec_ns = 0,
                  std::uint64_t timer_overrun_count = 0);
  std::int64_t source_max_latency_ns(std::uint32_t index) const;
  void set_selected(std::uint32_t index, std::int32_t selected);
  void set_wake_loss(std::uint64_t wake_failures, std::uint64_t stalled_arms,
                     std::uint64_t wake_fallbacks);
  void set_recording(bool failed, bool capped, bool gap);
  void set_outputs_held(bool held);
  void set_realtime(const process::RealtimeOutcome& outcome);
  void note_realtime_refused(std::uint8_t steps);
  void activate();
  void mark_quiesced();

  struct FlagsWord {
    std::atomic<std::uint32_t>* flags{nullptr};
    const std::atomic<std::uint64_t>* generation{nullptr};
    std::uint64_t claimed{0};
  };
  FlagsWord flags_word() noexcept;

  const std::string& name() const { return identity_.name; }
  std::size_t slot() const;

 private:
  NodeRegistration(Identity identity, std::string_view path,
                   const RegistryTestHooks* test_hooks,
                   const RegistryLock& held);
  bool owns_slot() const noexcept;
  void write_sources(const event::Manifest& manifest,
                     std::span<const std::uint32_t> resolved_flags);
  static void finish_selection(SelectionRecord& record, std::uint32_t declared);
  void commit_selections(std::uint32_t total);
  void check_names(const event::Manifest& manifest);
  void release();

  RegistryMapping mapping_;
  Identity identity_;
  NodeRecord* record_{nullptr};
  std::uint64_t generation_{0};
  std::uint64_t pid_{0};
  bool names_checked_{false};
  void (*releasing_hook_)(NodeRecord*){nullptr};
};

// --- reading ---------------------------------------------------------------

struct SourceSnapshot {
  std::uint16_t id{0};
  event::SourceKind kind{event::SourceKind::TIMER};
  std::string name;
  std::uint32_t message_bytes{0};
  std::uint32_t alignment{0};
  std::uint32_t flags{0};
  std::int64_t period_ns{0};
  std::uint64_t events{0};
  std::uint64_t dropped{0};
  std::uint64_t sequence{0};
  std::int64_t last_monotonic_ns{0};
  std::int64_t last_latency_ns{0};
  std::int64_t max_latency_ns{0};
  std::int64_t last_exec_ns{0};
  std::int64_t max_exec_ns{0};
  std::uint64_t timer_overrun_count{0};

  bool external() const { return (flags & naming::kSourceFlagExternal) != 0; }
  bool optional() const { return (flags & naming::kSourceFlagOptional) != 0; }
  bool observer() const { return (flags & naming::kSourceFlagObserver) != 0; }
  bool latest_only() const;
};

struct SelectionSnapshot {
  std::vector<std::string> sources;
  std::uint32_t declared_source_count{0};
  std::int32_t selected{-1};

  std::optional<std::string> selected_source() const;
};

struct DeliveryLoss {
  std::uint64_t wake_failures{0};
  std::uint64_t stalled_arms{0};
  std::uint64_t wake_fallbacks{0};
  std::uint64_t requests_skipped{0};

  bool any() const;
};

bool IsRequestRead(event::SourceKind kind, std::string_view name);
DeliveryLoss DeliveryLossOf(const NodeRecord& record);

struct NodeSnapshot {
  std::size_t slot{0};
  std::string name;
  std::string target;
  std::uint64_t pid{0};
  std::uint64_t session_id{0};
  std::uint64_t generation{0};
  std::uint64_t dispatch_count{0};
  std::int64_t start_wall_ns{0};
  std::int64_t heartbeat_monotonic_ns{0};
  std::uint32_t flags{0};
  std::uint32_t declared_source_count{0};
  bool alive{false};
  std::vector<SourceSnapshot> sources;
  std::uint32_t declared_selection_count{0};
  std::vector<SelectionSnapshot> selections;
  std::uint64_t wake_failures{0};
  std::uint64_t stalled_arms{0};
  std::uint64_t wake_fallbacks{0};

  std::optional<process::RealtimeOutcome> realtime() const;
  bool outputs_held() const { return (flags & kFlagOutputsHeld) != 0; }
  bool log_gap() const { return (flags & kFlagLogGap) != 0; }
  bool quiesced() const { return (flags & kFlagQuiesced) != 0; }
  DeliveryLoss delivery_loss() const;
};

// Lock-free read-only view of the live registry.
class RegistryReader {
 public:
  explicit RegistryReader(std::string_view path = kRegistryPath);
  static std::optional<RegistryReader> open(
      std::string_view path = kRegistryPath);

  std::uint32_t node_capacity() const;
  std::uint32_t source_capacity() const;
  std::vector<NodeSnapshot> held_rows() const;
  std::vector<NodeSnapshot> nodes() const;

 private:
  RegistryMapping mapping_;
};

}  // namespace talos::introspect
