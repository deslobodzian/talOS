#pragma once

/*
 * Real Time Messaging System (RTMS)
 * RTMS is a shared memory single producer multiple consumer IPC method.
 * Implementation is based on
 * https://csg.csail.mit.edu/6.823S17/StudyMaterials/quiz3/handouts/handout13-queue.pdf
 */

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>

#include "talOS/memory/shared_memory_ptr.h"
#include "talOS/rtms/rtms_layout.h"
#include "talOS/rtms/wake.h"
#include "talOS/schema/identity.h"

namespace talos::memory {
class ShmNameLock;
}  // namespace talos::memory

namespace talos::rtms_test {
class RegistrationPeer;  // ring_registration_test.cc
}  // namespace talos::rtms_test

// Ring buffer queue over one named shared-memory segment.
//
// Schema identity. The creator writes its schema name and hash into the
// header; every later attach with a different hash throws, naming both
// types, even when the sizes agree.
//
// Segment lifetime. Under the
// launcher a session owns every declared topic (session_owner): it creates
// each segment under the name's creation lock (ShmNameLock) and unlinks it
// when the session ends. Standalone queues (tools, tests) create on first
// open and unlink on last close via the kLifetimeClosing claimant protocol:
// live claimants are waited for rather than superseded, dead claimants are
// reclaimed safely under UnlinkIfSame(), and a session owner replaces a
// standalone segment only as its claimant (existing holders keep their
// mapping until close).
class RTMSQueue {
 public:
  RTMSQueue(std::string_view path, std::size_t message_size,
            std::size_t message_alignment,
            const talos::schema::Identity& schema,
            std::size_t slots = MAX_SLOTS, RTMSOptions options = RTMSOptions{});

  RTMSQueue(RTMSQueue&& other) noexcept;
  RTMSQueue& operator=(RTMSQueue&& other) noexcept;
  ~RTMSQueue();

  RTMSQueue(const RTMSQueue&) = delete;
  RTMSQueue& operator=(const RTMSQueue&) = delete;

  std::uint64_t minimum_read_position() const;
  // Claims a reader slot for this process. When none is free, slots held by
  // processes that no longer exist are freed first. The queue keeps the
  // state word it claimed the slot with: once the slot holds another,
  // read_next() reports INACTIVE rather than share another claimant's cursor.
  std::optional<std::size_t> register_reader();
  // Frees reader slot `id` if this queue claimed it and still holds it.
  void release_reader(std::size_t id) noexcept;

  // Wake channel. Records the wake receiver for
  // a reader slot this queue holds; 0 disables.
  void set_reader_wake(std::size_t reader_id, std::uint64_t wake_id);
  // Asks to be notified on the next publication, then reports whether the
  // reader is caught up: true means read_next() would return EMPTY and it is
  // safe to block on the receiver; false means there is something to read
  // (or the slot is no longer held: INACTIVE), so read instead of blocking.
  bool arm_wake(std::size_t reader_id);
  // Notifications this queue object has sent as a writer (process-local).
  std::uint64_t wakes_sent() const { return wakes_sent_; }
  // Of those, the ones lost for a reason other than the receiver being gone
  // (WakeOutcome::FAILED). Process-local; safe to read from any thread while
  // publishing.
  std::uint64_t wake_failures() const {
    return wake_failures_.load(std::memory_order_relaxed);
  }
  int wake_sender_fd() const noexcept { return wake_sender_.fd(); }
  // Frees every reader slot whose claiming process has died. Returns how
  // many it freed.
  std::size_t reclaim_dead_readers();
  // Samples the host monotonic clock used by the platform's event Poller.
  WriteStatus write(std::span<const std::byte> message);
  // Explicit timestamp for simulated/replayed publications on their timeline.
  WriteStatus write(std::span<const std::byte> message,
                    std::int64_t publish_time_ns);

  // Copies the next message for `reader_id` into `destination` and reports
  // its sequence, publication time, and how many messages were skipped.
  // Safe against a writer that laps the reader via seqlock validation over
  // uniform 8-byte atomic slot words; payload and publish_time_ns are
  // accepted under the same validity check.
  ReadResult read_next(std::uint64_t reader_id,
                       std::span<std::byte> destination, MessageInfo& info);

  // Advances a held reader slot's cursor to the current writer head and
  // returns how many frames were skipped (0 if already caught up or not held).
  // Used to recover cleanly after ReadResult::TORN without double-counting.
  std::uint64_t advance_reader_to_head(std::uint64_t reader_id);

  std::uint64_t writer_sequence() const {
    return header_->writer.sequence.load(std::memory_order_acquire);
  }

  std::uint64_t reader_sequence(std::uint64_t reader_id) const {
    if (header_ == nullptr || reader_id >= MAX_READERS) return 0;
    return header_->readers[reader_id].sequence.load(std::memory_order_acquire);
  }

  std::uint64_t slots() const { return slots_; }
  std::size_t message_size() const { return message_size_; }
  std::string_view path() const { return path_; }
  // The schema the segment's creator recorded.
  std::string_view schema_name() const;
  std::uint64_t schema_hash() const { return header_->schema_hash; }
  bool session_owned() const {
    return (header_->lifetime.load(std::memory_order_acquire) &
            kLifetimeSessionOwned) != 0;
  }

 private:
  // Runs register_reader()'s claim and activate steps with writes between
  // them, and installs lifecycle test hooks (ring_registration_test.cc).
  friend class talos::rtms_test::RegistrationPeer;

  // Number of times a read retries when the writer laps it mid-read.
  static constexpr int MAX_READ_ATTEMPTS = 8;

  // Test-only hooks and wait bounds (null / production defaults outside
  // ring_registration_test.cc, mutated only via RegistrationPeer).
  static void (*on_reclaim_wait_)(std::uint64_t segment_id, int wait_count);
  static void (*on_unlink_verified_)(std::uint64_t segment_id);
  static void (*on_session_claimed_)(std::uint64_t segment_id);
  static void (*on_segment_created_)();
  static void (*on_name_lock_wait_)();
  static void (*on_outright_unlink_)(const char* name);
  // The one place open() unlinks a name without checking which segment it
  // holds: a failed creator's object (through abandon_creation), and an
  // unreadable/foreign/previous-session object replaced by a session owner.
  // Each caller holds the name's creation lock.
  static void UnlinkOutright(const char* name) noexcept;
  static int name_lock_wait_attempts_;
  static int claimant_wait_attempts_;

  // Whether reader slot `reader_id` still holds the word this queue claimed
  // it with (false in a forked child). Forgets lost registrations.
  bool holds_reader(std::uint64_t reader_id);

  // A session owner's first step under the name's creation lock: makes the
  // name free for the session's segment, replacing standalone segments only
  // as their claimant.
  void replace_for_session(talos::memory::ShmNameLock& lock);
  // Maps the segment (creating when absent), initializes or validates the
  // header, and joins its lifetime.
  void open(const talos::schema::Identity& schema);
  // Leaves the segment's lifetime and unlinks when owning or last holder.
  void close() noexcept;

  // register_reader()'s two steps: claim a free slot as CLAIMING at the
  // writer's current sequence, then mark it ACTIVE (advancing past lapped
  // writes if the writer wrapped while CLAIMING).
  std::optional<std::uint64_t> claim_reader_slot(std::size_t reader_id);
  bool activate_reader_slot(std::size_t reader_id, std::uint64_t current);

  // Chooses the next sequence for `reader` and populates `info.sequence` /
  // `info.dropped`. Returns false when caught up.
  bool select_sequence(const Reader& reader, MessageInfo& info) const;

  // True when the writer has not reached the slot backing `message_sequence`.
  bool slot_still_valid(std::uint64_t message_sequence) const;

  std::byte* slot_address(std::uint64_t message_sequence);

  // Notifies the wake receiver of each reader slot in `mask` that has one.
  void notify_readers(std::uint64_t mask);
  // Wakes every slot with a receiver when a writer newly claims the topic.
  void wake_all_readers();

  std::string path_{""};
  std::uint64_t slots_{0};
  std::uint64_t message_size_{0};
  std::uint64_t message_alignment_{0};
  std::uint64_t data_offset_{0};
  std::uint64_t publish_time_offset_{0};
  std::uint64_t stride_{0};
  std::uint64_t total_bytes_{0};

  RTMSOptions options_{};

  RTMSHeader* header_{nullptr};
  SharedMemoryPtr ptr_;
  bool counted_{false};  // this queue holds one count of header_->lifetime
  std::uint64_t owner_process_{0};  // process word that opened this attachment
  // The process's fork generation when this attachment was opened: a forked
  // child's copy differs, refusing writes, reads, and wake arms without a
  // syscall.
  std::uint64_t fork_generation_{0};
  bool opened_here() const;
  // State word register_reader() claimed each slot with, 0 when unheld.
  std::array<std::uint64_t, MAX_READERS> registered_{};
  // As a writer: one shared unconnected datagram wake sender, precomputed
  // per-slot reader targets, and delivery counts.
  talos::WakeSender wake_sender_{};
  std::array<talos::WakeTarget, MAX_READERS> wake_targets_{};
  std::uint64_t wakes_sent_{0};
  std::atomic<std::uint64_t> wake_failures_{0};
};
