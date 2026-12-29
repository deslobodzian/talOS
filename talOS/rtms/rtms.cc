#include "talOS/rtms/rtms.h"

#if !defined(_WIN32)
#include <time.h>
#endif

#include <algorithm>
#include <atomic>
#include <bit>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <optional>
#include <span>
#include <utility>

#include "talOS/rtms/rtms_internal.h"

namespace {

using talos::rtms_detail::ClaimWriter;
using talos::rtms_detail::kNanosPerSecond;
using talos::rtms_detail::kReaderStateBits;
using talos::rtms_detail::kReaderStateMask;
using talos::rtms_detail::ProcessAlive;
using talos::rtms_detail::ReaderWord;

constexpr int kRegisterPasses = 2;
constexpr std::size_t kWaitersWordBits = 64;
constexpr std::uint64_t kAllReadersMask =
    MAX_READERS == kWaitersWordBits ? ~std::uint64_t{0}
                                    : ((std::uint64_t{1} << MAX_READERS) - 1);

}  // namespace

bool RTMSQueue::holds_reader(std::uint64_t reader_id) {
  // A forked child's copy holds nothing: the slot is its parent's.
  if (!opened_here()) return false;
  const std::uint64_t word =
      header_->readers[reader_id].state.load(std::memory_order_acquire);
  if (word != 0 && word == registered_[reader_id]) return true;
  registered_[reader_id] = 0;
  return false;
}

// Need to find out where the "slowest" reader is.
std::uint64_t RTMSQueue::minimum_read_position() const {
  std::uint64_t minimum =
      header_->writer.sequence.load(std::memory_order_acquire);

  for (std::size_t i = 0; i < MAX_READERS; ++i) {
    // Sequentially consistent, completing the four-operation store-buffering
    // pair with write()'s seq_cst sequence store and activate_reader_slot()'s
    // seq_cst activation and sequence load: on ARMv8.3-RCPC (Apple Silicon) an
    // acquire load emits ldapr, which may reorder before the writer's prior
    // sequence store. Under seq_cst, either this DROP_NEWEST admission check
    // observes ACTIVE (and reads the reader's cursor below) or
    // activate_reader_slot() observes the published sequence and advances the
    // cursor past any overwritten slot.
    if ((header_->readers[i].state.load(std::memory_order_seq_cst) &
         kReaderStateMask) != static_cast<std::uint64_t>(ReaderState::ACTIVE)) {
      continue;
    }
    const auto position =
        header_->readers[i].sequence.load(std::memory_order_acquire);
    minimum = std::min(minimum, position);
  }
  return minimum;
}

std::size_t RTMSQueue::reclaim_dead_readers() {
  std::size_t freed = 0;
  for (auto& reader : header_->readers) {
    std::uint64_t word = reader.state.load(std::memory_order_acquire);
    if (word == 0 || ProcessAlive(word >> kReaderStateBits)) continue;
    // Read while the dead holder still has the slot: nothing changes it.
    std::uint64_t wake_id = reader.wake_id.load(std::memory_order_acquire);
    if (reader.state.compare_exchange_strong(word, 0,
                                             std::memory_order_acq_rel)) {
      ++freed;
      // Only the dead holder's receiver: a new claimant may already have
      // recorded its own. The waiters bit stays: clearing it here could
      // erase a new claimant's arm, and a set bit with no receiver costs a
      // writer one exchange and no notification.
      reader.wake_id.compare_exchange_strong(wake_id, 0,
                                             std::memory_order_acq_rel);
    }
  }
  return freed;
}

WriteStatus RTMSQueue::write(std::span<const std::byte> message) {
#if defined(_WIN32)
  const auto now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                          std::chrono::steady_clock::now().time_since_epoch())
                          .count();
  return write(message, static_cast<std::int64_t>(now_ns));
#else
  struct timespec now {};
#if defined(__APPLE__)
  ::clock_gettime(CLOCK_MONOTONIC_RAW, &now);
#else
  ::clock_gettime(CLOCK_MONOTONIC, &now);
#endif
  return write(
      message,
      static_cast<std::int64_t>(now.tv_sec) * kNanosPerSecond + now.tv_nsec);
#endif
}

WriteStatus RTMSQueue::write(std::span<const std::byte> message,
                             std::int64_t publish_time_ns) {
  // A forked child's copy of the queue never writes: it would write beside
  // its parent under the parent's writer claim, two writers on one ring.
  if (header_ == nullptr || !opened_here()) {
    return {WriteResult::FAILURE, 0};
  }
  // Low-level queues may omit publisher at construction; their first write
  // must still claim exclusive ownership before touching the ring.
  if (!options_.publisher) {
    ClaimWriter(*header_, path_);
    options_.publisher = true;
    (void)wake_sender_.open();
    wake_all_readers();
  }
  const std::uint64_t slot_mask = slots_ - 1;

  if (message.size() > header_->message_bytes) {
    std::cerr << "Cannot write message larger than slot size\n"
              << "message_bytes: " << header_->message_bytes
              << " > message_size: " << message.size() << "\n";
    return {WriteResult::ERROR_SIZE_MISSMATCH, 0};
  }

  const std::uint64_t writer_position =
      header_->writer.sequence.load(std::memory_order_relaxed);

  const std::uint64_t next_position = writer_position + 1;

  // DROP_NEWEST is the reliable mode: the writer refuses to pass the slowest
  // reader, so no reader ever misses a message. Every other policy keeps the
  // writer running at the cost of lapping slow readers, which read_next()
  // reports back to them as dropped messages. A stuck subscriber must never
  // be able to stall a control loop.
  if (options_.overflow_policy == OverflowPolicy::DROP_NEWEST) {
    // A reader whose process died holds its position forever, which would
    // wedge this writer for good; it is freed before the write is refused.
    // Only on the full path, so the steady state makes no system call: a
    // publication makes one only to wake a reader that armed (below). A
    // refused write publishes nothing and wakes nobody.
    if (next_position - minimum_read_position() > slots_) {
      // Re-check even when reclaim_dead_readers() returns 0: a concurrent peer
      // may have reclaimed the blocking dead reader (or a live reader may have
      // advanced) before our reclaim pass ran.
      (void)reclaim_dead_readers();
      if (next_position - minimum_read_position() > slots_) {
        return {WriteResult::BUFFER_FULL, 0};
      }
    }
  }

  // Revoke a former reliable publisher's full-capacity guarantee before any
  // overwrite, including one interrupted by writer death. The release fence
  // keeps this invalidation (and the prior sequence publication) before the
  // relaxed atomic slot word stores below; a reader that observes any word of
  // this overwrite synchronizes-with this fence at slot_still_valid()'s
  // acquire fence ([atomics.fences]/2) and must reject the candidate.
  if (options_.overflow_policy != OverflowPolicy::DROP_NEWEST) {
    header_->writer.reliable_sequence.store(0, std::memory_order_relaxed);
    std::atomic_thread_fence(std::memory_order_release);
  }

  const std::uint64_t slot_index = writer_position & slot_mask;
  auto* base = static_cast<std::byte*>(ptr_.ptr());
  auto* next_segment =
      base + header_->data_offset + (slot_index * header_->slot_stride);

  // Copy payload and timestamp as uniform 8-byte relaxed atomic words so a
  // concurrent read_next() on a lapped slot is well-defined (no C++ data
  // race). Short writes and sub-8-byte tails are zero-padded in the word
  // before storing, avoiding mixed-width atomic accesses.
  for (std::size_t off = 0; off < publish_time_offset_;
       off += sizeof(std::uint64_t)) {
    std::uint64_t word = 0;
    if (off < message.size()) {
      const std::size_t chunk =
          std::min<std::size_t>(sizeof(std::uint64_t), message.size() - off);
      std::memcpy(&word, message.data() + off, chunk);
    }
    std::atomic_ref<std::uint64_t>(
        *reinterpret_cast<std::uint64_t*>(next_segment + off))
        .store(word, std::memory_order_relaxed);
  }
  std::atomic_ref<std::int64_t>(
      *reinterpret_cast<std::int64_t*>(next_segment + publish_time_offset_))
      .store(publish_time_ns, std::memory_order_relaxed);
  if (options_.overflow_policy == OverflowPolicy::DROP_NEWEST) {
    header_->writer.reliable_sequence.store(next_position,
                                            std::memory_order_release);
  }
  // Sequentially consistent, pairing with arm_wake() (reader sets its waiters
  // bit then loads sequence; writer stores sequence then loads waiters) and
  // with activate_reader_slot() / minimum_read_position() (reader marks ACTIVE
  // then loads sequence; DROP_NEWEST writer stores sequence then loads reader
  // state on its next admission check). Under seq_cst at least one side of
  // each pair observes the other's store.
  header_->writer.sequence.store(next_position, std::memory_order_seq_cst);
  // No reader asleep: no exchange and no system call.
  if (header_->waiters.mask.load(std::memory_order_seq_cst) != 0) {
    // Exchange, then notify: each sleep of a reader costs at most one send.
    notify_readers(
        header_->waiters.mask.exchange(0, std::memory_order_seq_cst));
  }
  return {WriteResult::SUCCESS, writer_position};
}

std::byte* RTMSQueue::slot_address(std::uint64_t message_sequence) {
  const std::uint64_t slot_index = message_sequence & (header_->slots - 1);

  return static_cast<std::byte*>(ptr_.ptr()) + header_->data_offset +
         (slot_index * header_->slot_stride);
}

bool RTMSQueue::select_sequence(const Reader& reader, MessageInfo& info) const {
  const std::uint64_t reader_position =
      reader.sequence.load(std::memory_order_relaxed);

  const std::uint64_t writer_position =
      header_->writer.sequence.load(std::memory_order_acquire);

  // reader.sequence and writer.sequence both refer to the next sequence.
  if (reader_position >= writer_position) {
    return false;
  }

  std::uint64_t message_sequence = reader_position;

  // Published position P may already be writing sequence P, into the slot of
  // P - slots, so only the last `slots - 1` published sequences are
  // guaranteed intact. A DROP_NEWEST writer refuses to pass the slowest
  // reader, whatever that reader's own policy, so a reader may also take
  // P - slots while the reliable-publication marker shows that slot's write
  // completed (the writer's policy: the marker is revoked before any
  // overwrite): the full ring, nothing skipped. Otherwise a reader `slots`
  // or more behind was lapped -- the writer overwrites, whatever this end's
  // policy assumed -- and skips to the oldest intact sequence, reporting the
  // rest as dropped, rather than failing every read from then on.
  const std::uint64_t distance = writer_position - message_sequence;
  const bool full_ring = distance == header_->slots &&
                         header_->writer.reliable_sequence.load(
                             std::memory_order_acquire) == writer_position;
  if (distance >= header_->slots && !full_ring) {
    message_sequence = writer_position - header_->slots + 1;
  }

  if (options_.read_mode == ReadMode::LATEST) {
    message_sequence = writer_position - 1;
  }

  info.sequence = message_sequence;
  info.dropped = message_sequence - reader_position;
  return true;
}

bool RTMSQueue::slot_still_valid(std::uint64_t message_sequence) const {
  // Pairs with the writer's release store. Everything read out of the slot
  // must be ordered before this load, or the check proves nothing.
  std::atomic_thread_fence(std::memory_order_acquire);

  const std::uint64_t writer_position =
      header_->writer.sequence.load(std::memory_order_relaxed);

  // Published position P means an overwriting writer may be writing sequence
  // P, in slot P & mask. Slot s is intact only while P < s + slots, even if
  // that write never completes or endpoint policies disagree. At equality,
  // only an explicitly completed reliable publication guarantees intact data.
  const std::uint64_t distance = writer_position - message_sequence;
  return distance < header_->slots ||
         (distance == header_->slots &&
          header_->writer.reliable_sequence.load(std::memory_order_acquire) ==
              writer_position);
}

ReadResult RTMSQueue::read_next(std::uint64_t reader_id,
                                std::span<std::byte> destination,
                                MessageInfo& info) {
  info = MessageInfo{};

  if (header_ == nullptr || reader_id >= MAX_READERS ||
      destination.size() < header_->message_bytes) {
    return ReadResult::INVALID;
  }

  if (!holds_reader(reader_id)) {
    return ReadResult::INACTIVE;
  }

  auto& reader = header_->readers[reader_id];

  for (int attempt = 0; attempt < MAX_READ_ATTEMPTS; ++attempt) {
    MessageInfo candidate{};

    if (!select_sequence(reader, candidate)) {
      return ReadResult::EMPTY;
    }

    std::byte* slot = slot_address(candidate.sequence);
    for (std::size_t off = 0; off < publish_time_offset_;
         off += sizeof(std::uint64_t)) {
      const std::uint64_t word =
          std::atomic_ref<std::uint64_t>(
              *reinterpret_cast<std::uint64_t*>(slot + off))
              .load(std::memory_order_relaxed);
      const std::size_t chunk =
          std::min<std::size_t>(sizeof(std::uint64_t), message_size_ - off);
      std::memcpy(destination.data() + off, &word, chunk);
    }
    candidate.publish_time_ns =
        std::atomic_ref<std::int64_t>(
            *reinterpret_cast<std::int64_t*>(slot + publish_time_offset_))
            .load(std::memory_order_relaxed);

    if (!slot_still_valid(candidate.sequence)) {
      continue;
    }

    // The cursor always points to the next sequence to consume.
    reader.sequence.store(candidate.sequence + 1, std::memory_order_release);

    info = candidate;
    return ReadResult::OK;
  }

  return ReadResult::TORN;
}

std::uint64_t RTMSQueue::advance_reader_to_head(std::uint64_t reader_id) {
  if (header_ == nullptr || reader_id >= MAX_READERS ||
      !holds_reader(reader_id)) {
    return 0;
  }
  auto& reader = header_->readers[reader_id];
  const std::uint64_t current = reader.sequence.load(std::memory_order_relaxed);
  const std::uint64_t head =
      header_->writer.sequence.load(std::memory_order_acquire);
  if (head <= current) {
    return 0;
  }
  reader.sequence.store(head, std::memory_order_release);
  return head - current;
}

std::optional<std::uint64_t> RTMSQueue::claim_reader_slot(
    std::size_t reader_id) {
  auto& reader = header_->readers[reader_id];
  std::uint64_t expected = 0;

  // The claim carries this process's pid, so a claimant that dies at any
  // point after it -- even before it marks the slot active -- leaves a
  // slot reclaim_dead_readers() can free.
  if (!reader.state.compare_exchange_strong(
          expected, ReaderWord(ReaderState::CLAIMING),
          std::memory_order_acq_rel, std::memory_order_relaxed)) {
    return std::nullopt;
  }

  // A previous holder's receiver and arm do not carry over to this one.
  header_->waiters.mask.fetch_and(~(std::uint64_t{1} << reader_id),
                                  std::memory_order_acq_rel);
  reader.wake_id.store(0, std::memory_order_release);

  const auto current = header_->writer.sequence.load(std::memory_order_acquire);

  reader.sequence.store(current, std::memory_order_relaxed);
  return current;
}

bool RTMSQueue::activate_reader_slot(std::size_t reader_id,
                                     std::uint64_t current) {
  auto& reader = header_->readers[reader_id];
  const std::uint64_t active = ReaderWord(ReaderState::ACTIVE);

  // Only while the claim is still this one: a process that judged this
  // one dead may have freed it meanwhile, and another claimed the slot.
  // Both this activation CAS and the writer.sequence load below are
  // sequentially consistent, forming a four-operation store-buffering pair
  // with write()'s seq_cst sequence store and minimum_read_position()'s
  // seq_cst reader.state load (on ARMv8.3-RCPC / Apple Silicon, release +
  // acquire compiles to casl + ldapr, allowing ldapr to reorder before casl).
  // Under seq_cst, either a DROP_NEWEST writer's admission check sees ACTIVE
  // and respects this reader's cursor, or writer_after sees the publication
  // and advances the cursor past any overwritten slot.
  std::uint64_t expected = ReaderWord(ReaderState::CLAIMING);
  if (!reader.state.compare_exchange_strong(expected, active,
                                            std::memory_order_seq_cst,
                                            std::memory_order_relaxed)) {
    return false;
  }
  registered_[reader_id] = active;
  const auto writer_after =
      header_->writer.sequence.load(std::memory_order_seq_cst);
  if (writer_after > current && writer_after - current >= header_->slots) {
    reader.sequence.store(writer_after, std::memory_order_release);
  }
  return true;
}

std::optional<std::size_t> RTMSQueue::register_reader() {
  // A forked child's copy claims nothing: it could never read the slot
  // (holds_reader) nor release it (close), and a DROP_NEWEST writer would
  // stall at it while the child lived.
  if (header_ == nullptr || !opened_here()) return std::nullopt;
  for (int pass = 0; pass < kRegisterPasses; ++pass) {
    for (std::size_t i = 0; i < MAX_READERS; ++i) {
      const std::optional<std::uint64_t> current = claim_reader_slot(i);
      if (!current.has_value()) continue;
      if (!activate_reader_slot(i, *current)) continue;
      return i;
    }
    if (pass == 0) {
      // Even if reclaim_dead_readers() frees 0 slots here, a concurrent peer
      // may have just reclaimed dead slots (or released one) after our first
      // scan passed them; rescan once if any slot is now free.
      const std::size_t freed = reclaim_dead_readers();
      bool any_free = freed > 0;
      for (std::size_t i = 0; !any_free && i < MAX_READERS; ++i) {
        if (header_->readers[i].state.load(std::memory_order_acquire) == 0) {
          any_free = true;
        }
      }
      if (!any_free) break;
    }
  }
  return std::nullopt;
}

void RTMSQueue::release_reader(std::size_t id) noexcept {
  if (header_ == nullptr || id >= MAX_READERS) return;
  // Only a slot this queue claimed in this process -- a forked child
  // inherits its parent's registrations -- and only while it still holds it.
  std::uint64_t expected = std::exchange(registered_[id], 0);
  if (expected != ReaderWord(ReaderState::ACTIVE)) return;
  auto& reader = header_->readers[id];
  // Atomically transition ACTIVE -> CLAIMING before clearing waiters/wake_id so
  // we cannot clobber a new claimant's wake state if this slot was taken over.
  // While CLAIMING with our live process word, no other process can claim the
  // slot and minimum_read_position() already ignores it.
  std::uint64_t releasing = ReaderWord(ReaderState::CLAIMING);
  if (!reader.state.compare_exchange_strong(expected, releasing,
                                            std::memory_order_acq_rel,
                                            std::memory_order_acquire)) {
    return;
  }
  // Disarmed before the slot is freed, so no writer notifies a receiver its
  // holder may close, nor the slot's next holder for this one's arm.
  header_->waiters.mask.fetch_and(~(std::uint64_t{1} << id),
                                  std::memory_order_acq_rel);
  reader.wake_id.store(0, std::memory_order_release);
  reader.state.compare_exchange_strong(releasing, 0, std::memory_order_acq_rel,
                                       std::memory_order_acquire);
}

void RTMSQueue::set_reader_wake(std::size_t reader_id, std::uint64_t wake_id) {
  if (header_ == nullptr || reader_id >= MAX_READERS ||
      !holds_reader(reader_id)) {
    return;
  }
  const std::uint64_t clear_mask = ~(std::uint64_t{1} << reader_id);
  if (wake_id == 0) {
    header_->readers[reader_id].wake_id.store(0, std::memory_order_release);
    header_->waiters.mask.fetch_and(clear_mask, std::memory_order_acq_rel);
    return;
  }
  // Disarm any stale waiters bit from an earlier receiver (or wake_id == 0)
  // before storing the new wake_id so the next arm_wake() must run its seq_cst
  // fetch_or after this release store, ordering wake_id before any writer
  // notification.
  header_->waiters.mask.fetch_and(clear_mask, std::memory_order_acq_rel);
  header_->readers[reader_id].wake_id.store(wake_id, std::memory_order_release);
}

bool RTMSQueue::arm_wake(std::size_t reader_id) {
  if (header_ == nullptr || reader_id >= MAX_READERS ||
      !holds_reader(reader_id)) {
    return false;
  }
  const std::uint64_t bit = std::uint64_t{1} << reader_id;
  // A bit still set from an earlier arm was stored by an earlier
  // sequentially consistent read-modify-write, which orders it before the
  // load below just as a new one would; a writer that has since taken it
  // has notified, and that notification is still pending.
  if ((header_->waiters.mask.load(std::memory_order_relaxed) & bit) == 0) {
    header_->waiters.mask.fetch_or(bit, std::memory_order_seq_cst);
  }
  // The same comparison select_sequence() makes to report EMPTY.
  const std::uint64_t reader_position =
      header_->readers[reader_id].sequence.load(std::memory_order_relaxed);
  const std::uint64_t writer_position =
      header_->writer.sequence.load(std::memory_order_seq_cst);
  return reader_position >= writer_position;
}

void RTMSQueue::notify_readers(std::uint64_t mask) {
  mask &= kAllReadersMask;
  while (mask != 0) {
    const auto i = static_cast<std::uint32_t>(std::countr_zero(mask));
    mask &= mask - 1;
    const std::uint64_t wake_id =
        header_->readers[i].wake_id.load(std::memory_order_acquire);
    if (wake_id == 0) continue;
    talos::WakeTarget& target = wake_targets_[i];
    if (target.id != wake_id) {
      target = talos::WakeSender::target_for(wake_id);
    }
    // A receiver that is gone needs nothing: the slot's holder, or the
    // reclaim of its dead process, clears the id. Any other failure lost the
    // hint, and the reader waits for its loop's backstop.
    const talos::WakeStatus status = wake_sender_.send(target);
    ++wakes_sent_;
    if (status.outcome == talos::WakeOutcome::FAILED) {
      wake_failures_.fetch_add(1, std::memory_order_relaxed);
    }
  }
}

void RTMSQueue::wake_all_readers() {
  // An exchange, not a store: reading the waiters word through the chain of
  // read-modify-writes on it (a reader's arm, a dead writer's exchange)
  // makes each armed reader's wake_id visible here.
  header_->waiters.mask.exchange(0, std::memory_order_seq_cst);
  notify_readers(kAllReadersMask);
}
