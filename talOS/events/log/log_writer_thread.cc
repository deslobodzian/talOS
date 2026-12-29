#include <algorithm>
#include <cerrno>
#include <chrono>
#include <climits>
#include <cstddef>
#include <cstdint>
#include <ctime>
#include <mutex>
#include <thread>

#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

#include "talOS/events/log/log_writer_internal.h"
#include "talOS/process/process.h"

namespace talos::event::log {

#if defined(_WIN32)

LogWriter::Wakeup::Wakeup() noexcept
    : semaphore_{::CreateSemaphoreW(nullptr, 0, LONG_MAX, nullptr)} {}

LogWriter::Wakeup::~Wakeup() {
  if (semaphore_ != nullptr) ::CloseHandle(semaphore_);
}

void LogWriter::Wakeup::post() noexcept {
  if (semaphore_ != nullptr) ::ReleaseSemaphore(semaphore_, 1, nullptr);
}

void LogWriter::Wakeup::wait_until(
    std::chrono::steady_clock::time_point deadline) noexcept {
  if (semaphore_ == nullptr) return;
  const auto now = std::chrono::steady_clock::now();
  if (deadline <= now) {
    static_cast<void>(try_wait());
    return;
  }
  const auto remaining_ms =
      std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now)
          .count();
  const DWORD timeout_ms =
      remaining_ms <= 0
          ? DWORD{1}
          : static_cast<DWORD>(std::min<std::int64_t>(
                remaining_ms, static_cast<std::int64_t>(INFINITE - 1)));
  ::WaitForSingleObject(semaphore_, timeout_ms);
}

bool LogWriter::Wakeup::try_wait() noexcept {
  return semaphore_ != nullptr &&
         ::WaitForSingleObject(semaphore_, 0) == WAIT_OBJECT_0;
}

void LogWriter::Wakeup::wait() noexcept {
  if (semaphore_ != nullptr) ::WaitForSingleObject(semaphore_, INFINITE);
}

#elif defined(__APPLE__)

LogWriter::Wakeup::Wakeup() noexcept
    : semaphore_{::dispatch_semaphore_create(0)} {}

LogWriter::Wakeup::~Wakeup() { ::dispatch_release(semaphore_); }

void LogWriter::Wakeup::post() noexcept {
  ::dispatch_semaphore_signal(semaphore_);
}

void LogWriter::Wakeup::wait_until(
    std::chrono::steady_clock::time_point deadline) noexcept {
  const auto remaining = std::chrono::duration_cast<std::chrono::nanoseconds>(
      deadline - std::chrono::steady_clock::now());
  ::dispatch_semaphore_wait(
      semaphore_, remaining.count() <= 0
                      ? DISPATCH_TIME_NOW
                      : ::dispatch_time(DISPATCH_TIME_NOW, remaining.count()));
}

bool LogWriter::Wakeup::try_wait() noexcept {
  return ::dispatch_semaphore_wait(semaphore_, DISPATCH_TIME_NOW) == 0;
}

void LogWriter::Wakeup::wait() noexcept {
  ::dispatch_semaphore_wait(semaphore_, DISPATCH_TIME_FOREVER);
}

#else

LogWriter::Wakeup::Wakeup() noexcept { ::sem_init(&semaphore_, 0, 0); }

LogWriter::Wakeup::~Wakeup() { ::sem_destroy(&semaphore_); }

void LogWriter::Wakeup::post() noexcept { ::sem_post(&semaphore_); }

void LogWriter::Wakeup::wait_until(
    std::chrono::steady_clock::time_point deadline) noexcept {
  constexpr std::int64_t kNsPerSec = 1'000'000'000;
  const auto to_timespec = [](std::int64_t ns) {
    timespec at{};
    at.tv_sec = static_cast<std::time_t>(ns / kNsPerSec);
    at.tv_nsec = static_cast<long>(ns % kNsPerSec);
    return at;
  };
#if defined(__GLIBC__) && \
    (__GLIBC__ > 2 || (__GLIBC__ == 2 && __GLIBC_MINOR__ >= 30))
  // steady_clock is CLOCK_MONOTONIC here, so a wall-clock step cannot stretch
  // the wait past the periodic sync.
  const timespec at =
      to_timespec(std::chrono::duration_cast<std::chrono::nanoseconds>(
                      deadline.time_since_epoch())
                      .count());
  while (::sem_clockwait(&semaphore_, CLOCK_MONOTONIC, &at) != 0 &&
         errno == EINTR) {
  }
#else
  // No sem_clockwait: the same remaining time, against the realtime clock.
  timespec now{};
  ::clock_gettime(CLOCK_REALTIME, &now);
  const auto remaining = std::chrono::duration_cast<std::chrono::nanoseconds>(
      deadline - std::chrono::steady_clock::now());
  const timespec at = to_timespec(
      std::max<std::int64_t>(remaining.count(), 0) +
      static_cast<std::int64_t>(now.tv_sec) * kNsPerSec + now.tv_nsec);
  while (::sem_timedwait(&semaphore_, &at) != 0 && errno == EINTR) {
  }
#endif
}

bool LogWriter::Wakeup::try_wait() noexcept {
  int result = 0;
  do {
    result = ::sem_trywait(&semaphore_);
  } while (result != 0 && errno == EINTR);
  return result == 0;
}

void LogWriter::Wakeup::wait() noexcept {
  while (::sem_wait(&semaphore_) != 0 && errno == EINTR) {
  }
}

#endif

// Encodes and writes prepared records from `packed` as one or more version-9
// compressed blocks, enforcing on-disk byte caps (options.max_bytes and
// segment_bytes) on actual compressed bytes written to `sink`.
void LogWriter::State::write_compressed_records(
    std::span<const std::byte> packed) noexcept {
  if (packed.empty() || sink.failed() ||
      capture_error.load() != CaptureError::NONE) {
    return;
  }
  if (!ScanPackedRecords(packed, encode_records)) return;

  const std::size_t block_target = options.block_target_bytes > 0
                                       ? options.block_target_bytes
                                       : kDefaultBlockTargetBytes;
  const std::uint64_t seg_limit =
      segment_bytes != 0 ? segment_bytes : options.max_bytes;

  std::size_t idx = 0;
  const std::size_t total_records = encode_records.size();
  while (idx < total_records && !sink.failed() &&
         capture_error.load() == CaptureError::NONE) {
    // Select a slice bounded by block_target raw bytes and kMaxBlockRecords
    // (always at least 1 record).
    std::size_t end = idx;
    std::size_t raw_bytes = 0;
    while (end < total_records && end - idx < kMaxBlockRecords) {
      const std::size_t rec_bytes =
          sizeof(RecordHeader) + encode_records[end].header.stored_bytes;
      if (end > idx && raw_bytes + rec_bytes > block_target) break;
      raw_bytes += rec_bytes;
      ++end;
    }

    const std::span<const PackedRecordRef> slice{encode_records.data() + idx,
                                                 end - idx};
    if (!encoder.Encode(slice, encode_block)) return;

    if (seg_limit == 0) {
      sink.write_bytes(encode_block.data(), encode_block.size());
      idx = end;
      continue;
    }

    const std::uint64_t seg_written = sink.segment_bytes_written();
    if (seg_written + encode_block.size() <= seg_limit) {
      sink.write_bytes(encode_block.data(), encode_block.size());
      idx = end;
      continue;
    }

    const std::size_t prefix_size = sink.prefix_size();
    if (segment_bytes != 0) {
      // Rotating byte cap: if the whole block fits in a fresh segment and the
      // current segment already holds records, rotate cleanly first.
      if (seg_written > prefix_size &&
          prefix_size + encode_block.size() <= seg_limit) {
        sink.rotate_to(sink.file_segment() + 1);
        if (sink.failed()) return;
        sink.write_bytes(encode_block.data(), encode_block.size());
        idx = end;
        continue;
      }

      // Check whether even a single record fits in the current segment.
      const std::span<const PackedRecordRef> one{encode_records.data() + idx,
                                                 1};
      if (!encoder.Encode(one, encode_fit_block)) return;
      if (seg_written + encode_fit_block.size() > seg_limit) {
        if (seg_written > prefix_size) {
          sink.rotate_to(sink.file_segment() + 1);
          continue;
        }
        // Even a single record exceeds a fresh segment cap: stop capture.
        capture_error.store(CaptureError::BYTE_CAP);
        sink.mark_capped();
        return;
      }

      // Binary-search the largest prefix of `slice` that fits in the remaining
      // bytes of the current segment.
      std::size_t lo = 1;
      std::size_t hi = slice.size();
      while (lo + 1 < hi) {
        const std::size_t mid = lo + (hi - lo) / 2;
        if (encoder.Encode(slice.first(mid), encode_fit_block) &&
            seg_written + encode_fit_block.size() <= seg_limit) {
          lo = mid;
        } else {
          hi = mid;
        }
      }
      if (!encoder.Encode(slice.first(lo), encode_fit_block)) return;
      sink.write_bytes(encode_fit_block.data(), encode_fit_block.size());
      idx += lo;
      continue;
    }

    // Non-rotating byte cap: write the largest leading prefix of records that
    // fits within `seg_limit`, then stop capture for good.
    std::size_t lo = 0;
    std::size_t hi = slice.size();
    while (lo + 1 < hi) {
      const std::size_t mid = lo + (hi - lo) / 2;
      if (encoder.Encode(slice.first(mid), encode_fit_block) &&
          seg_written + encode_fit_block.size() <= seg_limit) {
        lo = mid;
      } else {
        hi = mid;
      }
    }
    if (lo == 0 && hi > 0 && encoder.Encode(slice.first(1), encode_fit_block) &&
        seg_written + encode_fit_block.size() <= seg_limit) {
      lo = 1;
    }
    if (lo > 0 && encoder.Encode(slice.first(lo), encode_fit_block)) {
      sink.write_bytes(encode_fit_block.data(), encode_fit_block.size());
    }
    capture_error.store(CaptureError::BYTE_CAP);
    sink.mark_capped();
    return;
  }
}

// Runs on the writer thread (or inline when background is off). Never throws:
// a failed write is recorded and the chunk is dropped rather than retried
// forever, because the loop it serves cannot wait.
void LogWriter::State::write_chunk(Chunk& chunk) noexcept {
  const std::size_t size = options.background
                               ? chunk.committed.load(std::memory_order_acquire)
                               : chunk.used;

  if (sink.failed() || size == 0) return;
  if (options.compress && capture_error.load() != CaptureError::NONE) {
    chunk.written = size;
    return;
  }
  if (options.background && options.before_write) options.before_write();

  if (options.compress) {
    if (chunk.written == 0 && chunk.segment != writer_producer_segment) {
      writer_producer_segment = chunk.segment;
      if (sink.segment_bytes_written() > sink.prefix_size()) {
        sink.rotate_to(sink.file_segment() + 1);
        if (sink.failed()) return;
      }
    }
    if (chunk.written < size) {
      write_compressed_records(std::span<const std::byte>{
          chunk.data.data() + chunk.written, size - chunk.written});
      chunk.written = size;
    }
    return;
  }

  // The chunk's segment is read only once it holds records: the producer set
  // it before committing the first.
  if (chunk.written == 0 && chunk.segment != sink.file_segment()) {
    sink.rotate_to(chunk.segment);
    if (sink.failed()) return;
  }
  if (chunk.sealed < size) {
    SealChunkRecords(std::span<std::byte>{chunk.data.data() + chunk.sealed,
                                          size - chunk.sealed});
    chunk.sealed = size;
  }

  chunk.written +=
      sink.write_bytes(chunk.data.data() + chunk.written, size - chunk.written);
}

void LogWriter::State::sync(bool durable) noexcept {
  sink.sync(durable, capture_error.load() == CaptureError::BYTE_CAP);
}

std::chrono::steady_clock::time_point LogWriter::State::now() const noexcept {
  return options.clock != nullptr ? options.clock->now()
                                  : std::chrono::steady_clock::now();
}

void LogWriter::State::sleep_until(
    std::chrono::steady_clock::time_point deadline, bool idle) noexcept {
  if (options.clock == nullptr) {
    wake.wait_until(deadline);
    return;
  }
  // A post already made ends the sleep at once, as the timed wait's would.
  if (wake.try_wait()) return;
  options.clock->asleep(deadline, idle);
  wake.wait();
  options.clock->awake();
}

void LogWriter::State::start_writer() {
  if (writer.joinable()) return;

  State* raw = this;
  if (options.clock != nullptr) {
    options.clock->attach([raw] { raw->wake.post(); });
  }
  writer = std::thread{[raw] {
    process::ConfigureBackgroundThread();
    // Before any chunk, so the prefix leads the file. Records handed over
    // meanwhile wait in the pool; the producer never waits for this.
    raw->sink.open_file();
    std::unique_lock lock{raw->mutex};
    raw->file_ready = true;
    raw->chunk_ready.notify_all();
    // The last wait was a timed one (see the sleep below), and the last
    // record write was one such a wait held back.
    bool timed = false;
    bool streaming = false;

    for (;;) {
      const auto now = raw->now();
      const auto next = raw->completed.load(std::memory_order_relaxed);
      const bool submitted =
          next != raw->submitted.load(std::memory_order_seq_cst);
      // The oldest chunk not yet completed: a handed-over one, else the one
      // the producer is filling.
      Chunk* chunk = &raw->pool[next % raw->pool.size()];
      // A failed writer (or a non-rotating compressed writer that stopped at
      // its byte cap) drops what is left, so it has nothing to wait for.
      const bool stopped_cap =
          raw->options.compress &&
          raw->capture_error.load(std::memory_order_acquire) !=
              CaptureError::NONE;
      const bool unwritten =
          !raw->sink.failed() && !stopped_cap &&
          chunk->committed.load(std::memory_order_seq_cst) > chunk->written;
      const bool suppress_periodic_sync =
          raw->stopping.load(std::memory_order_acquire) ||
          raw->flushing.load(std::memory_order_acquire);
      const bool sync_due =
          !suppress_periodic_sync &&
          now - raw->sink.last_sync() >= raw->options.sync_interval;
      const bool write_due =
          unwritten && (!raw->last_write ||
                        now - *raw->last_write >= raw->options.write_interval);

      if (submitted || write_due || sync_due) {
        // The mutex is never held across the write, so a slow disk cannot
        // make the loop thread's hand-off block behind it.
        lock.unlock();
        raw->write_chunk(*chunk);
        lock.lock();
        // A sync with nothing to write opens no write window.
        if (submitted || unwritten) raw->last_write = now;
        // Records are streaming when the write was one a timed wait held
        // back; a record written at once found the writer idle.
        if (unwritten && !submitted) streaming = timed;
        timed = false;

        if (submitted) {
          chunk->committed.store(0, std::memory_order_relaxed);
          chunk->sealed = 0;
          chunk->written = 0;
          raw->completed.store(next + 1, std::memory_order_release);
          raw->chunk_ready.notify_all();
        }
        if (sync_due && !raw->stopping.load(std::memory_order_acquire) &&
            !raw->flushing.load(std::memory_order_acquire)) {
          // Release `mutex` across blocking fsync; `periodic_syncing` keeps
          // drain()'s durable sync serialized with this call.
          raw->periodic_syncing = true;
          lock.unlock();
          raw->sync(/*durable=*/false);
          lock.lock();
          raw->periodic_syncing = false;
          raw->chunk_ready.notify_all();
        }
        continue;
      }
      if (raw->options.before_stop_check) {
        raw->options.before_stop_check(raw->stopping);
      }
      if (raw->stopping.load(std::memory_order_seq_cst)) {
        // The owner hands over its last chunk before it sets stopping
        // (~State: submit_active, then stop_writer), so a hand-off this
        // pass's read of `submitted` missed is visible now: write it on
        // another pass rather than return without it.
        if (raw->submitted.load(std::memory_order_seq_cst) != next) continue;
        return;
      }
      if (raw->flushing.load(std::memory_order_acquire)) {
        // drain() will durable-sync once every submitted chunk is written and
        // notify `flush_cv` when it finishes (or when wait_written() needs a
        // newly submitted chunk drained). Park on `flush_cv` under `mutex`
        // rather than polling `wake` against an already-elapsed sync_interval.
        streaming = false;
        timed = false;
        raw->flush_cv.wait(lock, [&] {
          return !raw->flushing.load(std::memory_order_acquire) ||
                 raw->stopping.load(std::memory_order_seq_cst) ||
                 raw->submitted.load(std::memory_order_seq_cst) != next;
        });
        continue;
      }

      // Sleep, without the mutex. A record that arrived within
      // write_interval of the last write waits for the next write to be
      // due; while records are streaming (the last write was such a wait's)
      // the writer also sleeps until then without telling the producer it
      // is idle, so a steady stream is written once per write_interval and
      // its records never post (a hand-off always does, so a full chunk is
      // written at once). Otherwise, with nothing to write, the
      // writer sleeps until a hand-off or a new record (the producer posts
      // when it finds the writer idle, and that record is written at once),
      // flush()/destruction (which always post), or the next periodic sync,
      // so a record sparser than write_interval costs one wakeup. A post
      // that lands before the wait is kept by the semaphore, so none is
      // lost; a stale one only makes the next wait return at once and the
      // loop check again.
      const auto sync_at = raw->sink.last_sync() + raw->options.sync_interval;
      // A writer that has never written has nothing unwritten and no
      // stream here (an unwritten record would have been due above).
      const auto write_at =
          raw->last_write.value_or(now) + raw->options.write_interval;
      lock.unlock();
      if (unwritten || (streaming && now < write_at)) {
        timed = true;
        const auto deadline = std::min(write_at, sync_at);
        if (raw->options.before_timed_wait) {
          raw->options.before_timed_wait(deadline - now);
        }
        raw->sleep_until(deadline, /*idle=*/false);
        raw->wakeups.fetch_add(1, std::memory_order_relaxed);
      } else {
        // An empty timed wake ends the stream: the next record finds the
        // writer idle and is written at once, with no timed wait after it.
        streaming = false;
        timed = false;
        raw->writer_idle.store(true, std::memory_order_seq_cst);
        if (raw->completed.load() == raw->submitted.load() &&
            (raw->sink.failed() || stopped_cap ||
             chunk->committed.load(std::memory_order_seq_cst) ==
                 chunk->written) &&
            !raw->stopping.load()) {
          raw->sleep_until(sync_at, /*idle=*/true);
          raw->wakeups.fetch_add(1, std::memory_order_relaxed);
        }
        raw->writer_idle.store(false, std::memory_order_seq_cst);
      }
      lock.lock();
    }
  }};
}

void LogWriter::State::stop_writer() noexcept {
  if (!writer.joinable()) {
    return;
  }

  stopping.store(true, std::memory_order_seq_cst);
  wake.post();
  writer.join();
}

}  // namespace talos::event::log
