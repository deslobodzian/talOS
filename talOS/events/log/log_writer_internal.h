#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <mutex>
#include <optional>
#include <span>
#include <string>
#include <thread>
#include <vector>

#if defined(__APPLE__)
#include <dispatch/dispatch.h>
#elif !defined(_WIN32)
#include <semaphore.h>
#endif

#include "talOS/events/log/block_codec.h"
#include "talOS/events/log/log_writer.h"

namespace talos::event::log {

// A counting semaphore: post() never blocks, never takes a lock and is never
// lost -- a post before the wait makes the wait return at once.
class LogWriter::Wakeup {
 public:
  Wakeup() noexcept;
  ~Wakeup();
  Wakeup(const Wakeup&) = delete;
  Wakeup& operator=(const Wakeup&) = delete;

  void post() noexcept;
  // Returns after a post (consuming it) or at `deadline`.
  void wait_until(std::chrono::steady_clock::time_point deadline) noexcept;
  // Consumes a post already made, without waiting; whether there was one.
  bool try_wait() noexcept;
  // Returns after a post, consuming it.
  void wait() noexcept;

 private:
#if defined(__APPLE__)
  dispatch_semaphore_t semaphore_;
#elif defined(_WIN32)
  void* semaphore_{nullptr};
#else
  sem_t semaphore_{};
#endif
};

struct LogWriter::Chunk {
  std::vector<std::byte> data;
  std::size_t used{0};
  std::atomic<std::size_t> committed{0};
  std::size_t sealed{0};   // Consumer only: bytes whose CRC-32 is populated.
  std::size_t written{0};  // Consumer only.
  // The log segment its records belong to. Set by the producer when it takes
  // the chunk, before any record is committed to it.
  std::uint64_t segment{0};
};

// All state lives behind a pointer so that moving a LogWriter never has to
// move a running thread, a mutex or a condition variable.
struct LogWriter::State {
  explicit State(std::string path, LogFileSinkOps ops = {});
  ~State();

  // What take() did with a record.
  enum class Take { kTaken, kPoolFull, kTooLarge, kStopped };

  void append(RecordHeader header, std::span<const std::byte> payload) noexcept;
  // Copies a prepared or sealed record into the active chunk, rotating the
  // segment or handing the chunk over as needed. kStopped: the byte cap ended
  // capture.
  Take take(const RecordHeader& header,
            std::span<const std::byte> stored) noexcept;
  bool room_to_resume() const noexcept;
  Take take_gap(std::int64_t now_ns) noexcept;
  // flush() and destruction, once every chunk handed over is written: closes
  // an open gap (GAP_CLOSED_AT_FLUSH) and takes a held EXIT. Whether it took a
  // record.
  bool close_at_stop() noexcept;
  // Hands everything over and waits until it is written, closing an open gap
  // and taking a held EXIT on the way.
  void settle() noexcept;
  void wait_written() noexcept;
  void submit_active() noexcept;
  bool acquire_chunk() noexcept;
  void write_chunk(Chunk& chunk) noexcept;
  void write_compressed_records(std::span<const std::byte> packed) noexcept;
  void discard_buffered() noexcept;
  void sync(bool durable) noexcept;
  void drain() noexcept;
  // Options::clock's time, else the steady clock's.
  std::chrono::steady_clock::time_point now() const noexcept;
  // The writer thread's sleep: until a post or `deadline` (see LogWriterClock
  // for how Options::clock ends it).
  void sleep_until(std::chrono::steady_clock::time_point deadline,
                   bool idle) noexcept;
  void start_writer();
  void stop_writer() noexcept;

  LogFileSink sink;
  GapTracker gaps;
  std::string process_name;
  std::uint64_t session_id{0};
  Options options;
  // Bytes per segment; zero when the log does not rotate.
  std::uint64_t segment_bytes{0};
  // Producer only, after start(): the segment records are accepted into, and
  // its bytes so far, prefix included (uncompressed mode) or whether the
  // current time-window segment has taken a record (compressed mode).
  std::uint64_t segment{0};
  std::uint64_t segment_used{0};
  bool segment_has_record{false};
  // Writer only: last producer time-window segment observed by write_chunk()
  // in compressed mode, kept separate from sink.file_segment() because byte-cap
  // rotations advance sink.file_segment() on the writer thread.
  std::uint64_t writer_producer_segment{0};
  // Writer only: reusable v9 block encoder and scratch buffers.
  BlockEncoder encoder;
  std::vector<PackedRecordRef> encode_records;
  std::vector<std::byte> encode_block;
  std::vector<std::byte> encode_fit_block;
  // Record time per segment (Options::window / segment_count, at least
  // Options::sync_interval); zero when segments end on bytes only.
  std::uint64_t segment_span_ns{0};
  // Producer only: the now_ns of the segment's first record.
  std::int64_t segment_first_ns{0};
  // Producer only: true once start() has configured the log (and, in
  // synchronous mode, written the prefix to offset 0).
  bool started{false};
  // Synchronous mode only: chunks submitted before start() are held here until
  // start() writes the prefix, never flushed to offset 0 ahead of it.
  std::vector<std::byte> pre_start_sync;

  std::deque<Chunk> pool;
  // Writer only: when it last wrote (see Options::write_interval); empty until
  // its first write, so that a first record is written at once however
  // recently the host booted (the steady clock counts from boot).
  std::optional<std::chrono::steady_clock::time_point> last_write;
  Chunk* active{nullptr};
  std::atomic<std::uint64_t> submitted{0};
  std::atomic<std::uint64_t> completed{0};
  // Set by the writer before it checks for work and sleeps on `wake`; the
  // producer posts `wake` for a record only when it finds it set (and for
  // every hand-off), clearing it. Both sides use sequentially consistent
  // operations on this, `submitted` and a chunk's `committed`, so either the
  // writer sees the submission or record, or the producer sees the writer idle
  // and posts, and the semaphore keeps a post that lands before the wait.
  std::atomic<bool> writer_idle{false};
  std::atomic<std::uint64_t> wakeups{0};  // See LogWriter::wakeups().
  Wakeup wake;

  // BYTE_CAP: a log that cannot rotate reached Options::max_bytes, and capture
  // is over.
  enum class CaptureError { NONE, BYTE_CAP };
  std::atomic<CaptureError> capture_error{CaptureError::NONE};

  mutable std::mutex mutex;
  std::condition_variable chunk_ready;
  // Notified under `mutex` when drain() clears `flushing` or wait_written()
  // submits a chunk while `flushing` is true, so the writer parks without
  // polling while drain() settles and durable-syncs.
  std::condition_variable flush_cv;
  // Under `mutex`: the writer thread has finished open_file(), so drain()
  // syncs the file it made, not one still being created.
  bool file_ready{false};
  // Under `mutex`: true while the writer thread is running periodic
  // sync(/*durable=*/false) with `mutex` released; drain() waits on
  // `chunk_ready` before calling sync(/*durable=*/true).
  bool periodic_syncing{false};
  std::thread writer;
  std::atomic<bool> stopping{false};
  std::atomic<bool> flushing{false};
};

}  // namespace talos::event::log
