#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#if defined(__APPLE__)
#include <dispatch/dispatch.h>
#else
#include <semaphore.h>
#endif

#include "talOS/events/context.h"
#include "talOS/events/log/format.h"
#include "talOS/events/log/gap_tracker.h"
#include "talOS/events/log/log_file_sink.h"
#include "talOS/events/manifest.h"
#include "talOS/events/recorder.h"
#include "talOS/events/time.h"

namespace talos::event::log {

// Writes a dispatch log in the on-disk format described by format.h.
//
// Records are copied into preallocated chunks. A
// single-producer/single-consumer ring hands chunks to the background writer
// without locking or waiting on the producer. The writer sleeps on a
// semaphore until a chunk is handed over or a sync is due; the producer posts
// it on every hand-off, asleep or not, and a post neither blocks nor takes a
// lock (sem_post on Linux, dispatch_semaphore_signal on macOS). The writer
// runs as a background thread (process::ConfigureBackgroundThread) whatever
// the thread that started it runs under, so it never competes with a
// realtime loop thread for the CPU.
//
// Two losses are bounded separately. A process killed by a signal (the
// launcher's stall kill, a segfault, an abort) runs no flush, so its log
// keeps what the writer had already written to the file, which the kernel
// keeps: the writer writes the committed prefix of a chunk that is not full
// within Options::write_interval (10 ms) of its first unwritten record, so
// such a death loses about that much plus the writer's scheduling delay.
// While records arrive closer together than write_interval the writer wakes
// and writes once per write_interval (at most 100 times a second at the
// default, whatever the tick rate) and a record does not post; a record that
// finds the writer idle posts once and is written at once: one wakeup per
// record. write_interval never delays a full chunk: each hand-off wakes the
// writer, so a flood costs one wakeup per chunk. Once a write_interval passes
// with no record, or after a disk error, the writer sleeps until a record, a
// hand-off or the periodic sync. A power loss also loses what the kernel has
// not put on the disk: once per Options::sync_interval (a second) the writer
// fsyncs, which leaves the data in the drive's write cache on macOS. flush()
// and destruction sync with process::DurableSync, which also flushes that
// cache.
//
// A record the writer cannot take -- every chunk handed over and not yet
// written (the pool full), or the record larger than the chunks start() sized
// -- is dropped whole, and so is every later record until one that starts a
// new dispatch (a dispatch_index other than the last dropped record's, or 0,
// no dispatch) finds at least half the pool free. That record is preceded in
// the log by one GAP record (format.h) naming what was dropped, so the log
// holds every record the writer accepted, in order, with each dropped
// stretch marked where it happened. The loop thread does this alone, in O(1)
// per record, without a lock, an allocation or a wait. An EXIT that finds no
// room is held, never dropped: flush() and destruction write it after the
// gap's GAP record (marked GAP_CLOSED_AT_FLUSH when capture had not resumed
// by then). gaps(), lost_records() and losing() report it to any thread.
//
// With the background writer the thread that runs the loop never waits on
// the log file: the writer thread creates `path` and writes the header,
// manifest and schema block before the first chunk, so nothing exists at
// `path` until start() and the writer have run (creating a file on a busy
// disk can take hundreds of milliseconds). A file it cannot create is a
// sticky failure like any other disk error: failed() names the path, and the
// records already handed over are dropped, so flush() and destruction return.
//
// A byte cap (Options::max_bytes) keeps the newest records: the log is
// written as up to kLogSegments segments, each a complete log of its own
// (header, manifest and schema block, then whole records). The segment being
// written is always at `path`; a full one is renamed to LogSegmentPath(path,
// k) and the oldest is deleted once the cap would be crossed, all on the
// writer thread. The producer only decides where a segment ends: when the
// next record would cross max_bytes / n, or (Options::window) when its time
// is a window / n past the segment's first record.
//
// dispatch()/send()/finish() never throw: a full disk or a transient
// EIO must not bring down a control loop that is otherwise healthy. Such
// failures are sticky and surfaced through failed()/error() instead.
inline constexpr std::size_t DEFAULT_CHUNK_BYTES = 256u << 10;
inline constexpr std::size_t DEFAULT_CHUNK_COUNT = 4;

// Tests only (LogWriterOptions::clock): the background writer's time and its
// sleeps, driven by a test, so write_interval and sync_interval pass when the
// test says. Without one the writer reads std::chrono::steady_clock and
// sleeps on its semaphore until the deadline on that clock.
//
// With one, the writer reads now() wherever it would read the steady clock
// (the sink's last_sync() included) and sleeps without a deadline of its own:
// a sleep the semaphore would end at once (a post already made) ends without
// asleep(); otherwise the writer calls asleep(), waits for a post, then calls
// awake(). Ending a sleep at its deadline is the clock's: it calls the `wake`
// attach() gave it, a semaphore post, once its time reaches the deadline.
class LogWriterClock {
 public:
  using time_point = std::chrono::steady_clock::time_point;

  LogWriterClock() = default;
  virtual ~LogWriterClock() = default;
  LogWriterClock(const LogWriterClock&) = delete;
  LogWriterClock& operator=(const LogWriterClock&) = delete;
  LogWriterClock(LogWriterClock&&) = delete;
  LogWriterClock& operator=(LogWriterClock&&) = delete;

  virtual time_point now() noexcept = 0;
  // Once, from start(), before the writer thread runs: `wake` ends the
  // writer's sleep. It never blocks or takes a lock, and a call made before
  // the writer sleeps ends its next sleep at once.
  virtual void attach(std::function<void()> wake) = 0;
  // The writer thread found no post and sleeps until one or `deadline`.
  // `idle`: it sleeps marked idle, so a record committed now posts (see
  // LogWriter); otherwise it is waiting to write, and only a hand-off,
  // flush() or destruction posts.
  virtual void asleep(time_point deadline, bool idle) noexcept = 0;
  // The writer thread's sleep ended.
  virtual void awake() noexcept = 0;
};

struct LogWriterOptions {
  // Minimum buffer size. start() grows all chunks to fit the manifest's largest
  // message and a GAP record; a record exceeding that capacity is dropped (a
  // gap, cause RECORD_TOO_LARGE) without allocating.
  std::size_t chunk_bytes{DEFAULT_CHUNK_BYTES};

  // How many buffers may be in flight before records are dropped (a gap,
  // cause POOL_FULL).
  std::size_t chunk_count{DEFAULT_CHUNK_COUNT};

  // Write from a background thread. Turn off for tests that want writes to
  // land synchronously, or for a process where an extra thread is not wanted.
  // Without a background thread, the periodic sync is checked on append;
  // an idle synchronous writer must be flushed explicitly.
  bool background{true};

  // Bytes the log's segments may take together, each segment's header,
  // manifest and schema block included. Zero is unbounded (one file, never
  // rotated). Capped, the log is split into n = min(kLogSegments,
  // max_bytes / (prefix + largest record)) segments of max_bytes / n bytes,
  // the largest record being at least a GAP record (GAP_RECORD_BYTES);
  // when the newest is full it is renamed and a new one started, and once
  // n segments exist the oldest is deleted, so the log keeps the session's
  // tail. Deleting the first segment makes capped() true and creates
  // `<path>.capped` (CappedMarkerPath), so whoever reads the log afterwards
  // knows its head is missing. Where n < 2 the log cannot rotate: a record
  // that would cross the cap stops capture for good (capped()), keeping
  // every whole record before it. If the header/manifest cannot fit, no log
  // file is left; only the empty cap marker is created.
  std::uint64_t max_bytes{0};

  // The record time a capped log keeps (RecordHeader::now_ns, the loop's
  // clock when the record was made). Nonzero with a rotating cap (n >= 2
  // segments): a segment also ends at the first record at least window / n
  // after the segment's first record, so the log keeps between (n - 1) / n
  // of `window` and `window` of its newest records, unless a segment reaches
  // max_bytes / n first. A record whose time is not past the segment's first
  // (a clock that did not advance, or an older record) never ends it. A
  // segment's time never ends it sooner than sync_interval after its first
  // record, whatever the window: each rotation syncs durably on the writer
  // thread and takes a chunk, so faster rotation could exhaust the pool and
  // drop records. A smaller window is clamped, not refused, so a small
  // budget degrades a node's tail rather than its start. Zero, or an
  // uncapped log: segments end on bytes only.
  std::chrono::nanoseconds window{0};

  // How often the writer fsyncs the file, after writing the committed prefix
  // of the active chunk (see LogWriter): what a power loss can lose. Tests
  // shorten it; it must exceed one write and fsync, or a stopping writer
  // finds the next sync already due.
  std::chrono::nanoseconds sync_interval{std::chrono::seconds{1}};

  // How long a committed record may wait in a chunk that is not full before
  // the writer writes it to the file (see LogWriter): what a process killed
  // by a signal can lose, plus the writer's scheduling delay.
  std::chrono::nanoseconds write_interval{std::chrono::milliseconds{10}};

  // Where a gap is reported the moment it opens (GapFlagTarget): one
  // relaxed fetch_or, no lock or wait, as the producer drops the gap's
  // first record, before any GAP record exists, so a process killed during
  // the gap has already said so. Empty reports nowhere.
  GapFlagTarget gap_flags{};

  // Tests only: the writer thread calls it, with its stop flag, each time it
  // has found nothing handed over and nothing due, before it checks for a
  // stop; a test holds it there to order a stop against that check. Empty
  // otherwise.
  std::function<void(const std::atomic<bool>& stopping)> before_stop_check;

  // Tests only, like before_stop_check: the writer thread calls it before
  // writing a chunk's records (after its nothing-to-write return, outside
  // its mutex); a test holds it there to stand for a disk that does not
  // return. Empty otherwise.
  std::function<void()> before_write;

  // Tests only: called by drain() after marking the writer as flushing and
  // before waiting on the writer thread, so a test holding the writer in
  // before_write can release it deterministically once flush() has begun.
  // Empty otherwise.
  std::function<void()> before_flush_wait;

  // Tests only: called by the writer thread before each timed write_interval
  // wait with the computed wait duration (min(write_at, sync_at) - now). Empty
  // otherwise.
  std::function<void(std::chrono::nanoseconds)> before_timed_wait;

  // Tests only: optional OS syscall seams forwarded to LogFileSink. Empty
  // fields call the corresponding POSIX / process::DurableSync functions
  // directly.
  LogFileSinkOps sink_ops{};

  // Tests only: the writer's clock (LogWriterClock), which must outlive the
  // writer; with an empty sink_ops.now, the sink reads it too. Null: the
  // steady clock and the semaphore's own timed wait.
  LogWriterClock* clock{nullptr};
};

// LogWriterOptions::window from a `--log-window-us` value (microseconds; 0
// ends segments on bytes only), as node and bridge binaries take it from the
// launcher. Throws std::invalid_argument for a value that is not a whole
// number or does not fit the window's nanoseconds.
std::chrono::nanoseconds ParseLogWindowUs(const std::string& value);

// The most segments a byte-capped log is split into (see max_bytes). Once it
// rotates, the log holds n - 1 full segments and the one being written, so
// it never keeps less than about (n - 1) / n of its cap; each segment repeats
// the header, manifest and schema block.
inline constexpr std::uint64_t kLogSegments = 8;

class LogWriter {
 public:
  using Options = LogWriterOptions;

  static constexpr std::size_t kDefaultBufferBytes = DEFAULT_CHUNK_BYTES;

  // A log written to `path`, created or truncated. `process_name` is copied
  // into the file header, truncated to MAX_SOURCE_NAME characters. Without
  // Options::background this opens the file and throws std::system_error if
  // it cannot; with it, the writer thread opens it once start() runs.
  explicit LogWriter(std::string_view path, std::string_view process_name,
                     Options options = Options{}, std::uint64_t session_id = 0);

  // Convenience overload: one chunk of `buffer_bytes`, written synchronously.
  LogWriter(std::string_view path, std::string_view process_name,
            std::size_t buffer_bytes, std::uint64_t session_id = 0);

  ~LogWriter();

  LogWriter(const LogWriter&) = delete;
  LogWriter& operator=(const LogWriter&) = delete;
  LogWriter(LogWriter&& other) noexcept = default;
  LogWriter& operator=(LogWriter&& other) noexcept = default;

  // Builds the file header, manifest and schema block. Without
  // Options::background it writes them and throws std::system_error if the
  // write fails; with it, it starts the writer thread, which creates the file
  // and writes them before any record, and reports a failure through
  // failed().
  void start(const Manifest& manifest, MonotonicTime start_time);

  // MESSAGE dispatches preserve the producer's publish time independently of
  // receipt time. SEND records use parent.now, the outgoing publication time.
  void dispatch(const Context& context,
                std::span<const std::byte> payload) noexcept;
  void send(const Context& parent, std::uint16_t source_id,
            std::span<const std::byte> payload, std::uint32_t status,
            std::uint64_t sequence) noexcept;
  // Records loop completion. EXIT may be readable before this writer or its
  // owning process is destroyed; it does not acknowledge resource release.
  void finish(const Context& context) noexcept;

  // Pushes everything buffered to the file and syncs it to disk
  // (process::DurableSync) before returning. Destruction also drains and
  // durable-syncs before closing the descriptor when writes remain unsynced
  // since the last successful durable sync.
  // Safe to call repeatedly, including after a failure.
  void flush() noexcept;

  // True once the disk refused a write or the log file could not be created:
  // capture is over. A fault on the robot. Neither a gap nor the byte cap.
  bool failed() const noexcept;
  std::string error() const;

  // Gaps opened so far. Lock-free; any thread. A gap is marked by one GAP
  // record when capture resumes or when the writer is flushed or destroyed,
  // unless capture ends first: the disk fails during the gap (failed()), the
  // GAP record itself crosses the byte cap of a log that cannot rotate
  // (capture_stopped(), `<path>.capped`), or the process is killed. Such a
  // gap has no GAP record but is still counted here, so incomplete() and the
  // registry's kFlagLogGap report it.
  std::uint64_t gaps() const noexcept;
  // Sets Options::gap_flags after construction, for a word that exists
  // only once the writer does (a node's registry row, claimed after its
  // loop is built); an empty target stops reporting, before the word goes.
  // Only from the thread that records (the loop's), or before start().
  void set_gap_flags(const GapFlagTarget& target) noexcept;
  // Records dropped in every gap so far. Lock-free; any thread.
  std::uint64_t lost_records() const noexcept;
  // A gap is open: records are being dropped now. Lock-free; any thread.
  bool losing() const noexcept;
  // The log is not a complete record of its run: failed() or gaps() > 0.
  // What a node's and the bridge's exit status say. Lock-free; any thread.
  bool incomplete() const noexcept;

  // True once capture ended for good at the byte cap (a log that cannot
  // rotate). Never waits.
  bool capture_stopped() const noexcept;

  // True once the log is missing records because of Options::max_bytes: its
  // oldest segment was deleted, or (where it cannot rotate) a record would
  // have crossed the cap.
  bool capped() const noexcept;

  std::uint64_t session_id() const noexcept;

  // How many times the writer thread has returned from a sleep (a post, a
  // write coming due or the periodic sync), whether or not it then found
  // work: what REQ-RT-21 bounds. A write that blocks is not counted.
  std::uint64_t wakeups() const noexcept;

 private:
  // A counting semaphore: post() never blocks, never takes a lock and is never
  // lost -- a post before the wait makes the wait return at once.
  class Wakeup {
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
#else
    sem_t semaphore_{};
#endif
  };

  struct Chunk {
    std::vector<std::byte> data;
    std::size_t used{0};
    std::atomic<std::size_t> committed{0};
    std::size_t written{0};  // Consumer only.
    // The log segment its records belong to. Set by the producer when it
    // takes the chunk, before any record is committed to it.
    std::uint64_t segment{0};
  };

  // All state lives behind a pointer so that moving a LogWriter never has to
  // move a running thread, a mutex or a condition variable.
  struct State {
    explicit State(std::string path, LogFileSinkOps ops = {});
    ~State();

    // What take() did with a record.
    enum class Take { kTaken, kPoolFull, kTooLarge, kStopped };

    void append(RecordHeader header,
                std::span<const std::byte> payload) noexcept;
    // Copies a sealed record into the active chunk, rotating the segment or
    // handing the chunk over as needed. kStopped: the byte cap ended capture.
    Take take(const RecordHeader& header,
              std::span<const std::byte> stored) noexcept;
    bool room_to_resume() const noexcept;
    Take take_gap(std::int64_t now_ns) noexcept;
    // flush() and destruction, once every chunk handed over is written:
    // closes an open gap (GAP_CLOSED_AT_FLUSH) and takes a held EXIT.
    // Whether it took a record.
    bool close_at_stop() noexcept;
    // Hands everything over and waits until it is written, closing an open
    // gap and taking a held EXIT on the way.
    void settle() noexcept;
    void wait_written() noexcept;
    void submit_active() noexcept;
    bool acquire_chunk() noexcept;
    void write_chunk(Chunk& chunk) noexcept;
    void discard_buffered() noexcept;
    void sync(bool durable) noexcept;
    void drain() noexcept;
    // Options::clock's time, else the steady clock's.
    std::chrono::steady_clock::time_point now() const noexcept;
    // The writer thread's sleep: until a post or `deadline` (see
    // LogWriterClock for how Options::clock ends it).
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
    // Producer only, after start(): the segment records are accepted into,
    // and its bytes so far, prefix included.
    std::uint64_t segment{0};
    std::uint64_t segment_used{0};
    // Record time per segment (Options::window / segment_count, at least
    // Options::sync_interval); zero when segments end on bytes only.
    std::uint64_t segment_span_ns{0};
    // Producer only: the now_ns of the segment's first record.
    std::int64_t segment_first_ns{0};
    // Producer only: true once start() has configured the log (and, in
    // synchronous mode, written the prefix to offset 0).
    bool started{false};
    // Synchronous mode only: chunks submitted before start() are held here
    // until start() writes the prefix, never flushed to offset 0 ahead of it.
    std::vector<std::byte> pre_start_sync;

    std::deque<Chunk> pool;
    // Writer only: when it last wrote (see Options::write_interval); empty
    // until its first write, so that a first record is written at once
    // however recently the host booted (the steady clock counts from boot).
    std::optional<std::chrono::steady_clock::time_point> last_write;
    Chunk* active{nullptr};
    std::atomic<std::uint64_t> submitted{0};
    std::atomic<std::uint64_t> completed{0};
    // Set by the writer before it checks for work and sleeps on `wake`; the
    // producer posts `wake` for a record only when it finds it set (and for
    // every hand-off), clearing it. Both
    // sides use sequentially consistent operations on this, `submitted` and
    // a chunk's `committed`, so either the writer sees the submission or
    // record, or the producer sees the writer idle and posts, and the
    // semaphore keeps a post that lands before the wait.
    std::atomic<bool> writer_idle{false};
    std::atomic<std::uint64_t> wakeups{0};  // See LogWriter::wakeups().
    Wakeup wake;

    // BYTE_CAP: a log that cannot rotate reached Options::max_bytes, and
    // capture is over.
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
    std::thread writer;
    std::atomic<bool> stopping{false};
    std::atomic<bool> flushing{false};
  };

  std::unique_ptr<State> state_;
};

static_assert(RecorderPolicy<LogWriter>);

}  // namespace talos::event::log
