#pragma once

// Fixtures shared by the event log's tests (log_test.cc;
// log_writer_clock_test.cc, the cases that run the background writer on a
// clock the test drives; log_real_clock_test.cc, the cases that need the
// real one): log paths, a manifest and payloads, a reader's whole output, a
// descriptor closed under a writer, a gate standing for a disk that does not
// return, the gated dispatches written behind it, the writer's clock and
// the writer's thread.

#include <gtest/gtest.h>
#if defined(_WIN32)
#include <process.h>
#else
#include <sys/stat.h>
#include <unistd.h>
#endif

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <mutex>
#include <set>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "talOS/events/context.h"
#include "talOS/events/log/format.h"
#include "talOS/events/log/log_reader.h"
#include "talOS/events/log/log_writer.h"
#include "talOS/events/manifest.h"
#include "talOS/events/time.h"
#include "talOS/schema/identity.h"

namespace talos::event::log::log_test {

inline std::string TempPath(std::string_view suffix) {
#if defined(_WIN32)
  const int pid = ::_getpid();
#else
  const auto pid = ::getpid();
#endif
  return (std::filesystem::path{::testing::TempDir()} /
          ("talos_log_test_" + std::to_string(pid) + "_" + std::string{suffix} +
           ".tlog"))
      .string();
}

inline Manifest MakeManifest() {
  Manifest manifest;

  Registration timer;
  timer.id = 0;
  timer.kind = SourceKind::TIMER;
  timer.name = "tick";
  timer.message_bytes = 8;
  timer.alignment = 8;
  timer.period_ns = 1'000'000;
  timer.offset_ns = 0;
  manifest.push_back(timer);

  Registration watcher;
  watcher.id = 1;
  watcher.kind = SourceKind::WATCHER;
  // Exactly MAX_SOURCE_NAME characters: must survive round trip untruncated.
  watcher.name = std::string(MAX_SOURCE_NAME, 'q');
  watcher.message_bytes = 128;
  watcher.alignment = 4;
  watcher.period_ns = 0;
  watcher.offset_ns = 0;
  manifest.push_back(watcher);

  Registration sender;
  sender.id = 2;
  sender.kind = SourceKind::SENDER;
  sender.name = "cmd_topic";
  sender.message_bytes = 32;
  sender.alignment = 4;
  sender.period_ns = 0;
  sender.offset_ns = 0;
  manifest.push_back(sender);

  // A struct topic with reflection bytes (any bytes: the log does not parse
  // them) and a byte topic with none.
  manifest[1].schema = {"log_test.Sample", 0x0123456789abcdefULL,
                        std::string{"\x00\x01"
                                    "bfbs\xff",
                                    7}};
  manifest[2].schema = schema::Bytes();

  return manifest;
}

// Where the first record begins in a log of MakeManifest().
inline std::size_t RecordsOffset() {
  std::size_t offset = sizeof(FileHeader);
  for (const auto& reg : MakeManifest()) {
    offset +=
        sizeof(ManifestEntry) + reg.schema.name.size() + reg.schema.bfbs.size();
  }
  return offset;
}

inline std::vector<std::byte> MakePayload(std::size_t size, int seed) {
  std::vector<std::byte> payload(size);
  for (std::size_t i = 0; i < size; ++i) {
    payload[i] = static_cast<std::byte>((seed + static_cast<int>(i)) % 256);
  }
  return payload;
}

// Everything one reader returns from a log, and what it counted.
struct ReadBack {
  struct Read {
    RecordHeader header{};
    std::vector<std::byte> payload;
    LogReader::Record view() const { return {header, payload, 0}; }
  };
  std::vector<Read> records;
  std::size_t gaps{0};
  LogDamage damage;
};

inline ReadBack ReadAll(const std::string& path, bool windowed) {
  ReadBack back;
  const auto take = [&](auto& reader) {
    LogReader::Record record;
    while (reader.next(record)) {
      back.records.push_back(
          {record.header, {record.payload.begin(), record.payload.end()}});
    }
    back.gaps = reader.gaps();
    back.damage = reader.damage();
  };
  if (windowed) {
    WindowedLogReader reader{path};
    take(reader);
  } else {
    LogReader reader{path};
    take(reader);
  }
  return back;
}

#if !defined(_WIN32)
// Invalidate only this writer's descriptor once its header is written
// (after start() and, for a background writer, a flush()). No descriptors
// may be opened until the writer is destroyed, since it still owns the
// now-invalid descriptor number.
inline bool CloseLogDescriptor(const std::string& path) {
  struct stat target {};
  if (::stat(path.c_str(), &target) != 0) return false;
  const auto limit = ::sysconf(_SC_OPEN_MAX);
  for (int fd = 0; fd < limit; ++fd) {
    struct stat candidate {};
    if (::fstat(fd, &candidate) == 0 && candidate.st_dev == target.st_dev &&
        candidate.st_ino == target.st_ino) {
      return ::close(fd) == 0;
    }
  }
  return false;
}
#endif

// Holds a background writer in LogWriterOptions::before_write, standing for a
// disk that does not return: while closed, each write waits for a permit.
// entries() counts the writes begun, so with write_interval and
// sync_interval too long to come due, entry n + 1 shows n chunks written;
// await_entries() waits for a count, woken by the entry itself.
class WriteGate {
 public:
  std::function<void()> hook() {
    return [this] { enter(); };
  }
  void close() {
    const std::lock_guard lock{mutex_};
    open_ = false;
  }
  void open() {
    const std::lock_guard lock{mutex_};
    open_ = true;
    changed_.notify_all();
  }
  void permit() {
    const std::lock_guard lock{mutex_};
    ++permits_;
    changed_.notify_all();
  }
  std::uint64_t entries() const { return entries_.load(); }
  // Whether entries() reached exactly `n`. The deadline only bounds a hang:
  // each entry notifies, so no wait is polled.
  bool await_entries(std::uint64_t n) {
    std::unique_lock lock{mutex_};
    return changed_.wait_for(lock, std::chrono::seconds{10},
                             [&] { return entries_.load() == n; });
  }

 private:
  void enter() {
    std::unique_lock lock{mutex_};
    entries_.fetch_add(1);
    changed_.notify_all();
    changed_.wait(lock, [this] { return open_ || permits_ > 0; });
    if (!open_) --permits_;
  }

  std::mutex mutex_;
  std::condition_variable changed_;
  bool open_{true};
  int permits_{0};
  std::atomic<std::uint64_t> entries_{0};
};

// Opens the gate when it leaves scope, before the writer declared ahead of it
// is destroyed (which waits for every write), however the test ended.
struct OpenAtExit {
  WriteGate& gate;
  ~OpenAtExit() { gate.open(); }
};

// A LogWriterClock the test drives (LogWriterOptions::clock): its time
// moves only by advance(), and a writer asleep until a deadline on it wakes
// when advance() reaches that deadline, never otherwise. The writer reports
// a sleep only once it found no post pending, so while the test's thread
// does nothing a writer that is asleep() stays asleep: await_asleep() after
// an action that woke it finds it done with what that action gave it.
class ManualLogClock final : public LogWriterClock {
 public:
  explicit ManualLogClock(time_point start = time_point{}) : now_{start} {}

  time_point now() noexcept override {
    const std::lock_guard lock{mutex_};
    return now_;
  }
  void attach(std::function<void()> wake) override {
    const std::lock_guard lock{mutex_};
    wake_ = std::move(wake);
  }
  void asleep(time_point deadline, bool idle) noexcept override {
    const std::lock_guard lock{mutex_};
    ++sleeps_;
    deadline_ = deadline;
    idle_ = idle;
    if (now_ >= deadline) {
      wake_();
    } else {
      asleep_ = true;
    }
    changed_.notify_all();
  }
  void awake() noexcept override {
    const std::lock_guard lock{mutex_};
    asleep_ = false;
    changed_.notify_all();
  }

  // Moves time on by `step`; whether that reached the deadline of the
  // writer's sleep, and so woke it.
  bool advance(std::chrono::nanoseconds step) {
    const std::lock_guard lock{mutex_};
    now_ += step;
    if (!asleep_ || now_ < deadline_) return false;
    asleep_ = false;
    wake_();
    return true;
  }
  // The sleeps the writer has begun.
  std::uint64_t sleeps() const {
    const std::lock_guard lock{mutex_};
    return sleeps_;
  }
  // The writer sleeps marked idle: a record committed now wakes it.
  bool idle() const {
    const std::lock_guard lock{mutex_};
    return asleep_ && idle_;
  }
  // Whether the writer began a sleep after its first `sleeps` and sleeps
  // now. The deadline only bounds a hang: each sleep notifies, so no wait is
  // polled.
  bool await_asleep(std::uint64_t sleeps) {
    std::unique_lock lock{mutex_};
    return changed_.wait_for(lock, std::chrono::seconds{10},
                             [&] { return sleeps_ > sleeps && asleep_; });
  }
  // The same for a sleep waiting to write, not idle: where an action may
  // leave the writer idle for an instant before a record it committed last
  // posts (a hand-off, then the record that did not fit), only that sleep
  // has every post behind it.
  bool await_waiting(std::uint64_t sleeps) {
    std::unique_lock lock{mutex_};
    return changed_.wait_for(lock, std::chrono::seconds{10}, [&] {
      return sleeps_ > sleeps && asleep_ && !idle_;
    });
  }

 private:
  mutable std::mutex mutex_;
  std::condition_variable changed_;
  time_point now_;
  std::function<void()> wake_;
  time_point deadline_{};
  bool idle_{false};
  bool asleep_{false};
  std::uint64_t sleeps_{0};
};

// A background writer of four 4096-byte chunks behind `gate`: 32 records of
// 128 bytes to a chunk, and nothing written but a handed-over chunk.
inline LogWriter::Options GatedOptions(WriteGate& gate,
                                       std::size_t chunks = 4) {
  LogWriter::Options options{4096, chunks, /*background=*/true};
  options.write_interval = std::chrono::hours{24};
  options.sync_interval = std::chrono::hours{24};
  options.before_write = gate.hook();
  return options;
}

// Dispatch `d`'s two records, a TIMER and a SEND of 64 bytes each, at
// 1000 ns per dispatch and 10 ns later.
inline void GatedTimer(LogWriter& writer, std::uint64_t d) {
  Context context{};
  context.kind = EventKind::TIMER;
  context.dispatch_index = d;
  context.event_time =
      MonotonicTime::from_nanos(static_cast<std::int64_t>(d) * 1000);
  context.now = MonotonicTime::from_nanos(context.event_time.nanos() + 10);
  context.sequence = d;
  const std::vector<std::byte> payload(64, std::byte{0x5a});
  writer.dispatch(context, payload);
}

inline void GatedSend(LogWriter& writer, std::uint64_t d) {
  Context context{};  // the dispatch's, as a handler's send passes it
  context.dispatch_index = d;
  context.event_time =
      MonotonicTime::from_nanos(static_cast<std::int64_t>(d) * 1000);
  context.now = MonotonicTime::from_nanos(context.event_time.nanos() + 10);
  const std::vector<std::byte> payload(64, std::byte{0xa5});
  writer.send(context, 2, payload, 0, d);
}

inline void GatedDispatch(LogWriter& writer, std::uint64_t d) {
  GatedTimer(writer, d);
  GatedSend(writer, d);
}

inline void GatedExit(LogWriter& writer, std::uint64_t d) {
  Context context{};
  context.kind = EventKind::EXIT;
  context.dispatch_index = d;
  context.event_time =
      MonotonicTime::from_nanos(static_cast<std::int64_t>(d) * 1000);
  context.now = MonotonicTime::from_nanos(context.event_time.nanos() + 10);
  writer.finish(context);
}

#if defined(__linux__)
// This process's thread ids (/proc/self/task).
inline std::set<pid_t> ThreadIds() {
  std::set<pid_t> ids;
  for (const auto& entry :
       std::filesystem::directory_iterator{"/proc/self/task"}) {
    ids.insert(static_cast<pid_t>(std::stol(entry.path().filename().string())));
  }
  return ids;
}

// The one thread in ThreadIds() that is not in `before`, or 0.
inline pid_t NewThread(const std::set<pid_t>& before) {
  pid_t found = 0;
  for (const pid_t id : ThreadIds()) {
    if (before.contains(id)) continue;
    if (found != 0) return 0;
    found = id;
  }
  return found;
}
#endif

}  // namespace talos::event::log::log_test
