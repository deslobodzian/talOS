#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <map>
#include <mutex>
#include <optional>
#include <ostream>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <vector>

#include "gtest/gtest.h"
#include "talOS/events/context.h"
#include "talOS/events/log/format.h"
#include "talOS/events/log/log_file_sink.h"
#include "talOS/events/log/log_fixture_test_support.h"
#include "talOS/events/log/log_reader.h"
#include "talOS/events/log/log_test_support.h"
#include "talOS/events/log/log_writer.h"
#include "talOS/events/time.h"
#include "talOS/process/durable_sync.h"

namespace talos::event::log {
namespace {

using log_test::CloseLogDescriptor;
using log_test::DispatchSimple;
using log_test::FileSize;
using log_test::LogTest;
using log_test::MakeManifest;
using log_test::MakePayload;
using log_test::ReadAll;
using log_test::ReadBack;
using log_test::RecordsOffset;
using log_test::WriteFixture;

constexpr std::int64_t kSecondNs = 1'000'000'000;

using LogDurability = LogTest;
using LogCapture = LogTest;

// Tracks fd -> path across LogFileSinkOps open/close/rename so durability
// tests can inspect or fault operations by target path.
struct TrackedSinkOps {
  std::mutex mutex;
  std::map<int, std::string> fd_paths;
  LogFileSinkOps ops;

  TrackedSinkOps() {
    ops.open = [this](const char* target, int flags, mode_t mode) {
      const int fd = (flags & O_CREAT) != 0 ? ::open(target, flags, mode)
                                            : ::open(target, flags);
      if (fd >= 0) {
        std::lock_guard lock{mutex};
        fd_paths[fd] = target;
      }
      return fd;
    };
    ops.close = [this](int fd) {
      {
        std::lock_guard lock{mutex};
        fd_paths.erase(fd);
      }
      return ::close(fd);
    };
    ops.rename = [this](const char* from, const char* to) {
      {
        std::lock_guard lock{mutex};
        for (auto& [open_fd, mapped] : fd_paths) {
          if (mapped == from) mapped = to;
        }
      }
      return ::rename(from, to);
    };
  }

  std::string PathOf(int fd) {
    std::lock_guard lock{mutex};
    const auto it = fd_paths.find(fd);
    return it != fd_paths.end() ? it->second : "<unknown>";
  }
};

// REQ-RT-11 REQ-OPS-44
TEST_F(LogDurability, FlushReportsFsyncFailure) {
  const std::string path = Path("flush_sync_closed");
  for (const bool background : {false, true}) {
    LogWriter writer{path, "sync_failure",
                     LogWriter::Options{4096, 2, background}};
    writer.start({}, {});
    writer.flush();
    ASSERT_TRUE(CloseLogDescriptor(path));
    EXPECT_FALSE(writer.failed());
    writer.flush();
    EXPECT_TRUE(writer.failed());
    EXPECT_TRUE(writer.incomplete());
    writer.flush();
    EXPECT_TRUE(writer.failed());
  }
}

// REQ-OPS-12: flush() durable-syncs once; destroying with no further writes
// skips redundant DurableSync, while post-flush writes or a failed flush still
// durable-sync on destruction.
TEST_F(LogDurability, DestructionSkipsRedundantDurableSyncAfterFlush) {
  const std::string path = Path("skip_redundant_durable_sync");
  for (const bool background : {false, true}) {
    SCOPED_TRACE(background ? "background" : "synchronous");
    const auto make_opts = [&](std::atomic<int>& syncs, bool fail_first) {
      LogWriter::Options options{4096, 2, background};
      options.sync_interval = std::chrono::hours{1};
      options.sink_ops.durable_sync = [&, fail_first](int fd) {
        if (syncs.fetch_add(1) == 0 && fail_first) {
          errno = EIO;
          return -1;
        }
        return process::DurableSync(fd);
      };
      return options;
    };

    // Case 1: write, flush(), destroy with no further writes -> 1 durable sync.
    {
      std::atomic<int> syncs{0};
      {
        LogWriter writer{path, "no_double_sync", make_opts(syncs, false)};
        writer.start({}, {});
        DispatchSimple(writer, 1, 16, 1);
        Context exit_ctx{};
        exit_ctx.kind = EventKind::EXIT;
        exit_ctx.dispatch_index = 2;
        writer.finish(exit_ctx);
        writer.flush();
        ASSERT_FALSE(writer.failed()) << writer.error();
        EXPECT_EQ(syncs.load(), 1);
      }
      EXPECT_EQ(syncs.load(), 1)
          << "destructor ran a redundant DurableSync after flush()";
    }
    // Case 2: write after flush() -> destructor durable-syncs the new bytes.
    {
      std::atomic<int> syncs{0};
      {
        LogWriter writer{path, "dirty_after_flush", make_opts(syncs, false)};
        writer.start({}, {});
        DispatchSimple(writer, 1, 16, 1);
        writer.flush();
        ASSERT_EQ(syncs.load(), 1);
        DispatchSimple(writer, 2, 16, 2);
      }
      EXPECT_EQ(syncs.load(), 2)
          << "destructor skipped DurableSync after post-flush writes";
    }
    // Case 3: failed durable_sync during flush() leaves needs_durable_sync set.
    {
      std::atomic<int> syncs{0};
      {
        LogWriter writer{path, "failed_flush_sync", make_opts(syncs, true)};
        writer.start({}, {});
        DispatchSimple(writer, 1, 16, 1);
        writer.flush();
        EXPECT_TRUE(writer.failed());
        ASSERT_EQ(syncs.load(), 1);
      }
      EXPECT_EQ(syncs.load(), 2)
          << "failed durable sync must not clear needs_durable_sync";
    }
  }
}

// REQ-OPS-12: when flush() coincides with a due periodic sync, the background
// writer skips periodic sync(false) so flush() does not stack fsyncs.
TEST_F(LogDurability, FlushSkipsCoincidingPeriodicSync) {
  const std::string path = Path("flush_skips_periodic_sync");
  std::mutex gate_mutex;
  std::condition_variable gate_cv;
  bool open_released = false;
  bool write_released = false;
  std::atomic<bool> open_entered{false};
  std::atomic<int> write_entries{0};
  std::atomic<int> periodic_syncs{0};
  std::atomic<int> durable_syncs{0};
  int periodic_at_durable = -1;
  std::uint64_t wakeups_at_durable = 999;
  const LogWriter* writer_ptr = nullptr;

  {
    LogWriter::Options options{4096, 2, /*background=*/true};
    options.write_interval = std::chrono::hours{1};
    options.sync_interval = std::chrono::nanoseconds{0};
    options.sink_ops.open = [&](const char* target, int flags, mode_t mode) {
      {
        std::unique_lock lock{gate_mutex};
        open_entered.store(true);
        gate_cv.notify_all();
        gate_cv.wait(lock, [&] { return open_released; });
      }
      return (flags & O_CREAT) != 0 ? ::open(target, flags, mode)
                                    : ::open(target, flags);
    };
    options.sink_ops.periodic_sync = [&](int) {
      periodic_syncs.fetch_add(1);
      return 0;
    };
    options.sink_ops.durable_sync = [&](int fd) {
      durable_syncs.fetch_add(1);
      if (periodic_at_durable < 0) {
        periodic_at_durable = periodic_syncs.load();
        wakeups_at_durable = writer_ptr->wakeups();
      }
      return process::DurableSync(fd);
    };
    options.before_write = [&] {
      std::unique_lock lock{gate_mutex};
      write_entries.fetch_add(1);
      gate_cv.notify_all();
      gate_cv.wait(lock, [&] { return write_released; });
    };
    options.before_flush_wait = [&] {
      {
        std::lock_guard lock{gate_mutex};
        write_released = true;
      }
      gate_cv.notify_all();
    };

    LogWriter writer{path, "flush_periodic", std::move(options)};
    writer_ptr = &writer;
    struct ReleaseGates {
      std::mutex& mutex;
      std::condition_variable& cv;
      bool& open_flag;
      bool& write_flag;
      ~ReleaseGates() {
        {
          std::lock_guard lock{mutex};
          open_flag = true;
          write_flag = true;
        }
        cv.notify_all();
      }
    } release_gates{gate_mutex, gate_cv, open_released, write_released};
    const auto entered = [&](const auto& done) {
      std::unique_lock lock{gate_mutex};
      return gate_cv.wait_for(lock, std::chrono::seconds{10}, done);
    };
    writer.start({}, {});
    ASSERT_TRUE(entered([&] { return open_entered.load(); }));
    DispatchSimple(writer, 1, 16, 1);
    {
      std::lock_guard lock{gate_mutex};
      open_released = true;
    }
    gate_cv.notify_all();
    ASSERT_TRUE(entered([&] { return write_entries.load() == 1; }));
    ASSERT_EQ(periodic_syncs.load(), 0);

    writer.flush();
    ASSERT_FALSE(writer.failed()) << writer.error();
    EXPECT_EQ(periodic_at_durable, 0)
        << "writer ran periodic sync right before flush()'s DurableSync";
    EXPECT_EQ(wakeups_at_durable, 0u)
        << "writer polled wake while parked in flush_cv during drain()";
    EXPECT_EQ(durable_syncs.load(), 1);
  }
  EXPECT_EQ(durable_syncs.load(), 1);
}

// REQ-OPS-12: when a non-rotating byte cap trips after flush() cleared
// needs_durable_sync_, destruction still creates and durable-syncs `.capped`
// without re-syncing the log; an unopened sink never creates `.capped`.
TEST_F(LogDurability, DestructionMarksCappedWhenByteCapTripsAfterFlush) {
  {
    const std::string unopened = Path("unopened_sink");
    LogFileSink sink{unopened};
    sink.sync(/*durable=*/true, /*capture_stopped=*/true);
    EXPECT_FALSE(std::filesystem::exists(CappedMarkerPath(unopened)));
  }

  for (const bool background : {false, true}) {
    SCOPED_TRACE(background ? "background" : "synchronous");
    const std::string path = Path(background ? "byte_cap_bg" : "byte_cap_sync");
    const std::string marker = CappedMarkerPath(path);
    TrackedSinkOps tracked;
    std::atomic<int> log_durable_syncs{0};
    std::atomic<int> marker_durable_syncs{0};

    LogWriter::Options options{4096, 2, background};
    options.sync_interval = std::chrono::hours{1};
    options.max_bytes = sizeof(FileHeader) + sizeof(RecordHeader) + 16;
    options.sink_ops = tracked.ops;
    options.sink_ops.durable_sync = [&](int fd) {
      const std::string target = tracked.PathOf(fd);
      if (target == path) log_durable_syncs.fetch_add(1);
      if (target == marker) marker_durable_syncs.fetch_add(1);
      return process::DurableSync(fd);
    };

    {
      LogWriter writer{path, "cap_after_flush", std::move(options)};
      writer.start({}, {});
      DispatchSimple(writer, 1, 16, 1);
      writer.flush();
      ASSERT_FALSE(writer.failed()) << writer.error();
      ASSERT_FALSE(writer.capture_stopped());
      ASSERT_FALSE(std::filesystem::exists(marker));
      ASSERT_EQ(log_durable_syncs.load(), 1);
      ASSERT_EQ(marker_durable_syncs.load(), 0);

      DispatchSimple(writer, 2, 16, 2);
      if (background) {
        // In compressed mode, on-disk byte caps are checked on the writer
        // thread as blocks flush; flush/destruction completes the check.
        writer.flush();
      }
      ASSERT_TRUE(writer.capture_stopped());
      ASSERT_TRUE(writer.capped());
    }
    EXPECT_TRUE(std::filesystem::exists(marker));
    EXPECT_EQ(log_durable_syncs.load(), background ? 2 : 1);
    EXPECT_EQ(marker_durable_syncs.load(), 1);
  }
}

struct SinkEvent {
  std::string op;
  std::string detail;
  std::optional<off_t> size;
  bool operator==(const SinkEvent& o) const {
    return op == o.op && detail == o.detail &&
           (!size.has_value() || !o.size.has_value() || *size == *o.size);
  }
};

std::ostream& operator<<(std::ostream& os, const SinkEvent& e) {
  os << e.op << "(" << e.detail;
  if (e.size) os << ", size=" << *e.size;
  return os << ")";
}

// REQ-OPS-12
TEST_F(LogDurability, RotateToDurableSyncsSegmentsMarkerAndDirectoryInOrder) {
  const std::string dir = dir_.file("rotate_ops12").string();
  ASSERT_TRUE(std::filesystem::create_directories(dir));
  const std::string path = dir + "/node.tlog";
  const std::string staged = path + ".next";
  const std::string marker = CappedMarkerPath(path);

  TrackedSinkOps tracked;
  std::vector<SinkEvent> events;
  const auto base_rename = tracked.ops.rename;
  tracked.ops.durable_sync = [&](int fd) {
    struct stat st {};
    const off_t size = ::fstat(fd, &st) == 0 ? st.st_size : -1;
    events.push_back({"durable_sync", tracked.PathOf(fd), size});
    return process::DurableSync(fd);
  };
  tracked.ops.rename = [&](const char* from, const char* to) {
    events.push_back({"rename", std::string{from} + "->" + to, 0});
    return base_rename(from, to);
  };
  tracked.ops.unlink = [&](const char* target) {
    events.push_back({"unlink", target, 0});
    return ::unlink(target);
  };

  const std::vector<std::byte> prefix = MakePayload(128, 1);
  const std::vector<std::byte> body0 = MakePayload(32, 2);
  const std::vector<std::byte> body1 = MakePayload(48, 3);
  const auto prefix_sz = static_cast<off_t>(prefix.size());

  LogFileSink sink{path, tracked.ops};
  sink.open_sync();
  sink.configure_segments(prefix, /*segment_count=*/2);
  sink.write_prefix_sync();
  ASSERT_EQ(sink.write_bytes(body0.data(), body0.size()), body0.size());

  // Segment 0 -> 1: under segment_count (2), no unlink yet.
  events.clear();
  sink.rotate_to(1);
  ASSERT_FALSE(sink.failed()) << sink.error();
  EXPECT_FALSE(sink.head_dropped());
  EXPECT_EQ(sink.file_segment(), 1u);
  EXPECT_EQ(
      events,
      (std::vector<SinkEvent>{
          {"durable_sync", path, prefix_sz + static_cast<off_t>(body0.size())},
          {"durable_sync", staged, prefix_sz},
          {"rename", path + "->" + LogSegmentPath(path, 0), 0},
          {"rename", staged + "->" + path, 0},
          {"durable_sync", dir, std::nullopt},
      }));

  // Segment 1 -> 2: reaches segment_count (2), `.capped` and dir sync first.
  ASSERT_EQ(sink.write_bytes(body1.data(), body1.size()), body1.size());
  events.clear();
  sink.rotate_to(2);
  ASSERT_FALSE(sink.failed()) << sink.error();
  EXPECT_TRUE(sink.head_dropped());
  EXPECT_EQ(sink.file_segment(), 2u);
  EXPECT_EQ(
      events,
      (std::vector<SinkEvent>{
          {"durable_sync", path, prefix_sz + static_cast<off_t>(body1.size())},
          {"durable_sync", staged, prefix_sz},
          {"durable_sync", marker, 0},
          {"durable_sync", dir, std::nullopt},
          {"rename", path + "->" + LogSegmentPath(path, 1), 0},
          {"rename", staged + "->" + path, 0},
          {"unlink", LogSegmentPath(path, 0), 0},
          {"durable_sync", dir, std::nullopt},
      }));

  // Segment 2 -> 3: `.capped` already durable; unlinks segment 1.
  events.clear();
  sink.rotate_to(3);
  ASSERT_FALSE(sink.failed()) << sink.error();
  EXPECT_EQ(sink.file_segment(), 3u);
  EXPECT_EQ(events, (std::vector<SinkEvent>{
                        {"durable_sync", path, std::nullopt},
                        {"durable_sync", staged, prefix_sz},
                        {"rename", path + "->" + LogSegmentPath(path, 2), 0},
                        {"rename", staged + "->" + path, 0},
                        {"unlink", LogSegmentPath(path, 1), 0},
                        {"durable_sync", dir, std::nullopt},
                    }));
}

// REQ-OPS-09
// REQ-OPS-14
TEST_F(LogDurability,
       RotateToAbortsWithoutUnlinkingOrLeakingStagedWhenMarkerOrDirSyncFails) {
  enum class Failure {
    kMarkerOpen,
    kMarkerSync,
    kDirSyncAfterMarker,
    kRenameActive,
  };
  for (const Failure failure :
       {Failure::kMarkerOpen, Failure::kMarkerSync,
        Failure::kDirSyncAfterMarker, Failure::kRenameActive}) {
    SCOPED_TRACE(static_cast<int>(failure));
    const std::string dir =
        dir_.file("rotate_fail_" + std::to_string(static_cast<int>(failure)))
            .string();
    ASSERT_TRUE(std::filesystem::create_directories(dir));
    const std::string path = dir + "/node.tlog";
    const std::string staged = path + ".next";
    const std::string marker = CappedMarkerPath(path);
    const std::string seg0 = LogSegmentPath(path, 0);

    TrackedSinkOps tracked;
    const auto base_open = tracked.ops.open;
    const auto base_rename = tracked.ops.rename;
    bool arm_failure = false;
    int rename_calls = 0;
    int seg0_unlinks = 0;

    tracked.ops.open = [&](const char* target, int flags, mode_t mode) {
      if (arm_failure && failure == Failure::kMarkerOpen &&
          std::string_view{target} == marker) {
        errno = ENOSPC;
        return -1;
      }
      return base_open(target, flags, mode);
    };
    tracked.ops.durable_sync = [&](int fd) {
      const std::string target = tracked.PathOf(fd);
      if (arm_failure &&
          ((failure == Failure::kMarkerSync && target == marker) ||
           (failure == Failure::kDirSyncAfterMarker && target == dir))) {
        errno = EIO;
        return -1;
      }
      return process::DurableSync(fd);
    };
    tracked.ops.rename = [&](const char* from, const char* to) {
      if (arm_failure) {
        ++rename_calls;
        if (failure == Failure::kRenameActive &&
            std::string_view{from} == path) {
          errno = EIO;
          return -1;
        }
      }
      return base_rename(from, to);
    };
    tracked.ops.unlink = [&](const char* target) {
      if (arm_failure && std::string_view{target} == seg0) ++seg0_unlinks;
      return ::unlink(target);
    };

    const std::vector<std::byte> prefix = MakePayload(128, 1);
    const std::vector<std::byte> body0 = MakePayload(32, 2);
    const std::vector<std::byte> body1 = MakePayload(48, 3);
    LogFileSink sink{path, tracked.ops};
    sink.open_sync();
    sink.configure_segments(prefix, /*segment_count=*/2);
    sink.write_prefix_sync();
    ASSERT_EQ(sink.write_bytes(body0.data(), body0.size()), body0.size());
    sink.rotate_to(1);
    ASSERT_FALSE(sink.failed()) << sink.error();
    ASSERT_TRUE(std::filesystem::exists(seg0));
    ASSERT_EQ(sink.write_bytes(body1.data(), body1.size()), body1.size());

    arm_failure = true;
    sink.rotate_to(2);
    EXPECT_TRUE(sink.failed());
    EXPECT_EQ(sink.file_segment(), 1u);
    EXPECT_EQ(seg0_unlinks, 0);
    EXPECT_TRUE(std::filesystem::exists(seg0));
    EXPECT_FALSE(std::filesystem::exists(staged))
        << "staged .next file leaked after rotation failure";
    if (failure != Failure::kRenameActive) {
      EXPECT_FALSE(sink.head_dropped());
      EXPECT_EQ(rename_calls, 0);
    } else {
      EXPECT_TRUE(sink.head_dropped());
    }
  }
}

// REQ-OPS-09
TEST_F(LogCapture, ByteCapKeepsTheNewestRecords) {
  for (const bool background : {false, true}) {
    SCOPED_TRACE(background);
    const std::string path = Path(background ? "tail_bg" : "tail_sync");
    const std::uint64_t cap = 4 * (RecordsOffset() + sizeof(BlockHeader) +
                                   sizeof(RecordHeader) + 128);
    constexpr std::uint64_t kRecords = 200;
    {
      LogWriter writer{path, "tail",
                       LogWriter::Options{256, 64, background, cap}};
      writer.start(MakeManifest(), {});
      for (std::uint64_t i = 1; i <= kRecords; ++i) {
        DispatchSimple(writer, i, 16, static_cast<int>(i));
      }
      writer.flush();
      EXPECT_TRUE(writer.capped());
      EXPECT_FALSE(writer.capture_stopped());
      EXPECT_FALSE(writer.failed()) << writer.error();
    }
    const std::vector<std::string> files = LogSegmentFiles(path);
    ASSERT_EQ(files.size(), 4u);
    EXPECT_EQ(files.back(), path);
    std::uint64_t total = 0;
    std::vector<std::uint64_t> kept;
    for (const auto& file : files) {
      total += FileSize(file);
      LogReader reader{file};
      LogReader::Record record;
      while (reader.next(record)) kept.push_back(record.header.dispatch_index);
      EXPECT_FALSE(reader.truncated()) << file;
    }
    EXPECT_LE(total, cap);
    ASSERT_GE(kept.size(), 6u);
    for (std::size_t i = 0; i < kept.size(); ++i) {
      EXPECT_EQ(kept[i], kRecords - kept.size() + 1 + i);
    }
    EXPECT_TRUE(std::filesystem::exists(CappedMarkerPath(path)));
  }
}

TEST_F(LogCapture, ByteCapStopsCaptureAndLeavesAValidMarkedLog) {
  for (const bool background : {false, true}) {
    SCOPED_TRACE(background);
    const std::string path = Path(background ? "capped_bg" : "capped_sync");
    constexpr std::size_t kRecord = sizeof(RecordHeader) + 16;
    const std::uint64_t cap =
        RecordsOffset() + sizeof(BlockHeader) + 2 * kRecord;
    {
      LogWriter writer{path, "capped",
                       LogWriter::Options{256, 4, background, cap}};
      writer.start(MakeManifest(), {});
      for (std::uint64_t i = 1; i <= 100; ++i) {
        DispatchSimple(writer, i, 16, static_cast<int>(i));
      }
      writer.flush();
      EXPECT_TRUE(writer.capped());
      EXPECT_TRUE(writer.capture_stopped());
      EXPECT_FALSE(writer.failed()) << writer.error();
    }
    EXPECT_LE(FileSize(path), cap);
    EXPECT_TRUE(std::filesystem::exists(CappedMarkerPath(path)));
    LogReader reader{path};
    LogReader::Record record;
    while (reader.next(record)) {
    }
    EXPECT_GT(reader.record_count(), 0u);
    EXPECT_LT(reader.record_count(), 100u);
    EXPECT_FALSE(reader.truncated());
    EXPECT_EQ(SummarizeLog(path).record_count, reader.record_count());
  }
}

// REQ-RT-11
TEST_F(LogCapture, AGapWhoseResumeCrossesTheCapStopsCapture) {
  for (const bool background : {false, true}) {
    SCOPED_TRACE(background);
    const std::string path = Path(background ? "gap_cap_bg" : "gap_cap_sync");
    // Room for 1 small compressed block (~60 B) plus a few bytes, but NOT an
    // additional GAP block (~100 B).
    const std::uint64_t cap = RecordsOffset() + 80;
    {
      LogWriter writer{path, "gap_cap",
                       LogWriter::Options{256, 4, background, cap}};
      writer.start(MakeManifest(), {});
      DispatchSimple(writer, 1, 16, 1);
      writer.flush();
      DispatchSimple(writer, 2, 1024, 2);
      ASSERT_TRUE(writer.losing());
      ASSERT_FALSE(writer.capture_stopped());
      DispatchSimple(writer, 3, 16, 3);
      writer.flush();
      EXPECT_FALSE(writer.losing());
      EXPECT_TRUE(writer.capture_stopped());
      EXPECT_EQ(writer.gaps(), 1u);
      EXPECT_TRUE(writer.incomplete());
      EXPECT_FALSE(writer.failed()) << writer.error();
    }
    EXPECT_LE(FileSize(path), cap);
    EXPECT_TRUE(std::filesystem::exists(CappedMarkerPath(path)));
    const ReadBack back = ReadAll(path, false);
    ASSERT_EQ(back.records.size(), 1u);
    EXPECT_EQ(back.records[0].header.dispatch_index, 1u);
    EXPECT_EQ(back.gaps, 0u);
  }
}

TEST_F(LogCapture, BudgetTooSmallForHeaderDoesNotGrowOrStopTheNode) {
  for (const bool background : {false, true}) {
    SCOPED_TRACE(background);
    const std::string path =
        Path(background ? "no_header_bg" : "no_header_sync");
    {
      LogWriter writer{path, "tiny", LogWriter::Options{256, 1, background, 1}};
      writer.start(MakeManifest(), {});
      writer.dispatch({}, MakePayload(16, 1));
      writer.flush();
      EXPECT_TRUE(writer.capped());
      EXPECT_FALSE(writer.failed()) << writer.error();
    }
    EXPECT_FALSE(std::filesystem::exists(path));
    EXPECT_TRUE(std::filesystem::exists(CappedMarkerPath(path)));
    EXPECT_EQ(FileSize(CappedMarkerPath(path)), 0u);
  }
}

// REQ-RT-11
// REQ-OPS-12
TEST_F(LogCapture, PreStartSendsUnderTinyCapDoNotFailWriter) {
  constexpr std::size_t kRecord = sizeof(RecordHeader) + 16;
  const std::uint64_t tiny_cap = RecordsOffset() - 1;
  ASSERT_GT(tiny_cap, 2 * kRecord);

  for (const bool background : {false, true}) {
    for (const std::size_t chunk_bytes :
         {std::size_t{256}, std::size_t{kRecord}}) {
      SCOPED_TRACE(::testing::Message() << "background=" << background
                                        << " chunk_bytes=" << chunk_bytes);
      const std::string path =
          Path(std::string{"prestart_tiny_"} + (background ? "bg_" : "sync_") +
               std::to_string(chunk_bytes));
      const std::string marker = CappedMarkerPath(path);
      {
        LogWriter writer{
            path, "prestart_tiny",
            LogWriter::Options{chunk_bytes, 4, background, tiny_cap}};
        writer.send({}, 2, MakePayload(16, 1), 0, 1);
        writer.send({}, 2, MakePayload(16, 2), 0, 2);
        writer.start(MakeManifest(), {});
        writer.send({}, 2, MakePayload(16, 3), 0, 3);
        writer.flush();
        EXPECT_TRUE(writer.capped());
        EXPECT_TRUE(writer.capture_stopped());
        EXPECT_FALSE(writer.failed()) << writer.error();
      }
      EXPECT_FALSE(std::filesystem::exists(path));
      EXPECT_TRUE(std::filesystem::exists(marker));
      EXPECT_EQ(FileSize(marker), 0u);
    }
  }
}

// REQ-RT-11
// REQ-OPS-12
TEST_F(LogCapture, PreStartSynchronousSendsWaitForFileHeader) {
  constexpr std::size_t kRecord = sizeof(RecordHeader) + 16;
  struct Case {
    const char* name;
    std::size_t chunk_bytes;
    std::chrono::nanoseconds sync_interval;
  };
  for (const Case& c : {Case{"chunk_full", kRecord, std::chrono::seconds{1}},
                        Case{"sync_due", 4096, std::chrono::nanoseconds{0}}}) {
    SCOPED_TRACE(c.name);
    const std::string path = Path(std::string{"prestart_sync_"} + c.name);
    {
      LogWriter::Options options{c.chunk_bytes, 1, /*background=*/false};
      options.sync_interval = c.sync_interval;
      LogWriter writer{path, "prestart_sync", options};
      for (int i = 1; i <= 3; ++i)
        writer.send({}, 2, MakePayload(16, i), 0,
                    static_cast<std::uint64_t>(i));
      writer.start(MakeManifest(), {});
      for (int i = 4; i <= 5; ++i)
        writer.send({}, 2, MakePayload(16, i), 0,
                    static_cast<std::uint64_t>(i));
      writer.flush();
      EXPECT_FALSE(writer.failed()) << writer.error();
    }
    const ReadBack back = ReadAll(path, false);
    EXPECT_TRUE(back.damage.clean());
    ASSERT_EQ(back.records.size(), 5u);
    for (std::size_t i = 0; i < 5u; ++i) {
      EXPECT_EQ(back.records[i].header.kind,
                static_cast<std::uint16_t>(EventKind::SEND));
      EXPECT_EQ(back.records[i].header.sequence, i + 1);
      EXPECT_EQ(back.records[i].payload,
                MakePayload(16, static_cast<int>(i + 1)));
    }
  }
}

// REQ-RT-11
// REQ-OPS-12
TEST_F(LogCapture, PreStartSendsCountTowardByteCapAndSegmentBudget) {
  constexpr std::size_t kRecord = sizeof(RecordHeader) + 16;
  for (const bool background : {false, true}) {
    const std::string mode = background ? "bg" : "sync";
    SCOPED_TRACE(mode);

    // Non-rotating cases: (1) 2 pre-start + 30 post-start under tight cap,
    // (2) 30 pre-start + 0 post-start under tight cap.
    struct NonRotCase {
      const char* tag;
      int pre;
      int post;
    };
    for (const NonRotCase& c :
         {NonRotCase{"nonrot", 2, 30}, NonRotCase{"over", 30, 0}}) {
      const std::string path =
          Path(std::string{"prestart_"} + c.tag + "_" + mode);
      const std::uint64_t cap = RecordsOffset() + sizeof(BlockHeader) + kRecord;
      {
        LogWriter writer{path, c.tag,
                         LogWriter::Options{256, 4, background, cap}};
        for (int i = 1; i <= c.pre; ++i) {
          writer.send({}, 2, MakePayload(16, i), 0,
                      static_cast<std::uint64_t>(i));
        }
        writer.start(MakeManifest(), {});
        for (int i = c.pre + 1; i <= c.pre + c.post; ++i) {
          writer.send({}, 2, MakePayload(16, i), 0,
                      static_cast<std::uint64_t>(i));
        }
        writer.flush();
        EXPECT_TRUE(writer.capped());
        EXPECT_TRUE(writer.capture_stopped());
        EXPECT_FALSE(writer.failed()) << writer.error();
      }
      EXPECT_LE(FileSize(path), cap);
      EXPECT_TRUE(std::filesystem::exists(CappedMarkerPath(path)));
      const ReadBack back = ReadAll(path, false);
      EXPECT_TRUE(back.damage.clean());
      ASSERT_GT(back.records.size(), 0u);
      ASSERT_LT(back.records.size(), static_cast<std::size_t>(c.pre + c.post));
      for (std::size_t i = 0; i < back.records.size(); ++i) {
        EXPECT_EQ(back.records[i].header.sequence, i + 1);
      }
    }

    // Rotating cap: 4 segments; pre-start records count toward segment 0.
    {
      const std::string path = Path("prestart_rot_" + mode);
      const std::uint64_t segment_cap =
          RecordsOffset() + sizeof(BlockHeader) + sizeof(RecordHeader) + 128;
      const std::uint64_t cap = 4 * segment_cap;
      {
        LogWriter writer{path, "cap_rot",
                         LogWriter::Options{256, 16, background, cap}};
        writer.send({}, 2, MakePayload(16, 1), 0, 1);
        writer.send({}, 2, MakePayload(16, 2), 0, 2);
        writer.start(MakeManifest(), {});
        for (int i = 3; i <= 40; ++i) {
          writer.send({}, 2, MakePayload(16, i), 0,
                      static_cast<std::uint64_t>(i));
        }
        writer.flush();
        EXPECT_FALSE(writer.failed()) << writer.error();
      }
      const std::vector<std::string> files = LogSegmentFiles(path);
      ASSERT_GE(files.size(), 2u);
      std::uint64_t total = 0;
      for (const auto& file : files) {
        const std::uint64_t sz = FileSize(file);
        EXPECT_LE(sz, segment_cap) << file;
        total += sz;
        LogReader reader{file};
        LogReader::Record record;
        while (reader.next(record)) {
        }
        EXPECT_FALSE(reader.truncated()) << file;
      }
      EXPECT_LE(total, cap);
    }
  }
}

std::vector<std::string> WriteTimedLog(const std::string& path,
                                       const LogWriter::Options& options,
                                       const std::vector<std::int64_t>& times) {
  for (const auto& file : LogSegmentFiles(path)) ::unlink(file.c_str());
  ::unlink(CappedMarkerPath(path).c_str());
  {
    LogWriter writer{path, "timed", options};
    writer.start(MakeManifest(), {});
    for (std::size_t i = 0; i < times.size(); ++i) {
      Context context{};
      context.dispatch_index = i + 1;
      context.now = MonotonicTime::from_nanos(times[i]);
      writer.dispatch(context, MakePayload(16, static_cast<int>(i + 1)));
    }
    writer.flush();
    EXPECT_FALSE(writer.failed()) << writer.error();
    EXPECT_FALSE(writer.capture_stopped());
  }
  return LogSegmentFiles(path);
}

double KeptSpanSeconds(const std::vector<std::string>& files) {
  std::int64_t first = 0;
  std::int64_t last = 0;
  bool any = false;
  for (const auto& file : files) {
    LogReader reader{file};
    LogReader::Record record;
    while (reader.next(record)) {
      if (!any) first = record.header.now_ns;
      last = record.header.now_ns;
      any = true;
    }
    EXPECT_FALSE(reader.truncated()) << file;
  }
  return static_cast<double>(last - first) / 1e9;
}

std::vector<std::int64_t> EveryPeriod(std::int64_t period_ns,
                                      std::int64_t until_ns) {
  std::vector<std::int64_t> times;
  for (std::int64_t t = 0; t < until_ns; t += period_ns) times.push_back(t);
  return times;
}

// REQ-OPS-32. With a window W, a capped log keeps between 7/8 of W and W of
// its newest record time whatever its rate, while its bytes fit.
TEST_F(LogCapture, WindowEndsSegmentsOnRecordTime) {
  constexpr std::int64_t kRecord = sizeof(RecordHeader) + 16;
  const auto slow = EveryPeriod(kSecondNs / 10, 10 * kSecondNs + kSecondNs / 2);
  const auto fast =
      EveryPeriod(kSecondNs / 1000, 10 * kSecondNs + kSecondNs / 2);
  const std::uint64_t cap =
      8 * (RecordsOffset() + static_cast<std::uint64_t>(1250 * kRecord));
  LogWriter::Options options{64u << 10, 1, /*background=*/false, cap};
  options.window = std::chrono::seconds{8};
  const std::string path = Path("window");
  for (const auto* times : {&slow, &fast}) {
    const auto files = WriteTimedLog(path, options, *times);
    EXPECT_EQ(files.size(), kLogSegments);
    const double span = KeptSpanSeconds(files);
    EXPECT_GE(span, 7.0) << times->size() << " records";
    EXPECT_LE(span, 8.0) << times->size() << " records";
    EXPECT_TRUE(std::filesystem::exists(CappedMarkerPath(path)));
  }

  LogWriter::Options small = options;
  // Tight compressed budget so bytes bind before the 8 s time window does.
  small.max_bytes = 8 * (RecordsOffset() + 1024);
  std::uint64_t total = 0;
  const auto bound = WriteTimedLog(path, small, fast);
  for (const auto& file : bound) total += FileSize(file);
  EXPECT_LE(total, small.max_bytes);
  EXPECT_LT(KeptSpanSeconds(bound), 5.0);

  LogWriter::Options bytes_only = options;
  bytes_only.window = {};
  LogWriter::Options uncapped = options;
  uncapped.max_bytes = 0;
  for (const auto& unrotated : {bytes_only, uncapped}) {
    const auto files = WriteTimedLog(path, unrotated, slow);
    EXPECT_EQ(files.size(), 1u);
    EXPECT_GT(KeptSpanSeconds(files), 10.0);
  }
}

TEST_F(LogCapture, WindowIgnoresAClockThatDoesNotAdvance) {
  const std::string path = Path("window_clock");
  LogWriter::Options options{256, 1, /*background=*/false,
                             8 * (RecordsOffset() + 16384)};
  options.window = std::chrono::seconds{8};
  std::vector<std::int64_t> times(100, 5 * kSecondNs);
  times.insert(times.end(), {4 * kSecondNs, 0, 5 * kSecondNs + kSecondNs / 2,
                             35 * kSecondNs, 35 * kSecondNs});
  const auto files = WriteTimedLog(path, options, times);
  ASSERT_EQ(files.size(), 2u);
  LogReader reader{files.back()};
  LogReader::Record record;
  std::vector<std::int64_t> newest;
  while (reader.next(record)) newest.push_back(record.header.now_ns);
  EXPECT_EQ(newest,
            (std::vector<std::int64_t>{35 * kSecondNs, 35 * kSecondNs}));
}

// REQ-OPS-32. No window ends a segment sooner than sync_interval of record time
// after its first record.
TEST_F(LogCapture, WindowNeverEndsASegmentSoonerThanTheSyncInterval) {
  constexpr std::int64_t kRecord = sizeof(RecordHeader) + 16;
  const std::string path = Path("window_floor");
  LogWriter::Options options{
      64u << 10, 1, /*background=*/false,
      8 * (RecordsOffset() + static_cast<std::uint64_t>(2000 * kRecord))};
  options.window = std::chrono::nanoseconds{1};
  options.sync_interval = std::chrono::milliseconds{500};
  const auto files = WriteTimedLog(
      path, options,
      EveryPeriod(kSecondNs / 1000, 10 * kSecondNs + kSecondNs / 2));
  ASSERT_EQ(files.size(), kLogSegments);
  std::vector<std::int64_t> starts;
  for (const auto& file : files) {
    LogReader reader{file};
    LogReader::Record record;
    ASSERT_TRUE(reader.next(record)) << file;
    starts.push_back(record.header.now_ns);
  }
  for (std::size_t i = 1; i < starts.size(); ++i) {
    EXPECT_EQ(starts[i] - starts[i - 1], kSecondNs / 2) << files[i];
  }
}

TEST_F(LogCapture, UncappedWriterLeavesNoMarker) {
  const std::string path = Path("uncapped");
  WriteFixture(path);
  EXPECT_FALSE(std::filesystem::exists(CappedMarkerPath(path)));
}

// REQ-OPS-14, REQ-OPS-15: FindLogFiles and LogSegmentFiles must not throw
// std::filesystem::filesystem_error on unreadable directories, symlink loops,
// or concurrent directory mutations.
TEST_F(LogCapture, FindLogFilesAndLogSegmentFilesHandleDirectoryErrors) {
  namespace fs = std::filesystem;
  const fs::path root = dir_.path();
  std::error_code ec;

  const fs::path valid_dir = root / "valid";
  const fs::path base_log = dir_.write("valid/alpha.tlog", "");
  const fs::path seg0 = dir_.write("valid/alpha.segment0.tlog", "");
  const fs::path seg2 = dir_.write("valid/alpha.segment2.tlog", "");
  const fs::path other_log = dir_.write("valid/beta.tlog", "");
  dir_.write("valid/notes.txt", "");
  EXPECT_EQ(FindLogFiles(valid_dir.string()),
            (std::vector<std::string>{seg0.string(), seg2.string(),
                                      base_log.string(), other_log.string()}));
  EXPECT_EQ(LogSegmentFiles(base_log.string()),
            (std::vector<std::string>{seg0.string(), seg2.string(),
                                      base_log.string()}));

  const fs::path missing = root / "does_not_exist";
  EXPECT_NO_THROW(EXPECT_EQ(FindLogFiles(missing.string()),
                            (std::vector<std::string>{missing.string()})));
  EXPECT_NO_THROW(
      EXPECT_TRUE(LogSegmentFiles((missing / "alpha.tlog").string()).empty()));

  const fs::path loop_a = root / "loop_a";
  const fs::path loop_b = root / "loop_b";
  fs::create_symlink(loop_b, loop_a, ec);
  fs::create_symlink(loop_a, loop_b, ec);
  ASSERT_FALSE(ec) << ec.message();
  EXPECT_NO_THROW(EXPECT_EQ(FindLogFiles(loop_a.string()),
                            (std::vector<std::string>{loop_a.string()})));
  EXPECT_NO_THROW(
      EXPECT_TRUE(LogSegmentFiles((loop_a / "alpha.tlog").string()).empty()));

  if (::geteuid() != 0) {
    const fs::path unreadable = root / "unreadable";
    dir_.write("unreadable/alpha.tlog", "");
    ASSERT_EQ(::chmod(unreadable.c_str(), 0), 0);
    EXPECT_NO_THROW(EXPECT_TRUE(FindLogFiles(unreadable.string()).empty()));
    EXPECT_NO_THROW(EXPECT_TRUE(
        LogSegmentFiles((unreadable / "alpha.tlog").string()).empty()));
    ::chmod(unreadable.c_str(), 0700);
  }

  const fs::path churn_dir = root / "churn";
  ASSERT_TRUE(fs::create_directories(churn_dir, ec));
  std::atomic<bool> stop{false};
  std::thread mutator{[&] {
    for (int i = 0; !stop.load(std::memory_order_relaxed); ++i) {
      const fs::path p =
          churn_dir / ("alpha.segment" + std::to_string(i % 16) + ".tlog");
      if ((i / 16) % 2 == 0) {
        std::ofstream file{p};
        (void)file.good();
      } else {
        std::error_code rm_ec;
        fs::remove(p, rm_ec);
      }
    }
  }};
  for (int i = 0; i < 50; ++i) {
    EXPECT_NO_THROW((void)FindLogFiles(churn_dir.string()));
    EXPECT_NO_THROW((void)LogSegmentFiles((churn_dir / "alpha.tlog").string()));
  }
  stop.store(true, std::memory_order_relaxed);
  mutator.join();
}

// REQ-OPS-12: A 0-byte write() return must fail immediately with an error
// instead of spinning forever in write_all_to() or write_bytes(), and a failed
// sink must refuse subsequent write_bytes() calls without issuing new writes.
TEST_F(LogCapture, ZeroByteWriteFailsImmediatelyWithoutSpinning) {
  constexpr std::size_t kPrefixBytes = 32;
  constexpr std::size_t kBodyBytes = 16;
  constexpr std::size_t kPartialBytes = 4;
  const std::vector<std::byte> prefix(kPrefixBytes, std::byte{0x5a});
  const std::vector<std::byte> body(kBodyBytes, std::byte{0x3c});

  {
    int write_calls = 0;
    LogFileSinkOps ops;
    ops.write = [&](int, const void*, std::size_t) -> ssize_t {
      ++write_calls;
      return 0;
    };
    LogFileSink sink{Path("zero_write_sync"), ops};
    sink.open_sync();
    sink.configure_segments(prefix, /*segment_count=*/2);
    EXPECT_THROW(sink.write_prefix_sync(), std::system_error);
    EXPECT_EQ(write_calls, 1);
  }

  {
    int write_calls = 0;
    LogFileSinkOps ops;
    ops.write = [&](int, const void*, std::size_t) -> ssize_t {
      ++write_calls;
      return 0;
    };
    LogFileSink sink{Path("zero_write_open"), ops};
    sink.configure_segments(prefix, /*segment_count=*/2);
    sink.open_file();
    EXPECT_EQ(write_calls, 1);
    EXPECT_TRUE(sink.failed());
    EXPECT_NE(sink.error().find("no progress"), std::string::npos)
        << sink.error();
    EXPECT_EQ(sink.write_bytes(body.data(), body.size()), 0u);
    EXPECT_EQ(write_calls, 1);
  }

  {
    int write_calls = 0;
    LogFileSinkOps ops;
    ops.write = [&](int fd, const void* data, std::size_t size) -> ssize_t {
      ++write_calls;
      if (write_calls == 1) {
        return ::write(fd, data, size);  // prefix
      }
      if (write_calls == 2) {
        return ::write(fd, data, std::min(size, kPartialBytes));
      }
      return 0;
    };
    LogFileSink sink{Path("zero_write_body"), ops};
    sink.configure_segments(prefix, /*segment_count=*/2);
    sink.open_file();
    ASSERT_FALSE(sink.failed());
    EXPECT_EQ(sink.write_bytes(body.data(), body.size()), kPartialBytes);
    EXPECT_EQ(write_calls, 3);
    EXPECT_TRUE(sink.failed());
    EXPECT_NE(sink.error().find("no progress"), std::string::npos)
        << sink.error();
    EXPECT_TRUE(sink.needs_durable_sync());
    EXPECT_EQ(sink.write_bytes(body.data(), body.size()), 0u);
    EXPECT_EQ(write_calls, 3);
  }
}

// REQ-OPS-12: rotate_to() must check sys_unlink() return values when deleting
// expired segments (failing the sink on non-ENOENT errors, tolerating ENOENT).
TEST_F(LogCapture, RotateToChecksUnlinkReturnOnExpiredSegments) {
  constexpr std::size_t kPrefixBytes = 32;
  const std::vector<std::byte> prefix(kPrefixBytes, std::byte{0x42});

  {
    const std::string path = Path("unlink_eacces");
    const std::string seg0 = LogSegmentPath(path, 0);
    LogFileSinkOps ops;
    ops.durable_sync = [](int) { return 0; };
    ops.unlink = [&](const char* target) {
      if (std::string_view{target} == seg0) {
        errno = EACCES;
        return -1;
      }
      return ::unlink(target);
    };
    LogFileSink sink{path, ops};
    sink.open_sync();
    sink.configure_segments(prefix, /*segment_count=*/1);
    sink.write_prefix_sync();
    sink.rotate_to(1);
    EXPECT_TRUE(sink.failed());
    EXPECT_NE(sink.error().find("unlink"), std::string::npos) << sink.error();
  }

  {
    const std::string path = Path("unlink_enoent");
    const std::string seg0 = LogSegmentPath(path, 0);
    LogFileSinkOps ops;
    ops.durable_sync = [](int) { return 0; };
    ops.unlink = [&](const char* target) {
      if (std::string_view{target} == seg0) {
        ::unlink(target);
        errno = ENOENT;
        return -1;
      }
      return ::unlink(target);
    };
    LogFileSink sink{path, ops};
    sink.open_sync();
    sink.configure_segments(prefix, /*segment_count=*/1);
    sink.write_prefix_sync();
    sink.rotate_to(1);
    EXPECT_FALSE(sink.failed()) << sink.error();
  }
}

}  // namespace
}  // namespace talos::event::log
