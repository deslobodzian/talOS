// Integration tier: node binary offline replay, replay-inputs, and live
// recording-gap exit/registry contracts.
#include <fcntl.h>
#include <gtest/gtest.h>
#include <sys/mman.h>
#include <unistd.h>

#include <atomic>
#include <cctype>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <ios>
#include <iterator>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <system_error>
#include <vector>

#include "node_test/node_test_message_generated.h"
#include "talOS/events/input_replay.h"
#include "talOS/events/log/block_codec.h"
#include "talOS/events/log/format.h"
#include "talOS/events/log/gap_testing.h"
#include "talOS/events/log/log_reader.h"
#include "talOS/events/log/log_writer.h"
#include "talOS/events/manifest.h"
#include "talOS/introspection/registry.h"
#include "talOS/introspection/reporter.h"
#include "talOS/node/node.h"
#include "talOS/node/node_binary_test_support.h"
#include "talOS/process/process.h"
#include "talOS/rtms/rtms.h"
#include "talOS/schema/identity.h"

namespace talos {
namespace detail {
// node.cc: tests only, applied to the options of the log a run writes and
// of a live run's Reporter.
extern std::function<void(event::log::LogWriterOptions&)> log_options_for_test;
extern std::function<void(introspect::Reporter::Options&)>
    reporter_options_for_test;
}  // namespace detail

namespace {

using node_binary_test_support::CapturedRun;
using node_binary_test_support::ConfigFlag;
using node_binary_test_support::FreshShmNamespace;
using node_binary_test_support::Result;
using node_binary_test_support::RunBinary;
using node_binary_test_support::Runfile;
using node_binary_test_support::RunInProcess;
using node_binary_test_support::TempFile;
using node_test::Count;

// Describing and exact replay are offline: a robot (here a sentinel
// publisher) may own the node's byte topic on this machine, and neither the
// launcher's --describe probe nor replay attaches to it or fails because of
// it. Byte topics are not logged, so replay does not verify them; typed sends
// still are, and a changed parameter diverges, naming the dispatch and topic.
// REQ-OPS-13
TEST(Binary, LoggedSimRunReplaysOfflineWithoutDivergence) {
  const std::string log = TempFile("talos_node_test.tlog");
  // Isolate the sentinel and child replay from live publishers, restoring
  // the caller's namespace afterwards. This process caches its namespace at
  // its first ShmObjectName, before or during this test: under Bazel it is
  // TEST_TMPDIR's either way, so the children (here and in later tests)
  // share it.
  struct Namespace {
    std::optional<std::string> previous;
    bool set = false;
    Namespace() {
      if (const char* value = std::getenv("TALOS_SHM_NAMESPACE"))
        previous = value;
      // Under Bazel TEST_TMPDIR already isolates this test and its
      // children; setting the variable to it would only move the
      // children's registry lock file out of TEST_TMPDIR.
      set = std::getenv("TEST_TMPDIR") == nullptr;
      if (!set) return;
      const std::string name = "replay_offline_" + std::to_string(::getpid());
      ::setenv("TALOS_SHM_NAMESPACE", name.c_str(), 1);
    }
    ~Namespace() {
      if (!set) return;
      if (previous) {
        ::setenv("TALOS_SHM_NAMESPACE", previous->c_str(), 1);
      } else {
        ::unsetenv("TALOS_SHM_NAMESPACE");
      }
    }
  } isolated;
  const Result run =
      RunBinary("--sim --duration-s 1 --log '" + log + "' " + ConfigFlag());
  ASSERT_EQ(run.status, 0) << run.output;
  {
    RTMSQueue sentinel{
        "/test_node/frames",
        64,
        kMessageAlignment,
        schema::Bytes(),
        16,
        RTMSOptions{.overflow_policy = OverflowPolicy::DROP_NEWEST,
                    .read_mode = ReadMode::SEQUENCE,
                    .publisher = true}};
    const std::uint64_t written = sentinel.writer_sequence();
    const Result describe = RunBinary("--describe " + ConfigFlag());
    EXPECT_EQ(describe.status, 0) << describe.output;
    const Result replay = RunBinary("--replay '" + log + "' " + ConfigFlag());
    EXPECT_EQ(replay.status, 0) << replay.output;
    EXPECT_EQ(sentinel.writer_sequence(), written);
  }

  std::string config;
  {
    std::ifstream in{Runfile("TALOS_TEST_CONFIG")};
    config.assign(std::istreambuf_iterator<char>{in}, {});
  }
  const std::size_t step = config.find("step = 3");
  ASSERT_NE(step, std::string::npos);
  config.replace(step, 8, "step = 4");
  const std::string changed = TempFile("talos_node_test_step4.toml");
  std::ofstream{changed} << config;
  const Result diverged =
      RunBinary("--replay '" + log + "' --config '" + changed + "'");
  EXPECT_EQ(diverged.status, 1) << diverged.output;
  EXPECT_NE(diverged.output.find("dispatch 2"), std::string::npos)
      << diverged.output;
  EXPECT_NE(diverged.output.find("/test_node/state"), std::string::npos)
      << diverged.output;
  // Only the --sim run wrote the node's byte topic to shared memory.
  ::shm_unlink(ShmObjectName("/test_node/frames").c_str());
}

// Replaying with the other --sim flag than the session manifest records warns
// what to change, and with the same flag does not.
// REQ-OPS-13, REQ-OPS-14
TEST(Binary, ReplayWarnsOfTheOtherSimulationFlag) {
  const std::filesystem::path session = TempFile("talos_node_test_session");
  std::filesystem::remove_all(session);
  std::filesystem::create_directory(session);
  const std::string log = (session / "test_node.tlog").string();
  const Result recorded =
      RunBinary("--sim --duration-s 1 --log '" + log + "' " + ConfigFlag());
  ASSERT_EQ(recorded.status, 0) << recorded.output;
  ::shm_unlink(ShmObjectName("/test_node/frames").c_str());

  const std::string replay = "--replay '" + log + "' " + ConfigFlag();
  std::ofstream{session / "manifest.json"} << R"({"simulation": true})";
  const Result without = RunBinary(replay);
  EXPECT_NE(without.output.find("add --sim"), std::string::npos)
      << without.output;
  const Result with = RunBinary("--sim " + replay);
  EXPECT_EQ(with.status, 0) << with.output;
  EXPECT_EQ(with.output.find("warning:"), std::string::npos) << with.output;
  const Result inputs = RunBinary(
      "--replay-inputs '" + session.string() + "' --log '" +
      TempFile("talos_node_test_session_out.tlog") + "' " + ConfigFlag());
  EXPECT_NE(inputs.output.find("add --sim"), std::string::npos)
      << inputs.output;

  std::ofstream{session / "manifest.json"} << R"({"simulation": false})";
  const Result live = RunBinary("--sim " + replay);
  EXPECT_NE(live.output.find("drop --sim"), std::string::npos) << live.output;
}

// A node binary's replay of a log with a gap (a GAP record, as the writer
// leaves where its pool filled) stops and exits 1, naming the log and the
// gap: --replay before the gap's first dropped dispatch, with no divergence;
// --replay-inputs, fed /test_node/target from its own log (it watched the
// topic live), before the gap's start.
// REQ-OPS-13, REQ-OPS-14
TEST(Binary, ReplayOfALogWithAGapStopsThereAndExits1) {
  const std::string log = TempFile("talos_node_test_gap_whole.tlog");
  const Result run =
      RunBinary("--sim --duration-s 1 --log '" + log + "' " + ConfigFlag());
  ASSERT_EQ(run.status, 0) << run.output;
  // Only the --sim run wrote the node's byte topic to shared memory.
  ::shm_unlink(ShmObjectName("/test_node/frames").c_str());

  // Drop an update() dispatch past the middle and the two after it.
  std::vector<event::log::RecordHeader> headers;
  std::uint16_t update = 0;
  {
    event::log::LogReader reader{log};
    for (const event::Registration& source : reader.manifest()) {
      if (source.kind == event::SourceKind::TIMER &&
          source.name == "test_node") {
        update = source.id;
      }
    }
    event::log::LogReader::Record record;
    while (reader.next(record)) headers.push_back(record.header);
  }
  const auto starts = [&](std::size_t i) {
    return headers[i].dispatch_index != headers[i - 1].dispatch_index;
  };
  std::size_t first = headers.size() / 2;
  while (first < headers.size() &&
         !(headers[first].kind ==
               static_cast<std::uint16_t>(event::EventKind::TIMER) &&
           headers[first].source_id == update)) {
    ++first;
  }
  std::size_t end = first + 1;
  for (int dispatches = 0; end < headers.size(); ++end) {
    if (starts(end) && ++dispatches == 3) break;
  }
  ASSERT_LT(end, headers.size() - 1) << "too few records: " << headers.size();
  const std::string dir = TempFile("talos_node_test_gap_session");
  std::filesystem::remove_all(dir);
  std::filesystem::create_directories(dir);
  const std::string gapped = dir + "/test_node.tlog";
  const event::log::LogGap gap =
      event::log::CopyWithGap(log, gapped, first, end);

  {
    SCOPED_TRACE("--replay");
    const Result replay =
        RunBinary("--replay '" + gapped + "' " + ConfigFlag());
    EXPECT_EQ(replay.status, 1) << replay.output;
    EXPECT_NE(replay.output.find("diverged=0 clean_exit=0 stopped_at_gap=1"),
              std::string::npos)
        << replay.output;
    // The stop line names the log, the dropped dispatches and records.
    const std::size_t named = replay.output.find(gapped);
    ASSERT_NE(named, std::string::npos) << replay.output;
    const std::string line =
        replay.output.substr(named, replay.output.find('\n', named) - named);
    const auto names = [&line](std::uint64_t value) {
      const std::string number = " " + std::to_string(value);
      for (std::size_t at = line.find(number); at != std::string::npos;
           at = line.find(number, at + 1)) {
        const std::size_t after = at + number.size();
        if (after == line.size() ||
            std::isdigit(static_cast<unsigned char>(line[after])) == 0) {
          return true;
        }
      }
      return false;
    };
    for (const std::uint64_t value :
         {gap.first_dispatch_index, gap.detail.last_dispatch_index,
          gap.detail.records}) {
      EXPECT_TRUE(names(value)) << value << " in " << line;
    }
  }
  {
    SCOPED_TRACE("--replay-inputs");
    const Result replay = RunBinary(
        "--replay-inputs '" + dir + "' --log '" +
        TempFile("talos_node_test_gap_inputs.tlog") + "' " + ConfigFlag());
    EXPECT_EQ(replay.status, 1) << replay.output;
    // The stop line names the log and the topic.
    const std::size_t named = replay.output.find(gapped);
    ASSERT_NE(named, std::string::npos) << replay.output;
    const std::string line =
        replay.output.substr(named, replay.output.find('\n', named) - named);
    EXPECT_NE(line.find("/test_node/target"), std::string::npos) << line;
  }
  std::filesystem::remove_all(dir);
}

// A node binary's --replay-inputs takes SESSION_DIR and refuses a path that
// is not a directory (a .tlog file or a missing path), naming the path as
// given rather than reading a single log or prefixing a bare name with "./".
// REQ-OPS-14
TEST(Binary, ReplayInputsRefusesANonDirectoryPath) {
  const std::string log = TempFile("talos_node_test_replay_file.tlog");
  const Result recorded =
      RunBinary("--sim --duration-s 1 --log '" + log + "' " + ConfigFlag());
  ASSERT_EQ(recorded.status, 0) << recorded.output;
  ::shm_unlink(ShmObjectName("/test_node/frames").c_str());

  const std::string out = TempFile("talos_node_test_replay_file_out.tlog");
  std::filesystem::remove(out);
  {
    SCOPED_TRACE("existing .tlog file");
    const Result replay = RunBinary("--replay-inputs '" + log + "' --log '" +
                                    out + "' " + ConfigFlag());
    EXPECT_NE(replay.status, 0) << replay.output;
    EXPECT_NE(replay.output.find(log), std::string::npos) << replay.output;
    EXPECT_NE(replay.output.find("not a session directory"), std::string::npos)
        << replay.output;
    EXPECT_FALSE(std::filesystem::exists(out));
  }
  {
    SCOPED_TRACE("bare filename");
    const std::string bare = "missing_session.tlog";
    const Result replay = RunBinary("--replay-inputs '" + bare + "' --log '" +
                                    out + "' " + ConfigFlag());
    EXPECT_NE(replay.status, 0) << replay.output;
    EXPECT_NE(replay.output.find(bare), std::string::npos) << replay.output;
    EXPECT_EQ(replay.output.find("./" + bare), std::string::npos)
        << replay.output;
    EXPECT_NE(replay.output.find("not a session directory"), std::string::npos)
        << replay.output;
    EXPECT_FALSE(std::filesystem::exists(out));
  }
  if (::geteuid() != 0) {
    SCOPED_TRACE("unsearchable parent directory (EACCES)");
    const std::string locked = TempFile("talos_node_test_locked_parent");
    std::filesystem::remove_all(locked);
    std::filesystem::create_directories(locked + "/session");
    std::filesystem::permissions(locked, std::filesystem::perms::none);
    const std::string path = locked + "/session";
    const Result replay = RunBinary("--replay-inputs '" + path + "' --log '" +
                                    out + "' " + ConfigFlag());
    std::filesystem::permissions(locked, std::filesystem::perms::owner_all);
    std::filesystem::remove_all(locked);
    EXPECT_NE(replay.status, 0) << replay.output;
    EXPECT_NE(replay.output.find(path), std::string::npos) << replay.output;
    EXPECT_EQ(replay.output.find("not a session directory"), std::string::npos)
        << replay.output;
    EXPECT_NE(replay.output.find(
                  std::make_error_code(std::errc::permission_denied).message()),
              std::string::npos)
        << replay.output;
    EXPECT_FALSE(std::filesystem::exists(out));
  }
  std::filesystem::remove(log);
}

// Holds a run's log writer before its first write, so its two small chunks
// fill and the run's log opens a gap, until the node's update() decides to
// let it go (`release_when`): never before the gap opened, and only where
// nothing after it can open a second one.
struct HeldLog {
  std::atomic<bool> released{false};
  std::function<bool(const Node&)> release_when;
};
HeldLog* held_log = nullptr;

class GapProbe {
 public:
  explicit GapProbe(Node& node)
      : node_{node}, out_{node.publish<Count>("/test_node/state")} {}

  void update() {
    out_.send(
        Count{static_cast<std::int64_t>(node_.tick()), node_.now().nanos()});
    if (!held_log->released.load() && held_log->release_when(node_)) {
      held_log->released.store(true);
      held_log->released.notify_all();
    }
  }

 private:
  Node& node_;
  Publisher<Count> out_;
};

// Runs a GapProbe as the binary `test_node` would, in this process, with
// `args` (quoted as a shell would, by '...'), its log writer held by `held`.
// Returns its exit status and what it printed.
Result RunHeldInProcess(const std::string& args, HeldLog& held) {
  held.released.store(false);
  held_log = &held;
  detail::log_options_for_test = [&held](event::log::LogWriterOptions& o) {
    o.chunk_bytes = 1024;
    o.chunk_count = 2;
    o.before_write = [&held] { held.released.wait(false); };
  };
  std::vector<std::string> words{"test_node"};
  {
    std::istringstream split{args};
    for (std::string word; split >> std::quoted(word, '\'');) {
      words.push_back(word);
    }
  }
  std::vector<char*> argv;
  argv.reserve(words.size());
  for (std::string& word : words) argv.push_back(word.data());
  ::testing::internal::CaptureStdout();
  const int status =
      detail::RunMain(static_cast<int>(argv.size()), argv.data(), "test_node",
                      "//test", detail::MakeInstance<GapProbe>());
  Result result{status, ::testing::internal::GetCapturedStdout()};
  detail::log_options_for_test = nullptr;
  process::stop_requested.store(false);
  held_log = nullptr;
  return result;
}

// Whether this process's newest test_node row in the live registry has
// kFlagLogGap.
bool RowHasLogGap() {
  const auto reader = introspect::RegistryReader::open();
  if (!reader) return false;
  bool gap = false;
  std::uint64_t generation = 0;
  for (const auto& row : reader->nodes()) {
    if (row.name != "test_node" ||
        row.pid != static_cast<std::uint64_t>(::getpid()) ||
        row.generation < generation) {
      continue;
    }
    generation = row.generation;
    gap = row.log_gap();
  }
  return gap;
}

// A live node's registry row says its log has a gap as the gap opens, not
// at the reporter's next refresh: a run killed in between is still marked
// log_gap. The reporter copies no event log flag here
// (Reporter::Options::copy_recording), whenever its samples run, so the bit
// in the row can only be the writer's.
// REQ-OPS-52
TEST(Binary, ANodesRowHasTheLogGapBitAsTheGapOpens) {
  detail::reporter_options_for_test = [](introspect::Reporter::Options& o) {
    o.copy_recording = false;
  };
  bool seen = false;
  HeldLog held;
  held.release_when = [&seen](const Node& node) {
    seen = RowHasLogGap();
    if (!seen && node.tick() < 300) return false;
    process::stop_requested.store(true);
    return true;
  };
  const Result run = RunHeldInProcess(
      "--sim --duration-s 30 --log '" +
          TempFile("talos_node_test_row_gap.tlog") + "' " + ConfigFlag(),
      held);
  detail::reporter_options_for_test = nullptr;
  EXPECT_TRUE(seen) << "no kFlagLogGap in the row after 300 ticks\n"
                    << run.output;
  EXPECT_EQ(run.status, 1) << run.output;
  ::shm_unlink(ShmObjectName("/test_node/state").c_str());
}

// A run whose own output log has a gap is incomplete evidence: the live run
// (RunMain) and a --replay-inputs run (fed from a session with no loss)
// print recording_gaps=1 and exit 1. The writer is held until its pool
// fills; the live run then stops itself (it sees the gap in its registry
// row), and the replay lets it go in its last update(), so no second gap
// can open.
// REQ-OPS-52, REQ-OPS-14
TEST(Binary, ARunWhoseOwnLogHasAGapExits1) {
  const std::string dir = TempFile("talos_node_test_own_gap_session");
  std::filesystem::remove_all(dir);
  std::filesystem::create_directories(dir);
  const Result recorded = RunBinary("--sim --duration-s 1 --log '" + dir +
                                    "/test_node.tlog' " + ConfigFlag());
  ASSERT_EQ(recorded.status, 0) << recorded.output;
  ::shm_unlink(ShmObjectName("/test_node/frames").c_str());
  const Time end = event::RecordedSession{dir, "test_node"}.loop_end();

  struct Row {
    const char* name;
    std::string args;
    std::function<bool(const Node&)> release_when;
  };
  const Row rows[] = {
      // A stop between dispatches: the rest of this one is dropped with the
      // gap, and the EXIT follows.
      {"live", "--sim --duration-s 30",
       [](const Node& node) {
         if (!RowHasLogGap() && node.tick() < 1000) return false;
         process::stop_requested.store(true);
         return true;
       }},
      // The last update() before the session's end: at most one more
      // dispatch and the EXIT follow, which fit one chunk.
      {"replay-inputs", "--replay-inputs '" + dir + "'",
       [end](const Node& node) { return node.now() + node.period() >= end; }},
  };
  for (const Row& row : rows) {
    SCOPED_TRACE(row.name);
    HeldLog held;
    held.release_when = row.release_when;
    const Result run = RunHeldInProcess(
        row.args + " --log '" + TempFile("talos_node_test_own_gap.tlog") +
            "' " + ConfigFlag(),
        held);
    EXPECT_EQ(run.status, 1) << run.output;
    EXPECT_NE(run.output.find("recording_gaps=1 "), std::string::npos)
        << run.output;
    EXPECT_EQ(run.output.find("stopped before"), std::string::npos)
        << run.output;
  }
  ::shm_unlink(ShmObjectName("/test_node/state").c_str());
  std::filesystem::remove_all(dir);
}

// --replay refuses a log with missing mid-records (damaged record between
// intact ones) or a first dispatch != 1 before constructing the node (zero
// constructor side effects), naming the log and exiting 1; on a truncated
// (no EXIT) log it replays every dispatch before the cut, exits 1 with
// diverged=0, and names the log and the cut dispatch.
// REQ-OPS-13
TEST(Binary, ReplayRefusesDamagedOrLaterSegmentAndStopsAtTruncation) {
  const std::string log = TempFile("talos_node_test_replay_edges.tlog");
  const Result recorded =
      RunBinary("--sim --duration-s 1 --log '" + log + "' " + ConfigFlag());
  ASSERT_EQ(recorded.status, 0) << recorded.output;
  ::shm_unlink(ShmObjectName("/test_node/frames").c_str());

  std::vector<char> bytes;
  {
    std::ifstream in{log, std::ios::binary};
    bytes.assign(std::istreambuf_iterator<char>{in}, {});
  }
  ASSERT_GE(bytes.size(), sizeof(event::log::FileHeader));
  event::log::FileHeader file_header{};
  std::memcpy(&file_header, bytes.data(), sizeof(file_header));
  const std::size_t records_start =
      file_header.header_bytes +
      static_cast<std::size_t>(file_header.manifest_count) *
          sizeof(event::log::ManifestEntry) +
      static_cast<std::size_t>(file_header.schema_bytes);
  ASSERT_LT(records_start, bytes.size());

  struct IndexedRecord {
    event::log::RecordHeader header;
    std::vector<std::byte> stored;
  };
  std::vector<IndexedRecord> records;
  {
    event::log::LogReader reader{log};
    event::log::LogReader::Record rec;
    while (reader.next(rec)) {
      const std::size_t stored_n = rec.header.stored_bytes;
      std::vector<std::byte> stored(
          rec.payload.begin(),
          rec.payload.begin() + static_cast<std::ptrdiff_t>(stored_n));
      records.push_back({rec.header, std::move(stored)});
    }
    ASSERT_TRUE(reader.damage().clean());
  }
  ASSERT_GT(records.size(), 10u);

  event::log::BlockEncoder encoder;
  const auto encode_slice = [&](std::size_t from,
                                std::size_t to) -> std::vector<std::byte> {
    std::vector<event::log::PackedRecordRef> refs;
    refs.reserve(to - from);
    for (std::size_t i = from; i < to; ++i) {
      refs.push_back({records[i].header, records[i].stored});
    }
    std::vector<std::byte> block;
    EXPECT_TRUE(encoder.Encode(refs, block));
    return block;
  };

  int constructed = 0;
  const detail::InstanceFactory probe_factory =
      [&constructed](Node&) -> detail::Instance {
    ++constructed;
    return std::make_shared<int>(0);
  };

  {
    SCOPED_TRACE("missing mid-records (damaged record)");
    const std::size_t mid = records.size() / 2;
    const std::vector<std::byte> b0 = encode_slice(0, mid);
    std::vector<std::byte> b1 = encode_slice(mid, mid + 1);
    const std::vector<std::byte> b2 = encode_slice(mid + 1, records.size());
    ASSERT_GT(b1.size(), sizeof(event::log::BlockHeader));
    b1[sizeof(event::log::BlockHeader)] ^= std::byte{1};
    const std::string damaged_path = TempFile("talos_node_test_damaged.tlog");
    {
      std::ofstream out{damaged_path, std::ios::binary | std::ios::trunc};
      out.write(bytes.data(), static_cast<std::streamsize>(records_start));
      out.write(reinterpret_cast<const char*>(b0.data()),
                static_cast<std::streamsize>(b0.size()));
      out.write(reinterpret_cast<const char*>(b1.data()),
                static_cast<std::streamsize>(b1.size()));
      out.write(reinterpret_cast<const char*>(b2.data()),
                static_cast<std::streamsize>(b2.size()));
    }
    constructed = 0;
    const CapturedRun run = RunInProcess(
        "--replay '" + damaged_path + "' " + ConfigFlag(), probe_factory);
    EXPECT_EQ(run.status, 1) << run.out << "\n" << run.err;
    EXPECT_EQ(constructed, 0) << "constructor must not run on damaged log";
    EXPECT_NE(run.err.find(damaged_path), std::string::npos) << run.err;
    std::filesystem::remove(damaged_path);
  }

  {
    SCOPED_TRACE("start dispatch != 1 (later rotated segment)");
    std::size_t later = 0;
    while (later < records.size() && records[later].header.dispatch_index < 5) {
      ++later;
    }
    ASSERT_LT(later, records.size());
    const std::uint64_t start_dispatch = records[later].header.dispatch_index;
    const std::vector<std::byte> tail = encode_slice(later, records.size());
    const std::string later_path = TempFile("talos_node_test_later_seg.tlog");
    {
      std::ofstream out{later_path, std::ios::binary | std::ios::trunc};
      out.write(bytes.data(), static_cast<std::streamsize>(records_start));
      out.write(reinterpret_cast<const char*>(tail.data()),
                static_cast<std::streamsize>(tail.size()));
    }
    constructed = 0;
    const CapturedRun run = RunInProcess(
        "--replay '" + later_path + "' " + ConfigFlag(), probe_factory);
    EXPECT_EQ(run.status, 1) << run.out << "\n" << run.err;
    EXPECT_EQ(constructed, 0)
        << "constructor must not run when first dispatch != 1";
    EXPECT_NE(run.err.find(later_path), std::string::npos) << run.err;
    EXPECT_NE(run.err.find("dispatch " + std::to_string(start_dispatch)),
              std::string::npos)
        << run.err;
    std::filesystem::remove(later_path);
  }

  {
    SCOPED_TRACE("truncated (no EXIT) log");
    std::size_t cut = records.size() - 1;
    while (cut > 0 && records[cut].header.kind !=
                          static_cast<std::uint16_t>(event::EventKind::SEND)) {
      --cut;
    }
    ASSERT_GT(cut, 0u);
    const std::uint64_t cut_dispatch = records[cut].header.dispatch_index;
    ASSERT_GT(cut_dispatch, 1u);
    const std::vector<std::byte> head = encode_slice(0, cut);
    const std::vector<std::byte> last = encode_slice(cut, cut + 1);
    ASSERT_GT(last.size(), 10u);
    const std::string truncated_path =
        TempFile("talos_node_test_truncated.tlog");
    {
      std::ofstream out{truncated_path, std::ios::binary | std::ios::trunc};
      out.write(bytes.data(), static_cast<std::streamsize>(records_start));
      out.write(reinterpret_cast<const char*>(head.data()),
                static_cast<std::streamsize>(head.size()));
      out.write(reinterpret_cast<const char*>(last.data()),
                static_cast<std::streamsize>(last.size() - 10));
    }
    const Result replay =
        RunBinary("--replay '" + truncated_path + "' " + ConfigFlag());
    EXPECT_EQ(replay.status, 1) << replay.output;
    EXPECT_NE(replay.output.find("diverged=0 clean_exit=0 stopped_at_gap=0"),
              std::string::npos)
        << replay.output;
    EXPECT_NE(replay.output.find(truncated_path), std::string::npos)
        << replay.output;
    EXPECT_NE(replay.output.find("in dispatch " + std::to_string(cut_dispatch)),
              std::string::npos)
        << replay.output;
    std::filesystem::remove(truncated_path);
  }

  std::filesystem::remove(log);
}

// --replay-inputs is offline: it creates no shared-memory segment (topics or
// registry) in a fresh namespace and leaves a live sentinel RTMSQueue
// untouched.
// REQ-OPS-14
TEST(Binary, ReplayInputsTouchesNoSharedMemoryAndLeavesSentinelUntouched) {
  const std::string dir = TempFile("talos_node_test_replay_inputs_shm");
  std::filesystem::remove_all(dir);
  std::filesystem::create_directories(dir);
  const Result recorded = RunBinary("--sim --duration-s 1 --log '" + dir +
                                    "/test_node.tlog' " + ConfigFlag());
  ASSERT_EQ(recorded.status, 0) << recorded.output;
  ::shm_unlink(ShmObjectName("/test_node/frames").c_str());

  const std::string out_fresh =
      TempFile("talos_node_test_replay_inputs_fresh.tlog");
  const std::string out_sentinel =
      TempFile("talos_node_test_replay_inputs_sentinel.tlog");

  {
    SCOPED_TRACE("fresh namespace has zero SHM segments after --replay-inputs");
    const FreshShmNamespace scoped_ns{"replay_inputs_no_shm"};
    const std::string& fresh_ns = scoped_ns.ns();

    const char* const topics[] = {"/test_node/target", "/test_node/state",
                                  "/test_node/frames",
                                  introspect::kRegistryPath};
    for (const char* name : topics) {
      ::shm_unlink(ShmObjectName(name, fresh_ns).c_str());
    }
    const Result replay = RunBinary("--replay-inputs '" + dir + "' --log '" +
                                    out_fresh + "' " + ConfigFlag());
    ASSERT_EQ(replay.status, 0) << replay.output;
    for (const char* name : topics) {
      const std::string shm = ShmObjectName(name, fresh_ns);
      errno = 0;
      const int fd = ::shm_open(shm.c_str(), O_RDONLY, 0);
      if (fd >= 0) {
        ::close(fd);
        ::shm_unlink(shm.c_str());
      }
      EXPECT_EQ(fd, -1) << name << " (" << shm
                        << ") created by --replay-inputs";
      EXPECT_EQ(errno, ENOENT) << name << " (" << shm << ")";
    }
  }

  {
    SCOPED_TRACE("sentinel RTMSQueue stays untouched");
    RTMSQueue frames_sentinel{
        "/test_node/frames",
        64,
        kMessageAlignment,
        schema::Bytes(),
        16,
        RTMSOptions{.overflow_policy = OverflowPolicy::DROP_NEWEST,
                    .read_mode = ReadMode::SEQUENCE,
                    .publisher = true}};
    RTMSQueue state_sentinel{
        "/test_node/state",
        sizeof(Count),
        alignof(Count),
        schema::Of<Count>(),
        MAX_SLOTS,
        RTMSOptions{.overflow_policy = OverflowPolicy::OVERWRITE_OLDEST,
                    .read_mode = ReadMode::SEQUENCE,
                    .publisher = true}};
    const std::uint64_t frames_seq = frames_sentinel.writer_sequence();
    const std::uint64_t state_seq = state_sentinel.writer_sequence();
    const Result replay = RunBinary("--replay-inputs '" + dir + "' --log '" +
                                    out_sentinel + "' " + ConfigFlag());
    EXPECT_EQ(replay.status, 0) << replay.output;
    EXPECT_EQ(frames_sentinel.writer_sequence(), frames_seq);
    EXPECT_EQ(state_sentinel.writer_sequence(), state_seq);
  }
  ::shm_unlink(ShmObjectName("/test_node/frames").c_str());
  ::shm_unlink(ShmObjectName("/test_node/state").c_str());
  std::filesystem::remove(out_fresh);
  std::filesystem::remove(out_sentinel);
  std::filesystem::remove_all(dir);
}

}  // namespace
}  // namespace talos
