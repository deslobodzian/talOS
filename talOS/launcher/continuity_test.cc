// The launcher owns every declared topic (describe_graph.h
// CreateSessionSegments): a publisher killed with SIGKILL is restarted
// (max_restarts) and its subscriber keeps receiving on the same segment, and
// a publisher's clean exit leaves the topic in place for whoever publishes
// next. Real nodes, real shared memory: continuity_source and continuity_sink
// in testdata/.

#include <fcntl.h>
#include <gtest/gtest.h>
#include <sys/mman.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <memory>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>

#include "continuity_test/continuity_message_generated.h"
#include "rules_cc/cc/runfiles/runfiles.h"
#include "talOS/events/context.h"
#include "talOS/events/log/log_reader.h"
#include "talOS/launcher/launcher.h"
#include "talOS/launcher/testdata/first_exec.h"
#include "talOS/memory/shared_memory_ptr.h"
#include "talOS/rtms/rtms.h"

namespace talos::launcher {
namespace {

using continuity_test::Count;
using namespace std::chrono_literals;

constexpr std::string_view kTopic = "/continuity_source/state";
// talos::kMessageAlignment: every node topic's slot alignment.
constexpr std::size_t kNodeAlignment = 8;

std::string Runfile(const char* env) {
  std::string error;
  std::unique_ptr<rules_cc::cc::runfiles::Runfiles> runfiles(
      rules_cc::cc::runfiles::Runfiles::CreateForTest(BAZEL_CURRENT_REPOSITORY,
                                                      &error));
  const char* location = std::getenv(env);
  if (!runfiles || location == nullptr) {
    throw std::runtime_error(std::string{"runfile unavailable: "} + env + " " +
                             error);
  }
  return runfiles->Rlocation(location);
}

std::string TempPath(std::string_view name) {
  return ::testing::TempDir() + "/talos_continuity_" +
         std::to_string(::getpid()) + "_" + std::string{name};
}

bool SegmentExists(std::string_view topic) {
  const int fd = ::shm_open(ShmObjectName(topic).c_str(), O_RDONLY, 0);
  if (fd < 0) return false;
  ::close(fd);
  return true;
}

// True once the loop wrote EXIT, not necessarily after process teardown.
bool LogFinished(const std::string& path) {
  if (!std::filesystem::exists(path)) return false;
  try {
    event::log::LogReader reader{path};
    event::log::LogReader::Record record;
    while (reader.next(record)) {
      if (record.header.kind ==
          static_cast<std::uint16_t>(event::EventKind::EXIT)) {
        return true;
      }
    }
  } catch (const std::exception&) {
    // A log still being written may not yet have a complete readable record.
    return false;
  }
  return false;
}

// The run_index of every kTopic message `path`'s node was handed.
std::multiset<std::uint32_t> RunsReceived(const std::string& path) {
  event::log::LogReader reader{path};
  std::uint16_t topic_id = 0xFFFF;
  for (const auto& registration : reader.manifest()) {
    if (registration.name == kTopic) topic_id = registration.id;
  }
  EXPECT_NE(topic_id, 0xFFFF) << path << " has no " << kTopic;
  std::multiset<std::uint32_t> runs;
  event::log::LogReader::Record record;
  while (reader.next(record)) {
    if (record.header.kind !=
            static_cast<std::uint16_t>(event::EventKind::MESSAGE) ||
        record.header.source_id != topic_id) {
      continue;
    }
    Count count{};
    EXPECT_EQ(record.payload.size(), sizeof count);
    std::memcpy(&count, record.payload.data(), sizeof count);
    runs.insert(count.run_index());
  }
  return runs;
}

// One node's object in manifest.json, from its name to its run history.
std::string ManifestEntry(const std::string& manifest, std::string_view name) {
  const std::size_t start =
      manifest.find("\"name\": \"" + std::string{name} + "\"");
  if (start == std::string::npos) return {};
  // Its run history comes last; its runs repeat keys such as exit_code.
  return manifest.substr(start, manifest.find("\"runs\": [", start) - start);
}

TEST(SessionSegments, SubscribersOutliveAKilledAndACleanlyExitedPublisher) {
  const std::string out_dir = TempPath("out");
  std::filesystem::remove_all(out_dir);
  const std::string marker = TempPath("marker");
  std::filesystem::remove(marker);
  const std::string config = TempPath("robot.toml");
  std::ofstream{config} << R"([robot]
name = "continuity"
period_us = 5000
max_restarts = 2

# Non-critical: its restart's clean exit is a finished node, not a lost one.
[subsystems.continuity_source]
node = "//talOS/launcher:continuity_source"
marker = ")" << marker << R"("
critical = false

[subsystems.continuity_sink]
node = "//talOS/launcher:continuity_sink"

[subsystems.continuity_sink.motors.m2]
type = "TalonFX"
bus = "can_s2"
can_id = 2
)";

  static_assert(kBridgeStopTimeout < std::chrono::seconds{1},
                "the slow stub must outlast the bridge stop deadline");
  const std::string hardware_stub = config + ".hardware.sh";
  introspect::Description hardware;
  hardware.name = "hardware_node";
  hardware.target = "//talOS/bridge:hardware_node";
  std::ostringstream script;
  script << "#!/bin/sh\n"
         << "for arg in \"$@\"; do\n"
         << "  if [ \"$arg\" = \"--describe\" ]; then\n"
         << "    cat <<'TALOS_DESCRIBE'\n"
         << introspect::DescribeToJson(hardware) << "TALOS_DESCRIBE\n"
         << "    exit 0\n"
         << "  fi\n"
         << "done\n"
         // Alive until the session stops it: an exited stub restarts, and a
         // stop that lands before its exec makes the session status nonzero.
         // Sleeps past kBridgeStopTimeout on stop to prove the test verdict
         // does not depend on how soon the stub acts on its stop signal.
         << "trap 'sleep 1; exit 0' INT TERM\n"
         << "while :; do sleep 86400 </dev/null >/dev/null 2>&1 & "
            "_sleep_pid=$!; wait $_sleep_pid; done\n";
  talos::launcher::testing::WriteWarmStub(hardware_stub, script.str(), 0700);

  LauncherOptions options;
  options.config_path = config;
  options.output_dir = out_dir;
  options.session_id = 1;
  options.simulation = true;
  // A ceiling only: the test stops the session once it has checked it, so no
  // step depends on how fast this build starts a node (sanitizers are slow).
  options.duration_s = 60;
  options.describe_timeout_ms = 4000;
  // The hardware_node stub never claims a registry row; heartbeat grace is
  // tested in supervision_test, not here.
  options.heartbeat_startup_grace_ms = 60000;
  options.binary_overrides["//talOS/bridge:hardware_node"] = hardware_stub;
  options.binary_overrides["//talOS/launcher:continuity_source"] =
      Runfile("TALOS_SOURCE_NODE");
  options.binary_overrides["//talOS/launcher:continuity_sink"] =
      Runfile("TALOS_SINK_NODE");
  // Drive supervision on a virtual clock that advances only while waiting for
  // continuity_source's restart backoff, then stays frozen so no stop deadline
  // can turn a slow hardware_node stub into stop_timeout.
  std::atomic<std::int64_t> virtual_ms{0};
  options.supervision_clock = [&virtual_ms] {
    return SupervisionTime{
        std::chrono::hours{1} +
        std::chrono::milliseconds{virtual_ms.load(std::memory_order_acquire)}};
  };

  int status = -1;
  std::atomic<bool> ended{false};
  std::jthread session{[&] {
    status = Launcher{options}.Run();
    ended = true;
  }};

  // The restart's clean exit: its log is complete.
  const std::string first_log = out_dir + "/1/continuity_source.tlog";
  const std::string restart_log =
      out_dir + "/1/continuity_source.restart1.tlog";
  while (!LogFinished(restart_log) && !ended) {
    if (std::filesystem::exists(first_log) &&
        !std::filesystem::exists(restart_log)) {
      virtual_ms.fetch_add(50, std::memory_order_acq_rel);
    }
    std::this_thread::sleep_for(20ms);
  }
  if (!LogFinished(restart_log)) {
    session.join();
    FAIL() << "the restarted source never exited";
  }

  // EXIT is flushed before the node's publishers are destroyed. In particular,
  // fsync can leave this process alive with a readable EXIT and a live writer
  // claim. Wait for the actual release before testing the clean handoff; a
  // second publisher must never steal ownership from a still-live publisher.
  SharedMemoryPtr segment{kTopic, sizeof(RTMSHeader)};
  const auto* header = static_cast<const RTMSHeader*>(segment.ptr());
  while (header->writer.owner_pid.load(std::memory_order_acquire) != 0 &&
         !ended) {
    std::this_thread::sleep_for(1ms);
  }
  ASSERT_EQ(header->writer.owner_pid.load(std::memory_order_acquire), 0u)
      << "the restarted source did not release its writer after EXIT";

  // The source exited cleanly; the topic is still there, and the sink still
  // reads it: a standalone publisher (this test) reaches it.
  EXPECT_TRUE(SegmentExists(kTopic));
  {
    RTMSQueue publisher{kTopic,
                        sizeof(Count),
                        kNodeAlignment,
                        schema::Of<Count>(),
                        MAX_SLOTS,
                        {.overflow_policy = OverflowPolicy::OVERWRITE_OLDEST,
                         .read_mode = ReadMode::SEQUENCE,
                         .publisher = true}};
    for (std::uint32_t i = 0; i < 10; ++i) {
      const Count count{2, i};
      publisher.write(std::as_bytes(std::span<const Count, 1>{&count, 1}));
    }
  }
  // The stop below would race the sink's next drain: wait until it has read
  // the last of them (its reader slot's sequence reaches the writer's), which
  // it dispatches, and so logs, in the same drain.
  const auto sink_read_all = [header] {
    const std::uint64_t written =
        header->writer.sequence.load(std::memory_order_acquire);
    for (const auto& reader : header->readers) {
      if ((reader.state.load(std::memory_order_acquire) & 3) ==
              static_cast<std::uint64_t>(ReaderState::ACTIVE) &&
          reader.sequence.load(std::memory_order_acquire) >= written) {
        return true;
      }
    }
    return false;
  };
  while (!sink_read_all() && !ended) std::this_thread::yield();
  // The launcher's stop handler ends the session (and the sink) cleanly.
  ASSERT_FALSE(ended) << "the session ended before the test stopped it";
  ::kill(::getpid(), SIGTERM);
  session.join();

  EXPECT_EQ(status, 0);
  // The session's end removes what it created.
  EXPECT_FALSE(SegmentExists(kTopic));

  const std::string manifest = [&] {
    std::ifstream in{out_dir + "/1/manifest.json"};
    return std::string{std::istreambuf_iterator<char>(in),
                       std::istreambuf_iterator<char>()};
  }();
  const std::string source = ManifestEntry(manifest, "continuity_source");
  EXPECT_NE(source.find("\"restart_count\": 1"), std::string::npos) << source;
  EXPECT_NE(source.find("\"exit_code\": 0"), std::string::npos) << source;
  const std::string sink = ManifestEntry(manifest, "continuity_sink");
  EXPECT_NE(sink.find("\"restart_count\": 0"), std::string::npos) << sink;

  // One sink process, one log, every publisher's messages in it: the first
  // run's, the restart's after a SIGKILL, and this test's after a clean exit.
  const std::multiset<std::uint32_t> runs =
      RunsReceived(out_dir + "/1/continuity_sink.tlog");
  EXPECT_GT(runs.count(0), 0u);
  EXPECT_GT(runs.count(1), 0u);
  EXPECT_GT(runs.count(2), 0u);

  std::filesystem::remove_all(out_dir);
  std::filesystem::remove(marker);
  std::filesystem::remove(config);
  std::filesystem::remove(hardware_stub);
}

}  // namespace
}  // namespace talos::launcher
