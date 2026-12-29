#include <fcntl.h>
#include <gtest/gtest.h>
#include <sys/file.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <optional>
#include <span>
#include <sstream>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

#include "bridge/bridge_status_generated.h"
#include "bridge/topics.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/events/log/log_writer.h"
#include "talOS/events/session_manifest.h"
#include "talOS/hardware/packet.h"
#include "talOS/introspection/lock_file.h"
#include "talOS/launcher/launcher.h"
#include "talOS/launcher/launcher_process_test_support.h"
#include "talOS/launcher/launcher_test_support.h"
#include "talOS/launcher/session_lock.h"
#include "talOS/launcher/session_retention.h"
#include "talOS/process/runfile_test_support.h"
#include "talOS/process/test_support.h"
#include "talOS/protocol/types.h"
#include "talOS/schema/identity.h"

namespace talos::launcher {
namespace {

using ::talos::launcher::testing::DescribingStub;
using ::talos::launcher::testing::GraphErrors;
using ::talos::launcher::testing::kStubWithoutDescribe;
using ::talos::launcher::testing::ReadIfExists;
using ::talos::launcher::testing::RecordingStub;
using ::talos::launcher::testing::Sender;
using ::talos::launcher::testing::SessionEnv;
using ::talos::launcher::testing::Watcher;
using ::talos::launcher::testing::WriteStub;
using ::talos::launcher::testing::WriteTestLog;
using ::talos::testing::ReadTextFile;
using ::talos::testing::RunfileFromEnv;
using ::talos::testing::ScopedTempDir;
using ::talos::testing::WriteTextFile;

std::optional<SessionDirectoryLock> CreateDirLock(
    const std::filesystem::path& dir, std::error_code& error,
    const FlockFunction& lock = nullptr) {
  const auto mkdir = [](const std::filesystem::path& p, std::error_code& ec) {
    std::filesystem::create_directories(p, ec);
  };
  return lock ? SessionDirectoryLock::Create(dir, mkdir, error, lock)
              : SessionDirectoryLock::Create(dir, mkdir, error);
}

void WriteSessionManifest(const std::string& dir, uint64_t id, int64_t start_s,
                          int64_t end_s = 0, bool summarized = true) {
  std::filesystem::create_directories(dir);
  SessionManifest manifest;
  manifest.session_id = id;
  manifest.output_dir = dir;
  manifest.start_wall_ns = start_s * 1'000'000'000;
  manifest.end_wall_ns = end_s * 1'000'000'000;
  manifest.final_version = end_s != 0 && summarized;
  WriteTextFile(dir + "/manifest.json", manifest.ToJson());
}

void WriteDriverStationLog(const std::string& dir, const std::string& node,
                           uint64_t id, const std::vector<bool>& fms,
                           std::size_t pad_bytes = 0) {
  using D = talos::Descriptor<hardware::Packet>;
  event::Registration source;
  source.id = 1;
  source.kind = event::SourceKind::WATCHER;
  source.name = hardware::kDriverStationTopic;
  source.message_bytes = sizeof(hardware::Packet);
  source.schema = {std::string{D::kName}, D::kHash, {}};
  event::Registration timer;
  timer.id = 2;
  timer.kind = event::SourceKind::TIMER;
  timer.name = "pad";
  timer.message_bytes = 64;
  timer.period_ns = 1'000'000;
  event::log::LogWriter writer{
      dir + "/" + node + ".tlog", node,
      event::log::LogWriterOptions{8192, 1, /*background=*/false}, id};
  writer.start({source, timer},
               event::MonotonicTime::from_nanos(1'000'000'000));
  uint64_t index = 0;
  for (const bool attached : fms) {
    driver_station::DriverStationData ds;
    ds.sample_time_us = index + 1;
    ds.mode_since_us = 1;
    ds.fms.flags = driver_station::kDsAttached | driver_station::kEnabled |
                   driver_station::kTeleop |
                   (attached ? driver_station::kFmsAttached : 0u);
    hardware::Packet packet{};
    packet.size =
        static_cast<uint32_t>(driver_station::Encode(ds, packet.data));
    event::Context ctx{};
    ctx.kind = event::EventKind::MESSAGE;
    ctx.source_id = 1;
    ctx.dispatch_index = ++index;
    ctx.event_time =
        event::MonotonicTime::from_nanos(1'000'000'000 + int64_t(index));
    ctx.now = ctx.event_time;
    writer.dispatch(ctx, std::as_bytes(std::span{&packet, 1}));
  }
  // Fill padding payloads with deterministic high-entropy bytes so v9 block
  // compression does not collapse pad_bytes when retention tests size sessions.
  std::vector<uint8_t> pad(64);
  uint64_t rng = 0x9E3779B97F4A7C15ULL ^ (id * 0xBF58476D1CE4E5B9ULL);
  for (std::size_t bytes = 0; bytes < pad_bytes; bytes += pad.size()) {
    for (std::size_t off = 0; off < pad.size(); off += sizeof(uint64_t)) {
      rng ^= rng << 13U;
      rng ^= rng >> 7U;
      rng ^= rng << 17U;
      std::memcpy(pad.data() + off, &rng, sizeof(uint64_t));
    }
    event::Context ctx{};
    ctx.kind = event::EventKind::TIMER;
    ctx.source_id = 2;
    ctx.dispatch_index = ++index;
    ctx.event_time =
        event::MonotonicTime::from_nanos(1'000'000'000 + int64_t(index));
    ctx.now = ctx.event_time;
    writer.dispatch(ctx, std::as_bytes(std::span{pad}));
  }
  writer.flush();
  ASSERT_FALSE(writer.failed()) << writer.error();
}

void WriteOldFormatSession(const std::string& dir, uint64_t id,
                           int64_t start_s) {
  WriteSessionManifest(dir, id, start_s);
  WriteDriverStationLog(dir, "late", id, {true});
  std::fstream log{dir + "/late.tlog",
                   std::ios::binary | std::ios::in | std::ios::out};
  const uint32_t old_version = event::log::OLDEST_READABLE_VERSION - 1;
  log.seekp(offsetof(event::log::FileHeader, version));
  log.write(reinterpret_cast<const char*>(&old_version), sizeof old_version);
}

void WriteBridgeStatusLog(const std::string& dir, uint64_t id,
                          uint16_t protocol_version) {
  event::Registration status_source;
  status_source.id = 1;
  status_source.kind = event::SourceKind::SENDER;
  status_source.name = std::string{::bridge::topics::kStatus};
  status_source.message_bytes = sizeof(::bridge::BridgeStatus);
  status_source.schema = schema::Of<::bridge::BridgeStatus>();
  event::log::LogWriter writer{
      dir + "/hardware_node.tlog", "hardware_node",
      event::log::LogWriterOptions{1 << 14, 1, /*background=*/false}, id};
  writer.start({status_source},
               event::MonotonicTime::from_nanos(1'000'000'000));
  ::bridge::BridgeStatus status{};
  status.mutate_protocol_version_id(protocol_version);
  event::Context ctx{};
  ctx.kind = event::EventKind::SEND;
  ctx.event_time = event::MonotonicTime::from_nanos(1'020'000'000);
  ctx.now = ctx.event_time;
  ctx.publish_time = ctx.event_time;
  writer.send(ctx, 1, std::as_bytes(std::span{&status, 1}), 0, 1);
  writer.flush();
  ASSERT_FALSE(writer.failed()) << writer.error();
}

uintmax_t DirectoryBytes(const std::string& dir) {
  uintmax_t bytes = 0;
  for (const auto& file : std::filesystem::recursive_directory_iterator{dir}) {
    if (file.is_regular_file()) bytes += file.file_size();
  }
  return bytes;
}

std::map<std::string, std::string> DirectoryContents(const std::string& dir) {
  std::map<std::string, std::string> contents;
  for (const auto& file : std::filesystem::recursive_directory_iterator{dir}) {
    if (!file.is_regular_file()) continue;
    contents[std::filesystem::relative(file.path(), dir).string()] =
        ReadTextFile(file.path());
  }
  return contents;
}

std::map<std::string, std::map<std::string, std::string>>
SeedSessionsAboveRetentionCap(const std::string& root) {
  std::map<std::string, std::map<std::string, std::string>> seeded;
  const auto now = std::filesystem::file_time_type::clock::now();
  for (const auto& [id, age] : {std::pair{100, 3}, std::pair{101, 2}}) {
    const std::string dir = root + "/" + std::to_string(id);
    WriteSessionManifest(dir, static_cast<uint64_t>(id), 1000 + id, 1100 + id);
    WriteTestLog(dir + "/alpha.tlog", "alpha", static_cast<uint64_t>(id),
                 {1'000'000});
    std::filesystem::last_write_time(dir, now - std::chrono::hours{age});
    seeded[dir] = DirectoryContents(dir);
  }
  return seeded;
}

void ExpectSeededUntouched(
    const std::map<std::string, std::map<std::string, std::string>>& seeded) {
  for (const auto& [dir, contents] : seeded) {
    EXPECT_TRUE(std::filesystem::exists(dir)) << "retention pruned " << dir;
    EXPECT_EQ(DirectoryContents(dir), contents) << "retention altered " << dir;
  }
}

constexpr uint64_t kFixtureRetentionFloorBaseBytes =
    10'000'000 + (3 + 1) * kChildOutputLogMaxBytes;

auto LockNoRoomAfter(int no_room_calls) {
  return [calls = 0, no_room_calls](std::string& error, bool* no_room) mutable {
    if (calls++ < no_room_calls) {
      error = "cannot open the session lock: No space left on device";
      *no_room = true;
      return std::optional<SessionLock>{};
    }
    return SessionLock::Acquire(error, no_room);
  };
}

TEST(LauncherSessions, TwoLaunchesPreserveBothSessions) {
  SessionEnv env{1};
  ASSERT_EQ(Launcher{env.options}.Run(), 0);
  const std::string first =
      ReadTextFile(env.session_path(1) + "/manifest.json");
  env.options.session_id = 2;
  ASSERT_EQ(Launcher{env.options}.Run(), 0);
  EXPECT_EQ(ReadTextFile(env.session_path(1) + "/manifest.json"), first);
  EXPECT_TRUE(std::filesystem::exists(env.session_path(2) + "/manifest.json"));
}

// REQ-OPS-11
TEST(LauncherSessions, RetentionDeletesOnlyOldSessions) {
  SessionEnv env{1};
  env.SetConfig("log_keep_sessions = 2\n");
  ASSERT_EQ(Launcher{env.options}.Run(), 0);
  env.options.session_id = 2;
  ASSERT_EQ(Launcher{env.options}.Run(), 0);
  const auto old =
      std::filesystem::file_time_type::clock::now() - std::chrono::hours{1};
  std::filesystem::last_write_time(env.session_path(1), old);
  WriteTextFile(env.options.output_dir + "/unrelated/keep", "untouched");
  env.options.session_id = 3;
  ASSERT_EQ(Launcher{env.options}.Run(), 0);
  EXPECT_FALSE(std::filesystem::exists(env.session_path(1)));
  EXPECT_TRUE(std::filesystem::exists(env.session_path(2) + "/manifest.json"));
  EXPECT_TRUE(std::filesystem::exists(env.session_path(3) + "/manifest.json"));
  EXPECT_EQ(ReadTextFile(env.options.output_dir + "/unrelated/keep"),
            "untouched");
}

// REQ-OPS-11
TEST(LauncherSessions, RetentionPassesOverLockedSessions) {
  if (::geteuid() == 0) GTEST_SKIP() << "root reads and removes any directory";
  SessionEnv env{4};
  env.SetConfig("log_keep_sessions = 1\n");
  const auto now = std::filesystem::file_time_type::clock::now();
  for (const int id : {1, 2, 3}) {
    const std::string dir = env.session_path(id);
    WriteTextFile(dir + "/manifest.json", "{}\n");
    std::filesystem::last_write_time(dir, now - std::chrono::hours{4 - id});
  }
  const std::string unreadable = env.session_path(1);
  const std::string unremovable = env.session_path(2);
  ASSERT_EQ(::chmod(unreadable.c_str(), 0), 0);
  ASSERT_EQ(::chmod(unremovable.c_str(), 0555), 0);
  const int result = Launcher{env.options}.Run();
  ::chmod(unreadable.c_str(), 0755);
  ::chmod(unremovable.c_str(), 0755);
  EXPECT_EQ(result, 0);
  EXPECT_FALSE(std::filesystem::exists(env.session_path(3)));
  EXPECT_TRUE(std::filesystem::exists(env.session_path(4) + "/manifest.json"));
}

// REQ-OPS-11
TEST(LauncherSessions, RetentionPrunesReplayOutputAndAbandonedLaunchesOnly) {
  SessionEnv env{14};
  env.SetConfig("log_keep_sessions = 2\n");
  const auto dir = [&env](int id) { return env.session_path(id); };
  for (const int id : {5, 6, 7, 8, 9, 10, 11, 12, 13, 2026}) {
    std::filesystem::create_directories(dir(id));
  }
  WriteTextFile(dir(5) + "/" + std::string{kRetentionRecordFile},
                "retention removes session\n");
  WriteTestLog(dir(6) + "/consumer.tlog", "consumer", 6, {1'000'000});
  WriteTextFile(dir(7) + "/manifest.json", "{}\n");
  WriteTextFile(dir(9) + "/declared_graph.json", "[]\n");
  WriteTextFile(dir(9) + "/consumer.tlog", "");
  WriteTextFile(dir(10) + "/manifest.json", "{}\n");
  WriteTestLog(dir(12) + "/other.tlog", "other", 99, {1'000'000});
  WriteTextFile(dir(13) + "/graph.json", "{}\n");
  WriteTextFile(dir(13) + "/declared_graph.json", "[]\n");
  WriteTextFile(dir(2026) + "/photo.jpg", "not a session");
  const auto now = std::filesystem::file_time_type::clock::now();
  for (const auto& [id, age] :
       {std::pair{5, 10}, std::pair{12, 9}, std::pair{6, 8}, std::pair{7, 7},
        std::pair{8, 6}, std::pair{9, 5}, std::pair{10, 4}, std::pair{13, 3},
        std::pair{11, 2}, std::pair{2026, 1}}) {
    std::filesystem::last_write_time(dir(id), now - std::chrono::hours{age});
  }

  env.options.replay_inputs = dir(7);
  env.options.only = "alpha";
  ASSERT_EQ(Launcher{env.options}.Run(), 0);
  for (const int id : {6, 7, 8, 9, 10, 11, 12, 13}) {
    EXPECT_TRUE(std::filesystem::exists(dir(id))) << id;
  }

  env.options.session_id = 15;
  env.options.replay_inputs.clear();
  env.options.only.clear();
  ASSERT_EQ(Launcher{env.options}.Run(), 0);
  for (const int id : {6, 7, 8, 9, 11, 13}) {
    EXPECT_FALSE(std::filesystem::exists(dir(id))) << id;
  }
  for (const int id : {5, 10, 12, 14, 15}) {
    EXPECT_TRUE(std::filesystem::exists(dir(id))) << id;
  }
  EXPECT_EQ(ReadTextFile(dir(2026) + "/photo.jpg"), "not a session");
}

// REQ-OPS-11
TEST(LauncherSessions, RetentionRemovesPitSessionsBeforeAnOlderMatch) {
  SessionEnv env{6};
  env.SetConfig("log_keep_sessions = 4\n");
  const auto dir = [&env](int id) { return env.session_path(id); };
  WriteSessionManifest(dir(1), 1, 1001);
  WriteDriverStationLog(dir(1), "early", 1, {false});
  WriteDriverStationLog(dir(1), "late", 1, {false, true}, 4096);
  WriteOldFormatSession(dir(2), 2, 1002);
  for (const int id : {3, 4, 5}) {
    WriteSessionManifest(dir(id), id, 1000 + id);
    WriteDriverStationLog(dir(id), "late", id, {false});
  }
  const auto now = std::filesystem::file_time_type::clock::now();
  for (const auto& [id, age] :
       {std::pair{5, 5}, std::pair{1, 4}, std::pair{2, 3}, std::pair{4, 2},
        std::pair{3, 1}}) {
    std::filesystem::last_write_time(dir(id), now - std::chrono::hours{age});
  }
  ASSERT_EQ(Launcher{env.options}.Run(), 0);
  for (const int id : {3, 4}) {
    EXPECT_FALSE(std::filesystem::exists(dir(id))) << id;
  }
  for (const int id : {1, 2, 5, 6}) {
    EXPECT_TRUE(std::filesystem::exists(dir(id) + "/manifest.json")) << id;
  }
}

// REQ-OPS-11
TEST(LauncherSessions, RetentionProtectsOnlyTheNewestUnclassifiableSessions) {
  const int unknown = kProtectedMatches + 1;
  const int pit = unknown + 1;
  SessionEnv env{static_cast<uint64_t>(pit + 1)};
  env.SetConfig("log_keep_sessions = " + std::to_string(unknown + 1) + "\n");
  const auto dir = [&env](int id) { return env.session_path(id); };
  for (int id = 1; id <= unknown; ++id) {
    WriteOldFormatSession(dir(id), id, 1000 + id);
  }
  WriteSessionManifest(dir(pit), pit, 1000 + pit);
  WriteDriverStationLog(dir(pit), "late", pit, {false});
  ASSERT_EQ(Launcher{env.options}.Run(), 0);
  EXPECT_FALSE(std::filesystem::exists(dir(1)));
  for (const int id : {2, unknown, pit, pit + 1}) {
    EXPECT_TRUE(std::filesystem::exists(dir(id) + "/manifest.json")) << id;
  }
}

// REQ-OPS-51: retention reads Driver Station packets only under the recorded
// hardware protocol (bridge `/hw/status` first, else `manifest.json`).
TEST(LauncherSessions, ClassifiesOnlyUnderTheRecordedHardwareProtocol) {
  ScopedTempDir root;
  constexpr uint16_t kCurrent = protocol::kProtocolVersion;
  constexpr uint16_t kOther = kCurrent - 1;
  const auto make_case = [&](uint64_t id, std::optional<uint16_t> manifest_ver,
                             bool fms, std::optional<uint16_t> bridge_ver) {
    const std::string dir = root.file(std::to_string(id)).string();
    std::filesystem::create_directories(dir);
    SessionManifest manifest;
    manifest.session_id = id;
    manifest.start_wall_ns = static_cast<int64_t>(1000 + id) * 1'000'000'000;
    manifest.hardware_protocol_version = manifest_ver;
    WriteTextFile(dir + "/manifest.json", manifest.ToJson());
    WriteDriverStationLog(dir, "late", id, {fms});
    if (bridge_ver) WriteBridgeStatusLog(dir, id, *bridge_ver);
    return dir;
  };

  EXPECT_EQ(InspectSession(make_case(1, kOther, false, std::nullopt)).verdict,
            MatchVerdict::kUnknown);
  {
    const std::string cached = make_case(2, kCurrent, true, std::nullopt);
    WriteTextFile(
        cached + "/" + std::string{kSessionClassFile},
        "other " +
            std::to_string(std::filesystem::file_size(cached + "/late.tlog")) +
            "\n");
    EXPECT_EQ(InspectSession(cached).verdict, MatchVerdict::kMatch);
  }
  EXPECT_EQ(InspectSession(make_case(3, kCurrent, false, kOther)).verdict,
            MatchVerdict::kUnknown);
  EXPECT_EQ(InspectSession(make_case(4, std::nullopt, false, kOther)).verdict,
            MatchVerdict::kUnknown);
  EXPECT_EQ(InspectSession(make_case(5, kOther, false, kCurrent)).verdict,
            MatchVerdict::kOther);
}

// REQ-OPS-11
TEST(LauncherSessions, RetentionKeepsTheNewestMatchesBeyondTheBudgets) {
  SessionEnv env{4};
  const auto dir = [&env](int id) { return env.session_path(id); };
  for (const int id : {1, 2}) {
    WriteSessionManifest(dir(id), id, 1000 + id);
    WriteDriverStationLog(dir(id), "late", id, {true}, 1'000'000);
  }
  WriteSessionManifest(dir(3), 3, 1003);
  WriteDriverStationLog(dir(3), "late", 3, {false});

  env.SetConfig("log_keep_sessions = 1\n");
  ASSERT_EQ(Launcher{env.options}.Run(), 0);
  EXPECT_FALSE(std::filesystem::exists(dir(3)));
  EXPECT_TRUE(std::filesystem::exists(dir(1)));
  EXPECT_TRUE(std::filesystem::exists(dir(2)));

  for (const int id : {5, 6}) {
    WriteSessionManifest(dir(id), id, 1000 + id);
    WriteDriverStationLog(dir(id), "late", id, {false}, 1'000'000);
  }
  ASSERT_GT(DirectoryBytes(dir(1)) + DirectoryBytes(dir(2)), 1'500'000U);
  env.SetConfig("log_max_bytes = 3000000\n");
  env.options.session_id = 7;
  ASSERT_EQ(Launcher{env.options}.Run(), 0);
  EXPECT_FALSE(std::filesystem::exists(dir(5)));
  for (const int id : {1, 2, 4, 6, 7}) {
    EXPECT_TRUE(std::filesystem::exists(dir(id) + "/manifest.json")) << id;
  }
}

// REQ-OPS-11
TEST(LauncherSessions, RetentionRemovesProtectedMatchesLastForFreeSpace) {
  SessionEnv env{6};
  env.SetConfig("log_max_bytes = 10000000\n");
  const auto dir = [&env](int id) { return env.session_path(id); };
  for (const int id : {1, 2, 4}) {
    WriteSessionManifest(dir(id), id, 1000 + id);
    WriteDriverStationLog(dir(id), "late", id, {true}, 1'000'000);
  }
  WriteSessionManifest(dir(3), 3, 1005);
  WriteDriverStationLog(dir(3), "late", 3, {false}, 1'000'000);
  const uintmax_t needed = DirectoryBytes(dir(3)) + DirectoryBytes(dir(1));
  env.options.available_bytes = [available = kFixtureRetentionFloorBaseBytes -
                                             needed +
                                             1](const std::filesystem::path&) {
    return std::optional<uint64_t>{available};
  };
  ASSERT_EQ(Launcher{env.options}.Run(), 0);
  for (const int id : {1, 3}) {
    EXPECT_FALSE(std::filesystem::exists(dir(id))) << id;
  }
  for (const int id : {2, 4}) {
    EXPECT_TRUE(std::filesystem::exists(dir(id) + "/manifest.json")) << id;
  }
  const std::string record =
      ReadTextFile(dir(6) + "/" + std::string{kRetentionRecordFile});
  for (const int id : {1, 3}) {
    EXPECT_NE(record.find(dir(id) + " ("), std::string::npos) << record;
  }
}

TEST(LauncherSessions, FullDiskLaunchFreesRoomBeforeCreatingItsSession) {
  SessionEnv env{2};
  env.SetConfig("log_max_bytes = 10000000\n");
  const auto dir = [&env](int id) { return env.session_path(id); };
  WriteSessionManifest(dir(1), 1, 1001);
  WriteDriverStationLog(dir(1), "late", 1, {false}, 1'000'000);
  env.options.available_bytes = [available = kFixtureRetentionFloorBaseBytes -
                                             1](const std::filesystem::path&) {
    return std::optional<uint64_t>{available};
  };
  const std::string old_session = dir(1);
  env.options.create_session_directory =
      [old_session](const std::filesystem::path& path, std::error_code& error) {
        if (std::filesystem::exists(old_session)) {
          error = std::make_error_code(std::errc::no_space_on_device);
          return;
        }
        std::filesystem::create_directories(path, error);
      };
  ASSERT_EQ(Launcher{env.options}.Run(), 0);
  EXPECT_FALSE(std::filesystem::exists(dir(1)));
  EXPECT_TRUE(std::filesystem::exists(dir(2) + "/manifest.json"));
  EXPECT_NE(ReadTextFile(dir(2) + "/" + std::string{kRetentionRecordFile})
                .find(dir(1) + " ("),
            std::string::npos);

  env.options.create_session_directory = [](const std::filesystem::path&,
                                            std::error_code& error) {
    error = std::make_error_code(std::errc::no_space_on_device);
  };
  env.options.session_id = 3;
  EXPECT_EQ(Launcher{env.options}.Run(), 1);
  EXPECT_FALSE(std::filesystem::exists(dir(3)));
}

TEST(LauncherSessions, LockFileWithoutRoomPrunesOnlyFinishedSessions) {
  SessionEnv env{3};
  env.SetConfig("log_max_bytes = 10000000\n");
  const auto dir = [&env](int id) { return env.session_path(id); };
  const auto write_finished = [&dir] {
    WriteSessionManifest(dir(1), 1, 1001, 1101);
    WriteDriverStationLog(dir(1), "late", 1, {false}, 1'000'000);
  };
  write_finished();
  WriteSessionManifest(dir(2), 2, 1002);
  WriteDriverStationLog(dir(2), "late", 2, {false}, 1'000'000);
  const uintmax_t both = DirectoryBytes(dir(1)) + DirectoryBytes(dir(2));
  env.options.available_bytes = [available = kFixtureRetentionFloorBaseBytes -
                                             both +
                                             1](const std::filesystem::path&) {
    return std::optional<uint64_t>{available};
  };

  env.options.acquire_session_lock = [](std::string& error, bool* no_room) {
    error = "cannot open the session lock: Permission denied";
    *no_room = false;
    return std::optional<SessionLock>{};
  };
  EXPECT_EQ(Launcher{env.options}.Run(), 1);
  EXPECT_TRUE(std::filesystem::exists(dir(1)));
  EXPECT_FALSE(std::filesystem::exists(dir(3)));

  env.options.acquire_session_lock = LockNoRoomAfter(3);
  ::testing::internal::CaptureStderr();
  const int refused = Launcher{env.options}.Run();
  const std::string stderr_text = ::testing::internal::GetCapturedStderr();
  EXPECT_EQ(refused, 1);
  EXPECT_FALSE(std::filesystem::exists(dir(1)));
  EXPECT_FALSE(std::filesystem::exists(dir(3)));
  EXPECT_NE(stderr_text.find(dir(1) + " ("), std::string::npos) << stderr_text;

  write_finished();
  env.options.acquire_session_lock = LockNoRoomAfter(2);
  env.options.session_id = 4;
  ASSERT_EQ(Launcher{env.options}.Run(), 0);
  EXPECT_FALSE(std::filesystem::exists(dir(1)));
  EXPECT_TRUE(std::filesystem::exists(dir(2) + "/manifest.json"));
  EXPECT_TRUE(std::filesystem::exists(dir(4) + "/manifest.json"));
}

// REQ-OPS-11
TEST(LauncherSessions, FinalManifestVersionGuardsALogSummaryOnALockLessRoot) {
  SessionEnv env{3};
  env.SetConfig("log_max_bytes = 10000000\n");
  env.options.lock_session_directory = [](int, int) {
    errno = EOPNOTSUPP;
    return -1;
  };
  const auto dir = [&env](int id) { return env.session_path(id); };
  WriteSessionManifest(dir(1), 1, 1001, 1101, /*summarized=*/false);
  WriteDriverStationLog(dir(1), "late", 1, {false}, 1'000'000);
  WriteSessionManifest(dir(2), 2, 1002, 1102);
  WriteDriverStationLog(dir(2), "late", 2, {false}, 1'000'000);
  const uintmax_t both = DirectoryBytes(dir(1)) + DirectoryBytes(dir(2));
  env.options.available_bytes = [available = kFixtureRetentionFloorBaseBytes -
                                             both +
                                             1](const std::filesystem::path&) {
    return std::optional<uint64_t>{available};
  };
  env.options.acquire_session_lock = LockNoRoomAfter(2);
  ::testing::internal::CaptureStderr();
  const int unlocked = Launcher{env.options}.Run();
  const std::string stderr_text = ::testing::internal::GetCapturedStderr();
  EXPECT_EQ(unlocked, 0) << stderr_text;
  EXPECT_FALSE(std::filesystem::exists(dir(2)));
  EXPECT_TRUE(std::filesystem::exists(dir(1) + "/manifest.json"))
      << stderr_text;

  env.options.acquire_session_lock = [](std::string& error, bool* no_room) {
    return SessionLock::Acquire(error, no_room);
  };
  env.options.session_id = 4;
  ASSERT_EQ(Launcher{env.options}.Run(), 0);
  EXPECT_FALSE(std::filesystem::exists(dir(1)));
  EXPECT_TRUE(std::filesystem::exists(dir(4) + "/manifest.json"));
}

// REQ-DEV-04: --describe-only lints without touching shared memory or running
// session retention, even when the log root already exceeds log_keep_sessions.
TEST(LauncherSessions, DescribeOnlyLeavesSessionsAndSharedMemoryUntouched) {
  SessionEnv env{
      5,
      DescribingStub("alpha", "//example/alpha:node", {Sender("/alpha/state")}),
      DescribingStub("beta", "//example/beta:node", {Watcher("/alpha/state")})};
  env.SetConfig("log_keep_sessions = 1\n");
  const auto dir = [&env](int id) { return env.session_path(id); };
  const auto now = std::filesystem::file_time_type::clock::now();
  std::map<int, std::map<std::string, std::string>> before;
  for (const int id : {1, 2, 3}) {
    WriteSessionManifest(dir(id), static_cast<uint64_t>(id), 1000 + id,
                         1100 + id);
    WriteTestLog(dir(id) + "/alpha.tlog", "alpha", static_cast<uint64_t>(id),
                 {1'000'000});
  }
  WriteTextFile(dir(4) + "/graph.json", "{}\n");
  for (const auto& [id, age] :
       {std::pair{1, 4}, std::pair{2, 3}, std::pair{3, 2}, std::pair{4, 1}}) {
    std::filesystem::last_write_time(dir(id), now - std::chrono::hours{age});
    before[id] = DirectoryContents(dir(id));
  }

  struct ScopedNamespace {
    bool set = false;
    explicit ScopedNamespace(const std::string& ns) {
      if (std::getenv("TEST_TMPDIR") == nullptr &&
          std::getenv("TALOS_SHM_NAMESPACE") == nullptr) {
        ::setenv("TALOS_SHM_NAMESPACE", ns.c_str(), 1);
        set = true;
      }
    }
    ~ScopedNamespace() {
      if (set) ::unsetenv("TALOS_SHM_NAMESPACE");
    }
  } scoped_ns{"talos_describe_only_" + env.dir.path().filename().string()};

  const std::vector<std::string> shm_topics{"/alpha/state",
                                            "/talos_registry.7"};
  for (const std::string& topic : shm_topics) {
    const std::string shm = ShmObjectName(topic);
    ::shm_unlink(shm.c_str());
    errno = 0;
    const int fd = ::shm_open(shm.c_str(), O_RDONLY, 0);
    ASSERT_EQ(fd, -1) << topic << " (" << shm << ") still exists";
    ASSERT_EQ(errno, ENOENT) << topic << " (" << shm << ")";
  }

  env.options.describe_only = true;
  EXPECT_EQ(Launcher{env.options}.Run(), 0);
  EXPECT_FALSE(std::filesystem::exists(dir(5) + "/manifest.json"));
  EXPECT_TRUE(std::filesystem::exists(dir(5) + "/graph.json"));

  for (const auto& [id, expected] : before) {
    ASSERT_TRUE(std::filesystem::exists(dir(id)))
        << "session dir " << id << " was removed by --describe-only";
    EXPECT_EQ(DirectoryContents(dir(id)), expected) << "session dir " << id;
  }
  for (const std::string& topic : shm_topics) {
    const std::string shm = ShmObjectName(topic);
    errno = 0;
    const int fd = ::shm_open(shm.c_str(), O_RDONLY, 0);
    if (fd >= 0) {
      ::close(fd);
      ::shm_unlink(shm.c_str());
    }
    EXPECT_EQ(fd, -1) << topic << " (" << shm << ") created by --describe-only";
    EXPECT_EQ(errno, ENOENT) << topic << " (" << shm << ")";
  }
}

// REQ-OPS-11: a running launch in another shared-memory namespace sharing the
// same log root is passed over by retention; a dead launch's session is pruned.
TEST(LauncherSessions, RetentionKeepsAnotherNamespacesRunningSession) {
  SessionEnv env{4};
  env.SetConfig("log_keep_sessions = 2\n");
  const auto dir = [&env](int id) { return env.session_path(id); };
  std::string helper = RunfileFromEnv("TALOS_OTHER_NAMESPACE_LAUNCH");
  ASSERT_FALSE(helper.empty());
  std::string other_namespace = env.dir.file("other_ns").string();
  const auto lock_name = [](const std::string& path) {
    return std::filesystem::path{path}.filename().string();
  };
  const std::string other_lock = lock_name(introspect::LockFilePath(
      ShmObjectName(kSessionLockName, other_namespace)));
  ASSERT_NE(
      other_lock,
      lock_name(introspect::LockFilePath(ShmObjectName(kSessionLockName))))
      << "the two namespaces share a session lock";
  struct OtherLaunch {
    pid_t pid{-1};
    int input{-1};
    std::string lock;
  };
  const auto launch = [&](int id, const char* mode) {
    OtherLaunch started;
    int input[2];
    int output[2];
    for (int* fds : {input, output}) {
      if (::pipe(fds) != 0) return started;
      for (int end = 0; end < 2; ++end) ::fcntl(fds[end], F_SETFD, FD_CLOEXEC);
    }
    std::string directory = dir(id);
    std::string mode_arg{mode};
    char* const argv[] = {helper.data(), other_namespace.data(),
                          directory.data(), mode_arg.data(), nullptr};
    started.pid = ::fork();
    if (started.pid == 0) {
      ::dup2(input[0], STDIN_FILENO);
      ::dup2(output[1], STDOUT_FILENO);
      ::execv(argv[0], argv);
      ::_exit(127);
    }
    ::close(input[0]);
    ::close(output[1]);
    started.input = input[1];
    char c = 0;
    for (;;) {
      const ssize_t got = ::read(output[0], &c, 1);
      if (got < 0 && errno == EINTR) continue;
      if (got <= 0 || c == '\n') break;
      started.lock.push_back(c);
    }
    ::close(output[0]);
    started.lock = lock_name(started.lock);
    return started;
  };

  const OtherLaunch dead = launch(1, "die");
  ASSERT_GT(dead.pid, 0);
  int status = 0;
  ASSERT_EQ(::waitpid(dead.pid, &status, 0), dead.pid);
  ::close(dead.input);
  ASSERT_TRUE(WIFEXITED(status) && WEXITSTATUS(status) == 0) << status;
  EXPECT_EQ(dead.lock, other_lock) << "the dead launch's namespace";
  WriteSessionManifest(dir(1), 1, 1001);
  WriteDriverStationLog(dir(1), "late", 1, {false}, 4096);

  const OtherLaunch running = launch(2, "run");
  ASSERT_GT(running.pid, 0);
  ASSERT_EQ(running.lock, other_lock) << "the running launch's namespace";
  WriteSessionManifest(dir(2), 2, 1002);
  WriteDriverStationLog(dir(2), "late", 2, {false}, 4096);
  WriteSessionManifest(dir(3), 3, 1003, 1103);
  WriteDriverStationLog(dir(3), "late", 3, {false});
  const auto before = DirectoryContents(dir(2));
  ASSERT_TRUE(before.contains("manifest.json"));

  ::testing::internal::CaptureStderr();
  const int result = Launcher{env.options}.Run();
  const std::string stderr_text = ::testing::internal::GetCapturedStderr();
  const bool survived = std::filesystem::exists(dir(2));
  const auto after = survived ? DirectoryContents(dir(2)) : decltype(before){};
  ::close(running.input);
  ASSERT_EQ(::waitpid(running.pid, &status, 0), running.pid);
  EXPECT_EQ(result, 0);
  EXPECT_TRUE(survived) << "retention removed the running session " << dir(2);
  EXPECT_EQ(after, before) << dir(2);
  EXPECT_FALSE(std::filesystem::exists(dir(1)));
  EXPECT_TRUE(std::filesystem::exists(dir(3) + "/manifest.json"));
  EXPECT_TRUE(std::filesystem::exists(dir(4) + "/manifest.json"));
  EXPECT_NE(stderr_text.find("passes over running session " + dir(2)),
            std::string::npos)
      << stderr_text;
  EXPECT_EQ(ReadTextFile(dir(4) + "/" + std::string{kRetentionRecordFile})
                .find(dir(2)),
            std::string::npos)
      << "retention.txt records removals only";
}

// REQ-OPS-11
TEST(LauncherSessions, RetentionKeepsASessionLockedAfterItsListing) {
  SessionEnv env{2};
  env.SetConfig("log_max_bytes = 10000000\n");
  const std::string listed = env.session_path(1);
  WriteSessionManifest(listed, 1, 1001, 1101);
  WriteDriverStationLog(listed, "late", 1, {false}, 4096);
  WriteTextFile(listed + "/" + std::string{kSessionDirectoryLockFile}, "");
  const auto before = DirectoryContents(listed);
  const auto launch = std::make_shared<std::optional<SessionDirectoryLock>>();
  env.options.available_bytes = [launch, listed](const std::filesystem::path&) {
    if (!*launch) {
      std::error_code error;
      *launch = CreateDirLock(listed, error);
    }
    return std::optional<uint64_t>{kFixtureRetentionFloorBaseBytes - 1};
  };
  ::testing::internal::CaptureStderr();
  const int result = Launcher{env.options}.Run();
  const std::string stderr_text = ::testing::internal::GetCapturedStderr();
  ASSERT_EQ(result, 0) << stderr_text;
  ASSERT_TRUE(launch->has_value())
      << "the injected launch could not lock " << listed;
  auto after = std::filesystem::exists(listed) ? DirectoryContents(listed)
                                               : decltype(before){};
  after.erase("session_class");
  EXPECT_EQ(after, before)
      << "retention removed or changed the session a launch locked";
  EXPECT_NE(stderr_text.find("passes over running session " + listed),
            std::string::npos)
      << stderr_text;
  launch->reset();
}

// REQ-OPS-11
TEST(LauncherSessions, ACrashLoopBesideARunningSessionLeavesOneDirectory) {
  SessionEnv env{2};
  const auto dir = [&env](int id) { return env.session_path(id); };
  WriteSessionManifest(dir(1), 1, 1001);
  std::error_code error;
  const auto running = CreateDirLock(dir(1), error);
  ASSERT_TRUE(running.has_value()) << error.message();
  env.options.binary_overrides["//example/alpha:node"] =
      WriteStub(env.dir, "silent_alpha.sh", kStubWithoutDescribe);
  const auto start = std::filesystem::file_time_type::clock::now();
  constexpr int kAttempts = 5;
  for (int id = 2; id < 2 + kAttempts; ++id) {
    env.options.session_id = static_cast<uint64_t>(id);
    ASSERT_EQ(Launcher{env.options}.Run(), 1) << "attempt " << id;
    std::filesystem::last_write_time(dir(id), start + std::chrono::minutes{id});
  }
  int left = 0;
  for (int id = 2; id < 2 + kAttempts; ++id) {
    left += std::filesystem::exists(dir(id)) ? 1 : 0;
  }
  EXPECT_LE(left, 2) << "attempts' directories left behind";
  EXPECT_TRUE(std::filesystem::exists(dir(2 + kAttempts - 1)));
  EXPECT_TRUE(std::filesystem::exists(dir(1) + "/manifest.json"));
}

// REQ-OPS-11
TEST(LauncherSessions, ALogRootWithoutLocksStillLaunches) {
  SessionEnv env{2};
  env.SetConfig("log_keep_sessions = 1\n");
  WriteSessionManifest(env.session_path(1), 1, 1001, 1101);
  env.options.lock_session_directory = [](int, int) {
    errno = EOPNOTSUPP;
    return -1;
  };
  ::testing::internal::CaptureStderr();
  const int result = Launcher{env.options}.Run();
  const std::string stderr_text = ::testing::internal::GetCapturedStderr();
  EXPECT_EQ(result, 0) << stderr_text;
  EXPECT_TRUE(std::filesystem::exists(env.session_path(2) + "/manifest.json"));
  EXPECT_FALSE(std::filesystem::exists(env.session_path(1)));
  EXPECT_NE(
      stderr_text.find("WARNING: cannot lock " + env.session_path(2) + "/"),
      std::string::npos)
      << stderr_text;
}

// REQ-OPS-11
TEST(LauncherSessions, AnUnlockedSessionIsLockedAtItsNextRefresh) {
  ScopedTempDir root;
  const std::filesystem::path dir = root.file("1");
  bool answering = false;
  const FlockFunction lock = [&answering](int fd, int operation) {
    if (answering) return ::flock(fd, operation);
    errno = ENOLCK;
    return -1;
  };
  std::error_code error;
  auto session = CreateDirLock(dir, error, lock);
  ASSERT_TRUE(session.has_value()) << error.message();
  ASSERT_FALSE(session->held());
  EXPECT_EQ(session->Refresh(lock), SessionDirectoryLock::Refreshed::kNone);
  answering = true;
  EXPECT_EQ(session->Refresh(lock), SessionDirectoryLock::Refreshed::kTaken);
  EXPECT_TRUE(session->held());
  EXPECT_TRUE(SessionDirectoryLock::Held(dir, /*root_takes_no_locks=*/false));
  bool held = false;
  EXPECT_FALSE(SessionDirectoryLock::TakeIdle(
                   dir, /*root_takes_no_locks=*/false, held, error)
                   .has_value());
  EXPECT_TRUE(held) << error.message();
}

// REQ-OPS-11
TEST(LauncherSessions, ARefreshTouchesTheSessionsQuietFiles) {
  ScopedTempDir root;
  const std::filesystem::path dir = root.file("1");
  std::error_code error;
  auto session = CreateDirLock(dir, error);
  ASSERT_TRUE(session.has_value()) << error.message();
  constexpr time_t kAged = 1'000'000;
  const std::vector<std::string> quiet = {
      std::string{event::session_manifest::kFileName},
      std::string{kSessionQuietFiles[1]}, std::string{kRetentionRecordFile}};
  for (const auto& name : quiet) {
    WriteTextFile(dir / name, "{}");
    const timespec times[2] = {{kAged, 0}, {kAged, 0}};
    ASSERT_EQ(::utimensat(AT_FDCWD, (dir / name).c_str(), times, 0), 0);
  }
  EXPECT_EQ(session->Refresh(), SessionDirectoryLock::Refreshed::kHeld);
  for (const auto& name : quiet) {
    struct stat status {};
    ASSERT_EQ(::stat((dir / name).c_str(), &status), 0) << name;
    EXPECT_NE(status.st_mtime, kAged) << name << " was not touched";
  }
  EXPECT_FALSE(std::filesystem::exists(dir / kSessionQuietFiles[2]));
}

// REQ-OPS-11
TEST(LauncherSessions, ExclusiveLocksHoldWhereReadOnlyDescriptorsCannot) {
  ScopedTempDir root;
  const std::filesystem::path dir = root.file("1");
  const FlockFunction lock = [](int fd, int operation) {
    if ((operation & LOCK_EX) != 0 &&
        (::fcntl(fd, F_GETFL) & O_ACCMODE) == O_RDONLY) {
      errno = EBADF;
      return -1;
    }
    return ::flock(fd, operation);
  };
  std::error_code error;
  auto session = CreateDirLock(dir, error, lock);
  ASSERT_TRUE(session.has_value()) << error.message();
  EXPECT_TRUE(session->held());
  std::filesystem::remove(session->path());
  EXPECT_EQ(session->Refresh(lock), SessionDirectoryLock::Refreshed::kRetaken);
  EXPECT_TRUE(SessionDirectoryLock::Held(dir, /*root_takes_no_locks=*/false));
  session.reset();
  bool held = false;
  EXPECT_TRUE(SessionDirectoryLock::TakeIdle(dir, /*root_takes_no_locks=*/false,
                                             held, error, lock)
                  .has_value())
      << error.message();
  EXPECT_FALSE(held);
}

// REQ-OPS-11
TEST(LauncherSessions,
     AnOwnLockThatKeepsFailingOnALockingRootRefusesTheLaunch) {
  SessionEnv env{1};
  const std::string lock_file =
      env.session_path(1) + "/" + std::string{kSessionDirectoryLockFile};
  env.options.lock_session_directory = [lock_file](int fd, int operation) {
    struct stat locked {};
    struct stat named {};
    if (::fstat(fd, &locked) == 0 && ::stat(lock_file.c_str(), &named) == 0 &&
        locked.st_ino == named.st_ino && locked.st_dev == named.st_dev) {
      errno = ENOLCK;
      return -1;
    }
    return ::flock(fd, operation);
  };
  ::testing::internal::CaptureStderr();
  const int result = Launcher{env.options}.Run();
  const std::string stderr_text = ::testing::internal::GetCapturedStderr();
  EXPECT_EQ(result, 1) << stderr_text;
  EXPECT_FALSE(std::filesystem::exists(env.session_path(1) + "/manifest.json"))
      << stderr_text;
  EXPECT_NE(stderr_text.find(env.session_path(1)), std::string::npos)
      << stderr_text;
}

// REQ-OPS-11
TEST(LauncherSessions, AnOwnLockThatFailsOnceIsTakenOnTheNextAttempt) {
  ScopedTempDir root;
  const std::filesystem::path dir = root.file("1");
  int refusals = 0;
  const FlockFunction lock = [&refusals](int fd, int operation) {
    if ((operation & LOCK_EX) != 0 && refusals == 0) {
      ++refusals;
      errno = ENOLCK;
      return -1;
    }
    return ::flock(fd, operation);
  };
  std::error_code error;
  auto session = CreateDirLock(dir, error, lock);
  ASSERT_TRUE(session.has_value()) << error.message();
  EXPECT_EQ(refusals, 1);
  EXPECT_TRUE(session->held());
  EXPECT_TRUE(SessionDirectoryLock::Held(dir, /*root_takes_no_locks=*/false));
}

// REQ-OPS-11
TEST(LauncherSessions, AOneOffLockFailureLeavesARunningSession) {
  SessionEnv env{3};
  env.SetConfig("log_max_bytes = 10000000\n");
  const auto dir = [&env](int id) { return env.session_path(id); };
  WriteSessionManifest(dir(1), 1, 1001);
  WriteDriverStationLog(dir(1), "late", 1, {false}, 4096);
  std::error_code error;
  const auto first = CreateDirLock(dir(1), error);
  ASSERT_TRUE(first.has_value() && first->held()) << error.message();
  WriteSessionManifest(dir(2), 2, 1002);
  WriteDriverStationLog(dir(2), "late", 2, {false}, 4096);
  WriteTextFile(dir(2) + "/" + std::string{kSessionDirectoryLockFile}, "");
  const auto before_first = DirectoryContents(dir(1));
  const auto before_second = DirectoryContents(dir(2));
  const auto inode = [](const std::string& path) {
    struct stat status {};
    return ::stat(path.c_str(), &status) == 0 ? status.st_ino : ino_t{0};
  };
  const ino_t first_lock =
      inode(dir(1) + "/" + std::string{kSessionDirectoryLockFile});
  const ino_t second_lock =
      inode(dir(2) + "/" + std::string{kSessionDirectoryLockFile});
  ASSERT_NE(first_lock, ino_t{0});
  ASSERT_NE(second_lock, ino_t{0});
  env.options.lock_session_directory = [first_lock, second_lock](
                                           int fd, int operation) {
    struct stat status {};
    if (::fstat(fd, &status) == 0 &&
        (status.st_ino == first_lock ||
         (status.st_ino == second_lock && (operation & LOCK_EX) != 0))) {
      errno = ENOLCK;
      return -1;
    }
    return ::flock(fd, operation);
  };
  const auto second = std::make_shared<std::optional<SessionDirectoryLock>>();
  const std::string listed = dir(2);
  env.options.available_bytes = [second, listed](const std::filesystem::path&) {
    if (!*second) {
      std::error_code failed;
      *second = CreateDirLock(listed, failed);
    }
    return std::optional<uint64_t>{kFixtureRetentionFloorBaseBytes / 2};
  };
  ::testing::internal::CaptureStderr();
  const int result = Launcher{env.options}.Run();
  const std::string stderr_text = ::testing::internal::GetCapturedStderr();
  ASSERT_EQ(result, 0) << stderr_text;
  ASSERT_TRUE(second->has_value() && (*second)->held())
      << "the injected launch could not lock " << listed;
  auto after_first = std::filesystem::exists(dir(1)) ? DirectoryContents(dir(1))
                                                     : decltype(before_first){};
  auto after_second = std::filesystem::exists(dir(2))
                          ? DirectoryContents(dir(2))
                          : decltype(before_second){};
  after_second.erase("session_class");
  EXPECT_EQ(after_first, before_first)
      << "retention removed or changed running session " << dir(1) << "\n"
      << stderr_text;
  EXPECT_EQ(after_second, before_second)
      << "retention removed or changed running session " << dir(2) << "\n"
      << stderr_text;
  second->reset();
}

// REQ-OPS-30, REQ-OPS-01, REQ-CONTRACT-42
TEST(LauncherSessions, ASubsystemNamedStudioBridgeIsAnOrdinaryNode) {
  SessionEnv env{1};
  env.SetConfig(
      "log_keep_sessions = 1\n",
      "\n[subsystems.studio_bridge]\nnode = \"//example/studio:node\"\n"
      "period_us = 5000\n");
  env.options.binary_overrides["//example/studio:node"] =
      WriteStub(env.dir, "user_studio.sh", kStubWithoutDescribe);
  env.options.describe_only = true;
  ::testing::internal::CaptureStderr();
  EXPECT_EQ(Launcher{env.options}.Run(), 1);
  const std::string refused = ::testing::internal::GetCapturedStderr();
  const std::string graph = env.graph_json();
  const auto errors = GraphErrors(graph);
  EXPECT_TRUE(std::any_of(errors.begin(), errors.end(),
                          [](const std::string& line) {
                            return line.find("studio_bridge") !=
                                   std::string::npos;
                          }))
      << graph << refused;

  env.options.session_id = 2;
  env.options.start_studio_bridge = true;
  ::testing::internal::CaptureStderr();
  EXPECT_EQ(Launcher{env.options}.Run(), 1);
  const std::string twice = ::testing::internal::GetCapturedStderr();
  EXPECT_NE(twice.find("[subsystems.studio_bridge]"), std::string::npos)
      << twice;

  const std::string invoked = env.dir.file("invoked").string();
  env.options.binary_overrides["//example/studio:node"] = WriteStub(
      env.dir, "user_studio_rec.sh",
      RecordingStub("studio_bridge", "//example/studio:node", invoked));
  const auto seeded = SeedSessionsAboveRetentionCap(env.options.output_dir);
  env.options.session_id = 3;
  env.options.describe_only = false;
  env.options.simulation = true;
  env.options.remote = "127.0.0.1";
  env.options.allow_graph_errors = true;
  ::testing::internal::CaptureStderr();
  EXPECT_EQ(Launcher{env.options}.Run(), 1);
  const std::string allowed_refused = ::testing::internal::GetCapturedStderr();
  EXPECT_NE(allowed_refused.find("[subsystems.studio_bridge]"),
            std::string::npos)
      << allowed_refused;
  EXPECT_EQ(ReadIfExists(invoked), "") << "the subsystem's binary was run";
  EXPECT_FALSE(std::filesystem::exists(env.session_path(3)));
  ExpectSeededUntouched(seeded);
}

// REQ-OPS-30
TEST(LauncherSessions, ASubsystemNamedStudioBridgeNeverRunsTheBundledBridge) {
  ScopedTempDir dir;
  LauncherOptions options;
  options.binary_overrides[std::string{kStudioBridgeName}] = WriteStub(
      dir, "bundled_bridge.sh",
      DescribingStub("studio_bridge", "//studio/bridge:studio_bridge"));
  options.start_studio_bridge = true;
  const auto specs = DiscoverNodes(
      config::ParseRobotConfigString(
          "[robot]\nname = \"bot\"\nperiod_us = 5000\n"
          "[subsystems.studio_bridge]\nnode = \"//example/studio:unbuilt\"\n"),
      options);
  const auto spec = [&](bool bridge) {
    const auto found =
        std::find_if(specs.begin(), specs.end(), [&](const NodeSpec& s) {
          return s.name == kStudioBridgeName && s.studio_bridge == bridge;
        });
    return found == specs.end() ? std::string{"(none)"} : found->binary_path;
  };
  EXPECT_EQ(spec(/*bridge=*/false), "bazel-bin/example/studio/unbuilt");
  EXPECT_EQ(spec(/*bridge=*/true),
            options.binary_overrides[std::string{kStudioBridgeName}]);
}

// REQ-SAFE-28, REQ-CONTRACT-09, REQ-CONTRACT-42
TEST(LauncherSessions, ASubsystemCannotTakeTheHardwareBridgesName) {
  for (const std::string_view table :
       {"node = \"//example/hardware_node:node\"\nperiod_us = 5000\n"
        "critical = false\n",
        "gain = 1\n"}) {
    SCOPED_TRACE(table);
    SessionEnv env{1};
    const std::string invoked = env.dir.file("invoked").string();
    env.SetConfig("log_keep_sessions = 1\n",
                  "\n[subsystems.hardware_node]\n" + std::string{table});
    env.options.binary_overrides["//example/hardware_node:node"] =
        WriteStub(env.dir, "sub_hw.sh",
                  RecordingStub("hardware_node", "//example/hardware_node:node",
                                invoked, {Sender("/hw/state")}));
    const auto seeded = SeedSessionsAboveRetentionCap(env.options.output_dir);
    env.options.simulation = true;
    env.options.remote = "127.0.0.1";
    env.options.allow_graph_errors = true;
    ::testing::internal::CaptureStderr();
    EXPECT_EQ(Launcher{env.options}.Run(), 1);
    const std::string refused = ::testing::internal::GetCapturedStderr();
    EXPECT_NE(refused.find("[subsystems.hardware_node]"), std::string::npos)
        << refused;
    EXPECT_EQ(ReadIfExists(invoked), "") << "the subsystem's binary was run";
    EXPECT_FALSE(std::filesystem::exists(env.session_path(1)));
    ExpectSeededUntouched(seeded);
  }
}

// REQ-OPS-09, REQ-OPS-14, REQ-CONTRACT-42
TEST(LauncherSessions, ASubsystemNamedSimGatewayIsAnOrdinaryNode) {
  struct Outcome {
    int status{-1};
    std::string err;
    std::string record;
    std::string launched;
    std::string manifest;
    int replay_status{-1};
    std::string replay_err;
    std::string replay_line;
    bool retention_untouched{true};
    bool session_dir_created{false};
  };
  const auto run = [](bool subsystem, bool gateway,
                      bool allow_graph_errors = false) {
    Outcome out;
    SessionEnv env{1};
    const std::string invoked = env.dir.file("invoked").string();
    env.SetConfig(
        subsystem && gateway ? "log_keep_sessions = 1\n" : "",
        subsystem ? "\n[subsystems.sim_gateway]\n"
                    "node = \"//example/sim_gateway:node\"\nperiod_us = 5000\n"
                  : "");
    std::map<std::string, std::map<std::string, std::string>> seeded;
    if (subsystem && gateway) {
      seeded = SeedSessionsAboveRetentionCap(env.options.output_dir);
    }
    env.options.binary_overrides["//example/sim_gateway:node"] = WriteStub(
        env.dir, "sub_gw.sh",
        RecordingStub("sim_gateway", "//example/sim_gateway:node", invoked));
    env.options.binary_overrides["//example/sim:gateway"] =
        WriteStub(env.dir, "own_gw.sh",
                  RecordingStub("sim_gateway", "//talOS/simulation:sim_gateway",
                                invoked));
    env.options.simulation = true;
    env.options.remote = "127.0.0.1";
    env.options.start_sim_gateway = gateway;
    env.options.allow_graph_errors = allow_graph_errors;
    ::testing::internal::CaptureStderr();
    out.status = Launcher{env.options}.Run();
    out.err = ::testing::internal::GetCapturedStderr();
    out.record = ReadIfExists(invoked);
    for (const auto& [dir, contents] : seeded) {
      if (!std::filesystem::exists(dir) || DirectoryContents(dir) != contents) {
        out.retention_untouched = false;
      }
    }
    out.session_dir_created = std::filesystem::exists(env.session_path(1));
    std::istringstream lines{out.record};
    for (std::string line; std::getline(lines, line);) {
      if (line.find("--describe") == std::string::npos) out.launched = line;
    }
    out.manifest = env.manifest_text();
    if (out.status == 0 && subsystem) {
      env.options.replay_inputs = env.out_dir;
      env.options.only = "sim_gateway";
      env.options.output_dir = env.dir.file("replay").string();
      ::testing::internal::CaptureStderr();
      out.replay_status = Launcher{env.options}.Run();
      out.replay_err = ::testing::internal::GetCapturedStderr();
      const std::string record = ReadIfExists(invoked);
      const std::string replayed =
          "sim_gateway --replay-inputs " + env.options.replay_inputs + " ";
      if (const auto at = record.find(replayed); at != std::string::npos) {
        out.replay_line = record.substr(at, record.find('\n', at) - at);
      }
    }
    return out;
  };

  const Outcome ordinary = run(true, false);
  EXPECT_EQ(ordinary.status, 0) << ordinary.err;
  EXPECT_NE(ordinary.launched.find(" --log "), std::string::npos)
      << ordinary.launched;
  EXPECT_NE(ordinary.launched.find(" --sim"), std::string::npos)
      << ordinary.launched;
  EXPECT_NE(ordinary.manifest.find("/sim_gateway.tlog\""), std::string::npos)
      << ordinary.manifest;
  EXPECT_EQ(ordinary.replay_status, 0) << ordinary.replay_err;
  EXPECT_NE(ordinary.replay_line.find(" --log "), std::string::npos)
      << "no replay run of sim_gateway:\n"
      << ordinary.replay_err;

  const Outcome own = run(false, true);
  EXPECT_EQ(own.status, 0) << own.err;
  EXPECT_EQ(own.launched.rfind("sim_gateway --config ", 0), 0u) << own.launched;
  EXPECT_EQ(own.launched.find("--log"), std::string::npos) << own.launched;
  EXPECT_EQ(own.manifest.find("sim_gateway.tlog"), std::string::npos)
      << own.manifest;

  for (const bool allow : {false, true}) {
    const Outcome both = run(true, true, allow);
    EXPECT_EQ(both.status, 1) << "allow_graph_errors=" << allow;
    EXPECT_NE(both.err.find("[subsystems.sim_gateway]"), std::string::npos)
        << both.err;
    EXPECT_EQ(both.record, "") << "a member was run or probed";
    EXPECT_TRUE(both.retention_untouched)
        << "retention pruned or altered pre-seeded sessions";
    EXPECT_FALSE(both.session_dir_created);
  }
}

}  // namespace
}  // namespace talos::launcher
