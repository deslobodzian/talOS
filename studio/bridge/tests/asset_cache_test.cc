// Hermetic unit tests for BridgeAssetCache (off-loop manifest/GLB preload,
// stat-gated refresh, on-demand manifest reload, security bounds, and clean
// shutdown) and ShouldReopenRegistry (Linux inode-pinned and macOS zero-inode
// churn-free replacement detection).

#include "studio/bridge/asset_cache.h"

#include <gtest/gtest.h>

#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <future>
#include <memory>
#include <string>
#include <string_view>

#include "studio/bridge/registry_sync.h"
#include "studio/http/bounded_file.h"

namespace studio::bridge_internal {
namespace {

namespace fs = std::filesystem;

constexpr std::uintmax_t kTestMaxManifestBytes = 128;
constexpr std::uintmax_t kTestMaxGlbBytes = 128;
constexpr std::int64_t kLongRefreshIntervalMs = 60'000;
constexpr std::int64_t kStepNs = 250'000'000;
constexpr off_t kRegistrySizeBytes = 356'416;

struct TempDir {
  fs::path path;

  explicit TempDir(std::string_view suffix) {
    const auto* info = ::testing::UnitTest::GetInstance()->current_test_info();
    const char* tmpdir = std::getenv("TEST_TMPDIR");
    fs::path base = (tmpdir != nullptr && *tmpdir != '\0')
                        ? fs::path{tmpdir}
                        : fs::temp_directory_path();
    path = base / (std::string{"asset_cache_test_"} +
                   (info != nullptr ? info->name() : "case") + "_" +
                   std::string{suffix});
    std::error_code ec;
    fs::remove_all(path, ec);
    fs::create_directories(path);
  }

  ~TempDir() {
    std::error_code ec;
    fs::remove_all(path, ec);
  }
};

void WriteBinaryFile(const fs::path& path, std::string_view bytes) {
  fs::create_directories(path.parent_path());
  std::ofstream out(path, std::ios::binary | std::ios::trunc);
  ASSERT_TRUE(out.is_open()) << path;
  out.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
  ASSERT_TRUE(out.good()) << path;
}

std::string MakeGlbBytes(std::size_t pad_bytes, char fill = 'A') {
  std::string data = "glTF";
  data.append("\x02\x00\x00\x00\x14\x00\x00\x00", 8);
  data.append(8 + pad_bytes, fill);
  return data;
}

void RunFullRefreshSync(BridgeAssetCache& cache) {
  std::promise<void> done;
  std::future<void> future = done.get_future();
  ASSERT_TRUE(cache.RequestFullRefresh([&done]() { done.set_value(); }));
  future.get();
}

AssetSnapshot RunManifestRefreshSync(BridgeAssetCache& cache) {
  std::promise<AssetSnapshot> done;
  std::future<AssetSnapshot> future = done.get_future();
  EXPECT_TRUE(cache.RequestManifestRefresh(
      [&done](AssetSnapshot snap) { done.set_value(std::move(snap)); }));
  return future.get();
}

// REQ-OPS-34, REQ-SAFE-35: Empty configuration starts no background thread and
// reports all assets unavailable.
TEST(BridgeAssetCacheTest, EmptyConfigStartsNoWorkerAndReportsNotFound) {
  BridgeAssetCache cache;
  cache.Start({});
  EXPECT_FALSE(cache.HasManifestPath());
  EXPECT_FALSE(cache.WorkerRunning());
  EXPECT_EQ(cache.ManifestSnapshot().status,
            studio::http::BoundedFileStatus::kNotFound);
  EXPECT_FALSE(cache.FieldGlbAvailable());
  EXPECT_FALSE(cache.RobotGlbAvailable());
  EXPECT_FALSE(cache.RequestManifestRefresh([](const AssetSnapshot&) {}));
  EXPECT_FALSE(cache.RequestFullRefresh([]() {}));
  cache.Stop();
}

// REQ-OPS-34, REQ-DEV-42, REQ-SAFE-35: Preloads manifest and symlinked GLBs,
// skips redundant reads when stat() metadata is unchanged, swaps immutable
// shared_ptr snapshots on change, and honors forced on-demand manifest reloads
// even on same-size in-place overwrites.
TEST(BridgeAssetCacheTest,
     PreloadsSkipsUnchangedStatSwapsImmutableSnapshotsAndForcesManifestReload) {
  TempDir dir("preload");
  const fs::path manifest = dir.path / "manifest.json";
  const fs::path real_field = dir.path / "real_field.glb";
  const fs::path link_field = dir.path / "field_link.glb";
  const fs::path real_robot = dir.path / "real_robot.glb";

  const std::string manifest_v1 = R"({"restart_count":0})";
  const std::string manifest_v2 = R"({"restart_count":1})";
  const std::string field_v1 = MakeGlbBytes(8, 'F');
  const std::string field_v2 = MakeGlbBytes(16, 'G');
  const std::string robot_v1 = MakeGlbBytes(4, 'R');

  WriteBinaryFile(manifest, manifest_v1);
  WriteBinaryFile(real_field, field_v1);
  fs::create_symlink(real_field, link_field);
  WriteBinaryFile(real_robot, robot_v1);

  BridgeAssetCache cache;
  cache.Start({
      .manifest_path = manifest.string(),
      .field_glb_path = link_field.string(),
      .robot_glb_path = real_robot.string(),
      .max_manifest_bytes = kTestMaxManifestBytes,
      .max_glb_bytes = kTestMaxGlbBytes,
      .refresh_interval_ms = kLongRefreshIntervalMs,
  });

  EXPECT_TRUE(cache.HasManifestPath());
  EXPECT_TRUE(cache.WorkerRunning());
  EXPECT_EQ(cache.manifest_reads(), 1u);
  EXPECT_EQ(cache.field_glb_reads(), 1u);
  EXPECT_EQ(cache.robot_glb_reads(), 1u);

  const AssetSnapshot old_field_snap = cache.FieldGlbSnapshot();
  ASSERT_TRUE(old_field_snap.ok());
  EXPECT_EQ(old_field_snap.view(), field_v1);
  EXPECT_TRUE(cache.FieldGlbAvailable());
  EXPECT_TRUE(cache.RobotGlbAvailable());
  EXPECT_EQ(cache.RobotGlbSnapshot().view(), robot_v1);
  EXPECT_EQ(cache.ManifestSnapshot().view(), manifest_v1);

  // Full refresh with no file changes performs ZERO disk reads.
  RunFullRefreshSync(cache);
  EXPECT_EQ(cache.manifest_reads(), 1u);
  EXPECT_EQ(cache.field_glb_reads(), 1u);
  EXPECT_EQ(cache.robot_glb_reads(), 1u);

  // Replace field GLB with a different size: stat() changes -> reload swaps
  // snapshot while the previously held shared_ptr stays immutable.
  WriteBinaryFile(real_field, field_v2);
  RunFullRefreshSync(cache);
  EXPECT_EQ(cache.field_glb_reads(), 2u);
  EXPECT_EQ(cache.robot_glb_reads(), 1u);
  EXPECT_EQ(cache.FieldGlbSnapshot().view(), field_v2);
  EXPECT_EQ(old_field_snap.view(), field_v1);

  // Same-size in-place manifest write: forced on-demand reload observes the
  // updated bytes immediately without relying on filesystem mtime granularity.
  ASSERT_EQ(manifest_v1.size(), manifest_v2.size());
  WriteBinaryFile(manifest, manifest_v2);
  const AssetSnapshot refreshed = RunManifestRefreshSync(cache);
  ASSERT_TRUE(refreshed.ok());
  EXPECT_EQ(refreshed.view(), manifest_v2);
  EXPECT_EQ(cache.ManifestSnapshot().view(), manifest_v2);
  EXPECT_GE(cache.manifest_reads(), 2u);

  cache.Stop();
  EXPECT_FALSE(cache.WorkerRunning());
}

// REQ-DEV-42, REQ-SAFE-35: Enforces bounded-size 413 reporting, glTF magic
// checks, and O_NOFOLLOW confinement on manifest symlinks.
TEST(BridgeAssetCacheTest, EnforcesSizeCapsGlbMagicAndManifestNoFollow) {
  TempDir dir("bounds");
  const fs::path real_manifest = dir.path / "real_manifest.json";
  const fs::path link_manifest = dir.path / "link_manifest.json";
  const fs::path over_field = dir.path / "over_field.glb";
  const fs::path bad_robot = dir.path / "bad_robot.glb";

  WriteBinaryFile(real_manifest, R"({"ok":true})");
  fs::create_symlink(real_manifest, link_manifest);
  WriteBinaryFile(over_field, MakeGlbBytes(kTestMaxGlbBytes));
  WriteBinaryFile(bad_robot, "NOT_A_GLB_FILE_123456");

  BridgeAssetCache cache;
  cache.Start({
      .manifest_path = link_manifest.string(),
      .field_glb_path = over_field.string(),
      .robot_glb_path = bad_robot.string(),
      .max_manifest_bytes = kTestMaxManifestBytes,
      .max_glb_bytes = kTestMaxGlbBytes,
      .refresh_interval_ms = kLongRefreshIntervalMs,
  });

  // Manifest symlink is refused by O_NOFOLLOW.
  EXPECT_EQ(cache.ManifestSnapshot().status,
            studio::http::BoundedFileStatus::kNotFound);
  // Oversized GLB reports kTooLarge (HTTP 413) and unavailable in capabilities.
  EXPECT_EQ(cache.FieldGlbSnapshot().status,
            studio::http::BoundedFileStatus::kTooLarge);
  EXPECT_FALSE(cache.FieldGlbAvailable());
  // Bad GLB magic reports kNotFound (HTTP 404).
  EXPECT_EQ(cache.RobotGlbSnapshot().status,
            studio::http::BoundedFileStatus::kNotFound);
  EXPECT_FALSE(cache.RobotGlbAvailable());

  // Oversized manifest also reports kTooLarge cleanly.
  fs::remove(link_manifest);
  WriteBinaryFile(link_manifest, std::string(kTestMaxManifestBytes + 1, 'x'));
  const AssetSnapshot oversized = RunManifestRefreshSync(cache);
  EXPECT_EQ(oversized.status, studio::http::BoundedFileStatus::kTooLarge);

  cache.Stop();
}

// REQ-OPS-30: Linux (st_dev/st_ino != 0) keeps the mapping pinned while the
// inode matches and reopens immediately whenever (st_dev, st_ino) changes.
TEST(RegistrySyncTest, LinuxUsesInodeIdentityWithoutChurn) {
  RegistrySyncState state;
  state.identity = RegistryIdentity{.dev = 17, .ino = 42};
  state.mapped_size_bytes = kRegistrySizeBytes;

  RegistrySyncProbe same{
      .has_mapping = true,
      .observed_identity = {.dev = 17, .ino = 42},
      .observed_size_bytes = kRegistrySizeBytes,
      .now_ns = kStepNs,
  };
  EXPECT_FALSE(ShouldReopenRegistry(state, same));

  RegistrySyncProbe replaced = same;
  replaced.observed_identity.ino = 43;
  EXPECT_TRUE(ShouldReopenRegistry(state, replaced));

  RegistrySyncProbe unmapped = same;
  unmapped.has_mapping = false;
  EXPECT_TRUE(ShouldReopenRegistry(state, unmapped));
}

// REQ-OPS-30: On macOS (st_dev == 0, st_ino == 0), sync_registry() keeps an
// active mapping pinned with zero 4 Hz munmap/mmap churn, reopens immediately
// when live nodes drop (session switch / unlink+replace) or layout/size
// changes, and throttles empty-segment reprobes to kZeroInodeEmptyReprobeNs.
TEST(RegistrySyncTest, MacOsZeroInodeAvoids4HzChurnAndDetectsReplacement) {
  RegistrySyncState state;
  state.mapped_size_bytes = kRegistrySizeBytes;
  state.had_live_nodes = true;
  state.reprobe_due_ns = kZeroInodeEmptyReprobeNs;

  // Active session at 4 Hz for multiple seconds: zero remaps.
  for (int tick = 1; tick <= 20; ++tick) {
    RegistrySyncProbe probe{
        .has_mapping = true,
        .observed_identity = {.dev = 0, .ino = 0},
        .observed_size_bytes = kRegistrySizeBytes,
        .mapped_layout_valid = true,
        .mapped_has_live_nodes = true,
        .now_ns = tick * kStepNs,
    };
    EXPECT_FALSE(ShouldReopenRegistry(state, probe)) << "tick " << tick;
  }

  // Immediate unlink+replace after previous session's nodes exit: live nodes
  // drop to zero -> reopen immediately on the very next refresh.
  RegistrySyncProbe dropped{
      .has_mapping = true,
      .observed_identity = {.dev = 0, .ino = 0},
      .observed_size_bytes = kRegistrySizeBytes,
      .mapped_layout_valid = true,
      .mapped_has_live_nodes = false,
      .now_ns = kStepNs,
  };
  EXPECT_TRUE(ShouldReopenRegistry(state, dropped));

  // Size change or invalid layout also forces immediate reopen.
  RegistrySyncProbe resized = dropped;
  resized.mapped_has_live_nodes = true;
  resized.observed_size_bytes = kRegistrySizeBytes + 4096;
  EXPECT_TRUE(ShouldReopenRegistry(state, resized));

  RegistrySyncProbe invalid_layout = dropped;
  invalid_layout.mapped_has_live_nodes = true;
  invalid_layout.mapped_layout_valid = false;
  EXPECT_TRUE(ShouldReopenRegistry(state, invalid_layout));

  // Empty registry (had_live_nodes == false) does not churn at 4 Hz; it only
  // reprobes once now_ns reaches reprobe_due_ns.
  state.had_live_nodes = false;
  state.reprobe_due_ns = kZeroInodeEmptyReprobeNs;
  RegistrySyncProbe empty_before{
      .has_mapping = true,
      .observed_identity = {.dev = 0, .ino = 0},
      .observed_size_bytes = kRegistrySizeBytes,
      .mapped_layout_valid = true,
      .mapped_has_live_nodes = false,
      .now_ns = kZeroInodeEmptyReprobeNs - 1,
  };
  EXPECT_FALSE(ShouldReopenRegistry(state, empty_before));

  RegistrySyncProbe empty_due = empty_before;
  empty_due.now_ns = kZeroInodeEmptyReprobeNs;
  EXPECT_TRUE(ShouldReopenRegistry(state, empty_due));
}

}  // namespace
}  // namespace studio::bridge_internal
