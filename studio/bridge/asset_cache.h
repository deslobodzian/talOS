#pragma once

// Off-loop disk-asset cache for studio_bridge (/manifest.json, /field.glb,
// /robot.glb) (REQ-OPS-34, REQ-DEV-42, REQ-SAFE-35).
//
// Preloads immutable std::shared_ptr<const std::string> buffers before the uWS
// event loop begins serving and refreshes them on a single joined background
// helper thread only when stat()/lstat() metadata changes (or on demand for
// /manifest.json). Never holds a mutex across disk I/O and never performs
// blocking disk reads on the uWS thread.

#ifndef _WIN32
#include <sys/stat.h>
#include <sys/types.h>
#endif

#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include "studio/http/bounded_file.h"

namespace studio::bridge_internal {

inline constexpr std::int64_t kDefaultAssetRefreshIntervalMs = 250;
inline constexpr std::size_t kMaxPendingManifestWaiters = 64;
inline constexpr std::uintmax_t kDefaultCachedManifestMaxBytes =
    std::uintmax_t{1024} * 1024;
inline constexpr std::uintmax_t kDefaultCachedGlbMaxBytes = std::uintmax_t{32}
                                                            << 20;

struct AssetSnapshot {
  studio::http::BoundedFileStatus status{
      studio::http::BoundedFileStatus::kNotFound};
  std::shared_ptr<const std::string> body;

  bool ok() const noexcept {
    return status == studio::http::BoundedFileStatus::kOk;
  }

  std::string_view view() const noexcept {
    return body ? std::string_view{*body} : std::string_view{};
  }
};

struct AssetCacheConfig {
  std::string manifest_path;
  std::string field_glb_path;
  std::string robot_glb_path;
  std::uintmax_t max_manifest_bytes{kDefaultCachedManifestMaxBytes};
  std::uintmax_t max_glb_bytes{kDefaultCachedGlbMaxBytes};
  std::int64_t refresh_interval_ms{kDefaultAssetRefreshIntervalMs};
};

class BridgeAssetCache {
 public:
  BridgeAssetCache() = default;
  BridgeAssetCache(const BridgeAssetCache&) = delete;
  BridgeAssetCache& operator=(const BridgeAssetCache&) = delete;
  ~BridgeAssetCache();

  // Preloads any configured files and starts the background helper thread when
  // at least one path is non-empty. Safe to call repeatedly; stops any prior
  // helper thread first.
  void Start(AssetCacheConfig config);

  // Signals the helper thread to exit, drops any uncompleted on-demand waiters
  // without invoking them, and joins the helper thread. Idempotent.
  void Stop();

  bool HasManifestPath() const noexcept;
  bool WorkerRunning() const noexcept;

  // Non-blocking snapshot accessors for the uWS loop thread (no disk I/O).
  AssetSnapshot ManifestSnapshot() const;
  AssetSnapshot FieldGlbSnapshot() const;
  AssetSnapshot RobotGlbSnapshot() const;
  bool FieldGlbAvailable() const;
  bool RobotGlbAvailable() const;

  // Queues an off-loop forced manifest reload and invokes `on_complete` from
  // the helper thread (outside any mutex) with the freshly loaded snapshot.
  // Returns false when no manifest path is configured, the cache is stopped, or
  // the pending waiter cap is reached (caller serves ManifestSnapshot()).
  bool RequestManifestRefresh(std::function<void(AssetSnapshot)> on_complete);

  // Queues an off-loop stat-checked refresh pass across all configured assets
  // (manifest, field GLB, robot GLB) and invokes `on_complete` from the helper
  // thread once finished. Returns false when no worker is running or stopped.
  bool RequestFullRefresh(std::function<void()> on_complete);

  // Diagnostic counters (for unit tests verifying stat-based skip behavior).
  std::uint64_t manifest_reads() const;
  std::uint64_t field_glb_reads() const;
  std::uint64_t robot_glb_reads() const;

 private:
  struct FileStatKey {
    std::uint64_t dev{0};
    std::uint64_t ino{0};
    std::int64_t size{0};
    std::int64_t mtime_sec{0};
    std::int64_t mtime_nsec{0};
    std::int64_t ctime_sec{0};
    std::int64_t ctime_nsec{0};

    bool operator==(const FileStatKey&) const = default;
  };

  struct Entry {
    // Protected by mutex_.
    AssetSnapshot snapshot;
    std::uint64_t read_count{0};
    // Accessed exclusively by Start() (before worker launch) and WorkerLoop().
    std::optional<FileStatKey> stat_key;
  };

#ifndef _WIN32
  static FileStatKey StatKeyFrom(const struct stat& st) noexcept;
#endif

  void RefreshManifest(bool force);
  void RefreshGlb(Entry& entry, const std::string& path,
                  std::uintmax_t max_bytes, bool force);
  void WorkerLoop();

  AssetCacheConfig config_;
  bool has_manifest_path_{false};

  mutable std::mutex mutex_;
  std::condition_variable cv_;
  bool running_{false};
  bool stop_{false};
  bool manifest_refresh_requested_{false};
  bool full_refresh_requested_{false};
  std::vector<std::function<void(AssetSnapshot)>> manifest_waiters_;
  std::vector<std::function<void()>> full_refresh_waiters_;

  Entry manifest_;
  Entry field_glb_;
  Entry robot_glb_;
  std::thread worker_;
};

}  // namespace studio::bridge_internal
