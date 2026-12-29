#include "studio/bridge/asset_cache.h"

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <sys/stat.h>
#endif

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "studio/bridge/sim_ds.h"
#include "studio/http/bounded_file.h"

namespace studio::bridge_internal {

BridgeAssetCache::~BridgeAssetCache() { Stop(); }

#ifndef _WIN32
BridgeAssetCache::FileStatKey BridgeAssetCache::StatKeyFrom(
    const struct stat& st) noexcept {
  FileStatKey key;
  key.dev = static_cast<std::uint64_t>(st.st_dev);
  key.ino = static_cast<std::uint64_t>(st.st_ino);
  key.size = static_cast<std::int64_t>(st.st_size);
#if defined(__APPLE__)
  key.mtime_sec = static_cast<std::int64_t>(st.st_mtimespec.tv_sec);
  key.mtime_nsec = static_cast<std::int64_t>(st.st_mtimespec.tv_nsec);
  key.ctime_sec = static_cast<std::int64_t>(st.st_ctimespec.tv_sec);
  key.ctime_nsec = static_cast<std::int64_t>(st.st_ctimespec.tv_nsec);
#else
  key.mtime_sec = static_cast<std::int64_t>(st.st_mtim.tv_sec);
  key.mtime_nsec = static_cast<std::int64_t>(st.st_mtim.tv_nsec);
  key.ctime_sec = static_cast<std::int64_t>(st.st_ctim.tv_sec);
  key.ctime_nsec = static_cast<std::int64_t>(st.st_ctim.tv_nsec);
#endif
  return key;
}
#endif

void BridgeAssetCache::Start(AssetCacheConfig config) {
  Stop();

  config_ = std::move(config);
  has_manifest_path_ = !config_.manifest_path.empty();
  manifest_.stat_key.reset();
  field_glb_.stat_key.reset();
  robot_glb_.stat_key.reset();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    manifest_.snapshot = AssetSnapshot{};
    manifest_.read_count = 0;
    field_glb_.snapshot = AssetSnapshot{};
    field_glb_.read_count = 0;
    robot_glb_.snapshot = AssetSnapshot{};
    robot_glb_.read_count = 0;
    stop_ = false;
    manifest_refresh_requested_ = false;
    full_refresh_requested_ = false;
    manifest_waiters_.clear();
    full_refresh_waiters_.clear();
  }

  if (config_.manifest_path.empty() && config_.field_glb_path.empty() &&
      config_.robot_glb_path.empty()) {
    return;
  }

  // Preload synchronously before the uWS loop begins serving so the first
  // request after startup sees populated snapshots immediately.
  RefreshManifest(/*force=*/true);
  RefreshGlb(field_glb_, config_.field_glb_path, config_.max_glb_bytes,
             /*force=*/true);
  RefreshGlb(robot_glb_, config_.robot_glb_path, config_.max_glb_bytes,
             /*force=*/true);

  {
    std::lock_guard<std::mutex> lock(mutex_);
    running_ = true;
  }
  worker_ = std::thread([this]() { WorkerLoop(); });
}

void BridgeAssetCache::Stop() {
  std::vector<std::function<void(AssetSnapshot)>> dropped_manifest_waiters;
  std::vector<std::function<void()>> dropped_full_waiters;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stop_ = true;
    running_ = false;
    manifest_refresh_requested_ = false;
    full_refresh_requested_ = false;
    dropped_manifest_waiters.swap(manifest_waiters_);
    dropped_full_waiters.swap(full_refresh_waiters_);
  }
  cv_.notify_all();
  if (worker_.joinable()) {
    worker_.join();
  }
}

bool BridgeAssetCache::HasManifestPath() const noexcept {
  return has_manifest_path_;
}

bool BridgeAssetCache::WorkerRunning() const noexcept {
  std::lock_guard<std::mutex> lock(mutex_);
  return running_;
}

AssetSnapshot BridgeAssetCache::ManifestSnapshot() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return manifest_.snapshot;
}

AssetSnapshot BridgeAssetCache::FieldGlbSnapshot() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return field_glb_.snapshot;
}

AssetSnapshot BridgeAssetCache::RobotGlbSnapshot() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return robot_glb_.snapshot;
}

bool BridgeAssetCache::FieldGlbAvailable() const {
  return FieldGlbSnapshot().ok();
}

bool BridgeAssetCache::RobotGlbAvailable() const {
  return RobotGlbSnapshot().ok();
}

bool BridgeAssetCache::RequestManifestRefresh(
    std::function<void(AssetSnapshot)> on_complete) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (stop_ || !running_ || !has_manifest_path_ ||
        manifest_waiters_.size() >= kMaxPendingManifestWaiters) {
      return false;
    }
    manifest_waiters_.push_back(std::move(on_complete));
    manifest_refresh_requested_ = true;
  }
  cv_.notify_one();
  return true;
}

bool BridgeAssetCache::RequestFullRefresh(std::function<void()> on_complete) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (stop_ || !running_ ||
        full_refresh_waiters_.size() >= kMaxPendingManifestWaiters) {
      return false;
    }
    full_refresh_waiters_.push_back(std::move(on_complete));
    full_refresh_requested_ = true;
  }
  cv_.notify_one();
  return true;
}

std::uint64_t BridgeAssetCache::manifest_reads() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return manifest_.read_count;
}

std::uint64_t BridgeAssetCache::field_glb_reads() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return field_glb_.read_count;
}

std::uint64_t BridgeAssetCache::robot_glb_reads() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return robot_glb_.read_count;
}

void BridgeAssetCache::RefreshManifest(bool force) {
  if (config_.manifest_path.empty()) return;

  FileStatKey key{};
#ifdef _WIN32
  const std::filesystem::path p{config_.manifest_path};
  HANDLE h = ::CreateFileW(
      p.c_str(), FILE_READ_ATTRIBUTES,
      FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE, nullptr,
      OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL | FILE_FLAG_OPEN_REPARSE_POINT,
      nullptr);
  BY_HANDLE_FILE_INFORMATION info{};
  const bool ok = h != INVALID_HANDLE_VALUE &&
                  ::GetFileInformationByHandle(h, &info) &&
                  (info.dwFileAttributes & FILE_ATTRIBUTE_REPARSE_POINT) == 0;
  if (h != INVALID_HANDLE_VALUE) ::CloseHandle(h);
  if (!ok) {
    manifest_.stat_key.reset();
    std::lock_guard<std::mutex> lock(mutex_);
    manifest_.snapshot = AssetSnapshot{};
    return;
  }
  key.dev = info.dwVolumeSerialNumber;
  key.ino = (static_cast<std::uint64_t>(info.nFileIndexHigh) << 32) |
            static_cast<std::uint64_t>(info.nFileIndexLow);
  key.size = static_cast<std::int64_t>(
      (static_cast<std::uint64_t>(info.nFileSizeHigh) << 32) |
      static_cast<std::uint64_t>(info.nFileSizeLow));
  key.mtime_sec =
      static_cast<std::int64_t>(info.ftLastWriteTime.dwHighDateTime);
  key.mtime_nsec =
      static_cast<std::int64_t>(info.ftLastWriteTime.dwLowDateTime);
  key.ctime_sec = static_cast<std::int64_t>(info.ftCreationTime.dwHighDateTime);
  key.ctime_nsec = static_cast<std::int64_t>(info.ftCreationTime.dwLowDateTime);
#else
  // lstat() (no symlink follow) matches ReadBoundedFile's default O_NOFOLLOW.
  struct stat st {};
  if (::lstat(config_.manifest_path.c_str(), &st) != 0) {
    manifest_.stat_key.reset();
    std::lock_guard<std::mutex> lock(mutex_);
    manifest_.snapshot = AssetSnapshot{};
    return;
  }
  key = StatKeyFrom(st);
#endif
  if (!force && manifest_.stat_key.has_value() && *manifest_.stat_key == key) {
    return;
  }

  studio::http::BoundedFileResult read = studio::http::ReadBoundedFile(
      config_.manifest_path, config_.max_manifest_bytes);
  AssetSnapshot next;
  next.status = read.status;
  if (read.status == studio::http::BoundedFileStatus::kOk) {
    next.body = std::make_shared<const std::string>(std::move(read.body));
  }
  manifest_.stat_key = key;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    manifest_.snapshot = std::move(next);
    ++manifest_.read_count;
  }
}

void BridgeAssetCache::RefreshGlb(Entry& entry, const std::string& path,
                                  std::uintmax_t max_bytes, bool force) {
  if (path.empty()) return;

  FileStatKey key{};
#ifdef _WIN32
  const std::filesystem::path p{path};
  HANDLE h =
      ::CreateFileW(p.c_str(), FILE_READ_ATTRIBUTES,
                    FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE,
                    nullptr, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr);
  BY_HANDLE_FILE_INFORMATION info{};
  const bool ok =
      h != INVALID_HANDLE_VALUE && ::GetFileInformationByHandle(h, &info);
  if (h != INVALID_HANDLE_VALUE) ::CloseHandle(h);
  if (!ok) {
    entry.stat_key.reset();
    std::lock_guard<std::mutex> lock(mutex_);
    entry.snapshot = AssetSnapshot{};
    return;
  }
  key.dev = info.dwVolumeSerialNumber;
  key.ino = (static_cast<std::uint64_t>(info.nFileIndexHigh) << 32) |
            static_cast<std::uint64_t>(info.nFileIndexLow);
  key.size = static_cast<std::int64_t>(
      (static_cast<std::uint64_t>(info.nFileSizeHigh) << 32) |
      static_cast<std::uint64_t>(info.nFileSizeLow));
  key.mtime_sec =
      static_cast<std::int64_t>(info.ftLastWriteTime.dwHighDateTime);
  key.mtime_nsec =
      static_cast<std::int64_t>(info.ftLastWriteTime.dwLowDateTime);
  key.ctime_sec = static_cast<std::int64_t>(info.ftCreationTime.dwHighDateTime);
  key.ctime_nsec = static_cast<std::int64_t>(info.ftCreationTime.dwLowDateTime);
#else
  // stat() follows symlinks, matching ReadFieldGlb's Bazel runfiles behavior.
  struct stat st {};
  if (::stat(path.c_str(), &st) != 0) {
    entry.stat_key.reset();
    std::lock_guard<std::mutex> lock(mutex_);
    entry.snapshot = AssetSnapshot{};
    return;
  }
  key = StatKeyFrom(st);
#endif
  if (!force && entry.stat_key.has_value() && *entry.stat_key == key) {
    return;
  }

  FieldGlbResult read = ReadFieldGlb(path, max_bytes);
  AssetSnapshot next;
  next.status = read.status;
  if (read.status == studio::http::BoundedFileStatus::kOk) {
    next.body = std::make_shared<const std::string>(std::move(read.body));
  }
  entry.stat_key = key;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    entry.snapshot = std::move(next);
    ++entry.read_count;
  }
}

void BridgeAssetCache::WorkerLoop() {
  const auto interval = std::chrono::milliseconds(
      std::max<std::int64_t>(1, config_.refresh_interval_ms));
  auto next_periodic = std::chrono::steady_clock::now() + interval;

  for (;;) {
    std::vector<std::function<void(AssetSnapshot)>> waiters;
    std::vector<std::function<void()>> full_waiters;
    bool force_manifest = false;
    bool run_full_refresh = false;
    bool periodic_due = false;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      cv_.wait_until(lock, next_periodic, [this]() {
        return stop_ || manifest_refresh_requested_ || full_refresh_requested_;
      });
      if (stop_) return;
      force_manifest = std::exchange(manifest_refresh_requested_, false);
      run_full_refresh = std::exchange(full_refresh_requested_, false);
      waiters.swap(manifest_waiters_);
      full_waiters.swap(full_refresh_waiters_);
      periodic_due = std::chrono::steady_clock::now() >= next_periodic;
    }

    // All stat/lstat/open/read I/O runs strictly outside mutex_.
    if (force_manifest || run_full_refresh || periodic_due) {
      RefreshManifest(/*force=*/force_manifest);
    }
    if (!waiters.empty()) {
      AssetSnapshot latest;
      bool stopping = false;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        stopping = stop_;
        latest = manifest_.snapshot;
      }
      if (!stopping) {
        for (auto& callback : waiters) {
          if (callback) callback(latest);
        }
      }
    }
    if (run_full_refresh || periodic_due) {
      RefreshGlb(field_glb_, config_.field_glb_path, config_.max_glb_bytes,
                 /*force=*/false);
      RefreshGlb(robot_glb_, config_.robot_glb_path, config_.max_glb_bytes,
                 /*force=*/false);
      if (periodic_due) {
        next_periodic = std::chrono::steady_clock::now() + interval;
      }
    }
    if (!full_waiters.empty()) {
      bool stopping = false;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        stopping = stop_;
      }
      if (!stopping) {
        for (auto& callback : full_waiters) {
          if (callback) callback();
        }
      }
    }
  }
}

}  // namespace studio::bridge_internal
