#include "talOS/launcher/session_retention.h"

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <fcntl.h>
#include <sys/stat.h>
#include <sys/statvfs.h>
#include <unistd.h>
#endif

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <exception>
#include <limits>
#include <map>
#include <span>
#include <sstream>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

#include "talOS/driver_station/driver_station.h"
#include "talOS/events/context.h"
#include "talOS/events/log/format.h"
#include "talOS/events/log/log_reader.h"
#include "talOS/events/manifest.h"
#include "talOS/events/session_manifest.h"
#include "talOS/hardware/packet.h"
#include "talOS/launcher/hardware_record.h"
#include "talOS/protocol/types.h"

namespace talos::launcher {
namespace {

namespace fs = std::filesystem;
namespace tlog = event::log;

constexpr std::size_t kMaxClassFileBytes = 256;

std::string ReadSmallFile(const fs::path& path) {
#ifdef _WIN32
  HANDLE handle = ::CreateFileW(
      path.c_str(), GENERIC_READ,
      FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE, nullptr,
      OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL | FILE_FLAG_OPEN_REPARSE_POINT,
      nullptr);
  if (handle == INVALID_HANDLE_VALUE) return {};
  if (::GetFileType(handle) != FILE_TYPE_DISK) {
    ::CloseHandle(handle);
    return {};
  }
  BY_HANDLE_FILE_INFORMATION info{};
  if (!::GetFileInformationByHandle(handle, &info) ||
      (info.dwFileAttributes &
       (FILE_ATTRIBUTE_DIRECTORY | FILE_ATTRIBUTE_REPARSE_POINT)) != 0) {
    ::CloseHandle(handle);
    return {};
  }
  std::string content(kMaxClassFileBytes, '\0');
  std::size_t total = 0;
  while (total < kMaxClassFileBytes) {
    DWORD got = 0;
    if (!::ReadFile(handle, content.data() + total,
                    static_cast<DWORD>(kMaxClassFileBytes - total), &got,
                    nullptr)) {
      ::CloseHandle(handle);
      return {};
    }
    if (got == 0) break;
    total += static_cast<std::size_t>(got);
  }
  ::CloseHandle(handle);
  content.resize(total);
  return content;
#else
  int fd = -1;
  do {
    fd = ::open(path.c_str(), O_RDONLY | O_NONBLOCK | O_NOFOLLOW | O_CLOEXEC);
  } while (fd < 0 && errno == EINTR);
  if (fd < 0) return {};
  struct stat st {};
  if (::fstat(fd, &st) != 0 || !S_ISREG(st.st_mode)) {
    ::close(fd);
    return {};
  }
  std::string content(kMaxClassFileBytes, '\0');
  std::size_t total = 0;
  while (total < kMaxClassFileBytes) {
    const ssize_t n =
        ::read(fd, content.data() + total, kMaxClassFileBytes - total);
    if (n > 0) {
      total += static_cast<std::size_t>(n);
      continue;
    }
    if (n == 0) break;
    if (errno == EINTR) continue;
    ::close(fd);
    return {};
  }
  ::close(fd);
  content.resize(total);
  return content;
#endif
}

// Atomically replaces `cache` with `content` without following symlinks or
// blocking on FIFOs. Uses a per-process/per-call temporary path so concurrent
// writers never unlink or rename one another's in-flight file. Best-effort:
// any failure leaves `cache` as it was and costs a rescan at the next launch.
void WriteCacheAtomically(const fs::path& cache, std::string_view content) {
  static std::atomic<std::uint64_t> sequence{0};
  const std::uint64_t seq = sequence.fetch_add(1, std::memory_order_relaxed);
#ifdef _WIN32
  const fs::path temporary{cache.string() + ".tmp." +
                           std::to_string(::GetCurrentProcessId()) + "." +
                           std::to_string(seq)};
  ::DeleteFileW(temporary.c_str());
  HANDLE handle = ::CreateFileW(
      temporary.c_str(), GENERIC_WRITE, 0, nullptr, CREATE_NEW,
      FILE_ATTRIBUTE_NORMAL | FILE_FLAG_OPEN_REPARSE_POINT, nullptr);
  if (handle == INVALID_HANDLE_VALUE) return;
  std::size_t written = 0;
  bool ok = true;
  while (written < content.size()) {
    DWORD wrote = 0;
    if (!::WriteFile(handle, content.data() + written,
                     static_cast<DWORD>(content.size() - written), &wrote,
                     nullptr) ||
        wrote == 0) {
      ok = false;
      break;
    }
    written += static_cast<std::size_t>(wrote);
  }
  if (!::CloseHandle(handle)) ok = false;
  if (!ok || !::MoveFileExW(temporary.c_str(), cache.c_str(),
                            MOVEFILE_REPLACE_EXISTING)) {
    ::DeleteFileW(temporary.c_str());
  }
#else
  const std::string temporary = cache.string() + ".tmp." +
                                std::to_string(::getpid()) + "." +
                                std::to_string(seq);
  if (::unlink(temporary.c_str()) != 0 && errno != ENOENT) return;
  int fd = -1;
  do {
    fd = ::open(temporary.c_str(),
                O_WRONLY | O_CREAT | O_EXCL | O_NOFOLLOW | O_CLOEXEC, 0644);
  } while (fd < 0 && errno == EINTR);
  if (fd < 0) return;

  std::size_t written = 0;
  bool ok = true;
  while (written < content.size()) {
    const ssize_t n =
        ::write(fd, content.data() + written, content.size() - written);
    if (n > 0) {
      written += static_cast<std::size_t>(n);
      continue;
    }
    if (n < 0 && errno == EINTR) continue;
    ok = false;
    break;
  }
  if (::close(fd) != 0) ok = false;
  if (!ok || std::rename(temporary.c_str(), cache.c_str()) != 0) {
    ::unlink(temporary.c_str());
  }
#endif
}

// Reads `<dir>/manifest.json`: nullopt when absent or unreadable, empty Fields
// when present but malformed JSON.
std::optional<event::session_manifest::Fields> ReadManifest(
    const fs::path& dir) {
  std::error_code error;
  if (!fs::is_regular_file(dir / event::session_manifest::kFileName, error)) {
    return std::nullopt;
  }
  const std::optional<std::string> text =
      event::session_manifest::ReadText(dir);
  if (!text) return std::nullopt;
  try {
    return event::session_manifest::Parse(*text);
  } catch (const event::session_manifest::ManifestError&) {
    return event::session_manifest::Fields{};
  }
}

// What this build can read: an `other` or `unknown` verdict holds until it
// changes. The hardware protocol is in it because the Driver Station codec
// changes with it whatever its sizes do.
std::string ReaderIdentity() {
  return "log" + std::to_string(tlog::FORMAT_VERSION) + ".packet" +
         std::to_string(sizeof(hardware::Packet)) + ".ds" +
         std::to_string(driver_station::kFixedEncodedSize) + "-" +
         std::to_string(driver_station::kMaxEncodedSize) + ".hw" +
         std::to_string(protocol::kProtocolVersion);
}

enum class Seen : std::uint8_t { kNothing, kDriverStation, kUnreadable, kFms };

// The most the event log at `path` shows of the FMS, streamed with
// tlog::VisitLog. Only a watcher or fetcher of /hw/state/driver_station
// receives packets (its publisher logs none), so a log without one is
// passed over at its manifest.
Seen ScanLog(const std::string& path) {
  std::vector<std::uint16_t> watched;
  Seen seen = Seen::kNothing;
  const auto manifest = [&watched](std::span<const tlog::ManifestEntry> all) {
    for (const auto& entry : all) {
      const auto kind = static_cast<event::SourceKind>(entry.kind);
      if ((kind == event::SourceKind::WATCHER ||
           kind == event::SourceKind::FETCHER) &&
          tlog::read_name(entry.name) == hardware::kDriverStationTopic)
        watched.push_back(entry.id);
    }
    return !watched.empty();
  };
  const auto record = [&](const tlog::LogReader::Record& r) {
    if (static_cast<event::EventKind>(r.header.kind) !=
            event::EventKind::MESSAGE ||
        std::ranges::find(watched, r.header.source_id) == watched.end())
      return true;
    hardware::Packet packet{};
    driver_station::DriverStationData data;
    if (r.payload.size() != sizeof packet) {
      seen = std::max(seen, Seen::kUnreadable);
      return true;
    }
    std::memcpy(&packet, r.payload.data(), sizeof packet);
    if (!driver_station::Decode(packet.bytes(), data)) {
      seen = std::max(seen, Seen::kUnreadable);
    } else if ((data.fms.flags & driver_station::kFmsAttached) != 0) {
      seen = Seen::kFms;
      return false;
    } else {
      seen = std::max(seen, Seen::kDriverStation);
    }
    return true;
  };
  try {
    tlog::VisitLog(path, {.manifest = manifest, .record = record});
  } catch (const tlog::IncompleteLogHeader&) {
    return Seen::kNothing;  // Cut while it was being created: no records.
  } catch (const std::exception&) {
    return Seen::kUnreadable;  // Another format version, or not a log.
  }
  return seen;
}

// Reads a cached verdict from `cache` if it is current for `log_bytes` and
// `reader`. Never throws; absent or malformed files return nullopt.
std::optional<MatchVerdict> ReadCachedVerdict(const fs::path& cache,
                                              std::uintmax_t log_bytes,
                                              const std::string& reader) {
  std::istringstream cached{ReadSmallFile(cache)};
  std::string verdict;
  std::string identity;
  std::uintmax_t bytes = 0;
  // A match holds whichever build cached it: dropping it could only
  // let a match go first. `other` and `unknown` hold for this reader.
  if (cached >> verdict >> bytes) {
    if (verdict == "match") return MatchVerdict::kMatch;
    if ((verdict == "other" || verdict == "unknown") && bytes == log_bytes &&
        cached >> identity && identity == reader) {
      return verdict == "other" ? MatchVerdict::kOther : MatchVerdict::kUnknown;
    }
  }
  return std::nullopt;
}

}  // namespace

std::optional<MatchVerdict> CachedRecordedMatch(const fs::path& dir,
                                                std::uintmax_t log_bytes) {
  return ReadCachedVerdict(dir / std::string{kSessionClassFile}, log_bytes,
                           ReaderIdentity());
}

SessionFacts InspectSession(const fs::path& dir, ClassCache cache) {
  SessionFacts facts;
  const std::optional<event::session_manifest::Fields> manifest =
      ReadManifest(dir);
  if (!manifest) return facts;
  if (manifest->start_wall_ns && *manifest->start_wall_ns > 0 &&
      *manifest->start_wall_ns <=
          static_cast<std::uint64_t>(
              std::numeric_limits<std::int64_t>::max())) {
    facts.start_wall_ns = static_cast<std::int64_t>(*manifest->start_wall_ns);
  }
  // A manifest from before final_version has none: its end is its last word.
  facts.finished = manifest->end_wall_ns && *manifest->end_wall_ns != 0 &&
                   manifest->final_version.value_or(true);
  if (!manifest->simulation.value_or(false)) {
    facts.verdict = RecordedMatch(dir, cache);
  }
  return facts;
}

std::optional<bool> SessionSimulation(const fs::path& dir) {
  const std::optional<event::session_manifest::Fields> manifest =
      ReadManifest(dir);
  return manifest ? manifest->simulation : std::nullopt;
}

MatchVerdict RecordedMatch(const fs::path& dir, ClassCache cache_mode) {
  struct Log {
    std::string path;
    std::uintmax_t bytes;
  };
  std::vector<Log> logs;
  std::uintmax_t log_bytes = 0;  // Every event log's: the cache's key.
  std::error_code error;
  for (fs::directory_iterator file{dir, error};
       !error && file != fs::directory_iterator{}; file.increment(error)) {
    std::error_code unreadable;
    if (file->path().extension() != ".tlog") continue;
    const fs::file_type type = file->symlink_status(unreadable).type();
    const std::uintmax_t bytes =
        type == fs::file_type::regular ? file->file_size(unreadable) : 0;
    if (unreadable) return MatchVerdict::kUnknown;
    if (type != fs::file_type::regular) continue;
    log_bytes += bytes;
    logs.push_back({file->path().string(), bytes});
  }
  if (error) return MatchVerdict::kUnknown;

  const fs::path cache = dir / std::string{kSessionClassFile};
  const std::string reader = ReaderIdentity();
  if (const auto verdict = ReadCachedVerdict(cache, log_bytes, reader)) {
    return *verdict;
  }
  // Packets of another protocol are not read with this build's codec
  // (REQ-OPS-51): the version the session's bridge recorded, else its
  // manifest's (hardware_record.h). A session that records none is read as
  // before: a packet the codec rejects makes it unknown.
  if (RecordedProtocolVersion({dir.string()}).refused()) {
    return MatchVerdict::kUnknown;
  }

  // Each node's logs (`<name>.tlog`, `<name>.restart<k>.tlog`,
  // `<name>.segment<k>.tlog`: a node name has no dot), smallest node first.
  using Node = std::pair<std::uintmax_t, std::vector<std::string>>;
  std::map<std::string, Node> nodes;
  for (const auto& log : logs) {
    const std::string name = fs::path{log.path}.filename().string();
    Node& node = nodes[name.substr(0, name.find('.'))];
    node.first += log.bytes;
    node.second.push_back(log.path);
  }
  std::vector<const Node*> order;
  order.reserve(nodes.size());
  for (const auto& entry : nodes) order.push_back(&entry.second);
  std::sort(order.begin(), order.end(),
            [](const Node* a, const Node* b) { return a->first < b->first; });
  Seen seen = Seen::kNothing;
  for (const Node* node : order) {
    for (const auto& path : node->second) {
      seen = std::max(seen, ScanLog(path));
      if (seen == Seen::kFms) break;
    }
    if (seen == Seen::kFms) break;
  }
  const MatchVerdict verdict = seen == Seen::kFms ? MatchVerdict::kMatch
                               : seen == Seen::kUnreadable
                                   ? MatchVerdict::kUnknown
                                   : MatchVerdict::kOther;
  if (cache_mode == ClassCache::kReadOnly) return verdict;
  // A cache that cannot be written costs a rescan at the next launch.
  std::string content;
  switch (verdict) {
    case MatchVerdict::kMatch:
      content = "match " + std::to_string(log_bytes) + "\n";
      break;
    case MatchVerdict::kOther:
      content = "other " + std::to_string(log_bytes) + " " + reader + "\n";
      break;
    case MatchVerdict::kUnknown:
      content = "unknown " + std::to_string(log_bytes) + " " + reader + "\n";
      break;
  }
  WriteCacheAtomically(cache, content);
  return verdict;
}

std::optional<std::uint64_t> AvailableBytes(const fs::path& path) {
#ifdef _WIN32
  std::error_code ec;
  const fs::space_info info = fs::space(path, ec);
  if (ec || info.available == static_cast<std::uintmax_t>(-1)) {
    return std::nullopt;
  }
  return static_cast<std::uint64_t>(info.available);
#else
  struct statvfs stats {};
  if (::statvfs(path.c_str(), &stats) != 0) return std::nullopt;
  return static_cast<std::uint64_t>(stats.f_bavail) *
         static_cast<std::uint64_t>(stats.f_frsize);
#endif
}

}  // namespace talos::launcher
