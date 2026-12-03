#include "talOS/events/log/log_reader.h"

#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <charconv>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <list>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <system_error>
#include <utility>

namespace talos::event::log {

namespace {

std::vector<std::byte> read_whole_file(std::string_view path) {
  const int fd = ::open(std::string{path}.c_str(), O_RDONLY);
  if (fd < 0) {
    throw std::system_error(errno, std::generic_category(),
                            "LogReader: open failed for " + std::string{path});
  }

  struct stat st {};
  if (::fstat(fd, &st) != 0) {
    const int saved_errno = errno;
    ::close(fd);
    throw std::system_error(saved_errno, std::generic_category(),
                            "LogReader: fstat failed for " + std::string{path});
  }

  std::vector<std::byte> data(
      st.st_size > 0 ? static_cast<std::size_t>(st.st_size) : std::size_t{0});
  std::size_t read_bytes = 0;
  while (read_bytes < data.size()) {
    const ssize_t n =
        ::read(fd, data.data() + read_bytes, data.size() - read_bytes);
    if (n < 0) {
      if (errno == EINTR) {
        continue;
      }
      const int saved_errno = errno;
      ::close(fd);
      throw std::system_error(
          saved_errno, std::generic_category(),
          "LogReader: read failed for " + std::string{path});
    }
    if (n == 0) {
      break;  // File shrank under us; treat what we got as the whole file.
    }
    read_bytes += static_cast<std::size_t>(n);
  }
  data.resize(read_bytes);

  ::close(fd);
  return data;
}

// Magic first, then version, so an older log -- whose header is shorter --
// is reported as one, not as a truncated file.
void check_identity(const FileHeader& header) {
  // A file whose length reached the disk before its bytes did reads back
  // zero-filled: cut while it was being created, not damaged.
  constexpr char kZeros[sizeof(header.magic)] = {};
  if (std::memcmp(header.magic, kZeros, sizeof(header.magic)) == 0) {
    throw IncompleteLogHeader("LogReader: file header is zero-filled");
  }
  if (std::memcmp(header.magic, FILE_MAGIC, sizeof(header.magic)) != 0) {
    throw std::runtime_error("LogReader: bad file magic");
  }
  // A version-7 log is a version-8 log without a GAP record.
  if (header.version < OLDEST_READABLE_VERSION ||
      header.version > FORMAT_VERSION) {
    throw std::runtime_error(
        "LogReader: unsupported format version " +
        std::to_string(header.version) + " (supported versions " +
        std::to_string(OLDEST_READABLE_VERSION) + " to " +
        std::to_string(FORMAT_VERSION) +
        "); dump or replay it with the build that recorded it");
  }
}

// Rejects header, manifest or schema sizes above the reader's caps before any
// reader streams or allocates for them (REQ-OPS-42).
void check_header_bounds(const FileHeader& header) {
  if (header.header_bytes > kMaxFileHeaderBytes) {
    throw std::runtime_error(
        "LogReader: file header size " + std::to_string(header.header_bytes) +
        " exceeds limit " + std::to_string(kMaxFileHeaderBytes));
  }
  if (header.manifest_count > kMaxManifestEntries) {
    throw std::runtime_error(
        "LogReader: manifest count " + std::to_string(header.manifest_count) +
        " exceeds limit " + std::to_string(kMaxManifestEntries));
  }
  if (header.schema_bytes > kMaxSchemaBlockBytes) {
    throw std::runtime_error(
        "LogReader: schema block size " + std::to_string(header.schema_bytes) +
        " exceeds limit " + std::to_string(kMaxSchemaBlockBytes));
  }
}

bool IsGap(const RecordHeader& header) noexcept {
  return header.kind == static_cast<std::uint16_t>(EventKind::GAP);
}

// The CRC of a record's header with its crc32 field zeroed: the seed its
// stored bytes are folded into.
std::uint32_t record_header_crc(RecordHeader header) {
  header.crc32 = 0;
  return crc32(std::span<const std::byte>{
      reinterpret_cast<const std::byte*>(&header), sizeof(header)});
}

// A log's bytes, read through view(): a whole file in memory (SpanSource) or
// an open file through a fixed window (FileSource).
class SpanSource {
 public:
  static constexpr std::size_t kChunk = 1u << 20;
  explicit SpanSource(std::span<const std::byte> data) : data_{data} {}
  std::uint64_t size() const noexcept { return data_.size(); }
  // Up to `n` (at most kChunk) bytes at `offset`; fewer only at the end.
  std::span<const std::byte> view(std::uint64_t offset, std::size_t n) const {
    if (offset >= data_.size()) return {};
    const auto at = static_cast<std::size_t>(offset);
    return data_.subspan(at, std::min(n, data_.size() - at));
  }
  std::span<const std::byte> view_at_least(std::uint64_t offset,
                                           std::size_t /*min_n*/,
                                           std::size_t max_n) const {
    return view(offset, max_n);
  }

 private:
  std::span<const std::byte> data_;
};

// The descriptors every FileSource of the process holds, least recently
// read last. A session merge keeps a reader per log, which may be more logs
// than RLIMIT_NOFILE: at most kHeld stay open, and an open that finds the
// process out of descriptors closes the least recently read one first. A
// source whose descriptor was closed opens its path again at its next
// refill, so a reader costs an open per window (kChunk bytes) at worst.
class FileSource;

class DescriptorCache {
 public:
  static constexpr std::size_t kHeld = 64;
  static DescriptorCache& instance() {
    static DescriptorCache cache;
    return cache;
  }
  std::mutex& mutex() noexcept { return mutex_; }
  // Opens `path` read-only, closing held descriptors while the process is
  // out of them; -1 with errno set if it still fails. Under mutex().
  int open(const std::string& path) {
    while (true) {
      const int fd = ::open(path.c_str(), O_RDONLY | O_CLOEXEC);
      if (fd >= 0 || (errno != EMFILE && errno != ENFILE) || held_.empty()) {
        return fd;
      }
      evict_oldest();
    }
  }
  // Closes the least recently read held descriptor. Under mutex().
  void evict_oldest();

 private:
  friend class FileSource;
  std::mutex mutex_;
  std::list<FileSource*> held_;  // most recently read first
};

class FileSource {
 public:
  static constexpr std::size_t kChunk = 64u << 10;
  // Adopts `fd`, an open descriptor of `path` (opened by
  // DescriptorCache::open).
  FileSource(std::string path, int fd) : path_{std::move(path)} {
    struct stat st {};
    if (::fstat(fd, &st) != 0) {
      const int error = errno;
      ::close(fd);
      throw std::system_error(error, std::generic_category(),
                              "LogReader: fstat failed");
    }
    size_ = st.st_size > 0 ? static_cast<std::uint64_t>(st.st_size) : 0;
    device_ = st.st_dev;
    inode_ = st.st_ino;
    DescriptorCache& cache = DescriptorCache::instance();
    const std::lock_guard lock{cache.mutex()};
    fd_ = fd;
    hold(cache);
  }
  ~FileSource() {
    DescriptorCache& cache = DescriptorCache::instance();
    const std::lock_guard lock{cache.mutex()};
    if (fd_ >= 0) {
      cache.held_.erase(held_at_);
      ::close(fd_);
    }
  }
  FileSource(const FileSource&) = delete;
  FileSource& operator=(const FileSource&) = delete;

  std::uint64_t size() const noexcept { return size_; }
  // Up to `n` (at most kChunk) bytes at `offset`, valid until the next call;
  // fewer only at the end of the file.
  std::span<const std::byte> view(std::uint64_t offset, std::size_t n) {
    return view_at_least(offset, n, n);
  }
  // Up to `max_n` (at most kChunk) bytes at `offset`, reusing the cached
  // window whenever at least `min(min_n, remaining)` bytes are already in it;
  // valid until the next call. Fewer than `min_n` only at the end of the file.
  std::span<const std::byte> view_at_least(std::uint64_t offset,
                                           std::size_t min_n,
                                           std::size_t max_n) {
    if (offset >= size_ || max_n == 0) return {};
    const std::uint64_t remaining = size_ - offset;
    const std::size_t clamped_min = std::min(min_n, max_n);
    const std::size_t want = static_cast<std::size_t>(std::min<std::uint64_t>(
        std::max<std::size_t>(1, clamped_min), remaining));
    if (offset < window_offset_ || want > window_.size() ||
        offset - window_offset_ > window_.size() - want) {
      DescriptorCache& cache = DescriptorCache::instance();
      // Held across the read, so no other source closes this descriptor.
      const std::lock_guard lock{cache.mutex()};
      reopen(cache);
      fill(offset);
    }
    if (offset < window_offset_ || offset - window_offset_ >= window_.size()) {
      return {};
    }
    const auto at = static_cast<std::size_t>(offset - window_offset_);
    return std::span<const std::byte>{window_}.subspan(
        at, std::min(max_n, window_.size() - at));
  }

 private:
  friend class DescriptorCache;

  // Puts this source's open descriptor first in the cache, closing the
  // least recently read ones beyond kHeld. Under the cache's mutex.
  void hold(DescriptorCache& cache) {
    while (cache.held_.size() >= DescriptorCache::kHeld) cache.evict_oldest();
    cache.held_.push_front(this);
    held_at_ = cache.held_.begin();
  }

  // Makes fd_ an open descriptor of the file this source was opened on,
  // opening its path again if the cache closed it. Under the cache's mutex.
  void reopen(DescriptorCache& cache) {
    if (fd_ >= 0) {
      cache.held_.splice(cache.held_.begin(), cache.held_, held_at_);
      return;
    }
    const int fd = cache.open(path_);
    if (fd < 0) {
      throw std::system_error(errno, std::generic_category(),
                              "LogReader: open failed for " + path_);
    }
    struct stat st {};
    if (::fstat(fd, &st) != 0 || st.st_dev != device_ || st.st_ino != inode_) {
      ::close(fd);
      throw std::runtime_error("LogReader: " + path_ +
                               " was replaced while it was read (a rotated "
                               "or rewritten log); read it again");
    }
    fd_ = fd;
    hold(cache);
  }

  void fill(std::uint64_t offset) {
    window_offset_ = offset;
    window_.resize(static_cast<std::size_t>(
        std::min<std::uint64_t>(kChunk, size_ - std::min(offset, size_))));
    std::size_t got = 0;
    while (got < window_.size()) {
      const ssize_t n = ::pread(fd_, window_.data() + got, window_.size() - got,
                                static_cast<off_t>(offset + got));
      if (n < 0) {
        if (errno == EINTR) continue;
        const int error = errno;
        window_.resize(got);
        throw std::system_error(error, std::generic_category(),
                                "LogReader: read failed");
      }
      if (n == 0) break;  // Shrank under us: what is there is the file.
      got += static_cast<std::size_t>(n);
    }
    window_.resize(got);
  }

  std::string path_;
  int fd_{-1};  // -1 while the cache has closed it
  std::list<FileSource*>::iterator held_at_;  // valid while fd_ >= 0
  std::uint64_t size_{0};
  dev_t device_{};
  ino_t inode_{};
  std::uint64_t window_offset_{0};
  std::vector<std::byte> window_;
};

void DescriptorCache::evict_oldest() {
  FileSource* oldest = held_.back();
  held_.pop_back();
  ::close(oldest->fd_);
  oldest->fd_ = -1;
}

// Folds the `size` bytes at `offset` into `crc`. False if the file ends
// first.
template <typename Source>
bool fold(Source& source, std::uint64_t offset, std::uint64_t size,
          std::uint32_t& crc) {
  while (size > 0) {
    const auto want =
        static_cast<std::size_t>(std::min<std::uint64_t>(size, Source::kChunk));
    const std::span<const std::byte> bytes = source.view(offset, want);
    crc = crc32(bytes, crc);
    if (bytes.size() < want) return false;
    offset += want;
    size -= want;
  }
  return true;
}

// The offset of the first RECORD_MAGIC at or after `from`; size() if none.
template <typename Source>
std::uint64_t find_magic(Source& source, std::uint64_t from) {
  std::array<std::byte, sizeof(RECORD_MAGIC)> magic{};
  std::memcpy(magic.data(), &RECORD_MAGIC, magic.size());
  while (from < source.size() && source.size() - from >= magic.size()) {
    const std::span<const std::byte> bytes =
        source.view_at_least(from, magic.size(), Source::kChunk);
    const auto found =
        std::search(bytes.begin(), bytes.end(), magic.begin(), magic.end());
    if (found != bytes.end()) {
      return from + static_cast<std::uint64_t>(found - bytes.begin());
    }
    if (bytes.size() < magic.size()) break;
    // The next window overlaps this one by a partial magic's length.
    from += bytes.size() - (magic.size() - 1);
  }
  return source.size();
}

// Whether an intact record -- magic, lengths and checksum -- starts at
// `offset` and ends within the file, claiming no more than `bounds` allows.
template <typename Source>
bool intact_at(Source& source, std::uint64_t offset,
               const detail::PayloadBounds& bounds, RecordHeader& header) {
  const std::span<const std::byte> bytes =
      source.view(offset, sizeof(RecordHeader));
  if (bytes.size() < sizeof(RecordHeader)) return false;
  std::memcpy(&header, bytes.data(), sizeof(header));
  if (header.magic != RECORD_MAGIC ||
      header.stored_bytes > header.payload_bytes ||
      header.payload_bytes > bounds(header)) {
    return false;
  }
  const std::uint64_t body = offset + sizeof(RecordHeader);
  if (source.size() - body < header.stored_bytes) return false;
  std::uint32_t crc = record_header_crc(header);
  return fold(source, body, header.stored_bytes, crc) && crc == header.crc32;
}

// Whether a record a scan found can follow `last`, the record accepted
// before the damage, in the log that wrote it. What every writer holds:
// - `now_ns` never goes back. An event loop's records of one dispatch
//   (its dispatch record, SENDs, READs, timer operations, HANDLER_EXIT)
//   all carry that dispatch's frozen now (a READ records Node::now()),
//   and a later dispatch is not dispatched earlier; a GAP carries the now
//   capture resumed at, that of the record after it; the bridge stamps
//   each record with the monotonic clock as it publishes.
// - dispatch indices never go back, and only a log that writes no
//   dispatch index (the bridge's, every record 0) has a record of index 0:
//   an event loop numbers its dispatches, EXIT included, from 1, and its
//   GAP carries the first dropped record's.
// An intact record that fails this belongs to another log (old disk blocks
// a power loss exposed) and is skipped. Records carry no session id, so a
// record of another log that passes -- a later dispatch at a later time,
// or in a bridge log any index-0 record at a later time -- is accepted.
bool can_follow(const RecordHeader& record,
                const std::optional<RecordHeader>& last) {
  if (!last) return true;
  if (record.now_ns < last->now_ns) return false;
  if (record.dispatch_index == last->dispatch_index) return true;
  return last->dispatch_index != 0 &&
         record.dispatch_index > last->dispatch_index;
}

// The intact record at `cursor`, or the next one a scan finds that can
// follow `last`, moving `cursor` to it, setting `last` to it and counting
// what was skipped in `damage`. Empty, with `cursor` at the end, once no
// intact record is left.
template <typename Source>
std::optional<RecordHeader> locate(Source& source, std::uint64_t& cursor,
                                   const detail::PayloadBounds& bounds,
                                   LogDamage& damage,
                                   std::optional<RecordHeader>& last) {
  if (cursor >= source.size()) return std::nullopt;
  RecordHeader header{};
  if (intact_at(source, cursor, bounds, header)) {
    last = header;
    return header;
  }

  // A damaged length cannot be trusted to skip by: scan from the next byte.
  const std::uint64_t start = cursor;
  for (std::uint64_t at = find_magic(source, start + 1); at < source.size();
       at = find_magic(source, at + 1)) {
    if (intact_at(source, at, bounds, header) && can_follow(header, last)) {
      if (damage.spans == 0) damage.first_offset = start;
      ++damage.spans;
      damage.skipped_bytes += at - start;
      cursor = at;
      last = header;
      return header;
    }
  }
  damage.tail_offset = start;
  damage.tail_bytes = source.size() - start;
  cursor = source.size();
  return std::nullopt;
}

// The source `entry` describes, its schema name and bfbs at `schema`.
Registration registration_of(const ManifestEntry& entry,
                             const std::byte* schema) {
  Registration reg{};
  reg.id = entry.id;
  reg.kind = static_cast<SourceKind>(entry.kind);
  reg.name = read_name(entry.name);
  reg.message_bytes = entry.message_bytes;
  reg.alignment = entry.alignment;
  reg.period_ns = entry.period_ns;
  reg.offset_ns = entry.offset_ns;
  reg.armed = entry.armed != 0;
  const char* text = reinterpret_cast<const char*>(schema);
  if (entry.schema_name_bytes > 0) {
    reg.schema.name.assign(text, entry.schema_name_bytes);
  }
  reg.schema.hash = entry.schema_hash;
  if (entry.schema_bfbs_bytes > 0) {
    reg.schema.bfbs.assign(text + entry.schema_name_bytes,
                           entry.schema_bfbs_bytes);
  }
  return reg;
}

// A log file's header, manifest and schema block, read front to back
// through one fixed buffer.
class LogStream {
 public:
  explicit LogStream(const std::string& path) {
    DescriptorCache& cache = DescriptorCache::instance();
    const std::lock_guard lock{cache.mutex()};
    fd_ = cache.open(path);
    if (fd_ < 0) {
      throw std::system_error(errno, std::generic_category(),
                              "LogReader: open failed for " + path);
    }
  }
  ~LogStream() {
    if (fd_ >= 0) ::close(fd_);
  }
  LogStream(const LogStream&) = delete;
  LogStream& operator=(const LogStream&) = delete;

  // Hands the descriptor over (to a FileSource); the stream reads no more.
  int release() noexcept { return std::exchange(fd_, -1); }

  // Fills `out`; fewer bytes only at the end of the file.
  std::size_t read(std::span<std::byte> out) {
    std::size_t got = 0;
    while (got < out.size()) {
      const ssize_t n = ::read(fd_, out.data() + got, out.size() - got);
      if (n < 0) {
        if (errno == EINTR) continue;
        throw std::system_error(errno, std::generic_category(),
                                "LogReader: read failed");
      }
      if (n == 0) break;
      got += static_cast<std::size_t>(n);
    }
    return got;
  }

  template <typename T>
  std::size_t read(T& out) {
    return read(
        std::span<std::byte>{reinterpret_cast<std::byte*>(&out), sizeof(out)});
  }

  // Reads the next `size` bytes, folding them into `crc` and, given `keep`,
  // appending them to it (only as many as the file holds). False if the file
  // ends first.
  bool fold(std::uint64_t size, std::uint32_t& crc,
            std::vector<std::byte>* keep = nullptr) {
    while (size > 0) {
      const auto want =
          static_cast<std::size_t>(std::min<std::uint64_t>(size, kBuffer));
      const std::size_t got = read(std::span{buffer_}.first(want));
      const auto bytes = std::span<const std::byte>{buffer_}.first(got);
      crc = crc32(bytes, crc);
      if (keep != nullptr)
        keep->insert(keep->end(), bytes.begin(), bytes.end());
      if (got < want) return false;
      size -= got;
    }
    return true;
  }

 private:
  static constexpr std::size_t kBuffer = 64u << 10;
  int fd_{-1};
  std::vector<std::byte> buffer_ = std::vector<std::byte>(kBuffer);
};

}  // namespace

LogReader::LogReader(std::string_view path)
    : path_{path}, data_{read_whole_file(path)} {
  constexpr std::size_t kVersionEnd = offsetof(FileHeader, header_bytes);
  if (data_.size() < kVersionEnd) {
    throw IncompleteLogHeader("LogReader: file too short for a header");
  }

  FileHeader header{};
  std::memcpy(&header, data_.data(), std::min(data_.size(), sizeof(header)));
  check_identity(header);
  if (data_.size() < sizeof(FileHeader) ||
      header.header_bytes < sizeof(FileHeader)) {
    throw IncompleteLogHeader("LogReader: file too short for its header");
  }
  check_header_bounds(header);
  if (data_.size() < header.header_bytes) {
    throw IncompleteLogHeader("LogReader: file too short for its header");
  }

  const std::uint64_t manifest_bytes_size_u64 =
      std::uint64_t{header.manifest_count} * sizeof(ManifestEntry);
  const std::uint64_t manifest_offset = header.header_bytes;
  if (data_.size() < manifest_offset ||
      data_.size() - manifest_offset < manifest_bytes_size_u64) {
    throw IncompleteLogHeader("LogReader: file too short for its manifest");
  }
  const auto manifest_bytes_size =
      static_cast<std::size_t>(manifest_bytes_size_u64);
  const std::size_t schema_offset =
      static_cast<std::size_t>(manifest_offset) + manifest_bytes_size;

  if (data_.size() - schema_offset < header.schema_bytes) {
    throw IncompleteLogHeader("LogReader: file too short for its manifest");
  }

  const std::span<const std::byte> manifest_bytes{
      data_.data() + manifest_offset, manifest_bytes_size};
  const std::span<const std::byte> schema_bytes{
      data_.data() + schema_offset,
      static_cast<std::size_t>(header.schema_bytes)};
  if (crc32(schema_bytes, crc32(manifest_bytes)) != header.crc32) {
    throw std::runtime_error("manifest checksum mismatch");
  }

  manifest_.reserve(header.manifest_count);
  std::size_t schema_at = 0;
  for (std::uint32_t i = 0; i < header.manifest_count; ++i) {
    ManifestEntry entry{};
    std::memcpy(&entry,
                data_.data() + manifest_offset + i * sizeof(ManifestEntry),
                sizeof(entry));
    bounds_.add(entry);

    const std::size_t schema_size = std::size_t{entry.schema_name_bytes} +
                                    std::size_t{entry.schema_bfbs_bytes};
    if (schema_bytes.size() - schema_at < schema_size) {
      throw std::runtime_error("LogReader: source " + std::to_string(i) +
                               "'s schema runs past the schema block");
    }
    manifest_.push_back(
        registration_of(entry, schema_bytes.data() + schema_at));
    schema_at += schema_size;
  }
  if (schema_at != schema_bytes.size()) {
    throw std::runtime_error(
        "LogReader: schema block longer than its manifest's schemas");
  }

  start_time_ = MonotonicTime::from_nanos(header.start_monotonic_ns);
  start_wall_ns_ = header.start_wall_ns;
  format_version_ = header.version;
  session_id_ = header.session_id;
  process_name_ = read_name(header.process_name);

  records_offset_ = schema_offset + schema_bytes.size();
  cursor_ = records_offset_;
}

void detail::PayloadBounds::add(const ManifestEntry& entry) {
  const std::uint64_t bytes =
      std::min<std::uint64_t>(entry.message_bytes, kMaxRecordPayloadBytes);
  other_ = std::max(other_, bytes);
  const auto kind = static_cast<SourceKind>(entry.kind);
  EventKind carries{};
  if (kind == SourceKind::WATCHER || kind == SourceKind::FETCHER) {
    carries = EventKind::MESSAGE;
  } else if (kind == SourceKind::SENDER) {
    carries = EventKind::SEND;
  } else {
    return;
  }
  if (topic_.size() <= entry.id) topic_.resize(std::size_t{entry.id} + 1);
  topic_[entry.id] = Topic{carries, bytes};
}

std::uint64_t detail::PayloadBounds::operator()(
    const RecordHeader& header) const noexcept {
  if (header.source_id < topic_.size()) {
    const std::optional<Topic>& topic = topic_[header.source_id];
    if (topic && header.kind == static_cast<std::uint16_t>(topic->carries)) {
      return topic->bytes;
    }
  }
  return other_;
}

void LogReader::rewind() noexcept {
  cursor_ = records_offset_;
  damage_ = LogDamage{};
  last_.reset();
  record_count_ = 0;
  gaps_ = 0;
}

bool LogReader::next(Record& out) {
  SpanSource source{data_};
  std::uint64_t cursor = cursor_;
  const std::optional<RecordHeader> header =
      locate(source, cursor, bounds_, damage_, last_);
  cursor_ = static_cast<std::size_t>(cursor);
  if (!header) return false;

  const std::span<const std::byte> stored{
      data_.data() + cursor_ + sizeof(RecordHeader), header->stored_bytes};
  out.header = *header;
  out.offset = cursor_;
  if (header->stored_bytes == header->payload_bytes) {
    out.payload = stored;
  } else {
    payload_.assign(header->payload_bytes, std::byte{0});
    if (!stored.empty()) {
      std::memcpy(payload_.data(), stored.data(), stored.size());
    }
    out.payload = payload_;
  }
  cursor_ += sizeof(RecordHeader) + header->stored_bytes;
  ++record_count_;
  if (IsGap(*header)) ++gaps_;
  return true;
}

LogSummary SummarizeLog(std::string_view path) { return VisitLog(path, {}); }

struct WindowedLogReader::State {
  explicit State(std::string_view path) : path{path} {}
  std::string path;
  std::optional<FileSource> source;
  std::vector<ManifestEntry> entries;
  Manifest manifest;
  MonotonicTime start_time;
  std::int64_t start_wall_ns{0};
  std::uint64_t session_id{0};
  std::string process_name;
  std::uint64_t records_offset{0};  // where the first record would start
  std::uint64_t cursor{0};
  detail::PayloadBounds bounds;
  LogDamage damage;
  std::optional<RecordHeader> last;  // the last record next() returned
  std::vector<std::byte> payload;
  std::size_t record_count{0};
  std::size_t gaps{0};
};

WindowedLogReader::WindowedLogReader(std::string_view path)
    : state_{std::make_unique<State>(path)} {
  State& state = *state_;
  LogStream stream{state.path};
  constexpr std::size_t kVersionEnd = offsetof(FileHeader, header_bytes);
  FileHeader header{};
  const std::size_t header_read = stream.read(header);
  if (header_read < kVersionEnd) {
    throw IncompleteLogHeader("LogReader: file too short for a header");
  }
  check_identity(header);
  if (header_read < sizeof(FileHeader) ||
      header.header_bytes < sizeof(FileHeader)) {
    throw IncompleteLogHeader("LogReader: file too short for its header");
  }
  check_header_bounds(header);
  std::uint32_t ignored = 0;
  if (!stream.fold(header.header_bytes - sizeof(FileHeader), ignored)) {
    throw IncompleteLogHeader("LogReader: file too short for its header");
  }

  // The manifest entries stream one at a time, the schema block in chunks,
  // so a damaged count or size claims no more memory than the file holds.
  std::uint32_t crc = 0;
  std::uint64_t schemas = 0;
  std::optional<std::uint32_t> overrun;
  for (std::uint32_t i = 0; i < header.manifest_count; ++i) {
    ManifestEntry entry{};
    if (stream.read(entry) < sizeof(entry)) {
      throw IncompleteLogHeader("LogReader: file too short for its manifest");
    }
    state.entries.push_back(entry);
    crc = crc32(
        std::span<const std::byte>{reinterpret_cast<const std::byte*>(&entry),
                                   sizeof(entry)},
        crc);
    schemas += std::uint64_t{entry.schema_name_bytes} + entry.schema_bfbs_bytes;
    if (!overrun && schemas > header.schema_bytes) overrun = i;
    state.bounds.add(entry);
  }
  std::vector<std::byte> schema_block;
  if (!stream.fold(header.schema_bytes, crc, &schema_block)) {
    throw IncompleteLogHeader("LogReader: file too short for its manifest");
  }
  if (crc != header.crc32) {
    throw std::runtime_error("manifest checksum mismatch");
  }
  if (overrun) {
    throw std::runtime_error("LogReader: source " + std::to_string(*overrun) +
                             "'s schema runs past the schema block");
  }
  if (schemas != header.schema_bytes) {
    throw std::runtime_error(
        "LogReader: schema block longer than its manifest's schemas");
  }
  state.manifest.reserve(state.entries.size());
  std::size_t schema_at = 0;
  for (const ManifestEntry& entry : state.entries) {
    state.manifest.push_back(
        registration_of(entry, schema_block.data() + schema_at));
    schema_at += std::size_t{entry.schema_name_bytes} + entry.schema_bfbs_bytes;
  }

  state.start_time = MonotonicTime::from_nanos(header.start_monotonic_ns);
  state.start_wall_ns = header.start_wall_ns;
  state.session_id = header.session_id;
  state.process_name = read_name(header.process_name);
  // The records, through a fixed window that a resynchronising scan can
  // also move back over.
  state.records_offset =
      std::uint64_t{header.header_bytes} +
      std::uint64_t{header.manifest_count} * sizeof(ManifestEntry) +
      header.schema_bytes;
  state.cursor = state.records_offset;
  state.source.emplace(state.path, stream.release());
}

WindowedLogReader::~WindowedLogReader() = default;
WindowedLogReader::WindowedLogReader(WindowedLogReader&&) noexcept = default;
WindowedLogReader& WindowedLogReader::operator=(WindowedLogReader&&) noexcept =
    default;

const Manifest& WindowedLogReader::manifest() const noexcept {
  return state_->manifest;
}
std::span<const ManifestEntry> WindowedLogReader::manifest_entries()
    const noexcept {
  return state_->entries;
}
MonotonicTime WindowedLogReader::start_time() const noexcept {
  return state_->start_time;
}
std::int64_t WindowedLogReader::start_wall_ns() const noexcept {
  return state_->start_wall_ns;
}
const std::string& WindowedLogReader::process_name() const noexcept {
  return state_->process_name;
}
std::uint64_t WindowedLogReader::session_id() const noexcept {
  return state_->session_id;
}
const LogDamage& WindowedLogReader::damage() const noexcept {
  return state_->damage;
}
std::size_t WindowedLogReader::record_count() const noexcept {
  return state_->record_count;
}
std::size_t WindowedLogReader::gaps() const noexcept { return state_->gaps; }

bool WindowedLogReader::next(LogReader::Record& out) {
  State& state = *state_;
  // The constructor's last step makes the source; a reader always has one.
  if (!state.source.has_value()) return false;
  FileSource& source = *state.source;
  const std::optional<RecordHeader> record =
      locate(source, state.cursor, state.bounds, state.damage, state.last);
  if (!record.has_value()) return false;
  out.offset = state.cursor;
  const std::uint64_t body = state.cursor + sizeof(RecordHeader);
  state.cursor = body + record->stored_bytes;
  ++state.record_count;
  if (IsGap(*record)) ++state.gaps;
  // locate() checked that the stored bytes are within the file.
  state.payload.assign(record->payload_bytes, std::byte{0});
  for (std::size_t at = 0; at < record->stored_bytes;) {
    const std::span<const std::byte> bytes = source.view(
        body + at,
        std::min<std::size_t>(record->stored_bytes - at, FileSource::kChunk));
    if (bytes.empty()) break;
    std::memcpy(state.payload.data() + at, bytes.data(), bytes.size());
    at += bytes.size();
  }
  out.header = *record;
  out.payload = state.payload;
  return true;
}

void WindowedLogReader::seek(std::uint64_t offset) {
  State& state = *state_;
  // The fast path of locate(): a record next() would accept without a scan.
  RecordHeader header{};
  if (!state.source.has_value() || offset < state.records_offset ||
      !intact_at(*state.source, offset, state.bounds, header)) {
    throw std::invalid_argument(
        "LogReader: " + state.path + ": no intact record starts at byte " +
        std::to_string(offset) +
        "; resume only at an offset a reader of this file returned");
  }
  // From here next() is a reader from the start that has just reached
  // `offset`: the record there is accepted as is and becomes the one later
  // records must be able to follow (can_follow), as it did in that reader.
  state.cursor = offset;
  state.damage = LogDamage{};
  state.last.reset();
  state.record_count = 0;
  state.gaps = 0;
}

LogSummary VisitLog(std::string_view path, const LogVisitor& visitor,
                    const VisitOptions& options) {
  WindowedLogReader reader{path};
  if (options.start_offset != 0) reader.seek(options.start_offset);
  LogSummary summary;
  if (visitor.manifest && !visitor.manifest(reader.manifest_entries())) {
    return summary;
  }
  LogReader::Record record;
  while (reader.next(record)) {
    if (visitor.record && !visitor.record(record)) break;
  }
  summary.record_count = reader.record_count();
  summary.gaps = reader.gaps();
  summary.damage = reader.damage();
  summary.truncated = reader.truncated();
  return summary;
}

std::string DescribeDamage(const LogDamage& damage) {
  std::string text;
  if (damage.spans != 0) {
    text = std::to_string(damage.spans) + " damaged span(s) skipped (" +
           std::to_string(damage.skipped_bytes) + " bytes, first at byte " +
           std::to_string(damage.first_offset) + ")";
  }
  if (damage.tail_bytes != 0) {
    if (!text.empty()) text += "; ";
    text += "no intact record in the last " +
            std::to_string(damage.tail_bytes) + " bytes (from byte " +
            std::to_string(damage.tail_offset) + ")";
  }
  return text;
}

std::optional<LogGap> GapOf(const RecordHeader& header,
                            std::span<const std::byte> payload) noexcept {
  if (!IsGap(header)) return std::nullopt;
  LogGap gap;
  gap.first_dispatch_index = header.dispatch_index;
  gap.start_ns = header.event_time_ns;
  gap.resumed_ns = header.now_ns;
  // The stored bytes are the payload less its trailing zeros: restored by
  // the zero-initialised detail.
  if (header.payload_bytes == sizeof(GapRecord) &&
      payload.size() <= sizeof(GapRecord)) {
    if (!payload.empty()) {
      std::memcpy(&gap.detail, payload.data(), payload.size());
    }
    gap.detailed = true;
  }
  return gap;
}

std::string DescribeGap(const LogGap& gap) {
  char seconds[32];
  std::snprintf(seconds, sizeof(seconds), "%.3f",
                (static_cast<double>(gap.resumed_ns) -
                 static_cast<double>(gap.start_ns)) /
                    1e9);
  if (!gap.detailed) {
    return std::string{"capture lost records over "} + seconds +
           " s from dispatch " + std::to_string(gap.first_dispatch_index);
  }
  const GapRecord& d = gap.detail;
  std::string text =
      "capture lost " + std::to_string(d.records) + " records (" +
      std::to_string(d.dispatches) + " dispatches, " + std::to_string(d.sends) +
      " sends, " + std::to_string(d.bytes) + " bytes) over " + seconds +
      " s, dispatches " + std::to_string(gap.first_dispatch_index) + " to " +
      std::to_string(d.last_dispatch_index) + ": ";
  if (d.cause == static_cast<std::uint16_t>(GapCause::POOL_FULL)) {
    text += "buffer pool full";
  } else if (d.cause ==
             static_cast<std::uint16_t>(GapCause::RECORD_TOO_LARGE)) {
    text += "record larger than the buffers";
  } else {
    text += "cause " + std::to_string(d.cause);
  }
  if ((d.flags & GAP_SPLITS_DISPATCH) != 0) {
    text += "; dispatch " + std::to_string(gap.first_dispatch_index) +
            " was partly recorded";
  }
  if ((d.flags & GAP_CLOSED_AT_FLUSH) != 0) text += "; closed by the stop";
  return text;
}

std::vector<std::string> FindLogFiles(const std::string& path_or_dir) {
  std::error_code ec;
  if (!std::filesystem::is_directory(path_or_dir, ec) || ec) {
    return {path_or_dir};
  }
  std::vector<std::string> result;
  ec.clear();
  for (auto it = std::filesystem::directory_iterator(path_or_dir, ec);
       !ec && it != std::filesystem::directory_iterator(); it.increment(ec)) {
    const std::filesystem::path& path = it->path();
    if (path.extension() == ".tlog") {
      result.push_back(path.string());
    }
  }
  std::sort(result.begin(), result.end());
  return result;
}

std::vector<std::string> LogSegmentFiles(const std::string& log_path) {
  // A segment's name is LogSegmentPath(log_path, k): split it around k.
  const std::string probe = LogSegmentPath(log_path, 0);
  const std::filesystem::path probe_path{probe};
  const std::string probe_name = probe_path.filename().string();
  const std::string head = probe_name.substr(0, probe_name.size() - 6);
  const std::string tail = ".tlog";
  std::filesystem::path directory = probe_path.parent_path();
  if (directory.empty()) directory = ".";

  std::vector<std::pair<std::uint64_t, std::string>> segments;
  std::error_code ec;
  for (auto it = std::filesystem::directory_iterator(directory, ec);
       !ec && it != std::filesystem::directory_iterator(); it.increment(ec)) {
    const std::filesystem::path& entry_path = it->path();
    const std::string name = entry_path.filename().string();
    if (name.size() <= head.size() + tail.size() || !name.starts_with(head) ||
        !name.ends_with(tail))
      continue;
    const std::string_view digits{name.data() + head.size(),
                                  name.size() - head.size() - tail.size()};
    std::uint64_t k = 0;
    const auto [end, error] =
        std::from_chars(digits.data(), digits.data() + digits.size(), k);
    if (error != std::errc{} || end != digits.data() + digits.size()) continue;
    segments.emplace_back(k, entry_path.string());
  }
  std::sort(segments.begin(), segments.end());
  std::vector<std::string> result;
  result.reserve(segments.size() + 1);
  for (auto& [k, path] : segments) result.push_back(std::move(path));
  std::error_code exists_ec;
  if (std::filesystem::exists(log_path, exists_ec) && !exists_ec) {
    result.push_back(log_path);
  }
  return result;
}

}  // namespace talos::event::log
