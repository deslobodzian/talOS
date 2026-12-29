#include "talOS/events/log/log_reader.h"

#include "talOS/events/log/block_codec.h"

#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <fcntl.h>
#include <io.h>
#include <sys/stat.h>
#include <windows.h>
#else
#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>
#endif

#include <algorithm>
#include <array>
#include <cerrno>
#include <charconv>
#include <climits>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <list>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string_view>
#include <system_error>
#include <utility>

namespace talos::event::log {

namespace detail {
void (*on_before_pread_for_testing)(std::string_view path) = nullptr;
}  // namespace detail

namespace {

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
  // Opens `path` read-only without holding mutex_ across ::open(), evicting
  // the oldest unpinned descriptor if the process hits EMFILE/ENFILE; returns
  // -1 with errno preserved if no descriptor can be opened or evicted.
  int open(const std::string& path) {
    while (true) {
#if defined(_WIN32)
      const int fd =
          ::_open(path.c_str(), _O_RDONLY | _O_BINARY | _O_NOINHERIT);
#else
      const int fd = ::open(path.c_str(), O_RDONLY | O_CLOEXEC);
#endif
      if (fd >= 0 || (errno != EMFILE && errno != ENFILE)) {
        return fd;
      }
      const int open_errno = errno;
      const std::lock_guard lock{mutex_};
      if (!evict_oldest()) {
        errno = open_errno;
        return -1;
      }
    }
  }
  // Closes the least recently read unpinned descriptor. Under mutex().
  // Returns false when held_ is empty or every held descriptor is pinned.
  bool evict_oldest();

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
#if defined(_WIN32)
    const auto handle = reinterpret_cast<HANDLE>(::_get_osfhandle(fd));
    BY_HANDLE_FILE_INFORMATION info{};
    if (handle == INVALID_HANDLE_VALUE ||
        ::GetFileInformationByHandle(handle, &info) == 0) {
      ::_close(fd);
      throw std::system_error(EIO, std::generic_category(),
                              "LogReader: GetFileInformationByHandle failed");
    }
    size_ = (static_cast<std::uint64_t>(info.nFileSizeHigh) << 32U) |
            static_cast<std::uint64_t>(info.nFileSizeLow);
    device_ = static_cast<std::uint64_t>(info.dwVolumeSerialNumber);
    inode_ = (static_cast<std::uint64_t>(info.nFileIndexHigh) << 32U) |
             static_cast<std::uint64_t>(info.nFileIndexLow);
#else
    struct stat st {};
    if (::fstat(fd, &st) != 0) {
      const int error = errno;
      ::close(fd);
      throw std::system_error(error, std::generic_category(),
                              "LogReader: fstat failed");
    }
    size_ = st.st_size > 0 ? static_cast<std::uint64_t>(st.st_size) : 0;
    device_ = static_cast<std::uint64_t>(st.st_dev);
    inode_ = static_cast<std::uint64_t>(st.st_ino);
#endif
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
#if defined(_WIN32)
      ::_close(fd_);
#else
      ::close(fd_);
#endif
      fd_ = -1;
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
      const std::lock_guard io_lock{io_mutex_};
      if (offset < window_offset_ || want > window_.size() ||
          offset - window_offset_ > window_.size() - want) {
        DescriptorCache& cache = DescriptorCache::instance();
        // Pin under cache.mutex(), then release cache.mutex() before
        // reopen() and ::pread() so slow I/O on one source never stalls others.
        const PinGuard pin{cache, *this};
        const int fd = pin.pinned_fd() >= 0 ? pin.pinned_fd() : reopen(cache);
        fill(fd, offset);
      }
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

  class PinGuard {
   public:
    PinGuard(DescriptorCache& cache, FileSource& source)
        : cache_{cache}, source_{source} {
      const std::lock_guard lock{cache_.mutex()};
      ++source_.pin_count_;
      pinned_fd_ = source_.fd_;
      if (pinned_fd_ >= 0) {
        cache_.held_.splice(cache_.held_.begin(), cache_.held_,
                            source_.held_at_);
      }
    }
    ~PinGuard() {
      const std::lock_guard lock{cache_.mutex()};
      --source_.pin_count_;
    }
    PinGuard(const PinGuard&) = delete;
    PinGuard& operator=(const PinGuard&) = delete;

    int pinned_fd() const noexcept { return pinned_fd_; }

   private:
    DescriptorCache& cache_;
    FileSource& source_;
    int pinned_fd_{-1};
  };

  // Puts this source's open descriptor first in the cache, closing the
  // least recently read unpinned ones beyond kHeld. Under the cache's mutex.
  void hold(DescriptorCache& cache) {
    while (cache.held_.size() >= DescriptorCache::kHeld) {
      if (!cache.evict_oldest()) break;
    }
    cache.held_.push_front(this);
    held_at_ = cache.held_.begin();
  }

  // Opens and verifies the underlying file off DescriptorCache::mutex_, then
  // registers the descriptor under cache.mutex() while pinned.
  int reopen(DescriptorCache& cache) {
    const int fd = cache.open(path_);
    if (fd < 0) {
      throw std::system_error(errno, std::generic_category(),
                              "LogReader: open failed for " + path_);
    }
#if defined(_WIN32)
    const auto handle = reinterpret_cast<HANDLE>(::_get_osfhandle(fd));
    BY_HANDLE_FILE_INFORMATION info{};
    const bool same =
        handle != INVALID_HANDLE_VALUE &&
        ::GetFileInformationByHandle(handle, &info) != 0 &&
        static_cast<std::uint64_t>(info.dwVolumeSerialNumber) == device_ &&
        ((static_cast<std::uint64_t>(info.nFileIndexHigh) << 32U) |
         static_cast<std::uint64_t>(info.nFileIndexLow)) == inode_;
    if (!same) {
      ::_close(fd);
      throw std::runtime_error("LogReader: " + path_ +
                               " was replaced while it was read (a rotated "
                               "or rewritten log); read it again");
    }
#else
    struct stat st {};
    if (::fstat(fd, &st) != 0 ||
        static_cast<std::uint64_t>(st.st_dev) != device_ ||
        static_cast<std::uint64_t>(st.st_ino) != inode_) {
      ::close(fd);
      throw std::runtime_error("LogReader: " + path_ +
                               " was replaced while it was read (a rotated "
                               "or rewritten log); read it again");
    }
#endif
    const std::lock_guard lock{cache.mutex()};
    fd_ = fd;
    hold(cache);
    return fd;
  }

  void fill(int fd, std::uint64_t offset) {
    if (detail::on_before_pread_for_testing != nullptr) {
      detail::on_before_pread_for_testing(path_);
    }
    window_offset_ = offset;
    window_.resize(static_cast<std::size_t>(
        std::min<std::uint64_t>(kChunk, size_ - std::min(offset, size_))));
    std::size_t got = 0;
#if defined(_WIN32)
    const auto handle = reinterpret_cast<HANDLE>(::_get_osfhandle(fd));
    if (handle == INVALID_HANDLE_VALUE) {
      window_.clear();
      throw std::system_error(EBADF, std::generic_category(),
                              "LogReader: read failed");
    }
    while (got < window_.size()) {
      OVERLAPPED ov{};
      const std::uint64_t pos = offset + got;
      ov.Offset = static_cast<DWORD>(pos & 0xFFFFFFFFULL);
      ov.OffsetHigh = static_cast<DWORD>(pos >> 32U);
      DWORD bytes_read = 0;
      const DWORD want = static_cast<DWORD>(
          std::min<std::size_t>(window_.size() - got, INT_MAX));
      if (::ReadFile(handle, window_.data() + got, want, &bytes_read, &ov) ==
          0) {
        if (::GetLastError() == ERROR_HANDLE_EOF) break;
        window_.resize(got);
        throw std::system_error(EIO, std::generic_category(),
                                "LogReader: read failed");
      }
      if (bytes_read == 0) break;
      got += static_cast<std::size_t>(bytes_read);
    }
#else
    while (got < window_.size()) {
      const ssize_t n = ::pread(fd, window_.data() + got, window_.size() - got,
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
#endif
    window_.resize(got);
  }

  std::mutex io_mutex_;
  std::string path_;
  int fd_{-1};                // -1 while the cache has closed it
  std::size_t pin_count_{0};  // guarded by DescriptorCache::mutex_
  std::list<FileSource*>::iterator held_at_;  // valid while fd_ >= 0
  std::uint64_t size_{0};
  std::uint64_t device_{0};
  std::uint64_t inode_{0};
  std::uint64_t window_offset_{0};
  std::vector<std::byte> window_;
};

bool DescriptorCache::evict_oldest() {
  for (auto it = held_.end(); it != held_.begin();) {
    --it;
    FileSource* candidate = *it;
    if (candidate->pin_count_ > 0) continue;
    const int fd = candidate->fd_;
    candidate->fd_ = -1;
    held_.erase(it);
#if defined(_WIN32)
    ::_close(fd);
#else
    ::close(fd);
#endif
    return true;
  }
  return false;
}

// Folds the `size` bytes at `offset` into `crc`. False if the file ends
// first.
bool fold(FileSource& source, std::uint64_t offset, std::uint64_t size,
          std::uint32_t& crc) {
  while (size > 0) {
    const auto want = static_cast<std::size_t>(
        std::min<std::uint64_t>(size, FileSource::kChunk));
    const std::span<const std::byte> bytes = source.view(offset, want);
    crc = crc32(bytes, crc);
    if (bytes.size() < want) return false;
    offset += want;
    size -= want;
  }
  return true;
}

// The offset of the first `target_magic` (4-byte little-endian) at or after
// `from`; size() if none.
std::uint64_t find_magic_word(FileSource& source, std::uint64_t from,
                              std::uint32_t target_magic) {
  std::array<std::byte, sizeof(target_magic)> magic{};
  std::memcpy(magic.data(), &target_magic, magic.size());
  while (from < source.size() && source.size() - from >= magic.size()) {
    const std::span<const std::byte> bytes =
        source.view_at_least(from, magic.size(), FileSource::kChunk);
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

// The offset of the first RECORD_MAGIC at or after `from`; size() if none.
std::uint64_t find_magic(FileSource& source, std::uint64_t from) {
  return find_magic_word(source, from, RECORD_MAGIC);
}

// The offset of the first BLOCK_MAGIC at or after `from`; size() if none.
std::uint64_t find_block_magic(FileSource& source, std::uint64_t from) {
  return find_magic_word(source, from, BLOCK_MAGIC);
}

// Whether an intact record -- magic, lengths and checksum -- starts at
// `offset` and ends within the file, claiming no more than `bounds` allows.
bool intact_at(FileSource& source, std::uint64_t offset,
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
std::optional<RecordHeader> locate(FileSource& source, std::uint64_t& cursor,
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
      damage.last_offset = start;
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

// Whether an intact version-9 block -- magic, header bounds, CRC-32, and full
// decode -- starts at `offset` and ends within `source`.
bool intact_block_at(FileSource& source, std::uint64_t offset,
                     const detail::PayloadBounds& bounds, BlockDecoder& decoder,
                     std::vector<std::byte>& body_buf, BlockHeader& header,
                     DecodedBlock& decoded) {
  const std::span<const std::byte> header_bytes =
      source.view(offset, sizeof(BlockHeader));
  if (header_bytes.size() < sizeof(BlockHeader)) return false;
  std::memcpy(&header, header_bytes.data(), sizeof(header));
  if (header.magic != BLOCK_MAGIC || header.flags != 0 ||
      header.reserved != 0 ||
      header.codec >
          static_cast<std::uint8_t>(BlockCodec::kColumnarXorDeflate) ||
      header.record_count == 0 || header.record_count > kMaxBlockRecords ||
      header.uncompressed_bytes == 0 ||
      header.uncompressed_bytes > kMaxBlockUncompressedBytes ||
      header.compressed_bytes == 0 ||
      header.compressed_bytes > kMaxBlockUncompressedBytes) {
    return false;
  }
  const std::uint64_t body_offset = offset + sizeof(BlockHeader);
  if (source.size() - body_offset < header.compressed_bytes) return false;

  body_buf.resize(header.compressed_bytes);
  BlockHeader zero_crc_header = header;
  zero_crc_header.crc32 = 0;
  std::uint32_t crc = crc32(std::span<const std::byte>{
      reinterpret_cast<const std::byte*>(&zero_crc_header),
      sizeof(zero_crc_header)});
  for (std::size_t at = 0; at < header.compressed_bytes;) {
    const std::size_t want =
        std::min<std::size_t>(header.compressed_bytes - at, FileSource::kChunk);
    const std::span<const std::byte> chunk =
        source.view(body_offset + at, want);
    if (chunk.size() < want) return false;
    std::memcpy(body_buf.data() + at, chunk.data(), chunk.size());
    crc = crc32(chunk, crc);
    at += chunk.size();
  }
  if (crc != header.crc32) return false;
  return decoder.Decode(header, body_buf, bounds, decoded) &&
         !decoded.headers.empty();
}

// Loads the intact v9 block at `cursor`, or resynchronizes forward to the next
// intact block whose first record can follow `last`, recording any skipped
// bytes or trailing garbage in `damage`.
bool locate_block(FileSource& source, std::uint64_t& cursor,
                  const detail::PayloadBounds& bounds, BlockDecoder& decoder,
                  std::vector<std::byte>& body_buf, LogDamage& damage,
                  const std::optional<RecordHeader>& last,
                  std::uint64_t& block_offset, DecodedBlock& decoded) {
  if (cursor >= source.size()) return false;
  BlockHeader header{};
  if (intact_block_at(source, cursor, bounds, decoder, body_buf, header,
                      decoded)) {
    block_offset = cursor;
    cursor += sizeof(BlockHeader) + header.compressed_bytes;
    return true;
  }

  const std::uint64_t start = cursor;
  for (std::uint64_t at = find_block_magic(source, start + 1);
       at < source.size(); at = find_block_magic(source, at + 1)) {
    if (intact_block_at(source, at, bounds, decoder, body_buf, header,
                        decoded) &&
        can_follow(decoded.headers.front(), last)) {
      if (damage.spans == 0) damage.first_offset = start;
      damage.last_offset = start;
      ++damage.spans;
      damage.skipped_bytes += at - start;
      block_offset = at;
      cursor = at + sizeof(BlockHeader) + header.compressed_bytes;
      return true;
    }
  }
  damage.tail_offset = start;
  damage.tail_bytes = source.size() - start;
  cursor = source.size();
  decoded.clear();
  return false;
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
    fd_ = DescriptorCache::instance().open(path);
    if (fd_ < 0) {
      throw std::system_error(errno, std::generic_category(),
                              "LogReader: open failed for " + path);
    }
  }
  ~LogStream() {
    if (fd_ >= 0) {
#if defined(_WIN32)
      ::_close(fd_);
#else
      ::close(fd_);
#endif
    }
  }
  LogStream(const LogStream&) = delete;
  LogStream& operator=(const LogStream&) = delete;

  // Hands the descriptor over (to a FileSource); the stream reads no more.
  int release() noexcept { return std::exchange(fd_, -1); }

  // Fills `out`; fewer bytes only at the end of the file.
  std::size_t read(std::span<std::byte> out) {
    std::size_t got = 0;
    while (got < out.size()) {
#if defined(_WIN32)
      const unsigned int want = static_cast<unsigned int>(
          std::min<std::size_t>(out.size() - got, INT_MAX));
      const int n = ::_read(fd_, out.data() + got, want);
#else
      const ssize_t n = ::read(fd_, out.data() + got, out.size() - got);
#endif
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

struct WindowedLogReader::State {
  explicit State(std::string_view path) : path{path} {}
  std::string path;
  std::optional<FileSource> source;
  std::vector<ManifestEntry> entries;
  Manifest manifest;
  MonotonicTime start_time;
  std::int64_t start_wall_ns{0};
  std::uint32_t format_version{0};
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

  // Version-9 block streaming state (unused for v7/v8 raw-record logs).
  bool is_compressed() const noexcept {
    return format_version >= FORMAT_VERSION;
  }
  BlockDecoder decoder;
  DecodedBlock current_block;
  std::uint64_t current_block_offset{0};
  std::size_t current_block_index{0};
  std::vector<std::byte> block_body_buf;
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
  state.format_version = header.version;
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
std::uint32_t WindowedLogReader::format_version() const noexcept {
  return state_->format_version;
}
const std::string& WindowedLogReader::process_name() const noexcept {
  return state_->process_name;
}
const std::string& WindowedLogReader::path() const noexcept {
  return state_->path;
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

void WindowedLogReader::rewind() noexcept {
  State& state = *state_;
  state.cursor = state.records_offset;
  state.damage = LogDamage{};
  state.last.reset();
  state.record_count = 0;
  state.gaps = 0;
  state.current_block.clear();
  state.current_block_offset = 0;
  state.current_block_index = 0;
}

bool WindowedLogReader::next(Record& out) {
  State& state = *state_;
  // The constructor's last step makes the source; a reader always has one.
  if (!state.source.has_value()) return false;
  FileSource& source = *state.source;

  if (state.is_compressed()) {
    if (state.current_block_index >= state.current_block.headers.size()) {
      state.current_block_index = 0;
      if (!locate_block(source, state.cursor, state.bounds, state.decoder,
                        state.block_body_buf, state.damage, state.last,
                        state.current_block_offset, state.current_block)) {
        return false;
      }
    }
    const std::size_t idx = state.current_block_index++;
    const RecordHeader& rec = state.current_block.headers[idx];
    const std::span<const std::byte> stored =
        state.current_block.stored_of(idx);
    state.last = rec;
    ++state.record_count;
    if (IsGap(rec)) ++state.gaps;
    state.payload.assign(rec.payload_bytes, std::byte{0});
    if (!stored.empty()) {
      std::memcpy(state.payload.data(), stored.data(), stored.size());
    }
    out.header = rec;
    out.payload = state.payload;
    out.offset = EncodeBlockRecordOffset(state.current_block_offset,
                                         static_cast<std::uint32_t>(idx));
    return true;
  }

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
  if (state.is_compressed()) {
    const std::uint64_t block_offset = BlockFileOffsetOf(offset);
    const std::uint32_t rec_index = BlockRecordIndexOf(offset);
    BlockHeader header{};
    DecodedBlock decoded;
    if (!state.source.has_value() || block_offset < state.records_offset ||
        block_offset >= state.source->size() ||
        !intact_block_at(*state.source, block_offset, state.bounds,
                         state.decoder, state.block_body_buf, header,
                         decoded) ||
        rec_index >= decoded.headers.size()) {
      throw std::invalid_argument(
          "LogReader: " + state.path + ": no intact record starts at offset " +
          std::to_string(offset) +
          "; resume only at an offset a reader of this file returned");
    }
    state.current_block = std::move(decoded);
    state.current_block_offset = block_offset;
    state.current_block_index = rec_index;
    state.cursor = block_offset + sizeof(BlockHeader) + header.compressed_bytes;
    state.damage = LogDamage{};
    state.last.reset();
    state.record_count = 0;
    state.gaps = 0;
    return;
  }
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

}  // namespace talos::event::log
