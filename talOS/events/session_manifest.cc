#include "talOS/events/session_manifest.h"

#if defined(_WIN32)
#include <fcntl.h>
#include <io.h>
#include <sys/stat.h>
#else
#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>
#endif

#include <array>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <nlohmann/json.hpp>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace talos::event::session_manifest {

namespace {

constexpr int kMaxDepth = 32;
constexpr std::size_t kReadChunkBytes = 8192;

// SAX pre-check enforcing kMaxDepth before DOM construction so deeply nested
// untrusted manifests fail closed without stack overflow.
class DepthGuard {
 public:
  using number_integer_t = nlohmann::json::number_integer_t;
  using number_unsigned_t = nlohmann::json::number_unsigned_t;
  using number_float_t = nlohmann::json::number_float_t;
  using string_t = nlohmann::json::string_t;
  using binary_t = nlohmann::json::binary_t;

  bool null() { return true; }
  bool boolean(bool /*val*/) { return true; }
  bool number_integer(number_integer_t /*val*/) { return true; }
  bool number_unsigned(number_unsigned_t /*val*/) { return true; }
  bool number_float(number_float_t /*val*/, const string_t& /*s*/) {
    return true;
  }
  bool string(string_t& /*val*/) { return true; }
  bool binary(binary_t& /*val*/) { return true; }
  bool key(string_t& /*val*/) { return true; }
  bool start_object(std::size_t /*elements*/) { return Enter(); }
  bool end_object() { return Leave(); }
  bool start_array(std::size_t /*elements*/) { return Enter(); }
  bool end_array() { return Leave(); }
  bool parse_error(std::size_t position, const std::string& /*last_token*/,
                   const nlohmann::json::exception& ex) {
    error_ = "at byte " + std::to_string(position) + ": " + ex.what();
    return false;
  }

  const std::string& error() const noexcept { return error_; }

 private:
  bool Enter() {
    if (++depth_ > kMaxDepth) {
      error_ = "nesting deeper than 32";
      return false;
    }
    return true;
  }
  bool Leave() {
    --depth_;
    return true;
  }

  int depth_{0};
  std::string error_;
};

std::optional<std::uint64_t> OptionalUint64(const nlohmann::json& obj,
                                            std::string_view key) {
  const auto it = obj.find(key);
  if (it == obj.end() || !it->is_number_unsigned()) return std::nullopt;
  return it->get<std::uint64_t>();
}

std::optional<bool> OptionalBool(const nlohmann::json& obj,
                                 std::string_view key) {
  const auto it = obj.find(key);
  if (it == obj.end() || !it->is_boolean()) return std::nullopt;
  return it->get<bool>();
}

bool ReadMemberBool(const nlohmann::json& obj, std::string_view key) {
  const auto it = obj.find(key);
  if (it == obj.end()) return false;
  if (!it->is_boolean()) {
    throw ManifestError("a member's " + std::string{key} +
                        " is not true or false");
  }
  return it->get<bool>();
}

std::optional<std::vector<std::string>> ReadStringArray(
    const nlohmann::json& obj, std::string_view key) {
  const auto it = obj.find(key);
  if (it == obj.end() || !it->is_array()) return std::nullopt;
  std::vector<std::string> out;
  out.reserve(it->size());
  for (const auto& item : *it) {
    if (!item.is_string()) return std::nullopt;
    out.push_back(item.get<std::string>());
  }
  return out;
}

}  // namespace

Fields Parse(std::string_view text) {
  DepthGuard guard;
  if (!nlohmann::json::sax_parse(text, &guard)) {
    throw ManifestError(guard.error().empty() ? "not a JSON value"
                                              : guard.error());
  }
  nlohmann::json root;
  try {
    root = nlohmann::json::parse(text);
  } catch (const nlohmann::json::exception& ex) {
    throw ManifestError(ex.what());
  }
  Fields fields;
  if (!root.is_object()) return fields;

  fields.session_id = OptionalUint64(root, kSessionId);
  fields.hardware_protocol_version =
      OptionalUint64(root, kHardwareProtocolVersion);
  if (const auto it = root.find(kConfigPath);
      it != root.end() && it->is_string()) {
    fields.config_path = it->get<std::string>();
  }
  fields.simulation = OptionalBool(root, kSimulation);
  fields.start_wall_ns = OptionalUint64(root, kStartWallNs);
  fields.end_wall_ns = OptionalUint64(root, kEndWallNs);
  fields.final_version = OptionalBool(root, kFinalVersion);

  if (const auto nodes_it = root.find(kNodes); nodes_it != root.end()) {
    if (!nodes_it->is_array()) {
      throw ManifestError("its nodes is not an array");
    }
    fields.nodes.reserve(nodes_it->size());
    for (const auto& item : *nodes_it) {
      if (!item.is_object()) {
        throw ManifestError("a member of nodes is not an object");
      }
      Member member;
      member.log_gap = ReadMemberBool(item, kLogGap);
      member.log_capped = ReadMemberBool(item, kLogCapped);
      member.recorder_failed = ReadMemberBool(item, kRecorderFailed);
      member.log_paths = ReadStringArray(item, kLogPaths);
      member.gap_logs = ReadStringArray(item, kGapLogs);
      member.recorder_failed_logs = ReadStringArray(item, kRecorderFailedLogs);
      fields.nodes.push_back(std::move(member));
    }
  }
  return fields;
}

std::optional<std::string> ReadText(const std::filesystem::path& directory) {
  struct ScopedFd {
    explicit ScopedFd(int descriptor) : fd{descriptor} {}
    int fd{-1};
    ~ScopedFd() {
      if (fd >= 0) {
#if defined(_WIN32)
        ::_close(fd);
#else
        ::close(fd);
#endif
      }
    }
    ScopedFd(const ScopedFd&) = delete;
    ScopedFd& operator=(const ScopedFd&) = delete;
  };
  const std::filesystem::path path = directory / kFileName;
#if defined(_WIN32)
  const ScopedFd file{
      ::_open(path.string().c_str(), _O_RDONLY | _O_BINARY | _O_NOINHERIT)};
  if (file.fd < 0) return std::nullopt;
  struct _stat64 sb {};
  if (::_fstat64(file.fd, &sb) != 0 || (sb.st_mode & _S_IFREG) == 0 ||
      sb.st_size < 0 ||
      static_cast<std::uintmax_t>(sb.st_size) > kMaxManifestBytes) {
    return std::nullopt;
  }
  std::string text;
  text.reserve(static_cast<std::size_t>(sb.st_size));
  std::array<char, kReadChunkBytes> chunk{};
  for (;;) {
    const int got = ::_read(file.fd, chunk.data(),
                            static_cast<unsigned int>(chunk.size()));
    if (got == 0) break;
    if (got < 0) {
      if (errno == EINTR) continue;
      return std::nullopt;
    }
    const auto got_size = static_cast<std::size_t>(got);
    if (got_size > kMaxManifestBytes - text.size()) return std::nullopt;
    text.append(chunk.data(), got_size);
  }
  return text;
#else
  const ScopedFd file{::open(path.c_str(), O_RDONLY | O_NONBLOCK | O_CLOEXEC)};
  if (file.fd < 0) return std::nullopt;
  struct stat sb {};
  if (::fstat(file.fd, &sb) != 0 || !S_ISREG(sb.st_mode) || sb.st_size < 0 ||
      static_cast<std::uintmax_t>(sb.st_size) > kMaxManifestBytes) {
    return std::nullopt;
  }
  std::string text;
  text.reserve(static_cast<std::size_t>(sb.st_size));
  std::array<char, kReadChunkBytes> chunk{};
  for (;;) {
    const ssize_t got = ::read(file.fd, chunk.data(), chunk.size());
    if (got == 0) break;
    if (got < 0) {
      if (errno == EINTR) continue;
      return std::nullopt;
    }
    const auto got_size = static_cast<std::size_t>(got);
    if (got_size > kMaxManifestBytes - text.size()) return std::nullopt;
    text.append(chunk.data(), got_size);
  }
  return text;
#endif
}

}  // namespace talos::event::session_manifest
