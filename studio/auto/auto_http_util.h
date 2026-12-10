#pragma once

// Internal HTTP/filesystem/formatting utilities for `//studio/auto:auto_api`.

#include <unistd.h>

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "nlohmann/json.hpp"
#include "studio/auto/auto_api.h"
#include "studio/http/scoped_fd.h"

namespace studio::auto_builder::internal {

using ScopedFd = studio::http::ScopedFd;

Response JsonResponse(int status, const nlohmann::json& payload);
Response PlainResponse(int status, std::string message);

std::string ReadWholeFile(const std::filesystem::path& path);

// Reads a regular file with `O_NOFOLLOW | O_NONBLOCK | O_CLOEXEC`, rejecting
// symlinks, non-regular files, and payloads exceeding `max_bytes`. Returns
// std::nullopt and sets `out_error` on failure.
std::optional<std::string> ReadRegularFileBounded(
    const std::filesystem::path& path, std::size_t max_bytes,
    std::string& out_error);

std::string TrimCopy(std::string_view sv);
std::vector<std::string> SplitLines(std::string_view text);
std::string FormatFixed(double value, int precision);
std::string EscapeTomlString(std::string_view text);

std::optional<std::string> QueryParam(std::string_view query,
                                      std::string_view key);

// Returns true iff every component of `candidate_abs` under `canonical_root`
// stays inside `canonical_root` with no escaping or intermediate symlinks.
bool PathStaysInsideDir(const std::filesystem::path& canonical_root,
                        const std::filesystem::path& candidate_abs);

struct AtomicWriteResult {
  bool ok = false;
  int http_status = 500;
  std::string code;
  std::string error;
};

// Atomically writes `content` to `abs_target` via temp file (`O_NOFOLLOW` +
// `O_EXCL`) + full write + `fsync` + `rename` (or `link` when
// `refuse_overwrite` is true so an existing destination returns 409 conflict
// without TOCTOU races).
AtomicWriteResult WriteFileAtomically(const std::filesystem::path& abs_target,
                                      std::string_view display_path,
                                      std::string_view content,
                                      std::uint64_t& save_seq,
                                      bool refuse_overwrite = false);

// Parses optional boolean `force` field from a JSON save request.
bool ParseOptionalForceFlag(const nlohmann::json& req, bool& force_out,
                            std::string& error_out);

// Checks that `abs_path` exists and is a regular non-symlink file.
std::optional<Response> CheckExistingRegularPath(
    const std::filesystem::path& abs_path, std::string_view display_rel,
    std::string_view role);

// Verifies `abs_target` on disk still matches `expected_sha256` (empty means
// the file is expected not to exist yet). Returns an HTTP 409 `disk_conflict`
// response on mismatch, or an error response if unreadable/non-regular, or
// std::nullopt when safe to write.
std::optional<Response> CheckDiskSha256Conflict(
    const std::filesystem::path& abs_target, std::string_view display_path,
    std::string_view expected_sha256, std::size_t max_bytes);

}  // namespace studio::auto_builder::internal
