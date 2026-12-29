#pragma once

// Hardened atomic regular-file write shared across studio/bridge and
// studio/auto (REQ-SAFE-35, REQ-SAFE-49).
//
// Creates a sibling temporary file with
// `O_WRONLY | O_CREAT | O_EXCL | O_NOFOLLOW | O_CLOEXEC`, retries EINTR on
// open/write/fsync, verifies full writes, flushes via fsync(), publishes via
// rename() (or link()+unlink() when `refuse_overwrite` is true so an existing
// target fails with EEXIST without TOCTOU races), and unlinks the temp file on
// any error path.

#ifndef _WIN32
#include <sys/types.h>
#endif

#include <filesystem>
#include <string>
#include <string_view>

namespace studio::http {

#ifdef _WIN32
using FileMode = unsigned int;
#else
using FileMode = mode_t;
#endif

inline constexpr FileMode kDefaultRegularFileMode = 0644;

struct AtomicWriteOptions {
  // Prefix for the temporary sibling file name (`<prefix>_<pid>_<seq>.tmp`).
  std::string_view temp_prefix = ".talos_atomic";
  // File mode when creating a new file or when `preserve_existing_mode` is
  // false.
  FileMode default_mode = kDefaultRegularFileMode;
  // When true, `lstat(target)` must succeed and identify a non-symlink regular
  // file before writing.
  bool require_existing_regular_file = false;
  // When true and `lstat(target)` finds a regular file, preserve its mode bits.
  bool preserve_existing_mode = false;
  // When true, publish via `link()` + `unlink()` so an existing destination
  // fails with `err_no == EEXIST` without overwriting it.
  bool refuse_overwrite = false;
  // When true, treat `fsync()` failure on the temp file as a write failure.
  bool fail_on_fsync_error = true;
  // Best-effort `fsync()` on the parent directory after publish.
  bool fsync_parent_dir = true;
};

struct AtomicWriteOutcome {
  bool ok = false;
  // Captured POSIX `errno` on syscall failure, or 0 for non-errno failures.
  int err_no = 0;
  std::string error;
};

AtomicWriteOutcome AtomicWriteRegularFile(
    const std::filesystem::path& target, std::string_view content,
    const AtomicWriteOptions& options = {});

}  // namespace studio::http
