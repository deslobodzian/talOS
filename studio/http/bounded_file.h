#pragma once

// Hardened bounded regular-file reader shared across studio/bridge,
// studio/review, and studio/auto (REQ-SAFE-35, REQ-OPS-42, REQ-DEV-56).
//
// Opens with O_RDONLY | O_NONBLOCK | O_CLOEXEC (plus O_NOFOLLOW by default),
// retries EINTR on open() and read(), verifies fstat() S_ISREG, and caps reads
// at `max_bytes` so FIFOs, device nodes, symlinks, fd leaks, and growing files
// cannot block an event loop, escape confinement, or exhaust heap memory.

#include <cstdint>
#include <filesystem>
#include <string>

namespace studio::http {

enum class BoundedFileStatus {
  kOk,
  kNotFound,
  kTooLarge,
};

struct BoundedFileOptions {
  // Default fail-closed: passes O_NOFOLLOW so leaf symlinks are refused.
  // Callers serving Bazel-staged runfiles webroots may opt in to following
  // symlinks once path confinement has been checked lexically.
  bool follow_symlinks = false;
  // When false, 0-byte regular files report kNotFound instead of kOk.
  bool allow_empty = true;
};

struct BoundedFileResult {
  BoundedFileStatus status = BoundedFileStatus::kNotFound;
  std::string body;
  // Human-readable failure reason when status != kOk.
  std::string error;
};

BoundedFileResult ReadBoundedFile(const std::filesystem::path& path,
                                  std::uintmax_t max_bytes,
                                  BoundedFileOptions options = {});

}  // namespace studio::http
