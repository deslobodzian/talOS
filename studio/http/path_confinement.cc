#include "studio/http/path_confinement.h"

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

#include <cerrno>
#include <string>
#include <system_error>

namespace studio::http {
namespace {

namespace fs = std::filesystem;

bool HasEmbeddedNul(const fs::path& path) {
  return path.native().find(static_cast<fs::path::value_type>('\0')) !=
         fs::path::string_type::npos;
}

enum class LstatKind { kRegular, kSymlink, kOther, kNotFound, kError };

LstatKind InspectNoFollow(const fs::path& path) {
#ifdef _WIN32
  const DWORD attrs = ::GetFileAttributesW(path.c_str());
  if (attrs == INVALID_FILE_ATTRIBUTES) {
    const DWORD err = ::GetLastError();
    if (err == ERROR_FILE_NOT_FOUND || err == ERROR_PATH_NOT_FOUND) {
      return LstatKind::kNotFound;
    }
    return LstatKind::kError;
  }
  if ((attrs & FILE_ATTRIBUTE_REPARSE_POINT) != 0) return LstatKind::kSymlink;
  if ((attrs & (FILE_ATTRIBUTE_DIRECTORY | FILE_ATTRIBUTE_DEVICE)) == 0) {
    return LstatKind::kRegular;
  }
  return LstatKind::kOther;
#else
  struct stat st {};
  if (::lstat(path.c_str(), &st) != 0) {
    return errno == ENOENT ? LstatKind::kNotFound : LstatKind::kError;
  }
  if (S_ISLNK(st.st_mode)) return LstatKind::kSymlink;
  if (S_ISREG(st.st_mode)) return LstatKind::kRegular;
  return LstatKind::kOther;
#endif
}

// Removes any trailing empty component from a normalized path (except root
// "/").
fs::path StripTrailingSlash(fs::path path) {
  path = path.lexically_normal();
  while (path.has_relative_path() && path.filename().empty()) {
    path = path.parent_path();
  }
  return path;
}

// True iff `rel` is a non-empty relative path with no ".", "..", or empty
// components (strictly beneath the base directory).
bool IsStrictRelativeDescendant(const fs::path& rel) {
  if (rel.empty() || rel.is_absolute()) return false;
  for (const fs::path& part : rel) {
    const std::string s = part.string();
    if (s.empty() || s == "." || s == "..") return false;
  }
  return true;
}

// True iff `rel` is either "." (equal to the base directory) or a strict
// relative descendant of the base directory.
bool IsSameOrDescendant(const fs::path& rel) {
  if (rel == ".") return true;
  return IsStrictRelativeDescendant(rel);
}

}  // namespace

std::optional<fs::path> ConfinePathUnderDir(const fs::path& root,
                                            const fs::path& candidate,
                                            PathConfinementOptions options) {
  if (root.empty() || candidate.empty() || HasEmbeddedNul(root) ||
      HasEmbeddedNul(candidate)) {
    return std::nullopt;
  }

  std::error_code ec;
  const fs::path abs_root = StripTrailingSlash(fs::absolute(root, ec));
  if (ec || abs_root.empty()) return std::nullopt;

  const fs::path canonical_root =
      StripTrailingSlash(options.require_existing_regular_file
                             ? fs::canonical(abs_root, ec)
                             : fs::weakly_canonical(abs_root, ec));
  if (ec || canonical_root.empty()) return std::nullopt;

  const fs::path path =
      candidate.is_absolute() ? candidate : (abs_root / candidate);

  if (options.require_existing_regular_file) {
    if (InspectNoFollow(path) != LstatKind::kRegular) {
      return std::nullopt;
    }
  }

  // Walk the unnormalized suffix under `abs_root` / `canonical_root` before
  // lexical normalization so a symlink followed by `..` (e.g.
  // `escape_dir/../base.toml`) is rejected even on Windows where
  // GetFullPathNameW collapses `..` before resolving reparse points.
  const auto has_raw_symlink_component = [](const fs::path& base,
                                            const fs::path& full) -> bool {
    auto b_it = base.begin();
    auto f_it = full.begin();
    for (; b_it != base.end(); ++b_it, ++f_it) {
      if (f_it == full.end() || *f_it != *b_it) return false;
    }
    fs::path cur = base;
    for (; f_it != full.end(); ++f_it) {
      const std::string s = f_it->string();
      if (s.empty() || s == ".") continue;
      if (s == "..") {
        cur = cur.parent_path();
        continue;
      }
      cur /= *f_it;
      if (InspectNoFollow(cur) == LstatKind::kSymlink) return true;
    }
    return false;
  };
  if (has_raw_symlink_component(abs_root, path) ||
      has_raw_symlink_component(canonical_root, path)) {
    return std::nullopt;
  }

  // Match the normalized candidate against either `abs_root` or
  // `canonical_root` so OS-level symlink ancestors above `root` (e.g. macOS
  // /var -> /private/var) are tolerated while every component *inside* `root`
  // is checked with lstat for symlinks.
  const fs::path norm = StripTrailingSlash(path);
  fs::path check_base = abs_root;
  fs::path check_rel = norm.lexically_relative(abs_root);
  if (!IsStrictRelativeDescendant(check_rel)) {
    check_rel = norm.lexically_relative(canonical_root);
    if (!IsStrictRelativeDescendant(check_rel)) return std::nullopt;
    check_base = canonical_root;
  }

  fs::path cur = check_base;
  for (const fs::path& part : check_rel) {
    cur /= part;
    const LstatKind kind = InspectNoFollow(cur);
    if (kind == LstatKind::kSymlink) return std::nullopt;
    if (kind == LstatKind::kError) return std::nullopt;
    if (kind == LstatKind::kNotFound && options.require_existing_regular_file) {
      return std::nullopt;
    }
  }

  // Resolve the unnormalized `path` through the OS so a symlink followed by
  // ".." (e.g. `symlink_dir/../file`) cannot silently collapse away before
  // symlink resolution and escape `canonical_root`.
  fs::path resolved = StripTrailingSlash(options.require_existing_regular_file
                                             ? fs::canonical(path, ec)
                                             : fs::weakly_canonical(path, ec));
  if (ec || resolved.empty()) return std::nullopt;

  const fs::path resolved_rel = resolved.lexically_relative(canonical_root);
  if (!IsStrictRelativeDescendant(resolved_rel) || resolved_rel != check_rel) {
    return std::nullopt;
  }

  const fs::path parent_resolved =
      StripTrailingSlash(fs::weakly_canonical(path.parent_path(), ec));
  if (ec || parent_resolved.empty()) return std::nullopt;
  if (!IsSameOrDescendant(parent_resolved.lexically_relative(canonical_root))) {
    return std::nullopt;
  }

  return resolved;
}

}  // namespace studio::http
