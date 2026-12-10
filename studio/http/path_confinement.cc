#include "studio/http/path_confinement.h"

#include <sys/stat.h>

#include <cerrno>
#include <string>
#include <system_error>

namespace studio::http {
namespace {

namespace fs = std::filesystem;

bool HasEmbeddedNul(const fs::path& path) {
  return path.native().find('\0') != std::string::npos;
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
    struct stat leaf_st {};
    if (::lstat(path.c_str(), &leaf_st) != 0 || S_ISLNK(leaf_st.st_mode) ||
        !S_ISREG(leaf_st.st_mode)) {
      return std::nullopt;
    }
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
    struct stat st {};
    if (::lstat(cur.c_str(), &st) == 0) {
      if (S_ISLNK(st.st_mode)) return std::nullopt;
    } else if (options.require_existing_regular_file || errno != ENOENT) {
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
