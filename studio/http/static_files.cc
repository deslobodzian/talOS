#include "studio/http/static_files.h"

#include <algorithm>
#include <cstddef>
#include <system_error>
#include <utility>

#include "studio/http/bounded_file.h"

namespace studio::http {
namespace {

namespace fs = std::filesystem;

constexpr std::size_t kAssetHashChars = 8;
constexpr int kHttpStatusOk = 200;
constexpr int kHttpStatusBadRequest = 400;
constexpr int kHttpStatusNotFound = 404;
constexpr int kHttpStatusContentTooLarge = 413;

}  // namespace

std::string_view MimeType(const fs::path& path) {
  const std::string ext = path.extension().string();
  if (ext == ".html") return "text/html; charset=utf-8";
  if (ext == ".js") return "text/javascript";
  if (ext == ".css") return "text/css";
  if (ext == ".json") return "application/json";
  if (ext == ".svg") return "image/svg+xml";
  if (ext == ".png") return "image/png";
  if (ext == ".jpg" || ext == ".jpeg") return "image/jpeg";
  if (ext == ".webp") return "image/webp";
  if (ext == ".wasm") return "application/wasm";
  if (ext == ".glb") return "model/gltf-binary";
  return "application/octet-stream";
}

bool ContentHashed(const fs::path& relative) {
  auto part = relative.begin();
  if (part == relative.end() || *part != "assets") return false;
  if (++part == relative.end()) return false;
  // Copy by value before incrementing: path::iterator may stash its element.
  const fs::path name = *part;
  if (++part != relative.end()) return false;  // not directly under assets/
  const std::string stem = name.stem().string();
  if (name.extension().empty() || stem.size() < kAssetHashChars + 2 ||
      stem[stem.size() - kAssetHashChars - 1] != '-') {
    return false;
  }
  return std::all_of(stem.end() - static_cast<std::ptrdiff_t>(kAssetHashChars),
                     stem.end(), [](char c) {
                       return (c >= 'a' && c <= 'z') ||
                              (c >= 'A' && c <= 'Z') ||
                              (c >= '0' && c <= '9') || c == '-' || c == '_';
                     });
}

std::string_view CacheControl(const fs::path& relative) {
  return ContentHashed(relative) ? kImmutableCacheControl
                                 : kRevalidateCacheControl;
}

fs::path LinkedOut(const fs::path& webroot, std::string_view page) {
  if (page.find('\0') != std::string_view::npos) return {};
  std::error_code error;
  const fs::path root = fs::weakly_canonical(webroot, error);
  if (error) return {};
  fs::path file = fs::weakly_canonical(root / page, error);
  if (error || !fs::is_regular_file(file, error)) return {};
  const fs::path relative = file.lexically_relative(root);
  if (!relative.empty() && *relative.begin() != "..") return {};
  return file;
}

StaticFileResult ReadStaticFile(const fs::path& root, std::string_view url,
                                StaticFileOptions options) {
  if (url.find('%') != std::string_view::npos ||
      url.find('\\') != std::string_view::npos ||
      url.find('\0') != std::string_view::npos) {
    return {.status = kHttpStatusBadRequest};
  }
  if (root.empty() || !url.starts_with('/')) {
    return {.status = kHttpStatusNotFound};
  }
  const std::string_view sub = url.substr(1);
  if (sub.empty()) {
    return {.status = kHttpStatusNotFound};
  }
  const fs::path sub_path{sub};
  if (sub_path.is_absolute()) {
    return {.status = kHttpStatusNotFound};
  }

  fs::path file;
  fs::path relative;
  std::error_code error;
  if (options.containment == Containment::kCanonical) {
    const fs::path canonical_root = fs::weakly_canonical(root, error);
    if (error) return {.status = kHttpStatusNotFound};
    file = fs::weakly_canonical(canonical_root / sub_path, error);
    if (error) return {.status = kHttpStatusNotFound};
    relative = file.lexically_relative(canonical_root);
    if (relative.empty() || relative == "." || *relative.begin() == "..") {
      return {.status = kHttpStatusNotFound};
    }
  } else {
    relative = sub_path.lexically_normal();
    if (relative.empty() || relative == "." || relative.is_absolute() ||
        *relative.begin() == "..") {
      return {.status = kHttpStatusNotFound};
    }
    file = root / relative;
  }

  BoundedFileResult read = ReadBoundedFile(
      file, options.max_bytes,
      {.follow_symlinks = (options.containment == Containment::kLexical),
       .allow_empty = true});
  if (read.status == BoundedFileStatus::kTooLarge) {
    return {.status = kHttpStatusContentTooLarge};
  }
  if (read.status != BoundedFileStatus::kOk) {
    return {.status = kHttpStatusNotFound};
  }
  return {
      .status = kHttpStatusOk,
      .content_type = MimeType(file),
      .cache_control = CacheControl(relative),
      .body = std::move(read.body),
  };
}

BoundedFileResult ReadBoundedRegularFileWithStatus(const fs::path& path,
                                                   std::uintmax_t max_bytes) {
  return ReadBoundedFile(path, max_bytes,
                         {.follow_symlinks = false, .allow_empty = false});
}

std::optional<std::string> ReadBoundedRegularFile(const fs::path& path,
                                                  std::uintmax_t max_bytes) {
  BoundedFileResult result = ReadBoundedRegularFileWithStatus(path, max_bytes);
  if (result.status != BoundedFileStatus::kOk) return std::nullopt;
  return std::move(result.body);
}

}  // namespace studio::http
