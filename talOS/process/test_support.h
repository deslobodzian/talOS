#pragma once

// Shared test plumbing for every C++ test in the repository: a scratch
// directory that removes itself, whole-file text I/O that fails loudly, and a
// one-line check that a call throws an exception carrying given text. Only
// GoogleTest and the standard library, so any test target can link it.

#include <gtest/gtest.h>
#if !defined(_WIN32)
#include <stdlib.h>
#include <unistd.h>
#endif

#include <cerrno>
#include <concepts>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <fstream>
#include <initializer_list>
#include <iterator>
#include <random>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>

namespace talos::testing {

// The whole of `path`, byte for byte. Throws std::runtime_error naming the
// path when it cannot be opened or read: a missing file is never "".
inline std::string ReadTextFile(const std::filesystem::path& path) {
  std::ifstream in{path, std::ios::binary};
  if (!in) throw std::runtime_error("cannot open " + path.string());
  std::string text{std::istreambuf_iterator<char>{in},
                   std::istreambuf_iterator<char>{}};
  if (in.bad()) throw std::runtime_error("cannot read " + path.string());
  return text;
}

// Replaces `path` with exactly `content`, creating its parent directories.
// Throws std::runtime_error naming the path on any failure.
inline void WriteTextFile(const std::filesystem::path& path,
                          std::string_view content) {
  if (path.has_parent_path()) {
    std::error_code error;
    std::filesystem::create_directories(path.parent_path(), error);
    if (error) {
      throw std::runtime_error("cannot create " + path.parent_path().string() +
                               ": " + error.message());
    }
  }
  std::ofstream out{path, std::ios::binary | std::ios::trunc};
  out.write(content.data(), static_cast<std::streamsize>(content.size()));
  out.close();
  if (!out) throw std::runtime_error("cannot write " + path.string());
}

// A fresh directory under ::testing::TempDir(), named by mkdtemp (never by
// the process id: concurrent test processes share TEST_TMPDIR outside Bazel),
// removed with everything in it when this goes, also
// when an ASSERT_* returns early. Throws std::runtime_error when it cannot be
// made.
class ScopedTempDir {
 public:
  ScopedTempDir() {
#if defined(_WIN32)
    const std::filesystem::path base{::testing::TempDir()};
    std::random_device rng;
    constexpr int kMaxAttempts = 128;
    constexpr char kHex[] = "0123456789abcdef";
    std::error_code last_error;
    for (int attempt = 0; attempt < kMaxAttempts; ++attempt) {
      const std::uint64_t value =
          (static_cast<std::uint64_t>(rng()) << 32U) ^ rng();
      std::string name = "talos_";
      for (int i = 0; i < 12; ++i) {
        name.push_back(kHex[(value >> (4U * i)) & 0xFU]);
      }
      const std::filesystem::path candidate = base / name;
      std::error_code ec;
      if (std::filesystem::create_directory(candidate, ec)) {
        path_ = candidate;
        return;
      }
      last_error = ec;
    }
    throw std::runtime_error("ScopedTempDir under " + base.string() + ": " +
                             last_error.message());
#else
    std::string pattern =
        (std::filesystem::path{::testing::TempDir()} / "talos_XXXXXX").string();
    if (::mkdtemp(pattern.data()) == nullptr) {
      const int error = errno;
      throw std::runtime_error("mkdtemp " + pattern + ": " +
                               std::generic_category().message(error));
    }
    path_ = std::move(pattern);
#endif
  }
  ~ScopedTempDir() { Remove(); }

  ScopedTempDir(const ScopedTempDir&) = delete;
  ScopedTempDir& operator=(const ScopedTempDir&) = delete;
  ScopedTempDir(ScopedTempDir&& other) noexcept
      : path_{std::exchange(other.path_, {})} {}
  ScopedTempDir& operator=(ScopedTempDir&& other) noexcept {
    if (this != &other) {
      Remove();
      path_ = std::exchange(other.path_, {});
    }
    return *this;
  }

  const std::filesystem::path& path() const { return path_; }

  // `relative` inside this directory. Throws std::invalid_argument for an
  // absolute path, which operator/ would put outside it.
  std::filesystem::path file(std::string_view relative) const {
    const std::filesystem::path rel{relative};
    if (rel.is_absolute()) {
      throw std::invalid_argument("not a relative path: " + rel.string());
    }
    return path_ / rel;
  }

  // Writes `content` to file(relative), creating its parents; returns it.
  std::filesystem::path write(std::string_view relative,
                              std::string_view content) const {
    std::filesystem::path target = file(relative);
    WriteTextFile(target, content);
    return target;
  }

  std::string read(std::string_view relative) const {
    return ReadTextFile(file(relative));
  }

 private:
  // A test may leave a directory without write or search permission (a
  // permission-denied case cut short by a failed ASSERT); give every directory
  // back to its owner before removing, without following symlinks out.
  static void RestoreOwnerAccess(const std::filesystem::path& dir) {
    std::error_code ignored;
    std::filesystem::permissions(dir, std::filesystem::perms::owner_all,
                                 std::filesystem::perm_options::add, ignored);
    std::error_code listing;
    for (std::filesystem::directory_iterator it{dir, listing}, end;
         !listing && it != end; it.increment(listing)) {
      const auto status = it->symlink_status(ignored);
      if (std::filesystem::is_directory(status)) RestoreOwnerAccess(it->path());
    }
  }

  void Remove() noexcept {
    if (path_.empty()) return;
    std::error_code error;
    std::filesystem::remove_all(path_, error);
    if (error) {
      RestoreOwnerAccess(path_);
      std::filesystem::remove_all(path_, error);
    }
    path_.clear();
  }

  std::filesystem::path path_;
};

// Whether `fn()` throws an `Ex` whose what() contains every one of
// `required_substrings`; the failure says what was thrown instead. Use as
// EXPECT_TRUE(ThrowsContaining<std::runtime_error>([&] { ... }, {"a", "b"}))
// so the failure points at the caller's line, or with ASSERT_TRUE to stop.
template <std::derived_from<std::exception> Ex, std::invocable Fn>
::testing::AssertionResult ThrowsContaining(
    Fn&& fn, std::initializer_list<std::string_view> required_substrings) {
  try {
    std::forward<Fn>(fn)();
  } catch (const std::exception& thrown) {
    // One handler, then the type test: a second `catch (const Ex&)` would be
    // unreachable, and warned about, when Ex is std::exception itself.
    const std::string_view what{thrown.what()};
    if (dynamic_cast<const Ex*>(&thrown) == nullptr) {
      return ::testing::AssertionFailure()
             << "threw another exception type: \"" << what << "\"";
    }
    for (const std::string_view required : required_substrings) {
      if (what.find(required) == std::string_view::npos) {
        return ::testing::AssertionFailure()
               << "exception message \"" << what << "\" lacks \"" << required
               << "\"";
      }
    }
    return ::testing::AssertionSuccess() << "threw \"" << what << "\"";
  } catch (...) {
    return ::testing::AssertionFailure()
           << "threw something not derived from std::exception";
  }
  return ::testing::AssertionFailure() << "threw nothing";
}

template <std::derived_from<std::exception> Ex, std::invocable Fn>
::testing::AssertionResult ThrowsContaining(
    Fn&& fn, std::string_view required_substring) {
  return ThrowsContaining<Ex>(std::forward<Fn>(fn), {required_substring});
}

}  // namespace talos::testing
