// test_support.h and runfile_test_support.h against real files: the
// scratch directory's lifetime, text I/O, the throw check's verdicts, and
// runfile lookup. No REQ row: test infrastructure.

#include "talOS/process/test_support.h"

#include <gtest/gtest.h>
#include <stdlib.h>

#include <filesystem>
#include <stdexcept>
#include <string>
#include <utility>

#include "talOS/process/runfile_test_support.h"

namespace talos::testing {
namespace {

namespace fs = std::filesystem;

TEST(ScopedTempDir, EachIsAFreshDirectoryRemovedWithItsContents) {
  fs::path first_path;
  {
    const ScopedTempDir first;
    const ScopedTempDir second;
    first_path = first.path();
    ASSERT_TRUE(fs::is_directory(first.path()));
    EXPECT_NE(first.path(), second.path());
    EXPECT_TRUE(fs::is_empty(first.path()));
    first.write("nested/deeper/file.txt", "kept until scope end");
    EXPECT_EQ(first.read("nested/deeper/file.txt"), "kept until scope end");
  }
  EXPECT_FALSE(fs::exists(first_path));
}

// A permission-denied case cut short by a failed ASSERT leaves a directory
// its owner cannot write or search; the scratch directory still goes.
TEST(ScopedTempDir, RemovesDirectoriesTheTestLockedItselfOutOf) {
  fs::path root;
  {
    const ScopedTempDir dir;
    root = dir.path();
    dir.write("locked/inner/file.txt", "x");
    fs::permissions(dir.file("locked/inner"), fs::perms::none);
    fs::permissions(dir.file("locked"), fs::perms::owner_read);
  }
  EXPECT_FALSE(fs::exists(root));
}

TEST(ScopedTempDir, AMoveHandsOverTheDirectoryToRemoveOnce) {
  ScopedTempDir source;
  const fs::path path = source.path();
  {
    const ScopedTempDir moved{std::move(source)};
    EXPECT_EQ(moved.path(), path);
  }
  EXPECT_FALSE(fs::exists(path));
  ScopedTempDir target;
  const fs::path replaced = target.path();
  target = ScopedTempDir{};
  EXPECT_FALSE(fs::exists(replaced)) << "a move-assigned-over dir is removed";
  EXPECT_TRUE(fs::is_directory(target.path()));
}

TEST(ScopedTempDir, RefusesAnAbsolutePathThatWouldLeaveIt) {
  const ScopedTempDir dir;
  EXPECT_TRUE(ThrowsContaining<std::invalid_argument>(
      [&] { (void)dir.file("/etc/passwd"); }, {"not a relative path"}));
  EXPECT_EQ(dir.file("a/b.txt"), dir.path() / "a" / "b.txt");
}

TEST(TextFile, RoundTripsBytesAndCreatesParentDirectories) {
  const ScopedTempDir dir;
  const fs::path path = dir.path() / "made" / "for" / "it.bin";
  const std::string bytes{"line\r\n\0tail", sizeof("line\r\n\0tail") - 1};
  WriteTextFile(path, bytes);
  EXPECT_EQ(ReadTextFile(path), bytes);
  WriteTextFile(path, "short");
  EXPECT_EQ(ReadTextFile(path), "short") << "a rewrite must truncate";
}

TEST(TextFile, AMissingFileThrowsNamingItInsteadOfReadingEmpty) {
  const ScopedTempDir dir;
  const fs::path missing = dir.path() / "absent.txt";
  EXPECT_TRUE(ThrowsContaining<std::runtime_error>(
      [&] { (void)ReadTextFile(missing); }, {"cannot open", missing.string()}));
  EXPECT_TRUE(ThrowsContaining<std::runtime_error>(
      [&] { WriteTextFile(dir.path(), "a directory"); }, "cannot write"));
}

TEST(ThrowsContaining, PassesOnlyForTheTypeCarryingEverySubstring) {
  const auto throws_range = [] { throw std::out_of_range("index 7 past 3"); };
  EXPECT_TRUE(ThrowsContaining<std::out_of_range>(throws_range, {"7", "3"}));
  EXPECT_TRUE(ThrowsContaining<std::logic_error>(throws_range, "past"))
      << "a base class of the thrown type matches";

  const auto lacks = ThrowsContaining<std::out_of_range>(throws_range, {"9"});
  EXPECT_FALSE(lacks);
  EXPECT_NE(std::string{lacks.message()}.find("lacks \"9\""), std::string::npos)
      << lacks.message();

  const auto wrong_type =
      ThrowsContaining<std::invalid_argument>(throws_range, "7");
  EXPECT_FALSE(wrong_type);
  EXPECT_NE(std::string{wrong_type.message()}.find("another exception type"),
            std::string::npos)
      << wrong_type.message();

  const auto nothing = ThrowsContaining<std::exception>([] {}, "x");
  EXPECT_FALSE(nothing);
  EXPECT_NE(std::string{nothing.message()}.find("threw nothing"),
            std::string::npos)
      << nothing.message();

  constexpr int kNotAnException = 3;
  const auto foreign =
      ThrowsContaining<std::exception>([] { throw kNotAnException; }, "x");
  EXPECT_FALSE(foreign);
  EXPECT_NE(std::string{foreign.message()}.find("not derived"),
            std::string::npos)
      << foreign.message();
}

TEST(Runfile, FindsADataDependencyAndNamesAMissingOne) {
  const std::string probe = RunfileFromEnv("TALOS_RUNFILE_PROBE");
  EXPECT_NE(ReadTextFile(probe).find("RunfileFromEnv"), std::string::npos);
  EXPECT_TRUE(ThrowsContaining<std::runtime_error>(
      [] { (void)Runfile("_main/talOS/process/no_such_runfile"); },
      {"no_such_runfile", "not found"}));
  ASSERT_EQ(::unsetenv("TALOS_RUNFILE_UNSET"), 0);
  EXPECT_TRUE(ThrowsContaining<std::runtime_error>(
      [] { (void)RunfileFromEnv("TALOS_RUNFILE_UNSET"); },
      {"TALOS_RUNFILE_UNSET", "not set"}));
}

}  // namespace
}  // namespace talos::testing
