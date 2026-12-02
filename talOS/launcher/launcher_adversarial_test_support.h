#pragma once

// Shared by the launcher's adversarial tests: launcher_adversarial_test (in
// process) and launcher_adversarial_process_test (cases that spawn
// processes, the integration lane).

#include <gtest/gtest.h>
#include <unistd.h>

#include <filesystem>
#include <string>
#include <system_error>

namespace talos::launcher::testing {

// An empty directory under the test's TEST_TMPDIR, unique to `name` and
// this process.
inline std::filesystem::path FreshDir(const std::string& name) {
  const std::filesystem::path dir =
      std::filesystem::path{::testing::TempDir()} /
      ("launcher_adv_" + name + "_" + std::to_string(::getpid()));
  std::error_code ec;
  std::filesystem::remove_all(dir, ec);
  std::filesystem::create_directories(dir, ec);
  return dir;
}

}  // namespace talos::launcher::testing
