#include "talOS/node/node_binary_test_support.h"

#include <gtest/gtest.h>
#include <sys/wait.h>
#include <unistd.h>

#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <iomanip>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "rules_cc/cc/runfiles/runfiles.h"
#include "talOS/introspection/lock_file.h"
#include "talOS/introspection/registry.h"
#include "talOS/process/process.h"
#include "talOS/rtms/rtms.h"

namespace talos::node_binary_test_support {

std::string Runfile(const char* env) {
  std::string error;
  std::unique_ptr<rules_cc::cc::runfiles::Runfiles> runfiles(
      rules_cc::cc::runfiles::Runfiles::CreateForTest(BAZEL_CURRENT_REPOSITORY,
                                                      &error));
  const char* location = std::getenv(env);
  if (!runfiles || location == nullptr) {
    throw std::runtime_error(std::string{"runfile unavailable: "} + env + " " +
                             error);
  }
  return runfiles->Rlocation(location);
}

Result RunBinary(const std::string& args, const char* binary) {
  const std::string command = "'" + Runfile(binary) + "' " + args + " 2>&1";
  FILE* pipe = ::popen(command.c_str(), "r");
  if (pipe == nullptr) throw std::runtime_error("popen failed");
  Result result{0, {}};
  char buffer[4096];
  while (const std::size_t n = std::fread(buffer, 1, sizeof buffer, pipe)) {
    result.output.append(buffer, n);
  }
  const int status = ::pclose(pipe);
  result.status = WIFEXITED(status) ? WEXITSTATUS(status) : -1;
  return result;
}

std::string ConfigFlag() {
  return "--config '" + Runfile("TALOS_TEST_CONFIG") + "'";
}

std::string TempFile(const std::string& name) {
  const char* tmp = std::getenv("TEST_TMPDIR");
  return std::string{tmp != nullptr ? tmp : "/tmp"} + "/" + name;
}

FreshShmNamespace::FreshShmNamespace(const std::string& tag) {
  // Fix this process's cached namespace and lock directory first, so later
  // tests in this binary still share TEST_TMPDIR's with their children.
  static_cast<void>(ShmObjectName(introspect::kRegistryPath));
  static_cast<void>(introspect::LockDirectory());
  std::string pattern = TempFile(tag + "_XXXXXX");
  if (::mkdtemp(pattern.data()) == nullptr) {
    throw std::runtime_error("mkdtemp " + pattern + " failed");
  }
  ns_ = pattern;
  Save("TALOS_SHM_NAMESPACE", previous_namespace_);
  Save("TEST_TMPDIR", previous_tmpdir_);
  ::unsetenv("TALOS_SHM_NAMESPACE");
  ::setenv("TEST_TMPDIR", ns_.c_str(), 1);
}

FreshShmNamespace::~FreshShmNamespace() {
  Restore("TALOS_SHM_NAMESPACE", previous_namespace_);
  Restore("TEST_TMPDIR", previous_tmpdir_);
}

void FreshShmNamespace::Save(const char* name,
                             std::optional<std::string>& previous) {
  if (const char* value = std::getenv(name)) previous = value;
}

void FreshShmNamespace::Restore(const char* name,
                                const std::optional<std::string>& previous) {
  if (previous) {
    ::setenv(name, previous->c_str(), 1);
  } else {
    ::unsetenv(name);
  }
}

CapturedRun RunInProcess(const std::string& args,
                         const detail::InstanceFactory& make) {
  std::vector<std::string> words{"test_node"};
  {
    std::istringstream split{args};
    for (std::string word; split >> std::quoted(word, '\'');) {
      words.push_back(word);
    }
  }
  std::vector<char*> argv;
  argv.reserve(words.size());
  for (std::string& word : words) argv.push_back(word.data());
  ::testing::internal::CaptureStdout();
  ::testing::internal::CaptureStderr();
  const int status = detail::RunMain(static_cast<int>(argv.size()), argv.data(),
                                     "test_node", "//test", make);
  CapturedRun result{status, ::testing::internal::GetCapturedStdout(),
                     ::testing::internal::GetCapturedStderr()};
  process::stop_requested.store(false);
  return result;
}

}  // namespace talos::node_binary_test_support
