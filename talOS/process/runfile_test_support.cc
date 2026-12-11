#include "talOS/process/runfile_test_support.h"

#include <cstdlib>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>

#include "rules_cc/cc/runfiles/runfiles.h"

namespace talos::testing {
namespace {

using rules_cc::cc::runfiles::Runfiles;

// Once per process; a failed creation throws, and the next call tries again.
const Runfiles& TestRunfiles() {
  // BAZEL_CURRENT_REPOSITORY is defined only for targets that depend on the
  // runfiles library directly, which is why this lives in a .cc file.
  static const std::unique_ptr<Runfiles> runfiles = [] {
    std::string error;
    std::unique_ptr<Runfiles> created{
        Runfiles::CreateForTest(BAZEL_CURRENT_REPOSITORY, &error)};
    if (created == nullptr) {
      throw std::runtime_error("cannot open the test's runfiles: " + error);
    }
    return created;
  }();
  return *runfiles;
}

}  // namespace

std::string Runfile(std::string_view rlocation_path) {
  const std::string path =
      TestRunfiles().Rlocation(std::string{rlocation_path});
  // Rlocation answers "" for a path missing from a manifest, and joins any
  // path onto a runfiles directory whether it exists or not.
  if (path.empty() || !std::filesystem::exists(path)) {
    throw std::runtime_error("runfile " + std::string{rlocation_path} +
                             " not found" +
                             (path.empty() ? "" : " at " + path));
  }
  return path;
}

std::string RunfileFromEnv(const char* env_var) {
  const char* rlocation_path = std::getenv(env_var);
  if (rlocation_path == nullptr || *rlocation_path == '\0') {
    throw std::runtime_error(std::string{"environment variable "} + env_var +
                             " (a $(rlocationpath ...)) is not set");
  }
  return Runfile(rlocation_path);
}

}  // namespace talos::testing
