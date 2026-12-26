#include "talOS/simulation/mujoco/default_field.h"

#include <array>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <system_error>

#include "rules_cc/cc/runfiles/runfiles.h"

namespace talos::simulation::mujoco {
namespace {

using rules_cc::cc::runfiles::Runfiles;

struct Spec {
  std::string argv0;
  std::string repo;
  std::string rlocation;
};

std::string ResolveDefaultField(const Spec& spec) {
  // The environment's runfiles first (bazel test, talos_sim), then the tree
  // beside the binary: a launcher started by `bazel run` may export its own
  // runfiles, which do not hold this program's data.
  std::array<std::unique_ptr<Runfiles>, 2> candidates = {
      std::unique_ptr<Runfiles>(Runfiles::Create(spec.argv0, spec.repo)),
      std::unique_ptr<Runfiles>(
          Runfiles::Create(spec.argv0, "", "", spec.repo)),
  };
  for (const auto& runfiles : candidates) {
    if (runfiles == nullptr) continue;
    const std::string path = runfiles->Rlocation(spec.rlocation);
    std::error_code ec;
    if (!path.empty() && std::filesystem::is_regular_file(path, ec)) {
      return path;
    }
  }
  throw std::invalid_argument(
      "default field_model '" + spec.rlocation +
      "' is not in the runfiles of " + spec.argv0 +
      " (run it with bazel run or bazel test, or from bazel-bin after "
      "building it)");
}

}  // namespace

std::function<std::string()> DefaultField(std::string_view argv0,
                                          std::string_view source_repository,
                                          std::string_view rlocation) {
  if (rlocation.empty()) return {};
  return [spec = Spec{std::string{argv0}, std::string{source_repository},
                      std::string{rlocation}}] {
    return ResolveDefaultField(spec);
  };
}

}  // namespace talos::simulation::mujoco
