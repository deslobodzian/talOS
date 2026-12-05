#include "talOS/simulation/mujoco/gateway_runner.h"

#include <array>
#include <chrono>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <functional>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>

#include "rules_cc/cc/runfiles/runfiles.h"
#include "talOS/simulation/gateway_main.h"
#include "talOS/simulation/mujoco/gateway_extension.h"
#include "talOS/simulation/mujoco/plant.h"

namespace talos::simulation::mujoco {

namespace {

using rules_cc::cc::runfiles::Runfiles;

struct DefaultFieldSpec {
  std::string argv0;
  std::string repo;
  std::string rlocation;
};

std::string ResolveDefaultField(const DefaultFieldSpec& spec) {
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

int RunMujocoGateway(int argc, char** argv, std::string_view target,
                     std::string_view source_repository,
                     std::string_view default_field_rlocation,
                     GameRulesFactory make_rules) {
  try {
    InstallMujocoProcessHandlers();
    const std::string argv0 =
        (argc > 0 && argv != nullptr && argv[0] != nullptr) ? argv[0] : "";
    const DefaultFieldSpec default_field_spec{
        argv0,
        std::string(source_repository),
        std::string(default_field_rlocation),
    };
    MujocoGatewayExtension extension{{
        .field = RunfilesFieldResolver(argv0),
        .default_field =
            default_field_spec.rlocation.empty()
                ? std::function<std::string()>{}
                : [&default_field_spec] {
                    return ResolveDefaultField(default_field_spec);
                  },
        .make_rules = std::move(make_rules),
        .wall_clock_ns =
            [] {
              return static_cast<int64_t>(
                  std::chrono::duration_cast<std::chrono::nanoseconds>(
                      std::chrono::steady_clock::now().time_since_epoch())
                      .count());
            },
        .log = &std::cerr,
        .summary = &std::cout,
    }};
    return RunSimGateway(argc, argv, {target, "mujoco", true}, &extension);
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}

}  // namespace talos::simulation::mujoco
