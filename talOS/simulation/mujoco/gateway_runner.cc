#include "talOS/simulation/mujoco/gateway_runner.h"

#include <chrono>
#include <cstdint>
#include <exception>
#include <iostream>
#include <string>
#include <string_view>
#include <utility>

#include "talOS/simulation/gateway_main.h"
#include "talOS/simulation/mujoco/default_field.h"
#include "talOS/simulation/mujoco/gateway_extension.h"
#include "talOS/simulation/mujoco/plant.h"

namespace talos::simulation::mujoco {

int RunMujocoGateway(int argc, char** argv, std::string_view target,
                     std::string_view source_repository,
                     std::string_view default_field_rlocation,
                     GameRulesFactory make_rules) {
  try {
    InstallMujocoProcessHandlers();
    const std::string argv0 =
        (argc > 0 && argv != nullptr && argv[0] != nullptr) ? argv[0] : "";
    MujocoGatewayExtension extension{{
        .default_field =
            DefaultField(argv0, source_repository, default_field_rlocation),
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
