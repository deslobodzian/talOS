// Entry point compiled in the caller binary of talos_mujoco_gateway so that
// BAZEL_CURRENT_REPOSITORY resolves the caller's Bzlmod repository.

#include "talOS/simulation/mujoco/game.h"
#include "talOS/simulation/mujoco/gateway_runner.h"

#ifndef TALOS_MUJOCO_GATEWAY_TARGET
#error "TALOS_MUJOCO_GATEWAY_TARGET must be defined by talos_mujoco_gateway"
#endif

#ifndef TALOS_MUJOCO_DEFAULT_FIELD
#define TALOS_MUJOCO_DEFAULT_FIELD ""
#endif

int main(int argc, char** argv) {
  return talos::simulation::mujoco::RunMujocoGateway(
      argc, argv, TALOS_MUJOCO_GATEWAY_TARGET, BAZEL_CURRENT_REPOSITORY,
      TALOS_MUJOCO_DEFAULT_FIELD,
      &talos::simulation::mujoco::MakeGatewayGameRules);
}
