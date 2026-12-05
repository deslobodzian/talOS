#include <memory>

#include "talOS/simulation/mujoco/game.h"

namespace talos::simulation::mujoco {

std::unique_ptr<GameRules> MakeGatewayGameRules(const GameOptions&) {
  return nullptr;
}

}  // namespace talos::simulation::mujoco
