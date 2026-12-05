#pragma once

// Synthetic GameRules for the talOS test arena (talOS/simulation/mujoco/arena):
// attaches up to 8 reserve pieces to `preload_0..7`, walks the standard match
// periods on the schedule clock, scores downward crossings of `blue_goal`,
// parks scored pieces out of play and returns them at `blue_goal_exit` after
// 0.5 s, and stamps match time and a deterministic seeded game message ("A" or
// "B") into FmsReport.

#include <memory>

#include "talOS/simulation/mujoco/game.h"

namespace talos::simulation::mujoco {

std::unique_ptr<GameRules> MakeArenaRules(const GameOptions& options);

}  // namespace talos::simulation::mujoco
