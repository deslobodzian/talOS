#pragma once

// The stepped simulator: a robot's own node classes, the hardware gateway and
// its MuJoCo world in one process on one simulated clock (testing::Sim), so a
// run goes as fast as the host computes it and repeats exactly. The launcher's
// `--sim` stays the check of processes, shared memory, UDP and real timing.
//
// A robot's main lists its nodes, in the order they run at one instant:
//
//   int main(int argc, char** argv) {
//     using namespace talos::simulation::mujoco;
//     return RunSteppedSim(argc, argv, {
//         .nodes = {Host<drivetrain::Drivetrain>("drivetrain"), ...},
//         ...});
//   }
//
// A program that keeps time or threads of its own, such as a vision server,
// cannot be hosted: list a node that does its work inside update() instead.

#include <functional>
#include <string>
#include <vector>

#include "talOS/node/testing.h"
#include "talOS/simulation/mujoco/game.h"

namespace talos::simulation::mujoco {

struct HostedNode {
  std::string name;  // its subsystem
  std::function<void(testing::Sim&)> add;
};

template <class T>
HostedNode Host(std::string name) {
  return {name, [name](testing::Sim& sim) { sim.add<T>(name); }};
}

struct SteppedSimProgram {
  std::string source_repository;        // BAZEL_CURRENT_REPOSITORY
  std::string default_field_rlocation;  // empty: a flat carpet
  GameRulesFactory make_rules;
  std::vector<HostedNode> nodes;
  // Whether the enabled routine has finished: the run then ends after
  // kSettleS more. Unset, a run lasts its --duration-s.
  std::function<bool(const testing::Sim&)> finished;
  // Whole-number parameters, SUBSYSTEM.KEY, that seed a node's own random
  // draws: --seed changes them too.
  std::vector<std::string> seeds;
};

// How long a finished routine's game pieces get to come to rest and score.
inline constexpr double kSettleS = 1.0;

// Runs the program and returns main()'s exit code. Takes sim_gateway's flags
// (--config, --mode-schedule, --duration-s, --start-pose, the perturbations)
// except those of its socket and Driver Station inputs, and:
//   --set SUBSYSTEM.KEY=VALUE  a parameter the config already has, for this
//                     run only; VALUE is TOML. Repeatable.
//   --auto NAME       the same as --set autonomous.default_routine="NAME"
//   --seed N          [simulation.mujoco] seed for this run: another draw of
//                     every random effect
//   --speed N         at most N simulated seconds a second; unset, no limit
//   --trace-out PATH  the chassis pose and score of every tick, as CSV
// Without --mode-schedule: 2 s disabled, then 15 s of autonomous. Prints one
// summary line to stdout.
int RunSteppedSim(int argc, char** argv, const SteppedSimProgram& program);

}  // namespace talos::simulation::mujoco
