#pragma once

// The scripted shooter (REQ-DEV-39): a robot model's flywheel launches the
// free bodies fed to it by rule, not by contact, which at 5 ms is not
// predictive. Robot-generic: it runs on every field and on the flat carpet.
//
// The contract a robot model carries, per flywheel motor `<motor>` (the name
// of a <motor> actuator, which drives a hinge):
//   - box site `<motor>_inlet`: the trigger volume;
//   - site `<motor>_exit`: where a launched body's centre reappears, its +x
//     axis the launch direction, its +y axis the rolling spin's;
//   - numeric `<motor>_shooter`, data "efficiency contact_radius_m".
// A body leaves the exit at the exit's own velocity plus, along its +x,
// v = eta r_c w / (1 + eta r_c k), efficiency × contact radius × the speed
// the launch leaves the flywheel with, where w is the flywheel's speed before
// and k = (1 + beta)/2 m r_c / J; the flywheel loses k v. README.md
// "Scripted shooter" says the rest of what a launch does and when a body
// waits: among others, while it would meet the shooter's previous launch in
// flight, for at most 0.5 s after that launch, and while its geoms at the
// exit, or on their first step from it, would overlap a geom it collides
// with that is not the robot's.

#include <array>
#include <cstddef>
#include <cstdint>
#include <iosfwd>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "talOS/hardware/sim_plant.h"
#include "talOS/simulation/mujoco/world_rules.h"

namespace talos::simulation::mujoco {

class ScriptedShooters final : public WorldRules {
 public:
  // One flywheel's contract, as MakeScriptedShooters found it.
  struct Shooter {
    std::string motor;
    int inlet{-1};  // site ids
    int exit{-1};
    int dof{-1};         // the flywheel hinge's dof
    int robot_root{-1};  // the root body of the flywheel's tree
    double efficiency{};
    double contact_radius_m{};
    // The flywheel dof's inertia at the reference pose, armature included
    // (MuJoCo's dof_M0: its subtree about the axis, the joint's armature and
    // its actuator's armature times gear squared).
    double inertia_kg_m2{};
    // Forward spin sign in the MuJoCo joint's coordinate (+1.0 normal, -1.0
    // when the bound PlantMotor is inverted).
    double direction{1.0};
  };

  explicit ScriptedShooters(std::vector<Shooter> shooters);

  // Resets per-run state (`shots()`, `blocked_exits()`, last-launch and
  // hold tracking) and sizes the per-body state; refuses out-of-range
  // indices, non-positive/non-finite parameters, or an exit inside its own
  // inlet at the current pose (every launch would launch again).
  void Attach(const mjModel_& model, mjData_& data) override;
  bool BeforeStep(mjModel_& model, mjData_& data, uint64_t step,
                  const MatchInput& input) override;
  bool AfterStep(mjModel_& model, mjData_& data, uint64_t step,
                 const MatchInput& input) override;
  void Reset(const mjModel_& model, mjData_& data, uint64_t seed = 0) override;
  // Never fails.
  std::string_view failure() const override { return {}; }

  std::span<const Shooter> shooters() const { return shooters_; }
  // Launches so far, every shooter's.
  uint64_t shots() const { return shots_; }
  // Launches withheld so far because the body's geoms at the exit, or on
  // their first step from it, would overlap a geom it collides with off the
  // shooter's robot (a field element, the floor, another body), counted once
  // per shooter, body and step.
  uint64_t blocked_exits() const { return blocked_exits_; }

  // The console report of held launches (README.md "Scripted shooter"):
  // writes to `log` one line for each shooter whose launches began to wait
  // on the world at the exit since the last call (a hold: consecutive steps
  // in which the exit check held one of its bodies), naming the body, the
  // geom it would overlap and the step it began, and one line when the hold
  // has ended, saying whether the shooter launched in the step it ended. The
  // gateway calls it after each tick, outside the steps, so a hold that
  // lasts many ticks is reported once. Writes nothing when nothing changed.
  void ReportHolds(const mjModel_& model, std::ostream& log);

 private:
  // A free body the shooters may launch, at Attach.
  struct Body {
    int body{-1};
    int qpos{-1};  // its free joint's qpos and dof addresses
    int dof{-1};
    int root{-1};  // body_rootid: itself
    double mass_kg{};
    double radius_m{};  // its first geom's bounding radius; 0 with no geom
    double beta{};      // I/(m r^2), I the mean principal inertia
  };

  // Whether and in which step a body was last launched, so step 0 is distinct
  // from never launched.
  struct LaunchMark {
    bool launched{false};
    uint64_t step{};
  };

  // The last body a shooter launched (its bodies_ index; -1: none yet) and
  // the step it launched in.
  struct Last {
    int body{-1};
    uint64_t step{};
  };

  // A shooter's hold on the world at its exit, and what ReportHolds wrote
  // of it.
  struct Hold {
    bool held{false};  // in the last step
    uint64_t holds{};  // holds begun so far
    // The body id it held last, and the geom id that body would overlap
    // (-1: a pose that is not finite).
    int body{-1};
    int geom{-1};
    uint64_t since_step{};
    uint64_t end_step{};         // the step the last hold ended in
    bool ended_launched{false};  // the shooter launched in that step
    uint64_t reported_holds{};
    bool reported_open{false};  // its last hold reported, its end not yet
  };

  // Launches `body` from `shooter` unless the flywheel is not turning forward,
  // another body is still at the exit, it would meet `leader` (a bodies_
  // index; -1: none to space from) in flight, or its geoms at the exit or on
  // their first step from it would overlap the world (counted in
  // blocked_exits_; `blocked_geom` set to the
  // geom it would overlap, -1 for a pose that is not finite, else left
  // alone). True when it launched.
  bool Launch(const mjModel_& model, mjData_& data, const Shooter& shooter,
              const Body& body, int leader, int& blocked_geom);
  void ClearMagnusForces(mjData_& data) noexcept;

  std::vector<Shooter> shooters_;
  std::vector<Body> bodies_;
  std::vector<LaunchMark> launched_;  // by bodies_ entry
  std::vector<uint8_t> magnus_active_;
  std::vector<std::array<double, 3>> last_magnus_force_;
  std::vector<Last> last_;   // by shooters_ entry
  std::vector<Hold> holds_;  // by shooters_ entry
  uint64_t shots_{};
  uint64_t blocked_exits_{};
};

// The scripted shooters of `model` in actuator order, or null when no
// actuator carries any part of the contract. `motors` supplies motor polarity
// (`inverted = true` -> forward spin is negative in the joint's coordinate;
// omitted or unmatched motors default to `+1.0`). Throws std::invalid_argument,
// naming the motor and the element, for a partial or malformed contract: a
// missing site or numeric, a numeric without two values, an efficiency
// outside (0, 1] or a contact radius that is not positive and finite, an inlet
// that is not a box, a flywheel that is not a hinge (a slide or a tendon),
// whose inertia is not positive and finite, or whose actuator's gear is not
// positive and finite, a site off the flywheel's robot tree, and a `*_inlet`
// site or `*_shooter` numeric whose motor no actuator is.
std::unique_ptr<WorldRules> MakeScriptedShooters(
    const mjModel_& model,
    std::span<const hardware::sim::PlantMotor> motors = {});

}  // namespace talos::simulation::mujoco
