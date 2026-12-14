#ifndef TALOS_MECHANISMS_POSITION_MECHANISM_TEST_SUPPORT_H_
#define TALOS_MECHANISMS_POSITION_MECHANISM_TEST_SUPPORT_H_

#include <gtest/gtest.h>

#include <chrono>
#include <string>
#include <string_view>

#include "control/control_generated.h"
#include "talOS/devices/devices.h"
#include "talOS/devices/testing.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/hardware/messages.h"
#include "talOS/mechanisms/position_mechanism.h"
#include "talOS/node/testing.h"

namespace talos::mechanisms::position_mechanism_test {

inline std::string MechRobotToml(std::string_view body,
                                 std::string_view robot_extra = "") {
  return "[robot]\nperiod_us = 5000\ncommand_timeout_us = 100000\n" +
         std::string{robot_extra} + std::string{body};
}

inline std::string AbsoluteMechSub(std::string_view name, int motor_can,
                                   int sensor_can, std::string_view params) {
  const std::string n{name};
  return "[subsystems." + n + ".motors." + n +
         "]\ncan_id = " + std::to_string(motor_can) +
         "\nfeedback = \"RemoteCANcoder\"\nfeedback_sensor = \"" + n +
         "_cc\"\nposition_frame = \"absolute\"\n[subsystems." + n +
         ".sensors." + n +
         "_cc]\ntype = \"CANcoder\"\ncan_id = " + std::to_string(sensor_can) +
         "\n[subsystems." + n + "." + n + "]\n" + std::string{params};
}

// Each subsystem's mechanism is named like the subsystem: [motors.<name>]
// and the [<name>] parameter table. arm, turret and lift command a remote
// CANcoder's absolute frame (homing = "none"); hood, wrist and top home a
// rezero frame. Device names resolve across the whole config, and a remote
// sensor must be its own subsystem's, so each CANcoder has its own name.
inline constexpr const char* kRobotToml = R"(
[robot]
period_us = 5000
command_timeout_us = 100000

[subsystems.arm.motors.arm]
can_id = 1
feedback = "RemoteCANcoder"
feedback_sensor = "arm_cc"
position_frame = "absolute"
[subsystems.arm.sensors.arm_cc]
type = "CANcoder"
can_id = 2
[subsystems.arm.arm]
tolerance_rot = 0.01
gravity = "arm"
gravity_v = 1.0

[subsystems.turret.motors.turret]
can_id = 3
feedback = "RemoteCANcoder"
feedback_sensor = "turret_cc"
position_frame = "absolute"
[subsystems.turret.sensors.turret_cc]
type = "CANcoder"
can_id = 4
[subsystems.turret.turret]
tolerance_rot = 0.01
wrap_rot = 1.0
min_rot = -0.75
max_rot = 0.75

[subsystems.lift.motors.lift]
can_id = 5
feedback = "RemoteCANcoder"
feedback_sensor = "lift_cc"
position_frame = "absolute"
[subsystems.lift.sensors.lift_cc]
type = "CANcoder"
can_id = 6
[subsystems.lift.lift]
tolerance_rot = 0.05
at_goal_debounce_us = 30000
gravity_v = 0.5
stall_time_us = 200000
stall_velocity_rps = 0.05
move_timeout_us = 1000000

[subsystems.hood.motors.hood]
can_id = 7
[subsystems.hood.hood]
tolerance_rot = 0.01
control = "position"
min_rot = 0.0
max_rot = 1.0
homing = "stall"
homing_v = -1.0
homing_timeout_us = 500000
homing_stall_rps = 0.05
homing_stall_us = 50000
homing_stall_current_a = 20.0
homing_min_push_us = 200000
homing_min_travel_rot = 0.05

[subsystems.wrist.motors.wrist]
can_id = 8
[subsystems.wrist.sensors.angle]
type = "CANcoder"
can_id = 9
[subsystems.wrist.wrist]
tolerance_rot = 0.01
min_rot = 0.0
max_rot = 0.5
homing = "absolute"
absolute_sensor = "angle"
absolute_offset_rot = 0.25
absolute_margin_rot = 0.05

[subsystems.top.motors.top]
can_id = 10
[subsystems.top.digital_inputs.top_switch]
dio = 0
[subsystems.top.top]
tolerance_rot = 0.01
min_rot = 0.0
max_rot = 2.0
homing = "limit_switch"
limit_switch = "top_switch"
limit_switch_closed_reads = true
homing_v = 1.0
home_rot = 2.0
home_samples = 2
home_margin_rot = 0.2
homing_timeout_us = 500000
homing_stall_rps = 0.05
homing_stall_us = 200000

[subsystems.carriage.motors.carriage]
can_id = 11
[subsystems.carriage.digital_inputs.carriage_home]
dio = 1
[subsystems.carriage.carriage]
tolerance_rot = 0.01
min_rot = 0.0
max_rot = 2.0
homing = "limit_switch"
limit_switch = "carriage_home"
homing_v = -1.0
home_samples = 2
home_margin_rot = 0.2
homing_timeout_us = 500000
homing_stall_rps = 0.05
homing_stall_us = 200000

[subsystems.sector.motors.sector]
can_id = 12
feedback = "RemoteCANcoder"
feedback_sensor = "sector_cc"
position_frame = "absolute"
[subsystems.sector.sensors.sector_cc]
type = "CANcoder"
can_id = 13
[subsystems.sector.sector]
tolerance_rot = 0.01
wrap_rot = 1.0
min_rot = 0.0
max_rot = 0.75
)";

// A robot node around one PositionMechanism: its goal is the teleop lane's,
// and with no live target it stops. With `hold_mode` a live target means
// "hold where you are". Setting `clear_next` calls clear_fault() once inside
// the next update().
struct PositionNode {
  explicit PositionNode(Node& node) : mech{node, node.name()}, target{node} {}
  void update() {
    if (clear_next) {
      mech.clear_fault();
      clear_next = false;
    }
    if (const control::PositionTarget* t = target.get()) {
      if (hold_mode) {
        mech.hold(t->feedforward_v());
      } else {
        mech.set_goal(t->position_rot(), t->feedforward_v());
      }
    } else {
      mech.stop();
    }
    mech.update();
  }
  PositionMechanism mech;
  Target<control::PositionTarget> target;
  bool hold_mode = false;
  bool clear_next = false;
};

// One subsystem of kRobotToml on an enabled robot. Set feedback, then
// Start() puts the Driver Station in enabled teleop.
template <class N = PositionNode>
struct Rig {
  explicit Rig(std::string_view subsystem,
               std::string_view robot_toml = kRobotToml)
      : sim{testing::Sim::FromToml(robot_toml)},
        node{sim.add<N>(subsystem)},
        hw{sim},
        name{subsystem} {
    hw.enable();
  }
  void Start() {
    hw.set_driver_station(
        testing::DsPacket(driver_station::kEnabled | driver_station::kTeleop));
    sim.step(std::chrono::milliseconds{10});
  }
  // The teleop lane, republished every 5 ms (one tick) for `duration`.
  void Drive(double position_rot, std::chrono::milliseconds duration,
             double feedforward_v = 0) {
    constexpr auto kTickMs = std::chrono::milliseconds{5};
    for (auto t = std::chrono::milliseconds{0}; t < duration; t += kTickMs) {
      testing::PublishTarget(
          sim, name, "teleop",
          control::PositionTarget{position_rot, feedforward_v});
      sim.step(kTickMs);
    }
  }
  void SetMotor(double position_rot, double velocity_rps = 0,
                double stator_current_a = 0) {
    hw.set_motor(name, name, position_rot, velocity_rps, 0, 0, 0, 0,
                 stator_current_a);
  }
  hardware::MotorRequest Applied() const {
    return hw.applied_motor(name, name);
  }
  // Neutral as applied, and the state says it drives nothing.
  void ExpectNeutral() const {
    EXPECT_EQ(Applied().mode, hardware::Mode::kNeutral) << name;
    const control::PositionState state = node.mech.state();
    EXPECT_FALSE(state.enabled()) << name;
    EXPECT_FALSE(state.at_goal()) << name;
    EXPECT_DOUBLE_EQ(state.goal_rot(), 0.0) << name;
  }
  void ExpectHoming(double homing_v) const {
    EXPECT_EQ(node.mech.phase(), PositionPhase::kHoming) << name;
    EXPECT_EQ(Applied().mode, hardware::Mode::kVoltage) << name;
    EXPECT_DOUBLE_EQ(Applied().demand, homing_v) << name;
    EXPECT_FALSE(node.mech.homed()) << name;
  }
  PositionMechanism& mech() { return node.mech; }

  testing::Sim sim;
  N& node;
  testing::SimHardware hw;
  std::string name;
};

// Stops the node's ticks for `pause` (Sim::pause: a stopped process, an
// overrunning update()) while its producer republishes the teleop lane every
// 5 ms. Runs `at(t)` before the step that starts `t` into the pause; the
// node's first tick after it runs in the last step. Returns whether the
// bridge (SimHardware's owner timeout, max(2 x 5 ms, 100 ms / 2) = 50 ms)
// sent the motor neutral during the pause.
template <class N, class F>
bool PauseNode(Rig<N>& rig, std::chrono::milliseconds pause, double goal,
               F at) {
  constexpr auto kTickMs = std::chrono::milliseconds{5};
  rig.sim.pause(rig.name, pause);
  bool saw_neutral = false;
  for (auto t = std::chrono::milliseconds{0}; t < pause; t += kTickMs) {
    at(t);
    testing::PublishTarget(rig.sim, rig.name, "teleop",
                           control::PositionTarget{goal, 0.0});
    rig.sim.step(kTickMs);
    if (t + kTickMs < pause && rig.Applied().mode == hardware::Mode::kNeutral) {
      saw_neutral = true;
    }
  }
  return saw_neutral;
}

}  // namespace talos::mechanisms::position_mechanism_test

#endif  // TALOS_MECHANISMS_POSITION_MECHANISM_TEST_SUPPORT_H_
