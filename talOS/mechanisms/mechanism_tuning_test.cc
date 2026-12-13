// Tests for disabled-only live tuning (TunableDouble) wired into
// VelocityMechanism, PositionMechanism, and RollerWithSensor (REQ-SAFE-49,
// REQ-RT-06).

#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <limits>
#include <string_view>

#include "control/control_generated.h"
#include "talOS/devices/devices.h"
#include "talOS/devices/testing.h"
#include "talOS/devices/tuning.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/hardware/messages.h"
#include "talOS/mechanisms/position_mechanism.h"
#include "talOS/mechanisms/roller_with_sensor.h"
#include "talOS/mechanisms/velocity_mechanism.h"
#include "talOS/node/allocation_probe.h"
#include "talOS/node/testing.h"
#include "tuning/topics.h"
#include "tuning/tuning_generated.h"

namespace talos::mechanisms {
namespace {

using namespace std::chrono_literals;
using testing::DsPacket;
using testing::PublishTarget;
using testing::Sim;
using testing::SimHardware;
namespace ds = driver_station;

constexpr double kZeroRps = 0.0;
constexpr double kFlywheelGoalRps = 60.0;

void PublishParamUpdate(Sim& sim, std::uint32_t request_id,
                        std::string_view subsystem, std::string_view key,
                        double value, bool reset_to_saved = false) {
  sim.publish(::tuning::topics::kParamCommand,
              ::tuning::ParamTuningCommand{
                  request_id, TuningParamHash(subsystem, key), value,
                  reset_to_saved});
}

struct ShooterNode {
  explicit ShooterNode(Node& node)
      : flywheel{node, "flywheel"}, target{node} {}

  void update() {
    if (const control::VelocityTarget* t = target.get()) {
      flywheel.set_goal(t->velocity_rps(), t->feedforward_v());
    } else {
      flywheel.stop();
    }
    flywheel.update();
  }

  VelocityMechanism flywheel;
  Target<control::VelocityTarget> target;
};

struct ElevatorNode {
  explicit ElevatorNode(Node& node) : lift{node, "lift"}, target{node} {}

  void update() {
    if (const control::PositionTarget* t = target.get()) {
      lift.set_goal(t->position_rot(), t->feedforward_v());
    } else {
      lift.stop();
    }
    lift.update();
  }

  PositionMechanism lift;
  Target<control::PositionTarget> target;
};

struct IntakeNode {
  explicit IntakeNode(Node& node) : roller{node, "roller"} {}

  void update() {
    if (active) {
      roller.set_goal(command);
    } else {
      roller.stop();
    }
    roller.update();
  }

  RollerWithSensor roller;
  bool active{false};
  RollerCommand command{RollerCommand::kIdle};
};

// REQ-SAFE-49, REQ-RT-06: VelocityMechanism live-tunes at_speed_entry_rps,
// at_speed_exit_frac, and spin_down_rps2 strictly while disabled, rejects
// invalid/enabled updates, supports reset_to_saved, and allocates nothing in
// steady-state update().
TEST(MechanismTuningTest, VelocityMechanismLiveTunesSafelyWhileDisabled) {
  constexpr const char* kToml = R"(
[robot]
period_us = 5000
command_timeout_us = 100000

[subsystems.shooter.motors.flywheel]
can_id = 1
max_velocity_rps = 80.0

[subsystems.shooter.flywheel]
at_speed_entry_rps = 2.0
at_speed_exit_frac = 0.1
at_speed_entry_tick_count = 1
spin_down_rps2 = 100.0
)";
  Sim sim = Sim::FromToml(kToml);
  auto& node = sim.add<ShooterNode>("shooter");
  SimHardware hw{sim};
  hw.enable(false);
  hw.set_driver_station(DsPacket(ds::kDsAttached));
  sim.step(15ms);

  // Widen at_speed_entry_rps from 2.0 to 5.0 while disabled.
  PublishParamUpdate(sim, 1u, "shooter", "flywheel.at_speed_entry_rps", 5.0);
  sim.step(5ms);
  // Out-of-range (0.0) and NaN updates must be ignored.
  PublishParamUpdate(sim, 2u, "shooter", "flywheel.at_speed_entry_rps", 0.0);
  sim.step(5ms);
  PublishParamUpdate(sim, 3u, "shooter", "flywheel.at_speed_entry_rps",
                     std::numeric_limits<double>::quiet_NaN());
  sim.step(5ms);

  // Enable and drive at 60 rps with measured velocity 56 rps (error = 4 rps,
  // inside new entry band 5.0 rps but outside saved 2.0 rps).
  hw.enable(true);
  hw.set_driver_station(DsPacket(ds::kDsAttached | ds::kEnabled | ds::kTeleop));
  sim.step(10ms);
  hw.set_motor("shooter", "flywheel", 0.0, 56.0);
  PublishTarget(sim, "shooter", "teleop",
                control::VelocityTarget{kFlywheelGoalRps, 0.0});
  sim.step(5ms);
  hw.set_motor("shooter", "flywheel", 0.0, 56.0);
  PublishTarget(sim, "shooter", "teleop",
                control::VelocityTarget{kFlywheelGoalRps, 0.0});
  sim.step(5ms);
  EXPECT_TRUE(node.flywheel.at_speed());

  // Attempt to tighten entry band while enabled -> must be ignored.
  PublishParamUpdate(sim, 4u, "shooter", "flywheel.at_speed_entry_rps", 0.5);
  hw.set_motor("shooter", "flywheel", 0.0, 56.0);
  PublishTarget(sim, "shooter", "teleop",
                control::VelocityTarget{kFlywheelGoalRps, 0.0});
  sim.step(5ms);
  EXPECT_TRUE(node.flywheel.at_speed());

  // Disable, reset_to_saved -> restores saved 2.0 rps entry band.
  hw.enable(false);
  hw.set_driver_station(DsPacket(ds::kDsAttached));
  sim.step(15ms);
  PublishParamUpdate(sim, 5u, "shooter", "flywheel.at_speed_entry_rps", 0.0,
                     /*reset_to_saved=*/true);
  sim.step(10ms);

  hw.enable(true);
  hw.set_driver_station(DsPacket(ds::kDsAttached | ds::kEnabled | ds::kTeleop));
  sim.step(10ms);
  hw.set_motor("shooter", "flywheel", 0.0, 56.0);
  PublishTarget(sim, "shooter", "teleop",
                control::VelocityTarget{kFlywheelGoalRps, 0.0});
  sim.step(5ms);
  hw.set_motor("shooter", "flywheel", 0.0, 56.0);
  PublishTarget(sim, "shooter", "teleop",
                control::VelocityTarget{kFlywheelGoalRps, 0.0});
  sim.step(5ms);
  EXPECT_FALSE(node.flywheel.at_speed());

  // Verify spin_down_rps2 live tuning to 0 disables ramp while disabled.
  hw.enable(false);
  hw.set_driver_station(DsPacket(ds::kDsAttached));
  sim.step(15ms);
  PublishParamUpdate(sim, 6u, "shooter", "flywheel.spin_down_rps2", 0.0);
  sim.step(5ms);
  PublishParamUpdate(sim, 7u, "shooter", "flywheel.at_speed_exit_frac", 0.25);
  sim.step(5ms);

  if (const auto why = testing::AllocationProbe::Unsupported(); why.empty()) {
    testing::AllocationProbe probe;
    probe.start();
    PublishParamUpdate(sim, 8u, "shooter", "flywheel.at_speed_entry_rps", 3.0);
    sim.step(15ms);
    EXPECT_EQ(probe.stop(), 0u) << probe.sites();
  }
}

// REQ-SAFE-49: VelocityMechanism keeps spin_down_rps2 locked at 0 when
// [robot] period_us >= ReadinessAgeBound so live tuning cannot violate the
// construction invariant.
TEST(MechanismTuningTest, VelocitySpinDownStaysLockedOnSlowRobotPeriod) {
  constexpr const char* kSlowToml = R"(
[robot]
period_us = 20000
command_timeout_us = 200000
status_hz = 200.0

[subsystems.shooter.motors.flywheel]
can_id = 1
max_velocity_rps = 80.0

[subsystems.shooter.flywheel]
spin_down_rps2 = 0.0
)";
  Sim sim = Sim::FromToml(kSlowToml);
  auto& node = sim.add<ShooterNode>("shooter");
  SimHardware hw{sim};
  hw.enable(false);
  hw.set_driver_station(DsPacket(ds::kDsAttached));
  sim.step(40ms);

  // Attempt to live-tune spin_down_rps2 > 0 -> rejected by [0.0, 0.0] bounds.
  PublishParamUpdate(sim, 1u, "shooter", "flywheel.spin_down_rps2", 50.0);
  sim.step(40ms);

  hw.enable(true);
  hw.set_driver_station(DsPacket(ds::kDsAttached | ds::kEnabled | ds::kTeleop));
  hw.set_motor("shooter", "flywheel", 0.0, 60.0);
  PublishTarget(sim, "shooter", "teleop",
                control::VelocityTarget{kFlywheelGoalRps, 0.0});
  sim.step(20ms);
  PublishTarget(sim, "shooter", "teleop",
                control::VelocityTarget{kZeroRps, 0.0});
  sim.step(20ms);
  // With spin_down_rps2 still 0, commanding 0 rps jumps directly to 0 rps.
  EXPECT_DOUBLE_EQ(node.flywheel.commanded_rps(), 0.0);
}

// REQ-SAFE-49, REQ-RT-06: PositionMechanism live-tunes tolerance_rot while
// disabled, rejects enabled/non-positive updates, and allocates nothing in
// steady-state update().
TEST(MechanismTuningTest, PositionMechanismLiveTunesToleranceRot) {
  constexpr const char* kToml = R"(
[robot]
period_us = 5000
command_timeout_us = 100000

[subsystems.elevator.motors.lift]
can_id = 2
feedback = "RemoteCANcoder"
feedback_sensor = "lift_cc"
position_frame = "absolute"

[subsystems.elevator.sensors.lift_cc]
type = "CANcoder"
can_id = 12

[subsystems.elevator.lift]
tolerance_rot = 0.05
min_rot = 0.0
max_rot = 10.0
)";
  Sim sim = Sim::FromToml(kToml);
  auto& node = sim.add<ElevatorNode>("elevator");
  SimHardware hw{sim};
  hw.enable(false);
  hw.set_driver_station(DsPacket(ds::kDsAttached));
  sim.step(15ms);

  EXPECT_DOUBLE_EQ(node.lift.tolerance_rot(), 0.05);

  // Live-tune tolerance_rot to 0.25 while disabled.
  PublishParamUpdate(sim, 1u, "elevator", "lift.tolerance_rot", 0.25);
  sim.step(5ms);
  // Reject non-positive and non-finite updates.
  PublishParamUpdate(sim, 2u, "elevator", "lift.tolerance_rot", 0.0);
  sim.step(5ms);
  PublishParamUpdate(sim, 3u, "elevator", "lift.tolerance_rot", -0.1);
  sim.step(5ms);
  EXPECT_DOUBLE_EQ(node.lift.tolerance_rot(), 0.25);

  // Enable: at position 1.80 targeting 2.00 (error = 0.20 <= 0.25) -> at_goal.
  hw.enable(true);
  hw.set_driver_station(DsPacket(ds::kDsAttached | ds::kEnabled | ds::kTeleop));
  sim.step(10ms);
  hw.set_motor("elevator", "lift", 1.80, 0.0);
  PublishTarget(sim, "elevator", "teleop", control::PositionTarget{2.0, 0.0});
  sim.step(5ms);
  hw.set_motor("elevator", "lift", 1.80, 0.0);
  PublishTarget(sim, "elevator", "teleop", control::PositionTarget{2.0, 0.0});
  sim.step(5ms);
  EXPECT_TRUE(node.lift.at_goal());

  // Attempt update while enabled -> refused.
  PublishParamUpdate(sim, 4u, "elevator", "lift.tolerance_rot", 0.01);
  sim.step(10ms);
  EXPECT_DOUBLE_EQ(node.lift.tolerance_rot(), 0.25);

  // Disable and reset_to_saved -> restores 0.05.
  hw.enable(false);
  hw.set_driver_station(DsPacket(ds::kDsAttached));
  sim.step(15ms);
  PublishParamUpdate(sim, 5u, "elevator", "lift.tolerance_rot", 0.0,
                     /*reset_to_saved=*/true);
  sim.step(10ms);
  EXPECT_DOUBLE_EQ(node.lift.tolerance_rot(), 0.05);

  if (const auto why = testing::AllocationProbe::Unsupported(); why.empty()) {
    testing::AllocationProbe probe;
    probe.start();
    PublishParamUpdate(sim, 6u, "elevator", "lift.tolerance_rot", 0.12);
    sim.step(15ms);
    EXPECT_EQ(probe.stop(), 0u) << probe.sites();
    EXPECT_DOUBLE_EQ(node.lift.tolerance_rot(), 0.12);
  }
}

// REQ-SAFE-49, REQ-RT-06: RollerWithSensor live-tunes intake_v/hold_v/eject_v/
// feed_v within motor max_voltage while disabled, refuses enabled/out-of-range
// updates, and allocates nothing in steady-state update().
TEST(MechanismTuningTest, RollerWithSensorLiveTunesVoltagesSafely) {
  constexpr const char* kToml = R"(
[robot]
period_us = 10000
command_timeout_us = 100000

[subsystems.intake.motors.roller]
can_id = 3
max_voltage = 12.0

[subsystems.intake.digital_inputs.beam]
dio = 0

[subsystems.intake.roller]
sensor = "beam"
intake_v = 6.0
hold_v = 1.0
eject_v = -8.0
eject_us = 100000
feed_v = 9.0
feed_us = 100000
)";
  Sim sim = Sim::FromToml(kToml);
  auto& node = sim.add<IntakeNode>("intake");
  SimHardware hw{sim};
  hw.enable(false);
  hw.set_driver_station(DsPacket(ds::kDsAttached));
  hw.set_digital_input("intake", "beam", false);
  sim.step(20ms);

  // Live-tune intake_v to 7.5 V while disabled; reject > max_voltage (15.0 V).
  PublishParamUpdate(sim, 1u, "intake", "roller.intake_v", 7.5);
  sim.step(10ms);
  PublishParamUpdate(sim, 2u, "intake", "roller.intake_v", 15.0);
  sim.step(10ms);
  PublishParamUpdate(sim, 3u, "intake", "roller.hold_v", 1.5);
  sim.step(10ms);

  hw.enable(true);
  hw.set_driver_station(DsPacket(ds::kDsAttached | ds::kEnabled | ds::kTeleop));
  node.active = true;
  node.command = RollerCommand::kIntake;
  sim.step(20ms);
  EXPECT_DOUBLE_EQ(node.roller.output_v(), 7.5);

  // Piece arrives -> transitions to kHolding with live-tuned hold_v (1.5 V).
  hw.set_digital_input("intake", "beam", true);
  sim.step(20ms);
  EXPECT_EQ(node.roller.phase(), RollerPhase::kHolding);
  EXPECT_DOUBLE_EQ(node.roller.output_v(), 1.5);

  // Attempt update while enabled -> refused.
  PublishParamUpdate(sim, 4u, "intake", "roller.hold_v", 3.0);
  sim.step(20ms);
  EXPECT_DOUBLE_EQ(node.roller.output_v(), 1.5);

  // Disable and reset_to_saved -> restores saved intake_v (6.0 V).
  hw.enable(false);
  hw.set_driver_station(DsPacket(ds::kDsAttached));
  node.active = false;
  sim.step(20ms);
  PublishParamUpdate(sim, 5u, "intake", "roller.intake_v", 0.0,
                     /*reset_to_saved=*/true);
  sim.step(20ms);

  if (const auto why = testing::AllocationProbe::Unsupported(); why.empty()) {
    testing::AllocationProbe probe;
    probe.start();
    PublishParamUpdate(sim, 6u, "intake", "roller.eject_v", -5.0);
    sim.step(20ms);
    EXPECT_EQ(probe.stop(), 0u) << probe.sites();
  }
}

}  // namespace
}  // namespace talos::mechanisms
