#include "frc/driver/driver_controls.h"

#include <gtest/gtest.h>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>

#include "drivetrain/drive_message_generated.h"
#include "drivetrain/topics.h"
#include "frc/driver/teleop_drive.h"
#include "talOS/devices/testing.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/node/allocation_probe.h"
#include "talOS/node/testing.h"
#include "talOS/process/test_support.h"

namespace driver {
namespace {

using namespace std::chrono_literals;
namespace ds = talos::driver_station;
using talos::testing::LatestTarget;
using talos::testing::Sim;
using talos::testing::SimHardware;
using talos::testing::ThrowsContaining;

constexpr double kMaxLinearMps = 4.0;
constexpr double kMaxAngularRadps = 6.0;
constexpr double kQuarterTurnRad = std::numbers::pi / 2.0;
constexpr std::uint32_t kTeleopEnabled =
    ds::kEnabled | ds::kTeleop | ds::kDsAttached;

std::string DriverToml(std::string_view keys = "") {
  return "[robot]\nperiod_us = 5000\ncommand_timeout_us = 100000\n\n"
         "[subsystems.mechanism.motors.unused]\ncan_id = 1\n\n"
         "[subsystems.driver]\nperiod_us = 20000\n" +
         std::string{keys} + "\n";
}

drivetrain::DrivetrainState HeadingState(double yaw_rad) {
  return {0, true, true, true, 0, 0, 0.0, yaw_rad, {}, {}, {}, {}};
}

std::uint32_t ButtonMask(int button_id) {
  return std::uint32_t{1} << (button_id - 1);
}

struct ControlsProbeNode {
  explicit ControlsProbeNode(talos::Node& node)
      : controls{ReadDriverControls(node)} {}
  DriverControls controls;
};

struct ConfigDrivenDriverNode {
  explicit ConfigDrivenDriverNode(talos::Node& node)
      : controls{ReadDriverControls(node)},
        drive{node},
        chassis{node, "drivetrain", "teleop", drive.arming()},
        driver_station{node, [this] { OnDriver(); }} {}

  void update() { drive.OnTick(driver_station.connected()).Apply(chassis); }

  void OnDriver() {
    last_input = BuildTeleopDriveInput(driver_station, controls, overrides);
    drive.Step(last_input).Apply(chassis);
  }

  DriverControls controls;
  TeleopDriveOverrides overrides{};
  TeleopDriveInput last_input{};
  TeleopDrive drive;
  talos::TargetLane<drivetrain::ChassisTarget> chassis;
  talos::DriverStation driver_station;
};

// REQ-CONTRACT-18: ReadDriverControls returns safe documented defaults when no
// control parameters are configured in TOML.
TEST(DriverControlsTest, DefaultsWhenUnconfigured) {
  Sim sim = Sim::FromToml(DriverToml());
  const auto& probe = sim.add<ControlsProbeNode>("driver");
  EXPECT_EQ(probe.controls.port, 0);
  EXPECT_EQ(probe.controls.forward_axis_index, 1);
  EXPECT_EQ(probe.controls.strafe_axis_index, 0);
  EXPECT_EQ(probe.controls.turn_axis_index, 2);
  EXPECT_TRUE(probe.controls.invert_forward);
  EXPECT_TRUE(probe.controls.invert_strafe);
  EXPECT_TRUE(probe.controls.invert_turn);
  EXPECT_EQ(probe.controls.rezero_button_id, 4);
  EXPECT_EQ(probe.controls.slow_mode_button_id, 0);
  EXPECT_DOUBLE_EQ(probe.controls.slow_mode_linear_scale, 0.35);
  EXPECT_DOUBLE_EQ(probe.controls.slow_mode_angular_scale, 0.35);
  EXPECT_EQ(probe.controls.robot_relative_button_id, 0);
}

// REQ-CONTRACT-18: ReadDriverControls accepts both numeric IDs and
// case-insensitive symbolic Xbox button/axis names, plus boundary values.
TEST(DriverControlsTest, ParsesSymbolicAndNumericOverrides) {
  Sim sym_sim = Sim::FromToml(DriverToml(R"(
port = 2
forward_axis_index = "left_y"
strafe_axis_index = "LEFT_X"
turn_axis_index = "Right_X"
invert_forward = false
invert_strafe = false
invert_turn = false
rezero_button_id = "start"
slow_mode_button_id = "LB"
slow_mode_linear_scale = 0.25
slow_mode_angular_scale = 0.5
robot_relative_button_id = "Right_Bumper"
)"));
  const auto& sym = sym_sim.add<ControlsProbeNode>("driver").controls;
  EXPECT_EQ(sym.port, 2);
  EXPECT_EQ(sym.forward_axis_index, 1);
  EXPECT_EQ(sym.strafe_axis_index, 0);
  EXPECT_EQ(sym.turn_axis_index, 4);
  EXPECT_FALSE(sym.invert_forward);
  EXPECT_FALSE(sym.invert_strafe);
  EXPECT_FALSE(sym.invert_turn);
  EXPECT_EQ(sym.rezero_button_id, 8);
  EXPECT_EQ(sym.slow_mode_button_id, 5);
  EXPECT_DOUBLE_EQ(sym.slow_mode_linear_scale, 0.25);
  EXPECT_DOUBLE_EQ(sym.slow_mode_angular_scale, 0.5);
  EXPECT_EQ(sym.robot_relative_button_id, 6);

  Sim bounds_sim = Sim::FromToml(DriverToml(R"(
port = 5
forward_axis_index = 11
strafe_axis_index = 0
turn_axis_index = 5
rezero_button_id = 0
slow_mode_button_id = -1
robot_relative_button_id = 32
slow_mode_linear_scale = 1.0
slow_mode_angular_scale = 1
)"));
  const auto& b = bounds_sim.add<ControlsProbeNode>("driver").controls;
  EXPECT_EQ(b.port, 5);
  EXPECT_EQ(b.forward_axis_index, 11);
  EXPECT_EQ(b.strafe_axis_index, 0);
  EXPECT_EQ(b.turn_axis_index, 5);
  EXPECT_LE(b.rezero_button_id, 0);
  EXPECT_LE(b.slow_mode_button_id, 0);
  EXPECT_EQ(b.robot_relative_button_id, 32);
  EXPECT_DOUBLE_EQ(b.slow_mode_linear_scale, 1.0);
  EXPECT_DOUBLE_EQ(b.slow_mode_angular_scale, 1.0);
}

// REQ-CONTRACT-18: ReadDriverControls fails closed at startup on every
// out-of-range, non-finite, wrong-type, or unknown symbolic parameter.
TEST(DriverControlsTest, RejectsInvalidParameters) {
  const struct {
    const char* key;
    const char* setting;
  } rows[] = {
      {"port", "port = -1"},
      {"port", "port = 6"},
      {"port", "port = \"0\""},
      {"forward_axis_index", "forward_axis_index = -1"},
      {"forward_axis_index", "forward_axis_index = 12"},
      {"forward_axis_index", "forward_axis_index = \"UNKNOWN\""},
      {"forward_axis_index", "forward_axis_index = 1.5"},
      {"strafe_axis_index", "strafe_axis_index = -1"},
      {"strafe_axis_index", "strafe_axis_index = \"0\""},
      {"turn_axis_index", "turn_axis_index = 12"},
      {"turn_axis_index", "turn_axis_index = true"},
      {"invert_forward", "invert_forward = \"yes\""},
      {"invert_strafe", "invert_strafe = 1"},
      {"invert_turn", "invert_turn = 0"},
      {"rezero_button_id", "rezero_button_id = 33"},
      {"rezero_button_id", "rezero_button_id = \"UNKNOWN\""},
      {"rezero_button_id", "rezero_button_id = 1.5"},
      {"slow_mode_button_id", "slow_mode_button_id = 33"},
      {"slow_mode_button_id", "slow_mode_button_id = \"5\""},
      {"robot_relative_button_id", "robot_relative_button_id = 33"},
      {"robot_relative_button_id", "robot_relative_button_id = false"},
      {"slow_mode_linear_scale", "slow_mode_linear_scale = 0.0"},
      {"slow_mode_linear_scale", "slow_mode_linear_scale = -0.2"},
      {"slow_mode_linear_scale", "slow_mode_linear_scale = 1.01"},
      {"slow_mode_linear_scale", "slow_mode_linear_scale = nan"},
      {"slow_mode_linear_scale", "slow_mode_linear_scale = inf"},
      {"slow_mode_angular_scale", "slow_mode_angular_scale = 0.0"},
      {"slow_mode_angular_scale", "slow_mode_angular_scale = -0.1"},
      {"slow_mode_angular_scale", "slow_mode_angular_scale = 1.5"},
      {"slow_mode_angular_scale", "slow_mode_angular_scale = nan"},
  };
  for (const auto& row : rows) {
    SCOPED_TRACE(row.setting);
    Sim sim = Sim::FromToml(DriverToml(row.setting));
    EXPECT_TRUE(ThrowsContaining<std::invalid_argument>(
        [&] { sim.add<ControlsProbeNode>("driver"); }, row.key));
  }
}

// REQ-SAFE-02, REQ-SAFE-13, REQ-SAFE-14, REQ-CONTRACT-18: BuildTeleopDriveInput
// applies configured port, axes, inversions, slow-mode scaling, robot-relative
// hold override, rezero button, and fail-closed e-stop gating.
TEST(DriverControlsTest, BuildTeleopDriveInputDrivesAndFailsClosedOnEstop) {
  Sim sim = Sim::FromToml(DriverToml(R"(
deadband_frac = 0.05
field_oriented = true
port = 1
forward_axis_index = "LEFT_Y"
strafe_axis_index = "LEFT_X"
turn_axis_index = "RIGHT_X"
invert_forward = true
invert_strafe = false
invert_turn = true
rezero_button_id = "Y"
slow_mode_button_id = "LB"
slow_mode_linear_scale = 0.25
slow_mode_angular_scale = 0.5
robot_relative_button_id = "RB"
)"));
  auto& drv = sim.add<ConfigDrivenDriverNode>("driver");
  SimHardware hw{sim};

  auto make_pkt = [&](std::uint32_t flags, float lx, float ly, float rx,
                      std::uint32_t buttons = 0,
                      ds::Alliance alliance = ds::Alliance::kBlue) {
    ds::DriverStationData data{};
    data.fms.flags = flags;
    data.fms.alliance = alliance;
    auto& stick = data.joysticks[1];
    stick.connected = true;
    stick.axis_count = 6;
    stick.button_count = 10;
    stick.axes[0] = lx;
    stick.axes[1] = ly;
    stick.axes[4] = rx;
    stick.buttons = buttons;
    return data;
  };

  // Arm with fresh heading at +90 deg (facing field +Y).
  sim.publish(drivetrain::topics::kState, HeadingState(kQuarterTurnRad));
  hw.set_driver_station(make_pkt(kTeleopEnabled, 0.0f, 0.0f, 0.0f));
  sim.step(20ms);

  // Full forward (ly=-1, inverted -> +1) in field frame at yaw=+pi/2 drives
  // robot -Y; full turn (rx=-1, inverted -> +1) commands +max angular.
  hw.set_driver_station(make_pkt(kTeleopEnabled, 0.0f, -1.0f, -1.0f));
  sim.step(20ms);
  auto lane = LatestTarget<drivetrain::ChassisTarget>(sim, "drivetrain",
                                                      "teleop");
  ASSERT_TRUE(lane.has_value() && lane->active != 0);
  EXPECT_NEAR(lane->message.vx_mps(), 0.0, 1e-9);
  EXPECT_NEAR(lane->message.vy_mps(), -kMaxLinearMps, 1e-9);
  EXPECT_NEAR(lane->message.omega_radps(), kMaxAngularRadps, 1e-9);
  EXPECT_FALSE(drv.last_input.field_oriented_override.has_value());

  // Non-inverted strafe (invert_strafe = false): lx = +1 maps to +y_norm (+1),
  // which in robot-relative mode drives robot +Y.
  hw.set_driver_station(
      make_pkt(kTeleopEnabled, 1.0f, 0.0f, 0.0f, ButtonMask(6)));
  sim.step(20ms);
  lane = LatestTarget<drivetrain::ChassisTarget>(sim, "drivetrain", "teleop");
  ASSERT_TRUE(lane.has_value() && lane->active != 0);
  EXPECT_NEAR(lane->message.vx_mps(), 0.0, 1e-9);
  EXPECT_NEAR(lane->message.vy_mps(), kMaxLinearMps, 1e-9);

  // Hold slow mode (LB = button 5) + robot-relative (RB = button 6):
  // linear scales by 0.25, angular scales by 0.5, and robot-relative override
  // drives robot +X instead of rotating by yaw.
  const std::uint32_t slow_and_rel = ButtonMask(5) | ButtonMask(6);
  hw.set_driver_station(
      make_pkt(kTeleopEnabled, 0.0f, -1.0f, -1.0f, slow_and_rel));
  sim.step(20ms);
  lane = LatestTarget<drivetrain::ChassisTarget>(sim, "drivetrain", "teleop");
  ASSERT_TRUE(lane.has_value() && lane->active != 0);
  EXPECT_NEAR(lane->message.vx_mps(), 0.25 * kMaxLinearMps, 1e-9);
  EXPECT_NEAR(lane->message.vy_mps(), 0.0, 1e-9);
  EXPECT_NEAR(lane->message.omega_radps(), 0.5 * kMaxAngularRadps, 1e-9);
  ASSERT_TRUE(drv.last_input.field_oriented_override.has_value());
  EXPECT_FALSE(*drv.last_input.field_oriented_override);

  // Press rezero (Y = button 4) without robot-relative: current yaw (+pi/2)
  // becomes driver forward (+X).
  sim.publish(drivetrain::topics::kState, HeadingState(kQuarterTurnRad));
  hw.set_driver_station(
      make_pkt(kTeleopEnabled, 0.0f, -1.0f, 0.0f, ButtonMask(4)));
  sim.step(20ms);
  lane = LatestTarget<drivetrain::ChassisTarget>(sim, "drivetrain", "teleop");
  ASSERT_TRUE(lane.has_value() && lane->active != 0);
  EXPECT_NEAR(lane->message.vx_mps(), kMaxLinearMps, 1e-9);
  EXPECT_NEAR(lane->message.vy_mps(), 0.0, 1e-9);
  EXPECT_TRUE(drv.last_input.rezero_pressed);

  // E-stop fails closed even if kEnabled and kTeleop bits remain set.
  hw.set_driver_station(
      make_pkt(kTeleopEnabled | ds::kEStop, 0.0f, -1.0f, 0.0f));
  sim.step(20ms);
  EXPECT_FALSE(drv.last_input.ds_enabled);
  lane = LatestTarget<drivetrain::ChassisTarget>(sim, "drivetrain", "teleop");
  ASSERT_TRUE(lane.has_value());
  EXPECT_EQ(lane->active, 0);
}

// REQ-SAFE-13, REQ-RT-06: disabled button IDs stay inactive, invalid manual
// ports fail closed without throwing, and steady-state BuildTeleopDriveInput
// allocates nothing.
TEST(DriverControlsTest, DisabledButtonsOutOfRangePortAndZeroAllocations) {
  Sim sim = Sim::FromToml(DriverToml(R"(
deadband_frac = 0.05
field_oriented = false
rezero_button_id = 0
slow_mode_button_id = 0
robot_relative_button_id = 0
)"));
  auto& drv = sim.add<ConfigDrivenDriverNode>("driver");
  SimHardware hw{sim};

  ds::DriverStationData pkt{};
  pkt.fms.flags = kTeleopEnabled;
  pkt.fms.alliance = ds::Alliance::kRed;
  pkt.joysticks[0].connected = true;
  pkt.joysticks[0].axis_count = 4;
  pkt.joysticks[0].button_count = 12;
  pkt.joysticks[0].axes[1] = 0.0f;
  pkt.joysticks[0].buttons = 0xFFFFFFFFu;
  hw.set_driver_station(pkt);
  sim.step(20ms);

  // All buttons held, but all optional bindings are disabled (<= 0).
  EXPECT_FALSE(drv.last_input.rezero_pressed);
  EXPECT_DOUBLE_EQ(drv.last_input.linear_scale, 1.0);
  EXPECT_DOUBLE_EQ(drv.last_input.angular_scale, 1.0);
  EXPECT_FALSE(drv.last_input.field_oriented_override.has_value());
  EXPECT_TRUE(drv.last_input.alliance_red);

  // Forward stick with all buttons held drives at full unscaled speed.
  pkt.joysticks[0].axes[1] = -1.0f;
  hw.set_driver_station(pkt);
  sim.step(20ms);
  auto lane = LatestTarget<drivetrain::ChassisTarget>(sim, "drivetrain",
                                                      "teleop");
  ASSERT_TRUE(lane.has_value() && lane->active != 0);
  EXPECT_NEAR(lane->message.vx_mps(), kMaxLinearMps, 1e-9);

  // Allocation-free steady-state evaluation (REQ-RT-06).
  if (talos::testing::AllocationProbe::Unsupported().empty()) {
    talos::testing::AllocationProbe probe;
    probe.start();
    sim.step(60ms);
    EXPECT_EQ(probe.stop(), 0u) << probe.sites();
  }

  // Out-of-range port manually mutated fails closed without throwing.
  drv.controls.port = static_cast<int>(ds::kMaxJoysticks);
  sim.step(20ms);
  EXPECT_FALSE(drv.last_input.stick_connected);
  lane = LatestTarget<drivetrain::ChassisTarget>(sim, "drivetrain", "teleop");
  ASSERT_TRUE(lane.has_value());
  EXPECT_EQ(lane->active, 0);
}

}  // namespace
}  // namespace driver
