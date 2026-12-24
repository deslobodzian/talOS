#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "autonomous/autonomous_message_generated.h"
#include "autonomous/topics.h"
#include "control/control_generated.h"
#include "frc/autonomous/action.h"
#include "frc/autonomous/auto_coordinator.h"
#include "frc/autonomous/autonomous_test_support.h"
#include "frc/autonomous/drive_controller.h"
#include "frc/autonomous/progress.h"
#include "frc/autonomous/routine_runner.h"
#include "frc/trajectory/spatial_path.h"
#include "frc/trajectory/swerve_dynamics.h"
#include "geometry/geometry_generated.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/devices/devices.h"
#include "talOS/devices/testing.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/geometry/se2.h"
#include "talOS/node/allocation_probe.h"
#include "talOS/node/node.h"
#include "talOS/node/testing.h"

namespace frc::autonomous {
namespace {

using namespace std::chrono_literals;
namespace ds = talos::driver_station;
using namespace frc::autonomous::testing;

class CountingAction final : public AutoAction {
 public:
  explicit CountingAction(int ticks_to_finish = 0)
      : ticks_to_finish_(ticks_to_finish) {}

  void Start(const ActionContext& /*ctx*/) override {
    ++starts;
    ticks_in_run = 0;
  }

  ActionStatus Step(const ActionContext& ctx) override {
    ++steps;
    ++ticks_in_run;
    if (override_tag.has_value()) {
      ctx.SetPhaseTag(*override_tag);
    }
    if (ticks_to_finish_ > 0 && ticks_in_run >= ticks_to_finish_) {
      return ActionStatus::kSucceeded;
    }
    return ActionStatus::kRunning;
  }

  void Cancel(const ActionContext& /*ctx*/) override { ++cancels; }

  int starts = 0;
  int steps = 0;
  int cancels = 0;
  int ticks_in_run = 0;
  std::optional<std::uint8_t> override_tag;

 private:
  int ticks_to_finish_ = 0;
};

frc::trajectory::SpatialPath MakeStraightPath(
    double length_m = 4.0,
    std::vector<frc::trajectory::SpatialEventMarker> markers = {}) {
  const std::vector<frc::trajectory::SpatialWaypoint> wps = {
      {.x_m = 1.0,
       .y_m = 2.0,
       .yaw_rad = 0.0,
       .corridor_m = 0.30,
       .stop = true},
      {.x_m = 1.0 + length_m,
       .y_m = 2.0,
       .yaw_rad = 0.0,
       .corridor_m = 0.30,
       .stop = true},
  };
  const frc::trajectory::SpatialSpeedLimits limits{
      .max_linear_mps = 5.0,
      .max_linear_accel_mps2 = 6.0,
      .max_centripetal_accel_mps2 = 6.0,
  };
  return frc::trajectory::SpatialPath::FromWaypoints(wps, {}, {}, markers,
                                                     limits, 0.05);
}

struct VelocitySubsystemNode {
  explicit VelocitySubsystemNode(talos::Node& node)
      : target(node),
        state_pub(node.publish<control::VelocityState>("state")) {}

  void update() {
    const control::VelocityTarget* cmd = target.get();
    seen = cmd != nullptr ? std::optional<control::VelocityTarget>{*cmd}
                          : std::nullopt;
    state_pub.send(state_to_publish);
  }

  talos::Target<control::VelocityTarget> target;
  talos::Publisher<control::VelocityState> state_pub;
  std::optional<control::VelocityTarget> seen;
  control::VelocityState state_to_publish{};
};

struct PhaseTestNodeConfig {
  std::string progress_object;
  bool auto_register_dynamic = true;
  std::optional<std::uint8_t> custom_tag;
  std::optional<std::uint8_t> dynamic_override_tag;
  int custom_ticks = 0;
};

PhaseTestNodeConfig* g_pending_cfg = nullptr;

struct ScopedPhaseTestNodeConfig {
  explicit ScopedPhaseTestNodeConfig(PhaseTestNodeConfig cfg)
      : owned(std::move(cfg)) {
    prev = g_pending_cfg;
    g_pending_cfg = &owned;
  }
  ~ScopedPhaseTestNodeConfig() { g_pending_cfg = prev; }
  PhaseTestNodeConfig owned;
  PhaseTestNodeConfig* prev = nullptr;
};

struct CoordinatorFeatureNode {
  explicit CoordinatorFeatureNode(talos::Node& n)
      : node(n),
        pose(n.subscribe<geometry::PoseEstimate>("/pose_estimator/state")),
        ds(n),
        coordinator(
            n, MakeOptions(g_pending_cfg != nullptr ? *g_pending_cfg
                                                    : PhaseTestNodeConfig{})) {}

  AutoCoordinatorOptions MakeOptions(const PhaseTestNodeConfig& cfg) {
    AutoCoordinatorOptions opts{};
    opts.progress_object = cfg.progress_object;
    opts.auto_register_dynamic_actions = cfg.auto_register_dynamic;
    opts.register_actions = [this, cfg](ActionRegistry& reg) {
      auto act = std::make_unique<CountingAction>(cfg.custom_ticks);
      act->override_tag = cfg.dynamic_override_tag;
      custom_action = act.get();
      const ActionId id = reg.Register("custom_act", "Custom test action",
                                       std::move(act), "mechanism");
      if (cfg.custom_tag.has_value()) {
        reg.SetPhaseTag(id, *cfg.custom_tag);
      }
    };
    return opts;
  }

  void update() {
    last_result = coordinator.Step(ds, pose, node.now(), supply_voltage_v);
  }

  talos::Node& node;
  talos::Subscription<geometry::PoseEstimate> pose;
  talos::DriverStation ds;
  CountingAction* custom_action = nullptr;
  std::optional<double> supply_voltage_v;
  AutoStepResult last_result{};
  AutoCoordinator coordinator;
};

std::string MakeFullDynamicsToml(std::string_view auto_toml,
                                 std::string_view extra_sim = "",
                                 std::string_view motor_type = "kraken_x60") {
  return std::string{R"(
[robot]
period_us = 5000
command_timeout_us = 100000

[field]
length_m = 16.0
width_m = 8.0

[simulation]
wheel_radius_m = 0.0508
[simulation.chassis]
mass_kg = 58.0
moment_of_inertia_kg_m2 = 6.2
traction_coefficient = 1.1
cg_height_m = 0.25
[simulation.battery]
nominal_voltage_v = 12.6
internal_resistance_ohm = 0.018
base_current_a = 8.0
brownout_voltage_v = 6.75
)"} + std::string{extra_sim} +
         R"(
[subsystems.drivetrain]
period_us = 5000
max_steer_radps = 22.0
[subsystems.drivetrain.geometry]
wheel_radius_m = 0.0508
modules = [
  { x_m = 0.30, y_m = 0.30, drive = "fl_drive" },
  { x_m = 0.30, y_m = -0.30, drive = "fr_drive" },
  { x_m = -0.30, y_m = 0.30, drive = "rl_drive" },
  { x_m = -0.30, y_m = -0.30, drive = "rr_drive" },
]
[subsystems.drivetrain.motors.fl_drive]
can_id = 1
motor_type = ")" +
         std::string{motor_type} + R"("
sensor_to_mechanism_ratio = 6.75
stator_limit_a = 80.0
supply_limit_a = 45.0
max_voltage = 12.0
max_velocity_rps = 14.5
[subsystems.drivetrain.motors.fr_drive]
can_id = 2
motor_type = ")" +
         std::string{motor_type} + R"("
sensor_to_mechanism_ratio = 6.75
stator_limit_a = 80.0
supply_limit_a = 45.0
max_voltage = 12.0
max_velocity_rps = 14.0
[subsystems.drivetrain.motors.rl_drive]
can_id = 3
motor_type = ")" +
         std::string{motor_type} + R"("
sensor_to_mechanism_ratio = 6.75
stator_limit_a = 80.0
supply_limit_a = 45.0
max_voltage = 12.0
max_velocity_rps = 14.5
[subsystems.drivetrain.motors.rr_drive]
can_id = 4
motor_type = ")" +
         std::string{motor_type} + R"("
sensor_to_mechanism_ratio = 6.75
stator_limit_a = 80.0
supply_limit_a = 45.0
max_voltage = 12.0
max_velocity_rps = 14.5

[subsystems.autonomous]
period_us = 20000
)" + std::string{auto_toml} +
         "\n";
}

// ============================================================================
// Deliverable 1: Phase::RUNNING / Phase::WAIT and PhaseFromTag fail-closed
// ============================================================================

// REQ-CONTRACT-18
// REQ-SAFE-31
TEST(AutoCoordinatorPhaseTest, WaitAndUntaggedActionsDoNotTripDriveTimeout) {
  ScopedShmObject shm;
  auto sim = talos::testing::Sim::FromToml(R"(
[robot]
period_us = 5000
command_timeout_us = 100000
[subsystems.mechanism.motors.actuator]
can_id = 1
[subsystems.autonomous]
period_us = 20000
routines = ["wait_custom_drive"]
default_routine = "wait_custom_drive"
drive_timeout_s = 0.20
[subsystems.autonomous.pose.far]
x_m = 12.0
y_m = 2.0
yaw_rad = 0.0
[subsystems.autonomous.routine.wait_custom_drive]
steps = [
  "wait 0.40",
  "do custom_act",
  "drive_to far",
]
)");
  ScopedPhaseTestNodeConfig guard{PhaseTestNodeConfig{
      .progress_object = shm.name(),
      .custom_ticks = 20,  // 0.40 s > drive_timeout_s (0.20 s)
  }};
  auto& node = sim.add<CoordinatorFeatureNode>("autonomous");
  talos::testing::SimHardware hw{sim};

  hw.set_driver_station(talos::testing::DsPacket(0));
  sim.step(kTickPeriod);
  ASSERT_EQ(node.last_result.phase, ::autonomous::Phase::IDLE);

  // Arm into `wait 0.40`: must report Phase::WAIT, stay armed, and survive past
  // drive_timeout_s (0.20 s) without aborting.
  hw.set_driver_station(
      talos::testing::DsPacket(ds::kEnabled | ds::kAutonomous));
  PublishPose(sim, 1.0, 2.0, 0.0);
  sim.step(kTickPeriod);
  EXPECT_EQ(node.last_result.phase, ::autonomous::Phase::WAIT);
  EXPECT_TRUE(node.coordinator.armed());
  EXPECT_TRUE(node.last_result.active);

  for (int i = 0; i < 15; ++i) {  // 300 ms > 200 ms drive_timeout_s
    PublishPose(sim, 1.0, 2.0, 0.0);
    sim.step(kTickPeriod);
    EXPECT_EQ(node.last_result.phase, ::autonomous::Phase::WAIT);
    EXPECT_TRUE(node.coordinator.armed());
  }

  // Finish wait -> enters untagged `do custom_act`, reporting Phase::RUNNING
  // and also surviving past drive_timeout_s (0.20 s) without aborting.
  for (int i = 0; i < 10; ++i) {
    PublishPose(sim, 1.0, 2.0, 0.0);
    sim.step(kTickPeriod);
    if (node.last_result.phase == ::autonomous::Phase::RUNNING) break;
  }
  ASSERT_EQ(node.last_result.phase, ::autonomous::Phase::RUNNING);
  EXPECT_TRUE(node.coordinator.armed());

  for (int i = 0; i < 15; ++i) {  // 300 ms > 200 ms drive_timeout_s
    PublishPose(sim, 1.0, 2.0, 0.0);
    sim.step(kTickPeriod);
    EXPECT_EQ(node.last_result.phase, ::autonomous::Phase::RUNNING);
  }

  // Finish custom_act -> enters `drive_to far` (Phase::DRIVE), which now arms
  // drive_timeout_s fresh and aborts cleanly after 200 ms.
  for (int i = 0; i < 10; ++i) {
    PublishPose(sim, 1.0, 2.0, 0.0);
    sim.step(kTickPeriod);
    if (node.last_result.phase == ::autonomous::Phase::DRIVE) break;
  }
  ASSERT_EQ(node.last_result.phase, ::autonomous::Phase::DRIVE);
  EXPECT_TRUE(node.last_result.drive.active);

  for (int i = 0; i < 12; ++i) {
    PublishPose(sim, 1.0, 2.0, 0.0);
    sim.step(kTickPeriod);
  }
  EXPECT_EQ(node.last_result.phase, ::autonomous::Phase::ABORTED);
  EXPECT_FALSE(node.last_result.active);
}

// REQ-CONTRACT-18
// REQ-SAFE-31
TEST(AutoCoordinatorPhaseTest,
     ExplicitRunningWaitTagsPassThroughAndInvalidOrLifecycleTagsAbort) {
  const std::uint8_t kPassTags[] = {
      static_cast<std::uint8_t>(::autonomous::Phase::RUNNING),
      static_cast<std::uint8_t>(::autonomous::Phase::WAIT),
  };
  for (const std::uint8_t tag : kPassTags) {
    ScopedShmObject shm;
    auto sim = talos::testing::Sim::FromToml(R"(
[robot]
period_us = 5000
command_timeout_us = 100000
[subsystems.mechanism.motors.actuator]
can_id = 1
[subsystems.autonomous]
period_us = 20000
routines = ["r"]
[subsystems.autonomous.routine.r]
steps = ["do custom_act"]
)");
    ScopedPhaseTestNodeConfig guard{PhaseTestNodeConfig{
        .progress_object = shm.name(),
        .custom_tag = tag,
    }};
    auto& node = sim.add<CoordinatorFeatureNode>("autonomous");
    talos::testing::SimHardware hw{sim};
    hw.set_driver_station(talos::testing::DsPacket(0));
    sim.step(kTickPeriod);
    hw.set_driver_station(
        talos::testing::DsPacket(ds::kEnabled | ds::kAutonomous));
    sim.step(kTickPeriod);
    EXPECT_EQ(node.last_result.phase, static_cast<::autonomous::Phase>(tag));
    EXPECT_TRUE(node.last_result.active);
    EXPECT_TRUE(node.coordinator.armed());
  }

  // Out-of-range tags and coordinator lifecycle states fail closed to ABORTED.
  const std::uint8_t kRejectTags[] = {
      static_cast<std::uint8_t>(::autonomous::Phase::IDLE),
      static_cast<std::uint8_t>(::autonomous::Phase::HOLD),
      static_cast<std::uint8_t>(::autonomous::Phase::INHIBITED),
      9u,
      255u,
  };
  for (const std::uint8_t bad_tag : kRejectTags) {
    ScopedShmObject shm;
    auto sim = talos::testing::Sim::FromToml(R"(
[robot]
period_us = 5000
command_timeout_us = 100000
[subsystems.mechanism.motors.actuator]
can_id = 1
[subsystems.autonomous]
period_us = 20000
routines = ["r"]
[subsystems.autonomous.routine.r]
steps = ["do custom_act"]
)");
    ScopedPhaseTestNodeConfig guard{PhaseTestNodeConfig{
        .progress_object = shm.name(),
        .dynamic_override_tag = bad_tag,
    }};
    auto& node = sim.add<CoordinatorFeatureNode>("autonomous");
    talos::testing::SimHardware hw{sim};
    hw.set_driver_station(talos::testing::DsPacket(0));
    sim.step(kTickPeriod);
    hw.set_driver_station(
        talos::testing::DsPacket(ds::kEnabled | ds::kAutonomous));
    sim.step(kTickPeriod);
    EXPECT_EQ(node.last_result.phase, ::autonomous::Phase::ABORTED)
        << "tag=" << static_cast<int>(bad_tag);
    EXPECT_FALSE(node.last_result.active);
    EXPECT_EQ(node.custom_action->cancels, 1);
  }
}

// ============================================================================
// Deliverable 2: supply_voltage_v, SwerveDynamicModel, & DynamicActions
// ============================================================================

// REQ-CONTRACT-18
// REQ-RT-06
TEST(RoutineRunnerVoltageTest,
     SupplyVoltageVForwardingReducesDynamicMpccSpeedUnderSag) {
  ActionRegistry registry;
  RoutineAssets assets;
  assets.actions = &registry;
  assets.paths["straight"] = MakeStraightPath(/*length_m=*/6.0);

  frc::trajectory::SwerveDynamicModel dyn;
  dyn.mass_kg = 58.0;
  dyn.traction_coefficient = 1.2;
  dyn.drive_motor =
      frc::trajectory::DriveMotorSpec::KrakenX60(/*gear_ratio=*/6.75);
  dyn.Validate();

  RoutineMotionConfig cfg;
  cfg.mpcc.dt_s = 0.05;
  cfg.mpcc.max_linear_mps = 5.0;
  cfg.mpcc.max_linear_accel_mps2 = 6.0;
  cfg.mpcc.max_step_s = 0.05;
  cfg.mpcc.dynamics = dyn;

  const std::vector<RoutineSpec> specs = {{"run", {"mpcc straight"}}};
  auto run_speed = [&](std::optional<double> voltage_v) {
    auto runner = RoutineRunner::Create(specs, assets, cfg);
    EXPECT_TRUE(runner.has_value());
    runner->Start(0, TickTime(0), /*alliance_red=*/false);
    double x_m = 1.0;
    double vx_mps = 0.0;
    double max_cmd_vx = 0.0;
    for (int tick = 1; tick <= 60; ++tick) {
      const RunnerOutput out = runner->Step(RunnerInput{
          .now = TickTime(tick),
          .pose = MakePose(x_m, 2.0, 0.0),
          .vx_mps = vx_mps,
          .pose_valid = true,
          .supply_voltage_v = voltage_v,
      });
      EXPECT_TRUE(std::isfinite(out.drive.vx_mps));
      vx_mps = out.drive.vx_mps;
      x_m += vx_mps * 0.02;
      max_cmd_vx = std::max(max_cmd_vx, vx_mps);
    }
    return max_cmd_vx;
  };

  const double nominal_peak = run_speed(kNominalBatteryV);
  const double sagged_peak = run_speed(kLowBatteryV);
  const double nonfinite_peak = run_speed(kNaN);

  EXPECT_GT(nominal_peak, sagged_peak + 0.5);
  // Non-finite supply_voltage_v falls back cleanly to resting battery model.
  EXPECT_GT(nonfinite_peak, sagged_peak + 0.5);
}

// REQ-CONTRACT-18
// REQ-RT-06
TEST(DriveControllerDynamicsTest,
     LoadSwerveDynamicsFromConfigPopulatesAndWiresIntoAutoCoordinator) {
  // Minimal config without [simulation.chassis] / [subsystems.drivetrain]
  // returns nullopt cleanly.
  const auto minimal = talos::config::ParseRobotConfigString(R"(
[robot]
period_us = 5000
command_timeout_us = 100000
[subsystems.mechanism.motors.actuator]
can_id = 1
)");
  EXPECT_FALSE(LoadSwerveDynamicsFromConfig(minimal).has_value());

  // Full config populates SwerveDynamicModel with exact drivetrain + sim specs.
  const std::string full_toml = MakeFullDynamicsToml(
      R"(
routines = ["drive_run"]
[subsystems.autonomous.pose.goal]
x_m = 5.0
y_m = 2.0
yaw_rad = 0.0
[subsystems.autonomous.routine.drive_run]
steps = ["drive_to goal"]
)",
      "", "kraken_x44");
  const auto full_cfg = talos::config::ParseRobotConfigString(full_toml);
  const auto loaded = LoadSwerveDynamicsFromConfig(full_cfg);
  ASSERT_TRUE(loaded.has_value());
  EXPECT_DOUBLE_EQ(loaded->mass_kg, 58.0);
  EXPECT_DOUBLE_EQ(loaded->moment_of_inertia_kg_m2, 6.2);
  EXPECT_DOUBLE_EQ(loaded->traction_coefficient, 1.1);
  EXPECT_DOUBLE_EQ(loaded->cg_height_m, 0.25);
  EXPECT_DOUBLE_EQ(loaded->max_steer_radps, 22.0);
  EXPECT_EQ(loaded->module_count, 4u);
  EXPECT_DOUBLE_EQ(loaded->modules[0].wheel_radius_m, 0.0508);
  EXPECT_DOUBLE_EQ(loaded->drive_motor.gear_ratio, 6.75);
  EXPECT_DOUBLE_EQ(loaded->drive_motor.stator_limit_a, 80.0);
  EXPECT_DOUBLE_EQ(loaded->drive_motor.supply_limit_a, 45.0);
  EXPECT_DOUBLE_EQ(loaded->drive_motor.max_wheel_rps, 14.0);
  EXPECT_DOUBLE_EQ(
      loaded->drive_motor.stall_torque_nm_at_12v,
      frc::trajectory::DriveMotorSpec::KrakenX44().stall_torque_nm_at_12v);
  EXPECT_DOUBLE_EQ(loaded->battery.nominal_voltage_v, 12.6);
  EXPECT_DOUBLE_EQ(loaded->battery.base_current_a, 8.0);

  // AutoCoordinator wires swerve_dynamics automatically and steps with 0 alloc.
  ScopedShmObject shm;
  auto sim = talos::testing::Sim::FromToml(full_toml);
  ScopedPhaseTestNodeConfig guard{
      PhaseTestNodeConfig{.progress_object = shm.name()}};
  auto& node = sim.add<CoordinatorFeatureNode>("autonomous");
  ASSERT_TRUE(
      node.coordinator.drive_controller().config().swerve_dynamics.has_value());
  const RoutineMotionConfig motion_cfg =
      node.coordinator.drive_controller().BuildRoutineMotionConfig();
  ASSERT_TRUE(motion_cfg.mpcc.dynamics.has_value());
  EXPECT_DOUBLE_EQ(motion_cfg.mpcc.dynamics->mass_kg, 58.0);

  talos::testing::SimHardware hw{sim};
  hw.set_driver_station(talos::testing::DsPacket(0));
  sim.step(kTickPeriod);
  hw.set_driver_station(
      talos::testing::DsPacket(ds::kEnabled | ds::kAutonomous));
  node.supply_voltage_v = 11.8;
  PublishPose(sim, 1.0, 2.0, 0.0);
  sim.step(kTickPeriod);
  EXPECT_EQ(node.last_result.phase, ::autonomous::Phase::DRIVE);

  if (const auto why = talos::testing::AllocationProbe::Unsupported();
      why.empty()) {
    PublishPose(sim, 1.1, 2.0, 0.0);
    talos::testing::AllocationProbe probe;
    probe.start();
    sim.step(kTickPeriod);
    EXPECT_EQ(probe.stop(), 0u) << probe.sites();
  }

  // Bad drivetrain wheel_radius_m fails closed.
  const auto bad_wr = talos::config::ParseRobotConfigString(R"(
[robot]
period_us = 5000
command_timeout_us = 100000
[simulation.chassis]
mass_kg = 58.0
[subsystems.drivetrain.geometry]
wheel_radius_m = -0.05
modules = [
  { x_m = 0.3, y_m = 0.3 },
  { x_m = 0.3, y_m = -0.3 },
  { x_m = -0.3, y_m = 0.3 },
  { x_m = -0.3, y_m = -0.3 },
]
[subsystems.drivetrain.motors.fl_drive]
can_id = 1
)");
  EXPECT_THROW((void)LoadSwerveDynamicsFromConfig(bad_wr),
               std::invalid_argument);
}

// REQ-DEV-15, REQ-DEV-26, REQ-CONTRACT-18
TEST(DriveControllerDynamicsTest,
     LoadSwerveDynamicsHonorsFocPerModuleRadiusAndFeedbackRatio) {
  auto parse_with_motor = [](std::string_view motor_type, bool foc,
                             std::string_view extra_motor = "",
                             std::string_view extra_sensors = "",
                             std::string_view module0_extra = "") {
    std::string toml = R"(
[robot]
period_us = 5000
command_timeout_us = 100000
[simulation]
wheel_radius_m = 0.0508
[simulation.chassis]
mass_kg = 58.0
[subsystems.drivetrain.geometry]
wheel_radius_m = 0.0508
modules = [
  { x_m = 0.30, y_m = 0.30, drive = "fl_drive")" +
                       std::string{module0_extra} + R"( },
  { x_m = 0.30, y_m = -0.30, drive = "fr_drive" },
  { x_m = -0.30, y_m = 0.30, drive = "rl_drive" },
  { x_m = -0.30, y_m = -0.30, drive = "rr_drive", wheel_radius_m = 0.049 },
]
)" + std::string{extra_sensors};
    const char* names[4] = {"fl_drive", "fr_drive", "rl_drive", "rr_drive"};
    for (int i = 0; i < 4; ++i) {
      toml += "[subsystems.drivetrain.motors.";
      toml += names[i];
      toml += "]\ncan_id = ";
      toml += std::to_string(i + 1);
      toml += "\nmotor_type = \"";
      toml += motor_type;
      toml += "\"\nfoc = ";
      toml += (foc ? "true" : "false");
      toml += "\nsensor_to_mechanism_ratio = 6.75\n";
      if (i == 0) toml += extra_motor;
    }
    return talos::config::ParseRobotConfigString(toml);
  };

  // 1. Kraken X60 FOC matches DcMotorSpec::KrakenX60Foc().
  {
    const auto cfg = parse_with_motor("kraken_x60", /*foc=*/true, "", "",
                                      ", wheel_radius_m = 0.052");
    const auto loaded = LoadSwerveDynamicsFromConfig(cfg);
    ASSERT_TRUE(loaded.has_value());
    const auto expected = talos::dynamics::DcMotorSpec::KrakenX60Foc();
    EXPECT_DOUBLE_EQ(loaded->drive_motor.free_speed_rps_at_12v,
                     expected.free_speed_rps_at_12v);
    EXPECT_DOUBLE_EQ(loaded->drive_motor.stall_current_a_at_12v,
                     expected.stall_current_a_at_12v);
    EXPECT_DOUBLE_EQ(loaded->drive_motor.stall_torque_nm_at_12v,
                     expected.stall_torque_nm_at_12v);
    EXPECT_DOUBLE_EQ(loaded->drive_motor.free_current_a_at_12v,
                     expected.free_current_a_at_12v);
    // Per-module wheel_radius_m overrides must not be clobbered by the scalar.
    EXPECT_DOUBLE_EQ(loaded->modules[0].wheel_radius_m, 0.052);
    EXPECT_DOUBLE_EQ(loaded->modules[1].wheel_radius_m, 0.0508);
    EXPECT_DOUBLE_EQ(loaded->modules[2].wheel_radius_m, 0.0508);
    EXPECT_DOUBLE_EQ(loaded->modules[3].wheel_radius_m, 0.049);
  }

  // 2. Kraken X44 FOC matches DcMotorSpec::KrakenX44Foc().
  {
    const auto cfg = parse_with_motor("kraken_x44", /*foc=*/true);
    const auto loaded = LoadSwerveDynamicsFromConfig(cfg);
    ASSERT_TRUE(loaded.has_value());
    const auto expected = talos::dynamics::DcMotorSpec::KrakenX44Foc();
    EXPECT_DOUBLE_EQ(loaded->drive_motor.free_speed_rps_at_12v,
                     expected.free_speed_rps_at_12v);
    EXPECT_DOUBLE_EQ(loaded->drive_motor.stall_current_a_at_12v,
                     expected.stall_current_a_at_12v);
    EXPECT_DOUBLE_EQ(loaded->drive_motor.stall_torque_nm_at_12v,
                     expected.stall_torque_nm_at_12v);
    EXPECT_DOUBLE_EQ(loaded->drive_motor.free_current_a_at_12v,
                     expected.free_current_a_at_12v);
  }

  // 3. Feedback::kRotor uses sensor_to_mechanism_ratio alone (Phoenix 6 ignores
  // RotorToSensorRatio for internal rotor feedback); fused CANcoder uses the
  // product rotor_to_sensor_ratio * sensor_to_mechanism_ratio.
  {
    const auto rotor_cfg = parse_with_motor("kraken_x60", /*foc=*/false,
                                            "rotor_to_sensor_ratio = 2.0\n");
    const auto loaded_rotor = LoadSwerveDynamicsFromConfig(rotor_cfg);
    ASSERT_TRUE(loaded_rotor.has_value());
    EXPECT_DOUBLE_EQ(loaded_rotor->drive_motor.gear_ratio, 6.75);

    const auto fused_cfg = parse_with_motor(
        "kraken_x60", /*foc=*/false,
        "feedback = \"FusedCANcoder\"\nfeedback_sensor = \"fl_enc\"\n"
        "rotor_to_sensor_ratio = 2.0\n",
        "[subsystems.drivetrain.sensors.fl_enc]\ntype = \"CANcoder\"\n"
        "can_id = 11\n");
    const auto loaded_fused = LoadSwerveDynamicsFromConfig(fused_cfg);
    ASSERT_TRUE(loaded_fused.has_value());
    EXPECT_DOUBLE_EQ(loaded_fused->drive_motor.gear_ratio, 13.5);
  }

  // 4. Invalid per-module wheel_radius_m fails closed.
  {
    const auto bad_mod_wr = parse_with_motor("kraken_x60", /*foc=*/false, "",
                                             "", ", wheel_radius_m = -0.02");
    EXPECT_THROW((void)LoadSwerveDynamicsFromConfig(bad_mod_wr),
                 std::invalid_argument);
  }
}

// REQ-CONTRACT-18
// REQ-RT-06
TEST(AutoCoordinatorDynamicActionsTest,
     AutoRegistersTomlActionsRunsUntilReleasesAndAllocatesNothing) {
  ScopedShmObject shm;
  auto sim = talos::testing::Sim::FromToml(R"(
[robot]
period_us = 5000
command_timeout_us = 100000

[subsystems.roller]
period_us = 20000
[subsystems.roller.motors.wheel]
can_id = 1

[subsystems.autonomous]
period_us = 20000
routines = ["spin_and_wait"]
default_routine = "spin_and_wait"

[subsystems.autonomous.action.spin_roller]
subsystem = "roller"
source = "auto"
summary = "Spin roller to speed"
default_timeout_s = 2.0
requirements = ["roller", "intake"]

[subsystems.autonomous.action.spin_roller.target]
velocity_rps = 35.0

[subsystems.autonomous.action.spin_roller.defaults]
feedforward_v = 1.5

[subsystems.autonomous.action.spin_roller.until]
field = "velocity_rps"
op = "at_least"
value = 30.0

[subsystems.autonomous.action.cpp_stub]
kind = "cpp"
subsystem = "mechanism"
summary = "C++ metadata stub"

[subsystems.autonomous.routine.spin_and_wait]
steps = [
  "do spin_roller",
  "stop roller",
  "wait 0.04",
]
)");

  auto& roller = sim.add<VelocitySubsystemNode>("roller");
  ScopedPhaseTestNodeConfig guard{PhaseTestNodeConfig{
      .progress_object = shm.name(),
      .auto_register_dynamic = true,
  }};
  auto& auto_node = sim.add<CoordinatorFeatureNode>("autonomous");
  talos::testing::SimHardware hw{sim};

  const auto id = auto_node.coordinator.actions().Find("spin_roller");
  ASSERT_TRUE(id.has_value());
  const ActionMetadata& meta = auto_node.coordinator.actions().Metadata(*id);
  EXPECT_EQ(meta.source_kind, kActionSourceToml);
  EXPECT_EQ(meta.summary, "Spin roller to speed");
  EXPECT_DOUBLE_EQ(meta.default_timeout_s, 2.0);
  EXPECT_EQ(meta.requirements, (std::vector<std::string>{"roller", "intake"}));
  EXPECT_FALSE(auto_node.coordinator.actions().Contains("cpp_stub"));

  hw.enable(false);
  hw.set_driver_station(talos::testing::DsPacket(0));
  sim.step(kTickPeriod);
  ASSERT_EQ(auto_node.last_result.phase, ::autonomous::Phase::IDLE);

  // Enable auto: `do spin_roller` runs until roller reaches 30 rps.
  hw.enable(true);
  hw.set_driver_station(
      talos::testing::DsPacket(ds::kEnabled | ds::kAutonomous));
  roller.state_to_publish = control::VelocityState{10.0, 35.0, 5.0, true, true};
  sim.step(kTickPeriod);
  sim.step(kTickPeriod);
  EXPECT_EQ(auto_node.last_result.phase, ::autonomous::Phase::RUNNING);
  ASSERT_TRUE(roller.seen.has_value());
  EXPECT_DOUBLE_EQ(roller.seen->velocity_rps(), 35.0);
  EXPECT_DOUBLE_EQ(roller.seen->feedforward_v(), 1.5);

  // Zero heap allocations while stepping the dynamic action.
  if (const auto why = talos::testing::AllocationProbe::Unsupported();
      why.empty()) {
    talos::testing::AllocationProbe probe;
    probe.start();
    sim.step(kTickPeriod);
    EXPECT_EQ(probe.stop(), 0u) << probe.sites();
  }

  // Satisfy `until` -> advances through `stop roller` (releasing lane) into
  // `wait 0.04` (Phase::WAIT), then finishes in HOLD with lane released.
  roller.state_to_publish = control::VelocityState{32.0, 35.0, 5.0, true, true};
  sim.step(kTickPeriod);
  sim.step(kTickPeriod);
  EXPECT_EQ(auto_node.last_result.phase, ::autonomous::Phase::WAIT);
  EXPECT_FALSE(roller.seen.has_value());

  for (int i = 0; i < 6; ++i) {
    sim.step(kTickPeriod);
  }
  EXPECT_EQ(auto_node.last_result.phase, ::autonomous::Phase::HOLD);
  EXPECT_FALSE(roller.seen.has_value());
}

// REQ-CONTRACT-18
TEST(AutoCoordinatorDynamicActionsTest,
     InvalidTomlDynamicActionConfigFailsClosed) {
  const struct {
    const char* expected_key;
    const char* auto_toml;
  } cases[] = {
      {"action.bad.target",
       "routines = ['r']\n[subsystems.autonomous.action.bad]\n"
       "subsystem = 'roller'\n[subsystems.autonomous.routine.r]\nsteps = []"},
      {"action.bad.unknown_key",
       "routines = ['r']\n[subsystems.autonomous.action.bad]\n"
       "subsystem = 'roller'\nunknown_key = 1\n"
       "[subsystems.autonomous.action.bad.target]\nvelocity_rps = 1.0\n"
       "[subsystems.autonomous.routine.r]\nsteps = []"},
      {"action.bad.until.op",
       "routines = ['r']\n[subsystems.autonomous.action.bad]\n"
       "subsystem = 'roller'\n"
       "[subsystems.autonomous.action.bad.target]\nvelocity_rps = 1.0\n"
       "[subsystems.autonomous.action.bad.until]\nfield = 'v'\nop = 'bad'\n"
       "value = 1.0\n[subsystems.autonomous.routine.r]\nsteps = []"},
  };

  for (const auto& c : cases) {
    SCOPED_TRACE(c.expected_key);
    auto sim = talos::testing::Sim::FromToml(std::string{R"(
[robot]
period_us = 5000
command_timeout_us = 100000
[subsystems.roller.motors.wheel]
can_id = 1
[subsystems.autonomous]
period_us = 20000
)"} + c.auto_toml);
    sim.add<VelocitySubsystemNode>("roller");
    try {
      sim.add<CoordinatorFeatureNode>("autonomous");
      ADD_FAILURE() << "expected invalid_argument for " << c.expected_key;
    } catch (const std::invalid_argument& err) {
      EXPECT_NE(std::string{err.what()}.find(c.expected_key), std::string::npos)
          << err.what();
    }
  }
}

// ============================================================================
// Deliverable 3: Multi-subsystem requirement conflict & preemption checks
// ============================================================================

// REQ-CONTRACT-18
TEST(RoutineRunnerConflictTest,
     CompileRejectsSharedRequirementsAndDrivetrainMotionConflicts) {
  ActionRegistry registry;
  const ActionId intake_in = registry.Register(
      "intake_in", "Intake in", std::make_unique<CountingAction>(), "intake");
  const ActionId intake_out = registry.Register(
      "intake_out", "Intake out", std::make_unique<CountingAction>(), "intake");
  const ActionId score_high = registry.Register(
      "score_high", "Score high", std::make_unique<CountingAction>(), "arm");
  registry.SetRequirements(score_high, {"arm", "superstructure"});
  const ActionId stow_super =
      registry.Register("stow_super", "Stow superstructure",
                        std::make_unique<CountingAction>(), "elevator");
  registry.SetRequirements(stow_super, {"elevator", "superstructure"});
  const ActionId align_wheels =
      registry.Register("align_wheels", "Align swerve",
                        std::make_unique<CountingAction>(), "drivetrain");
  const ActionId led_blink = registry.Register(
      "led_blink", "Blink LEDs", std::make_unique<CountingAction>(), "leds");
  (void)intake_in;
  (void)intake_out;
  (void)align_wheels;
  (void)led_blink;

  RoutineAssets assets;
  assets.actions = &registry;
  assets.paths["straight"] = MakeStraightPath();
  assets.paths["with_marker"] = MakeStraightPath(
      /*length_m=*/2.0, {{"trigger", 1.0, "start intake_out"}});
  assets.poses["goal"] = MakePose(4.0, 2.0, 0.0);

  std::string err;
  // Two different actions sharing auto-populated subsystem "intake".
  for (const std::string kind : {"parallel", "deadline", "race"}) {
    EXPECT_FALSE(
        RoutineRunner::Compile({"r", {kind + " do intake_in & do intake_out"}},
                               assets, &err)
            .has_value());
    EXPECT_NE(err.find("intake_in"), std::string::npos) << err;
    EXPECT_NE(err.find("intake_out"), std::string::npos) << err;
    EXPECT_NE(err.find("intake"), std::string::npos) << err;
  }

  // Two actions with distinct primary subsystems sharing "superstructure".
  EXPECT_FALSE(
      RoutineRunner::Compile({"r", {"parallel do score_high & do stow_super"}},
                             assets, &err)
          .has_value());
  EXPECT_NE(err.find("score_high"), std::string::npos) << err;
  EXPECT_NE(err.find("stow_super"), std::string::npos) << err;
  EXPECT_NE(err.find("superstructure"), std::string::npos) << err;

  // Motion branch + action requiring "drivetrain".
  EXPECT_FALSE(
      RoutineRunner::Compile(
          {"r", {"parallel mpcc straight & do align_wheels"}}, assets, &err)
          .has_value());
  EXPECT_NE(err.find("align_wheels"), std::string::npos) << err;
  EXPECT_NE(err.find("drivetrain"), std::string::npos) << err;

  EXPECT_FALSE(
      RoutineRunner::Compile(
          {"r", {"deadline drive_to goal & do align_wheels"}}, assets, &err)
          .has_value());
  EXPECT_NE(err.find("drivetrain"), std::string::npos) << err;

  // Motion branch event marker sharing requirement with sibling branch.
  EXPECT_FALSE(
      RoutineRunner::Compile(
          {"r", {"parallel mpcc with_marker & do intake_in"}}, assets, &err)
          .has_value());
  EXPECT_NE(err.find("intake_out"), std::string::npos) << err;
  EXPECT_NE(err.find("intake_in"), std::string::npos) << err;
  EXPECT_NE(err.find("intake"), std::string::npos) << err;

  // Disjoint requirements compile cleanly, and `stop superstructure` resolves.
  EXPECT_TRUE(RoutineRunner::Compile(
                  {"ok",
                   {"parallel mpcc straight & do score_high & do led_blink",
                    "stop superstructure"}},
                  assets, &err)
                  .has_value())
      << err;
}

// REQ-RT-06
TEST(
    RoutineRunnerConflictTest,
    BackgroundLaunchAndForegroundStepsPreemptConflictingRequirementsZeroAlloc) {
  ActionRegistry registry;
  auto intake_a_uptr = std::make_unique<CountingAction>();
  CountingAction* intake_a = intake_a_uptr.get();
  registry.Register("intake_a", "Intake A", std::move(intake_a_uptr), "intake");

  auto arm_a_uptr = std::make_unique<CountingAction>();
  CountingAction* arm_a = arm_a_uptr.get();
  registry.Register("arm_a", "Arm A", std::move(arm_a_uptr), "arm");

  auto led_uptr = std::make_unique<CountingAction>();
  CountingAction* led = led_uptr.get();
  registry.Register("led", "LEDs", std::move(led_uptr), "leds");

  auto combo_uptr = std::make_unique<CountingAction>();
  CountingAction* combo = combo_uptr.get();
  const ActionId combo_id = registry.Register("combo", "Intake + Arm",
                                              std::move(combo_uptr), "intake");
  registry.SetRequirements(combo_id, {"intake", "arm"});

  auto fg_arm_uptr = std::make_unique<CountingAction>(2);
  CountingAction* fg_arm = fg_arm_uptr.get();
  registry.Register("fg_arm", "FG Arm", std::move(fg_arm_uptr), "arm");

  RoutineAssets assets;
  assets.actions = &registry;
  RoutineMotionConfig cfg;
  cfg.wait_phase_tag = static_cast<std::uint8_t>(::autonomous::Phase::WAIT);

  const std::vector<RoutineSpec> specs = {
      {"preempt",
       {
           "start intake_a",
           "start arm_a",
           "start led",
           "wait 0.02",
           "start combo",
           "wait 0.02",
           "do fg_arm",
           "wait 0.02",
       }},
  };
  auto runner = RoutineRunner::Create(specs, assets, cfg);
  ASSERT_TRUE(runner.has_value());

  runner->Start(0, TickTime(0), /*alliance_red=*/false);
  // Tick 0: starts intake_a, arm_a, led (all disjoint), blocks on wait 0.02.
  const RunnerOutput t0 = runner->Step(RunnerInput{.now = TickTime(0)});
  EXPECT_EQ(t0.active_background_actions, 3u);
  EXPECT_EQ(t0.phase_tag, std::optional<std::uint8_t>{static_cast<std::uint8_t>(
                              ::autonomous::Phase::WAIT)});
  EXPECT_EQ(intake_a->cancels, 0);
  EXPECT_EQ(arm_a->cancels, 0);
  EXPECT_EQ(led->cancels, 0);

  // Tick 1: wait completes -> `start combo` cancels BOTH intake_a and arm_a
  // (sharing "intake" and "arm"), leaves disjoint `led` running! Zero alloc!
  if (const auto why = talos::testing::AllocationProbe::Unsupported();
      why.empty()) {
    talos::testing::AllocationProbe probe;
    probe.start();
    const RunnerOutput t1 = runner->Step(RunnerInput{.now = TickTime(1)});
    EXPECT_EQ(probe.stop(), 0u) << probe.sites();
    EXPECT_EQ(t1.active_background_actions, 2u);  // led + combo
  } else {
    const RunnerOutput t1 = runner->Step(RunnerInput{.now = TickTime(1)});
    EXPECT_EQ(t1.active_background_actions, 2u);
  }
  EXPECT_EQ(intake_a->cancels, 1);
  EXPECT_EQ(arm_a->cancels, 1);
  EXPECT_EQ(led->cancels, 0);
  EXPECT_EQ(combo->starts, 1);

  // Tick 2: second wait completes -> foreground `do fg_arm` cancels `combo`
  // (shares "arm"), leaves `led` running!
  const RunnerOutput t2 = runner->Step(RunnerInput{.now = TickTime(2)});
  EXPECT_EQ(combo->cancels, 1);
  EXPECT_EQ(led->cancels, 0);
  EXPECT_EQ(fg_arm->starts, 1);
  EXPECT_EQ(t2.active_background_actions, 1u);
}

// REQ-SAFE-49: AutoCoordinator exposes start_pose(index), supports
// disabled-only SelectRoutine(index, ds) (refusing disconnected, out-of-range,
// and enabled), and accepts kind = "python" actions in TOML.
TEST(AutoCoordinatorSelectTest, DisabledSelectStartPoseAndPythonActionKind) {
  ScopedShmObject shm;
  auto sim = talos::testing::Sim::FromToml(R"(
[robot]
period_us = 5000
command_timeout_us = 100000
[subsystems.mechanism.motors.actuator]
can_id = 1
[subsystems.autonomous]
period_us = 20000
routines = ["first", "second"]
[subsystems.autonomous.action.py_action]
kind = "python"
summary = "Python Action"
[subsystems.autonomous.routine.first]
steps = ["wait 0.1"]
[subsystems.autonomous.routine.second]
steps = ["wait 0.1"]
start_x_m = 2.0
start_y_m = 3.5
start_yaw_rad = 1.57
)");
  ScopedPhaseTestNodeConfig guard{PhaseTestNodeConfig{
      .progress_object = shm.name(),
  }};
  auto& node = sim.add<CoordinatorFeatureNode>("autonomous");
  talos::testing::SimHardware hw{sim};
  sim.step(kTickPeriod);

  // Disconnected Driver Station refuses selection.
  EXPECT_FALSE(node.coordinator.SelectRoutine(1u, node.ds));
  EXPECT_EQ(node.coordinator.selected_routine(), 0u);

  hw.set_driver_station(talos::testing::DsPacket(0));
  sim.step(kTickPeriod);

  EXPECT_FALSE(node.coordinator.start_pose(0).has_value());
  const auto pose1 = node.coordinator.start_pose(1);
  ASSERT_TRUE(pose1.has_value());
  EXPECT_DOUBLE_EQ(pose1->x_m, 2.0);
  EXPECT_DOUBLE_EQ(pose1->y_m, 3.5);
  EXPECT_FALSE(node.coordinator.start_pose(99).has_value());

  EXPECT_EQ(node.coordinator.selected_routine(), 0u);
  EXPECT_TRUE(node.coordinator.SelectRoutine(1u, node.ds));
  EXPECT_EQ(node.coordinator.selected_routine(), 1u);
  EXPECT_FALSE(node.coordinator.SelectRoutine(2u, node.ds));

  // Once enabled, SelectRoutine is refused.
  hw.set_driver_station(
      talos::testing::DsPacket(ds::kEnabled | ds::kAutonomous));
  sim.step(kTickPeriod);
  EXPECT_FALSE(node.coordinator.SelectRoutine(0u, node.ds));
  EXPECT_EQ(node.coordinator.selected_routine(), 1u);
}

// REQ-CONTRACT-29: DriveController::LoadConfig parses opt-in lag compensation
// parameters, forwards them through BuildMpccConfig, and rejects invalid
// values fail-closed.
TEST(DriveControllerDynamicsTest, LoadConfigParsesAndValidatesLagCompensation) {
  ScopedShmObject shm;
  auto sim_ok = talos::testing::Sim::FromToml(R"(
[robot]
period_us = 5000
command_timeout_us = 100000
[subsystems.autonomous]
period_us = 20000
delay_compensation_s = 0.02
velocity_lag_compensation_s = 0.05
routines = ["r"]
[subsystems.autonomous.routine.r]
steps = ["wait 0.1"]
)");
  ScopedPhaseTestNodeConfig guard{PhaseTestNodeConfig{
      .progress_object = shm.name(),
  }};
  auto& node = sim_ok.add<CoordinatorFeatureNode>("autonomous");
  const RoutineMotionConfig mcfg =
      node.coordinator.drive_controller().BuildRoutineMotionConfig();
  EXPECT_DOUBLE_EQ(mcfg.mpcc.delay_compensation_s, 0.02);
  EXPECT_DOUBLE_EQ(mcfg.mpcc.velocity_lag_compensation_s, 0.05);

  for (const char* bad_line :
       {"delay_compensation_s = -0.01", "delay_compensation_s = 0.75",
        "velocity_lag_compensation_s = -0.01",
        "velocity_lag_compensation_s = 0.75"}) {
    std::string toml =
        "[robot]\nperiod_us = 5000\ncommand_timeout_us = 100000\n"
        "[subsystems.autonomous]\nperiod_us = 20000\n";
    toml += bad_line;
    toml +=
        "\nroutines = [\"r\"]\n[subsystems.autonomous.routine.r]\n"
        "steps = [\"wait 0.1\"]\n";
    auto sim_bad = talos::testing::Sim::FromToml(toml);
    EXPECT_THROW((void)sim_bad.add<CoordinatorFeatureNode>("autonomous"),
                 std::invalid_argument)
        << bad_line;
  }
}

}  // namespace
}  // namespace frc::autonomous
