#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <string>

#include "drivetrain/drive_message_generated.h"
#include "drivetrain/topics.h"
#include "frc/drivetrain/field_frame_slew.h"
#include "frc/drivetrain/signal_anchor.h"
#include "frc/drivetrain/swerve_drivetrain.h"
#include "rules_cc/cc/runfiles/runfiles.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/devices/testing.h"
#include "talOS/node/testing.h"
#include "world/world_generated.h"

namespace drivetrain {
namespace {

using namespace std::chrono_literals;
using talos::hardware::Mode;
using talos::testing::Sim;
using talos::testing::SimHardware;
namespace ds = talos::driver_station;

constexpr double kQuarterTurnRad = std::numbers::pi / 2.0;
constexpr double kEighthTurnRot = 0.125;

std::string ConfigPath() {
  std::string error;
  std::unique_ptr<rules_cc::cc::runfiles::Runfiles> runfiles(
      rules_cc::cc::runfiles::Runfiles::CreateForTest(BAZEL_CURRENT_REPOSITORY,
                                                      &error));
  const char* location = std::getenv("TALOS_TEST_CONFIG");
  if (!runfiles || location == nullptr) {
    throw std::runtime_error("runfile unavailable: " + error);
  }
  return runfiles->Rlocation(location);
}

// --- FieldFrameSlewLimiter --------------------------------------------------

TEST(FieldFrameSlewLimiter, RejectsNegativeOrNonFiniteLimits) {
  EXPECT_THROW(FieldFrameSlewLimiter(-1.0, 0.0), std::invalid_argument);
  EXPECT_THROW(FieldFrameSlewLimiter(0.0, -0.5), std::invalid_argument);
  EXPECT_THROW(
      FieldFrameSlewLimiter(std::numeric_limits<double>::quiet_NaN(), 0.0),
      std::invalid_argument);
  EXPECT_THROW(
      FieldFrameSlewLimiter(0.0, std::numeric_limits<double>::infinity()),
      std::invalid_argument);
}

TEST(FieldFrameSlewLimiter, PreservesConstantFieldVelocityWhileRotating) {
  // Constant field +X velocity of 2 m/s while rotating CCW by 90 deg in one
  // step: expressed in the new robot frame, the previous velocity is (0, -2).
  // Requesting (0, -2) in the new robot frame requires zero field acceleration.
  FieldFrameSlewLimiter slew{4.0, 0.0};
  const auto first = slew.Step({2.0, 0.0, 0.0}, 0.0, 1.0);
  ASSERT_TRUE(first.has_value());
  EXPECT_NEAR(first->vx_mps, 2.0, 1e-12);
  EXPECT_NEAR(first->vy_mps, 0.0, 1e-12);

  const auto rotated = slew.Step({0.0, -2.0, 0.0}, kQuarterTurnRad, 0.005);
  ASSERT_TRUE(rotated.has_value());
  EXPECT_NEAR(rotated->vx_mps, 0.0, 1e-12);
  EXPECT_NEAR(rotated->vy_mps, -2.0, 1e-12);
}

TEST(FieldFrameSlewLimiter, LimitsLinearVectorMagnitudeAndResetsOnNonFinite) {
  FieldFrameSlewLimiter slew{10.0, 20.0};
  const auto step = slew.Step({3.0, 4.0, 10.0}, 0.0, 0.1);
  ASSERT_TRUE(step.has_value());
  // Vector limit = 1.0 m/s along (3/5, 4/5).
  EXPECT_NEAR(step->vx_mps, 0.6, 1e-12);
  EXPECT_NEAR(step->vy_mps, 0.8, 1e-12);
  EXPECT_NEAR(step->omega_radps, 2.0, 1e-12);

  const auto bad =
      slew.Step({std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0}, 0.0, 0.1);
  EXPECT_FALSE(bad.has_value());
  EXPECT_EQ(slew.commanded().vx_mps, 0.0);
  EXPECT_EQ(slew.commanded().vy_mps, 0.0);
  EXPECT_EQ(slew.commanded().omega_radps, 0.0);
}

// --- ContinuousAnchor / SteerTurnTracker / MeasurementWindow ----------------

TEST(SignalAnchor, ReanchorsOnResetGapOrRateJump) {
  ContinuousAnchor anchor{.max_rate = 10.0};
  double v = anchor.Publish(5.0, 0.0, 10'000'000, 0, 0.005);
  EXPECT_DOUBLE_EQ(v, 5.0);

  // Normal step: +0.05 in 5 ms (rate 10/s) passes.
  v = anchor.Publish(5.05, v, 15'000'000, 0, 0.005);
  EXPECT_NEAR(v, 5.05, 1e-12);

  // Device reset drops raw counter back to 0.0 -> output holds continuous 5.05.
  v = anchor.Publish(0.0, v, 20'000'000, 1, 0.005);
  EXPECT_NEAR(v, 5.05, 1e-12);

  // Subsequent travel after reset adds onto 5.05.
  v = anchor.Publish(0.04, v, 25'000'000, 1, 0.005);
  EXPECT_NEAR(v, 5.09, 1e-12);

  // Gap > 100 ms re-anchors instead of jumping.
  v = anchor.Publish(2.0, v, 200'000'000, 1, 0.005);
  EXPECT_NEAR(v, 5.09, 1e-12);
}

// REQ-SAFE-04: Non-finite inputs or overflowing offset arithmetic fail closed
// without poisoning ContinuousAnchor state.
TEST(SignalAnchor, ContinuousAnchorRejectsNonFiniteAndOverflowWithoutPoison) {
  constexpr double kMaxRatePerS = 10.0;
  constexpr double kMarginS = 0.005;
  constexpr std::int64_t kSample0Ns = 10'000'000;
  constexpr std::int64_t kSample1Ns = 15'000'000;
  constexpr std::int64_t kSample2Ns = 20'000'000;
  constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
  constexpr double kInf = std::numeric_limits<double>::infinity();
  constexpr double kHugeValue = 1e308;

  ContinuousAnchor anchor{.max_rate = kMaxRatePerS};

  // Non-finite samples before first valid reading return finite fallback and
  // leave anchor unseen and unpoisoned.
  EXPECT_DOUBLE_EQ(anchor.Publish(kNaN, 3.0, kSample0Ns, 0, kMarginS), 3.0);
  EXPECT_FALSE(anchor.seen);
  EXPECT_DOUBLE_EQ(anchor.offset, 0.0);
  EXPECT_EQ(anchor.previous_ns, 0);

  EXPECT_DOUBLE_EQ(anchor.Publish(kInf, kNaN, kSample0Ns, 0, kMarginS), 0.0);
  EXPECT_DOUBLE_EQ(anchor.Publish(5.0, -kInf, kSample0Ns, 0, kMarginS), 0.0);
  EXPECT_FALSE(anchor.seen);

  // First valid sample anchors cleanly; subsequent non-finite samples hold last
  // finite output without advancing state or reset count.
  double v = anchor.Publish(5.0, 0.0, kSample0Ns, 0, kMarginS);
  EXPECT_DOUBLE_EQ(v, 5.0);
  EXPECT_TRUE(anchor.seen);
  EXPECT_EQ(anchor.previous_ns, kSample0Ns);

  EXPECT_DOUBLE_EQ(anchor.Publish(kNaN, v, kSample1Ns, 1, kMarginS), v);
  EXPECT_DOUBLE_EQ(anchor.Publish(kInf, v, kSample1Ns, 1, kMarginS), v);
  EXPECT_DOUBLE_EQ(anchor.Publish(-kInf, v, kSample1Ns, 1, kMarginS), v);
  EXPECT_DOUBLE_EQ(anchor.Publish(5.05, kNaN, kSample1Ns, 1, kMarginS), 0.0);
  EXPECT_DOUBLE_EQ(anchor.offset, 0.0);
  EXPECT_EQ(anchor.previous_ns, kSample0Ns);
  EXPECT_EQ(anchor.resets, 0u);

  // Next valid reading continues smoothly from the unpoisoned state.
  v = anchor.Publish(5.05, v, kSample1Ns, 0, kMarginS);
  EXPECT_NEAR(v, 5.05, 1e-12);

  // Overflow in raw + offset fails closed without poisoning state.
  ContinuousAnchor unseen_overflow{
      .max_rate = kMaxRatePerS,
      .offset = kHugeValue,
  };
  EXPECT_DOUBLE_EQ(
      unseen_overflow.Publish(kHugeValue, 2.0, kSample0Ns, 0, kMarginS), 2.0);
  EXPECT_FALSE(unseen_overflow.seen);
  EXPECT_DOUBLE_EQ(unseen_overflow.offset, kHugeValue);

  // Overflow in re-anchor offset (last - raw) fails closed without poisoning.
  ContinuousAnchor reanchor_overflow{
      .max_rate = kMaxRatePerS,
      .previous_ns = kSample0Ns,
      .seen = true,
  };
  EXPECT_DOUBLE_EQ(reanchor_overflow.Publish(kHugeValue, -kHugeValue,
                                             kSample1Ns, 0, kMarginS),
                   -kHugeValue);
  EXPECT_DOUBLE_EQ(reanchor_overflow.offset, 0.0);
  EXPECT_EQ(reanchor_overflow.previous_ns, kSample0Ns);

  // Wrapped anchor rejects non-finite samples without poisoning.
  ContinuousAnchor wrapped{.max_rate = kMaxRatePerS, .wrapped = true};
  const double yaw = wrapped.Publish(0.5, 0.0, kSample0Ns, 0, kMarginS);
  EXPECT_DOUBLE_EQ(yaw, 0.5);
  EXPECT_DOUBLE_EQ(wrapped.Publish(kNaN, yaw, kSample1Ns, 0, kMarginS), yaw);
  EXPECT_NEAR(wrapped.Publish(0.52, yaw, kSample2Ns, 0, kMarginS), 0.52, 1e-12);
}

// REQ-SAFE-09, REQ-CONTRACT-26: Wrapped ContinuousAnchor shifts offset by exact
// integer multiples of 2*pi across +/-pi boundaries and multi-turn motion while
// still re-anchoring on oversized rate jumps.
TEST(SignalAnchor, WrappedContinuousAnchorUnwrapsAcrossPiWithoutJump) {
  constexpr double kTwoPiRad = 2.0 * std::numbers::pi;
  constexpr double kMaxRateRadps = 50.0;
  constexpr double kMarginS = 0.005;
  constexpr std::int64_t kDtNs = 5'000'000;

  ContinuousAnchor anchor{.max_rate = kMaxRateRadps, .wrapped = true};
  std::int64_t t_ns = 10'000'000;

  // Start near +pi (+3.00 rad), then step +0.283185 rad across +pi -> -pi.
  double pub = anchor.Publish(3.0, 0.0, t_ns, 0, kMarginS);
  EXPECT_DOUBLE_EQ(pub, 3.0);

  t_ns += kDtNs;
  const double wrapped_ccw =
      talos::geometry::WrapAngle(3.0 + 0.283185307179586);
  ASSERT_LT(wrapped_ccw, 0.0);
  pub = anchor.Publish(wrapped_ccw, pub, t_ns, 0, kMarginS);
  EXPECT_NEAR(pub, 3.283185307179586, 1e-12);
  EXPECT_NEAR(anchor.offset, kTwoPiRad, 1e-12);

  // Step backward across -pi -> +pi.
  t_ns += kDtNs;
  pub = anchor.Publish(3.0, pub, t_ns, 0, kMarginS);
  EXPECT_NEAR(pub, 3.0, 1e-12);
  EXPECT_NEAR(anchor.offset, 0.0, 1e-12);

  // Accumulate multiple full CCW turns continuously.
  constexpr double kStepRad = 0.15;
  double continuous = 3.0;
  for (int i = 0; i < 100; ++i) {
    t_ns += kDtNs;
    continuous += kStepRad;
    const double raw = talos::geometry::WrapAngle(continuous);
    pub = anchor.Publish(raw, pub, t_ns, 0, kMarginS);
    EXPECT_NEAR(pub, continuous, 1e-10) << "step " << i;
  }
  EXPECT_GT(anchor.offset, 2.0 * kTwoPiRad);

  // Oversized rate jump (1.0 rad in 5 ms with margin 0.005 s -> 100 rad/s >
  // 50 rad/s) still re-anchors instead of unwrapping.
  t_ns += kDtNs;
  const double before_jump = pub;
  const double jumped =
      anchor.Publish(talos::geometry::WrapAngle(before_jump + 1.0), before_jump,
                     t_ns, 0, kMarginS);
  EXPECT_NEAR(jumped, before_jump, 1e-12);
}

TEST(SignalAnchor, SteerTurnTrackerUnwrapsAcrossWrapBoundary) {
  SteerTurnTracker tracker;
  tracker.Observe(0.45);
  EXPECT_DOUBLE_EQ(tracker.turns, 0.0);
  // Crossing +0.5 -> -0.45 is +0.10 rotations, not -0.90.
  tracker.Observe(-0.45);
  EXPECT_NEAR(tracker.turns, 0.10, 1e-12);
  // Non-finite samples are ignored.
  tracker.Observe(std::numeric_limits<double>::quiet_NaN());
  EXPECT_NEAR(tracker.turns, 0.10, 1e-12);
}

TEST(SignalAnchor, MeasurementWindowRejectsFutureStaleAndSkewedSamples) {
  constexpr std::int64_t kNowNs = 100'000'000;
  MeasurementWindow ok{kNowNs};
  ok.Add(90'000'000);
  ok.Add(95'000'000);
  EXPECT_TRUE(ok.Valid());
  EXPECT_EQ(ok.oldest_ns, 90'000'000);

  MeasurementWindow skewed{kNowNs};
  skewed.Add(60'000'000);
  skewed.Add(90'000'000);
  EXPECT_FALSE(skewed.Valid());

  MeasurementWindow stale{kNowNs};
  stale.Add(40'000'000);
  EXPECT_FALSE(stale.Valid());

  MeasurementWindow future{kNowNs};
  future.Add(101'000'000);
  EXPECT_FALSE(future.Valid());

  MeasurementWindow missing{kNowNs};
  missing.Add(std::nullopt);
  EXPECT_FALSE(missing.Valid());
}

// --- SwerveDrivetrain custom modes (LockX, SetModuleStates, auto-reset) -----

class ModeTestDrivetrain {
 public:
  explicit ModeTestDrivetrain(talos::Node& node)
      : swerve_{node}, target_{node} {}

  void update() {
    swerve_.Sample();
    const ChassisTarget* target = target_.get();
    if (lock_x && target != nullptr) {
      swerve_.LockX();
    } else if (direct_states && target != nullptr) {
      swerve_.SetModuleStates(*direct_states);
    } else if (drive_when_target && target != nullptr) {
      swerve_.Drive(*target);
    }
    // Intentionally omits Stop() when target is null to verify SwerveDrivetrain
    // automatically resets its slew ramp on idle ticks.
  }

  bool lock_x{false};
  bool drive_when_target{true};
  std::optional<std::array<ModuleState, kModuleCount>> direct_states;
  SwerveDrivetrain swerve_;
  talos::Target<ChassisTarget> target_;
};

// REQ-SAFE-07
TEST(SwerveDrivetrainModes, LockXPointsAllFourWheelsRadiallyAtZeroSpeed) {
  Sim sim{ConfigPath()};
  auto& node = sim.add<ModeTestDrivetrain>("drivetrain");
  SimHardware hw{sim};
  const SwerveGeometry geometry = BuildSwerveGeometry(
      talos::config::ParseRobotConfig(ConfigPath()), "drivetrain");

  hw.enable();
  hw.set_driver_station(talos::testing::DsPacket(ds::kEnabled | ds::kTeleop));
  sim.step(10ms);
  node.lock_x = true;
  talos::testing::PublishTarget(sim, "drivetrain", "teleop",
                                ChassisTarget{0.0, 0.0, 0.0});
  sim.step(20ms);

  // testdata order: back_left (-0.3,+0.3), back_right (-0.3,-0.3),
  // front_left (+0.3,+0.3), front_right (+0.3,-0.3).
  // Shortest path from 0 rot puts BL/FR at -0.125 rot and BR/FL at +0.125 rot.
  const std::array<double, kModuleCount> expected_rot = {
      -kEighthTurnRot, kEighthTurnRot, kEighthTurnRot, -kEighthTurnRot};
  for (std::size_t i = 0; i < kModuleCount; ++i) {
    const auto drive =
        hw.motor_request("drivetrain", geometry.modules[i].drive);
    const auto steer =
        hw.motor_request("drivetrain", geometry.modules[i].steer);
    EXPECT_EQ(drive.mode, Mode::kVelocity) << geometry.modules[i].name;
    EXPECT_NEAR(drive.demand, 0.0, 1e-12) << geometry.modules[i].name;
    EXPECT_EQ(steer.mode, Mode::kPosition) << geometry.modules[i].name;
    EXPECT_NEAR(steer.demand, expected_rot[i], 1e-12)
        << geometry.modules[i].name;
  }
}

// REQ-SAFE-04
TEST(SwerveDrivetrainModes, SetModuleStatesCommandsDirectAndRejectsNonFinite) {
  Sim sim{ConfigPath()};
  auto& node = sim.add<ModeTestDrivetrain>("drivetrain");
  SimHardware hw{sim};
  const SwerveGeometry geometry = BuildSwerveGeometry(
      talos::config::ParseRobotConfig(ConfigPath()), "drivetrain");

  hw.enable();
  hw.set_driver_station(talos::testing::DsPacket(ds::kEnabled | ds::kTeleop));
  sim.step(10ms);
  node.direct_states = std::array<ModuleState, kModuleCount>{
      ModuleState{3.0, 0.1}, ModuleState{4.0, 0.2}, ModuleState{5.0, -0.1},
      ModuleState{6.0, -0.2}};
  talos::testing::PublishTarget(sim, "drivetrain", "teleop",
                                ChassisTarget{0.0, 0.0, 0.0});
  sim.step(20ms);

  for (std::size_t i = 0; i < kModuleCount; ++i) {
    const auto drive =
        hw.motor_request("drivetrain", geometry.modules[i].drive);
    const auto steer =
        hw.motor_request("drivetrain", geometry.modules[i].steer);
    EXPECT_EQ(drive.mode, Mode::kVelocity);
    EXPECT_NEAR(drive.demand, (*node.direct_states)[i].drive_rps, 1e-12);
    EXPECT_EQ(steer.mode, Mode::kPosition);
    EXPECT_NEAR(steer.demand, (*node.direct_states)[i].steer_rot, 1e-12);
  }

  // A single non-finite module setpoint fails closed for the entire drivetrain.
  (*node.direct_states)[2].drive_rps = std::numeric_limits<double>::quiet_NaN();
  talos::testing::PublishTarget(sim, "drivetrain", "teleop",
                                ChassisTarget{0.0, 0.0, 0.0});
  sim.step(20ms);
  for (std::size_t i = 0; i < kModuleCount; ++i) {
    EXPECT_EQ(hw.motor_request("drivetrain", geometry.modules[i].drive).mode,
              Mode::kNeutral);
    EXPECT_EQ(hw.motor_request("drivetrain", geometry.modules[i].steer).mode,
              Mode::kNeutral);
  }
}

// --- SwerveDrivetrain::SampleAttitude ---------------------------------------

class AttitudeTestDrivetrain {
 public:
  explicit AttitudeTestDrivetrain(talos::Node& node)
      : node_{node},
        swerve_{node},
        attitude_pub_{node.publish<world::ChassisAttitude>(topics::kAttitude)} {
  }

  void update() {
    swerve_.Sample();
    last_attitude = swerve_.SampleAttitude();
    last_now_ns = node_.now().nanos();
    attitude_pub_.send(last_attitude);
  }

  talos::Node& node_;
  SwerveDrivetrain swerve_;
  talos::Publisher<world::ChassisAttitude> attitude_pub_;
  world::ChassisAttitude last_attitude{};
  std::int64_t last_now_ns{0};
};

// REQ-CONTRACT-25: SampleAttitude publishes Pigeon2 roll and pitch in radians
// stamped with gyro acquisition time without altering DrivetrainState.
TEST(SwerveDrivetrainAttitude, PublishesValidConnectedAttitude) {
  constexpr auto kConverged = 60ms;
  constexpr double kRollRot = 0.05;
  constexpr double kPitchRot = -0.025;
  // Hardware wire carries gyro attitude at float32 precision.
  constexpr double kToleranceRad = 1e-6;

  Sim sim{ConfigPath()};
  auto& node = sim.add<AttitudeTestDrivetrain>("drivetrain");
  SimHardware hw{sim};

  EXPECT_STREQ(topics::kAttitude, "/drivetrain/state/attitude");
  hw.set_gyro_attitude("drivetrain", "drivetrain_imu", kPitchRot, kRollRot);
  sim.step(kConverged);

  EXPECT_TRUE(node.last_attitude.valid());
  EXPECT_NEAR(node.last_attitude.roll_rad(), ToRadians(kRollRot),
              kToleranceRad);
  EXPECT_NEAR(node.last_attitude.pitch_rad(), ToRadians(kPitchRot),
              kToleranceRad);
  EXPECT_GT(node.last_attitude.sample_time_ns(), 0u);
  EXPECT_LE(static_cast<std::int64_t>(node.last_attitude.sample_time_ns()),
            node.last_now_ns);

  const auto published = sim.latest<world::ChassisAttitude>(topics::kAttitude);
  ASSERT_TRUE(published.has_value());
  EXPECT_TRUE(published->valid());
  EXPECT_NEAR(published->roll_rad(), ToRadians(kRollRot), kToleranceRad);
  EXPECT_NEAR(published->pitch_rad(), ToRadians(kPitchRot), kToleranceRad);
}

// REQ-CONTRACT-25: SampleAttitude fails closed to valid = false and zero
// roll/pitch when the gyro disconnects or reports non-finite attitude values.
TEST(SwerveDrivetrainAttitude, FailsClosedWhenDisconnectedOrNonFinite) {
  constexpr auto kConverged = 60ms;
  constexpr double kRollRot = 0.04;
  constexpr double kPitchRot = -0.03;
  constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
  constexpr double kInf = std::numeric_limits<double>::infinity();

  Sim sim{ConfigPath()};
  auto& node = sim.add<AttitudeTestDrivetrain>("drivetrain");
  SimHardware hw{sim};

  hw.set_gyro_attitude("drivetrain", "drivetrain_imu", kPitchRot, kRollRot);
  sim.step(kConverged);
  ASSERT_TRUE(node.last_attitude.valid());

  // Disconnected gyro resets attitude to zero and marks valid = false while
  // falling back to node_.now() for sample_time_ns.
  hw.set_connected("drivetrain", "drivetrain_imu", false);
  sim.step(20ms);
  EXPECT_FALSE(node.last_attitude.valid());
  EXPECT_DOUBLE_EQ(node.last_attitude.roll_rad(), 0.0);
  EXPECT_DOUBLE_EQ(node.last_attitude.pitch_rad(), 0.0);
  EXPECT_EQ(node.last_attitude.sample_time_ns(),
            static_cast<std::uint64_t>(node.last_now_ns));

  // Reconnected valid reading restores valid = true.
  hw.set_connected("drivetrain", "drivetrain_imu", true);
  sim.step(20ms);
  EXPECT_TRUE(node.last_attitude.valid());

  // Non-finite roll/pitch fails closed to valid = false and zero angles.
  hw.set_gyro_attitude("drivetrain", "drivetrain_imu", kNaN, kRollRot);
  sim.step(20ms);
  EXPECT_FALSE(node.last_attitude.valid());
  EXPECT_DOUBLE_EQ(node.last_attitude.roll_rad(), 0.0);
  EXPECT_DOUBLE_EQ(node.last_attitude.pitch_rad(), 0.0);

  hw.set_gyro_attitude("drivetrain", "drivetrain_imu", kPitchRot, kInf);
  sim.step(20ms);
  EXPECT_FALSE(node.last_attitude.valid());
  EXPECT_DOUBLE_EQ(node.last_attitude.roll_rad(), 0.0);
  EXPECT_DOUBLE_EQ(node.last_attitude.pitch_rad(), 0.0);
}

}  // namespace
}  // namespace drivetrain
