// What a follower and the CANcoders it reads report in each simulated
// backend, judged against what the RoboRIO reports, not against the other
// simulator. PhoenixBackend::Read (controller_processor/rio/src/main/cpp/
// PhoenixBackend.cpp) reports each TalonFX's Position and Velocity as
// Phoenix gives them and negates them only for an opposed follower on rotor
// feedback; a TalonFX on a RemoteCANcoder reports that CANcoder's reading
// over its own SensorToMechanismRatio, so every TalonFX on one CANcoder
// reports the one reading, a follower's not negated. The CANcoder's own
// sample is that reading, wrapped to [-0.5, 0.5) (CANcoderAbsoluteRot).
#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <type_traits>

#include "feedback.h"
#include "sim_backend.h"
#include "sim_physics.h"

namespace talos::hardware {
namespace {

using sim::PhysicsSimBackend;

enum class Case : uint8_t {
  kRotor,           // both on their own rotors
  kShared,          // both on the master's CANcoder
  kOwn,             // the master on its CANcoder, the follower on its own
  kOwnRotorMaster,  // the master on its rotor, the follower on its CANcoder
};

const char* Name(Case c) {
  switch (c) {
    case Case::kRotor:
      return "rotor";
    case Case::kShared:
      return "shared CANcoder";
    case Case::kOwn:
      return "follower's own CANcoder";
    case Case::kOwnRotorMaster:
      return "follower's own CANcoder, master on its rotor";
  }
  return "?";
}

constexpr uint16_t kMasterId = 1;
constexpr uint16_t kFollowerId = 2;
constexpr uint16_t kMasterEncoderId = 10;
constexpr uint16_t kFollowerEncoderId = 11;
// Different, non-unity ratios and nonzero offsets, so a reading that drops a
// ratio or an offset, or takes another motor's, is caught.
constexpr double kMasterRatio = 2.0;  // sensor_to_mechanism_ratio
constexpr double kFollowerRatio = 5.0;
constexpr double kMasterEncoderOffset = 0.2;
constexpr double kFollowerEncoderOffset = -0.35;
constexpr uint64_t kStepUs = 5000;
constexpr int kSteps = 20;

struct Row {
  Case feedback;
  bool oppose;
  bool follower_first;
  bool follower_neutral;  // its request neutral while the master drives
  bool own_inverted;      // kOwn*: the follower's CANcoder's `inverted`
  // The master mounted the other way round: its motor `inverted` and, when
  // it reads one, its CANcoder's `inverted` too, so it still reports
  // forward travel for a forward demand.
  bool master_inverted = false;
};

MotorConfig Motor(uint16_t id, const char* name, int can_id) {
  MotorConfig m;
  m.id = id;
  m.name = name;
  m.can_id = can_id;
  m.bus = "can_s2";
  return m;
}

// With `with_follower` false, the master alone: what it reports must not
// change when a follower is added, in either order.
Config MakeConfig(const Row& row, bool with_follower) {
  Config c;
  c.commissioned = true;
  c.command_timeout_us = 100000;
  MotorConfig master = Motor(kMasterId, "master", 1);
  MotorConfig follower = Motor(kFollowerId, "follower", 2);
  follower.master_id = kMasterId;
  follower.oppose_master = row.oppose;
  master.sensor_to_mechanism_ratio = kMasterRatio;
  // With rotor feedback the robot reports each rotor over its own ratio;
  // the follower reads -M only while both are geared alike.
  follower.sensor_to_mechanism_ratio =
      row.feedback == Case::kRotor ? kMasterRatio : kFollowerRatio;
  master.inverted = row.master_inverted;
  if (row.feedback == Case::kShared || row.feedback == Case::kOwn) {
    c.sensors.push_back({kMasterEncoderId, "master_encoder",
                         SensorKind::kCANcoder, 20, "can_s2",
                         row.master_inverted, kMasterEncoderOffset});
    master.feedback = Feedback::kRemoteCANcoder;
    master.feedback_sensor_id = kMasterEncoderId;
    follower.feedback = Feedback::kRemoteCANcoder;
    follower.feedback_sensor_id = kMasterEncoderId;
  }
  if (row.feedback == Case::kOwn || row.feedback == Case::kOwnRotorMaster) {
    follower.feedback = Feedback::kRemoteCANcoder;
    c.sensors.push_back({kFollowerEncoderId, "follower_encoder",
                         SensorKind::kCANcoder, 21, "can_s2", row.own_inverted,
                         kFollowerEncoderOffset});
    follower.feedback_sensor_id = kFollowerEncoderId;
  }
  if (!with_follower) {
    c.motors.push_back(master);
  } else if (row.follower_first) {
    c.motors.push_back(follower);
    c.motors.push_back(master);
  } else {
    c.motors.push_back(master);
    c.motors.push_back(follower);
  }
  return c;
}

// Drives the master forward for kSteps reads; the follower's request is its
// master's mode with no demand (ResolveFollowers), or neutral.
template <typename Sim>
State Run(const Config& config, const Row& row) {
  Sim backend;
  EXPECT_TRUE(backend.Configure(config));
  // The ideal backend reaches a velocity demand; the physics backend, with
  // no gains configured, is driven by duty cycle.
  constexpr bool kIdeal = std::is_same_v<Sim, SimBackend>;
  const MotorRequest drive =
      kIdeal ? MotorRequest{.id = kMasterId,
                            .mode = Mode::kVelocity,
                            .demand = 3.0}
             : MotorRequest{
                   .id = kMasterId, .mode = Mode::kDutyCycle, .demand = 0.3};
  std::array<MotorRequest, 2> commands{};
  for (std::size_t i = 0; i < config.motors.size(); ++i) {
    commands[i] =
        config.motors[i].id == kMasterId
            ? drive
            : MotorRequest{
                  .id = kFollowerId,
                  .mode = row.follower_neutral ? Mode::kNeutral : drive.mode};
  }
  EXPECT_TRUE(backend.Apply(
      std::span<const MotorRequest>(commands.data(), config.motors.size())));
  State state{};
  uint64_t now_us = 0;
  for (int i = 0; i < kSteps; ++i) {
    now_us += kStepUs;
    state.sample_time_us = now_us;
    backend.Read(state);
  }
  return state;
}

// A CANcoder position compared across its [-0.5, 0.5) wrap.
void ExpectSameAngle(double actual, double expected, const char* what) {
  EXPECT_NEAR(std::remainder(actual - expected, 1.0), 0.0, 1e-9)
      << what << ": " << actual << ", expected " << expected;
}

template <typename Sim>
void CheckAgainstTheRobot() {
  for (const Case feedback :
       {Case::kRotor, Case::kShared, Case::kOwn, Case::kOwnRotorMaster}) {
    const bool own_cancoder =
        feedback == Case::kOwn || feedback == Case::kOwnRotorMaster;
    for (const bool oppose : {false, true}) {
      for (const bool follower_first : {false, true}) {
        for (const bool follower_neutral : {false, true}) {
          // A neutral follower's rotor is its own motion, which the robot
          // table does not fix; only a CANcoder reading is the sensor's.
          if (feedback == Case::kRotor && follower_neutral) continue;
          for (const bool own_inverted : {false, true}) {
            if (!own_cancoder && own_inverted) continue;
            for (const bool master_inverted : {false, true}) {
              const Row row{feedback,         oppose,       follower_first,
                            follower_neutral, own_inverted, master_inverted};
              SCOPED_TRACE(testing::Message()
                           << Name(feedback) << ", oppose=" << oppose
                           << ", follower listed first=" << follower_first
                           << ", follower neutral=" << follower_neutral
                           << ", own CANcoder inverted=" << own_inverted
                           << ", master inverted=" << master_inverted);
              const Config config = MakeConfig(row, true);
              const State s = Run<Sim>(config, row);
              const State alone = Run<Sim>(MakeConfig(row, false), row);
              const std::size_t mi = follower_first ? 1 : 0;
              const std::size_t fi = 1 - mi;
              const MotorSample& master = s.motors[mi];
              const MotorSample& follower = s.motors[fi];
              // The master moves the mechanism, forward, and reports what it
              // reports with no follower configured.
              EXPECT_GT(master.velocity_rps, 0.5);
              EXPECT_NEAR(master.position_rot, alone.motors[0].position_rot,
                          1e-9);
              EXPECT_NEAR(master.velocity_rps, alone.motors[0].velocity_rps,
                          1e-9);
              const double m = master.position_rot;
              const double v = master.velocity_rps;
              switch (feedback) {
                case Case::kRotor: {
                  // PhoenixBackend negates an opposed follower's rotor
                  // position and velocity.
                  const double sign = oppose ? -1.0 : 1.0;
                  EXPECT_NEAR(follower.position_rot, sign * m, 1e-9);
                  EXPECT_NEAR(follower.velocity_rps, sign * v, 1e-9);
                  break;
                }
                case Case::kShared: {
                  // One CANcoder, one reading: the master reports it over its
                  // ratio, so does the follower over its own, not negated.
                  const double reading = m * kMasterRatio;
                  const double rate = v * kMasterRatio;
                  EXPECT_NEAR(follower.position_rot, reading / kFollowerRatio,
                              1e-9);
                  EXPECT_NEAR(follower.velocity_rps, rate / kFollowerRatio,
                              1e-9);
                  ExpectSameAngle(s.sensors[0].position_rot, reading,
                                  "CANcoder position");
                  EXPECT_NEAR(s.sensors[0].velocity_rps, rate, 1e-9);
                  break;
                }
                case Case::kOwn:
                case Case::kOwnRotorMaster: {
                  const bool master_cancoder = feedback == Case::kOwn;
                  if (master_cancoder) {
                    ExpectSameAngle(s.sensors[0].position_rot, m * kMasterRatio,
                                    "master's CANcoder position");
                    EXPECT_NEAR(s.sensors[0].velocity_rps, v * kMasterRatio,
                                1e-9);
                  }
                  // The follower's CANcoder turns with the mechanism (the
                  // master's travel from its feedback's zero), in its own
                  // direction and with its own offset. The master's reported
                  // travel is the mechanism's in the master's direction, so
                  // an inverted master's is the mechanism's negated.
                  const double direction = (own_inverted ? -1.0 : 1.0) *
                                           (master_inverted ? -1.0 : 1.0);
                  const double travel =
                      master_cancoder ? m - kMasterEncoderOffset / kMasterRatio
                                      : m;
                  const double reading = direction * travel * kFollowerRatio +
                                         kFollowerEncoderOffset;
                  const double rate = direction * v * kFollowerRatio;
                  EXPECT_NEAR(follower.position_rot, reading / kFollowerRatio,
                              1e-9);
                  EXPECT_NEAR(follower.velocity_rps, rate / kFollowerRatio,
                              1e-9);
                  const auto& sample = s.sensors[master_cancoder ? 1 : 0];
                  ExpectSameAngle(sample.position_rot, reading,
                                  "follower's CANcoder position");
                  EXPECT_NEAR(sample.velocity_rps, rate, 1e-9);
                  break;
                }
              }
            }
          }
        }
      }
    }
  }
}

// REQ-DEV-47
TEST(FollowerFeedback, SimBackendReportsWhatTheRobotReports) {
  CheckAgainstTheRobot<SimBackend>();
}

// REQ-DEV-47
TEST(FollowerFeedback, PhysicsSimBackendReportsWhatTheRobotReports) {
  CheckAgainstTheRobot<PhysicsSimBackend>();
}

// SensorToMechanism, which SimBackend and testing::SimHardware share, by
// itself: the configured ratio when it is a positive finite number, else 1.
// REQ-DEV-47, REQ-DEV-07
TEST(FollowerFeedback, SensorToMechanismIsTheRatioOrOne) {
  struct Case {
    double configured;
    double ratio;
  };
  for (const Case c :
       {Case{2.0, 2.0}, Case{0.5, 0.5}, Case{3.75, 3.75}, Case{0.0, 1.0},
        Case{-2.0, 1.0}, Case{std::numeric_limits<double>::infinity(), 1.0},
        Case{std::numeric_limits<double>::quiet_NaN(), 1.0}}) {
    SCOPED_TRACE(c.configured);
    MotorConfig motor;
    motor.sensor_to_mechanism_ratio = c.configured;
    EXPECT_EQ(SensorToMechanism(motor), c.ratio);
  }
}

// A follower on its master's CANcoder reports the CANcoder's reading, which
// no clamp of the follower's own axis can move. Its soft limit therefore
// acts on that reading: output that would carry the reading further past a
// limit it has reached is neutral, and the reading is left as the sensor
// gives it; output back inside drives again. Under PhysicsSimBackend's clamp
// of its own axis, the follower reported a position the CANcoder did not
// read. Which way an output carries the reading is the root master's output
// direction times the CANcoder's: with the master's motor or its CANcoder
// inverted, a forward demand carries the reading toward the reverse limit.
// REQ-DEV-47, REQ-DEV-10
TEST(FollowerFeedback, PhysicsFollowerSoftLimitGatesWithoutMovingItsReading) {
  struct Variant {
    const char* name;
    bool motor_inverted;     // the master's motor
    bool cancoder_inverted;  // the master's CANcoder, which both read
  };
  for (const Variant variant :
       {Variant{"neither inverted", false, false},
        Variant{"CANcoder inverted", false, true},
        Variant{"master motor inverted", true, false}}) {
    // A forward demand turns the reading down when exactly one is inverted.
    const bool reverse = variant.motor_inverted != variant.cancoder_inverted;
    const double limit_rot = reverse ? -0.5 : 0.5;  // follower units
    const double past = reverse ? -1.0 : 1.0;       // the side past the limit
    for (const bool oppose : {false, true}) {
      for (const bool follower_first : {false, true}) {
        SCOPED_TRACE(testing::Message()
                     << variant.name << ", oppose=" << oppose
                     << ", follower listed first=" << follower_first);
        const Row row{Case::kShared, oppose, follower_first, false, false};
        Config config = MakeConfig(row, true);
        const std::size_t mi = follower_first ? 1 : 0;
        const std::size_t fi = 1 - mi;
        config.motors[mi].inverted = variant.motor_inverted;
        config.sensors[0].inverted = variant.cancoder_inverted;
        config.motors[fi].soft_limits = true;
        config.motors[fi].forward_limit_rot = reverse ? 10.0 : limit_rot;
        config.motors[fi].reverse_limit_rot = reverse ? limit_rot : -10.0;
        // No current limit, so each motor's volts carry its output's sign.
        for (auto& m : config.motors) {
          m.stator_limit_a = m.supply_limit_a = 0.0;
        }
        PhysicsSimBackend backend;
        ASSERT_TRUE(backend.Configure(config));
        std::array<MotorRequest, 2> commands{};
        commands[mi] = {
            .id = kMasterId, .mode = Mode::kDutyCycle, .demand = 0.3};
        commands[fi] = {.id = kFollowerId, .mode = Mode::kDutyCycle};
        ASSERT_TRUE(backend.Apply(commands));
        State s{};
        uint64_t now_us = 0;
        const auto step = [&](int steps) {
          for (int i = 0; i < steps; ++i) {
            now_us += kStepUs;
            s.sample_time_us = now_us;
            backend.Read(s);
          }
        };
        step(2);
        ASSERT_LT(past * s.motors[fi].position_rot, past * limit_rot);
        EXPECT_NE(backend.applied_voltage(fi), 0.0);  // inside: it follows
        step(60);
        // Past its limit: held neutral, its reading still the CANcoder's.
        EXPECT_GT(past * s.motors[fi].position_rot, past * limit_rot + 0.1);
        EXPECT_NEAR(s.motors[fi].position_rot,
                    s.motors[mi].position_rot * kMasterRatio / kFollowerRatio,
                    1e-9);
        EXPECT_EQ(backend.applied_voltage(fi), 0.0);
        EXPECT_EQ(s.motors[fi].voltage, 0.0);
        EXPECT_GT(s.motors[mi].voltage, 0.0);
        // Output that carries the reading back inside drives.
        commands[mi].demand = -0.3;
        ASSERT_TRUE(backend.Apply(commands));
        step(1);
        ASSERT_GT(past * s.motors[fi].position_rot, past * limit_rot);
        EXPECT_NEAR(backend.applied_voltage(fi),
                    backend.applied_voltage(mi) * (oppose ? -1.0 : 1.0), 1e-9);
        EXPECT_LT(backend.applied_voltage(mi), 0.0);
      }
    }
  }
}

}  // namespace
}  // namespace talos::hardware
