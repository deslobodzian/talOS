#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "config.h"
#include "gateway.h"
#include "gateway_test_helpers.h"
#include "gateway_test_support.h"
#include "messages.h"

namespace talos::hardware {
namespace {

using namespace gateway_test;  // NOLINT(google-build-using-namespace)

// REQ-SAFE-22
TEST_F(SwerveGatewayTest, InvalidMotorFeedbackIsolatesOnlyThatMotor) {
  backend.invalid_motor = config.motors[0].id;
  g.Tick(1000, true);
  ASSERT_TRUE(g.Accept(Request(g), 1, 1000));
  ASSERT_EQ(backend.last_requests.size(), config.motors.size());
  EXPECT_EQ(backend.last_requests[0].mode, Mode::kNeutral);
  EXPECT_EQ(backend.last_requests[1].mode, Mode::kVelocity);
  EXPECT_EQ(g.snapshot().counters.neutralized_motor_count, 1u);
  EXPECT_FALSE(g.snapshot().flags & kHardwareFault);
}

// REQ-SAFE-22
TEST(Gateway, NeutralizedMasterAlsoNeutralizesFollowerRegardlessOfOrder) {
  for (bool master_first : {false, true}) {
    auto config = SwerveConfig(true);
    const std::size_t master = master_first ? 0 : 1;
    const std::size_t follower = master_first ? 1 : 0;
    config.motors[follower].master_id = config.motors[master].id;
    for (int failure = 0; failure < 4; ++failure) {
      FakeBackend backend;
      if (failure == 0) backend.invalid_motor = config.motors[master].id;
      if (failure == 1) {
        config.motors[master].feedback = Feedback::kRemoteCANcoder;
        config.motors[master].feedback_sensor_id = config.sensors[0].id;
        backend.invalid_sensor = config.sensors[0].id;
      }
      Gateway gateway{config, backend, 1};
      gateway.Tick(1000, true);
      auto command = Request(gateway);
      if (failure == 2) command.motors[master].mode = Mode::kNeutral;
      if (failure == 3) command.motors[master].demand = 1e9;
      ASSERT_TRUE(gateway.Accept(command, 1, 1000));
      EXPECT_EQ(backend.last_requests[master].mode, Mode::kNeutral);
      EXPECT_EQ(backend.last_requests[follower].mode, Mode::kNeutral);
      if (failure == 3) {
        // A sanitized master takes its follower with it; both count.
        EXPECT_EQ(gateway.snapshot().counters.neutralized_motor_count, 2u);
      }
    }
  }
}

TEST(Gateway, InvalidRemoteFeedbackIsolatesOnlyItsMotor) {
  FakeBackend backend;
  auto config = SwerveConfig(true);
  std::size_t steer_index = 0;
  while (config.motors[steer_index].feedback != Feedback::kRemoteCANcoder) {
    ++steer_index;
  }
  backend.invalid_sensor = config.motors[steer_index].feedback_sensor_id;
  Gateway g{config, backend, 1};
  g.Tick(1000, true);
  ASSERT_TRUE(g.Accept(Request(g), 1, 1000));
  for (std::size_t i = 0; i < config.motors.size(); ++i) {
    EXPECT_EQ(backend.last_requests[i].mode,
              i == steer_index ? Mode::kNeutral : Mode::kVelocity);
  }
  EXPECT_EQ(g.snapshot().counters.neutralized_motor_count, 1u);
  EXPECT_FALSE(g.snapshot().flags & kHardwareFault);
}

// The bench's CAN silences froze the feedback of its one Talon FX for
// 64-66 ms (TODO.md RESET-3). Feedback younger than command_timeout_us still
// counts: through the gap the command in force keeps driving, with no
// neutral, no fault and no new epoch, and a command built during it drives.
// REQ-SAFE-22
TEST(Gateway, LateFeedbackUnderTheTimeoutKeepsDriving) {
  Config config;
  config.commissioned = true;
  config.motors.push_back(MakeMotor(1, "motor", 1));
  ASSERT_EQ(config.command_timeout_us, 100000u);
  FakeBackend backend;
  Gateway g{config, backend, 1};
  g.Tick(1000, true);
  ASSERT_TRUE(g.Accept(Request(g), 1, 1000));
  const auto epoch = g.snapshot().epoch;
  const int applied = backend.applied;
  const int neutrals = backend.neutral;
  for (uint64_t now = 6000; now <= 66000; now += 5000) {
    backend.age_us = static_cast<uint32_t>(now - 1000);
    g.Tick(now, true);
    const auto s = g.snapshot();
    ASSERT_TRUE(s.motors[0].valid) << now;
    EXPECT_TRUE(s.flags & kCommandActive) << now;
    EXPECT_FALSE(s.flags & kHardwareFault) << now;
    EXPECT_EQ(s.epoch, epoch) << now;
  }
  EXPECT_EQ(backend.applied, applied);
  EXPECT_EQ(backend.neutral, neutrals);
  EXPECT_EQ(backend.last_requests[0].mode, Mode::kVelocity);
  ASSERT_TRUE(g.Accept(Request(g), 2, 66000));
  EXPECT_EQ(backend.last_requests[0].mode, Mode::kVelocity);
  EXPECT_EQ(g.snapshot().counters.neutralized_motor_count, 0u);
}

// A position or velocity sample command_timeout_us old, of a motor or of the
// remote CANcoder a motor steers by, is invalid whatever the backend says:
// that motor goes neutral and is counted, the rest drive, and with other
// devices still valid it is no hardware fault.
// REQ-SAFE-22
TEST(Gateway, FeedbackAtTheTimeoutIsolatesItsMotor) {
  const auto config = SwerveConfig(true);
  const auto drive = MotorIndex(config, Feedback::kRotor);
  const auto steer = MotorIndex(config, Feedback::kRemoteCANcoder);
  const uint16_t drive_id = config.motors[drive].id;
  const uint16_t encoder_id = config.motors[steer].feedback_sensor_id;
  for (int row = 0; row < 4; ++row) {
    SCOPED_TRACE(row == 0   ? "motor position age"
                 : row == 1 ? "motor velocity age"
                 : row == 2 ? "remote CANcoder position age"
                            : "remote CANcoder velocity age");
    FakeBackend backend;
    Gateway g{config, backend, 1};
    g.Tick(1000, true);
    const uint32_t bound = config.command_timeout_us;
    if (row == 0) backend.position_ages[drive_id] = bound;
    if (row == 1) backend.velocity_ages[drive_id] = bound;
    if (row == 2) backend.position_ages[encoder_id] = bound;
    if (row == 3) backend.velocity_ages[encoder_id] = bound;
    const std::size_t isolated = row >= 2 ? steer : drive;
    g.Tick(6000, true);
    ASSERT_TRUE(g.Accept(Request(g), 1, 6000));
    for (std::size_t i = 0; i < config.motors.size(); ++i) {
      EXPECT_EQ(backend.last_requests[i].mode,
                i == isolated ? Mode::kNeutral : Mode::kVelocity)
          << config.motors[i].name;
    }
    const auto s = g.snapshot();
    EXPECT_EQ(s.counters.neutralized_motor_count, 1u);
    EXPECT_FALSE(s.flags & kHardwareFault);
  }
}

// The swerve config plus a follower of its first rotor-feedback motor.
struct FollowedSwerve {
  Config config = SwerveConfig(true);
  std::size_t drive = MotorIndex(config, Feedback::kRotor);
  std::size_t steer = MotorIndex(config, Feedback::kRemoteCANcoder);
  std::size_t follower = config.motors.size();
  FollowedSwerve() {
    auto motor = config.motors[drive];
    motor.id = 100;
    motor.name = "drive_follower";
    motor.can_id = 60;
    motor.master_id = config.motors[drive].id;
    config.motors.push_back(motor);
  }
};

// A motor whose feedback goes invalid while a command drives it is sent
// neutral in the tick that finds it invalid, with its follower, without
// waiting for the next command; the other motors keep their demands, no
// hardware fault is raised and the command stays in force. That neutral is
// not counted in neutralized_motor_count (which counts sanitized demands of
// accepted commands). FeedbackFresh makes an age one microsecond under
// command_timeout_us fresh and an age at it invalid, so the first stops
// nothing.
// REQ-SAFE-22
TEST(Gateway, InvalidFeedbackNeutralizesAtThatTick) {
  const FollowedSwerve swerve;
  const auto& config = swerve.config;
  const uint32_t bound = config.command_timeout_us;
  for (int row = 0; row < 3; ++row) {
    SCOPED_TRACE(row == 0   ? "motor position age"
                 : row == 1 ? "remote CANcoder position age"
                            : "backend reports it invalid");
    const uint16_t aged = row == 0
                              ? config.motors[swerve.drive].id
                              : config.motors[swerve.steer].feedback_sensor_id;
    FakeBackend backend;
    Gateway g{config, backend, 1};
    g.Tick(1000, true);
    ASSERT_TRUE(g.Accept(Request(g), 1, 1000));
    const auto epoch = g.snapshot().epoch;
    const int neutrals = backend.neutral;
    int applied = backend.applied;
    if (row < 2) {
      backend.position_ages[aged] = bound - 1;
      g.Tick(6000, true);
      EXPECT_EQ(backend.applied, applied);
      for (const auto& request : backend.last_requests) {
        EXPECT_EQ(request.mode, Mode::kVelocity) << request.id;
      }
      backend.position_ages[aged] = bound;
    } else {
      backend.invalid_motor = config.motors[swerve.drive].id;
    }
    g.Tick(7000, true);
    EXPECT_EQ(backend.applied, applied + 1);
    for (std::size_t i = 0; i < config.motors.size(); ++i) {
      const bool isolated = row == 1
                                ? i == swerve.steer
                                : i == swerve.drive || i == swerve.follower;
      EXPECT_EQ(backend.last_requests[i].mode,
                isolated ? Mode::kNeutral : Mode::kVelocity)
          << config.motors[i].name;
    }
    const auto s = g.snapshot();
    EXPECT_FALSE(s.flags & kHardwareFault);
    EXPECT_TRUE(s.flags & kCommandActive);
    EXPECT_EQ(s.epoch, epoch);
    EXPECT_EQ(s.counters.neutralized_motor_count, 0u);
    EXPECT_EQ(backend.neutral, neutrals);
    applied = backend.applied;
    g.Tick(8000, true);  // Already neutral: nothing more to send.
    EXPECT_EQ(backend.applied, applied);
  }
}

// With no command in force (expired, or disabled), a motor whose feedback
// goes invalid sends no Apply: the gateway still holds the last command's
// demands, and the tick's neutral pass must not resend them; Tick's
// Neutral() already stops every output.
// REQ-SAFE-22
TEST(Gateway, InvalidFeedbackWithNoCommandInForceAppliesNothing) {
  const FollowedSwerve swerve;
  const auto& config = swerve.config;
  for (const bool disable : {false, true}) {
    SCOPED_TRACE(disable ? "disabled" : "expired");
    FakeBackend backend;
    Gateway g{config, backend, 1};
    g.Tick(1000, true);
    ASSERT_TRUE(g.Accept(Request(g), 1, 1000));
    const int applied = backend.applied;
    const uint64_t idle = disable ? 6000 : 1000 + config.command_timeout_us;
    g.Tick(idle, !disable);
    ASSERT_FALSE(g.snapshot().flags & kCommandActive);
    backend.position_ages[config.motors[swerve.drive].id] =
        config.command_timeout_us;
    const int neutrals = backend.neutral;
    g.Tick(idle + 5000, !disable);
    ASSERT_FALSE(g.snapshot().motors[swerve.drive].valid);
    EXPECT_EQ(backend.applied, applied);
    EXPECT_GT(backend.neutral, neutrals);
  }
}

// A motor whose feedback was invalid drives again only on a command whose
// observed State shows it valid: neither the command in force when it went
// invalid nor one built on a State that showed it invalid moves it once its
// feedback returns, while the other motors drive on both; the first command
// observing a State with it valid drives it.
// REQ-SAFE-22
TEST(Gateway, RecoveredMotorNeedsALaterObservation) {
  const FollowedSwerve swerve;
  const auto& config = swerve.config;
  for (int row = 0; row < 2; ++row) {
    SCOPED_TRACE(row == 0 ? "motor position age"
                          : "remote CANcoder position age");
    const uint16_t aged = row == 0
                              ? config.motors[swerve.drive].id
                              : config.motors[swerve.steer].feedback_sensor_id;
    FakeBackend backend;
    Gateway g{config, backend, 1};
    const auto expect_isolated = [&](const char* phase, bool neutral) {
      SCOPED_TRACE(phase);
      for (std::size_t i = 0; i < config.motors.size(); ++i) {
        const bool isolated = row == 1
                                  ? i == swerve.steer
                                  : i == swerve.drive || i == swerve.follower;
        EXPECT_EQ(backend.last_requests[i].mode,
                  neutral && isolated ? Mode::kNeutral : Mode::kVelocity)
            << config.motors[i].name;
      }
    };
    g.Tick(1000, true);
    const auto before = Request(g);
    ASSERT_TRUE(g.Accept(before, 1, 1000));
    backend.position_ages[aged] = config.command_timeout_us;
    g.Tick(6000, true);
    const auto during = Request(g);
    expect_isolated("invalid", true);
    backend.position_ages.erase(aged);
    const int applied = backend.applied;
    g.Tick(11000, true);
    ASSERT_TRUE(g.snapshot().flags & kCommandActive);
    EXPECT_EQ(backend.applied, applied);
    expect_isolated("recovered, command in force", true);
    ASSERT_TRUE(g.Accept(before, 2, 11000));
    expect_isolated("command observed before it went invalid", true);
    ASSERT_TRUE(g.Accept(during, 3, 11000));
    expect_isolated("command observed while it was invalid", true);
    ASSERT_TRUE(g.Accept(Request(g), 4, 11000));
    expect_isolated("command observed after it recovered", false);
  }
}

// Every motor and CAN sensor command_timeout_us old is total loss, though the
// backend reports each sample valid: the State carries the hardware fault,
// the epoch advances and outputs go neutral, so a command built before the
// loss never drives after the feedback returns.
// REQ-SAFE-22, REQ-SAFE-18
TEST_F(SwerveGatewayTest, EveryDeviceAtTheTimeoutIsTotalLoss) {
  g.Tick(1000, true);
  const auto before = Request(g);
  ASSERT_TRUE(g.Accept(before, 1, 1000));
  const auto epoch = g.snapshot().epoch;
  const int neutrals = backend.neutral;
  backend.age_us = config.command_timeout_us;
  g.Tick(6000, true);
  const auto s = g.snapshot();
  EXPECT_TRUE(s.flags & kHardwareFault);
  EXPECT_FALSE(s.flags & kCommandActive);
  EXPECT_GT(s.epoch, epoch);
  EXPECT_GT(backend.neutral, neutrals);
  backend.age_us = 0;
  g.Tick(11000, true);
  EXPECT_FALSE(g.snapshot().flags & kHardwareFault);
  EXPECT_FALSE(g.Accept(before, 2, 11000));
  EXPECT_TRUE(g.Accept(Request(g), 3, 11000));
}

// Total feedback loss advances the epoch whether or not a command is in
// force. Enabled with none in force (just enabled, or idle past the timeout),
// a request built from the State before the loss and arriving once the
// feedback returns, still inside command_timeout_us, must not drive on that
// pre-loss observation.
// REQ-SAFE-18
TEST_F(SwerveGatewayTest, TotalLossWhileInactiveAdvancesTheEpoch) {
  g.Tick(1000, true);
  ASSERT_FALSE(g.snapshot().flags & kCommandActive);
  const auto before = Request(g);
  backend.healthy = false;
  g.Tick(6000, true);
  ASSERT_TRUE(g.snapshot().flags & kHardwareFault);
  EXPECT_NE(g.snapshot().epoch, before.epoch);
  backend.healthy = true;
  g.Tick(11000, true);
  ASSERT_FALSE(g.snapshot().flags & kHardwareFault);
  EXPECT_FALSE(g.Accept(before, 1, 11000));
  EXPECT_EQ(backend.applied, 0);
  EXPECT_TRUE(g.Accept(Request(g), 2, 11000));
}

// Total loss is not latched and clears in its own epoch, so a command built
// on a State of the loss still matches once the feedback returns. It drives
// nothing: its motors go neutral (motor_drives_from_) and so do its digital
// and PWM outputs, sent false and off; a command observing the recovered
// State applies them as sent.
// REQ-SAFE-18, REQ-SAFE-22
TEST(Gateway, ACommandObservingTotalLossDrivesNoOutputAfterIt) {
  const auto config = WithSolenoidAndServo();
  const auto with_outputs = [](Command c) {
    return WithOutputs(c, true, PwmMode::kPulse, 0.5);
  };
  FakeBackend backend;
  Gateway g{config, backend, 1};
  g.Tick(1000, true);
  backend.healthy = false;
  g.Tick(6000, true);
  ASSERT_TRUE(g.snapshot().flags & kHardwareFault);
  const auto during_first = with_outputs(Request(g));
  // A second loss tick in the same epoch advances outputs_drive_from_ past
  // 11000; commands observing either loss tick (6000 or 11000) must hold
  // motors neutral, DIO false, and PWM off once the loss clears.
  g.Tick(11000, true);
  ASSERT_TRUE(g.snapshot().flags & kHardwareFault);
  const auto during_second = with_outputs(Request(g));
  ASSERT_EQ(during_second.epoch, during_first.epoch);
  backend.healthy = true;
  g.Tick(16000, true);
  ASSERT_FALSE(g.snapshot().flags & kHardwareFault);
  ASSERT_EQ(g.snapshot().epoch, during_first.epoch);
  uint64_t seq = 0;
  for (const auto& during : {during_first, during_second}) {
    SCOPED_TRACE(during.observed_time_us);
    ASSERT_TRUE(g.Accept(during, ++seq, 16000));
    for (const auto& request : backend.last_requests) {
      EXPECT_EQ(request.mode, Mode::kNeutral);
    }
    ASSERT_EQ(backend.last_digital_outputs.size(), 1u);
    EXPECT_FALSE(backend.last_digital_outputs[0].value);
    ASSERT_EQ(backend.last_pwm_outputs.size(), 1u);
    EXPECT_EQ(backend.last_pwm_outputs[0].mode, PwmMode::kOff);
    EXPECT_EQ(backend.last_pwm_outputs[0].output, 0.0);
  }

  ASSERT_TRUE(g.Accept(with_outputs(Request(g)), ++seq, 16000));
  for (const auto& request : backend.last_requests) {
    EXPECT_EQ(request.mode, Mode::kVelocity);
  }
  EXPECT_TRUE(backend.last_digital_outputs[0].value);
  EXPECT_EQ(backend.last_pwm_outputs[0],
            (PwmRequest{41, PwmMode::kPulse, 0.5}));
}

// A failed read pass is total loss whatever the samples show, and the Backend
// contract lets Read return false with a sample still valid. A command
// observing such a State must hold that motor once the loss clears, as it
// holds the digital and PWM outputs: the hold may not depend on the backend
// also marking every sample invalid.
// REQ-SAFE-22
TEST_F(SwerveGatewayTest, ACommandObservingAFailedReadHoldsAValidMotor) {
  g.Tick(1000, true);
  backend.read_fails = true;
  g.Tick(6000, true);
  ASSERT_TRUE(g.snapshot().flags & kHardwareFault);
  ASSERT_TRUE(g.snapshot().motors[0].valid);
  const auto during = Request(g);
  backend.read_fails = false;
  g.Tick(11000, true);
  ASSERT_FALSE(g.snapshot().flags & kHardwareFault);
  ASSERT_EQ(g.snapshot().epoch, during.epoch);
  ASSERT_TRUE(g.Accept(during, 1, 11000));
  for (const auto& request : backend.last_requests) {
    EXPECT_EQ(request.mode, Mode::kNeutral) << "motor " << request.id;
  }

  ASSERT_TRUE(g.Accept(Request(g), 2, 11000));
  for (const auto& request : backend.last_requests) {
    EXPECT_EQ(request.mode, Mode::kVelocity) << "motor " << request.id;
    EXPECT_EQ(request.demand, 1) << "motor " << request.id;
  }
}

// Total loss is judged on the State as published, the gateway's masks
// included: a follower of an invalid master, or the motor a reset CANcoder
// feeds, counts as lost though the backend reads it valid. With such a pair as
// the only CAN devices, an invalid master, or a reset CANcoder, leaves no
// valid sample in the State: the hardware fault, a new epoch and the command
// in force ended. SimHardwareTotalLoss.EverySampleMaskedIsTotalLoss holds
// SimHardware to the same two scenarios.
// REQ-SAFE-22, REQ-DEV-07
TEST(Gateway, EverySampleMaskedIsTotalLoss) {
  for (const bool remote : {false, true}) {
    SCOPED_TRACE(remote ? "remote CANcoder reset" : "master invalid");
    Config config;
    config.commissioned = true;
    MotorConfig first;
    first.id = 1;
    first.name = remote ? "remote" : "master";
    first.can_id = 1;
    first.max_velocity_rps = 20;
    if (remote) {
      config.sensors.push_back(
          {2, "angle", SensorKind::kCANcoder, 2, "can_s2"});
      first.feedback = Feedback::kRemoteCANcoder;
      first.feedback_sensor_id = 2;
      config.motors.push_back(first);
    } else {
      MotorConfig follower = first;
      follower.id = 2;
      follower.name = "follower";
      follower.can_id = 2;
      follower.master_id = first.id;
      config.motors = {first, follower};
    }
    FakeBackend backend;
    Gateway g{config, backend, 1};
    g.Tick(1000, true);
    ASSERT_TRUE(g.Accept(Request(g), 1, 1000));
    const auto epoch = g.snapshot().epoch;
    if (remote) {
      backend.resets = {2};
    } else {
      backend.invalid_motor = 1;
    }
    g.Tick(6000, true);
    const auto s = g.snapshot();
    EXPECT_FALSE(s.motors[remote ? 0 : 1].valid);  // the masked dependent
    EXPECT_TRUE(s.flags & kHardwareFault);
    EXPECT_FALSE(s.flags & kCommandActive);
    EXPECT_EQ(s.epoch, epoch + 1);
  }
}

// A sample the gateway invalidates carries zero in every measured field, as
// one the backend invalidated does: a motor whose position is
// command_timeout_us old, a masked (unavailable) motor and a gyro whose yaw is
// that old all read zero position, velocity, voltage and currents, so a reader
// that skips connected() never takes the frozen values for a measurement.
// Valid samples in the same State keep theirs.
// REQ-CONTRACT-32
TEST(Gateway, InvalidSamplesCarryZeroMeasurements) {
  const auto config = SwerveConfig(true);
  const auto aged = FindMotor(config, 1);    // back_left_drive
  const auto masked = FindMotor(config, 4);  // back_right_drive
  const auto valid = FindMotor(config, 8);   // front_left_drive
  std::size_t gyro = 0;
  while (config.sensors[gyro].kind != SensorKind::kPigeon2) ++gyro;
  FakeBackend backend;
  backend.measurement = 3;
  backend.unavailable = {config.motors[masked].id};
  for (const auto& motor : config.motors) backend.positions[motor.id] = 30;
  backend.position_ages[config.motors[aged].id] = config.command_timeout_us;
  backend.position_ages[config.sensors[gyro].id] = config.command_timeout_us;
  Gateway g{config, backend, 1};
  g.Tick(1000, true);
  const auto s = g.snapshot();
  for (const auto i : {aged, masked}) {
    SCOPED_TRACE(config.motors[i].name);
    const auto& m = s.motors[i];
    EXPECT_FALSE(m.valid);
    EXPECT_EQ(m.position_rot, 0.0);
    EXPECT_EQ(m.velocity_rps, 0.0);
    EXPECT_EQ(m.voltage, 0.0);
    EXPECT_EQ(m.stator_current_a, 0.0);
    EXPECT_EQ(m.supply_current_a, 0.0);
  }
  EXPECT_FALSE(s.sensors[gyro].valid);
  EXPECT_EQ(s.sensors[gyro].position_rot, 0.0);
  EXPECT_EQ(s.sensors[gyro].velocity_rps, 0.0);
  ASSERT_TRUE(s.motors[valid].valid);
  EXPECT_EQ(s.motors[valid].position_rot, 30.0);
  EXPECT_EQ(s.motors[valid].velocity_rps, 3.0);
  EXPECT_EQ(s.motors[valid].supply_current_a, 3.0);
}

// The zero an invalid sample carries is no position: a rotor-feedback motor at
// 30 rotations whose next sample is invalid (zeroed by the backend, or aged
// out at the gateway) and whose sample after that is valid at 30 again has not
// moved, so no reset is counted (a count change drops every Motor::rezero of
// a node) and nothing is restored; read as a position, the zero would be a
// step of 30 where 0.8 rotations is the bound.
// REQ-CONTRACT-32
TEST(Gateway, InvalidSampleBetweenEqualPositionsIsNoReset) {
  const auto config = SwerveConfig(true);
  const auto drive = MotorIndex(config, Feedback::kRotor);
  const uint16_t id = config.motors[drive].id;
  for (const bool aged : {false, true}) {
    SCOPED_TRACE(aged ? "aged out at the gateway" : "invalid from the backend");
    FakeBackend backend;
    Gateway g{config, backend, 1};
    backend.positions[id] = 30;
    g.Tick(1000, true);
    ASSERT_TRUE(g.snapshot().motors[drive].valid);
    if (aged) {
      backend.position_ages[id] = config.command_timeout_us;
    } else {
      backend.invalid_motor = id;
      backend.positions[id] = 0;
    }
    g.Tick(2000, true);
    ASSERT_FALSE(g.snapshot().motors[drive].valid);
    backend.position_ages.clear();
    backend.invalid_motor = 0;
    backend.positions[id] = 30;
    g.Tick(3000, true);
    const auto s = g.snapshot();
    EXPECT_TRUE(s.motors[drive].valid);
    EXPECT_EQ(s.counters.device_reset_count, 0u);
    EXPECT_TRUE(backend.restoring_ids.empty());
  }
}

// When a follower's own feedback (local sample invalid, local position aged,
// or remote CANcoder aged) becomes invalid while its master stays healthy, the
// master keeps driving while the follower goes neutral on that tick, stays
// neutral across Accept() during the fault and on a post-recovery command
// observing the invalid-follower State, resuming only on a command observing a
// post-recovery State.
// REQ-SAFE-22
TEST(Gateway, InvalidFollowerFeedbackNeutralizesOnlyFollowerUntilPostRecovery) {
  enum class Fault { kInvalidMotor, kAgedMotor, kAgedRemoteCANcoder };
  for (const Fault fault :
       {Fault::kInvalidMotor, Fault::kAgedMotor, Fault::kAgedRemoteCANcoder}) {
    SCOPED_TRACE(fault == Fault::kInvalidMotor ? "follower own sample invalid"
                 : fault == Fault::kAgedMotor
                     ? "follower own position age"
                     : "follower remote CANcoder aged");
    Config config;
    config.commissioned = true;
    MotorConfig master = MakeMotor(1, "master", 1);
    MotorConfig follower = MakeMotor(2, "follower", 2);
    follower.master_id = master.id;
    if (fault == Fault::kAgedRemoteCANcoder) {
      config.sensors.push_back(
          {3, "follower_enc", SensorKind::kCANcoder, 3, "can_s2"});
      follower.feedback = Feedback::kRemoteCANcoder;
      follower.feedback_sensor_id = 3;
    }
    config.motors = {master, follower};

    FakeBackend backend;
    Gateway g{config, backend, 1};
    g.Tick(1000, true);
    ASSERT_TRUE(g.Accept(Request(g), 1, 1000));
    ASSERT_EQ(backend.last_requests.size(), 2u);
    ASSERT_EQ(backend.last_requests[0].mode, Mode::kVelocity);
    ASSERT_EQ(backend.last_requests[1].mode, Mode::kVelocity);

    // Invalidate ONLY the follower's feedback while the master stays healthy.
    if (fault == Fault::kInvalidMotor) {
      backend.invalid_motor = follower.id;
    } else if (fault == Fault::kAgedMotor) {
      backend.position_ages[follower.id] = config.command_timeout_us;
    } else {
      backend.position_ages[3] = config.command_timeout_us;
    }
    const int applied_before = backend.applied;
    g.Tick(6000, true);
    const auto during_state = g.snapshot();
    EXPECT_TRUE(during_state.motors[0].valid);
    if (fault == Fault::kAgedRemoteCANcoder) {
      EXPECT_FALSE(during_state.sensors[0].valid);
    } else {
      EXPECT_FALSE(during_state.motors[1].valid);
    }
    EXPECT_FALSE(during_state.flags & kHardwareFault);
    EXPECT_TRUE(during_state.flags & kCommandActive);
    // Neutralized on the tick that found it invalid; master keeps driving.
    EXPECT_EQ(backend.applied, applied_before + 1);
    EXPECT_EQ(backend.last_requests[0].mode, Mode::kVelocity);
    EXPECT_EQ(backend.last_requests[1].mode, Mode::kNeutral);
    const auto observing_bad = Request(g);

    // Follower stays neutral across Accept() during the fault while master
    // keeps driving.
    ASSERT_TRUE(g.Accept(observing_bad, 2, 6000));
    EXPECT_EQ(backend.last_requests[0].mode, Mode::kVelocity);
    EXPECT_EQ(backend.last_requests[1].mode, Mode::kNeutral);

    // Recover follower feedback on the next tick.
    backend.invalid_motor = 0;
    backend.position_ages.clear();
    g.Tick(11000, true);
    EXPECT_TRUE(g.snapshot().motors[0].valid);
    EXPECT_TRUE(g.snapshot().motors[1].valid);
    if (fault == Fault::kAgedRemoteCANcoder) {
      EXPECT_TRUE(g.snapshot().sensors[0].valid);
    }

    // A command observing the invalid-follower State still holds the follower
    // neutral while driving the master.
    ASSERT_TRUE(g.Accept(observing_bad, 3, 11000));
    EXPECT_EQ(backend.last_requests[0].mode, Mode::kVelocity);
    EXPECT_EQ(backend.last_requests[1].mode, Mode::kNeutral);

    // A command observing the post-recovery State resumes both.
    ASSERT_TRUE(g.Accept(Request(g), 4, 11000));
    EXPECT_EQ(backend.last_requests[0].mode, Mode::kVelocity);
    EXPECT_EQ(backend.last_requests[1].mode, Mode::kVelocity);
  }
}

// A Rotor follower of a RemoteCANcoder master depends on the master's remote
// CANcoder even while both motor samples remain valid: invalidating the
// master's CANcoder on a Tick (with no Accept) neutralizes both master and
// follower on that tick and keeps both neutral on a post-recovery command
// observing that State, resuming only on a post-recovery observation.
// REQ-SAFE-22
TEST(Gateway,
     InvalidMasterRemoteCANcoderNeutralizesMasterAndRotorFollowerOnTick) {
  Config config;
  config.commissioned = true;
  config.sensors.push_back(
      {10, "master_enc", SensorKind::kCANcoder, 10, "can_s2"});
  MotorConfig master = MakeMotor(1, "master", 1);
  master.feedback = Feedback::kRemoteCANcoder;
  master.feedback_sensor_id = 10;
  MotorConfig follower = MakeMotor(2, "follower", 2);
  follower.master_id = master.id;
  config.motors = {master, follower, MakeMotor(3, "other", 3)};
  ASSERT_NO_THROW(Validate(config));

  FakeBackend backend;
  Gateway g{config, backend, 1};
  g.Tick(1000, true);
  ASSERT_TRUE(g.Accept(Request(g), 1, 1000));
  ASSERT_EQ(backend.last_requests.size(), 3u);
  ASSERT_EQ(backend.last_requests[0].mode, Mode::kVelocity);
  ASSERT_EQ(backend.last_requests[1].mode, Mode::kVelocity);
  ASSERT_EQ(backend.last_requests[2].mode, Mode::kVelocity);

  const int applied_before = backend.applied;
  const int neutrals_before = backend.neutral;
  backend.invalid_sensor = 10;
  g.Tick(6000, true);
  EXPECT_EQ(backend.applied, applied_before + 1);
  EXPECT_EQ(backend.neutral, neutrals_before);
  EXPECT_FALSE(g.snapshot().sensors[0].valid);
  EXPECT_TRUE(g.snapshot().motors[0].valid);
  EXPECT_TRUE(g.snapshot().motors[1].valid);
  EXPECT_FALSE(g.snapshot().flags & kHardwareFault);
  EXPECT_TRUE(g.snapshot().flags & kCommandActive);
  EXPECT_EQ(backend.last_requests[0].mode, Mode::kNeutral);
  EXPECT_EQ(backend.last_requests[1].mode, Mode::kNeutral);
  EXPECT_EQ(backend.last_requests[2].mode, Mode::kVelocity);
  const auto observing_bad = Request(g);

  backend.invalid_sensor = 0;
  g.Tick(11000, true);
  EXPECT_TRUE(g.snapshot().sensors[0].valid);
  ASSERT_TRUE(g.Accept(observing_bad, 2, 11000));
  EXPECT_EQ(backend.last_requests[0].mode, Mode::kNeutral);
  EXPECT_EQ(backend.last_requests[1].mode, Mode::kNeutral);
  EXPECT_EQ(backend.last_requests[2].mode, Mode::kVelocity);

  ASSERT_TRUE(g.Accept(Request(g), 3, 11000));
  EXPECT_EQ(backend.last_requests[0].mode, Mode::kVelocity);
  EXPECT_EQ(backend.last_requests[1].mode, Mode::kVelocity);
  EXPECT_EQ(backend.last_requests[2].mode, Mode::kVelocity);
}

// A backend Read that omits a RemoteCANcoder motor's sensor (either zeroing
// sensor_count or reporting only unrelated sensor IDs) must neutralize that
// motor on that tick and on subsequent commands until the sensor returns.
// REQ-SAFE-22
TEST(Gateway, BackendReadOmittingRemoteCANcoderNeutralizesMotor) {
  class OmittingSensorBackend : public FakeBackend {
   public:
    enum class OmitMode { kNormal, kZeroSensors, kOnlyUnrelated };
    bool Read(State& s) override {
      s.sensor_count = 2;
      s.sensors[0].id = 10;
      s.sensors[1].id = 11;
      const bool ok = FakeBackend::Read(s);
      if (omit == OmitMode::kZeroSensors) {
        s.sensor_count = 0;
      } else if (omit == OmitMode::kOnlyUnrelated) {
        s.sensors[0] = s.sensors[1];
        s.sensor_count = 1;
      }
      return ok;
    }
    OmitMode omit{OmitMode::kNormal};
  };

  Config config;
  config.commissioned = true;
  config.sensors.push_back(
      {10, "steer_enc", SensorKind::kCANcoder, 10, "can_s2"});
  config.sensors.push_back({11, "imu", SensorKind::kPigeon2, 11, "can_s2"});
  MotorConfig steer = MakeMotor(1, "steer", 1);
  steer.feedback = Feedback::kRemoteCANcoder;
  steer.feedback_sensor_id = 10;
  config.motors = {steer, MakeMotor(2, "drive", 2)};
  ASSERT_NO_THROW(Validate(config));

  for (const auto mode : {OmittingSensorBackend::OmitMode::kZeroSensors,
                          OmittingSensorBackend::OmitMode::kOnlyUnrelated}) {
    SCOPED_TRACE(mode == OmittingSensorBackend::OmitMode::kZeroSensors
                     ? "sensor_count == 0"
                     : "unrelated sensor only");
    OmittingSensorBackend backend;
    Gateway g{config, backend, 1};
    g.Tick(1000, true);
    ASSERT_TRUE(g.Accept(Request(g), 1, 1000));
    ASSERT_EQ(backend.last_requests[0].mode, Mode::kVelocity);
    ASSERT_EQ(backend.last_requests[1].mode, Mode::kVelocity);

    backend.omit = mode;
    g.Tick(6000, true);
    EXPECT_EQ(backend.last_requests[0].mode, Mode::kNeutral);
    EXPECT_EQ(backend.last_requests[1].mode, Mode::kVelocity);
    const auto observing_omitted = Request(g);

    ASSERT_TRUE(g.Accept(observing_omitted, 2, 6000));
    EXPECT_EQ(backend.last_requests[0].mode, Mode::kNeutral);
    EXPECT_EQ(backend.last_requests[1].mode, Mode::kVelocity);
    EXPECT_EQ(g.snapshot().counters.neutralized_motor_count, 1u);

    backend.omit = OmittingSensorBackend::OmitMode::kNormal;
    g.Tick(11000, true);
    ASSERT_TRUE(g.Accept(observing_omitted, 3, 11000));
    EXPECT_EQ(backend.last_requests[0].mode, Mode::kNeutral);
    EXPECT_EQ(backend.last_requests[1].mode, Mode::kVelocity);

    ASSERT_TRUE(g.Accept(Request(g), 4, 11000));
    EXPECT_EQ(backend.last_requests[0].mode, Mode::kVelocity);
    EXPECT_EQ(backend.last_requests[1].mode, Mode::kVelocity);
  }
}

}  // namespace
}  // namespace talos::hardware
