#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <string>
#include <vector>

#include "config.h"
#include "gateway.h"
#include "gateway_test_helpers.h"
#include "gateway_test_support.h"
#include "messages.h"
#include "sim_backend.h"
#include "sim_physics.h"

namespace talos::hardware {
namespace {

using namespace gateway_test;  // NOLINT(google-build-using-namespace)

TEST(SimBackend, PigeonMountCalibrationReachesIdealBackend) {
  auto config = SwerveConfig(true);
  for (auto& sensor : config.sensors) {
    if (sensor.kind != SensorKind::kPigeon2) continue;
    sensor.offset_rot = 0.125;
    sensor.inverted = true;
  }
  SimBackend backend;
  Gateway gateway{config, backend, 1};
  gateway.Tick(1000, false);
  const auto state = gateway.snapshot();
  for (std::size_t i = 0; i < config.sensors.size(); ++i) {
    if (config.sensors[i].kind != SensorKind::kPigeon2) continue;
    EXPECT_TRUE(state.sensors[i].valid);
    EXPECT_DOUBLE_EQ(state.sensors[i].position_rot, -0.125);
    EXPECT_DOUBLE_EQ(state.sensors[i].velocity_rps, 0.0);
  }
}

TEST(SimBackend, NeutralTurnsOffEveryOutputOnDisableTimeoutAndFailure) {
  // SimBackend is final, so failure injection delegates to an owned
  // SimBackend; Neutral() under test is still SimBackend::Neutral().
  struct FailableSim : Backend {
    bool Configure(const Config& config) override {
      return sim.Configure(config);
    }
    bool Read(State& state) override {
      if (fail_read) return false;
      return sim.Read(state);
    }
    bool Apply(std::span<const MotorRequest> commands) override {
      return sim.Apply(commands);
    }
    std::span<const uint16_t> ApplyFailedDevices() const override {
      return sim.ApplyFailedDevices();
    }
    bool ApplyOutputs(std::span<const DigitalOutputRequest> digital,
                      std::span<const PwmRequest> pwm,
                      std::span<const LedRequest> leds) override {
      return sim.ApplyOutputs(digital, pwm, leds);
    }
    void Neutral() override { sim.Neutral(); }
    bool fail_read{false};
    SimBackend sim;
  };
  auto make_config = [] {
    Config config;
    config.commissioned = true;
    config.command_timeout_us = 100000;
    config.motors.push_back({1, "motor1", 1, "can_s2"});
    config.digital_outputs.push_back({4, "solenoid", 1});
    config.pwm_outputs.push_back({7, "servo", 0});
    return config;
  };
  auto drive_all = [](Gateway& gateway) {
    const State s = gateway.snapshot();
    Command cmd{};
    cmd.config_id = s.config_id;
    cmd.boot_id = s.boot_id;
    cmd.epoch = s.epoch;
    cmd.observed_time_us = s.sample_time_us;
    cmd.count = 1;
    cmd.motors[0] = {1, Mode::kVelocity, 0, 10.0, 0};
    cmd.digital_output_count = 1;
    cmd.digital_outputs[0] = {4, true};
    cmd.pwm_output_count = 1;
    cmd.pwm_outputs[0] = {7, PwmMode::kPulse, 0.85};
    return cmd;
  };
  auto expect_driven = [](FailableSim& backend, const State& s) {
    EXPECT_TRUE(backend.sim.GetDigitalOutput(4));
    EXPECT_EQ(backend.sim.GetPwm(7), (PwmRequest{7, PwmMode::kPulse, 0.85}));
    ASSERT_GT(s.motor_count, 0u);
    EXPECT_DOUBLE_EQ(s.motors[0].velocity_rps, 10.0);
    EXPECT_EQ(s.digital_outputs[0].value, true);
    EXPECT_DOUBLE_EQ(s.pwm_outputs[0].output, 0.85);
  };
  auto expect_safe_backends = [](FailableSim& backend) {
    EXPECT_FALSE(backend.sim.GetDigitalOutput(4));
    // No pulse: off, not a pulse of 0 (which centres a servo).
    EXPECT_EQ(backend.sim.GetPwm(7), (PwmRequest{.id = 7}));
  };
  auto expect_safe_state = [](const State& s) {
    ASSERT_GT(s.motor_count, 0u);
    EXPECT_DOUBLE_EQ(s.motors[0].velocity_rps, 0.0);
    EXPECT_DOUBLE_EQ(s.motors[0].voltage, 0.0);
    EXPECT_EQ(s.digital_outputs[0].value, false);
    EXPECT_DOUBLE_EQ(s.pwm_outputs[0].output, 0.0);
  };

  FailableSim backend;
  Gateway gateway{make_config(), backend, 10};

  // Disable transition neutralizes every output type.
  gateway.Tick(1000, true);
  ASSERT_TRUE(gateway.Accept(drive_all(gateway), 1, 1000));
  gateway.Tick(6000, true);
  expect_driven(backend, gateway.snapshot());
  gateway.Tick(7000, false);
  expect_safe_backends(backend);
  expect_safe_state(gateway.snapshot());

  // Timeout transition neutralizes every output type.
  gateway.Tick(8000, true);
  ASSERT_TRUE(gateway.Accept(drive_all(gateway), 0, 8000));
  gateway.Tick(9000, true);
  expect_driven(backend, gateway.snapshot());
  gateway.Tick(9000 + 100000, true);
  expect_safe_backends(backend);
  expect_safe_state(gateway.snapshot());

  // Failure transition neutralizes backend outputs and latches the fault.
  // State keeps its last good samples while reads fail, so the motor safe
  // state is observed on the first successful read after recovery.
  gateway.Tick(200000, true);
  ASSERT_TRUE(gateway.Accept(drive_all(gateway), 0, 200000));
  gateway.Tick(201000, true);
  expect_driven(backend, gateway.snapshot());
  backend.fail_read = true;
  gateway.Tick(202000, true);
  expect_safe_backends(backend);
  EXPECT_TRUE(gateway.snapshot().flags & kHardwareFault);
  backend.fail_read = false;
  gateway.Tick(203000, true);
  expect_safe_backends(backend);
  expect_safe_state(gateway.snapshot());
}

// A motor (id 1, with a follower) resets while every motor drives at velocity.
// The backend keeps a motor's last request between commands, so the gateway
// must send its chain neutral in the tick that finds the reset, before
// BeginRestoreAfterReset reconfigures it, with no whole-robot Neutral() and
// no epoch change. Through a restore spanning three ticks, the command in
// force and one observing each State of the restore are accepted, but the
// chain receives only neutral. This backend reads the chain valid throughout,
// as the Backend contract allows, so the gateway alone holds it: the State of
// the tick that completes the restore was read before the restore completed,
// so the chain is invalid in it and a command observing it still drives the
// chain nothing; the first command observing a State read after the restore
// drives it again. The other motors drive throughout.
// REQ-SAFE-24
TEST(Gateway, ResetWhileEnabledNeutralizesBeforeRestore) {
  auto config = SwerveConfig(true);
  constexpr uint16_t kResetId = 1;
  auto follower = *std::find_if(
      config.motors.begin(), config.motors.end(),
      [](const MotorConfig& motor) { return motor.id == kResetId; });
  follower.id = 100;
  follower.name = "back_left_drive_follower";
  follower.can_id = 60;
  follower.master_id = kResetId;
  config.motors.push_back(follower);
  ASSERT_NO_THROW(Validate(config));
  const auto in_chain = [&config](std::size_t i) {
    return config.motors[i].id == kResetId ||
           config.motors[i].master_id == kResetId;
  };
  // Every chain motor neutral (`chain_neutral`) and every other motor still
  // at the velocity the commands ask for.
  const auto expect_apply = [&](const std::vector<MotorRequest>& requests,
                                bool chain_neutral, const std::string& where) {
    SCOPED_TRACE(where);
    ASSERT_EQ(requests.size(), config.motors.size());
    for (std::size_t i = 0; i < requests.size(); ++i) {
      const auto expected =
          in_chain(i) && chain_neutral ? Mode::kNeutral : Mode::kVelocity;
      EXPECT_EQ(requests[i].mode, expected) << config.motors[i].name;
    }
  };

  FakeBackend backend;
  backend.pending_ticks = 2;
  Gateway g{config, backend, 1};
  g.Tick(1000, true);
  const auto before_reset = Request(g);
  ASSERT_TRUE(g.Accept(before_reset, 1, 1000));
  expect_apply(backend.last_requests, false, "driving before the reset");
  const auto epoch = g.snapshot().epoch;
  backend.calls.clear();
  backend.resets = {kResetId};

  uint64_t now = 1000;
  uint64_t sequence = 1;
  uint64_t last_restoring_us = 0;
  const auto restore_finished = [&backend] {
    return std::any_of(backend.calls.begin(), backend.calls.end(),
                       [](const FakeBackend::Call& call) {
                         return call.kind ==
                                FakeBackend::Call::kRestoreFinished;
                       });
  };
  while (now < 20000) {
    now += 1000;
    g.Tick(now, true);
    if (restore_finished()) break;
    last_restoring_us = now;
    EXPECT_TRUE(g.Accept(before_reset, ++sequence, now)) << now;
    EXPECT_TRUE(g.Accept(Request(g), ++sequence, now)) << now;
  }
  ASSERT_TRUE(restore_finished());
  ASSERT_EQ(last_restoring_us, 4000u);  // Restoring through three ticks.
  EXPECT_EQ(backend.restoring_ids, std::vector<uint16_t>{kResetId});

  // Up to the end of the restore: the chain neutral before the restore
  // begins, and nothing but neutral for it until the restore finishes.
  bool neutral_sent = false, restore_begun = false;
  for (std::size_t k = 0; k < backend.calls.size(); ++k) {
    const auto& call = backend.calls[k];
    const std::string where = "call " + std::to_string(k);
    if (call.kind == FakeBackend::Call::kRestoreFinished) break;
    EXPECT_NE(call.kind, FakeBackend::Call::kNeutral) << where;
    if (call.kind == FakeBackend::Call::kBeginRestore) {
      EXPECT_TRUE(neutral_sent) << where << ": restore before neutral";
      restore_begun = true;
    }
    if (call.kind == FakeBackend::Call::kApply) {
      expect_apply(call.requests, true, where);
      neutral_sent = true;
    }
  }
  EXPECT_TRUE(restore_begun);
  EXPECT_EQ(g.snapshot().epoch, epoch);

  const auto chain_valid = [&config](const State& state) {
    for (std::size_t i = 0; i < config.motors.size(); ++i) {
      if ((config.motors[i].id == kResetId ||
           config.motors[i].master_id == kResetId) &&
          state.motors[i].valid) {
        return true;
      }
    }
    return false;
  };
  EXPECT_FALSE(chain_valid(g.snapshot())) << "read before the restore ended";
  ASSERT_TRUE(g.Accept(Request(g), ++sequence, now));
  expect_apply(backend.last_requests, true, "observed as the restore ended");
  now += 1000;
  g.Tick(now, true);
  EXPECT_TRUE(chain_valid(g.snapshot()));
  ASSERT_TRUE(g.Accept(Request(g), ++sequence, now));
  expect_apply(backend.last_requests, false, "observed after the restore");
  EXPECT_EQ(g.snapshot().epoch, epoch);
}

// PhoenixBackend leaves a restoring CANcoder's own sample valid (RestoredWith,
// feedback.h), so in the tick whose PollRestore ends its restore the State
// holds a value read while it was reconfigured. The gateway masks it there,
// as it masks the motor it feeds, so a node reading the CANcoder directly
// (absolute homing) never takes that value. The motor drives again only on a
// command observing the next State; the other motors drive throughout.
// REQ-SAFE-24
TEST(Gateway, RestoredCANcoderIsInvalidInTheTickItsRestoreEnds) {
  const auto config = SwerveConfig(true);
  const auto steer = MotorIndex(config, Feedback::kRemoteCANcoder);
  const auto drive = MotorIndex(config, Feedback::kRotor);
  const uint16_t encoder_id = config.motors[steer].feedback_sensor_id;
  const auto encoder = static_cast<std::size_t>(
      std::find_if(config.sensors.begin(), config.sensors.end(),
                   [encoder_id](const auto& s) { return s.id == encoder_id; }) -
      config.sensors.begin());
  FakeBackend backend;  // Reads the CANcoder valid throughout, as Phoenix does.
  Gateway g{config, backend, 1};
  g.Tick(1000, true);
  ASSERT_TRUE(g.Accept(Request(g), 1, 1000));
  backend.resets = {encoder_id};
  g.Tick(2000, true);  // Reset found: masked, the restore begun.
  ASSERT_EQ(backend.restoring_ids, std::vector<uint16_t>{encoder_id});
  EXPECT_FALSE(g.snapshot().sensors[encoder].valid);
  backend.calls.clear();
  g.Tick(3000, true);  // The restore ends, in a State read before it did.
  ASSERT_GT(CountFinishedRestores(backend), 0);
  auto s = g.snapshot();
  EXPECT_FALSE(s.sensors[encoder].valid);
  EXPECT_FALSE(s.motors[steer].valid);
  ASSERT_TRUE(g.Accept(Request(g), 2, 3000));
  EXPECT_EQ(backend.last_requests[steer].mode, Mode::kNeutral);
  EXPECT_EQ(backend.last_requests[drive].mode, Mode::kVelocity);

  g.Tick(4000, true);
  s = g.snapshot();
  EXPECT_TRUE(s.sensors[encoder].valid);
  EXPECT_TRUE(s.motors[steer].valid);
  ASSERT_TRUE(g.Accept(Request(g), 3, 4000));
  EXPECT_EQ(backend.last_requests[steer].mode, Mode::kVelocity);
}

TEST(Gateway, PhysicsResetRestartsTheFrameAndRejectsOldDemand) {
  sim::PhysicsSimBackend backend;
  Gateway gateway{SwerveConfig(true), backend, 1};
  gateway.Tick(1000, true);
  for (uint64_t now = 6000; now <= 101000; now += 5000) {
    ASSERT_TRUE(gateway.Accept(DutyCommand(gateway), now, now));
    gateway.Tick(now, true);
  }
  const auto stale = Request(gateway);
  const auto epoch = gateway.snapshot().epoch;
  const double before = gateway.snapshot().motors[0].position_rot;
  ASSERT_GT(before, 0.0);
  backend.SimulateDeviceReset(gateway.snapshot().motors[0].id);
  gateway.Tick(106000, true);
  // Masked, and so carrying no measurement, while it restores.
  ASSERT_FALSE(gateway.snapshot().motors[0].valid);
  EXPECT_EQ(gateway.snapshot().epoch, epoch);
  EXPECT_TRUE(gateway.Accept(stale, 200000, 106000));
  gateway.Tick(111000, true);  // Read while restoring, then restored.
  gateway.Tick(116000, true);
  // Restored in a frame restarted at the reset, as a reset TalonFX reports
  // its rotor: only the travel since, below `before`, while the module
  // still turns, and the stale demand drives nothing.
  const auto restored = gateway.snapshot().motors[0];
  ASSERT_TRUE(restored.valid);
  EXPECT_GT(restored.position_rot, 0.0);
  EXPECT_LT(restored.position_rot, before);
  EXPECT_GT(restored.velocity_rps, 0.0);
  EXPECT_DOUBLE_EQ(restored.voltage, 0.0);
}

// One master (id 1) and its follower (id 2), and nothing else.
Config MasterFollowerConfig() {
  Config config;
  config.commissioned = true;
  MotorConfig master;
  master.id = 1;
  master.name = "shooter";
  master.can_id = 1;
  MotorConfig follower = master;
  follower.id = 2;
  follower.name = "shooter_follower";
  follower.can_id = 2;
  follower.master_id = master.id;
  config.motors = {master, follower};
  return config;
}
// Accepts a command, observing `g`'s State, that drives every motor at 2 V.
bool DriveAtTwoVolts(Gateway& g, uint64_t sequence, uint64_t now) {
  auto command = Request(g);
  for (std::size_t i = 0; i < command.count; ++i) {
    command.motors[i] = {command.motors[i].id, Mode::kVoltage, 0, 2};
  }
  return g.Accept(command, sequence, now);
}

// A config of one master and its follower, driving, whose master resets. The
// gateway masks the pair from the tick that finds the reset until the tick
// whose PollRestore ends the restore (whatever the backend reads for it
// meanwhile; PhoenixBackend::Read reads it invalid), so those States have no
// valid feedback: total loss, which faults, ends the command in force and
// starts one new epoch. The first State read after the restore is healthy
// again, and only a command of the new epoch drives the pair. A simulated
// backend must fault the same way.
template <typename SimulatedBackend>
void ExpectRestoringPairIsTotalLoss(SimulatedBackend& backend) {
  Gateway g{MasterFollowerConfig(), backend, 1};
  const auto drive = [&g](uint64_t sequence, uint64_t now) {
    return DriveAtTwoVolts(g, sequence, now);
  };
  g.Tick(1000, true);
  ASSERT_TRUE(drive(1, 1000));
  const auto epoch = g.snapshot().epoch;
  const auto before_loss = Request(g);
  backend.SimulateDeviceReset(1);
  // Reset found: the pair masked, the restore begun; then read while the
  // pair restores, and the restore ended.
  for (const uint64_t now : {uint64_t{2000}, uint64_t{3000}}) {
    SCOPED_TRACE(now);
    g.Tick(now, true);
    const auto s = g.snapshot();
    EXPECT_FALSE(s.motors[0].valid);
    EXPECT_FALSE(s.motors[1].valid);
    EXPECT_TRUE(s.flags & kHardwareFault);
    EXPECT_FALSE(s.flags & kCommandActive);
    EXPECT_EQ(s.epoch, epoch + 1);
    EXPECT_FALSE(g.Accept(before_loss, now / 1000, now));
  }

  g.Tick(4000, true);  // Restored.
  const auto s = g.snapshot();
  EXPECT_TRUE(s.motors[0].valid);
  EXPECT_TRUE(s.motors[1].valid);
  EXPECT_FALSE(s.flags & kHardwareFault);
  EXPECT_FALSE(g.Accept(before_loss, 4, 4000));
  ASSERT_TRUE(drive(5, 4000));
  g.Tick(5000, true);
  EXPECT_NE(g.snapshot().motors[0].voltage, 0.0);
  EXPECT_NE(g.snapshot().motors[1].voltage, 0.0);
}

// REQ-DEV-24
TEST(SimBackend, RestoringChainIsInvalidAsOnTheRobot) {
  SimBackend backend;
  ExpectRestoringPairIsTotalLoss(backend);
}

// REQ-DEV-24
TEST(PhysicsSimBackend, RestoringChainIsInvalidAsOnTheRobot) {
  sim::PhysicsSimBackend backend;
  ExpectRestoringPairIsTotalLoss(backend);
}

// The same pair, whose master resets and whose first two restores fail. On
// the robot a device whose restore failed stays unavailable, and
// PhoenixBackend::Read reports it invalid, until a later restore completes
// it (retried at the gateway's backoff, 250 ms then 500 ms), so every State
// until then is total loss; the pair drives again only once a restore
// succeeds, on a command observing a State read after it. The gateway's mask
// of the unavailable pair decides this, whatever the backend reads for it.
template <typename SimulatedBackend>
void ExpectFailingRestoreKeepsPairInvalid(SimulatedBackend& backend) {
  Gateway g{MasterFollowerConfig(), backend, 1};
  g.Tick(1000, true);
  ASSERT_TRUE(DriveAtTwoVolts(g, 1, 1000));
  backend.SetRestoreFails(true);
  backend.SimulateDeviceReset(1);
  uint64_t now = 2000;
  g.Tick(now, true);  // Reset found: the pair neutral, restore 1 begun.
  ASSERT_EQ(g.restore_attempt_count(), 1u);
  // Restores 1 and 2 fail at their polls; the tick that begins restore 3 ends
  // the loop.
  while (g.restore_attempt_count() < 3 && now < 2000000) {
    now += 5000;
    g.Tick(now, true);
    const auto s = g.snapshot();
    ASSERT_FALSE(s.motors[0].valid) << "tick " << now;
    ASSERT_FALSE(s.motors[1].valid) << "tick " << now;
    ASSERT_TRUE(s.flags & kHardwareFault) << "tick " << now;
  }
  ASSERT_EQ(g.restore_attempt_count(), 3u) << "tick " << now;
  backend.SetRestoreFails(false);
  now += 5000;
  g.Tick(now, true);  // Restored, in a State read before it was.
  auto s = g.snapshot();
  EXPECT_FALSE(s.motors[0].valid);
  EXPECT_TRUE(s.flags & kHardwareFault);
  now += 5000;
  g.Tick(now, true);
  s = g.snapshot();
  EXPECT_TRUE(s.motors[0].valid);
  EXPECT_TRUE(s.motors[1].valid);
  EXPECT_FALSE(s.flags & kHardwareFault);
  ASSERT_TRUE(DriveAtTwoVolts(g, 2, now));
  g.Tick(now + 5000, true);
  EXPECT_NE(g.snapshot().motors[0].voltage, 0.0);
  EXPECT_NE(g.snapshot().motors[1].voltage, 0.0);
}

// REQ-DEV-24
TEST(SimBackend, FailingRestoreKeepsChainInvalidAsOnTheRobot) {
  SimBackend backend;
  ExpectFailingRestoreKeepsPairInvalid(backend);
}

// REQ-DEV-24
TEST(PhysicsSimBackend, FailingRestoreKeepsChainInvalidAsOnTheRobot) {
  sim::PhysicsSimBackend backend;
  ExpectFailingRestoreKeepsPairInvalid(backend);
}

// One motor, a Pigeon 2, a solenoid and a PWM output.
Config MotorBesideAPigeonConfig() {
  Config config;
  config.commissioned = true;
  MotorConfig motor;
  motor.id = 1;
  motor.name = "roller";
  motor.can_id = 1;
  config.motors = {motor};
  config.sensors = {{11, "imu", SensorKind::kPigeon2, 30, "can_s2"}};
  config.digital_outputs = {{21, "solenoid", 1}};
  config.pwm_outputs = {{31, "servo", 0}};
  return config;
}
// A command for that robot, observing `g`'s last State, that drives the motor
// at 2 V, the solenoid on and the PWM output at a half pulse.
Command DriveBesideAPigeon(const Gateway& g) {
  auto command = Request(g);
  command.motors[0] = {1, Mode::kVoltage, 0, 2};
  command.digital_output_count = 1;
  command.digital_outputs[0] = {21, true};
  command.pwm_output_count = 1;
  command.pwm_outputs[0] = {31, PwmMode::kPulse, 0.5};
  return command;
}

// A CAN brownout resets every CAN device at once. The gateway masks the
// motor and the Pigeon in every State from the tick that finds the reset to
// the tick whose PollRestore ends the restore, though the backends read the
// restoring Pigeon valid (as PhoenixBackend does). Those States carry no
// valid motion sample, so each is total loss, judged on the State as
// published: the hardware fault, one new epoch, every output neutral, the
// solenoid and PWM output included, and no command accepted. The first State
// read after the restore clears the fault in that epoch; a command observing
// it drives everything, one built before the brownout nothing.
template <typename SimulatedBackend>
void ExpectEveryDeviceResetIsTotalLoss(SimulatedBackend& backend) {
  Gateway g{MotorBesideAPigeonConfig(), backend, 1};
  uint64_t sequence = 0;
  g.Tick(1000, true);
  ASSERT_TRUE(g.Accept(DriveBesideAPigeon(g), ++sequence, 1000));
  const auto epoch = g.snapshot().epoch;
  const auto before = DriveBesideAPigeon(g);
  backend.SimulateDeviceReset(1);
  backend.SimulateDeviceReset(11);
  // The reset found, then read while restoring and restored.
  for (const uint64_t now : {uint64_t{6000}, uint64_t{11000}}) {
    SCOPED_TRACE(now);
    g.Tick(now, true);
    const auto s = g.snapshot();
    EXPECT_FALSE(s.motors[0].valid);
    EXPECT_FALSE(s.sensors[0].valid);
    EXPECT_TRUE(s.flags & kHardwareFault);
    EXPECT_FALSE(s.flags & kCommandActive);
    EXPECT_EQ(s.epoch, epoch + 1);
    EXPECT_FALSE(backend.GetDigitalOutput(21));
    EXPECT_EQ(backend.GetPwm(31).mode, PwmMode::kOff);
    EXPECT_FALSE(g.Accept(DriveBesideAPigeon(g), ++sequence, now));
  }
  g.Tick(16000, true);
  const auto s = g.snapshot();
  EXPECT_TRUE(s.motors[0].valid);
  EXPECT_TRUE(s.sensors[0].valid);
  EXPECT_FALSE(s.flags & kHardwareFault);
  EXPECT_EQ(s.epoch, epoch + 1);
  EXPECT_FALSE(g.Accept(before, ++sequence, 16000));
  const auto neutralized = s.counters.neutralized_motor_count;
  ASSERT_TRUE(g.Accept(DriveBesideAPigeon(g), ++sequence, 16000));
  EXPECT_EQ(g.snapshot().counters.neutralized_motor_count, neutralized);
  EXPECT_TRUE(backend.GetDigitalOutput(21));
  EXPECT_EQ(backend.GetPwm(31).mode, PwmMode::kPulse);
  g.Tick(21000, true);
  EXPECT_NE(g.snapshot().motors[0].voltage, 0.0);
}

// REQ-SAFE-22, REQ-SAFE-24, REQ-DEV-24
TEST(SimBackend, EveryDeviceResetIsTotalLoss) {
  SimBackend backend;
  ExpectEveryDeviceResetIsTotalLoss(backend);
}

// REQ-SAFE-22, REQ-SAFE-24, REQ-DEV-24
TEST(PhysicsSimBackend, EveryDeviceResetIsTotalLoss) {
  sim::PhysicsSimBackend backend;
  ExpectEveryDeviceResetIsTotalLoss(backend);
}

// The same robot, whose motor alone resets: the Pigeon stays valid, so no
// State is total loss: no fault and no new epoch. Only the motor is masked,
// neutral in every command until one observes a State read after its
// restore, while the solenoid and PWM output, outside the reset chain, keep
// applying.
template <typename SimulatedBackend>
void ExpectAMotorResetBesideAValidSensorIsLocal(SimulatedBackend& backend) {
  Gateway g{MotorBesideAPigeonConfig(), backend, 1};
  // Accepts `command`; returns how many motors it neutralized.
  uint64_t sequence = 0;
  const auto accept = [&g, &sequence](const Command& command, uint64_t now) {
    const auto neutralized = g.snapshot().counters.neutralized_motor_count;
    EXPECT_TRUE(g.Accept(command, ++sequence, now));
    return g.snapshot().counters.neutralized_motor_count - neutralized;
  };
  g.Tick(1000, true);
  EXPECT_EQ(accept(DriveBesideAPigeon(g), 1000), 0u);
  const auto epoch = g.snapshot().epoch;
  backend.SimulateDeviceReset(1);
  // The reset found, then read while restoring and restored.
  Command masked{};
  for (const uint64_t now : {uint64_t{6000}, uint64_t{11000}}) {
    SCOPED_TRACE(now);
    g.Tick(now, true);
    const auto s = g.snapshot();
    EXPECT_FALSE(s.motors[0].valid);
    EXPECT_TRUE(s.sensors[0].valid);
    EXPECT_FALSE(s.flags & kHardwareFault);
    EXPECT_EQ(s.epoch, epoch);
    masked = DriveBesideAPigeon(g);
    EXPECT_EQ(accept(masked, now), 1u);  // The motor neutral.
    EXPECT_TRUE(backend.GetDigitalOutput(21));
    EXPECT_EQ(backend.GetPwm(31).mode, PwmMode::kPulse);
  }
  // Read after the restore ended. A command observing the last masked State
  // still drives no motor; one observing this State does.
  g.Tick(16000, true);
  EXPECT_TRUE(g.snapshot().motors[0].valid);
  EXPECT_EQ(accept(masked, 16000), 1u);
  g.Tick(21000, true);
  EXPECT_DOUBLE_EQ(g.snapshot().motors[0].voltage, 0.0);
  EXPECT_EQ(accept(DriveBesideAPigeon(g), 21000), 0u);
  g.Tick(26000, true);
  EXPECT_NE(g.snapshot().motors[0].voltage, 0.0);
}

// REQ-SAFE-24, REQ-DEV-24
TEST(SimBackend, AMotorResetBesideAValidSensorIsLocal) {
  SimBackend backend;
  ExpectAMotorResetBesideAValidSensorIsLocal(backend);
}

// REQ-SAFE-24, REQ-DEV-24
TEST(PhysicsSimBackend, AMotorResetBesideAValidSensorIsLocal) {
  sim::PhysicsSimBackend backend;
  ExpectAMotorResetBesideAValidSensorIsLocal(backend);
}

// A TalonFX reset restarts its rotor position at zero, and the restarted
// frames can reach the gateway before HasResetOccurred() does. A rotor-
// feedback motor whose position steps farther than its motor can turn is
// masked, counted and restored in that State, across a gap of stale frames,
// so a command observed before it never drives the restarted frame. The
// restored motor's first sample starts a new reference rather than reading
// as another jump; the late latch is counted as one more reset.
// REQ-SAFE-24
TEST(Gateway, RotorPositionJumpIsAResetBeforeItsLatchArrives) {
  const auto config = SwerveConfig(true);
  const auto index = MotorIndex(config, Feedback::kRotor);
  const auto other = MotorIndex(config, Feedback::kRemoteCANcoder);
  const uint16_t id = config.motors[index].id;
  FakeBackend backend;
  backend.pending_ticks = 2;
  Gateway g{config, backend, 1};
  backend.positions[id] = 30;
  g.Tick(1000, true);
  const auto before = Request(g);
  ASSERT_TRUE(g.Accept(before, 1, 1000));
  backend.invalid_motor = id;  // The TalonFX reboots: its frames go stale.
  g.Tick(2000, true);
  EXPECT_EQ(g.snapshot().counters.device_reset_count, 0u);
  backend.invalid_motor = 0;
  backend.positions[id] = 0;  // Restarted frames, no reset latch yet.
  g.Tick(3000, true);
  EXPECT_FALSE(g.snapshot().motors[index].valid);
  EXPECT_EQ(g.snapshot().counters.device_reset_count, 1u);
  EXPECT_EQ(backend.restoring_ids, std::vector<uint16_t>{id});
  EXPECT_EQ(backend.last_requests[index].mode, Mode::kNeutral);

  uint64_t now = 3000;
  while (!g.snapshot().motors[index].valid && now < 20000) {
    now += 1000;
    g.Tick(now, true);
  }
  ASSERT_TRUE(g.snapshot().motors[index].valid);
  ASSERT_TRUE(g.Accept(before, 2, now));
  EXPECT_EQ(backend.last_requests[index].mode, Mode::kNeutral);
  EXPECT_EQ(backend.last_requests[other].mode, Mode::kVelocity);
  backend.positions[id] = 0.1;
  now += 1000;
  g.Tick(now, true);
  EXPECT_TRUE(g.snapshot().motors[index].valid);
  EXPECT_EQ(g.snapshot().counters.device_reset_count, 1u);
  ASSERT_TRUE(g.Accept(Request(g), 3, now));
  EXPECT_EQ(backend.last_requests[index].mode, Mode::kVelocity);

  backend.resets = {id};
  now += 1000;
  g.Tick(now, true);
  EXPECT_FALSE(g.snapshot().motors[index].valid);
  EXPECT_EQ(g.snapshot().counters.device_reset_count, 2u);
}

uint64_t late_read_us = 0;
uint64_t LateReadClock() { return late_read_us; }

// No reset for a step the motor can make: across a wrap of Phoenix's
// fixed-point position, after a held frame whose age widens the interval, or
// over a tick whose feedback was read late or after one; nor for any step of a
// remote CANcoder motor, whose frame may be absolute and steps when its remote
// frames resume.
TEST(Gateway, PositionStepsWithinMotorSpeedOrOnRemoteFeedbackAreNoReset) {
  const auto config = SwerveConfig(true);
  const auto drive = MotorIndex(config, Feedback::kRotor);
  const auto steer = MotorIndex(config, Feedback::kRemoteCANcoder);
  ASSERT_EQ(config.motors[drive].sensor_to_mechanism_ratio, 6.75);
  const uint16_t drive_id = config.motors[drive].id;
  FakeBackend backend;
  Gateway g{config, backend, 1};
  backend.positions[drive_id] = 16383.8;
  g.Tick(1000000, true);
  // 1 ms plus 20 ms of slack at 250 / 6.75 rps allows 0.78 rotations; this
  // 0.75 wraps past 16384.
  backend.positions[drive_id] = -16383.45;
  backend.positions[config.motors[steer].id] = 5;
  g.Tick(1001000, true);
  // A frame held for 40 ms: the next one may come 61 ms of travel later.
  backend.position_ages[drive_id] = 40000;
  g.Tick(1002000, true);
  backend.position_ages[drive_id] = 0;
  backend.positions[drive_id] = -16381.45;
  g.Tick(1003000, true);
  // Read 100 ms after the tick began: 121 ms of travel.
  g.SetClock(LateReadClock);
  late_read_us = 1104000;
  backend.positions[drive_id] = -16377.95;
  g.Tick(1004000, true);
  // That late read's sample may have been taken when its tick began: 105 ms
  // of travel to this read, plus the slack, allow 4.6 rotations; this 1.9 is
  // the motor's free speed, 125 rotor rps, over those 105 ms.
  late_read_us = 1109000;
  backend.positions[drive_id] = -16376.05;
  g.Tick(1109000, true);
  const auto s = g.snapshot();
  EXPECT_EQ(s.counters.device_reset_count, 0u);
  EXPECT_TRUE(s.motors[drive].valid);
  EXPECT_TRUE(s.motors[steer].valid);
  EXPECT_TRUE(backend.restoring_ids.empty());
}

// The jump bound at a robot's uptime, with both reads late: a sample taken
// at most its age before its tick began, to when this tick's feedback was
// read. The drive motor (sensor_to_mechanism_ratio 6.75) turns at most
// 250 / 6.75 = 37.04 mechanism rps. Its earlier sample, read 30 ms late in
// the tick at 1000 ms with a 10 ms age, may have been taken at 990 ms; this
// tick begins at 1035 ms and reads at 1075 ms, so the interval is 1075 - 990
// + 20 ms of slack = 105 ms and the bound 3.889 rotations. A step of 3.85 is
// a fast move, no reset; 3.95 is a reset. The bound is the same at any
// uptime; measured from the earlier read (1020 ms), from this tick's start
// or without the age or the slack it falls below 3.85.
// REQ-SAFE-24
TEST(Gateway, RotorPositionJumpBoundRunsFromTheEarlierTickToThisRead) {
  const auto config = SwerveConfig(true);
  const auto drive = MotorIndex(config, Feedback::kRotor);
  const uint16_t id = config.motors[drive].id;
  ASSERT_EQ(config.motors[drive].sensor_to_mechanism_ratio, 6.75);
  ASSERT_EQ(config.motors[drive].rotor_to_sensor_ratio, 1.0);
  for (const double step : {3.85, 3.95}) {
    SCOPED_TRACE(step);
    FakeBackend backend;
    Gateway g{config, backend, 1};
    g.SetClock(LateReadClock);
    backend.positions[id] = 100;
    backend.position_ages[id] = 10000;
    late_read_us = 1030000;
    g.Tick(1000000, true);
    ASSERT_TRUE(g.snapshot().motors[drive].valid);
    backend.positions[id] = 100 + step;
    backend.position_ages[id] = 0;
    late_read_us = 1075000;
    g.Tick(1035000, true);
    const bool reset = step > 3.9;
    const auto s = g.snapshot();
    EXPECT_EQ(s.counters.device_reset_count, reset ? 1u : 0u);
    EXPECT_EQ(s.motors[drive].valid, !reset);
    EXPECT_EQ(backend.restoring_ids,
              reset ? std::vector<uint16_t>{id} : std::vector<uint16_t>{});
  }
}

// A device's first reset restores at once, while repeated rapid resets inside
// kRepeatRestoreWindowUs (2 s) of its last restore back off exponentially
// (250 ms, 500 ms, 1 s, capped at 2 s) while keeping the device neutral and
// isolated; resets arriving while waiting out backoff do not bypass or reset
// the timer, and other healthy devices are unaffected. Once the device stays
// healthy for the full 2 s window, a subsequent reset restores at once again.
// REQ-SAFE-24
TEST(Gateway, RepeatedRapidResetsBackOffAfterImmediateFirstRestore) {
  // Part 1: motor 0 resets on the first healthy tick after each restore.
  {
    FakeBackend backend;
    const auto config = SwerveConfig(true);
    const uint16_t a = config.motors[0].id;
    const uint16_t b = config.motors[1].id;
    Gateway g{config, backend, 1};
    std::vector<uint64_t> starts;
    uint64_t sequence = 0;
    uint64_t now = 1000;
    g.Tick(now, true);
    for (now = 6000; now <= 3901000; now += 5000) {
      if (g.snapshot().motors[0].valid && now != 16000 && now != 281000 &&
          now != 796000 && now != 1811000) {
        // Inject a reset on tick 6 ms (first) and 5 ms after each recovery.
        if (now == 6000 || now == 21000 || now == 286000 || now == 801000 ||
            now == 1816000) {
          backend.resets = {a};
        }
      }
      // Inject an extra flapping reset while waiting out the 250 ms backoff:
      // it must neither trigger an immediate restore nor delay the scheduled
      // 271 ms restore.
      if (now == 51000) backend.resets = {a};
      const auto restores = g.restore_attempt_count();
      g.Tick(now, true);
      if (g.restore_attempt_count() != restores) starts.push_back(now);
      ASSERT_TRUE(g.Accept(DutyCommand(g), ++sequence, now)) << now;
      EXPECT_EQ(backend.last_requests[1].mode, Mode::kDutyCycle) << now;
    }
    EXPECT_EQ(starts,
              (std::vector<uint64_t>{6000, 271000, 786000, 1801000, 3816000}));
    EXPECT_EQ(g.snapshot().counters.device_reset_count, 6u);
    EXPECT_FALSE(g.snapshot().flags & kHardwareFault);

    // Another device (b) still restores immediately while a's recent window is
    // active.
    now = 3906000;
    backend.resets = {b};
    g.Tick(now, true);
    EXPECT_EQ(g.restore_attempt_count(), 6u);
    EXPECT_EQ(backend.restoring_ids, std::vector<uint16_t>{b});

    // After a stays healthy for >= 2 s past its 3821 ms restore end, a fresh
    // reset on a restores immediately again.
    for (now = 3911000; now < 5821000; now += 5000) g.Tick(now, true);
    ASSERT_TRUE(g.snapshot().motors[0].valid);
    backend.resets = {a};
    g.Tick(5821000, true);
    EXPECT_EQ(g.restore_attempt_count(), 7u);
    EXPECT_EQ(backend.restoring_ids, std::vector<uint16_t>{a});
  }

  // Part 2: continuous resets arriving every tick during pending restores are
  // rate-limited by backoff instead of spinning unboundedly.
  {
    FakeBackend backend;
    backend.pending_ticks = 1;
    const auto config = SwerveConfig(true);
    const uint16_t a = config.motors[0].id;
    Gateway g{config, backend, 1};
    g.Tick(1000, true);
    std::vector<uint64_t> starts;
    for (uint64_t now = 6000; now <= 2006000; now += 5000) {
      backend.resets = {a};
      const auto restores = g.restore_attempt_count();
      g.Tick(now, true);
      if (g.restore_attempt_count() != restores) starts.push_back(now);
      EXPECT_FALSE(g.snapshot().motors[0].valid) << now;
    }
    // Attempt 1 at 6 ms (interrupted at 11 ms -> immediate retry 2 at 16 ms),
    // then interrupted again -> 250 ms, 500 ms, 1 s backoffs (at most 5 starts
    // across 2 s instead of ~200).
    ASSERT_GE(starts.size(), 3u);
    EXPECT_LE(starts.size(), 5u);
    EXPECT_EQ(starts[0], 6000u);
    EXPECT_EQ(starts[1], 16000u);
    EXPECT_GE(starts[2] - starts[1], Gateway::kRestoreInitialBackoffUs);
  }
}

// Each device keeps its own restore backoff. With motor A's sends failing
// and its restore backed off to 2 s (next due at 1771 ms), a CANcoder that
// resets at 1001 ms is restored at once and alone; that restore fails and
// the next starts 250 ms after it ended, not after A's 2 s, so the steer
// motor on it drives again from 1266 ms. A's own restore stays where its
// backoff put it, without the CANcoder.
// REQ-SAFE-24
TEST(Gateway, EachDeviceKeepsItsOwnRestoreBackoff) {
  FakeBackend backend;
  const auto config = SwerveConfig(true);
  const uint16_t a = config.motors[0].id;
  const auto steer = static_cast<std::size_t>(
      std::find_if(config.motors.begin(), config.motors.end(),
                   [](const auto& m) { return m.feedback_sensor_id == 9; }) -
      config.motors.begin());
  ASSERT_LT(steer, config.motors.size());
  const uint16_t sensor = 9;
  Gateway g{config, backend, 1};
  uint64_t sequence = 0;
  uint64_t now = FailSendsUntil(g, backend, a, 1000, 996000, sequence);
  ASSERT_EQ(g.restore_attempt_count(), 3u);
  backend.failing_motors = {a};
  std::vector<std::pair<uint64_t, std::vector<uint16_t>>> starts;
  for (; now <= 1801000; now += 5000) {
    if (now == 1001000) {
      backend.resets = {sensor};
      backend.restore_ok = false;
    }
    if (now == 1011000) backend.restore_ok = true;
    const auto restores = g.restore_attempt_count();
    g.Tick(now, true);
    if (g.restore_attempt_count() != restores)
      starts.emplace_back(now, backend.restoring_ids);
    if (now >= 1266000) EXPECT_TRUE(g.snapshot().motors[steer].valid) << now;
    ASSERT_TRUE(g.Accept(DutyCommand(g), ++sequence, now)) << now;
    if (now >= 1266000) {
      EXPECT_EQ(backend.last_requests[steer].mode, Mode::kDutyCycle) << now;
    }
  }
  using Start = std::pair<uint64_t, std::vector<uint16_t>>;
  EXPECT_EQ(starts, (std::vector<Start>{
                        {1001000, {sensor}},
                        {1006000 + Gateway::kRestoreInitialBackoffUs, {sensor}},
                        {1771000, {a}},
                    }));
}

TEST(Gateway, RemoteSensorResetIsolatesItsMotorAndFollower) {
  auto config = SwerveConfig(true);
  const auto steer = std::find_if(
      config.motors.begin(), config.motors.end(), [](const auto& motor) {
        return motor.feedback == Feedback::kRemoteCANcoder;
      });
  ASSERT_NE(steer, config.motors.end());
  const auto index = static_cast<std::size_t>(steer - config.motors.begin());
  auto follower = *steer;
  follower.id = 100;
  follower.name = "steer_follower";
  follower.can_id = 60;
  follower.master_id = steer->id;
  config.motors.push_back(follower);
  FakeBackend backend;
  backend.pending_ticks = 10;
  Gateway g{config, backend, 1};
  g.Tick(1000, true);
  const auto command = DutyCommand(g);
  ASSERT_TRUE(g.Accept(command, 1, 1000));
  backend.resets = {config.motors[index].feedback_sensor_id};
  g.Tick(2000, true);
  EXPECT_EQ(backend.last_requests[index].mode, Mode::kNeutral);
  EXPECT_EQ(backend.last_requests.back().mode, Mode::kNeutral);
  EXPECT_EQ(backend.last_requests[0].mode, Mode::kDutyCycle);
  EXPECT_TRUE(g.Accept(command, 2, 2000));
  EXPECT_EQ(backend.last_requests[index].mode, Mode::kNeutral);
  EXPECT_EQ(backend.last_requests.back().mode, Mode::kNeutral);
  EXPECT_EQ(backend.last_requests[0].mode, Mode::kDutyCycle);
  g.Tick(3000, false);
  EXPECT_FALSE(g.Accept(command, 3, 3000));
  g.Tick(200000, true);
  EXPECT_FALSE(g.Accept(command, 4, 200000));
}

TEST(Gateway, PendingRestoreKeepsPollingAndNeutral) {
  FakeBackend backend;
  backend.pending_ticks = 3;
  Gateway g{SwerveConfig(true), backend, 1};
  g.Tick(1000, true);
  backend.resets = {1, 2};
  g.Tick(2000, true);
  for (uint64_t now = 3000; now <= 5000; now += 1000) {
    g.Tick(now, true);
    EXPECT_EQ(g.snapshot().sample_time_us, now);
    EXPECT_TRUE(g.Accept(Request(g), now, now));
    EXPECT_FALSE(g.snapshot().flags & kHardwareFault);
    EXPECT_FALSE(g.snapshot().motors[0].valid);
  }
  g.Tick(6000, true);
  EXPECT_TRUE(g.Accept(Request(g), 6000, 6000));
  EXPECT_EQ(g.snapshot().counters.device_reset_count, 2u);
}

// A second reset of motor 1 while restore 1 is still pending must remove it
// from restoring_ids_ so restore 1 completing does not clear unavailable_:
// motor 1 stays invalid/neutral after restore 1 finishes, restore 2 starts
// immediately (restore_attempt_count() == 2), and motor 1 drives again only on
// a command observing a State read after restore 2 completes.
// REQ-SAFE-24
TEST_F(SwerveGatewayTest,
       ResetDuringPendingRestoreKeepsMotorMaskedUntilSecondRestore) {
  constexpr uint16_t kResetId = 1;
  const std::size_t reset_idx = FindMotor(config, kResetId);
  const std::size_t other_idx = reset_idx == 0 ? 1 : 0;
  ASSERT_LT(reset_idx, config.motors.size());
  backend.pending_ticks = 2;
  g.Tick(1000, true);
  ASSERT_TRUE(g.Accept(Request(g), 1, 1000));
  ASSERT_EQ(backend.last_requests[reset_idx].mode, Mode::kVelocity);
  ASSERT_EQ(backend.last_requests[other_idx].mode, Mode::kVelocity);
  const uint64_t epoch = g.snapshot().epoch;

  // Tick 2000: motor 1 resets; restore 1 starts (pending_ticks = 2).
  backend.resets = {kResetId};
  g.Tick(2000, true);
  ASSERT_EQ(g.restore_attempt_count(), 1u);
  EXPECT_FALSE(g.snapshot().motors[reset_idx].valid);
  EXPECT_EQ(backend.last_requests[reset_idx].mode, Mode::kNeutral);
  EXPECT_EQ(backend.last_requests[other_idx].mode, Mode::kVelocity);

  // Tick 3000: motor 1 resets AGAIN while restore 1 is pending (2 -> 1).
  backend.resets = {kResetId};
  g.Tick(3000, true);
  EXPECT_EQ(g.restore_attempt_count(), 1u);
  EXPECT_EQ(g.snapshot().counters.device_reset_count, 2u);
  EXPECT_FALSE(g.snapshot().motors[reset_idx].valid);
  EXPECT_EQ(CountFinishedRestores(backend), 0);

  // Tick 4000: restore 1 still pending (1 -> 0).
  g.Tick(4000, true);
  EXPECT_EQ(g.restore_attempt_count(), 1u);
  EXPECT_FALSE(g.snapshot().motors[reset_idx].valid);
  EXPECT_EQ(CountFinishedRestores(backend), 0);

  // Tick 5000: restore 1 finishes (0 -> -1), but motor 1 stays invalid/neutral
  // and restore 2 begins immediately.
  g.Tick(5000, true);
  ASSERT_EQ(CountFinishedRestores(backend), 1);
  EXPECT_EQ(g.restore_attempt_count(), 2u);
  EXPECT_EQ(backend.restoring_ids, std::vector<uint16_t>{kResetId});
  EXPECT_FALSE(g.snapshot().motors[reset_idx].valid);
  const auto after_restore1 = Request(g);
  ASSERT_TRUE(g.Accept(after_restore1, 2, 5000));
  EXPECT_EQ(backend.last_requests[reset_idx].mode, Mode::kNeutral);
  EXPECT_EQ(backend.last_requests[other_idx].mode, Mode::kVelocity);

  // Tick 6000: restore 2 completes in a State read before restore 2 finished.
  g.Tick(6000, true);
  ASSERT_EQ(CountFinishedRestores(backend), 2);
  EXPECT_FALSE(g.snapshot().motors[reset_idx].valid);
  const auto at_restore2_end = Request(g);
  ASSERT_TRUE(g.Accept(at_restore2_end, 3, 6000));
  EXPECT_EQ(backend.last_requests[reset_idx].mode, Mode::kNeutral);
  EXPECT_EQ(backend.last_requests[other_idx].mode, Mode::kVelocity);

  // Tick 7000: first State read after restore 2 completes.
  g.Tick(7000, true);
  EXPECT_TRUE(g.snapshot().motors[reset_idx].valid);
  // Commands observing States from before restore 2 completed still hold motor
  // 1 neutral.
  ASSERT_TRUE(g.Accept(after_restore1, 4, 7000));
  EXPECT_EQ(backend.last_requests[reset_idx].mode, Mode::kNeutral);
  EXPECT_EQ(backend.last_requests[other_idx].mode, Mode::kVelocity);
  ASSERT_TRUE(g.Accept(at_restore2_end, 5, 7000));
  EXPECT_EQ(backend.last_requests[reset_idx].mode, Mode::kNeutral);
  EXPECT_EQ(backend.last_requests[other_idx].mode, Mode::kVelocity);

  // Only a command observing a State read after restore 2 completes drives it.
  ASSERT_TRUE(g.Accept(Request(g), 6, 7000));
  EXPECT_EQ(backend.last_requests[reset_idx].mode, Mode::kVelocity);
  EXPECT_EQ(backend.last_requests[other_idx].mode, Mode::kVelocity);
  EXPECT_EQ(g.snapshot().epoch, epoch);
  EXPECT_FALSE(g.snapshot().flags & kHardwareFault);
}

// An unknown device id reported in PollDeviceResets or UnavailableDevices has
// no restore timer slot: Gateway fails closed (neutralizes outputs and advances
// epoch on an unknown reset), schedules no phantom restore for unknown ids, and
// leaves configured devices' restore schedules untouched.
// REQ-SAFE-24
TEST_F(SwerveGatewayTest,
       UnknownResetDeviceFailsClosedWithoutAliasingRestoreTimers) {
  constexpr uint16_t kUnknownIdA = 998;
  constexpr uint16_t kUnknownIdB = 999;
  constexpr uint64_t kTickUs = 1000;

  g.Tick(kTickUs, true);
  ASSERT_TRUE(g.Accept(Request(g), 1, kTickUs));
  const uint64_t epoch_before = g.snapshot().epoch;
  const int neutral_before = backend.neutral;

  backend.resets = {kUnknownIdA, kUnknownIdB};
  g.Tick(2 * kTickUs, true);

  EXPECT_GT(backend.neutral, neutral_before);
  EXPECT_GT(g.snapshot().epoch, epoch_before);
  EXPECT_FALSE(g.snapshot().flags & kCommandActive);
  EXPECT_EQ(g.snapshot().counters.device_reset_count, 2u);
  EXPECT_EQ(g.restore_attempt_count(), 0u);
  EXPECT_TRUE(backend.restoring_ids.empty());

  // Advance past the restore backoff window: no phantom restore runs for the
  // unknown ids, and a subsequent reset of a configured motor restores at once
  // with a clean backoff schedule.
  const uint64_t later_us = 2 * kTickUs + Gateway::kRestoreMaxBackoffUs;
  g.Tick(later_us, true);
  EXPECT_EQ(g.restore_attempt_count(), 0u);

  const uint16_t configured_id = config.motors.back().id;
  backend.resets = {configured_id};
  g.Tick(later_us + kTickUs, true);
  EXPECT_EQ(g.restore_attempt_count(), 1u);
  EXPECT_EQ(backend.restoring_ids, std::vector<uint16_t>{configured_id});
}

}  // namespace
}  // namespace talos::hardware
