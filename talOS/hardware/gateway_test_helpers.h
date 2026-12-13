#pragma once

// Host-side fixtures and builders shared across the split gateway_*_test.cc
// targets (kept separate from gateway_test_support.h so RoboRIO tests keep
// gateway_test_support.h free of gtest dependencies).

#include <gtest/gtest.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>

#include "config.h"
#include "gateway.h"
#include "gateway_test_support.h"
#include "messages.h"

namespace talos::hardware::gateway_test {

inline constexpr uint64_t kFailSendsTickPeriodUs = 5'000;
inline constexpr double kDefaultMaxVelocityRps = 20.0;
inline constexpr double kDefaultDutyCycle = 0.2;
inline constexpr uint16_t kSolenoidId = 40;
inline constexpr uint16_t kServoId = 41;

inline std::size_t FindMotor(const Config& config, uint16_t id) {
  for (std::size_t i = 0; i < config.motors.size(); ++i) {
    if (config.motors[i].id == id) return i;
  }
  return config.motors.size();
}

inline MotorConfig MakeMotor(uint16_t id, const char* name, int can_id,
                             double max_velocity_rps = kDefaultMaxVelocityRps) {
  MotorConfig m;
  m.id = id;
  m.name = name;
  m.can_id = can_id;
  m.max_velocity_rps = max_velocity_rps;
  return m;
}

inline Config WithSolenoidAndServo(Config config = SwerveConfig(true)) {
  config.digital_outputs.push_back({kSolenoidId, "solenoid", 1});
  config.pwm_outputs.push_back({kServoId, "servo", 0});
  return config;
}

inline Command WithOutputs(Command c, bool solenoid, PwmMode pwm_mode,
                           double pwm_out = 0.0) {
  c.digital_output_count = 1;
  c.digital_outputs[0] = {kSolenoidId, solenoid};
  c.pwm_output_count = 1;
  c.pwm_outputs[0] = {kServoId, pwm_mode, pwm_out};
  return c;
}

inline Command DutyCommand(const Gateway& g, double duty = kDefaultDutyCycle) {
  auto c = Request(g);
  for (std::size_t i = 0; i < c.count; ++i) {
    c.motors[i] = {c.motors[i].id, Mode::kDutyCycle, 0, duty};
  }
  return c;
}

// `c` with every motor neutral at zero demand and feedforward.
inline Command AllMotorsNeutral(Command c) {
  for (std::size_t i = 0; i < c.count; ++i) c.motors[i] = {c.motors[i].id};
  return c;
}

inline int CountFinishedRestores(const FakeBackend& b) {
  return static_cast<int>(std::count_if(
      b.calls.begin(), b.calls.end(), [](const FakeBackend::Call& call) {
        return call.kind == FakeBackend::Call::kRestoreFinished;
      }));
}

inline std::size_t MotorIndex(const Config& config, Feedback feedback) {
  const auto motor = std::find_if(
      config.motors.begin(), config.motors.end(),
      [feedback](const auto& m) { return m.feedback == feedback; });
  return static_cast<std::size_t>(motor - config.motors.begin());
}

// Drives every motor every 5 ms from `now` to `until` (inclusive) with motor
// `failing`'s every send failing: restores start at 6, 261, 766 and 1771 ms
// after `now`, and from 771 ms the backoff is at its 2 s ceiling.
inline uint64_t FailSendsUntil(Gateway& g, FakeBackend& backend,
                               uint16_t failing, uint64_t now, uint64_t until,
                               uint64_t& sequence) {
  backend.failing_motors = {failing};
  for (; now <= until; now += kFailSendsTickPeriodUs) {
    g.Tick(now, true);
    EXPECT_TRUE(g.Accept(DutyCommand(g), ++sequence, now)) << now;
  }
  backend.failing_motors.clear();
  return now;
}

struct SwerveGatewayTest : public ::testing::Test {
  Config config = SwerveConfig(true);
  FakeBackend backend;
  Gateway g{config, backend, 1};
};

}  // namespace talos::hardware::gateway_test
