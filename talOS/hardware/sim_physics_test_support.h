#pragma once

// Shared fixtures and builders for the PhysicsSimBackend test suite
// (sim_physics_*test.cc): motor/sensor config factories, MotorRequest builders,
// deterministic Backend stepping, PhysicsRig, and FakePlant/PlantRig.

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numbers>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "config.h"
#include "config_error.h"
#include "messages.h"
#include "sim_physics.h"
#include "sim_plant.h"

namespace talos::hardware::sim_physics_test {

using sim::PhysicsSimBackend;

inline constexpr double kTauRad = 2.0 * std::numbers::pi;
inline constexpr double kInf = std::numeric_limits<double>::infinity();
inline constexpr std::array<const char*, 4> kSwerveCornerNames{
    "front_left", "front_right", "back_left", "back_right"};
inline constexpr uint64_t kDefaultStepUs = 5000;
inline constexpr uint64_t kDefaultCommandTimeoutUs = 100000;

inline MotorConfig TestMotor(uint16_t id, const char* name, int can_id) {
  MotorConfig m;
  m.id = id;
  m.name = name;
  m.can_id = can_id;
  m.bus = "can_s2";
  return m;  // Zero gains: honesty checks rely on the missing-gain default.
}

inline SensorConfig CancoderSensor(uint16_t id, const std::string& name,
                                   int can_id, bool inverted = false,
                                   double offset_rot = 0.0,
                                   const char* bus = "can_s2") {
  SensorConfig s{id, name, SensorKind::kCANcoder, can_id, bus};
  s.inverted = inverted;
  s.offset_rot = offset_rot;
  return s;
}

inline SensorConfig PigeonSensor(uint16_t id, const std::string& name,
                                 int can_id, bool inverted = false,
                                 double offset_rot = 0.0,
                                 const char* bus = "can_s2") {
  SensorConfig s{id, name, SensorKind::kPigeon2, can_id, bus};
  s.inverted = inverted;
  s.offset_rot = offset_rot;
  return s;
}

inline Config SingleMotorConfig() {
  Config c;
  c.commissioned = true;
  c.command_timeout_us = kDefaultCommandTimeoutUs;
  c.motors.push_back(TestMotor(1, "roller", 1));
  return c;
}

inline MotorRequest Duty(uint16_t id, double demand) {
  return {id, Mode::kDutyCycle, 0, demand, 0.0};
}

inline MotorRequest Voltage(uint16_t id, double volts) {
  return {id, Mode::kVoltage, 0, volts, 0.0};
}

inline MotorRequest TorqueCurrent(uint16_t id, double amps) {
  return {id, Mode::kTorqueCurrent, 0, amps, 0.0};
}

inline MotorRequest VelocityReq(uint16_t id, double rps) {
  return {id, Mode::kVelocity, 0, rps, 0.0};
}

inline MotorRequest PositionReq(uint16_t id, double rot) {
  return {id, Mode::kPosition, 0, rot, 0.0};
}

inline MotorRequest MotionMagicReq(uint16_t id, double rot, double ff = 0.0) {
  return {id, Mode::kMotionMagic, 0, rot, ff};
}

// Deterministic stepping through the Backend boundary: each Read advances
// physics by exactly step_us from the explicit sample timestamp.
inline void StepBackend(Backend& backend, State& s, uint64_t& now_us,
                        uint64_t step_us, int steps) {
  for (int i = 0; i < steps; ++i) {
    now_us += step_us;
    s.sample_time_us = now_us;
    backend.Read(s);
  }
}

struct PhysicsRig {
  PhysicsSimBackend backend;
  State state{};
  uint64_t now_us = 0;

  explicit PhysicsRig(sim::PhysicsOptions options = {}) : backend{options} {}
  bool Configure(const Config& cfg) { return backend.Configure(cfg); }
  bool Apply(MotorRequest req) {
    return backend.Apply(std::array<MotorRequest, 1>{req});
  }
  bool Apply(std::span<const MotorRequest> reqs) { return backend.Apply(reqs); }
  void Step(int steps, uint64_t step_us = kDefaultStepUs) {
    StepBackend(backend, state, now_us, step_us, steps);
  }
  bool ReadAt(uint64_t sample_time_us) {
    state.sample_time_us = sample_time_us;
    return backend.Read(state);
  }
};

// An external plant (sim_plant.h) that integrates nothing: each bound
// motor's rotor stays where the test puts it, so a Read's drive and its
// reports are at that tick-start speed. It records what the backend hands it.
class FakePlant final : public sim::ExternalPlant {
 public:
  uint32_t step_us() const override { return step; }
  bool Bind(std::span<const sim::PlantMotor> motors,
            std::span<const sim::PlantInput> inputs, std::span<bool> owned,
            ConfigError& error) override {
    CountCall();
    if (refusal) {
      error = *refusal;
      return false;
    }
    bound_motors.assign(motors.begin(), motors.end());
    bound_names.clear();
    for (std::size_t i = 0; i < motors.size(); ++i) {
      bound_names.emplace_back(motors[i].name);
      owned[i] =
          std::find(binds.begin(), binds.end(), motors[i].name) != binds.end();
    }
    sensors.clear();
    ranging.clear();
    for (const auto& input : inputs) {
      sensors.emplace_back(input.sensor);
      ranging.push_back(input.ranging);
    }
    return true;
  }
  bool Step(int steps, std::span<const sim::PlantDrive> drives) override {
    CountCall();
    step_log.push_back(steps);
    last_drives.assign(drives.begin(), drives.end());
    if (rps_after_step) {
      for (auto& rotor : rotors) rotor.velocity_rps = *rps_after_step;
    }
    if (chassis_after_step) chassis_state = chassis_after_step;
    if (fail_next_step) {
      fail_next_step = false;
      failed = true;
      return false;
    }
    return true;
  }
  sim::PlantRotor rotor(std::size_t motor) const override {
    CountCall();
    return rotors[motor];
  }
  std::optional<sim::PlantChassis> chassis() const override {
    CountCall();
    return chassis_state;
  }
  bool RestartMatch(double x_m, double y_m, double yaw_rad) override {
    CountCall();
    rotors.fill({});
    chassis_state = {.x_m = x_m, .y_m = y_m, .yaw_rad = yaw_rad};
    return true;
  }
  bool input_closed(std::size_t input) const override {
    CountCall();
    return closed[input];
  }
  std::optional<double> input_distance_m(std::size_t input) const override {
    CountCall();
    return distance_m[input];
  }
  std::string_view failure() const override { return "BADQACC at 1.2 s"; }
  void CountCall() const {
    if (failed) ++calls_after_failure;
  }

  uint32_t step{static_cast<uint32_t>(kDefaultStepUs)};
  std::vector<std::string_view> binds;
  // Bind returns false with this, when set.
  std::optional<ConfigError> refusal;
  bool fail_next_step{false};
  bool failed{false};
  mutable int calls_after_failure{0};
  // The chassis once a Step returns, when set.
  std::optional<sim::PlantChassis> chassis_after_step;
  // Every rotor's speed once a Step returns, when set.
  std::optional<double> rps_after_step;
  std::array<sim::PlantRotor, kMaxMotors> rotors{};
  std::optional<sim::PlantChassis> chassis_state;
  std::array<bool, 4> closed{};
  std::array<std::optional<double>, 4> distance_m{};
  std::vector<std::string> sensors;
  std::vector<bool> ranging;
  // What the last Bind received; the names copied, as a plant must.
  std::vector<sim::PlantMotor> bound_motors;
  std::vector<std::string> bound_names;
  std::vector<int> step_log;
  std::vector<sim::PlantDrive> last_drives;
};

struct PlantRig {
  FakePlant plant;
  PhysicsSimBackend backend;
  State state{};

  explicit PlantRig(sim::PhysicsOptions options = {}) : backend{options} {
    backend.SetPlant(&plant);
  }
  bool Configure(const Config& cfg) { return backend.Configure(cfg); }
  bool Apply(MotorRequest req) {
    return backend.Apply(std::array<MotorRequest, 1>{req});
  }
  bool Apply(std::span<const MotorRequest> reqs) { return backend.Apply(reqs); }
  bool Read(uint64_t sample_time_us = 0) {
    state.sample_time_us = sample_time_us;
    return backend.Read(state);
  }
};

}  // namespace talos::hardware::sim_physics_test
