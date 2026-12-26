#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numbers>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include "sim_physics.h"
#include "talOS/dynamics/dc_motor_model.h"

namespace talos::hardware::sim {
namespace {

constexpr double kTwoPiRad = 2.0 * std::numbers::pi;
constexpr double kSecondsPerMicrosecond = 1e-6;
constexpr double kFollowerCurrentMatchRelTol = 1e-9;

uint64_t AddSatU64(uint64_t a, uint64_t b) {
  const uint64_t max_u64 = std::numeric_limits<uint64_t>::max();
  return b > max_u64 - a ? max_u64 : a + b;
}

uint64_t MulSatU64(uint64_t a, uint64_t b) {
  const uint64_t max_u64 = std::numeric_limits<uint64_t>::max();
  return b != 0 && a > max_u64 / b ? max_u64 : a * b;
}

}  // namespace

std::vector<PlantMotor> PhysicsSimBackend::PlantMotors(const Config& config) {
  std::vector<PlantMotor> motors;
  motors.reserve(config.motors.size());
  for (const MotorConfig& m : config.motors) {
    const MotorModel model = MotorModelFor(m);
    motors.push_back({m.name.view(), GearOf(m),
                      model.torque_constant_nm_per_a(),
                      model.back_emf_v_per_radps(), model.resistance_ohm(),
                      model.no_load_damping_nm_per_radps(), m.inverted});
  }
  return motors;
}

void PhysicsSimBackend::SetPlant(ExternalPlant* plant) {
  plant_ = plant;
  plant_bound_ = false;
  plant_failed_ = false;
  plant_failure_.clear();
  plant_time_ = {};
  plant_acc_us_ = 0;
  previous_time_.reset();
  owned_.fill(false);
  bound_world_inputs_.clear();
  bound_world_ranges_.clear();
  plant_time_.max_steps = PlantMaxSteps();
}

void PhysicsSimBackend::SetWorldInputs(std::vector<WorldInput> inputs) {
  world_inputs_ = std::move(inputs);
}

void PhysicsSimBackend::SetWorldRanges(std::vector<WorldRange> ranges) {
  world_ranges_ = std::move(ranges);
}

uint32_t PhysicsSimBackend::PlantMaxSteps() const {
  const uint32_t step_us = plant_ != nullptr ? plant_->step_us() : 0;
  if (step_us == 0) return 0;
  const uint64_t period_us = config_.period_us;
  const uint64_t raw = 2 * ((period_us + step_us - 1) / step_us);
  return static_cast<uint32_t>(
      std::min<uint64_t>(raw, std::numeric_limits<int>::max()));
}

// Binds plant_ to config_ (Configure's last step): the motors it integrates,
// the world inputs config_ names, then the refusals (PlantRefusal). On
// success the bound motors and the chassis read the plant's state and the
// gyro zeroes on it. A failed plant is refused without a call to it.
bool PhysicsSimBackend::BindPlant() {
  plant_bound_ = false;
  if (plant_failed_) {
    return RefusePlant({.device_name = "plant",
                        .operation = "bind_plant",
                        .message = "the plant failed: " + plant_failure_});
  }
  for (std::size_t a = 0; a < world_inputs_.size(); ++a) {
    for (std::size_t b = a + 1; b < world_inputs_.size(); ++b) {
      if (world_inputs_[a].input != world_inputs_[b].input) continue;
      return RefusePlant(
          {.device_name = world_inputs_[a].input,
           .operation = "bind_plant",
           .message = "[digital_inputs." + world_inputs_[a].input +
                      "] sim_sensor: the input is bound to a plant sensor "
                      "twice ('" +
                      world_inputs_[a].sensor + "', '" +
                      world_inputs_[b].sensor + "')"});
    }
  }
  for (std::size_t a = 0; a < world_ranges_.size(); ++a) {
    for (std::size_t b = a + 1; b < world_ranges_.size(); ++b) {
      if (world_ranges_[a].range != world_ranges_[b].range) continue;
      return RefusePlant(
          {.device_name = world_ranges_[a].range,
           .operation = "bind_plant",
           .message = "[sensors." + world_ranges_[a].range +
                      "] sim_sensor: the sensor is bound to a plant sensor "
                      "twice ('" +
                      world_ranges_[a].sensor + "', '" +
                      world_ranges_[b].sensor + "')"});
    }
  }
  const uint32_t step_us = plant_->step_us();
  if (step_us == 0 || step_us % 2 != 0) {
    return RefusePlant(
        {.device_name = "plant",
         .operation = "bind_plant",
         .message = "the plant's step_us must be even and positive, not " +
                    std::to_string(step_us)});
  }
  const std::size_t n = config_.motors.size();
  const std::vector<PlantMotor> motors = PlantMotors(config_);
  std::vector<PlantInput> inputs;
  inputs.reserve(world_inputs_.size() + world_ranges_.size());
  bound_world_inputs_.reserve(world_inputs_.size());
  for (const WorldInput& w : world_inputs_) {
    for (std::size_t d = 0; d < config_.digital_inputs.size(); ++d) {
      if (config_.digital_inputs[d].name != w.input) continue;
      inputs.push_back({w.input, w.sensor});
      bound_world_inputs_.push_back({d, w.closed_reads, false});
      break;
    }
  }
  bound_world_ranges_.reserve(world_ranges_.size());
  for (const WorldRange& w : world_ranges_) {
    for (std::size_t s = 0; s < config_.sensors.size(); ++s) {
      const SensorConfig& sensor = config_.sensors[s];
      if (sensor.kind != SensorKind::kCANrange || sensor.name != w.range) {
        continue;
      }
      bound_world_ranges_.push_back({s, inputs.size()});
      inputs.push_back({w.range, w.sensor, /*ranging=*/true});
      break;
    }
  }
  ConfigError error;
  std::array<bool, kMaxMotors> owned{};
  if (!plant_->Bind(motors, inputs, std::span<bool>(owned.data(), n), error)) {
    return RefusePlant(std::move(error));
  }
  owned_ = owned;
  if (auto refusal = PlantRefusal()) return RefusePlant(std::move(*refusal));
  plant_time_.max_steps = PlantMaxSteps();
  plant_bound_ = true;
  SyncFromPlant();
  gyro_zero_yaw_rad_ = truth_.yaw_rad;
  return true;
}

bool PhysicsSimBackend::RefusePlant(ConfigError error) {
  config_error_ = std::move(error);
  owned_.fill(false);
  bound_world_inputs_.clear();
  bound_world_ranges_.clear();
  return false;
}

ConfigError PhysicsSimBackend::MotorRefusal(std::size_t i,
                                            std::string message) const {
  const auto& m = config_.motors[i];
  return {.device_name = m.name.str(),
          .bus = m.bus.str(),
          .can_id = m.can_id,
          .operation = "bind_plant",
          .message = std::move(message)};
}

std::optional<ConfigError> PhysicsSimBackend::PlantRefusal() const {
  const std::size_t n = config_.motors.size();
  for (std::size_t i = 0; i < n; ++i) {
    const auto& m = config_.motors[i];
    const int master = m.master_id != 0 ? MotorIndex(m.master_id) : -1;
    if (master >= 0 && owned_[i] != owned_[master]) {
      const auto& lead = config_.motors[master];
      return MotorRefusal(
          i, "[motors." + m.name.str() + "] follow = '" + lead.name.str() +
                 "': the plant binds '" +
                 (owned_[i] ? m.name.str() : lead.name.str()) + "' but not '" +
                 (owned_[i] ? lead.name.str() : m.name.str()) +
                 "'; bind a follower chain whole or not at all");
    }
  }
  for (const MechanismSpec& spec : mechanisms_) {
    const int i = MotorIndexByName(spec.motor);
    if (i >= 0 && owned_[i]) {
      return MotorRefusal(i, "[[simulation.mechanisms]] names '" + spec.motor +
                                 "', which the plant binds: its inertia "
                                 "comes from the model");
    }
  }
  for (const HardStop& stop : hard_stops_) {
    const int i = MotorIndexByName(stop.motor);
    if (i >= 0 && owned_[i]) {
      return MotorRefusal(i, "[[simulation.hard_stops]] names '" + stop.motor +
                                 "', which the plant binds: use its model "
                                 "joint's range");
    }
  }
  const bool owns_chassis = plant_->chassis().has_value();
  for (const Module& module : modules_) {
    for (const std::size_t i : {module.drive, module.steer}) {
      if (owns_chassis && owned_[i]) continue;
      const std::string name = config_.motors[i].name.str();
      const std::string key =
          configured_modules_.empty()
              ? "[motors." + name + "] (a swerve module by its name)"
              : std::string("[[simulation.swerve_modules]]");
      return MotorRefusal(
          i, key +
                 (owns_chassis
                      ? ": the model owns the chassis, but the plant does "
                        "not bind swerve module motor '"
                      : ": the model's root body has no freejoint, so it "
                        "cannot carry swerve module motor '") +
                 name + "'");
    }
  }
  return std::nullopt;
}

void PhysicsSimBackend::SyncFromPlant() {
  for (std::size_t i = 0; i < config_.motors.size(); ++i) {
    if (!owned_[i]) continue;
    const PlantRotor rotor = plant_->rotor(i);
    axes_[i] = {rotor.position_rot, rotor.velocity_rps};
  }
  if (const std::optional<PlantChassis> chassis = plant_->chassis()) {
    const bool has_3d = chassis->z_m != 0.0 || chassis->roll_rad != 0.0 ||
                        chassis->pitch_rad != 0.0 || chassis->vz_mps != 0.0 ||
                        chassis->wx_radps != 0.0 || chassis->wy_radps != 0.0 ||
                        chassis->wz_radps != 0.0;
    truth_ = {
        .x_m = chassis->x_m,
        .y_m = chassis->y_m,
        .yaw_rad = chassis->yaw_rad,
        .vx_mps = chassis->vx_mps,
        .vy_mps = chassis->vy_mps,
        .omega_radps = chassis->omega_radps,
        .z_m = chassis->z_m,
        .roll_rad = chassis->roll_rad,
        .pitch_rad = chassis->pitch_rad,
        .vz_mps = chassis->vz_mps,
        .wx_radps = chassis->wx_radps,
        .wy_radps = chassis->wy_radps,
        .wz_radps = has_3d ? chassis->wz_radps : chassis->omega_radps,
    };
  }
}

void PhysicsSimBackend::AdvancePlantTime(uint64_t delta_us) {
  // Not stepped while unbound (no Configure yet, or a refused one) or after
  // it failed.
  if (!plant_bound_ || plant_failed_) return;
  const uint64_t step_us = plant_->step_us();
  const int64_t half_us = static_cast<int64_t>(step_us / 2);
  // Shift plant_acc_us_ from [-half_us, half_us) into [0, step_us) so
  // arbitrary delta_us values never trigger signed integer overflow.
  const uint64_t acc = static_cast<uint64_t>(plant_acc_us_ + half_us);
  const uint64_t q_delta = delta_us / step_us;
  const uint64_t r_delta = delta_us % step_us;
  const uint64_t sum_r = acc + r_delta;
  const uint64_t total_steps = q_delta + sum_r / step_us;
  const uint64_t steps = std::min<uint64_t>(total_steps, plant_time_.max_steps);
  const uint64_t dropped = total_steps - steps;
  if (dropped > 0) {
    plant_time_.dropped_us =
        AddSatU64(plant_time_.dropped_us, MulSatU64(dropped, step_us));
    ++plant_time_.dropped_ticks;
  }
  const uint64_t stepped_delta_us = MulSatU64(steps, step_us);
  plant_time_.stepped_us = AddSatU64(plant_time_.stepped_us, stepped_delta_us);
  plant_acc_us_ = static_cast<int64_t>(sum_r % step_us) - half_us;
  plant_time_.lag_us = static_cast<int32_t>(plant_acc_us_);
  StepModels(static_cast<double>(stepped_delta_us) * kSecondsPerMicrosecond,
             static_cast<int>(steps));
}

bool PhysicsSimBackend::StepPlant(
    int steps, const std::array<double, kMaxMotors>& raw_volts) {
  const std::size_t n = config_.motors.size();
  for (std::size_t i = 0; i < n; ++i) {
    drives_[i] =
        owned_[i] ? DriveFor(i, raw_volts, powered_, supply_v_) : PlantDrive{};
  }
  if (!plant_->Step(steps, std::span<const PlantDrive>(drives_.data(), n))) {
    plant_failed_ = true;
    plant_bound_ = false;
    plant_failure_ = std::string(plant_->failure());
    return false;
  }
  SyncFromPlant();
  for (std::size_t i = 0; i < n; ++i) {
    if (!owned_[i] || !powered_[i]) continue;
    const PlantCurrent carried =
        PlantCurrentAt(i, drives_[i], axes_[i].rotor_velocity_rps, supply_v_);
    plant_amperes_[i] = carried.amperes;
    applied_volts_[i] = Direction(i) * carried.volts;
  }
  return true;
}

// What a bound motor's drive carries at rotor speed `rps`, in its physical
// rotor frame: the plant law's current I (sim_plant.h), and the output
// voltage held within its ceiling (max_voltage or supply_v).
PhysicsSimBackend::PlantCurrent PhysicsSimBackend::PlantCurrentAt(
    std::size_t i, const PlantDrive& d, double rps, double supply_v) const {
  const auto& m = config_.motors[i];
  const MotorModel motor = MotorModelFor(m);
  const double r_ohm = motor.resistance_ohm();
  const double kt = motor.torque_constant_nm_per_a();
  const double ke_rad = motor.back_emf_v_per_radps();
  const double omega = rps * kTwoPiRad;
  const double amperes =
      std::clamp((d.volts - (d.back_emf ? ke_rad * omega : 0.0)) / r_ohm,
                 d.min_torque_nm / kt, d.max_torque_nm / kt);
  const double ceiling = dynamics::VoltageCeiling(m.max_voltage, supply_v);
  return {amperes,
          std::clamp(r_ohm * amperes + ke_rad * omega, -ceiling, ceiling)};
}

double PhysicsSimBackend::PlantSupplyCurrent(const MotorConfig& m,
                                             const PlantCurrent& carried,
                                             double supply_v) {
  if (supply_v <= 0.0) return 0.0;
  const double current_a = carried.volts * carried.amperes / supply_v;
  return m.supply_limit_a > 0.0 ? std::min(m.supply_limit_a, current_a)
                                : current_a;
}

// The drive a bound motor's winding gets over the next plant Step, in its
// physical rotor frame, from this tick's resolved command (raw_volts, at
// supply_v and tick-start speed w0). Its regime matches LimitWindingVoltageAt
// and TorqueCurrentVoltsAt at w0:
//   - unpowered: shorted winding under brake, open under coast;
//   - voltage mode: command clamped to voltage ceiling with +/- stator_nm;
//   - follower: mirrors master's drive when it produces the same tick-start
//     current (shared shaft), otherwise holds master's applied volts;
//   - torque current I: ceiling in I's direction bounded by I (or opposite
//     ceiling when back-driven past it);
//   - supply-limited at w0: limited voltage held for the tick.
PlantDrive PhysicsSimBackend::DriveFor(
    std::size_t i, const std::array<double, kMaxMotors>& raw,
    const std::array<bool, kMaxMotors>& powered, double supply_v) const {
  constexpr double kInf = std::numeric_limits<double>::infinity();
  const auto& m = config_.motors[i];
  if (!powered[i]) return {0.0, m.brake, -kInf, kInf};
  const MotorModel motor = MotorModelFor(m);
  const double kt = motor.torque_constant_nm_per_a();
  const double dir = Direction(i);
  const double rps = axes_[i].rotor_velocity_rps;
  const double raw_volts = raw[i];
  const double supply =
      std::isfinite(supply_v) && supply_v > 0.0 ? supply_v : 0.0;
  const double ceiling = dynamics::VoltageCeiling(m.max_voltage, supply);
  const double stator_nm =
      std::isfinite(m.stator_limit_a) && m.stator_limit_a > 0.0
          ? kt * m.stator_limit_a
          : kInf;
  bool supply_limited = false;
  const double limited_v =
      LimitWindingVoltageAt(i, m, raw_volts, supply, rps, &supply_limited);
  if (const int lead = m.master_id != 0 ? MotorIndex(m.master_id) : -1;
      lead >= 0 && powered[lead]) {
    const PlantDrive held{supply_limited
                              ? dir * limited_v
                              : std::clamp(dir * raw_volts, -ceiling, ceiling),
                          true, -stator_nm, stator_nm};
    if (supply_limited) return held;
    const double k = dir * (m.oppose_master ? -1.0 : 1.0) * Direction(lead);
    const PlantDrive mirrored{
        std::clamp(k * DriveFor(lead, raw, powered, supply_v).volts, -ceiling,
                   ceiling),
        true, -stator_nm, stator_nm};
    const double held_a = PlantCurrentAt(i, held, rps, supply_v).amperes;
    const double mirrored_a =
        PlantCurrentAt(i, mirrored, rps, supply_v).amperes;
    return std::abs(mirrored_a - held_a) <=
                   kFollowerCurrentMatchRelTol * std::max(1.0, std::abs(held_a))
               ? mirrored
               : held;
  }
  if (m.master_id != 0 || !IsTorqueCurrentMode(commands_[i].mode)) {
    const double volts = supply_limited
                             ? dir * limited_v
                             : std::clamp(dir * raw_volts, -ceiling, ceiling);
    return {volts, true, -stator_nm, stator_nm};
  }
  if (!std::isfinite(torque_demand_a_[i])) {
    return {0.0, m.brake, -kInf, kInf};
  }
  const double peak_a = PeakTorqueCurrent(m);
  const double amperes = dir * std::clamp(torque_demand_a_[i], -peak_a, peak_a);
  const double demand_nm = kt * amperes;
  if (supply_limited) {
    return {dir * limited_v, true, amperes < 0.0 ? demand_nm : -stator_nm,
            amperes > 0.0 ? demand_nm : stator_nm};
  }
  // TorqueCurrentVoltsAt's volts before its ceiling clamp.
  const double tc_volts =
      amperes * motor.resistance_ohm() + motor.back_emf_v_per_rps() * rps;
  if (amperes > 0.0) {
    return tc_volts < -ceiling
               ? PlantDrive{-ceiling, true, demand_nm, stator_nm}
               : PlantDrive{ceiling, true, -stator_nm, demand_nm};
  }
  if (amperes < 0.0) {
    return tc_volts > ceiling
               ? PlantDrive{ceiling, true, -stator_nm, demand_nm}
               : PlantDrive{-ceiling, true, demand_nm, stator_nm};
  }
  if (rps > 0.0) return {ceiling, true, -stator_nm, 0.0};
  if (rps < 0.0) return {-ceiling, true, 0.0, stator_nm};
  return {0.0, true, 0.0, 0.0};
}

}  // namespace talos::hardware::sim
