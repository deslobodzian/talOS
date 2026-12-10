#include "PhoenixBackend.h"

#ifndef __FRC_ROBORIO__

#include <frc/RobotController.h>
#include <units/angular_acceleration.h>
#include <units/angular_velocity.h>
#include <units/moment_of_inertia.h>
#include <units/voltage.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <string_view>

#include "hardware/sim_backend.h"

namespace ph = ctre::phoenix6;
namespace hw = talos::hardware;
using namespace units::literals;

namespace {

constexpr double kTauRad = 2.0 * std::numbers::pi;
constexpr double kHalfTurnDeg = 180.0;
// Rotor-side inertia reflected through each motor's gear ratio (J_mech =
// J_rotor * gear_ratio^2), giving a ~44.5 ms electrical time constant for a
// Kraken X60 across gearing ratios.
constexpr double kSimRotorInertiaKgM2 = 0.0005;
// Open-circuit viscous coast time constant when neutral with brake = false.
// Brake neutral instead steps WPILib's DCMotorSystem with u = {0 V} (shorted
// windings back-EMF braking).
constexpr double kSimNeutralCoastTauS = 1.0;
// Friction holds a nearly-stopped unpowered rotor instead of creeping forever
// (same standstill snap as sim_physics.h StepAxis).
constexpr double kSimNeutralStandstillRps = 0.01;
// Minimum supply voltage Phoenix 6 simulation accepts without clamping.
constexpr double kSimMinSupplyV = 4.0;
// Default wheel radius (4 in wheel) and half-span (0.60 m trackwidth / +-0.30 m
// swerve corners), matching talOS/hardware/sim_physics.h.
constexpr double kSimWheelRadiusM = 0.0508;
constexpr double kSimChassisHalfSpanM = 0.30;
constexpr double kMinCenteredLeverM2 = 1e-12;
constexpr std::string_view kDriveSuffix = "_drive";
constexpr std::string_view kSteerSuffix = "_steer";

frc::DCMotor MakeSimDcMotor(const hw::MotorConfig& m) {
  switch (m.motor_type.value) {
    case hw::MotorType::kKrakenX44:
      return m.foc ? frc::DCMotor::KrakenX44FOC(1) : frc::DCMotor::KrakenX44(1);
    case hw::MotorType::kFalcon500:
      return m.foc ? frc::DCMotor::Falcon500FOC(1) : frc::DCMotor::Falcon500(1);
    case hw::MotorType::kMinion:
      return frc::DCMotor::Minion(1);
    case hw::MotorType::kNeo:
      return frc::DCMotor::NEO(1);
    case hw::MotorType::kNeo550:
      return frc::DCMotor::NEO550(1);
    case hw::MotorType::kVortex:
      return frc::DCMotor::NeoVortex(1);
    case hw::MotorType::kKrakenX60:
    default:
      return m.foc ? frc::DCMotor::KrakenX60FOC(1) : frc::DCMotor::KrakenX60(1);
  }
}

}  // namespace

void PhoenixBackend::ConfigureSimulation(const hw::Config& c) {
  motor_to_sensor_map_.fill(-1);
  sim_chassis_module_count_ = 0;
  sim_yaw_deg_ = 0.0;
  last_sim_time_ = std::nullopt;

  const double battery_v = frc::RobotController::GetBatteryVoltage().value();
  const double supply_v = (std::isfinite(battery_v) && battery_v > 0.0)
                              ? std::max(battery_v, kSimMinSupplyV)
                              : hw::kSimRestingSupplyV;
  last_sim_supply_v_ = supply_v;

  for (std::size_t i = 0; i < motors_.size() && i < sim_plants_.size(); ++i) {
    const auto& m = c.motors[i];
    double gear_ratio =
        hw::UsesCANcoder(m.feedback)
            ? m.rotor_to_sensor_ratio * m.sensor_to_mechanism_ratio
            : m.sensor_to_mechanism_ratio;
    if (!std::isfinite(gear_ratio) || gear_ratio <= 0.0) gear_ratio = 1.0;
    const units::kilogram_square_meter_t j_mech{kSimRotorInertiaKgM2 *
                                                gear_ratio * gear_ratio};
    sim_plants_[i] = SimMotorPlant{frc::LinearSystemId::DCMotorSystem(
                                       MakeSimDcMotor(m), j_mech, gear_ratio),
                                   frc::Vectord<2>::Zero(), gear_ratio};

    const auto init_motor_sim = [&](auto& sim) {
      sim.SetSupplyVoltage(units::volt_t{supply_v});
      sim.SetRawRotorPosition(0_tr);
      sim.SetRotorVelocity(0_tps);
      sim.SetRotorAcceleration(units::turns_per_second_squared_t{0.0});
    };
    if (motors_[i]) {
      auto& sim = motors_[i]->GetSimState();
      // Phoenix 6 TalonFXSimState::MotorType only defines KrakenX60 and
      // KrakenX44 (no Falcon500); WPILib's DCMotorSystem models Falcon500 via
      // MakeSimDcMotor().
      sim.SetMotorType(m.motor_type.value == hw::MotorType::kKrakenX44
                           ? ph::sim::TalonFXSimState::MotorType::KrakenX44
                           : ph::sim::TalonFXSimState::MotorType::KrakenX60);
      init_motor_sim(sim);
    } else if (fxs_motors_[i]) {
      init_motor_sim(fxs_motors_[i]->GetSimState());
    }

    if (hw::UsesCANcoder(m.feedback)) {
      for (std::size_t s_idx = 0; s_idx < c.sensors.size(); ++s_idx) {
        if (c.sensors[s_idx].id == m.feedback_sensor_id) {
          motor_to_sensor_map_[i] = static_cast<int>(s_idx);
          break;
        }
      }
    }
  }
  for (auto& device : sensors_) {
    if (device.encoder) {
      auto& sim = device.encoder->GetSimState();
      sim.SetSupplyVoltage(units::volt_t{supply_v});
      sim.SetRawPosition(0_tr);
      sim.SetVelocity(0_tps);
    } else if (device.imu) {
      auto& sim = device.imu->GetSimState();
      sim.SetSupplyVoltage(units::volt_t{supply_v});
      sim.SetRawYaw(0_deg);
      sim.SetPitch(0_deg);
      sim.SetRoll(0_deg);
      sim.SetAngularVelocityZ(units::degrees_per_second_t{0.0});
    } else if (device.range) {
      auto& sim = device.range->GetSimState();
      sim.SetSupplyVoltage(units::volt_t{supply_v});
    }
  }
  for (auto& led : leds_) {
    led->GetSimState().SetSupplyVoltage(units::volt_t{supply_v});
  }

  // Infer swerve modules from conventional names (<prefix>_drive +
  // <prefix>_steer with front/back/rear and left/right -> +-0.30 m, matching
  // talOS/hardware/sim_physics.h).
  for (std::size_t i = 0;
       i < c.motors.size() &&
       sim_chassis_module_count_ < sim_chassis_modules_.size();
       ++i) {
    const std::string_view name = c.motors[i].name.view();
    if (!name.ends_with(kDriveSuffix)) continue;
    const std::string_view prefix =
        name.substr(0, name.size() - kDriveSuffix.size());
    for (std::size_t j = 0; j < c.motors.size(); ++j) {
      if (j == i) continue;
      const std::string_view other = c.motors[j].name.view();
      if (other.size() != prefix.size() + kSteerSuffix.size() ||
          !other.starts_with(prefix) || !other.ends_with(kSteerSuffix)) {
        continue;
      }
      const double x = prefix.find("front") != std::string_view::npos
                           ? kSimChassisHalfSpanM
                       : (prefix.find("back") != std::string_view::npos ||
                          prefix.find("rear") != std::string_view::npos)
                           ? -kSimChassisHalfSpanM
                           : 0.0;
      const double y = prefix.find("left") != std::string_view::npos
                           ? kSimChassisHalfSpanM
                       : prefix.find("right") != std::string_view::npos
                           ? -kSimChassisHalfSpanM
                           : 0.0;
      if (x != 0.0 || y != 0.0) {
        sim_chassis_modules_[sim_chassis_module_count_++] =
            SimChassisModule{i, static_cast<int>(j), x, y};
        break;
      }
    }
  }
  // Fall back to differential left/right drive pairs (trackwidth 0.60 m) when
  // no swerve pairs were inferred.
  if (sim_chassis_module_count_ == 0) {
    std::array<std::size_t, hw::kMaxMotors> left_drives{};
    std::array<std::size_t, hw::kMaxMotors> right_drives{};
    std::size_t left_count = 0;
    std::size_t right_count = 0;
    for (std::size_t i = 0; i < c.motors.size(); ++i) {
      if (c.motors[i].master_id != 0) continue;
      const std::string_view name = c.motors[i].name.view();
      const bool is_drive_name = name.find("drive") != std::string_view::npos ||
                                 name == "left" || name == "right";
      if (!is_drive_name) continue;
      const bool has_left = name.find("left") != std::string_view::npos;
      const bool has_right = name.find("right") != std::string_view::npos;
      if (has_left && !has_right && left_count < left_drives.size()) {
        left_drives[left_count++] = i;
      } else if (has_right && !has_left && right_count < right_drives.size()) {
        right_drives[right_count++] = i;
      }
    }
    if (left_count > 0 && right_count > 0) {
      for (std::size_t k = 0; k < left_count && sim_chassis_module_count_ <
                                                    sim_chassis_modules_.size();
           ++k) {
        sim_chassis_modules_[sim_chassis_module_count_++] =
            SimChassisModule{left_drives[k], -1, 0.0, kSimChassisHalfSpanM};
      }
      for (std::size_t k = 0;
           k < right_count &&
           sim_chassis_module_count_ < sim_chassis_modules_.size();
           ++k) {
        sim_chassis_modules_[sim_chassis_module_count_++] =
            SimChassisModule{right_drives[k], -1, 0.0, -kSimChassisHalfSpanM};
      }
    }
  }
}

void PhoenixBackend::UpdateSimulation(double dt) {
  // Forward the RoboRIO's simulated battery voltage to Phoenix devices whenever
  // it changes. Never call RoboRioSim::SetVInVoltage here so battery injections
  // from tests or the Sim GUI read back untouched.
  const double battery_v = frc::RobotController::GetBatteryVoltage().value();
  if (std::isfinite(battery_v) && battery_v > 0.0) {
    const double supply_v = std::max(battery_v, kSimMinSupplyV);
    if (supply_v != last_sim_supply_v_) {
      last_sim_supply_v_ = supply_v;
      const units::volt_t supply{supply_v};
      for (std::size_t i = 0; i < motors_.size(); ++i) {
        if (motors_[i]) {
          motors_[i]->GetSimState().SetSupplyVoltage(supply);
        } else if (fxs_motors_[i]) {
          fxs_motors_[i]->GetSimState().SetSupplyVoltage(supply);
        }
      }
      for (auto& device : sensors_) {
        if (device.encoder) {
          device.encoder->GetSimState().SetSupplyVoltage(supply);
        } else if (device.imu) {
          device.imu->GetSimState().SetSupplyVoltage(supply);
        } else if (device.range) {
          device.range->GetSimState().SetSupplyVoltage(supply);
        }
      }
      for (auto& led : leds_) {
        led->GetSimState().SetSupplyVoltage(supply);
      }
    }
  }

  for (std::size_t i = 0; i < motors_.size() && i < sim_plants_.size(); ++i) {
    const auto& m_cfg = config_.motors[i];
    auto& plant = sim_plants_[i];
    const double prev_vel_radps = plant.state(1);

    const auto step_motor_sim = [&](auto& sim) {
      // Voltage is the only driver: a closed-loop request with missing gains
      // produces ~0 V, so the plant brakes/coasts instead of jumping to the
      // requested demand. Powered and brake-neutral step WPILib's DCMotorSystem
      // plant (0 V for brake neutral = shorted windings back-EMF braking).
      // Under TorqueCurrentFOC Phoenix reports the volts its current loop
      // applies against this rotor's speed, up to the duty cap; at 0 A it
      // reports 0 V (talOS/hardware/README.md says what is known of 0 A). Coast
      // neutral opens the windings, decaying exponentially with tau = 1.0 s.
      if (!sim_neutral_[i] || m_cfg.brake) {
        const double raw_v =
            sim_neutral_[i] ? 0.0 : sim.GetMotorVoltage().value();
        const double applied_v = std::isfinite(raw_v) ? raw_v : 0.0;
        const frc::Vectord<1> u{applied_v};
        plant.state =
            plant.system.CalculateX(plant.state, u, units::second_t{dt});
      } else {
        const double decay = std::exp(-dt / kSimNeutralCoastTauS);
        plant.state(0) += prev_vel_radps * kSimNeutralCoastTauS * (1.0 - decay);
        plant.state(1) = prev_vel_radps * decay;
      }

      double rotor_vel_rps = plant.state(1) * plant.gear_ratio / kTauRad;
      if (sim_neutral_[i] &&
          std::abs(rotor_vel_rps) < kSimNeutralStandstillRps) {
        plant.state(1) = 0.0;
        rotor_vel_rps = 0.0;
      }
      const double rotor_pos_rot = plant.state(0) * plant.gear_ratio / kTauRad;
      const double rotor_accel_rps2 =
          dt > 0.0 ? ((plant.state(1) - prev_vel_radps) / dt) *
                         plant.gear_ratio / kTauRad
                   : 0.0;

      sim.SetRawRotorPosition(units::turn_t{rotor_pos_rot});
      sim.SetRotorVelocity(units::turns_per_second_t{rotor_vel_rps});
      sim.SetRotorAcceleration(
          units::turns_per_second_squared_t{rotor_accel_rps2});
    };
    if (motors_[i]) {
      step_motor_sim(motors_[i]->GetSimState());
    } else if (fxs_motors_[i]) {
      step_motor_sim(fxs_motors_[i]->GetSimState());
    }
  }

  // Each remote CANcoder has one reading (REQ-DEV-47), written once from the
  // motor that turns it (hw::CANcoderDriver, as SimBackend and
  // PhysicsSimBackend take it): never from every reader, where the last in
  // configuration order would win and an opposed follower's rotor would turn
  // it backwards. A follower driver moves with its master's mechanism, so the
  // reading is the master's mechanism travel. The CANcoder sits on the sensor
  // shaft (rotor / rotor_to_sensor_ratio = mechanism *
  // sensor_to_mechanism_ratio, the driver's), and Phoenix 6's TalonFX then
  // divides the reading by its own SensorToMechanismRatio once to report
  // mechanism rotations and rps.
  for (std::size_t s = 0; s < sensors_.size() && s < config_.sensors.size();
       ++s) {
    if (!sensors_[s].encoder) continue;
    const auto driver =
        hw::CANcoderDriver(config_.motors, config_.sensors[s].id);
    if (!driver || *driver >= sim_plants_.size()) continue;
    const auto& d_cfg = config_.motors[*driver];
    std::size_t source = *driver;
    if (d_cfg.master_id != 0) {
      for (std::size_t j = 0; j < config_.motors.size(); ++j) {
        if (config_.motors[j].id == d_cfg.master_id) {
          source = j;
          break;
        }
      }
    }
    if (source >= sim_plants_.size()) continue;
    const double sensor_to_mech =
        (std::isfinite(d_cfg.sensor_to_mechanism_ratio) &&
         d_cfg.sensor_to_mechanism_ratio > 0.0)
            ? d_cfg.sensor_to_mechanism_ratio
            : 1.0;
    const auto& plant = sim_plants_[source];
    auto& encoder_sim = sensors_[s].encoder->GetSimState();
    encoder_sim.SetRawPosition(
        units::turn_t{(plant.state(0) / kTauRad) * sensor_to_mech});
    encoder_sim.SetVelocity(
        units::turns_per_second_t{(plant.state(1) / kTauRad) * sensor_to_mech});
  }

  // Only drive Pigeon2 yaw when chassis modules were inferred, so non-chassis
  // unit tests injecting SetRawYaw are not overwritten with 0.
  if (sim_chassis_module_count_ >= 2 && dt > 0.0) {
    double sum_x = 0.0;
    double sum_y = 0.0;
    double sum_vx = 0.0;
    double sum_vy = 0.0;
    double moment = 0.0;
    double lever_squared = 0.0;
    for (std::size_t k = 0; k < sim_chassis_module_count_; ++k) {
      const auto& mod = sim_chassis_modules_[k];
      const double drive_sign =
          config_.motors[mod.drive_index].inverted ? -1.0 : 1.0;
      const double speed =
          drive_sign * sim_plants_[mod.drive_index].state(1) * kSimWheelRadiusM;
      double angle = 0.0;
      if (mod.steer_index >= 0) {
        const auto s_idx = static_cast<std::size_t>(mod.steer_index);
        const int enc_idx = motor_to_sensor_map_[s_idx];
        const bool has_remote_encoder =
            enc_idx >= 0 &&
            static_cast<std::size_t>(enc_idx) < config_.sensors.size();
        const double steer_sign =
            has_remote_encoder
                ? (config_.sensors[enc_idx].inverted ? -1.0 : 1.0)
                : (config_.motors[s_idx].inverted ? -1.0 : 1.0);
        angle = steer_sign * sim_plants_[s_idx].state(0);
        if (has_remote_encoder) {
          const double sensor_to_mech =
              (std::isfinite(config_.motors[s_idx].sensor_to_mechanism_ratio) &&
               config_.motors[s_idx].sensor_to_mechanism_ratio > 0.0)
                  ? config_.motors[s_idx].sensor_to_mechanism_ratio
                  : 1.0;
          angle +=
              (config_.sensors[enc_idx].offset_rot / sensor_to_mech) * kTauRad;
        }
      }
      const double vx = speed * std::cos(angle);
      const double vy = speed * std::sin(angle);
      sum_x += mod.x_m;
      sum_y += mod.y_m;
      sum_vx += vx;
      sum_vy += vy;
      moment += mod.x_m * vy - mod.y_m * vx;
      lever_squared += mod.x_m * mod.x_m + mod.y_m * mod.y_m;
    }
    const double n = static_cast<double>(sim_chassis_module_count_);
    const double centered_lever =
        lever_squared - (sum_x * sum_x + sum_y * sum_y) / n;
    if (centered_lever > kMinCenteredLeverM2) {
      const double omega_radps =
          (moment - (sum_x * sum_vy - sum_y * sum_vx) / n) / centered_lever;
      const double omega_degps =
          omega_radps * (kHalfTurnDeg / std::numbers::pi);
      sim_yaw_deg_ += omega_degps * dt;
      for (auto& device : sensors_) {
        if (device.imu) {
          auto& imu_sim = device.imu->GetSimState();
          imu_sim.SetRawYaw(units::degree_t{sim_yaw_deg_});
          imu_sim.SetAngularVelocityZ(units::degrees_per_second_t{omega_degps});
        }
      }
    }
  }
}

#endif
