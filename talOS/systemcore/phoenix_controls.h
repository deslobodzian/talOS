#pragma once

// One-shot Phoenix 6 motor control request dispatch for SystemCore
// (`RealSystemCoreBackend::Apply`). Every control request sets
// `UpdateFreqHz(0_Hz)` so Phoenix transmits exactly once per call and relies
// on TalonFX's hardware neutral watchdog + MrcLib enable latch on process
// freeze or exit.

#include <algorithm>
#include <ctre/phoenix6/TalonFX.hpp>
#include <ctre/phoenix6/controls/DutyCycleOut.hpp>
#include <ctre/phoenix6/controls/MotionMagicExpoTorqueCurrentFOC.hpp>
#include <ctre/phoenix6/controls/MotionMagicExpoVoltage.hpp>
#include <ctre/phoenix6/controls/MotionMagicTorqueCurrentFOC.hpp>
#include <ctre/phoenix6/controls/MotionMagicVoltage.hpp>
#include <ctre/phoenix6/controls/PositionTorqueCurrentFOC.hpp>
#include <ctre/phoenix6/controls/PositionVoltage.hpp>
#include <ctre/phoenix6/controls/TorqueCurrentFOC.hpp>
#include <ctre/phoenix6/controls/VelocityTorqueCurrentFOC.hpp>
#include <ctre/phoenix6/controls/VelocityVoltage.hpp>
#include <ctre/phoenix6/controls/VoltageOut.hpp>
#include <optional>

#include "talOS/hardware/config.h"
#include "talOS/hardware/gate.h"
#include "talOS/hardware/messages.h"

namespace talos::systemcore::phoenix_detail {

struct ControlDispatchResult {
  ctre::phoenix::StatusCode status{ctre::phoenix::StatusCode::OK};
  bool fell_back_to_neutral{false};
};

template <typename NeutralFn>
inline std::optional<ControlDispatchResult> DispatchActiveMotorControl(
    ctre::phoenix6::hardware::traits::CommonTalon& motor,
    ctre::phoenix6::hardware::TalonFX* talon_fx,
    const hardware::MotorConfig& cfg, const hardware::MotorRequest& r,
    double duty_cap, bool enable_foc, NeutralFn&& send_neutral) {
  namespace ph = ctre::phoenix6;
  namespace hw = talos::hardware;
  constexpr wpi::units::hertz_t kOneShotHz{0.0};

  const auto send_torque = [&](auto&& req) -> ControlDispatchResult {
    if (talon_fx == nullptr || !hw::TorqueCurrentAllowed(cfg, r)) {
      return {send_neutral(), /*fell_back_to_neutral=*/true};
    }
    return {talon_fx->SetControl(req), /*fell_back_to_neutral=*/false};
  };

  switch (r.mode) {
    case hw::Mode::kDutyCycle: {
      const double duty = std::clamp(r.demand, -duty_cap, duty_cap);
      return ControlDispatchResult{
          motor.SetControl(ph::controls::DutyCycleOut{duty}
                               .WithEnableFOC(enable_foc)
                               .WithUpdateFreqHz(kOneShotHz)),
          false};
    }
    case hw::Mode::kVoltage:
      return ControlDispatchResult{
          motor.SetControl(
              ph::controls::VoltageOut{wpi::units::volt_t{r.demand}}
                  .WithEnableFOC(enable_foc)
                  .WithUpdateFreqHz(kOneShotHz)),
          false};
    case hw::Mode::kVelocity:
      return ControlDispatchResult{
          motor.SetControl(
              ph::controls::VelocityVoltage{
                  wpi::units::turns_per_second_t{r.demand}}
                  .WithSlot(r.slot)
                  .WithFeedForward(wpi::units::volt_t{r.feedforward_v})
                  .WithEnableFOC(enable_foc)
                  .WithUpdateFreqHz(kOneShotHz)),
          false};
    case hw::Mode::kPosition:
      return ControlDispatchResult{
          motor.SetControl(
              ph::controls::PositionVoltage{wpi::units::turn_t{r.demand}}
                  .WithSlot(r.slot)
                  .WithFeedForward(wpi::units::volt_t{r.feedforward_v})
                  .WithEnableFOC(enable_foc)
                  .WithUpdateFreqHz(kOneShotHz)),
          false};
    case hw::Mode::kMotionMagic:
      return ControlDispatchResult{
          motor.SetControl(
              ph::controls::MotionMagicVoltage{wpi::units::turn_t{r.demand}}
                  .WithSlot(r.slot)
                  .WithFeedForward(wpi::units::volt_t{r.feedforward_v})
                  .WithEnableFOC(enable_foc)
                  .WithUpdateFreqHz(kOneShotHz)),
          false};
    case hw::Mode::kMotionMagicExpo:
      return ControlDispatchResult{
          motor.SetControl(
              ph::controls::MotionMagicExpoVoltage{wpi::units::turn_t{r.demand}}
                  .WithSlot(r.slot)
                  .WithFeedForward(wpi::units::volt_t{r.feedforward_v})
                  .WithEnableFOC(enable_foc)
                  .WithUpdateFreqHz(kOneShotHz)),
          false};
    case hw::Mode::kTorqueCurrent:
      return send_torque(
          ph::controls::TorqueCurrentFOC{wpi::units::ampere_t{r.demand}}
              .WithMaxAbsDutyCycle(duty_cap)
              .WithUpdateFreqHz(kOneShotHz));
    case hw::Mode::kVelocityTorqueCurrent:
      return send_torque(
          ph::controls::VelocityTorqueCurrentFOC{
              wpi::units::turns_per_second_t{r.demand}}
              .WithSlot(r.slot)
              .WithFeedForward(wpi::units::ampere_t{r.feedforward_v})
              .WithUpdateFreqHz(kOneShotHz));
    case hw::Mode::kPositionTorqueCurrent:
      return send_torque(
          ph::controls::PositionTorqueCurrentFOC{wpi::units::turn_t{r.demand}}
              .WithSlot(r.slot)
              .WithFeedForward(wpi::units::ampere_t{r.feedforward_v})
              .WithUpdateFreqHz(kOneShotHz));
    case hw::Mode::kMotionMagicTorqueCurrent:
      return send_torque(
          ph::controls::MotionMagicTorqueCurrentFOC{
              wpi::units::turn_t{r.demand}}
              .WithSlot(r.slot)
              .WithFeedForward(wpi::units::ampere_t{r.feedforward_v})
              .WithUpdateFreqHz(kOneShotHz));
    case hw::Mode::kMotionMagicExpoTorqueCurrent:
      return send_torque(
          ph::controls::MotionMagicExpoTorqueCurrentFOC{
              wpi::units::turn_t{r.demand}}
              .WithSlot(r.slot)
              .WithFeedForward(wpi::units::ampere_t{r.feedforward_v})
              .WithUpdateFreqHz(kOneShotHz));
    default:
      return std::nullopt;
  }
}

}  // namespace talos::systemcore::phoenix_detail
