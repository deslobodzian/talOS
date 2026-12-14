#pragma once

// Shared PhoenixBackend test helpers used across the split PhoenixBackend test
// translation units. Public PhoenixBackend / Phoenix 6 / WPILib APIs only;
// tests reaching into PhoenixBackend privates keep their friend fixture in
// their own translation unit.

#include <gtest/gtest.h>

#include <algorithm>
#include <cstdint>
#include <ctre/phoenix6/TalonFX.hpp>
#include <span>
#include <string_view>

#include "PhoenixTestSupport.h"
#include "hardware/config.h"

namespace talos::rio::testing {

inline bool ContainsId(std::span<const uint16_t> ids, uint16_t id) {
  return std::find(ids.begin(), ids.end(), id) != ids.end();
}

inline double SimMotorVoltage(int can_id) {
  ctre::phoenix6::hardware::TalonFX device{can_id,
                                           ctre::phoenix6::CANBus{"rio"}};
  return device.GetSimState().GetMotorVoltage().value();
}

inline ::testing::AssertionResult RefreshTalonConfig(
    ctre::phoenix6::hardware::TalonFX& motor,
    ctre::phoenix6::configs::TalonFXConfiguration& out) {
  const auto status =
      AwaitAnswer([&] { return motor.GetConfigurator().Refresh(out); });
  if (status.IsOK()) return ::testing::AssertionSuccess();
  return ::testing::AssertionFailure() << status.GetName();
}

inline ::testing::AssertionResult ApplyTalonDefaults(
    ctre::phoenix6::hardware::TalonFX& motor) {
  const ctre::phoenix6::configs::TalonFXConfiguration defaults;
  const auto status =
      AwaitAnswer([&] { return motor.GetConfigurator().Apply(defaults); });
  if (status.IsOK()) return ::testing::AssertionSuccess();
  return ::testing::AssertionFailure() << status.GetName();
}

inline hardware::DigitalOutputConfig MakeDigitalOutput(uint16_t id,
                                                       std::string_view name,
                                                       int dio) {
  hardware::DigitalOutputConfig d;
  d.id = id;
  d.name = name;
  d.dio = dio;
  return d;
}

inline hardware::PwmConfig MakePwmOutput(uint16_t id, std::string_view name,
                                         int channel) {
  hardware::PwmConfig p;
  p.id = id;
  p.name = name;
  p.channel = channel;
  return p;
}

}  // namespace talos::rio::testing
