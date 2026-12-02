// Differential test of talOS's RoboRIO pin rule (hardware::Validate's DIO
// range and MXP PWM sharing, talOS/hardware/config.cc) against WPILib's
// simulated HAL, opening each channel through the HAL calls frc::DigitalInput
// and frc::PWM make, in PhoenixBackend::Configure's order (digital inputs
// before PWM outputs).
//
// What the simulated HAL judges (hal-cpp 2026.2.1, sim/; wpilibc 2026.2.1):
//   - range: frc::DigitalInput and frc::PWM refuse a channel for which
//     HAL_CheckDIOChannel / HAL_CheckPWMChannel is false (channel <
//     kNumDigitalChannels = 31, < kNumPWMChannels = 20; sim/PortsInternal.h,
//     the same counts as athena's), before they open it;
//   - shared pins: HAL_InitializeDIOPort allocates table index `channel`, and
//     HAL_InitializePWMPort index 31 + channel for a header channel or
//     remapMXPPWMChannel(channel) + 10 for an MXP one, from the one
//     digitalChannelHandles table, so a second claim of an index fails with
//     RESOURCE_IS_ALLOCATED (sim/DIO.cpp, sim/PWM.cpp,
//     sim/DigitalInternal.cpp; athena/DigitalInternal.cpp has the same
//     remapMXPPWMChannel).
// The channel check comes first, as in the classes: the simulated
// HAL_InitializeDIOPort checks only the table's size (41), so on its own it
// would open DIO 31 to 40 (on the PWM header's indices, past SimDIOData).
//
// Intended differences: none in a verdict over this domain. talOS refuses
// before opening anything, naming both devices, where the RoboRIO program's
// configure fails on the HAL's exception. Not compared: two devices of one
// kind on a channel, and digital outputs and encoders, which claim the same
// table index as a digital input in both. Whether the RoboRIO's own HAL
// agrees on hardware is the bench's to show.
#include <gtest/gtest.h>
#include <hal/HAL.h>

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "hardware/config.h"

namespace {

namespace hw = talos::hardware;

// One past each end of the RoboRIO's channels, on both sides.
constexpr int kFirstDio = -1;
constexpr int kLastDio = 31;
constexpr int kFirstPwm = -1;
constexpr int kLastPwm = 20;

// talOS's verdict: hardware::IsValid on a configuration holding only a
// digital input on `dio` and a PWM output on `pwm` (each when given).
bool TalosAccepts(std::optional<int> dio, std::optional<int> pwm) {
  hw::Config c;
  if (dio) {
    hw::DigitalInputConfig d;
    d.id = 1;
    d.name = "switch";
    d.dio = *dio;
    c.digital_inputs.push_back(d);
  }
  if (pwm) {
    hw::PwmConfig p;
    p.id = 2;
    p.name = "servo";
    p.channel = *pwm;
    c.pwm_outputs.push_back(p);
  }
  return hw::IsValid(c);
}

// The simulated HAL's verdict: both open, digital input first as
// PhoenixBackend::Configure does, through the calls frc::DigitalInput's and
// frc::PWM's constructors make (the classes add a stack trace per open, which
// would make this test seconds long, and throw on the same conditions). Both
// close before it returns, so the next pair finds the table empty.
bool HalAccepts(std::optional<int> dio, std::optional<int> pwm) {
  HAL_DigitalHandle input = HAL_kInvalidHandle;
  if (dio) {
    if (!HAL_CheckDIOChannel(*dio)) return false;
    int32_t status = 0;
    input = HAL_InitializeDIOPort(HAL_GetPort(*dio), true, nullptr, &status);
    if (status != 0) return false;
  }
  bool opened = true;
  if (pwm) {
    opened = HAL_CheckPWMChannel(*pwm);
    if (opened) {
      int32_t status = 0;
      const HAL_DigitalHandle output =
          HAL_InitializePWMPort(HAL_GetPort(*pwm), nullptr, &status);
      opened = status == 0;
      if (opened) HAL_FreePWMPort(output);
    }
  }
  if (input != HAL_kInvalidHandle) HAL_FreeDIOPort(input);
  return opened;
}

std::string Describe(std::optional<int> dio, std::optional<int> pwm) {
  std::string s;
  if (dio) s += "DIO " + std::to_string(*dio);
  if (dio && pwm) s += " + ";
  if (pwm) s += "PWM " + std::to_string(*pwm);
  return s;
}

// Every DIO channel -1..31 alone, every PWM channel -1..20 alone, and every
// pair of them: talOS accepts exactly what the simulated HAL opens.
// REQ-CONTRACT-17
TEST(PinRule, ValidateAgreesWithTheSimulatedHalOnEveryDioAndPwmPair) {
  HAL_Initialize(500, 0);
  std::vector<std::optional<int>> dios{std::nullopt};
  for (int d = kFirstDio; d <= kLastDio; ++d) dios.emplace_back(d);
  std::vector<std::optional<int>> pwms{std::nullopt};
  for (int p = kFirstPwm; p <= kLastPwm; ++p) pwms.emplace_back(p);

  std::vector<std::string> disagreements;
  int hal_refused_in_range_pairs = 0;
  for (const auto& dio : dios) {
    for (const auto& pwm : pwms) {
      if (!dio && !pwm) continue;
      const bool talos = TalosAccepts(dio, pwm);
      const bool hal = HalAccepts(dio, pwm);
      if (talos != hal) {
        disagreements.push_back(Describe(dio, pwm) + ": talOS " +
                                (talos ? "accepts" : "refuses") + ", HAL " +
                                (hal ? "opens" : "refuses"));
      }
      if (!hal && dio && pwm && *dio >= 0 && *dio < kLastDio && *pwm >= 0 &&
          *pwm < kLastPwm) {
        ++hal_refused_in_range_pairs;
      }
    }
  }
  std::string listed;
  for (const auto& d : disagreements) listed += "\n  " + d;
  EXPECT_TRUE(disagreements.empty())
      << disagreements.size() << " disagreements:" << listed;
  // The HAL judged sharing at all: were it to open every in-range pair, the
  // comparison above could not catch a missing sharing rule.
  EXPECT_GT(hal_refused_in_range_pairs, 0);
}

}  // namespace
