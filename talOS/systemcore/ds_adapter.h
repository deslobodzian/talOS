#pragma once

#include <array>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>

#include "talOS/driver_station/driver_station.h"
#include "talOS/hardware/config.h"

namespace talos::systemcore {

// WPILib 2027 HAL_RobotMode values (wpi/hal/DriverStationTypes.h).
enum class RobotMode2027 : uint8_t {
  kUnknown = 0,
  kAutonomous = 1,
  kTeleoperated = 2,
  kUtility = 3,
};

// WPILib 2027 HAL_JoystickPOV bitmask bits (wpi/hal/DriverStationTypes.h).
inline constexpr uint8_t kPovBitUp = 0x01u;
inline constexpr uint8_t kPovBitRight = 0x02u;
inline constexpr uint8_t kPovBitDown = 0x04u;
inline constexpr uint8_t kPovBitLeft = 0x08u;

inline constexpr int16_t kPovCenteredDeg = -1;
inline constexpr int16_t kPovUpDeg = 0;
inline constexpr int16_t kPovUpRightDeg = 45;
inline constexpr int16_t kPovRightDeg = 90;
inline constexpr int16_t kPovDownRightDeg = 135;
inline constexpr int16_t kPovDownDeg = 180;
inline constexpr int16_t kPovDownLeftDeg = 225;
inline constexpr int16_t kPovLeftDeg = 270;
inline constexpr int16_t kPovUpLeftDeg = 315;

// WPILib 2027 OpMode ID bit layout (56-bit hash + 2-bit RobotMode in 57..56).
inline constexpr uint64_t kOpModeHashMask = 0x00FFFFFFFFFFFFFFULL;
inline constexpr unsigned kOpModeModeShiftBits = 56u;

// Default native SystemCore CAN bus in CTRE Phoenix 6
// (ctre/phoenix6/CANBus.hpp).
inline constexpr std::string_view kDefaultSystemCoreCanBus =
    hardware::kDefaultCanBus;

struct DefaultOpModeSpec {
  RobotMode2027 mode;
  std::string_view name;
  std::string_view group;
  std::string_view description;
};

struct RawJoystick {
  bool connected{false};
  uint16_t available_axes_mask{0};
  std::array<float, driver_station::kMaxAxes> axes{};
  uint64_t buttons{0};
  uint64_t available_buttons_mask{0};
  uint8_t available_povs_mask{0};
  std::array<uint8_t, driver_station::kMaxPovs> pov_bitmasks{};
  std::string name;
};

struct RawDsSnapshot {
  bool ds_attached{false};
  bool fms_attached{false};
  bool enabled{false};
  bool estop{false};
  RobotMode2027 robot_mode{RobotMode2027::kUnknown};
  uint64_t op_mode_hash{0};
  // Matches HAL_AllianceStationID (0=unknown, 1..3=red 1..3, 4..6=blue 1..3).
  uint8_t alliance_station_id{0};
  // Matches HAL_MatchType (0=none, 1=practice, 2=qual, 3=elim).
  uint8_t match_type{0};
  uint16_t match_number{0};
  uint8_t replay_number{0};
  float match_time_s{0.0f};
  std::string game_data;
  std::string event_name;
  std::array<RawJoystick, driver_station::kMaxJoysticks> joysticks{};
  bool outputs_enabled{false};
  double battery_voltage_v{0.0};
  bool battery_valid{false};
  bool browned_out{false};
};

// Converts a WPILib 2027 HAL_JoystickPOV bitmask to talOS degree conventions
// (0..315 in 45 deg steps, or -1 for centered / invalid contradictory bits).
int16_t PovBitmaskToDegrees(uint8_t bitmask) noexcept;

// Deterministic 56-bit FNV-1a hash for WPILib 2027 OpMode IDs.
uint64_t HashOpModeName56(std::string_view name) noexcept;

// Packs RobotMode2027 and a 56-bit name hash into a WPILib 2027 OpMode ID.
int64_t MakeOpModeId(RobotMode2027 mode, std::string_view name) noexcept;

// Standard op modes registered with the 2027 Driver Station so Teleop,
// Autonomous, and Utility modes can be selected immediately.
std::span<const DefaultOpModeSpec> DefaultOpModes() noexcept;

// Translates a talOS robot.toml CAN bus string to a SystemCore Phoenix 6 bus
// name (mapping "" to "can_s2", preserving explicit bus names).
std::string ResolveSystemCoreCanBusName(std::string_view configured_bus);

// Maps WPILib 2027 control flags to talos::driver_station::DsFlags.
uint32_t ComputeDsFlags(const RawDsSnapshot& raw) noexcept;

// Converts a raw 2027 WPILib DS snapshot to canonical talOS DriverStationData
// and stamps its mode generation through `tracker`.
driver_station::DriverStationData ConvertDriverStation(
    const RawDsSnapshot& raw, uint64_t boot_id, uint64_t sample_time_us,
    driver_station::ModeTracker& tracker);

}  // namespace talos::systemcore
