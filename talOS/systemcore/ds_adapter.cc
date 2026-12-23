#include "talOS/systemcore/ds_adapter.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace talos::systemcore {
namespace {

constexpr uint8_t kValidPovMask =
    kPovBitUp | kPovBitRight | kPovBitDown | kPovBitLeft;
constexpr uint64_t kFnv1a64OffsetBasis = 14695981039346656037ULL;
constexpr uint64_t kFnv1a64Prime = 1099511628211ULL;

// Matches HAL_AllianceStationID ordering in wpi/hal/DriverStationTypes.h.
constexpr uint8_t kAllianceRed1 = 1;
constexpr uint8_t kAllianceRed3 = 3;
constexpr uint8_t kAllianceBlue1 = 4;
constexpr uint8_t kAllianceBlue3 = 6;
constexpr uint8_t kStationsPerAlliance = 3;

constexpr uint8_t kMatchTypePractice = 1;
constexpr uint8_t kMatchTypeQualification = 2;
constexpr uint8_t kMatchTypeElimination = 3;

constexpr float kAxisMinNormalized = -1.0f;
constexpr float kAxisMaxNormalized = 1.0f;

constexpr std::array<DefaultOpModeSpec, 3> kDefaultOpModes = {{
    {RobotMode2027::kTeleoperated, "Teleop", "talOS",
     "talOS teleoperated control"},
    {RobotMode2027::kAutonomous, "Autonomous", "talOS",
     "talOS autonomous control"},
    {RobotMode2027::kUtility, "Utility", "talOS", "talOS utility / bench mode"},
}};

uint8_t HighestSetBitCount(uint64_t mask, std::size_t max_count) noexcept {
  uint8_t count = 0;
  for (std::size_t i = 0; i < max_count; ++i) {
    if ((mask & (uint64_t{1} << i)) != 0) {
      count = static_cast<uint8_t>(i + 1);
    }
  }
  return count;
}

void CopyTruncatedCString(std::string_view src, std::span<char> dst) noexcept {
  if (dst.empty()) return;
  const std::size_t copy_len = std::min(src.size(), dst.size() - 1);
  if (copy_len > 0) {
    std::memcpy(dst.data(), src.data(), copy_len);
  }
  dst[copy_len] = '\0';
}

}  // namespace

int16_t PovBitmaskToDegrees(uint8_t bitmask) noexcept {
  if ((bitmask & ~kValidPovMask) != 0) {
    return kPovCenteredDeg;
  }
  const bool up = (bitmask & kPovBitUp) != 0;
  const bool right = (bitmask & kPovBitRight) != 0;
  const bool down = (bitmask & kPovBitDown) != 0;
  const bool left = (bitmask & kPovBitLeft) != 0;
  if ((up && down) || (left && right)) {
    return kPovCenteredDeg;
  }
  if (up && right) return kPovUpRightDeg;
  if (down && right) return kPovDownRightDeg;
  if (down && left) return kPovDownLeftDeg;
  if (up && left) return kPovUpLeftDeg;
  if (up) return kPovUpDeg;
  if (right) return kPovRightDeg;
  if (down) return kPovDownDeg;
  if (left) return kPovLeftDeg;
  return kPovCenteredDeg;
}

uint64_t HashOpModeName56(std::string_view name) noexcept {
  uint64_t hash = kFnv1a64OffsetBasis;
  for (const unsigned char byte : name) {
    hash ^= byte;
    hash *= kFnv1a64Prime;
  }
  const uint64_t masked = hash & kOpModeHashMask;
  // Reserve 0 for "no op mode selected" per HAL_ControlWord_GetOpModeId.
  return masked != 0 ? masked : 1ULL;
}

int64_t MakeOpModeId(RobotMode2027 mode, std::string_view name) noexcept {
  const uint64_t mode_bits = static_cast<uint64_t>(mode)
                             << kOpModeModeShiftBits;
  return static_cast<int64_t>(mode_bits | HashOpModeName56(name));
}

std::span<const DefaultOpModeSpec> DefaultOpModes() noexcept {
  return kDefaultOpModes;
}

std::string ResolveSystemCoreCanBusName(std::string_view configured_bus) {
  if (configured_bus.empty() || configured_bus == "rio") {
    return std::string{kDefaultSystemCoreCanBus};
  }
  return std::string{configured_bus};
}

uint32_t ComputeDsFlags(const RawDsSnapshot& raw) noexcept {
  uint32_t flags = 0;
  if (raw.ds_attached) flags |= driver_station::kDsAttached;
  if (raw.fms_attached) flags |= driver_station::kFmsAttached;
  if (raw.enabled) flags |= driver_station::kEnabled;
  if (raw.estop) flags |= driver_station::kEStop;
  switch (raw.robot_mode) {
    case RobotMode2027::kAutonomous:
      flags |= driver_station::kAutonomous;
      break;
    case RobotMode2027::kTeleoperated:
      flags |= driver_station::kTeleop;
      break;
    case RobotMode2027::kUtility:
      // talOS uses kTest for non-match utility/bench mode until schema bump.
      flags |= driver_station::kTest;
      break;
    case RobotMode2027::kUnknown:
      break;
  }
  return flags;
}

driver_station::DriverStationData ConvertDriverStation(
    const RawDsSnapshot& raw, uint64_t boot_id, uint64_t sample_time_us,
    driver_station::ModeTracker& tracker) {
  driver_station::DriverStationData ds{};
  ds.boot_id = boot_id;
  ds.sample_time_us = sample_time_us;
  ds.fms.flags = ComputeDsFlags(raw);

  if (raw.alliance_station_id >= kAllianceRed1 &&
      raw.alliance_station_id <= kAllianceRed3) {
    ds.fms.alliance = driver_station::Alliance::kRed;
    ds.fms.station = raw.alliance_station_id;
  } else if (raw.alliance_station_id >= kAllianceBlue1 &&
             raw.alliance_station_id <= kAllianceBlue3) {
    ds.fms.alliance = driver_station::Alliance::kBlue;
    ds.fms.station =
        static_cast<uint8_t>(raw.alliance_station_id - kStationsPerAlliance);
  } else {
    ds.fms.alliance = driver_station::Alliance::kUnknown;
    ds.fms.station = 0;
  }

  switch (raw.match_type) {
    case kMatchTypePractice:
      ds.fms.match_type = driver_station::MatchType::kPractice;
      break;
    case kMatchTypeQualification:
      ds.fms.match_type = driver_station::MatchType::kQualification;
      break;
    case kMatchTypeElimination:
      ds.fms.match_type = driver_station::MatchType::kElimination;
      break;
    default:
      ds.fms.match_type = driver_station::MatchType::kNone;
      break;
  }

  ds.fms.match_number = raw.match_number;
  ds.fms.replay_number = raw.replay_number;
  ds.fms.match_time_s =
      std::isfinite(raw.match_time_s) ? raw.match_time_s : 0.0f;
  CopyTruncatedCString(raw.game_data, ds.fms.game_specific_message);
  CopyTruncatedCString(raw.event_name, ds.fms.event_name);

  for (std::size_t i = 0; i < driver_station::kMaxJoysticks; ++i) {
    const RawJoystick& src = raw.joysticks[i];
    driver_station::JoystickData& dst = ds.joysticks[i];
    dst.connected = src.connected;
    if (!src.connected) {
      dst.povs.fill(kPovCenteredDeg);
      continue;
    }
    dst.axis_count =
        HighestSetBitCount(src.available_axes_mask, driver_station::kMaxAxes);
    dst.button_count = HighestSetBitCount(src.available_buttons_mask,
                                          driver_station::kMaxButtons);
    dst.pov_count =
        HighestSetBitCount(src.available_povs_mask, driver_station::kMaxPovs);
    // Low 32 buttons fit talOS's current uint32_t bitmask.
    dst.buttons =
        static_cast<uint32_t>(src.buttons & src.available_buttons_mask);
    for (std::size_t a = 0; a < driver_station::kMaxAxes; ++a) {
      const bool available = (src.available_axes_mask & (1u << a)) != 0;
      const float val = src.axes[a];
      if (available && std::isfinite(val)) {
        dst.axes[a] = std::clamp(val, kAxisMinNormalized, kAxisMaxNormalized);
      } else {
        dst.axes[a] = 0.0f;
      }
    }
    for (std::size_t p = 0; p < driver_station::kMaxPovs; ++p) {
      const bool available = (src.available_povs_mask & (1u << p)) != 0;
      dst.povs[p] = available ? PovBitmaskToDegrees(src.pov_bitmasks[p])
                              : kPovCenteredDeg;
    }
    CopyTruncatedCString(src.name, dst.name);
  }

  tracker.Stamp(ds);
  return ds;
}

}  // namespace talos::systemcore
