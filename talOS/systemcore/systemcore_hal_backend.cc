#include <fcntl.h>
#include <unistd.h>
#include <wpi/hal/DriverStation.h>
#include <wpi/hal/DriverStationTypes.h>
#include <wpi/hal/HAL.h>
#include <wpi/hal/Power.h>
#include <wpi/util/string.h>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <ctre/phoenix6/SignalLogger.hpp>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

#include "talOS/driver_station/driver_station.h"
#include "talOS/hardware/gateway.h"
#include "talOS/systemcore/ds_adapter.h"
#include "talOS/systemcore/hal_interface.h"
#include "talOS/systemcore/phoenix_backend.h"

namespace talos::systemcore {
namespace {

constexpr int32_t kDefaultOpModeColor = -1;
constexpr const char* kMrcCanEnabledPath = "/dev/mrccan/enabledro";

WPI_String MakeBorrowedWpiString(std::string_view sv) noexcept {
  return WPI_String{sv.data(), sv.size()};
}

RobotMode2027 FromHalRobotMode(HAL_RobotMode mode) noexcept {
  switch (mode) {
    case HAL_ROBOT_MODE_AUTONOMOUS:
      return RobotMode2027::kAutonomous;
    case HAL_ROBOT_MODE_TELEOPERATED:
      return RobotMode2027::kTeleoperated;
    case HAL_ROBOT_MODE_UTILITY:
      return RobotMode2027::kUtility;
    case HAL_ROBOT_MODE_UNKNOWN:
    default:
      return RobotMode2027::kUnknown;
  }
}

// Reads SystemCore's kernel enable latch (/dev/mrccan/enabledro) without
// blocking. Fails closed whenever the latch is '0' or cannot be confirmed.
bool ReadOsMrcCanEnabled() noexcept {
  const int fd = ::open(kMrcCanEnabledPath, O_RDONLY | O_NONBLOCK);
  if (fd < 0) return false;
  char buf[8]{};
  const ssize_t n = ::read(fd, buf, sizeof(buf));
  ::close(fd);
  return n > 0 && buf[0] == '1';
}

class RealSystemCoreHal final : public SystemCoreHal {
 public:
  ~RealSystemCoreHal() override { Shutdown(); }

  void SetCanS2FdEnabled(bool enabled) noexcept override {
    backend_.SetCanS2FdEnabled(enabled);
  }

  bool Init(std::string* error_out) override {
    if (initialized_) return true;
    if (HAL_Initialize() == 0) {
      if (error_out != nullptr) {
        *error_out =
            "HAL_Initialize() returned false (is stock robot.service "
            "holding MainRobotApp ownership?)";
      }
      return false;
    }

    // Phoenix 6 auto-logging defaults to ON on SystemCore (starts 5 s after DS
    // connects); keep it off so talOS owns disk logging via .tlog.
    static_cast<void>(ctre::phoenix6::SignalLogger::EnableAutoLogging(false));

    const auto defaults = DefaultOpModes();
    std::vector<HAL_OpModeOption> options;
    options.reserve(defaults.size());
    for (const auto& spec : defaults) {
      HAL_OpModeOption opt{};
      opt.id = MakeOpModeId(spec.mode, spec.name);
      opt.name = MakeBorrowedWpiString(spec.name);
      opt.group = MakeBorrowedWpiString(spec.group);
      opt.description = MakeBorrowedWpiString(spec.description);
      opt.textColor = kDefaultOpModeColor;
      opt.backgroundColor = kDefaultOpModeColor;
      options.push_back(opt);
    }
    static_cast<void>(HAL_SetOpModeOptions(
        options.data(), static_cast<int32_t>(options.size())));

    HAL_ObserveUserProgramStarting();
    initialized_ = true;
    return true;
  }

  bool PollDriverStation(RawDsSnapshot& out) override {
    if (!initialized_) return false;
    out = RawDsSnapshot{};

    static_cast<void>(HAL_RefreshDSData());
    HAL_ControlWord word{};
    if (HAL_GetControlWord(&word) != 0) {
      return false;
    }
    // Keep WPILib's ~50 ms Driver Station heartbeat alive so DS stays green.
    HAL_ObserveUserProgram(word);

    out.ds_attached = HAL_ControlWord_IsDSAttached(word) != 0;
    out.fms_attached = HAL_ControlWord_IsFMSAttached(word) != 0;
    out.enabled = HAL_ControlWord_IsEnabled(word) != 0;
    out.estop = HAL_ControlWord_IsEStopped(word) != 0;
    out.robot_mode = FromHalRobotMode(HAL_ControlWord_GetRobotMode(word));
    out.op_mode_hash =
        static_cast<uint64_t>(HAL_ControlWord_GetOpModeHash(word));
    // Require both WPILib HAL outputs-enabled and the OS kernel latch
    // (/dev/mrccan/enabledro == '1') before reporting outputs enabled.
    const bool hal_outputs = HAL_GetOutputsEnabled() != 0;
    out.outputs_enabled =
        hal_outputs && (!out.enabled || ReadOsMrcCanEnabled());

    int32_t status = 0;
    const HAL_AllianceStationID alliance = HAL_GetAllianceStation(&status);
    out.alliance_station_id =
        status == 0 ? static_cast<uint8_t>(alliance) : uint8_t{0};

    status = 0;
    const double match_time_s = HAL_GetMatchTime(&status);
    out.match_time_s = (status == 0 && std::isfinite(match_time_s))
                           ? static_cast<float>(match_time_s)
                           : 0.0f;

    HAL_MatchInfo match_info{};
    if (HAL_GetMatchInfo(&match_info) == 0) {
      out.match_type = static_cast<uint8_t>(match_info.matchType);
      out.match_number = match_info.matchNumber;
      out.replay_number = match_info.replayNumber;
      const std::size_t max_event = sizeof(match_info.eventName);
      const std::size_t event_len = ::strnlen(match_info.eventName, max_event);
      out.event_name.assign(match_info.eventName, event_len);
    }

    HAL_GameData game_data{};
    if (HAL_GetGameData(&game_data) == 0) {
      const std::size_t max_game = sizeof(game_data.gameData);
      const std::size_t game_len = ::strnlen(game_data.gameData, max_game);
      out.game_data.assign(game_data.gameData, game_len);
    }

    for (int32_t js = 0;
         js < static_cast<int32_t>(driver_station::kMaxJoysticks); ++js) {
      HAL_JoystickAxes axes{};
      HAL_JoystickPOVs povs{};
      HAL_JoystickButtons buttons{};
      HAL_JoystickTouchpads touchpads{};
      HAL_GetAllJoystickData(js, &axes, &povs, &buttons, &touchpads);

      HAL_JoystickDescriptor desc{};
      const bool has_desc = (HAL_GetJoystickDescriptor(js, &desc) == 0);
      const bool connected = axes.available != 0 || buttons.available != 0 ||
                             povs.available != 0 ||
                             (has_desc && desc.name[0] != '\0');
      RawJoystick& dst = out.joysticks[static_cast<std::size_t>(js)];
      dst.connected = connected;
      if (!connected) continue;

      dst.available_axes_mask = axes.available;
      for (std::size_t a = 0; a < driver_station::kMaxAxes; ++a) {
        dst.axes[a] = axes.axes[a];
      }
      dst.buttons = buttons.buttons;
      dst.available_buttons_mask = buttons.available;
      dst.available_povs_mask = povs.available;
      for (std::size_t p = 0; p < driver_station::kMaxPovs; ++p) {
        dst.pov_bitmasks[p] = static_cast<uint8_t>(povs.povs[p]);
      }

      WPI_String js_name{};
      HAL_GetJoystickName(&js_name, js);
      if (js_name.str != nullptr && js_name.len > 0) {
        dst.name.assign(js_name.str, js_name.len);
      } else if (has_desc) {
        const std::size_t len = ::strnlen(desc.name, sizeof(desc.name));
        dst.name.assign(desc.name, len);
      }
      WPI_FreeString(&js_name);
    }

    int32_t vin_status = 0;
    const double vin_v = HAL_GetVinVoltage(&vin_status);
    out.battery_valid = (vin_status == 0 && std::isfinite(vin_v));
    out.battery_voltage_v = out.battery_valid ? vin_v : 0.0;

    int32_t brownout_status = 0;
    const HAL_Bool browned = HAL_GetBrownedOut(&brownout_status);
    out.browned_out = (brownout_status == 0 && browned != 0);
    return true;
  }

  hardware::Backend& backend() override { return backend_; }

  void Shutdown() override {
    backend_.ShutdownDevices();
    if (initialized_) {
      HAL_Shutdown();
      initialized_ = false;
    }
  }

 private:
  bool initialized_{false};
  RealSystemCoreBackend backend_;
};

}  // namespace

std::unique_ptr<SystemCoreHal> CreatePlatformSystemCoreHal() {
  return std::make_unique<RealSystemCoreHal>();
}

}  // namespace talos::systemcore
