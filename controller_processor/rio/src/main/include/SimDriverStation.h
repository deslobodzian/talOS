#pragma once

// Headless desktop stand-in for the Driver Station (compiled only outside
// __FRC_ROBORIO__ so RoboRIO enable state can never be forged). Inactive
// unless TALOS_SIM_DS or TALOS_SIM_DS_SCHEDULE is set; see README.md for the
// full TALOS_SIM_DS* environment variable reference.

#ifndef __FRC_ROBORIO__

#include <chrono>
#include <optional>
#include <vector>

#include "driver_station/driver_station.h"
#include "driver_station/schedule.h"

namespace talos::rio {

struct SimMode {
  bool enabled{false};
  bool autonomous{false};
  bool test{false};

  bool operator==(const SimMode&) const = default;
};

class SimDriverStation {
 public:
  using Clock = std::chrono::steady_clock;

  struct Settings {
    bool active{false};
    // TALOS_SIM_DS: 1 enables at once, auto once a push is acknowledged.
    bool enabled{false};
    bool enable_when_configured{false};
    std::optional<std::chrono::milliseconds> disable_after;
    // When nonempty, replaces the three fields above.
    std::vector<driver_station::SchedulePhase> schedule;
    // Joystick 0 over time, from the same start as the schedule (the
    // acknowledged push); empty leaves it connected and centered.
    std::vector<driver_station::JoystickEvent> joysticks;
    // Never kUnknown: the pose estimator trusts its seed only after a
    // disabled Driver Station view that names an alliance.
    driver_station::Alliance alliance{driver_station::Alliance::kBlue};
  };

  // Reads the TALOS_SIM_DS* variables; throws std::invalid_argument for a
  // malformed or contradictory setting.
  static Settings SettingsFromEnvironment();

  // Attaches the simulated Driver Station and publishes the initial mode when
  // the settings are active.
  SimDriverStation(Settings settings, Clock::time_point started);

  // The gateway acknowledged a configuration the main processor pushed in
  // this boot (Endpoint::OnConfigured, which a boot restore never calls).
  void ConfigurationAcknowledged() { acknowledged_ = true; }

  // Called every loop iteration with whether the gateway is configured. The
  // schedules and TALOS_SIM_DS=auto start only once it is configured after
  // ConfigurationAcknowledged(): a configuration restored from disk may be
  // another robot config's, and the push that replaces it needs disabled
  // operation.
  void Update(Clock::time_point now, bool configured);

 private:
  void Publish(SimMode mode);
  // Applies the joystick events due at `now`; configured_at_ is set.
  void UpdateJoystick(Clock::time_point now);

  Settings settings_;
  Clock::time_point started_;
  bool acknowledged_{false};
  std::optional<Clock::time_point> configured_at_;
  SimMode published_;
  std::size_t phase_{0};
  std::size_t joystick_event_{0};
};

}  // namespace talos::rio

#endif  // __FRC_ROBORIO__
