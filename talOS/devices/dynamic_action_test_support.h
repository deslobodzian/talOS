#ifndef TALOS_DEVICES_DYNAMIC_ACTION_TEST_SUPPORT_H_
#define TALOS_DEVICES_DYNAMIC_ACTION_TEST_SUPPORT_H_

#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "talOS/devices/dynamic_action.h"
#include "talOS/devices/target.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/node/node.h"

namespace talos::dynamic_action_test_support {

namespace ds = talos::driver_station;

inline constexpr std::uint32_t kAutoEnabled =
    ds::kDsAttached | ds::kEnabled | ds::kAutonomous;
inline constexpr std::uint32_t kTeleopEnabled =
    ds::kDsAttached | ds::kEnabled | ds::kTeleop;
inline constexpr std::uint32_t kDisabled = ds::kDsAttached | ds::kAutonomous;

inline ds::DriverStationData DsWithFlags(std::uint32_t flags) {
  ds::DriverStationData data{};
  data.fms.flags = flags;
  return data;
}

inline constexpr const char* kBaseToml = R"(
[robot]
period_us = 10000
command_timeout_us = 100000

[subsystems.dummy.motors.unused]
can_id = 1

[subsystems.mechanism]
period_us = 10000

[subsystems.roller]
period_us = 10000

[subsystems.planner]
period_us = 10000
)";

template <class TargetMsg, class StateMsg>
struct SubsystemNode {
  explicit SubsystemNode(Node& node)
      : target_{node},
        state_pub_{node.publish<StateMsg>("state")},
        status_pub_{node.publish<StateMsg>("status")} {}

  void update() {
    const TargetMsg* t = target_.get();
    seen = t != nullptr ? std::optional<TargetMsg>{*t} : std::nullopt;
    source.assign(target_.source());
    if (publish_state) state_pub_.send(state_to_publish);
    if (publish_status) status_pub_.send(status_to_publish);
  }

  Target<TargetMsg> target_;
  Publisher<StateMsg> state_pub_;
  Publisher<StateMsg> status_pub_;
  std::optional<TargetMsg> seen;
  std::string source;
  bool publish_state{true};
  bool publish_status{false};
  StateMsg state_to_publish{};
  StateMsg status_to_publish{};
};

struct SpecDrivenPlanner {
  static inline std::vector<DynamicActionSpec> next_specs;

  explicit SpecDrivenPlanner(Node& node) : actions{node, next_specs} {}

  void update() {
    if (step_fn) step_fn(actions);
  }

  DynamicActions actions;
  std::function<void(DynamicActions&)> step_fn;
};

inline DynamicActionSpec MakeMixedAction(
    std::string name, bool flag, double position_m, std::string level,
    std::int64_t sample_count, std::string inner_mode, double inner_offset_m,
    double speed_frac, std::optional<DynamicUntilSpec> until = std::nullopt,
    std::string source = "auto") {
  DynamicActionSpec spec;
  spec.name = std::move(name);
  spec.subsystem = "mechanism";
  spec.source = std::move(source);
  spec.defaults = {
      {"flag", false},
      {"sample_count", std::int64_t{0}},
      {"speed_frac", 0.0},
  };
  spec.target = {
      {"flag", flag},
      {"position_m", position_m},
      {"level", std::move(level)},
      {"sample_count", sample_count},
      {"inner/mode", std::move(inner_mode)},
      {"inner/offset_m", inner_offset_m},
      {"speed_frac", speed_frac},
  };
  spec.until = std::move(until);
  return spec;
}

inline DynamicActionSpec MakeRollerAction(
    std::string name, double velocity_rps, double feedforward_v = 0.0,
    std::optional<DynamicUntilSpec> until = std::nullopt,
    std::string source = "auto") {
  DynamicActionSpec spec;
  spec.name = std::move(name);
  spec.subsystem = "roller";
  spec.source = std::move(source);
  spec.defaults = {{"feedforward_v", feedforward_v}};
  spec.target = {{"velocity_rps", velocity_rps}};
  spec.until = std::move(until);
  return spec;
}

}  // namespace talos::dynamic_action_test_support

#endif  // TALOS_DEVICES_DYNAMIC_ACTION_TEST_SUPPORT_H_
