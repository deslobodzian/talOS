#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "talOS/driver_station/schedule.h"
#include "talOS/hardware/sim_physics.h"

namespace talos::simulation {

inline std::vector<std::string> Split(const std::string& text, char delimiter) {
  std::vector<std::string> parts;
  std::size_t start = 0;
  do {
    const auto end = text.find(delimiter, start);
    auto part = text.substr(start, end - start);
    if (part.empty()) throw std::invalid_argument("empty schedule field");
    parts.push_back(std::move(part));
    if (end == std::string::npos) break;
    start = end + 1;
  } while (true);
  return parts;
}

inline double Number(std::string_view text) {
  const std::optional<double> value =
      talos::driver_station::ParseFiniteDecimal(text);
  if (!value) {
    throw std::invalid_argument("schedule numbers must be finite");
  }
  return *value;
}

enum class FaultKind {
  kMotorDisconnect,
  kSensorDisconnect,
  kFreeze,
  kSupply,
  kReset,
  kBlackout,
  kForwardLimit,
  kReverseLimit
};

struct FaultEvent {
  double start_s;
  double end_s;
  FaultKind kind;
  std::string target;
  double volts{12};
  uint16_t id{};
  bool active{false};
  bool finished{false};
};

// External load on the chassis: a planar force through the robot's centre of
// mass and a yaw torque, in the field frame (origin at the field centre, +X
// toward blue).
struct PlanarWrench {
  double fx_n{0.0};
  double fy_n{0.0};
  double torque_nm{0.0};

  bool operator==(const PlanarWrench&) const = default;
};

// A push from another robot, held for start_s <= t < end_s.
struct PushEvent {
  double start_s{};
  double end_s{};
  PlanarWrench wrench;
};

// Above any force one FRC robot can put on another: two 68 kg robots pushing
// at a tire friction coefficient of 1.5 make about 2 kN. Larger is a typo.
inline constexpr double kMaxPushForceN = 3000.0;
inline constexpr double kMaxPushTorqueNm = 3000.0;

// Parses `start:end:fx_n:fy_n:torque_nm|...`. Pushes may overlap; they add.
inline std::vector<PushEvent> ParsePushes(const std::string& spec) {
  constexpr std::size_t kPushFields = 5;
  std::vector<PushEvent> pushes;
  for (const auto& entry : Split(spec, '|')) {
    const auto fields = Split(entry, ':');
    if (fields.size() != kPushFields) {
      throw std::invalid_argument("push needs start:end:fx_n:fy_n:torque_nm");
    }
    const PushEvent push{
        .start_s = Number(fields[0]),
        .end_s = Number(fields[1]),
        .wrench = {.fx_n = Number(fields[2]),
                   .fy_n = Number(fields[3]),
                   .torque_nm = Number(fields[4])},
    };
    if (push.start_s < 0 || push.end_s <= push.start_s) {
      throw std::invalid_argument("push needs 0 <= start < end");
    }
    if (std::hypot(push.wrench.fx_n, push.wrench.fy_n) > kMaxPushForceN ||
        std::abs(push.wrench.torque_nm) > kMaxPushTorqueNm) {
      throw std::invalid_argument("push must be at most 3000 N and 3000 Nm");
    }
    pushes.push_back(push);
  }
  return pushes;
}

// The sum of the pushes active at elapsed_s.
inline PlanarWrench PushAt(const std::vector<PushEvent>& pushes,
                           double elapsed_s) {
  PlanarWrench total;
  for (const PushEvent& push : pushes) {
    if (elapsed_s < push.start_s || elapsed_s >= push.end_s) continue;
    total.fx_n += push.wrench.fx_n;
    total.fy_n += push.wrench.fy_n;
    total.torque_nm += push.wrench.torque_nm;
  }
  return total;
}

inline std::vector<FaultEvent> ParseFaults(const std::string& spec) {
  std::vector<FaultEvent> events;
  for (const auto& entry : Split(spec, '|')) {
    const auto fields = Split(entry, ':');
    if (fields.size() != 4 && fields.size() != 5) {
      throw std::invalid_argument("fault needs start:end:kind:target[:volts]");
    }
    FaultEvent event{Number(fields[0]), Number(fields[1]), FaultKind::kReset,
                     fields[3]};
    if (event.start_s < 0 || event.end_s <= event.start_s) {
      throw std::invalid_argument("fault needs 0 <= start < end");
    }
    const auto& kind = fields[2];
    if (kind == "motor_disconnect") {
      event.kind = FaultKind::kMotorDisconnect;
    } else if (kind == "sensor_disconnect") {
      event.kind = FaultKind::kSensorDisconnect;
    } else if (kind == "freeze") {
      event.kind = FaultKind::kFreeze;
    } else if (kind == "supply_voltage") {
      event.kind = FaultKind::kSupply;
    } else if (kind == "reset") {
      event.kind = FaultKind::kReset;
    } else if (kind == "udp_blackout") {
      event.kind = FaultKind::kBlackout;
    } else if (kind == "forward_limit") {
      event.kind = FaultKind::kForwardLimit;
    } else if (kind == "reverse_limit") {
      event.kind = FaultKind::kReverseLimit;
    } else {
      throw std::invalid_argument("unknown fault: " + kind);
    }
    if (event.kind == FaultKind::kSupply) {
      if (fields.size() != 5 || event.target != "all") {
        throw std::invalid_argument(
            "supply_voltage needs target all and volts");
      }
      event.volts = Number(fields[4]);
      if (event.volts < 0 || event.volts > 16) {
        throw std::invalid_argument("supply voltage must be in [0,16]");
      }
    } else if (fields.size() != 4) {
      throw std::invalid_argument("only supply_voltage accepts volts");
    }
    if (event.kind == FaultKind::kBlackout && event.target != "bridge") {
      throw std::invalid_argument("udp_blackout target must be bridge");
    }
    for (const auto& previous : events) {
      if (event.kind == previous.kind && event.target == previous.target &&
          event.start_s < previous.end_s && previous.start_s < event.end_s) {
        throw std::invalid_argument("overlapping faults for the same target");
      }
    }
    events.push_back(event);
  }
  // Apply an ending interval's restoration before an adjacent interval's
  // activation, regardless of the order supplied on the command line.
  std::sort(events.begin(), events.end(),
            [](const auto& a, const auto& b) { return a.start_s < b.start_s; });
  return events;
}

inline void ResolveFaults(std::vector<FaultEvent>& events,
                          const talos::hardware::Config& config) {
  for (auto& event : events) {
    if (event.kind == FaultKind::kSupply ||
        event.kind == FaultKind::kBlackout) {
      continue;
    }
    bool found = false;
    if (event.kind != FaultKind::kSensorDisconnect) {
      for (const auto& motor : config.motors) {
        if (motor.name == event.target) {
          if (found) {
            throw std::invalid_argument("ambiguous fault device: " +
                                        event.target);
          }
          event.id = motor.id;
          found = true;
        }
      }
    }
    if (event.kind == FaultKind::kSensorDisconnect ||
        event.kind == FaultKind::kReset) {
      for (const auto& sensor : config.sensors) {
        if (sensor.name == event.target) {
          if (found) {
            throw std::invalid_argument("ambiguous fault device: " +
                                        event.target);
          }
          event.id = sensor.id;
          found = true;
        }
      }
    }
    if (!found) {
      throw std::invalid_argument("unknown fault device: " + event.target);
    }
  }
}

// A gateway joining its schedule partway (its start already past) treats the
// intervals that ended before it joined as history: none of them acts, so a
// past `reset` is not a spurious device reset. Call once, when it joins.
inline void SkipPastFaults(std::vector<FaultEvent>& events, double elapsed_s) {
  if (!std::isfinite(elapsed_s)) {
    throw std::invalid_argument("schedule elapsed time must be finite");
  }
  for (auto& event : events) {
    if (event.end_s <= elapsed_s) event.finished = true;
  }
}

// The schedule start a harness writes for --schedule-start-file: a node-clock
// time in decimal nanoseconds, optionally followed by one newline.
inline int64_t ParseScheduleStart(std::string text) {
  if (text.ends_with('\n')) text.pop_back();
  const bool digits = !text.empty() && text.size() <= 18 &&
                      std::all_of(text.begin(), text.end(),
                                  [](char c) { return c >= '0' && c <= '9'; });
  if (!digits) {
    throw std::invalid_argument(
        "schedule start must be a non-negative integer nanosecond time, got '" +
        text + "'");
  }
  return std::stoll(text);
}

inline bool ApplyFaults(std::vector<FaultEvent>& events, double elapsed_s,
                        talos::hardware::sim::PhysicsSimBackend& backend) {
  if (!std::isfinite(elapsed_s)) {
    throw std::invalid_argument("schedule elapsed time must be finite");
  }
  bool blackout = false;
  for (auto& event : events) {
    if (event.finished || elapsed_s < event.start_s) continue;
    // An interval no tick fell inside (shorter than a tick, or spanned by a
    // host stall) acts on the first tick at or after its start and ends on
    // the next, so no scheduled fault is skipped.
    const bool active = elapsed_s < event.end_s || !event.active;
    // Reset is an edge, not a reset every tick. Other hooks are reapplied so
    // a device restore cannot silently erase a still-scheduled fault.
    if (event.kind == FaultKind::kReset) {
      if (!event.active) backend.SimulateDeviceReset(event.id);
    } else if (event.kind == FaultKind::kMotorDisconnect) {
      backend.SetMotorConnected(event.id, !active);
    } else if (event.kind == FaultKind::kSensorDisconnect) {
      backend.SetSensorConnected(event.id, !active);
    } else if (event.kind == FaultKind::kFreeze) {
      if (active) {
        backend.FreezeFeedback(event.id);
      } else {
        backend.UnfreezeFeedback(event.id);
      }
    } else if (event.kind == FaultKind::kSupply) {
      if (active) {
        backend.SetSupplyVoltage(event.volts);
      } else {
        backend.ClearSupplyVoltageOverride();
      }
    } else if (event.kind == FaultKind::kForwardLimit) {
      backend.SetForwardLimitPressed(event.id, active);
    } else if (event.kind == FaultKind::kReverseLimit) {
      backend.SetReverseLimitPressed(event.id, active);
    } else {
      blackout |= active;
    }
    event.active = active;
    event.finished = !active;
  }
  return blackout;
}

}  // namespace talos::simulation
