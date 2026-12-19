// Config metadata discovery, tuning/registry state tracking, and introspection
// registration for DisabledWritesManager.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <map>
#include <optional>
#include <set>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "studio/bridge/disabled_writes.h"
#include "studio/bridge/disabled_writes_internal.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/node/handles.h"
#include "toml.hpp"

namespace studio {
namespace {

constexpr std::uint32_t kObserverOptionalFlags =
    talos::introspect::naming::kSourceFlagObserver |
    talos::introspect::naming::kSourceFlagOptional;
constexpr std::uint32_t kOptionalSenderFlags =
    talos::introspect::naming::kSourceFlagOptional;

std::string_view TuningStatusName(::tuning::TuningStatus status) {
  switch (status) {
    case ::tuning::TuningStatus::OK:
      return "OK";
    case ::tuning::TuningStatus::REFUSED_ENABLED:
      return "REFUSED_ENABLED";
    case ::tuning::TuningStatus::REFUSED_IDENTITY:
      return "REFUSED_IDENTITY";
    case ::tuning::TuningStatus::UNKNOWN_MOTOR:
      return "UNKNOWN_MOTOR";
    case ::tuning::TuningStatus::INVALID_VALUE:
      return "INVALID_VALUE";
    case ::tuning::TuningStatus::BACKEND_FAILED:
      return "BACKEND_FAILED";
    case ::tuning::TuningStatus::BUSY_CONFIGURING:
      return "BUSY_CONFIGURING";
  }
  return "BACKEND_FAILED";
}

bool IsStaticMechanismParamKey(std::string_view key,
                               const std::set<std::string>& subsystem_motors) {
  const std::size_t dot = key.find('.');
  if (dot == std::string_view::npos) return false;
  const std::string table{key.substr(0, dot)};
  if (!subsystem_motors.contains(table)) return false;
  const std::string_view field = key.substr(dot + 1);
  // Mechanism fields that enforce construction-time safety, homing, kinematic,
  // or integer timing invariants and are never wired to TunableDouble.
  static constexpr std::string_view kStaticFields[] = {
      "at_goal_debounce_us",
      "min_rot",
      "max_rot",
      "units_per_rot",
      "wrap_rot",
      "gravity_v",
      "gravity_zero_rot",
      "slot",
      "homing_v",
      "home_rot",
      "homing_timeout_us",
      "homing_stall_rps",
      "homing_stall_us",
      "home_samples",
      "home_margin_rot",
      "homing_stall_current_a",
      "homing_min_push_us",
      "homing_min_travel_rot",
      "absolute_rot_per_sensor_rot",
      "absolute_offset_rot",
      "absolute_margin_rot",
      "stall_velocity_rps",
      "stall_current_a",
      "stall_time_us",
      "move_timeout_us",
      "at_speed_entry_tick_count",
      "sensor_debounce_us",
      "eject_us",
      "feed_us",
  };
  return std::find(std::begin(kStaticFields), std::end(kStaticFields), field) !=
         std::end(kStaticFields);
}

void DiscoverNumericParams(const toml::table& tbl, const std::string& subsystem,
                           const std::string& prefix,
                           const std::set<std::string>& subsystem_motors,
                           std::vector<ParamTuningEntry>& out) {
  for (const auto& [k, v] : tbl) {
    const std::string_view key = k.str();
    if (prefix.empty()) {
      if (talos::config::IsFrameworkSubsystemKey(key) || key == "name" ||
          key == "action" || key == "routine" || key == "pose") {
        continue;
      }
    }
    const std::string path =
        prefix.empty() ? std::string{key} : (prefix + "." + std::string{key});
    if (IsForbiddenTuningParamKey(path)) continue;
    if (const auto* nested = v.as_table()) {
      DiscoverNumericParams(*nested, subsystem, path, subsystem_motors, out);
      continue;
    }
    if (!v.is_floating_point() && !v.is_integer()) continue;
    const std::optional<double> num = v.value<double>();
    if (!num || !std::isfinite(*num)) continue;
    out.push_back(ParamTuningEntry{
        .subsystem = subsystem,
        .key = path,
        .key_id = TuningParamKeyId(subsystem, path),
        .saved_value = *num,
        .requested_value = std::nullopt,
        .mechanism_static = IsStaticMechanismParamKey(path, subsystem_motors),
        .live_tunable = false,
    });
  }
}

template <class M>
talos::introspect::naming::SourceShape MakeSourceShape(
    talos::event::SourceKind kind, std::string_view topic, std::uint32_t flags,
    std::size_t alignment) {
  talos::introspect::naming::SourceShape shape{
      kind, std::string{topic}, static_cast<std::uint32_t>(sizeof(M)), flags};
  const talos::schema::Identity schema = talos::schema::Of<M>();
  shape.schema = schema.name;
  shape.schema_hash = schema.hash;
  shape.bfbs = schema.bfbs;
  shape.alignment = static_cast<std::uint32_t>(alignment);
  shape.slots = static_cast<std::uint32_t>(MAX_SLOTS);
  return shape;
}

template <class M>
talos::event::Registration MakeRegistration(std::uint16_t id,
                                            talos::event::SourceKind kind,
                                            std::string_view topic,
                                            std::size_t alignment) {
  talos::event::Registration reg;
  reg.id = id;
  reg.kind = kind;
  reg.name = std::string{topic};
  reg.message_bytes = static_cast<std::uint32_t>(sizeof(M));
  reg.alignment = static_cast<std::uint32_t>(alignment);
  reg.schema = talos::schema::Of<M>();
  return reg;
}

template <class M>
talos::introspect::SourceSnapshot MakeSelfSnapshot(
    std::uint16_t id, talos::event::SourceKind kind, std::string_view topic,
    std::uint32_t flags, std::size_t alignment, std::uint64_t events,
    std::uint64_t dropped, const std::optional<RTMSQueue>& queue) {
  talos::introspect::SourceSnapshot snap;
  snap.id = id;
  snap.kind = kind;
  snap.name = std::string{topic};
  snap.message_bytes = static_cast<std::uint32_t>(sizeof(M));
  snap.alignment = static_cast<std::uint32_t>(alignment);
  snap.flags = flags;
  snap.events = events;
  snap.dropped = dropped;
  snap.sequence = queue ? queue->writer_sequence() : 0;
  return snap;
}

}  // namespace

void DisabledWritesManager::LoadConfigMetadata(
    const talos::config::RobotConfig& robot) {
  if (const auto* auto_tbl = robot.GetSubsystemTable("autonomous")) {
    if (const auto* arr = (*auto_tbl)["routines"].as_array()) {
      const auto* routine_tables = (*auto_tbl)["routine"].as_table();
      for (const auto& elem : *arr) {
        const auto name = elem.value<std::string>();
        if (!name ||
            routines_.size() > disabled_writes_internal::kMaxRoutineIndex) {
          continue;
        }
        AutoRoutineEntry entry;
        entry.index = static_cast<int>(routines_.size());
        entry.name = *name;
        if (routine_tables != nullptr) {
          if (const auto* rtbl = (*routine_tables)[*name].as_table()) {
            const auto sx = (*rtbl)["start_x_m"].value<double>();
            const auto sy = (*rtbl)["start_y_m"].value<double>();
            const auto syaw = (*rtbl)["start_yaw_rad"].value<double>();
            if (sx && sy && syaw && std::isfinite(*sx) && std::isfinite(*sy) &&
                std::isfinite(*syaw)) {
              entry.start_pose = AutoStartPose{*sx, *sy, *syaw};
            }
          }
        }
        routines_.push_back(std::move(entry));
      }
      if (const auto def =
              (*auto_tbl)["default_routine"].value<std::string>()) {
        const std::string& def_name = *def;
        for (const auto& r : routines_) {
          if (r.name == def_name) {
            default_routine_index_ = r.index;
            break;
          }
        }
      }
      active_routine_index_ = default_routine_index_;
    }
  }

  std::map<std::uint16_t, std::string> motor_owner;
  for (const auto& [sub_name, devs] : robot.subsystems) {
    for (const std::uint16_t id : devs.motors) motor_owner[id] = sub_name;
  }
  for (const auto& motor : robot.hardware.motors) {
    const std::string sub =
        motor_owner.contains(motor.id) ? motor_owner[motor.id] : "";
    const std::string mname{motor.name.str()};
    MotorTuningSnapshot saved;
    saved.slots = motor.slots;
    saved.cruise_velocity_rps = motor.cruise_velocity_rps;
    saved.acceleration_rps2 = motor.acceleration_rps2;
    saved.jerk_rps3 = motor.jerk_rps3;
    saved.motion_magic_expo_kv = motor.motion_magic_expo_kv;
    saved.motion_magic_expo_ka = motor.motion_magic_expo_ka;
    motors_.push_back(MotorTuningEntry{
        .id = motor.id,
        .name = sub.empty() ? mname : (sub + "." + mname),
        .motor_name = mname,
        .subsystem = sub,
        .config = motor,
        .saved = saved,
    });
  }
  std::sort(motors_.begin(), motors_.end(),
            [](const MotorTuningEntry& a, const MotorTuningEntry& b) {
              return a.id < b.id;
            });

  std::map<std::string, std::set<std::string>> subsystem_motors;
  for (const auto& m : motors_) {
    if (!m.subsystem.empty() && !m.motor_name.empty()) {
      subsystem_motors[m.subsystem].insert(m.motor_name);
    }
  }
  static const std::set<std::string> kEmptyMotors;
  if (const auto* subs = robot.toml_data["subsystems"].as_table()) {
    for (const auto& [sub_key, sub_val] : *subs) {
      const auto* sub_tbl = sub_val.as_table();
      if (sub_tbl == nullptr) continue;
      const std::string sub_name{sub_key.str()};
      const auto it = subsystem_motors.find(sub_name);
      const auto& motors =
          it != subsystem_motors.end() ? it->second : kEmptyMotors;
      DiscoverNumericParams(*sub_tbl, sub_name, "", motors, params_);
    }
  }
  std::sort(params_.begin(), params_.end(),
            [](const ParamTuningEntry& a, const ParamTuningEntry& b) {
              if (a.subsystem != b.subsystem) return a.subsystem < b.subsystem;
              return a.key < b.key;
            });
}

std::vector<talos::introspect::naming::SourceShape>
DisabledWritesManager::DescribedSources() {
  using talos::event::SourceKind;
  return {
      MakeSourceShape<::autonomous::AutonomousSelect>(
          SourceKind::SENDER, ::autonomous::topics::kSelect,
          kOptionalSenderFlags, talos::kMessageAlignment),
      MakeSourceShape<::tuning::MotorTuningCommand>(
          SourceKind::SENDER, ::tuning::topics::kMotorCommand,
          kOptionalSenderFlags, alignof(::tuning::MotorTuningCommand)),
      MakeSourceShape<::tuning::ParamTuningCommand>(
          SourceKind::SENDER, ::tuning::topics::kParamCommand,
          kOptionalSenderFlags, talos::kMessageAlignment),
      MakeSourceShape<talos::hardware::Packet>(
          SourceKind::FETCHER, talos::hardware::kStateTopic,
          kObserverOptionalFlags, alignof(talos::hardware::Packet)),
      MakeSourceShape<talos::hardware::Packet>(
          SourceKind::FETCHER, talos::hardware::kDriverStationTopic,
          kObserverOptionalFlags, alignof(talos::hardware::Packet)),
      MakeSourceShape<::tuning::MotorTuningStatus>(
          SourceKind::FETCHER, ::tuning::topics::kMotorStatus,
          kObserverOptionalFlags, alignof(::tuning::MotorTuningStatus)),
      MakeSourceShape<::autonomous::AutonomousState>(
          SourceKind::FETCHER, ::autonomous::topics::kState,
          kObserverOptionalFlags, talos::kMessageAlignment),
  };
}

void DisabledWritesManager::AppendRegistration(
    talos::event::Manifest& manifest,
    std::vector<talos::introspect::EndpointAttribute>& attrs,
    std::uint16_t first_id) const {
  if (!writes_enabled_) return;
  using talos::event::SourceKind;
  manifest.push_back(MakeRegistration<::autonomous::AutonomousSelect>(
      first_id, SourceKind::SENDER, ::autonomous::topics::kSelect,
      talos::kMessageAlignment));
  manifest.push_back(MakeRegistration<::tuning::MotorTuningCommand>(
      static_cast<std::uint16_t>(first_id + 1), SourceKind::SENDER,
      ::tuning::topics::kMotorCommand, alignof(::tuning::MotorTuningCommand)));
  manifest.push_back(MakeRegistration<::tuning::ParamTuningCommand>(
      static_cast<std::uint16_t>(first_id + 2), SourceKind::SENDER,
      ::tuning::topics::kParamCommand, talos::kMessageAlignment));
  manifest.push_back(MakeRegistration<talos::hardware::Packet>(
      static_cast<std::uint16_t>(first_id + 3), SourceKind::FETCHER,
      talos::hardware::kStateTopic, alignof(talos::hardware::Packet)));
  manifest.push_back(MakeRegistration<talos::hardware::Packet>(
      static_cast<std::uint16_t>(first_id + 4), SourceKind::FETCHER,
      talos::hardware::kDriverStationTopic, alignof(talos::hardware::Packet)));
  manifest.push_back(MakeRegistration<::tuning::MotorTuningStatus>(
      static_cast<std::uint16_t>(first_id + 5), SourceKind::FETCHER,
      ::tuning::topics::kMotorStatus, alignof(::tuning::MotorTuningStatus)));
  manifest.push_back(MakeRegistration<::autonomous::AutonomousState>(
      static_cast<std::uint16_t>(first_id + 6), SourceKind::FETCHER,
      ::autonomous::topics::kState, talos::kMessageAlignment));

  attrs.push_back(
      {std::string{::autonomous::topics::kSelect}, kOptionalSenderFlags});
  attrs.push_back(
      {std::string{::tuning::topics::kMotorCommand}, kOptionalSenderFlags});
  attrs.push_back(
      {std::string{::tuning::topics::kParamCommand}, kOptionalSenderFlags});
  attrs.push_back(
      {std::string{talos::hardware::kStateTopic}, kObserverOptionalFlags});
  attrs.push_back({std::string{talos::hardware::kDriverStationTopic},
                   kObserverOptionalFlags});
  attrs.push_back(
      {std::string{::tuning::topics::kMotorStatus}, kObserverOptionalFlags});
  attrs.push_back(
      {std::string{::autonomous::topics::kState}, kObserverOptionalFlags});
}

void DisabledWritesManager::ReportRegistration(
    talos::introspect::NodeRegistration& registration,
    std::uint32_t first_id) const {
  if (!writes_enabled_) return;
  const auto set_writer = [&](std::uint32_t id, const WriterSlot& w) {
    registration.set_source(id, w.events, w.dropped,
                            w.queue ? w.queue->writer_sequence() : 0, 0, 0, 0);
  };
  const auto set_reader = [&](std::uint32_t id, const ObserverSlot& r) {
    registration.set_source(id, r.events, r.dropped,
                            r.queue ? r.queue->writer_sequence() : 0, 0, 0, 0);
  };
  set_writer(first_id, auto_select_pub_);
  set_writer(first_id + 1, motor_tuning_pub_);
  set_writer(first_id + 2, param_tuning_pub_);
  set_reader(first_id + 3, hw_state_sub_);
  set_reader(first_id + 4, ds_state_sub_);
  set_reader(first_id + 5, tuning_status_sub_);
  set_reader(first_id + 6, auto_state_sub_);
}

void DisabledWritesManager::AppendSelfSources(
    talos::introspect::NodeSnapshot& node, std::uint16_t first_id) const {
  if (!writes_enabled_) return;
  using talos::event::SourceKind;
  node.sources.push_back(MakeSelfSnapshot<::autonomous::AutonomousSelect>(
      first_id, SourceKind::SENDER, ::autonomous::topics::kSelect,
      kOptionalSenderFlags, talos::kMessageAlignment, auto_select_pub_.events,
      auto_select_pub_.dropped, auto_select_pub_.queue));
  node.sources.push_back(MakeSelfSnapshot<::tuning::MotorTuningCommand>(
      static_cast<std::uint16_t>(first_id + 1), SourceKind::SENDER,
      ::tuning::topics::kMotorCommand, kOptionalSenderFlags,
      alignof(::tuning::MotorTuningCommand), motor_tuning_pub_.events,
      motor_tuning_pub_.dropped, motor_tuning_pub_.queue));
  node.sources.push_back(MakeSelfSnapshot<::tuning::ParamTuningCommand>(
      static_cast<std::uint16_t>(first_id + 2), SourceKind::SENDER,
      ::tuning::topics::kParamCommand, kOptionalSenderFlags,
      talos::kMessageAlignment, param_tuning_pub_.events,
      param_tuning_pub_.dropped, param_tuning_pub_.queue));
  node.sources.push_back(MakeSelfSnapshot<talos::hardware::Packet>(
      static_cast<std::uint16_t>(first_id + 3), SourceKind::FETCHER,
      talos::hardware::kStateTopic, kObserverOptionalFlags,
      alignof(talos::hardware::Packet), hw_state_sub_.events,
      hw_state_sub_.dropped, hw_state_sub_.queue));
  node.sources.push_back(MakeSelfSnapshot<talos::hardware::Packet>(
      static_cast<std::uint16_t>(first_id + 4), SourceKind::FETCHER,
      talos::hardware::kDriverStationTopic, kObserverOptionalFlags,
      alignof(talos::hardware::Packet), ds_state_sub_.events,
      ds_state_sub_.dropped, ds_state_sub_.queue));
  node.sources.push_back(MakeSelfSnapshot<::tuning::MotorTuningStatus>(
      static_cast<std::uint16_t>(first_id + 5), SourceKind::FETCHER,
      ::tuning::topics::kMotorStatus, kObserverOptionalFlags,
      alignof(::tuning::MotorTuningStatus), tuning_status_sub_.events,
      tuning_status_sub_.dropped, tuning_status_sub_.queue));
  node.sources.push_back(MakeSelfSnapshot<::autonomous::AutonomousState>(
      static_cast<std::uint16_t>(first_id + 6), SourceKind::FETCHER,
      ::autonomous::topics::kState, kObserverOptionalFlags,
      talos::kMessageAlignment, auto_state_sub_.events, auto_state_sub_.dropped,
      auto_state_sub_.queue));
  node.declared_source_count = static_cast<std::uint32_t>(node.sources.size());
}

void DisabledWritesManager::ObserveTuningStatus(
    const ::tuning::MotorTuningStatus& status) {
  MotorTuningEntry* motor = FindMotor(status.motor_id());
  if (motor == nullptr) return;
  motor->last_status = std::string{TuningStatusName(status.status())};
  motor->last_request_id = status.request_id();
  if (status.status() != ::tuning::TuningStatus::OK) return;
  const std::uint8_t slot = status.slot_index();
  if (slot > disabled_writes_internal::kMaxMotorSlotIndex) return;
  if (!motor->actual) motor->actual = motor->saved;
  motor->actual->slots[slot] = talos::hardware::Gains{
      .p = status.kp_ratio(),
      .i = status.ki_ratio(),
      .d = status.kd_ratio(),
      .s = status.ks_ratio(),
      .v = status.kv_ratio(),
      .a = status.ka_ratio(),
      .g = status.kg_ratio(),
      .gravity_type = status.gravity_type() == ::tuning::GravityKind::ARM_COSINE
                          ? talos::hardware::GravityType::kArmCosine
                          : talos::hardware::GravityType::kElevatorStatic,
  };
  motor->actual->cruise_velocity_rps = status.cruise_velocity_rps();
  motor->actual->acceleration_rps2 = status.acceleration_rps2();
  motor->actual->jerk_rps3 = status.jerk_ratio();
  motor->actual->motion_magic_expo_kv = status.expo_kv_ratio();
  motor->actual->motion_magic_expo_ka = status.expo_ka_ratio();
}

void DisabledWritesManager::RefreshLiveTunability(std::int64_t now_ns) {
  registry_refresh_due_ = false;
  last_registry_sync_ns_ = now_ns;
  if (auto reader = talos::introspect::RegistryReader::open()) {
    const auto nodes = reader->nodes();
    ObserveRegistryNodes(nodes);
    return;
  }
  ObserveRegistryUnavailable(now_ns);
}

void DisabledWritesManager::ObserveRegistryUnavailable(std::int64_t now_ns) {
  registry_refresh_due_ = false;
  last_registry_sync_ns_ = now_ns;
  has_registry_observation_ = false;
  live_param_subsystems_.clear();
  param_topic_has_reader_ =
      (writes_enabled_ && open_rtms_ && !params_.empty())
          ? disabled_writes_internal::HasActiveRtmsReader(
                ShmObjectName(::tuning::topics::kParamCommand))
          : false;
  RecomputeParamLiveTunability();
}

void DisabledWritesManager::ObserveRegistryNodes(
    std::span<const talos::introspect::NodeSnapshot> nodes) {
  has_registry_observation_ = true;
  live_param_subsystems_.clear();
  for (const auto& node : nodes) {
    if (!node.alive) continue;
    for (const auto& src : node.sources) {
      if ((src.kind == talos::event::SourceKind::WATCHER ||
           src.kind == talos::event::SourceKind::FETCHER) &&
          src.name == ::tuning::topics::kParamCommand) {
        live_param_subsystems_.insert(node.name);
        break;
      }
    }
  }
  RecomputeParamLiveTunability();
}

void DisabledWritesManager::RecomputeParamLiveTunability() {
  for (auto& p : params_) {
    if (p.mechanism_static) {
      p.live_tunable = false;
    } else if (has_registry_observation_) {
      p.live_tunable = live_param_subsystems_.contains(p.subsystem);
    } else {
      p.live_tunable = param_topic_has_reader_;
    }
  }
}

MotorTuningEntry* DisabledWritesManager::FindMotor(std::uint16_t motor_id) {
  for (auto& m : motors_) {
    if (m.id == motor_id) return &m;
  }
  return nullptr;
}

const MotorTuningEntry* DisabledWritesManager::FindMotor(
    std::uint16_t motor_id) const {
  for (const auto& m : motors_) {
    if (m.id == motor_id) return &m;
  }
  return nullptr;
}

ParamTuningEntry* DisabledWritesManager::FindParam(std::string_view subsystem,
                                                   std::string_view key) {
  for (auto& p : params_) {
    if (p.subsystem == subsystem && p.key == key) return &p;
  }
  return nullptr;
}

const ParamTuningEntry* DisabledWritesManager::FindParam(
    std::string_view subsystem, std::string_view key) const {
  for (const auto& p : params_) {
    if (p.subsystem == subsystem && p.key == key) return &p;
  }
  return nullptr;
}

}  // namespace studio
