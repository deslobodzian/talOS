#include "studio/bridge/disabled_writes.h"

#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <ctime>
#include <exception>
#include <filesystem>
#include <iostream>
#include <map>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

#include "studio/http/path_confinement.h"
#include "studio/http/scoped_fd.h"
#include "talOS/configuration/config_parser.h"
#include "toml.hpp"

namespace studio {
namespace {

namespace fs = std::filesystem;

constexpr std::int64_t kNsPerUs = 1'000;
constexpr std::int64_t kNsPerSecond = 1'000'000'000;
constexpr std::int64_t kRegistrySyncIntervalNs = 200'000'000;
constexpr std::uint64_t kReaderStateMask = 0x3ull;
constexpr std::uint64_t kFnv1aOffsetBasis = 0xcbf29ce484222325ull;
constexpr std::uint64_t kFnv1aPrime = 0x100000001b3ull;
constexpr std::size_t kMaxMotorSlotIndex = 2;
constexpr int kMaxObserverReadsPerPass = 64;
constexpr int kMaxLatestReadAttempts = 4;
constexpr int kMaxWakeArmAttempts = 3;
constexpr std::size_t kMaxRoutineIndex = 255;

constexpr std::uint32_t kObserverOptionalFlags =
    talos::introspect::naming::kSourceFlagObserver |
    talos::introspect::naming::kSourceFlagOptional;
constexpr std::uint32_t kOptionalSenderFlags =
    talos::introspect::naming::kSourceFlagOptional;

int OpenShmRo(const std::string& segment) {
  int fd = -1;
  do {
    fd = ::shm_open(segment.c_str(), O_RDONLY, 0);
  } while (fd < 0 && errno == EINTR);
  return fd;
}

template <class Fn>
void WithMappedRtmsHeader(const std::string& segment, Fn&& fn) {
  const studio::http::ScopedFd opened{OpenShmRo(segment)};
  if (!opened.valid()) return;
  struct stat status {};
  if (::fstat(opened.get(), &status) != 0 ||
      status.st_size < static_cast<off_t>(sizeof(RTMSHeader))) {
    return;
  }
  void* mapped = ::mmap(nullptr, sizeof(RTMSHeader), PROT_READ, MAP_SHARED,
                        opened.get(), 0);
  if (mapped == MAP_FAILED) return;
  const auto* header = static_cast<const RTMSHeader*>(mapped);
  if (header->magic.load(std::memory_order_acquire) == kRtmsMagic) fn(*header);
  ::munmap(mapped, sizeof(RTMSHeader));
}

std::optional<std::uint64_t> ProbeSegmentId(const std::string& segment) {
  std::optional<std::uint64_t> id;
  WithMappedRtmsHeader(segment,
                       [&](const RTMSHeader& h) { id = h.segment_id; });
  return id;
}

bool HasActiveRtmsReader(const std::string& segment) {
  bool active = false;
  WithMappedRtmsHeader(segment, [&](const RTMSHeader& h) {
    const auto active_bits = static_cast<std::uint64_t>(ReaderState::ACTIVE);
    for (const auto& reader : h.readers) {
      if ((reader.state.load(std::memory_order_acquire) & kReaderStateMask) ==
          active_bits) {
        active = true;
        return;
      }
    }
  });
  return active;
}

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
    talos::event::SourceKind kind, std::string_view topic,
    std::uint32_t flags) {
  talos::introspect::naming::SourceShape shape{
      kind, std::string{topic}, static_cast<std::uint32_t>(sizeof(M)), flags};
  const talos::schema::Identity schema = talos::schema::Of<M>();
  shape.schema = schema.name;
  shape.schema_hash = schema.hash;
  shape.bfbs = schema.bfbs;
  shape.alignment = static_cast<std::uint32_t>(alignof(M));
  shape.slots = static_cast<std::uint32_t>(MAX_SLOTS);
  return shape;
}

template <class M>
talos::event::Registration MakeRegistration(std::uint16_t id,
                                            talos::event::SourceKind kind,
                                            std::string_view topic) {
  talos::event::Registration reg;
  reg.id = id;
  reg.kind = kind;
  reg.name = std::string{topic};
  reg.message_bytes = static_cast<std::uint32_t>(sizeof(M));
  reg.alignment = static_cast<std::uint32_t>(alignof(M));
  reg.schema = talos::schema::Of<M>();
  return reg;
}

template <class M>
talos::introspect::SourceSnapshot MakeSelfSnapshot(
    std::uint16_t id, talos::event::SourceKind kind, std::string_view topic,
    std::uint32_t flags, std::uint64_t events, std::uint64_t dropped,
    const std::optional<RTMSQueue>& queue) {
  talos::introspect::SourceSnapshot snap;
  snap.id = id;
  snap.kind = kind;
  snap.name = std::string{topic};
  snap.message_bytes = static_cast<std::uint32_t>(sizeof(M));
  snap.alignment = static_cast<std::uint32_t>(alignof(M));
  snap.flags = flags;
  snap.events = events;
  snap.dropped = dropped;
  snap.sequence = queue ? queue->writer_sequence() : 0;
  return snap;
}

}  // namespace

std::int64_t RtmsMonotonicNowNs() noexcept {
  struct timespec now {};
#if defined(__APPLE__)
  ::clock_gettime(CLOCK_MONOTONIC_RAW, &now);
#else
  ::clock_gettime(CLOCK_MONOTONIC, &now);
#endif
  return static_cast<std::int64_t>(now.tv_sec) * kNsPerSecond + now.tv_nsec;
}

std::uint64_t TuningParamKeyId(std::string_view subsystem,
                               std::string_view key) noexcept {
  std::uint64_t hash = kFnv1aOffsetBasis;
  const auto feed = [&hash](std::string_view text) {
    for (const unsigned char ch : text) {
      hash ^= ch;
      hash *= kFnv1aPrime;
    }
  };
  feed(subsystem);
  feed(".");
  feed(key);
  return hash;
}

DisabledGateTracker::DisabledGateTracker(bool writes_enabled,
                                         std::uint32_t command_timeout_us) {
  Configure(writes_enabled, command_timeout_us);
}

void DisabledGateTracker::Configure(bool writes_enabled,
                                    std::uint32_t command_timeout_us) {
  writes_enabled_ = writes_enabled;
  const std::uint32_t effective_us =
      command_timeout_us > 0 ? command_timeout_us : kDefaultCommandTimeoutUs;
  timeout_ns_ = static_cast<std::int64_t>(effective_us) * kNsPerUs;
}

void DisabledGateTracker::ResetObservations() noexcept {
  ResetHardware();
  ResetDriverStation();
}

void DisabledGateTracker::ResetHardware() noexcept {
  has_hw_ = false;
  hw_configured_ = false;
  hw_enabled_ = false;
  last_hw_ns_ = 0;
}

void DisabledGateTracker::ResetDriverStation() noexcept {
  has_ds_ = false;
  ds_connected_ = false;
  ds_enabled_ = false;
  last_ds_ns_ = 0;
}

void DisabledGateTracker::ObserveHardwareState(
    const talos::hardware::State& state, std::int64_t receipt_ns) noexcept {
  has_hw_ = true;
  hw_configured_ = (state.flags & talos::hardware::kConfigured) != 0;
  hw_enabled_ = (state.flags & talos::hardware::kEnabled) != 0;
  last_hw_ns_ = receipt_ns;
}

void DisabledGateTracker::ObserveDriverStation(
    const talos::driver_station::DriverStationData& ds,
    std::int64_t receipt_ns) noexcept {
  has_ds_ = true;
  ds_connected_ = (ds.fms.flags & talos::driver_station::kDsAttached) != 0;
  ds_enabled_ = talos::driver_station::GatewayEnabled(ds.fms.flags) ||
                ((ds.fms.flags & talos::driver_station::kEnabled) != 0);
  last_ds_ns_ = receipt_ns;
}

DisabledGate DisabledGateTracker::Evaluate(std::int64_t now_ns) const {
  DisabledGate out;
  out.hw_fresh =
      has_hw_ && now_ns >= last_hw_ns_ && (now_ns - last_hw_ns_) < timeout_ns_;
  out.ds_fresh =
      has_ds_ && now_ns >= last_ds_ns_ && (now_ns - last_ds_ns_) < timeout_ns_;
  out.hw_enabled = out.hw_fresh && hw_enabled_;
  out.ds_connected = out.ds_fresh && ds_connected_;
  out.ds_enabled = out.ds_fresh && ds_enabled_;

  if (!writes_enabled_) {
    out.allowed = false;
    out.reason = "writes disabled";
    return out;
  }
  if (!out.hw_fresh) {
    out.allowed = false;
    out.reason = "hw state stale";
    return out;
  }
  if (!out.ds_fresh) {
    out.allowed = false;
    out.reason = "ds state stale";
    return out;
  }
  if (!hw_configured_) {
    out.allowed = false;
    out.reason = "hw not configured";
    return out;
  }
  if (!out.ds_connected) {
    out.allowed = false;
    out.reason = "ds disconnected";
    return out;
  }
  if (out.hw_enabled || out.ds_enabled) {
    out.allowed = false;
    out.reason = "robot enabled";
    return out;
  }
  out.allowed = true;
  out.reason.clear();
  return out;
}

void DisabledWritesManager::ObserverSlot::Detach() noexcept {
  if (!queue) return;
  queue->release_reader(reader);
  queue.reset();
}

bool DisabledWritesManager::ObserverSlot::Check(
    const std::optional<talos::WakeReceiver>& wake, bool register_wake) {
  const auto id = ProbeSegmentId(segment);
  if (!id || (queue && *id == segment_id)) return false;
  try {
    RTMSQueue next(topic, message_bytes, alignment, schema, MAX_SLOTS,
                   {OverflowPolicy::OVERWRITE_OLDEST, read_mode});
    if (ProbeSegmentId(segment) != id) return false;
    const auto claimed = next.register_reader();
    if (!claimed) throw std::runtime_error("RTMS reader slots exhausted");
    Detach();
    queue.emplace(std::move(next));
    reader = *claimed;
    if (register_wake && wake) queue->set_reader_wake(reader, wake->id());
    segment_id = *id;
    attach_error.clear();
    return true;
  } catch (const std::exception& e) {
    if (attach_error != e.what()) {
      attach_error = e.what();
      std::cerr << "cannot attach to " << topic << " (" << e.what()
                << "); retrying\n";
    }
    return false;
  }
}

DisabledWritesManager::~DisabledWritesManager() { Detach(); }

void DisabledWritesManager::Detach() noexcept {
  hw_state_sub_.Detach();
  ds_state_sub_.Detach();
  tuning_status_sub_.Detach();
  auto_state_sub_.Detach();
  auto_select_pub_.queue.reset();
  motor_tuning_pub_.queue.reset();
  param_tuning_pub_.queue.reset();
}

void DisabledWritesManager::Configure(
    const DisabledWritesOptions& options,
    const talos::config::RobotConfig* robot_config) {
  Detach();
  writes_enabled_ = options.writes_enabled;
  open_rtms_ = options.open_rtms;
  config_path_ = options.config_path;
  write_root_.clear();
  save_toml_supported_ = false;
  config_sha256_.clear();
  routines_.clear();
  default_routine_index_ = 0;
  active_routine_index_ = 0;
  has_auto_state_ = false;
  last_auto_state_ns_ = 0;
  auto_phase_ = "UNKNOWN";
  requested_routine_index_.reset();
  last_auto_request_id_ = 0;
  motors_.clear();
  params_.clear();
  last_registry_sync_ns_ = 0;
  registry_refresh_due_ = true;
  has_registry_observation_ = false;
  param_topic_has_reader_ = false;
  live_param_subsystems_.clear();
  command_timeout_us_ = robot_config != nullptr
                            ? robot_config->hardware.command_timeout_us
                            : kDefaultCommandTimeoutUs;
  gate_.Configure(writes_enabled_, command_timeout_us_);
  gate_.ResetObservations();

  if (robot_config != nullptr) LoadConfigMetadata(*robot_config);
  if (!config_path_.empty()) config_sha256_ = ComputeConfigSha256(config_path_);
  if (writes_enabled_ && !options.config_write_root.empty() &&
      !config_path_.empty()) {
    std::error_code ec;
    const fs::path root{options.config_write_root};
    if (fs::is_directory(root, ec) && !ec) {
      const auto confined = studio::http::ConfinePathUnderDir(
          root, fs::path{config_path_},
          {.require_existing_regular_file = true});
      if (confined) {
        write_root_ = root;
        save_toml_supported_ = true;
      }
    }
  }

  if (!writes_enabled_ || !open_rtms_) return;

  hw_state_sub_ = ObserverSlot{
      .topic = talos::hardware::kStateTopic,
      .segment = ShmObjectName(talos::hardware::kStateTopic),
      .message_bytes = sizeof(talos::hardware::Packet),
      .alignment = alignof(talos::hardware::Packet),
      .schema = talos::schema::Of<talos::hardware::Packet>(),
      .read_mode = ReadMode::LATEST,
      .frame = std::vector<std::byte>(sizeof(talos::hardware::Packet)),
  };
  ds_state_sub_ = ObserverSlot{
      .topic = talos::hardware::kDriverStationTopic,
      .segment = ShmObjectName(talos::hardware::kDriverStationTopic),
      .message_bytes = sizeof(talos::hardware::Packet),
      .alignment = alignof(talos::hardware::Packet),
      .schema = talos::schema::Of<talos::hardware::Packet>(),
      .read_mode = ReadMode::LATEST,
      .frame = std::vector<std::byte>(sizeof(talos::hardware::Packet)),
  };
  tuning_status_sub_ = ObserverSlot{
      .topic = std::string{::tuning::topics::kMotorStatus},
      .segment = ShmObjectName(::tuning::topics::kMotorStatus),
      .message_bytes = sizeof(::tuning::MotorTuningStatus),
      .alignment = alignof(::tuning::MotorTuningStatus),
      .schema = talos::schema::Of<::tuning::MotorTuningStatus>(),
      .read_mode = ReadMode::SEQUENCE,
      .frame = std::vector<std::byte>(sizeof(::tuning::MotorTuningStatus)),
  };
  auto_state_sub_ = ObserverSlot{
      .topic = std::string{::autonomous::topics::kState},
      .segment = ShmObjectName(::autonomous::topics::kState),
      .message_bytes = sizeof(::autonomous::AutonomousState),
      .alignment = alignof(::autonomous::AutonomousState),
      .schema = talos::schema::Of<::autonomous::AutonomousState>(),
      .read_mode = ReadMode::LATEST,
      .frame = std::vector<std::byte>(sizeof(::autonomous::AutonomousState)),
  };
  OpenWriters();
}

void DisabledWritesManager::OpenWriters() {
  const RTMSOptions pub_opts{
      .overflow_policy = OverflowPolicy::OVERWRITE_OLDEST,
      .read_mode = ReadMode::SEQUENCE,
      .publisher = true,
      .session_owner = false,
  };
  auto_select_pub_.topic = std::string{::autonomous::topics::kSelect};
  auto_select_pub_.queue.emplace(
      auto_select_pub_.topic, sizeof(::autonomous::AutonomousSelect),
      alignof(::autonomous::AutonomousSelect),
      talos::schema::Of<::autonomous::AutonomousSelect>(), MAX_SLOTS, pub_opts);

  motor_tuning_pub_.topic = std::string{::tuning::topics::kMotorCommand};
  motor_tuning_pub_.queue.emplace(
      motor_tuning_pub_.topic, sizeof(::tuning::MotorTuningCommand),
      alignof(::tuning::MotorTuningCommand),
      talos::schema::Of<::tuning::MotorTuningCommand>(), MAX_SLOTS, pub_opts);

  param_tuning_pub_.topic = std::string{::tuning::topics::kParamCommand};
  param_tuning_pub_.queue.emplace(
      param_tuning_pub_.topic, sizeof(::tuning::ParamTuningCommand),
      alignof(::tuning::ParamTuningCommand),
      talos::schema::Of<::tuning::ParamTuningCommand>(), MAX_SLOTS, pub_opts);
}

void DisabledWritesManager::LoadConfigMetadata(
    const talos::config::RobotConfig& robot) {
  if (const auto* auto_tbl = robot.GetSubsystemTable("autonomous")) {
    if (const auto* arr = (*auto_tbl)["routines"].as_array()) {
      const auto* routine_tables = (*auto_tbl)["routine"].as_table();
      for (const auto& elem : *arr) {
        const auto name = elem.value<std::string>();
        if (!name || routines_.size() > kMaxRoutineIndex) continue;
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

void DisabledWritesManager::CheckSegments(
    const std::optional<talos::WakeReceiver>& wake) {
  if (!writes_enabled_ || !open_rtms_) return;
  if (hw_state_sub_.Check(wake, /*register_wake=*/false)) {
    gate_.ResetHardware();
  }
  if (ds_state_sub_.Check(wake, /*register_wake=*/false)) {
    gate_.ResetDriverStation();
  }
  static_cast<void>(tuning_status_sub_.Check(wake, /*register_wake=*/true));
  static_cast<void>(auto_state_sub_.Check(wake, /*register_wake=*/true));
  registry_refresh_due_ = true;
}

void DisabledWritesManager::Poll(std::int64_t now_ns) {
  if (!writes_enabled_ || !open_rtms_) return;
  if (registry_refresh_due_ || last_registry_sync_ns_ == 0 ||
      now_ns < last_registry_sync_ns_ ||
      (now_ns - last_registry_sync_ns_) >= kRegistrySyncIntervalNs) {
    RefreshLiveTunability(now_ns);
  }
  if (!hw_state_sub_.queue &&
      hw_state_sub_.Check(std::nullopt, /*register_wake=*/false)) {
    gate_.ResetHardware();
  }
  if (!ds_state_sub_.queue &&
      ds_state_sub_.Check(std::nullopt, /*register_wake=*/false)) {
    gate_.ResetDriverStation();
  }
  if (!tuning_status_sub_.queue) {
    static_cast<void>(
        tuning_status_sub_.Check(std::nullopt, /*register_wake=*/false));
  }
  if (!auto_state_sub_.queue) {
    static_cast<void>(
        auto_state_sub_.Check(std::nullopt, /*register_wake=*/false));
  }

  const auto poll_latest = [&](ObserverSlot& slot, auto&& on_frame) {
    if (!slot.queue) return;
    for (int attempt = 0; attempt < kMaxLatestReadAttempts; ++attempt) {
      MessageInfo info{};
      const auto res = slot.queue->read_next(slot.reader, slot.frame, info);
      if (res == ReadResult::TORN) {
        ++slot.dropped;
        continue;
      }
      if (res != ReadResult::OK) break;
      const std::int64_t stamp = info.publish_time_ns > 0
                                     ? std::min(info.publish_time_ns, now_ns)
                                     : now_ns;
      if (on_frame(slot.frame, stamp)) {
        ++slot.events;
      } else {
        ++slot.dropped;
      }
      break;
    }
  };

  poll_latest(hw_state_sub_,
              [&](const std::vector<std::byte>& frame, std::int64_t stamp) {
                talos::hardware::Packet pkt{};
                std::memcpy(&pkt, frame.data(), sizeof(pkt));
                talos::hardware::State decoded{};
                if (!talos::hardware::Decode(pkt.bytes(), decoded))
                  return false;
                gate_.ObserveHardwareState(decoded, stamp);
                return true;
              });

  poll_latest(ds_state_sub_,
              [&](const std::vector<std::byte>& frame, std::int64_t stamp) {
                talos::hardware::Packet pkt{};
                std::memcpy(&pkt, frame.data(), sizeof(pkt));
                talos::driver_station::DriverStationData decoded{};
                if (!talos::driver_station::Decode(pkt.bytes(), decoded))
                  return false;
                gate_.ObserveDriverStation(decoded, stamp);
                return true;
              });

  if (tuning_status_sub_.queue) {
    for (int n = 0; n < kMaxObserverReadsPerPass; ++n) {
      MessageInfo info{};
      const auto res = tuning_status_sub_.queue->read_next(
          tuning_status_sub_.reader, tuning_status_sub_.frame, info);
      if (res == ReadResult::TORN) {
        ++tuning_status_sub_.dropped;
        continue;
      }
      if (res != ReadResult::OK) break;
      tuning_status_sub_.dropped += info.dropped;
      ::tuning::MotorTuningStatus msg{};
      std::memcpy(&msg, tuning_status_sub_.frame.data(), sizeof(msg));
      ObserveTuningStatus(msg);
      ++tuning_status_sub_.events;
    }
  }

  poll_latest(auto_state_sub_,
              [&](const std::vector<std::byte>& frame, std::int64_t stamp) {
                ::autonomous::AutonomousState msg{};
                std::memcpy(&msg, frame.data(), sizeof(msg));
                ObserveAutonomousState(msg, stamp);
                return true;
              });
}

void DisabledWritesManager::ArmWakes(
    const std::optional<talos::WakeReceiver>& wake, bool& backlog) {
  if (!writes_enabled_ || !open_rtms_ || !wake) return;
  const auto arm_one = [&](ObserverSlot& slot) {
    if (!slot.queue) return;
    for (int attempt = 0;; ++attempt) {
      if (slot.queue->arm_wake(slot.reader)) break;
      if (attempt + 1 >= kMaxWakeArmAttempts) {
        backlog = true;
        break;
      }
      Poll(RtmsMonotonicNowNs());
    }
  };
  arm_one(tuning_status_sub_);
  arm_one(auto_state_sub_);
}

std::vector<talos::introspect::naming::SourceShape>
DisabledWritesManager::DescribedSources() {
  using talos::event::SourceKind;
  return {
      MakeSourceShape<::autonomous::AutonomousSelect>(
          SourceKind::SENDER, ::autonomous::topics::kSelect,
          kOptionalSenderFlags),
      MakeSourceShape<::tuning::MotorTuningCommand>(
          SourceKind::SENDER, ::tuning::topics::kMotorCommand,
          kOptionalSenderFlags),
      MakeSourceShape<::tuning::ParamTuningCommand>(
          SourceKind::SENDER, ::tuning::topics::kParamCommand,
          kOptionalSenderFlags),
      MakeSourceShape<talos::hardware::Packet>(SourceKind::FETCHER,
                                               talos::hardware::kStateTopic,
                                               kObserverOptionalFlags),
      MakeSourceShape<talos::hardware::Packet>(
          SourceKind::FETCHER, talos::hardware::kDriverStationTopic,
          kObserverOptionalFlags),
      MakeSourceShape<::tuning::MotorTuningStatus>(
          SourceKind::FETCHER, ::tuning::topics::kMotorStatus,
          kObserverOptionalFlags),
      MakeSourceShape<::autonomous::AutonomousState>(
          SourceKind::FETCHER, ::autonomous::topics::kState,
          kObserverOptionalFlags),
  };
}

void DisabledWritesManager::AppendRegistration(
    talos::event::Manifest& manifest,
    std::vector<talos::introspect::EndpointAttribute>& attrs,
    std::uint16_t first_id) const {
  if (!writes_enabled_) return;
  using talos::event::SourceKind;
  manifest.push_back(MakeRegistration<::autonomous::AutonomousSelect>(
      first_id, SourceKind::SENDER, ::autonomous::topics::kSelect));
  manifest.push_back(MakeRegistration<::tuning::MotorTuningCommand>(
      static_cast<std::uint16_t>(first_id + 1), SourceKind::SENDER,
      ::tuning::topics::kMotorCommand));
  manifest.push_back(MakeRegistration<::tuning::ParamTuningCommand>(
      static_cast<std::uint16_t>(first_id + 2), SourceKind::SENDER,
      ::tuning::topics::kParamCommand));
  manifest.push_back(MakeRegistration<talos::hardware::Packet>(
      static_cast<std::uint16_t>(first_id + 3), SourceKind::FETCHER,
      talos::hardware::kStateTopic));
  manifest.push_back(MakeRegistration<talos::hardware::Packet>(
      static_cast<std::uint16_t>(first_id + 4), SourceKind::FETCHER,
      talos::hardware::kDriverStationTopic));
  manifest.push_back(MakeRegistration<::tuning::MotorTuningStatus>(
      static_cast<std::uint16_t>(first_id + 5), SourceKind::FETCHER,
      ::tuning::topics::kMotorStatus));
  manifest.push_back(MakeRegistration<::autonomous::AutonomousState>(
      static_cast<std::uint16_t>(first_id + 6), SourceKind::FETCHER,
      ::autonomous::topics::kState));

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
      kOptionalSenderFlags, auto_select_pub_.events, auto_select_pub_.dropped,
      auto_select_pub_.queue));
  node.sources.push_back(MakeSelfSnapshot<::tuning::MotorTuningCommand>(
      static_cast<std::uint16_t>(first_id + 1), SourceKind::SENDER,
      ::tuning::topics::kMotorCommand, kOptionalSenderFlags,
      motor_tuning_pub_.events, motor_tuning_pub_.dropped,
      motor_tuning_pub_.queue));
  node.sources.push_back(MakeSelfSnapshot<::tuning::ParamTuningCommand>(
      static_cast<std::uint16_t>(first_id + 2), SourceKind::SENDER,
      ::tuning::topics::kParamCommand, kOptionalSenderFlags,
      param_tuning_pub_.events, param_tuning_pub_.dropped,
      param_tuning_pub_.queue));
  node.sources.push_back(MakeSelfSnapshot<talos::hardware::Packet>(
      static_cast<std::uint16_t>(first_id + 3), SourceKind::FETCHER,
      talos::hardware::kStateTopic, kObserverOptionalFlags,
      hw_state_sub_.events, hw_state_sub_.dropped, hw_state_sub_.queue));
  node.sources.push_back(MakeSelfSnapshot<talos::hardware::Packet>(
      static_cast<std::uint16_t>(first_id + 4), SourceKind::FETCHER,
      talos::hardware::kDriverStationTopic, kObserverOptionalFlags,
      ds_state_sub_.events, ds_state_sub_.dropped, ds_state_sub_.queue));
  node.sources.push_back(MakeSelfSnapshot<::tuning::MotorTuningStatus>(
      static_cast<std::uint16_t>(first_id + 5), SourceKind::FETCHER,
      ::tuning::topics::kMotorStatus, kObserverOptionalFlags,
      tuning_status_sub_.events, tuning_status_sub_.dropped,
      tuning_status_sub_.queue));
  node.sources.push_back(MakeSelfSnapshot<::autonomous::AutonomousState>(
      static_cast<std::uint16_t>(first_id + 6), SourceKind::FETCHER,
      ::autonomous::topics::kState, kObserverOptionalFlags,
      auto_state_sub_.events, auto_state_sub_.dropped, auto_state_sub_.queue));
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
  if (slot > kMaxMotorSlotIndex) return;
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
  has_registry_observation_ = false;
  live_param_subsystems_.clear();
  param_topic_has_reader_ =
      HasActiveRtmsReader(ShmObjectName(::tuning::topics::kParamCommand));
  RecomputeParamLiveTunability();
}

template <typename T>
bool PublishMessage(bool open_rtms, auto& slot, const T& msg) {
  if (!open_rtms) {
    ++slot.events;
    return true;
  }
  if (!slot.queue) return false;
  const auto status =
      slot.queue->write(std::as_bytes(std::span<const T, 1>{&msg, 1}));
  if (status != WriteResult::SUCCESS) {
    ++slot.dropped;
    return false;
  }
  ++slot.events;
  return true;
}

bool DisabledWritesManager::PublishAutoSelect(
    const ::autonomous::AutonomousSelect& msg) {
  return PublishMessage(open_rtms_, auto_select_pub_, msg);
}

bool DisabledWritesManager::PublishMotorTuning(
    const ::tuning::MotorTuningCommand& msg) {
  return PublishMessage(open_rtms_, motor_tuning_pub_, msg);
}

bool DisabledWritesManager::PublishParamTuning(
    const ::tuning::ParamTuningCommand& msg) {
  return PublishMessage(open_rtms_, param_tuning_pub_, msg);
}

}  // namespace studio
