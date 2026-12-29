#include "studio/bridge/disabled_writes.h"

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOGDI
#define NOGDI
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>
#endif

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <ctime>
#include <exception>
#include <filesystem>
#include <iostream>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

#include "studio/bridge/disabled_writes_internal.h"
#include "studio/http/path_confinement.h"
#include "studio/http/scoped_fd.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/node/handles.h"

namespace studio {
namespace {

namespace fs = std::filesystem;

static_assert(talos::Message<::autonomous::AutonomousState>);
static_assert(talos::Message<::autonomous::AutonomousSelect>);
static_assert(talos::Message<::tuning::ParamTuningCommand>);

constexpr std::int64_t kNsPerUs = 1'000;
constexpr std::int64_t kNsPerSecond = 1'000'000'000;
constexpr std::int64_t kRegistrySyncIntervalNs = 200'000'000;
constexpr std::uint64_t kReaderStateMask = 0x3ull;
constexpr std::uint64_t kFnv1aOffsetBasis = 0xcbf29ce484222325ull;
constexpr std::uint64_t kFnv1aPrime = 0x100000001b3ull;
constexpr int kMaxObserverReadsPerPass = 64;
constexpr int kMaxLatestReadAttempts = 4;
constexpr int kMaxWakeArmAttempts = 3;

#ifndef _WIN32
int OpenShmRo(const std::string& segment) {
  int fd = -1;
  do {
    fd = ::shm_open(segment.c_str(), O_RDONLY, 0);
  } while (fd < 0 && errno == EINTR);
  return fd;
}
#endif

template <class Fn>
void WithMappedRtmsHeader(const std::string& segment, Fn&& fn) {
#ifdef _WIN32
  const std::string win_name = talos::memory::Win32ShmObjectName(segment);
  HANDLE mapping = ::OpenFileMappingA(FILE_MAP_READ, FALSE, win_name.c_str());
  if (mapping == nullptr) return;
  void* mapped = ::MapViewOfFile(mapping, FILE_MAP_READ, 0, 0,
                                 sizeof(RTMSHeader));
  if (mapped != nullptr) {
    const auto* header = static_cast<const RTMSHeader*>(mapped);
    if (header->magic.load(std::memory_order_acquire) == kRtmsMagic) {
      fn(*header);
    }
    ::UnmapViewOfFile(mapped);
  }
  ::CloseHandle(mapping);
#else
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
#endif
}

std::optional<std::uint64_t> ProbeSegmentId(const std::string& segment) {
  std::optional<std::uint64_t> id;
  WithMappedRtmsHeader(segment,
                       [&](const RTMSHeader& h) { id = h.segment_id; });
  return id;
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

}  // namespace

namespace disabled_writes_internal {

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

}  // namespace disabled_writes_internal

std::int64_t RtmsMonotonicNowNs() noexcept {
#if defined(_WIN32)
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
#else
  struct timespec now {};
#if defined(__APPLE__)
  ::clock_gettime(CLOCK_MONOTONIC_RAW, &now);
#else
  ::clock_gettime(CLOCK_MONOTONIC, &now);
#endif
  return static_cast<std::int64_t>(now.tv_sec) * kNsPerSecond + now.tv_nsec;
#endif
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

DisabledWritesManager::~DisabledWritesManager() {
  alive_->store(false, std::memory_order_release);
  Detach();
}

void DisabledWritesManager::StopWorker() noexcept {
  {
    std::lock_guard<std::mutex> lock(save_mutex_);
    save_stop_ = true;
    pending_save_.reset();
  }
  save_cv_.notify_all();
  if (save_worker_.joinable()) {
    save_worker_.join();
  }
  save_in_flight_ = false;
}

void DisabledWritesManager::Detach() noexcept {
  StopWorker();
  ++config_generation_;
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
  auto_field_ = AutoFieldMetadata{};
  robot_footprint_.reset();
  start_pose_tolerance_m_ = kDefaultStartPoseToleranceM;
  start_heading_tolerance_rad_ = kDefaultStartHeadingToleranceRad;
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

  // /hw/* and /talos/{command,status}/tuning are owned by hardware_node via
  // ipc::Publisher/Subscriber (alignof(T)), while /autonomous/* and
  // /talos/command/param are talos::Node topics (talos::kMessageAlignment).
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
      .alignment = talos::kMessageAlignment,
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
      talos::kMessageAlignment,
      talos::schema::Of<::autonomous::AutonomousSelect>(), MAX_SLOTS, pub_opts);

  motor_tuning_pub_.topic = std::string{::tuning::topics::kMotorCommand};
  motor_tuning_pub_.queue.emplace(
      motor_tuning_pub_.topic, sizeof(::tuning::MotorTuningCommand),
      alignof(::tuning::MotorTuningCommand),
      talos::schema::Of<::tuning::MotorTuningCommand>(), MAX_SLOTS, pub_opts);

  param_tuning_pub_.topic = std::string{::tuning::topics::kParamCommand};
  param_tuning_pub_.queue.emplace(
      param_tuning_pub_.topic, sizeof(::tuning::ParamTuningCommand),
      talos::kMessageAlignment,
      talos::schema::Of<::tuning::ParamTuningCommand>(), MAX_SLOTS, pub_opts);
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
  if (!external_registry_sync_) {
    registry_refresh_due_ = true;
  }
}

void DisabledWritesManager::Poll(std::int64_t now_ns) {
  if (!writes_enabled_ || !open_rtms_) return;
  if (!external_registry_sync_ &&
      (registry_refresh_due_ || last_registry_sync_ns_ == 0 ||
       now_ns < last_registry_sync_ns_ ||
       (now_ns - last_registry_sync_ns_) >= kRegistrySyncIntervalNs)) {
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
