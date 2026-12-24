#pragma once

// Opt-in disabled-only Studio write plane (REQ-SAFE-35, REQ-SAFE-49):
// - Authoritative DisabledGateTracker fed directly by /hw/state and
//   /hw/state/driver_station observer fetchers.
// - Read-only config discovery of autonomous routines, tunable motors, and
//   scalar subsystem parameters.
// - Strict HTTP security checks (Host, Origin, Content-Type, 16 KiB body cap).
// - Opt-in RTMS publishers (/autonomous/command/select, /talos/command/tuning,
//   /talos/command/param) and observer fetchers (/hw/state,
//   /hw/state/driver_station, /talos/status/tuning, /autonomous/state) opened
//   ONLY when --allow-disabled-writes is active.

#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <span>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include "autonomous/autonomous_message_generated.h"
#include "autonomous/topics.h"
#include "studio/bridge/auto_trajectory.h"
#include "studio/bridge/toml_patch.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/hardware/config.h"
#include "talOS/hardware/messages.h"
#include "talOS/hardware/packet.h"
#include "talOS/introspection/describe.h"
#include "talOS/introspection/names.h"
#include "talOS/introspection/registry.h"
#include "talOS/rtms/rtms.h"
#include "talOS/rtms/wake.h"
#include "tuning/topics.h"
#include "tuning/tuning_generated.h"

namespace talos::config {
struct RobotConfig;
}  // namespace talos::config

namespace studio {

inline constexpr std::size_t kMaxWriteRequestBodyBytes = std::size_t{16} * 1024;
inline constexpr std::uint32_t kDefaultCommandTimeoutUs = 100'000;

// Monotonic host timestamp in nanoseconds using the same clock as
// RTMSQueue::write (CLOCK_MONOTONIC on Linux, CLOCK_MONOTONIC_RAW on macOS).
std::int64_t RtmsMonotonicNowNs() noexcept;

// Canonical FNV-1a 64-bit hash of "<subsystem>.<key>", matching
// talos::TuningParamHash in talOS/devices/tuning.cc.
std::uint64_t TuningParamKeyId(std::string_view subsystem,
                               std::string_view key) noexcept;

struct DisabledGate {
  bool allowed{false};
  std::string reason{"writes disabled"};
  bool ds_connected{false};
  bool ds_enabled{false};
  bool hw_enabled{false};
  bool hw_fresh{false};
  bool ds_fresh{false};
};

// Pure, clock-injectable state machine for the dual-layer disabled-only gate.
class DisabledGateTracker {
 public:
  explicit DisabledGateTracker(
      bool writes_enabled = false,
      std::uint32_t command_timeout_us = kDefaultCommandTimeoutUs);

  void Configure(bool writes_enabled, std::uint32_t command_timeout_us);
  void ResetObservations() noexcept;
  void ResetHardware() noexcept;
  void ResetDriverStation() noexcept;

  void ObserveHardwareState(const talos::hardware::State& state,
                            std::int64_t receipt_ns) noexcept;
  void ObserveDriverStation(const talos::driver_station::DriverStationData& ds,
                            std::int64_t receipt_ns) noexcept;

  DisabledGate Evaluate(std::int64_t now_ns) const;

 private:
  bool writes_enabled_{false};
  std::int64_t timeout_ns_{static_cast<std::int64_t>(kDefaultCommandTimeoutUs) *
                           1000};
  bool has_hw_{false};
  bool hw_configured_{false};
  bool hw_enabled_{false};
  std::int64_t last_hw_ns_{0};
  bool has_ds_{false};
  bool ds_connected_{false};
  bool ds_enabled_{false};
  std::int64_t last_ds_ns_{0};
};

struct WriteSecurityResult {
  bool ok{false};
  int status{403};
  std::string error;
  std::string allowed_origin;
};

// Validates Host, Origin (via studio/http/loopback.h), and optional
// application/json Content-Type on write requests.
WriteSecurityResult CheckWriteRequestHeaders(
    std::span<const std::pair<std::string_view, std::string_view>> headers,
    std::uint16_t bound_port, bool loopback_only,
    bool require_json_content_type);

// Extracts an allowed Origin for CORS response headers on GET /api/* routes
// (returns empty string when Origin is absent, duplicated, or disallowed).
std::string AllowedCorsOriginForHeaders(
    std::span<const std::pair<std::string_view, std::string_view>> headers);

struct ApiResponse {
  int status{200};
  std::string body;
};

struct MotorTuningEntry {
  std::uint16_t id{0};
  std::string name;
  std::string motor_name;
  std::string subsystem;
  talos::hardware::MotorConfig config;
  MotorTuningSnapshot saved;
  std::optional<MotorTuningSnapshot> requested;
  std::optional<MotorTuningSnapshot> actual;
  std::string last_status{"NONE"};
  std::uint32_t last_request_id{0};

  bool dirty() const { return requested.has_value() && *requested != saved; }
};

struct ParamTuningEntry {
  std::string subsystem;
  std::string key;
  std::uint64_t key_id{0};
  double saved_value{0.0};
  std::optional<double> requested_value;
  bool mechanism_static{false};
  bool live_tunable{false};

  bool dirty() const {
    return requested_value.has_value() && *requested_value != saved_value;
  }
};

struct DisabledWritesOptions {
  bool writes_enabled{false};
  std::string config_path;
  std::string config_write_root;
  // Unit tests may set this false to test HTTP/state logic without POSIX shm.
  bool open_rtms{true};
};

// Owns opt-in disabled-write RTMS endpoints and serves all /api/* routes.
// When `writes_enabled` is false, zero RTMS segments are opened or touched.
class DisabledWritesManager {
 public:
  DisabledWritesManager() = default;
  DisabledWritesManager(const DisabledWritesManager&) = delete;
  DisabledWritesManager& operator=(const DisabledWritesManager&) = delete;
  ~DisabledWritesManager();

  // Loads config metadata (always) and opens RTMS writers ONLY when
  // `options.writes_enabled && options.open_rtms`.
  void Configure(const DisabledWritesOptions& options,
                 const talos::config::RobotConfig* robot_config);

  void Detach() noexcept;
  void StopWorker() noexcept;
  void SetExternalRegistrySync(bool external) noexcept {
    external_registry_sync_ = external;
  }
  std::shared_ptr<const std::atomic<bool>> alive_token() const noexcept {
    return alive_;
  }

  // Polls opt-in RTMS observers (no-op when writes_enabled == false).
  void CheckSegments(const std::optional<talos::WakeReceiver>& wake);
  void Poll(std::int64_t now_ns);
  void ArmWakes(const std::optional<talos::WakeReceiver>& wake, bool& backlog);

  // Introspection helpers for --describe, ClaimRegistration, and Bridge::self.
  static std::vector<talos::introspect::naming::SourceShape> DescribedSources();
  void AppendRegistration(
      talos::event::Manifest& manifest,
      std::vector<talos::introspect::EndpointAttribute>& attrs,
      std::uint16_t first_id) const;
  void ReportRegistration(talos::introspect::NodeRegistration& registration,
                          std::uint32_t first_id) const;
  void AppendSelfSources(talos::introspect::NodeSnapshot& node,
                         std::uint16_t first_id) const;

  bool writes_enabled() const noexcept { return writes_enabled_; }
  bool save_toml_supported() const noexcept { return save_toml_supported_; }
  DisabledGate EvaluateGate(std::int64_t now_ns) const {
    return gate_.Evaluate(now_ns);
  }

  // Pure observation seams for unit testing without shared memory.
  void ObserveHardwareState(const talos::hardware::State& state,
                            std::int64_t now_ns) {
    gate_.ObserveHardwareState(state, now_ns);
  }
  void ObserveDriverStation(const talos::driver_station::DriverStationData& ds,
                            std::int64_t now_ns) {
    gate_.ObserveDriverStation(ds, now_ns);
  }
  void ObserveTuningStatus(const ::tuning::MotorTuningStatus& status);
  void ObserveAutonomousState(const ::autonomous::AutonomousState& state,
                              std::int64_t now_ns);
  void ObserveRegistryNodes(
      std::span<const talos::introspect::NodeSnapshot> nodes);
  void ObserveRegistryUnavailable(std::int64_t now_ns);

  struct TuningSavePlan {
    enum class Kind { kMotor, kParam };
    Kind kind{Kind::kMotor};
    std::string config_path;
    std::filesystem::path write_root;
    std::string expected_sha256;
    std::uint16_t motor_id{0};
    std::uint8_t slot{0};
    std::string subsystem;
    std::string motor_name;
    MotorTuningSnapshot desired_motor;
    MotorTuningSnapshot saved_motor;
    std::string param_key;
    double param_value{0.0};
  };

  struct TuningSaveOutcome {
    TuningSavePlan plan;
    TomlPatchResult result;
  };

  // REST JSON API handlers.
  ApiResponse HandleGetCapabilities(std::int64_t now_ns) const;
  ApiResponse HandleGetAuto(std::int64_t now_ns) const;
  ApiResponse HandlePostAutoSelect(std::string_view body, std::int64_t now_ns);
  ApiResponse HandleGetTuning(std::int64_t now_ns) const;
  ApiResponse HandlePostTuningApply(std::string_view body, std::int64_t now_ns);
  ApiResponse HandlePostTuningReset(std::string_view body, std::int64_t now_ns);
  ApiResponse HandlePostTuningPatch(std::string_view body);
  ApiResponse HandlePostTuningSave(std::string_view body, std::int64_t now_ns);

  // Asynchronous /api/tuning/save offload: validates and prepares on the caller
  // thread, runs TOML write + fsync + SHA-256 on a serialized worker thread,
  // and applies state updates back on the caller thread via CompleteTuningSave.
  std::optional<ApiResponse> StartPostTuningSave(
      std::string_view body, std::int64_t now_ns,
      std::function<void(TuningSaveOutcome, std::uint64_t)> on_done);
  ApiResponse CompletePostTuningSave(const TuningSaveOutcome& outcome,
                                     std::uint64_t generation);

 private:
  struct PendingSave {
    TuningSavePlan plan;
    std::uint64_t generation{0};
    std::function<void(TuningSaveOutcome, std::uint64_t)> on_done;
  };
  struct ObserverSlot {
    std::string topic;
    std::string segment;
    std::size_t message_bytes{0};
    std::size_t alignment{0};
    talos::schema::Identity schema;
    ReadMode read_mode{ReadMode::LATEST};
    std::optional<RTMSQueue> queue;
    std::size_t reader{0};
    std::uint64_t segment_id{0};
    std::string attach_error;
    std::vector<std::byte> frame;
    std::uint64_t events{0};
    std::uint64_t dropped{0};

    void Detach() noexcept;
    bool Check(const std::optional<talos::WakeReceiver>& wake,
               bool register_wake);
  };

  struct WriterSlot {
    std::string topic;
    std::optional<RTMSQueue> queue;
    std::uint64_t events{0};
    std::uint64_t dropped{0};
  };

  void OpenWriters();
  void LoadConfigMetadata(const talos::config::RobotConfig& robot_config);
  void RefreshLiveTunability(std::int64_t now_ns);
  void RecomputeParamLiveTunability();
  std::optional<ApiResponse> PrepareTuningSave(std::string_view body,
                                               std::int64_t now_ns,
                                               TuningSavePlan& out_plan) const;
  static TuningSaveOutcome ExecuteTuningSave(TuningSavePlan plan);
  ApiResponse ApplyTuningSaveOutcome(const TuningSaveOutcome& outcome,
                                     std::uint64_t generation);
  void SaveWorkerLoop();
  MotorTuningEntry* FindMotor(std::uint16_t motor_id);
  const MotorTuningEntry* FindMotor(std::uint16_t motor_id) const;
  ParamTuningEntry* FindParam(std::string_view subsystem, std::string_view key);
  const ParamTuningEntry* FindParam(std::string_view subsystem,
                                    std::string_view key) const;
  bool PublishAutoSelect(const ::autonomous::AutonomousSelect& msg);
  bool PublishMotorTuning(const ::tuning::MotorTuningCommand& msg);
  bool PublishParamTuning(const ::tuning::ParamTuningCommand& msg);

  bool writes_enabled_{false};
  bool open_rtms_{true};
  bool save_toml_supported_{false};
  std::string config_path_;
  std::filesystem::path write_root_;
  std::string config_sha256_;
  std::uint32_t command_timeout_us_{kDefaultCommandTimeoutUs};
  DisabledGateTracker gate_;

  AutoFieldMetadata auto_field_;
  std::optional<RobotFootprint> robot_footprint_;
  double start_pose_tolerance_m_{kDefaultStartPoseToleranceM};
  double start_heading_tolerance_rad_{kDefaultStartHeadingToleranceRad};
  std::vector<AutoRoutineEntry> routines_;
  int default_routine_index_{0};
  int active_routine_index_{0};
  bool has_auto_state_{false};
  std::int64_t last_auto_state_ns_{0};
  std::string auto_phase_{"UNKNOWN"};
  std::optional<int> requested_routine_index_;
  std::uint32_t last_auto_request_id_{0};

  std::vector<MotorTuningEntry> motors_;
  std::vector<ParamTuningEntry> params_;
  std::int64_t last_registry_sync_ns_{0};
  bool registry_refresh_due_{true};
  bool external_registry_sync_{false};
  bool has_registry_observation_{false};
  bool param_topic_has_reader_{false};
  std::set<std::string> live_param_subsystems_;
  std::uint32_t next_request_id_{0};

  std::shared_ptr<std::atomic<bool>> alive_{
      std::make_shared<std::atomic<bool>>(true)};
  std::uint64_t config_generation_{0};
  bool save_in_flight_{false};
  bool save_stop_{false};
  std::mutex save_mutex_;
  std::condition_variable save_cv_;
  std::optional<PendingSave> pending_save_;
  std::thread save_worker_;

  WriterSlot auto_select_pub_;
  WriterSlot motor_tuning_pub_;
  WriterSlot param_tuning_pub_;
  ObserverSlot hw_state_sub_;
  ObserverSlot ds_state_sub_;
  ObserverSlot tuning_status_sub_;
  ObserverSlot auto_state_sub_;
};

}  // namespace studio
