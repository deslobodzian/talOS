#pragma once

// Package-private state and internal interfaces shared across the translation
// units of //talOS/bridge:node_lib. Not part of the public API (node.h).

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <tuple>
#include <type_traits>
#include <utility>
#include <vector>

#include "bridge/bridge_status_generated.h"
#include "talOS/bridge/node.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/events/log/log_writer.h"
#include "talOS/events/manifest.h"
#include "talOS/events/os/poller.h"
#include "talOS/events/stall_guard.h"
#include "talOS/events/wake_channel_wait.h"
#include "talOS/hardware/can_buses.h"
#include "talOS/hardware/clock_offset.h"
#include "talOS/hardware/config.h"
#include "talOS/hardware/config_wire.h"
#include "talOS/hardware/merge.h"
#include "talOS/hardware/messages.h"
#include "talOS/hardware/packet.h"
#include "talOS/hardware/tuning.h"
#include "talOS/introspection/registry.h"
#include "talOS/ipc/publisher.h"
#include "talOS/ipc/subscriber.h"
#include "talOS/protocol/socket_retry.h"
#include "talOS/protocol/udp.h"
#include "tuning/topics.h"
#include "tuning/tuning_generated.h"

namespace talos::hardware {

inline constexpr std::string_view kDefaultBindIp = "0.0.0.0";
inline constexpr std::string_view kLoopbackIp = "127.0.0.1";
inline constexpr std::string_view kConfigRefusedEnabledReason =
    "disable to accept the new configuration";

// Fixed introspection manifest source ids (BuildIntrospectionManifest places
// these four before per-subsystem request topics so they never depend on
// config).
inline constexpr uint16_t kStateSourceId = 0;
inline constexpr uint16_t kCommandSourceId = 1;
inline constexpr uint16_t kDriverStationSourceId = 2;
inline constexpr uint16_t kStatusSourceId = 3;

inline constexpr uint32_t kDefaultSubsystemPeriodUs = 5'000;
inline constexpr uint64_t kInitialConfigPushBackoffUs = 50'000;
inline constexpr uint64_t kMaxConfigPushBackoffUs = 2'000'000;
inline constexpr uint32_t kHeartbeatTimeoutDivisor = 5;
inline constexpr uint32_t kMinHeartbeatUs = 5'000;
inline constexpr uint32_t kMaxHeartbeatUs = 20'000;
inline constexpr uint64_t kNsPerUs = 1'000;
inline constexpr uint64_t kUsPerS = 1'000'000;
inline constexpr std::size_t kStatusMaskBits = 32;
inline constexpr int16_t kAbsentSlot = -1;

inline std::optional<uint16_t> LookupActuatorSlot(
    const std::vector<int16_t>& table, uint16_t id) {
  if (id >= table.size()) return std::nullopt;
  const int16_t slot = table[id];
  if (slot < 0) return std::nullopt;
  return static_cast<uint16_t>(slot);
}

inline uint64_t ElapsedUs(uint64_t now_us, uint64_t since_us) {
  return now_us > since_us ? now_us - since_us : 0;
}

inline uint64_t SaturatingAdd(uint64_t a, uint64_t b) {
  return b > std::numeric_limits<uint64_t>::max() - a
             ? std::numeric_limits<uint64_t>::max()
             : a + b;
}

struct SubsystemTracker {
  std::string name;
  Devices devices;
  uint32_t period_us{kDefaultSubsystemPeriodUs};
  // Standing in the merge (merge.h): owner timeout, last accepted request on
  // bridge clock and gateway observation, reset on every controller transition.
  MergeOwner merge;
  // Owner silence for /hw/status (OwnerSilent), tracked apart from `merge` so
  // controller transitions do not report a timeout. Reported only once `heard`
  // (any request read off this subsystem's topic, accepted, refused or
  // undecodable alike). Silence counts on bridge clock from `silence_from_us`:
  // link becoming ready, last accepted (or first received) request, or the
  // first controller transition since that request while not yet silent.
  bool heard{false};
  std::optional<uint64_t> silence_from_us;
  bool transition_since_accepted{false};
  // Whether OwnerSilent held at this subsystem's last Tick() evaluation, and
  // the rising-edge count (distinct owner-timeout episodes).
  bool silent{false};
  uint64_t timeouts{0};
  std::unique_ptr<ipc::Subscriber<talos::hardware::Packet>> subscriber;

  // Decoded/read request count and manifest source slot for registry reporting.
  uint64_t requests{0};
  std::size_t source_index{0};
  // Sum of ipc::Received::dropped (latest-value reads skipped over).
  uint64_t requests_skipped{0};
  // Per-topic wake-arm stall guard, independent of UDP or other topics.
  event::StallGuard stall_guard{event::StallGuard::kDefaultMaxStalled};

  // Pre-resolved full_cmd_ slot indices owned by this subsystem so timeout
  // neutralization requires no search.
  std::vector<uint16_t> motor_slots;
  std::vector<uint16_t> digital_output_slots;
  std::vector<uint16_t> pwm_output_slots;
  std::vector<uint16_t> led_slots;

  // Tuple-like structured binding (`auto& [name, tracker]`) preserves source
  // compatibility with callers iterating sorted subsystems as name/tracker
  // pairs while keeping flat contiguous vector storage (REQ-RT-06).
  template <std::size_t I>
  auto& get() noexcept {
    if constexpr (I == 0) {
      return name;
    } else {
      static_assert(I == 1);
      return *this;
    }
  }
  template <std::size_t I>
  const auto& get() const noexcept {
    if constexpr (I == 0) {
      return name;
    } else {
      static_assert(I == 1);
      return *this;
    }
  }
};

struct HardwareNode::Impl {
  // Run() sleeps until input, stop, or next duty; kMaxWaitUs caps one wait as
  // a backstop so stop_requested is still checked if StopFd() is unavailable.
  static constexpr uint64_t kMaxWaitUs = 10'000;
  // Retry delay for a duty Tick could not send, bounding retries to 1 kHz.
  static constexpr uint64_t kRetryUs = 1'000;
  // macOS time-constraint period passed to ConfigureRealtime (shortest in the
  // bridge/control band so the bridge stays ahead of observers).
  static constexpr uint64_t kWakeBudgetUs = 1'000;
  // Registry liveness backstop (far inside launcher's 500 ms stall minimum).
  static constexpr uint64_t kLivenessBackstopUs = 50'000;
  static_assert(kMaxWaitUs <= kLivenessBackstopUs);
  // Full per-source registry sample period (4 Hz).
  static constexpr uint64_t kIntrospectionPeriodUs = 250'000;
  // /hw/status publish period (50 Hz).
  static constexpr uint64_t kStatusPeriodUs = 20'000;
  // Clock probes: one outstanding, at most every kProbePeriodUs, replaced
  // after kProbeRetryUs (or kProbePeriodUs while an unseen boot is pending).
  static constexpr uint64_t kProbePeriodUs = 20'000;
  static constexpr uint64_t kProbeRetryUs = 100'000;
  static_assert(kProbeRetryUs * 5 <= ClockOffsetEstimator::kExchangeLifetimeUs);
  // Ring of recent probe send times for boot admission: holds every probe sent
  // within kMaxCommandTimeoutUs.
  static constexpr std::size_t kRecentProbes = 32;
  static_assert((kRecentProbes - 1) * kProbePeriodUs >= kMaxCommandTimeoutUs);
  // Boot-admission answer guarantees the new boot's initial anchor is inside
  // ClockOffsetEstimator's forward-jump margin.
  static_assert(kMaxCommandTimeoutUs <
                ClockOffsetEstimator::kMaxSampleJumpMarginUs);
  static constexpr uint64_t kUnansweredBootLogPeriodUs = 10'000'000;

  // Lifecycle & introspection (node.cc).
  const SubsystemTracker* FindSubsystem(std::string_view name) const;
  std::vector<introspect::EndpointAttribute> EndpointAttributes() const;
  void IndexActuators();
  void BuildIntrospectionManifest();
  std::uint64_t DispatchCount() const;
  void RefreshLiveness();
  void ReportCanBuses() const;
  void ReportLogFailure();

  // Gateway transport, clock probes & frame ingest (gateway_ingest.cc).
  void SyncSocketCounters() {
    socket_counters_.send_failures = socket_retry_.send_failures();
    socket_counters_.last_send_error = socket_retry_.last_send_error();
    socket_counters_.recv_failures = socket_retry_.recv_failures();
    socket_counters_.last_recv_error = socket_retry_.last_recv_error();
    socket_counters_.reopens = socket_retry_.reopens();
    socket_counters_.reopen_attempts = socket_retry_.reopen_attempts();
  }
  protocol::UdpStatus SendToGateway(protocol::FrameType type, uint64_t now_us,
                                    const void* payload,
                                    std::size_t payload_size);
  void ReopenSocket(HardwareNode& node, uint64_t now_us);
  void ReceiveGatewayDatagrams(HardwareNode& node, uint64_t now_us,
                               int receive_budget);
  static void ReportGatewayBuild(const State& state);

  // Request trust, command arbitration & neutralization (command_merge.cc).
  bool HasRequestIdentity(const SubsystemTracker& tracker,
                          const Command& partial) const;
  bool IsSupersededNeutral(const SubsystemTracker& tracker,
                           const Command& partial) const;
  bool OwnsRequestDevices(const SubsystemTracker& tracker,
                          const Command& partial) const;
  void NeutralizeSubsystem(const SubsystemTracker& tracker);
  void NeutralizeAll();
  void InvalidateRequests(uint64_t now_us);
  uint64_t CommandDueUs(uint64_t now_us) const;
  void MergeAndPublishCommands(uint64_t now_us);
  void DrainTuningCommands(uint64_t now_us);
  void PublishTuningStatus(const MotorTuningAck& ack, uint64_t now_us);

  // Link/clock/watchdog health & logged publishing (link_health.cc).
  bool AnswersRecentProbe(uint64_t echo_us, uint64_t now_us) const;
  bool UnansweredBootPending(uint64_t now_us) const;
  uint64_t ProbeRetryUs(uint64_t now_us) const;
  bool StateFresh(uint64_t now_us) const;
  void UpdateLinkReady(uint64_t now_us);
  bool OwnerSilent(const SubsystemTracker& tracker, uint64_t now_us) const;
  void PublishStatusIfDue(const HardwareNode& node, uint64_t now_us);
  template <class M>
  void Publish(ipc::Publisher<M>& publisher, uint16_t source_id,
               const M& message, uint64_t now_us);

  // Tick orchestration & poller waits (run_loop.cc).
  void TickWithBudget(HardwareNode& node, uint64_t now_us, int receive_budget);
  void FallBackToPolling(HardwareNode& node, const char* reason);

  // Non-owning pointer to HardwareNode::frame_sink_ (HardwareNode is immobile).
  const FrameSink* frame_sink{nullptr};

  config::RobotConfig robot_config_;
  Config config_;
  uint64_t config_id_{0};
  // Pre-encoded configuration chunks built once at construction so PushConfig()
  // never allocates on the realtime bridge loop (RULES.md 3).
  std::vector<std::vector<uint8_t>> config_chunks_;
  std::string remote_ip_;
  std::string local_ip_;
  uint16_t remote_port_{0};
  uint16_t local_port_{0};
  bool simulation_{false};

  protocol::RuntimeUdpPeer peer_;
  // Declared before subsystems_ and poller_, so subscriber slots are released
  // before the WakeReceiver closes and no publisher notifies a closed receiver.
  event::WakeChannelWait wake_wait_;
  std::optional<event::Poller> poller_;
  // Watches only process::StopFd() so CPU-budget throttling (`ignore_input`)
  // never sleeps blind with std::this_thread::sleep_for: flooded UDP / wake
  // fds cannot spin the wait, yet shutdown and timed duties wake cleanly on
  // the Poller's monotonic clock (REQ-RT-20).
  std::optional<event::Poller> throttle_poller_;
  Seams seams_{};
  std::unique_ptr<ipc::Publisher<talos::hardware::Packet>> state_pub_;
  std::unique_ptr<ipc::Publisher<talos::hardware::Packet>> cmd_pub_;
  std::unique_ptr<ipc::Publisher<talos::hardware::Packet>> ds_pub_;
  std::unique_ptr<ipc::Publisher<bridge::BridgeStatus>> status_pub_;
  std::unique_ptr<ipc::Subscriber<::tuning::MotorTuningCommand>> tuning_sub_;
  std::unique_ptr<ipc::Publisher<::tuning::MotorTuningStatus>>
      tuning_status_pub_;
  std::size_t tuning_cmd_source_index_{0};
  std::size_t tuning_status_source_index_{0};
  uint64_t tuning_commands_received_{0};
  uint64_t tuning_statuses_published_{0};

  // Configure-time alphabetically sorted actuator-owning subsystems so
  // timed_out_mask bit order, exit summaries, and introspection match exact
  // name order without std::map node chasing on the merge hot path (REQ-RT-06).
  std::vector<SubsystemTracker> subsystems_;
  Command full_cmd_{};
  // Configure-time dense id -> full_cmd_ slot lookup tables (sized max_id + 1,
  // kAbsentSlot for absent) for O(1) bounds-checked indexing with zero hashing
  // on every request merge (REQ-RT-06).
  std::vector<int16_t> motor_index_;
  std::vector<int16_t> digital_output_index_;
  std::vector<int16_t> pwm_output_index_;
  std::vector<int16_t> led_index_;

  event::Manifest introspection_manifest_;
  // Declared before log_, so the registry row outlives LogWriter's thread
  // (which writes kFlagLogGap via flags_word()).
  std::optional<introspect::NodeRegistration> registration_;
  uint64_t session_id_{0};
  std::string log_path_;
  uint64_t log_max_bytes_{0};
  std::chrono::nanoseconds log_window_{0};
  std::unique_ptr<event::log::LogWriter> log_;
  bool log_failure_reported_{false};
  bool log_gap_reported_{false};
  State latest_state_{};
  GatewayHealth latest_gateway_health_{};
  bool gateway_health_valid_{false};
  CanBusTable can_buses_{0};

  uint64_t next_introspection_us_{0};
  uint64_t next_liveness_us_{0};
  uint32_t tick_datagrams_{0};
  uint32_t tick_requests_{0};
  bool tick_receive_capped_{false};
  uint64_t cpu_window_start_us_{0};
  uint64_t cpu_window_passes_{0};
  uint64_t cpu_window_datagrams_{0};
  uint64_t max_wait_us_{kMaxWaitUs};
  Wakeups wakeups_{};
  SocketCounters socket_counters_{};
  protocol::SocketRetry socket_retry_;

  bool is_configured_{false};
  uint64_t last_boot_id_{0};
  std::optional<uint64_t> last_ds_sample_time_us_;
  uint64_t last_epoch_{0};
  uint64_t last_sample_time_us_{0};
  uint32_t last_state_flags_{0};
  uint64_t states_received_{0};
  uint64_t identity_rejected_{0};
  uint64_t ownership_rejected_{0};
  uint64_t commands_sent_{0};
  uint64_t driver_station_packets_received_{0};
  uint64_t last_state_receipt_us_{0};
  bool state_accepted_{false};
  bool link_ready_{false};

  ClockOffsetEstimator clock_;
  uint64_t last_probe_send_us_{0};
  bool probe_waiting_{false};
  std::array<uint64_t, kRecentProbes> recent_probes_us_{};
  std::size_t next_recent_probe_{0};
  uint64_t entering_probe_us_{0};
  std::optional<uint64_t> unanswered_boot_receipt_us_;
  std::optional<uint64_t> unanswered_boot_logged_us_;

  bool version_mismatch_logged_{false};
  std::optional<uint64_t> last_version_mismatch_us_;
  uint16_t mismatched_protocol_version_{0};
  bool state_decode_failure_logged_{false};
  bool config_refusal_logged_{false};
  ConfigAckStatus last_config_refusal_status_{ConfigAckStatus::kOk};
  std::array<char, sizeof(ConfigAckPayload::reason)>
      last_config_refusal_reason_{};
  std::size_t last_config_refusal_reason_len_{0};
  uint64_t pending_probe_send_us_{0};
  uint64_t pending_probe_sample_us_{0};
  uint64_t pending_probe_boot_id_{0};
  uint64_t statuses_published_{0};
  uint64_t last_status_us_{0};
  uint64_t last_push_time_us_{0};
  uint64_t config_push_backoff_us_{kInitialConfigPushBackoffUs};

  uint64_t heartbeat_us_{kMaxHeartbeatUs};
  Command last_sent_cmd_{};
  uint64_t last_send_us_{0};
  bool have_last_sent_{false};
  bool last_sent_had_active_subsystem_{false};
  // Multi-owner UDP TX coalescing state (command_merge.cc, REQ-RT-06):
  // timestamp of the first deferred change waiting for sibling owners to
  // observe the current State, and whether an active owner expired since the
  // last sent command (requiring immediate neutralization send).
  std::optional<uint64_t> coalesce_pending_since_us_;
  bool owner_expired_since_send_{false};
};

}  // namespace talos::hardware

namespace std {

template <>
struct tuple_size<talos::hardware::SubsystemTracker>
    : std::integral_constant<std::size_t, 2> {};

template <>
struct tuple_element<0, talos::hardware::SubsystemTracker> {
  using type = std::string;
};

template <>
struct tuple_element<1, talos::hardware::SubsystemTracker> {
  using type = talos::hardware::SubsystemTracker;
};

}  // namespace std
