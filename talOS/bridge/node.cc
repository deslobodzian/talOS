#include "talOS/bridge/node.h"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <exception>
#include <functional>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "bridge/bridge_status_generated.h"
#include "bridge/topics.h"
#include "talOS/bridge/node_internal.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/configuration/config_toml.h"
#include "talOS/events/log/log_writer.h"
#include "talOS/events/os/poller.h"
#include "talOS/hardware/can_buses.h"
#include "talOS/hardware/config.h"
#include "talOS/hardware/config_wire.h"
#include "talOS/hardware/merge.h"
#include "talOS/introspection/names.h"
#include "talOS/memory/residency.h"
#include "talOS/process/process.h"

namespace talos::hardware {
namespace {

std::string ParseNonEmptyFlag(std::string_view flag, std::string_view value) {
  if (value.empty()) {
    throw std::invalid_argument("empty value for " + std::string{flag});
  }
  return std::string{value};
}

constexpr const char* kUsageMessage =
    "usage: hardware_node --config PATH [--remote IP] "
    "[--local-address IP] [--remote-port PORT] [--local-port PORT] "
    "[--duration-s N] [--sim] [--log PATH] [--log-max-bytes N] "
    "[--log-window-us N] [--session-id ID] [--describe]";

}  // namespace

// Tests only: when set, called with the options of the bridge's --log just
// before its writer is made, so a test can hold the writer thread
// (LogWriterOptions::before_write) until its pool fills and the log opens a
// gap. Empty otherwise. hardware_node_test declares it where it uses it.
std::function<void(event::log::LogWriterOptions&)> log_options_for_test;
// Tests only, likewise: false stops the full registry sample copying the
// --log's flags into the row (set_recording), so a test can tell the
// writer's kFlagLogGap from a sample's copy. True otherwise.
bool copy_log_flags_for_test = true;

// The name the stock bridge describes itself by is the roster name the
// launcher lists it under.
static_assert(std::string_view{kNodeName} ==
              introspect::naming::kHardwareBridgeNode);
static_assert(HardwareNode::kReopenRetryUs == protocol::SocketRetry::kPeriodUs);

HardwareNode::HardwareNode(config::RobotConfig robot_config,
                           std::string remote_ip, uint16_t remote_port,
                           uint16_t local_port, bool simulation,
                           uint64_t session_id, std::string log_path,
                           uint64_t log_max_bytes,
                           std::chrono::nanoseconds log_window,
                           std::string local_ip)
    : impl_{std::make_unique<Impl>()} {
  Impl& s = *impl_;
  s.frame_sink = &frame_sink_;
  s.robot_config_ = std::move(robot_config);
  s.config_ = s.robot_config_.hardware;
  s.remote_ip_ = std::move(remote_ip);
  s.local_ip_ =
      local_ip.empty() ? std::string{kDefaultBindIp} : std::move(local_ip);
  s.remote_port_ = remote_port;
  s.local_port_ = local_port;
  s.simulation_ = simulation;
  s.session_id_ = session_id;
  s.log_path_ = std::move(log_path);
  s.log_max_bytes_ = log_max_bytes;
  s.log_window_ = log_window;

  if (s.simulation_ && s.remote_ip_ != kLoopbackIp) {
    throw std::invalid_argument(
        "--sim requires --remote 127.0.0.1, got --remote " + s.remote_ip_);
  }
  // Simulation stands in for commissioned hardware, in memory only. Nodes do
  // the same under the same --sim flag (HardwareLink), and the commissioned
  // bit is part of the config id both ends compare: the loopback address
  // alone must not decide it, since nodes never see the remote.
  if (s.simulation_) s.config_.commissioned = true;
  s.config_id_ = ConfigurationId(s.config_);
  s.config_chunks_ = CreateConfigChunks(s.config_);
  s.can_buses_ = CanBusTable{s.config_id_};
  // Heartbeat keeps a live-but-unchanged merge refreshing the gateway at 5x
  // margin inside the command timeout, whatever the config chose. The clamp
  // keeps steady-state traffic near the slowest actuator period (20 ms)
  // without ever approaching the timeout floor (hardware::Validate).
  s.heartbeat_us_ =
      std::clamp(s.config_.command_timeout_us / kHeartbeatTimeoutDivisor,
                 kMinHeartbeatUs, kMaxHeartbeatUs);

  // Initialize full_cmd_ layout based on config_.
  s.full_cmd_.config_id = s.config_id_;
  s.full_cmd_.count = static_cast<uint16_t>(s.config_.motors.size());
  for (std::size_t i = 0; i < s.config_.motors.size(); ++i) {
    s.full_cmd_.motors[i].id = s.config_.motors[i].id;
    s.full_cmd_.motors[i].mode = Mode::kNeutral;
    s.full_cmd_.motors[i].slot = 0;
    s.full_cmd_.motors[i].demand = 0.0;
    s.full_cmd_.motors[i].feedforward_v = 0.0;
  }
  s.full_cmd_.digital_output_count =
      static_cast<uint16_t>(s.config_.digital_outputs.size());
  for (std::size_t i = 0; i < s.config_.digital_outputs.size(); ++i) {
    s.full_cmd_.digital_outputs[i].id = s.config_.digital_outputs[i].id;
    s.full_cmd_.digital_outputs[i].value = false;
  }
  s.full_cmd_.pwm_output_count =
      static_cast<uint16_t>(s.config_.pwm_outputs.size());
  for (std::size_t i = 0; i < s.config_.pwm_outputs.size(); ++i) {
    s.full_cmd_.pwm_outputs[i] = PwmRequest{.id = s.config_.pwm_outputs[i].id};
  }
  s.full_cmd_.led_count = static_cast<uint16_t>(s.config_.leds.size());
  for (std::size_t i = 0; i < s.config_.leds.size(); ++i) {
    s.full_cmd_.leds[i] = LedRequest{.id = s.config_.leds[i].id};
  }

  // Setup subsystem trackers sorted alphabetically by name so timed_out_mask
  // bit positions, exit summaries, and introspection stay deterministic without
  // tree-node chasing on the hot path (REQ-RT-06). Input-only subsystems own no
  // actuators, so they publish nothing under kRequestTopicPrefix and have
  // nothing to neutralize.
  s.subsystems_.reserve(s.robot_config_.subsystems.size());
  for (const auto& [name, devs] : s.robot_config_.subsystems) {
    if (!devs.owns_actuators()) continue;
    SubsystemTracker tracker;
    tracker.name = name;
    tracker.devices = devs;
    tracker.period_us = s.config_.period_us;
    if (const auto* tbl =
            talos::config::GetSubsystemTable(s.robot_config_, name)) {
      tracker.period_us = static_cast<uint32_t>(
          (*tbl)["period_us"].value_or(s.config_.period_us));
    }
    tracker.merge.timeout_us =
        OwnerTimeoutUs(tracker.period_us, s.config_.command_timeout_us);
    s.subsystems_.push_back(std::move(tracker));
  }
  std::sort(s.subsystems_.begin(), s.subsystems_.end(),
            [](const SubsystemTracker& a, const SubsystemTracker& b) {
              return a.name < b.name;
            });
  s.IndexActuators();
}

HardwareNode::~HardwareNode() = default;

void HardwareNode::set_seams(Seams seams) { impl_->seams_ = seams; }

const HardwareNode::Wakeups& HardwareNode::wakeups() const {
  return impl_->wakeups_;
}

const HardwareNode::SocketCounters& HardwareNode::socket_counters() const {
  return impl_->socket_counters_;
}

int HardwareNode::udp_fd() const { return impl_->peer_.NativeFd(); }

bool HardwareNode::is_configured() const { return impl_->is_configured_; }

uint64_t HardwareNode::states_received() const {
  return impl_->states_received_;
}

uint64_t HardwareNode::commands_sent() const { return impl_->commands_sent_; }

uint64_t HardwareNode::driver_station_packets_received() const {
  return impl_->driver_station_packets_received_;
}

const SubsystemTracker* HardwareNode::Impl::FindSubsystem(
    std::string_view name) const {
  const auto it =
      std::lower_bound(subsystems_.begin(), subsystems_.end(), name,
                       [](const SubsystemTracker& tracker,
                          std::string_view key) { return tracker.name < key; });
  if (it != subsystems_.end() && it->name == name) return &*it;
  return nullptr;
}

bool HardwareNode::is_subsystem_timed_out(const std::string& name) const {
  const SubsystemTracker* tracker = impl_->FindSubsystem(name);
  return tracker != nullptr && tracker->merge.timed_out;
}

uint64_t HardwareNode::owner_timeouts(const std::string& name) const {
  const SubsystemTracker* tracker = impl_->FindSubsystem(name);
  return tracker != nullptr ? tracker->timeouts : 0;
}

const Command& HardwareNode::current_command() const {
  return impl_->full_cmd_;
}

uint64_t HardwareNode::identity_rejected() const {
  return impl_->identity_rejected_;
}

uint64_t HardwareNode::ownership_rejected() const {
  return impl_->ownership_rejected_;
}

uint64_t HardwareNode::heartbeat_us() const { return impl_->heartbeat_us_; }

const ClockOffsetEstimator& HardwareNode::clock() const {
  return impl_->clock_;
}

uint64_t HardwareNode::last_probe_send_us() const {
  return impl_->last_probe_send_us_;
}

void HardwareNode::Impl::IndexActuators() {
  static_assert(kMaxMotors <= std::numeric_limits<int16_t>::max());
  static_assert(kMaxDigitalOutputs <= std::numeric_limits<int16_t>::max());
  static_assert(kMaxPwmOutputs <= std::numeric_limits<int16_t>::max());
  static_assert(kMaxLeds <= std::numeric_limits<int16_t>::max());

  // First occurrence of an id wins, matching a front-to-back search.
  const auto index = [](std::vector<int16_t>& table, const auto& entries,
                        uint16_t count) {
    table.clear();
    if (count == 0) return;
    uint16_t max_id = 0;
    for (uint16_t j = 0; j < count; ++j) {
      max_id = std::max(max_id, entries[j].id);
    }
    table.assign(static_cast<std::size_t>(max_id) + 1, kAbsentSlot);
    for (uint16_t j = 0; j < count; ++j) {
      if (table[entries[j].id] == kAbsentSlot) {
        table[entries[j].id] = static_cast<int16_t>(j);
      }
    }
  };
  index(motor_index_, full_cmd_.motors, full_cmd_.count);
  index(digital_output_index_, full_cmd_.digital_outputs,
        full_cmd_.digital_output_count);
  index(pwm_output_index_, full_cmd_.pwm_outputs, full_cmd_.pwm_output_count);
  index(led_index_, full_cmd_.leds, full_cmd_.led_count);

  const auto slots = [](std::vector<uint16_t>& out,
                        const std::vector<int16_t>& table,
                        const std::vector<uint16_t>& ids) {
    out.clear();
    for (auto id : ids) {
      if (const auto slot = LookupActuatorSlot(table, id)) {
        out.push_back(*slot);
      }
    }
  };
  for (auto& tracker : subsystems_) {
    slots(tracker.motor_slots, motor_index_, tracker.devices.motors);
    slots(tracker.digital_output_slots, digital_output_index_,
          tracker.devices.digital_outputs);
    slots(tracker.pwm_output_slots, pwm_output_index_,
          tracker.devices.pwm_outputs);
    slots(tracker.led_slots, led_index_, tracker.devices.leds);
  }
}

bool HardwareNode::Open() {
  Impl& s = *impl_;
  const char* const bind_ip =
      s.local_ip_.empty() ? kDefaultBindIp.data() : s.local_ip_.c_str();
  errno = 0;
  const protocol::UdpStatus status = s.peer_.Open(
      bind_ip, s.local_port_, s.remote_ip_.c_str(), s.remote_port_);
  if (status != protocol::UdpStatus::kOk) {
    const int err = errno;
    const bool local_pinned = std::string_view{bind_ip} != kDefaultBindIp;
    const bool address_absent = status == protocol::UdpStatus::kSocketError &&
                                (err == EADDRNOTAVAIL || err == ENETUNREACH);
    if (local_pinned && address_absent) {
      s.socket_retry_.MarkDeferredOpen();
      std::fprintf(
          stderr,
          "hardware_node: local address %s:%u unavailable (%s, errno %d); "
          "retrying every %llu us until the interface comes up\n",
          bind_ip, static_cast<unsigned>(s.local_port_), std::strerror(err),
          err, static_cast<unsigned long long>(kReopenRetryUs));
      OpenTopics();
      return true;
    }
    if (err != 0) {
      std::fprintf(stderr,
                   "hardware_node: failed to open UDP socket %s:%u -> "
                   "%s:%u (%s: %s)\n",
                   bind_ip, static_cast<unsigned>(s.local_port_),
                   s.remote_ip_.c_str(), static_cast<unsigned>(s.remote_port_),
                   protocol::UdpStatusName(status), std::strerror(err));
    } else {
      std::fprintf(
          stderr,
          "hardware_node: failed to open UDP socket %s:%u -> %s:%u (%s)\n",
          bind_ip, static_cast<unsigned>(s.local_port_), s.remote_ip_.c_str(),
          static_cast<unsigned>(s.remote_port_),
          protocol::UdpStatusName(status));
    }
    return false;
  }
  s.socket_retry_.MarkOpen();
  OpenTopics();
  return true;
}

void HardwareNode::OpenTopics() {
  Impl& s = *impl_;
  s.ReportCanBuses();
  s.state_pub_ =
      std::make_unique<ipc::Publisher<talos::hardware::Packet>>(kStateTopic);
  s.cmd_pub_ =
      std::make_unique<ipc::Publisher<talos::hardware::Packet>>(kCommandTopic);
  s.ds_pub_ = std::make_unique<ipc::Publisher<talos::hardware::Packet>>(
      kDriverStationTopic);
  s.status_pub_ = std::make_unique<ipc::Publisher<bridge::BridgeStatus>>(
      bridge::topics::kStatus);

  for (auto& tracker : s.subsystems_) {
    tracker.subscriber =
        std::make_unique<ipc::Subscriber<talos::hardware::Packet>>(
            RequestTopic(tracker.name),
            RTMSOptions{OverflowPolicy::OVERWRITE_OLDEST, ReadMode::LATEST});
  }
  if (s.robot_config_.studio.allow_disabled_writes) {
    s.tuning_sub_ =
        std::make_unique<ipc::Subscriber<::tuning::MotorTuningCommand>>(
            ::tuning::topics::kMotorCommand,
            RTMSOptions{OverflowPolicy::OVERWRITE_OLDEST, ReadMode::SEQUENCE});
    s.tuning_status_pub_ =
        std::make_unique<ipc::Publisher<::tuning::MotorTuningStatus>>(
            ::tuning::topics::kMotorStatus);
  }

  s.BuildIntrospectionManifest();
  if (!s.log_path_.empty()) {
    event::log::LogWriter::Options options;
    options.max_bytes = s.log_max_bytes_;
    options.window = s.log_window_;
    if (log_options_for_test) log_options_for_test(options);
    s.log_ = std::make_unique<event::log::LogWriter>(s.log_path_, kNodeName,
                                                     options, s.session_id_);
    s.log_->start(s.introspection_manifest_, event::Poller::now());
  }

  // A registry that cannot be opened must not stop the robot: not being
  // visible in a viewer is a far smaller failure than not driving.
  try {
    auto& registration =
        s.registration_.emplace(introspect::NodeRegistration::Identity{
            .name = kNodeName,
            .target = kNodeTarget,
            .session_id = s.session_id_,
            .flags = s.simulation_ ? introspect::kFlagSimulation : 0u,
        });
    registration.publish(s.introspection_manifest_, s.EndpointAttributes());
  } catch (const std::exception& e) {
    std::fprintf(stderr, "hardware_node: node registry unavailable: %s\n",
                 e.what());
  }
  // The log marks the row as a gap opens (kFlagLogGap), not at the next
  // full registry sample, so a bridge killed during a gap is marked. Set on
  // this thread, which also makes every record, before the first one;
  // registration_ is declared before log_, so the row outlives the writer.
  if (s.log_ && s.registration_) {
    const introspect::NodeRegistration::FlagsWord row =
        s.registration_->flags_word();
    s.log_->set_gap_flags({.flags = row.flags,
                           .bit = introspect::kFlagLogGap,
                           .owner = row.generation,
                           .expected = row.claimed});
  }
}

std::vector<introspect::EndpointAttribute>
HardwareNode::Impl::EndpointAttributes() const {
  std::vector<introspect::EndpointAttribute> attributes = {
      // The command's consumer is the RoboRIO, across UDP. The shared-memory
      // copy exists so a viewer or a log can see what was sent; it is not how
      // the command is delivered, and nothing in shared memory ever subscribes
      // to it.
      {kCommandTopic, introspect::naming::kSourceFlagExternal},
  };
  if (robot_config_.studio.allow_disabled_writes) {
    attributes.push_back({::tuning::topics::kMotorCommand,
                          introspect::naming::kSourceFlagOptional});
  }
  return attributes;
}

introspect::Description HardwareNode::Describe() {
  impl_->BuildIntrospectionManifest();
  return introspect::DescribeManifest(kNodeName, kNodeTarget,
                                      impl_->introspection_manifest_, MAX_SLOTS,
                                      impl_->EndpointAttributes());
}

void HardwareNode::Impl::BuildIntrospectionManifest() {
  introspection_manifest_.clear();

  const auto add = [this]<class M>(event::SourceKind kind,
                                   const std::string& name) {
    const auto id = static_cast<std::uint16_t>(introspection_manifest_.size());
    introspection_manifest_.push_back({
        .id = id,
        .kind = kind,
        .name = name,
        .message_bytes = static_cast<std::uint32_t>(sizeof(M)),
        .alignment = static_cast<std::uint32_t>(alignof(M)),
        .schema = schema::Of<M>(),
    });
    return static_cast<std::size_t>(id);
  };
  const auto add_packet = [&add](event::SourceKind kind,
                                 const std::string& name) {
    return add.template operator()<Packet>(kind, name);
  };

  // The fixed ends first, then one request per subsystem, so the fixed ids
  // (kStateSourceId..kStatusSourceId) do not depend on the configuration.
  add_packet(event::SourceKind::SENDER, kStateTopic);
  add_packet(event::SourceKind::SENDER, kCommandTopic);
  add_packet(event::SourceKind::SENDER, kDriverStationTopic);
  add.template operator()<bridge::BridgeStatus>(event::SourceKind::SENDER,
                                                bridge::topics::kStatus);

  for (auto& tracker : subsystems_) {
    tracker.source_index =
        add_packet(event::SourceKind::FETCHER, RequestTopic(tracker.name));
  }
  if (robot_config_.studio.allow_disabled_writes) {
    tuning_cmd_source_index_ =
        add.template operator()<::tuning::MotorTuningCommand>(
            event::SourceKind::WATCHER,
            std::string{::tuning::topics::kMotorCommand});
    tuning_status_source_index_ =
        add.template operator()<::tuning::MotorTuningStatus>(
            event::SourceKind::SENDER,
            std::string{::tuning::topics::kMotorStatus});
  }
}

std::uint64_t HardwareNode::Impl::DispatchCount() const {
  // Every message this node moved, which is the sum of its per-topic counters.
  // Subsystem requests belong in it: dropping them was what let the aliased
  // /hw/req/drive traffic go uncounted for as long as it did.
  std::uint64_t dispatches = states_received_ + commands_sent_ +
                             driver_station_packets_received_ +
                             statuses_published_ + tuning_commands_received_ +
                             tuning_statuses_published_;
  for (const auto& tracker : subsystems_) {
    dispatches += tracker.requests;
  }
  return dispatches;
}

void HardwareNode::Impl::RefreshLiveness() {
  if (!registration_) return;
  registration_->begin_sample();
  registration_->heartbeat();
  registration_->set_dispatch_count(DispatchCount());
  registration_->end_sample();
}

void HardwareNode::PublishIntrospection() {
  Impl& s = *impl_;
  if (!s.registration_) {
    return;
  }

  // One sample; see NodeRegistration::begin_sample.
  s.registration_->begin_sample();
  s.registration_->heartbeat();
  s.registration_->set_dispatch_count(s.DispatchCount());
  if (s.log_ && copy_log_flags_for_test) {
    s.registration_->set_recording(s.log_->failed(), s.log_->capped(),
                                   s.log_->gaps() > 0);
  }

  const auto us_to_ns = [](std::uint64_t us) -> std::int64_t {
    constexpr std::uint64_t kMaxUs =
        static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max()) /
        kNsPerUs;
    return static_cast<std::int64_t>(std::min(us, kMaxUs) * kNsPerUs);
  };
  const auto set = [&s](std::size_t index, std::uint64_t events,
                        std::uint64_t dropped, std::int64_t last_monotonic_ns,
                        std::int64_t last_latency_ns,
                        std::int64_t max_latency_ns) {
    const auto idx = static_cast<std::uint32_t>(index);
    const std::int64_t clamped_last =
        std::max<std::int64_t>(0, last_latency_ns);
    const std::int64_t peak =
        std::max({s.registration_->source_max_latency_ns(idx), clamped_last,
                  max_latency_ns});
    s.registration_->set_source(idx, events, dropped, /*sequence=*/events,
                                last_monotonic_ns, clamped_last, peak);
  };

  const std::int64_t clock_offset_us = s.clock_.accuracy_valid()
                                           ? s.clock_.bounded_offset_us()
                                           : s.clock_.offset_us();

  std::int64_t state_last_ns = 0;
  std::int64_t state_last_latency_ns = 0;
  std::int64_t state_max_latency_ns = 0;
  if (s.state_accepted_) {
    state_last_ns = us_to_ns(s.last_state_receipt_us_);
    const std::int64_t delay_us =
        static_cast<std::int64_t>(s.last_state_receipt_us_) -
        static_cast<std::int64_t>(s.last_sample_time_us_);
    const std::int64_t one_way_us =
        std::max<std::int64_t>(0, delay_us - clock_offset_us);
    state_last_latency_ns = us_to_ns(static_cast<std::uint64_t>(one_way_us));
    state_max_latency_ns =
        std::max(state_last_latency_ns, us_to_ns(s.clock_.spread_us()));
  }
  set(kStateSourceId, s.states_received_, /*dropped=*/0, state_last_ns,
      state_last_latency_ns, state_max_latency_ns);

  const std::int64_t cmd_last_ns =
      s.commands_sent_ > 0 ? us_to_ns(s.last_send_us_) : 0;
  const std::int64_t cmd_latency_ns =
      (s.commands_sent_ > 0 && s.state_accepted_ &&
       s.last_send_us_ >= s.last_state_receipt_us_)
          ? us_to_ns(s.last_send_us_ - s.last_state_receipt_us_)
          : 0;
  set(kCommandSourceId, s.commands_sent_, /*dropped=*/0, cmd_last_ns,
      cmd_latency_ns, cmd_latency_ns);

  std::int64_t ds_last_ns = 0;
  if (s.driver_station_packets_received_ > 0) {
    if (s.last_ds_sample_time_us_.has_value()) {
      const std::int64_t mapped_us =
          static_cast<std::int64_t>(*s.last_ds_sample_time_us_) +
          clock_offset_us;
      ds_last_ns = mapped_us > 0
                       ? us_to_ns(static_cast<std::uint64_t>(mapped_us))
                       : state_last_ns;
    } else {
      ds_last_ns = state_last_ns;
    }
  }
  set(kDriverStationSourceId, s.driver_station_packets_received_, /*dropped=*/0,
      ds_last_ns, /*last_latency_ns=*/0, /*max_latency_ns=*/0);

  const std::int64_t status_last_ns =
      s.statuses_published_ > 0 ? us_to_ns(s.last_status_us_) : 0;
  set(kStatusSourceId, s.statuses_published_, /*dropped=*/0, status_last_ns,
      /*last_latency_ns=*/0, /*max_latency_ns=*/0);

  for (const auto& tracker : s.subsystems_) {
    std::int64_t req_last_ns = 0;
    std::int64_t req_latency_ns = 0;
    if (tracker.merge.last_seen_us > 0) {
      req_last_ns = us_to_ns(tracker.merge.last_seen_us);
      if (tracker.merge.seen && s.state_accepted_) {
        const std::int64_t mapped_obs_us =
            static_cast<std::int64_t>(tracker.merge.last_observed_time_us) +
            clock_offset_us;
        const std::int64_t age_us = std::max<std::int64_t>(
            0, static_cast<std::int64_t>(tracker.merge.last_seen_us) -
                   mapped_obs_us);
        req_latency_ns = us_to_ns(static_cast<std::uint64_t>(age_us));
      }
    } else if (tracker.heard && tracker.silence_from_us.has_value()) {
      req_last_ns = us_to_ns(*tracker.silence_from_us);
    }
    set(tracker.source_index, tracker.requests, tracker.requests_skipped,
        req_last_ns, req_latency_ns, req_latency_ns);
  }
  if (s.robot_config_.studio.allow_disabled_writes) {
    set(s.tuning_cmd_source_index_, s.tuning_commands_received_, /*dropped=*/0,
        s.tuning_commands_received_ > 0 ? state_last_ns : 0,
        /*last_latency_ns=*/0, /*max_latency_ns=*/0);
    set(s.tuning_status_source_index_, s.tuning_statuses_published_,
        /*dropped=*/0, s.tuning_statuses_published_ > 0 ? status_last_ns : 0,
        /*last_latency_ns=*/0, /*max_latency_ns=*/0);
  }

  // The bridge's loop composes WakeChannelWait for its request-subscriber
  // wake channel: report the wake notifications its publishers failed to send
  // alongside WakeChannelWait's stalled_arms and wake_fallbacks.
  std::uint64_t wake_failures = 0;
  for (auto* publisher :
       {s.state_pub_.get(), s.cmd_pub_.get(), s.ds_pub_.get()}) {
    if (publisher != nullptr) {
      wake_failures += publisher->queue().wake_failures();
    }
  }
  if (s.status_pub_) wake_failures += s.status_pub_->queue().wake_failures();
  const event::WakeLoss wake_loss = s.wake_wait_.loss();
  s.registration_->set_wake_loss(wake_failures, wake_loss.stalled_arms,
                                 wake_loss.wake_fallbacks);
  if (memory::LateLockRefused()) {
    s.registration_->note_realtime_refused(process::kStepRingLock);
  }
  s.registration_->end_sample();
}

void HardwareNode::Impl::ReportCanBuses() const {
  const CanBusList buses = CanBuses(config_);
  std::string table;
  for (std::size_t i = 0; i < buses.count; ++i) {
    table += table.empty() ? "" : ", ";
    table += std::to_string(i) + " " + std::string{buses.names[i]};
  }
  std::fprintf(stderr, "hardware_node: /hw/status can_buses slots: %s\n",
               table.c_str());
}

void HardwareNode::Impl::ReportLogFailure() {
  if (!log_) return;
  // The writer thread creates the file, so an open failure surfaces as
  // failed(), not capture_stopped(); report either once, with its reason.
  if (!log_failure_reported_ && (log_->capture_stopped() || log_->failed())) {
    std::fprintf(stderr, "hardware_node: log capture stopped: %s\n",
                 log_->error().c_str());
    log_failure_reported_ = true;
  }
  // The first gap, once: the GAP record marks it in the log when capture
  // resumes (or at the stop).
  if (!log_gap_reported_ && log_->gaps() > 0) {
    std::fprintf(stderr,
                 "hardware_node: event log %s is dropping records (a gap; "
                 "capture resumes once the writer catches up)\n",
                 log_path_.c_str());
    log_gap_reported_ = true;
  }
}

int RunHardwareNodeMain(int argc, char** argv) {
  try {
    // No default: the framework names no robot (ARCHITECTURE.md Rule 1), so
    // --config is required. Empty means missing. Controller addressing is
    // config-driven: an explicit CLI flag wins, otherwise [robot]
    // controller_address / local_address / controller_port / local_port apply.
    std::string config_path;
    std::string remote_cli;
    std::string local_address_cli;
    uint16_t remote_port_cli = 0;
    uint16_t local_port_cli = 0;
    int duration_s = 0;
    bool simulation = false;
    uint64_t session_id = 0;
    bool describe = false;
    std::string log_path;
    uint64_t log_max_bytes = 0;
    std::chrono::nanoseconds log_window{0};

    for (int i = 1; i < argc; ++i) {
      const std::string arg = argv[i];
      if (arg == "--config" && i + 1 < argc) {
        config_path = ParseNonEmptyFlag(arg, argv[++i]);
      } else if (arg == "--remote" && i + 1 < argc) {
        remote_cli = ParseNonEmptyFlag(arg, argv[++i]);
      } else if (arg == "--local-address" && i + 1 < argc) {
        local_address_cli = ParseNonEmptyFlag(arg, argv[++i]);
      } else if (arg == "--remote-port" && i + 1 < argc) {
        remote_port_cli = talos::config::ParsePortFlag(arg, argv[++i]);
      } else if (arg == "--local-port" && i + 1 < argc) {
        local_port_cli = talos::config::ParsePortFlag(arg, argv[++i]);
      } else if (arg == "--duration-s" && i + 1 < argc) {
        duration_s = talos::config::ParseIntFlag(arg, argv[++i], 0);
      } else if (arg == "--sim") {
        simulation = true;
      } else if (arg == "--describe") {
        describe = true;
      } else if (arg == "--log" && i + 1 < argc) {
        log_path = ParseNonEmptyFlag(arg, argv[++i]);
      } else if (arg == "--log-max-bytes" && i + 1 < argc) {
        log_max_bytes = talos::config::ParseUint64Flag(arg, argv[++i]);
      } else if (arg == "--log-window-us" && i + 1 < argc) {
        log_window = talos::event::log::ParseLogWindowUs(argv[++i]);
      } else if (arg == "--session-id" && i + 1 < argc) {
        session_id = talos::config::ParseUint64Flag(arg, argv[++i]);
      } else {
        throw std::invalid_argument(kUsageMessage);
      }
    }

    if (config_path.empty()) {
      throw std::invalid_argument(kUsageMessage);
    }

    auto robot_config = talos::config::ParseRobotConfig(config_path);
    // A simulation config (its gains, bindings and travel) never reaches a
    // controller, whoever started this bridge (REQ-SAFE-40): refused before a
    // socket opens. --describe opens nothing, so the launcher's
    // --describe-only probe without --sim still answers.
    if (robot_config.simulation_only && !simulation && !describe) {
      throw std::invalid_argument(
          config_path +
          " sets [robot] simulation_only = true; hardware_node runs it only "
          "with --sim");
    }
    const std::string remote_ip =
        talos::config::ResolveControllerAddress(robot_config, remote_cli);
    const std::string resolved_local =
        talos::config::ResolveLocalAddress(robot_config, local_address_cli);
    const std::string local_ip =
        resolved_local.empty() ? std::string{kDefaultBindIp} : resolved_local;
    const uint16_t remote_port =
        talos::config::ResolveControllerPort(robot_config, remote_port_cli);
    const uint16_t local_port =
        talos::config::ResolveLocalPort(robot_config, local_port_cli);
    talos::hardware::HardwareNode node{std::move(robot_config),
                                       remote_ip,
                                       remote_port,
                                       local_port,
                                       simulation,
                                       session_id,
                                       std::move(log_path),
                                       log_max_bytes,
                                       log_window,
                                       local_ip};

    // --describe answers out of the constructor alone: no socket, no shared
    // memory, no registry slot, nothing the real node holds. That is what lets
    // the launcher ask every binary in a config what it would connect to
    // before it has started any of them, and refuse a graph whose ends do not
    // meet rather than discover it from a robot that does not move.
    if (describe) {
      std::fputs(talos::introspect::DescribeToJson(node.Describe()).c_str(),
                 stdout);
      return 0;
    }

    if (!node.Open()) {
      throw std::runtime_error(
          "failed to open hardware node network/ipc resources");
    }

    return node.Run(duration_s);
  } catch (const std::exception& e) {
    std::fprintf(stderr, "hardware_node error: %s\n", e.what());
    return 1;
  }
}

}  // namespace talos::hardware
