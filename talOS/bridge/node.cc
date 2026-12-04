#include "node.h"

#include <algorithm>
#include <cerrno>
#include <charconv>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <exception>
#include <functional>
#include <limits>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <utility>

#include "bridge/topics.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/events/os/poller.h"
#include "talOS/hardware/gate.h"
#include "talOS/introspection/names.h"
#include "talOS/memory/residency.h"
#include "talOS/process/process.h"

namespace talos::hardware {
namespace {

constexpr std::string_view kConfigRefusedEnabledReason =
    "disable to accept the new configuration";

uint64_t ElapsedUs(uint64_t now_us, uint64_t since_us) {
  return now_us > since_us ? now_us - since_us : 0;
}

uint64_t SaturatingAdd(uint64_t a, uint64_t b) {
  return b > std::numeric_limits<uint64_t>::max() - a
             ? std::numeric_limits<uint64_t>::max()
             : a + b;
}

std::string ParseNonEmptyFlag(std::string_view flag, std::string_view value) {
  if (value.empty()) {
    throw std::invalid_argument("empty value for " + std::string{flag});
  }
  return std::string{value};
}

// Forward-jump upper bound for Driver Station timestamps (`sample_time_us` and
// `mode_since_us`) within the current gateway boot, mirroring
// ClockOffsetEstimator's jitter and drift bound so a corrupt far-future packet
// cannot latch `last_ds_sample_time_us_` or downstream `DriverStationLink` for
// the rest of the boot.
bool WithinDriverStationForwardBound(uint64_t timestamp_us,
                                     uint64_t last_state_sample_us,
                                     uint64_t last_state_receipt_us,
                                     int64_t min_offset_us, uint64_t now_us) {
  if (timestamp_us <= last_state_sample_us) return true;
  const uint64_t sample_delta_us = timestamp_us - last_state_sample_us;
  const uint64_t receipt_delta_us = ElapsedUs(now_us, last_state_receipt_us);
  // If the latest accepted State arrived delayed relative to the promptest
  // State in clock_'s window, its one-way delay exceeds clock_.offset_us() by
  // that lag; adding it back avoids false drops on live Driver Station frames
  // arriving right after a delayed post-outage State.
  const int64_t last_delay_us =
      static_cast<int64_t>(last_state_receipt_us - last_state_sample_us);
  const uint64_t state_lag_us = last_delay_us > min_offset_us
                                    ? static_cast<uint64_t>(last_delay_us) -
                                          static_cast<uint64_t>(min_offset_us)
                                    : 0;
  const uint64_t elapsed_us = SaturatingAdd(receipt_delta_us, state_lag_us);
  const uint64_t drift_us =
      elapsed_us / ClockOffsetEstimator::kMaxClockDriftDivisor;
  const uint64_t max_delta_us = SaturatingAdd(
      elapsed_us,
      SaturatingAdd(drift_us, ClockOffsetEstimator::kMaxSampleJumpMarginUs));
  return sample_delta_us <= max_delta_us;
}

int ParseIntFlag(std::string_view flag, std::string_view value, int min_value) {
  int parsed = 0;
  const char* const end = value.data() + value.size();
  const auto [ptr, ec] = std::from_chars(value.data(), end, parsed);
  if (value.empty() || ec != std::errc{} || ptr != end || parsed < min_value) {
    throw std::invalid_argument("invalid value for " + std::string{flag} +
                                ": " + std::string{value});
  }
  return parsed;
}

uint64_t ParseUint64Flag(std::string_view flag, std::string_view value) {
  uint64_t parsed = 0;
  const char* const end = value.data() + value.size();
  const auto [ptr, ec] = std::from_chars(value.data(), end, parsed);
  if (value.empty() || ec != std::errc{} || ptr != end) {
    throw std::invalid_argument("invalid value for " + std::string{flag} +
                                ": " + std::string{value});
  }
  return parsed;
}

const char* ConfigAckStatusName(ConfigAckStatus status) {
  switch (status) {
    case ConfigAckStatus::kOk:
      return "ok";
    case ConfigAckStatus::kInvalidCrc:
      return "invalid_crc";
    case ConfigAckStatus::kMalformed:
      return "malformed";
    case ConfigAckStatus::kCeilingExceeded:
      return "ceiling_exceeded";
    case ConfigAckStatus::kBackendFailed:
      return "backend_failed";
  }
  return "unknown";
}

// Whether a subsystem's partial request drives no actuator: every addressed
// motor is kNeutral with valid slot and zero demand and feedforward, every
// digital output is false, and every PWM output is kOff (a pulse of 0 is the
// centre pulse, which drives). Mirrors Gateway's DrivesNothing for a single
// subsystem's partial request.
bool RequestDrivesNothing(const Command& partial) {
  for (std::size_t i = 0; i < partial.count; ++i) {
    const auto& r = partial.motors[i];
    if (r.mode != Mode::kNeutral || r.slot > 2 || r.demand != 0.0 ||
        r.feedforward_v != 0.0) {
      return false;
    }
  }
  for (std::size_t i = 0; i < partial.digital_output_count; ++i) {
    if (partial.digital_outputs[i].value) {
      return false;
    }
  }
  for (std::size_t i = 0; i < partial.pwm_output_count; ++i) {
    if (partial.pwm_outputs[i].mode != PwmMode::kOff) {
      return false;
    }
  }
  return true;
}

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

// /hw/status is read by talos::Node subscribers, which open every slot at
// 8-byte alignment (talos::kMessageAlignment). ipc::Publisher lays the slot out
// at alignof(Message), so the two agree only while this holds.
static_assert(alignof(bridge::BridgeStatus) == 8);
static_assert(sizeof(bridge::BridgeStatus) == 304,
              "BridgeStatus size changed; update docs/DATA_FLOW.md");
// Each actuator-owning subsystem owns at least one such device.
static_assert(kMaxMotors + kMaxDigitalOutputs + kMaxPwmOutputs <= 32,
              "BridgeStatus masks are 32 bits wide");

HardwareNode::HardwareNode(config::RobotConfig robot_config,
                           std::string remote_ip, uint16_t remote_port,
                           uint16_t local_port, bool simulation,
                           uint64_t session_id, std::string log_path,
                           uint64_t log_max_bytes,
                           std::chrono::nanoseconds log_window,
                           std::string local_ip)
    : robot_config_{std::move(robot_config)},
      config_{robot_config_.hardware},
      remote_ip_{std::move(remote_ip)},
      local_ip_{local_ip.empty() ? std::string{"0.0.0.0"}
                                 : std::move(local_ip)},
      remote_port_{remote_port},
      local_port_{local_port},
      simulation_{simulation},
      session_id_{session_id},
      log_path_{std::move(log_path)},
      log_max_bytes_{log_max_bytes},
      log_window_{log_window} {
  if (simulation_ && remote_ip_ != "127.0.0.1") {
    throw std::invalid_argument(
        "--sim requires --remote 127.0.0.1, got --remote " + remote_ip_);
  }
  // Simulation stands in for commissioned hardware, in memory only. Nodes do
  // the same under the same --sim flag (HardwareLink), and the commissioned
  // bit is part of the config id both ends compare: the loopback address
  // alone must not decide it, since nodes never see the remote.
  if (simulation_) config_.commissioned = true;
  config_id_ = ConfigurationId(config_);
  config_chunks_ = CreateConfigChunks(config_);
  can_buses_ = CanBusTable{config_id_};
  // Heartbeat keeps a live-but-unchanged merge refreshing the gateway at 5x
  // margin inside the command timeout, whatever the config chose. The clamp
  // keeps steady-state traffic near the slowest actuator period (20 ms)
  // without ever approaching the timeout floor (hardware::Validate).
  heartbeat_us_ = std::clamp(config_.command_timeout_us / 5, uint32_t{5000},
                             uint32_t{20000});

  // Initialize full_cmd_ layout based on config_
  full_cmd_.config_id = config_id_;
  full_cmd_.count = static_cast<uint16_t>(config_.motors.size());
  for (std::size_t i = 0; i < config_.motors.size(); ++i) {
    full_cmd_.motors[i].id = config_.motors[i].id;
    full_cmd_.motors[i].mode = Mode::kNeutral;
    full_cmd_.motors[i].slot = 0;
    full_cmd_.motors[i].demand = 0.0;
    full_cmd_.motors[i].feedforward_v = 0.0;
  }
  full_cmd_.digital_output_count =
      static_cast<uint16_t>(config_.digital_outputs.size());
  for (std::size_t i = 0; i < config_.digital_outputs.size(); ++i) {
    full_cmd_.digital_outputs[i].id = config_.digital_outputs[i].id;
    full_cmd_.digital_outputs[i].value = false;
  }
  full_cmd_.pwm_output_count =
      static_cast<uint16_t>(config_.pwm_outputs.size());
  for (std::size_t i = 0; i < config_.pwm_outputs.size(); ++i) {
    full_cmd_.pwm_outputs[i] = PwmRequest{.id = config_.pwm_outputs[i].id};
  }

  // Setup subsystem trackers. Input-only subsystems own no actuators, so they
  // publish nothing under kRequestTopicPrefix and have nothing to neutralize.
  for (const auto& [name, devs] : robot_config_.subsystems) {
    if (!devs.owns_actuators()) continue;
    SubsystemTracker tracker;
    tracker.name = name;
    tracker.devices = devs;
    tracker.period_us = config_.period_us;
    if (const auto* tbl = robot_config_.GetSubsystemTable(name)) {
      tracker.period_us = static_cast<uint32_t>(
          (*tbl)["period_us"].value_or(config_.period_us));
    }
    tracker.merge.timeout_us =
        OwnerTimeoutUs(tracker.period_us, config_.command_timeout_us);
    subsystems_[name] = std::move(tracker);
  }
  IndexActuators();
}

void HardwareNode::IndexActuators() {
  const auto index = [](auto& table, const auto& entries, uint16_t count) {
    table.clear();
    for (uint16_t j = 0; j < count; ++j) table.try_emplace(entries[j].id, j);
  };
  index(motor_index_, full_cmd_.motors, full_cmd_.count);
  index(digital_output_index_, full_cmd_.digital_outputs,
        full_cmd_.digital_output_count);
  index(pwm_output_index_, full_cmd_.pwm_outputs, full_cmd_.pwm_output_count);

  const auto slots = [](std::vector<uint16_t>& out, const auto& table,
                        const std::vector<uint16_t>& ids) {
    out.clear();
    for (auto id : ids) {
      if (auto it = table.find(id); it != table.end()) {
        out.push_back(it->second);
      }
    }
  };
  for (auto& [name, tracker] : subsystems_) {
    slots(tracker.motor_slots, motor_index_, tracker.devices.motors);
    slots(tracker.digital_output_slots, digital_output_index_,
          tracker.devices.digital_outputs);
    slots(tracker.pwm_output_slots, pwm_output_index_,
          tracker.devices.pwm_outputs);
  }
}

bool HardwareNode::Open() {
  const char* const bind_ip = local_ip_.empty() ? "0.0.0.0" : local_ip_.c_str();
  errno = 0;
  const protocol::UdpStatus status =
      peer_.Open(bind_ip, local_port_, remote_ip_.c_str(), remote_port_);
  if (status != protocol::UdpStatus::kOk) {
    const int err = errno;
    const bool local_pinned = std::string_view{bind_ip} != "0.0.0.0";
    const bool address_absent = status == protocol::UdpStatus::kSocketError &&
                                (err == EADDRNOTAVAIL || err == ENETUNREACH);
    if (local_pinned && address_absent) {
      socket_lost_ = true;
      socket_never_opened_ = true;
      reopen_attempted_ = false;
      std::fprintf(
          stderr,
          "hardware_node: local address %s:%u unavailable (%s, errno %d); "
          "retrying every %llu us until the interface comes up\n",
          bind_ip, static_cast<unsigned>(local_port_), std::strerror(err), err,
          static_cast<unsigned long long>(kReopenRetryUs));
      OpenTopics();
      return true;
    }
    if (err != 0) {
      std::fprintf(stderr,
                   "hardware_node: failed to open UDP socket %s:%u -> "
                   "%s:%u (%s: %s)\n",
                   bind_ip, static_cast<unsigned>(local_port_),
                   remote_ip_.c_str(), static_cast<unsigned>(remote_port_),
                   protocol::UdpStatusName(status), std::strerror(err));
    } else {
      std::fprintf(
          stderr,
          "hardware_node: failed to open UDP socket %s:%u -> %s:%u (%s)\n",
          bind_ip, static_cast<unsigned>(local_port_), remote_ip_.c_str(),
          static_cast<unsigned>(remote_port_), protocol::UdpStatusName(status));
    }
    return false;
  }
  socket_never_opened_ = false;
  OpenTopics();
  return true;
}

void HardwareNode::OpenTopics() {
  ReportCanBuses();
  state_pub_ =
      std::make_unique<ipc::Publisher<talos::hardware::Packet>>(kStateTopic);
  cmd_pub_ =
      std::make_unique<ipc::Publisher<talos::hardware::Packet>>(kCommandTopic);
  ds_pub_ = std::make_unique<ipc::Publisher<talos::hardware::Packet>>(
      kDriverStationTopic);
  status_pub_ = std::make_unique<ipc::Publisher<bridge::BridgeStatus>>(
      bridge::topics::kStatus);

  for (auto& [name, tracker] : subsystems_) {
    tracker.subscriber =
        std::make_unique<ipc::Subscriber<talos::hardware::Packet>>(
            RequestTopic(name),
            RTMSOptions{OverflowPolicy::OVERWRITE_OLDEST, ReadMode::LATEST});
  }

  BuildIntrospectionManifest();
  if (!log_path_.empty()) {
    event::log::LogWriter::Options options;
    options.max_bytes = log_max_bytes_;
    options.window = log_window_;
    if (log_options_for_test) log_options_for_test(options);
    log_ = std::make_unique<event::log::LogWriter>(log_path_, kNodeName,
                                                   options, session_id_);
    log_->start(introspection_manifest_, event::Poller::now());
  }

  // A registry that cannot be opened must not stop the robot: not being
  // visible in a viewer is a far smaller failure than not driving.
  try {
    auto& registration =
        registration_.emplace(introspect::NodeRegistration::Identity{
            .name = kNodeName,
            .target = kNodeTarget,
            .session_id = session_id_,
            .flags = simulation_ ? introspect::kFlagSimulation : 0u,
        });
    registration.publish(introspection_manifest_, EndpointAttributes());
  } catch (const std::exception& e) {
    std::fprintf(stderr, "hardware_node: node registry unavailable: %s\n",
                 e.what());
  }
  // The log marks the row as a gap opens (kFlagLogGap), not at the next
  // full registry sample, so a bridge killed during a gap is marked. Set on
  // this thread, which also makes every record, before the first one;
  // registration_ is declared before log_, so the row outlives the writer.
  if (log_ && registration_) {
    const introspect::NodeRegistration::FlagsWord row =
        registration_->flags_word();
    log_->set_gap_flags({.flags = row.flags,
                         .bit = introspect::kFlagLogGap,
                         .owner = row.generation,
                         .expected = row.claimed});
  }
}

const std::vector<introspect::EndpointAttribute>&
HardwareNode::EndpointAttributes() {
  static const std::vector<introspect::EndpointAttribute> kAttributes = {
      // The command's consumer is the RoboRIO, across UDP. The shared-memory
      // copy exists so a viewer or a log can see what was sent; it is not how
      // the command is delivered, and nothing in shared memory ever subscribes
      // to it.
      {kCommandTopic, introspect::naming::kSourceFlagExternal},
  };
  return kAttributes;
}

introspect::Description HardwareNode::Describe() {
  BuildIntrospectionManifest();
  return introspect::DescribeManifest(kNodeName, kNodeTarget,
                                      introspection_manifest_, MAX_SLOTS,
                                      EndpointAttributes());
}

void HardwareNode::BuildIntrospectionManifest() {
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
  // (PublishIntrospection's 0..3) do not depend on the configuration.
  add_packet(event::SourceKind::SENDER, kStateTopic);
  add_packet(event::SourceKind::SENDER, kCommandTopic);
  add_packet(event::SourceKind::SENDER, kDriverStationTopic);
  add.template operator()<bridge::BridgeStatus>(event::SourceKind::SENDER,
                                                bridge::topics::kStatus);

  for (auto& [name, tracker] : subsystems_) {
    tracker.source_index =
        add_packet(event::SourceKind::FETCHER, RequestTopic(name));
  }
}

std::uint64_t HardwareNode::DispatchCount() const {
  // Every message this node moved, which is the sum of its per-topic counters.
  // Subsystem requests belong in it: dropping them was what let the aliased
  // /hw/req/drive traffic go uncounted for as long as it did.
  std::uint64_t dispatches = states_received_ + commands_sent_ +
                             driver_station_packets_received_ +
                             statuses_published_;
  for (const auto& [name, tracker] : subsystems_) {
    dispatches += tracker.requests;
  }
  return dispatches;
}

void HardwareNode::RefreshLiveness() {
  if (!registration_) return;
  registration_->begin_sample();
  registration_->heartbeat();
  registration_->set_dispatch_count(DispatchCount());
  registration_->end_sample();
}

void HardwareNode::PublishIntrospection() {
  if (!registration_) {
    return;
  }

  // One sample; see NodeRegistration::begin_sample.
  registration_->begin_sample();
  registration_->heartbeat();
  registration_->set_dispatch_count(DispatchCount());
  if (log_ && copy_log_flags_for_test) {
    registration_->set_recording(log_->failed(), log_->capped(),
                                 log_->gaps() > 0);
  }

  const auto set = [this](std::size_t index, std::uint64_t events,
                          std::uint64_t dropped = 0) {
    registration_->set_source(static_cast<std::uint32_t>(index), events,
                              dropped, /*sequence=*/events,
                              /*last_monotonic_ns=*/0, /*last_latency_ns=*/0,
                              /*max_latency_ns=*/0);
  };

  set(0, states_received_);
  set(1, commands_sent_);
  set(2, driver_station_packets_received_);
  set(3, statuses_published_);
  for (const auto& [name, tracker] : subsystems_) {
    set(tracker.source_index, tracker.requests, tracker.requests_skipped);
  }

  // The bridge's loop composes WakeChannelWait for its request-subscriber
  // wake channel: report the wake notifications its publishers failed to send
  // alongside WakeChannelWait's stalled_arms and wake_fallbacks.
  std::uint64_t wake_failures = 0;
  for (auto* publisher : {state_pub_.get(), cmd_pub_.get(), ds_pub_.get()}) {
    if (publisher != nullptr)
      wake_failures += publisher->queue().wake_failures();
  }
  if (status_pub_) wake_failures += status_pub_->queue().wake_failures();
  const event::WakeLoss wake_loss = wake_wait_.loss();
  registration_->set_wake_loss(wake_failures, wake_loss.stalled_arms,
                               wake_loss.wake_fallbacks);
  if (memory::LateLockRefused()) {
    registration_->note_realtime_refused(process::kStepRingLock);
  }
  registration_->end_sample();
}

void HardwareNode::PushConfig(uint64_t now_us) {
  for (const auto& chunk : config_chunks_) {
    SendToGateway(protocol::FrameType::kHardwareConfig, now_us, chunk.data(),
                  chunk.size());
    if (!peer_.IsOpen() && frame_sink_.send == nullptr) break;
  }
  last_push_time_us_ = now_us;
}

protocol::UdpStatus HardwareNode::SendToGateway(protocol::FrameType type,
                                                uint64_t now_us,
                                                const void* payload,
                                                std::size_t payload_size) {
  if (frame_sink_.send != nullptr) {
    frame_sink_.send(frame_sink_.context, type, now_us,
                     {static_cast<const uint8_t*>(payload),
                      payload == nullptr ? 0 : payload_size});
    return protocol::UdpStatus::kOk;
  }
  if (!peer_.IsOpen()) return protocol::UdpStatus::kSocketError;
  int error = seams_.send_error != nullptr ? seams_.send_error() : 0;
  const protocol::UdpStatus status =
      error != 0 ? protocol::UdpStatus::kSocketError
                 : peer_.SendFrame(type, 0, now_us, payload, payload_size);
  if (status == protocol::UdpStatus::kOk) {
    // Half of what ends an outage; a datagram from the gateway is the other.
    if (socket_lost_) outage_socket_sent_ = true;
    return status;
  }
  if (status != protocol::UdpStatus::kSocketError) return status;
  if (error == 0) error = peer_.stats().last_send_error;
  ++socket_counters_.send_failures;
  socket_counters_.last_send_error = error;
  if (!protocol::SendErrorNeedsNewSocket(error)) return status;
  if (poller_) poller_->remove_fd(peer_.NativeFd());
  peer_.Close();
  if (!socket_lost_) {
    socket_lost_ = true;
    std::fprintf(stderr,
                 "hardware_node: the UDP socket to the gateway cannot send "
                 "(%s); replacing it, nothing is sent until then\n",
                 std::strerror(error));
  }
  return status;
}

void HardwareNode::ReopenSocket(uint64_t now_us) {
  if (peer_.IsOpen() || !socket_lost_) return;
  if (reopen_attempted_ && ElapsedUs(now_us, last_reopen_us_) < kReopenRetryUs)
    return;
  reopen_attempted_ = true;
  last_reopen_us_ = now_us;
  ++socket_counters_.reopen_attempts;
  const char* const bind_ip = local_ip_.empty() ? "0.0.0.0" : local_ip_.c_str();
  // A failure (address still absent, port taken meanwhile, out of descriptors)
  // is retried kReopenRetryUs later.
  const protocol::UdpStatus status =
      socket_never_opened_
          ? peer_.Open(bind_ip, local_port_, remote_ip_.c_str(), remote_port_)
          : peer_.Reopen();
  if (status != protocol::UdpStatus::kOk) return;
  // The outage goes on until this socket has both sent and heard the gateway.
  outage_socket_sent_ = false;
  if (socket_never_opened_) {
    socket_never_opened_ = false;
    std::fprintf(stderr, "hardware_node: UDP socket %s:%u -> %s:%u open\n",
                 bind_ip, static_cast<unsigned>(local_port_),
                 remote_ip_.c_str(), static_cast<unsigned>(remote_port_));
  } else {
    ++socket_counters_.reopens;
  }
  if (!poller_) return;
  try {
    if (peer_.NativeFd() < 0) {
      throw std::runtime_error("the UDP socket has no fd");
    }
    poller_->add_fd(peer_.NativeFd());
  } catch (const std::exception& e) {
    FallBackToPolling(e.what());
  }
}

void HardwareNode::Tick(uint64_t now_us) {
  TickWithBudget(now_us, kReceiveBudget);
}

void HardwareNode::TickWithBudget(uint64_t now_us, int receive_budget) {
  tick_datagrams_ = 0;
  tick_requests_ = 0;
  ReopenSocket(now_us);
  // Tick's timestamp precedes socket reads. Complete the previous tick's
  // exchange now, so the upper endpoint is definitely after receipt (Run()
  // ticks again at once for it: NextDutyUs).
  if (pending_probe_send_us_ != 0) {
    clock_.ObserveExchange(pending_probe_boot_id_, pending_probe_send_us_,
                           pending_probe_sample_us_, now_us);
    pending_probe_send_us_ = 0;
    probe_waiting_ = false;
  }
  if ((!probe_waiting_ &&
       (last_probe_send_us_ == 0 ||
        ElapsedUs(now_us, last_probe_send_us_) >= kProbePeriodUs)) ||
      (probe_waiting_ &&
       ElapsedUs(now_us, last_probe_send_us_) > ProbeRetryUs(now_us))) {
    if (SendToGateway(protocol::FrameType::kClockProbe, now_us, nullptr, 0) ==
        protocol::UdpStatus::kOk) {
      last_probe_send_us_ = now_us;
      probe_waiting_ = true;
      recent_probes_us_[next_recent_probe_] = now_us;
      next_recent_probe_ = (next_recent_probe_ + 1) % kRecentProbes;
    }
  }
  // 1. Process incoming UDP frames from Gateway, at most `limit`
  // (min(kReceiveBudget, remaining window datagram budget) under Pass()), so
  // a burst delays rather than stalls the merge below and never exceeds
  // kDatagramBudget in a kCpuWindowUs window (REQ-RT-20).
  const int limit = std::clamp(receive_budget, 0, kReceiveBudget);
  // When window budget is spent (limit == 0), Pass() throttles via its budget
  // branch rather than retrying immediately on tick_receive_capped_.
  bool hit_receive_cap = limit > 0;
  for (int i = 0; i < limit; ++i) {
    // Closed (SocketCounters), maybe by a State's config push: nothing to
    // read.
    if (!peer_.IsOpen()) {
      hit_receive_cap = false;
      break;
    }
    protocol::DecodedFrame frame;
    int recv_error = seams_.recv_error != nullptr ? seams_.recv_error() : 0;
    const auto status = recv_error != 0 ? protocol::UdpStatus::kSocketError
                                        : peer_.TryReceive(&frame);
    if (status == protocol::UdpStatus::kWouldBlock) {
      hit_receive_cap = false;
      break;
    }
    // A datagram consumed, decodable or not. A socket error need not have
    // consumed one, so a loop of them is not input.
    if (status == protocol::UdpStatus::kOk ||
        status == protocol::UdpStatus::kDecodeError) {
      ++tick_datagrams_;
    }
    if (status == protocol::UdpStatus::kSocketError) {
      if (recv_error == 0) recv_error = peer_.stats().last_recv_error;
      ++socket_counters_.recv_failures;
      socket_counters_.last_recv_error = recv_error;
      if (protocol::ReceiveErrorNeedsNewSocket(recv_error)) {
        if (poller_ && peer_.NativeFd() >= 0) {
          poller_->remove_fd(peer_.NativeFd());
        }
        peer_.Close();
        if (!socket_lost_) {
          socket_lost_ = true;
          std::fprintf(stderr,
                       "hardware_node: the UDP socket to the gateway cannot "
                       "receive (%s); replacing it, nothing is sent until "
                       "then\n",
                       std::strerror(recv_error));
        }
        hit_receive_cap = false;
        break;
      }
      continue;
    }
    if (status == protocol::UdpStatus::kDecodeError &&
        peer_.stats().last_decode_status ==
            protocol::DecodeStatus::kUnsupportedVersion) {
      last_version_mismatch_us_ = now_us;
      mismatched_protocol_version_ = peer_.stats().last_unsupported_version;
      // Once per mismatch: a stale RoboRIO program floods every tick.
      if (!version_mismatch_logged_) {
        std::fprintf(
            stderr,
            "hardware_node: the gateway speaks protocol %u, this "
            "build %u; deploy the RoboRIO program from this build\n",
            static_cast<unsigned>(peer_.stats().last_unsupported_version),
            static_cast<unsigned>(protocol::kProtocolVersion));
        version_mismatch_logged_ = true;
      }
      continue;
    }
    if (status != protocol::UdpStatus::kOk) continue;
    if (socket_lost_ && outage_socket_sent_) {
      // The socket has sent and heard the gateway: the outage ends, and the
      // next loss gets its first reopen attempt at once. Not on a send
      // alone: a route that fails each receive after a successful send
      // (ICMP net unreachable) would then be reopened on every send.
      socket_lost_ = false;
      reopen_attempted_ = false;
      std::fprintf(stderr,
                   "hardware_node: the UDP socket to the gateway works again "
                   "(%llu reopened so far)\n",
                   static_cast<unsigned long long>(socket_counters_.reopens));
    }
    version_mismatch_logged_ = false;
    last_version_mismatch_us_.reset();
    mismatched_protocol_version_ = 0;

    HandleGatewayFrame(frame, now_us);
  }
  // Only request an immediate follow-up pass when the cap actually stopped a
  // burst of received datagrams; a loop of transient socket errors with zero
  // datagrams consumed must not busy-spin Pass() into CPU throttling.
  tick_receive_capped_ = hit_receive_cap && tick_datagrams_ > 0;

  // Refresh link readiness before evaluating owner silence in case no State
  // arrived and the last accepted State has gone stale.
  UpdateLinkReady(now_us);

  // 2. Read subsystem requests and perform timeout neutralization
  bool any_subsystem_active = false;
  for (auto& [name, tracker] : subsystems_) {
    // An owner-timeout episode starts on OwnerSilent's rising edge. Taken
    // before the read, so an episode the request read below ends is
    // counted even when no Tick fell inside it.
    const bool silent = OwnerSilent(tracker, now_us);
    if (silent && !tracker.silent) ++tracker.timeouts;
    tracker.silent = silent;

    std::optional<ipc::Received<talos::hardware::Packet>> received;
    if (tracker.subscriber) received = tracker.subscriber->read_next();

    if (received) {
      ++tracker.requests;
      ++tick_requests_;
      tracker.stall_guard.reset();
      tracker.requests_skipped += received->dropped;
      // Heard from its first request, accepted, refused or undecodable
      // alike: the topic is this subsystem's alone, written only by its
      // node's devices-layer flush (talOS/NAMING.md "Topics"). Until one is
      // accepted its silence counts from this one.
      if (!tracker.heard) {
        tracker.heard = true;
        tracker.silence_from_us = now_us;
        tracker.transition_since_accepted = false;
      }
      Command partial{};
      if (Decode(received->message.bytes(), partial)) {
        // Trust gates, in this order: an obsolete request must never merge,
        // and a current one must still own every device it addresses. Either
        // rejection drops the whole request without proving liveness, so a
        // stream of bad requests still times the subsystem out, in the merge
        // and on /hw/status alike.
        if (!HasRequestIdentity(tracker, partial)) {
          // A superseded all-neutral request racing a controller transition
          // (e.g. an enable edge) before any request is accepted in the new
          // epoch is still dropped without merging or refreshing silence, but
          // does not increment identity_rejected_ (REQ-OPS-20).
          if (!IsSupersededNeutral(tracker, partial)) {
            ++identity_rejected_;
          }
        } else if (!OwnsRequestDevices(tracker, partial)) {
          ++ownership_rejected_;
        } else {
          // A request replaces this subsystem's whole desired output, not
          // just the addressed devices. Omitted outputs are neutral.
          for (auto j : tracker.motor_slots) {
            full_cmd_.motors[j] = MotorRequest{.id = full_cmd_.motors[j].id};
          }
          for (auto j : tracker.digital_output_slots) {
            full_cmd_.digital_outputs[j].value = false;
          }
          for (auto j : tracker.pwm_output_slots) {
            full_cmd_.pwm_outputs[j] =
                PwmRequest{.id = full_cmd_.pwm_outputs[j].id};
          }
          for (std::size_t i = 0; i < partial.count; ++i) {
            const auto& pm = partial.motors[i];
            if (auto it = motor_index_.find(pm.id); it != motor_index_.end()) {
              full_cmd_.motors[it->second] = pm;
            }
          }
          for (std::size_t i = 0; i < partial.digital_output_count; ++i) {
            const auto& pd = partial.digital_outputs[i];
            if (auto it = digital_output_index_.find(pd.id);
                it != digital_output_index_.end()) {
              full_cmd_.digital_outputs[it->second] = pd;
            }
          }
          for (std::size_t i = 0; i < partial.pwm_output_count; ++i) {
            const auto& pp = partial.pwm_outputs[i];
            if (auto it = pwm_output_index_.find(pp.id);
                it != pwm_output_index_.end()) {
              full_cmd_.pwm_outputs[it->second] = pp;
            }
          }
          // Adopt the request's identity words. The outgoing command carries
          // the observation its content was built from, never a fresher one.
          // The merged observed header is the minimum over active subsystems
          // (recomputed below), so one subsystem cannot refresh another's
          // stale demand.
          full_cmd_.config_id = partial.config_id;
          full_cmd_.boot_id = partial.boot_id;
          full_cmd_.epoch = partial.epoch;
          tracker.merge.Accept(now_us, partial.observed_time_us);
          tracker.silence_from_us = now_us;
          tracker.transition_since_accepted = false;
          tracker.silent = false;
        }
      }
    }

    // Owner timeout, on the bridge clock since the last accepted request.
    if (tracker.merge.Expire(now_us)) {
      // Neutralize actuators owned by this subsystem
      for (auto j : tracker.motor_slots) {
        full_cmd_.motors[j] = MotorRequest{.id = full_cmd_.motors[j].id};
      }
      for (auto j : tracker.digital_output_slots) {
        full_cmd_.digital_outputs[j].value = false;
      }
      for (auto j : tracker.pwm_output_slots) {
        full_cmd_.pwm_outputs[j] =
            PwmRequest{.id = full_cmd_.pwm_outputs[j].id};
      }
    } else {
      any_subsystem_active = true;
    }
  }

  // The merged observation is the oldest demand still driving the command:
  // the minimum accepted observed_time_us over live subsystems. A fresh
  // subsystem must not make a quiet one's cached demand look current, and a
  // timed-out subsystem stops pinning the merge once neutralized.
  {
    if (const auto merged = MergedObservationUs(
            subsystems_, [](const auto& entry) -> const MergeOwner& {
              return entry.second.merge;
            })) {
      full_cmd_.observed_time_us = *merged;
    }
    if (!any_subsystem_active && last_sent_had_active_subsystem_) {
      full_cmd_.observed_time_us = latest_state_.sample_time_us;
    }
  }

  // 3. Send unified command if we have observed state. Active demands retain
  // their request observation; only the final timeout's fully neutral command
  // adopts the latest state so the gateway accepts it. Publication is
  // change-driven with a bounded heartbeat (CommandDueUs): a request that
  // changes the merge sends at once, except that while the gateway cannot
  // take a command a new observation alone waits for the heartbeat, and an
  // unchanged merge resends only when the heartbeat elapses. The gateway's
  // 100 ms timeout keeps 5x margin over the heartbeat. Subsystem timeouts
  // neutralize through the merge, and a changed demand always sends
  // immediately.
  if (last_boot_id_ != 0 &&
      (any_subsystem_active || last_sent_had_active_subsystem_)) {
    if (now_us >= CommandDueUs(now_us)) {
      talos::hardware::Packet cmd_pkt{};
      cmd_pkt.size = static_cast<uint32_t>(Encode(full_cmd_, cmd_pkt.data));
      if (cmd_pkt.size > 0) {
        if (SendToGateway(protocol::FrameType::kHardwareCommand, now_us,
                          cmd_pkt.data.data(),
                          cmd_pkt.size) == protocol::UdpStatus::kOk) {
          if (cmd_pub_) Publish(*cmd_pub_, 1, cmd_pkt, now_us);
          ++commands_sent_;
          last_sent_cmd_ = full_cmd_;
          last_send_us_ = now_us;
          have_last_sent_ = true;
          last_sent_had_active_subsystem_ = any_subsystem_active;
        }
      }
    }
  }

  // 4. Bridge health, on the bridge clock. A State re-selects the clock
  // exchange as it arrives; through link silence this does, so after every
  // Tick the mapping rests on no exchange older than its lifetime at now_us,
  // and the status below never vouches for one. No wake of its own: the
  // status deadline (NextDutyUs) is when anyone can see the change.
  clock_.Expire(now_us);
  if (status_pub_ && (statuses_published_ == 0 ||
                      ElapsedUs(now_us, last_status_us_) >= kStatusPeriodUs)) {
    // Source 3: /hw/status in BuildIntrospectionManifest's fixed ids.
    Publish(*status_pub_, 3, Status(now_us), now_us);
    ++statuses_published_;
    last_status_us_ = now_us;
  }
}

void HardwareNode::HandleGatewayFrame(const protocol::DecodedFrame& frame,
                                      uint64_t now_us) {
  if (frame.header.type == protocol::FrameType::kHardwareConfigAck) {
    ConfigAckPayload ack{};
    if (DecodeConfigAck({frame.payload, frame.payload_size}, ack)) {
      if (ack.config_id == config_id_) {
        if (ack.status == ConfigAckStatus::kOk) {
          is_configured_ = true;
          config_push_backoff_us_ = 50000;
          config_refusal_logged_ = false;
          last_config_refusal_status_ = ConfigAckStatus::kOk;
          last_config_refusal_reason_len_ = 0;
        } else {
          is_configured_ = false;
          config_push_backoff_us_ =
              std::min<uint64_t>(config_push_backoff_us_ * 2, 2000000);
          last_push_time_us_ = now_us;
          const std::size_t reason_len =
              ::strnlen(ack.reason, sizeof(ack.reason));
          const std::string_view reason{ack.reason, reason_len};
          const std::string_view prev_reason{last_config_refusal_reason_.data(),
                                             last_config_refusal_reason_len_};
          if (!config_refusal_logged_ ||
              ack.status != last_config_refusal_status_ ||
              reason != prev_reason) {
            if (reason_len > 0) {
              std::fprintf(stderr,
                           "hardware_node: gateway refused config (%s): %.*s\n",
                           ConfigAckStatusName(ack.status),
                           static_cast<int>(reason_len), ack.reason);
            } else {
              std::fprintf(stderr,
                           "hardware_node: gateway refused config (%s)\n",
                           ConfigAckStatusName(ack.status));
            }
            config_refusal_logged_ = true;
            last_config_refusal_status_ = ack.status;
            std::memcpy(last_config_refusal_reason_.data(), ack.reason,
                        reason_len);
            last_config_refusal_reason_len_ = reason_len;
          }
        }
      }
    }
    UpdateLinkReady(now_us);
    return;
  }

  if (frame.header.type == protocol::FrameType::kHardwareState) {
    State state;
    if (!Decode({frame.payload, frame.payload_size}, state) ||
        state.boot_id == 0) {
      // Once per stretch: a gateway sending malformed States (including a
      // zero boot_id, which no valid gateway issues and which would poison
      // BootHistory) sends them every tick, and dropping them silently looks
      // like a dead link.
      if (!state_decode_failure_logged_) {
        std::fprintf(stderr,
                     "hardware_node: dropping a State that does not decode "
                     "(%zu bytes)\n",
                     frame.payload_size);
        state_decode_failure_logged_ = true;
      }
      return;
    }
    state_decode_failure_logged_ = false;

    ++states_received_;
    // Boot admission, then the ordering and forward-jump gate, before
    // anything is touched. A State of a boot this bridge has left is dropped
    // whatever it echoes. Once a boot is current, a State of an unseen boot
    // enters it only when it echoes one of this bridge's recent clock probes
    // newer than the one the current boot was entered on
    // (AnswersRecentProbe): its gateway is the one this bridge's datagrams
    // reach now, which a stray, a forged datagram, a second gateway that
    // never received them or a gateway reached before the current one is
    // not (REQ-SAFE-11). Within the current boot the
    // clock mapping takes a State only when it is strictly newer than the
    // last accepted one without an unconfirmed jump past elapsed bridge time
    // + ClockOffsetEstimator's jitter and drift bound (a subsequent State
    // past the bound that is physically consistent with the pending
    // candidate re-syncs the anchor to recover from a stall/tail-drop;
    // duplicates and reordered frames return early without clearing the
    // candidate, while normal accepted frames or a boot change clear it). A
    // duplicate, a reordered frame (with whatever older epoch or enable edge
    // it carries), an isolated or inconsistent corrupt far-future timestamp,
    // a datagram delayed from a retired boot, or a State of an unseen boot
    // that answers no probe is dropped whole, counted in
    // clock_ignored_count: it must not advance or roll back the identity,
    // refresh freshness, invalidate healthy requests or trigger a config
    // push.
    if (!clock_.Observe(
            state.boot_id, state.sample_time_us, now_us,
            AnswersRecentProbe(state.clock_probe_time_us, now_us))) {
      if (state.boot_id != clock_.boot_id() && !clock_.retired(state.boot_id)) {
        // An unseen boot that has not answered a probe: a stray, or a real
        // reboot that has not received one yet. Probes go out every
        // kProbePeriodUs while this lasts (ProbeRetryUs), so a reboot
        // answers within a few gateway ticks. One line per episode, and at
        // most one every kUnansweredBootLogPeriodUs, so strays spaced just
        // past the timeout cannot flood the log.
        if (!UnansweredBootPending(now_us) &&
            (!unanswered_boot_logged_us_ ||
             ElapsedUs(now_us, *unanswered_boot_logged_us_) >=
                 kUnansweredBootLogPeriodUs)) {
          unanswered_boot_logged_us_ = now_us;
          std::fprintf(stderr,
                       "hardware_node: gateway boot %llu answers none of "
                       "this bridge's recent clock probes; its States are "
                       "dropped and the bridge stays on boot %llu until one "
                       "does\n",
                       static_cast<unsigned long long>(state.boot_id),
                       static_cast<unsigned long long>(clock_.boot_id()));
        }
        unanswered_boot_receipt_us_ = now_us;
      }
      return;
    }
    if (probe_waiting_ && state.clock_probe_time_us != 0 &&
        state.clock_probe_time_us == last_probe_send_us_ &&
        pending_probe_send_us_ == 0) {
      pending_probe_send_us_ = state.clock_probe_time_us;
      pending_probe_sample_us_ = state.sample_time_us;
      pending_probe_boot_id_ = state.boot_id;
    }
    // If the previous State had gone stale before this one arrived, drop
    // link_ready_ first so the UpdateLinkReady() below treats this as a link
    // recovery and restarts each owner's silence window; also clear any prior
    // config refusal from before the outage until the fresh push is answered.
    if (state_accepted_ && !StateFresh(now_us)) {
      if (link_ready_) UpdateLinkReady(now_us);
      config_refusal_logged_ = false;
      last_config_refusal_status_ = ConfigAckStatus::kOk;
      last_config_refusal_reason_len_ = 0;
    }
    last_state_receipt_us_ = now_us;
    state_accepted_ = true;
    if (state.boot_id != last_boot_id_) {
      config_push_backoff_us_ = 50000;
      config_refusal_logged_ = false;
      if (last_boot_id_ != 0) {
        last_config_refusal_status_ = ConfigAckStatus::kOk;
        last_config_refusal_reason_len_ = 0;
      }
      // The new boot's Driver Station clock restarted with it.
      last_ds_sample_time_us_.reset();
      // The boot that was waiting for an answer (if this is not it, its next
      // unanswered State starts a new episode).
      unanswered_boot_receipt_us_.reset();
      entering_probe_us_ =
          (last_boot_id_ != 0 ||
           AnswersRecentProbe(state.clock_probe_time_us, now_us))
              ? state.clock_probe_time_us
              : 0;
      ReportGatewayBuild(state);
    }
    // Configured means the current gateway boot acknowledged our config.
    // A new boot (not the first State this bridge sees, which an earlier
    // ack may precede) or a State naming another config voids it until the
    // next kOk ack; a State naming ours does not restore it, since the
    // gateway reports that id even when applying the config failed.
    const bool boot_changed =
        last_boot_id_ != 0 && state.boot_id != last_boot_id_;
    if (boot_changed || state.config_id != config_id_) {
      is_configured_ = false;
    }
    if (boot_changed || state.config_id != config_id_ || !is_configured_) {
      if (ElapsedUs(now_us, last_push_time_us_) >= config_push_backoff_us_ ||
          state.boot_id != last_boot_id_) {
        PushConfig(now_us);
      }
    }

    // Controller transition: reboot, reconfiguration, epoch bump, or an
    // enabled/fault edge (the gateway advances its epoch on disable,
    // re-enable and total feedback loss, not when that fault clears, so the
    // edge check is belt and braces).
    // Every cached merge dies here: motion resumes only on fresh subsystem
    // requests stamped with the new identity.
    const bool transition =
        (state.boot_id != last_boot_id_) || (state.config_id != config_id_) ||
        (state.epoch != last_epoch_) ||
        ((state.flags ^ last_state_flags_) & (kEnabled | kHardwareFault));
    if (transition) {
      InvalidateRequests(now_us);
    }

    last_boot_id_ = state.boot_id;
    last_epoch_ = state.epoch;
    last_sample_time_us_ = state.sample_time_us;
    last_state_flags_ = state.flags;
    latest_state_ = state;
    can_buses_.Observe(state);
    UpdateLinkReady(now_us);

    talos::hardware::Packet pkt{};
    pkt.size = static_cast<uint32_t>(Encode(state, pkt.data));
    if (state_pub_) Publish(*state_pub_, 0, pkt, now_us);
    return;
  }

  // Driver Station packets are forwarded only from the boot the accepted
  // State is in (a retired boot's delayed packet, or one from a boot whose
  // State has not arrived yet, is dropped), in strictly increasing sample
  // order within it, and with both sample_time_us and mode_since_us inside
  // the gateway clock's forward-jump bound so a corrupt far-future packet
  // cannot lock out the rest of the boot.
  if (frame.header.type == protocol::FrameType::kDriverStation) {
    driver_station::DriverStationData data{};
    if (!driver_station::Decode({frame.payload, frame.payload_size}, data) ||
        last_boot_id_ == 0 || data.boot_id != last_boot_id_ ||
        (last_ds_sample_time_us_ &&
         data.sample_time_us <= *last_ds_sample_time_us_) ||
        !WithinDriverStationForwardBound(
            data.sample_time_us, last_sample_time_us_, last_state_receipt_us_,
            clock_.offset_us(), now_us) ||
        !WithinDriverStationForwardBound(
            data.mode_since_us, last_sample_time_us_, last_state_receipt_us_,
            clock_.offset_us(), now_us)) {
      return;
    }
    last_ds_sample_time_us_ = data.sample_time_us;
    talos::hardware::Packet pkt{};
    const std::size_t n =
        std::min<std::size_t>(frame.payload_size, pkt.data.size());
    pkt.size = static_cast<uint32_t>(n);
    std::memcpy(pkt.data.data(), frame.payload, n);
    if (ds_pub_) ds_pub_->write(pkt);
    ++driver_station_packets_received_;
  }
}

// /hw/status carries the State's program value as is.
static_assert(static_cast<uint8_t>(bridge::GatewayProgram::UNKNOWN) ==
              static_cast<uint8_t>(GatewayProgram::kUnknown));
static_assert(static_cast<uint8_t>(bridge::GatewayProgram::ROBORIO) ==
              static_cast<uint8_t>(GatewayProgram::kRoboRio));
static_assert(
    static_cast<uint8_t>(bridge::GatewayProgram::ROBORIO_SIMULATION) ==
    static_cast<uint8_t>(GatewayProgram::kRoboRioSimulation));
static_assert(static_cast<uint8_t>(bridge::GatewayProgram::SIM_GATEWAY) ==
              static_cast<uint8_t>(GatewayProgram::kSimGateway));
static_assert(bridge::GatewayProgram::MAX ==
                  bridge::GatewayProgram::SIM_GATEWAY &&
              kLastGatewayProgram == GatewayProgram::kSimGateway);

bridge::BridgeStatus HardwareNode::Status(uint64_t now_us) const {
  uint32_t timed_out_mask = 0;
  uint32_t bit = 0;
  // Owners silent past their owner timeout (OwnerSilent), not the merge's
  // timed_out, which every controller transition sets until the owner's
  // next request: the mask and the alert read the same rule.
  bool owner_silent = false;
  // subsystems_ is a std::map, so this walks the names in sorted order.
  for (const auto& [name, tracker] : subsystems_) {
    if (OwnerSilent(tracker, now_us)) {
      if (bit < 32) timed_out_mask |= uint32_t{1} << bit;
      owner_silent = true;
    }
    ++bit;
  }
  uint32_t motor_fault_mask = 0;
  uint32_t forward_limit_mask = 0;
  uint32_t reverse_limit_mask = 0;
  for (std::size_t i = 0; i < config_.motors.size() && i < 32; ++i) {
    for (std::size_t j = 0; j < latest_state_.motor_count; ++j) {
      const MotorSample& sample = latest_state_.motors[j];
      if (sample.id != config_.motors[i].id) continue;
      const uint32_t motor_bit = uint32_t{1} << i;
      if (!sample.valid || MotorFaulted(sample.fault_flags)) {
        motor_fault_mask |= motor_bit;
      }
      if (!sample.valid) continue;
      if ((sample.fault_flags & kMotorForwardHardLimitFlag) != 0) {
        forward_limit_mask |= motor_bit;
      }
      if ((sample.fault_flags & kMotorReverseHardLimitFlag) != 0) {
        reverse_limit_mask |= motor_bit;
      }
    }
  }
  const uint64_t state_age_us =
      state_accepted_ ? ElapsedUs(now_us, last_state_receipt_us_) : 0;
  const bool state_fresh = StateFresh(now_us);
  const bool hardware_fault = state_fresh && is_configured_ &&
                              (last_state_flags_ & kHardwareFault) != 0;
  const bool config_refused_enabled =
      state_fresh && !is_configured_ &&
      last_config_refusal_status_ == ConfigAckStatus::kBackendFailed &&
      std::string_view{last_config_refusal_reason_.data(),
                       last_config_refusal_reason_len_} ==
          kConfigRefusedEnabledReason;
  const bool protocol_mismatch =
      last_version_mismatch_us_.has_value() &&
      now_us >= *last_version_mismatch_us_ &&
      now_us - *last_version_mismatch_us_ <= config_.command_timeout_us;
  const uint16_t mismatched_protocol_version =
      protocol_mismatch ? mismatched_protocol_version_ : uint16_t{0};
  const HealthSample& health = latest_state_.health;
  const protocol::UdpStats& udp = peer_.stats();
  bridge::BridgeStatus status{
      states_received_,
      commands_sent_,
      identity_rejected_,
      ownership_rejected_,
      driver_station_packets_received_,
      state_age_us,
      timed_out_mask,
      static_cast<uint32_t>(subsystems_.size()),
      is_configured_,
      config_.commissioned,
      /*alert_error_link_lost=*/!state_fresh,
      /*alert_error_not_configured=*/!is_configured_,
      /*alert_error_uncommissioned=*/!config_.commissioned,
      /*alert_error_motor_fault=*/motor_fault_mask != 0,
      /*alert_warning_owner_timed_out=*/owner_silent,
      /*alert_warning_brownout=*/health.valid && health.brownout,
      clock_.boot_id(),
      clock_.accuracy_valid() ? clock_.bounded_offset_us() : clock_.offset_us(),
      clock_.spread_us(),
      clock_.resets_count(),
      clock_.ignored_count(),
      static_cast<uint32_t>(clock_.window_count()),
      clock_.converged() && clock_.accuracy_valid(),
      health.valid,
      /*alert_error_hardware_fault=*/hardware_fault,
      /*alert_error_config_refused_enabled=*/config_refused_enabled,
      health.battery_v,
      health.brownout,
      /*alert_warning_can_bus_unread=*/false,  // can_buses_.Fill
      /*can_bus_count=*/0,
      /*alert_error_protocol_mismatch=*/protocol_mismatch,
      motor_fault_mask,
      forward_limit_mask,
      reverse_limit_mask,
      latest_state_.counters.rejected_command_count,
      latest_state_.counters.neutralized_motor_count,
      latest_state_.counters.apply_failure_count,
      latest_state_.counters.device_reset_count,
      static_cast<bridge::GatewayProgram>(latest_state_.build.program),
      latest_state_.build.dirty,
      protocol::kProtocolVersion,
      mismatched_protocol_version,
      latest_state_.build.revision,
      clock_.uncertainty_us(),
      clock_.round_trip_us(),
      socket_counters_.send_failures,
      socket_counters_.reopens,
      udp.sequence_gaps,
      udp.decode_failures,
      udp.send_would_block,
  };
  can_buses_.Fill(status);
  return status;
}

void HardwareNode::ReportCanBuses() const {
  const CanBusList buses = CanBuses(config_);
  std::string table;
  for (std::size_t i = 0; i < buses.count; ++i) {
    table += table.empty() ? "" : ", ";
    table += std::to_string(i) + " " + std::string{buses.names[i]};
  }
  std::fprintf(stderr, "hardware_node: /hw/status can_buses slots: %s\n",
               table.c_str());
}

void HardwareNode::ReportGatewayBuild(const State& state) {
  char revision[17] = "unknown";
  if (state.build.revision != 0) {
    std::snprintf(revision, sizeof(revision), "%016llx",
                  static_cast<unsigned long long>(state.build.revision));
  }
  std::fprintf(stderr, "hardware_node: gateway boot %llu: %s build %s%s\n",
               static_cast<unsigned long long>(state.boot_id),
               GatewayProgramName(state.build.program), revision,
               state.build.dirty ? " (dirty)" : "");
}

template <class M>
void HardwareNode::Publish(ipc::Publisher<M>& publisher, uint16_t source_id,
                           const M& message, uint64_t now_us) {
  // RTMS stamps a publication with the Poller clock when not given one; the
  // stamp is taken here so the log can carry it.
  const event::MonotonicTime published = event::Poller::now();
  const WriteStatus status = publisher.write(message, published.nanos());
  if (!log_) return;
  // The SEND record's aux is the event loop's SendStatus
  // (talOS/events/event_loop_base.h): 0 OK, 1 refused, 2 failed.
  std::uint32_t aux = 0;
  if (status.result == WriteResult::BUFFER_FULL) {
    aux = 1;
  } else if (status.result != WriteResult::SUCCESS) {
    aux = 2;
  }
  const event::Context context{
      .event_time = event::MonotonicTime::from_nanos(
          static_cast<std::int64_t>(now_us * 1000)),
      .now = published,
  };
  log_->send(context, source_id,
             std::as_bytes(std::span{&message, std::size_t{1}}), aux,
             status.sequence);
  ReportLogFailure();
}

void HardwareNode::ReportLogFailure() {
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

bool HardwareNode::AnswersRecentProbe(uint64_t echo_us, uint64_t now_us) const {
  if (echo_us == 0 || echo_us > now_us ||
      now_us - echo_us >= config_.command_timeout_us ||
      echo_us <= entering_probe_us_) {
    return false;
  }
  return std::find(recent_probes_us_.begin(), recent_probes_us_.end(),
                   echo_us) != recent_probes_us_.end();
}

bool HardwareNode::UnansweredBootPending(uint64_t now_us) const {
  return unanswered_boot_receipt_us_ &&
         ElapsedUs(now_us, *unanswered_boot_receipt_us_) <
             config_.command_timeout_us;
}

uint64_t HardwareNode::ProbeRetryUs(uint64_t now_us) const {
  return UnansweredBootPending(now_us) ? kProbePeriodUs : kProbeRetryUs;
}

bool HardwareNode::StateFresh(uint64_t now_us) const {
  if (!state_accepted_) return false;
  const uint64_t age_us =
      now_us > last_state_receipt_us_ ? now_us - last_state_receipt_us_ : 0;
  return age_us < config_.command_timeout_us;
}

void HardwareNode::UpdateLinkReady(uint64_t now_us) {
  const bool ready = state_accepted_ && is_configured_ && StateFresh(now_us);
  if (ready && !link_ready_) {
    for (auto& [name, tracker] : subsystems_) {
      tracker.silence_from_us = now_us;
      tracker.transition_since_accepted = false;
    }
  }
  link_ready_ = ready;
}

bool HardwareNode::OwnerSilent(const SubsystemTracker& tracker,
                               uint64_t now_us) const {
  if (!link_ready_ || !StateFresh(now_us) || !tracker.heard ||
      !tracker.silence_from_us) {
    return false;
  }
  const uint64_t from_us = *tracker.silence_from_us;
  return now_us > from_us && now_us - from_us > tracker.merge.timeout_us;
}

uint64_t HardwareNode::CommandDueUs(uint64_t now_us) const {
  if (!have_last_sent_) return now_us;
  bool changed = full_cmd_ != last_sent_cmd_;
  if (changed && !GatewayReady(latest_state_)) {
    Command unobserved = full_cmd_;
    unobserved.observed_time_us = last_sent_cmd_.observed_time_us;
    changed = unobserved != last_sent_cmd_;
  }
  return changed ? now_us : SaturatingAdd(last_send_us_, heartbeat_us_);
}

uint64_t HardwareNode::NextDutyUs(uint64_t now_us) const {
  // Tick completes an echoed probe with its own clock reading, taken before
  // it receives anything; the next one is the first known to follow receipt.
  if (pending_probe_send_us_ != 0) return now_us;
  uint64_t next_us = std::numeric_limits<uint64_t>::max();
  const auto due = [&next_us, now_us](uint64_t at_us) {
    next_us = std::min(
        next_us, at_us > now_us ? at_us : SaturatingAdd(now_us, kRetryUs));
  };
  // Clock probe: every kProbePeriodUs, replaced once more than ProbeRetryUs
  // goes unanswered. A closed socket's reopen stands in for it, and for the
  // command below: neither can go out before it.
  const bool socket_closed = socket_lost_ && !peer_.IsOpen();
  if (socket_closed) {
    due(reopen_attempted_ ? SaturatingAdd(last_reopen_us_, kReopenRetryUs)
                          : now_us);
  } else if (!probe_waiting_) {
    due(last_probe_send_us_ == 0
            ? now_us
            : SaturatingAdd(last_probe_send_us_, kProbePeriodUs));
  } else {
    due(SaturatingAdd(last_probe_send_us_, ProbeRetryUs(now_us) + 1));
  }
  if (status_pub_) {
    due(statuses_published_ == 0
            ? now_us
            : SaturatingAdd(last_status_us_, kStatusPeriodUs));
  }
  // Each merged owner's timeout. That some owner is merged is Tick's
  // any_subsystem_active, which with the boot gates every command.
  bool any_subsystem_active = false;
  for (const auto& [name, tracker] : subsystems_) {
    if (const auto expires_us = tracker.merge.ExpiresAtUs()) {
      due(*expires_us);
      any_subsystem_active = true;
    }
  }
  if (!socket_closed && last_boot_id_ != 0 &&
      (any_subsystem_active || last_sent_had_active_subsystem_)) {
    // Tick's own send rule: a changed merge at once, else the heartbeat.
    due(CommandDueUs(now_us));
  }
  // No config push: Tick pushes only on receiving a State, which wakes the
  // loop itself.
  return next_us;
}

HardwareNode::Wait HardwareNode::Pass(uint64_t now_us) {
  // CPU budget: the window restarts at the first pass after it ended.
  // Evaluated before TickWithBudget() so the receive loop never exceeds the
  // window's remaining kDatagramBudget (REQ-RT-20), even across staggered
  // bursts or timed duties that wake mid-window.
  if (cpu_window_passes_ == 0 || now_us < cpu_window_start_us_ ||
      now_us - cpu_window_start_us_ >= kCpuWindowUs) {
    cpu_window_start_us_ = now_us;
    cpu_window_passes_ = 0;
    cpu_window_datagrams_ = 0;
  }
  const uint64_t remaining_datagrams =
      cpu_window_datagrams_ < kDatagramBudget
          ? kDatagramBudget - cpu_window_datagrams_
          : 0;
  const int receive_budget =
      static_cast<int>(std::min<uint64_t>(kReceiveBudget, remaining_datagrams));
  TickWithBudget(now_us, receive_budget);
  ++wakeups_.passes;

  // The per-source counters four times a second, which is enough for a
  // viewer. Heartbeat and dispatch count on every pass, from this loop, as an
  // event-loop node's loop thread stores its own dispatch count at each
  // dispatch: the launcher's stall check samples it, and a sample up to
  // 250 ms old plus a short pause would read as a stall. A pass costs them a
  // few atomic stores; a wake of their own (kLivenessBackstopUs) would cost a
  // context switch.
  if (now_us >= next_introspection_us_) {
    PublishIntrospection();
    next_introspection_us_ = SaturatingAdd(now_us, kIntrospectionPeriodUs);
  } else {
    RefreshLiveness();
  }
  next_liveness_us_ = SaturatingAdd(now_us, kLivenessBackstopUs);

  // Every request subscriber is armed before the loop may sleep: a request
  // published after its arm notifies wake_wait_, and one published before it
  // fails the arm (talOS/rtms README.md "Wake channel"). Each subscriber runs
  // its own StallGuard through WakeChannelWait::arm_reader so steady UDP
  // traffic or another active subsystem cannot mask a stalled request arm.
  bool retry_immediately = tick_receive_capped_;
  for (auto& [name, tracker] : subsystems_) {
    // One without a slot cannot be armed; each Tick's read retries the
    // claim, and the longest wait bounds the time to the next Tick.
    auto* subscriber = tracker.subscriber.get();
    if (!subscriber || !subscriber->registered()) continue;
    if (wake_wait_.arm_reader(tracker.stall_guard, [this, subscriber] {
          return seams_.arm_request != nullptr ? seams_.arm_request(*subscriber)
                                               : subscriber->arm_wake();
        })) {
      retry_immediately = true;
    }
  }
  wakeups_.stalled_arms = wake_wait_.loss().stalled_arms;

  const uint64_t timed_us =
      std::min({NextDutyUs(now_us), next_liveness_us_, next_introspection_us_,
                SaturatingAdd(now_us, max_wait_us_)});

  ++cpu_window_passes_;
  cpu_window_datagrams_ += tick_datagrams_;
  if (cpu_window_passes_ >= kPassBudget ||
      cpu_window_datagrams_ >= kDatagramBudget) {
    // Spent: input waits for the window's end, a duty does not.
    ++wakeups_.throttled;
    return {
        std::min(SaturatingAdd(cpu_window_start_us_, kCpuWindowUs), timed_us),
        true};
  }

  if (retry_immediately) {
    return {now_us, false};
  }
  return {timed_us, false};
}

bool HardwareNode::OpenWaits() {
  // The loop sleeps until there is something to do: a datagram from the
  // gateway, a request on any /hw/request topic (each subscriber's slot
  // names wake_wait_), a stop, or the next time-driven duty.
  try {
    poller_.emplace();
    if (peer_.NativeFd() >= 0) {
      poller_->add_fd(peer_.NativeFd());
    } else if (!socket_lost_) {
      throw std::runtime_error("the UDP socket has no fd");
    }
    if (!wake_wait_.open(*poller_, "hardware_node: cannot wait for input",
                         static_cast<std::int64_t>(kRetryUs),
                         seams_.make_wake_receiver)) {
      CloseWaits();
      max_wait_us_ = kRetryUs;
      wakeups_.wait_fallbacks = wake_wait_.loss().wake_fallbacks;
      return false;
    }
    // A stop (SIGINT, SIGTERM, process::RequestStop) makes the stop pipe
    // readable, which ends the wait at once.
    if (const int stop_fd = talos::process::StopFd(); stop_fd >= 0) {
      poller_->add_fd(stop_fd);
    }
    for (auto& [name, tracker] : subsystems_) {
      if (tracker.subscriber) {
        tracker.subscriber->set_wake_receiver(wake_wait_.id());
      }
    }
    max_wait_us_ = kMaxWaitUs;
    return true;
  } catch (const std::exception& e) {
    FallBackToPolling(e.what());
    return false;
  }
}

void HardwareNode::FallBackToPolling(const char* reason) {
  // Out of descriptors, say: the bridge still runs, at the cost of a
  // pass every kRetryUs, as a node's loop falls back to polling.
  CloseWaits();
  max_wait_us_ = kRetryUs;
  wake_wait_.record_fallback("hardware_node: cannot wait for input", reason,
                             static_cast<std::int64_t>(kRetryUs));
  wakeups_.wait_fallbacks = wake_wait_.loss().wake_fallbacks;
}

void HardwareNode::CloseWaits() {
  for (auto& [name, tracker] : subsystems_) {
    if (tracker.subscriber) tracker.subscriber->set_wake_receiver(0);
  }
  wake_wait_.close();
  poller_.reset();
}

int HardwareNode::Run(int duration_s) {
  talos::process::InstallStopHandlers();
  // The merge runs in the highest loop tier: on Linux above every node's
  // SCHED_FIFO priority, so a busy node cannot delay the command the RoboRIO
  // is waiting for (its loop waits in epoll_pwait2, a hard hrtimer for a
  // realtime thread on PREEMPT_RT, and wakes on the RoboRIO's datagram); the
  // CPU budget (kCpuWindowUs) keeps it from starving those nodes in turn.
  // macOS has no priority among time-constraint threads, so there the
  // bridge shares that band with the control nodes and is ahead only of the
  // observers (talOS/process LoopPolicy); its kWakeBudgetUs constraint is
  // the shortest in that band. Best effort: a refusal is reported once, on
  // stderr and in the registry row, and the bridge runs unprivileged.
  // Simulation stays an ordinary process unless TALOS_REALTIME=1 asks
  // otherwise.
  talos::process::RealtimeOutcome realtime{
      .tier = talos::process::LoopTier::kBridge};
  if (talos::process::RealtimeRequested(simulation_)) {
    realtime = talos::process::ConfigureRealtime(
        {.period = std::chrono::microseconds{kWakeBudgetUs},
         .tier = realtime.tier});
  }
  if (registration_) registration_->set_realtime(realtime);
  OpenWaits();

  // The node clock (Node::now() reads the same Poller clock), not
  // std::chrono::steady_clock: on macOS the two differ by time asleep, and
  // the clock mapping on /hw/status must land in the nodes' time.
  const auto clock_us = [] {
    return static_cast<uint64_t>(event::Poller::now().nanos() / 1000);
  };
  const uint64_t start_us = clock_us();
  const uint64_t end_us =
      duration_s > 0
          ? SaturatingAdd(start_us,
                          static_cast<uint64_t>(duration_s) * 1'000'000)
          : std::numeric_limits<uint64_t>::max();
  bool woke_readable = false;
  // Set where the loop ends at --duration-s, so a stop that lands after
  // that break still counts as a run that reached its duration.
  bool reached_duration = false;
  while (!talos::process::stop_requested.load()) {
    wake_wait_.drain();
    const uint64_t now_us = clock_us();
    if (now_us >= end_us) {
      reached_duration = true;
      break;
    }
    const Wait wait = Pass(now_us);
    if (woke_readable) {
      if (tick_datagrams_ > 0) ++wakeups_.udp;
      if (tick_requests_ > 0) ++wakeups_.request;
      woke_readable = false;
    }
    const uint64_t until_us = std::min(wait.until_us, end_us);
    if (until_us <= now_us) continue;
    if (wait.ignore_input || !poller_) {
      // A sleep no datagram or request cuts short: the CPU budget is spent,
      // or there is no poller to wait on.
      std::this_thread::sleep_for(std::chrono::microseconds{until_us - now_us});
      if (!wait.ignore_input) ++wakeups_.deadline;
      continue;
    }
    if (seams_.before_wait != nullptr) seams_.before_wait();
    constexpr uint64_t kMaxPollerUs =
        static_cast<uint64_t>(std::numeric_limits<std::int64_t>::max()) / 1000;
    const auto reason = poller_->wait_until(event::MonotonicTime::from_nanos(
        static_cast<std::int64_t>(std::min(until_us, kMaxPollerUs) * 1000)));
    if (reason == event::Poller::WakeReason::DEADLINE) {
      ++wakeups_.deadline;
    } else {
      woke_readable = true;
      // A stop ends the loop at its check above. Bytes a cleared stop left
      // are read out, or the level-triggered wait would never block again.
      if (poller_->reported_readable(talos::process::StopFd())) {
        static_cast<void>(talos::process::ConsumeStopWake());
      }
    }
  }
  const uint64_t stop_us = clock_us();
  SendShutdownNeutral(stop_us);
  const uint64_t ran_us = ElapsedUs(stop_us, start_us);
  CloseWaits();
  peer_.Close();

  PublishIntrospection();
  if (registration_) registration_->mark_quiesced();

  std::printf("hardware_node: states=%llu commands=%llu\n",
              static_cast<unsigned long long>(states_received_),
              static_cast<unsigned long long>(commands_sent_));
  std::printf("hardware_node: identity_rejected=%llu ownership_rejected=%llu\n",
              static_cast<unsigned long long>(identity_rejected_),
              static_cast<unsigned long long>(ownership_rejected_));
  // timed_out= is OwnerSilent at the last Tick, as /hw/status reported it,
  // not the merge's timed_out, which every controller transition and an
  // owner never heard hold true.
  for (const auto& [name, tracker] : subsystems_) {
    std::printf(
        "hardware_node: sub=%s requests=%llu timeouts=%llu timed_out=%d\n",
        name.c_str(), static_cast<unsigned long long>(tracker.requests),
        static_cast<unsigned long long>(tracker.timeouts),
        tracker.silent ? 1 : 0);
  }
  std::printf(
      "hardware_node: passes=%llu wakeups udp=%llu request=%llu "
      "deadline=%llu throttled=%llu wait_fallbacks=%llu\n",
      static_cast<unsigned long long>(wakeups_.passes),
      static_cast<unsigned long long>(wakeups_.udp),
      static_cast<unsigned long long>(wakeups_.request),
      static_cast<unsigned long long>(wakeups_.deadline),
      static_cast<unsigned long long>(wakeups_.throttled),
      static_cast<unsigned long long>(wakeups_.wait_fallbacks));
  const protocol::UdpStats& udp = peer_.stats();
  std::printf(
      "hardware_node: send_failures=%llu socket_reopens=%llu "
      "sequence_gaps=%llu decode_failures=%llu send_would_block=%llu\n",
      static_cast<unsigned long long>(socket_counters_.send_failures),
      static_cast<unsigned long long>(socket_counters_.reopens),
      static_cast<unsigned long long>(udp.sequence_gaps),
      static_cast<unsigned long long>(udp.decode_failures),
      static_cast<unsigned long long>(udp.send_would_block));
  // A log that failed or has a gap exits 1, as RunMain does for event-loop
  // nodes.
  bool log_incomplete = false;
  if (log_) {
    // The run's EXIT, as an event loop's end_run writes: a log with it holds
    // a GAP record for every gap (the flush closes one still open), so input
    // replay judges it by them rather than refusing it as cut short.
    const event::MonotonicTime now = event::Poller::now();
    log_->finish(event::Context{
        .kind = event::EventKind::EXIT, .event_time = now, .now = now});
    log_->flush();
    ReportLogFailure();
    PublishIntrospection();
    std::printf(
        "hardware_node: recording_failed=%d recording_capped=%d "
        "recording_gaps=%llu records_lost=%llu\n",
        log_->failed(), log_->capped(),
        static_cast<unsigned long long>(log_->gaps()),
        static_cast<unsigned long long>(log_->lost_records()));
    log_incomplete = log_->incomplete();
  }
  std::fflush(stdout);
  // A run without one State never heard the controller. It says so on
  // stderr either way, beside the summary, since under the launcher the
  // exit status cannot: the launcher passes its members no --duration-s and
  // ends a bounded session by stopping every member at its own deadline,
  // and a stop exits 0 whether or not a State arrived (the controller may
  // not be up yet: a RoboRIO still booting, or a simulated gateway not
  // spawned yet). Only a run that reached its own --duration-s (a bridge run
  // directly) fails for it.
  if (states_received_ == 0) {
    std::fprintf(stderr,
                 "hardware_node warning: ended without receiving a State "
                 "from the controller at %s:%u (ran %.1f s)\n",
                 remote_ip_.c_str(), static_cast<unsigned>(remote_port_),
                 static_cast<double>(ran_us) / 1e6);
  }
  const bool unheard = states_received_ == 0 && reached_duration;
  return log_incomplete || unheard ? 1 : 0;
}

bool HardwareNode::HasRequestIdentity(const SubsystemTracker& tracker,
                                      const Command& partial) const {
  if ((state_accepted_ && latest_state_.config_id != config_id_) ||
      partial.config_id != config_id_ || partial.boot_id != last_boot_id_ ||
      partial.epoch != last_epoch_) {
    return false;
  }
  return tracker.merge.Admits(partial.observed_time_us, last_sample_time_us_,
                              config_.command_timeout_us);
}

bool HardwareNode::IsSupersededNeutral(const SubsystemTracker& tracker,
                                       const Command& partial) const {
  return (!state_accepted_ || latest_state_.config_id == config_id_) &&
         partial.config_id == config_id_ && partial.boot_id == last_boot_id_ &&
         partial.epoch != 0 && partial.epoch < last_epoch_ &&
         !tracker.merge.seen &&
         tracker.merge.Admits(partial.observed_time_us, last_sample_time_us_,
                              config_.command_timeout_us) &&
         OwnsRequestDevices(tracker, partial) && RequestDrivesNothing(partial);
}

bool HardwareNode::OwnsRequestDevices(const SubsystemTracker& tracker,
                                      const Command& partial) const {
  const auto owns = [](const auto& owned, uint16_t id) {
    return std::find(owned.begin(), owned.end(), id) != owned.end();
  };
  for (std::size_t i = 0; i < partial.count; ++i) {
    if (!owns(tracker.devices.motors, partial.motors[i].id)) return false;
  }
  for (std::size_t i = 0; i < partial.digital_output_count; ++i) {
    if (!owns(tracker.devices.digital_outputs, partial.digital_outputs[i].id)) {
      return false;
    }
  }
  for (std::size_t i = 0; i < partial.pwm_output_count; ++i) {
    if (!owns(tracker.devices.pwm_outputs, partial.pwm_outputs[i].id)) {
      return false;
    }
  }
  return true;
}

bool HardwareNode::SendShutdownNeutral(uint64_t now_us) {
  if (last_boot_id_ == 0 || !StateFresh(now_us) ||
      latest_state_.config_id != config_id_ || !GatewayReady(latest_state_) ||
      (!peer_.IsOpen() && frame_sink_.send == nullptr)) {
    return false;
  }
  NeutralizeAll();
  full_cmd_.config_id = config_id_;
  full_cmd_.boot_id = last_boot_id_;
  full_cmd_.epoch = last_epoch_;
  full_cmd_.observed_time_us = last_sample_time_us_;
  talos::hardware::Packet cmd_pkt{};
  cmd_pkt.size = static_cast<uint32_t>(Encode(full_cmd_, cmd_pkt.data));
  if (cmd_pkt.size == 0) return false;
  if (SendToGateway(protocol::FrameType::kHardwareCommand, now_us,
                    cmd_pkt.data.data(),
                    cmd_pkt.size) != protocol::UdpStatus::kOk) {
    return false;
  }
  if (cmd_pub_) Publish(*cmd_pub_, 1, cmd_pkt, now_us);
  ++commands_sent_;
  last_sent_cmd_ = full_cmd_;
  last_send_us_ = now_us;
  have_last_sent_ = true;
  last_sent_had_active_subsystem_ = false;
  return true;
}

void HardwareNode::NeutralizeAll() {
  for (std::size_t j = 0; j < full_cmd_.count; ++j) {
    full_cmd_.motors[j] = MotorRequest{.id = full_cmd_.motors[j].id};
  }
  for (std::size_t j = 0; j < full_cmd_.digital_output_count; ++j) {
    full_cmd_.digital_outputs[j].value = false;
  }
  for (std::size_t j = 0; j < full_cmd_.pwm_output_count; ++j) {
    full_cmd_.pwm_outputs[j] = PwmRequest{.id = full_cmd_.pwm_outputs[j].id};
  }
}

void HardwareNode::InvalidateRequests(uint64_t now_us) {
  NeutralizeAll();
  for (auto& [name, tracker] : subsystems_) {
    tracker.merge.Reset();
    // The owner's requests in flight carry the old identity and are
    // refused, so its next accepted one comes up to a period later: its
    // silence restarts here, once per accepted request (or its first
    // received one), unless it was already silent (a transition must not
    // hide that).
    if (!tracker.transition_since_accepted && !OwnerSilent(tracker, now_us)) {
      tracker.silence_from_us = now_us;
      tracker.transition_since_accepted = true;
    }
  }
  // Force the next merged command onto the wire even if its demands happen
  // to equal the pre-transition ones: the identity headers differ, but the
  // heartbeat timer must not get a vote on the first post-transition send.
  have_last_sent_ = false;
  last_sent_had_active_subsystem_ = false;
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
        duration_s = ParseIntFlag(arg, argv[++i], 0);
      } else if (arg == "--sim") {
        simulation = true;
      } else if (arg == "--describe") {
        describe = true;
      } else if (arg == "--log" && i + 1 < argc) {
        log_path = ParseNonEmptyFlag(arg, argv[++i]);
      } else if (arg == "--log-max-bytes" && i + 1 < argc) {
        log_max_bytes = ParseUint64Flag(arg, argv[++i]);
      } else if (arg == "--log-window-us" && i + 1 < argc) {
        log_window = talos::event::log::ParseLogWindowUs(argv[++i]);
      } else if (arg == "--session-id" && i + 1 < argc) {
        session_id = ParseUint64Flag(arg, argv[++i]);
      } else {
        throw std::invalid_argument(
            "usage: hardware_node --config PATH [--remote IP] "
            "[--local-address IP] [--remote-port PORT] [--local-port PORT] "
            "[--duration-s N] [--sim] [--log PATH] [--log-max-bytes N] "
            "[--log-window-us N] [--session-id ID] [--describe]");
      }
    }

    if (config_path.empty()) {
      throw std::invalid_argument(
          "usage: hardware_node --config PATH [--remote IP] "
          "[--local-address IP] [--remote-port PORT] [--local-port PORT] "
          "[--duration-s N] [--sim] [--log PATH] [--log-max-bytes N] "
          "[--log-window-us N] [--session-id ID] [--describe]");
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
        resolved_local.empty() ? std::string{"0.0.0.0"} : resolved_local;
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
