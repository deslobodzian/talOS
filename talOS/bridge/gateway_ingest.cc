#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <exception>
#include <stdexcept>
#include <string_view>

#include "talOS/bridge/node.h"
#include "talOS/bridge/node_internal.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/hardware/clock_offset.h"
#include "talOS/hardware/config_wire.h"
#include "talOS/hardware/messages.h"
#include "talOS/hardware/packet.h"
#include "talOS/protocol/frame.h"
#include "talOS/protocol/udp.h"

namespace talos::hardware {
namespace {

constexpr std::size_t kHex64BufferBytes = 17;  // 16 hex digits + NUL
constexpr std::size_t kMaxPacketPayloadBytes =
    std::tuple_size_v<decltype(talos::hardware::Packet::data)>;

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

}  // namespace

void HardwareNode::PushConfig(uint64_t now_us) {
  Impl& s = *impl_;
  for (const auto& chunk : s.config_chunks_) {
    s.SendToGateway(protocol::FrameType::kHardwareConfig, now_us, chunk.data(),
                    chunk.size());
    if (!s.peer_.IsOpen() &&
        (s.frame_sink == nullptr || s.frame_sink->send == nullptr)) {
      break;
    }
  }
  s.last_push_time_us_ = now_us;
}

protocol::UdpStatus HardwareNode::Impl::SendToGateway(
    protocol::FrameType type, uint64_t now_us, const void* payload,
    std::size_t payload_size) {
  if (frame_sink != nullptr && frame_sink->send != nullptr) {
    frame_sink->send(frame_sink->context, type, now_us,
                     {static_cast<const uint8_t*>(payload),
                      payload == nullptr ? 0 : payload_size});
    return protocol::UdpStatus::kOk;
  }
  if (!peer_.IsOpen()) return protocol::UdpStatus::kSocketError;
  int error = seams_.send_error != nullptr ? seams_.send_error() : 0;
  const protocol::UdpStatus status =
      error != 0 ? protocol::UdpStatus::kSocketError
                 : peer_.SendFrame(type, 0, now_us, payload, payload_size);
  if (status == protocol::UdpStatus::kSocketError && error == 0) {
    error = peer_.stats().last_send_error;
  }
  socket_retry_.ObserveSend(now_us, status, error, [&](bool first_loss) {
    if (poller_ && peer_.NativeFd() >= 0) {
      poller_->remove_fd(peer_.NativeFd());
    }
    peer_.Close();
    if (first_loss) {
      std::fprintf(stderr,
                   "hardware_node: the UDP socket to the gateway cannot send "
                   "(%s); replacing it, nothing is sent until then\n",
                   std::strerror(error));
    }
  });
  SyncSocketCounters();
  return status;
}

void HardwareNode::Impl::ReopenSocket(HardwareNode& node, uint64_t now_us) {
  if (peer_.IsOpen() || !socket_retry_.in_outage()) return;
  const char* const bind_ip =
      local_ip_.empty() ? kDefaultBindIp.data() : local_ip_.c_str();
  // A failure (address still absent, port taken meanwhile, out of descriptors)
  // is retried kReopenRetryUs later.
  const auto event = socket_retry_.Poll(
      now_us,
      [&] {
        const protocol::UdpStatus status =
            socket_retry_.replacing()
                ? peer_.Reopen()
                : peer_.Open(bind_ip, local_port_, remote_ip_.c_str(),
                             remote_port_);
        return status == protocol::UdpStatus::kOk;
      },
      [&] {
        if (!poller_) return;
        try {
          if (peer_.NativeFd() < 0) {
            throw std::runtime_error("the UDP socket has no fd");
          }
          poller_->add_fd(peer_.NativeFd());
        } catch (const std::exception& e) {
          FallBackToPolling(node, e.what());
        }
      });
  SyncSocketCounters();
  if (event == protocol::SocketRetry::Event::kOpened) {
    std::fprintf(stderr, "hardware_node: UDP socket %s:%u -> %s:%u open\n",
                 bind_ip, static_cast<unsigned>(local_port_),
                 remote_ip_.c_str(), static_cast<unsigned>(remote_port_));
  }
}

void HardwareNode::Impl::ReceiveGatewayDatagrams(HardwareNode& node,
                                                 uint64_t now_us,
                                                 int receive_budget) {
  ReopenSocket(node, now_us);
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

  // Process incoming UDP frames from Gateway, at most `limit`
  // (min(kReceiveBudget, remaining window datagram budget) under Pass()), so
  // a burst delays rather than stalls the merge and never exceeds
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
      const bool lost =
          socket_retry_.ReceiveFailed(now_us, recv_error, [&](bool first_loss) {
            if (poller_ && peer_.NativeFd() >= 0) {
              poller_->remove_fd(peer_.NativeFd());
            }
            peer_.Close();
            if (first_loss) {
              std::fprintf(
                  stderr,
                  "hardware_node: the UDP socket to the gateway cannot "
                  "receive (%s); replacing it, nothing is sent until "
                  "then\n",
                  std::strerror(recv_error));
            }
          });
      SyncSocketCounters();
      if (lost) {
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
    if (socket_retry_.ReceiveSucceeded()) {
      // The socket has sent and heard the gateway: the outage ends, and the
      // next loss gets its first reopen attempt at once. Not on a send
      // alone: a route that fails each receive after a successful send
      // (ICMP net unreachable) would then be reopened on every send.
      std::fprintf(stderr,
                   "hardware_node: the UDP socket to the gateway works again "
                   "(%llu reopened so far)\n",
                   static_cast<unsigned long long>(socket_retry_.reopens()));
    }
    version_mismatch_logged_ = false;
    last_version_mismatch_us_.reset();
    mismatched_protocol_version_ = 0;

    node.HandleGatewayFrame(frame, now_us);
  }
  // Only request an immediate follow-up pass when the cap actually stopped a
  // burst of received datagrams; a loop of transient socket errors with zero
  // datagrams consumed must not busy-spin Pass() into CPU throttling.
  tick_receive_capped_ = hit_receive_cap && tick_datagrams_ > 0;
}

void HardwareNode::HandleGatewayFrame(const protocol::DecodedFrame& frame,
                                      uint64_t now_us) {
  Impl& s = *impl_;
  if (frame.header.type == protocol::FrameType::kHardwareConfigAck) {
    ConfigAckPayload ack{};
    if (DecodeConfigAck({frame.payload, frame.payload_size}, ack)) {
      if (ack.config_id == s.config_id_) {
        if (ack.status == ConfigAckStatus::kOk) {
          s.is_configured_ = true;
          if (s.gateway_health_valid_ &&
              s.latest_gateway_health_.config_id != s.config_id_) {
            s.gateway_health_valid_ = false;
            s.latest_gateway_health_ = {};
          }
          s.config_push_backoff_us_ = kInitialConfigPushBackoffUs;
          s.config_refusal_logged_ = false;
          s.last_config_refusal_status_ = ConfigAckStatus::kOk;
          s.last_config_refusal_reason_len_ = 0;
        } else {
          s.is_configured_ = false;
          s.config_push_backoff_us_ = std::min<uint64_t>(
              s.config_push_backoff_us_ * 2, kMaxConfigPushBackoffUs);
          s.last_push_time_us_ = now_us;
          const std::size_t reason_len =
              ::strnlen(ack.reason, sizeof(ack.reason));
          const std::string_view reason{ack.reason, reason_len};
          const std::string_view prev_reason{
              s.last_config_refusal_reason_.data(),
              s.last_config_refusal_reason_len_};
          if (!s.config_refusal_logged_ ||
              ack.status != s.last_config_refusal_status_ ||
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
            s.config_refusal_logged_ = true;
            s.last_config_refusal_status_ = ack.status;
            std::memcpy(s.last_config_refusal_reason_.data(), ack.reason,
                        reason_len);
            s.last_config_refusal_reason_len_ = reason_len;
          }
        }
      }
    }
    s.UpdateLinkReady(now_us);
    return;
  }

  if (frame.header.type == protocol::FrameType::kHardwareState) {
    State state;
    if (frame.payload_size > kMaxPacketPayloadBytes ||
        !Decode({frame.payload, frame.payload_size}, state) ||
        state.boot_id == 0) {
      // Once per stretch: a gateway sending malformed States (including a
      // zero boot_id, which no valid gateway issues and which would poison
      // BootHistory) sends them every tick, and dropping them silently looks
      // like a dead link.
      if (!s.state_decode_failure_logged_) {
        std::fprintf(stderr,
                     "hardware_node: dropping a State that does not decode "
                     "(%zu bytes)\n",
                     frame.payload_size);
        s.state_decode_failure_logged_ = true;
      }
      return;
    }
    s.state_decode_failure_logged_ = false;

    ++s.states_received_;
    // Boot admission, then the ordering and forward-jump gate, before
    // anything is touched. A retired boot is always dropped; an unseen boot
    // enters only by echoing a recent clock probe newer than entering_probe_us_
    // (REQ-SAFE-11). Within the current boot, duplicates, reordered frames,
    // and unconfirmed forward jumps are dropped whole so they never advance or
    // roll back identity, refresh freshness, invalidate healthy requests or
    // trigger a config push.
    if (!s.clock_.Observe(
            state.boot_id, state.sample_time_us, now_us,
            s.AnswersRecentProbe(state.clock_probe_time_us, now_us))) {
      if (state.boot_id != s.clock_.boot_id() &&
          !s.clock_.retired(state.boot_id)) {
        // An unseen boot that has not answered a probe: rate-limit logging to
        // once per episode and at most once per kUnansweredBootLogPeriodUs.
        if (!s.UnansweredBootPending(now_us) &&
            (!s.unanswered_boot_logged_us_ ||
             ElapsedUs(now_us, *s.unanswered_boot_logged_us_) >=
                 Impl::kUnansweredBootLogPeriodUs)) {
          s.unanswered_boot_logged_us_ = now_us;
          std::fprintf(stderr,
                       "hardware_node: gateway boot %llu answers none of "
                       "this bridge's recent clock probes; its States are "
                       "dropped and the bridge stays on boot %llu until one "
                       "does\n",
                       static_cast<unsigned long long>(state.boot_id),
                       static_cast<unsigned long long>(s.clock_.boot_id()));
        }
        s.unanswered_boot_receipt_us_ = now_us;
      }
      return;
    }
    if (s.probe_waiting_ && state.clock_probe_time_us != 0 &&
        state.clock_probe_time_us == s.last_probe_send_us_ &&
        s.pending_probe_send_us_ == 0) {
      s.pending_probe_send_us_ = state.clock_probe_time_us;
      s.pending_probe_sample_us_ = state.sample_time_us;
      s.pending_probe_boot_id_ = state.boot_id;
    }
    // If the previous State had gone stale before this one arrived, drop
    // link_ready_ first so the UpdateLinkReady() below treats this as a link
    // recovery and restarts each owner's silence window; also clear any prior
    // config refusal from before the outage until the fresh push is answered.
    if (s.state_accepted_ && !s.StateFresh(now_us)) {
      if (s.link_ready_) s.UpdateLinkReady(now_us);
      s.gateway_health_valid_ = false;
      s.latest_gateway_health_ = {};
      s.config_refusal_logged_ = false;
      s.last_config_refusal_status_ = ConfigAckStatus::kOk;
      s.last_config_refusal_reason_len_ = 0;
    }
    s.last_state_receipt_us_ = now_us;
    s.state_accepted_ = true;
    if (state.boot_id != s.last_boot_id_) {
      s.gateway_health_valid_ = false;
      s.latest_gateway_health_ = {};
      s.config_push_backoff_us_ = kInitialConfigPushBackoffUs;
      s.config_refusal_logged_ = false;
      if (s.last_boot_id_ != 0) {
        s.last_config_refusal_status_ = ConfigAckStatus::kOk;
        s.last_config_refusal_reason_len_ = 0;
      }
      // The new boot's Driver Station clock restarted with it.
      s.last_ds_sample_time_us_.reset();
      // The boot that was waiting for an answer (if this is not it, its next
      // unanswered State starts a new episode).
      s.unanswered_boot_receipt_us_.reset();
      s.entering_probe_us_ =
          (s.last_boot_id_ != 0 ||
           s.AnswersRecentProbe(state.clock_probe_time_us, now_us))
              ? state.clock_probe_time_us
              : 0;
      Impl::ReportGatewayBuild(state);
    }
    // Configured means the current gateway boot acknowledged our config.
    // A new boot (not the first State this bridge sees, which an earlier
    // ack may precede) or a State naming another config voids it until the
    // next kOk ack; a State naming ours does not restore it, since the
    // gateway reports that id even when applying the config failed.
    const bool boot_changed =
        s.last_boot_id_ != 0 && state.boot_id != s.last_boot_id_;
    if (boot_changed || state.config_id != s.config_id_) {
      s.is_configured_ = false;
    }
    if (s.gateway_health_valid_ &&
        state.config_id != s.latest_state_.config_id) {
      s.gateway_health_valid_ = false;
      s.latest_gateway_health_ = {};
    }
    if (boot_changed || state.config_id != s.config_id_ || !s.is_configured_) {
      if (ElapsedUs(now_us, s.last_push_time_us_) >=
              s.config_push_backoff_us_ ||
          state.boot_id != s.last_boot_id_) {
        PushConfig(now_us);
      }
    }

    // Controller transition: reboot, reconfiguration, epoch bump, or an
    // enabled/fault edge. Every cached merge dies here so motion resumes only
    // on fresh subsystem requests stamped with the new identity.
    const bool transition =
        (state.boot_id != s.last_boot_id_) ||
        (state.config_id != s.config_id_) || (state.epoch != s.last_epoch_) ||
        (((state.flags ^ s.last_state_flags_) & (kEnabled | kHardwareFault)) !=
         0);
    if (transition) {
      s.InvalidateRequests(now_us);
    }

    s.last_boot_id_ = state.boot_id;
    s.last_epoch_ = state.epoch;
    s.last_sample_time_us_ = state.sample_time_us;
    s.last_state_flags_ = state.flags;
    s.latest_state_ = state;
    s.can_buses_.Observe(state);
    s.UpdateLinkReady(now_us);

    // Decode() validated every field (including finite floats/doubles and exact
    // length) and `state` is unmodified here, so frame.payload is already the
    // canonical wire bytes without re-encoding.
    talos::hardware::Packet pkt{};
    pkt.size = static_cast<uint32_t>(frame.payload_size);
    std::memcpy(pkt.data.data(), frame.payload, frame.payload_size);
    if (s.state_pub_) s.Publish(*s.state_pub_, kStateSourceId, pkt, now_us);
    return;
  }

  // Driver Station packets are forwarded only from the boot the accepted
  // State is in, in strictly increasing sample order within it, and with both
  // sample_time_us and mode_since_us inside the gateway clock's forward-jump
  // bound so a corrupt far-future packet cannot lock out the rest of the boot.
  if (frame.header.type == protocol::FrameType::kDriverStation) {
    driver_station::DriverStationData data{};
    if (frame.payload_size > kMaxPacketPayloadBytes ||
        !driver_station::Decode({frame.payload, frame.payload_size}, data) ||
        s.last_boot_id_ == 0 || data.boot_id != s.last_boot_id_ ||
        (s.last_ds_sample_time_us_ &&
         data.sample_time_us <= *s.last_ds_sample_time_us_) ||
        !WithinDriverStationForwardBound(
            data.sample_time_us, s.last_sample_time_us_,
            s.last_state_receipt_us_, s.clock_.offset_us(), now_us) ||
        !WithinDriverStationForwardBound(
            data.mode_since_us, s.last_sample_time_us_,
            s.last_state_receipt_us_, s.clock_.offset_us(), now_us)) {
      return;
    }
    s.last_ds_sample_time_us_ = data.sample_time_us;
    talos::hardware::Packet pkt{};
    pkt.size = static_cast<uint32_t>(frame.payload_size);
    std::memcpy(pkt.data.data(), frame.payload, frame.payload_size);
    if (s.ds_pub_) {
      s.Publish(*s.ds_pub_, kDriverStationSourceId, pkt, now_us);
    }
    ++s.driver_station_packets_received_;
    return;
  }

  if (frame.header.type == protocol::FrameType::kGatewayHealth) {
    GatewayHealth health{};
    if (!Decode({frame.payload, frame.payload_size}, health) ||
        s.last_boot_id_ == 0 || health.boot_id != s.last_boot_id_ ||
        !s.StateFresh(now_us)) {
      return;
    }
    if (s.is_configured_) {
      if (health.config_id != s.config_id_) return;
    } else if (health.config_id != 0 && health.config_id != s.config_id_) {
      return;
    }
    if (s.gateway_health_valid_ &&
        health.sample_time_us <= s.latest_gateway_health_.sample_time_us) {
      return;
    }
    s.latest_gateway_health_ = health;
    s.gateway_health_valid_ = true;
    return;
  }

  if (frame.header.type == protocol::FrameType::kHardwareTuningAck &&
      s.robot_config_.studio.allow_disabled_writes) {
    MotorTuningAck ack{};
    if (!Decode({frame.payload, frame.payload_size}, ack) ||
        ack.config_id != s.config_id_ || s.last_boot_id_ == 0 ||
        ack.boot_id != s.last_boot_id_) {
      return;
    }
    s.PublishTuningStatus(ack, now_us);
  }
}

void HardwareNode::Impl::PublishTuningStatus(const MotorTuningAck& ack,
                                             uint64_t now_us) {
  if (!tuning_status_pub_) return;
  const ::tuning::MotorTuningStatus msg{
      ack.sequence,
      ack.motor_id,
      ack.slot,
      static_cast<::tuning::TuningStatus>(static_cast<uint8_t>(ack.status)),
      ack.gains.gravity_type == GravityType::kArmCosine
          ? ::tuning::GravityKind::ARM_COSINE
          : ::tuning::GravityKind::ELEVATOR_STATIC,
      ack.gains.p,
      ack.gains.i,
      ack.gains.d,
      ack.gains.s,
      ack.gains.v,
      ack.gains.a,
      ack.gains.g,
      ack.cruise_velocity_rps,
      ack.acceleration_rps2,
      ack.jerk_rps3,
      ack.motion_magic_expo_kv,
      ack.motion_magic_expo_ka};
  Publish(*tuning_status_pub_,
          static_cast<uint16_t>(tuning_status_source_index_), msg, now_us);
  ++tuning_statuses_published_;
}

void HardwareNode::Impl::DrainTuningCommands(uint64_t now_us) {
  if (!tuning_sub_) return;
  constexpr int kMaxTuningPerTick = 8;
  for (int n = 0; n < kMaxTuningPerTick; ++n) {
    const auto received = tuning_sub_->read();
    if (!received.has_value()) break;
    ++tuning_commands_received_;
    const auto& cmd = *received;
    MotorTuningRequest req{};
    req.config_id = config_id_;
    req.boot_id = last_boot_id_;
    req.sequence = cmd.request_id();
    req.motor_id = cmd.motor_id();
    req.slot = cmd.slot_index();
    req.gains = Gains{cmd.kp_ratio(),
                      cmd.ki_ratio(),
                      cmd.kd_ratio(),
                      cmd.ks_ratio(),
                      cmd.kv_ratio(),
                      cmd.ka_ratio(),
                      cmd.kg_ratio(),
                      cmd.gravity_type() == ::tuning::GravityKind::ARM_COSINE
                          ? GravityType::kArmCosine
                          : GravityType::kElevatorStatic};
    req.cruise_velocity_rps = cmd.cruise_velocity_rps();
    req.acceleration_rps2 = cmd.acceleration_rps2();
    req.jerk_rps3 = cmd.jerk_ratio();
    req.motion_magic_expo_kv = cmd.expo_kv_ratio();
    req.motion_magic_expo_ka = cmd.expo_ka_ratio();

    if (!link_ready_ || !StateFresh(now_us) || !is_configured_ ||
        last_boot_id_ == 0) {
      MotorTuningAck refused{};
      refused.config_id = config_id_;
      refused.boot_id = last_boot_id_;
      refused.sequence = req.sequence;
      refused.motor_id = req.motor_id;
      refused.slot = req.slot;
      refused.status = TuningAckStatus::kRefusedIdentity;
      PublishTuningStatus(refused, now_us);
      continue;
    }
    if ((last_state_flags_ & kEnabled) != 0) {
      MotorTuningAck refused{};
      refused.config_id = config_id_;
      refused.boot_id = last_boot_id_;
      refused.sequence = req.sequence;
      refused.motor_id = req.motor_id;
      refused.slot = req.slot;
      refused.status = TuningAckStatus::kRefusedEnabled;
      PublishTuningStatus(refused, now_us);
      continue;
    }
    std::array<uint8_t, kMotorTuningRequestSize> wire{};
    const std::size_t size = Encode(req, wire);
    if (size == 0) {
      MotorTuningAck refused{};
      refused.config_id = config_id_;
      refused.boot_id = last_boot_id_;
      refused.sequence = req.sequence;
      refused.motor_id = req.motor_id;
      refused.slot = req.slot;
      refused.status = TuningAckStatus::kInvalidValue;
      PublishTuningStatus(refused, now_us);
      continue;
    }
    const auto status = SendToGateway(protocol::FrameType::kHardwareTuning,
                                      now_us, wire.data(), size);
    if (status != protocol::UdpStatus::kOk) {
      MotorTuningAck failed{};
      failed.config_id = config_id_;
      failed.boot_id = last_boot_id_;
      failed.sequence = req.sequence;
      failed.motor_id = req.motor_id;
      failed.slot = req.slot;
      failed.status = TuningAckStatus::kBackendFailed;
      PublishTuningStatus(failed, now_us);
    }
  }
}

void HardwareNode::Impl::ReportGatewayBuild(const State& state) {
  char revision[kHex64BufferBytes] = "unknown";
  if (state.build.revision != 0) {
    std::snprintf(revision, sizeof(revision), "%016llx",
                  static_cast<unsigned long long>(state.build.revision));
  }
  std::fprintf(stderr, "hardware_node: gateway boot %llu: %s build %s%s\n",
               static_cast<unsigned long long>(state.boot_id),
               GatewayProgramName(state.build.program), revision,
               state.build.dirty ? " (dirty)" : "");
}

}  // namespace talos::hardware
