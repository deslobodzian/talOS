#include "endpoint.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

#include "../protocol/frame.h"
#include "../protocol/types.h"
#include "../protocol/udp.h"
#include "messages.h"
#include "tuning.h"

namespace talos::hardware {

protocol::UdpStatus Endpoint::Tick(uint64_t now_us, bool enabled) {
  // Only echo probes received on a previous tick: now_us was sampled before
  // this tick's receive loop, so same-tick echo would violate causality.
  const auto clock_probe_time_us = pending_probe_time_us_;

  // When already configured, healthy, and steadily enabled without a pending
  // configure, backwards clock, or already-expired command, drain and accept
  // ready incoming UDP commands BEFORE gateway_.Tick() steps physics / reads
  // feedback so arriving teleop commands apply on the current 5 ms tick.
  // Enable/disable transitions, fault recovery, reconfigurations, and expiries
  // run gateway_.Tick() first so fail-closed state and epoch transitions take
  // effect before any queued command or config transfer is judged.
  const auto prior = gateway_.snapshot();
  const uint64_t expiry_us = gateway_.command_expiry_us();
  const bool drain_before_tick =
      gateway_.configured() && !gateway_.configuring() &&
      !gateway_.tuning_pending() && enabled && (prior.flags & kEnabled) != 0 &&
      (prior.flags & kHardwareFault) == 0 && now_us >= prior.sample_time_us &&
      (expiry_us == 0 || now_us < expiry_us);

  auto ack_status = protocol::UdpStatus::kOk;
  const auto ack_needs_new_socket = [&] {
    return ack_status == protocol::UdpStatus::kSocketError &&
           protocol::SendErrorNeedsNewSocket(last_send_error_);
  };

  const auto flush_ack = [&] {
    if (pending_ack_ && !gateway_.configuring()) {
      const bool ok = gateway_.configured() &&
                      gateway_.snapshot().config_id == pending_config_id_;
      const ConfigAckPayload ack = detail::BuildCompletedConfigAck(
          gateway_, pending_config_id_, ok, std::nullopt, nullptr);
      if (ok && on_configured_) on_configured_(gateway_.config());
      QueueAck(ack);
      pending_ack_ = false;
    }
    // This one, or one whose send failed on an earlier tick.
    ack_status = Worse(ack_status, SendAck(now_us));
    if (const auto tuning_ack = gateway_.TakeCompletedTuningAck()) {
      QueueTuningAck(*tuning_ack);
    }
    if (!ack_needs_new_socket()) {
      ack_status = Worse(ack_status, SendTuningAck(now_us));
    }
  };

  const auto drain_and_accept = [&] {
    // Only the newest command of the drained batch that Accept could take
    // reaches the gateway to be applied: after a stall the socket holds a
    // backlog, and applying each queued command would replay superseded
    // demands back-to-back as CAN bursts. A frame Accept refuses on its
    // identity (RefusedOnIdentity) never takes that place, whatever its
    // sequence, so a stray or forged datagram cannot displace the bridge's
    // command; one the highest sequence alone would have picked is still
    // shown to Accept first, which counts it and changes nothing else.
    // Refused frames never advance the gateway's sequence memory either
    // (Accept records a sequence only on acceptance). A frame whose payload
    // does not decode is a refused command unless a decoded command of a
    // higher or equal sequence in the same batch supersedes it, judged after
    // the whole batch so that arrival order does not change the count.
    bool have_command = false;
    uint64_t command_sequence = 0;
    Command newest;
    bool have_refused = false;
    uint64_t refused_sequence = 0;
    Command refused;
    bool have_highest = false;
    uint64_t highest_sequence = 0;
    bool highest_refused = false;
    std::optional<detail::CommandIdentity> identity;
    std::array<uint64_t, kReceiveBudget> undecodable_sequences{};
    std::size_t undecodable_count = 0;
    last_receive_status_ = protocol::UdpStatus::kOk;
    last_receive_error_ = 0;
    for (int i = 0; i < kReceiveBudget; ++i) {
      protocol::DecodedFrame frame;
      int recv_error =
          receive_error_seam_ != nullptr ? receive_error_seam_() : 0;
      const auto result = recv_error != 0 ? protocol::UdpStatus::kSocketError
                                          : peer_.TryReceive(&frame);
      if (result == protocol::UdpStatus::kWouldBlock) break;
      if (result == protocol::UdpStatus::kSocketError) {
        if (recv_error == 0) recv_error = peer_.stats().last_recv_error;
        last_receive_status_ = result;
        last_receive_error_ = recv_error;
        if (protocol::ReceiveErrorNeedsNewSocket(recv_error)) break;
        continue;
      }
      if (result == protocol::UdpStatus::kDecodeError &&
          peer_.stats().last_decode_status ==
              protocol::DecodeStatus::kUnsupportedVersion) {
        contact_.version_mismatch_us = now_us;
        contact_.mismatched_version = peer_.stats().last_unsupported_version;
        continue;
      }
      if (result != protocol::UdpStatus::kOk) continue;
      contact_.frame_us = now_us;

      if (frame.header.type == protocol::FrameType::kClockProbe &&
          frame.payload_size == 0) {
        pending_probe_time_us_ = frame.header.monotonic_time_us;
        continue;
      }
      if (frame.header.type == protocol::FrameType::kHardwareConfig) {
        std::array<char, sizeof(ConfigAckPayload::reason)> err{};
        auto status = assembler_.AddChunk({frame.payload, frame.payload_size},
                                          std::span<char>{err});
        if (status == ConfigAssembler::Status::kComplete) {
          if (gateway_.configuring()) continue;
          const uint64_t enabled_refusals_before =
              gateway_.last_enabled_refusal().count;
          bool ok = gateway_.BeginReconfigure(assembler_.config());
          // Bounded backends can complete immediately; Phoenix only polls its
          // worker here and returns without waiting for CAN transactions.
          if (ok && gateway_.configuring()) gateway_.Tick(now_us, enabled);
          if (ok && !gateway_.configuring())
            ok = gateway_.configured() &&
                 gateway_.snapshot().config_id == assembler_.config_id();
          if (ok && gateway_.configuring()) {
            pending_ack_ = true;
            pending_config_id_ = assembler_.config_id();
            // An ACK still unsent answers a superseded push: only this
            // configure's goes out.
            ack_size_ = 0;
            continue;
          }
          const ConfigAckPayload ack = detail::BuildCompletedConfigAck(
              gateway_, assembler_.config_id(), ok, enabled_refusals_before,
              "Backend configuration failed");
          if (ok && on_configured_) on_configured_(gateway_.config());
          QueueAck(ack);
          if (!ack_needs_new_socket()) {
            ack_status = Worse(ack_status, SendAck(now_us));
          }
        } else if (status != ConfigAssembler::Status::kIncomplete) {
          QueueAck(detail::BuildRejectedConfigAck(assembler_.config_id(),
                                                  status, err.data()));
          if (!ack_needs_new_socket()) {
            ack_status = Worse(ack_status, SendAck(now_us));
          }
        }
        continue;
      }

      if (frame.header.type == protocol::FrameType::kHardwareTuning) {
        MotorTuningRequest req{};
        if (Decode({frame.payload, frame.payload_size}, req)) {
          MotorTuningAck immediate_ack{};
          if (!gateway_.BeginApplyTuning(req, immediate_ack)) {
            QueueTuningAck(immediate_ack);
            if (!ack_needs_new_socket()) {
              ack_status = Worse(ack_status, SendTuningAck(now_us));
            }
          } else if (const auto done_ack = gateway_.TakeCompletedTuningAck()) {
            QueueTuningAck(*done_ack);
            if (!ack_needs_new_socket()) {
              ack_status = Worse(ack_status, SendTuningAck(now_us));
            }
          } else if (gateway_.tuning_pending()) {
            // An unsent tuning ACK is superseded by this in-flight request.
            tuning_ack_size_ = 0;
          }
        }
        continue;
      }

      if (frame.header.type != protocol::FrameType::kHardwareCommand) continue;
      const uint64_t sequence = frame.header.sequence;
      Command command;
      if (!Decode({frame.payload, frame.payload_size}, command)) {
        // Refused before Accept could see it; counted after the batch.
        undecodable_sequences[undecodable_count++] = sequence;
        continue;
      }
      contact_.command_us = now_us;
      if (!identity) identity = detail::CurrentCommandIdentity(gateway_);
      const bool refused_on_identity =
          detail::RefusedOnIdentity(command, *identity, now_us);
      // The highest sequence of any decoded command, the first received of
      // equal ones: whether it was refused decides the count.
      if (!have_highest || sequence > highest_sequence) {
        have_highest = true;
        highest_sequence = sequence;
        highest_refused = refused_on_identity;
      }
      if (refused_on_identity) {
        if (!have_refused || sequence > refused_sequence) {
          refused = command;
          have_refused = true;
          refused_sequence = sequence;
        }
      } else if (!have_command || sequence > command_sequence) {
        newest = command;
        have_command = true;
        command_sequence = sequence;
      }
    }
    for (std::size_t i = 0; i < undecodable_count; ++i) {
      if (!have_highest || undecodable_sequences[i] > highest_sequence)
        gateway_.CountUndecodableCommand();
    }
    drained_ = {};
    // Before the applied one, so Accept judges it in the same gateway state
    // the highest-sequence rule alone would have.
    if (have_highest && highest_refused) {
      drained_.present = true;
      drained_.observed_time_us = refused.observed_time_us;
      drained_.accepted = gateway_.Accept(refused, refused_sequence, now_us);
    }
    if (have_command) {
      drained_.present = true;
      drained_.observed_time_us = newest.observed_time_us;
      drained_.accepted = gateway_.Accept(newest, command_sequence, now_us);
    }
  };

  if (drain_before_tick) {
    flush_ack();
    drain_and_accept();
    gateway_.Tick(now_us, enabled);
  } else {
    gateway_.Tick(now_us, enabled);
    flush_ack();
    drain_and_accept();
  }
  if (ack_needs_new_socket()) {
    return ack_status;
  }
  auto state = gateway_.snapshot();
  state.clock_probe_time_us = clock_probe_time_us;
  // Gateway::snapshot() already ran ReplaceNonFinite; encode directly into
  // the UDP peer's TX payload buffer to skip a second State copy/pass and
  // payload memcpy.
  uint8_t* payload = peer_.MutablePayloadBuffer(kMaxStateSize);
  const auto size =
      payload != nullptr
          ? EncodeSanitized(state, std::span<uint8_t>{payload, kMaxStateSize})
          : std::size_t{0};
  if (size == 0) {
    return Worse(ack_status, protocol::UdpStatus::kInvalidArgument);
  }
  return Worse(SendBuffered(protocol::FrameType::kHardwareState, now_us, size),
               ack_status);
}

protocol::UdpStatus Endpoint::SendGatewayHealthIfDue(
    uint64_t now_us, const GatewayLoopHealth& loop) {
  if (has_sent_health_ && now_us >= last_health_send_us_ &&
      now_us - last_health_send_us_ < kGatewayHealthPeriodUs) {
    return protocol::UdpStatus::kOk;
  }
  std::array<uint8_t, kGatewayHealthSize> buf{};
  const auto len = Encode(gateway_.BuildGatewayHealth(now_us, loop), buf);
  if (len == 0) return protocol::UdpStatus::kInvalidArgument;
  const auto status =
      Send(protocol::FrameType::kGatewayHealth, now_us, buf.data(), len);
  if (status == protocol::UdpStatus::kOk) {
    has_sent_health_ = true;
    last_health_send_us_ = now_us;
  }
  return status;
}

}  // namespace talos::hardware
