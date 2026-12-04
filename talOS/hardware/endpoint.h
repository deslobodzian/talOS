#pragma once

#include <array>
#include <cerrno>
#include <cstddef>
#include <cstdio>
#include <functional>
#include <optional>
#include <string>

#include "../protocol/udp.h"
#include "config_wire.h"
#include "gateway.h"

namespace talos::hardware {
// When an Endpoint last heard its peer, each the now_us of the Tick that
// received it (0 before any): any valid frame (the bridge probes the clock
// every 20 ms even with nothing to command), a command frame, and a frame of
// another protocol version, with that version. Nothing in the gateway reads
// these; the RoboRIO program reports them to the drive team.
struct PeerContact {
  uint64_t frame_us{};
  uint64_t command_us{};
  uint64_t version_mismatch_us{};
  uint16_t mismatched_version{};
};

// The command the last Tick handed the gateway to apply, accepted or not:
// the newest it decoded that does not fail the gateway's identity check, else
// the newest it decoded; present is false when it decoded none.
struct DrainedCommand {
  bool present{false};
  bool accepted{false};
  uint64_t observed_time_us{0};  // gateway clock
};

// The same endpoint runs under WPILib on RoboRIO and under a future platform
// adapter on SystemCore. Each Tick has a bounded receive budget.
class Endpoint {
 public:
  explicit Endpoint(Gateway& gateway) : gateway_{gateway} {}
  void OnConfigured(std::function<void(const Config&)> callback) {
    on_configured_ = std::move(callback);
  }
  protocol::UdpStatus Open(const char* local, uint16_t local_port,
                           const char* remote, uint16_t remote_port) {
    return peer_.Open(local, local_port, remote, remote_port);
  }
  // A new socket on the ports of the last successful Open(), keeping the
  // frame sequence (RuntimeUdpPeer::Reopen): for a caller whose sends or
  // receives found the socket broken (protocol::SendErrorNeedsNewSocket /
  // protocol::ReceiveErrorNeedsNewSocket).
  protocol::UdpStatus Reopen() { return peer_.Reopen(); }
  void Close() { peer_.Close(); }
  // The socket's descriptor, readable while a frame waits for the next
  // Tick() (RuntimeUdpPeer::NativeFd; -1 while closed): for a caller that
  // waits on it, such as a test holding a tick until a frame has arrived.
  int NativeFd() const { return peer_.NativeFd(); }
  const protocol::UdpStats& udp_stats() const { return peer_.stats(); }
  // The last receive-side socket error observed during the most recent Tick()
  // (kOk and 0 when no kSocketError occurred). Callers pass these to
  // SocketRetry::ObserveReceive() so permanent receive errors reopen the
  // socket while transient ones (ECONNREFUSED) keep it open (REQ-RT-22).
  protocol::UdpStatus last_receive_status() const {
    return last_receive_status_;
  }
  int last_receive_error() const { return last_receive_error_; }
  bool receive_needs_reopen() const {
    return last_receive_status_ == protocol::UdpStatus::kSocketError &&
           protocol::ReceiveErrorNeedsNewSocket(last_receive_error_);
  }
  // Test seam (null in production): when set, asked before each TryReceive()
  // in Tick(); a nonzero errno fails that receive with kSocketError and that
  // error, so tests can reach OS receive errors loopback never produces.
  void SetReceiveErrorSeam(int (*seam)()) { receive_error_seam_ = seam; }
  // Test seam (null in production): when set, asked before each SendFrame() in
  // Send(); EAGAIN/EWOULDBLOCK fails that send with kWouldBlock, any other
  // nonzero errno fails it with kSocketError and records that error, so tests
  // can reach send-error combinations loopback never produces.
  void SetSendErrorSeam(int (*seam)(protocol::FrameType)) {
    send_error_seam_ = seam;
  }
  // Link fault injection drops outbound traffic, never inbound commands or
  // gateway safety ticks. Suppressed datagrams are not queued for recovery.
  void SetSendEnabled(bool enabled) { send_enabled_ = enabled; }
  // Ticks the gateway, drains received frames and sends this tick's State.
  // A configuration ACK whose send fails is kept and sent again at the start
  // of each later Tick until a send succeeds or a newer transfer completes
  // (its ACK replaces it, or, while its configure is pending, none is sent),
  // so only the newest completed transfer's ACK ever goes out (the bridge
  // would otherwise wait for its next push). If an ACK send already failed
  // with a permanent socket error (SendErrorNeedsNewSocket), skips sending
  // State so its fatal status and errno reach the caller intact. Otherwise
  // sends State and returns the worse status (kSocketError wins over
  // kWouldBlock; else State's unless it succeeded, then the ACK's). If State
  // fails to encode, no kHardwareState frame is sent and kInvalidArgument is
  // returned unless an ACK send already failed.
  protocol::UdpStatus Tick(uint64_t now_us, bool enabled) {
    gateway_.Tick(now_us, enabled);
    // Only echo probes received on a previous tick: now_us was sampled before
    // this tick's receive loop, so same-tick echo would violate causality.
    const auto clock_probe_time_us = pending_probe_time_us_;
    if (pending_ack_ && !gateway_.configuring()) {
      ConfigAckPayload ack{};
      ack.config_id = pending_config_id_;
      ack.status = gateway_.configured() &&
                           gateway_.snapshot().config_id == pending_config_id_
                       ? ConfigAckStatus::kOk
                       : ConfigAckStatus::kBackendFailed;
      if (ack.status != ConfigAckStatus::kOk) {
        const auto& error = gateway_.config_error();
        if (error)
          std::snprintf(ack.reason, sizeof(ack.reason), "%s: %s",
                        error->device_name.c_str(), error->message.c_str());
      }
      if (ack.status == ConfigAckStatus::kOk && on_configured_)
        on_configured_(gateway_.config());
      QueueAck(ack);
      pending_ack_ = false;
    }
    // This one, or one whose send failed on an earlier tick.
    auto ack_status = SendAck(now_us);
    const auto ack_needs_new_socket = [&] {
      return ack_status == protocol::UdpStatus::kSocketError &&
             protocol::SendErrorNeedsNewSocket(last_send_error_);
    };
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
    std::optional<CommandIdentity> identity;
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
          ConfigAckPayload ack{};
          ack.config_id = assembler_.config_id();
          if (ok) {
            if (on_configured_) on_configured_(gateway_.config());
            ack.status = ConfigAckStatus::kOk;
          } else {
            ack.status = ConfigAckStatus::kBackendFailed;
            // Report the failing device and cause instead of the
            // generic string. Compact "device: cause" summary so both survive
            // truncation to the 64-byte reason; snprintf always
            // NUL-terminates.
            const auto& refusal = gateway_.last_enabled_refusal();
            const auto& config_error = gateway_.config_error();
            if (refusal.count != enabled_refusals_before &&
                refusal.refused_id == assembler_.config_id()) {
              std::snprintf(ack.reason, sizeof(ack.reason),
                            "disable to accept the new configuration");
            } else if (config_error.has_value()) {
              std::snprintf(ack.reason, sizeof(ack.reason), "%s: %s",
                            config_error->device_name.c_str(),
                            config_error->message.c_str());
            } else {
              std::snprintf(ack.reason, sizeof(ack.reason),
                            "Backend configuration failed");
            }
          }
          QueueAck(ack);
          if (!ack_needs_new_socket()) {
            ack_status = Worse(ack_status, SendAck(now_us));
          }
        } else if (status != ConfigAssembler::Status::kIncomplete) {
          ConfigAckPayload ack{};
          ack.config_id = assembler_.config_id();
          if (status == ConfigAssembler::Status::kCeilingExceeded) {
            ack.status = ConfigAckStatus::kCeilingExceeded;
          } else if (status == ConfigAssembler::Status::kCrcMismatch) {
            ack.status = ConfigAckStatus::kInvalidCrc;
          } else {
            ack.status = ConfigAckStatus::kMalformed;
          }
          std::snprintf(ack.reason, sizeof(ack.reason), "%s", err.data());
          QueueAck(ack);
          if (!ack_needs_new_socket()) {
            ack_status = Worse(ack_status, SendAck(now_us));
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
      if (!identity) identity = CurrentIdentity();
      const bool refused_on_identity =
          RefusedOnIdentity(command, *identity, now_us);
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
    if (ack_needs_new_socket()) {
      return ack_status;
    }
    auto state = gateway_.snapshot();
    state.clock_probe_time_us = clock_probe_time_us;
    const auto size = Encode(state, buffer_);
    if (size == 0) {
      return Worse(ack_status, protocol::UdpStatus::kInvalidArgument);
    }
    return Worse(
        Send(protocol::FrameType::kHardwareState, now_us, buffer_.data(), size),
        ack_status);
  }
  const PeerContact& peer_contact() const { return contact_; }
  // The RoboRIO ages its observation on its own clock (REQ-RT-25):
  // observed_time_us is the sample_time_us of the State the command was
  // built from, which this gateway stamped.
  const DrainedCommand& drained() const { return drained_; }
  // Payload-agnostic passthrough for frames this endpoint does not own, so
  // their encoding stays with the caller rather than in the gateway layer.
  protocol::UdpStatus SendFrame(protocol::FrameType type, uint64_t now_us,
                                const void* payload, std::size_t payload_size) {
    return Send(type, now_us, payload, payload_size);
  }

 private:
  // What a command must match before Gateway::Accept looks further.
  struct CommandIdentity {
    uint64_t config_id{}, boot_id{}, epoch{}, sample_time_us{};
    std::size_t motor_count{};
    uint64_t command_timeout_us{};
  };
  CommandIdentity CurrentIdentity() const {
    const auto state = gateway_.snapshot();
    return {state.config_id,
            state.boot_id,
            state.epoch,
            state.sample_time_us,
            gateway_.config().motors.size(),
            gateway_.config().command_timeout_us};
  }
  // True only for a command Gateway::Accept refuses whatever else holds: it
  // fails a term of Accept's identity check (another configuration, boot,
  // epoch or manifest size, an observation newer than the State published,
  // or one at least command_timeout_us old at `now_us`, which Accept's clock
  // is never behind). A configure finishing within the Tick advances the
  // epoch, which no command of that Tick can carry, so judging against the
  // identity of the Tick's first command refuses nothing Accept would take.
  static bool RefusedOnIdentity(const Command& c, const CommandIdentity& id,
                                uint64_t now_us) {
    return c.config_id != id.config_id || c.boot_id != id.boot_id ||
           c.epoch != id.epoch || c.count != id.motor_count ||
           c.observed_time_us > id.sample_time_us ||
           (c.observed_time_us <= now_us &&
            now_us - c.observed_time_us >= id.command_timeout_us);
  }
  // The UDP peer assigns outgoing sequences; ACK is a frame type, so every
  // frame goes out with no header flags.
  protocol::UdpStatus Send(protocol::FrameType type, uint64_t now_us,
                           const void* payload, std::size_t payload_size) {
    if (!send_enabled_) return protocol::UdpStatus::kOk;
    if (send_error_seam_ != nullptr) {
      const int err = send_error_seam_(type);
      if (err == EAGAIN || err == EWOULDBLOCK) {
        return protocol::UdpStatus::kWouldBlock;
      }
      if (err != 0) {
        last_send_error_ = err;
        return protocol::UdpStatus::kSocketError;
      }
    }
    const auto status = peer_.SendFrame(type, protocol::kFlagNone, now_us,
                                        payload, payload_size);
    if (status == protocol::UdpStatus::kSocketError) {
      last_send_error_ = peer_.stats().last_send_error;
    }
    return status;
  }
  // `kSocketError` wins over any other status (so a broken socket is never
  // masked behind `kWouldBlock`); otherwise `first` unless it succeeded, then
  // `second`.
  static protocol::UdpStatus Worse(protocol::UdpStatus first,
                                   protocol::UdpStatus second) {
    if (first == protocol::UdpStatus::kSocketError ||
        second == protocol::UdpStatus::kSocketError) {
      return protocol::UdpStatus::kSocketError;
    }
    return first != protocol::UdpStatus::kOk ? first : second;
  }
  // Replaces any ACK not yet sent: the newest answers the bridge's newest
  // push.
  void QueueAck(const ConfigAckPayload& ack) {
    ack_size_ = EncodeConfigAck(ack, ack_bytes_);
  }
  protocol::UdpStatus SendAck(uint64_t now_us) {
    if (ack_size_ == 0) return protocol::UdpStatus::kOk;
    const auto status = Send(protocol::FrameType::kHardwareConfigAck, now_us,
                             ack_bytes_.data(), ack_size_);
    if (status == protocol::UdpStatus::kOk) ack_size_ = 0;
    return status;
  }
  // Frames drained per Tick. Receiving only decodes and the gateway applies at
  // most one command per Tick, so a post-stall backlog drains in a few Ticks
  // with one CAN write pass each.
  static constexpr int kReceiveBudget = 64;
  bool send_enabled_{true};
  int (*receive_error_seam_)(){nullptr};
  int (*send_error_seam_)(protocol::FrameType){nullptr};
  protocol::UdpStatus last_receive_status_{protocol::UdpStatus::kOk};
  int last_receive_error_{0};
  int last_send_error_{0};
  PeerContact contact_;
  DrainedCommand drained_;
  uint64_t pending_probe_time_us_{};
  Gateway& gateway_;
  protocol::RuntimeUdpPeer peer_;
  ConfigAssembler assembler_;
  bool pending_ack_{false};
  uint64_t pending_config_id_{};
  // The last ACK, encoded, while no send of it has succeeded; 0 bytes when
  // there is none.
  std::array<uint8_t, 128> ack_bytes_{};
  std::size_t ack_size_{0};
  std::function<void(const Config&)> on_configured_;
  std::array<uint8_t, protocol::kMaxPayloadSize> buffer_{};
};
}  // namespace talos::hardware
