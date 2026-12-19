#pragma once

#include <array>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <utility>

#include "../protocol/udp.h"
#include "config_wire.h"
#include "gateway.h"
#include "gateway_health.h"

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
  protocol::UdpStatus Tick(uint64_t now_us, bool enabled);
  // Emits FrameType::kGatewayHealth at most once per kGatewayHealthPeriodUs
  // (10 Hz) once booted, without blocking or altering the 200 Hz State
  // cadence. Returns kOk without sending when not yet due; a failed send
  // leaves the cadence timestamp unchanged so the next tick retries cleanly.
  protocol::UdpStatus SendGatewayHealthIfDue(
      uint64_t now_us, const GatewayLoopHealth& loop = {});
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
  // Returns a short-circuit status when outbound sends are disabled or the
  // test seam injects an error; nullopt when the send should proceed.
  std::optional<protocol::UdpStatus> CheckSendGate(protocol::FrameType type) {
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
    return std::nullopt;
  }
  protocol::UdpStatus FinishSend(protocol::UdpStatus status) {
    if (status == protocol::UdpStatus::kSocketError) {
      last_send_error_ = peer_.stats().last_send_error;
    }
    return status;
  }
  // The UDP peer assigns outgoing sequences; ACK is a frame type, so every
  // frame goes out with no header flags.
  protocol::UdpStatus Send(protocol::FrameType type, uint64_t now_us,
                           const void* payload, std::size_t payload_size) {
    if (const auto gated = CheckSendGate(type)) return *gated;
    return FinishSend(peer_.SendFrame(type, protocol::kFlagNone, now_us,
                                      payload, payload_size));
  }
  protocol::UdpStatus SendBuffered(protocol::FrameType type, uint64_t now_us,
                                   std::size_t payload_size) {
    if (const auto gated = CheckSendGate(type)) return *gated;
    return FinishSend(peer_.SendBufferedFrame(type, protocol::kFlagNone, now_us,
                                              payload_size));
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
  void QueueTuningAck(const MotorTuningAck& ack) {
    tuning_ack_size_ = Encode(ack, tuning_ack_bytes_);
  }
  protocol::UdpStatus SendTuningAck(uint64_t now_us) {
    if (tuning_ack_size_ == 0) return protocol::UdpStatus::kOk;
    const auto status = Send(protocol::FrameType::kHardwareTuningAck, now_us,
                             tuning_ack_bytes_.data(), tuning_ack_size_);
    if (status == protocol::UdpStatus::kOk) tuning_ack_size_ = 0;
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
  bool has_sent_health_{false};
  uint64_t last_health_send_us_{0};
  Gateway& gateway_;
  protocol::RuntimeUdpPeer peer_;
  ConfigAssembler assembler_;
  bool pending_ack_{false};
  uint64_t pending_config_id_{};
  // The last ACK, encoded, while no send of it has succeeded; 0 bytes when
  // there is none.
  std::array<uint8_t, 128> ack_bytes_{};
  std::size_t ack_size_{0};
  std::array<uint8_t, kMotorTuningAckSize> tuning_ack_bytes_{};
  std::size_t tuning_ack_size_{0};
  std::function<void(const Config&)> on_configured_;
};
}  // namespace talos::hardware
