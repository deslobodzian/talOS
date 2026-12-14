#pragma once

#include <cstdint>
#include <limits>

#include "udp.h"

// Non-blocking UDP socket open/reopen cadence, outage state machine, and
// send-error spell tracker shared by the RoboRIO gateway loop and the main
// processor's hardware bridge (REQ-RT-22, REQ-OPS-28).
//
// Retries Open/Reopen at most once per kPeriodUs (zero alloc). Permanent send
// or receive errors flagged by {Send,Receive}ErrorNeedsNewSocket drop the
// socket, enter an outage, and schedule replacement; transient errors and
// EAGAIN/kWouldBlock keep the socket open. An outage ends once a reopened
// socket has both sent and received a valid datagram (ReceiveSucceeded()),
// resetting the throttle so a separate later loss retries immediately.
namespace talos::protocol {

class SocketRetry {
 public:
  static constexpr uint64_t kPeriodUs = 100'000;
  static constexpr uint64_t kSpellQuietUs = 1'000'000;

  enum class Event : uint8_t {
    kNone,      // open already, or no attempt due
    kFailed,    // an attempt failed
    kOpened,    // an attempt opened the initial socket
    kReplaced,  // an attempt opened a socket to replace one that was lost
  };

  // Console send-spell event; a spell ends after kSpellQuietUs without error.
  enum class SendEvent : uint8_t {
    kNone,
    kFailing,     // first transient send error of a spell
    kLost,        // permanent send error; socket dropped for reopen
    kRecovered,   // spell ended after kSpellQuietUs quiet
    kWouldBlock,  // EAGAIN/EWOULDBLOCK; keeps socket and open spell intact
  };

  // Records a socket opened synchronously before entering the poll loop.
  void MarkOpen() {
    open_ = true;
    replacing_ = false;
    in_outage_ = false;
    outage_socket_sent_ = false;
    attempted_ = false;
  }

  // Enters a deferred initial-open outage (e.g. pinned local_address absent at
  // startup): the first Poll() tries Open() immediately, then every kPeriodUs.
  void MarkDeferredOpen() {
    open_ = false;
    replacing_ = false;
    in_outage_ = true;
    outage_socket_sent_ = false;
    attempted_ = false;
  }

  // Loop tick at `now_us` (monotonic clock): calls `open` (returning true when
  // the socket opened) if closed and an attempt is due, at most once per
  // kPeriodUs. Optional `on_opened` runs immediately after `open()` succeeds
  // (e.g. to register the new fd with a Poller). Never allocates.
  template <typename Open, typename OnOpened>
  Event Poll(uint64_t now_us, const Open& open, const OnOpened& on_opened) {
    if (open_ || (attempted_ && (now_us < last_attempt_us_ ||
                                 now_us - last_attempt_us_ < kPeriodUs))) {
      return Event::kNone;
    }
    attempted_ = true;
    last_attempt_us_ = now_us;
    ++reopen_attempts_;
    if (open()) {
      open_ = true;
      outage_socket_sent_ = false;
      const bool replaced = replacing_;
      replacing_ = false;
      if (replaced) ++reopens_;
      on_opened();
      return replaced ? Event::kReplaced : Event::kOpened;
    }
    if (failures_++ == 0) first_failure_us_ = now_us;
    return Event::kFailed;
  }

  template <typename Open>
  Event Poll(uint64_t now_us, const Open& open) {
    return Poll(now_us, open, [] {});
  }

  // Earliest timestamp at which Poll() will attempt open/reopen while closed
  // (`now_us` when an attempt is due immediately).
  uint64_t NextAttemptUs(uint64_t now_us) const {
    if (!attempted_) return now_us;
    return last_attempt_us_ > std::numeric_limits<uint64_t>::max() - kPeriodUs
               ? std::numeric_limits<uint64_t>::max()
               : last_attempt_us_ + kPeriodUs;
  }

  // `on_lost(bool first_loss_in_outage)` runs on permanent send error so the
  // caller can remove the fd from any poller, close the peer, and log once per
  // outage.
  template <typename OnLost>
  SendEvent SendFailed(uint64_t now_us, int error, const OnLost& on_lost) {
    if (!open_) return SendEvent::kNone;
    ++send_failures_;
    if (!in_spell_) {
      in_spell_ = true;
      spell_reported_ = false;
      spell_failures_ = 0;
      spell_start_us_ = now_us;
    }
    ++spell_failures_;
    spell_last_failure_us_ = now_us;
    last_send_error_ = error;
    if (SendErrorNeedsNewSocket(error)) {
      const bool first_loss = !in_outage_;
      MarkLost(now_us);
      on_lost(first_loss);
      return SendEvent::kLost;
    }
    if (spell_reported_) return SendEvent::kNone;
    spell_reported_ = true;
    spell_error_ = error;
    return SendEvent::kFailing;
  }

  SendEvent SendFailed(uint64_t now_us, int error) {
    return SendFailed(now_us, error, [](bool) {});
  }

  SendEvent SendSucceeded(uint64_t now_us) {
    if (!open_) return SendEvent::kNone;
    if (in_outage_) outage_socket_sent_ = true;
    if (!in_spell_ || now_us < spell_last_failure_us_ ||
        now_us - spell_last_failure_us_ < kSpellQuietUs) {
      return SendEvent::kNone;
    }
    in_spell_ = false;
    return spell_reported_ ? SendEvent::kRecovered : SendEvent::kNone;
  }

  SendEvent SendWouldBlock() const {
    return open_ ? SendEvent::kWouldBlock : SendEvent::kNone;
  }

  template <typename OnLost>
  SendEvent ObserveSend(uint64_t now_us, UdpStatus status, int last_send_error,
                        const OnLost& on_lost) {
    switch (status) {
      case UdpStatus::kOk:
        return SendSucceeded(now_us);
      case UdpStatus::kSocketError:
        return SendFailed(now_us, last_send_error, on_lost);
      case UdpStatus::kWouldBlock:
        return SendWouldBlock();
      case UdpStatus::kInvalidArgument:
      case UdpStatus::kDecodeError:
        ++encode_or_arg_errors_;
        return SendEvent::kNone;
    }
    return SendEvent::kNone;
  }

  SendEvent ObserveSend(uint64_t now_us, UdpStatus status,
                        int last_send_error) {
    return ObserveSend(now_us, status, last_send_error, [](bool) {});
  }

  // Drops the socket on permanent receive errors (ReceiveErrorNeedsNewSocket);
  // transient errors (e.g. ECONNREFUSED) keep it open. `on_lost(first_loss)`
  // runs on permanent errors.
  template <typename OnLost>
  bool ReceiveFailed(uint64_t now_us, int error, const OnLost& on_lost) {
    if (!open_) return false;
    ++recv_failures_;
    last_recv_error_ = error;
    if (!ReceiveErrorNeedsNewSocket(error)) return false;
    const bool first_loss = !in_outage_;
    MarkLost(now_us);
    on_lost(first_loss);
    return true;
  }

  bool ReceiveFailed(uint64_t now_us, int error) {
    return ReceiveFailed(now_us, error, [](bool) {});
  }

  // Records a valid decodable datagram received from the peer. Ends an active
  // outage once this socket has also completed a send, resetting the throttle
  // so a separate future loss retries immediately. Returns true on the
  // transition out of an outage.
  bool ReceiveSucceeded() {
    if (!open_ || !in_outage_ || !outage_socket_sent_) return false;
    in_outage_ = false;
    outage_socket_sent_ = false;
    attempted_ = false;
    return true;
  }

  template <typename OnLost>
  bool ObserveReceive(uint64_t now_us, UdpStatus status, int last_recv_error,
                      const OnLost& on_lost) {
    if (status == UdpStatus::kSocketError) {
      return ReceiveFailed(now_us, last_recv_error, on_lost);
    }
    return false;
  }

  bool ObserveReceive(uint64_t now_us, UdpStatus status, int last_recv_error) {
    return ObserveReceive(now_us, status, last_recv_error, [](bool) {});
  }

  uint32_t spell_failures() const { return spell_failures_; }
  uint64_t spell_start_us() const { return spell_start_us_; }
  uint64_t spell_last_failure_us() const { return spell_last_failure_us_; }
  int spell_error() const { return spell_error_; }
  int last_send_error() const { return last_send_error_; }
  int last_recv_error() const { return last_recv_error_; }

  bool open() const { return open_; }
  // True when lost and awaiting Reopen on the same ports.
  bool replacing() const { return replacing_; }
  bool in_outage() const { return in_outage_; }
  uint32_t failures() const { return failures_; }
  uint64_t first_failure_us() const { return first_failure_us_; }
  uint64_t lost_us() const { return lost_us_; }
  uint64_t send_failures() const { return send_failures_; }
  uint64_t encode_or_arg_errors() const { return encode_or_arg_errors_; }
  uint64_t recv_failures() const { return recv_failures_; }
  uint64_t reopens() const { return reopens_; }
  uint64_t reopen_attempts() const { return reopen_attempts_; }

 private:
  void MarkLost(uint64_t now_us) {
    open_ = false;
    replacing_ = true;
    in_outage_ = true;
    outage_socket_sent_ = false;
    lost_us_ = now_us;
    failures_ = 0;
    first_failure_us_ = 0;
  }

  bool open_{false};
  bool replacing_{false};
  bool in_outage_{false};
  bool outage_socket_sent_{false};
  bool attempted_{false};
  uint64_t last_attempt_us_{0};
  uint32_t failures_{0};
  uint64_t first_failure_us_{0};
  uint64_t lost_us_{0};
  bool in_spell_{false};
  bool spell_reported_{false};
  uint32_t spell_failures_{0};
  uint64_t spell_start_us_{0};
  uint64_t spell_last_failure_us_{0};
  int spell_error_{0};
  int last_send_error_{0};
  int last_recv_error_{0};
  uint64_t send_failures_{0};
  uint64_t encode_or_arg_errors_{0};
  uint64_t recv_failures_{0};
  uint64_t reopens_{0};
  uint64_t reopen_attempts_{0};
};

}  // namespace talos::protocol
