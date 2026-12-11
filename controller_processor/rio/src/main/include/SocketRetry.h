#pragma once

#include <cstdint>

#include "protocol/udp.h"

// Non-blocking UDP socket open/reopen cadence and send-error spell tracker for
// the RoboRIO loop (see README.md).
//
// Retries open/Endpoint::Reopen at most once per kPeriodUs (zero alloc). Errors
// flagged by protocol::{Send,Receive}ErrorNeedsNewSocket drop and schedule
// reopen; transient errors and EAGAIN/kWouldBlock keep the socket open.
namespace talos::rio {

class SocketRetry {
 public:
  static constexpr uint64_t kPeriodUs = 100'000;

  enum class Event : uint8_t {
    kNone,      // open already, or no attempt due
    kFailed,    // an attempt failed
    kOpened,    // an attempt opened the socket
    kReplaced,  // an attempt opened a socket to replace one that was lost
  };

  // The loop tick at `now_us` (steady clock): calls `open` (returning true
  // when the socket opened) if the socket is not open and an attempt is due,
  // at most once per kPeriodUs. Never allocates.
  template <typename Open>
  Event Poll(uint64_t now_us, const Open& open) {
    if (open_ || (attempted_ && (now_us < last_attempt_us_ ||
                                 now_us - last_attempt_us_ < kPeriodUs))) {
      return Event::kNone;
    }
    attempted_ = true;
    last_attempt_us_ = now_us;
    if (open()) {
      open_ = true;
      const bool replaced = replacing_;
      replacing_ = false;
      return replaced ? Event::kReplaced : Event::kOpened;
    }
    if (failures_++ == 0) first_failure_us_ = now_us;
    return Event::kFailed;
  }

  // Console send-spell event; a spell ends after kSpellQuietUs without error.
  enum class SendEvent : uint8_t {
    kNone,
    kFailing,     // first transient send error of a spell
    kLost,        // permanent send error; socket dropped for reopen
    kRecovered,   // spell ended after kSpellQuietUs quiet
    kWouldBlock,  // EAGAIN/EWOULDBLOCK; keeps socket and open spell intact
  };

  SendEvent SendFailed(uint64_t now_us, int error) {
    if (!open_) return SendEvent::kNone;
    if (!in_spell_) {
      in_spell_ = true;
      spell_reported_ = false;
      spell_failures_ = 0;
      spell_start_us_ = now_us;
    }
    ++spell_failures_;
    spell_last_failure_us_ = now_us;
    last_send_error_ = error;
    if (protocol::SendErrorNeedsNewSocket(error)) {
      MarkLost(now_us);
      return SendEvent::kLost;
    }
    if (spell_reported_) return SendEvent::kNone;
    spell_reported_ = true;
    spell_error_ = error;
    return SendEvent::kFailing;
  }

  static constexpr uint64_t kSpellQuietUs = 1'000'000;
  SendEvent SendSucceeded(uint64_t now_us) {
    if (!open_ || !in_spell_ || now_us < spell_last_failure_us_ ||
        now_us - spell_last_failure_us_ < kSpellQuietUs) {
      return SendEvent::kNone;
    }
    in_spell_ = false;
    return spell_reported_ ? SendEvent::kRecovered : SendEvent::kNone;
  }

  SendEvent SendWouldBlock() const {
    return open_ ? SendEvent::kWouldBlock : SendEvent::kNone;
  }

  SendEvent ObserveSend(uint64_t now_us, protocol::UdpStatus status,
                        int last_send_error) {
    switch (status) {
      case protocol::UdpStatus::kOk:
        return SendSucceeded(now_us);
      case protocol::UdpStatus::kSocketError:
        return SendFailed(now_us, last_send_error);
      case protocol::UdpStatus::kWouldBlock:
        return SendWouldBlock();
      case protocol::UdpStatus::kInvalidArgument:
      case protocol::UdpStatus::kDecodeError:
        return SendEvent::kNone;
    }
    return SendEvent::kNone;
  }

  // Drops the socket on permanent receive errors (ReceiveErrorNeedsNewSocket);
  // transient errors (e.g. ECONNREFUSED) keep it open.
  bool ReceiveFailed(uint64_t now_us, int error) {
    if (!open_ || !protocol::ReceiveErrorNeedsNewSocket(error)) return false;
    last_recv_error_ = error;
    MarkLost(now_us);
    return true;
  }

  void ObserveReceive(uint64_t now_us, protocol::UdpStatus status,
                      int last_recv_error) {
    if (status == protocol::UdpStatus::kSocketError) {
      ReceiveFailed(now_us, last_recv_error);
    }
  }

  uint32_t spell_failures() const { return spell_failures_; }
  uint64_t spell_start_us() const { return spell_start_us_; }
  uint64_t spell_last_failure_us() const { return spell_last_failure_us_; }
  int spell_error() const { return spell_error_; }
  int last_send_error() const { return last_send_error_; }
  int last_recv_error() const { return last_recv_error_; }

  bool open() const { return open_; }
  // True when lost and awaiting Endpoint::Reopen on the same ports.
  bool replacing() const { return replacing_; }
  uint32_t failures() const { return failures_; }
  uint64_t first_failure_us() const { return first_failure_us_; }
  uint64_t lost_us() const { return lost_us_; }

 private:
  void MarkLost(uint64_t now_us) {
    open_ = false;
    replacing_ = true;
    lost_us_ = now_us;
    failures_ = 0;
    first_failure_us_ = 0;
  }
  bool open_{false};
  bool replacing_{false};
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
};

}  // namespace talos::rio
