#pragma once

// Non-safety-critical RTMS-over-UDP bridge node (REQ-SAFE-27,
// REQ-CONTRACT-03, REQ-RT-06). Discovers local topic schemas via two-pass
// declared_graph inspection, relays exported topics over non-blocking UDP, and
// injects clock-synchronized imported topics via NodeAccess::publisher_send_at.

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rtms_udp/rtms_udp_message_generated.h"
#include "talOS/node/node.h"
#include "talOS/rtms_udp/relay.h"
#include "talOS/rtms_udp/udp_link.h"

namespace talos::rtms_udp {

inline constexpr std::chrono::milliseconds kPeriodicTickMs{20};
inline constexpr std::size_t kMaxDatagramsPerWake = 64;
inline constexpr std::uint64_t kSocketReopenIntervalUs = 500'000;
inline constexpr std::uint64_t kPersistentSendErrorReopenUs = 1'000'000;

class RtmsUdpNode {
 public:
  explicit RtmsUdpNode(Node& node);
  RtmsUdpNode(Node& node, std::uint32_t local_boot_id);
  ~RtmsUdpNode() = default;

  RtmsUdpNode(const RtmsUdpNode&) = delete;
  RtmsUdpNode& operator=(const RtmsUdpNode&) = delete;
  RtmsUdpNode(RtmsUdpNode&&) = delete;
  RtmsUdpNode& operator=(RtmsUdpNode&&) = delete;

  const ::rtms_udp::RtmsUdpStatus& last_status() const noexcept {
    return last_status_;
  }
  const UdpLink& link() const noexcept { return link_; }
  const Relay* relay() const noexcept { return relay_.get(); }
  bool live_opened() const noexcept { return live_opened_; }
  std::uint64_t socket_reopens_count() const noexcept {
    return socket_reopens_count_;
  }

 private:
  struct ExportEntry {
    std::size_t sub_index{0};
    std::size_t message_bytes{0};
  };

  struct ImportEntry {
    std::size_t pub_index{0};
    std::size_t message_bytes{0};
  };

  UdpSendStatus SendDatagram(std::span<const std::uint8_t> datagram);
  void MaybeReopenSocket(std::uint64_t now_us);
  void DrainUdp();
  void OnPeriodicTick();
  std::uint64_t NowUs() const noexcept;

  Node& node_;
  Publisher<::rtms_udp::RtmsUdpStatus> status_pub_;
  UdpLink link_;
  std::unique_ptr<Relay> relay_;
  std::vector<ExportEntry> exports_;
  std::vector<ImportEntry> imports_;
  ::rtms_udp::RtmsUdpStatus last_status_{};
  std::uint64_t prev_oversized_drops_{0};
  std::uint64_t prev_peer_mismatch_drops_{0};
  int watched_fd_{-1};
  std::uint64_t socket_reopens_count_{0};
  std::uint64_t socket_reopen_failures_count_{0};
  bool reopen_requested_{false};
  bool has_reopen_attempt_{false};
  std::uint64_t last_reopen_attempt_us_{0};
  bool has_send_error_streak_{false};
  std::uint64_t send_error_streak_start_us_{0};
  int last_reopen_reason_errno_{0};
  bool live_opened_{false};
};

}  // namespace talos::rtms_udp
