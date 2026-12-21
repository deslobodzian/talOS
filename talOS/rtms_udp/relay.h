#pragma once

// Zero-allocation hot-path RTMS-over-UDP relay engine (REQ-CONTRACT-03,
// REQ-RT-06). Handles chunking, pre-reassembly schema filtering, fail-closed
// two-way clock sync, boot restart resync, and in-place timestamp translation.

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <span>
#include <string_view>
#include <vector>

#include "rtms_udp/rtms_udp_message_generated.h"
#include "talOS/hardware/clock_offset.h"
#include "talOS/rtms_udp/reassembler.h"
#include "talOS/rtms_udp/timestamp_rewriter.h"
#include "talOS/rtms_udp/udp_link.h"
#include "talOS/rtms_udp/wire.h"

namespace talos::rtms_udp {

inline constexpr std::uint64_t kDefaultSyncStaleTimeoutUs = 200'000;
inline constexpr std::uint64_t kDefaultMaxRttUs = 50'000;
inline constexpr std::uint64_t kAlertHoldWindowUs = 1'000'000;
inline constexpr std::size_t kSentPingRingSize = 32;

class Relay {
 public:
  struct Options {
    std::uint32_t local_boot_id{1};
    std::uint64_t sync_stale_timeout_us{kDefaultSyncStaleTimeoutUs};
    std::uint64_t max_rtt_us{kDefaultMaxRttUs};
    std::uint64_t reassembly_timeout_us{kDefaultReassemblyTimeoutUs};
    std::size_t max_reassembly_topics{kDefaultMaxTopics};
  };

  using SendDatagramFn =
      std::function<UdpSendStatus(std::span<const std::uint8_t>)>;
  using PublishImportedFn = std::function<bool(
      std::size_t import_index, std::span<const std::byte> payload,
      std::int64_t publish_time_ns)>;

  Relay(Options options, SendDatagramFn send_datagram,
        PublishImportedFn publish_imported);

  // Startup registration only (before Tick/ExportMessage/OnDatagramReceived).
  std::size_t AddExportTopic(std::string_view topic, std::uint64_t schema_hash,
                             std::size_t message_bytes);
  std::size_t AddImportTopic(std::string_view topic, std::uint64_t schema_hash,
                             std::size_t message_bytes,
                             TimestampPatchPlan patch_plan);

  // Hot-path operations (zero heap allocations).
  bool ExportMessage(std::size_t export_index,
                     std::span<const std::byte> payload,
                     std::uint64_t publish_time_us, std::uint64_t now_us);
  void OnDatagramReceived(std::span<const std::uint8_t> datagram,
                          std::uint64_t now_us);
  void Tick(std::uint64_t now_us);

  void RecordTransportDrops(std::uint64_t decode_errors_delta,
                            std::uint64_t send_errors_delta,
                            std::uint64_t now_us);

  bool ClockSynced(std::uint64_t now_us);
  bool PeerAlive(std::uint64_t now_us) const noexcept;
  ::rtms_udp::RtmsUdpStatus BuildStatus(std::uint64_t now_us);

  std::uint32_t local_boot_id() const noexcept {
    return options_.local_boot_id;
  }
  std::uint32_t active_peer_boot_id() const noexcept {
    return active_peer_boot_id_;
  }
  const hardware::ClockOffsetEstimator& clock_estimator() const noexcept {
    return clock_estimator_;
  }

 private:
  struct ExportTopicState {
    std::uint64_t topic_hash{0};
    std::uint64_t schema_hash{0};
    std::size_t message_bytes{0};
    std::uint32_t next_msg_seq{1};
  };

  struct ImportTopicState {
    std::uint64_t topic_hash{0};
    std::uint64_t schema_hash{0};
    std::size_t message_bytes{0};
    TimestampPatchPlan patch_plan;
  };

  struct SentPing {
    std::uint32_t msg_seq{0};
    std::uint64_t t1_us{0};
  };

  void EmitClockPing(std::uint64_t now_us);
  void HandleClockPing(const WireHeader& hdr, const ClockExchangePayload& ping,
                       std::uint64_t now_us);
  void HandleClockPong(const WireHeader& hdr, const ClockExchangePayload& pong,
                       std::uint64_t local_t4_us);
  void HandleData(const WireHeader& hdr, std::span<const std::uint8_t> payload,
                  std::uint64_t now_us);
  bool SendEncodedDatagram(std::size_t bytes, std::uint64_t now_us);
  std::size_t FindImportIndex(std::uint64_t topic_hash) const noexcept;

  Options options_;
  SendDatagramFn send_datagram_;
  PublishImportedFn publish_imported_;
  Reassembler reassembler_;
  hardware::ClockOffsetEstimator clock_estimator_;

  std::vector<ExportTopicState> export_topics_;
  std::vector<ImportTopicState> import_topics_;

  std::array<std::uint8_t, kMaxDatagramBytes> tx_buffer_{};
  std::array<SentPing, kSentPingRingSize> sent_pings_{};
  std::size_t sent_ping_cursor_{0};
  std::uint32_t next_ping_seq_{1};

  std::uint32_t active_peer_boot_id_{0};
  std::uint64_t last_pong_t3_us_{0};
  bool have_exchange_{false};
  std::uint64_t last_exchange_receipt_us_{0};
  bool has_peer_contact_{false};
  std::uint64_t last_peer_contact_us_{0};

  std::uint64_t frames_sent_count_{0};
  std::uint64_t frames_received_count_{0};
  std::uint64_t messages_exported_count_{0};
  std::uint64_t messages_imported_count_{0};
  std::uint64_t decode_errors_count_{0};
  std::uint64_t schema_mismatch_drops_count_{0};
  std::uint64_t clock_unsynced_drops_count_{0};
  std::uint64_t reassembly_drops_count_{0};
  std::uint64_t reassembly_evictions_count_{0};
  std::uint64_t duplicate_drops_count_{0};
  std::uint64_t send_would_block_count_{0};
  std::uint64_t send_errors_count_{0};
  std::uint64_t rtt_rejected_count_{0};
  std::uint64_t peer_boot_resets_count_{0};

  bool has_schema_mismatch_event_{false};
  std::uint64_t last_schema_mismatch_us_{0};
  bool has_backpressure_event_{false};
  std::uint64_t last_backpressure_us_{0};
  bool has_peer_restarted_event_{false};
  std::uint64_t last_peer_restarted_us_{0};
};

}  // namespace talos::rtms_udp
