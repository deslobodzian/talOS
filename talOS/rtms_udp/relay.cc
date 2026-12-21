#include "talOS/rtms_udp/relay.h"

#include <algorithm>
#include <limits>
#include <stdexcept>
#include <utility>

namespace talos::rtms_udp {
namespace {

constexpr std::int64_t kNsPerUs = 1000;
constexpr std::size_t kInvalidIndex = std::numeric_limits<std::size_t>::max();

std::int64_t TranslatePublishTimeNs(std::uint64_t remote_us,
                                    std::int64_t offset_us) noexcept {
  const __int128 sum_us =
      static_cast<__int128>(remote_us) + static_cast<__int128>(offset_us);
  const __int128 clamped_us = sum_us < 0 ? 0 : sum_us;
  const __int128 ns = clamped_us * static_cast<__int128>(kNsPerUs);
  constexpr __int128 kMaxInt64 = std::numeric_limits<std::int64_t>::max();
  return static_cast<std::int64_t>(ns > kMaxInt64 ? kMaxInt64 : ns);
}

bool AlertActive(bool has_event, std::uint64_t event_us,
                 std::uint64_t now_us) noexcept {
  return has_event && now_us >= event_us &&
         (now_us - event_us) < kAlertHoldWindowUs;
}

}  // namespace

Relay::Relay(Options options, SendDatagramFn send_datagram,
             PublishImportedFn publish_imported)
    : options_{options},
      send_datagram_{std::move(send_datagram)},
      publish_imported_{std::move(publish_imported)},
      reassembler_{options.max_reassembly_topics,
                   options.reassembly_timeout_us} {
  if (options_.local_boot_id == 0) {
    throw std::invalid_argument("rtms_udp: local_boot_id must be nonzero");
  }
  if (options_.sync_stale_timeout_us == 0 || options_.max_rtt_us == 0) {
    throw std::invalid_argument(
        "rtms_udp: sync_stale_timeout_us and max_rtt_us must be positive");
  }
  if (!send_datagram_ || !publish_imported_) {
    throw std::invalid_argument(
        "rtms_udp: Relay requires send_datagram and publish_imported "
        "callbacks");
  }
}

std::size_t Relay::AddExportTopic(std::string_view topic,
                                  std::uint64_t schema_hash,
                                  std::size_t message_bytes) {
  if (topic.empty() || schema_hash == 0 || message_bytes == 0 ||
      message_bytes > kMaxMessageBytes) {
    throw std::invalid_argument("rtms_udp: invalid export topic metadata");
  }
  const std::uint64_t topic_hash = Fnv1a64TopicHash(topic);
  for (const auto& existing : export_topics_) {
    if (existing.topic_hash == topic_hash) {
      throw std::invalid_argument("rtms_udp: duplicate export topic hash");
    }
  }
  export_topics_.push_back({
      .topic_hash = topic_hash,
      .schema_hash = schema_hash,
      .message_bytes = message_bytes,
      .next_msg_seq = 1,
  });
  return export_topics_.size() - 1;
}

std::size_t Relay::AddImportTopic(std::string_view topic,
                                  std::uint64_t schema_hash,
                                  std::size_t message_bytes,
                                  TimestampPatchPlan patch_plan) {
  if (topic.empty() || schema_hash == 0 || message_bytes == 0 ||
      message_bytes > kMaxMessageBytes ||
      patch_plan.expected_message_bytes() != message_bytes) {
    throw std::invalid_argument("rtms_udp: invalid import topic metadata");
  }
  const std::uint64_t topic_hash = Fnv1a64TopicHash(topic);
  for (const auto& existing : import_topics_) {
    if (existing.topic_hash == topic_hash) {
      throw std::invalid_argument("rtms_udp: duplicate import topic hash");
    }
  }
  import_topics_.push_back({
      .topic_hash = topic_hash,
      .schema_hash = schema_hash,
      .message_bytes = message_bytes,
      .patch_plan = std::move(patch_plan),
  });
  return import_topics_.size() - 1;
}

bool Relay::ExportMessage(std::size_t export_index,
                          std::span<const std::byte> payload,
                          std::uint64_t publish_time_us, std::uint64_t now_us) {
  if (export_index >= export_topics_.size()) {
    return false;
  }
  ExportTopicState& topic = export_topics_[export_index];
  if (payload.size() != topic.message_bytes) {
    return false;
  }

  const std::uint32_t seq = topic.next_msg_seq;
  topic.next_msg_seq =
      (seq == std::numeric_limits<std::uint32_t>::max()) ? 1 : (seq + 1);
  const std::size_t chunk_count = ExpectedChunkCount(payload.size());
  const std::uint8_t flags =
      ClockSynced(now_us) ? kWireFlagClockSynced : kWireFlagNone;

  bool all_sent = true;
  for (std::size_t chunk_idx = 0; chunk_idx < chunk_count; ++chunk_idx) {
    const std::size_t offset = chunk_idx * kMaxPayloadBytes;
    const std::size_t chunk_len =
        std::min(kMaxPayloadBytes, payload.size() - offset);
    const WireHeader hdr{
        .frame_type = FrameType::kData,
        .flags = flags,
        .boot_id = options_.local_boot_id,
        .topic_hash = topic.topic_hash,
        .schema_hash = topic.schema_hash,
        .msg_seq = seq,
        .chunk_index = static_cast<std::uint8_t>(chunk_idx),
        .chunk_count = static_cast<std::uint8_t>(chunk_count),
        .total_bytes = static_cast<std::uint16_t>(payload.size()),
        .publish_time_us = publish_time_us,
    };
    const std::span<const std::uint8_t> chunk_u8{
        reinterpret_cast<const std::uint8_t*>(payload.data() + offset),
        chunk_len};
    std::size_t written = 0;
    if (!EncodeDatagram(hdr, chunk_u8, tx_buffer_, &written) ||
        !SendEncodedDatagram(written, now_us)) {
      all_sent = false;
    }
  }
  if (all_sent) {
    ++messages_exported_count_;
  }
  return all_sent;
}

void Relay::OnDatagramReceived(std::span<const std::uint8_t> datagram,
                               std::uint64_t now_us) {
  ++frames_received_count_;
  const auto decoded = DecodeDatagram(datagram);
  if (!decoded) {
    ++decode_errors_count_;
    return;
  }
  const WireHeader& hdr = decoded->header;
  switch (hdr.frame_type) {
    case FrameType::kClockPing: {
      const auto ping =
          DecodeClockExchange(FrameType::kClockPing, decoded->payload);
      if (!ping) {
        ++decode_errors_count_;
        return;
      }
      HandleClockPing(hdr, *ping, now_us);
      return;
    }
    case FrameType::kClockPong: {
      const auto pong =
          DecodeClockExchange(FrameType::kClockPong, decoded->payload);
      if (!pong) {
        ++decode_errors_count_;
        return;
      }
      HandleClockPong(hdr, *pong, now_us);
      return;
    }
    case FrameType::kData:
      HandleData(hdr, decoded->payload, now_us);
      return;
  }
}

void Relay::Tick(std::uint64_t now_us) {
  reassembly_evictions_count_ += reassembler_.ExpireStale(now_us);
  (void)ClockSynced(now_us);
  EmitClockPing(now_us);
}

void Relay::RecordTransportDrops(std::uint64_t decode_errors_delta,
                                 std::uint64_t send_errors_delta,
                                 std::uint64_t now_us) {
  decode_errors_count_ += decode_errors_delta;
  if (send_errors_delta > 0) {
    send_errors_count_ += send_errors_delta;
    has_backpressure_event_ = true;
    last_backpressure_us_ = now_us;
  }
}

bool Relay::ClockSynced(std::uint64_t now_us) {
  clock_estimator_.Expire(now_us);
  return clock_estimator_.accuracy_valid() && have_exchange_ &&
         now_us >= last_exchange_receipt_us_ &&
         (now_us - last_exchange_receipt_us_) <= options_.sync_stale_timeout_us;
}

bool Relay::PeerAlive(std::uint64_t now_us) const noexcept {
  return active_peer_boot_id_ != 0 && has_peer_contact_ &&
         now_us >= last_peer_contact_us_ &&
         (now_us - last_peer_contact_us_) <= options_.sync_stale_timeout_us;
}

::rtms_udp::RtmsUdpStatus Relay::BuildStatus(std::uint64_t now_us) {
  const bool synced = ClockSynced(now_us);
  const bool alive = PeerAlive(now_us);

  ::rtms_udp::RtmsUdpStatus status{};
  status.mutate_frames_sent_count(frames_sent_count_);
  status.mutate_frames_received_count(frames_received_count_);
  status.mutate_messages_exported_count(messages_exported_count_);
  status.mutate_messages_imported_count(messages_imported_count_);
  status.mutate_decode_errors_count(decode_errors_count_);
  status.mutate_schema_mismatch_drops_count(schema_mismatch_drops_count_);
  status.mutate_clock_unsynced_drops_count(clock_unsynced_drops_count_);
  status.mutate_reassembly_drops_count(reassembly_drops_count_);
  status.mutate_reassembly_evictions_count(reassembly_evictions_count_);
  status.mutate_duplicate_drops_count(duplicate_drops_count_);
  status.mutate_send_would_block_count(send_would_block_count_);
  status.mutate_send_errors_count(send_errors_count_);
  status.mutate_rtt_rejected_count(rtt_rejected_count_ +
                                   clock_estimator_.rtt_rejected_count());
  status.mutate_peer_boot_resets_count(peer_boot_resets_count_);
  status.mutate_clock_boot_id(static_cast<std::uint64_t>(active_peer_boot_id_));
  status.mutate_clock_offset_us(synced ? clock_estimator_.bounded_offset_us()
                                       : 0);
  status.mutate_clock_uncertainty_us(synced ? clock_estimator_.uncertainty_us()
                                            : 0);
  status.mutate_clock_round_trip_us(synced ? clock_estimator_.round_trip_us()
                                           : 0);
  status.mutate_local_boot_id(
      static_cast<std::uint64_t>(options_.local_boot_id));
  status.mutate_exported_topic_count(
      static_cast<std::uint32_t>(export_topics_.size()));
  status.mutate_imported_topic_count(
      static_cast<std::uint32_t>(import_topics_.size()));
  status.mutate_clock_synced(synced);
  status.mutate_peer_alive(alive);
  status.mutate_alert_error_clock_unsynced(alive && !synced);
  status.mutate_alert_warning_peer_offline(!alive);
  status.mutate_alert_warning_schema_mismatch(AlertActive(
      has_schema_mismatch_event_, last_schema_mismatch_us_, now_us));
  status.mutate_alert_warning_send_backpressure(
      AlertActive(has_backpressure_event_, last_backpressure_us_, now_us));
  status.mutate_alert_warning_peer_restarted(
      AlertActive(has_peer_restarted_event_, last_peer_restarted_us_, now_us));
  status.mutate_reserved_flag_mask(0);
  return status;
}

void Relay::EmitClockPing(std::uint64_t now_us) {
  const std::uint64_t t1_us = std::max<std::uint64_t>(1, now_us);
  const std::uint32_t seq = next_ping_seq_;
  next_ping_seq_ =
      (seq == std::numeric_limits<std::uint32_t>::max()) ? 1 : (seq + 1);
  sent_pings_[sent_ping_cursor_] = SentPing{.msg_seq = seq, .t1_us = t1_us};
  sent_ping_cursor_ = (sent_ping_cursor_ + 1) % sent_pings_.size();

  const WireHeader hdr{
      .frame_type = FrameType::kClockPing,
      .flags = ClockSynced(now_us) ? kWireFlagClockSynced : kWireFlagNone,
      .boot_id = options_.local_boot_id,
      .topic_hash = 0,
      .schema_hash = 0,
      .msg_seq = seq,
      .chunk_index = 0,
      .chunk_count = 1,
      .total_bytes = static_cast<std::uint16_t>(kClockExchangePayloadBytes),
      .publish_time_us = 0,
  };
  const ClockExchangePayload ping{.t1_us = t1_us, .t2_us = 0, .t3_us = 0};
  const std::span<std::uint8_t> out{tx_buffer_};
  if (EncodeHeader(hdr, out) &&
      EncodeClockExchange(FrameType::kClockPing, ping,
                          out.subspan(kHeaderBytes))) {
    (void)SendEncodedDatagram(kHeaderBytes + kClockExchangePayloadBytes,
                              now_us);
  }
}

void Relay::HandleClockPing(const WireHeader& hdr,
                            const ClockExchangePayload& ping,
                            std::uint64_t now_us) {
  if (active_peer_boot_id_ != 0 && hdr.boot_id == active_peer_boot_id_) {
    has_peer_contact_ = true;
    last_peer_contact_us_ = now_us;
  }

  const std::uint64_t t2_us = std::max<std::uint64_t>(1, now_us);
  const std::uint64_t t3_us = std::max<std::uint64_t>(t2_us, now_us);
  const WireHeader pong_hdr{
      .frame_type = FrameType::kClockPong,
      .flags = ClockSynced(now_us) ? kWireFlagClockSynced : kWireFlagNone,
      .boot_id = options_.local_boot_id,
      .topic_hash = 0,
      .schema_hash = 0,
      .msg_seq = hdr.msg_seq,
      .chunk_index = 0,
      .chunk_count = 1,
      .total_bytes = static_cast<std::uint16_t>(kClockExchangePayloadBytes),
      .publish_time_us = 0,
  };
  const ClockExchangePayload pong{
      .t1_us = ping.t1_us, .t2_us = t2_us, .t3_us = t3_us};
  const std::span<std::uint8_t> out{tx_buffer_};
  if (EncodeHeader(pong_hdr, out) &&
      EncodeClockExchange(FrameType::kClockPong, pong,
                          out.subspan(kHeaderBytes))) {
    (void)SendEncodedDatagram(kHeaderBytes + kClockExchangePayloadBytes,
                              now_us);
  }
}

void Relay::HandleClockPong(const WireHeader& hdr,
                            const ClockExchangePayload& pong,
                            std::uint64_t local_t4_us) {
  const std::uint64_t boot_id_u64 = static_cast<std::uint64_t>(hdr.boot_id);
  if (local_t4_us < pong.t1_us || clock_estimator_.retired(boot_id_u64)) {
    return;
  }
  SentPing* matched = nullptr;
  for (SentPing& entry : sent_pings_) {
    if (entry.msg_seq != 0 && entry.msg_seq == hdr.msg_seq &&
        entry.t1_us == pong.t1_us) {
      matched = &entry;
      break;
    }
  }
  if (matched == nullptr) {
    return;
  }
  // Consume the matched probe so duplicate pongs cannot replay it.
  matched->msg_seq = 0;

  const std::uint64_t rtt_us = local_t4_us - pong.t1_us;
  if (rtt_us > options_.max_rtt_us) {
    ++rtt_rejected_count_;
    return;
  }

  if (hdr.boot_id != active_peer_boot_id_) {
    if (active_peer_boot_id_ != 0) {
      ++peer_boot_resets_count_;
      has_peer_restarted_event_ = true;
      last_peer_restarted_us_ = local_t4_us;
    }
    active_peer_boot_id_ = hdr.boot_id;
    reassembler_.ResetAll();
    last_pong_t3_us_ = 0;
    have_exchange_ = false;
  }

  if (pong.t3_us <= last_pong_t3_us_) {
    return;
  }

  // Mandatory order: Observe enters boot_id into BootHistory before
  // ObserveExchange checks boots_.current(boot_id).
  if (!clock_estimator_.Observe(boot_id_u64, pong.t3_us, local_t4_us,
                                /*answers_probe=*/true)) {
    return;
  }
  clock_estimator_.ObserveExchange(boot_id_u64, pong.t1_us, pong.t2_us,
                                   local_t4_us);
  last_pong_t3_us_ = pong.t3_us;
  has_peer_contact_ = true;
  last_peer_contact_us_ = local_t4_us;
  if (clock_estimator_.accuracy_valid()) {
    last_exchange_receipt_us_ = local_t4_us;
    have_exchange_ = true;
  }
}

void Relay::HandleData(const WireHeader& hdr,
                       std::span<const std::uint8_t> payload,
                       std::uint64_t now_us) {
  const std::size_t import_idx = FindImportIndex(hdr.topic_hash);
  if (import_idx == kInvalidIndex) {
    ++decode_errors_count_;
    return;
  }
  const ImportTopicState& topic = import_topics_[import_idx];
  if (hdr.schema_hash != topic.schema_hash ||
      hdr.total_bytes != topic.message_bytes) {
    ++schema_mismatch_drops_count_;
    has_schema_mismatch_event_ = true;
    last_schema_mismatch_us_ = now_us;
    return;
  }

  const bool synced = ClockSynced(now_us);
  if (!synced || hdr.boot_id != active_peer_boot_id_) {
    ++clock_unsynced_drops_count_;
    return;
  }
  has_peer_contact_ = true;
  last_peer_contact_us_ = now_us;

  const ReassembleResult res = reassembler_.AcceptChunk(hdr, payload, now_us);
  reassembly_drops_count_ += res.dropped_incomplete_count;
  switch (res.status) {
    case ReassembleResult::Status::kPending:
      return;
    case ReassembleResult::Status::kDuplicateDropped:
      ++duplicate_drops_count_;
      return;
    case ReassembleResult::Status::kInvalidChunk:
      ++decode_errors_count_;
      return;
    case ReassembleResult::Status::kComplete: {
      const std::int64_t offset_us = clock_estimator_.bounded_offset_us();
      if (!topic.patch_plan.RewriteInPlace(res.payload, offset_us)) {
        ++decode_errors_count_;
        return;
      }
      const std::int64_t publish_ns =
          TranslatePublishTimeNs(res.publish_time_us, offset_us);
      if (publish_imported_(import_idx, res.payload, publish_ns)) {
        ++messages_imported_count_;
      }
      return;
    }
  }
}

bool Relay::SendEncodedDatagram(std::size_t bytes, std::uint64_t now_us) {
  const UdpSendStatus status =
      send_datagram_(std::span<const std::uint8_t>{tx_buffer_.data(), bytes});
  switch (status) {
    case UdpSendStatus::kOk:
      ++frames_sent_count_;
      return true;
    case UdpSendStatus::kWouldBlock:
      ++send_would_block_count_;
      has_backpressure_event_ = true;
      last_backpressure_us_ = now_us;
      return false;
    case UdpSendStatus::kInvalidArgument:
    case UdpSendStatus::kError:
      ++send_errors_count_;
      has_backpressure_event_ = true;
      last_backpressure_us_ = now_us;
      return false;
  }
  return false;
}

std::size_t Relay::FindImportIndex(std::uint64_t topic_hash) const noexcept {
  for (std::size_t i = 0; i < import_topics_.size(); ++i) {
    if (import_topics_[i].topic_hash == topic_hash) {
      return i;
    }
  }
  return kInvalidIndex;
}

}  // namespace talos::rtms_udp
