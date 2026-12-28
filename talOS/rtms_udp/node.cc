#include "talOS/rtms_udp/node.h"

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <random>
#include <set>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "talOS/events/manifest.h"
#include "talOS/introspection/describe.h"
#include "talOS/introspection/names.h"
#include "talOS/node/access.h"
#include "talOS/rtms_udp/timestamp_rewriter.h"
#include "talOS/rtms_udp/wire.h"
#include "talOS/schema/identity.h"

namespace talos::rtms_udp {
namespace {

constexpr std::int64_t kMinPort = 1;
constexpr std::int64_t kMaxPort = 65535;
constexpr std::int64_t kMinSyncStaleTimeoutUs = 10'000;
constexpr std::int64_t kMaxSyncStaleTimeoutUs = 1'000'000;
constexpr std::int64_t kMinRttUs = 1'000;
constexpr std::int64_t kMaxRttUs = 500'000;
constexpr std::int64_t kNsPerUs = 1000;
constexpr std::string_view kStatusTopic = "/rtms_udp/status";

std::uint32_t GenerateNonZeroBootId() {
  std::random_device rng;
  std::uint32_t id = static_cast<std::uint32_t>(rng());
  if (id == 0) {
    id = static_cast<std::uint32_t>(rng());
  }
  return id != 0 ? id : 1u;
}

std::uint16_t ReadPortParam(const Node& node, std::string_view key) {
  const auto port = node.param<std::int64_t>(key);
  if (port < kMinPort || port > kMaxPort) {
    throw std::invalid_argument("rtms_udp: " + std::string{key} + " = " +
                                std::to_string(port) +
                                " is outside [1, 65535]");
  }
  return static_cast<std::uint16_t>(port);
}

std::uint64_t ReadBoundedUsParam(const Node& node, std::string_view key,
                                 std::int64_t fallback, std::int64_t min_us,
                                 std::int64_t max_us) {
  const auto val = node.param<std::int64_t>(key, fallback);
  if (val < min_us || val > max_us) {
    throw std::invalid_argument("rtms_udp: " + std::string{key} + " = " +
                                std::to_string(val) + " is outside [" +
                                std::to_string(min_us) + ", " +
                                std::to_string(max_us) + "]");
  }
  return static_cast<std::uint64_t>(val);
}

void ValidateTopicCommon(std::string_view topic, std::string_view list_name) {
  if (const auto problem = introspect::naming::CheckTopicName(topic)) {
    throw std::invalid_argument("rtms_udp: invalid " + std::string{list_name} +
                                " topic '" + std::string{topic} +
                                "': " + *problem);
  }
  if (topic == "/hw" || topic.starts_with("/hw/") ||
      introspect::naming::IsHardwareRequest(topic) ||
      introspect::naming::IsDriverStationTopic(topic)) {
    throw std::invalid_argument("rtms_udp: " + std::string{list_name} +
                                " refuses /hw topic '" + std::string{topic} +
                                "'");
  }
  if (introspect::naming::IsTargetLane(topic) ||
      introspect::naming::TargetLaneCollisionParts(topic).has_value()) {
    throw std::invalid_argument("rtms_udp: " + std::string{list_name} +
                                " refuses target lane '" + std::string{topic} +
                                "'");
  }
}

void ValidateTopicLists(const std::vector<std::string>& export_topics,
                        const std::vector<std::string>& import_topics) {
  std::set<std::string_view> export_set;
  std::set<std::uint64_t> export_hashes;
  for (const std::string& topic : export_topics) {
    ValidateTopicCommon(topic, "export_topics");
    if (!export_set.insert(topic).second) {
      throw std::invalid_argument("rtms_udp: duplicate export_topics entry '" +
                                  topic + "'");
    }
    if (!export_hashes.insert(Fnv1a64TopicHash(topic)).second) {
      throw std::invalid_argument(
          "rtms_udp: topic hash collision in export_topics for '" + topic +
          "'");
    }
  }

  std::set<std::string_view> import_set;
  std::set<std::uint64_t> import_hashes;
  for (const std::string& topic : import_topics) {
    ValidateTopicCommon(topic, "import_topics");
    if (topic == kStatusTopic) {
      throw std::invalid_argument(
          "rtms_udp: import_topics refuses own status topic "
          "'/rtms_udp/status'");
    }
    if (export_set.contains(topic)) {
      throw std::invalid_argument("rtms_udp: topic '" + topic +
                                  "' cannot appear in both export_topics and "
                                  "import_topics");
    }
    if (!import_set.insert(topic).second) {
      throw std::invalid_argument("rtms_udp: duplicate import_topics entry '" +
                                  topic + "'");
    }
    if (!import_hashes.insert(Fnv1a64TopicHash(topic)).second) {
      throw std::invalid_argument(
          "rtms_udp: topic hash collision in import_topics for '" + topic +
          "'");
    }
  }
}

void ValidateDiscoveredSource(const introspect::naming::SourceShape& source,
                              std::string_view topic) {
  if (source.bfbs.empty() || source.schema.empty()) {
    throw std::invalid_argument(
        "rtms_udp: topic '" + std::string{topic} +
        "' lacks reflection schema (bfbs); BytePublisher and typeless topics "
        "cannot be relayed");
  }
  if (!schema::EnvelopeInner(source.schema).empty()) {
    throw std::invalid_argument("rtms_udp: topic '" + std::string{topic} +
                                "' carries TargetEnvelope schema '" +
                                source.schema + "' which cannot be relayed");
  }
  if (source.message_bytes == 0 || source.message_bytes > kMaxMessageBytes) {
    throw std::invalid_argument(
        "rtms_udp: topic '" + std::string{topic} + "' size " +
        std::to_string(source.message_bytes) + " B exceeds [1, " +
        std::to_string(kMaxMessageBytes) + "] B");
  }
  if (source.alignment == 0 || source.alignment > kMessageAlignment ||
      (source.alignment & (source.alignment - 1)) != 0) {
    throw std::invalid_argument("rtms_udp: topic '" + std::string{topic} +
                                "' has invalid alignment " +
                                std::to_string(source.alignment));
  }
}

const introspect::naming::SourceShape& FindExportSender(
    const detail::DeclaredGraph& graph, std::string_view topic) {
  const introspect::naming::SourceShape* found = nullptr;
  for (const auto& desc : graph) {
    for (const auto& source : desc.sources) {
      if (source.kind == event::SourceKind::SENDER && source.name == topic) {
        if (found != nullptr) {
          throw std::invalid_argument(
              "rtms_udp: multiple senders found in declared_graph for "
              "export topic '" +
              std::string{topic} + "'");
        }
        found = &source;
      }
    }
  }
  if (found == nullptr) {
    throw std::invalid_argument(
        "rtms_udp: no SENDER found in declared_graph for export topic '" +
        std::string{topic} + "'");
  }
  ValidateDiscoveredSource(*found, topic);
  return *found;
}

const introspect::naming::SourceShape& FindImportWatcher(
    const detail::DeclaredGraph& graph, std::string_view topic) {
  const introspect::naming::SourceShape* first = nullptr;
  for (const auto& desc : graph) {
    if (desc.reads_graph) {
      continue;
    }
    for (const auto& source : desc.sources) {
      if (source.kind != event::SourceKind::WATCHER || source.name != topic) {
        continue;
      }
      ValidateDiscoveredSource(source, topic);
      if (first == nullptr) {
        first = &source;
      } else if (first->schema != source.schema ||
                 first->schema_hash != source.schema_hash ||
                 first->message_bytes != source.message_bytes ||
                 first->alignment != source.alignment) {
        throw std::invalid_argument(
            "rtms_udp: watchers disagree on schema/layout for import topic '" +
            std::string{topic} + "'");
      }
    }
  }
  if (first == nullptr) {
    throw std::invalid_argument(
        "rtms_udp: no non-reads_graph WATCHER found in declared_graph for "
        "import topic '" +
        std::string{topic} + "'");
  }
  return *first;
}

}  // namespace

RtmsUdpNode::RtmsUdpNode(Node& node) : RtmsUdpNode{node, 0} {}

RtmsUdpNode::RtmsUdpNode(Node& node, std::uint32_t local_boot_id)
    : node_{node},
      status_pub_{node.publish<::rtms_udp::RtmsUdpStatus>(kStatusTopic)} {
  const std::string bind_address =
      node.param<std::string>("bind_address", "0.0.0.0");
  std::uint32_t unused_be = 0;
  if (!UdpLink::ParseBindAddress(bind_address, unused_be)) {
    throw std::invalid_argument("rtms_udp: invalid bind_address '" +
                                bind_address + "'");
  }
  const std::uint16_t bind_port = ReadPortParam(node, "bind_port");

  const std::string peer_address = node.param<std::string>("peer_address");
  if (!UdpLink::ParsePeerAddress(peer_address, unused_be)) {
    throw std::invalid_argument("rtms_udp: invalid peer_address '" +
                                peer_address + "'");
  }
  const std::uint16_t peer_port = ReadPortParam(node, "peer_port");

  const std::vector<std::string> export_topics =
      node.param<std::vector<std::string>>("export_topics", {});
  const std::vector<std::string> import_topics =
      node.param<std::vector<std::string>>("import_topics", {});
  ValidateTopicLists(export_topics, import_topics);

  const std::uint64_t sync_stale_timeout_us =
      ReadBoundedUsParam(node, "sync_stale_timeout_us",
                         static_cast<std::int64_t>(kDefaultSyncStaleTimeoutUs),
                         kMinSyncStaleTimeoutUs, kMaxSyncStaleTimeoutUs);
  const std::uint64_t max_rtt_us = ReadBoundedUsParam(
      node, "max_rtt_us", static_cast<std::int64_t>(kDefaultMaxRttUs),
      kMinRttUs, kMaxRttUs);

  const detail::DeclaredGraph* graph = detail::NodeAccess::declared_graph(node);
  if (graph == nullptr) {
    if (node.describing()) {
      return;
    }
    throw std::runtime_error(
        "rtms_udp: declared_graph is required outside --describe");
  }

  const std::uint32_t boot_id =
      local_boot_id != 0 ? local_boot_id : GenerateNonZeroBootId();
  relay_ = std::make_unique<Relay>(
      Relay::Options{
          .local_boot_id = boot_id,
          .sync_stale_timeout_us = sync_stale_timeout_us,
          .max_rtt_us = max_rtt_us,
      },
      [this](std::span<const std::uint8_t> datagram) {
        return SendDatagram(datagram);
      },
      [this](std::size_t import_index, std::span<const std::byte> payload,
             std::int64_t publish_time_ns) {
        const ImportEntry& entry = imports_[import_index];
        return detail::NodeAccess::publisher_send_at(
            node_, entry.pub_index, payload.data(), entry.message_bytes,
            publish_time_ns);
      });

  exports_.resize(export_topics.size());
  for (std::size_t i = 0; i < export_topics.size(); ++i) {
    const std::string& topic = export_topics[i];
    const auto& src = FindExportSender(*graph, topic);
    const std::size_t export_idx =
        relay_->AddExportTopic(topic, src.schema_hash, src.message_bytes);
    exports_[export_idx].message_bytes = src.message_bytes;

    const schema::Identity schema_id{src.schema, src.schema_hash, src.bfbs};
    const std::size_t sub_idx = detail::NodeAccess::add_subscription(
        node, topic, src.message_bytes, src.alignment, schema_id,
        /*optional=*/false,
        [this, export_idx](const void* payload) {
          const ExportEntry& entry = exports_[export_idx];
          const Time now = node_.now();
          const Duration age =
              detail::NodeAccess::subscription_age(node_, entry.sub_index);
          const Time publish_time = now - age;
          const std::uint64_t publish_us =
              publish_time.nanos() <= 0
                  ? 0
                  : static_cast<std::uint64_t>(publish_time.nanos()) / kNsPerUs;
          relay_->ExportMessage(
              export_idx,
              std::span<const std::byte>{static_cast<const std::byte*>(payload),
                                         entry.message_bytes},
              publish_us, NowUs());
        },
        /*prompt=*/true);
    exports_[export_idx].sub_index = sub_idx;
  }

  imports_.resize(import_topics.size());
  for (std::size_t i = 0; i < import_topics.size(); ++i) {
    const std::string& topic = import_topics[i];
    const auto& src = FindImportWatcher(*graph, topic);
    const std::span<const std::uint8_t> bfbs_u8{
        reinterpret_cast<const std::uint8_t*>(src.bfbs.data()),
        src.bfbs.size()};
    std::string compile_err;
    auto patch_plan =
        TimestampPatchPlan::Compile(bfbs_u8, src.schema, &compile_err);
    if (!patch_plan) {
      throw std::invalid_argument(
          "rtms_udp: failed to compile timestamp patch plan for '" + topic +
          "' (" + src.schema + "): " + compile_err);
    }

    const std::size_t import_idx = relay_->AddImportTopic(
        topic, src.schema_hash, src.message_bytes, std::move(*patch_plan));
    const schema::Identity schema_id{src.schema, src.schema_hash, src.bfbs};
    const std::size_t pub_idx = detail::NodeAccess::add_relay_publisher(
        node, topic, src.message_bytes, src.alignment, schema_id);
    imports_[import_idx] =
        ImportEntry{.pub_index = pub_idx, .message_bytes = src.message_bytes};
  }

  if (node.describing()) {
    return;
  }

  if (!link_.Open(bind_address, bind_port, peer_address, peer_port)) {
    throw std::runtime_error("rtms_udp: failed to bind UDP socket on " +
                             bind_address + ":" + std::to_string(bind_port));
  }
  live_opened_ = true;
  watched_fd_ = link_.fd();

  detail::NodeAccess::watch_fd(node, watched_fd_, [this] { DrainUdp(); });
  node.every(kPeriodicTickMs, [this] { OnPeriodicTick(); });
}

UdpSendStatus RtmsUdpNode::SendDatagram(
    std::span<const std::uint8_t> datagram) {
  const UdpSendStatus status = link_.Send(datagram);
  if (status == UdpSendStatus::kOk) {
    has_send_error_streak_ = false;
    send_error_streak_start_us_ = 0;
    return status;
  }
  if (status == UdpSendStatus::kError) {
    const int err = link_.last_send_error();
    last_reopen_reason_errno_ = err;
    if (UdpLink::SendErrorNeedsNewSocket(err)) {
      reopen_requested_ = true;
    } else if (!has_send_error_streak_) {
      has_send_error_streak_ = true;
      send_error_streak_start_us_ = NowUs();
    }
  }
  return status;
}

void RtmsUdpNode::MaybeReopenSocket(std::uint64_t now_us) {
  if (!live_opened_) {
    return;
  }
  const bool persistent_send_error =
      has_send_error_streak_ && now_us >= send_error_streak_start_us_ &&
      (now_us - send_error_streak_start_us_) >= kPersistentSendErrorReopenUs;
  if (!reopen_requested_ && !persistent_send_error && link_.IsOpen()) {
    return;
  }
  if (has_reopen_attempt_ && now_us >= last_reopen_attempt_us_ &&
      (now_us - last_reopen_attempt_us_) < kSocketReopenIntervalUs) {
    return;
  }
  has_reopen_attempt_ = true;
  last_reopen_attempt_us_ = now_us;

  // Unregister the old fd before closing it so kqueue/epoll never tracks a
  // closed or recycled descriptor.
  if (watched_fd_ >= 0) {
    detail::NodeAccess::replace_watch_fd(node_, watched_fd_, -1);
    watched_fd_ = -1;
  }
  const int reason_errno = last_reopen_reason_errno_;
  if (link_.Reopen()) {
    watched_fd_ = link_.fd();
    detail::NodeAccess::replace_watch_fd(node_, -1, watched_fd_);
    ++socket_reopens_count_;
    reopen_requested_ = false;
    has_send_error_streak_ = false;
    send_error_streak_start_us_ = 0;
    if (socket_reopens_count_ <= 3 || socket_reopens_count_ % 30 == 0) {
      std::fprintf(
          stderr,
          "rtms_udp: reopened UDP socket (port=%u, count=%llu, "
          "last_errno=%d: %s)\n",
          static_cast<unsigned>(link_.bound_port()),
          static_cast<unsigned long long>(socket_reopens_count_), reason_errno,
          std::strerror(reason_errno));
    }
  } else {
    reopen_requested_ = true;
    ++socket_reopen_failures_count_;
    const int open_err = link_.last_recv_error();
    if (socket_reopen_failures_count_ <= 3 ||
        socket_reopen_failures_count_ % 30 == 0) {
      std::fprintf(
          stderr,
          "rtms_udp: UDP socket reopen failed (last_errno=%d: %s, "
          "open_errno=%d: %s); retrying in %llu ms\n",
          reason_errno, std::strerror(reason_errno), open_err,
          std::strerror(open_err),
          static_cast<unsigned long long>(kSocketReopenIntervalUs / 1000));
    }
  }
}

void RtmsUdpNode::DrainUdp() {
  if (!live_opened_ || relay_ == nullptr || !link_.IsOpen()) {
    return;
  }
  const std::uint64_t now_us = NowUs();
  std::uint64_t recv_errors = 0;
  std::span<const std::uint8_t> datagram;
  for (std::size_t i = 0; i < kMaxDatagramsPerWake; ++i) {
    const UdpReceiveStatus status = link_.Receive(datagram);
    if (status == UdpReceiveStatus::kOk) {
      relay_->OnDatagramReceived(datagram, now_us);
      continue;
    }
    if (status == UdpReceiveStatus::kOversizedDropped ||
        status == UdpReceiveStatus::kPeerMismatch) {
      continue;
    }
    if (status == UdpReceiveStatus::kError) {
      ++recv_errors;
      if (UdpLink::ReceiveErrorNeedsNewSocket(link_.last_recv_error())) {
        last_reopen_reason_errno_ = link_.last_recv_error();
        reopen_requested_ = true;
        break;
      }
      continue;
    }
    break;
  }

  const std::uint64_t cur_oversized = link_.oversized_drops_count();
  const std::uint64_t cur_mismatch = link_.peer_mismatch_drops_count();
  const std::uint64_t decode_delta =
      (cur_oversized - prev_oversized_drops_) +
      (cur_mismatch - prev_peer_mismatch_drops_) + recv_errors;
  prev_oversized_drops_ = cur_oversized;
  prev_peer_mismatch_drops_ = cur_mismatch;
  if (decode_delta > 0) {
    relay_->RecordTransportDrops(decode_delta, 0, now_us);
  }
}

void RtmsUdpNode::OnPeriodicTick() {
  if (!live_opened_ || relay_ == nullptr) {
    return;
  }
  DrainUdp();
  const std::uint64_t now_us = NowUs();
  MaybeReopenSocket(now_us);
  relay_->Tick(now_us);
  last_status_ = relay_->BuildStatus(now_us);
  (void)status_pub_.send(last_status_);
}

std::uint64_t RtmsUdpNode::NowUs() const noexcept {
  const std::int64_t ns = node_.now().nanos();
  return ns <= 0 ? 0 : static_cast<std::uint64_t>(ns) / kNsPerUs;
}

}  // namespace talos::rtms_udp
