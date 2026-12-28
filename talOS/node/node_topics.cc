#include <algorithm>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "talOS/configuration/config_parser.h"
#include "talOS/configuration/config_toml.h"
#include "talOS/events/callback.h"
#include "talOS/events/context.h"
#include "talOS/introspection/describe.h"
#include "talOS/introspection/names.h"
#include "talOS/node/access.h"
#include "talOS/node/internal.h"
#include "talOS/node/node.h"
#include "talOS/node/node_impl.h"
#include "talOS/rtms/rtms.h"
#include "talOS/schema/identity.h"

namespace talos {

static_assert(BytePublishOptions{}.slots == MAX_SLOTS,
              "byte topics default to the loop topics' ring size");

bool BytePublisher::send(std::span<const std::byte> message) {
  return detail::NodeDetail::byte_publisher_send(
      detail::RequireBoundNode(node_, "BytePublisher"), index_, message);
}

namespace detail {
namespace {

void CheckLayout(const std::string& node, std::string_view topic,
                 std::size_t bytes, std::size_t alignment) {
  if (bytes == 0 || bytes > std::numeric_limits<std::uint32_t>::max() ||
      alignment == 0 || alignment > kMessageAlignment ||
      (alignment & (alignment - 1)) != 0) {
    throw std::invalid_argument(node + ": bad message layout for '" +
                                std::string{topic} + "'");
  }
}

bool IsHashedShmTopic(std::string_view topic) {
  if (!topic.starts_with('/')) return false;
  while (topic.starts_with('/')) topic.remove_prefix(1);
  return topic.starts_with('~');
}

// AGENTS.md (hard boundary 2): a hardware request leaves only through the
// devices layer's flush after update() (add_hardware_request), which gates it
// on robot_enabled and update() and applies the motor limits and position
// frames. A plain publisher there would skip all of that, so none is opened,
// however the topic was spelled or remapped, whatever --allow-graph-errors
// says.
void RefuseHardwareRequest(const std::string& node, std::string_view topic) {
  if (introspect::naming::IsHardwareRequest(topic) || IsHashedShmTopic(topic)) {
    throw std::invalid_argument(
        node + ": cannot publish '" + std::string{topic} +
        "': hardware requests are sent only by the devices layer's flush "
        "after update(); command the node's devices (Motor, DigitalOutput, "
        "PwmOutput) instead");
  }
}

// A byte topic on RTMS (schema talos.Bytes), opened, and its writer claimed,
// as the node registers it, the way the realtime loop opens its typed topics:
// a topic another live process writes fails the node's construction, not a
// send in the middle of a run.
class SharedByteTopic final : public ByteTopic {
 public:
  SharedByteTopic(std::string_view topic, std::size_t max_bytes,
                  std::size_t slots, bool drop_newest)
      : queue_{topic,
               max_bytes,
               kMessageAlignment,
               schema::Bytes(),
               slots,
               RTMSOptions{.overflow_policy =
                               drop_newest ? OverflowPolicy::DROP_NEWEST
                                           : OverflowPolicy::OVERWRITE_OLDEST,
                           .read_mode = ReadMode::SEQUENCE,
                           .publisher = true}} {}

  bool write(std::span<const std::byte> message) override {
    return queue_.write(message) == WriteResult::SUCCESS;
  }

  std::uint64_t wake_failures() const override {
    return queue_.wake_failures();
  }

 private:
  RTMSQueue queue_;
};

}  // namespace

std::string TeleopLaneReason(const config::RobotConfig& config,
                             std::string_view topic) {
  if (const auto parts = introspect::naming::TargetLaneCollisionParts(topic)) {
    const auto& teleop = config.TargetsFor(parts->subsystem).teleop;
    if (std::find(teleop.begin(), teleop.end(), parts->source) !=
        teleop.end()) {
      return "is in " + std::string{parts->subsystem} +
             "'s teleop target policy";
    }
  }
  const std::string segment = ShmObjectName(topic, "");
  const auto check_subsystem =
      [&](std::string_view subsystem,
          const config::TargetPolicy& policy) -> std::string {
    for (const std::string& source : policy.teleop) {
      const std::string lane =
          config::ResolveNodeTopic(config, subsystem, "target/" + source);
      if (ShmObjectName(lane, "") == segment) {
        return "is where " + std::string{subsystem} +
               "'s Target reads its teleop source '" + source +
               "' ([subsystems." + std::string{subsystem} +
               ".remap] moves it there)";
      }
    }
    return {};
  };
  for (const auto& [subsystem, policy] : config.subsystem_targets) {
    if (std::string reason = check_subsystem(subsystem, policy);
        !reason.empty()) {
      return reason;
    }
  }
  for (const auto& [subsystem, _] : config.subsystems) {
    if (config.subsystem_targets.contains(subsystem)) continue;
    if (std::string reason =
            check_subsystem(subsystem, config.TargetsFor(subsystem));
        !reason.empty()) {
      return reason;
    }
  }
  if (const auto* subsystems_tbl =
          talos::config::TomlData(config)["subsystems"].as_table()) {
    for (const auto& [key, _] : *subsystems_tbl) {
      const std::string subsystem{key.str()};
      if (config.subsystem_targets.contains(subsystem) ||
          config.subsystems.contains(subsystem)) {
        continue;
      }
      if (std::string reason =
              check_subsystem(subsystem, config.TargetsFor(subsystem));
          !reason.empty()) {
        return reason;
      }
    }
  }
  return {};
}

}  // namespace detail

std::string Node::Impl::ResolveTopic(std::string_view topic) const {
  return config::ResolveNodeTopic(*config, name, topic);
}

void Node::Impl::OnMessage(void* object, const event::Context& context,
                           std::span<const std::byte> payload) {
  auto* slot = static_cast<SubscriptionSlot*>(object);
  const std::size_t copied = std::min(payload.size(), slot->bytes);
  if (copied > 0) std::memcpy(slot->data.get(), payload.data(), copied);
  if (slot->bytes > copied) {
    std::memset(slot->data.get() + copied, 0, slot->bytes - copied);
  }
  slot->has_value = true;
  slot->published = context.publish_time;
  slot->sequence = context.sequence;
  slot->pending = true;
  if (slot->on_message) slot->on_message(slot->data.get());
}

// Why `topic` is a teleop-policy target lane, or empty: delegates to the
// authoritative REQ-SAFE-14 check shared with DynamicActions.
std::string Node::Impl::TeleopLaneReason(std::string_view topic) const {
  return detail::TeleopLaneReason(*config, topic);
}

// REQ-SAFE-14: an explicit Driver Station reader writing any teleop-policy
// target lane (TeleopLaneReason) must open it with OperatorArming.
void Node::Impl::CheckTargetLaneArming(std::string_view topic) const {
  const std::string reason = TeleopLaneReason(topic);
  if (reason.empty()) return;
  throw std::invalid_argument(
      name + ": target lane '" + std::string{topic} + "' " + reason +
      " and this node reads the Driver Station; open it with a "
      "talos::OperatorArming (talos.OperatorArming in Python) so an input "
      "held through a disable, reboot, Driver Station dropout or stall "
      "cannot drive until released once (REQ-SAFE-14)");
}

void Node::Impl::CheckOperatorArming(bool explicit_ds) const {
  if (!explicit_ds) return;
  for (const auto& pub : publishers) {
    if (!pub.operator_arming) CheckTargetLaneArming(pub.topic);
  }
  for (const auto& bpub : byte_publishers) {
    CheckTargetLaneArming(bpub->topic);
  }
}

std::size_t Node::Impl::AddSubscription(
    std::string_view topic, std::size_t bytes, std::size_t alignment,
    const schema::Identity& schema, bool optional, bool observer,
    bool internal_ds, detail::MessageCallback on_message, bool prompt) {
  std::string resolved = ResolveTopic(topic);
  if (detail::IsHashedShmTopic(resolved)) {
    throw std::invalid_argument(
        name + ": cannot subscribe to '" + resolved +
        "': pre-hashed shared-memory names ('/~...') are reserved");
  }
  detail::CheckLayout(name, resolved, bytes, alignment);
  const bool explicit_ds = !observer && !internal_ds &&
                           introspect::naming::IsDriverStationTopic(resolved);
  if (explicit_ds && started && !describing) {
    CheckOperatorArming(/*explicit_ds=*/true);
  }
  CheckOpen(prompt ? "subscribe with a callback" : "subscribe");
  auto slot = std::make_unique<SubscriptionSlot>();
  slot->topic = std::move(resolved);
  slot->bytes = bytes;
  slot->data = std::make_unique<std::byte[]>(bytes);
  slot->optional = optional;
  slot->observer = observer;
  slot->internal_driver_station = internal_ds;
  slot->prompt = prompt;
  slot->on_message = std::move(on_message);
  slot->watcher = loop->register_watcher(
      slot->topic, static_cast<std::uint32_t>(bytes),
      static_cast<std::uint32_t>(alignment), schema,
      event::Thunk{slot.get(), &Node::Impl::OnMessage}, !slot->on_message);
  subscriptions.push_back(std::move(slot));
  if (explicit_ds) explicit_driver_station = true;
  return subscriptions.size() - 1;
}

std::size_t Node::Impl::AddPublisher(std::string_view topic, std::size_t bytes,
                                     std::size_t alignment,
                                     const schema::Identity& schema,
                                     bool is_target_lane, bool operator_arming,
                                     bool is_relay) {
  const std::string resolved = ResolveTopic(topic);
  detail::RefuseHardwareRequest(name, resolved);
  detail::CheckLayout(name, resolved, bytes, alignment);
  if (started && !describing && explicit_driver_station && !operator_arming) {
    CheckTargetLaneArming(resolved);
  }
  CheckOpen("publish");
  const std::uint16_t id =
      loop->register_sender(resolved, static_cast<std::uint32_t>(bytes),
                            static_cast<std::uint32_t>(alignment), schema);
  publishers.push_back({.id = id,
                        .bytes = bytes,
                        .topic = resolved,
                        .is_hardware_request = false,
                        .is_target_lane = is_target_lane,
                        .operator_arming = operator_arming,
                        .is_relay = is_relay});
  if (is_target_lane ||
      introspect::naming::TargetLaneCollisionParts(resolved) ||
      !detail::TeleopLaneReason(*config, resolved).empty()) {
    writes_target_lane = true;
  }
  return publishers.size() - 1;
}

std::vector<introspect::EndpointAttribute> Node::Impl::EndpointAttributes(
    const Node& node) {
  const Impl& impl = *node.impl_;
  std::vector<introspect::EndpointAttribute> attributes;
  for (const auto& slot : impl.subscriptions) {
    std::uint32_t flags = 0;
    if (slot->optional) flags |= introspect::naming::kSourceFlagOptional;
    if (slot->observer) flags |= introspect::naming::kSourceFlagObserver;
    if (!impl.explicit_driver_station && slot->internal_driver_station) {
      flags |= introspect::naming::kSourceFlagInternalDriverStation;
    }
    if (flags != 0) {
      attributes.push_back(
          {slot->topic, flags, static_cast<std::uint32_t>(slot->watcher)});
    }
  }
  for (const auto& pub : impl.publishers) {
    std::uint32_t flags = 0;
    if (pub.operator_arming) {
      flags |= introspect::naming::kSourceFlagOperatorArming;
    }
    if (pub.is_hardware_request) {
      flags |= introspect::naming::kSourceFlagHardwareRequest;
      if (impl.untargeted_outputs) {
        flags |= introspect::naming::kSourceFlagUntargetedOutputs;
      }
    }
    if (pub.is_relay) {
      flags |= introspect::naming::kSourceFlagRelay;
    }
    if (flags != 0) {
      attributes.push_back(
          {pub.topic, flags, static_cast<std::uint32_t>(pub.id)});
    }
  }
  return attributes;
}

namespace detail {

void NodeDetail::require_immediate_delivery(Node& node,
                                            std::size_t subscription) {
  Node::Impl& impl = *node.impl_;
  impl.CheckOpen("subscribe with a callback");
  if (subscription >= impl.subscriptions.size()) {
    throw std::out_of_range(impl.name + ": no subscription at index " +
                            std::to_string(subscription));
  }
  impl.subscriptions[subscription]->prompt = true;
}

std::vector<std::string_view> NodeAccess::optional_topics(const Node& node) {
  std::vector<std::string_view> topics;
  for (const auto& slot : node.impl_->subscriptions) {
    if (slot->optional) topics.push_back(slot->topic);
  }
  return topics;
}

std::vector<std::string_view> NodeAccess::observer_topics(const Node& node) {
  std::vector<std::string_view> topics;
  for (const auto& slot : node.impl_->subscriptions) {
    if (slot->observer) topics.push_back(slot->topic);
  }
  return topics;
}

std::vector<std::string_view> NodeAccess::relay_topics(const Node& node) {
  std::vector<std::string_view> topics;
  for (const auto& pub : node.impl_->publishers) {
    if (pub.is_relay) topics.push_back(pub.topic);
  }
  return topics;
}

std::vector<std::string_view> NodeAccess::armed_target_lane_topics(
    const Node& node) {
  std::vector<std::string_view> topics;
  for (const auto& pub : node.impl_->publishers) {
    if (pub.operator_arming) topics.push_back(pub.topic);
  }
  return topics;
}

std::vector<std::string_view> NodeAccess::internal_driver_station_topics(
    const Node& node) {
  const Node::Impl& impl = *node.impl_;
  if (impl.explicit_driver_station) return {};
  std::vector<std::string_view> topics;
  for (const auto& slot : impl.subscriptions) {
    if (slot->internal_driver_station) topics.push_back(slot->topic);
  }
  return topics;
}

std::size_t NodeDetail::add_subscription(
    Node& node, std::string_view topic, std::size_t bytes,
    std::size_t alignment, const schema::Identity& schema, bool optional,
    MessageCallback on_message, bool prompt) {
  return node.impl_->AddSubscription(topic, bytes, alignment, schema, optional,
                                     /*observer=*/false, /*internal_ds=*/false,
                                     std::move(on_message), prompt);
}

const void* NodeDetail::subscription_value(const Node& node,
                                           std::size_t index) {
  return node.impl_->SubscriptionAt(index).data.get();
}

bool NodeDetail::subscription_has_value(const Node& node, std::size_t index) {
  return node.impl_->SubscriptionAt(index).has_value;
}

Duration NodeDetail::subscription_age(const Node& node, std::size_t index) {
  const auto& slot = node.impl_->SubscriptionAt(index);
  if (!slot.has_value) return Duration::max();
  return node.now() - slot.published;
}

void NodeAccess::record_read(Node& node, std::size_t index) {
  const auto& slot = node.impl_->SubscriptionAt(index);
  if (!slot.has_value) return;
  node.impl_->loop->record_read(slot.watcher, node.now(), slot.published,
                                slot.sequence);
}

bool NodeDetail::subscription_fresh(const Node& node, std::size_t index,
                                    Duration max_age) {
  return subscription_has_value(node, index) &&
         subscription_age(node, index) < max_age;
}

bool NodeDetail::subscription_updated(const Node& node, std::size_t index) {
  return node.impl_->SubscriptionAt(index).updated;
}

std::size_t NodeAccess::add_observer(Node& node, std::string_view topic,
                                     std::size_t bytes, std::size_t alignment,
                                     const schema::Identity& schema) {
  return node.impl_->AddSubscription(topic, bytes, alignment, schema,
                                     /*optional=*/false, /*observer=*/true,
                                     /*internal_ds=*/false, {});
}

std::size_t NodeAccess::add_internal_driver_station_subscription(
    Node& node, std::string_view topic, std::size_t bytes,
    std::size_t alignment, const schema::Identity& schema,
    MessageCallback on_message) {
  return node.impl_->AddSubscription(topic, bytes, alignment, schema,
                                     /*optional=*/false, /*observer=*/false,
                                     /*internal_ds=*/true,
                                     std::move(on_message));
}

void NodeAccess::mark_driver_station_reader(Node& node) {
  Node::Impl& impl = *node.impl_;
  if (impl.explicit_driver_station) return;
  if (impl.started && !impl.describing) {
    impl.CheckOperatorArming(/*explicit_ds=*/true);
  }
  impl.explicit_driver_station = true;
}

std::size_t NodeDetail::add_publisher(Node& node, std::string_view topic,
                                      std::size_t bytes, std::size_t alignment,
                                      const schema::Identity& schema) {
  return node.impl_->AddPublisher(topic, bytes, alignment, schema,
                                  /*is_target_lane=*/false,
                                  /*operator_arming=*/false);
}

std::size_t NodeAccess::add_target_lane_publisher(
    Node& node, std::string_view topic, std::size_t bytes,
    std::size_t alignment, const schema::Identity& schema,
    bool operator_arming) {
  return node.impl_->AddPublisher(topic, bytes, alignment, schema,
                                  /*is_target_lane=*/true, operator_arming);
}

std::size_t NodeAccess::add_relay_publisher(Node& node, std::string_view topic,
                                            std::size_t bytes,
                                            std::size_t alignment,
                                            const schema::Identity& schema) {
  Node::Impl& impl = *node.impl_;
  impl.CheckOpen("add_relay_publisher");
  const std::string resolved = impl.ResolveTopic(topic);
  if (resolved == "/hw" || resolved.starts_with("/hw/")) {
    throw std::invalid_argument(
        impl.name + ": relay cannot publish '/hw' topic '" + resolved + "'");
  }
  if (introspect::naming::IsTargetLane(resolved) ||
      introspect::naming::TargetLaneCollisionParts(resolved) ||
      !impl.TeleopLaneReason(resolved).empty()) {
    throw std::invalid_argument(
        impl.name + ": relay cannot publish target lane '" + resolved + "'");
  }
  return impl.AddPublisher(resolved, bytes, alignment, schema,
                           /*is_target_lane=*/false,
                           /*operator_arming=*/false,
                           /*is_relay=*/true);
}

std::size_t NodeAccess::add_hardware_request(Node& node, std::size_t bytes,
                                             std::size_t alignment,
                                             const schema::Identity& schema) {
  Node::Impl& impl = *node.impl_;
  impl.CheckOpen("add_hardware_request");
  if (!impl.hardware_request.empty()) {
    throw std::logic_error(impl.name + ": hardware request '" +
                           impl.hardware_request + "' is already registered");
  }
  std::string topic = introspect::naming::HardwareRequestTopic(impl.name);
  CheckLayout(impl.name, topic, bytes, alignment);
  const std::uint16_t id =
      impl.loop->register_sender(topic, static_cast<std::uint32_t>(bytes),
                                 static_cast<std::uint32_t>(alignment), schema);
  impl.publishers.push_back({.id = id,
                             .bytes = bytes,
                             .topic = topic,
                             .is_hardware_request = true,
                             .operator_arming = false});
  impl.hardware_request = std::move(topic);
  return impl.publishers.size() - 1;
}

std::string_view NodeAccess::hardware_request(const Node& node) {
  return node.impl_->hardware_request;
}

void NodeAccess::mark_untargeted_outputs(Node& node) {
  node.impl_->CheckOpen("AllowUntargetedOutputs");
  if (node.impl_->require_targeted_outputs) {
    throw std::logic_error(
        node.impl_->name +
        ": AllowUntargetedOutputs refused under --targeted-outputs: "
        "its --describe probe declared a hardware request without "
        "untargeted_outputs; call AllowUntargetedOutputs unconditionally in "
        "the constructor so the graph lint sees it");
  }
  node.impl_->untargeted_outputs = true;
}

bool NodeAccess::untargeted_outputs(const Node& node) {
  return node.impl_->untargeted_outputs;
}

void NodeAccess::set_outputs_held(Node& node, bool held) {
  std::atomic<bool>& outputs_held = node.impl_->outputs_held;
  // The loop's thread is the only writer; skipping an unchanged store keeps
  // the registry thread's cache line clean on every tick the answer holds.
  if (outputs_held.load(std::memory_order_relaxed) != held) {
    outputs_held.store(held, std::memory_order_relaxed);
  }
}

bool NodeAccess::outputs_held(const Node& node) {
  return node.impl_->outputs_held.load(std::memory_order_relaxed);
}

bool NodeAccess::publisher_send(Node& node, std::size_t index, const void* data,
                                std::size_t bytes) {
  require_loop_thread(node, "Publisher::send");
  Node::Impl& impl = *node.impl_;
  if (index >= impl.publishers.size()) {
    throw std::out_of_range(impl.name + ": no publisher at index " +
                            std::to_string(index));
  }
  const auto& publisher = impl.publishers[index];
  if (bytes != publisher.bytes) {
    throw std::invalid_argument(
        impl.name + ": sent " + std::to_string(bytes) + " bytes on a " +
        std::to_string(publisher.bytes) + "-byte topic");
  }
  return impl.loop->send(
      publisher.id,
      std::span<const std::byte>{static_cast<const std::byte*>(data), bytes});
}

bool NodeAccess::publisher_send_at(Node& node, std::size_t index,
                                   const void* data, std::size_t bytes,
                                   std::int64_t publish_time_ns) {
  require_loop_thread(node, "publisher_send_at");
  Node::Impl& impl = *node.impl_;
  if (index >= impl.publishers.size()) {
    throw std::out_of_range(impl.name + ": no publisher at index " +
                            std::to_string(index));
  }
  const auto& publisher = impl.publishers[index];
  if (bytes != publisher.bytes) {
    throw std::invalid_argument(
        impl.name + ": sent " + std::to_string(bytes) + " bytes on a " +
        std::to_string(publisher.bytes) + "-byte topic");
  }
  if (data == nullptr) {
    throw std::invalid_argument(impl.name + ": null payload");
  }
  return impl.loop->send_at(
      publisher.id,
      std::span<const std::byte>{static_cast<const std::byte*>(data), bytes},
      event::MonotonicTime::from_nanos(publish_time_ns));
}

void NodeAccess::watch_fd(Node& node, int fd,
                          std::function<void()> on_readable) {
  Node::Impl& impl = *node.impl_;
  impl.CheckOpen("watch_fd");
  if (fd < 0 || !on_readable) {
    throw std::invalid_argument(impl.name +
                                ": watch_fd needs an fd and a handler");
  }
  impl.loop->watch_fd(fd, std::move(on_readable));
}

void NodeAccess::replace_watch_fd(Node& node, int old_fd, int new_fd) {
  NodeAccess::require_loop_thread(node, "replace_watch_fd");
  Node::Impl& impl = *node.impl_;
  impl.loop->replace_watch_fd(old_fd, new_fd);
}

// --- NodeDetail::publisher_send (refuses hardware request and target lane
// slots) ---

bool NodeDetail::publisher_send(Node& node, std::size_t index, const void* data,
                                std::size_t bytes) {
  NodeAccess::require_loop_thread(node, "Publisher::send");
  const Node::Impl& impl = *node.impl_;
  if (index >= impl.publishers.size()) {
    throw std::out_of_range(impl.name + ": no publisher at index " +
                            std::to_string(index));
  }
  if (impl.publishers[index].is_hardware_request) {
    throw std::logic_error(
        impl.name +
        ": Publisher::send refused on hardware request slot; hardware requests "
        "leave only through the devices-layer flush (AGENTS.md)");
  }
  if (impl.publishers[index].is_target_lane) {
    throw std::logic_error(
        impl.name + ": Publisher::send refused on target lane slot '" +
        impl.publishers[index].topic +
        "'; target lanes leave only through TargetLane::send/release "
        "(REQ-SAFE-09, REQ-SAFE-14)");
  }
  return NodeAccess::publisher_send(node, index, data, bytes);
}

// --- byte topics & target selections -----------------------------------------

std::unique_ptr<ByteTopic> LoopPort::open_byte_topic(
    std::string_view topic, std::size_t max_bytes,
    const BytePublishOptions& options) {
  return std::make_unique<SharedByteTopic>(topic, max_bytes, options.slots,
                                           options.drop_newest);
}

std::size_t NodeAccess::add_byte_publisher(Node& node, std::string_view topic,
                                           std::size_t max_bytes,
                                           const BytePublishOptions& options) {
  Node::Impl& impl = *node.impl_;
  impl.CheckOpen("publish_bytes");
  std::string resolved = impl.ResolveTopic(topic);
  RefuseHardwareRequest(impl.name, resolved);
  CheckLayout(impl.name, resolved, max_bytes, kMessageAlignment);
  if (!is_pow_2(options.slots) || options.slots > MAX_SLOTS) {
    throw std::invalid_argument(impl.name + ": byte topic '" + resolved +
                                "' needs a power-of-two slot count up to " +
                                std::to_string(MAX_SLOTS));
  }
  auto slot = std::make_unique<Node::Impl::BytePublisherSlot>();
  slot->topic = std::move(resolved);
  slot->max_bytes = max_bytes;
  slot->slots = options.slots;
  slot->external = options.external;
  slot->sink = impl.loop->open_byte_topic(slot->topic, max_bytes, options);
  impl.byte_publishers.push_back(std::move(slot));
  return impl.byte_publishers.size() - 1;
}

bool NodeDetail::byte_publisher_send(Node& node, std::size_t index,
                                     std::span<const std::byte> message) {
  NodeAccess::require_loop_thread(node, "BytePublisher::send");
  Node::Impl::BytePublisherSlot& slot = node.impl_->ByteAt(index);
  if (message.size() > slot.max_bytes || !slot.sink->write(message)) {
    slot.dropped.fetch_add(1, std::memory_order_relaxed);
    return false;
  }
  slot.published.fetch_add(1, std::memory_order_relaxed);
  return true;
}

std::vector<NodeAccess::ByteTopicShape> NodeAccess::byte_topics(
    const Node& node) {
  std::vector<ByteTopicShape> topics;
  for (const auto& slot : node.impl_->byte_publishers) {
    topics.push_back(
        {slot->topic, slot->max_bytes, slot->slots, slot->external});
  }
  return topics;
}

std::uint64_t NodeAccess::byte_topic_published(const Node& node,
                                               std::size_t index) {
  return node.impl_->ByteAt(index).published.load(std::memory_order_relaxed);
}

std::uint64_t NodeAccess::byte_topic_dropped(const Node& node,
                                             std::size_t index) {
  return node.impl_->ByteAt(index).dropped.load(std::memory_order_relaxed);
}

std::uint64_t NodeAccess::byte_topic_wake_failures(const Node& node,
                                                   std::size_t index) {
  return node.impl_->ByteAt(index).sink->wake_failures();
}

std::size_t NodeAccess::add_selection(Node& node,
                                      std::vector<std::string> sources) {
  node.impl_->CheckOpen("add_selection");
  auto slot = std::make_unique<Node::Impl::SelectionSlot>();
  slot->sources = std::move(sources);
  node.impl_->selections.push_back(std::move(slot));
  return node.impl_->selections.size() - 1;
}

void NodeAccess::set_selected(Node& node, std::size_t index,
                              std::int32_t source) {
  std::atomic<std::int32_t>& selected = node.impl_->SelectionAt(index).selected;
  // The loop's thread is the only writer; skipping an unchanged store keeps
  // the registry thread's cache line clean on every tick a lane holds.
  if (selected.load(std::memory_order_relaxed) != source) {
    selected.store(source, std::memory_order_relaxed);
  }
}

std::size_t NodeAccess::selection_count(const Node& node) {
  return node.impl_->selections.size();
}

std::span<const std::string> NodeAccess::selection_sources(const Node& node,
                                                           std::size_t index) {
  return node.impl_->SelectionAt(index).sources;
}

std::int32_t NodeAccess::selected(const Node& node, std::size_t index) {
  return node.impl_->SelectionAt(index).selected.load(
      std::memory_order_relaxed);
}

}  // namespace detail
}  // namespace talos
