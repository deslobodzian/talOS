#pragma once

// Package-private Node::Impl definition shared across //talOS/node's
// implementation units (node.cc, node_params.cc, node_topics.cc,
// node_runner.cc). Listed only in `srcs`; never exported to callers.

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <functional>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <thread>
#include <typeindex>
#include <utility>
#include <vector>

#include "talOS/configuration/config_parser.h"
#include "talOS/events/context.h"
#include "talOS/introspection/describe.h"
#include "talOS/node/access.h"
#include "talOS/node/internal.h"
#include "talOS/node/node.h"

namespace talos {

inline std::vector<introspect::EndpointAttribute> NodeEndpointAttributes(
    const Node& node);

struct Node::Impl {
  struct SubscriptionSlot {
    std::string topic;
    std::size_t bytes = 0;
    std::unique_ptr<std::byte[]> data;  // operator new[]: aligned for M
    bool optional = false;
    bool observer = false;
    bool internal_driver_station = false;
    // Its publications wake the node (require_immediate_delivery).
    bool prompt = false;
    detail::MessageCallback on_message;
    std::uint16_t watcher = 0;  // the loop's source id
    bool has_value = false;
    Time published{};
    std::uint64_t sequence = 0;  // RTMS sequence of the latched message
    bool pending = false;        // arrived since the last update() began
    bool updated = false;        // what update() sees: pending at its start
  };
  struct PublisherSlot {
    std::uint16_t id = 0;
    std::size_t bytes = 0;
    std::string topic;
    bool is_hardware_request = false;
    bool is_target_lane = false;
    bool operator_arming = false;
    bool is_relay = false;
  };
  struct BytePublisherSlot {
    std::string topic;
    std::size_t max_bytes = 0;
    std::size_t slots = 0;
    bool external = false;
    std::unique_ptr<detail::ByteTopic> sink;
    // Read by the registry's thread.
    std::atomic<std::uint64_t> published{0};
    std::atomic<std::uint64_t> dropped{0};
  };
  struct TimerSlot {
    std::function<void()> fn;
  };
  struct StateMachineSlot {
    std::int64_t state = 0;
    std::int64_t previous = 0;
    std::uint64_t entered_update = 0;
    Time entered_at{};
  };
  struct SelectionSlot {
    std::vector<std::string> sources;
    // Written by the loop's thread on every selection, read by the
    // registry's.
    std::atomic<std::int32_t> selected{-1};
  };

  std::string name;
  std::string config_path;
  std::shared_ptr<const config::RobotConfig> config;
  bool simulation = false;
  bool describing = false;
  bool require_targeted_outputs = false;
  detail::LoopPort* loop = nullptr;
  detail::GraphSource graph;
  std::optional<std::filesystem::path> session_dir;
  bool reads_graph = false;
  // Each hosted class's update() (AttachHostedNode), in hosting order; every
  // tick runs them all, then update.
  std::vector<std::function<void()>> hosted_updates;
  // update is a callback through the C ABI (NodeAccess::mark_abi_update).
  bool abi_update = false;
  // FailHostedNode was called: NodeAccess::start refuses the node, with
  // hosted_failure as the reason when it could be built.
  bool hosted_failed = false;
  detail::HostedFailureKind hosted_failure_kind =
      detail::HostedFailureKind::kClass;
  std::string hosted_failure;
  // A publisher on a target lane (`/<sub>/target/<source>`) is registered.
  bool writes_target_lane = false;
  // The node constructed a public DriverStation handle or directly subscribed
  // to /hw/state/driver_station (non-observer, non-internal).
  bool explicit_driver_station = false;
  // The topic add_hardware_request registered, or empty.
  std::string hardware_request;
  // NodeAccess::mark_untargeted_outputs was called.
  bool untargeted_outputs = false;
  // NodeAccess::set_outputs_held: written by the loop's thread at each
  // devices flush, read by the registry's.
  std::atomic<bool> outputs_held{false};
  Duration period{};
  Duration timeout{};
  // Opt-in phase-locked update() triggering (NodeAccess::enable_phase_lock,
  // default OFF): when enabled, tick_timer_id runs at `phase_lock_fallback`
  // as a fail-closed backstop and trigger_phase_lock_tick() re-arms it to
  // fire immediately after the waking drain finishes (REQ-RT-06, REQ-SAFE-07).
  bool phase_lock_enabled = false;
  Duration phase_lock_fallback{};
  bool has_tick_timer = false;
  std::uint16_t tick_timer_id = 0;
  bool phase_tick_pending = false;
  bool have_ticked = false;
  Time last_tick_at{};

  std::vector<std::unique_ptr<SubscriptionSlot>> subscriptions;
  std::deque<PublisherSlot> publishers;
  std::vector<std::unique_ptr<BytePublisherSlot>> byte_publishers;
  std::vector<std::unique_ptr<TimerSlot>> timers;
  std::vector<StateMachineSlot> state_machines;
  std::vector<std::unique_ptr<SelectionSlot>> selections;
  std::vector<std::pair<std::type_index, std::shared_ptr<void>>> extensions;

  std::function<void()> update;
  std::vector<std::function<void()>> after_update;
  bool started = false;
  bool in_update = false;
  std::uint64_t ticks = 0;
  // The thread that built the node, which also runs its loop: talos::Run,
  // testing::Sim and the C ABI do both on one thread. require_loop_thread
  // accepts sends, and the devices layer's commands, from it alone.
  std::thread::id loop_thread = std::this_thread::get_id();

  // Every key the constructor read, present or not: what --describe reports
  // the node reads (introspect::Description::params). Reads after the loop
  // starts are not recorded, so update() allocates nothing for them.
  mutable std::vector<introspect::ParamRead> params_read;

  const SubscriptionSlot& SubscriptionAt(std::size_t index) const;
  BytePublisherSlot& ByteAt(std::size_t index) const;
  SelectionSlot& SelectionAt(std::size_t index) const;
  StateMachineSlot& StateMachineAt(std::size_t index);
  const StateMachineSlot& StateMachineAt(std::size_t index) const;
  void CheckOpen(const char* what) const;

  // Topics & arming (node_topics.cc).
  std::string TeleopLaneReason(std::string_view topic) const;
  void CheckTargetLaneArming(std::string_view topic) const;
  void CheckOperatorArming(bool explicit_ds) const;
  std::size_t AddSubscription(std::string_view topic, std::size_t bytes,
                              std::size_t alignment,
                              const schema::Identity& schema, bool optional,
                              bool observer, bool internal_ds,
                              detail::MessageCallback on_message,
                              bool prompt = false);
  std::size_t AddPublisher(std::string_view topic, std::size_t bytes,
                           std::size_t alignment,
                           const schema::Identity& schema, bool is_target_lane,
                           bool operator_arming, bool is_relay = false);
  std::string ResolveTopic(std::string_view topic) const;
  static void OnMessage(void* object, const event::Context& context,
                        std::span<const std::byte> payload);
  static std::vector<introspect::EndpointAttribute> EndpointAttributes(
      const Node& node);

  // Parameters (node_params.cc).
  const toml::table* Table() const;
  void RecordParam(std::string_view subsystem, std::string_view key) const;
  toml::node_view<const toml::node> Param(
      std::string_view key, std::optional<std::string_view> subsystem) const;

  // Timers & tick dispatch (node.cc).
  static void OnTimer(void* object, const event::Context&,
                      std::span<const std::byte>);
  static void OnTick(void* object, const event::Context&,
                     std::span<const std::byte>);

  friend std::vector<introspect::EndpointAttribute> NodeEndpointAttributes(
      const Node& node) {
    return EndpointAttributes(node);
  }
};

}  // namespace talos
