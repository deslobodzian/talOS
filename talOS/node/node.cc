#include "talOS/node/node.h"

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <typeindex>
#include <utility>
#include <vector>

#include "talOS/configuration/config_parser.h"
#include "talOS/events/context.h"
#include "talOS/events/delivery.h"
#include "talOS/node/access.h"
#include "talOS/node/internal.h"
#include "talOS/node/node_impl.h"
#include "talOS/process/realtime_outcome.h"

namespace talos {
namespace {

constexpr std::int64_t kNsPerUs = 1000;

}  // namespace

const Node::Impl::SubscriptionSlot& Node::Impl::SubscriptionAt(
    std::size_t index) const {
  if (index >= subscriptions.size()) {
    throw std::out_of_range(name + ": no subscription at index " +
                            std::to_string(index));
  }
  return *subscriptions[index];
}

Node::Impl::BytePublisherSlot& Node::Impl::ByteAt(std::size_t index) const {
  if (index >= byte_publishers.size()) {
    throw std::out_of_range(name + ": no byte publisher at index " +
                            std::to_string(index));
  }
  return *byte_publishers[index];
}

Node::Impl::SelectionSlot& Node::Impl::SelectionAt(std::size_t index) const {
  if (index >= selections.size()) {
    throw std::out_of_range(name + ": no target selection at index " +
                            std::to_string(index));
  }
  return *selections[index];
}

Node::Impl::StateMachineSlot& Node::Impl::StateMachineAt(std::size_t index) {
  if (index >= state_machines.size()) {
    throw std::out_of_range(name + ": no state machine at index " +
                            std::to_string(index));
  }
  return state_machines[index];
}

const Node::Impl::StateMachineSlot& Node::Impl::StateMachineAt(
    std::size_t index) const {
  if (index >= state_machines.size()) {
    throw std::out_of_range(name + ": no state machine at index " +
                            std::to_string(index));
  }
  return state_machines[index];
}

void Node::Impl::CheckOpen(const char* what) const {
  if (started) {
    throw std::logic_error(name + ": " + what +
                           " must be called in the constructor");
  }
}

void Node::Impl::OnTimer(void* object, const event::Context&,
                         std::span<const std::byte>) {
  static_cast<TimerSlot*>(object)->fn();
}

void Node::Impl::OnTick(void* object, const event::Context&,
                        std::span<const std::byte>) {
  auto* impl = static_cast<Impl*>(object);
  if (impl->phase_lock_enabled) {
    const Time now = impl->loop->now();
    impl->last_tick_at = now;
    impl->have_ticked = true;
    if (impl->phase_tick_pending) {
      impl->phase_tick_pending = false;
      const Time next_fallback =
          (now.nanos() > 0 &&
           impl->phase_lock_fallback > Duration::max() - Duration{now.nanos()})
              ? Time::max()
              : now + impl->phase_lock_fallback;
      impl->loop->arm_timer(impl->tick_timer_id, next_fallback,
                            impl->phase_lock_fallback);
    }
  }
  for (auto& slot : impl->subscriptions) {
    slot->updated = slot->pending;
    slot->pending = false;
  }
  {
    // The call counts even when update() throws, so the next update()
    // has an index of its own (NodeAccess::next_update): nothing stamped
    // with this one's, a live target, a set output, a state entered or a
    // logged READ, is taken for the next one's.
    struct Counted {
      std::uint64_t& ticks;
      ~Counted() { ++ticks; }
    } counted{impl->ticks};
    if (impl->update || !impl->hosted_updates.empty()) {
      struct InUpdate {
        bool& flag;
        explicit InUpdate(bool& f) : flag{f} { flag = true; }
        ~InUpdate() { flag = false; }
      } in_update{impl->in_update};
      for (const auto& hosted : impl->hosted_updates) hosted();
      if (impl->update) impl->update();
    }
  }
  for (const auto& hook : impl->after_update) hook();
}

Node::Node(detail::NodeSetup setup) : impl_{std::make_unique<Impl>()} {
  if (setup.loop == nullptr || setup.config == nullptr) {
    throw std::invalid_argument("talos::Node needs a loop and a config");
  }
  Impl& impl = *impl_;
  impl.name = std::move(setup.name);
  impl.config_path = std::move(setup.config_path);
  impl.config = std::move(setup.config);
  impl.simulation = setup.simulation;
  impl.describing = setup.describing;
  impl.require_targeted_outputs = setup.require_targeted_outputs;
  impl.loop = setup.loop;
  impl.graph = std::move(setup.graph);
  impl.session_dir = std::move(setup.session_dir);
  impl.timeout =
      std::chrono::microseconds{impl.config->hardware.command_timeout_us};
  if (const std::optional<config::FieldConfig>& floor = impl.config->field) {
    if (!std::isfinite(floor->length_m) || !(floor->length_m > 0.0) ||
        !std::isfinite(floor->width_m) || !(floor->width_m > 0.0)) {
      throw std::invalid_argument(
          impl.name +
          ": [field] length_m and width_m must be finite numbers above 0");
    }
  }

  std::int64_t period_us = impl.config->hardware.period_us;
  if (const toml::table* table = impl.Table()) {
    if (const auto node = (*table)["period_us"]) {
      const auto value = node.value_exact<std::int64_t>();
      if (!value) {
        throw std::invalid_argument(impl.name +
                                    ": period_us must be an integer");
      }
      period_us = *value;
    }
  }
  constexpr std::int64_t kMaxPeriodUs =
      std::numeric_limits<std::int64_t>::max() / kNsPerUs;
  if (period_us <= 0 || period_us > kMaxPeriodUs) {
    throw std::invalid_argument(impl.name +
                                ": period_us must be positive and at most " +
                                std::to_string(kMaxPeriodUs));
  }
  impl.period = std::chrono::microseconds{period_us};
}

// Extensions hold references into this node, so they go first, newest first.
Node::~Node() {
  while (!impl_->extensions.empty()) impl_->extensions.pop_back();
}

std::string_view Node::name() const { return impl_->name; }
bool Node::simulation() const { return impl_->simulation; }
bool Node::describing() const { return impl_->describing; }
Time Node::now() const { return impl_->loop->now(); }
std::uint64_t Node::tick() const { return impl_->ticks; }
Duration Node::period() const { return impl_->period; }
Duration Node::command_timeout() const { return impl_->timeout; }

std::optional<config::FieldConfig> Node::field() const {
  return impl_->config->field;
}

const std::string& Node::config_path() const { return impl_->config_path; }

std::optional<std::filesystem::path> Node::session_dir() const {
  return impl_->session_dir;
}

std::filesystem::path Node::trajectory_path(std::string_view name) const {
  try {
    return impl_->config->TrajectoryPath(impl_->name, name);
  } catch (const std::invalid_argument& error) {
    throw std::invalid_argument(impl_->name + ": " + error.what());
  }
}

void Node::after_update(std::function<void()> fn) {
  impl_->CheckOpen("after_update");
  if (!fn) throw std::invalid_argument(impl_->name + ": empty after_update");
  impl_->after_update.push_back(std::move(fn));
}

void Node::every(Duration period, std::function<void()> fn) {
  impl_->CheckOpen("every");
  if (period <= Duration::zero()) {
    throw std::invalid_argument(impl_->name +
                                ": every() needs a positive period");
  }
  if (!fn) {
    throw std::invalid_argument(impl_->name + ": every() needs a function");
  }
  const Time current = now();
  if (current.nanos() > 0 &&
      period > Duration::max() - Duration{current.nanos()}) {
    throw std::invalid_argument(impl_->name +
                                ": every() period overflows clock");
  }
  auto slot = std::make_unique<Impl::TimerSlot>(Impl::TimerSlot{std::move(fn)});
  const std::string label =
      impl_->name + "/every/" + std::to_string(impl_->timers.size());
  const std::uint16_t id = impl_->loop->register_timer(
      label, event::Thunk{slot.get(), &Impl::OnTimer});
  impl_->timers.push_back(std::move(slot));
  impl_->loop->arm_timer(id, current + period, period);
}

BytePublisher Node::publish_bytes(std::string_view topic, std::size_t max_bytes,
                                  BytePublishOptions options) {
  return BytePublisher{this, detail::NodeAccess::add_byte_publisher(
                                 *this, topic, max_bytes, options)};
}

// --- framework plumbing ------------------------------------------------------

namespace detail {

std::unique_ptr<Node> NodeAccess::create(NodeSetup setup) {
  return std::unique_ptr<Node>{new Node{std::move(setup)}};
}

void NodeDetail::set_update(Node& node, std::function<void()> update) {
  node.impl_->CheckOpen("set_update");
  node.impl_->update = std::move(update);
  node.impl_->abi_update = false;
}

void NodeAccess::mark_abi_update(Node& node) {
  node.impl_->CheckOpen("mark_abi_update");
  node.impl_->abi_update = true;
}

bool NodeAccess::abi_update(const Node& node) { return node.impl_->abi_update; }

void NodeAccess::start(Node& node) {
  Node::Impl& impl = *node.impl_;
  if (impl.started) throw std::logic_error(impl.name + ": started twice");
  if (impl.hosted_failed) {
    const char* fallback =
        impl.hosted_failure_kind == detail::HostedFailureKind::kMechanism
            ? "a mechanism failed construction"
            : "a hosted C++ class failed construction";
    throw std::logic_error(
        impl.name + ": " +
        (impl.hosted_failure.empty() ? fallback : impl.hosted_failure));
  }
  const bool has_tick =
      impl.update || !impl.hosted_updates.empty() || !impl.after_update.empty();
  const Duration tick_period =
      impl.phase_lock_enabled ? impl.phase_lock_fallback : impl.period;
  const Time current = node.now();
  if (has_tick && current.nanos() > 0 &&
      tick_period > Duration::max() - Duration{current.nanos()}) {
    throw std::invalid_argument(impl.name + ": tick period overflows clock");
  }
  if (!impl.describing) {
    impl.CheckOperatorArming(impl.explicit_driver_station);
  }
  impl.started = true;
  // Draining before timers needs a timer: in a node with none (it only lets
  // its extensions latch values for someone else to read) nothing else would
  // ever drain, so every subscription wakes it.
  const bool timed = has_tick || !impl.timers.empty();
  bool prompt = false;
  for (const auto& slot : impl.subscriptions) {
    if (slot->prompt || !timed) {
      impl.loop->set_prompt(slot->watcher);
      prompt = true;
    }
  }
  impl.loop->set_delivery(prompt || !timed ? event::Delivery::ON_PUBLISH
                                           : event::Delivery::BEFORE_TIMERS);
  if (!has_tick) return;
  const std::uint16_t id = impl.loop->register_timer(
      impl.name, event::Thunk{&impl, &Node::Impl::OnTick});
  impl.tick_timer_id = id;
  impl.has_tick_timer = true;
  impl.loop->arm_timer(id, current + tick_period, tick_period);
}

void NodeAccess::enable_phase_lock(Node& node, std::size_t subscription,
                                   Duration fallback_period) {
  Node::Impl& impl = *node.impl_;
  impl.CheckOpen("enable_phase_lock");
  if (fallback_period <= Duration::zero()) {
    throw std::invalid_argument(
        impl.name + ": phase-lock fallback period must be positive");
  }
  if (subscription >= impl.subscriptions.size()) {
    throw std::out_of_range(impl.name + ": no subscription at index " +
                            std::to_string(subscription));
  }
  impl.subscriptions[subscription]->prompt = true;
  impl.phase_lock_enabled = true;
  impl.phase_lock_fallback = fallback_period;
}

void NodeAccess::trigger_phase_lock_tick(Node& node) {
  Node::Impl& impl = *node.impl_;
  if (!impl.phase_lock_enabled || !impl.has_tick_timer ||
      impl.phase_tick_pending) {
    return;
  }
  const Time now = impl.loop->now();
  if (impl.have_ticked && now <= impl.last_tick_at) {
    return;
  }
  impl.phase_tick_pending = true;
  impl.loop->arm_timer(impl.tick_timer_id, now, impl.phase_lock_fallback);
}

bool NodeAccess::phase_lock_enabled(const Node& node) {
  return node.impl_->phase_lock_enabled;
}

Duration NodeAccess::phase_lock_fallback(const Node& node) {
  return node.impl_->phase_lock_fallback;
}

void NodeAccess::require_loop_thread(const Node& node, std::string_view what) {
  const Node::Impl& impl = *node.impl_;
  if (std::this_thread::get_id() == impl.loop_thread) return;
  throw std::logic_error(impl.name + ": " + std::string{what} +
                         " must run on the node's loop thread");
}

bool NodeAccess::in_update(const Node& node) { return node.impl_->in_update; }

std::uint64_t NodeAccess::next_update(const Node& node) {
  return node.impl_->in_update ? node.impl_->ticks + 1 : node.impl_->ticks;
}

Duration NodeDetail::freshness_timeout(const Node& node) {
  return node.impl_->timeout;
}

const DeclaredGraph* NodeAccess::declared_graph(Node& node) {
  Node::Impl& impl = *node.impl_;
  impl.CheckOpen("declared_graph");
  impl.reads_graph = true;
  return impl.graph ? impl.graph() : nullptr;
}

bool NodeAccess::reads_graph(const Node& node) {
  return node.impl_->reads_graph;
}

void NodeAccess::check_open(const Node& node, const char* what) {
  node.impl_->CheckOpen(what);
}

std::size_t NodeAccess::endpoint_count(const Node& node) {
  const Node::Impl& impl = *node.impl_;
  return impl.publishers.size() + impl.subscriptions.size() +
         impl.byte_publishers.size();
}

const std::vector<introspect::ParamRead>& NodeAccess::params_read(
    const Node& node) {
  return node.impl_->params_read;
}

const config::RobotConfig& NodeAccess::robot_config(const Node& node) {
  return *node.impl_->config;
}

process::LoopTier NodeAccess::loop_tier(const Node& node) {
  const Node::Impl& impl = *node.impl_;
  const hardware::Devices* devices = impl.config->GetDevices(impl.name);
  const bool owns_actuators = devices != nullptr && devices->owns_actuators();
  return owns_actuators || impl.writes_target_lane
             ? process::LoopTier::kControl
             : process::LoopTier::kObserver;
}

std::optional<std::filesystem::path> NodeAccess::session_dir(const Node& node) {
  return node.impl_->session_dir;
}

std::size_t NodeDetail::add_state_machine(Node& node, std::int64_t initial) {
  node.impl_->state_machines.push_back(Node::Impl::StateMachineSlot{
      .state = initial,
      .previous = initial,
      .entered_update = NodeAccess::next_update(node),
      .entered_at = node.now(),
  });
  return node.impl_->state_machines.size() - 1;
}

std::int64_t NodeDetail::state_machine_state(const Node& node,
                                             std::size_t index) {
  return node.impl_->StateMachineAt(index).state;
}

std::int64_t NodeDetail::state_machine_previous(const Node& node,
                                                std::size_t index) {
  return node.impl_->StateMachineAt(index).previous;
}

void NodeDetail::state_machine_go(Node& node, std::size_t index,
                                  std::int64_t next) {
  auto& slot = node.impl_->StateMachineAt(index);
  if (next == slot.state) return;
  slot.previous = slot.state;
  slot.state = next;
  slot.entered_at = node.now();
  // Entered during update() k: the first update to start in it is k + 1.
  slot.entered_update = NodeAccess::next_update(node);
}

Duration NodeDetail::state_machine_time_in_state(const Node& node,
                                                 std::size_t index) {
  return node.now() - node.impl_->StateMachineAt(index).entered_at;
}

bool NodeDetail::state_machine_just_entered(const Node& node,
                                            std::size_t index) {
  return node.tick() == node.impl_->StateMachineAt(index).entered_update;
}

void* NodeDetail::find_extension(const Node& node, std::type_index type) {
  for (const auto& [key, object] : node.impl_->extensions) {
    if (key == type) return object.get();
  }
  return nullptr;
}

void NodeDetail::add_extension(Node& node, std::type_index type,
                               std::shared_ptr<void> object) {
  if (find_extension(node, type) != nullptr) {
    throw std::logic_error(node.impl_->name + ": extension added twice");
  }
  node.impl_->extensions.emplace_back(type, std::move(object));
}

void CheckHostNodeOpen(const Node& node) {
  node.impl_->CheckOpen("HostCppNode");
}

void CheckHostExtensionAbsent(const Node& node, std::type_index type) {
  if (NodeDetail::find_extension(node, type) != nullptr) {
    throw std::logic_error(std::string{node.name()} +
                           ": extension added twice");
  }
}

void AttachHostedNode(Node& node, std::type_index type,
                      std::shared_ptr<void> object,
                      std::function<void()> update) {
  Node::Impl& impl = *node.impl_;
  impl.CheckOpen("HostCppNode");
  if (NodeDetail::find_extension(node, type) != nullptr) {
    throw std::logic_error(impl.name + ": extension added twice");
  }
  if (update) impl.hosted_updates.reserve(impl.hosted_updates.size() + 1);
  impl.extensions.emplace_back(type, std::move(object));
  if (update) impl.hosted_updates.push_back(std::move(update));
}

void FailHostedNode(Node& node, std::string_view class_name,
                    std::string_view what, HostedFailureKind kind) noexcept {
  Node::Impl& impl = *node.impl_;
  if (impl.hosted_failed) return;  // the first failure names what failed
  impl.hosted_failed = true;
  impl.hosted_failure_kind = kind;
  const char* prefix = kind == HostedFailureKind::kMechanism
                           ? "mechanism "
                           : "hosted C++ class ";
  try {
    impl.hosted_failure = std::string{prefix} + std::string{class_name} +
                          " failed construction (" + std::string{what} +
                          "), leaving what it registered on the node; the "
                          "node cannot start";
  } catch (...) {
    impl.hosted_failure.clear();
  }
}

namespace {
thread_local std::string g_host_error;
std::atomic<NodeAccess::HostErrorCallback> g_host_error_callback{nullptr};
}  // namespace

void NodeDetail::set_host_error(std::string_view message) noexcept {
  try {
    g_host_error.assign(message);
  } catch (...) {
    g_host_error.clear();
  }
  if (const auto callback =
          g_host_error_callback.load(std::memory_order_acquire)) {
    callback(g_host_error.c_str());
  }
}

const char* NodeDetail::host_error() noexcept { return g_host_error.c_str(); }

void NodeAccess::set_host_error_callback(HostErrorCallback callback) noexcept {
  g_host_error_callback.store(callback, std::memory_order_release);
}

}  // namespace detail
}  // namespace talos
