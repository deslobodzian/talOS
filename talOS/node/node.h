#pragma once

// The talOS node API: the one way to write a node.
//
//   #include "talOS/node/node.h"
//
//   class Counter {
//    public:
//     explicit Counter(talos::Node& node)
//         : goal_{node.subscribe<demo::Goal>("/demo/goal")},
//           status_{node.publish<demo::Status>("/demo/status")} {}
//     void update() {
//       if (goal_.updated()) status_.send(demo::Status{goal_->value()});
//     }
//
//    private:
//     talos::Subscription<demo::Goal> goal_;
//     talos::Publisher<demo::Status> status_;
//   };
//   TALOS_NODE(Counter)
//
// A Node is generic: topics, timers, parameters and the update() tick. It
// knows nothing about robots or hardware. Layers attach per-node state with
// extension<T>() and run work after each tick with after_update(); the
// hardware layer (talOS/devices) is built exactly that way. Build a node with
// talos_cc_node in //talOS/build:contract.bzl, which supplies its name and
// target.
//
// A node belongs to the thread that builds it, which also runs its loop
// (talos::Run, testing::Sim and the C ABI do both on one thread). Its sends,
// and the commands of layers built on it (motors, target lanes), are taken
// only from that thread: the constructor, update(), every() and message
// callbacks. From any other thread they throw std::logic_error; a worker
// thread hands its results to update() instead. Hardware outputs (motor,
// digital and PWM setters, talOS/devices) are narrower still: they are taken
// only inside update(), because the flush after each update() sends neutral
// for every output it did not set; anywhere else they throw
// std::logic_error.

#include <chrono>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <functional>
#include <memory>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
#include <typeindex>
#include <typeinfo>
#include <utility>
#include <vector>

#include "talOS/events/time.h"
#include "talOS/ipc/concepts.h"
#include "talOS/node/node_detail.h"
#include "talOS/schema/identity.h"

namespace talos {

using Time = event::MonotonicTime;
using Duration = std::chrono::nanoseconds;

// Every user topic's RTMS slot is aligned to 8 bytes, whatever the message's
// own alignof. The slot layout is part of the shared-memory segment, and both
// ends of a topic must agree on it, but a Python endpoint cannot know the C++
// alignof of a flatc struct: its generated class exposes the size and nothing
// else. Fixing the alignment at the largest a flatbuffer struct can need
// (8, for a double or a 64-bit integer) makes the layout a function of the
// size alone, so a C++ publisher and a Python subscriber always open the same
// segment. Topics whose layout someone else owns (the bridge's /hw/*) are
// registered through the framework plumbing with that owner's alignment.
inline constexpr std::size_t kMessageAlignment = 8;

// A message that can cross a topic: a fixed-size flatbuffer struct (tables
// have no size) that fits the fixed slot alignment and has a schema
// descriptor, which talos_messages generates for every struct. The topic
// records the descriptor's name and hash; an endpoint of another schema is
// refused.
template <class M>
concept Message =
    std::is_trivially_copyable_v<M> && ipc::NotDerivedFromFlatbufferTable<M> &&
    alignof(M) <= kMessageAlignment && Described<M>;

// Node::subscribe options.
struct SubscribeOptions {
  bool optional = false;  // the graph lint tolerates no publisher
};

// When a callback subscription's messages reach its callback
// (Node::subscribe). Either way the callback receives every message in
// sequence, at most 64 per topic per drain.
enum class Wake : std::uint8_t {
  // Each publication wakes the node, so the callback runs as the message
  // arrives: for a handler that must act at once (a Driver Station
  // listener).
  kOnPublish,
  // Publications never wake the node: the messages wait, in sequence, for
  // its next drain, right before its next timer (update(), every()) or on
  // another topic's wake. For a node that needs every message but acts on
  // them only at its tick. A drain that stops at the 64-message cap is
  // followed at once by another, as for kOnPublish, so a fast topic does
  // not fall behind by a batch per tick; only more than the ring's 1023
  // unread between two drains are lost, counted as dropped.
  kAtDrain,
};

// Node::publish_bytes options.
struct BytePublishOptions {
  // Ring slots; a power of two, at most 1024 (what loop topics use). Every
  // process on the topic must agree.
  std::size_t slots = 1024;
  // A full queue refuses the newest message instead of overwriting the oldest
  // unread one, so a reader may keep using a slot while it holds it.
  bool drop_newest = false;
  // The reader is outside the session (a viewer, not a node): the graph lint
  // expects no subscriber.
  bool external = false;
};

class BytePublisher;

template <Message M>
class Subscription;
template <Message M>
class Publisher;

namespace detail {
void CheckHostNodeOpen(const Node& node);
void AttachHostedNode(Node& node, std::type_index type,
                      std::shared_ptr<void> object,
                      std::function<void()> update);
// What failed during node construction (FailHostedNode): a hosted C++ node
// class (HostCppNode) or a mechanism opened through the C ABI.
enum class HostedFailureKind : std::uint8_t {
  kClass,
  kMechanism,
};
// A hosted class's or mechanism's construction threw after it began: what that
// constructor registered (timers, callbacks, hooks capturing its this) stays on
// the node, so NodeAccess::start refuses the node, naming what failed.
void FailHostedNode(
    Node& node, std::string_view class_name, std::string_view what,
    HostedFailureKind kind = HostedFailureKind::kClass) noexcept;
}  // namespace detail

class Node {
 public:
  ~Node();
  Node(const Node&) = delete;
  Node& operator=(const Node&) = delete;

  std::string_view name() const;  // subsystem name (== node_name)
  bool simulation() const;        // --sim
  // True only while the binary builds this node to answer --describe (the
  // launcher's probe), which prints what the constructor registered and exits
  // without running update(). A node may skip building heavy native backends
  // then, but validates every parameter and declares exactly the endpoints it
  // declares otherwise. False under testing::Sim, in replay and in a run.
  bool describing() const;
  Time now() const;
  std::uint64_t tick() const;  // update() calls so far, one that threw included
  Duration period() const;     // [subsystem] period_us, else [robot] period_us
  const std::string& config_path() const;  // the robot config (--config)
  // The session output directory the launcher started this node under: the
  // parent directory of --log. nullopt without --log (tests) and in every
  // offline run, --log or not (--describe, --replay, --replay-inputs), so
  // state a node keeps per session or across restarts, gated on it, is never
  // read or written by a replay. Frame recorders write under
  // <session_dir>/frames/<name>/.
  std::optional<std::filesystem::path> session_dir() const;
  // The absolute path of this subsystem's [trajectories] entry `name` (a data
  // file such as a Choreo .traj), resolved against the file that set it, a
  // subsystem file's entry overriding its defaults file's. A name the config
  // does not declare throws std::invalid_argument naming the node, the
  // subsystem and `trajectories.<name>`.
  std::filesystem::path trajectory_path(std::string_view name) const;

  // Custom keys of this subsystem's TOML table. Dotted keys reach nested
  // tables ("geometry.wheelbase_m") and an index reaches an array element
  // ("geometry.modules[0].x_m"; past the end is absent). T: bool,
  // int64_t/int, double, std::string, or a TOML array as
  // std::vector<std::string> or std::vector<double> (integer elements
  // convert; an empty array is valid). A present key of the wrong type, or
  // an array element of the wrong type, throws. Reading a key in the
  // constructor declares it, present or not: --describe reports every key
  // the constructor read, and the launcher refuses a subsystem key that no
  // node read (docs/NODE_DEVELOPMENT_GUIDE.md#parameters). A key read only
  // after construction (update(), a callback) is not declared.
  template <class T>
  T param(std::string_view key, T fallback) const;
  template <class T>
  T param(std::string_view key) const;  // throws if missing

  // The same, read from another subsystem's table ([subsystems.<subsystem>]),
  // for a value that subsystem owns (the drivetrain's module offsets), so it
  // is configured once. Read-only and constructor-only: from update(),
  // every() or a callback it throws std::logic_error. A subsystem the config
  // lacks throws std::invalid_argument, even with a fallback.
  template <class T>
  T param_of(std::string_view subsystem, std::string_view key,
             T fallback) const;
  template <class T>
  T param_of(std::string_view subsystem,
             std::string_view key) const;  // throws if missing

  // Topics. Call in the constructor: registration order is what replay
  // checks a log against. A relative topic ("state", "target/teleop") expands
  // to "/<name>/<topic>"; [subsystems.<name>.remap] can redirect any topic.
  // publish and publish_bytes throw std::invalid_argument for a topic that
  // resolves under /hw/request: only the devices layer writes a hardware
  // request (talOS/devices, RULES.md 2), and its request is never remapped.
  // A node receives messages right before each of its timers (update(),
  // every()), and otherwise sleeps; passing `on_message` with
  // Wake::kOnPublish (the default) makes a publication on that topic also
  // wake the node, so the callback runs as the message arrives
  // (testing::Sim, at the publication's instant). Each wake drains every
  // subscription. Wake::kAtDrain keeps the callback's sequence delivery but
  // wakes nothing: its messages wait for the node's next drain. A node with
  // no timer has no drain to wait for, so every subscription wakes it,
  // kAtDrain and plain ones included. Without a callback, each drain keeps
  // only the newest available message and counts skipped messages as
  // dropped. Callbacks receive messages in sequence, up to 64 per topic per
  // drain. age() counts from publication, not delivery, for both
  // subscription kinds; inside a callback it is that message's age.
  using SubscribeOptions = talos::SubscribeOptions;
  template <Message M>
  Subscription<M> subscribe(std::string_view topic,
                            SubscribeOptions options = {});
  template <Message M, std::invocable<const M&> F>
  Subscription<M> subscribe(std::string_view topic, F on_message,
                            SubscribeOptions options = {});
  template <Message M, std::invocable<const M&> F>
  Subscription<M> subscribe(std::string_view topic, F on_message, Wake wake,
                            SubscribeOptions options = {});
  template <Message M>
  Publisher<M> publish(std::string_view topic);
  // A topic of variable-length messages, each at most max_bytes, for a feed
  // no fixed-size Message can carry. It bypasses the loop: not logged, not
  // replayed. A slot does not record the message's length, so the message
  // must carry its own (a size-prefixed flatbuffer does). The topic is opened
  // here, so a topic another live process writes throws now, not at a
  // send(); --describe and replay open nothing.
  using BytePublishOptions = talos::BytePublishOptions;
  BytePublisher publish_bytes(std::string_view topic, std::size_t max_bytes,
                              BytePublishOptions options = {});

  void every(Duration period, std::function<void()> fn);  // extra timer

  // --- extension points, for layers -----------------------------------------

  // This node's one T, constructed as T(Node&) on first use and destroyed
  // with the node (most recent first). First use belongs in the constructor
  // when T registers anything.
  template <class T>
  T& extension();
  // Runs after every update() tick, in registration order. Call in the
  // constructor.
  void after_update(std::function<void()> fn);

 private:
  friend struct detail::NodeAccess;  // the framework's side: access.h
  friend struct detail::NodeDetail;  // safe public-API thunks: node_detail.h
  friend void detail::CheckHostNodeOpen(const Node& node);
  friend void detail::AttachHostedNode(Node& node, std::type_index type,
                                       std::shared_ptr<void> object,
                                       std::function<void()> update);
  friend void detail::FailHostedNode(Node& node, std::string_view class_name,
                                     std::string_view what,
                                     detail::HostedFailureKind kind) noexcept;
  explicit Node(detail::NodeSetup setup);
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

// Latest value on a topic, kept by the framework. A cheap copyable value.
template <Message M>
class Subscription {
 public:
  Subscription() = default;

  bool has_value() const;
  const M& value() const;  // zero-initialized M until the first message
  const M* operator->() const { return &value(); }
  const M& operator*() const { return value(); }
  bool fresh() const;  // has_value() && age() < [robot] command_timeout_us
  bool fresh(Duration max_age) const;
  Duration age() const;  // now - publish time (max if none)
  bool updated() const;  // a message arrived since the previous update() began

 private:
  friend class Node;
  Subscription(Node* node, std::size_t index) : node_{node}, index_{index} {}
  Node* node_{nullptr};
  std::size_t index_{0};
};

template <Message M>
class Publisher {
 public:
  Publisher() = default;

  bool send(const M& message);

 private:
  friend class Node;
  Publisher(Node* node, std::size_t index) : node_{node}, index_{index} {}
  Node* node_{nullptr};
  std::size_t index_{0};
};

// A variable-length message topic; see Node::publish_bytes.
class BytePublisher {
 public:
  BytePublisher() = default;

  // False when the message was not published: longer than max_bytes, or a
  // drop_newest queue was full.
  bool send(std::span<const std::byte> message);

 private:
  friend class Node;
  BytePublisher(Node* node, std::size_t index) : node_{node}, index_{index} {}
  Node* node_{nullptr};
  std::size_t index_{0};
};

// A state plus when it was entered, ticking with the node.
template <class S>
  requires std::is_enum_v<S>
class StateMachine {
 public:
  StateMachine(Node& node, S initial);

  S state() const {
    return static_cast<S>(
        detail::NodeDetail::state_machine_state(*node_, index_));
  }
  bool is(S s) const { return state() == s; }
  S previous() const {
    return static_cast<S>(
        detail::NodeDetail::state_machine_previous(*node_, index_));
  }
  void go(S next);  // no-op when next == state()
  // now() minus when go() entered the state: elapsed time, so it includes
  // a stall the node did not observe (a state entered 30 ms before a 600 ms
  // stall reads 630 ms on the first tick back). Do not let it permit an
  // action; see docs/NODE_DEVELOPMENT_GUIDE.md "Durations across a stall".
  Duration time_in_state() const {
    return detail::NodeDetail::state_machine_time_in_state(*node_, index_);
  }
  // True during the first update() tick that starts in this state.
  bool just_entered() const {
    return detail::NodeDetail::state_machine_just_entered(*node_, index_);
  }

 private:
  Node* node_{nullptr};
  std::size_t index_{0};
};

// Runs T as this binary's node; TALOS_NODE(T) calls it.
template <class T>
int Run(int argc, char** argv);

// --- template definitions ------------------------------------------------

namespace detail {

inline Node& RequireBoundNode(Node* node, const char* what) {
  if (node == nullptr) {
    throw std::logic_error(std::string{what} +
                           " handle is not bound to a Node");
  }
  return *node;
}

template <class T>
std::optional<T> FindParam(const Node& node, std::string_view key,
                           ParamTable subsystem = {}) {
  if constexpr (std::is_same_v<T, bool>) {
    return NodeDetail::find_bool(node, key, subsystem);
  } else if constexpr (std::is_integral_v<T>) {
    const std::optional<std::int64_t> value =
        NodeDetail::find_int(node, key, subsystem);
    if (!value) return std::nullopt;
    if (!std::in_range<T>(*value)) {
      NodeDetail::param_error(node, key, "is out of range", subsystem);
    }
    return static_cast<T>(*value);
  } else if constexpr (std::is_floating_point_v<T>) {
    const std::optional<double> value =
        NodeDetail::find_double(node, key, subsystem);
    if (!value) return std::nullopt;
    return static_cast<T>(*value);
  } else if constexpr (std::is_same_v<T, std::string>) {
    return NodeDetail::find_string(node, key, subsystem);
  } else if constexpr (std::is_same_v<T, std::vector<std::string>>) {
    return NodeDetail::find_string_list(node, key, subsystem);
  } else if constexpr (std::is_same_v<T, std::vector<double>>) {
    return NodeDetail::find_double_list(node, key, subsystem);
  } else {
    static_assert(sizeof(T) == 0,
                  "param<T>: T must be bool, an integer, double, std::string, "
                  "std::vector<std::string> or std::vector<double>");
  }
}

template <class T>
InstanceFactory MakeInstance() {
  static_assert(std::is_constructible_v<T, Node&>,
                "a talos node class must be constructible from talos::Node&");
  return [](Node& node) -> Instance {
    auto object = std::make_shared<T>(node);
    if constexpr (requires(T& t) { t.update(); }) {
      NodeDetail::set_update(node, [raw = object.get()] { raw->update(); });
    }
    return object;
  };
}

// A throw once T's constructor has begun fails the node for good
// (FailHostedNode): the constructor's registrations cannot be taken back, and
// a host that caught the error would otherwise start a node whose callbacks
// point into the destroyed object. A refusal before it (a second instance)
// leaves the node usable.
template <class T>
std::int32_t HostCppNode(void* raw_node, const char* class_name) noexcept {
  static_assert(std::is_constructible_v<T, Node&>,
                "a talos node class must be constructible from talos::Node&");
  NodeDetail::set_host_error({});
  Node* constructing = nullptr;
  try {
    if (raw_node == nullptr) {
      NodeDetail::set_host_error("HostCppNode: null node");
      return -1;
    }
    auto& node = *static_cast<Node*>(raw_node);
    CheckHostNodeOpen(node);
    if (NodeDetail::find_extension(node, typeid(T)) != nullptr) {
      throw std::logic_error(std::string{node.name()} +
                             ": extension added twice");
    }
    constructing = &node;
    auto object = std::make_shared<T>(node);
    std::function<void()> update;
    if constexpr (requires(T& t) { t.update(); }) {
      T* raw = object.get();
      update = [raw] { raw->update(); };
    }
    AttachHostedNode(node, typeid(T), std::move(object), std::move(update));
    return 0;
  } catch (const std::exception& e) {
    if (constructing != nullptr) {
      FailHostedNode(*constructing, class_name, e.what());
    }
    NodeDetail::set_host_error(e.what());
    std::fprintf(stderr, "HostCppNode: %s\n", e.what());
    return -1;
  } catch (...) {
    if (constructing != nullptr) {
      FailHostedNode(*constructing, class_name, "unknown error");
    }
    NodeDetail::set_host_error("HostCppNode: unknown error");
    return -1;
  }
}

}  // namespace detail

template <class T>
T Node::param(std::string_view key, T fallback) const {
  std::optional<T> value = detail::FindParam<T>(*this, key);
  return value ? *std::move(value) : std::move(fallback);
}

template <class T>
T Node::param(std::string_view key) const {
  std::optional<T> value = detail::FindParam<T>(*this, key);
  if (!value) detail::NodeDetail::param_error(*this, key, "is missing");
  return *std::move(value);
}

template <class T>
T Node::param_of(std::string_view subsystem, std::string_view key,
                 T fallback) const {
  std::optional<T> value = detail::FindParam<T>(*this, key, subsystem);
  return value ? *std::move(value) : std::move(fallback);
}

template <class T>
T Node::param_of(std::string_view subsystem, std::string_view key) const {
  std::optional<T> value = detail::FindParam<T>(*this, key, subsystem);
  if (!value) {
    detail::NodeDetail::param_error(*this, key, "is missing", subsystem);
  }
  return *std::move(value);
}

template <Message M>
Subscription<M> Node::subscribe(std::string_view topic,
                                SubscribeOptions options) {
  return Subscription<M>{this, detail::NodeDetail::add_subscription(
                                   *this, topic, sizeof(M), kMessageAlignment,
                                   schema::Of<M>(), options.optional, {})};
}

template <Message M, std::invocable<const M&> F>
Subscription<M> Node::subscribe(std::string_view topic, F on_message,
                                SubscribeOptions options) {
  return subscribe<M>(topic, std::move(on_message), Wake::kOnPublish, options);
}

template <Message M, std::invocable<const M&> F>
Subscription<M> Node::subscribe(std::string_view topic, F on_message, Wake wake,
                                SubscribeOptions options) {
  detail::MessageCallback callback =
      [fn = std::move(on_message)](const void* data) {
        fn(*static_cast<const M*>(data));
      };
  const std::size_t index = detail::NodeDetail::add_subscription(
      *this, topic, sizeof(M), kMessageAlignment, schema::Of<M>(),
      options.optional, std::move(callback), wake != Wake::kAtDrain);
  return Subscription<M>{this, index};
}

template <Message M>
Publisher<M> Node::publish(std::string_view topic) {
  return Publisher<M>{
      this, detail::NodeDetail::add_publisher(
                *this, topic, sizeof(M), kMessageAlignment, schema::Of<M>())};
}

template <class T>
T& Node::extension() {
  const std::type_index type{typeid(T)};
  if (void* existing = detail::NodeDetail::find_extension(*this, type)) {
    return *static_cast<T*>(existing);
  }
  auto object = std::make_shared<T>(*this);
  T& result = *object;
  detail::NodeDetail::add_extension(*this, type, std::move(object));
  return result;
}

template <Message M>
bool Subscription<M>::has_value() const {
  return detail::NodeDetail::subscription_has_value(
      detail::RequireBoundNode(node_, "Subscription"), index_);
}
template <Message M>
const M& Subscription<M>::value() const {
  return *static_cast<const M*>(detail::NodeDetail::subscription_value(
      detail::RequireBoundNode(node_, "Subscription"), index_));
}
template <Message M>
bool Subscription<M>::fresh() const {
  return fresh(detail::NodeDetail::freshness_timeout(
      detail::RequireBoundNode(node_, "Subscription")));
}
template <Message M>
bool Subscription<M>::fresh(Duration max_age) const {
  return detail::NodeDetail::subscription_fresh(
      detail::RequireBoundNode(node_, "Subscription"), index_, max_age);
}
template <Message M>
Duration Subscription<M>::age() const {
  return detail::NodeDetail::subscription_age(
      detail::RequireBoundNode(node_, "Subscription"), index_);
}
template <Message M>
bool Subscription<M>::updated() const {
  return detail::NodeDetail::subscription_updated(
      detail::RequireBoundNode(node_, "Subscription"), index_);
}

template <Message M>
bool Publisher<M>::send(const M& message) {
  return detail::NodeDetail::publisher_send(
      detail::RequireBoundNode(node_, "Publisher"), index_, &message,
      sizeof(M));
}

inline bool BytePublisher::send(std::span<const std::byte> message) {
  return detail::NodeDetail::byte_publisher_send(
      detail::RequireBoundNode(node_, "BytePublisher"), index_, message);
}

template <class S>
  requires std::is_enum_v<S>
StateMachine<S>::StateMachine(Node& node, S initial)
    : node_{&node},
      index_{detail::NodeDetail::add_state_machine(
          node, static_cast<std::int64_t>(initial))} {}

template <class S>
  requires std::is_enum_v<S>
void StateMachine<S>::go(S next) {
  detail::NodeDetail::state_machine_go(*node_, index_,
                                       static_cast<std::int64_t>(next));
}

// The name and target come from the talos_cc_node macro (TALOS_NODE_NAME /
// TALOS_NODE_TARGET local_defines).
template <class T>
int Run(int argc, char** argv) {
#if defined(TALOS_NODE_NAME) && defined(TALOS_NODE_TARGET)
  return detail::RunMain(argc, argv, TALOS_NODE_NAME, TALOS_NODE_TARGET,
                         detail::MakeInstance<T>());
#else
  static_assert(sizeof(T) == 0,
                "talos::Run needs TALOS_NODE_NAME and TALOS_NODE_TARGET; "
                "build the node with talos_cc_node");
  return 1;
#endif
}

}  // namespace talos

#define TALOS_EXPORT_NODE(Name, Class)                               \
  extern "C" std::int32_t talos_cpp_node_##Name(void* node, void*) { \
    return ::talos::detail::HostCppNode<Class>(node, #Class);        \
  }

// Defines main() for a node class.
#define TALOS_NODE(Class)        \
  TALOS_EXPORT_NODE(main, Class) \
  int main(int argc, char** argv) { return ::talos::Run<Class>(argc, argv); }
