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

#include <concepts>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <typeindex>
#include <typeinfo>
#include <utility>

#include "talOS/configuration/field_config.h"
#include "talOS/node/handles.h"
#include "talOS/node/node_detail.h"
#include "talOS/schema/identity.h"

namespace talos {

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
  Duration command_timeout() const;  // [robot] command_timeout_us
  // Optional `[field]` floor dimensions in metres, or nullopt when unset.
  std::optional<config::FieldConfig> field() const;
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
  template <class T>
  std::optional<T> optional_param(std::string_view key) const;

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

// Runs T as this binary's node; TALOS_NODE(T) calls it.
template <class T>
int Run(int argc, char** argv);

// --- template definitions ------------------------------------------------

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
std::optional<T> Node::optional_param(std::string_view key) const {
  return detail::FindParam<T>(*this, key);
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
