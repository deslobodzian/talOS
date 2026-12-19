#pragma once

// Topic and state-machine handles returned by talos::Node (included by
// talOS/node/node.h): Message, Wake, SubscribeOptions, BytePublishOptions,
// Subscription<M>, Publisher<M>, BytePublisher and StateMachine<S>.

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <span>
#include <type_traits>

#include "talOS/events/time.h"
#include "talOS/ipc/concepts.h"
#include "talOS/node/node_detail.h"
#include "talOS/schema/identity.h"

namespace talos {

class Node;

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
  // action (wall-clock stalls inflate time_in_state() without advancing work).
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

// --- template definitions ------------------------------------------------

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

}  // namespace talos
