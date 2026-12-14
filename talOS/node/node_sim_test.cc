#include <gtest/gtest.h>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "node_test/node_test_message_generated.h"
#include "talOS/events/manifest.h"
#include "talOS/node/access.h"
#include "talOS/node/node.h"
#include "talOS/node/node_test_support.h"
#include "talOS/node/sim_access.h"
#include "talOS/node/testing.h"
#include "talOS/schema/identity.h"

namespace talos {
namespace {

using namespace std::chrono_literals;
using node_test::Count;
using node_test_support::CountPublisher;
using node_test_support::Empty;
using node_test_support::kRobotToml;
using node_test_support::Talker;
using node_test_support::Watcher;
using testing::Sim;

// A callback-free node drains immediately before every timer (`update()` and
// `every()`): a message published between `update()` and `every()` is not
// drained early, and `every()` sees it at its deadline with its publication
// age, ahead of the next `update()`.
// REQ-RT-01
TEST(Node, CallbackFreeNodeDrainsBeforeEveryTimerAtItsDeadline) {
  struct DualTimerWatcher {
    struct Sample {
      Duration at;
      bool has_value;
      std::int64_t value;
      Duration age;
    };
    explicit DualTimerWatcher(Node& n)
        : node{n}, in{n.subscribe<Count>("/watch/target")} {
      n.every(3ms, [this] {
        every_seen.push_back({Duration{node.now().nanos()}, in.has_value(),
                              in->tick_count(), in.age()});
      });
    }
    void update() {
      update_seen.push_back({Duration{node.now().nanos()}, in.has_value(),
                             in->tick_count(), in.age()});
    }
    Node& node;
    Subscription<Count> in;
    std::vector<Sample> update_seen;
    std::vector<Sample> every_seen;
  };

  auto sim = Sim::FromToml(kRobotToml);
  auto& watcher = sim.add<DualTimerWatcher>("listener");  // update every 5 ms

  // First every() at 3 ms and first update() at 5 ms see nothing yet.
  sim.step(5ms);
  ASSERT_EQ(watcher.every_seen.size(), 1u);
  EXPECT_EQ(watcher.every_seen[0].at, 3ms);
  EXPECT_FALSE(watcher.every_seen[0].has_value);
  ASSERT_EQ(watcher.update_seen.size(), 1u);
  EXPECT_EQ(watcher.update_seen[0].at, 5ms);
  EXPECT_FALSE(watcher.update_seen[0].has_value);

  // Publish at 5.5 ms, between update() (5 ms) and every() (6 ms).
  sim.step(500us);
  sim.publish("/watch/target", Count{42, 0});
  // Before every()'s deadline (5.9 ms), the callback-free node has not drained.
  sim.step(400us);
  EXPECT_FALSE(watcher.in.has_value());

  // At every()'s deadline (6 ms), it drains immediately before running and sees
  // the publication at its exact age (500 us), ahead of the 10 ms update().
  sim.step(100us);
  ASSERT_EQ(watcher.every_seen.size(), 2u);
  EXPECT_EQ(watcher.every_seen[1].at, 6ms);
  EXPECT_TRUE(watcher.every_seen[1].has_value);
  EXPECT_EQ(watcher.every_seen[1].value, 42);
  EXPECT_EQ(watcher.every_seen[1].age, 500us);
  EXPECT_EQ(watcher.update_seen.size(), 1u);

  // A second publication at 7 ms is seen by every() at 9 ms (age 2 ms),
  // still ahead of the next update() at 10 ms.
  sim.step(1ms);
  sim.publish("/watch/target", Count{99, 0});
  sim.step(2ms);
  ASSERT_EQ(watcher.every_seen.size(), 3u);
  EXPECT_EQ(watcher.every_seen[2].at, 9ms);
  EXPECT_TRUE(watcher.every_seen[2].has_value);
  EXPECT_EQ(watcher.every_seen[2].value, 99);
  EXPECT_EQ(watcher.every_seen[2].age, 2ms);
  EXPECT_EQ(watcher.update_seen.size(), 1u);
}

// REQ-SAFE-08
TEST(Node, PausingOneNodeStopsItsTimersAndDeliveriesButNotItsClock) {
  auto sim = Sim::FromToml(kRobotToml);
  sim.add<Talker>("talker");
  auto& watcher = sim.add<Watcher>("listener");
  sim.step(5ms);
  sim.pause("listener", 200ms);
  sim.publish("/watch/target", Count{7, 0});
  sim.step(125ms);
  EXPECT_EQ(watcher.updated.size(), 1u);
  EXPECT_FALSE(watcher.in.has_value());
  EXPECT_EQ(sim.node("listener").now(), sim.now());
  ASSERT_TRUE(sim.latest<Count>("/talker/state"));
  EXPECT_EQ(sim.latest<Count>("/talker/state")->tick_count(), 12);
  sim.resume("listener");
  ASSERT_EQ(watcher.updated.size(), 2u);
  EXPECT_TRUE(watcher.updated.back());
  EXPECT_FALSE(watcher.fresh.back());
  EXPECT_EQ(watcher.ages.back(), 125ms);
  sim.step(5ms);
  EXPECT_EQ(watcher.updated.size(), 3u);
}

TEST(Node, TimedPauseResumesExactlyAtItsDeadlineAndRejectsInvalidNodes) {
  auto sim = Sim::FromToml(kRobotToml);
  auto& watcher = sim.add<Watcher>("listener");
  sim.pause("listener", 12ms);
  sim.step(11ms);
  EXPECT_TRUE(watcher.updated.empty());
  sim.step(1ms);
  ASSERT_EQ(watcher.updated.size(), 1u);
  sim.step(3ms);
  EXPECT_EQ(watcher.updated.size(), 2u);
  EXPECT_THROW(sim.pause("missing", 1ms), std::invalid_argument);
  EXPECT_THROW(sim.resume("missing"), std::invalid_argument);
  EXPECT_THROW(sim.pause("listener", -1ms), std::invalid_argument);
}

struct Restartable {
  enum class Mode { kIdle, kActive };
  static inline int alive = 0;
  explicit Restartable(Node& n)
      : node{n},
        sm{n, Mode::kIdle},
        plain{n.subscribe<Count>("/watch/target")},
        waking{n.subscribe<Count>("/watch/wake", [this](const Count& c) {
          woken.emplace_back(c.tick_count(), Duration{node.now().nanos()});
        })} {
    ++alive;
    n.every(3ms, [this] { beats.push_back(Duration{node.now().nanos()}); });
  }
  ~Restartable() { --alive; }
  void update() {
    ticks.push_back(Duration{node.now().nanos()});
    time_in_state.push_back(sm.time_in_state());
    just_entered.push_back(sm.just_entered());
  }
  Node& node;
  StateMachine<Mode> sm;
  Subscription<Count> plain;
  Subscription<Count> waking;
  std::vector<Duration> ticks;
  std::vector<Duration> beats;
  std::vector<Duration> time_in_state;
  std::vector<bool> just_entered;
  std::vector<std::pair<std::int64_t, Duration>> woken;
};

// REQ-SAFE-31: removing a node destroys it and stops its timers and callbacks;
// re-adding it mid-run starts its clock at sim.now() without catch-up timers
// from t = 0 and delivers only messages published after it attached.
TEST(Sim, RemoveDestroysNodeAndMidRunAddStartsAtNowWithoutCatchUp) {
  Restartable::alive = 0;

  auto sim = Sim::FromToml(kRobotToml);
  auto& first = sim.add<Restartable>("listener");  // 5 ms period
  ASSERT_EQ(Restartable::alive, 1);
  sim.publish("/watch/target", Count{1, 0});
  sim.step(20ms);
  ASSERT_EQ(first.ticks.size(), 4u);
  ASSERT_TRUE(first.plain.has_value());

  sim.remove("listener");
  EXPECT_EQ(Restartable::alive, 0);
  EXPECT_THROW((void)sim.node("listener"), std::invalid_argument);

  // Publications while removed and at the exact restart instant (before add)
  // must not be delivered to the restarted instance.
  sim.publish("/watch/target", Count{2, 0});
  sim.publish("/watch/wake", Count{20, 0});
  sim.step(5ms);  // now = 25 ms
  sim.publish("/watch/target", Count{3, 0});
  sim.publish("/watch/wake", Count{30, 0});

  auto& restarted = sim.add<Restartable>("listener");
  ASSERT_EQ(Restartable::alive, 1);
  EXPECT_EQ(sim.now(), Time{} + 25ms);
  EXPECT_EQ(sim.node("listener").now(), sim.now());
  EXPECT_EQ(sim.node("listener").tick(), 0u);

  // Stepping 0 ms starts the loop at 25 ms with no catch-up firings from 0.
  sim.step(0ms);
  EXPECT_TRUE(restarted.ticks.empty());
  EXPECT_TRUE(restarted.beats.empty());
  EXPECT_TRUE(restarted.woken.empty());
  EXPECT_FALSE(restarted.plain.has_value());

  // First every(3ms) fires at 28 ms and first update(5ms) at 30 ms.
  sim.step(5ms);
  EXPECT_EQ(restarted.beats, (std::vector<Duration>{28ms}));
  EXPECT_EQ(restarted.ticks, (std::vector<Duration>{30ms}));
  EXPECT_EQ(restarted.time_in_state, (std::vector<Duration>{5ms}));
  EXPECT_EQ(restarted.just_entered, (std::vector<bool>{true}));
  EXPECT_FALSE(restarted.plain.has_value());
  EXPECT_TRUE(restarted.woken.empty());

  // Messages published after attach reach both subscriptions normally.
  sim.publish("/watch/target", Count{4, 0});
  sim.publish("/watch/wake", Count{40, 0});
  sim.step(5ms);  // now = 35 ms
  EXPECT_EQ(restarted.woken,
            (std::vector<std::pair<std::int64_t, Duration>>{{40, 30ms}}));
  ASSERT_TRUE(restarted.plain.has_value());
  EXPECT_EQ(restarted.plain->tick_count(), 4);
  EXPECT_EQ(restarted.plain.age(), 5ms);
}

TEST(Sim, RemoveAndMidRunAddRejectMissingDuplicateAndReentrantCalls) {
  struct Reentrant {
    explicit Reentrant(Node& n)
        : in{n.subscribe<Count>("/reenter/wake", [this](const Count&) {
            if (on_wake) on_wake();
          })} {}
    void update() {
      if (on_update) on_update();
    }
    Subscription<Count> in;
    std::function<void()> on_update;
    std::function<void()> on_wake;
  };

  auto sim = Sim::FromToml(kRobotToml);
  EXPECT_THROW(sim.remove("missing"), std::invalid_argument);
  auto& node = sim.add<Reentrant>("listener");
  EXPECT_THROW(sim.add<Empty>("listener"), std::invalid_argument);

  // Calling remove() or add() inside step() throws std::logic_error and leaves
  // the Sim usable once step() unwinds.
  node.on_update = [&] { sim.remove("listener"); };
  EXPECT_THROW(sim.step(5ms), std::logic_error);
  // Throwing inside Round(5ms) advanced sim.now() to 5 ms; the next tick is at
  // 10 ms.
  node.on_update = [&] { sim.add<Empty>("talker"); };
  EXPECT_THROW(sim.step(5ms), std::logic_error);
  node.on_update = nullptr;

  node.on_wake = [&] { sim.remove("listener"); };
  sim.publish("/reenter/wake", Count{1, 0});
  EXPECT_THROW(sim.step(1ms), std::logic_error);
  node.on_wake = nullptr;

  // After stepping, duplicate name is still refused while hosted; remove works
  // once and refuses a second remove.
  EXPECT_THROW(sim.add<Empty>("listener"), std::invalid_argument);
  sim.remove("listener");
  EXPECT_THROW(sim.remove("listener"), std::invalid_argument);
  sim.add<Empty>("talker");
  sim.step(5ms);
}

// --- chronological causality ---------------------------------------------

constexpr const char* kCausalToml = R"(
[robot]
period_us = 1000
command_timeout_us = 100000

[subsystems.producer]
period_us = 1000

[subsystems.consumer]
period_us = 500

[subsystems.hearer]
period_us = 500

[subsystems.mechanism.motors.unused]
can_id = 1
)";

struct Producer {
  explicit Producer(Node& n)
      : node{n}, out{n.publish<Count>("/producer/state")} {}
  void update() {
    out.send(Count{static_cast<std::int64_t>(node.tick()), node.now().nanos()});
  }
  Node& node;
  Publisher<Count> out;
};

// What one consumer update() saw: its time, and the newest message's
// publication time (stamped by the producer) and age as delivered.
struct Seen {
  Duration now;
  Duration stamp;
  Duration age;
  bool fresh;
};

// A plain subscription: the node drains right before each update().
struct Consumer {
  explicit Consumer(Node& n)
      : node{n}, in{n.subscribe<Count>("/producer/state")} {}
  void update() {
    if (!in.has_value()) return;
    seen.push_back({Duration{node.now().nanos()}, Duration{in->stamp_ns()},
                    in.age(), in.fresh()});
  }
  Node& node;
  Subscription<Count> in;
  std::vector<Seen> seen;
};

// A callback subscription: each publication wakes the node, which the Sim
// models as a drain at the publication's instant, in sequence.
struct Hearer {
  explicit Hearer(Node& n)
      : node{n},
        in{n.subscribe<Count>("/producer/state", [this](const Count& c) {
          heard.emplace_back(Duration{node.now().nanos()},
                             Duration{c.stamp_ns()});
        })} {}
  Node& node;
  Subscription<Count> in;
  std::vector<std::pair<Duration, Duration>> heard;  // (delivered, stamp)
};

// A 1 ms producer and 500 us consumers in either insertion order: no
// consumer ever sees a publication from its future, so no age is negative.
// The only difference between the orders is the documented equal-time rule:
// at an instant several nodes run, the earlier-added one runs first, so a
// consumer added after the producer sees that instant's message at once, and
// one added before sees it at its next drain. A callback subscriber is woken
// by the publication instead, so it hears each one at its instant in either
// order: one added before the producer runs again at that instant.
// REQ-RT-05
TEST(Sim, LoopsAdvanceOnOneChronologicalFrontierInEitherInsertionOrder) {
  using std::chrono::milliseconds;
  for (const bool producer_first : {true, false}) {
    SCOPED_TRACE(producer_first ? "producer first" : "consumer first");
    auto sim = Sim::FromToml(kCausalToml);
    if (producer_first) sim.add<Producer>("producer");
    auto& consumer = sim.add<Consumer>("consumer");
    auto& hearer = sim.add<Hearer>("hearer");
    if (!producer_first) sim.add<Producer>("producer");
    sim.step(20ms);
    sim.pause("consumer", 2500us);
    sim.step(3ms);
    sim.step(17ms);

    // Every update from 1 ms (or 1.5 ms) on saw a message; the pause
    // coalesced the five missed ticks into one at its end, 22.5 ms.
    EXPECT_EQ(consumer.seen.size(), producer_first ? 75u : 74u);
    for (const Seen& s : consumer.seen) {
      SCOPED_TRACE(s.now.count());
      EXPECT_GE(s.age, Duration::zero());
      EXPECT_EQ(s.age, s.now - s.stamp);
      // The newest publication by then: this instant's when the producer
      // ran first, otherwise the previous millisecond's.
      EXPECT_EQ(s.stamp, producer_first
                             ? std::chrono::floor<milliseconds>(s.now)
                             : std::chrono::ceil<milliseconds>(s.now) - 1ms);
      EXPECT_TRUE(s.fresh);
    }

    // Every publication reaches the ordered subscriber once, at its instant,
    // the last one (at 40 ms) included.
    const auto latest = sim.latest<Count>("/producer/state");
    ASSERT_TRUE(latest.has_value());
    EXPECT_EQ(latest->tick_count(), 39);
    ASSERT_EQ(hearer.heard.size(), 40u);
    for (std::size_t i = 0; i < hearer.heard.size(); ++i) {
      const auto [delivered, stamp] = hearer.heard[i];
      EXPECT_EQ(stamp, milliseconds{i + 1});
      EXPECT_EQ(delivered, stamp);
    }
  }
}

// Hears /producer/state and passes each message on, as it arrives, on
// /relay/state.
struct Relay {
  explicit Relay(Node& n)
      : out{n.publish<Count>("/relay/state")},
        in{n.subscribe<Count>("/producer/state",
                              [this](const Count& c) { out.send(c); })} {}
  Publisher<Count> out;
  Subscription<Count> in;
};

// Hears /relay/state.
struct RelayHearer {
  explicit RelayHearer(Node& n)
      : node{n}, in{n.subscribe<Count>("/relay/state", [this](const Count& c) {
          heard.emplace_back(Duration{node.now().nanos()},
                             Duration{c.stamp_ns()});
        })} {}
  Node& node;
  Subscription<Count> in;
  std::vector<std::pair<Duration, Duration>> heard;  // (delivered, stamp)
};

// A chain of callbacks crosses nodes added in reverse order within the
// instant of the first publication: each hop runs another round there.
// REQ-RT-05
TEST(Sim, CallbackChainAcrossNodesSettlesAtThePublicationInstant) {
  auto sim = Sim::FromToml(kCausalToml);
  auto& hearer = sim.add<RelayHearer>("hearer");
  sim.add<Relay>("relay");
  sim.add<Producer>("producer");
  sim.step(5ms);
  ASSERT_EQ(hearer.heard.size(), 5u);
  for (const auto& [delivered, stamp] : hearer.heard) {
    EXPECT_EQ(delivered, stamp);
  }
}

// The end of a chain: hears /relay/state, and records at each update()
// whether it had heard anything.
struct ChainEnd {
  explicit ChainEnd(Node& n)
      : node{n}, in{n.subscribe<Count>("/relay/state", [this](const Count&) {
          heard_at.push_back(Duration{node.now().nanos()});
        })} {}
  void update() { had_value.push_back(in.has_value()); }
  Node& node;
  Subscription<Count> in;
  std::vector<Duration> heard_at;
  std::vector<bool> had_value;
};

// The start of a chain: passes what the test publishes on /test/start on to
// /producer/state as it arrives.
struct ChainStart {
  explicit ChainStart(Node& n)
      : out{n.publish<Count>("state")},
        in{n.subscribe<Count>("/test/start",
                              [this](const Count& c) { out.send(c); })} {}
  Publisher<Count> out;
  Subscription<Count> in;
};

// On the first step every node's loop starts at time 0, and the last one
// added can then run a callback that wakes one started before it. A
// publication made before the first step travels the whole chain at 0, so
// the end's first update(), at 1 ms, has it.
// REQ-RT-05
TEST(Sim, TheFirstStepSettlesAChainStartedBeforeIt) {
  auto sim = Sim::FromToml(R"(
[robot]
period_us = 1000
command_timeout_us = 100000

[subsystems.mechanism.motors.unused]
can_id = 1
)");
  auto& end = sim.add<ChainEnd>("hearer");
  sim.add<Relay>("relay");
  sim.add<ChainStart>("producer");
  sim.publish("/test/start", Count{7, 0});
  sim.step(5ms);
  EXPECT_EQ(end.heard_at, std::vector<Duration>{Duration::zero()});
  ASSERT_FALSE(end.had_value.empty());
  EXPECT_TRUE(end.had_value.front())
      << "the 1 ms update() ran without the message published at 0";
}

// A paused node hears nothing; when the pause ends it hears every
// publication it missed at once, in sequence, and one made at that instant
// by a node added after it in the round that follows, not at its next
// event.
// REQ-RT-05
TEST(Sim, APausedNodeHearsWhatItMissedWhenThePauseEnds) {
  using std::chrono::milliseconds;
  auto sim = Sim::FromToml(kCausalToml);
  auto& hearer = sim.add<Hearer>("hearer");
  sim.add<Producer>("producer");
  sim.step(5ms);
  sim.pause("hearer", 10ms);
  sim.step(9ms);
  EXPECT_EQ(hearer.heard.size(), 5u);
  sim.step(6ms);
  ASSERT_EQ(hearer.heard.size(), 20u);
  for (std::size_t i = 0; i < hearer.heard.size(); ++i) {
    SCOPED_TRACE(i);
    const auto [delivered, stamp] = hearer.heard[i];
    EXPECT_EQ(stamp, milliseconds{i + 1});
    const bool missed = stamp > 5ms && stamp <= 15ms;
    EXPECT_EQ(delivered, missed ? Duration{15ms} : stamp);
  }
}

// Two nodes whose callbacks answer each other at once never let time pass.
// The step fails after exactly 1000 rounds at one instant, naming every node
// still due and every due prompt topic, instead of hanging the test.
struct Echo {
  explicit Echo(Node& n)
      : out{n.publish<Count>("state")},
        in{n.subscribe<Count>(
            n.name() == "ping" ? "/pong/state" : "/ping/state",
            [this](const Count& c) {
              ++callbacks;
              out.send(c);
            })} {}
  Publisher<Count> out;
  Subscription<Count> in;
  int callbacks = 0;
};

// REQ-RT-05
TEST(Sim, AZeroTimePublishCycleFailsTheStepNamingWhatIsDue) {
  auto sim = Sim::FromToml(kCausalToml);
  auto& ping = sim.add<Echo>("ping");
  auto& pong = sim.add<Echo>("pong");
  // Start both loops before injecting so Settle() accounts for every round.
  sim.step(0ms);
  sim.publish("/pong/state", Count{0, 0});
  try {
    sim.step(1ms);
    FAIL() << "a zero-time cycle returned";
  } catch (const std::runtime_error& error) {
    EXPECT_EQ(ping.callbacks, 1000);
    EXPECT_EQ(pong.callbacks, 1000);
    const std::string what = error.what();
    EXPECT_NE(what.find("1000 rounds"), std::string::npos) << what;
    EXPECT_NE(what.find("'ping'"), std::string::npos) << what;
    EXPECT_NE(what.find("/pong/state"), std::string::npos) << what;
  }
}

// When a zero-time cycle leaves multiple nodes simultaneously due and a node
// has multiple due prompt topics, the failure after 1000 rounds names each due
// node and each of its due prompt topics.
// REQ-RT-05
TEST(Sim, AZeroTimeCycleNamesMultipleDueNodesAndMultipleDuePromptTopics) {
  struct MultiPrompt {
    explicit MultiPrompt(Node& n)
        : out{n.publish<Count>("state")},
          in_state{n.subscribe<Count>("/gamma/state",
                                      [this](const Count& c) {
                                        ++state_callbacks;
                                        out.send(c);
                                      })},
          in_status{n.subscribe<Count>(
              "/gamma/status", [this](const Count&) { ++status_callbacks; })} {}
    Publisher<Count> out;
    Subscription<Count> in_state;
    Subscription<Count> in_status;
    int state_callbacks = 0;
    int status_callbacks = 0;
  };
  struct PeerWatcher {
    explicit PeerWatcher(Node& n)
        : in{n.subscribe<Count>("/gamma/state",
                                [this](const Count&) { ++callbacks; })} {}
    Subscription<Count> in;
    int callbacks = 0;
  };
  struct Broadcaster {
    explicit Broadcaster(Node& n)
        : out_state{n.publish<Count>("state")},
          out_status{n.publish<Count>("status")},
          in{n.subscribe<Count>("/alpha/state", [this](const Count& c) {
            ++callbacks;
            out_state.send(c);
            out_status.send(c);
          })} {}
    Publisher<Count> out_state;
    Publisher<Count> out_status;
    Subscription<Count> in;
    int callbacks = 0;
  };

  auto sim = Sim::FromToml(kCausalToml);
  auto& alpha = sim.add<MultiPrompt>("alpha");
  auto& beta = sim.add<PeerWatcher>("beta");
  auto& gamma = sim.add<Broadcaster>("gamma");
  sim.step(0ms);
  sim.publish("/gamma/state", Count{0, 0});
  sim.publish("/gamma/status", Count{0, 0});
  try {
    sim.step(1ms);
    FAIL() << "a zero-time cycle returned";
  } catch (const std::runtime_error& error) {
    EXPECT_EQ(alpha.state_callbacks, 1000);
    EXPECT_EQ(alpha.status_callbacks, 1000);
    EXPECT_EQ(beta.callbacks, 1000);
    EXPECT_EQ(gamma.callbacks, 1000);
    const std::string what = error.what();
    EXPECT_NE(what.find("1000 rounds"), std::string::npos) << what;
    EXPECT_NE(what.find("node 'alpha' (/gamma/state, /gamma/status)"),
              std::string::npos)
        << what;
    EXPECT_NE(what.find("node 'beta' (/gamma/state)"), std::string::npos)
        << what;
    EXPECT_EQ(what.find("node 'gamma'"), std::string::npos) << what;
  }
}

// In a Sim a graph reader sees every node added before it, schemas included,
// plus Pass-1 static non-telemetry senders of earlier graph readers (never
// itself).
struct GraphReader {
  explicit GraphReader(Node& node)
      : graph{*detail::NodeAccess::declared_graph(node)} {}
  detail::DeclaredGraph graph;
};

struct GraphReaderWithStaticSender {
  explicit GraphReaderWithStaticSender(Node& node)
      : status{node.publish<Count>("status")},
        telemetry{node.publish<Count>("telemetry")},
        graph{*detail::NodeAccess::declared_graph(node)},
        dynamic{node.publish<Count>("/talker/target/teleop")} {}
  Publisher<Count> status;
  Publisher<Count> telemetry;
  detail::DeclaredGraph graph;
  Publisher<Count> dynamic;
};

TEST(Node, SimHandsAGraphReaderTheNodesAddedBeforeIt) {
  auto sim = Sim::FromToml(kRobotToml);
  sim.add<CountPublisher>("talker");
  const auto& first = sim.add<GraphReader>("listener");
  const auto& second = sim.add<GraphReader>("mechanism");
  ASSERT_EQ(first.graph.size(), 1u);
  EXPECT_EQ(first.graph[0].name, "talker");
  const auto& state = first.graph[0].sources.back();
  EXPECT_EQ(state.name, "/talker/state");
  EXPECT_EQ(state.schema, "node_test.Count");
  EXPECT_EQ(state.bfbs, schema::Of<Count>().bfbs);
  // The first reader declared no static senders, so it is not in the second's
  // graph.
  ASSERT_EQ(second.graph.size(), 1u);
  EXPECT_EQ(second.graph[0].name, "talker");
  EXPECT_TRUE(detail::NodeAccess::reads_graph(sim.node("listener")));
  EXPECT_FALSE(detail::NodeAccess::reads_graph(sim.node("talker")));
}

TEST(Node, SimExportsEarlierGraphReadersPass1StaticSendersExcludingSelf) {
  auto sim = Sim::FromToml(kRobotToml);
  sim.add<CountPublisher>("talker");
  const auto& first = sim.add<GraphReaderWithStaticSender>("listener");
  const auto& second = sim.add<GraphReader>("mechanism");

  // The first graph reader sees only talker, never itself.
  ASSERT_EQ(first.graph.size(), 1u);
  EXPECT_EQ(first.graph[0].name, "talker");

  // The second graph reader sees talker and the first reader's Pass-1 static
  // non-telemetry sender (/listener/status), not its telemetry-role sender
  // (/listener/telemetry) and not its post-graph dynamic sender.
  ASSERT_EQ(second.graph.size(), 2u);
  EXPECT_EQ(second.graph[0].name, "talker");
  EXPECT_EQ(second.graph[1].name, "listener");
  ASSERT_EQ(second.graph[1].sources.size(), 1u);
  EXPECT_EQ(second.graph[1].sources[0].kind, event::SourceKind::SENDER);
  EXPECT_EQ(second.graph[1].sources[0].name, "/listener/status");
}

// REQ-RT-05: oversized period_us and Node::every / Sim::step / Sim::pause
// durations reject int64 nanosecond overflow rather than triggering signed
// overflow UB, and Sim::pause / Sim::resume reject re-entrancy inside step().
TEST(Node, PeriodEveryAndSimStepPauseRejectOverflowAndReentrancy) {
  // Non-actuator subsystem with period_us exceeding int64 nanoseconds / 1000.
  auto overflow_sim = Sim::FromToml(R"(
[robot]
period_us = 5000
command_timeout_us = 100000

[subsystems.huge]
period_us = 10000000000000000
)");
  EXPECT_THROW(overflow_sim.add<Empty>("huge"), std::invalid_argument);

  // Node::every() with Duration::max() after sim clock advances would overflow
  // now() + period; it must reject before registering a timer.
  auto sim = Sim::FromToml(kRobotToml);
  sim.step(10ms);
  struct HugeEvery {
    explicit HugeEvery(Node& n) {
      EXPECT_THROW(n.every(Duration::max(), [] {}), std::invalid_argument);
    }
  };
  sim.add<HugeEvery>("talker");

  // Sim::step and Sim::pause reject int64 overflow on now + d.
  EXPECT_THROW(sim.step(Duration::max()), std::invalid_argument);
  EXPECT_THROW(sim.pause("talker", Duration::max()), std::invalid_argument);

  // Re-entrant pause / resume from inside step() throws std::logic_error.
  struct ReentrantPauseResume {
    explicit ReentrantPauseResume(Node&) {}
    void update() {
      if (sim == nullptr || ran) return;
      ran = true;
      EXPECT_THROW(sim->pause("talker", 5ms), std::logic_error);
      EXPECT_THROW(sim->resume("talker"), std::logic_error);
    }
    Sim* sim = nullptr;
    bool ran = false;
  };
  auto& probe = sim.add<ReentrantPauseResume>("listener");
  probe.sim = &sim;
  sim.step(10ms);
  EXPECT_TRUE(probe.ran);

  // SimAccess rejects zero-byte and >uint32_t::max() message sizes.
  const std::byte dummy{0};
  EXPECT_THROW(detail::SimAccess::publish_raw(sim, "/t/zero", &dummy, 0),
               std::invalid_argument);
  EXPECT_THROW((void)detail::SimAccess::message_count(sim, "/t/zero", 0),
               std::invalid_argument);
  const std::size_t too_large =
      static_cast<std::size_t>(std::numeric_limits<std::uint32_t>::max()) + 1;
  EXPECT_THROW(detail::SimAccess::publish_raw(sim, "/t/big", &dummy, too_large),
               std::invalid_argument);
}

// REQ-RT-05: Sim::resume() guards overdue callbacks against re-entrant Sim
// mutation (preventing UAF) and settles prompt subscribers at sim.now() before
// returning; Sim::Impl::Round() updates sim.now() before running node
// dispatches so callbacks observe sim.now() == node.now().
TEST(Sim, ResumeGuardsReentrancySettlesAndRoundUpdatesNowBeforeCallbacks) {
  struct PromptReceiver {
    explicit PromptReceiver(Node& n)
        : node{n},
          in{n.subscribe<Count>("/talker/state", [this](const Count& c) {
            heard.emplace_back(c.tick_count(), node.now());
          })} {}
    Node& node;
    Subscription<Count> in;
    std::vector<std::pair<std::int64_t, Time>> heard;
  };
  struct PausablePublisher {
    explicit PausablePublisher(Node& n)
        : node{n}, out{n.publish<Count>("/talker/state")} {}
    void update() {
      if (sim != nullptr) {
        sim_now_seen.push_back(sim->now());
        node_now_seen.push_back(node.now());
        if (check_reentrant) {
          check_reentrant = false;
          EXPECT_THROW(sim->remove("talker"), std::logic_error);
          EXPECT_THROW(sim->step(1ms), std::logic_error);
        }
      }
      out.send(
          Count{static_cast<std::int64_t>(node.tick()), node.now().nanos()});
    }
    Node& node;
    Publisher<Count> out;
    Sim* sim = nullptr;
    bool check_reentrant = false;
    std::vector<Time> sim_now_seen;
    std::vector<Time> node_now_seen;
  };

  auto sim = Sim::FromToml(kRobotToml);
  // Add receiver BEFORE talker so settling requires an extra round at now().
  auto& receiver = sim.add<PromptReceiver>("listener");
  auto& talker = sim.add<PausablePublisher>("talker");  // 10 ms period
  talker.sim = &sim;

  sim.step(10ms);
  ASSERT_EQ(talker.sim_now_seen.size(), 1u);
  EXPECT_EQ(talker.sim_now_seen[0], talker.node_now_seen[0]);
  EXPECT_EQ(talker.sim_now_seen[0], Time{} + 10ms);
  ASSERT_EQ(receiver.heard.size(), 1u);

  sim.pause("talker", 100ms);
  sim.step(25ms);  // now = 35 ms; talker's 20 ms tick is overdue
  EXPECT_EQ(receiver.heard.size(), 1u);

  talker.check_reentrant = true;
  sim.resume("talker");
  EXPECT_FALSE(talker.check_reentrant);
  // Settle() must have woken receiver at 35 ms during resume(), without
  // needing another sim.step().
  ASSERT_EQ(receiver.heard.size(), 2u);
  EXPECT_EQ(receiver.heard.back().second, Time{} + 35ms);
}

}  // namespace
}  // namespace talos
