#pragma once

#include <gtest/gtest.h>

#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "node_test/node_test_message_generated.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/events/simulated_event_loop.h"
#include "talOS/node/access.h"
#include "talOS/node/internal.h"
#include "talOS/node/node.h"
#include "talOS/node/sim_access.h"
#include "talOS/node/testing.h"

namespace talos::node_test_support {

inline constexpr const char* kRobotToml = R"(
[robot]
period_us = 5000
command_timeout_us = 100000

[subsystems.talker]
period_us = 10000

[subsystems.listener]
gain = 2.5
whole = 3
big = 300
tag = "left"
inverted = true
cameras = ["front", "back"]
offsets_m = [0.5, 1, -2.25]
none = []
mixed = [1.0, "back"]
modules = [{ x_m = 0.3 }, { x_m = -0.25 }]
[subsystems.listener.limits]
max = 4.0

[subsystems.mechanism.motors.unused]
can_id = 1
)";

struct Empty {
  explicit Empty(Node&) {}
};

template <class Fn>
void ExpectInvalidArgumentNaming(Fn&& fn,
                                 const std::vector<std::string_view>& parts) {
  try {
    fn();
    ADD_FAILURE() << "expected std::invalid_argument";
  } catch (const std::invalid_argument& e) {
    const std::string what = e.what();
    for (const std::string_view part : parts) {
      EXPECT_NE(what.find(part), std::string::npos) << part << " in " << what;
    }
  }
}

struct Talker {
  explicit Talker(Node& n)
      : node{n}, out{n.publish<node_test::Count>("/talker/state")} {}
  void update() {
    out.send(node_test::Count{static_cast<std::int64_t>(node.tick()),
                              node.now().nanos()});
  }
  Node& node;
  Publisher<node_test::Count> out;
};

// A callback subscription.
struct Listener {
  explicit Listener(Node& n)
      : in{n.subscribe<node_test::Count>("/talker/state",
                                         [](const node_test::Count&) {})} {}
  void update() {}
  Subscription<node_test::Count> in;
};

struct Watcher {
  explicit Watcher(Node& n)
      : node{n}, in{n.subscribe<node_test::Count>("/watch/target")} {}
  void update() {
    updated.push_back(in.updated());
    fresh.push_back(in.fresh());
    ages.push_back(in.age());
  }
  Node& node;
  Subscription<node_test::Count> in;
  std::vector<bool> updated, fresh;
  std::vector<Duration> ages;
};

struct CountPublisher {
  explicit CountPublisher(Node& node)
      : out{node.publish<node_test::Count>("state")} {}
  Publisher<node_test::Count> out;
};

// A node of type T named "listener" on a simulated loop the test holds, so
// that it can read what testing::Sim keeps inside its loops.
template <class T>
struct OnOwnLoop {
  OnOwnLoop() {
    const std::string& config_path = detail::SimAccess::config_path(sim);
    node = detail::NodeAccess::create(detail::NodeSetup{
        .name = "listener",
        .config_path = config_path,
        .config = std::make_shared<const config::RobotConfig>(
            config::ParseRobotConfig(config_path)),
        .simulation = true,
        .loop = &port,
    });
    user = detail::MakeInstance<T>()(*node);
    detail::NodeAccess::start(*node);
  }
  T& get() { return *static_cast<T*>(user.get()); }

  testing::Sim sim = testing::Sim::FromToml(kRobotToml);  // for its config file
  event::SimulationEnvironment environment;
  event::SimulatedEventLoop<> loop{environment};
  detail::LoopPortFor<event::SimulatedEventLoop<>> port{loop};
  std::unique_ptr<Node> node;
  detail::Instance user;
};

}  // namespace talos::node_test_support
