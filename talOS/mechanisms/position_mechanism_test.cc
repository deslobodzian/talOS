// PositionMechanism on a simulated robot (component tier): a node drives it
// from its teleop lane, as a robot node does, with SimHardware as the bridge.
//
// Node test matrix (//tools:check_node_matrix) for the library: 1, 2, 3, 7, 8,
// 9 and 12 below. n/a 4, 5, 6: released, never-sent and Driver-Station-lost
// lanes reach the library exactly as a stale one does, as stop() (no set_goal()
// this tick); the owning node's matrix covers its Target. n/a 10, 11: lane
// selection and generations are the owner's talos::Target, not the
// library's.
//
// Limit-switch homing toward a negative homing_v (consecutive samples,
// timeout, stall, stuck switch, Driver Station clear, re-homing after a
// reset) and the travel clamp are also covered through the library's first
// consumer, examples/superstructure/cpp/superstructure_test.cc
// (ElevatorAlone, ElevatorHoming, ElevatorConfig).

#include "talOS/mechanisms/position_mechanism.h"

#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include "control/control_generated.h"
#include "talOS/devices/devices.h"
#include "talOS/devices/testing.h"
#include "talOS/hardware/messages.h"
#include "talOS/mechanisms/position_mechanism_test_support.h"
#include "talOS/node/allocation_probe.h"
#include "talOS/node/testing.h"
#include "talOS/process/test_support.h"

namespace talos::mechanisms {
namespace {

using namespace std::chrono_literals;
using hardware::Mode;
using position_mechanism_test::AbsoluteMechSub;
using position_mechanism_test::kRobotToml;
using position_mechanism_test::MechRobotToml;
using position_mechanism_test::PauseNode;
using position_mechanism_test::PositionNode;
using position_mechanism_test::Rig;
using testing::PublishTarget;
using testing::Sim;
using testing::SimHardware;
using testing::ThrowsContaining;

// A live goal drives the motor's motion-magic loop; the state reflects it.
// REQ-SAFE-36
TEST(PositionMechanism, DrivesAtALiveLane) {
  Rig arm{"arm"};
  arm.hw.ideal_motors();
  arm.Start();
  arm.Drive(0.2, 30ms);
  EXPECT_EQ(arm.Applied().mode, Mode::kMotionMagic);
  EXPECT_DOUBLE_EQ(arm.Applied().demand, 0.2);
  EXPECT_EQ(arm.mech().phase(), PositionPhase::kAtGoal);
  const control::PositionState state = arm.mech().state();
  EXPECT_TRUE(state.enabled());
  EXPECT_TRUE(state.at_goal());
  EXPECT_TRUE(state.connected());
  EXPECT_DOUBLE_EQ(state.goal_rot(), 0.2);
  EXPECT_DOUBLE_EQ(state.position_rot(), 0.2);
}

// Matrix case 2: while disabled the mechanism reports itself disabled with
// no goal and stays homed. The neutral output is the devices flush's
// (REQ-SAFE-02, proved in talOS/devices).
// REQ-SAFE-36
TEST(PositionMechanism, DisabledRobotGoesNeutral) {
  Rig arm{"arm"};
  arm.hw.ideal_motors();
  arm.Start();
  arm.Drive(0.2, 30ms);
  ASSERT_EQ(arm.Applied().mode, Mode::kMotionMagic);
  arm.hw.enable(false);
  arm.Drive(0.2, 30ms);
  arm.ExpectNeutral();
  EXPECT_EQ(arm.mech().phase(), PositionPhase::kReady);
}

// Matrix case 3: no live target is stop(), and the mechanism reports no goal.
// The neutral request is the devices flush's (Target::get returns no
// target: REQ-SAFE-41, proved in talOS/devices).
// REQ-SAFE-36
TEST(PositionMechanism, StaleLaneGoesNeutral) {
  Rig arm{"arm"};
  arm.hw.ideal_motors();
  arm.Start();
  arm.Drive(0.2, 30ms);
  ASSERT_EQ(arm.Applied().mode, Mode::kMotionMagic);
  arm.sim.step(110ms);  // past command_timeout_us
  arm.ExpectNeutral();
}

// REQ-SAFE-36
TEST(PositionMechanism, DisconnectedFeedbackGoesNeutral) {
  Rig arm{"arm"};
  arm.Start();
  arm.hw.set_connected("arm", "arm", false);
  arm.Drive(0.2, 30ms);
  arm.ExpectNeutral();
  EXPECT_FALSE(arm.mech().state().connected());
}

// A non-finite goal or feedforward drives nothing: the mechanism never hands
// it to the motor (the flush's own non-finite rule, REQ-SAFE-04, is proved in
// talOS/devices).
// REQ-SAFE-36
TEST(PositionMechanism, NonFiniteDemandGoesNeutral) {
  Rig arm{"arm"};
  arm.Start();
  arm.Drive(std::numeric_limits<double>::quiet_NaN(), 30ms);
  arm.ExpectNeutral();
  arm.Drive(0.2, 30ms, std::numeric_limits<double>::infinity());
  arm.ExpectNeutral();
}

// Requests, clear_fault(), and update() are refused outside update() (the
// constructor, an every() timer, a message callback, and off the loop thread
// while update() is running), throwing std::logic_error naming the mechanism.
// REQ-SAFE-36
TEST(PositionMechanism, RequestOutsideUpdateThrows) {
  struct Case {
    const char* name;
    void (*call)(PositionMechanism&);
  };
  static constexpr std::array<Case, 6> kCases{{
      {"set_goal", [](PositionMechanism& m) { m.set_goal(0.2); }},
      {"set_goal_units", [](PositionMechanism& m) { m.set_goal_units(0.2); }},
      {"hold", [](PositionMechanism& m) { m.hold(); }},
      {"stop", [](PositionMechanism& m) { m.stop(); }},
      {"clear_fault", [](PositionMechanism& m) { m.clear_fault(); }},
      {"update", [](PositionMechanism& m) { m.update(); }},
  }};
  constexpr std::string_view kExpectedName = "PositionMechanism 'arm'";

  // Constructor (before the event loop runs update()).
  {
    struct CtorNode {
      explicit CtorNode(Node& node) : mech{node, "arm"} {
        for (std::size_t i = 0; i < kCases.size(); ++i) {
          try {
            kCases[i].call(mech);
            errors[i] = "accepted";
          } catch (const std::logic_error& e) {
            errors[i] = e.what();
          }
        }
      }
      void update() { mech.update(); }
      PositionMechanism mech;
      std::array<std::string, kCases.size()> errors{};
    };
    auto sim = Sim::FromToml(kRobotToml);
    const auto& node = sim.add<CtorNode>("arm");
    for (std::size_t i = 0; i < kCases.size(); ++i) {
      SCOPED_TRACE(std::string{"constructor: "} + kCases[i].name);
      EXPECT_NE(node.errors[i].find(kExpectedName), std::string::npos)
          << node.errors[i];
    }
  }

  // every() timer callback.
  for (const Case& c : kCases) {
    SCOPED_TRACE(std::string{"every: "} + c.name);
    struct TimerNode {
      explicit TimerNode(Node& node) : mech{node, "arm"} {
        node.every(20ms, [this] { call(mech); });
      }
      void update() { mech.update(); }
      PositionMechanism mech;
      void (*call)(PositionMechanism&) = nullptr;
    };
    auto sim = Sim::FromToml(kRobotToml);
    sim.add<TimerNode>("arm").call = c.call;
    EXPECT_TRUE(ThrowsContaining<std::logic_error>([&] { sim.step(50ms); },
                                                   kExpectedName));
  }

  // Subscription callback (which would act on a goal no Target selected).
  for (const Case& c : kCases) {
    SCOPED_TRACE(std::string{"callback: "} + c.name);
    struct CallbackNode {
      explicit CallbackNode(Node& node)
          : mech{node, "arm"},
            goal{node.subscribe<control::PositionTarget>(
                "/test/goal",
                [this](const control::PositionTarget&) { call(mech); })} {}
      void update() { mech.update(); }
      PositionMechanism mech;
      void (*call)(PositionMechanism&) = nullptr;
      Subscription<control::PositionTarget> goal;
    };
    auto sim = Sim::FromToml(kRobotToml);
    sim.add<CallbackNode>("arm").call = c.call;
    SimHardware hw{sim};
    hw.enable();
    sim.step(10ms);
    sim.publish("/test/goal", control::PositionTarget{0.2, 0.0});
    EXPECT_TRUE(ThrowsContaining<std::logic_error>([&] { sim.step(10ms); },
                                                   kExpectedName));
  }

  // Off the loop thread while update() is running (joined before update()
  // returns so there is no concurrent access to node or mechanism state).
  {
    struct ThreadedNode {
      explicit ThreadedNode(Node& node) : mech{node, "arm"} {}
      void update() {
        if (!ran) {
          ran = true;
          std::thread other{[this] {
            for (std::size_t i = 0; i < kCases.size(); ++i) {
              try {
                kCases[i].call(mech);
                errors[i] = "accepted";
              } catch (const std::logic_error& e) {
                errors[i] = e.what();
              }
            }
          }};
          other.join();
        }
        mech.update();
      }
      PositionMechanism mech;
      bool ran = false;
      std::array<std::string, kCases.size()> errors{};
    };
    auto sim = Sim::FromToml(kRobotToml);
    const auto& node = sim.add<ThreadedNode>("arm");
    sim.step(10ms);
    ASSERT_TRUE(node.ran);
    for (std::size_t i = 0; i < kCases.size(); ++i) {
      SCOPED_TRACE(std::string{"off-thread: "} + kCases[i].name);
      EXPECT_NE(node.errors[i].find(kExpectedName), std::string::npos)
          << node.errors[i];
    }
  }
}

// A request lasts the update() it was made in: made in tick N by an owner
// whose update() then skips the mechanism's update(), it does not drive in
// tick N + 1.
// REQ-SAFE-36
TEST(PositionMechanism, RequestDoesNotCarryIntoTheNextTick) {
  struct SkippingNode {
    explicit SkippingNode(Node& node) : mech{node, "arm"} {
      AllowUntargetedOutputs(node);
    }
    void update() {
      if (!armed) {
        mech.update();
        return;
      }
      if (step == 0) {
        mech.set_goal(0.2);  // tick N: requested, but update() is skipped
      } else {
        mech.update();  // tick N + 1 on: nothing asked this tick
      }
      ever_drove |= mech.driving();
      ++step;
    }
    PositionMechanism mech;
    bool armed = false;
    bool ever_drove = false;
    int step = 0;
  };
  Rig<SkippingNode> arm{"arm"};
  arm.Start();
  arm.node.armed = true;
  for (int i = 0; i < 3; ++i) {
    arm.sim.step(5ms);
    EXPECT_EQ(arm.Applied().mode, Mode::kNeutral) << "tick " << i;
  }
  ASSERT_GE(arm.node.step, 2);
  EXPECT_FALSE(arm.node.ever_drove);
  EXPECT_FALSE(arm.mech().driving());
  EXPECT_EQ(arm.Applied().mode, Mode::kNeutral);
}

// A request lasts one tick even where nothing else gates it: with
// AllowUntargetedOutputs the devices flush does not neutralize a tick with no
// target, so the mechanism alone must stop driving when the owner stops
// asking (both set_goal() and hold()). It then sets no motor output that
// tick, and the tick's request carries the motor neutral.
// REQ-SAFE-01
// REQ-SAFE-36
TEST(PositionMechanism, OneRequestDrivesOneTick) {
  struct OnceNode {
    explicit OnceNode(Node& node) : mech{node, "arm"} {
      AllowUntargetedOutputs(node);
    }
    void update() {
      if (ask) {
        if (hold_mode) {
          mech.hold();
        } else {
          mech.set_goal(0.2);
        }
      }
      mech.update();
      ++ticks;
    }
    PositionMechanism mech;
    bool ask = false;
    bool hold_mode = false;
    int ticks = 0;
  };
  for (const bool hold_mode : {false, true}) {
    SCOPED_TRACE(hold_mode ? "hold" : "set_goal");
    Rig<OnceNode> arm{"arm"};
    arm.SetMotor(0.1);
    arm.Start();
    const int before_ask = arm.node.ticks;
    arm.node.hold_mode = hold_mode;
    arm.node.ask = true;
    arm.sim.step(5ms);
    ASSERT_GT(arm.node.ticks, before_ask);
    ASSERT_TRUE(arm.mech().driving());
    ASSERT_EQ(arm.Applied().mode, Mode::kMotionMagic);
    ASSERT_DOUBLE_EQ(arm.Applied().demand, hold_mode ? 0.1 : 0.2);

    const int before_idle = arm.node.ticks;
    arm.node.ask = false;
    arm.sim.step(5ms);
    ASSERT_GT(arm.node.ticks, before_idle);
    EXPECT_FALSE(arm.mech().driving());
    EXPECT_EQ(arm.mech().phase(), PositionPhase::kReady);
    EXPECT_EQ(arm.Applied().mode, Mode::kNeutral);
    EXPECT_EQ(arm.hw.motor_request("arm", "arm").mode, Mode::kNeutral);
  }
}

// Each bad [m] table throws at construction, naming the key.
// REQ-SAFE-36
TEST(PositionMechanism, BadParameterFailsConstruction) {
  const auto toml = [](const std::string& table,
                       const std::string& motor = "") {
    return MechRobotToml(
        "[subsystems.m.motors.m]\ncan_id = 1\n" + motor +
        "[subsystems.m.digital_inputs.bottom]\ndio = 0\n"
        "[subsystems.m.sensors.cc]\ntype = \"CANcoder\"\ncan_id = 2\n"
        "[subsystems.m.m]\n" +
        table);
  };
  // Valid bases for each homing mode so each invalid row mutates only one key.
  const std::string stall_hdr =
      "tolerance_rot = 0.1\nhoming = \"stall\"\nmin_rot = 0.0\nmax_rot = 1.0\n"
      "homing_stall_rps = 0.1\n";
  const std::string stall =
      stall_hdr +
      "homing_timeout_us = 500000\nhoming_stall_current_a = 20.0\n"
      "homing_min_push_us = 50000\nhoming_min_travel_rot = 0.05\n";
  const std::string ok = stall + "homing_v = -1.0\nhoming_stall_us = 50000\n";
  const std::string absolute =
      "tolerance_rot = 0.1\nhoming = \"absolute\"\nabsolute_sensor = \"cc\"\n"
      "absolute_margin_rot = 0.05\n";
  const std::string limit_down =
      "tolerance_rot = 0.1\nhoming = \"limit_switch\"\n"
      "limit_switch = \"bottom\"\nmin_rot = 0.0\nmax_rot = 1.0\n"
      "homing_v = -1.0\nhoming_timeout_us = 500000\n"
      "homing_stall_rps = 0.1\nhoming_stall_us = 50000\n";
  const std::string limit_up =
      "tolerance_rot = 0.1\nhoming = \"limit_switch\"\n"
      "limit_switch = \"bottom\"\nmin_rot = 0.0\nmax_rot = 1.0\n"
      "homing_v = 1.0\nhome_rot = 1.0\nhoming_timeout_us = 500000\n"
      "homing_stall_rps = 0.1\nhoming_stall_us = 50000\n";
  {
    auto sim = Sim::FromToml(toml(ok));
    EXPECT_NO_THROW(sim.add<PositionNode>("m"));
  }
  const auto expect_refused = [&](const std::string& key,
                                  const std::string& config) {
    SCOPED_TRACE(key + " in:\n" + config);
    auto sim = Sim::FromToml(config);
    EXPECT_TRUE(ThrowsContaining<std::invalid_argument>(
        [&] { sim.add<PositionNode>("m"); }, "m." + key));
  };
  const std::vector<std::pair<std::string, std::string>> bad{
      {"tolerance_rot", "homing = \"absolute\"\nabsolute_sensor = \"cc\"\n"},
      {"tolerance_rot", "tolerance_rot = 0.0\n"},
      {"homing", "tolerance_rot = 0.1\nhoming = \"magic\"\n"},
      // "none" on a rezero-frame motor would never drive.
      {"homing", "tolerance_rot = 0.1\n"},
      {"limit_switch",
       "tolerance_rot = 0.1\nhoming = \"limit_switch\"\nmin_rot = 0.0\n"
       "max_rot = 1.0\nhoming_v = -1.0\n"},
      // Pointing away from home_rot (0, at min_rot).
      {"homing_v", stall + "homing_v = 1.0\nhoming_stall_us = 50000\n"},
      // More than half the motor's max_voltage (12 V by default).
      {"homing_v", stall + "homing_v = -7.0\nhoming_stall_us = 50000\n"},
      {"homing_stall_us", stall + "homing_v = -1.0\n"},
      {"homing_stall_current_a",
       stall_hdr + "homing_timeout_us = 100000\nhoming_v = -1.0\n"
                   "homing_stall_us = 50000\nhoming_min_push_us = 50000\n"},
      {"homing_min_push_us",
       stall_hdr + "homing_timeout_us = 100000\nhoming_v = -1.0\n"
                   "homing_stall_us = 50000\nhoming_stall_current_a = 20.0\n"},
      {"homing_timeout_us",
       stall_hdr +
           "homing_v = -1.0\nhoming_stall_us = 50000\n"
           "homing_stall_current_a = 20.0\nhoming_min_push_us = 50000\n"},
      {"homing_timeout_us",
       stall_hdr +
           "homing_timeout_us = 18446744073709552\nhoming_v = -1.0\n"
           "homing_stall_us = 50000\nhoming_stall_current_a = 20.0\n"
           "homing_min_push_us = 50000\nhoming_min_travel_rot = 0.05\n"},
      {"at_goal_debounce_us", ok + "at_goal_debounce_us = 9223372036854776\n"},
      {"gravity", ok + "gravity = \"down\"\n"},
      // A homed mechanism needs a finite travel.
      {"max_rot",
       "tolerance_rot = 0.1\nhoming = \"stall\"\nmin_rot = 0.0\n"
       "homing_timeout_us = 100000\nhoming_stall_rps = 0.1\n"
       "homing_v = -1.0\nhoming_stall_us = 50000\n"
       "homing_stall_current_a = 20.0\nhoming_min_push_us = 50000\n"},
      {"min_rot", absolute + "max_rot = 0.5\n"},
      // Wrap needs a finite travel, or it winds a turret's cables.
      {"min_rot", "tolerance_rot = 0.1\nwrap_rot = 1.0\n"},
      {"absolute_sensor",
       "tolerance_rot = 0.1\nhoming = \"absolute\"\nmin_rot = 0.0\n"
       "max_rot = 0.5\n"},
      // 0.5 rot of travel, 0.1 rot per sensor rotation: ambiguous at boot.
      {"absolute_offset_rot", absolute + "min_rot = 0.0\nmax_rot = 0.5\n"
                                         "absolute_rot_per_sensor_rot = 0.1\n"},
      // Offset 0, ratio 1: readings in [-0.5, 0.5) map to [-0.5, 0.5), so a
      // travel to 0.8 is not inside it (0.6 would read as -0.4).
      {"absolute_offset_rot", absolute + "min_rot = 0.0\nmax_rot = 0.8\n"},
      // A negative ratio maps the window the other way round: still
      // offset +- 0.5, so a travel reaching -0.5 is outside it.
      {"absolute_offset_rot", absolute +
                                  "min_rot = -0.5\nmax_rot = 0.4\n"
                                  "absolute_rot_per_sensor_rot = -1.0\n"},
      // On the window's edge (offset 0.4 maps (-0.1, 0.9)): a hood resting
      // on its stop just below min_rot would read across the discontinuity.
      {"absolute_offset_rot", absolute + "absolute_offset_rot = 0.4\n"
                                         "min_rot = -0.1\nmax_rot = 0.8\n"},
      {"absolute_margin_rot",
       "tolerance_rot = 0.1\nhoming = \"absolute\"\nabsolute_sensor = \"cc\"\n"
       "min_rot = 0.0\nmax_rot = 0.4\n"},
      // At or above the motor's stator_limit_a (80 A by default): never met.
      {"homing_stall_current_a",
       stall_hdr +
           "homing_timeout_us = 500000\nhoming_v = -1.0\n"
           "homing_stall_us = 50000\nhoming_stall_current_a = 80.0\n"
           "homing_min_push_us = 50000\nhoming_min_travel_rot = 0.05\n"},
      {"homing_min_travel_rot",
       stall_hdr + "homing_timeout_us = 500000\nhoming_v = -1.0\n"
                   "homing_stall_us = 50000\nhoming_stall_current_a = 20.0\n"
                   "homing_min_push_us = 50000\nhoming_min_travel_rot = 1.0\n"},
      // No time left to find the stop before the timeout faults.
      {"homing_timeout_us",
       stall_hdr +
           "homing_timeout_us = 100000\nhoming_v = -1.0\n"
           "homing_stall_us = 50000\nhoming_stall_current_a = 20.0\n"
           "homing_min_push_us = 50000\nhoming_min_travel_rot = 0.05\n"},
      // Large valid durations whose sum would overflow signed 64-bit ns must
      // still fail validation without signed integer overflow UB.
      {"homing_timeout_us", stall_hdr +
                                "homing_timeout_us = 1\nhoming_v = -1.0\n"
                                "homing_stall_us = 5000000000000000\n"
                                "homing_stall_current_a = 20.0\n"
                                "homing_min_push_us = 5000000000000000\n"
                                "homing_min_travel_rot = 0.05\n"},
      // Absolute window endpoints overflowing to +-inf are refused.
      {"absolute_offset_rot", absolute +
                                  "min_rot = 1.2e308\nmax_rot = 1.7e308\n"
                                  "absolute_rot_per_sensor_rot = 1.0e308\n"
                                  "absolute_offset_rot = 1.5e308\n"},
      // home_margin_rot >= travel from home_rot to far limit makes stuck-switch
      // detection unreachable inside [min_rot, max_rot].
      {"home_margin_rot", limit_down + "home_margin_rot = 1.0\n"},
      {"home_margin_rot", limit_down + "home_margin_rot = 1.5\n"},
      {"home_margin_rot", limit_up + "home_margin_rot = 1.0\n"},
      {"home_margin_rot", limit_up + "home_margin_rot = 1.5\n"},
      // The gain slot indexes the motor's three slots.
      {"slot", ok + "slot = -1\n"},
      {"slot", ok + "slot = 3\n"},
      {"control", ok + "control = \"velocity\"\n"},
      {"units_per_rot", ok + "units_per_rot = 0.0\n"},
      {"wrap_rot", ok + "wrap_rot = -1.0\n"},
      {"stall_velocity_rps", ok + "stall_velocity_rps = -0.1\n"},
      {"stall_current_a", ok + "stall_current_a = -1.0\n"},
      // A limit switch with another homing would never be read.
      {"limit_switch", ok + "limit_switch = \"bottom\"\n"},
  };
  for (const auto& [key, table] : bad) expect_refused(key, toml(table));
  // home_margin_rot strictly below travel is accepted in either direction,
  // and a negative ratio with the margin inside its window is accepted.
  for (const std::string& valid : {
           limit_down + "home_margin_rot = 0.9\n",
           limit_up + "home_margin_rot = 0.9\n",
           absolute + "min_rot = -0.4\nmax_rot = 0.4\n"
                      "absolute_rot_per_sensor_rot = -1.0\n",
       }) {
    auto sim = Sim::FromToml(toml(valid));
    EXPECT_NO_THROW(sim.add<PositionNode>("m"));
  }
  // Gravity from one source: the motor's slot g, or gravity_v, not both.
  const std::string slot_g = "slot0 = { g = 0.3 }\n";
  {
    auto sim = Sim::FromToml(toml(ok, slot_g));
    EXPECT_NO_THROW(sim.add<PositionNode>("m"));
  }
  expect_refused("gravity_v", toml(ok + "gravity_v = 0.5\n", slot_g));
}

// The travel widened by absolute_margin_rot must lie strictly inside the one
// sensor rotation (here (-0.5, 0.5)): just inside either end is accepted, the
// boundary itself and beyond it are refused. Binary-exact values (margin
// 0.125, ends 0.375) keep the boundary exact.
// REQ-SAFE-36
TEST(PositionMechanism, AbsoluteMarginBoundaryIsStrict) {
  const auto build = [](double min_rot, double max_rot) {
    auto sim = Sim::FromToml(MechRobotToml(
        "[subsystems.m.motors.m]\ncan_id = 1\n"
        "[subsystems.m.sensors.cc]\ntype = \"CANcoder\"\ncan_id = 2\n"
        "[subsystems.m.m]\ntolerance_rot = 0.1\nhoming = \"absolute\"\n"
        "absolute_sensor = \"cc\"\nabsolute_margin_rot = 0.125\nmin_rot = " +
        std::to_string(min_rot) + "\nmax_rot = " + std::to_string(max_rot) +
        "\n"));
    sim.add<PositionNode>("m");
  };
  EXPECT_NO_THROW(build(-0.25, 0.374));
  EXPECT_NO_THROW(build(-0.374, 0.25));
  for (const auto& bounds :
       {std::pair{-0.25, 0.375}, std::pair{-0.25, 0.376},
        std::pair{-0.375, 0.25}, std::pair{-0.376, 0.25}}) {
    SCOPED_TRACE(std::to_string(bounds.first) + " .. " +
                 std::to_string(bounds.second));
    EXPECT_TRUE(ThrowsContaining<std::invalid_argument>(
        [&] { build(bounds.first, bounds.second); }, "m.absolute_offset_rot"));
  }
}

// REQ-RT-06
TEST(PositionMechanism, UpdateDoesNotAllocate) {
  if (const auto why = testing::AllocationProbe::Unsupported(); !why.empty()) {
    GTEST_SKIP() << why;
  }
  Rig lift{"lift"};
  lift.hw.ideal_motors();
  lift.Start();
  lift.Drive(1.0, 40ms);
  PublishTarget(lift.sim, "lift", "teleop", control::PositionTarget{1.0, 0.0});
  testing::AllocationProbe probe;
  probe.start();
  lift.sim.step(60ms);
  EXPECT_EQ(probe.stop(), 0u) << probe.sites();
  EXPECT_EQ(lift.mech().phase(), PositionPhase::kAtGoal);
}

// Elevator gravity is a constant +gravity_v wherever the carriage is, added
// to the target's own feedforward.
TEST(PositionMechanism, ElevatorGravityIsConstantAndUp) {
  Rig lift{"lift"};
  lift.Start();
  lift.Drive(1.0, 20ms, 0.25);
  EXPECT_DOUBLE_EQ(lift.Applied().feedforward_v, 0.75);
  lift.SetMotor(1.8);
  lift.Drive(1.0, 20ms);
  EXPECT_DOUBLE_EQ(lift.Applied().feedforward_v, 0.5);
}

// Arm gravity follows cos(position - gravity_zero_rot): +gravity_v level on
// one side, 0 straight up, -gravity_v level on the other.
TEST(PositionMechanism, ArmGravityFollowsTheCosine) {
  Rig arm{"arm"};
  arm.Start();
  const auto ff_at = [&](double position_rot) {
    arm.SetMotor(position_rot);
    arm.Drive(position_rot, 20ms);
    EXPECT_EQ(arm.Applied().mode, Mode::kMotionMagic);
    return arm.Applied().feedforward_v;
  };
  EXPECT_NEAR(ff_at(0.0), 1.0, 1e-9);
  EXPECT_NEAR(ff_at(0.125), 0.70710678, 1e-6);
  EXPECT_NEAR(ff_at(0.25), 0.0, 1e-9);
  EXPECT_NEAR(ff_at(0.5), -1.0, 1e-9);
  EXPECT_NEAR(ff_at(-0.25), 0.0, 1e-9);
}

// Mechanisms whose parameters differ from the defaults: an arm level at
// 0.25 rot (gravity_zero_rot) on gain slot 1, and a pivot on plain position
// control in slot 2.
std::string ParamsToml() {
  return MechRobotToml(
      AbsoluteMechSub(
          "tilt", 1, 2,
          "tolerance_rot = 0.01\ngravity = \"arm\"\ngravity_v = 1.0\n"
          "gravity_zero_rot = 0.25\nslot = 1\n") +
      AbsoluteMechSub(
          "pivot", 3, 4,
          "tolerance_rot = 0.01\ncontrol = \"position\"\nslot = 2\n"));
}

// gravity_zero_rot is where the arm is level with gravity_v up: the
// feedforward is gravity_v * cos(2 pi (position - gravity_zero_rot)), so
// with gravity_zero_rot = 0.25 it is +1 at 0.25, 0 at 0.0 and 0.5, and -1 at
// 0.75.
// REQ-DEV-48
TEST(PositionMechanism, ArmGravityCountsFromGravityZero) {
  Rig tilt{"tilt", ParamsToml()};
  tilt.Start();
  const auto ff_at = [&](double position_rot) {
    tilt.SetMotor(position_rot);
    tilt.Drive(position_rot, 20ms);
    EXPECT_EQ(tilt.Applied().mode, Mode::kMotionMagic);
    return tilt.Applied().feedforward_v;
  };
  EXPECT_NEAR(ff_at(0.25), 1.0, 1e-9);
  EXPECT_NEAR(ff_at(0.0), 0.0, 1e-9);
  EXPECT_NEAR(ff_at(0.5), 0.0, 1e-9);
  EXPECT_NEAR(ff_at(0.75), -1.0, 1e-9);
}

// The configured gain slot goes out with every request, for motion magic
// and plain position control alike.
// REQ-DEV-48
TEST(PositionMechanism, RequestsCarryTheConfiguredSlot) {
  Rig tilt{"tilt", ParamsToml()};
  tilt.Start();
  tilt.Drive(0.2, 20ms);
  EXPECT_EQ(tilt.Applied().mode, Mode::kMotionMagic);
  EXPECT_EQ(tilt.Applied().slot, 1);

  Rig pivot{"pivot", ParamsToml()};
  pivot.Start();
  pivot.Drive(0.2, 20ms);
  EXPECT_EQ(pivot.Applied().mode, Mode::kPosition);
  EXPECT_EQ(pivot.Applied().slot, 2);
}

// With wrap_rot a turret goes to the equivalent of the goal nearest where it
// is, inside its limits.
// REQ-SAFE-36
TEST(PositionMechanism, TurretWrapPicksTheNearestEquivalentInRange) {
  Rig turret{"turret"};
  turret.Start();
  const auto demand_for = [&](double position_rot, double goal_rot) {
    SCOPED_TRACE(std::to_string(position_rot) + " -> " +
                 std::to_string(goal_rot));
    turret.SetMotor(position_rot);
    turret.Drive(goal_rot, 20ms);
    EXPECT_NEAR(turret.mech().goal_rot(), turret.Applied().demand, 1e-12);
    return turret.Applied().demand;
  };
  EXPECT_NEAR(demand_for(0.6, -0.3), 0.7, 1e-9);   // across the seam
  EXPECT_NEAR(demand_for(0.6, 0.3), 0.3, 1e-9);    // already nearest
  EXPECT_NEAR(demand_for(0.7, -0.9), 0.1, 1e-9);   // 1.1 is past max_rot
  EXPECT_NEAR(demand_for(-0.6, 0.5), -0.5, 1e-9);  // the other way
}

// When max_rot - min_rot < wrap_rot (a bounded turret with a dead zone), a
// goal with no equivalent inside [min_rot, max_rot] clamps to the stop nearest
// the goal instead of wrapping across the range to the far stop.
// REQ-SAFE-36
TEST(PositionMechanism, TurretWrapClampsUnreachableGoalToNearestStop) {
  Rig sector{"sector"};
  sector.Start();
  const auto demand_for = [&](double position_rot, double goal_rot) {
    SCOPED_TRACE(std::to_string(position_rot) + " -> " +
                 std::to_string(goal_rot));
    sector.SetMotor(position_rot);
    sector.Drive(goal_rot, 20ms);
    EXPECT_NEAR(sector.mech().goal_rot(), sector.Applied().demand, 1e-12);
    return sector.Applied().demand;
  };
  // Dead zone is (0.75, 1.0), midpoint 0.875: -0.01 / 0.99 is 0.01 from min
  // (0.0) and 0.24 from max (0.75); -0.20 / 0.80 is 0.05 from max and 0.20
  // from min.
  EXPECT_NEAR(demand_for(0.1, -0.01), 0.0, 1e-9);
  EXPECT_NEAR(demand_for(0.7, 0.99), 0.0, 1e-9);
  EXPECT_NEAR(demand_for(0.1, -0.20), 0.75, 1e-9);
  EXPECT_NEAR(demand_for(0.7, 0.80), 0.75, 1e-9);
  // Midpoint of the dead zone breaks ties toward the nearer stop.
  EXPECT_NEAR(demand_for(0.1, 0.875), 0.0, 1e-9);
  EXPECT_NEAR(demand_for(0.7, 0.875), 0.75, 1e-9);
  // Equivalents inside [min_rot, max_rot] and far-out positions still wrap.
  EXPECT_NEAR(demand_for(0.1, 1.5), 0.5, 1e-9);
  EXPECT_NEAR(demand_for(-2.0, -0.01), 0.0, 1e-9);
  EXPECT_NEAR(demand_for(3.0, -0.01), 0.0, 1e-9);
}

// at_goal needs at_goal_debounce_us of continuous tolerance, and leaves at
// once.
// REQ-DEV-48
TEST(PositionMechanism, AtGoalDebounceEdges) {
  Rig lift{"lift"};
  lift.Start();
  lift.Drive(1.0, 20ms);
  EXPECT_EQ(lift.mech().phase(), PositionPhase::kMoving);
  lift.SetMotor(1.02);  // inside tolerance_rot
  lift.Drive(1.0, 20ms);
  EXPECT_FALSE(lift.mech().state().at_goal());
  lift.Drive(1.0, 30ms);
  EXPECT_TRUE(lift.mech().state().at_goal());
  lift.SetMotor(1.2);
  lift.Drive(1.0, 10ms);
  EXPECT_EQ(lift.mech().phase(), PositionPhase::kMoving);
}

// at_goal_debounce_us (30 ms) counts only time the node observed: each tick
// adds the time since the last, at most two periods (10 ms). The lift starts
// in tolerance (1.04, rising at 2 rot/s; ticks 5 ms apart from its goal's
// first tick count 0, 5, 10, 15 ms), then the node pauses. Unseen, it
// overshoots to 1.2 and falls back through tolerance (1.03, falling). A
// 10 ms pause (two periods) counts 10 ms: 25 ms on the tick back, at goal
// on the next (30 ms). One tick more (15 ms) and a 100 ms stall, which the
// bridge ended in neutral, count 10 ms too: at goal on the second tick
// back, not on one sample after the stall. A node ticking persistently
// every 15 ms counts 0, 10, 20, 30 ms: at goal on its fourth tick in
// tolerance, 45 ms after the first.
// REQ-SAFE-36
// REQ-DEV-48
TEST(PositionMechanism, AtGoalDebounceCountsOnlyObservedTime) {
  struct Row {
    std::chrono::milliseconds pause;
    bool bridge_neutralizes;
  };
  for (const Row& row :
       {Row{10ms, false}, Row{15ms, false}, Row{100ms, true}}) {
    SCOPED_TRACE(::testing::Message()
                 << "pause " << row.pause.count() << " ms");
    Rig lift{"lift"};
    lift.SetMotor(1.04, 2.0);  // in tolerance, overshooting
    lift.Start();
    lift.Drive(1.0, 20ms);
    ASSERT_EQ(lift.mech().phase(), PositionPhase::kMoving);
    const bool neutral = PauseNode(lift, row.pause, 1.0, [&](auto t) {
      if (t == 0ms) lift.SetMotor(1.2, 2.0);  // out of tolerance, unseen
      if (t + 10ms == row.pause) lift.SetMotor(1.03, -2.0);  // falling back
    });
    EXPECT_EQ(neutral, row.bridge_neutralizes);
    ASSERT_DOUBLE_EQ(lift.mech().position_rot(), 1.03);
    EXPECT_FALSE(lift.mech().at_goal()) << "at goal on the first tick back";
    lift.Drive(1.0, 5ms);
    EXPECT_TRUE(lift.mech().at_goal()) << "the second tick back";
  }
  {
    SCOPED_TRACE("ticks persistently 15 ms apart");
    Rig lift{"lift"};
    lift.SetMotor(1.04);
    lift.Start();
    lift.Drive(1.0, 5ms);  // the first tick in tolerance
    int ticks = 1;
    while (!lift.mech().at_goal() && ticks < 10) {
      EXPECT_FALSE(PauseNode(lift, 15ms, 1.0, [](auto) {}));
      ++ticks;
    }
    EXPECT_EQ(ticks, 4) << "ticks in tolerance until at goal";
  }
}

// at_goal's tolerance includes its bound: a lift exactly tolerance_rot (0.05)
// from its goal of 0 is at goal after the debounce, on either side, and one
// representable position further is not.
// REQ-DEV-48
TEST(PositionMechanism, AtGoalToleranceIncludesItsBound) {
  const double past = std::nextafter(0.05, 1.0);
  for (const double position_rot : {0.05, -0.05, past, -past}) {
    SCOPED_TRACE(position_rot);
    Rig lift{"lift"};
    lift.SetMotor(position_rot);
    lift.Start();
    lift.Drive(0.0, 50ms);  // past at_goal_debounce_us (30 ms)
    ASSERT_EQ(lift.mech().position_rot(), position_rot);
    EXPECT_EQ(lift.mech().at_goal(), std::abs(position_rot) <= 0.05);
    EXPECT_EQ(lift.mech().fault(), PositionFault::kNone);
  }
}

// PositionMechanism::at_goal() requires Motor::position_age() plus
// HardwareLink::age() to be at most ReadinessAgeBound (four status periods,
// 20 ms at 200 Hz) at that tick: a frozen CAN sample or link gap past the
// bound drops at_goal() and restarts at_goal_debounce_us while the motor
// keeps driving, and an unknown age reads not ready. Scales with [robot]
// status_hz.
// REQ-DEV-22
TEST(PositionMechanism, AtGoalDropsWhenPositionAgePlusLinkAgeExceedsBound) {
  struct Row {
    int lost_states;
    std::uint32_t position_age_us;
    bool at_goal;
    bool driving;
  };
  for (const Row& row : {
           Row{0, 15'000, true, true},   // 5 ms link + 15 ms sample = 20 ms
           Row{0, 15'001, false, true},  // 5 ms link + 15.001 ms sample
           Row{2, 5'000, true, true},    // 15 ms link + 5 ms sample = 20 ms
           Row{2, 5'001, false, true},   // 15 ms link + 5.001 ms sample
           Row{3, 0, true, true},        // 20 ms link + 0 ms sample = 20 ms
           Row{4, 0, false, true},       // 25 ms link + 0 ms sample
           Row{0, UINT32_MAX, false, false},
       }) {
    SCOPED_TRACE(::testing::Message() << "lost=" << row.lost_states
                                      << " age=" << row.position_age_us);
    Rig lift{"lift"};  // at_goal_debounce_us = 30 ms, status_hz = 200
    lift.SetMotor(1.0);
    lift.Start();
    lift.Drive(1.0, 50ms);
    ASSERT_TRUE(lift.mech().at_goal());

    lift.hw.set_motor("lift", "lift", 1.0, 0.0, row.position_age_us, 0);
    lift.Drive(1.0, 5ms);
    if (row.lost_states > 0) {
      lift.hw.lose_states(row.lost_states);
      lift.Drive(1.0, 5ms * row.lost_states);
    }
    lift.Drive(1.0, 5ms);
    EXPECT_EQ(lift.mech().at_goal(), row.at_goal);
    EXPECT_EQ(lift.mech().driving(), row.driving);
    if (row.driving) {
      EXPECT_EQ(lift.Applied().mode, Mode::kMotionMagic);
      EXPECT_DOUBLE_EQ(lift.Applied().demand, 1.0);
    }
    if (!row.at_goal && row.driving) {
      // Fresh sample again: at_goal_debounce_us (30 ms) must restart (still
      // false after 25 ms, true once 30 ms of fresh ticks have elapsed).
      lift.SetMotor(1.0);
      lift.Drive(1.0, 25ms);
      EXPECT_FALSE(lift.mech().at_goal()) << "debounce did not restart";
      lift.Drive(1.0, 15ms);
      EXPECT_TRUE(lift.mech().at_goal());
    }
  }

  // Scales with [robot] status_hz = 100 (ReadinessAgeBound = 40 ms): with
  // link_age = 5 ms, position_age = 35'000 us holds at_goal and 35'001 drops.
  std::string slow_toml = kRobotToml;
  const std::string anchor = "command_timeout_us = 100000";
  slow_toml.replace(slow_toml.find(anchor), anchor.size(),
                    anchor + "\nstatus_hz = 100.0");
  for (const auto& [age_us, expected] :
       {std::pair{35'000u, true}, std::pair{35'001u, false}}) {
    SCOPED_TRACE(age_us);
    Rig lift{"lift", slow_toml};
    lift.SetMotor(1.0);
    lift.Start();
    lift.Drive(1.0, 50ms);
    ASSERT_TRUE(lift.mech().at_goal());
    lift.hw.set_motor("lift", "lift", 1.0, 0.0, age_us, 0);
    lift.Drive(1.0, 10ms);
    EXPECT_EQ(lift.mech().at_goal(), expected);
    EXPECT_TRUE(lift.mech().driving());
  }
}

// A goal more than tolerance_rot from the goal that started the current move
// is a new move: the move timer (move_timeout_us, 1 s) and the at-goal
// debounce (at_goal_debounce_us, 30 ms) start over. A goal that moves within
// tolerance_rot of it (a turret tracking a target) is the same move, and
// restarts neither. Ticks count from the first tick of each goal sequence, 5
// ms apart, the lift's feedback constant throughout:
//   - in tolerance at 1.04 of goals alternating 1.0 and 1.03: at goal on
//     tick 6 (30 ms);
//   - goal 1.0 for ticks 0 to 3, then 1.08 (0.08 from 1.0, the lift still in
//     tolerance): at goal on tick 4 + 6 = 10, not 6;
//   - short of goals alternating 1.5 and 1.53, moving (no stall): kMoveTimeout
//     on tick 200 (1 s);
//   - 180 ticks (900 ms) toward 1.5, then 2.5: kMoveTimeout on tick 180 + 200,
//     not 200.
// REQ-SAFE-36
TEST(PositionMechanism, AGoalBeyondToleranceStartsANewMove) {
  // The first tick, counted from 0, on which `done` holds, driving goal(i) on
  // tick i; -1 if not within `ticks`.
  const auto first_tick = [](Rig<>& lift, auto goal, auto done, int ticks) {
    for (int i = 0; i < ticks; ++i) {
      PublishTarget(lift.sim, "lift", "teleop",
                    control::PositionTarget{goal(i), 0.0});
      lift.sim.step(5ms);
      if (done()) return i;
    }
    return -1;
  };
  {
    SCOPED_TRACE("a goal moving within tolerance");
    Rig lift{"lift"};
    lift.SetMotor(1.04);
    lift.Start();
    EXPECT_EQ(first_tick(
                  lift, [](int i) { return i % 2 == 0 ? 1.0 : 1.03; },
                  [&] { return lift.mech().at_goal(); }, 40),
              6);
  }
  {
    SCOPED_TRACE("a goal beyond tolerance mid-debounce");
    Rig lift{"lift"};
    lift.SetMotor(1.04);
    lift.Start();
    EXPECT_EQ(first_tick(
                  lift, [](int i) { return i < 4 ? 1.0 : 1.08; },
                  [&] { return lift.mech().at_goal(); }, 40),
              10);
  }
  {
    SCOPED_TRACE("a timed-out goal moving within tolerance");
    Rig lift{"lift"};
    lift.SetMotor(0.2, 1.0);
    lift.Start();
    EXPECT_EQ(
        first_tick(
            lift, [](int i) { return i % 2 == 0 ? 1.5 : 1.53; },
            [&] { return lift.mech().fault() != PositionFault::kNone; }, 400),
        200);
    EXPECT_EQ(lift.mech().fault(), PositionFault::kMoveTimeout);
  }
  {
    SCOPED_TRACE("a new goal after 900 ms of the last");
    Rig lift{"lift"};
    lift.SetMotor(0.2, 1.0);
    lift.Start();
    EXPECT_EQ(
        first_tick(
            lift, [](int i) { return i < 180 ? 1.5 : 2.5; },
            [&] { return lift.mech().fault() != PositionFault::kNone; }, 600),
        380);
    EXPECT_EQ(lift.mech().fault(), PositionFault::kMoveTimeout);
  }
}

// Huge finite goals with wrap_rot < 1 must not overflow wrap() into NaN/Inf.
// REQ-SAFE-36
TEST(PositionMechanism, WrapHandlesHugeFiniteGoalWithoutOverflow) {
  Rig turret{"turret",
             MechRobotToml(AbsoluteMechSub(
                 "turret", 1, 2,
                 "tolerance_rot = 0.005\nwrap_rot = 0.1\nmin_rot = -0.075\n"
                 "max_rot = 0.075\n"))};
  turret.SetMotor(0.0);
  turret.Start();
  for (const double huge_goal : {1e308, -1e308}) {
    SCOPED_TRACE(huge_goal);
    turret.Drive(huge_goal, 20ms);
    EXPECT_TRUE(turret.mech().driving());
    EXPECT_TRUE(std::isfinite(turret.mech().goal_rot()));
    EXPECT_GE(turret.mech().goal_rot(), -0.075);
    EXPECT_LE(turret.mech().goal_rot(), 0.075);
    EXPECT_EQ(turret.Applied().mode, Mode::kMotionMagic);
    EXPECT_DOUBLE_EQ(turret.Applied().demand, turret.mech().goal_rot());
  }
}

// Huge finite positions stay finite in arm gravity feedforward (without
// overflowing 2*pi*(pos - zero) to cos(inf) = NaN) and in wrap() dead-zone
// clamping on extreme finite travels.
// REQ-SAFE-36
TEST(PositionMechanism, ArmGravityAndWrapDeadZoneHandleExtremeFinitePositions) {
  {
    SCOPED_TRACE("arm gravity reduces turns before multiplying by 2*pi");
    Rig arm{"arm"};
    arm.SetMotor(1e308);
    arm.Start();
    arm.Drive(0.25, 20ms);
    EXPECT_TRUE(arm.mech().driving());
    EXPECT_EQ(arm.Applied().mode, Mode::kMotionMagic);
    EXPECT_TRUE(std::isfinite(arm.mech().gravity_v()));
    EXPECT_LE(std::abs(arm.mech().gravity_v()), 1.0 + 1e-12);
  }
  {
    SCOPED_TRACE("wrap dead zone picks the nearer stop without overflow");
    Rig sector{"sector", MechRobotToml(AbsoluteMechSub(
                             "sector", 1, 2,
                             "tolerance_rot = 0.01\nwrap_rot = 1.0e308\n"
                             "min_rot = 1.2e308\nmax_rot = 1.6e308\n"))};
    sector.SetMotor(1.2e308);
    sector.Start();
    sector.Drive(1.0e308, 20ms);
    EXPECT_TRUE(sector.mech().driving());
    EXPECT_DOUBLE_EQ(sector.mech().goal_rot(), 1.2e308);
  }
}

// Drives the arm to a goal written with units, chosen by the test.
struct UnitGoalNode {
  explicit UnitGoalNode(Node& node) : mech{node, node.name()}, target{node} {}
  void update() {
    using namespace talos::units::literals;
    if (target.get() == nullptr) {
      mech.stop();
    } else if (use_travel) {
      mech.set_goal(25_cm);
    } else {
      mech.set_goal(45_deg, 500_mV);
    }
    mech.update();
  }
  PositionMechanism mech;
  Target<control::PositionTarget> target;
  bool use_travel = false;
};

// Goals and readings with units match the plain mechanism rotations, a
// distance through travel_per_rot_m. REQ-DEV-61
TEST(PositionMechanism, TakesGoalsWithUnits) {
  const auto toml = [](std::string_view params) {
    return MechRobotToml(AbsoluteMechSub(
        "arm", 1, 2, "tolerance_rot = 0.01\n" + std::string{params}));
  };
  Rig<UnitGoalNode> arm{"arm", toml("travel_per_rot_m = 0.1\n")};
  arm.hw.ideal_motors();
  arm.Start();
  arm.Drive(0.0, 20ms);
  EXPECT_NEAR(arm.Applied().demand, 0.125, 1e-12);
  EXPECT_NEAR(arm.Applied().feedforward_v, 0.5, 1e-12);
  EXPECT_NEAR(units::degree_t{arm.mech().position()}.value(), 45.0, 1e-9);
  arm.node.use_travel = true;
  arm.Drive(0.0, 20ms);
  EXPECT_NEAR(arm.Applied().demand, 2.5, 1e-12);
  EXPECT_NEAR(arm.mech().travel().value(), 0.25, 1e-12);

  Rig<UnitGoalNode> unset{"arm", toml("")};
  EXPECT_THROW(static_cast<void>(unset.mech().travel()), std::logic_error);
  EXPECT_THROW((Rig<UnitGoalNode>{"arm", toml("travel_per_rot_m = 0.0\n")}),
               std::invalid_argument);
}

// A node that never calls a mechanism's update() is told so; one that called
// it once may skip ticks. REQ-SAFE-36
TEST(ForgottenUpdate, IsReportedOnlyWhenUpdateNeverRan) {
  ForgottenUpdateCheck never;
  never.requested(1, "PositionMechanism 'arm'");
  never.requested(1, "PositionMechanism 'arm'");  // the same tick, once
  never.requested(2, "PositionMechanism 'arm'");
  try {
    never.requested(3, "PositionMechanism 'arm'");
    ADD_FAILURE() << "a mechanism whose update() never ran was not reported";
  } catch (const std::logic_error& e) {
    EXPECT_NE(std::string{e.what()}.find("PositionMechanism 'arm'"),
              std::string::npos);
    EXPECT_NE(std::string{e.what()}.find("update()"), std::string::npos);
  }
  ForgottenUpdateCheck skips;
  skips.updated();
  for (std::uint64_t tick = 1; tick <= 100; ++tick) {
    EXPECT_NO_THROW(skips.requested(tick, "arm"));
  }
}

}  // namespace
}  // namespace talos::mechanisms
