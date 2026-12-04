// PositionMechanism on a simulated robot (component tier): a node drives it
// from its teleop lane, as a robot node does, with SimHardware as the bridge.
//
// Node test matrix (docs/TESTING.md §7) for the library: 1, 2, 3, 7, 8, 9 and
// 12 below. n/a 4, 5, 6: released, never-sent and Driver-Station-lost lanes
// reach the library exactly as a stale one does, as stop() (no set_goal()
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

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include "control/control_generated.h"
#include "talOS/devices/devices.h"
#include "talOS/devices/testing.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/hardware/messages.h"
#include "talOS/hardware/sim_physics.h"
#include "talOS/node/allocation_probe.h"
#include "talOS/node/testing.h"

namespace talos::mechanisms {
namespace {

using namespace std::chrono_literals;
using hardware::Mode;
using testing::DsPacket;
using testing::PublishTarget;
using testing::Sim;
using testing::SimHardware;
namespace ds = driver_station;

// Each subsystem's mechanism is named like the subsystem: [motors.<name>]
// and the [<name>] parameter table. arm, turret and lift command a remote
// CANcoder's absolute frame (homing = "none"); hood, wrist and top home a
// rezero frame. Device names resolve across the whole config, and a remote
// sensor must be its own subsystem's, so each CANcoder has its own name.
constexpr const char* kRobotToml = R"(
[robot]
period_us = 5000
command_timeout_us = 100000

[subsystems.arm.motors.arm]
can_id = 1
feedback = "RemoteCANcoder"
feedback_sensor = "arm_cc"
position_frame = "absolute"
[subsystems.arm.sensors.arm_cc]
type = "CANcoder"
can_id = 2
[subsystems.arm.arm]
tolerance_rot = 0.01
gravity = "arm"
gravity_v = 1.0

[subsystems.turret.motors.turret]
can_id = 3
feedback = "RemoteCANcoder"
feedback_sensor = "turret_cc"
position_frame = "absolute"
[subsystems.turret.sensors.turret_cc]
type = "CANcoder"
can_id = 4
[subsystems.turret.turret]
tolerance_rot = 0.01
wrap_rot = 1.0
min_rot = -0.75
max_rot = 0.75

[subsystems.lift.motors.lift]
can_id = 5
feedback = "RemoteCANcoder"
feedback_sensor = "lift_cc"
position_frame = "absolute"
[subsystems.lift.sensors.lift_cc]
type = "CANcoder"
can_id = 6
[subsystems.lift.lift]
tolerance_rot = 0.05
at_goal_debounce_us = 30000
gravity_v = 0.5
stall_time_us = 200000
stall_velocity_rps = 0.05
move_timeout_us = 1000000

[subsystems.hood.motors.hood]
can_id = 7
[subsystems.hood.hood]
tolerance_rot = 0.01
control = "position"
min_rot = 0.0
max_rot = 1.0
homing = "stall"
homing_v = -1.0
homing_timeout_us = 500000
homing_stall_rps = 0.05
homing_stall_us = 50000
homing_stall_current_a = 20.0
homing_min_push_us = 200000
homing_min_travel_rot = 0.05

[subsystems.wrist.motors.wrist]
can_id = 8
[subsystems.wrist.sensors.angle]
type = "CANcoder"
can_id = 9
[subsystems.wrist.wrist]
tolerance_rot = 0.01
min_rot = 0.0
max_rot = 0.5
homing = "absolute"
absolute_sensor = "angle"
absolute_offset_rot = 0.25
absolute_margin_rot = 0.05

[subsystems.top.motors.top]
can_id = 10
[subsystems.top.digital_inputs.top_switch]
dio = 0
[subsystems.top.top]
tolerance_rot = 0.01
min_rot = 0.0
max_rot = 2.0
homing = "limit_switch"
limit_switch = "top_switch"
limit_switch_closed_reads = true
homing_v = 1.0
home_rot = 2.0
home_samples = 2
home_margin_rot = 0.2
homing_timeout_us = 500000
homing_stall_rps = 0.05
homing_stall_us = 200000

[subsystems.carriage.motors.carriage]
can_id = 11
[subsystems.carriage.digital_inputs.carriage_home]
dio = 1
[subsystems.carriage.carriage]
tolerance_rot = 0.01
min_rot = 0.0
max_rot = 2.0
homing = "limit_switch"
limit_switch = "carriage_home"
homing_v = -1.0
home_samples = 2
home_margin_rot = 0.2
homing_timeout_us = 500000
homing_stall_rps = 0.05
homing_stall_us = 200000

[subsystems.sector.motors.sector]
can_id = 12
feedback = "RemoteCANcoder"
feedback_sensor = "sector_cc"
position_frame = "absolute"
[subsystems.sector.sensors.sector_cc]
type = "CANcoder"
can_id = 13
[subsystems.sector.sector]
tolerance_rot = 0.01
wrap_rot = 1.0
min_rot = 0.0
max_rot = 0.75
)";

// A robot node around one PositionMechanism: its goal is the teleop lane's,
// and with no live target it stops. With `hold_mode` a live target means
// "hold where you are".
struct PositionNode {
  explicit PositionNode(Node& node) : mech{node, node.name()}, target{node} {}
  void update() {
    if (const control::PositionTarget* t = target.get()) {
      if (hold_mode) {
        mech.hold(t->feedforward_v());
      } else {
        mech.set_goal(t->position_rot(), t->feedforward_v());
      }
    } else {
      mech.stop();
    }
    mech.update();
  }
  PositionMechanism mech;
  Target<control::PositionTarget> target;
  bool hold_mode = false;
};

// One subsystem of kRobotToml on an enabled robot. Set feedback, then
// Start() puts the Driver Station in enabled teleop.
template <class N = PositionNode>
struct Rig {
  explicit Rig(std::string_view subsystem,
               std::string_view robot_toml = kRobotToml)
      : sim{Sim::FromToml(robot_toml)},
        node{sim.add<N>(subsystem)},
        hw{sim},
        name{subsystem} {
    hw.enable();
  }
  void Start() {
    hw.set_driver_station(DsPacket(ds::kEnabled | ds::kTeleop));
    sim.step(10ms);
  }
  // The teleop lane, republished every 5 ms (one tick) for `duration`.
  void Drive(double position_rot, std::chrono::milliseconds duration,
             double feedforward_v = 0) {
    for (auto t = 0ms; t < duration; t += 5ms) {
      PublishTarget(sim, name, "teleop",
                    control::PositionTarget{position_rot, feedforward_v});
      sim.step(5ms);
    }
  }
  void SetMotor(double position_rot, double velocity_rps = 0,
                double stator_current_a = 0) {
    hw.set_motor(name, name, position_rot, velocity_rps, 0, 0, 0, 0,
                 stator_current_a);
  }
  hardware::MotorRequest Applied() const {
    return hw.applied_motor(name, name);
  }
  // Neutral as applied, and the state says it drives nothing.
  void ExpectNeutral() const {
    EXPECT_EQ(Applied().mode, Mode::kNeutral) << name;
    const control::PositionState state = node.mech.state();
    EXPECT_FALSE(state.enabled()) << name;
    EXPECT_FALSE(state.at_goal()) << name;
    EXPECT_DOUBLE_EQ(state.goal_rot(), 0.0) << name;
  }
  void ExpectHoming(double homing_v) const {
    EXPECT_EQ(node.mech.phase(), PositionPhase::kHoming) << name;
    EXPECT_EQ(Applied().mode, Mode::kVoltage) << name;
    EXPECT_DOUBLE_EQ(Applied().demand, homing_v) << name;
    EXPECT_FALSE(node.mech.homed()) << name;
  }
  PositionMechanism& mech() { return node.mech; }

  Sim sim;
  N& node;
  SimHardware hw;
  std::string name;
};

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
    try {
      sim.step(50ms);
      ADD_FAILURE() << c.name << " from every() was accepted";
    } catch (const std::logic_error& e) {
      EXPECT_NE(std::string{e.what()}.find(kExpectedName), std::string::npos)
          << e.what();
    }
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
    try {
      sim.step(10ms);
      ADD_FAILURE() << c.name << " from a callback was accepted";
    } catch (const std::logic_error& e) {
      EXPECT_NE(std::string{e.what()}.find(kExpectedName), std::string::npos)
          << e.what();
    }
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
  const auto toml =
      [](const std::string& table, const std::string& motor = "") {
        return std::string{R"(
[robot]
period_us = 5000
command_timeout_us = 100000
[subsystems.m.motors.m]
can_id = 1
)"} + motor + R"(
[subsystems.m.digital_inputs.bottom]
dio = 0
[subsystems.m.sensors.cc]
type = "CANcoder"
can_id = 2
[subsystems.m.m]
)" + table;
      };
  // A valid stall-homed mechanism, less homing_v and homing_stall_us.
  const std::string stall =
      "tolerance_rot = 0.1\nhoming = \"stall\"\nmin_rot = 0.0\n"
      "max_rot = 1.0\nhoming_timeout_us = 500000\nhoming_stall_rps = 0.1\n"
      "homing_stall_current_a = 20.0\nhoming_min_push_us = 50000\n"
      "homing_min_travel_rot = 0.05\n";
  const std::string ok = stall + "homing_v = -1.0\nhoming_stall_us = 50000\n";
  const std::string absolute =
      "tolerance_rot = 0.1\nhoming = \"absolute\"\nabsolute_sensor = \"cc\"\n"
      "absolute_margin_rot = 0.05\n";
  {
    auto sim = Sim::FromToml(toml(ok));
    EXPECT_NO_THROW(sim.add<PositionNode>("m"));
  }
  const auto expect_refused = [&](const std::string& key,
                                  const std::string& config) {
    SCOPED_TRACE(key + " in:\n" + config);
    auto sim = Sim::FromToml(config);
    try {
      sim.add<PositionNode>("m");
      ADD_FAILURE() << "constructed";
    } catch (const std::invalid_argument& e) {
      EXPECT_NE(std::string{e.what()}.find("m." + key), std::string::npos)
          << e.what();
    }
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
       "tolerance_rot = 0.1\nhoming = \"stall\"\nmin_rot = 0.0\n"
       "max_rot = 1.0\nhoming_timeout_us = 100000\nhoming_stall_rps = 0.1\n"
       "homing_v = -1.0\nhoming_stall_us = 50000\n"
       "homing_min_push_us = 50000\n"},
      {"homing_min_push_us",
       "tolerance_rot = 0.1\nhoming = \"stall\"\nmin_rot = 0.0\n"
       "max_rot = 1.0\nhoming_timeout_us = 100000\nhoming_stall_rps = 0.1\n"
       "homing_v = -1.0\nhoming_stall_us = 50000\n"
       "homing_stall_current_a = 20.0\n"},
      {"homing_timeout_us",
       "tolerance_rot = 0.1\nhoming = \"stall\"\nmin_rot = 0.0\n"
       "max_rot = 1.0\nhoming_stall_rps = 0.1\nhoming_v = -1.0\n"
       "homing_stall_us = 50000\nhoming_stall_current_a = 20.0\n"
       "homing_min_push_us = 50000\n"},
      {"homing_timeout_us",
       "tolerance_rot = 0.1\nhoming = \"stall\"\nmin_rot = 0.0\n"
       "max_rot = 1.0\nhoming_timeout_us = 18446744073709552\n"
       "homing_stall_rps = 0.1\nhoming_v = -1.0\n"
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
       "tolerance_rot = 0.1\nhoming = \"stall\"\nmin_rot = 0.0\n"
       "max_rot = 1.0\nhoming_timeout_us = 500000\nhoming_stall_rps = 0.1\n"
       "homing_v = -1.0\nhoming_stall_us = 50000\n"
       "homing_stall_current_a = 80.0\nhoming_min_push_us = 50000\n"
       "homing_min_travel_rot = 0.05\n"},
      {"homing_min_travel_rot",
       "tolerance_rot = 0.1\nhoming = \"stall\"\nmin_rot = 0.0\n"
       "max_rot = 1.0\nhoming_timeout_us = 500000\nhoming_stall_rps = 0.1\n"
       "homing_v = -1.0\nhoming_stall_us = 50000\n"
       "homing_stall_current_a = 20.0\nhoming_min_push_us = 50000\n"
       "homing_min_travel_rot = 1.0\n"},
      // No time left to find the stop before the timeout faults.
      {"homing_timeout_us",
       "tolerance_rot = 0.1\nhoming = \"stall\"\nmin_rot = 0.0\n"
       "max_rot = 1.0\nhoming_timeout_us = 100000\nhoming_stall_rps = 0.1\n"
       "homing_v = -1.0\nhoming_stall_us = 50000\n"
       "homing_stall_current_a = 20.0\nhoming_min_push_us = 50000\n"
       "homing_min_travel_rot = 0.05\n"},
      // Large valid durations whose sum would overflow signed 64-bit ns must
      // still fail validation without signed integer overflow UB.
      {"homing_timeout_us",
       "tolerance_rot = 0.1\nhoming = \"stall\"\nmin_rot = 0.0\n"
       "max_rot = 1.0\nhoming_timeout_us = 1\nhoming_stall_rps = 0.1\n"
       "homing_v = -1.0\nhoming_stall_us = 5000000000000000\n"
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
      {"home_margin_rot",
       "tolerance_rot = 0.1\nhoming = \"limit_switch\"\n"
       "limit_switch = \"bottom\"\nmin_rot = 0.0\nmax_rot = 1.0\n"
       "homing_v = -1.0\nhoming_timeout_us = 500000\n"
       "homing_stall_rps = 0.1\nhoming_stall_us = 50000\n"
       "home_margin_rot = 1.0\n"},
      {"home_margin_rot",
       "tolerance_rot = 0.1\nhoming = \"limit_switch\"\n"
       "limit_switch = \"bottom\"\nmin_rot = 0.0\nmax_rot = 1.0\n"
       "homing_v = -1.0\nhoming_timeout_us = 500000\n"
       "homing_stall_rps = 0.1\nhoming_stall_us = 50000\n"
       "home_margin_rot = 1.5\n"},
      {"home_margin_rot",
       "tolerance_rot = 0.1\nhoming = \"limit_switch\"\n"
       "limit_switch = \"bottom\"\nmin_rot = 0.0\nmax_rot = 1.0\n"
       "homing_v = 1.0\nhome_rot = 1.0\nhoming_timeout_us = 500000\n"
       "homing_stall_rps = 0.1\nhoming_stall_us = 50000\n"
       "home_margin_rot = 1.0\n"},
      {"home_margin_rot",
       "tolerance_rot = 0.1\nhoming = \"limit_switch\"\n"
       "limit_switch = \"bottom\"\nmin_rot = 0.0\nmax_rot = 1.0\n"
       "homing_v = 1.0\nhome_rot = 1.0\nhoming_timeout_us = 500000\n"
       "homing_stall_rps = 0.1\nhoming_stall_us = 50000\n"
       "home_margin_rot = 1.5\n"},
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
  {  // home_margin_rot strictly below travel is accepted in either direction
    auto sim = Sim::FromToml(
        toml("tolerance_rot = 0.1\nhoming = \"limit_switch\"\n"
             "limit_switch = \"bottom\"\nmin_rot = 0.0\nmax_rot = 1.0\n"
             "homing_v = -1.0\nhoming_timeout_us = 500000\n"
             "homing_stall_rps = 0.1\nhoming_stall_us = 50000\n"
             "home_margin_rot = 0.9\n"));
    EXPECT_NO_THROW(sim.add<PositionNode>("m"));
  }
  {
    auto sim = Sim::FromToml(
        toml("tolerance_rot = 0.1\nhoming = \"limit_switch\"\n"
             "limit_switch = \"bottom\"\nmin_rot = 0.0\nmax_rot = 1.0\n"
             "homing_v = 1.0\nhome_rot = 1.0\nhoming_timeout_us = 500000\n"
             "homing_stall_rps = 0.1\nhoming_stall_us = 50000\n"
             "home_margin_rot = 0.9\n"));
    EXPECT_NO_THROW(sim.add<PositionNode>("m"));
  }
  {  // a negative ratio with the margin inside its window is accepted
    auto sim = Sim::FromToml(toml(absolute + "min_rot = -0.4\nmax_rot = 0.4\n"
                                             "absolute_rot_per_sensor_rot = "
                                             "-1.0\n"));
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
    auto sim = Sim::FromToml(std::string{R"(
[robot]
period_us = 5000
command_timeout_us = 100000
[subsystems.m.motors.m]
can_id = 1
[subsystems.m.sensors.cc]
type = "CANcoder"
can_id = 2
[subsystems.m.m]
tolerance_rot = 0.1
homing = "absolute"
absolute_sensor = "cc"
absolute_margin_rot = 0.125
)"} + "min_rot = " + std::to_string(min_rot) +
                             "\nmax_rot = " + std::to_string(max_rot) + "\n");
    sim.add<PositionNode>("m");
  };
  EXPECT_NO_THROW(build(-0.25, 0.374));
  EXPECT_NO_THROW(build(-0.374, 0.25));
  for (const auto& [min_rot, max_rot] :
       {std::pair{-0.25, 0.375}, std::pair{-0.25, 0.376},
        std::pair{-0.375, 0.25}, std::pair{-0.376, 0.25}}) {
    SCOPED_TRACE(std::to_string(min_rot) + " .. " + std::to_string(max_rot));
    try {
      build(min_rot, max_rot);
      ADD_FAILURE() << "constructed";
    } catch (const std::invalid_argument& e) {
      EXPECT_NE(std::string{e.what()}.find("m.absolute_offset_rot"),
                std::string::npos)
          << e.what();
    }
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

// Stall homing: the hood moves down under homing_v, reaches its stop and
// stays still under load for homing_stall_us; that position becomes home
// (home_rot 0), and control = "position" then uses the position loop.
// REQ-SAFE-36
TEST(PositionMechanism, StallHomingSetsTheFrameWhereTheMechanismStopped) {
  Rig hood{"hood"};
  hood.SetMotor(2.3, -0.5, 5.0);  // moving down, light load
  hood.Start();
  hood.Drive(0.5, 60ms);
  hood.ExpectHoming(-1.0);
  hood.SetMotor(2.0, 0.0, 30.0);  // at the stop: still, high current
  hood.Drive(0.5, 30ms);          // less than homing_stall_us still
  hood.ExpectHoming(-1.0);
  hood.Drive(0.5, 40ms);
  EXPECT_TRUE(hood.mech().homed());
  EXPECT_NEAR(hood.mech().position_rot(), 0.0, 1e-9);
  EXPECT_EQ(hood.Applied().mode, Mode::kPosition);
  EXPECT_DOUBLE_EQ(hood.Applied().demand, 2.5);  // 0.5 above the stop
}

// REQ-SAFE-05: a stall-homing rezero refused for a late motor position
// (20 ms old, over RezeroAgeBound's 10 ms at 200 Hz, yet valid at the
// gateway) is not home: the push goes on, and the frame is taken as soon
// as a recent position arrives.
// REQ-SAFE-36
TEST(PositionMechanism, StallHomingKeepsPushingWhileTheRezeroIsRefused) {
  Rig hood{"hood"};
  hood.SetMotor(2.3, -0.5, 5.0);
  hood.Start();
  hood.Drive(0.5, 60ms);
  hood.hw.set_motor("hood", "hood", 2.0, 0.0, 20'000, 0, 0, 0, 30.0);
  hood.Drive(0.5, 70ms);  // still under load past homing_stall_us
  hood.ExpectHoming(-1.0);
  hood.SetMotor(2.0, 0.0, 30.0);
  hood.Drive(0.5, 10ms);
  EXPECT_TRUE(hood.mech().homed());
  EXPECT_NEAR(hood.mech().position_rot(), 0.0, 1e-9);
}

// Motion belongs to the push that made it: a push that moved the hood, then
// a released goal leaving it 0.2 rot above its stop, then a new push that
// starts slowly under load does not zero before homing_min_push_us.
// REQ-SAFE-36
TEST(PositionMechanism, StallHomingForgetsMotionFromAnEarlierPush) {
  Rig hood{"hood"};
  hood.SetMotor(2.5, -0.5, 5.0);
  hood.Start();
  hood.Drive(0.5, 30ms);
  hood.SetMotor(2.2, -0.5, 5.0);  // 0.3 rot of travel in this push
  hood.Drive(0.5, 30ms);
  hood.ExpectHoming(-1.0);
  hood.sim.step(150ms);             // the goal is lost: the push ends
  hood.SetMotor(2.2, -0.02, 25.0);  // a new push, slow under load
  hood.Drive(0.5, 150ms);  // three times homing_stall_us, under min push
  EXPECT_FALSE(hood.mech().homed());
  hood.ExpectHoming(-1.0);
}

// A position step faster than the motor can turn the hood (a frame jump)
// is not motion: the push starts over there, so a slow, loaded hood after
// the jump does not zero before homing_min_push_us.
// REQ-SAFE-36
TEST(PositionMechanism, StallHomingTreatsAFrameJumpAsANewPush) {
  Rig hood{"hood"};
  hood.SetMotor(3.0, -0.5, 5.0);
  hood.Start();
  hood.Drive(0.5, 30ms);
  hood.ExpectHoming(-1.0);
  // 1.1 rot in one 5 ms tick: 220 rot/s, past max_velocity_rps (100).
  hood.SetMotor(1.9, 0.0, 30.0);
  hood.Drive(0.5, 150ms);  // three times homing_stall_us, under min push
  EXPECT_FALSE(hood.mech().homed());
  hood.ExpectHoming(-1.0);
}

// Stops the node's ticks for `pause` (Sim::pause: a stopped process, an
// overrunning update()) while its producer republishes the teleop lane every
// 5 ms. Runs `at(t)` before the step that starts `t` into the pause; the
// node's first tick after it runs in the last step. Returns whether the
// bridge (SimHardware's owner timeout, max(2 x 5 ms, 100 ms / 2) = 50 ms)
// sent the motor neutral during the pause.
template <class N, class F>
bool PauseNode(Rig<N>& rig, std::chrono::milliseconds pause, double goal,
               F at) {
  rig.sim.pause(rig.name, pause);
  bool saw_neutral = false;
  for (auto t = 0ms; t < pause; t += 5ms) {
    at(t);
    PublishTarget(rig.sim, rig.name, "teleop",
                  control::PositionTarget{goal, 0.0});
    rig.sim.step(5ms);
    if (t + 5ms < pause && rig.Applied().mode == Mode::kNeutral) {
      saw_neutral = true;
    }
  }
  return saw_neutral;
}

// A stall-homing push stays powered across tick gaps within the node's owner
// timeout (50 ms here; the bridge keeps driving homing_v_) and resets only
// when HardwareLink::output_interruptions() advances (a request gap past the
// owner timeout or a gateway neutral). Pauses of 10 ms, 15 ms (> 2 periods)
// and 50 ms (exact owner timeout) keep the push and home 250 ms after the
// first tick (200 ms of push, then 50 ms still). One tick past the owner
// timeout (55 ms) advances output_interruptions() and restarts the push at
// the tick back (150 ms), so it homes at 400 ms. A 250 ms stall restarts the
// push at 345 ms, and homing_timeout_us (500 ms, counting the stall) faults
// before the new push could zero.
// REQ-SAFE-36
TEST(PositionMechanism, StallHomingAfterANodeStallStartsANewPush) {
  struct Row {
    std::chrono::milliseconds pause;
    bool bridge_neutralizes;
    std::optional<std::chrono::milliseconds> homed_at;  // since the first tick
  };
  for (const Row& row : {Row{10ms, false, 250ms}, Row{15ms, false, 250ms},
                         Row{50ms, false, 250ms}, Row{55ms, false, 400ms},
                         Row{250ms, true, std::nullopt}}) {
    SCOPED_TRACE(::testing::Message()
                 << "pause " << row.pause.count() << " ms");
    Rig hood{"hood"};
    hood.SetMotor(2.3, -0.02, 25.0);  // breaking away: slow, loaded
    hood.Start();
    hood.Drive(0.5, 5ms);  // the push's first tick
    hood.ExpectHoming(-1.0);
    const Time first_tick = hood.sim.now();
    hood.Drive(0.5, 95ms);
    hood.ExpectHoming(-1.0);
    const bool neutral = PauseNode(hood, row.pause, 0.5, [&](auto t) {
      if (t == 60ms) hood.SetMotor(2.3, 0.0, 0.0);  // neutral: at rest
      if (t + 5ms == row.pause) hood.SetMotor(2.3, -0.02, 25.0);
    });
    EXPECT_EQ(neutral, row.bridge_neutralizes);
    while (!hood.mech().homed() &&
           hood.mech().fault() == PositionFault::kNone &&
           hood.sim.now() - first_tick < 600ms) {
      hood.Drive(0.5, 5ms);
    }
    const auto at_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        hood.sim.now() - first_tick);
    if (row.homed_at) {
      EXPECT_TRUE(hood.mech().homed())
          << "fault " << static_cast<int>(hood.mech().fault());
      EXPECT_EQ(at_ms, *row.homed_at);
    } else {
      EXPECT_FALSE(hood.mech().homed())
          << "zeroed at 2.3, " << at_ms.count() << " ms after the first tick";
      EXPECT_EQ(hood.mech().fault(), PositionFault::kHomingTimeout);
      EXPECT_EQ(at_ms, 500ms);
      hood.ExpectNeutral();
    }
  }
}

// Persistent tick jitter past two node periods (15 ms and 35 ms at a 5 ms
// period, within the 50 ms owner timeout) never drops the bridge's homing
// voltage, so stall homing completes instead of faulting kHomingTimeout;
// meanwhile a real gateway neutral during a shorter (45 ms) pause advances
// output_interruptions() and resets the push.
// REQ-SAFE-36
TEST(PositionMechanism,
     StallHomingSucceedsAcrossTickJitterAndResetsOnGatewayNeutral) {
  for (const std::chrono::milliseconds gap : {15ms, 35ms}) {
    SCOPED_TRACE(::testing::Message()
                 << "persistent gap " << gap.count() << " ms");
    Rig hood{"hood"};
    hood.SetMotor(2.3, -0.02, 25.0);
    hood.Start();
    hood.Drive(0.5, 5ms);
    hood.ExpectHoming(-1.0);
    const Time first_tick = hood.sim.now();
    while (!hood.mech().homed() &&
           hood.mech().fault() == PositionFault::kNone &&
           hood.sim.now() - first_tick < 600ms) {
      EXPECT_FALSE(PauseNode(hood, gap, 0.5, [](auto) {}));
    }
    EXPECT_TRUE(hood.mech().homed())
        << "fault " << static_cast<int>(hood.mech().fault());
    EXPECT_LT(hood.sim.now() - first_tick, 500ms);
  }

  // Real gateway neutral inside a 45 ms (< 50 ms owner timeout) pause: lose
  // States for 70 ms while driving 60 ms, then pause 45 ms so the gateway
  // expires the command at t0 + 100 ms. Push resets at the tick back (145 ms
  // after first_tick) and homes 250 ms later (395 ms), not at 250 ms.
  Rig hood{"hood"};
  hood.SetMotor(2.3, -0.02, 25.0);
  hood.Start();
  hood.Drive(0.5, 5ms);
  hood.ExpectHoming(-1.0);
  const Time first_tick = hood.sim.now();
  hood.Drive(0.5, 40ms);  // 40 ms after first_tick
  hood.hw.lose_states(14);
  hood.Drive(0.5, 60ms);  // 100 ms after first_tick; last State is 60 ms old
  ASSERT_TRUE(robot_enabled(hood.sim.node("hood")));
  EXPECT_TRUE(PauseNode(hood, 45ms, 0.5, [](auto) {}));  // 145 ms after
  while (!hood.mech().homed() && hood.mech().fault() == PositionFault::kNone &&
         hood.sim.now() - first_tick < 600ms) {
    hood.Drive(0.5, 5ms);
  }
  const auto at_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
      hood.sim.now() - first_tick);
  EXPECT_TRUE(hood.mech().homed())
      << "fault " << static_cast<int>(hood.mech().fault());
  EXPECT_EQ(at_ms, 395ms);
}

// Homing can succeed with no motion at all: a hood already resting on its
// stop at boot homes once the push has lasted homing_min_push_us and it has
// stayed still under load for homing_stall_us.
// REQ-SAFE-36
TEST(PositionMechanism, StallHomingFromRestOnTheStopHomesAfterTheMinimumPush) {
  Rig hood{"hood"};
  hood.SetMotor(2.0, 0.0, 30.0);
  hood.Start();
  hood.Drive(0.5, 150ms);
  hood.ExpectHoming(-1.0);
  hood.Drive(0.5, 150ms);  // past 200 ms of push plus 50 ms still
  EXPECT_TRUE(hood.mech().homed());
  EXPECT_DOUBLE_EQ(hood.Applied().demand, 2.5);
}

// A mechanism that never moves and shows no load (a slipping belt, an
// unpowered motor) is no evidence of a stop: homing times out and faults,
// it never homes.
// REQ-SAFE-36
TEST(PositionMechanism, StallHomingThatNeverMovesFaultsInsteadOfHoming) {
  Rig hood{"hood"};
  hood.SetMotor(2.0, 0.0, 0.0);
  hood.Start();
  hood.Drive(0.5, 450ms);
  hood.ExpectHoming(-1.0);
  hood.Drive(0.5, 100ms);
  EXPECT_FALSE(hood.mech().homed());
  EXPECT_EQ(hood.mech().fault(), PositionFault::kHomingTimeout);
  hood.ExpectNeutral();
}

// Slow to get going (under load, below homing_stall_rps) is not a stop: no
// zero before homing_min_push_us of push unless it has moved.
// REQ-SAFE-36
TEST(PositionMechanism, StallHomingDoesNotZeroOnASlowStart) {
  Rig hood{"hood"};
  hood.SetMotor(2.3, -0.02, 25.0);  // breaking away: slow, loaded
  hood.Start();
  hood.Drive(0.5, 150ms);  // three times homing_stall_us, under min push
  hood.ExpectHoming(-1.0);
  hood.SetMotor(2.2, -0.5, 5.0);  // now it moves
  hood.Drive(0.5, 20ms);
  hood.SetMotor(2.0, 0.0, 30.0);  // and stops at the hard stop
  hood.Drive(0.5, 80ms);
  EXPECT_TRUE(hood.mech().homed());
  EXPECT_DOUBLE_EQ(hood.Applied().demand, 2.5);
}

// Only signed travel in homing_v's direction counts toward
// homing_min_travel_rot: backdriving opposite to homing_v by at least
// homing_min_travel_rot and stalling under load before homing_min_push_us must
// not falsely home mid-travel, while travelling in homing_v's direction still
// homes cleanly before homing_min_push_us.
// REQ-SAFE-36
TEST(PositionMechanism, StallHomingCountsOnlyTravelTowardHome) {
  {
    SCOPED_TRACE("negative homing_v");
    Rig hood{"hood"};  // homing_v = -1.0, min_push = 200 ms, stall = 50 ms
    hood.SetMotor(2.0, 0.0, 5.0);
    hood.Start();
    hood.Drive(0.5, 10ms);  // starts push at 2.0
    hood.ExpectHoming(-1.0);

    // Backdriven +0.2 rot (opposite to homing_v = -1.0), past
    // homing_min_travel_rot (0.05), stalled at 30 A for > homing_stall_us
    // (50 ms) while still under homing_min_push_us (200 ms): must not home.
    hood.SetMotor(2.2, 0.0, 30.0);
    hood.Drive(0.5, 90ms);
    EXPECT_FALSE(hood.mech().homed());
    hood.ExpectHoming(-1.0);

    // Move in homing_v's direction to 1.9 (-0.1 rot from push_start_rot 2.0,
    // step 0.3 <= max_jump_rot 0.5) and stall for > 50 ms while total push
    // remains under 200 ms: homes via signed travel.
    hood.SetMotor(1.9, 0.0, 30.0);
    hood.Drive(0.5, 70ms);
    EXPECT_TRUE(hood.mech().homed());
    EXPECT_NEAR(hood.mech().position_rot(), 0.0, 1e-9);
    EXPECT_DOUBLE_EQ(hood.Applied().demand, 2.4);
  }
  {
    SCOPED_TRACE("positive homing_v");
    constexpr const char* kPositiveStallToml = R"(
[robot]
period_us = 5000
command_timeout_us = 100000

[subsystems.hood.motors.hood]
can_id = 7
[subsystems.hood.hood]
tolerance_rot = 0.01
control = "position"
min_rot = 0.0
max_rot = 1.0
homing = "stall"
homing_v = 1.0
home_rot = 1.0
homing_timeout_us = 500000
homing_stall_rps = 0.05
homing_stall_us = 50000
homing_stall_current_a = 20.0
homing_min_push_us = 200000
homing_min_travel_rot = 0.05
)";
    Sim sim = Sim::FromToml(kPositiveStallToml);
    auto& node = sim.add<PositionNode>("hood");
    SimHardware hw{sim};
    hw.enable();
    hw.set_motor("hood", "hood", 2.0, 0.0, 0, 0, 0, 0, 5.0);
    hw.set_driver_station(DsPacket(ds::kEnabled | ds::kTeleop));
    sim.step(10ms);
    const auto drive = [&](std::chrono::milliseconds duration) {
      for (auto t = 0ms; t < duration; t += 5ms) {
        PublishTarget(sim, "hood", "teleop", control::PositionTarget{0.5, 0.0});
        sim.step(5ms);
      }
    };

    drive(10ms);  // starts push at 2.0
    EXPECT_EQ(node.mech.phase(), PositionPhase::kHoming);

    // Backdriven -0.2 rot (opposite to homing_v = +1.0) and stalled under load
    // before homing_min_push_us (200 ms): must not home.
    hw.set_motor("hood", "hood", 1.8, 0.0, 0, 0, 0, 0, 30.0);
    drive(90ms);
    EXPECT_FALSE(node.mech.homed());
    EXPECT_EQ(node.mech.phase(), PositionPhase::kHoming);
    EXPECT_EQ(hw.applied_motor("hood", "hood").mode, Mode::kVoltage);
    EXPECT_DOUBLE_EQ(hw.applied_motor("hood", "hood").demand, 1.0);

    // Move in homing_v's direction to 2.1 (+0.1 rot from push_start_rot 2.0)
    // and stall before homing_min_push_us: homes cleanly at home_rot (1.0).
    hw.set_motor("hood", "hood", 2.1, 0.0, 0, 0, 0, 0, 30.0);
    drive(70ms);
    EXPECT_TRUE(node.mech.homed());
    EXPECT_NEAR(node.mech.position_rot(), 1.0, 1e-9);
    EXPECT_EQ(hw.applied_motor("hood", "hood").mode, Mode::kPosition);
    EXPECT_DOUBLE_EQ(hw.applied_motor("hood", "hood").demand, 1.6);
  }
}

// Stator current alone is not a stop: a mechanism still moving past
// homing_stall_rps under high load past homing_min_travel_rot and
// homing_min_push_us + homing_stall_us never homes and faults at timeout.
// REQ-SAFE-36
TEST(PositionMechanism, StallHomingRequiresStillnessNotCurrentAlone) {
  Rig hood{"hood"};
  hood.SetMotor(2.5, -0.5, 30.0);  // moving faster than homing_stall_rps
  hood.Start();
  hood.Drive(0.5, 20ms);
  hood.SetMotor(2.4, -0.5, 30.0);  // past homing_min_travel_rot (0.05)
  hood.Drive(0.5, 300ms);          // past homing_min_push_us + homing_stall_us
  EXPECT_FALSE(hood.mech().homed());
  EXPECT_EQ(hood.mech().fault(), PositionFault::kNone);
  hood.ExpectHoming(-1.0);
  hood.Drive(0.5, 250ms);  // past homing_timeout_us (500 ms)
  EXPECT_FALSE(hood.mech().homed());
  EXPECT_EQ(hood.mech().fault(), PositionFault::kHomingTimeout);
  hood.ExpectNeutral();
}

// One subsystem of kRobotToml on the physics simulator (sim_gateway
// --physics). Each Tick() the physics backend runs what the gateway applied
// last tick, and its motor sample, and the home switch's reading once
// SetHomeSwitch() binds one, reach the node through SimHardware (an input
// SimHardware has never been given reads false: closed, for a normally open
// switch).
struct PhysicsRig {
  explicit PhysicsRig(std::string_view subsystem)
      : rig{subsystem},
        config{rig.sim.node(subsystem)
                   .extension<HardwareLink>()
                   .config()
                   .hardware} {
    config.commissioned = true;
    for (std::size_t i = 0; i < config.motors.size(); ++i) {
      if (config.motors[i].name == subsystem) motor_index = i;
    }
    requests.resize(config.motors.size());
    state.motor_count = static_cast<std::uint16_t>(requests.size());
  }
  hardware::MotorConfig& motor() { return config.motors.at(motor_index); }
  void SetHomeSwitch(const hardware::sim::HomeSwitch& home) {
    for (std::size_t i = 0; i < config.digital_inputs.size(); ++i) {
      if (config.digital_inputs[i].name == home.input) home_input = i;
    }
    physics.SetHomeSwitches({home});
  }
  // Configures the physics backend and hands the node its first reading,
  // before the Driver Station enables it.
  void Configure() {
    ASSERT_TRUE(physics.Configure(config));
    Relay();
  }
  void Tick(double goal_rot) {
    for (std::size_t i = 0; i < requests.size(); ++i) {
      requests[i] = {.id = config.motors[i].id};
    }
    requests[motor_index] = rig.Applied();
    ASSERT_TRUE(physics.Apply(requests));
    Relay();
    rig.Drive(goal_rot, 5ms);
  }
  void Relay() {
    state.sample_time_us = now_us += 5000;
    physics.Read(state);
    const hardware::MotorSample& sample = state.motors[motor_index];
    rig.SetMotor(sample.position_rot, sample.velocity_rps,
                 sample.stator_current_a);
    if (home_input) {
      rig.hw.set_digital_input(rig.name,
                               config.digital_inputs[*home_input].name,
                               state.digital_inputs[*home_input].value);
    }
  }
  double position_rot() const { return state.motors[motor_index].position_rot; }

  Rig<> rig;
  hardware::Config config;
  std::size_t motor_index = 0;
  std::optional<std::size_t> home_input;
  hardware::sim::PhysicsSimBackend physics;
  std::vector<hardware::MotorRequest> requests;
  hardware::State state{};
  std::uint64_t now_us = 0;
};

// Stall homing on the physics simulator's motor (sim_gateway --physics):
// the hood's 1 V push runs it down into a hard stop 0.3 rot below where it
// starts (the physics backend's [[simulation.hard_stops]]), where the winding
// model draws 1 V / R, about 30 A on a Kraken X60, past its realistic 20 A
// homing_stall_current_a, so it homes there well inside homing_timeout_us.
// REQ-SAFE-36
TEST(PositionMechanism, StallHomingCompletesOnThePhysicsMotor) {
  PhysicsRig hood{"hood"};
  ASSERT_EQ(hood.motor().motor_type.value, hardware::MotorType::kKrakenX60);
  hood.physics.SetHardStops({{.motor = "hood", .min_rot = -0.3}});
  hood.Configure();
  hood.rig.Start();
  for (int i = 0; i < 100 && !hood.rig.mech().homed(); ++i) hood.Tick(0.5);
  ASSERT_TRUE(hood.rig.mech().homed())
      << "fault " << static_cast<int>(hood.rig.mech().fault());
  EXPECT_LT(hood.now_us, 400'000u);  // homing_timeout_us is 500 ms
  EXPECT_NEAR(hood.position_rot(), -0.3, 1e-9);
  EXPECT_NEAR(hood.rig.mech().position_rot(), 0.0, 1e-9);
}

// Limit-switch homing on the physics simulator's home switch: the carriage
// starts at 0, above its switch, which closes at -0.25 and below. Its 1 V
// push runs it down with the switch open, and it zeroes past the switch
// point, by no more than it travels in the few ticks home_samples and the
// relay take (about 0.04 rot each at about 8 rot/s), not where it started.
// REQ-SAFE-36
TEST(PositionMechanism, LimitSwitchHomingFindsThePhysicsHomeSwitch) {
  PhysicsRig carriage{"carriage"};
  carriage.SetHomeSwitch(
      {.input = "carriage_home", .motor = "carriage", .closed_at_rot = -0.25});
  carriage.Configure();
  carriage.rig.Start();
  carriage.Tick(0.5);
  carriage.Tick(0.5);
  carriage.rig.ExpectHoming(-1.0);
  for (int i = 0; i < 100 && !carriage.rig.mech().homed(); ++i) {
    carriage.Tick(0.5);
  }
  ASSERT_TRUE(carriage.rig.mech().homed())
      << "fault " << static_cast<int>(carriage.rig.mech().fault());
  // With the relay paused, the node reads the last relayed sample again: the
  // frame's zero, in the motor's hardware frame, is that position less the
  // node's.
  carriage.rig.Drive(0.5, 10ms);
  const double zero_rot =
      carriage.position_rot() - carriage.rig.mech().position_rot();
  EXPECT_LE(zero_rot, -0.25);
  EXPECT_GT(zero_rot, -0.25 - 0.15);
  EXPECT_EQ(carriage.rig.mech().fault(), PositionFault::kNone);
}

// The first move after limit-switch homing starts from rest. The physics
// carriage reaches its switch (-0.25, no hard stop there) at the homing
// speed, 1 V / (12 V / 100 rps) = 8.3 rps; a Motion Magic profile started at
// that speed with acceleration_rps2 = 2 would run on v^2 / (2 a), about 17
// rotations, past the switch before turning back. Settling in neutral
// instead stops it near the switch: it pushes on for the ticks home_samples
// and the relay take (the zero lands within 0.15 rot past the switch, as
// above), then the brake's decay (time constant 20 ms, 25% of the speed per
// 5 ms step) carries it v * dt * 0.75 / 0.25 = 0.125 rot further. So it
// never goes more than 0.3 rot past the switch, and once at rest the profile
// takes it to its goal.
// REQ-SAFE-36
TEST(PositionMechanism, LimitSwitchHomingSettlesBeforeTheFirstMove) {
  PhysicsRig carriage{"carriage"};
  carriage.SetHomeSwitch(
      {.input = "carriage_home", .motor = "carriage", .closed_at_rot = -0.25});
  carriage.motor().acceleration_rps2 = 2.0;
  carriage.motor().slots[0] = {.p = 1.0, .d = 0.05, .v = 0.12};
  carriage.Configure();
  carriage.rig.Start();
  double lowest_rot = 0.0;
  // 3 s: the move from rest, 0.9 rot at 2 rot/s^2, takes about 1.3 s.
  for (int i = 0; i < 600 && !carriage.rig.mech().at_goal(); ++i) {
    carriage.Tick(0.5);
    lowest_rot = std::min(lowest_rot, carriage.position_rot());
  }
  EXPECT_GE(lowest_rot, -0.25 - 0.3);
  EXPECT_TRUE(carriage.rig.mech().at_goal())
      << "phase " << static_cast<int>(carriage.rig.mech().phase()) << " fault "
      << static_cast<int>(carriage.rig.mech().fault()) << " at "
      << carriage.position_rot();
}

// While it settles the mechanism is still homing: neutral, not homed, and
// bounded by homing_timeout_us. One that never comes to rest (back-driven
// past its switch at 0.5 rot/s, ten times homing_stall_rps) faults with the
// homing timeout and never takes a goal. Invalid feedback on the way, which
// SimHardware sends as velocity 0, is no reading, not rest.
// REQ-SAFE-36
TEST(PositionMechanism, LimitSwitchHomingThatNeverSettlesTimesOut) {
  Rig carriage{"carriage"};
  carriage.SetMotor(1.0, -0.5);  // moving down: no stall
  carriage.hw.set_digital_input("carriage", "carriage_home", true);  // open
  carriage.Start();
  carriage.Drive(0.5, 30ms);
  carriage.ExpectHoming(-1.0);
  carriage.hw.set_digital_input("carriage", "carriage_home", false);
  carriage.Drive(0.5, 30ms);  // the switch has set the frame
  EXPECT_EQ(carriage.mech().phase(), PositionPhase::kHoming);
  EXPECT_FALSE(carriage.mech().homed());
  carriage.ExpectNeutral();
  bool moved = false;
  for (int i = 0; i < 100; ++i) {  // 500 ms, homing_timeout_us
    carriage.hw.set_connected("carriage", "carriage", i < 40 || i >= 50);
    carriage.Drive(0.5, 5ms);
    moved |= carriage.Applied().mode != Mode::kNeutral;
  }
  EXPECT_FALSE(moved);
  EXPECT_FALSE(carriage.mech().homed());
  EXPECT_EQ(carriage.mech().fault(), PositionFault::kHomingTimeout);
  carriage.ExpectNeutral();
}

// A Driver Station disable while settling ends the homing run, as it does
// during the push: neutral, unhomed, and the timeout starts over, so 400 ms
// settling before the disable and 300 ms after it (more than
// homing_timeout_us in all) does not fault. Re-enabled, it still takes no
// goal until it has come to rest.
// REQ-SAFE-36
TEST(PositionMechanism, DisableWhileSettlingEndsTheHomingRun) {
  Rig carriage{"carriage"};
  carriage.SetMotor(1.0, -0.5);
  carriage.hw.set_digital_input("carriage", "carriage_home", true);
  carriage.Start();
  carriage.Drive(0.5, 30ms);
  carriage.hw.set_digital_input("carriage", "carriage_home", false);
  carriage.Drive(0.5, 400ms);  // settling, still moving
  ASSERT_EQ(carriage.mech().phase(), PositionPhase::kHoming);

  carriage.hw.set_driver_station(DsPacket(ds::kTeleop));
  carriage.sim.step(20ms);
  EXPECT_EQ(carriage.mech().phase(), PositionPhase::kUnhomed);
  EXPECT_FALSE(carriage.mech().homed());
  carriage.ExpectNeutral();

  carriage.Start();
  carriage.Drive(0.5, 300ms);
  EXPECT_EQ(carriage.mech().fault(), PositionFault::kNone);
  EXPECT_EQ(carriage.mech().phase(), PositionPhase::kHoming);
  EXPECT_FALSE(carriage.mech().homed());
  carriage.ExpectNeutral();

  carriage.SetMotor(0.9);  // at rest
  carriage.Drive(0.5, 30ms);
  EXPECT_TRUE(carriage.mech().homed());
  EXPECT_EQ(carriage.Applied().mode, Mode::kMotionMagic);
}

// Homing ends the homing run: a device reset that drops the zero long after
// (here 600 ms, past homing_timeout_us of 500 ms, enabled throughout) starts
// a new run with its own timeout, so the carriage pushes home again rather
// than faulting kHomingTimeout on its first homing tick.
// REQ-SAFE-36
TEST(PositionMechanism, LimitSwitchRehomesLongAfterHoming) {
  Rig carriage{"carriage"};
  carriage.SetMotor(1.0, -0.5);
  carriage.hw.set_digital_input("carriage", "carriage_home", true);  // open
  carriage.Start();
  carriage.Drive(0.5, 30ms);
  carriage.ExpectHoming(-1.0);
  carriage.hw.set_digital_input("carriage", "carriage_home", false);
  carriage.Drive(0.5, 30ms);  // the switch sets the frame while moving
  carriage.SetMotor(1.0);     // at rest
  carriage.Drive(0.5, 20ms);
  ASSERT_TRUE(carriage.mech().homed());

  carriage.SetMotor(1.5);  // 0.5 into its travel, the switch open
  carriage.hw.set_digital_input("carriage", "carriage_home", true);
  carriage.Drive(0.5, 600ms);
  ASSERT_EQ(carriage.mech().phase(), PositionPhase::kAtGoal);

  carriage.hw.reset_device("carriage", "carriage");
  carriage.SetMotor(0.0, -0.5);  // the count restarts where it is
  carriage.Drive(0.5, 30ms);
  EXPECT_EQ(carriage.mech().fault(), PositionFault::kNone);
  carriage.ExpectHoming(-1.0);
}

// Settling after limit-switch zeroing requires home_samples (2) consecutive
// valid slow feedback readings: one slow reading, a fast reading breaking the
// run, or a disconnected reading breaking the run leaves the mechanism unhomed
// and neutral until two consecutive valid slow readings arrive.
// REQ-SAFE-36
TEST(PositionMechanism,
     LimitSwitchSettlingRequiresConsecutiveValidSlowSamples) {
  Rig carriage{"carriage"};
  carriage.SetMotor(1.0, -0.5);  // moving down: no stall
  carriage.hw.set_digital_input("carriage", "carriage_home", true);  // open
  carriage.Start();
  carriage.Drive(0.5, 30ms);
  carriage.ExpectHoming(-1.0);
  carriage.hw.set_digital_input("carriage", "carriage_home", false);  // closed
  carriage.Drive(0.5, 30ms);  // switch sets the frame while moving
  ASSERT_EQ(carriage.mech().phase(), PositionPhase::kHoming);
  ASSERT_FALSE(carriage.mech().homed());
  carriage.ExpectNeutral();

  // SimHardware publishes after the node ticks, so a motor update set before
  // a 5 ms step is read by the node on the following 5 ms step.
  // 1 valid slow tick -> still !homed() & neutral.
  carriage.SetMotor(1.0, 0.0);
  carriage.Drive(0.5, 5ms);  // reads -0.5; publishes 0.0
  carriage.SetMotor(1.0, -0.5);
  carriage.Drive(0.5, 5ms);  // reads 0.0 (slow #1); publishes -0.5
  ASSERT_TRUE(carriage.mech().state().connected());
  ASSERT_DOUBLE_EQ(carriage.mech().state().velocity_rps(), 0.0);
  EXPECT_FALSE(carriage.mech().homed());
  carriage.ExpectNeutral();

  // 1 fast tick breaks the run; the next valid slow tick is only #1 again.
  carriage.SetMotor(1.0, 0.0);
  carriage.Drive(0.5, 5ms);  // reads -0.5 (resets run); publishes 0.0
  ASSERT_DOUBLE_EQ(carriage.mech().state().velocity_rps(), -0.5);
  EXPECT_FALSE(carriage.mech().homed());
  carriage.ExpectNeutral();

  carriage.hw.set_connected("carriage", "carriage", false);
  carriage.Drive(0.5, 5ms);  // reads 0.0 (slow #1); publishes disconnected
  ASSERT_TRUE(carriage.mech().state().connected());
  ASSERT_DOUBLE_EQ(carriage.mech().state().velocity_rps(), 0.0);
  EXPECT_FALSE(carriage.mech().homed());
  carriage.ExpectNeutral();

  // 1 disconnected tick breaks the run; the next valid slow tick is only #1.
  carriage.hw.set_connected("carriage", "carriage", true);
  carriage.SetMotor(1.0, 0.0);
  carriage.Drive(0.5, 5ms);  // reads disconnected (resets run); publishes 0.0
  ASSERT_FALSE(carriage.mech().state().connected());
  EXPECT_FALSE(carriage.mech().homed());
  carriage.ExpectNeutral();

  carriage.Drive(0.5, 5ms);  // reads 0.0 (slow #1); publishes 0.0
  ASSERT_TRUE(carriage.mech().state().connected());
  ASSERT_DOUBLE_EQ(carriage.mech().state().velocity_rps(), 0.0);
  EXPECT_FALSE(carriage.mech().homed());
  carriage.ExpectNeutral();

  // 2nd consecutive valid slow tick completes settling -> homed.
  carriage.Drive(0.5, 5ms);  // reads 0.0 (slow #2)
  EXPECT_TRUE(carriage.mech().homed());
  EXPECT_EQ(carriage.Applied().mode, Mode::kMotionMagic);
}

// A CAN gap freezes the motor's velocity: the gateway repeats the last
// sample with a growing age, valid until command_timeout_us, so a slow
// reading taken just before the gap would count as rest on every tick of it
// while the mechanism moves on. A settling reading counts only when its
// velocity is at most RezeroAgeBound (two status periods, 10 ms at 200 Hz)
// old at its State: a slow sample exactly that old settles the carriage, one
// 1 us older never does however long it repeats, and a late reading breaks a
// run of slow ones as an invalid one does.
// REQ-SAFE-36
TEST(PositionMechanism, LimitSwitchSettlingCountsOnlyRecentVelocitySamples) {
  const auto zeroed_while_moving = [](Rig<>& carriage) {
    carriage.SetMotor(1.0, -0.5);
    carriage.hw.set_digital_input("carriage", "carriage_home", true);  // open
    carriage.Start();
    carriage.Drive(0.5, 30ms);
    carriage.hw.set_digital_input("carriage", "carriage_home", false);
    carriage.Drive(0.5, 30ms);  // the switch sets the frame while moving
    ASSERT_EQ(carriage.mech().phase(), PositionPhase::kHoming);
    ASSERT_FALSE(carriage.mech().homed());
  };
  struct Row {
    std::uint32_t velocity_age_us;
    bool homes;
  };
  for (const Row& row : {Row{10'000, true}, Row{10'001, false}}) {
    SCOPED_TRACE(row.velocity_age_us);
    Rig carriage{"carriage"};
    zeroed_while_moving(carriage);
    carriage.hw.set_motor("carriage", "carriage", 1.0, -0.02, 0,
                          row.velocity_age_us);
    carriage.Drive(0.5, 90ms);  // the same slow sample on every State
    ASSERT_TRUE(carriage.mech().connected());
    EXPECT_EQ(carriage.mech().homed(), row.homes);
    if (!row.homes) carriage.ExpectNeutral();
  }

  // A late reading between two recent slow ones breaks the run (home_samples
  // is 2), as an invalid one does.
  Rig carriage{"carriage"};
  zeroed_while_moving(carriage);
  carriage.SetMotor(1.0, 0.0);
  carriage.Drive(0.5, 5ms);  // reads -0.5; publishes 0.0
  carriage.hw.set_motor("carriage", "carriage", 1.0, 0.0, 0, 50'000);
  carriage.Drive(0.5, 5ms);  // reads 0.0 (slow #1); publishes the late one
  carriage.SetMotor(1.0, 0.0);
  carriage.Drive(0.5, 5ms);  // reads the late one (breaks the run)
  carriage.Drive(0.5, 5ms);  // reads 0.0 (slow #1)
  EXPECT_FALSE(carriage.mech().homed());
  carriage.ExpectNeutral();
  carriage.Drive(0.5, 5ms);  // reads 0.0 (slow #2)
  EXPECT_TRUE(carriage.mech().homed());
}

// Settling dates a velocity sample by its acquisition, the State's
// publication less the sample's age, not by when the node reads it. At
// status_hz = 200 (RezeroAgeBound 10 ms) a sample acquired more than half a
// status period (2.5 ms) after the last distinct one is new; at or under it,
// the same sample. A 4 ms node reads the 5 ms States at drain delays of 0 to
// 4 ms, which shift by 1 ms per 25 ms, so the frozen spells below meet every
// phase. With home_samples = 2:
//   - one slow sample repeated on three States (ages 0, 5 and 10 ms, read at
//     varying delays, one State twice) is one reading: never homed;
//   - two slow samples acquired 2.5 ms apart are one reading: never homed;
//   - two acquired 2.501 ms apart are two: homed.
// REQ-SAFE-36
TEST(PositionMechanism, LimitSwitchSettlingDatesASampleByItsAcquisition) {
  constexpr const char* kToml = R"(
[robot]
period_us = 5000
command_timeout_us = 100000
status_hz = 200.0

[subsystems.carriage]
period_us = 4000
[subsystems.carriage.motors.carriage]
can_id = 11
[subsystems.carriage.digital_inputs.carriage_home]
dio = 1
[subsystems.carriage.carriage]
tolerance_rot = 0.01
min_rot = 0.0
max_rot = 2.0
homing = "limit_switch"
limit_switch = "carriage_home"
homing_v = -1.0
home_samples = 2
home_margin_rot = 0.2
homing_timeout_us = 500000
homing_stall_rps = 0.05
homing_stall_us = 200000
)";
  Rig carriage{"carriage", kToml};
  // One State per call: SimHardware publishes it in this 5 ms step, and the
  // 4 ms node reads it at least once before the next.
  const auto state = [&](double velocity_rps, std::uint32_t velocity_age_us) {
    carriage.hw.set_motor("carriage", "carriage", 1.0, velocity_rps, 0,
                          velocity_age_us);
    carriage.Drive(0.5, 5ms);
  };
  carriage.SetMotor(1.0, -0.5);
  carriage.hw.set_digital_input("carriage", "carriage_home", true);  // open
  carriage.Start();
  carriage.Drive(0.5, 30ms);
  carriage.hw.set_digital_input("carriage", "carriage_home", false);
  carriage.Drive(0.5, 30ms);  // the switch sets the frame while moving
  ASSERT_EQ(carriage.mech().phase(), PositionPhase::kHoming);
  ASSERT_FALSE(carriage.mech().homed());

  for (int spell = 0; spell < 4; ++spell) {
    SCOPED_TRACE("frozen spell " + std::to_string(spell));
    for (const std::uint32_t age_us : {0U, 5'000U, 10'000U}) {
      state(-0.02, age_us);
    }
    state(-0.5, 0);
    state(-0.5, 0);
    EXPECT_FALSE(carriage.mech().homed()) << "a frozen sample counted twice";
    carriage.ExpectNeutral();
  }

  state(-0.02, 0);
  state(-0.02, 2'500);  // acquired 2.5 ms after the last: the same sample
  state(-0.5, 0);
  state(-0.5, 0);
  EXPECT_FALSE(carriage.mech().homed()) << "2.5 ms apart counted twice";
  carriage.ExpectNeutral();

  state(-0.02, 0);
  state(-0.02, 2'499);  // acquired 2.501 ms after the last: a new sample
  state(-0.5, 0);
  state(-0.5, 0);
  EXPECT_TRUE(carriage.mech().homed()) << "2.501 ms apart counted once";
}

// Settling gets its own homing_timeout_us counted from the first live tick
// after the switch zeroes the frame: neither time spent pushing before the
// switch nor idle time without a goal after zeroing eats into it.
// REQ-SAFE-36
TEST(PositionMechanism,
     LimitSwitchSettlingTimeoutCountsFromFirstLiveTickAfterZero) {
  {
    SCOPED_TRACE("push 400 ms, hit switch while moving, settle 200 ms");
    Rig carriage{"carriage"};
    carriage.SetMotor(1.0, -0.5);
    carriage.hw.set_digital_input("carriage", "carriage_home", true);  // open
    carriage.Start();
    carriage.Drive(0.5, 400ms);  // 400 ms of 500 ms homing_timeout_us
    carriage.ExpectHoming(-1.0);
    carriage.hw.set_digital_input("carriage", "carriage_home", false);
    carriage.Drive(0.5, 200ms);  // 600 ms total > 500 ms, only ~200 ms settling
    EXPECT_EQ(carriage.mech().fault(), PositionFault::kNone);
    EXPECT_EQ(carriage.mech().phase(), PositionPhase::kHoming);
    EXPECT_FALSE(carriage.mech().homed());
    carriage.ExpectNeutral();
    carriage.SetMotor(1.0, 0.0);
    carriage.Drive(0.5, 20ms);
    EXPECT_TRUE(carriage.mech().homed());
  }
  {
    SCOPED_TRACE("zeroed without a live goal, idle 600 ms, then live goal");
    Rig carriage{"carriage"};
    carriage.SetMotor(1.0, -0.5);
    carriage.hw.set_digital_input("carriage", "carriage_home", false);
    carriage.Start();
    carriage.sim.step(600ms);  // switch zeroes while moving; no live goal
    ASSERT_NEAR(carriage.mech().position_rot(), 0.0, 1e-9);
    EXPECT_EQ(carriage.mech().fault(), PositionFault::kNone);
    EXPECT_EQ(carriage.mech().phase(), PositionPhase::kUnhomed);
    EXPECT_FALSE(carriage.mech().homed());

    carriage.Drive(0.5, 100ms);  // first live tick starts the 500 ms timer
    EXPECT_EQ(carriage.mech().fault(), PositionFault::kNone);
    EXPECT_EQ(carriage.mech().phase(), PositionPhase::kHoming);
    EXPECT_FALSE(carriage.mech().homed());
    carriage.ExpectNeutral();

    carriage.Drive(0.5, 450ms);  // past 500 ms from the first live tick
    EXPECT_EQ(carriage.mech().fault(), PositionFault::kHomingTimeout);
    carriage.ExpectNeutral();
  }
}

// A mechanism that keeps moving (no stop within reach) times out and faults.
// REQ-SAFE-36
TEST(PositionMechanism, StallHomingTimesOutWhileStillMoving) {
  Rig hood{"hood"};
  hood.SetMotor(2.3, -0.5, 5.0);
  hood.Start();
  hood.Drive(0.5, 550ms);
  EXPECT_FALSE(hood.mech().homed());
  EXPECT_EQ(hood.mech().fault(), PositionFault::kHomingTimeout);
  hood.ExpectNeutral();
}

// Losing the goal pauses homing's push, not its timeout: the push stops at
// once, and a goal back after the timeout has passed faults.
// REQ-SAFE-36
TEST(PositionMechanism, HomingPausesWithoutAGoalButKeepsItsTimeout) {
  Rig hood{"hood"};
  hood.SetMotor(2.3, -0.5, 5.0);  // moving: no stall
  hood.Start();
  hood.Drive(0.5, 300ms);
  hood.ExpectHoming(-1.0);
  hood.sim.step(300ms);  // stale after command_timeout_us
  EXPECT_EQ(hood.mech().phase(), PositionPhase::kUnhomed);
  hood.ExpectNeutral();
  hood.Drive(0.5, 20ms);
  EXPECT_EQ(hood.mech().fault(), PositionFault::kHomingTimeout);
  hood.ExpectNeutral();
}

// hold() has no position to hold in an unknown frame: an unhomed mechanism
// stays neutral and does not start homing.
// REQ-SAFE-36
TEST(PositionMechanism, HoldNeverStartsHoming) {
  Rig hood{"hood"};
  hood.node.hold_mode = true;
  hood.SetMotor(2.3, -0.5, 5.0);
  hood.Start();
  hood.Drive(0.5, 50ms);
  EXPECT_EQ(hood.mech().phase(), PositionPhase::kUnhomed);
  EXPECT_FALSE(hood.mech().driving());
  hood.ExpectNeutral();
}

// Limit-switch homing upward (positive homing_v, home_rot at max_rot 2.0,
// a switch that reads true when closed): the closed switch sets the frame
// (here at a stop, so the top is at rest and settles at once), a closed
// switch at home is fine, and one closed well below home (into the travel)
// is stuck.
// REQ-SAFE-36
TEST(PositionMechanism, LimitSwitchHomingUpwardAndAStuckSwitch) {
  Rig top{"top"};
  top.SetMotor(5.0, 0.5);  // moving up: no stall
  top.Start();
  top.Drive(1.0, 30ms);
  top.ExpectHoming(1.0);
  top.hw.set_digital_input("top", "top_switch", true);  // closed
  top.SetMotor(5.0);                                    // and stopped
  top.Drive(1.0, 20ms);  // home_samples (2) closed, and slow, readings
  EXPECT_TRUE(top.mech().homed());
  EXPECT_EQ(top.mech().fault(), PositionFault::kNone);  // closed at home
  EXPECT_EQ(top.Applied().mode, Mode::kMotionMagic);
  EXPECT_DOUBLE_EQ(top.Applied().demand, 4.0);  // 1.0 is 1 below raw 5.0
  top.SetMotor(4.0, 0.0);  // 1.0 below home, switch still closed
  top.Drive(1.0, 20ms);
  EXPECT_EQ(top.mech().fault(), PositionFault::kSwitchStuck);
  top.ExpectNeutral();
}

// The stuck-switch margin is strict: a switch closed exactly home_margin_rot
// (0.25, exact in binary) into the travel is fine, and one closed the next
// representable position further in is stuck. The top homes at raw 5.0
// (home_rot 2.0), so raw 4.75 is exactly 0.25 below home.
// REQ-SAFE-36
TEST(PositionMechanism, StuckSwitchMarginIsStrict) {
  constexpr const char* kToml = R"(
[robot]
period_us = 5000
command_timeout_us = 100000

[subsystems.top.motors.top]
can_id = 10
[subsystems.top.digital_inputs.top_switch]
dio = 0
[subsystems.top.top]
tolerance_rot = 0.01
min_rot = 0.0
max_rot = 2.0
homing = "limit_switch"
limit_switch = "top_switch"
limit_switch_closed_reads = true
homing_v = 1.0
home_rot = 2.0
home_samples = 2
home_margin_rot = 0.25
homing_timeout_us = 500000
homing_stall_rps = 0.05
homing_stall_us = 200000
)";
  for (const double raw_rot : {4.75, std::nextafter(4.75, 0.0)}) {
    const bool stuck = raw_rot < 4.75;
    SCOPED_TRACE(stuck ? "past the margin" : "at the margin");
    Rig top{"top", kToml};
    top.SetMotor(5.0);
    top.hw.set_digital_input("top", "top_switch", true);  // closed
    top.Start();
    top.Drive(1.0, 20ms);
    ASSERT_TRUE(top.mech().homed());
    top.SetMotor(raw_rot);  // the switch still closed
    top.Drive(1.0, 20ms);
    if (stuck) {
      EXPECT_EQ(top.mech().fault(), PositionFault::kSwitchStuck);
      top.ExpectNeutral();
    } else {
      EXPECT_DOUBLE_EQ(top.mech().position_rot(), 1.75);
      EXPECT_EQ(top.mech().fault(), PositionFault::kNone);
      EXPECT_EQ(top.Applied().mode, Mode::kMotionMagic);
    }
  }
}

// A switch reading counts only while its sample is valid
// (DigitalInput::connected()). An input that stops answering, or a gateway
// still configuring, sends an invalid sample; SimHardware's reads false,
// which is closed for the carriage's normally open switch: it must not home
// the carriage where it is, an invalid reading breaks a run of closed ones
// as a disconnected motor ends a homing push's evidence, and on a homed
// carriage it is not a stuck switch.
// REQ-SAFE-36
TEST(PositionMechanism, LimitSwitchHomingIgnoresAnInvalidSwitchSample) {
  Rig carriage{"carriage"};
  carriage.SetMotor(1.0, -0.5);  // moving down: no stall
  carriage.hw.set_digital_input("carriage", "carriage_home", true);  // open
  carriage.Start();
  carriage.Drive(0.5, 30ms);
  carriage.ExpectHoming(-1.0);

  carriage.hw.set_connected("carriage", "carriage_home", false);
  carriage.Drive(0.5, 50ms);  // ten invalid "closed" readings; home_samples 2
  carriage.ExpectHoming(-1.0);
  EXPECT_EQ(carriage.mech().fault(), PositionFault::kNone);

  // Valid closed, invalid, valid closed: not two consecutive closed readings.
  // The node reads each State on its tick after SimHardware publishes it, so
  // these ticks read: invalid, valid closed, invalid twice, valid closed.
  carriage.hw.set_digital_input("carriage", "carriage_home", false);  // closed
  carriage.hw.set_connected("carriage", "carriage_home", true);
  carriage.Drive(0.5, 5ms);
  carriage.hw.set_connected("carriage", "carriage_home", false);
  carriage.Drive(0.5, 10ms);
  carriage.hw.set_connected("carriage", "carriage_home", true);
  carriage.Drive(0.5, 10ms);
  carriage.ExpectHoming(-1.0);
  carriage.Drive(0.5, 5ms);  // the second consecutive valid closed reading
  EXPECT_NEAR(carriage.mech().position_rot(), 0.0, 1e-9);  // the frame
  EXPECT_FALSE(carriage.mech().homed());  // still moving: it settles first
  carriage.SetMotor(1.0);                 // at rest, read on the next tick
  carriage.Drive(0.5, 15ms);              // then home_samples (2) slow readings
  ASSERT_TRUE(carriage.mech().homed());

  // Homed and 0.5 into its travel, the switch open, then invalid.
  carriage.SetMotor(1.5);
  carriage.hw.set_digital_input("carriage", "carriage_home", true);
  carriage.Drive(0.5, 20ms);
  EXPECT_EQ(carriage.mech().phase(), PositionPhase::kAtGoal);
  carriage.hw.set_connected("carriage", "carriage_home", false);
  carriage.Drive(0.5, 20ms);
  EXPECT_EQ(carriage.mech().fault(), PositionFault::kNone);
  EXPECT_EQ(carriage.mech().phase(), PositionPhase::kAtGoal);
  EXPECT_EQ(carriage.Applied().mode, Mode::kMotionMagic);
}

// Absolute homing takes the frame from the CANcoder (scaled, offset) without
// moving, waits while it is disconnected, and takes it again after a device
// reset drops the zero.
// REQ-SAFE-36
TEST(PositionMechanism, AbsoluteHomingFollowsTheCancoderAcrossAReset) {
  Rig wrist{"wrist"};
  wrist.SetMotor(5.0);
  wrist.hw.set_cancoder("wrist", "angle", 0.1, 0.0);
  wrist.hw.set_connected("wrist", "angle", false);
  wrist.Start();
  wrist.Drive(0.35, 20ms);
  EXPECT_EQ(wrist.mech().phase(), PositionPhase::kUnhomed);
  wrist.ExpectNeutral();

  wrist.hw.set_connected("wrist", "angle", true);
  wrist.Drive(0.35, 20ms);
  EXPECT_TRUE(wrist.mech().homed());
  EXPECT_NEAR(wrist.mech().position_rot(), 0.35, 1e-9);
  EXPECT_EQ(wrist.Applied().mode, Mode::kMotionMagic);
  EXPECT_NEAR(wrist.Applied().demand, 5.0, 1e-9);  // raw frame

  // The TalonFX resets: its count restarts at 1.0 where it is.
  wrist.hw.reset_device("wrist", "wrist");
  wrist.SetMotor(1.0);
  wrist.Drive(0.35, 40ms);
  EXPECT_TRUE(wrist.mech().homed());
  EXPECT_EQ(wrist.Applied().mode, Mode::kMotionMagic);
  EXPECT_NEAR(wrist.Applied().demand, 1.0, 1e-9);
}

// The CANcoder's reading scales by absolute_rot_per_sensor_rot into the
// frame: sensor * ratio + absolute_offset_rot. A wrist geared so its
// CANcoder turns twice per wrist turn (ratio 0.5) reading 0.1 is at
// 0.1 * 0.5 + 0.25 = 0.30; one whose CANcoder turns the other way, 1.5 wrist
// turns per sensor turn (ratio -1.5), is at 0.1 * -1.5 + 0.25 = 0.10. The
// motor reads raw 5.0 there, so a goal of 0.35 is raw 5.0 + 0.35 - frame.
// REQ-SAFE-36
TEST(PositionMechanism, AbsoluteHomingScalesTheCancoderIntoTheFrame) {
  struct Row {
    const char* ratio;
    const char* travel;  // min_rot, max_rot, absolute_margin_rot
    double frame_rot;
  };
  for (const Row& row : {
           Row{"0.5",
               "min_rot = 0.05\nmax_rot = 0.45\nabsolute_margin_rot = 0.02",
               0.30},
           Row{"-1.5",
               "min_rot = 0.0\nmax_rot = 0.5\nabsolute_margin_rot = 0.05",
               0.10},
       }) {
    SCOPED_TRACE(row.ratio);
    const std::string toml = std::string{R"(
[robot]
period_us = 5000
command_timeout_us = 100000

[subsystems.wrist.motors.wrist]
can_id = 8
[subsystems.wrist.sensors.angle]
type = "CANcoder"
can_id = 9
[subsystems.wrist.wrist]
tolerance_rot = 0.01
homing = "absolute"
absolute_sensor = "angle"
absolute_offset_rot = 0.25
absolute_rot_per_sensor_rot = )"} +
                             row.ratio + "\n" + row.travel + "\n";
    Rig wrist{"wrist", toml};
    wrist.SetMotor(5.0);
    wrist.hw.set_cancoder("wrist", "angle", 0.1, 0.0);
    wrist.Start();
    wrist.Drive(0.35, 20ms);
    ASSERT_TRUE(wrist.mech().homed());
    EXPECT_NEAR(wrist.mech().position_rot(), row.frame_rot, 1e-9);
    EXPECT_EQ(wrist.Applied().mode, Mode::kMotionMagic);
    EXPECT_NEAR(wrist.Applied().demand, 5.0 + 0.35 - row.frame_rot, 1e-9);
  }
}

// REQ-SAFE-05: absolute homing pairs the motor's position with the
// CANcoder's, so it takes the frame only from samples acquired within
// RezeroAgeBound (10 ms at 200 Hz) of each other, that bound included. With
// the CANcoder 10.001 ms behind the motor (late, yet valid at the gateway) a
// wrist turning at 1 rot/s would take a frame 0.01 rot off: it stays unhomed
// and neutral, and homes once the samples are 10 ms apart.
// REQ-SAFE-36
TEST(PositionMechanism, AbsoluteHomingWaitsForAlignedSamples) {
  Rig wrist{"wrist"};
  wrist.SetMotor(5.0, 1.0);
  wrist.hw.set_cancoder("wrist", "angle", 0.1, 1.0, 10'001, 0);
  wrist.Start();
  wrist.Drive(0.35, 80ms);  // the bridge's clock mapping converges in it
  EXPECT_EQ(wrist.mech().phase(), PositionPhase::kUnhomed);
  wrist.ExpectNeutral();

  wrist.hw.set_cancoder("wrist", "angle", 0.1, 1.0, 10'000, 0);
  wrist.Drive(0.35, 20ms);
  EXPECT_TRUE(wrist.mech().homed());
  EXPECT_NEAR(wrist.mech().position_rot(), 0.35, 1e-9);
  EXPECT_EQ(wrist.Applied().mode, Mode::kMotionMagic);
}

// REQ-SAFE-05: absolute homing compares sample ages from the same latched
// State (position_age()), so it homes before the bridge's clock mapping
// converges, and refuses an unknown age (UINT32_MAX).
// REQ-SAFE-36
TEST(PositionMechanism,
     AbsoluteHomingBeforeClockMappingConvergesAndRefusesUnknownAge) {
  {
    Rig wrist{"wrist"};
    const auto& link = wrist.sim.node("wrist").extension<HardwareLink>();
    wrist.SetMotor(5.0, 1.0);
    wrist.hw.set_cancoder("wrist", "angle", 0.1, 1.0, 2'000, 0);
    wrist.Start();  // 10 ms: short of the 8 states the mapping needs
    ASSERT_FALSE(link.sample_time()) << "the mapping has converged already";
    EXPECT_TRUE(wrist.mech().homed());
    EXPECT_NEAR(wrist.mech().position_rot(), 0.35, 1e-9);
    wrist.Drive(0.35, 10ms);
    ASSERT_FALSE(link.sample_time()) << "the mapping has converged already";
    EXPECT_EQ(wrist.Applied().mode, Mode::kMotionMagic);
    EXPECT_NEAR(wrist.Applied().demand, 5.0, 1e-9);
  }
  {
    Rig wrist{"wrist"};
    wrist.SetMotor(5.0, 1.0);
    wrist.hw.set_cancoder("wrist", "angle", 0.1, 1.0, UINT32_MAX, 0);
    wrist.Start();
    wrist.Drive(0.35, 80ms);
    EXPECT_FALSE(wrist.mech().homed());
    EXPECT_EQ(wrist.mech().phase(), PositionPhase::kUnhomed);
    wrist.ExpectNeutral();

    wrist.hw.set_cancoder("wrist", "angle", 0.1, 1.0, 4'000, 0);
    wrist.Drive(0.35, 20ms);
    EXPECT_TRUE(wrist.mech().homed());
    EXPECT_NEAR(wrist.mech().position_rot(), 0.35, 1e-9);
  }
}

// A goal short of the target that stops moving faults (stall), latched
// neutral; a stale link does not clear it, a Driver Station disable does.
// REQ-SAFE-36
TEST(PositionMechanism, StallFaultLatchesUntilTheDriverStationDisables) {
  Rig lift{"lift"};
  lift.Start();
  lift.Drive(1.0, 150ms);  // the motor never moves (velocity 0)
  EXPECT_EQ(lift.mech().phase(), PositionPhase::kMoving);
  EXPECT_EQ(lift.Applied().mode, Mode::kMotionMagic);
  lift.Drive(1.0, 100ms);
  EXPECT_EQ(lift.mech().phase(), PositionPhase::kFaulted);
  EXPECT_EQ(lift.mech().fault(), PositionFault::kStall);
  lift.ExpectNeutral();

  lift.hw.lose_states(30);  // robot_enabled false for 150 ms
  lift.Drive(1.0, 250ms);
  EXPECT_EQ(lift.mech().fault(), PositionFault::kStall);
  lift.ExpectNeutral();

  lift.hw.set_driver_station(DsPacket(ds::kTeleop));  // disabled
  lift.sim.step(20ms);
  lift.hw.set_driver_station(DsPacket(ds::kEnabled | ds::kTeleop));
  lift.sim.step(10ms);
  EXPECT_EQ(lift.mech().fault(), PositionFault::kNone);
  lift.Drive(1.0, 20ms);
  EXPECT_EQ(lift.Applied().mode, Mode::kMotionMagic);
}

// clear_fault() called inside update() clears a latched fault without
// disabling the Driver Station, returning the mechanism to driving.
// REQ-SAFE-36
TEST(PositionMechanism, ClearFaultInsideUpdateResumesDrivingWhileEnabled) {
  struct ClearableNode {
    explicit ClearableNode(Node& node)
        : mech{node, node.name()}, target{node} {}
    void update() {
      if (clear_next) {
        mech.clear_fault();
        clear_next = false;
      }
      if (const control::PositionTarget* t = target.get()) {
        mech.set_goal(t->position_rot(), t->feedforward_v());
      } else {
        mech.stop();
      }
      mech.update();
    }
    PositionMechanism mech;
    Target<control::PositionTarget> target;
    bool clear_next = false;
  };
  Rig<ClearableNode> lift{"lift"};
  lift.Start();
  lift.Drive(1.0, 250ms);  // stalls (velocity 0) past stall_time_us (200 ms)
  ASSERT_EQ(lift.mech().phase(), PositionPhase::kFaulted);
  ASSERT_EQ(lift.mech().fault(), PositionFault::kStall);
  lift.ExpectNeutral();

  lift.node.clear_next = true;
  lift.Drive(1.0, 20ms);  // stays enabled throughout
  EXPECT_FALSE(lift.node.clear_next);
  EXPECT_EQ(lift.mech().fault(), PositionFault::kNone);
  EXPECT_EQ(lift.mech().phase(), PositionPhase::kMoving);
  EXPECT_EQ(lift.Applied().mode, Mode::kMotionMagic);
  EXPECT_DOUBLE_EQ(lift.Applied().demand, 1.0);
}

// A goal not reached within move_timeout_us faults, even while the motor
// keeps moving (no stall).
// REQ-SAFE-36
TEST(PositionMechanism, MoveTimeoutFaults) {
  Rig lift{"lift"};
  lift.SetMotor(0.2, 1.0);  // moving, never arriving
  lift.Start();
  lift.Drive(1.5, 900ms);
  EXPECT_EQ(lift.mech().phase(), PositionPhase::kMoving);
  lift.Drive(1.5, 200ms);
  EXPECT_EQ(lift.mech().fault(), PositionFault::kMoveTimeout);
  lift.ExpectNeutral();
}

// A fault drives nothing from the tick that raises it: kStall and
// kMoveTimeout are found after the tick's goal went to the motor, and the
// request that tick flushes is neutral, not one more push at the goal.
// REQ-SAFE-36
TEST(PositionMechanism, TheFaultingTickSendsNeutral) {
  struct Case {
    const char* name;
    double velocity_rps;  // 0: stalls after 200 ms; 1: times out after 1 s
    PositionFault fault;
  };
  for (const Case& c :
       {Case{"stall", 0.0, PositionFault::kStall},
        Case{"move timeout", 1.0, PositionFault::kMoveTimeout}}) {
    SCOPED_TRACE(c.name);
    Rig lift{"lift"};
    lift.SetMotor(0.2, c.velocity_rps);
    lift.Start();
    for (int tick = 0; tick < 300; ++tick) {
      lift.Drive(1.5, 5ms);
      if (lift.mech().fault() != PositionFault::kNone) break;
      ASSERT_EQ(lift.hw.motor_request("lift", "lift").mode, Mode::kMotionMagic)
          << "tick " << tick;
    }
    ASSERT_EQ(lift.mech().fault(), c.fault);
    EXPECT_EQ(lift.hw.motor_request("lift", "lift").mode, Mode::kNeutral);
  }
}

// Holding at goal (via set_goal() or hold()) past move_timeout_us refreshes the
// move timer while in tolerance: a bump past tolerance_rot does not fault on
// the perturbation tick, recovers if returned within move_timeout_us, and still
// faults with kMoveTimeout if held away for a full move_timeout_us.
// REQ-SAFE-36
TEST(PositionMechanism, MoveTimeoutRefreshesWhileAtGoal) {
  for (const bool hold_mode : {false, true}) {
    SCOPED_TRACE(hold_mode ? "hold" : "set_goal");
    Rig lift{"lift"};
    lift.node.hold_mode = hold_mode;
    lift.SetMotor(1.0, 0.0);
    lift.Start();
    const double commanded = hold_mode ? 9.0 : 1.0;

    // Hold in tolerance longer than move_timeout_us (1000 ms).
    lift.Drive(commanded, 1200ms);
    ASSERT_EQ(lift.mech().phase(), PositionPhase::kAtGoal);
    ASSERT_EQ(lift.mech().fault(), PositionFault::kNone);
    ASSERT_DOUBLE_EQ(lift.Applied().demand, 1.0);

    // Perturb just past tolerance_rot (0.05) while moving (so stall cannot
    // trip): must not fault on the perturbation tick.
    lift.SetMotor(1.051, 1.0);
    lift.Drive(commanded, 10ms);  // 1st tick publishes 1.051; 2nd tick reads it
    ASSERT_DOUBLE_EQ(lift.mech().position_rot(), 1.051);
    EXPECT_EQ(lift.mech().fault(), PositionFault::kNone);
    EXPECT_EQ(lift.mech().phase(), PositionPhase::kMoving);
    EXPECT_EQ(lift.Applied().mode, Mode::kMotionMagic);
    EXPECT_DOUBLE_EQ(lift.Applied().demand, 1.0);

    // Stay outside tolerance briefly, then return within move_timeout_us:
    // recovers to kAtGoal without faulting.
    lift.Drive(commanded, 200ms);
    EXPECT_EQ(lift.mech().fault(), PositionFault::kNone);
    EXPECT_EQ(lift.mech().phase(), PositionPhase::kMoving);
    lift.SetMotor(1.0, 0.0);
    lift.Drive(commanded, 50ms);  // past at_goal_debounce_us (30 ms)
    EXPECT_EQ(lift.mech().fault(), PositionFault::kNone);
    EXPECT_EQ(lift.mech().phase(), PositionPhase::kAtGoal);

    // Perturb again and hold away for a full move_timeout_us (1000 ms): must
    // still fault with kMoveTimeout.
    lift.SetMotor(1.051, 1.0);
    lift.Drive(commanded, 900ms);
    EXPECT_EQ(lift.mech().fault(), PositionFault::kNone);
    EXPECT_EQ(lift.mech().phase(), PositionPhase::kMoving);
    lift.Drive(commanded, 150ms);
    EXPECT_EQ(lift.mech().fault(), PositionFault::kMoveTimeout);
    EXPECT_EQ(lift.mech().phase(), PositionPhase::kFaulted);
    lift.ExpectNeutral();
  }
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
// 0.25 rot (gravity_zero_rot) on gain slot 1, a pivot on plain position
// control in slot 2, and a hoist that stalls only at 20 A or more.
constexpr const char* kParamsToml = R"(
[robot]
period_us = 5000
command_timeout_us = 100000

[subsystems.tilt.motors.tilt]
can_id = 1
feedback = "RemoteCANcoder"
feedback_sensor = "tilt_cc"
position_frame = "absolute"
[subsystems.tilt.sensors.tilt_cc]
type = "CANcoder"
can_id = 2
[subsystems.tilt.tilt]
tolerance_rot = 0.01
gravity = "arm"
gravity_v = 1.0
gravity_zero_rot = 0.25
slot = 1

[subsystems.pivot.motors.pivot]
can_id = 3
feedback = "RemoteCANcoder"
feedback_sensor = "pivot_cc"
position_frame = "absolute"
[subsystems.pivot.sensors.pivot_cc]
type = "CANcoder"
can_id = 4
[subsystems.pivot.pivot]
tolerance_rot = 0.01
control = "position"
slot = 2

[subsystems.hoist.motors.hoist]
can_id = 5
feedback = "RemoteCANcoder"
feedback_sensor = "hoist_cc"
position_frame = "absolute"
[subsystems.hoist.sensors.hoist_cc]
type = "CANcoder"
can_id = 6
[subsystems.hoist.hoist]
tolerance_rot = 0.05
stall_time_us = 200000
stall_velocity_rps = 0.05
stall_current_a = 20.0
)";

// gravity_zero_rot is where the arm is level with gravity_v up: the
// feedforward is gravity_v * cos(2 pi (position - gravity_zero_rot)), so
// with gravity_zero_rot = 0.25 it is +1 at 0.25, 0 at 0.0 and 0.5, and -1 at
// 0.75.
// REQ-DEV-48
TEST(PositionMechanism, ArmGravityCountsFromGravityZero) {
  Rig tilt{"tilt", kParamsToml};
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
  Rig tilt{"tilt", kParamsToml};
  tilt.Start();
  tilt.Drive(0.2, 20ms);
  EXPECT_EQ(tilt.Applied().mode, Mode::kMotionMagic);
  EXPECT_EQ(tilt.Applied().slot, 1);

  Rig pivot{"pivot", kParamsToml};
  pivot.Start();
  pivot.Drive(0.2, 20ms);
  EXPECT_EQ(pivot.Applied().mode, Mode::kPosition);
  EXPECT_EQ(pivot.Applied().slot, 2);
}

// A stall needs stator current at or above stall_current_a: a hoist short of
// its goal and not moving faults after stall_time_us at 20 A, and never at
// 19.9 A (the State carries current in tenths of an amp, so 19.9 is the
// largest current below 20 that reaches the node).
// REQ-SAFE-36
TEST(PositionMechanism, StallNeedsStallCurrent) {
  for (const double current_a : {19.9, 20.0}) {
    SCOPED_TRACE(current_a);
    Rig hoist{"hoist", kParamsToml};
    hoist.SetMotor(0.0, 0.0, current_a);
    hoist.Start();
    hoist.Drive(1.0, 300ms);
    if (current_a < 20.0) {
      EXPECT_EQ(hoist.mech().fault(), PositionFault::kNone);
      EXPECT_EQ(hoist.Applied().mode, Mode::kMotionMagic);
    } else {
      EXPECT_EQ(hoist.mech().fault(), PositionFault::kStall);
      hoist.ExpectNeutral();
    }
  }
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
    Sim sim = Sim::FromToml(slow_toml);
    auto& lift = sim.add<PositionNode>("lift");
    SimHardware hw{sim};
    hw.enable();
    hw.set_motor("lift", "lift", 1.0, 0.0);
    hw.set_driver_station(DsPacket(ds::kEnabled | ds::kTeleop));
    sim.step(10ms);
    const auto drive = [&](std::chrono::milliseconds duration) {
      for (auto t = 0ms; t < duration; t += 5ms) {
        PublishTarget(sim, "lift", "teleop", control::PositionTarget{1.0, 0.0});
        sim.step(5ms);
      }
    };
    drive(50ms);
    ASSERT_TRUE(lift.mech.at_goal());
    hw.set_motor("lift", "lift", 1.0, 0.0, age_us, 0);
    drive(10ms);
    EXPECT_EQ(lift.mech.at_goal(), expected);
    EXPECT_TRUE(lift.mech.driving());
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

// hold() keeps the position it had when the hold began, not where the
// mechanism drifts to; a new hold starts from the new position, whether the
// last one ended in neutral or in a goal (a hold after a move holds where the
// move left the arm, never where the earlier hold was).
// REQ-SAFE-36
TEST(PositionMechanism, HoldLatchesThePositionAtTheStart) {
  Rig arm{"arm"};
  arm.node.hold_mode = true;
  arm.SetMotor(0.3);
  arm.Start();
  arm.Drive(9.0, 20ms);  // the goal is ignored while holding
  EXPECT_DOUBLE_EQ(arm.Applied().demand, 0.3);
  arm.SetMotor(0.32);
  arm.Drive(9.0, 20ms);
  EXPECT_DOUBLE_EQ(arm.Applied().demand, 0.3);
  arm.sim.step(150ms);  // stale: neutral, the hold ends
  arm.ExpectNeutral();
  arm.Drive(9.0, 20ms);
  EXPECT_DOUBLE_EQ(arm.Applied().demand, 0.32);

  // Hold, a goal, hold again: every tick live, none neutral.
  arm.node.hold_mode = false;
  arm.SetMotor(0.6);
  arm.Drive(0.6, 20ms);
  ASSERT_EQ(arm.Applied().mode, Mode::kMotionMagic);
  ASSERT_DOUBLE_EQ(arm.Applied().demand, 0.6);
  arm.node.hold_mode = true;
  arm.Drive(9.0, 20ms);
  EXPECT_EQ(arm.Applied().mode, Mode::kMotionMagic);
  EXPECT_DOUBLE_EQ(arm.Applied().demand, 0.6) << "held the earlier hold's";
}

// A hold latched before a node stall is a position the node saw; what the
// arm did during the stall it did not see. Only a gap longer than the
// node's owner timeout (50 ms: a 5 ms period under a 100 ms command
// timeout) lets the bridge send the arm neutral, so only after one does the
// first tick back hold where the arm is, when that is more than
// tolerance_rot (0.01) from the latch, as a hold after a neutral spell
// does, rather than driving it back to where it was; within tolerance it
// keeps the latch. Through a shorter gap the bridge held the arm, so the
// latch stands however far the arm reads from it. The arm holds 0.3, then
// reads `arm_rot` on the first tick after a pause of `pause`: 10 ms (two
// periods), 45 ms and 50 ms (exactly the owner timeout) keep the latch;
// 55 ms (one tick past it) re-latches; a 150 ms stall, which the bridge
// ended in neutral, re-latches and holds there on the ticks after.
// REQ-SAFE-36
TEST(PositionMechanism, HoldAfterANodeStallHoldsWhereTheArmIs) {
  struct Row {
    std::chrono::milliseconds pause;
    double arm_rot;
    bool bridge_neutralizes;
    double held_rot;
  };
  for (const Row& row :
       {Row{10ms, 0.2, false, 0.3}, Row{45ms, 0.2, false, 0.3},
        Row{50ms, 0.2, false, 0.3}, Row{55ms, 0.2, false, 0.2},
        Row{55ms, 0.295, false, 0.3}, Row{150ms, 0.2, true, 0.2}}) {
    SCOPED_TRACE(::testing::Message() << "pause " << row.pause.count()
                                      << " ms, arm at " << row.arm_rot);
    Rig arm{"arm"};
    arm.node.hold_mode = true;
    arm.SetMotor(0.3);
    arm.Start();
    arm.Drive(9.0, 20ms);
    ASSERT_DOUBLE_EQ(arm.Applied().demand, 0.3);
    const bool neutral = PauseNode(arm, row.pause, 9.0, [&](auto t) {
      if (t == 0ms) arm.SetMotor(row.arm_rot);
    });
    EXPECT_EQ(neutral, row.bridge_neutralizes);
    EXPECT_EQ(arm.Applied().mode, Mode::kMotionMagic);
    EXPECT_DOUBLE_EQ(arm.Applied().demand, row.held_rot)
        << "first tick back, arm at " << arm.mech().position_rot();
    arm.Drive(9.0, 10ms);
    EXPECT_DOUBLE_EQ(arm.Applied().demand, row.held_rot) << "two ticks later";
  }
}

// A node whose ticks land persistently 45 ms apart, past two periods but
// within its 50 ms owner timeout, as an overrunning node's do, is held by
// the bridge throughout. Its hold keeps the latch although the arm sits
// 0.02 rot below the demand, twice tolerance_rot (gravity against a
// position hold with no integral term): re-latching where the arm reads on
// each tick would walk the latch, and the arm with it, down its travel by
// that error every tick.
// REQ-SAFE-36
TEST(PositionMechanism, HoldUnderPersistentTickGapsKeepsItsLatch) {
  constexpr double kHoldErrorRot = 0.02;
  Rig arm{"arm"};
  arm.node.hold_mode = true;
  arm.SetMotor(0.3);
  arm.Start();
  arm.Drive(9.0, 20ms);
  ASSERT_DOUBLE_EQ(arm.Applied().demand, 0.3);
  for (int tick = 0; tick < 100; ++tick) {
    const double sagged_rot = arm.Applied().demand - kHoldErrorRot;
    EXPECT_FALSE(PauseNode(arm, 45ms, 9.0, [&](auto t) {
      if (t == 0ms) arm.SetMotor(sagged_rot);
    }));
    ASSERT_DOUBLE_EQ(arm.Applied().demand, 0.3) << "tick " << tick;
  }
}

// Ticks that land persistently 60 ms apart, past the 50 ms owner timeout,
// end every gap in the bridge's neutral, so the hold is taken again where
// the turret reads whenever that is more than tolerance_rot (0.01) from
// the latch: with the turret 0.03 short of its demand on each tick back
// (steady-state error plus sag), the latch walks by 0.03 a tick, the way
// it sags, and stops at min_rot (-0.75). It never holds past where the
// turret reads nor outside the travel. A stated limit (README.md, hold()).
// REQ-SAFE-36
TEST(PositionMechanism,
     HoldUnderPersistentGapsPastTheOwnerTimeoutWalksByItsError) {
  constexpr double kHoldErrorRot = 0.03;
  constexpr double kMinRot = -0.75;
  Rig turret{"turret"};
  turret.node.hold_mode = true;
  turret.SetMotor(-0.6);
  turret.Start();
  turret.Drive(0.0, 20ms);
  ASSERT_DOUBLE_EQ(turret.Applied().demand, -0.6);
  for (int tick = 0; tick < 10; ++tick) {
    SCOPED_TRACE(::testing::Message() << "tick " << tick);
    const double reads_rot = turret.Applied().demand - kHoldErrorRot;
    EXPECT_TRUE(PauseNode(turret, 60ms, 0.0, [&](auto t) {
      if (t == 0ms) turret.SetMotor(reads_rot);
    }));
    ASSERT_EQ(turret.Applied().mode, Mode::kMotionMagic);
    EXPECT_DOUBLE_EQ(turret.Applied().demand, std::max(reads_rot, kMinRot));
  }
  EXPECT_DOUBLE_EQ(turret.Applied().demand, kMinRot);
}

// HardwareLink::output_interruptions() reports a gateway neutral even with
// no node tick gap past the owner timeout: States are lost for 70 ms, so the
// arm's requests keep observing the last delivered one, t0, while it is under
// command_timeout_us old and the robot reads enabled; the arm then pauses
// 45 ms, within its 50 ms owner timeout. The gateway neutralizes every output
// when the command's observation is 100 ms old, at t0 + 100 ms, inside the
// pause, advancing the epoch while the arm sags to 0.2. On the tick back,
// output_interruptions() has advanced, so hold() re-latches at 0.2.
// REQ-SAFE-36
TEST(PositionMechanism, HoldRelatchesAfterAGatewayNeutralInAGap) {
  Rig arm{"arm"};
  arm.node.hold_mode = true;
  arm.SetMotor(0.3);
  arm.Start();
  arm.Drive(9.0, 20ms);
  ASSERT_DOUBLE_EQ(arm.Applied().demand, 0.3);
  arm.hw.lose_states(14);
  arm.Drive(9.0, 60ms);
  ASSERT_TRUE(robot_enabled(arm.sim.node("arm")));
  ASSERT_EQ(arm.Applied().mode, Mode::kMotionMagic);
  EXPECT_TRUE(PauseNode(arm, 45ms, 9.0, [&](auto t) {
    if (t == 35ms) arm.SetMotor(0.2);  // from the neutral on
  }));
  arm.Drive(9.0, 10ms);
  EXPECT_DOUBLE_EQ(arm.mech().position_rot(), 0.2);
  EXPECT_EQ(arm.Applied().mode, Mode::kMotionMagic);
  EXPECT_DOUBLE_EQ(arm.Applied().demand, 0.2) << "re-latched at the sagged arm";
}

// Another owner's stale observation expires the gateway's merged command
// (bumping the epoch) with no tick gap at arm at all: arm and lift both hold;
// States are lost for 70 ms, and lift pauses within its owner timeout right
// after a request observing t0, so the bridge keeps it merged. At t0 + 100 ms
// the gateway neutralizes every output and arm sags to 0.2; on its next tick
// arm sees output_interruptions() advance and re-latches at 0.2.
// REQ-SAFE-36
TEST(PositionMechanism, HoldRelatchesAfterAnotherOwnersNeutral) {
  Sim sim = Sim::FromToml(kRobotToml);
  auto& arm = sim.add<PositionNode>("arm");
  auto& lift = sim.add<PositionNode>("lift");
  SimHardware hw{sim};
  hw.enable();
  arm.hold_mode = true;
  lift.hold_mode = true;
  hw.set_motor("arm", "arm", 0.3, 0);
  hw.set_motor("lift", "lift", 1.0, 0);
  hw.set_driver_station(DsPacket(ds::kEnabled | ds::kTeleop));
  sim.step(10ms);
  const auto drive = [&](std::chrono::milliseconds duration) {
    for (auto t = 0ms; t < duration; t += 5ms) {
      PublishTarget(sim, "arm", "teleop", control::PositionTarget{9.0, 0.0});
      PublishTarget(sim, "lift", "teleop", control::PositionTarget{9.0, 0.0});
      sim.step(5ms);
    }
  };
  drive(20ms);
  ASSERT_DOUBLE_EQ(hw.applied_motor("arm", "arm").demand, 0.3);
  hw.lose_states(14);
  drive(55ms);
  sim.pause("lift", 50ms);
  bool arm_neutral = false;
  for (auto t = 0ms; t < 60ms; t += 5ms) {
    if (t == 40ms) hw.set_motor("arm", "arm", 0.2, 0);  // the neutral on
    drive(5ms);
    arm_neutral |= hw.applied_motor("arm", "arm").mode == Mode::kNeutral;
  }
  EXPECT_TRUE(arm_neutral);
  drive(10ms);
  EXPECT_DOUBLE_EQ(arm.mech.position_rot(), 0.2);
  EXPECT_EQ(hw.applied_motor("arm", "arm").mode, Mode::kMotionMagic);
  EXPECT_DOUBLE_EQ(hw.applied_motor("arm", "arm").demand, 0.2)
      << "re-latched at the sagged arm";
}

// Huge finite goals with wrap_rot < 1 must not overflow wrap() into NaN/Inf.
// REQ-SAFE-36
TEST(PositionMechanism, WrapHandlesHugeFiniteGoalWithoutOverflow) {
  constexpr const char* kSmallWrapToml = R"(
[robot]
period_us = 5000
command_timeout_us = 100000

[subsystems.turret.motors.turret]
can_id = 1
feedback = "RemoteCANcoder"
feedback_sensor = "turret_cc"
position_frame = "absolute"
[subsystems.turret.sensors.turret_cc]
type = "CANcoder"
can_id = 2
[subsystems.turret.turret]
tolerance_rot = 0.005
wrap_rot = 0.1
min_rot = -0.075
max_rot = 0.075
)";
  Sim sim = Sim::FromToml(kSmallWrapToml);
  auto& node = sim.add<PositionNode>("turret");
  SimHardware hw{sim};
  hw.enable();
  hw.set_driver_station(DsPacket(ds::kEnabled | ds::kTeleop));
  hw.set_motor("turret", "turret", 0.0, 0.0);
  sim.step(10ms);

  for (const double huge_goal : {1e308, -1e308}) {
    SCOPED_TRACE(huge_goal);
    for (int i = 0; i < 4; ++i) {
      PublishTarget(sim, "turret", "teleop",
                    control::PositionTarget{huge_goal, 0.0});
      sim.step(5ms);
    }
    EXPECT_TRUE(node.mech.driving());
    EXPECT_TRUE(std::isfinite(node.mech.goal_rot()));
    EXPECT_GE(node.mech.goal_rot(), -0.075);
    EXPECT_LE(node.mech.goal_rot(), 0.075);
    const hardware::MotorRequest applied = hw.applied_motor("turret", "turret");
    EXPECT_EQ(applied.mode, Mode::kMotionMagic);
    EXPECT_DOUBLE_EQ(applied.demand, node.mech.goal_rot());
  }
}

// Non-finite motor position (e.g. offset subtraction overflow) must neither
// latch into hold() nor pass home()'s frame-jump check.
// REQ-SAFE-36
TEST(PositionMechanism, NonFinitePositionDoesNotLatchHoldOrPassHomeFrameJump) {
  {
    SCOPED_TRACE("hold with non-finite position_rot_ stays neutral");
    Rig wrist{"wrist"};
    wrist.SetMotor(-1e308);
    wrist.hw.set_cancoder("wrist", "angle", 0.0, 0.0);
    wrist.Start();
    ASSERT_TRUE(wrist.mech().homed());

    wrist.SetMotor(1e308);  // 1e308 - (-1e308) = +inf in software frame
    wrist.sim.step(10ms);   // let SimHardware publish +inf and the node read it
    ASSERT_FALSE(std::isfinite(wrist.mech().position_rot()));
    // Both hold() and set_goal() stay neutral on non-finite position feedback.
    wrist.Drive(0.25, 20ms);
    wrist.ExpectNeutral();
    wrist.node.hold_mode = true;
    wrist.Drive(0.25, 20ms);
    wrist.ExpectNeutral();
  }
  {
    SCOPED_TRACE("stall homing rejects non-finite position_rot_ frame jump");
    Rig hood{"hood"};
    hood.SetMotor(-1e308, 0.0, 30.0);
    hood.Start();
    hood.Drive(0.5, 300ms);  // homes at raw -1e308 -> offset = -1e308
    ASSERT_TRUE(hood.mech().homed());

    // Device reset drops zeroed() while keeping position_offset = -1e308.
    hood.hw.reset_device("hood", "hood");
    hood.SetMotor(1e308, 0.0,
                  30.0);  // 1e308 - (-1e308) = +inf; inf - inf = NaN
    hood.Drive(0.5, 300ms);
    EXPECT_FALSE(hood.mech().homed());
  }
}

// On a wrapped mechanism, hold() clamps the physical position to [min_rot,
// max_rot] without wrapping it across a full turn, both after overshooting a
// limit and when back-driven past half a turn during an active hold.
// REQ-SAFE-36
TEST(PositionMechanism, HoldOnWrappedTurretClampsWithoutWrappingAcrossTurns) {
  {
    SCOPED_TRACE("overshoot past max_rot holds at max_rot, not max_rot - wrap");
    Rig turret{"turret"};
    turret.SetMotor(0.78);  // 0.03 rot past max_rot (0.75)
    turret.Start();
    turret.node.hold_mode = true;
    turret.Drive(0.0, 20ms);
    EXPECT_EQ(turret.Applied().mode, Mode::kMotionMagic);
    EXPECT_NEAR(turret.Applied().demand, 0.75, 1e-9);
    EXPECT_NEAR(turret.mech().goal_rot(), 0.75, 1e-9);
  }
  {
    SCOPED_TRACE("back-drive past half a turn keeps the original held stop");
    Rig turret{"turret"};
    turret.SetMotor(-0.5);
    turret.Start();
    turret.node.hold_mode = true;
    turret.Drive(0.0, 20ms);
    ASSERT_NEAR(turret.Applied().demand, -0.5, 1e-9);
    turret.SetMotor(0.1);  // pushed 0.6 rot (> wrap_rot / 2)
    turret.Drive(0.0, 20ms);
    EXPECT_NEAR(turret.Applied().demand, -0.5, 1e-9);
    EXPECT_NEAR(turret.mech().goal_rot(), -0.5, 1e-9);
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
    constexpr const char* kHugeSectorToml = R"(
[robot]
period_us = 5000
command_timeout_us = 100000
[subsystems.sector.motors.sector]
can_id = 1
feedback = "RemoteCANcoder"
feedback_sensor = "sector_cc"
position_frame = "absolute"
[subsystems.sector.sensors.sector_cc]
type = "CANcoder"
can_id = 2
[subsystems.sector.sector]
tolerance_rot = 0.01
wrap_rot = 1.0e308
min_rot = 1.2e308
max_rot = 1.6e308
)";
    Sim sim = Sim::FromToml(kHugeSectorToml);
    auto& node = sim.add<PositionNode>("sector");
    SimHardware hw{sim};
    hw.enable();
    hw.set_motor("sector", "sector", 1.2e308, 0.0);
    hw.set_driver_station(DsPacket(ds::kEnabled | ds::kTeleop));
    sim.step(10ms);
    for (int i = 0; i < 4; ++i) {
      PublishTarget(sim, "sector", "teleop",
                    control::PositionTarget{1.0e308, 0.0});
      sim.step(5ms);
    }
    EXPECT_TRUE(node.mech.driving());
    EXPECT_DOUBLE_EQ(node.mech.goal_rot(), 1.2e308);
  }
}

// A stuck limit switch latched in kFaulted must never rezero the motor after a
// device reset drops motor.zeroed(): otherwise a subsequent clear_fault() or
// Driver Station disable/re-enable would enter kReady with a false zero
// mid-travel instead of re-homing.
// REQ-SAFE-36
TEST(PositionMechanism,
     SwitchStuckFaultDoesNotRezeroMidTravelAfterDeviceReset) {
  struct InspectNode {
    explicit InspectNode(Node& node)
        : mech{node, node.name()}, motor{node, node.name()}, target{node} {}
    void update() {
      if (clear_next) {
        mech.clear_fault();
        clear_next = false;
      }
      if (const control::PositionTarget* t = target.get()) {
        mech.set_goal(t->position_rot(), t->feedforward_v());
      } else {
        mech.stop();
      }
      mech.update();
    }
    PositionMechanism mech;
    Motor motor;
    Target<control::PositionTarget> target;
    bool clear_next = false;
  };
  for (const bool use_ds_disable : {false, true}) {
    SCOPED_TRACE(use_ds_disable ? "ds_disable" : "clear_fault");
    Rig<InspectNode> carriage{"carriage"};
    carriage.SetMotor(1.0, 0.0);
    carriage.hw.set_digital_input("carriage", "carriage_home",
                                  false);  // closed
    carriage.Start();
    carriage.Drive(1.0, 20ms);  // home at raw 1.0 -> position_rot == 0.0
    ASSERT_TRUE(carriage.mech().homed());
    ASSERT_TRUE(carriage.node.motor.zeroed());

    // Move mid-travel (1.0 rot > home_margin_rot 0.2) with switch open.
    carriage.hw.set_digital_input("carriage", "carriage_home", true);
    carriage.SetMotor(2.0, 0.0);
    carriage.Drive(1.0, 20ms);
    ASSERT_EQ(carriage.mech().phase(), PositionPhase::kAtGoal);
    ASSERT_EQ(carriage.mech().fault(), PositionFault::kNone);

    // Switch shorts closed mid-travel -> latches kSwitchStuck.
    carriage.hw.set_digital_input("carriage", "carriage_home", false);
    carriage.Drive(1.0, 20ms);
    ASSERT_EQ(carriage.mech().phase(), PositionPhase::kFaulted);
    ASSERT_EQ(carriage.mech().fault(), PositionFault::kSwitchStuck);
    carriage.ExpectNeutral();

    // Motor resets while kSwitchStuck is latched and switch remains closed.
    carriage.hw.reset_device("carriage", "carriage");
    carriage.SetMotor(0.0, 0.0);
    // Step past restore (2 ticks) + home_samples (2 ticks) with extra margin.
    carriage.Drive(1.0, 50ms);
    EXPECT_EQ(carriage.mech().phase(), PositionPhase::kFaulted);
    EXPECT_EQ(carriage.mech().fault(), PositionFault::kSwitchStuck);
    EXPECT_FALSE(carriage.mech().homed());
    EXPECT_FALSE(carriage.node.motor.zeroed());
    carriage.ExpectNeutral();

    // Once the stuck switch is cleared and the fault is cleared (either via
    // clear_fault() or DS disable/re-enable), the mechanism must re-home
    // rather than skipping homing into kReady.
    carriage.hw.set_digital_input("carriage", "carriage_home", true);
    carriage.Drive(1.0, 10ms);  // let the open switch sample arrive
    if (use_ds_disable) {
      carriage.hw.set_driver_station(DsPacket(ds::kTeleop));
      carriage.sim.step(20ms);
      EXPECT_EQ(carriage.mech().fault(), PositionFault::kNone);
      EXPECT_EQ(carriage.mech().phase(), PositionPhase::kUnhomed);
      EXPECT_FALSE(carriage.mech().homed());
      EXPECT_FALSE(carriage.node.motor.zeroed());
      carriage.Start();
    } else {
      carriage.node.clear_next = true;
    }
    carriage.Drive(1.0, 20ms);
    EXPECT_EQ(carriage.mech().fault(), PositionFault::kNone);
    EXPECT_FALSE(carriage.node.motor.zeroed());
    carriage.ExpectHoming(-1.0);
  }
}

// clear_fault() inside update() while enabled restarts homing after
// kHomingTimeout (push and settle) and kHomingStall instead of immediately
// re-faulting on tick 1.
// REQ-SAFE-36
TEST(PositionMechanism, ClearFaultInsideUpdateRestartsHomingAfterHomingFaults) {
  struct ClearableNode {
    explicit ClearableNode(Node& node)
        : mech{node, node.name()}, target{node} {}
    void update() {
      if (clear_next) {
        mech.clear_fault();
        clear_next = false;
      }
      if (const control::PositionTarget* t = target.get()) {
        mech.set_goal(t->position_rot(), t->feedforward_v());
      } else {
        mech.stop();
      }
      mech.update();
    }
    PositionMechanism mech;
    Target<control::PositionTarget> target;
    bool clear_next = false;
  };
  {
    SCOPED_TRACE("kHomingTimeout during push");
    Rig<ClearableNode> hood{"hood"};
    hood.SetMotor(2.3, -0.5, 5.0);
    hood.Start();
    hood.Drive(0.5, 550ms);  // past homing_timeout_us (500 ms)
    ASSERT_EQ(hood.mech().phase(), PositionPhase::kFaulted);
    ASSERT_EQ(hood.mech().fault(), PositionFault::kHomingTimeout);
    hood.ExpectNeutral();

    hood.node.clear_next = true;
    hood.Drive(0.5, 20ms);  // stays enabled: fresh homing push, no re-fault
    EXPECT_FALSE(hood.node.clear_next);
    EXPECT_EQ(hood.mech().fault(), PositionFault::kNone);
    hood.ExpectHoming(-1.0);

    hood.SetMotor(2.0, 0.0, 30.0);  // reaches stop and stalls under load
    hood.Drive(0.5, 80ms);
    EXPECT_TRUE(hood.mech().homed());
    EXPECT_EQ(hood.mech().fault(), PositionFault::kNone);
    EXPECT_EQ(hood.Applied().mode, Mode::kPosition);
  }
  {
    SCOPED_TRACE("kHomingTimeout during settle");
    Rig<ClearableNode> carriage{"carriage"};
    carriage.SetMotor(1.0, -0.5);
    carriage.hw.set_digital_input("carriage", "carriage_home", true);
    carriage.Start();
    carriage.Drive(0.5, 30ms);
    carriage.hw.set_digital_input("carriage", "carriage_home", false);
    carriage.Drive(0.5, 550ms);  // switch sets frame; never comes to rest
    ASSERT_EQ(carriage.mech().phase(), PositionPhase::kFaulted);
    ASSERT_EQ(carriage.mech().fault(), PositionFault::kHomingTimeout);
    carriage.ExpectNeutral();

    // Still moving when clear_fault() runs while enabled: gets a fresh settle
    // timeout window instead of immediately re-faulting on tick 1.
    carriage.node.clear_next = true;
    carriage.Drive(0.5, 50ms);
    EXPECT_FALSE(carriage.node.clear_next);
    EXPECT_EQ(carriage.mech().fault(), PositionFault::kNone);
    EXPECT_EQ(carriage.mech().phase(), PositionPhase::kHoming);
    EXPECT_FALSE(carriage.mech().homed());
    carriage.ExpectNeutral();

    carriage.SetMotor(1.0, 0.0);  // comes to rest -> settles and drives goal
    carriage.Drive(0.5, 30ms);
    EXPECT_TRUE(carriage.mech().homed());
    EXPECT_EQ(carriage.mech().fault(), PositionFault::kNone);
    EXPECT_EQ(carriage.Applied().mode, Mode::kMotionMagic);
  }
  {
    SCOPED_TRACE("kHomingStall during limit-switch push");
    Rig<ClearableNode> carriage{"carriage"};
    carriage.SetMotor(1.0, 0.0);  // still while switch is open
    carriage.hw.set_digital_input("carriage", "carriage_home", true);
    carriage.Start();
    carriage.Drive(0.5, 250ms);  // past homing_stall_us (200 ms)
    ASSERT_EQ(carriage.mech().phase(), PositionPhase::kFaulted);
    ASSERT_EQ(carriage.mech().fault(), PositionFault::kHomingStall);
    carriage.ExpectNeutral();

    // Still at rest on tick 1 when clear_fault() runs while enabled: must
    // drive homing_v rather than re-faulting kHomingStall immediately.
    carriage.node.clear_next = true;
    carriage.Drive(0.5, 10ms);
    EXPECT_FALSE(carriage.node.clear_next);
    EXPECT_EQ(carriage.mech().fault(), PositionFault::kNone);
    carriage.ExpectHoming(-1.0);

    carriage.SetMotor(0.8, -0.5);  // frees up and moves to the switch
    carriage.Drive(0.5, 20ms);
    carriage.hw.set_digital_input("carriage", "carriage_home", false);
    carriage.SetMotor(0.5, 0.0);
    carriage.Drive(0.5, 30ms);
    EXPECT_TRUE(carriage.mech().homed());
    EXPECT_EQ(carriage.mech().fault(), PositionFault::kNone);
    EXPECT_EQ(carriage.Applied().mode, Mode::kMotionMagic);
  }
}

// 1-frame CAN/UDP latency jitter during a stall-homing push at 0.6 *
// max_velocity_rps (10 ms of real motion in a 5 ms node tick = 0.6 rot) must
// not trip the frame-jump check, reset push_since_, or cause a spurious
// kHomingTimeout.
// REQ-SAFE-36
TEST(PositionMechanism, StallHomingToleratesOneFrameLatencyJitterDuringPush) {
  {
    SCOPED_TRACE("1-frame State/UDP jitter at 0.6 * max_velocity_rps");
    Rig hood{"hood"};  // max_velocity_rps=100, timeout=500ms, min_push=200ms
    double pos = 25.0;
    hood.SetMotor(pos, -60.0, 5.0);
    hood.Start();
    // Push smoothly at 60 rps (0.3 rot / 5 ms) for 340 ms.
    for (int i = 0; i < 68; ++i) {
      pos -= 0.3;
      hood.SetMotor(pos, -60.0, 5.0);
      hood.Drive(0.5, 5ms);
    }
    ASSERT_EQ(hood.mech().phase(), PositionPhase::kHoming);

    // 1-frame UDP drop: the motor advances 2 periods (-0.6 rot in 10 ms at
    // 60 rps) before the next State arrives at the stop, stalled under load.
    // A false frame-jump reset here (at t ~ 350 ms) would wipe push_since_ and
    // travel, making homing wait homing_min_push_us (200 ms) past the 500 ms
    // timeout and spuriously fault kHomingTimeout.
    hood.hw.lose_states(1);
    pos -= 0.3;
    hood.SetMotor(pos, -60.0, 5.0);
    hood.Drive(0.5, 5ms);  // lost State: node sees previous position
    pos -= 0.3;
    hood.SetMotor(pos, 0.0, 30.0);  // arrives with 0.6 rot delta, at stop
    hood.Drive(0.5, 160ms);  // past homing_stall_us (50 ms) and past 500 ms
                             // total if push_since_ had been falsely reset
    EXPECT_TRUE(hood.mech().homed())
        << "phase " << static_cast<int>(hood.mech().phase()) << " fault "
        << static_cast<int>(hood.mech().fault());
    EXPECT_EQ(hood.mech().fault(), PositionFault::kNone);
    EXPECT_EQ(hood.Applied().mode, Mode::kPosition);
  }
  {
    SCOPED_TRACE("CAN sample-age drop at 0.6 * max_velocity_rps");
    Rig hood{"hood"};
    hood.hw.set_motor("hood", "hood", 5.0, -60.0, 15'000, 0, 0, 0, 5.0);
    hood.Start();
    hood.Drive(0.5, 20ms);
    ASSERT_EQ(hood.mech().phase(), PositionPhase::kHoming);

    // Next tick delivers a fresh sample (age 0 us) 20 ms of real motion after
    // the 15 ms-aged sample (-1.2 rot at 60 rps), hitting the stop under load.
    // 1.2 rot exceeds frame_jump_slack_ alone (100 rps * (5 ms + 5 ms) = 1.0
    // rot), so homing succeeds in 70 ms (< homing_min_push_us = 200 ms) only
    // because push_last_age_ credits the 15 ms sample-age drop and preserves
    // push_since_ and push_start_rot_.
    hood.hw.set_motor("hood", "hood", 3.8, 0.0, 0, 0, 0, 0, 30.0);
    hood.Drive(0.5, 70ms);
    EXPECT_TRUE(hood.mech().homed());
    EXPECT_EQ(hood.mech().fault(), PositionFault::kNone);
    EXPECT_EQ(hood.Applied().mode, Mode::kPosition);
  }
}

}  // namespace
}  // namespace talos::mechanisms
