// VelocityMechanism on a simulated robot (component tier): a node drives it
// from its teleop lane, as a robot node does, with SimHardware as the bridge.
//
// Node test matrix (//tools:check_node_matrix) for the library: 1, 2, 3, 7, 8,
// 9 and 12 below. n/a 4, 5, 6: released, never-sent and Driver-Station-lost
// lanes reach the library exactly as a stale one does, as stop(); the owning
// node's matrix covers its Target. n/a 10, 11: lane selection and
// generations are the owner's talos::Target.

#include "talOS/mechanisms/velocity_mechanism.h"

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
#include "talOS/driver_station/driver_station.h"
#include "talOS/hardware/messages.h"
#include "talOS/node/allocation_probe.h"
#include "talOS/node/testing.h"

namespace talos::mechanisms {
namespace {

using namespace std::chrono_literals;
using hardware::Mode;
using testing::DsPacket;
using testing::PublishTarget;
using testing::ReleaseTarget;
using testing::Sim;
using testing::SimHardware;
namespace ds = driver_station;

// Exit band: max(2, 0.1 * |goal|), 6 rps at 60. The gain slot is 2, not the
// default, so a request that dropped it would show. The neighbor's wheel stays
// connected, so a lost flywheel is the loss of one device, as on a robot,
// and only the mechanism's own feedback gate stops it; losing every device
// is the gateway's fault (SimHardwareTotalLoss), which disables the robot.
constexpr const char* kRobotToml = R"(
[robot]
period_us = 5000
command_timeout_us = 100000

[subsystems.shooter.motors.flywheel]
can_id = 1
max_velocity_rps = 80.0
[subsystems.shooter.flywheel]
at_speed_entry_rps = 2.0
at_speed_exit_frac = 0.1
at_speed_entry_tick_count = 3
spin_down_rps2 = 100.0
slot = 2

[subsystems.neighbor.motors.wheel]
can_id = 2
)";

// A robot node around one VelocityMechanism, driven by its teleop lane.
struct Shooter {
  explicit Shooter(Node& node)
      : flywheel{node, "flywheel"},
        target{node},
        link{&node.extension<HardwareLink>()},
        node{&node} {}
  void update() {
    link_age = link->age();  // the State this tick reads, for the tests
    tick_gap = node->now() - last_tick;
    last_tick = node->now();
    if (const control::VelocityTarget* t = target.get()) {
      flywheel.set_goal(t->velocity_rps(), t->feedforward_v());
    } else {
      flywheel.stop();
    }
    flywheel.update();
  }
  VelocityMechanism flywheel;
  Target<control::VelocityTarget> target;
  const HardwareLink* link;
  Node* node;
  Duration link_age{};
  Time last_tick{};
  Duration tick_gap{};  // since the previous update()
};

class VelocityMechanismTest : public ::testing::Test {
 protected:
  VelocityMechanismTest() {
    hw.enable();
    hw.set_driver_station(DsPacket(ds::kEnabled | ds::kTeleop));
    sim.step(10ms);
  }
  // The teleop lane, republished every 5 ms (one tick) for `duration`.
  void Drive(double velocity_rps, std::chrono::milliseconds duration,
             double feedforward_v = 0) {
    for (auto t = 0ms; t < duration; t += 5ms) {
      PublishTarget(sim, "shooter", "teleop",
                    control::VelocityTarget{velocity_rps, feedforward_v});
      sim.step(5ms);
    }
  }
  // Feedback, published before the next tick reads it.
  void SetVelocity(double velocity_rps) {
    hw.set_motor("shooter", "flywheel", 0.0, velocity_rps);
    sim.step(5ms);
  }
  hardware::MotorRequest Applied() const {
    return hw.applied_motor("shooter", "flywheel");
  }
  void ExpectNeutral() {
    EXPECT_EQ(Applied().mode, Mode::kNeutral);
    EXPECT_FALSE(flywheel().state().enabled());
    EXPECT_DOUBLE_EQ(flywheel().state().requested_rps(), 0.0);
    EXPECT_FALSE(flywheel().at_speed());
  }
  VelocityMechanism& flywheel() { return shooter.flywheel; }

  Sim sim = Sim::FromToml(kRobotToml);
  Shooter& shooter = sim.add<Shooter>("shooter");
  SimHardware hw{sim};
};

// A live goal drives the velocity loop with its feedforward on its
// configured gain slot and reaches at_speed.
// REQ-SAFE-37
TEST_F(VelocityMechanismTest, DrivesAtALiveLane) {
  hw.ideal_motors();
  Drive(60.0, 40ms, 1.5);
  EXPECT_EQ(Applied().mode, Mode::kVelocity);
  EXPECT_DOUBLE_EQ(Applied().demand, 60.0);
  EXPECT_DOUBLE_EQ(Applied().feedforward_v, 1.5);
  EXPECT_EQ(Applied().slot, 2) << "the configured gain slot";
  EXPECT_TRUE(flywheel().at_speed());
  const control::VelocityState state = flywheel().state();
  EXPECT_DOUBLE_EQ(state.velocity_rps(), 60.0);
  EXPECT_DOUBLE_EQ(state.requested_rps(), 60.0);
  EXPECT_TRUE(state.enabled());
  EXPECT_TRUE(state.connected());
}

// Goals clamp to the motor's own max_velocity_rps, and readiness is judged
// against the clamped goal.
// REQ-SAFE-37
TEST_F(VelocityMechanismTest, ClampsToTheMotorMaxAndIsReadyThere) {
  hw.ideal_motors();
  Drive(120.0, 40ms);
  EXPECT_DOUBLE_EQ(Applied().demand, 80.0);
  EXPECT_DOUBLE_EQ(flywheel().goal_rps(), 80.0);
  EXPECT_TRUE(flywheel().at_speed());
}

// Entry takes at_speed_entry_tick_count consecutive ticks in the entry band.
// REQ-SAFE-37
TEST_F(VelocityMechanismTest, AtSpeedNeedsConsecutiveEntryTicks) {
  SetVelocity(59.0);  // inside at_speed_entry_rps
  Drive(60.0, 10ms);  // two ticks
  EXPECT_FALSE(flywheel().at_speed());
  EXPECT_EQ(flywheel().phase(), VelocityPhase::kSpinningUp);
  Drive(60.0, 5ms);  // the third
  EXPECT_TRUE(flywheel().at_speed());
}

// At speed counts only ticks the node observed in a row: a driving tick more
// than two periods after the last (a stalled node, which the bridge's owner
// timeout may have sent neutral while the wheel coasted) loses at speed and
// counts as the first entry tick. From two entry ticks, or at speed, the
// node pauses; the wheel stays in the entry band (59, or coasting to 58.5
// during a 100 ms stall the bridge ended in neutral). A 10 ms pause (two
// periods) is observed: at speed on the tick back. One tick more (15 ms) and
// the stall restart the count: at speed two ticks after the tick back.
// REQ-SAFE-37
TEST_F(VelocityMechanismTest, AtSpeedRestartsAfterANodeStall) {
  struct Row {
    std::chrono::milliseconds pause;
    bool bridge_neutralizes;
    bool at_speed_back;
  };
  for (const bool start_at_speed : {false, true}) {
    for (const Row& row : {Row{10ms, false, true}, Row{15ms, false, false},
                           Row{100ms, true, false}}) {
      SCOPED_TRACE(::testing::Message()
                   << (start_at_speed ? "at speed" : "two entry ticks")
                   << ", pause " << row.pause.count() << " ms");
      sim.step(110ms);  // the lane goes stale: readiness starts over
      SetVelocity(59.0);
      Drive(60.0, start_at_speed ? 15ms : 10ms);
      ASSERT_EQ(flywheel().at_speed(), start_at_speed);
      sim.pause("shooter", row.pause);
      bool saw_neutral = false;
      for (auto t = 0ms; t < row.pause; t += 5ms) {
        if (t == 60ms) hw.set_motor("shooter", "flywheel", 0.0, 58.5);
        PublishTarget(sim, "shooter", "teleop",
                      control::VelocityTarget{60.0, 0.0});
        sim.step(5ms);
        if (t + 5ms < row.pause && Applied().mode == Mode::kNeutral) {
          saw_neutral = true;
        }
      }
      EXPECT_EQ(saw_neutral, row.bridge_neutralizes);
      ASSERT_EQ(shooter.tick_gap, row.pause);
      ASSERT_EQ(Applied().mode, Mode::kVelocity);
      EXPECT_EQ(flywheel().at_speed(), row.at_speed_back)
          << "on the tick back, at " << flywheel().velocity_rps();
      if (!row.at_speed_back) {
        Drive(60.0, 5ms);
        EXPECT_FALSE(flywheel().at_speed()) << "one tick later";
        Drive(60.0, 5ms);
        EXPECT_TRUE(flywheel().at_speed()) << "two ticks later";
      }
    }
  }
}

// A node whose ticks land persistently more than two periods apart (15 ms,
// or 45 ms, within the 50 ms owner timeout, so the bridge applies every
// command and the ideal wheel stays at 60) counts each tick as the first
// entry tick: with at_speed_entry_tick_count 3 it is never at speed, and
// with 1 it is at speed on every tick. A stated limit (README.md,
// VelocityMechanism).
// REQ-SAFE-37
TEST(VelocityMechanism, AtSpeedUnderPersistentTickGapsNeedsAnEntryCountOfOne) {
  struct Row {
    int entry_tick_count;
    std::chrono::milliseconds gap;
    bool at_speed;
  };
  for (const Row& row :
       {Row{3, 15ms, false}, Row{3, 45ms, false}, Row{1, 15ms, true}}) {
    SCOPED_TRACE(::testing::Message()
                 << "entry count " << row.entry_tick_count << ", ticks "
                 << row.gap.count() << " ms apart");
    std::string toml = kRobotToml;
    const std::string from = "at_speed_entry_tick_count = 3";
    toml.replace(
        toml.find(from), from.size(),
        "at_speed_entry_tick_count = " + std::to_string(row.entry_tick_count));
    Sim sim = Sim::FromToml(toml);
    auto& shooter = sim.add<Shooter>("shooter");
    SimHardware hw{sim};
    hw.enable();
    hw.ideal_motors();
    hw.set_driver_station(DsPacket(ds::kEnabled | ds::kTeleop));
    sim.step(10ms);
    for (int tick = 0; tick < 8; ++tick) {
      PublishTarget(sim, "shooter", "teleop",
                    control::VelocityTarget{60.0, 0.0});
      sim.step(5ms);
    }
    ASSERT_TRUE(shooter.flywheel.at_speed());
    for (int tick = 0; tick < 30; ++tick) {
      sim.pause("shooter", row.gap);
      for (auto t = 0ms; t < row.gap; t += 5ms) {
        PublishTarget(sim, "shooter", "teleop",
                      control::VelocityTarget{60.0, 0.0});
        sim.step(5ms);
        ASSERT_EQ(hw.applied_motor("shooter", "flywheel").mode,
                  Mode::kVelocity);
      }
      ASSERT_EQ(shooter.tick_gap, row.gap);
      ASSERT_DOUBLE_EQ(shooter.flywheel.velocity_rps(), 60.0);
      EXPECT_EQ(shooter.flywheel.at_speed(), row.at_speed) << "tick " << tick;
    }
  }
}

// A gateway neutral (another owner's stale observation expiring the merged
// command and bumping the epoch) resets at_speed() even with zero tick gap at
// the shooter, so the wheel must re-confirm for at_speed_entry_tick_count
// consecutive ticks before reporting at_speed() again.
// REQ-SAFE-37
TEST(VelocityMechanism, AtSpeedRestartsAfterAGatewayNeutralWithoutATickGap) {
  struct Neighbor {
    explicit Neighbor(Node& node) : wheel{node, "wheel"}, target{node} {}
    void update() {
      if (const auto* t = target.get()) {
        wheel.set_velocity(t->velocity_rps());
      } else {
        wheel.stop();
      }
    }
    Motor wheel;
    Target<control::VelocityTarget> target;
  };
  Sim sim = Sim::FromToml(kRobotToml);
  auto& shooter = sim.add<Shooter>("shooter");
  sim.add<Neighbor>("neighbor");
  SimHardware hw{sim};
  hw.enable();
  hw.set_driver_station(DsPacket(ds::kEnabled | ds::kTeleop));
  hw.set_motor("shooter", "flywheel", 0.0, 60.0);
  sim.step(10ms);

  const auto drive = [&](std::chrono::milliseconds duration) {
    for (auto t = 0ms; t < duration; t += 5ms) {
      PublishTarget(sim, "shooter", "teleop",
                    control::VelocityTarget{60.0, 0.0});
      PublishTarget(sim, "neighbor", "teleop",
                    control::VelocityTarget{10.0, 0.0});
      sim.step(5ms);
    }
  };
  drive(25ms);
  ASSERT_TRUE(shooter.flywheel.at_speed());

  // Lose States for 70 ms, then pause neighbor for 50 ms so its stale
  // observation expires the merged command at t0 + 100 ms while shooter keeps
  // ticking every 5 ms.
  hw.lose_states(14);
  drive(55ms);
  sim.pause("neighbor", 50ms);
  const std::uint64_t before = shooter.link->output_interruptions();
  bool saw_neutral = false;
  bool dropped_at_speed = false;
  for (auto t = 0ms; t < 60ms; t += 5ms) {
    drive(5ms);
    ASSERT_EQ(shooter.tick_gap, 5ms);
    if (hw.applied_motor("shooter", "flywheel").mode == Mode::kNeutral) {
      saw_neutral = true;
    }
    if (shooter.link->output_interruptions() > before) {
      EXPECT_FALSE(shooter.flywheel.at_speed())
          << "first tick after gateway neutral must restart entry count";
      dropped_at_speed = true;
      break;
    }
  }
  ASSERT_TRUE(saw_neutral);
  ASSERT_TRUE(dropped_at_speed);
  drive(5ms);
  EXPECT_FALSE(shooter.flywheel.at_speed()) << "second entry tick";
  drive(5ms);
  EXPECT_TRUE(shooter.flywheel.at_speed()) << "third entry tick";
}

// A gateway neutral without a tick gap also restarts spin_down_rps2 from the
// measured wheel speed (stepping one period toward the goal) instead of
// continuing from the pre-neutral command and spinning a slowed wheel back up.
// REQ-SAFE-37
TEST(VelocityMechanism,
     SpinDownRestartsFromMeasuredVelocityAfterAGatewayNeutral) {
  struct Neighbor {
    explicit Neighbor(Node& node) : wheel{node, "wheel"}, target{node} {}
    void update() {
      if (const auto* t = target.get()) {
        wheel.set_velocity(t->velocity_rps());
      } else {
        wheel.stop();
      }
    }
    Motor wheel;
    Target<control::VelocityTarget> target;
  };
  Sim sim = Sim::FromToml(kRobotToml);
  auto& shooter = sim.add<Shooter>("shooter");
  sim.add<Neighbor>("neighbor");
  SimHardware hw{sim};
  hw.enable();
  hw.set_driver_station(DsPacket(ds::kEnabled | ds::kTeleop));
  hw.set_motor("shooter", "flywheel", 0.0, 80.0);
  sim.step(10ms);

  const auto drive = [&](double goal_rps, std::chrono::milliseconds duration) {
    for (auto t = 0ms; t < duration; t += 5ms) {
      PublishTarget(sim, "shooter", "teleop",
                    control::VelocityTarget{goal_rps, 0.0});
      PublishTarget(sim, "neighbor", "teleop",
                    control::VelocityTarget{10.0, 0.0});
      sim.step(5ms);
    }
  };
  drive(80.0, 15ms);
  ASSERT_DOUBLE_EQ(hw.applied_motor("shooter", "flywheel").demand, 80.0);
  hw.lose_states(14);
  drive(0.0, 55ms);
  sim.pause("neighbor", 50ms);
  const std::uint64_t before = shooter.link->output_interruptions();
  bool restarted = false;
  for (auto t = 0ms; t < 60ms; t += 5ms) {
    if (t == 40ms) hw.set_motor("shooter", "flywheel", 0.0, 40.0);
    drive(0.0, 5ms);
    ASSERT_EQ(shooter.tick_gap, 5ms);
    if (shooter.link->output_interruptions() > before) {
      // Measured wheel is 40 rps; one 5 ms step at 100 rps/s gives 39.5, not
      // the ~70 rps pre-neutral ramp value.
      EXPECT_EQ(hw.applied_motor("shooter", "flywheel").mode, Mode::kVelocity);
      EXPECT_NEAR(shooter.flywheel.commanded_rps(), 39.5, 1e-9);
      EXPECT_NEAR(hw.applied_motor("shooter", "flywheel").demand, 39.5, 1e-9);
      restarted = true;
      break;
    }
  }
  ASSERT_TRUE(restarted);
}

// Once at speed it stays inside the exit band, leaves past it, and must
// re-enter the entry band for the full count.
// REQ-SAFE-37
TEST_F(VelocityMechanismTest, ExitBandHysteresis) {
  SetVelocity(60.0);
  Drive(60.0, 20ms);
  ASSERT_TRUE(flywheel().at_speed());
  SetVelocity(55.0);  // 5 off: outside entry, inside exit (6)
  Drive(60.0, 20ms);
  EXPECT_TRUE(flywheel().at_speed());
  SetVelocity(53.0);  // 7 off: past exit
  Drive(60.0, 5ms);
  EXPECT_FALSE(flywheel().at_speed());
  SetVelocity(55.0);  // inside exit but not entry: stays out
  Drive(60.0, 30ms);
  EXPECT_FALSE(flywheel().at_speed());
  SetVelocity(59.0);
  Drive(60.0, 5ms);  // at most two ticks in the entry band
  EXPECT_FALSE(flywheel().at_speed());
  Drive(60.0, 10ms);
  EXPECT_TRUE(flywheel().at_speed());
}

// At a low goal the exit band is the entry band, never narrower: at 10 rps,
// 0.1 * |goal| is 1 rps, below the 2 rps entry band, so the exit band is
// 2 rps. Entered 1.5 rps off, at speed holds there and at exactly 2 rps off,
// and is lost 2.1 rps off.
// REQ-SAFE-37
TEST_F(VelocityMechanismTest, ExitBandIsNeverNarrowerThanTheEntryBand) {
  SetVelocity(8.5);
  Drive(10.0, 15ms);  // three entry ticks
  ASSERT_TRUE(flywheel().at_speed());
  Drive(10.0, 20ms);
  EXPECT_TRUE(flywheel().at_speed()) << "1.5 rps off, inside max(2, 1)";
  SetVelocity(8.0);
  Drive(10.0, 20ms);
  EXPECT_TRUE(flywheel().at_speed()) << "2 rps off, on the exit band";
  SetVelocity(7.9);
  Drive(10.0, 5ms);
  EXPECT_FALSE(flywheel().at_speed()) << "2.1 rps off, past the exit band";
}

// A changed goal restarts readiness, even inside the entry band.
// REQ-SAFE-37
TEST_F(VelocityMechanismTest, ChangedGoalRestartsReadiness) {
  SetVelocity(60.0);
  Drive(60.0, 20ms);
  ASSERT_TRUE(flywheel().at_speed());
  Drive(61.0, 5ms);
  EXPECT_FALSE(flywheel().at_speed());
  Drive(61.0, 10ms);
  EXPECT_TRUE(flywheel().at_speed());
}

// Changing an out-of-range request that still clamps to the same goal_rps_
// does not spuriously reset readiness; moving back inside range does.
// REQ-SAFE-37
TEST_F(VelocityMechanismTest, UnchangedClampedGoalKeepsReadiness) {
  SetVelocity(80.0);
  Drive(100.0, 20ms);
  ASSERT_DOUBLE_EQ(flywheel().goal_rps(), 80.0);
  ASSERT_TRUE(flywheel().at_speed());
  Drive(120.0, 5ms);
  EXPECT_DOUBLE_EQ(flywheel().goal_rps(), 80.0);
  EXPECT_TRUE(flywheel().at_speed());
  Drive(79.0, 5ms);
  EXPECT_DOUBLE_EQ(flywheel().goal_rps(), 79.0);
  EXPECT_FALSE(flywheel().at_speed());

  SetVelocity(-80.0);
  Drive(-100.0, 20ms);
  ASSERT_DOUBLE_EQ(flywheel().goal_rps(), -80.0);
  ASSERT_TRUE(flywheel().at_speed());
  Drive(-120.0, 5ms);
  EXPECT_DOUBLE_EQ(flywheel().goal_rps(), -80.0);
  EXPECT_TRUE(flywheel().at_speed());
}

// A CAN or link gap freezes the flywheel's velocity: the gateway keeps
// reporting the last value, in band, with a growing age, and keeps it valid
// until that age reaches command_timeout_us (100 ms). at_speed must not ride
// on it: velocity_age plus HardwareLink::age() at most four status periods
// (ReadinessAgeBound, 20 ms at the default 200 Hz; link_age is 5 ms on a
// steady tick here, and grows 5 ms per lost State) keeps it, 1 us older
// drops it on that tick while the goal still drives, an unknown age
// (UINT32_MAX, which the gateway also marks invalid) drops it, and a fresh
// sample must then qualify again for the full entry count.
// REQ-DEV-22
TEST_F(VelocityMechanismTest, AtSpeedDropsOnAVelocitySampleOlderThanTheBound) {
  EXPECT_FALSE(flywheel().at_speed()) << "no velocity sample yet";
  struct Row {
    int lost_states;
    std::uint32_t velocity_age_us;
    bool at_speed;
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
                                      << " age=" << row.velocity_age_us);
    SetVelocity(60.0);
    Drive(60.0, 20ms);
    ASSERT_TRUE(flywheel().at_speed());
    hw.set_motor("shooter", "flywheel", 0.0, 60.0, 0, row.velocity_age_us);
    Drive(60.0, 5ms);  // State published with the scripted velocity_age_us
    if (row.lost_states > 0) {
      hw.lose_states(row.lost_states);
      Drive(60.0, 5ms * row.lost_states);
    }
    Drive(60.0, 5ms);
    ASSERT_EQ(shooter.link_age, 5ms * (row.lost_states + 1));
    // The neighbor keeps the robot enabled: the flywheel's gate decides.
    ASSERT_TRUE(robot_enabled(sim.node("shooter")));
    EXPECT_EQ(flywheel().at_speed(), row.at_speed);
    EXPECT_EQ(flywheel().driving(), row.driving);
    if (row.driving) {
      EXPECT_EQ(Applied().mode, Mode::kVelocity);
      EXPECT_DOUBLE_EQ(Applied().demand, 60.0);
    }
  }
  SetVelocity(60.0);  // fresh again: the entry count starts over
  Drive(60.0, 10ms);
  EXPECT_FALSE(flywheel().at_speed());
  Drive(60.0, 5ms);
  EXPECT_TRUE(flywheel().at_speed());
}

// ReadinessAgeBound scales with [robot] status_hz: at status_hz = 100 (four
// status periods = 40'000 us, link_age = 5'000 us on a steady tick), a
// 35'000 us velocity sample keeps at_speed while 35'001 us drops it while
// still driving.
// REQ-DEV-22
TEST(VelocityMechanismStatusRate, ReadinessAgeBoundFollowsConfiguredStatusHz) {
  auto sim = Sim::FromToml(R"(
[robot]
period_us = 5000
command_timeout_us = 100000
status_hz = 100.0

[subsystems.shooter.motors.flywheel]
can_id = 1
max_velocity_rps = 80.0
[subsystems.shooter.flywheel]
at_speed_entry_rps = 2.0
at_speed_exit_frac = 0.1
at_speed_entry_tick_count = 3
spin_down_rps2 = 100.0

[subsystems.neighbor.motors.wheel]
can_id = 2
)");
  auto& shooter = sim.add<Shooter>("shooter");
  SimHardware hw{sim};
  hw.enable();
  hw.set_driver_station(DsPacket(ds::kEnabled | ds::kTeleop));
  sim.step(10ms);

  const auto drive = [&](double velocity_rps,
                         std::chrono::milliseconds duration) {
    for (auto t = 0ms; t < duration; t += 5ms) {
      PublishTarget(sim, "shooter", "teleop",
                    control::VelocityTarget{velocity_rps, 0.0});
      sim.step(5ms);
    }
  };

  struct Row {
    std::uint32_t velocity_age_us;
    bool at_speed;
  };
  for (const Row& row : {Row{35'000, true}, Row{35'001, false}}) {
    SCOPED_TRACE(row.velocity_age_us);
    hw.set_motor("shooter", "flywheel", 0.0, 60.0);
    sim.step(5ms);
    drive(60.0, 20ms);
    ASSERT_TRUE(shooter.flywheel.at_speed());
    hw.set_motor("shooter", "flywheel", 0.0, 60.0, 0, row.velocity_age_us);
    drive(60.0, 10ms);
    ASSERT_TRUE(robot_enabled(sim.node("shooter")));
    EXPECT_EQ(shooter.flywheel.at_speed(), row.at_speed);
    EXPECT_TRUE(shooter.flywheel.driving());
    EXPECT_EQ(hw.applied_motor("shooter", "flywheel").mode, Mode::kVelocity);
    EXPECT_DOUBLE_EQ(hw.applied_motor("shooter", "flywheel").demand, 60.0);
  }
}

// The velocity's age comes from the State, so at_speed does not wait for
// the bridge's clock mapping: three in-band ticks right after the first
// States reach it while HardwareLink::sample_time() is still unknown.
// REQ-DEV-22
TEST(VelocityMechanismMapping, AtSpeedBeforeTheClockMappingConverges) {
  auto sim = Sim::FromToml(kRobotToml);
  auto& shooter = sim.add<Shooter>("shooter");
  const auto& link = sim.node("shooter").extension<HardwareLink>();
  SimHardware hw{sim};
  hw.enable();
  hw.set_driver_station(DsPacket(ds::kEnabled | ds::kTeleop));
  hw.set_motor("shooter", "flywheel", 0.0, 60.0);
  sim.step(5ms);
  for (int tick = 0; tick < 3; ++tick) {
    PublishTarget(sim, "shooter", "teleop", control::VelocityTarget{60.0, 0});
    sim.step(5ms);
  }
  ASSERT_FALSE(link.sample_time()) << "the mapping has converged already";
  EXPECT_TRUE(shooter.flywheel.at_speed());
}

// A live goal that drops winds down at spin_down_rps2; losing the goal is
// neutral at once.
TEST_F(VelocityMechanismTest, SpinDownLimitsALiveDropButNotNeutral) {
  hw.ideal_motors();
  Drive(60.0, 40ms);
  ASSERT_DOUBLE_EQ(Applied().demand, 60.0);
  Drive(0.0, 100ms);  // 100 rps/s for 0.1 s: about 50 rps
  EXPECT_EQ(Applied().mode, Mode::kVelocity);
  EXPECT_NEAR(Applied().demand, 50.0, 1.0) << "spin_down_rps2 = 100";
  EXPECT_FALSE(flywheel().at_speed());
  EXPECT_DOUBLE_EQ(flywheel().goal_rps(), 0.0);
  sim.step(110ms);  // stale
  ExpectNeutral();
}

// A tick that drives nothing leaves the wheel spinning, so the goal after
// it is ramped from the measured velocity, not commanded at once: a wheel at
// +80 rps released for one tick and then sent -80 (shoot, then unjam). At
// 100 rps/s the reversal takes 1.6 s; 0.1 s into it the command has fallen
// 10 rps. REQ-SAFE-37
TEST_F(VelocityMechanismTest, SpinDownAfterATickWithoutAGoalStartsAtTheWheel) {
  hw.ideal_motors();
  Drive(80.0, 40ms);
  ASSERT_DOUBLE_EQ(Applied().demand, 80.0);
  ReleaseTarget<control::VelocityTarget>(sim, "shooter", "teleop");
  sim.step(5ms);
  ASSERT_EQ(Applied().mode, Mode::kNeutral);
  Drive(-80.0, 5ms);
  EXPECT_EQ(Applied().mode, Mode::kVelocity);
  EXPECT_DOUBLE_EQ(flywheel().goal_rps(), -80.0);
  const double wheel_rps = flywheel().velocity_rps();
  ASSERT_GT(wheel_rps, 70.0) << "one neutral tick leaves the wheel spinning";
  EXPECT_DOUBLE_EQ(flywheel().commanded_rps(), wheel_rps)
      << "the reversal starts at the wheel's speed";
  Drive(-80.0, 100ms);
  EXPECT_NEAR(flywheel().commanded_rps(), wheel_rps - 10.0, 0.6);
}

// A sample is judged by its age at the tick: its age at its State plus that
// State's age, so a gap in States (a quiet link, connected() still true
// below command_timeout_us) ages it as a CAN gap does. The wheel's last
// sample reads +80 and a goal arrives after a stale spell, on a tick whose
// State is 15 ms old (two States lost): a sample 5'000 us old at that State,
// 20'000 us at the tick and so exactly ReadinessAgeBound, starts the ramp at
// 80; one 1 us older sends neutral. Neither do 90 ms without a State (17
// lost) on a sample 0 us old at it, nor a CAN gap that left the sample
// 25'000 us old at a State the tick reads at once, with goal -80: a ramp
// from the old +80 would spin a braking wheel back up, and the goal at once
// would reverse a spinning flywheel. A refused tick drives nothing and
// reports no goal, and the next tries again: once frames return (a braked
// wheel at 78 rps after the CAN gap), the first tick that reads a recent
// sample starts the ramp at the speed it measured and falls 0.5 rps per
// 5 ms tick. After the CAN gap that takes one more neutral tick, the State
// already out carrying the old sample. States are 5 ms apart here, so the
// link's part is pinned and the bound's two sides are set in the sample's
// age.
// REQ-SAFE-37
TEST_F(VelocityMechanismTest, SpinDownStartsOnlyFromASampleRecentAtTheTick) {
  hw.ideal_motors(false);
  struct Row {
    int lost_states;
    std::uint32_t velocity_age_us;
    double goal_rps;
    bool drives;
    int neutral_ticks_after;  // before the retry drives
    double restart_rps;
  };
  for (const Row& row :
       {Row{2, 5'000, 0.0, true, 0, 0.0}, Row{2, 5'001, 0.0, false, 0, 80.0},
        Row{17, 0, 0.0, false, 0, 80.0},
        Row{0, 25'000, -80.0, false, 1, 78.0}}) {
    SCOPED_TRACE(::testing::Message() << "lost " << row.lost_states << " age "
                                      << row.velocity_age_us);
    sim.step(110ms);  // the lane goes stale: neutral, no previous command
    hw.set_motor("shooter", "flywheel", 0.0, 80.0, 0, row.velocity_age_us);
    sim.step(5ms);  // the last State before the gap carries it
    if (row.lost_states > 0) {
      hw.lose_states(row.lost_states);
      sim.step(5ms * row.lost_states);
    }
    Drive(row.goal_rps, 5ms);
    ASSERT_EQ(shooter.link_age,
              5ms * (row.lost_states + 1));  // the State this tick read
    ASSERT_TRUE(flywheel().connected());
    if (row.drives) {
      EXPECT_EQ(Applied().mode, Mode::kVelocity);
      EXPECT_DOUBLE_EQ(Applied().demand, 80.0);
      EXPECT_DOUBLE_EQ(flywheel().commanded_rps(), 80.0);
      continue;
    }
    EXPECT_EQ(Applied().mode, Mode::kNeutral) << "demand " << Applied().demand;
    EXPECT_FALSE(flywheel().driving());
    EXPECT_EQ(flywheel().phase(), VelocityPhase::kStopped);
    EXPECT_DOUBLE_EQ(flywheel().commanded_rps(), 0.0);
    EXPECT_DOUBLE_EQ(flywheel().goal_rps(), 0.0);
    EXPECT_FALSE(flywheel().at_speed());

    hw.set_motor("shooter", "flywheel", 0.0, 78.0);  // frames again
    int neutral_ticks = 0;
    for (; neutral_ticks < 10; ++neutral_ticks) {
      Drive(row.goal_rps, 5ms);
      if (Applied().mode != Mode::kNeutral) break;
      EXPECT_FALSE(flywheel().driving());
    }
    EXPECT_EQ(neutral_ticks, row.neutral_ticks_after);
    for (const double step_rps : {0.0, 0.5, 1.0}) {
      if (step_rps > 0) Drive(row.goal_rps, 5ms);
      EXPECT_EQ(Applied().mode, Mode::kVelocity);
      EXPECT_NEAR(Applied().demand, row.restart_rps - step_rps, 1e-9);
      EXPECT_NEAR(flywheel().commanded_rps(), row.restart_rps - step_rps, 1e-9);
      EXPECT_DOUBLE_EQ(flywheel().goal_rps(), row.goal_rps);
    }
  }
}

// A stalled node (a paused process, a slow tick, a garbage-collection pause)
// stops sending requests, and once its last one is older than the bridge's
// owner timeout, max(2 x 5 ms, 100 ms / 2) = 50 ms here, the bridge sends the
// wheel neutral and it slows: the last command no longer says where the
// wheel is. A ramp continued from it on resume would spin a braking wheel
// back up (here +69.5 commanded on a wheel at 40, for goal 0). So more than
// two node periods since the last driving tick (10 ms; at most the owner
// timeout in any valid config) restart the ramp from a recent measured
// velocity, one period's step (0.5 rps) toward the goal, else the tick
// sends neutral as one that drove nothing.
// The wheel is commanded +80 and then 79.5 on goal 0 (one 5 ms step at
// 100 rps/s) while it measures 60; the node then stalls for `stall`, and the
// first tick after it reads the wheel at `wheel_rps`. A gap of exactly two
// periods continues the ramp from 79.5 (10 ms: 78.5); one tick more
// restarts it one step below the wheel, however long the stall, and the
// tick after ramps on from there by one step, not two. REQ-SAFE-37
TEST_F(VelocityMechanismTest, SpinDownAfterANodeStallStartsAtTheWheel) {
  hw.ideal_motors(false);
  struct Row {
    std::chrono::milliseconds stall;
    double wheel_rps;
    std::uint32_t velocity_age_us;
    bool bridge_neutralizes;
    bool drives;
    double commanded_rps;
  };
  for (const Row& row : {
           Row{0ms, 60.0, 0, false, true, 79.0},
           Row{5ms, 60.0, 0, false, true, 79.0},
           Row{10ms, 60.0, 0, false, true, 78.5},
           Row{15ms, 60.0, 0, false, true, 59.5},
           Row{100ms, 40.0, 0, true, true, 39.5},
           Row{100ms, 40.0, 25'000, true, false, 0.0},
       }) {
    SCOPED_TRACE(::testing::Message()
                 << "stall " << row.stall.count() << " ms, sample age "
                 << row.velocity_age_us);
    sim.step(110ms);  // the lane goes stale: neutral, no previous command
    hw.set_motor("shooter", "flywheel", 0.0, 80.0);
    sim.step(5ms);
    Drive(80.0, 5ms);
    ASSERT_DOUBLE_EQ(Applied().demand, 80.0);
    hw.set_motor("shooter", "flywheel", 0.0, 60.0);
    Drive(0.0, 5ms);
    ASSERT_DOUBLE_EQ(Applied().demand, 79.5) << "a live drop ramps";

    bool saw_neutral = false;
    if (row.stall > 0ms) {
      sim.pause("shooter", row.stall);
      // The wheel as the first tick after the stall reads it.
      hw.set_motor("shooter", "flywheel", 0.0, row.wheel_rps, 0,
                   row.velocity_age_us);
      for (auto t = 0ms; t < row.stall; t += 5ms) {
        PublishTarget(sim, "shooter", "teleop",
                      control::VelocityTarget{0.0, 0.0});
        sim.step(5ms);
        if (t + 5ms < row.stall && Applied().mode == Mode::kNeutral) {
          saw_neutral = true;
        }
      }
    } else {
      Drive(0.0, 5ms);
    }
    EXPECT_EQ(saw_neutral, row.bridge_neutralizes);
    ASSERT_TRUE(flywheel().connected());
    if (row.drives) {
      EXPECT_EQ(Applied().mode, Mode::kVelocity);
      EXPECT_NEAR(Applied().demand, row.commanded_rps, 1e-9);
      EXPECT_NEAR(flywheel().commanded_rps(), row.commanded_rps, 1e-9);
      EXPECT_DOUBLE_EQ(flywheel().goal_rps(), 0.0);
      Drive(0.0, 5ms);  // and ramps on from there
      EXPECT_NEAR(Applied().demand, row.commanded_rps - 0.5, 1e-9);
    } else {
      EXPECT_EQ(Applied().mode, Mode::kNeutral)
          << "demand " << Applied().demand;
      EXPECT_FALSE(flywheel().driving());
      EXPECT_DOUBLE_EQ(flywheel().commanded_rps(), 0.0);
    }
  }
}

// A node whose ticks land persistently more than two periods apart but
// within the bridge's owner timeout (an update() that overruns, ticks 15 ms
// apart at period 5 ms; the owner timeout is 50 ms, so the bridge applies
// every command) restarts the ramp on every tick. Each restart starts at
// the measured wheel and still steps one period's worth toward the goal,
// 0.5 rps at 100 rps/s, so the command approaches a lower goal on every
// tick and reaches it within |wheel - goal| / 0.5 ticks: from 60 rps to 0,
// 120. A restart that steps nothing would command the measured speed every
// tick and hold the wheel there. The step is one period's, never the real
// gap's (no jump), and a goal above the wheel is not ramped at all
// (spin_down_rps2 limits only a winding down): commanded at once, never
// past it. The motors are ideal, so the wheel measures the last command.
// REQ-SAFE-37
TEST_F(VelocityMechanismTest, SpinDownUnderPersistentTickGapsReachesTheGoal) {
  hw.ideal_motors();
  struct Row {
    double wheel_rps;
    double goal_rps;
  };
  for (const Row& row :
       {Row{60.0, 0.0}, Row{-60.0, 0.0}, Row{60.0, 20.0}, Row{20.0, 60.0}}) {
    SCOPED_TRACE(::testing::Message()
                 << "wheel " << row.wheel_rps << " goal " << row.goal_rps);
    sim.step(110ms);  // the lane goes stale: the next goal starts afresh
    Drive(row.wheel_rps, 40ms);
    ASSERT_NEAR(flywheel().velocity_rps(), row.wheel_rps, 1e-9);
    const bool winding_down = std::abs(row.goal_rps) < std::abs(row.wheel_rps);
    const int bound_ticks =
        winding_down ? static_cast<int>(std::ceil(
                           std::abs(row.wheel_rps - row.goal_rps) / 0.5 - 1e-9))
                     : 1;
    double previous_rps = row.wheel_rps;
    int ticks = 0;
    while (std::abs(previous_rps - row.goal_rps) > 1e-9 &&
           ticks < bound_ticks + 5) {
      sim.pause("shooter", 15ms);
      for (int i = 0; i < 3; ++i) {
        PublishTarget(sim, "shooter", "teleop",
                      control::VelocityTarget{row.goal_rps, 0.0});
        sim.step(5ms);
      }
      ++ticks;
      ASSERT_EQ(shooter.tick_gap, 15ms);
      ASSERT_EQ(Applied().mode, Mode::kVelocity) << "tick " << ticks;
      const double measured_rps = previous_rps;  // ideal: the last command
      const double commanded_rps = flywheel().commanded_rps();
      EXPECT_DOUBLE_EQ(Applied().demand, commanded_rps);
      if (winding_down) {
        EXPECT_NEAR(std::abs(commanded_rps - measured_rps),
                    std::min(0.5, std::abs(measured_rps - row.goal_rps)), 1e-9)
            << "tick " << ticks << ": one period's step from the wheel";
        ASSERT_LT(std::abs(commanded_rps - row.goal_rps),
                  std::abs(measured_rps - row.goal_rps))
            << "tick " << ticks << " did not approach the goal";
      } else {
        EXPECT_DOUBLE_EQ(commanded_rps, row.goal_rps);
      }
      previous_rps = commanded_rps;
    }
    EXPECT_NEAR(previous_rps, row.goal_rps, 1e-9);
    EXPECT_LE(ticks, bound_ticks);
  }
}

// Without spin_down_rps2 there is no ramp and no start to measure: the first
// goal after a tick that drove nothing is commanded at once, whatever the
// sample's age, so a CAN or link gap below command_timeout_us costs no tick.
// REQ-SAFE-37
TEST(VelocityMechanismNoSpinDown, FirstGoalIgnoresTheSampleAge) {
  auto sim = Sim::FromToml(R"(
[robot]
period_us = 5000
command_timeout_us = 100000

[subsystems.shooter.motors.flywheel]
can_id = 1
max_velocity_rps = 80.0

[subsystems.neighbor.motors.wheel]
can_id = 2
)");
  auto& shooter = sim.add<Shooter>("shooter");
  SimHardware hw{sim};
  hw.enable();
  hw.set_driver_station(DsPacket(ds::kEnabled | ds::kTeleop));
  hw.set_motor("shooter", "flywheel", 0.0, 80.0, 0, /*velocity_age_us=*/50'000);
  sim.step(10ms);
  hw.lose_states(2);
  sim.step(10ms);
  PublishTarget(sim, "shooter", "teleop", control::VelocityTarget{-80.0, 0});
  sim.step(5ms);
  ASSERT_EQ(shooter.link_age, 15ms);
  ASSERT_TRUE(shooter.flywheel.connected());
  EXPECT_EQ(hw.applied_motor("shooter", "flywheel").mode, Mode::kVelocity);
  EXPECT_DOUBLE_EQ(hw.applied_motor("shooter", "flywheel").demand, -80.0);
}

// Spin-down is the same on either side of zero: from a recent measured
// velocity a live goal of 0, or of the opposite sign, is approached at
// spin_down_rps2 (100 rps/s: 0.5 rps per 5 ms tick), the command never
// crosses zero on the way and never grows in magnitude, and a wheel at
// exactly zero asked for 0 is commanded 0. The first tick starts at the
// wheel's speed, clamped to max_velocity_rps (80) when the wheel measures
// faster; the next two each step 0.5 rps toward the goal.
// REQ-SAFE-37
TEST_F(VelocityMechanismTest, SpinDownIsSymmetricInSign) {
  struct Row {
    double wheel_rps;
    double goal_rps;
    std::array<double, 3> commanded_rps;
  };
  for (const Row& row : {
           Row{-80.0, 0.0, {-80.0, -79.5, -79.0}},
           Row{-80.0, 80.0, {-80.0, -79.5, -79.0}},
           Row{-0.3, 0.0, {-0.3, 0.0, 0.0}},
           Row{0.0, 0.0, {0.0, 0.0, 0.0}},
           Row{0.3, 0.0, {0.3, 0.0, 0.0}},
           Row{80.0, 0.0, {80.0, 79.5, 79.0}},
           Row{80.0, -80.0, {80.0, 79.5, 79.0}},
           Row{120.0, 0.0, {80.0, 79.5, 79.0}},
           Row{-120.0, 0.0, {-80.0, -79.5, -79.0}},
       }) {
    SCOPED_TRACE(::testing::Message()
                 << "wheel " << row.wheel_rps << " goal " << row.goal_rps);
    sim.step(110ms);  // the lane goes stale: the next goal starts afresh
    ASSERT_EQ(Applied().mode, Mode::kNeutral);
    SetVelocity(row.wheel_rps);
    double previous_rps = row.wheel_rps;
    for (const double expected_rps : row.commanded_rps) {
      Drive(row.goal_rps, 5ms);
      EXPECT_EQ(Applied().mode, Mode::kVelocity);
      EXPECT_NEAR(Applied().demand, expected_rps, 1e-9);
      EXPECT_NEAR(flywheel().commanded_rps(), expected_rps, 1e-9);
      EXPECT_GE(flywheel().commanded_rps() * row.wheel_rps, 0.0)
          << "crossed zero";
      EXPECT_LE(std::abs(flywheel().commanded_rps()), std::abs(previous_rps))
          << "grew in magnitude";
      previous_rps = flywheel().commanded_rps();
    }
  }
}

// Matrix case 2: while disabled the mechanism reports itself disabled,
// asks for nothing and is not at speed. The neutral output is the devices
// flush's (REQ-SAFE-02, proved in talOS/devices).
// REQ-SAFE-37
TEST_F(VelocityMechanismTest, DisabledRobotGoesNeutral) {
  hw.ideal_motors();
  Drive(60.0, 40ms);
  ASSERT_EQ(Applied().mode, Mode::kVelocity);
  hw.enable(false);
  Drive(60.0, 30ms);
  ExpectNeutral();
}

// Matrix case 3: once the lane is stale the mechanism is stopped and reports
// nothing asked. The neutral request is the devices flush's (Target::get
// returns no target: REQ-SAFE-41, proved in talOS/devices).
// REQ-SAFE-37
TEST_F(VelocityMechanismTest, StaleLaneGoesNeutral) {
  hw.ideal_motors();
  Drive(60.0, 40ms);
  ASSERT_EQ(Applied().mode, Mode::kVelocity);
  sim.step(110ms);
  ExpectNeutral();
  EXPECT_EQ(flywheel().phase(), VelocityPhase::kStopped);
}

// REQ-SAFE-37
TEST_F(VelocityMechanismTest, DisconnectedFeedbackGoesNeutral) {
  hw.set_connected("shooter", "flywheel", false);
  Drive(60.0, 30ms);
  // The neighbor keeps the robot enabled: the flywheel's gate decides.
  ASSERT_TRUE(robot_enabled(sim.node("shooter")));
  ExpectNeutral();
  EXPECT_FALSE(flywheel().state().connected());
}

// A non-finite goal or feedforward drives nothing: the mechanism's own gate,
// before any setter (the flush's non-finite rule, REQ-SAFE-04, is proved in
// talOS/devices).
// REQ-SAFE-37
TEST_F(VelocityMechanismTest, NonFiniteDemandGoesNeutral) {
  Drive(std::numeric_limits<double>::quiet_NaN(), 30ms);
  ExpectNeutral();
  Drive(60.0, 30ms, std::numeric_limits<double>::infinity());
  ExpectNeutral();
}

// Requests and update() are refused outside update() (the constructor, an
// every() timer, a message callback, and off the loop thread while update()
// is running), throwing std::logic_error naming the mechanism, and a request
// lasts only the update() it was made in.
// REQ-SAFE-37
TEST(VelocityMechanismRequest, RequestIsTiedToItsUpdate) {
  struct Case {
    const char* name;
    void (*call)(VelocityMechanism&);
  };
  static constexpr std::array<Case, 3> kCases{{
      {"set_goal", [](VelocityMechanism& m) { m.set_goal(60.0); }},
      {"stop", [](VelocityMechanism& m) { m.stop(); }},
      {"update", [](VelocityMechanism& m) { m.update(); }},
  }};
  constexpr std::string_view kExpectedName = "VelocityMechanism 'flywheel'";

  // Constructor (before the event loop runs update()).
  {
    struct CtorNode {
      explicit CtorNode(Node& node) : flywheel{node, "flywheel"} {
        for (std::size_t i = 0; i < kCases.size(); ++i) {
          try {
            kCases[i].call(flywheel);
            errors[i] = "accepted";
          } catch (const std::logic_error& e) {
            errors[i] = e.what();
          }
        }
      }
      void update() { flywheel.update(); }
      VelocityMechanism flywheel;
      std::array<std::string, kCases.size()> errors{};
    };
    auto sim = Sim::FromToml(kRobotToml);
    const auto& node = sim.add<CtorNode>("shooter");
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
      explicit TimerNode(Node& node) : flywheel{node, "flywheel"} {
        node.every(20ms, [this] { call(flywheel); });
      }
      void update() { flywheel.update(); }
      VelocityMechanism flywheel;
      void (*call)(VelocityMechanism&) = nullptr;
    };
    auto sim = Sim::FromToml(kRobotToml);
    sim.add<TimerNode>("shooter").call = c.call;
    try {
      sim.step(50ms);
      ADD_FAILURE() << c.name << " from every() was accepted";
    } catch (const std::logic_error& e) {
      EXPECT_NE(std::string{e.what()}.find(kExpectedName), std::string::npos)
          << e.what();
    }
  }

  // Subscription callback.
  for (const Case& c : kCases) {
    SCOPED_TRACE(std::string{"callback: "} + c.name);
    struct CallbackNode {
      explicit CallbackNode(Node& node)
          : flywheel{node, "flywheel"},
            goal{node.subscribe<control::VelocityTarget>(
                "/test/goal",
                [this](const control::VelocityTarget&) { call(flywheel); })} {}
      void update() { flywheel.update(); }
      VelocityMechanism flywheel;
      void (*call)(VelocityMechanism&) = nullptr;
      Subscription<control::VelocityTarget> goal;
    };
    auto sim = Sim::FromToml(kRobotToml);
    sim.add<CallbackNode>("shooter").call = c.call;
    sim.publish("/test/goal", control::VelocityTarget{60.0, 0.0});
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
      explicit ThreadedNode(Node& node) : flywheel{node, "flywheel"} {}
      void update() {
        if (!ran) {
          ran = true;
          std::thread other{[this] {
            for (std::size_t i = 0; i < kCases.size(); ++i) {
              try {
                kCases[i].call(flywheel);
                errors[i] = "accepted";
              } catch (const std::logic_error& e) {
                errors[i] = e.what();
              }
            }
          }};
          other.join();
        }
        flywheel.update();
      }
      VelocityMechanism flywheel;
      bool ran = false;
      std::array<std::string, kCases.size()> errors{};
    };
    auto sim = Sim::FromToml(kRobotToml);
    const auto& node = sim.add<ThreadedNode>("shooter");
    sim.step(10ms);
    ASSERT_TRUE(node.ran);
    for (std::size_t i = 0; i < kCases.size(); ++i) {
      SCOPED_TRACE(std::string{"off-thread: "} + kCases[i].name);
      EXPECT_NE(node.errors[i].find(kExpectedName), std::string::npos)
          << node.errors[i];
    }
  }

  struct SkippingNode {
    explicit SkippingNode(Node& node) : flywheel{node, "flywheel"} {}
    void update() {
      if (armed && step++ == 0) {
        flywheel.set_goal(60.0);  // update() skipped this tick
        return;
      }
      flywheel.update();
    }
    VelocityMechanism flywheel;
    bool armed = false;
    int step = 0;
  };
  auto sim = Sim::FromToml(kRobotToml);
  auto& node = sim.add<SkippingNode>("shooter");
  SimHardware hw{sim};
  hw.enable();
  hw.set_driver_station(DsPacket(ds::kEnabled | ds::kTeleop));
  sim.step(10ms);
  node.armed = true;
  sim.step(15ms);
  ASSERT_GE(node.step, 2);
  EXPECT_FALSE(node.flywheel.driving());
  EXPECT_EQ(hw.applied_motor("shooter", "flywheel").mode, Mode::kNeutral);
}

// A request lasts one tick even where nothing else gates it: with
// AllowUntargetedOutputs the devices flush does not neutralize a tick with no
// target, so the mechanism alone must stop driving when the owner stops
// asking, and the motor it then leaves unset is sent neutral.
// REQ-SAFE-01
// REQ-SAFE-37
TEST(VelocityMechanismRequest, OneRequestDrivesOneTick) {
  struct OnceNode {
    explicit OnceNode(Node& node) : flywheel{node, "flywheel"} {
      AllowUntargetedOutputs(node);
    }
    void update() {
      if (ask) flywheel.set_goal(60.0);
      flywheel.update();
    }
    VelocityMechanism flywheel;
    bool ask = true;
  };
  auto sim = Sim::FromToml(kRobotToml);
  auto& node = sim.add<OnceNode>("shooter");
  SimHardware hw{sim};
  hw.enable();
  hw.set_driver_station(DsPacket(ds::kEnabled | ds::kTeleop));
  sim.step(10ms);
  ASSERT_TRUE(node.flywheel.driving());
  ASSERT_EQ(hw.applied_motor("shooter", "flywheel").mode, Mode::kVelocity);
  node.ask = false;
  sim.step(10ms);
  EXPECT_FALSE(node.flywheel.driving());
  EXPECT_EQ(hw.applied_motor("shooter", "flywheel").mode, Mode::kNeutral);
}

// The entry count is of consecutive ticks: one tick outside the entry band
// starts it over, so two ticks before and two after are not three.
// REQ-SAFE-37
TEST_F(VelocityMechanismTest, EntryCountResetsWhenTheBandIsBroken) {
  SetVelocity(59.0);
  Drive(60.0, 5ms);  // in band
  ASSERT_FALSE(flywheel().at_speed());
  hw.set_motor("shooter", "flywheel", 0.0, 50.0);
  Drive(60.0, 10ms);  // out of band
  ASSERT_FALSE(flywheel().at_speed());
  hw.set_motor("shooter", "flywheel", 0.0, 59.0);
  Drive(60.0, 10ms);  // in band again, short of a full count
  EXPECT_FALSE(flywheel().at_speed());
  Drive(60.0, 10ms);
  EXPECT_TRUE(flywheel().at_speed());
}

// A goal of 1e-3 rps or less is never at speed, even with the flywheel
// exactly on it; just above that it can be.
// REQ-SAFE-37
TEST_F(VelocityMechanismTest, TinyGoalIsNeverAtSpeed) {
  SetVelocity(0.001);
  Drive(0.001, 40ms);
  EXPECT_DOUBLE_EQ(Applied().demand, 0.001);
  EXPECT_FALSE(flywheel().at_speed());
  SetVelocity(0.002);
  Drive(0.002, 40ms);
  EXPECT_TRUE(flywheel().at_speed());
}

// REQ-RT-06
TEST_F(VelocityMechanismTest, UpdateDoesNotAllocate) {
  if (const auto why = testing::AllocationProbe::Unsupported(); !why.empty()) {
    GTEST_SKIP() << why;
  }
  hw.ideal_motors();
  Drive(60.0, 40ms);
  PublishTarget(sim, "shooter", "teleop", control::VelocityTarget{60.0, 0.0});
  testing::AllocationProbe probe;
  probe.start();
  sim.step(60ms);
  EXPECT_EQ(probe.stop(), 0u) << probe.sites();
  EXPECT_TRUE(flywheel().at_speed());
}

// Each bad parameter throws at construction, naming the key.
// REQ-SAFE-37
TEST(VelocityMechanismConfig, BadParameterFailsConstruction) {
  const auto add = [](const std::string& table) {
    auto sim = Sim::FromToml(std::string{R"(
[robot]
period_us = 5000
command_timeout_us = 100000
[subsystems.shooter.motors.flywheel]
can_id = 1
[subsystems.shooter.flywheel]
)"} + table);
    sim.add<Shooter>("shooter");
  };
  EXPECT_NO_THROW(add(""));
  const std::vector<std::pair<std::string, std::string>> bad{
      {"at_speed_entry_rps", "at_speed_entry_rps = 0.0\n"},
      {"at_speed_entry_rps", "at_speed_entry_rps = nan\n"},
      {"at_speed_exit_frac", "at_speed_exit_frac = -0.1\n"},
      {"at_speed_exit_frac", "at_speed_exit_frac = 1.5\n"},
      {"at_speed_entry_tick_count", "at_speed_entry_tick_count = 0\n"},
      {"spin_down_rps2", "spin_down_rps2 = -1.0\n"},
      {"slot", "slot = -1\n"},
      {"slot", "slot = 3\n"},
  };
  for (const auto& [key, table] : bad) {
    SCOPED_TRACE(table);
    try {
      add(table);
      ADD_FAILURE() << "constructed";
    } catch (const std::invalid_argument& e) {
      EXPECT_NE(std::string{e.what()}.find("flywheel." + key),
                std::string::npos)
          << e.what();
    }
  }
}

// spin_down_rps2 > 0 requires a recent measured velocity at the first goal
// (velocity_age + link_age <= ReadinessAgeBound), so construction refuses
// [robot] period_us >= ReadinessAgeBound instead of silently holding the
// first goal neutral. At status_hz = 200 (bound 20'000 us) and status_hz =
// 400 (bound 10'000 us), period_us one microsecond below the bound constructs,
// period_us at the bound throws naming flywheel.spin_down_rps2, and
// spin_down_rps2 = 0 at the bound still constructs.
// REQ-SAFE-37
TEST(VelocityMechanismConfig, SpinDownRefusesSlowRobotPeriodAtReadinessBound) {
  const auto build = [](int period_us, double status_hz,
                        double spin_down_rps2) {
    const std::string toml =
        "[robot]\nperiod_us = " + std::to_string(period_us) +
        "\ncommand_timeout_us = 200000\nstatus_hz = " +
        std::to_string(status_hz) +
        "\n[subsystems.shooter.motors.flywheel]\ncan_id = 1\n"
        "[subsystems.shooter.flywheel]\nspin_down_rps2 = " +
        std::to_string(spin_down_rps2) + "\n";
    auto sim = Sim::FromToml(toml);
    sim.add<Shooter>("shooter");
  };
  for (const auto& [status_hz, bound_us] :
       {std::pair{200.0, 20'000}, std::pair{400.0, 10'000}}) {
    SCOPED_TRACE(::testing::Message() << "status_hz=" << status_hz);
    EXPECT_NO_THROW(build(bound_us - 1, status_hz, 100.0));
    EXPECT_NO_THROW(build(bound_us, status_hz, 0.0));
    try {
      build(bound_us, status_hz, 100.0);
      ADD_FAILURE() << "constructed at period_us == ReadinessAgeBound";
    } catch (const std::invalid_argument& e) {
      EXPECT_NE(std::string{e.what()}.find("flywheel.spin_down_rps2"),
                std::string::npos)
          << e.what();
    }
  }
}

}  // namespace
}  // namespace talos::mechanisms
