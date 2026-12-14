// PositionMechanism fault latching/recovery and hold behavior on a simulated
// robot (component tier).

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <string>

#include "control/control_generated.h"
#include "talOS/devices/devices.h"
#include "talOS/devices/testing.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/hardware/messages.h"
#include "talOS/mechanisms/position_mechanism.h"
#include "talOS/mechanisms/position_mechanism_test_support.h"
#include "talOS/node/testing.h"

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
using testing::DsPacket;
using testing::PublishTarget;
using testing::Sim;
using testing::SimHardware;
namespace ds = driver_station;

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
  Rig lift{"lift"};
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

// A stall needs stator current at or above stall_current_a: a hoist short of
// its goal and not moving faults after stall_time_us at 20 A, and never at
// 19.9 A (the State carries current in tenths of an amp, so 19.9 is the
// largest current below 20 that reaches the node).
// REQ-SAFE-36
TEST(PositionMechanism, StallNeedsStallCurrent) {
  for (const double current_a : {19.9, 20.0}) {
    SCOPED_TRACE(current_a);
    Rig hoist{"hoist",
              MechRobotToml(AbsoluteMechSub(
                  "hoist", 5, 6,
                  "tolerance_rot = 0.05\nstall_time_us = 200000\n"
                  "stall_velocity_rps = 0.05\nstall_current_a = 20.0\n"))};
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

// A stuck limit switch latched in kFaulted must never rezero the motor after a
// device reset drops motor.zeroed(): otherwise a subsequent clear_fault() or
// Driver Station disable/re-enable would enter kReady with a false zero
// mid-travel instead of re-homing.
// REQ-SAFE-36
TEST(PositionMechanism,
     SwitchStuckFaultDoesNotRezeroMidTravelAfterDeviceReset) {
  struct InspectNode : PositionNode {
    explicit InspectNode(Node& node)
        : PositionNode{node}, motor{node, node.name()} {}
    Motor motor;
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
  {
    SCOPED_TRACE("kHomingTimeout during push");
    Rig hood{"hood"};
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
    Rig carriage{"carriage"};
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
    Rig carriage{"carriage"};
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

}  // namespace
}  // namespace talos::mechanisms
