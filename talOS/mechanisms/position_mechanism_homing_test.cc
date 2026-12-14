// PositionMechanism homing (stall, limit-switch settling, and absolute
// CANcoder) on a simulated robot (component tier).

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "talOS/devices/devices.h"
#include "talOS/devices/testing.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/hardware/messages.h"
#include "talOS/hardware/sim_physics.h"
#include "talOS/mechanisms/position_mechanism.h"
#include "talOS/mechanisms/position_mechanism_test_support.h"

namespace talos::mechanisms {
namespace {

using namespace std::chrono_literals;
using hardware::Mode;
using position_mechanism_test::kRobotToml;
using position_mechanism_test::MechRobotToml;
using position_mechanism_test::PauseNode;
using position_mechanism_test::Rig;
using testing::DsPacket;
namespace ds = driver_station;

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
    std::string pos_toml = kRobotToml;
    const std::string needle = "homing_v = -1.0\n";
    pos_toml.replace(pos_toml.find(needle), needle.size(),
                     "homing_v = 1.0\nhome_rot = 1.0\n");
    Rig hood{"hood", pos_toml};
    hood.SetMotor(2.0, 0.0, 5.0);
    hood.Start();
    hood.Drive(0.5, 10ms);  // starts push at 2.0
    EXPECT_EQ(hood.mech().phase(), PositionPhase::kHoming);

    // Backdriven -0.2 rot (opposite to homing_v = +1.0) and stalled under load
    // before homing_min_push_us (200 ms): must not home.
    hood.SetMotor(1.8, 0.0, 30.0);
    hood.Drive(0.5, 90ms);
    hood.ExpectHoming(1.0);

    // Move in homing_v's direction to 2.1 (+0.1 rot from push_start_rot 2.0)
    // and stall before homing_min_push_us: homes cleanly at home_rot (1.0).
    hood.SetMotor(2.1, 0.0, 30.0);
    hood.Drive(0.5, 70ms);
    EXPECT_TRUE(hood.mech().homed());
    EXPECT_NEAR(hood.mech().position_rot(), 1.0, 1e-9);
    EXPECT_EQ(hood.Applied().mode, Mode::kPosition);
    EXPECT_DOUBLE_EQ(hood.Applied().demand, 1.6);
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

// Drives carriage toward its open home switch, then closes the switch while
// moving so the frame zeroes and settling begins.
void ZeroCarriageWhileMoving(Rig<>& carriage) {
  carriage.SetMotor(1.0, -0.5);  // moving down: no stall
  carriage.hw.set_digital_input("carriage", "carriage_home", true);  // open
  carriage.Start();
  carriage.Drive(0.5, 30ms);
  carriage.ExpectHoming(-1.0);
  carriage.hw.set_digital_input("carriage", "carriage_home", false);  // closed
  carriage.Drive(0.5, 30ms);  // the switch sets the frame while moving
  ASSERT_EQ(carriage.mech().phase(), PositionPhase::kHoming);
  ASSERT_FALSE(carriage.mech().homed());
}

// While it settles the mechanism is still homing: neutral, not homed, and
// bounded by homing_timeout_us. One that never comes to rest (back-driven
// past its switch at 0.5 rot/s, ten times homing_stall_rps) faults with the
// homing timeout and never takes a goal. Invalid feedback on the way, which
// SimHardware sends as velocity 0, is no reading, not rest.
// REQ-SAFE-36
TEST(PositionMechanism, LimitSwitchHomingThatNeverSettlesTimesOut) {
  Rig carriage{"carriage"};
  ZeroCarriageWhileMoving(carriage);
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
  ZeroCarriageWhileMoving(carriage);
  carriage.SetMotor(1.0);  // at rest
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
  ZeroCarriageWhileMoving(carriage);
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
  struct Row {
    std::uint32_t velocity_age_us;
    bool homes;
  };
  for (const Row& row : {Row{10'000, true}, Row{10'001, false}}) {
    SCOPED_TRACE(row.velocity_age_us);
    Rig carriage{"carriage"};
    ZeroCarriageWhileMoving(carriage);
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
  ZeroCarriageWhileMoving(carriage);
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
  std::string toml = kRobotToml;
  const std::string r_anchor = "command_timeout_us = 100000\n";
  toml.replace(toml.find(r_anchor), r_anchor.size(),
               r_anchor + "status_hz = 200.0\n");
  const std::string c_anchor = "[subsystems.carriage.motors.carriage]\n";
  toml.replace(toml.find(c_anchor), c_anchor.size(),
               "[subsystems.carriage]\nperiod_us = 4000\n" + c_anchor);
  Rig carriage{"carriage", toml};
  // One State per call: SimHardware publishes it in this 5 ms step, and the
  // 4 ms node reads it at least once before the next.
  const auto state = [&](double velocity_rps, std::uint32_t velocity_age_us) {
    carriage.hw.set_motor("carriage", "carriage", 1.0, velocity_rps, 0,
                          velocity_age_us);
    carriage.Drive(0.5, 5ms);
  };
  ZeroCarriageWhileMoving(carriage);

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
  std::string toml = kRobotToml;
  const std::string needle = "home_margin_rot = 0.2\n";
  toml.replace(toml.find(needle), needle.size(), "home_margin_rot = 0.25\n");
  for (const double raw_rot : {4.75, std::nextafter(4.75, 0.0)}) {
    const bool stuck = raw_rot < 4.75;
    SCOPED_TRACE(stuck ? "past the margin" : "at the margin");
    Rig top{"top", toml};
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
    const std::string toml = MechRobotToml(
        "[subsystems.wrist.motors.wrist]\ncan_id = 8\n"
        "[subsystems.wrist.sensors.angle]\ntype = \"CANcoder\"\ncan_id = 9\n"
        "[subsystems.wrist.wrist]\ntolerance_rot = 0.01\nhoming = "
        "\"absolute\"\n"
        "absolute_sensor = \"angle\"\nabsolute_offset_rot = 0.25\n"
        "absolute_rot_per_sensor_rot = " +
        std::string{row.ratio} + "\n" + row.travel + "\n");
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
