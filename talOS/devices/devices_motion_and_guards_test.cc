#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include "bridge/bridge_status_generated.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/devices/access.h"
#include "talOS/devices/devices.h"
#include "talOS/devices/devices_test_support.h"
#include "talOS/devices/testing.h"
#include "talOS/hardware/gateway.h"
#include "talOS/hardware/packet.h"
#include "talOS/node/testing.h"

namespace talos {
namespace {

using namespace std::chrono_literals;
using devices_test_support::kAbsoluteFrame;
using devices_test_support::kRobotToml;
using devices_test_support::LastCommand;
using devices_test_support::LatestState;
using devices_test_support::Mech;
using devices_test_support::MechTest;
using devices_test_support::Mode;
using devices_test_support::Packet;
using devices_test_support::Sim;
using devices_test_support::SimHardware;
using devices_test_support::ThrowsContaining;

TEST(Devices, RezeroSharesSoftwareFramesAndPreservesHardwareLimits) {
  std::string toml{kRobotToml};
  toml.insert(toml.find("[subsystems.mech.digital_outputs"),
              std::string{kAbsoluteFrame} +
                  "soft_limits = true\nreverse_limit_rot = -0.5\n"
                  "forward_limit_rot = 0.4\n");
  auto sim = Sim::FromToml(toml);
  auto& mech = sim.add<Mech>("mech");
  Motor other{sim.node("mech"), "b"};
  Gyro other_gyro{sim.node("mech"), "gyro"};
  auto hw = std::make_unique<SimHardware>(sim);
  hw->set_motor("mech", "b", 0.25, 2);
  hw->set_gyro("mech", "gyro", 0.75, -0.5);
  sim.step(10ms);
  mech.b.rezero(-1);
  mech.gyro.rezero();
  EXPECT_DOUBLE_EQ(other.position(), -1);
  EXPECT_DOUBLE_EQ(other.velocity(), 2);
  EXPECT_DOUBLE_EQ(other_gyro.yaw(), 0);
  EXPECT_DOUBLE_EQ(other_gyro.yaw_rate(), -0.5);
  other.rezero(-1);
  other_gyro.rezero();
  EXPECT_DOUBLE_EQ(mech.b.position(), -1);
  EXPECT_DOUBLE_EQ(mech.gyro.yaw(), 0);
  mech.b_motion_magic = 0;
  sim.step(10ms);
  EXPECT_EQ(hw->motor_request("mech", "b").mode, Mode::kNeutral);
  hw->enable();
  sim.step(10ms);
  EXPECT_DOUBLE_EQ(hw->motor_request("mech", "b").demand, 0.4);
  mech.b.rezero(std::numeric_limits<double>::quiet_NaN());
  mech.gyro.rezero(std::numeric_limits<double>::infinity());
  EXPECT_DOUBLE_EQ(other.position(), -1);
  EXPECT_DOUBLE_EQ(other_gyro.yaw(), 0);
  hw->set_connected("mech", "b", false);
  hw->set_connected("mech", "gyro", false);
  sim.step(10ms);
  mech.b.rezero(10);
  mech.gyro.rezero(10);
  hw->set_connected("mech", "b", true);
  hw->set_connected("mech", "gyro", true);
  sim.step(10ms);
  EXPECT_DOUBLE_EQ(other.position(), -1);
  EXPECT_DOUBLE_EQ(other_gyro.yaw(), 0);
  hw.reset();
  sim.step(200ms);
  mech.b.rezero(10);
  mech.gyro.rezero(10);
  EXPECT_DOUBLE_EQ(other.position(), -1);
  EXPECT_DOUBLE_EQ(other_gyro.yaw(), 0);
}

// REQ-SAFE-05: a rezero pairs the motor's position with inputs read as of the
// State (a switch, a stop, a constant), so it takes only a position sampled
// at most two status periods (10 ms at the default 200 Hz) before that
// State; an older one is refused, zeroed() stays false, and a later call on
// a fresh sample takes.
TEST_F(MechTest, RezeroRefusesAPositionOlderThanTwoStatusPeriods) {
  EXPECT_EQ(RezeroAgeBound(link.config().hardware), 10ms);
  hw->set_motor("mech", "b", 3, 1, 10'001, 0);
  sim.step(10ms);
  ASSERT_TRUE(mech.b.connected());
  mech.b.rezero(1);
  EXPECT_FALSE(mech.b.zeroed());
  EXPECT_DOUBLE_EQ(mech.b.position(), 3);
  hw->set_motor("mech", "b", 3, 1, 10'000, 0);
  sim.step(10ms);
  mech.b.rezero(1);
  EXPECT_TRUE(mech.b.zeroed());
  EXPECT_DOUBLE_EQ(mech.b.position(), 1);
}

// REQ-SAFE-05: non-finite, disconnected, and stale-state rezero() calls on an
// unzeroed rezero-frame motor leave zeroed() false and keep set_position and
// set_motion_magic neutral.
TEST(Devices, InvalidRezeroLeavesUnzeroedMotorNeutralInPositionModes) {
  struct PositionMotor {
    explicit PositionMotor(Node& n) : m{n, "b"} { AllowUntargetedOutputs(n); }
    void update() {
      if (mode == Mode::kPosition) {
        m.set_position(1.0);
      } else {
        m.set_motion_magic(1.0);
      }
    }
    Motor m;
    Mode mode = Mode::kPosition;
  };
  auto sim = Sim::FromToml(kRobotToml);
  auto& mech = sim.add<PositionMotor>("mech");
  SimHardware hw{sim};
  hw.enable();
  hw.set_motor("mech", "b", 3.0, 0.0);
  sim.step(10ms);
  ASSERT_TRUE(mech.m.connected());
  ASSERT_FALSE(mech.m.zeroed());

  const auto expect_unzeroed_and_neutral = [&](const char* stage) {
    EXPECT_FALSE(mech.m.zeroed()) << stage;
    mech.mode = Mode::kPosition;
    sim.step(10ms);
    auto cmd = LastCommand(sim);
    ASSERT_TRUE(cmd.has_value()) << stage;
    EXPECT_EQ(cmd->motors[0].mode, Mode::kNeutral) << stage << " (position)";
    mech.mode = Mode::kMotionMagic;
    sim.step(10ms);
    cmd = LastCommand(sim);
    ASSERT_TRUE(cmd.has_value()) << stage;
    EXPECT_EQ(cmd->motors[0].mode, Mode::kNeutral)
        << stage << " (motion magic)";
  };

  mech.m.rezero(std::numeric_limits<double>::quiet_NaN());
  expect_unzeroed_and_neutral("rezero(NaN)");

  mech.m.rezero(std::numeric_limits<double>::infinity());
  expect_unzeroed_and_neutral("rezero(+Inf)");

  hw.set_connected("mech", "b", false);
  sim.step(10ms);
  ASSERT_FALSE(mech.m.connected());
  mech.m.rezero(0.0);
  EXPECT_FALSE(mech.m.zeroed());
  hw.set_connected("mech", "b", true);
  sim.step(10ms);
  ASSERT_TRUE(mech.m.connected());
  expect_unzeroed_and_neutral("rezero(0) while disconnected");

  hw.lose_states(25);  // 125 ms > 100 ms command_timeout_us
  sim.step(110ms);
  ASSERT_FALSE(sim.node("mech").extension<HardwareLink>().fresh());
  mech.m.rezero(0.0);
  EXPECT_FALSE(mech.m.zeroed());
  // Neutral while stale, and still unzeroed/neutral once fresh enabled
  // /hw/state resumes (same boot, no device reset).
  mech.mode = Mode::kPosition;
  sim.step(5ms);
  auto stale_cmd = LastCommand(sim);
  ASSERT_TRUE(stale_cmd.has_value());
  EXPECT_EQ(stale_cmd->motors[0].mode, Mode::kNeutral);
  mech.mode = Mode::kMotionMagic;
  sim.step(5ms);
  stale_cmd = LastCommand(sim);
  ASSERT_TRUE(stale_cmd.has_value());
  EXPECT_EQ(stale_cmd->motors[0].mode, Mode::kNeutral);

  sim.step(20ms);  // past the 25 lost ticks; /hw/state is fresh and enabled
  ASSERT_TRUE(robot_enabled(sim.node("mech")));
  expect_unzeroed_and_neutral("rezero(0) while /hw/state stale");

  // Control: a valid rezero(0) now zeroes the motor and unlocks both modes.
  mech.m.rezero(0.0);
  EXPECT_TRUE(mech.m.zeroed());
  mech.mode = Mode::kPosition;
  sim.step(10ms);
  EXPECT_EQ(hw.motor_request("mech", "b").mode, Mode::kPosition);
  mech.mode = Mode::kMotionMagic;
  sim.step(10ms);
  EXPECT_EQ(hw.motor_request("mech", "b").mode, Mode::kMotionMagic);
}

// REQ-SAFE-05
// A zero holds only in the hardware frame it was taken in: a node restart
// (a new node) starts unzeroed, a disconnect keeps it, a reset seen in
// consecutive gateway States drops only the zero of the device it masked
// (also when that device was already invalid, as after a power loss), and a
// gateway boot change drops every zero. Dropping does not move position().
TEST_F(MechTest, RezeroIsDroppedWhenTheHardwareFrameMayHaveRestarted) {
  hw->set_motor("mech", "b", 3, 0);
  hw->set_gyro("mech", "gyro", 0.25, 0);
  sim.step(10ms);
  EXPECT_FALSE(mech.b.zeroed());
  mech.a.rezero();
  mech.b.rezero();
  mech.gyro.rezero();
  ASSERT_TRUE(mech.b.zeroed());

  hw->set_connected("mech", "b", false);
  sim.step(10ms);
  hw->set_connected("mech", "b", true);
  sim.step(10ms);
  EXPECT_TRUE(mech.b.zeroed());

  hw->reset_device("mech", "b");
  sim.step(20ms);
  ASSERT_TRUE(mech.b.connected());
  EXPECT_FALSE(mech.b.zeroed());
  EXPECT_DOUBLE_EQ(mech.b.position(), 0);
  EXPECT_TRUE(mech.a.zeroed());
  EXPECT_TRUE(mech.gyro.zeroed());

  // Power loss: b is already invalid when the gateway counts its reset.
  mech.b.rezero();
  hw->set_connected("mech", "b", false);
  sim.step(10ms);
  hw->reset_device("mech", "b");
  sim.step(10ms);
  hw->set_connected("mech", "b", true);
  sim.step(20ms);
  EXPECT_FALSE(mech.b.zeroed());
  EXPECT_TRUE(mech.a.zeroed());
  EXPECT_TRUE(mech.gyro.zeroed());

  hw->reboot();
  sim.step(10ms);
  EXPECT_FALSE(mech.a.zeroed());
  EXPECT_FALSE(mech.gyro.zeroed());
  EXPECT_DOUBLE_EQ(mech.gyro.yaw(), 0);
}

// REQ-SAFE-05
// Position goals need a frame no reset has restarted. A rotor-feedback motor
// has none until the node rezeroes it: never zeroed, or after a reset drops
// the zero (its own, then an unattributable one in States that were lost, or a
// gateway reboot); other modes drive regardless. A remote CANcoder's absolute
// frame drives from the first state and keeps its zero through its own reset
// and a gateway reboot.
TEST(Devices, PositionGoalsWaitForARezeroUnlessTheFrameIsAbsolute) {
  struct Positioner {
    explicit Positioner(Node& n) : absolute{n, "a"}, rotor{n, "b"} {
      AllowUntargetedOutputs(n);
    }
    void update() {
      if (absolute_mode == Mode::kMotionMagic) {
        absolute.set_motion_magic(0.25);
      } else {
        absolute.set_position(0.25);
      }
      switch (rotor_mode) {
        case Mode::kVoltage:
          rotor.set_voltage(3);
          break;
        case Mode::kPosition:
          rotor.set_position(1);
          break;
        default:
          rotor.set_motion_magic(1);
          break;
      }
    }
    Motor absolute, rotor;
    Mode absolute_mode = Mode::kPosition;
    Mode rotor_mode = Mode::kMotionMagic;
  };
  std::string toml{kRobotToml};
  toml.insert(toml.find("can_id = 1\n") + 11,
              "feedback = \"RemoteCANcoder\"\nfeedback_sensor = \"cc\"\n"
              "position_frame = \"absolute\"\n");
  auto sim = Sim::FromToml(toml);
  auto& mech = sim.add<Positioner>("mech");
  SimHardware hw{sim};
  hw.enable();
  hw.set_motor("mech", "b", 3, 0);
  sim.step(10ms);
  EXPECT_EQ(hw.motor_request("mech", "b").mode, Mode::kNeutral);
  EXPECT_EQ(hw.motor_request("mech", "a").mode, Mode::kPosition);
  mech.absolute_mode = Mode::kMotionMagic;
  mech.rotor_mode = Mode::kPosition;
  sim.step(10ms);
  EXPECT_EQ(hw.motor_request("mech", "b").mode, Mode::kNeutral);
  EXPECT_EQ(hw.motor_request("mech", "a").mode, Mode::kMotionMagic);
  EXPECT_DOUBLE_EQ(hw.motor_request("mech", "a").demand, 0.25);
  mech.absolute_mode = Mode::kPosition;
  mech.rotor_mode = Mode::kVoltage;
  sim.step(10ms);
  EXPECT_EQ(hw.motor_request("mech", "b").mode, Mode::kVoltage);

  mech.rotor.rezero();
  mech.absolute.rezero(-1);
  mech.rotor_mode = Mode::kPosition;
  sim.step(10ms);
  EXPECT_EQ(hw.motor_request("mech", "b").mode, Mode::kPosition);
  EXPECT_DOUBLE_EQ(hw.motor_request("mech", "b").demand, 4);
  mech.rotor_mode = Mode::kMotionMagic;
  sim.step(10ms);
  EXPECT_EQ(hw.motor_request("mech", "b").mode, Mode::kMotionMagic);
  EXPECT_DOUBLE_EQ(hw.motor_request("mech", "b").demand, 4);

  hw.reset_device("mech", "b");
  sim.step(20ms);
  ASSERT_TRUE(mech.rotor.connected());
  EXPECT_FALSE(mech.rotor.zeroed());
  EXPECT_EQ(hw.motor_request("mech", "b").mode, Mode::kNeutral);
  mech.rotor_mode = Mode::kPosition;
  sim.step(10ms);
  EXPECT_EQ(hw.motor_request("mech", "b").mode, Mode::kNeutral);
  mech.rotor.rezero();
  sim.step(10ms);
  EXPECT_EQ(hw.motor_request("mech", "b").mode, Mode::kPosition);
  mech.rotor_mode = Mode::kMotionMagic;
  sim.step(10ms);
  EXPECT_EQ(hw.motor_request("mech", "b").mode, Mode::kMotionMagic);

  hw.lose_states(2);
  hw.reset_device("mech", "a");
  sim.step(20ms);
  ASSERT_TRUE(mech.absolute.connected());
  EXPECT_FALSE(mech.rotor.zeroed());
  EXPECT_EQ(hw.motor_request("mech", "b").mode, Mode::kNeutral);
  EXPECT_TRUE(mech.absolute.zeroed());
  EXPECT_EQ(hw.motor_request("mech", "a").mode, Mode::kPosition);
  EXPECT_DOUBLE_EQ(hw.motor_request("mech", "a").demand, 1.25);
  mech.absolute_mode = Mode::kMotionMagic;
  sim.step(10ms);
  EXPECT_EQ(hw.motor_request("mech", "a").mode, Mode::kMotionMagic);
  EXPECT_DOUBLE_EQ(hw.motor_request("mech", "a").demand, 1.25);
  mech.absolute_mode = Mode::kPosition;
  mech.rotor.rezero();
  sim.step(10ms);
  EXPECT_EQ(hw.motor_request("mech", "b").mode, Mode::kMotionMagic);

  hw.reboot();
  sim.step(10ms);
  EXPECT_FALSE(mech.rotor.zeroed());
  EXPECT_EQ(hw.motor_request("mech", "b").mode, Mode::kNeutral);
  mech.rotor_mode = Mode::kPosition;
  sim.step(10ms);
  EXPECT_EQ(hw.motor_request("mech", "b").mode, Mode::kNeutral);
  EXPECT_TRUE(mech.absolute.zeroed());
  EXPECT_EQ(hw.motor_request("mech", "a").mode, Mode::kPosition);
  EXPECT_DOUBLE_EQ(hw.motor_request("mech", "a").demand, 1.25);
  mech.absolute_mode = Mode::kMotionMagic;
  sim.step(10ms);
  EXPECT_EQ(hw.motor_request("mech", "a").mode, Mode::kMotionMagic);
  EXPECT_DOUBLE_EQ(hw.motor_request("mech", "a").demand, 1.25);
}

// REQ-SAFE-05: a device reset counted in a consecutive gateway State
// (sequence + 1) masks the reset device together with its remote-sensor
// consumers and followers, dropping their rezero-frame zeros (and holding
// their position/motion-magic goals neutral) while keeping unrelated devices'
// zeros intact.
TEST(Devices, ConsecutiveResetMasksRemoteSensorConsumerAndFollowerZeros) {
  constexpr const char* kChainToml = R"(
[robot]
period_us = 5000
command_timeout_us = 100000

[subsystems.mech.sensors.cc]
type = "CANcoder"
can_id = 1
[subsystems.mech.sensors.gyro]
type = "Pigeon2"
can_id = 2
[subsystems.mech.motors.remote]
can_id = 3
feedback = "RemoteCANcoder"
feedback_sensor = "cc"
[subsystems.mech.motors.master]
can_id = 4
[subsystems.mech.motors.follower]
can_id = 5
follow = "master"
[subsystems.mech.motors.unrelated]
can_id = 6
)";
  struct Chain {
    explicit Chain(Node& n)
        : remote{n, "remote"},
          master{n, "master"},
          follower{n, "follower"},
          unrelated{n, "unrelated"},
          gyro{n, "gyro"} {
      AllowUntargetedOutputs(n);
    }
    void update() {
      if (remote_motion_magic) {
        remote.set_motion_magic(1.0);
      } else {
        remote.set_position(1.0);
      }
      master.set_position(1.0);
      follower.set_position(1.0);
      unrelated.set_position(1.0);
    }
    Motor remote, master, follower, unrelated;
    Gyro gyro;
    bool remote_motion_magic = true;
  };

  auto sim = Sim::FromToml(kChainToml);
  auto& mech = sim.add<Chain>("mech");
  SimHardware hw{sim};
  hw.enable();
  sim.step(10ms);
  mech.remote.rezero();
  mech.master.rezero();
  mech.follower.rezero();
  mech.unrelated.rezero();
  mech.gyro.rezero();
  sim.step(10ms);
  ASSERT_EQ(hw.motor_request("mech", "remote").mode, Mode::kMotionMagic);
  ASSERT_EQ(hw.motor_request("mech", "master").mode, Mode::kPosition);
  ASSERT_EQ(hw.motor_request("mech", "follower").mode, Mode::kPosition);
  ASSERT_EQ(hw.motor_request("mech", "unrelated").mode, Mode::kPosition);

  // Consecutive-State (sequence + 1) reset of the remote CANcoder drops the
  // rezero-frame consumer's zero and holds both motion-magic and position
  // neutral, while unrelated motors and the gyro keep theirs.
  const std::uint64_t seq_before_cc = LatestState(sim).sequence;
  hw.reset_device("mech", "cc");
  sim.step(5ms);
  ASSERT_EQ(LatestState(sim).sequence, seq_before_cc + 1);
  ASSERT_EQ(LatestState(sim).counters.device_reset_count, 1u);
  sim.step(20ms);  // drain reset State and restore
  ASSERT_TRUE(mech.remote.connected());
  EXPECT_FALSE(mech.remote.zeroed());
  EXPECT_EQ(hw.motor_request("mech", "remote").mode, Mode::kNeutral);
  mech.remote_motion_magic = false;
  sim.step(10ms);
  EXPECT_EQ(hw.motor_request("mech", "remote").mode, Mode::kNeutral);
  EXPECT_TRUE(mech.master.zeroed());
  EXPECT_TRUE(mech.follower.zeroed());
  EXPECT_TRUE(mech.unrelated.zeroed());
  EXPECT_TRUE(mech.gyro.zeroed());
  EXPECT_EQ(hw.motor_request("mech", "unrelated").mode, Mode::kPosition);

  // Rezero remote, then reset master in a consecutive State: both master and
  // its follower drop their zeros and go neutral, while remote, unrelated and
  // gyro keep theirs.
  mech.remote_motion_magic = true;
  mech.remote.rezero();
  sim.step(10ms);
  ASSERT_TRUE(mech.remote.zeroed());
  ASSERT_EQ(hw.motor_request("mech", "remote").mode, Mode::kMotionMagic);

  const std::uint64_t seq_before_master = LatestState(sim).sequence;
  hw.reset_device("mech", "master");
  sim.step(5ms);
  ASSERT_EQ(LatestState(sim).sequence, seq_before_master + 1);
  ASSERT_EQ(LatestState(sim).counters.device_reset_count, 2u);
  sim.step(20ms);  // drain reset State and restore
  ASSERT_TRUE(mech.master.connected());
  ASSERT_TRUE(mech.follower.connected());
  EXPECT_FALSE(mech.master.zeroed());
  EXPECT_FALSE(mech.follower.zeroed());
  EXPECT_EQ(hw.motor_request("mech", "master").mode, Mode::kNeutral);
  EXPECT_EQ(hw.motor_request("mech", "follower").mode, Mode::kNeutral);
  EXPECT_TRUE(mech.remote.zeroed());
  EXPECT_TRUE(mech.unrelated.zeroed());
  EXPECT_TRUE(mech.gyro.zeroed());
  EXPECT_EQ(hw.motor_request("mech", "remote").mode, Mode::kMotionMagic);
  EXPECT_EQ(hw.motor_request("mech", "unrelated").mode, Mode::kPosition);
}

// REQ-SAFE-04
TEST_F(MechTest, NonFiniteDemandIsNeutral) {
  hw->enable();
  for (const double demand : {std::numeric_limits<double>::quiet_NaN(),
                              std::numeric_limits<double>::infinity(),
                              -std::numeric_limits<double>::infinity()}) {
    mech.a_velocity = demand;
    sim.step(10ms);
    EXPECT_EQ(hw->motor_request("mech", "a").mode, Mode::kNeutral);
  }
}

// REQ-SAFE-04: non-finite feedforward (NaN, +Inf, -Inf) neutralizes only the
// affected motor and increments its clamped_count() once per call, while a
// sibling motor on the same node keeps driving untouched.
TEST(Devices, NonFiniteFeedforwardNeutralizesOnlyAffectedMotor) {
  struct DualMotor {
    explicit DualMotor(Node& n) : a{n, "a"}, b{n, "b"} {
      AllowUntargetedOutputs(n);
    }
    void update() {
      switch (mode) {
        case Mode::kVelocity:
          a.set_velocity(10.0, ff, 1);
          break;
        case Mode::kPosition:
          a.set_position(1.0, ff, 1);
          break;
        case Mode::kMotionMagic:
          a.set_motion_magic(1.0, ff, 1);
          break;
        default:
          a.stop();
          break;
      }
      b.set_voltage(4.0);
    }
    Motor a, b;
    Mode mode = Mode::kVelocity;
    double ff = 0.5;
  };
  auto sim = Sim::FromToml(kRobotToml);
  auto& mech = sim.add<DualMotor>("mech");
  SimHardware hw{sim};
  hw.enable();
  sim.step(10ms);
  mech.a.rezero();
  ASSERT_TRUE(mech.a.zeroed());

  constexpr double kInf = std::numeric_limits<double>::infinity();
  for (const Mode mode :
       {Mode::kVelocity, Mode::kPosition, Mode::kMotionMagic}) {
    mech.mode = mode;
    mech.ff = 0.5;
    sim.step(5ms);
    ASSERT_EQ(hw.motor_request("mech", "a").mode, mode);
    ASSERT_EQ(hw.motor_request("mech", "b").mode, Mode::kVoltage);

    for (const double ff :
         {std::numeric_limits<double>::quiet_NaN(), kInf, -kInf}) {
      SCOPED_TRACE(ff);
      const std::uint64_t a_before = mech.a.clamped_count();
      const std::uint64_t b_before = mech.b.clamped_count();
      mech.ff = ff;
      sim.step(5ms);  // one tick
      const auto a_req = hw.motor_request("mech", "a");
      EXPECT_EQ(a_req.mode, Mode::kNeutral);
      EXPECT_EQ(a_req.demand, 0.0);
      EXPECT_EQ(a_req.feedforward_v, 0.0);
      EXPECT_EQ(a_req.slot, 0);
      EXPECT_EQ(mech.a.clamped_count(), a_before + 1);
      const auto b_req = hw.motor_request("mech", "b");
      EXPECT_EQ(b_req.mode, Mode::kVoltage);
      EXPECT_DOUBLE_EQ(b_req.demand, 4.0);
      EXPECT_EQ(mech.b.clamped_count(), b_before);
    }

    mech.ff = 0.5;
    sim.step(5ms);
    EXPECT_EQ(hw.motor_request("mech", "a").mode, mode);
    EXPECT_DOUBLE_EQ(hw.motor_request("mech", "a").feedforward_v, 0.5);
  }
}

// kRobotToml with `keys` added to motor a's table.
std::string WithMotorAKeys(std::string_view keys) {
  std::string toml{kRobotToml};
  toml.insert(toml.find("can_id = 1\n") + 11, keys);
  return toml;
}
constexpr std::string_view kTorqueKeys =
    "foc = true\nmax_torque_current_a = 5\n";

// Asks motor a for `amperes` of torque current while it holds one, and
// drives b at 3 V every tick, so a neutralized a shows b untouched.
struct Torquer {
  explicit Torquer(Node& n) : a{n, "a"}, b{n, "b"} {
    AllowUntargetedOutputs(n);
  }
  void update() {
    if (amperes) a.set_torque_current(*amperes);
    b.set_voltage(3);
  }
  Motor a, b;
  std::optional<double> amperes;
};

// A torque-current demand goes out as stator amperes with no feedforward on
// slot 0, and 0 A stays a torque-current request, not neutral. Not a
// position mode, so no rezero holds it: motor a, on rotor feedback, has never
// been rezeroed.
// REQ-SAFE-43
TEST(Devices, TorqueCurrentGoesOutAsStatorAmperesOnSlotZero) {
  auto sim = Sim::FromToml(WithMotorAKeys(kTorqueKeys));
  auto& mech = sim.add<Torquer>("mech");
  SimHardware hw{sim};
  hw.enable();
  mech.amperes = 2.5;
  sim.step(10ms);
  ASSERT_FALSE(mech.a.zeroed());
  const auto a = hw.motor_request("mech", "a");
  EXPECT_EQ(a.mode, Mode::kTorqueCurrent);
  EXPECT_EQ(a.demand, 2.5);
  EXPECT_EQ(a.feedforward_v, 0.0);
  EXPECT_EQ(a.slot, 0);

  mech.amperes = 0.0;
  sim.step(10ms);
  EXPECT_EQ(hw.motor_request("mech", "a").mode, Mode::kTorqueCurrent);
  EXPECT_EQ(hw.motor_request("mech", "a").demand, 0.0);
}

// A non-finite torque-current demand neutralizes that motor alone, and
// counts as an adjusted call. Its bounds are in EveryClampHoldsAtBothBounds.
// REQ-SAFE-43
TEST(Devices, TorqueCurrentNonFiniteNeutralizesThatMotorAlone) {
  auto sim = Sim::FromToml(WithMotorAKeys(kTorqueKeys));
  auto& mech = sim.add<Torquer>("mech");
  SimHardware hw{sim};
  hw.enable();
  mech.amperes = 1;
  sim.step(10ms);
  constexpr double kInf = std::numeric_limits<double>::infinity();
  for (const double amperes :
       {std::numeric_limits<double>::quiet_NaN(), kInf, -kInf}) {
    SCOPED_TRACE(amperes);
    const std::uint64_t before = mech.a.clamped_count();
    mech.amperes = amperes;
    sim.step(5ms);  // one tick
    const auto a = hw.motor_request("mech", "a");
    EXPECT_EQ(a.mode, Mode::kNeutral);
    EXPECT_EQ(a.demand, 0.0);
    EXPECT_EQ(mech.a.clamped_count() - before, 1u);
    EXPECT_EQ(hw.motor_request("mech", "b").mode, Mode::kVoltage);
  }
}

// A motor whose config does not allow torque current refuses the demand in
// update(), enabled or not, naming the motor and the key it lacks.
// REQ-SAFE-43
TEST(Devices, TorqueCurrentThrowsUnlessTheMotorAllowsIt) {
  struct Case {
    std::string_view keys;
    std::string_view missing;
  };
  for (const auto& [keys, missing] :
       {Case{"", "foc = true"}, Case{"foc = true\n", "max_torque_current_a"}}) {
    SCOPED_TRACE(missing);
    auto sim = Sim::FromToml(WithMotorAKeys(keys));
    sim.add<Torquer>("mech").amperes = 1;
    EXPECT_TRUE(ThrowsContaining<std::invalid_argument>([&] { sim.step(10ms); },
                                                        {"'a'", missing}));
  }
}

struct Misnamed {
  explicit Misnamed(Node& n) : motor{n, "c"} {}
  Motor motor;
};

TEST(Devices, UnknownDeviceThrows) {
  auto sim = Sim::FromToml(kRobotToml);
  EXPECT_THROW(sim.add<Misnamed>("mech"), std::invalid_argument);
  EXPECT_THROW(SimHardware{sim}.motor_request("mech", "c"),
               std::invalid_argument);
}

struct OutputSetterCase {
  const char* name;
  const char* device;
  void (*call)(Motor&, DigitalOutput&, PwmOutput&);
};

constexpr std::array<OutputSetterCase, 10> kOutputSetterCases = {{
    {"Motor::set_duty_cycle", "'a'",
     [](Motor& m, DigitalOutput&, PwmOutput&) { m.set_duty_cycle(0.5); }},
    {"Motor::set_voltage", "'a'",
     [](Motor& m, DigitalOutput&, PwmOutput&) { m.set_voltage(6.0); }},
    {"Motor::set_velocity", "'a'",
     [](Motor& m, DigitalOutput&, PwmOutput&) { m.set_velocity(10.0); }},
    {"Motor::set_position", "'a'",
     [](Motor& m, DigitalOutput&, PwmOutput&) { m.set_position(1.0); }},
    {"Motor::set_motion_magic", "'a'",
     [](Motor& m, DigitalOutput&, PwmOutput&) { m.set_motion_magic(1.0); }},
    {"Motor::set_torque_current", "'a'",
     [](Motor& m, DigitalOutput&, PwmOutput&) { m.set_torque_current(2.0); }},
    {"Motor::stop", "'a'",
     [](Motor& m, DigitalOutput&, PwmOutput&) { m.stop(); }},
    {"DigitalOutput::set", "'led'",
     [](Motor&, DigitalOutput& d, PwmOutput&) { d.set(true); }},
    {"PwmOutput::set", "'servo'",
     [](Motor&, DigitalOutput&, PwmOutput& p) { p.set(0.5); }},
    {"PwmOutput::stop", "'servo'",
     [](Motor&, DigitalOutput&, PwmOutput& p) { p.stop(); }},
}};

template <class Fn>
void ExpectLogicErrorNaming(Fn&& fn, std::string_view device) {
  EXPECT_TRUE(
      ThrowsContaining<std::logic_error>(std::forward<Fn>(fn), {device}));
}

// The flush after each update() sends neutral for every output that update()
// did not set, so a 20 ms every() on a 5 ms node would drive its motor one
// tick in four. Outputs set outside update() are refused, naming the device;
// a constructor command (flushed at most once, on the first tick) is too.
// REQ-SAFE-06: setters called outside update() throw, naming the device
TEST(Devices, OutputSettersOutsideUpdateThrow) {
  // Both set() and stop() are output setters: no pulse from the constructor
  // would still be a command outside update().
  struct EagerServoSet {
    explicit EagerServoSet(Node& n) : s{n, "servo"} { s.set(0.5); }
    PwmOutput s;
  };
  struct EagerServoStop {
    explicit EagerServoStop(Node& n) : s{n, "servo"} { s.stop(); }
    PwmOutput s;
  };
  struct EagerLed {
    explicit EagerLed(Node& n) : l{n, "led"} { l.set(true); }
    DigitalOutput l;
  };
  struct EagerMotor {
    explicit EagerMotor(Node& n) : m{n, "a"} { m.set_voltage(6); }
    Motor m;
  };
  const auto check_ctor = [](auto add, std::string_view device) {
    ExpectLogicErrorNaming(
        [&] {
          auto sim = Sim::FromToml(kRobotToml);
          add(sim);
        },
        device);
  };
  check_ctor([](Sim& s) { s.add<EagerServoSet>("mech"); }, "'servo'");
  check_ctor([](Sim& s) { s.add<EagerServoStop>("mech"); }, "'servo'");
  check_ctor([](Sim& s) { s.add<EagerLed>("mech"); }, "'led'");
  check_ctor([](Sim& s) { s.add<EagerMotor>("mech"); }, "'a'");

  // Every Motor, DigitalOutput and PwmOutput setter called from every() throws
  // std::logic_error naming the device (with torque current configured so the
  // update()-gate fires before any config check).
  struct Pulser {
    explicit Pulser(Node& node)
        : motor{node, "a"}, led{node, "led"}, servo{node, "servo"} {
      node.every(20ms, [this] { call(motor, led, servo); });
    }
    void update() {}
    Motor motor;
    DigitalOutput led;
    PwmOutput servo;
    void (*call)(Motor&, DigitalOutput&, PwmOutput&) = nullptr;
  };
  const std::string torque_toml = WithMotorAKeys(kTorqueKeys);
  for (const auto& [name, device, call] : kOutputSetterCases) {
    SCOPED_TRACE(name);
    auto sim = Sim::FromToml(torque_toml);
    sim.add<Pulser>("mech").call = call;
    ExpectLogicErrorNaming([&] { sim.step(50ms); }, device);
  }
}

// A message callback runs on the loop thread but outside update(); another
// thread can call a setter while update() runs. Both would command the
// hardware outside the tick that flushes it.
// REQ-SAFE-06: a setter from a callback or off the loop thread throws naming
// the device
TEST(Devices, OutputSettersFromACallbackOrAnotherThreadThrow) {
  struct Listener {
    explicit Listener(Node& n)
        : motor{n, "a"},
          led{n, "led"},
          servo{n, "servo"},
          poke{n.subscribe<::bridge::BridgeStatus>(
              "/test/poke", [this](const ::bridge::BridgeStatus&) {
                call(motor, led, servo);
              })} {
      AllowUntargetedOutputs(n);
    }
    void update() {}
    Motor motor;
    DigitalOutput led;
    PwmOutput servo;
    Subscription<::bridge::BridgeStatus> poke;
    void (*call)(Motor&, DigitalOutput&, PwmOutput&) = nullptr;
  };
  struct Threaded {
    explicit Threaded(Node& n)
        : motor{n, "a"}, led{n, "led"}, servo{n, "servo"} {
      AllowUntargetedOutputs(n);
    }
    void update() {
      std::thread other{[this] {
        for (std::size_t i = 0; i < kOutputSetterCases.size(); ++i) {
          try {
            kOutputSetterCases[i].call(motor, led, servo);
            errors[i] = "accepted";
          } catch (const std::logic_error& thrown) {
            errors[i] = thrown.what();
          }
        }
      }};
      other.join();
    }
    Motor motor;
    DigitalOutput led;
    PwmOutput servo;
    std::array<std::string, kOutputSetterCases.size()> errors;
  };
  const std::string torque_toml = WithMotorAKeys(kTorqueKeys);
  for (const auto& [name, device, call] : kOutputSetterCases) {
    SCOPED_TRACE(name);
    auto sim = Sim::FromToml(torque_toml);
    sim.add<Listener>("mech").call = call;
    sim.publish("/test/poke", ::bridge::BridgeStatus{});
    ExpectLogicErrorNaming([&] { sim.step(10ms); }, device);
  }
  auto sim = Sim::FromToml(torque_toml);
  auto& threaded = sim.add<Threaded>("mech");
  sim.step(10ms);
  for (std::size_t i = 0; i < kOutputSetterCases.size(); ++i) {
    SCOPED_TRACE(kOutputSetterCases[i].name);
    EXPECT_NE(threaded.errors[i].find(kOutputSetterCases[i].device),
              std::string::npos)
        << threaded.errors[i];
  }
}

// The opt-out is fixed with the node: from update() it is refused, naming
// the node.
// REQ-SAFE-42
TEST(Devices, AllowUntargetedOutputsOnlyInTheConstructor) {
  struct Late {
    explicit Late(Node& n) : node{n}, motor{n, "a"} {}
    void update() { AllowUntargetedOutputs(node); }
    Node& node;
    Motor motor;
  };
  auto sim = Sim::FromToml(kRobotToml);
  sim.add<Late>("mech");
  ExpectLogicErrorNaming([&] { sim.step(10ms); }, "mech");
}

// RequireInUpdate is the output setters' rule for a layer that holds a
// request for the flush (talOS/mechanisms): accepted in update(), refused
// from the constructor and from every(), naming what was called.
TEST(Devices, RequireInUpdateRefusesOutsideUpdate) {
  struct Requester {
    explicit Requester(Node& n) : node{n} {
      node.every(20ms, [this] { RequireInUpdate(node, "Lift::set_goal"); });
    }
    void update() {
      RequireInUpdate(node, "Lift::set_goal");
      ++updates;
    }
    Node& node;
    int updates = 0;
  };
  struct EagerRequester {
    explicit EagerRequester(Node& n) { RequireInUpdate(n, "Lift::set_goal"); }
  };
  {
    auto sim = Sim::FromToml(kRobotToml);
    auto& requester = sim.add<Requester>("mech");
    ExpectLogicErrorNaming([&] { sim.step(50ms); }, "Lift::set_goal");
    EXPECT_GT(requester.updates, 0);  // accepted inside update()
  }
  auto sim = Sim::FromToml(kRobotToml);
  EXPECT_THROW(sim.add<EagerRequester>("mech"), std::logic_error);
}

// Default-constructed device and DriverStation handles throw
// std::logic_error instead of dereferencing a null
// HardwareLink/DriverStationLink.
TEST(Devices, DefaultConstructedHandlesThrowInsteadOfDereferencingNull) {
  Motor motor{};
  EXPECT_THROW(motor.set_voltage(1.0), std::logic_error);
  EXPECT_THROW(motor.stop(), std::logic_error);
  EXPECT_THROW((void)motor.position(), std::logic_error);
  EXPECT_THROW((void)motor.connected(), std::logic_error);
  EXPECT_THROW(motor.rezero(), std::logic_error);
  EXPECT_THROW((void)motor.zeroed(), std::logic_error);
  EXPECT_THROW((void)motor.clamped_count(), std::logic_error);
  EXPECT_THROW((void)motor.hardware_index(), std::logic_error);

  const CANcoder cc{};
  EXPECT_THROW((void)cc.position(), std::logic_error);
  EXPECT_THROW((void)cc.connected(), std::logic_error);

  Gyro gyro{};
  EXPECT_THROW((void)gyro.yaw(), std::logic_error);
  EXPECT_THROW(gyro.rezero(), std::logic_error);

  const DigitalInput di{};
  EXPECT_THROW((void)di.get(), std::logic_error);
  EXPECT_THROW((void)di.connected(), std::logic_error);

  DigitalOutput dout{};
  EXPECT_THROW(dout.set(true), std::logic_error);

  const AnalogInput ai{};
  EXPECT_THROW((void)ai.voltage(), std::logic_error);

  const Encoder enc{};
  EXPECT_THROW((void)enc.position(), std::logic_error);

  PwmOutput pwm{};
  EXPECT_THROW(pwm.set(0.0), std::logic_error);
  EXPECT_THROW(pwm.stop(), std::logic_error);

  const DriverStation ds{};
  EXPECT_THROW((void)ds.connected(), std::logic_error);
  EXPECT_THROW((void)ds.enabled(), std::logic_error);
  EXPECT_THROW((void)ds.joystick(0), std::logic_error);
  EXPECT_THROW((void)ds.data(), std::logic_error);
}

// Opening a node's first output device after start() fails
// atomically without leaking a half-registered /hw/request/<node> publisher.
TEST(Devices, LateOutputDeviceFailsAtomicallyWithoutLeakingRequestTopic) {
  struct Empty {
    explicit Empty(Node&) {}
  };
  auto sim = Sim::FromToml(kRobotToml);
  sim.add<Empty>("mech");
  Node& node = sim.node("mech");
  EXPECT_THROW((void)Motor(node, "a"), std::logic_error);
  // A second attempt must fail for the same constructor-only reason rather
  // than "hardware request is already registered".
  try {
    Motor m{node, "a"};
    FAIL() << "expected std::logic_error";
  } catch (const std::logic_error& error) {
    const std::string what{error.what()};
    EXPECT_EQ(what.find("already registered"), std::string::npos) << what;
  }
}

// REQ-SAFE-05
// ForgetZeros must look up Kind::kEncoder in State::encoders rather than
// State::sensors: a RIO encoder fault drops its zero even when a CAN sensor
// sharing the same logical hardware id stays valid, and a CAN sensor fault
// with that id does not drop a valid RIO encoder's zero.
TEST(Devices, ForgetZerosChecksEncoderSamplesNotCanSensors) {
  struct EncoderNode {
    explicit EncoderNode(Node& n)
        : link{n.extension<HardwareLink>()},
          enc_index{detail::HardwareAccess::add_device(
              link, detail::DeviceKind::kEncoder, "enc")},
          enc_id{detail::HardwareAccess::device_id(
              link.config(), "mech", detail::DeviceKind::kEncoder, "enc")} {}
    HardwareLink& link;
    std::size_t enc_index;
    std::uint16_t enc_id;
  };
  auto sim = Sim::FromToml(kRobotToml);
  auto& enc_node = sim.add<EncoderNode>("mech");
  const std::uint64_t config_id =
      hardware::ConfigurationId(enc_node.link.config().hardware);

  constexpr std::uint64_t kBootId = 7;
  constexpr std::uint64_t kStepUs = 5'000;

  hardware::State state{};
  state.config_id = config_id;
  state.boot_id = kBootId;
  state.epoch = 1;
  state.sequence = 1;
  state.sample_time_us = kStepUs;
  state.flags = hardware::kConfigured;
  state.sensor_count = 1;
  state.sensors[0] =
      hardware::SensorSample{.id = enc_node.enc_id, .valid = true};
  state.encoder_count = 1;
  state.encoders[0] =
      hardware::EncoderSample{.id = enc_node.enc_id, .valid = true};
  devices_test_support::PublishState(sim, state);
  sim.step(5ms);

  // Mark the RIO encoder zeroed, then simulate a consecutive reset where the
  // RIO encoder is invalid while a CAN sensor sharing enc_id stays valid.
  detail::HardwareAccess::set_device_zeroed_for_test(enc_node.link,
                                                     enc_node.enc_index, true);
  ASSERT_TRUE(detail::HardwareAccess::device_zeroed_for_test(
      enc_node.link, enc_node.enc_index));

  state.sequence = 2;
  state.sample_time_us = 2 * kStepUs;
  state.counters.device_reset_count = 1;
  state.sensors[0].valid = true;
  state.encoders[0].valid = false;
  devices_test_support::PublishState(sim, state);
  sim.step(5ms);
  EXPECT_FALSE(detail::HardwareAccess::device_zeroed_for_test(
      enc_node.link, enc_node.enc_index));

  // Re-mark zeroed, then simulate a consecutive reset where the RIO encoder
  // stays valid while the CAN sensor sharing enc_id is invalid: zero must hold.
  detail::HardwareAccess::set_device_zeroed_for_test(enc_node.link,
                                                     enc_node.enc_index, true);
  state.sequence = 3;
  state.sample_time_us = 3 * kStepUs;
  state.counters.device_reset_count = 2;
  state.sensors[0].valid = false;
  state.encoders[0].valid = true;
  devices_test_support::PublishState(sim, state);
  sim.step(5ms);
  EXPECT_TRUE(detail::HardwareAccess::device_zeroed_for_test(
      enc_node.link, enc_node.enc_index));
}

}  // namespace
}  // namespace talos
