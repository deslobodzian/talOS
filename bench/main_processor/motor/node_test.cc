#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <ostream>
#include <stdexcept>
#include <string>

#include "motor/motor.h"
#include "swerve_module/module_message_generated.h"
#include "talOS/devices/testing.h"
#include "talOS/node/contract_test_suite.h"
#include "talOS/teleop/testing.h"

namespace motor {
namespace {
using namespace std::chrono_literals;
using talos::hardware::Mode;
using talos::testing::ActuatorNodeFixture;
using talos::testing::DriverStationGeneration;
using talos::testing::DsPacket;
using talos::testing::PublishTarget;
using talos::testing::ReleaseTarget;
namespace ct = talos::testing;
namespace ds = talos::driver_station;
// The bench config plus a neighbor motor that stays connected, with torque
// mode on (foc, max_torque_current_a 5 A, max_bench_torque_current_a 2 A)
// and max_voltage 4 V, above the node's 2 V cap.
constexpr const char* kConfig =
    "bench/main_processor/motor/testdata/robot.toml";
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr double kInf = std::numeric_limits<double>::infinity();
// A live 10 rps velocity target.
MotorTarget Velocity() { return {ControlMode::VELOCITY, 0.0, 10.0, 0.0, 0.0}; }
MotorTarget Torque(double amperes) {
  return {ControlMode::TORQUE_CURRENT, 0.0, 0.0, 0.0, amperes};
}
MotorTarget Voltage(double volts) {
  return {ControlMode::VOLTAGE, volts, 0.0, 0.0, 0.0};
}

// The node test matrix (tools/check_node_matrix.py): the case names are the
// matrix's, which //tools:check_node_matrix looks for. This node drives the
// bench Kraken, so the safety cases assert what the gateway applies, after its
// gates, besides what the node requested.
class MotorTest : public ActuatorNodeFixture<BenchMotor> {
 protected:
  MotorTest() : ActuatorNodeFixture(kConfig, "motor") {}

  void Enable() { EnableWithDs(DsPacket(ds::kEnabled | ds::kTeleop), 50ms); }
  void Send(MotorTarget target) {
    PublishTarget(sim, "motor", "teleop", target);
    sim.step(10ms);
  }
  // Holds a lane the way a producer does: republished every 10 ms.
  void Hold(MotorTarget target, std::chrono::milliseconds duration,
            const char* source = "teleop") {
    HoldLane(duration, 10ms,
             [&] { PublishTarget(sim, "motor", source, target); });
  }
  MotorState State() const { return LatestOrFail<MotorState>(topics::kState); }
  talos::hardware::MotorRequest Applied() const {
    return hw.applied_motor("motor", "kraken");
  }
  void DriveVelocity() {
    Enable();
    Send(Velocity());
    ASSERT_EQ(Applied().mode, Mode::kVelocity);
  }
  void Neutral() const {
    ExpectMotorsNeutral({"kraken"});
    EXPECT_EQ(State().mode(), ControlMode::NEUTRAL);
    EXPECT_EQ(State().source(), TargetSource::NONE);
  }
};

// A live target of each mode that drives, and what the gateway applies for
// it: cases 1 and 12 run once per mode, since each mode has its own setter
// and clamp. The other cases' code (the gate before the mode branch) is the
// same for every mode, so they run with a velocity target only.
struct Driving {
  const char* name;
  MotorTarget target;
  Mode applied;
  double demand;
};
void PrintTo(const Driving& driving, std::ostream* out) {
  *out << driving.name;
}
class DrivingTest : public MotorTest,
                    public ::testing::WithParamInterface<Driving> {};
INSTANTIATE_TEST_SUITE_P(
    Modes, DrivingTest,
    ::testing::Values(Driving{"Velocity", Velocity(), Mode::kVelocity, 10.0},
                      // Within max_bench_voltage_v (2 V).
                      Driving{"Voltage", Voltage(1.0), Mode::kVoltage, 1.0},
                      // Within max_bench_torque_current_a (2 A).
                      Driving{"TorqueCurrent", Torque(1.5),
                              Mode::kTorqueCurrent, 1.5}),
    [](const auto& info) { return std::string{info.param.name}; });

// REQ-SAFE-07, REQ-SAFE-43 (stator amperes reach the request as sent)
TEST_P(DrivingTest, DrivesAtALiveLane) {
  Enable();
  Send(GetParam().target);
  EXPECT_EQ(Applied().mode, GetParam().applied);
  EXPECT_DOUBLE_EQ(Applied().demand, GetParam().demand);
  EXPECT_EQ(State().mode(), GetParam().target.mode());
  EXPECT_EQ(State().source(), TargetSource::TELEOP);
  EXPECT_TRUE(State().enabled());
}

// REQ-CONTRACT-25: matrix case 2, `state` still published with
// `enabled == false` while disabled. The neutral request is the
// devices flush's (REQ-SAFE-02, proved in talOS/devices), not this
// node's evidence.
TEST_F(MotorTest, DisabledRobotGoesNeutral) {
  CheckDisabledNeutrality(
      [&] { DriveVelocity(); }, [&] { Hold(Velocity(), 30ms); },
      [&] {
        Neutral();
        EXPECT_FALSE(State().enabled());  // state keeps publishing
      });
}

// REQ-CONTRACT-25: matrix case 3, the node's `state` reports no mode and no
// source once its lane is stale, the robot still enabled. The neutral request
// is the devices flush's (Target::get returns no target: REQ-SAFE-41, proved in
// talOS/devices), not this node's evidence.
TEST_F(MotorTest, StaleLaneGoesNeutral) {
  // The lane was published 10 ms ago; 95 ms on it is past
  // command_timeout_us (100 ms) by one period (5 ms).
  CheckStaleTargetNeutrality(
      [&] { DriveVelocity(); }, 95ms,
      [&] {
        Neutral();
        EXPECT_TRUE(
            State().enabled());  // the robot is enabled; the lane is not
      });
}

// REQ-CONTRACT-25: matrix case 4, the node's `state` reports no mode and no
// source after a release. The neutral request is the devices flush's
// (Target::get returns no target: REQ-SAFE-41, proved in talOS/devices), not
// this node's evidence.
TEST_F(MotorTest, ReleasedLaneGoesNeutral) {
  CheckReleasedLaneNeutrality(
      [&] {
        Enable();
        Send(Voltage(1.0));
        ASSERT_EQ(Applied().mode, Mode::kVoltage);
      },
      [&] { ReleaseTarget<MotorTarget>(sim, "motor", "teleop"); }, 10ms,
      [&] { Neutral(); });
}

// REQ-CONTRACT-25: matrix case 5, the node's `state` reports no mode and no
// source while no target was ever sent. The neutral request is the devices
// flush's (Target::get returns no target: REQ-SAFE-41, proved in
// talOS/devices), not this node's evidence.
TEST_F(MotorTest, NeverSentGoesNeutral) {
  CheckNeverSentNeutrality([&] { Enable(); }, 50ms,
                           [&] {
                             Neutral();
                             EXPECT_TRUE(State().enabled());
                           });
}

// Matrix case 6: the node keeps running once the Driver Station view is stale.
// The neutral request is the devices flush's (Target::get returns no
// target: REQ-SAFE-41, proved in talOS/devices), not this node's evidence.
TEST_F(MotorTest, DriverStationLossGoesNeutral) {
  CheckDriverStationLossNeutrality(
      [&] { DriveVelocity(); },
      [&] { Hold(Velocity(), 150ms); },  // past command_timeout_us
      [&] { Neutral(); });
}

// REQ-SAFE-45, REQ-CONTRACT-25
TEST_F(MotorTest, DisconnectedFeedbackGoesNeutral) {
  CheckFaultNeutrality(
      "kraken", [&] { DriveVelocity(); }, [&] { Hold(Velocity(), 20ms); },
      [&] {
        Neutral();
        // The neighbor keeps the robot enabled: the node's own gate decides.
        EXPECT_TRUE(State().enabled());
        EXPECT_FALSE(State().connected());
      });
}

// REQ-SAFE-04. An infinite torque current would otherwise clamp to the
// node's cap and drive.
TEST_F(MotorTest, NonFiniteDemandGoesNeutral) {
  Enable();
  ct::VerifyActuatorNonFiniteNeutrality(
      {MotorTarget{ControlMode::VOLTAGE, kNaN, 0.0, 0.0, 0.0},
       MotorTarget{ControlMode::VOLTAGE, kInf, 0.0, 0.0, 0.0},
       MotorTarget{ControlMode::VOLTAGE, 0.0, 0.0, kNaN, 0.0},
       MotorTarget{ControlMode::VOLTAGE, 0.0, 0.0, kInf, 0.0},
       MotorTarget{ControlMode::VELOCITY, 0.0, kNaN, 0.0, 0.0},
       MotorTarget{ControlMode::VELOCITY, 0.0, kInf, 0.0, 0.0}, Torque(kNaN),
       Torque(kInf), Torque(-kInf)},
      [&] {
        Send(Velocity());
        ASSERT_EQ(Applied().mode, Mode::kVelocity);
      },
      [&](const MotorTarget& target) { Send(target); },
      [&] {
        Neutral();
        EXPECT_TRUE(std::isfinite(State().applied_voltage_v()));
        EXPECT_TRUE(std::isfinite(State().velocity_rps()));
      });
}

// REQ-CONTRACT-18. A positive torque cap is refused unless the motor
// allows torque current (REQ-SAFE-43), so a misconfigured bench fails at
// launch, not at the first press of button 3.
TEST(MotorParameters, BadParameterFailsConstruction) {
  constexpr const char* kTorque = "foc = true\nmax_torque_current_a = 5.0\n";
  struct Bad {
    const char* key;     // the node parameter
    const char* value;   // its value
    const char* kraken;  // extra [motors.kraken] lines
    const char* names;   // what the error names besides the key
  };
  for (const Bad& bad : {
           Bad{"max_bench_voltage_v", "0.0", "", ""},
           Bad{"max_bench_voltage_v", "-1.0", "", ""},
           Bad{"max_bench_voltage_v", "nan", "", ""},
           Bad{"max_bench_voltage_v", "inf", "", ""},
           Bad{"max_bench_voltage_v", "'two'", "", ""},
           Bad{"max_bench_torque_current_a", "-1.0", kTorque, ""},
           Bad{"max_bench_torque_current_a", "nan", kTorque, ""},
           Bad{"max_bench_torque_current_a", "inf", kTorque, ""},
           Bad{"max_bench_torque_current_a", "'two'", kTorque, ""},
           // A motor that allows no torque current: no foc, or no limit.
           Bad{"max_bench_torque_current_a", "2.0", "", "foc = true"},
           Bad{"max_bench_torque_current_a", "2.0", "foc = true\n",
               "max_torque_current_a > 0"},
       }) {
    SCOPED_TRACE(::testing::Message()
                 << bad.key << " = " << bad.value << ", " << bad.kraken);
    const std::string toml =
        std::string{
            "[robot]\nperiod_us = 5000\ncommand_timeout_us = 100000\n"
            "[subsystems.motor]\n"} +
        bad.key + " = " + bad.value +
        "\n[subsystems.motor.motors.kraken]\ntype = 'TalonFX'\ncan_id = 1\n" +
        bad.kraken;
    ct::VerifyBadParameterFailsConstruction(
        toml, [](ct::Sim& sim) { sim.add<BenchMotor>("motor"); },
        {bad.key, bad.names});
  }
}

// REQ-CONTRACT-25: matrix case 10, the node's `state` reports no mode and no
// source for another mode's lane, and for its own lane in a mode whose policy
// lists none. The neutral request is the devices flush's (Target::get returns
// no target: REQ-SAFE-41, proved in talOS/devices), not this node's evidence.
TEST_F(MotorTest, OtherModesLaneIsIgnored) {
  Enable();
  // The bench policy lists teleop's lane in teleop and none in autonomous.
  ct::VerifyOtherModesLaneIgnored(
      sim, hw, DsPacket(ds::kEnabled | ds::kAutonomous), 20ms,
      [&] { Hold(Velocity(), 30ms, "auto"); },
      [&] { ReleaseTarget<MotorTarget>(sim, "motor", "auto"); },
      [&] {
        Send(Velocity());
        ASSERT_EQ(Applied().mode, Mode::kVelocity);
      },
      [&] { Hold(Velocity(), 30ms); }, [&] { Neutral(); });
}

// REQ-CONTRACT-25: matrix case 11, the node's `state` reports no mode and no
// source for an earlier generation's target, and it drives again on the current
// one. The neutral request is the devices flush's (Target::get returns no
// target: REQ-SAFE-41, proved in talOS/devices), not this node's evidence.
TEST_F(MotorTest, EarlierGenerationTargetIsIgnored) {
  ct::VerifyEarlierGenerationTargetIgnored(
      sim, hw, [&] { DriveVelocity(); },
      [&] { return DriverStationGeneration(sim); }, DsPacket(ds::kTeleop),
      DsPacket(ds::kEnabled | ds::kTeleop),
      [&](std::uint64_t before) {
        PublishTarget(sim, "motor", "teleop", Velocity(), before);
      },
      [&] { Neutral(); },
      [&] {
        Send(Velocity());
        EXPECT_EQ(Applied().mode, Mode::kVelocity);
      },
      40ms, 20ms, 10ms);
}

// REQ-RT-06: the steady-state tick (target read, request, flush, state
// publish) allocates nothing. The target stays fresh through the window
// (60 ms < command_timeout_us).
TEST_P(DrivingTest, UpdateDoesNotAllocate) {
  CheckUpdateDoesNotAllocate(
      [&] {
        Enable();
        Hold(GetParam().target, 30ms);
        PublishTarget(sim, "motor", "teleop", GetParam().target);
      },
      [&] { EXPECT_EQ(Applied().mode, GetParam().applied); });
}

// The node's own cap (max_bench_voltage_v, 2 V) holds below the test
// config's max_voltage (4 V), and scales the teleop axis. `applied_voltage_v`
// reports the voltage the motor applies (docs/BENCH.md's cap check).
// REQ-CONTRACT-25
TEST_F(MotorTest, VoltageIsClampedAndAxisUsesNodeScale) {
  Enable();
  Send(Voltage(20.0));
  EXPECT_EQ(Applied().mode, Mode::kVoltage);
  EXPECT_DOUBLE_EQ(Applied().demand, 2.0);
  EXPECT_DOUBLE_EQ(State().applied_voltage_v(), 2.0);
  Send(Voltage(-20.0));
  EXPECT_DOUBLE_EQ(Applied().demand, -2.0);
  EXPECT_DOUBLE_EQ(State().applied_voltage_v(), -2.0);
  Send(MotorTarget{ControlMode::VOLTAGE, 0.0, 0.0, 0.25, 0.0});
  EXPECT_DOUBLE_EQ(Applied().demand, 0.5);
  EXPECT_EQ(State().source(), TargetSource::TELEOP);
}

// REQ-SAFE-43: the node's cap (max_bench_torque_current_a, 2 A) holds below
// the motor's max_torque_current_a (5 A), and 0 A is sent as zero torque,
// not neutral (docs/BENCH.md's 0 A step depends on it).
TEST_F(MotorTest, TorqueCurrentIsClampedToTheNodeCapAndZeroIsSent) {
  Enable();
  Send(Torque(8.0));
  EXPECT_EQ(Applied().mode, Mode::kTorqueCurrent);
  EXPECT_DOUBLE_EQ(Applied().demand, 2.0);
  Send(Torque(-8.0));
  EXPECT_DOUBLE_EQ(Applied().demand, -2.0);
  EXPECT_EQ(State().mode(), ControlMode::TORQUE_CURRENT);
  Send(Torque(0.0));
  EXPECT_EQ(Applied().mode, Mode::kTorqueCurrent);
  EXPECT_DOUBLE_EQ(Applied().demand, 0.0);
  EXPECT_EQ(State().mode(), ControlMode::TORQUE_CURRENT);
}

// REQ-SAFE-43: the committed bench config (max_bench_torque_current_a 0, no
// foc) drives nothing for a torque target, so its button 3 moves nothing,
// while a voltage target still drives.
TEST(MotorTorque, TorqueModeOffAtTheCommittedCap) {
  talos::testing::Sim sim{"bench/main_processor/configuration/robot.toml"};
  sim.add<BenchMotor>("motor");
  talos::testing::SimHardware hw{sim};
  hw.enable();
  hw.set_driver_station(DsPacket(ds::kEnabled | ds::kTeleop));
  sim.step(50ms);
  const auto send = [&](const MotorTarget& target) {
    PublishTarget(sim, "motor", "teleop", target);
    sim.step(10ms);
  };
  send(Torque(1.5));
  EXPECT_EQ(hw.motor_request("motor", "kraken").mode, Mode::kNeutral);
  EXPECT_EQ(hw.applied_motor("motor", "kraken").mode, Mode::kNeutral);
  EXPECT_EQ(sim.latest<MotorState>(topics::kState).value().mode(),
            ControlMode::NEUTRAL);
  send(Voltage(1.0));
  EXPECT_EQ(hw.applied_motor("motor", "kraken").mode, Mode::kVoltage);
  EXPECT_DOUBLE_EQ(hw.applied_motor("motor", "kraken").demand, 1.0);
}

TEST_F(MotorTest, NeutralModeTargetGoesNeutral) {
  Enable();
  Send(Velocity());
  ASSERT_EQ(Applied().mode, Mode::kVelocity);
  Send(MotorTarget{ControlMode::NEUTRAL, 2.0, 30.0, 0.0, 1.0});
  Neutral();
}

// REQ-CONTRACT-25: each feedback field carries its own signal (distinct
// values, so a swapped field shows), sampled at the tick that published it.
TEST_F(MotorTest, ReportsInjectedFeedbackAndAcquisitionAges) {
  Enable();
  hw.set_motor("motor", "kraken", 4.5, -7.0, 2000, 1000, 42.5, 6.25, 12.0);
  sim.step(10ms);
  EXPECT_EQ(State().sample_time_ns(),
            static_cast<std::uint64_t>(sim.now().nanos()));
  EXPECT_DOUBLE_EQ(State().position_rot(), 4.5);
  EXPECT_DOUBLE_EQ(State().velocity_rps(), -7.0);
  EXPECT_DOUBLE_EQ(State().temperature_degc(), 42.5);
  EXPECT_DOUBLE_EQ(State().supply_current_a(), 6.3);
  EXPECT_DOUBLE_EQ(State().stator_current_a(), 12.0);
  EXPECT_TRUE(State().connected());
  EXPECT_TRUE(State().acquisition_valid());
  EXPECT_EQ(State().position_age_us() - State().velocity_age_us(), 1000);
  hw.set_connected("motor", "kraken", false);
  sim.step(10ms);
  EXPECT_FALSE(State().connected());
  EXPECT_FALSE(State().acquisition_valid());
  // An invalid sample zeroes what was measured (hardware::MarkInvalid); the
  // temperature signal keeps its last value until it is 500 ms old, then
  // reads 0, as PhoenixBackend reports it.
  EXPECT_DOUBLE_EQ(State().temperature_degc(), 42.5);
  EXPECT_DOUBLE_EQ(State().supply_current_a(), 0.0);
  EXPECT_DOUBLE_EQ(State().stator_current_a(), 0.0);
  sim.step(500ms);
  EXPECT_DOUBLE_EQ(State().temperature_degc(), 0.0);
}

TEST_F(MotorTest, HealthFeedbackRemainsVisibleWithStaleTargetAndWhileDisabled) {
  Enable();
  hw.set_motor("motor", "kraken", 0.0, 0.0, 0, 0, 48.5, 3.25);
  Send(Velocity());
  ASSERT_EQ(hw.motor_request("motor", "kraken").mode, Mode::kVelocity);
  EXPECT_DOUBLE_EQ(State().temperature_degc(), 48.5);
  EXPECT_DOUBLE_EQ(State().supply_current_a(), 3.3);
  sim.step(110ms);  // the target is stale
  EXPECT_DOUBLE_EQ(State().temperature_degc(), 48.5);
  EXPECT_DOUBLE_EQ(State().supply_current_a(), 3.3);
  hw.enable(false);
  sim.step(10ms);
  EXPECT_TRUE(State().connected());
  EXPECT_DOUBLE_EQ(State().temperature_degc(), 48.5);
  EXPECT_DOUBLE_EQ(State().supply_current_a(), 3.3);
}

TEST_F(MotorTest, ReportsLimitSwitchesAndClearsThemOnStaleState) {
  Enable();
  hw.set_limit_switches("motor", "kraken", true, false);
  sim.step(10ms);
  EXPECT_TRUE(State().forward_limit());
  EXPECT_FALSE(State().reverse_limit());
  hw.set_limit_switches("motor", "kraken", false, true);
  sim.step(10ms);
  EXPECT_FALSE(State().forward_limit());
  EXPECT_TRUE(State().reverse_limit());
  hw.set_limit_switches("motor", "kraken", true, true);
  hw.lose_states(1000);
  sim.step(200ms);
  EXPECT_FALSE(State().forward_limit());
  EXPECT_FALSE(State().reverse_limit());
}

// REQ-CONTRACT-25: `hardware_age_us` is how long before the tick the bridge
// published the hardware state the feedback came from, in microseconds, and
// UINT64_MAX (unknown) from the tick that state is command_timeout_us old.
TEST_F(MotorTest, HardwareAgeIsMicrosecondsUntilStale) {
  Enable();
  ct::VerifyHardwareAgeUntilStale(
      sim, hw, [&] { return State().hardware_age_us(); }, 5ms, 19);
}

// REQ-CONTRACT-25: if gateway-to-node clock mapping jitter places an
// acquisition timestamp slightly ahead of node.now(), the reported uint64
// age clamps to 0 rather than underflowing near UINT64_MAX (or colliding with
// the UINT64_MAX unknown sentinel).
TEST_F(MotorTest, FutureClockMappedAcquisitionClampsAgeToZero) {
  Enable();
  hw.set_motor("motor", "kraken", 1.0, 2.0, 0, 0);
  sim.step(10ms);
  ASSERT_TRUE(State().acquisition_valid());
  auto status = sim.latest<bridge::BridgeStatus>("/hw/status");
  ASSERT_TRUE(status.has_value());
  bridge::BridgeStatus shifted = *status;
  shifted.mutate_clock_offset_us(status->clock_offset_us() + 50'000);
  // Suppress SimHardware's next State/BridgeStatus while link remains fresh.
  hw.lose_states(2);
  sim.publish("/hw/status", shifted);
  sim.step(5ms);
  const MotorState s = State();
  EXPECT_TRUE(s.connected());
  EXPECT_TRUE(s.acquisition_valid());
  EXPECT_EQ(s.position_age_us(), 0u);
  EXPECT_EQ(s.velocity_age_us(), 0u);
}

// REQ-OPS-20, REQ-CONTRACT-14: /motor/state.fault masks /hw/status
// motor_fault_mask to kraken's own Motor::hardware_index() bit so another
// motor's fault never raises kraken's fault, even when kraken is not at slot 0.
TEST(MotorFaultMask, ReportsOnlyKrakenHardwareIndexBit) {
  constexpr const char* kTwoMotorToml = R"(
[robot]
period_us = 5000
command_timeout_us = 100000

[subsystems.alpha.motors.other]
type = "TalonFX"
can_id = 10

[subsystems.motor.motors.kraken]
type = "TalonFX"
can_id = 1
)";
  auto sim = talos::testing::Sim::FromToml(kTwoMotorToml);
  sim.add<BenchMotor>("motor");
  talos::testing::SimHardware hw{sim};
  hw.enable();
  sim.step(20ms);

  const auto& motors = sim.node("motor")
                           .extension<talos::HardwareLink>()
                           .config()
                           .hardware.motors;
  ASSERT_EQ(motors.size(), 2u);
  std::uint8_t kraken_slot = 0;
  std::uint8_t other_slot = 0;
  for (std::size_t i = 0; i < motors.size(); ++i) {
    if (motors[i].name == "kraken") kraken_slot = static_cast<std::uint8_t>(i);
    if (motors[i].name == "other") other_slot = static_cast<std::uint8_t>(i);
  }
  ASSERT_NE(kraken_slot, other_slot);
  ASSERT_GT(kraken_slot, 0u);  // proves non-zero hardware_index masking

  auto publish_fault_mask = [&](std::uint32_t mask) {
    auto status = sim.latest<bridge::BridgeStatus>("/hw/status");
    ASSERT_TRUE(status.has_value());
    bridge::BridgeStatus injected = *status;
    injected.mutate_health_valid(true);
    injected.mutate_motor_fault_mask(mask);
    hw.lose_states(2);
    sim.publish("/hw/status", injected);
    sim.step(5ms);
  };

  publish_fault_mask(std::uint32_t{1} << other_slot);
  const MotorState other_faulted =
      sim.latest<MotorState>(topics::kState).value();
  EXPECT_TRUE(other_faulted.fault_valid());
  EXPECT_FALSE(other_faulted.fault());

  publish_fault_mask(std::uint32_t{1} << kraken_slot);
  const MotorState kraken_faulted =
      sim.latest<MotorState>(topics::kState).value();
  EXPECT_TRUE(kraken_faulted.fault_valid());
  EXPECT_TRUE(kraken_faulted.fault());
}

// The bench config binds the swerve module's lane too, and teleop needs a
// reader of every bound lane; this stands in for the swerve module node,
// whose package this one may not depend on.
struct ModuleLaneReader {
  explicit ModuleLaneReader(talos::Node& node) : target{node} {}
  void update() {}
  talos::Target<swerve_module::ModuleTarget> target;
};

// REQ-SAFE-07: subsystems/motor.toml's [teleop] bindings through the
// framework teleop node. The release and the disable each come while the
// motor drives, so the neutral after them is a stop, not a motor that never
// moved; the disable comes with button 1 held, a live input.
TEST(BenchTeleop, ConfiguredAxisButtonsReleaseAndDisable) {
  talos::testing::Sim sim{kConfig};
  sim.add<BenchMotor>("motor");
  sim.add<ModuleLaneReader>("swerve_module");
  talos::teleop::AddTeleop(sim);
  talos::testing::SimHardware hw{sim};
  hw.enable();
  auto packet = DsPacket(ds::kEnabled | ds::kTeleop);
  auto& stick = packet.joysticks[0];
  stick.connected = true;
  stick.axis_count = 2;
  stick.button_count = 3;
  const auto push = [&] {
    hw.set_driver_station(packet);
    sim.step(20ms);
  };
  const auto request = [&] { return hw.motor_request("motor", "kraken"); };
  const auto state = [&] {
    return sim.latest<MotorState>(topics::kState).value();
  };
  push();  // Neutral evaluation rearms the producer.
  stick.axes[1] = -1.0;
  push();
  EXPECT_EQ(request().mode, Mode::kVoltage);
  EXPECT_DOUBLE_EQ(request().demand, 2.0);
  stick.buttons = 2;
  push();
  EXPECT_EQ(request().mode, Mode::kVelocity);
  EXPECT_DOUBLE_EQ(request().demand, 30.0);
  stick.buttons = 3;
  push();
  EXPECT_DOUBLE_EQ(request().demand, 10.0);
  // Button 3: TORQUE_CURRENT 2 A (the test config turns torque mode on);
  // button 1 wins over it.
  stick.buttons = 4;
  push();
  EXPECT_EQ(request().mode, Mode::kTorqueCurrent);
  EXPECT_DOUBLE_EQ(request().demand, 2.0);
  stick.buttons = 5;
  push();
  ASSERT_EQ(request().mode, Mode::kVelocity);
  ASSERT_DOUBLE_EQ(request().demand, 10.0);
  // Release, tick by tick: button 1's 10 rps until the release reaches the
  // node, then neutral within the packet period, and nothing in between.
  stick.buttons = 0;
  stick.axes[1] = 0.0;
  hw.set_driver_station(packet);
  bool released = false;
  for (int tick = 1; tick <= 4; ++tick) {
    SCOPED_TRACE(::testing::Message() << "release tick " << tick);
    sim.step(5ms);
    if (request().mode == Mode::kNeutral) {
      released = true;
      EXPECT_EQ(state().mode(), ControlMode::NEUTRAL);
      EXPECT_EQ(state().source(), TargetSource::NONE);
    } else {
      EXPECT_FALSE(released) << "drove again after the release";
      EXPECT_EQ(request().mode, Mode::kVelocity);
      EXPECT_DOUBLE_EQ(request().demand, 10.0);
    }
  }
  EXPECT_TRUE(released);
  // Button 1 held, the robot enabled: it drives, as the gateway applies.
  stick.buttons = 1;
  push();
  ASSERT_EQ(request().mode, Mode::kVelocity);
  ASSERT_DOUBLE_EQ(request().demand, 10.0);
  ASSERT_EQ(hw.applied_motor("motor", "kraken").mode, Mode::kVelocity);
  ASSERT_TRUE(state().enabled());
  ASSERT_EQ(state().source(), TargetSource::TELEOP);
  // The gateway disables with the button held and the lane live: every tick
  // whose State shows the robot enabled drives, the first that shows it
  // disabled is neutral.
  hw.enable(false);
  int enabled_ticks = 0;
  bool disabled = false;
  for (int tick = 1; tick <= 4 && !disabled; ++tick) {
    SCOPED_TRACE(::testing::Message() << "disable tick " << tick);
    sim.step(5ms);
    if (state().enabled()) {
      ++enabled_ticks;
      EXPECT_EQ(request().mode, Mode::kVelocity);
      EXPECT_DOUBLE_EQ(request().demand, 10.0);
    } else {
      disabled = true;
      EXPECT_EQ(request().mode, Mode::kNeutral);
      EXPECT_EQ(hw.applied_motor("motor", "kraken").mode, Mode::kNeutral);
      EXPECT_EQ(state().mode(), ControlMode::NEUTRAL);
      EXPECT_EQ(state().source(), TargetSource::NONE);
    }
  }
  ASSERT_TRUE(disabled);
  // SimHardware publishes the disabled State after the node's tick at that
  // instant, so one more tick runs on the last enabled one.
  EXPECT_EQ(enabled_ticks, 1);
  // The Driver Station follows, the button still held.
  packet.fms.flags = ds::kTeleop | ds::kDsAttached;
  push();
  EXPECT_EQ(request().mode, Mode::kNeutral);
  EXPECT_EQ(hw.applied_motor("motor", "kraken").mode, Mode::kNeutral);
}

}  // namespace
}  // namespace motor
