#include "talOS/simulation/schedules.h"

#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include "talOS/hardware/gateway.h"

namespace talos::simulation {
namespace {

TEST(Schedules, RejectsMalformedFaultsRatherThanSilentlySkippingThem) {
  for (const auto* spec :
       {"", "1:1:reset:drive", "-1:2:reset:drive", "nan:2:reset:drive",
        "0:inf:reset:drive", "0:1:unknown:drive", "0:1:udp_blackout:drive",
        "0:1:supply_voltage:all:17", "0:1:supply_voltage:drive:6",
        "0:1:supply_voltage:all", "0:1:freeze:drive:4",
        "0:2:freeze:drive|1:3:freeze:drive", "0:1:forward_limit:drive:4",
        "0:2:reverse_limit:drive|1:3:reverse_limit:drive"}) {
    EXPECT_THROW(ParseFaults(spec), std::invalid_argument) << spec;
  }
}

// REQ-DEV-53: a mistyped push must be refused, not run as a different load.
TEST(Schedules, RejectsMalformedPushes) {
  for (const auto* spec : {"", "1:2:100:0", "1:2:100:0:0:0", "2:2:100:0:0",
                           "-1:2:100:0:0", "1:2:nan:0:0", "1:2:inf:0:0",
                           "1:2:100::0", "1:2:2500:2500:0", "1:2:0:0:-3001"}) {
    EXPECT_THROW(ParsePushes(spec), std::invalid_argument) << spec;
  }
}

// REQ-DEV-53: a push acts on [start, end), and overlapping pushes add.
TEST(Schedules, PushesAddWhileActive) {
  const auto pushes = ParsePushes("1:3:100:-50:5|2:4:20:0:0");
  EXPECT_EQ(PushAt(pushes, 0.999), PlanarWrench{});
  EXPECT_EQ(PushAt(pushes, 1.0), (PlanarWrench{100, -50, 5}));
  EXPECT_EQ(PushAt(pushes, 2.0), (PlanarWrench{120, -50, 5}));
  EXPECT_EQ(PushAt(pushes, 3.0), (PlanarWrench{20, 0, 0}));
  EXPECT_EQ(PushAt(pushes, 4.0), PlanarWrench{});
}

TEST(Schedules, FaultIntervalsUseExistingHooksAndRestoreOnTheirEnd) {
  talos::hardware::Config config;
  config.motors.push_back({.id = 1, .name = "drive", .can_id = 1});
  config.sensors.push_back({.id = 2, .name = "encoder", .can_id = 2});
  talos::hardware::sim::PhysicsSimBackend backend;
  ASSERT_TRUE(backend.Configure(config));
  auto events = ParseFaults(
      "1:2:motor_disconnect:drive|1:2:sensor_disconnect:encoder|"
      "1:2:freeze:drive|1:2:supply_voltage:all:6|"
      "1:2:udp_blackout:bridge|3:4:reset:drive");
  ResolveFaults(events, config);
  EXPECT_FALSE(ApplyFaults(events, 0, backend));
  EXPECT_TRUE(ApplyFaults(events, 1, backend));
  EXPECT_DOUBLE_EQ(backend.supply_voltage(), 6);
  talos::hardware::State state;
  ASSERT_FALSE(backend.Read(state));  // Every configured device disconnected.
  EXPECT_FALSE(state.motors[0].valid);
  EXPECT_FALSE(state.sensors[0].valid);
  EXPECT_FALSE(ApplyFaults(events, 2, backend));
  EXPECT_DOUBLE_EQ(backend.supply_voltage(),
                   talos::hardware::kSimRestingSupplyV);
  ASSERT_TRUE(backend.Read(state));
  EXPECT_TRUE(state.motors[0].valid);
  EXPECT_TRUE(state.sensors[0].valid);
  EXPECT_FALSE(ApplyFaults(events, 3, backend));
  std::vector<uint16_t> resets;
  ASSERT_TRUE(backend.PollDeviceResets(resets));
  ASSERT_EQ(resets.size(), 1u);
  EXPECT_EQ(resets[0], 1);
  EXPECT_FALSE(ApplyFaults(events, 3.5, backend));
  EXPECT_FALSE(backend.PollDeviceResets(resets));
  auto unknown = ParseFaults("0:1:motor_disconnect:missing");
  EXPECT_THROW(ResolveFaults(unknown, config), std::invalid_argument);
}

// REQ-DEV-05: a fault acts on the device its entry names and on no other.
// The named devices are the middle of three motors and of three sensors, so
// a resolver that took the first or last device, or matched off by one,
// faults a device the schedule never named; an unknown name is refused,
// naming it.
TEST(Schedules, FaultActsOnTheNamedDeviceOnlyAmongSeveral) {
  talos::hardware::Config config;
  config.motors.push_back({.id = 1, .name = "arm", .can_id = 1});
  config.motors.push_back({.id = 2, .name = "drive", .can_id = 2});
  config.motors.push_back({.id = 3, .name = "steer", .can_id = 3});
  config.sensors.push_back({.id = 4, .name = "absolute", .can_id = 4});
  config.sensors.push_back({.id = 5, .name = "encoder", .can_id = 5});
  config.sensors.push_back({.id = 6, .name = "wrist", .can_id = 6});
  talos::hardware::sim::PhysicsSimBackend backend;
  ASSERT_TRUE(backend.Configure(config));
  const std::array<talos::hardware::MotorRequest, 3> request{{
      {1, talos::hardware::Mode::kVoltage, 0, 6, 0},
      {2, talos::hardware::Mode::kVoltage, 0, 6, 0},
      {3, talos::hardware::Mode::kVoltage, 0, 6, 0},
  }};
  ASSERT_TRUE(backend.Apply(request));
  auto events = ParseFaults(
      "1:2:motor_disconnect:drive|1:2:sensor_disconnect:encoder|"
      "3:4:freeze:drive|5:6:forward_limit:drive|7:8:reset:drive|"
      "9:10:reset:encoder");
  ResolveFaults(events, config);
  talos::hardware::State state;
  std::vector<uint16_t> resets;

  // Disconnects: only the named motor and sensor read invalid.
  ApplyFaults(events, 1, backend);
  ASSERT_TRUE(backend.Read(state));
  EXPECT_TRUE(state.motors[0].valid);
  EXPECT_FALSE(state.motors[1].valid);
  EXPECT_TRUE(state.motors[2].valid);
  EXPECT_TRUE(state.sensors[0].valid);
  EXPECT_FALSE(state.sensors[1].valid);
  EXPECT_TRUE(state.sensors[2].valid);

  // Freeze: the named motor's sample is held while the others move on.
  ApplyFaults(events, 2, backend);
  ASSERT_TRUE(backend.Read(state));
  ApplyFaults(events, 3, backend);
  backend.Step(0.1);
  talos::hardware::State held = state;
  ASSERT_TRUE(backend.Read(state));
  EXPECT_NE(state.motors[0].velocity_rps, held.motors[0].velocity_rps);
  EXPECT_EQ(state.motors[1], held.motors[1]);
  EXPECT_NE(state.motors[2].velocity_rps, held.motors[2].velocity_rps);

  // Limit switch: only the named motor reports it and stops driving.
  ApplyFaults(events, 5, backend);
  backend.Step(0.01);
  ASSERT_TRUE(backend.Read(state));
  EXPECT_EQ(state.motors[0].fault_flags, 0u);
  EXPECT_EQ(state.motors[1].fault_flags,
            talos::hardware::kMotorForwardHardLimitFlag);
  EXPECT_EQ(state.motors[2].fault_flags, 0u);
  EXPECT_GT(backend.applied_voltage(0), 0);
  EXPECT_DOUBLE_EQ(backend.applied_voltage(1), 0);
  EXPECT_GT(backend.applied_voltage(2), 0);

  // Resets, of a motor and of a sensor: each resets the named id alone.
  ApplyFaults(events, 7, backend);
  ASSERT_TRUE(backend.PollDeviceResets(resets));
  EXPECT_EQ(resets, std::vector<uint16_t>{2});
  resets.clear();
  ApplyFaults(events, 9, backend);
  ASSERT_TRUE(backend.PollDeviceResets(resets));
  EXPECT_EQ(resets, std::vector<uint16_t>{5});

  auto unknown = ParseFaults("0:1:motor_disconnect:elbow");
  try {
    ResolveFaults(unknown, config);
    ADD_FAILURE() << "an unknown fault device was accepted";
  } catch (const std::invalid_argument& error) {
    EXPECT_NE(std::string(error.what()).find("elbow"), std::string::npos)
        << error.what();
  }
}

// REQ-DEV-05, REQ-DEV-10: a scripted reset of a turning motor is what a
// TalonFX that browns out or power-cycles does: its output stops, the
// mechanism does not, and a motor on its own rotor comes back reporting its
// position from 0 at the reset. Through sim_gateway's gateway, both motors
// coasting at speed are counted as reset once each and masked until their
// restore ends; then the rotor-feedback arm reads only the travel since the
// reset, at the speed it kept, and the wrist on its own CANcoder, which did
// not reset, reads on in the CANcoder's frame.
TEST(Schedules, DeviceResetRestartsARotorFrameAndKeepsTheMotion) {
  talos::hardware::Config config;
  config.commissioned = true;
  talos::hardware::MotorConfig arm{.id = 1, .name = "arm", .can_id = 1};
  arm.bus = "can_s2";
  arm.brake = false;
  talos::hardware::MotorConfig wrist = arm;
  wrist.id = 2;
  wrist.name = "wrist";
  wrist.can_id = 2;
  wrist.feedback = talos::hardware::Feedback::kRemoteCANcoder;
  wrist.feedback_sensor_id = 3;
  config.motors = {arm, wrist};
  config.sensors.push_back(
      {.id = 3, .name = "wrist_encoder", .can_id = 3, .bus = "can_s2"});
  talos::hardware::sim::PhysicsSimBackend backend;
  talos::hardware::Gateway gateway(config, backend, 1);
  uint64_t now_us = 5000;
  // Spun up through the backend before the gateway's first read (a step
  // between two of its reads would be a position jump); its disabled tick
  // makes them neutral, and they coast.
  const std::array<talos::hardware::MotorRequest, 2> spin{{
      {1, talos::hardware::Mode::kVoltage, 0, 6, 0},
      {2, talos::hardware::Mode::kVoltage, 0, 6, 0},
  }};
  ASSERT_TRUE(backend.Apply(spin));
  backend.Step(0.5);
  gateway.Tick(now_us, false);
  gateway.Tick(now_us += 5000, false);
  const talos::hardware::State before = gateway.snapshot();
  ASSERT_TRUE(before.motors[0].valid);
  ASSERT_GT(before.motors[0].velocity_rps, 20.0);
  ASSERT_GT(before.motors[0].position_rot, 5.0);

  auto events = ParseFaults("1:2:reset:arm|1:2:reset:wrist");
  ResolveFaults(events, config);
  ApplyFaults(events, 1, backend);
  gateway.Tick(now_us += 5000, false);
  const uint64_t reset_us = now_us;
  EXPECT_EQ(gateway.snapshot().counters.device_reset_count,
            before.counters.device_reset_count + 2);
  EXPECT_FALSE(gateway.snapshot().motors[0].valid);
  EXPECT_FALSE(gateway.snapshot().motors[1].valid);
  for (int tick = 0; tick < 10 && !gateway.snapshot().motors[0].valid; ++tick) {
    ApplyFaults(events, 1.0, backend);
    gateway.Tick(now_us += 5000, false);
  }
  const talos::hardware::State after = gateway.snapshot();
  ASSERT_TRUE(after.motors[0].valid);
  ASSERT_TRUE(after.motors[1].valid);
  // Counted once each: the restarted frame is not a second reset.
  EXPECT_EQ(after.counters.device_reset_count,
            before.counters.device_reset_count + 2);
  const double since_reset_s = static_cast<double>(now_us - reset_us) * 1e-6;
  EXPECT_GT(after.motors[0].velocity_rps, 0.9 * before.motors[0].velocity_rps);
  EXPECT_GT(after.motors[0].position_rot,
            0.9 * before.motors[0].velocity_rps * since_reset_s);
  EXPECT_LE(after.motors[0].position_rot,
            before.motors[0].velocity_rps * (since_reset_s + 0.005));
  EXPECT_GT(after.motors[1].velocity_rps, 0.9 * before.motors[1].velocity_rps);
  EXPECT_GT(after.motors[1].position_rot, before.motors[1].position_rot);
}

TEST(Schedules, FrozenFeedbackHoldsThenReleasesTheSample) {
  talos::hardware::Config config;
  config.motors.push_back({.id = 1, .name = "drive", .can_id = 1});
  talos::hardware::sim::PhysicsSimBackend backend;
  ASSERT_TRUE(backend.Configure(config));
  talos::hardware::State state;
  ASSERT_TRUE(backend.Read(state));
  const auto held = state.motors[0];
  const std::array<talos::hardware::MotorRequest, 1> request{{
      {1, talos::hardware::Mode::kVoltage, 0, 6, 0},
  }};
  ASSERT_TRUE(backend.Apply(request));
  auto events = ParseFaults("1:2:freeze:drive");
  ResolveFaults(events, config);
  ApplyFaults(events, 1, backend);
  backend.Step(0.1);
  ASSERT_TRUE(backend.Read(state));
  EXPECT_EQ(state.motors[0], held);
  ApplyFaults(events, 2, backend);
  ASSERT_TRUE(backend.Read(state));
  EXPECT_GT(state.motors[0].velocity_rps, 0);
}

// A pressed switch is what the TalonFX sees: output toward it is held neutral
// and the motor reports the asserted limit, for the interval only.
TEST(Schedules, LimitSwitchIntervalsPressTheMotorsSwitch) {
  talos::hardware::Config config;
  config.motors.push_back({.id = 1, .name = "drive", .can_id = 1});
  config.sensors.push_back({.id = 2, .name = "encoder", .can_id = 2});
  talos::hardware::sim::PhysicsSimBackend backend;
  ASSERT_TRUE(backend.Configure(config));
  auto sensor = ParseFaults("0:1:forward_limit:encoder");
  EXPECT_THROW(ResolveFaults(sensor, config), std::invalid_argument);
  auto events = ParseFaults("1:2:forward_limit:drive|2:3:reverse_limit:drive");
  ResolveFaults(events, config);
  const std::array<talos::hardware::MotorRequest, 1> request{{
      {1, talos::hardware::Mode::kVoltage, 0, 6, 0},
  }};
  ASSERT_TRUE(backend.Apply(request));
  talos::hardware::State state;
  const auto flags_at = [&](double elapsed_s) {
    ApplyFaults(events, elapsed_s, backend);
    backend.Step(0.01);
    EXPECT_TRUE(backend.Read(state));
    return state.motors[0].fault_flags;
  };
  EXPECT_EQ(flags_at(0), 0u);
  EXPECT_GT(backend.applied_voltage(0), 0);
  EXPECT_EQ(flags_at(1), talos::hardware::kMotorForwardHardLimitFlag);
  EXPECT_DOUBLE_EQ(backend.applied_voltage(0), 0);
  EXPECT_EQ(flags_at(2), talos::hardware::kMotorReverseHardLimitFlag);
  EXPECT_GT(backend.applied_voltage(0), 0);
  EXPECT_EQ(flags_at(3), 0u);
}

// A gateway that joins its schedule partway must not replay what already
// ended (a spurious device reset), yet still applies an interval in progress.
TEST(Schedules, JoiningPartwaySkipsEndedFaultsOnly) {
  talos::hardware::Config config;
  config.motors.push_back({.id = 1, .name = "drive", .can_id = 1});
  talos::hardware::sim::PhysicsSimBackend backend;
  ASSERT_TRUE(backend.Configure(config));
  auto events = ParseFaults("1:2:reset:drive|2:4:motor_disconnect:drive");
  ResolveFaults(events, config);
  SkipPastFaults(events, 3);
  ApplyFaults(events, 3, backend);
  std::vector<uint16_t> resets;
  EXPECT_FALSE(backend.PollDeviceResets(resets));
  talos::hardware::State state;
  ASSERT_FALSE(backend.Read(state));
  EXPECT_FALSE(state.motors[0].valid);
}

TEST(Schedules, ScheduleStartIsANonNegativeIntegerTime) {
  EXPECT_EQ(ParseScheduleStart("0"), 0);
  EXPECT_EQ(ParseScheduleStart("123456789012\n"), 123456789012);
  for (const auto* text : {"", "\n", "-5", "+5", "1.5", "12abc", " 1", "abc",
                           "1234567890123456789"}) {
    EXPECT_THROW(ParseScheduleStart(text), std::invalid_argument) << text;
  }
}

TEST(Schedules, AdjacentFaultsRestoreBeforeActivatingInAnyInputOrder) {
  talos::hardware::Config config;
  config.motors.push_back({.id = 1, .name = "drive", .can_id = 1});
  talos::hardware::sim::PhysicsSimBackend backend;
  ASSERT_TRUE(backend.Configure(config));
  auto events = ParseFaults(
      "2:3:motor_disconnect:drive|1:2:motor_disconnect:drive|"
      "2:3:supply_voltage:all:7|1:2:supply_voltage:all:6");
  ResolveFaults(events, config);
  ApplyFaults(events, 1, backend);
  EXPECT_DOUBLE_EQ(backend.supply_voltage(), 6);
  ApplyFaults(events, 2, backend);
  talos::hardware::State state;
  ASSERT_FALSE(backend.Read(state));
  EXPECT_FALSE(state.motors[0].valid);
  EXPECT_DOUBLE_EQ(backend.supply_voltage(), 7);
  ApplyFaults(events, 3, backend);
  ASSERT_TRUE(backend.Read(state));
  EXPECT_TRUE(state.motors[0].valid);
  EXPECT_DOUBLE_EQ(backend.supply_voltage(),
                   talos::hardware::kSimRestingSupplyV);
}

// REQ-DEV-05: an interval no tick falls inside (shorter than a tick, or
// spanned by a host stall) still acts, for one tick: the first tick at or
// after its start applies it, the next restores it. Otherwise a schedule of a
// 3 ms disconnect at a 5 ms tick acts or not by phase, and a stall skips the
// fault the schedule names, with nothing said.
TEST(Schedules, AnIntervalNoTickFallsInsideActsForOneTick) {
  talos::hardware::Config config;
  config.motors.push_back({.id = 1, .name = "drive", .can_id = 1});
  talos::hardware::sim::PhysicsSimBackend backend;
  ASSERT_TRUE(backend.Configure(config));
  auto events = ParseFaults(
      "2:2.003:motor_disconnect:drive|2:2.003:supply_voltage:all:6|"
      "2:2.065:udp_blackout:bridge");
  ResolveFaults(events, config);
  talos::hardware::State state;
  EXPECT_FALSE(ApplyFaults(events, 1.999, backend));
  ASSERT_TRUE(backend.Read(state));
  // The next tick is past every interval's end: a sub-tick interval, and a
  // 65 ms blackout a 105 ms stall spans.
  EXPECT_TRUE(ApplyFaults(events, 2.104, backend));
  ASSERT_FALSE(backend.Read(state));
  EXPECT_FALSE(state.motors[0].valid);
  EXPECT_DOUBLE_EQ(backend.supply_voltage(), 6);
  EXPECT_FALSE(ApplyFaults(events, 2.109, backend));
  ASSERT_TRUE(backend.Read(state));
  EXPECT_TRUE(state.motors[0].valid);
  EXPECT_DOUBLE_EQ(backend.supply_voltage(),
                   talos::hardware::kSimRestingSupplyV);
  for (const auto& event : events) EXPECT_TRUE(event.finished);
}

// REQ-DEV-05: non-finite elapsed_s must fail closed rather than firing every
// future reset fault, overflowed numbers map to invalid_argument, and an
// ambiguous motor/sensor fault target is refused.
TEST(Schedules, RejectsNonFiniteElapsedOverflowAndAmbiguousTargets) {
  EXPECT_THROW(ParseFaults("0:1e400:reset:drive"), std::invalid_argument);
  EXPECT_THROW(ParseFaults(" 0:1:reset:drive"), std::invalid_argument);

  talos::hardware::Config ambiguous;
  ambiguous.motors.push_back({.id = 1, .name = "shared", .can_id = 1});
  ambiguous.sensors.push_back({.id = 2, .name = "shared", .can_id = 2});
  auto reset_shared = ParseFaults("1:2:reset:shared");
  EXPECT_THROW(ResolveFaults(reset_shared, ambiguous), std::invalid_argument);

  talos::hardware::Config config;
  config.motors.push_back({.id = 1, .name = "drive", .can_id = 1});
  talos::hardware::sim::PhysicsSimBackend backend;
  ASSERT_TRUE(backend.Configure(config));
  auto events = ParseFaults("1:2:reset:drive");
  ResolveFaults(events, config);
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  EXPECT_THROW(SkipPastFaults(events, nan), std::invalid_argument);
  EXPECT_THROW(SkipPastFaults(events, inf), std::invalid_argument);
  EXPECT_THROW(ApplyFaults(events, nan, backend), std::invalid_argument);
  EXPECT_THROW(ApplyFaults(events, inf, backend), std::invalid_argument);
  std::vector<uint16_t> resets;
  EXPECT_FALSE(backend.PollDeviceResets(resets));
  EXPECT_FALSE(events[0].finished);
}

// REQ-DEV-05, REQ-CONTRACT-17: fault schedules reject hexadecimal floats (such
// as "0x1p4") that std::stod accepts by default, matching schedule.h.
TEST(Schedules, RejectsHexadecimalFloatsInFaultNumbers) {
  for (const char* spec :
       {"0x1p4:20:reset:drive", "0:0X1p2:reset:drive",
        "0:1:supply_voltage:all:0x1p2", "0:1:supply_voltage:all:+0x1p2",
        "-0x1p0:1:reset:drive"}) {
    EXPECT_THROW(ParseFaults(spec), std::invalid_argument) << spec;
  }
}

// REQ-DEV-05, REQ-DEV-10: a supply_voltage fault overrides the battery model
// during its interval and restores the configured battery model (not a
// hardcoded 12.8 V resting bus) via ClearSupplyVoltageOverride() at its end.
TEST(Schedules, SupplyVoltageFaultRestoresConfiguredBatteryModel) {
  talos::hardware::Config config;
  talos::hardware::MotorConfig drive{.id = 1, .name = "drive", .can_id = 1};
  drive.stator_limit_a = 100.0;
  drive.supply_limit_a = 60.0;
  config.motors.push_back(drive);
  talos::hardware::sim::PhysicsSimBackend backend;
  backend.SetBatteryModel({.nominal_voltage_v = 12.6,
                           .internal_resistance_ohm = 0.05,
                           .base_current_a = 4.0,
                           .brownout_voltage_v = 6.75});
  ASSERT_TRUE(backend.Configure(config));
  constexpr double kRestingV = 12.6 - 0.05 * 4.0;
  EXPECT_NEAR(backend.supply_voltage(), kRestingV, 1e-9);

  const std::array<talos::hardware::MotorRequest, 1> request{{
      {1, talos::hardware::Mode::kVoltage, 0, 10.0, 0.0},
  }};
  ASSERT_TRUE(backend.Apply(request));
  auto events = ParseFaults("1:2:supply_voltage:all:7");
  ResolveFaults(events, config);

  // Before the fault: battery model sags below its resting 12.4 V under load.
  EXPECT_FALSE(ApplyFaults(events, 0.0, backend));
  backend.Step(0.005);
  EXPECT_LT(backend.supply_voltage(), kRestingV - 0.1);

  // During the fault: explicit override pins the bus to 7.0 V despite load.
  EXPECT_FALSE(ApplyFaults(events, 1.0, backend));
  backend.Step(0.005);
  EXPECT_DOUBLE_EQ(backend.supply_voltage(), 7.0);

  // At interval end: ClearSupplyVoltageOverride() restores the battery model's
  // resting voltage (12.4 V, not 12.8 V) and resumes dynamic load sag.
  EXPECT_FALSE(ApplyFaults(events, 2.0, backend));
  EXPECT_NEAR(backend.supply_voltage(), kRestingV, 1e-9);
  backend.Step(0.005);
  EXPECT_LT(backend.supply_voltage(), kRestingV - 0.1);

  talos::hardware::State state;
  state.sample_time_us = 10000;
  ASSERT_TRUE(backend.Read(state));
  EXPECT_TRUE(state.health.valid);
  EXPECT_LT(state.health.battery_v, kRestingV - 0.1);

  // Unloaded after Neutral(): returns to configured resting 12.4 V, not 12.8 V.
  backend.Neutral();
  EXPECT_NEAR(backend.supply_voltage(), kRestingV, 1e-9);
}

// REQ-DEV-05, REQ-DEV-10: a supply_voltage fault below the brownout voltage
// reports brownout, as the RoboRIO's IsBrownedOut() does below its
// threshold, and one at it does not; the threshold judged is the battery
// model's (6.75 V by default, [simulation.battery] brownout_voltage_v when
// set), and the flag clears with the fault.
TEST(Schedules, SupplyVoltageFaultBelowTheBrownoutVoltageReportsBrownout) {
  struct Case {
    const char* fault;
    double brownout_voltage_v;
    bool browned_out;
  };
  for (const Case& c : {Case{"1:2:supply_voltage:all:6.75", 0.0, false},
                        Case{"1:2:supply_voltage:all:6.74", 0.0, true},
                        Case{"1:2:supply_voltage:all:5", 0.0, true},
                        Case{"1:2:supply_voltage:all:8", 8.0, false},
                        Case{"1:2:supply_voltage:all:7.99", 8.0, true}}) {
    SCOPED_TRACE(c.fault);
    talos::hardware::Config config;
    config.motors.push_back({.id = 1, .name = "drive", .can_id = 1});
    talos::hardware::sim::PhysicsSimBackend backend;
    if (c.brownout_voltage_v > 0.0) {
      backend.SetBatteryModel({.brownout_voltage_v = c.brownout_voltage_v});
    }
    ASSERT_TRUE(backend.Configure(config));
    auto events = ParseFaults(c.fault);
    ResolveFaults(events, config);
    talos::hardware::State state;
    ApplyFaults(events, 1.0, backend);
    state.sample_time_us = 5000;
    ASSERT_TRUE(backend.Read(state));
    EXPECT_EQ(state.health.brownout, c.browned_out);
    ApplyFaults(events, 2.0, backend);
    state.sample_time_us = 10000;
    ASSERT_TRUE(backend.Read(state));
    EXPECT_FALSE(state.health.brownout);
  }
}

}  // namespace
}  // namespace talos::simulation
