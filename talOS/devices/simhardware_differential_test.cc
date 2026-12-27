// SimHardware against the gateway it stands in for, beyond followers
// (follower_differential_test.cc): where motors and CAN sensors start,
// remote-CANcoder motion, and when a request first shows in a State.
//
// For generated motors (one to three, each maybe fed by its own remote
// CANcoder in the absolute or the rezero frame, with a generated
// sensor_to_mechanism_ratio, rotor_to_sensor_ratio and CANcoder offset) and
// generated requests in the modes the ideal backend models,
// testing::SimHardware with ideal_motors() and a real hardware::Gateway over
// the ideal hardware::SimBackend, given the same command observing the same
// State, publish the same motor motion and the same CANcoder motion: its
// absolute position wrapped to [-0.5, 0.5) and its velocity, both the
// motor's times sensor_to_mechanism_ratio. For generated follower groups
// (FollowerGroupsMatchSimBackend: a master and up to two followers, each on
// its rotor, its own CANcoder or its master's, with generated inverted,
// oppose_master, ratios and offsets, a follower maybe listed first) both
// sides report each CANcoder's one reading (REQ-DEV-47) alike: the sample
// and every reader's position or velocity.
//
// Limit: both sides call the helpers below, so a bug inside one is the same
// on both sides and invisible here. Each is judged on its own against
// hand-written values by the test named:
// - hardware::SensorToMechanism:
//   FollowerFeedback.SensorToMechanismIsTheRatioOrOne
//   (talOS/hardware/follower_feedback_test.cc);
// - hardware::CANcoderDriver and the reading SimBackend derives from it:
//   FollowerFeedback.SimBackendReportsWhatTheRobotReports (the robot's
//   table, the follower listed before and after its master);
// - hardware::CANcoderAbsoluteRot:
//   SimHardwareTest.CancoderPositionWrapsAsTheRoboRioReportsIt
//   (testing_test.cc);
// - hardware::FollowMasterSample:
//   FollowerFeedback.SimBackendReportsWhatTheRobotReports (its rotor rows)
//   and
//   SimHardwareFollowers.AFollowerAppliesItsMastersModeNotItsOwn;
// - hardware::ResolveFollowers:
//   SimHardwareFollowers.AFollowerAppliesItsMastersModeNotItsOwn;
// - hardware::IdealAppliedVoltage:
//   SimHardwareVoltage.AVoltageDemandReadsBackAsAppliedVoltage;
// - hardware::SimSensorStartRot and SimMotorStartRot:
//   SimBackend.PigeonMountCalibrationReachesIdealBackend
//   (talOS/hardware/gateway_test.cc) and
//   SimBelievability.CancoderOffsetAppliesInPhysicsAndIdealBackends
//   (talOS/hardware/sim_physics_test.cc).
// SimHardware's own turn rule (which motor turns a CANcoder, its direction,
// which readers report the reading) is not shared, and this test judges it.
//
// Both sides start every motor and CAN sensor where SimBackend does
// (hardware::SimMotorStartRot, SimSensorStartRot;
// SensorsStartWhereTheGatewayStartsThem judges it) and move a remote
// CANcoder from there by different arithmetic, so its positions are
// compared to 1e-12 rotations (around the circle) rather than bit for bit.
//
// Intended differences from hardware::Gateway + hardware::SimBackend,
// documented in testing.h and pinned below:
// - a neutral motor's motion (as in follower_differential_test.cc), so
//   positions are compared only under a position demand and velocities only
//   under a velocity demand;
// - latency: SimHardware applies a request in the State of the tick that
//   collects it, the gateway one State later (Endpoint::Tick reads the
//   backend before it accepts the command it drains). The motion comparison
//   lets the gateway accept each command one tick before the tick it
//   compares; SimHardwareLatency pins the difference itself;
// - unscripted motor defaults: SimHardware reports temperature_c == 0 and
//   supply_current_a == 0, whereas SimBackend reports 25 °C and
//   |voltage| / 12 * supply_limit_a (pinned by
//   SimHardwareDifferences.UnscriptedMotorDefaultsDifferFromSimBackend);
// - reboot() feedback continuity: SimHardware::reboot() preserves scripted
//   and ideal feedback without re-running Configure, whereas a rebooted
//   Gateway + SimBackend re-runs Configure and resets positions to
//   SimMotorStartRot / SimSensorStartRot (pinned by
//   SimHardwareDifferences.RebootPreservesFeedbackUnlikeFreshGatewayConfigure).

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <initializer_list>
#include <map>
#include <optional>
#include <random>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "talOS/configuration/config_parser.h"
#include "talOS/devices/access.h"
#include "talOS/devices/testing.h"
#include "talOS/hardware/feedback.h"
#include "talOS/hardware/gateway.h"
#include "talOS/hardware/packet.h"
#include "talOS/hardware/sim_backend.h"
#include "talOS/node/sim_access.h"

namespace talos::testing {
namespace {

using namespace std::chrono_literals;
using hardware::Mode;
using Kind = detail::DeviceKind;

constexpr std::uint64_t kBootId = 0xD1FF;
constexpr std::uint64_t kPeriodUs = 5000;

hardware::State LatestState(const Sim& sim) {
  const auto packet = sim.latest<hardware::Packet>(hardware::kStateTopic);
  hardware::State state{};
  EXPECT_TRUE(packet && hardware::Decode(packet->bytes(), state));
  return state;
}

const hardware::MotorSample* MotorOf(const hardware::State& state,
                                     std::uint16_t id) {
  for (std::size_t i = 0; i < state.motor_count; ++i) {
    if (state.motors[i].id == id) return &state.motors[i];
  }
  return nullptr;
}

const hardware::SensorSample* SensorOf(const hardware::State& state,
                                       std::uint16_t id) {
  for (std::size_t i = 0; i < state.sensor_count; ++i) {
    if (state.sensors[i].id == id) return &state.sensors[i];
  }
  return nullptr;
}

// The distance between two CANcoder absolute positions around the circle.
double CircularDistance(double a, double b) {
  return std::abs(hardware::CANcoderAbsoluteRot(a - b));
}

// A command observing `state` with one request per motor, in `order`.
hardware::Command CommandFor(
    const hardware::State& state, std::span<const std::uint16_t> order,
    const std::map<std::uint16_t, hardware::MotorRequest>& requests) {
  hardware::Command command{};
  command.config_id = state.config_id;
  command.boot_id = state.boot_id;
  command.epoch = state.epoch;
  command.observed_time_us = state.sample_time_us;
  for (const auto id : order) command.motors[command.count++] = requests.at(id);
  return command;
}

void SendRequest(Sim& sim, std::string_view subsystem,
                 const hardware::Command& command) {
  hardware::Packet packet{};
  packet.size =
      static_cast<std::uint32_t>(hardware::Encode(command, packet.data));
  ASSERT_GT(packet.size, 0u);
  sim.publish(hardware::RequestTopic(subsystem), packet);
}

struct Motor {
  std::string name;
  std::optional<std::string> cancoder;  // its remote CANcoder, if any
  double sensor_to_mechanism = 1.0;
  double offset_rot = 0.0;
};

// REQ-DEV-07: SimHardware's ideal motors move a remote CANcoder as the
// gateway over SimBackend reports it: absolute on the sensor shaft
// (CANcoderAbsoluteRot of the motor's position times
// sensor_to_mechanism_ratio), and the motor's velocity times that ratio.
TEST(SimHardwareRemoteCANcoderDifferential, MatchesTheGatewayOverSimBackend) {
  std::mt19937 rng{20261203};
  const auto chance = [&](double p) {
    return std::bernoulli_distribution{p}(rng);
  };
  const auto pick = [&](std::initializer_list<double> values) {
    const auto i =
        std::uniform_int_distribution<std::size_t>{0, values.size() - 1}(rng);
    return *(values.begin() + i);
  };
  int positions_compared = 0;  // the test is not idle
  int wraps_compared = 0;      // positions past the CANcoder's window
  int velocities_compared = 0;
  for (int round_trip = 0; round_trip < 40; ++round_trip) {
    std::vector<Motor> motors;
    const int count = std::uniform_int_distribution{1, 3}(rng);
    std::string toml =
        "[robot]\nperiod_us = 5000\ncommand_timeout_us = 50000\n";
    for (int i = 0; i < count; ++i) {
      Motor motor{.name = "m" + std::to_string(i)};
      toml += "[subsystems.mech.motors." + motor.name +
              "]\ncan_id = " + std::to_string(2 * i + 1) + "\n";
      if (chance(0.8)) {
        motor.cancoder = "cc" + std::to_string(i);
        motor.sensor_to_mechanism = pick({1.0, 0.5, 2.0, 3.75});
        motor.offset_rot =
            chance(0.5) ? 0.0 : std::uniform_real_distribution{-0.5, 0.5}(rng);
        toml += "feedback = \"RemoteCANcoder\"\nfeedback_sensor = \"" +
                *motor.cancoder + "\"\n" + "sensor_to_mechanism_ratio = " +
                std::to_string(motor.sensor_to_mechanism) + "\n" +
                "rotor_to_sensor_ratio = " + std::to_string(pick({1.0, 12.8})) +
                "\n";
        if (chance(0.5)) toml += "position_frame = \"absolute\"\n";
        char offset[64];
        std::snprintf(offset, sizeof offset, "%.17g", motor.offset_rot);
        toml +=
            "[subsystems.mech.sensors." + *motor.cancoder +
            "]\ntype = \"CANcoder\"\ncan_id = " + std::to_string(2 * i + 2) +
            "\noffset_rot = " + offset + "\n";
      }
      motors.push_back(motor);
    }
    SCOPED_TRACE(toml);

    auto sim = Sim::FromToml(toml);
    const auto config =
        config::ParseRobotConfig(detail::SimAccess::config_path(sim));
    const auto id = [&](Kind kind, const std::string& name) {
      return detail::HardwareAccess::device_id(config, "mech", kind, name);
    };
    SimHardware hw{sim};
    hw.ideal_motors();
    hw.enable();
    sim.step(0ms);

    hardware::Config gateway_config = config.hardware;
    gateway_config.commissioned = true;  // as SimHardware treats it
    hardware::SimBackend backend;
    hardware::Gateway gateway{gateway_config, backend, kBootId};
    std::uint64_t now_us = 1000;
    std::uint64_t sequence = 0;
    gateway.Tick(now_us, true);
    const auto tick = [&] {
      sim.step(std::chrono::microseconds{kPeriodUs});
      now_us += kPeriodUs;
      gateway.Tick(now_us, true);
    };
    tick();

    std::vector<std::uint16_t> gateway_order;
    for (const auto& motor : gateway_config.motors) {
      gateway_order.push_back(motor.id);
    }
    const auto& subsystem_order = config.subsystems.at("mech").motors;
    for (int round = 0; round < 6; ++round) {
      SCOPED_TRACE("round " + std::to_string(round));
      std::map<std::uint16_t, hardware::MotorRequest> requests;
      for (const auto& motor : motors) {
        hardware::MotorRequest request{.id = id(Kind::kMotor, motor.name)};
        switch (std::uniform_int_distribution{0, 4}(rng)) {
          case 0:
            break;
          case 1:
            request.mode = Mode::kVelocity;
            request.demand = std::uniform_real_distribution{-20.0, 20.0}(rng);
            break;
          case 2:
            request.mode = Mode::kPosition;
            request.demand = std::uniform_real_distribution{-5.0, 5.0}(rng);
            break;
          case 3:
            request.mode = Mode::kMotionMagic;
            request.demand = std::uniform_real_distribution{-5.0, 5.0}(rng);
            break;
          default:
            request.mode = Mode::kVoltage;
            request.demand = std::uniform_real_distribution{-12.0, 12.0}(rng);
            break;
        }
        requests[request.id] = request;
      }
      SendRequest(sim, "mech",
                  CommandFor(LatestState(sim), subsystem_order, requests));
      gateway.Accept(CommandFor(gateway.snapshot(), gateway_order, requests),
                     ++sequence, now_us);
      // Two ticks: a velocity demand has moved the position, so the next
      // round's position demand is a step away from it.
      tick();
      tick();

      const auto sim_state = LatestState(sim);
      hardware::Packet gw_packet{};
      gw_packet.size = static_cast<std::uint32_t>(
          hardware::Encode(gateway.snapshot(), gw_packet.data));
      ASSERT_GT(gw_packet.size, 0u);
      hardware::State gateway_state{};
      ASSERT_TRUE(hardware::Decode(gw_packet.bytes(), gateway_state));
      for (const auto& motor : motors) {
        SCOPED_TRACE(motor.name);
        const auto motor_id = id(Kind::kMotor, motor.name);
        const auto applied = hw.applied_motor("mech", motor.name);
        ASSERT_EQ(applied.mode, requests.at(motor_id).mode);
        const auto* sim_motor = MotorOf(sim_state, motor_id);
        const auto* gateway_motor = MotorOf(gateway_state, motor_id);
        ASSERT_NE(sim_motor, nullptr);
        ASSERT_NE(gateway_motor, nullptr);
        ASSERT_TRUE(sim_motor->valid && gateway_motor->valid);
        const bool position = applied.mode == Mode::kPosition ||
                              applied.mode == Mode::kMotionMagic;
        const bool velocity = applied.mode == Mode::kVelocity;
        if (position) {
          EXPECT_DOUBLE_EQ(sim_motor->position_rot,
                           gateway_motor->position_rot);
        } else if (velocity) {
          EXPECT_DOUBLE_EQ(sim_motor->velocity_rps,
                           gateway_motor->velocity_rps);
        }
        if (!motor.cancoder) continue;
        const auto sensor_id = id(Kind::kCANcoder, *motor.cancoder);
        const auto* sim_sensor = SensorOf(sim_state, sensor_id);
        const auto* gateway_sensor = SensorOf(gateway_state, sensor_id);
        ASSERT_NE(sim_sensor, nullptr);
        ASSERT_NE(gateway_sensor, nullptr);
        ASSERT_TRUE(sim_sensor->valid && gateway_sensor->valid);
        if (position) {
          EXPECT_LE(CircularDistance(sim_sensor->position_rot,
                                     gateway_sensor->position_rot),
                    1e-12)
              << "SimHardware " << sim_sensor->position_rot << ", gateway "
              << gateway_sensor->position_rot;
          EXPECT_GE(sim_sensor->position_rot, -0.5);
          EXPECT_LT(sim_sensor->position_rot, 0.5);
          ++positions_compared;
          if (std::abs(applied.demand * motor.sensor_to_mechanism) > 0.5) {
            ++wraps_compared;
          }
        } else if (velocity) {
          EXPECT_DOUBLE_EQ(sim_sensor->velocity_rps,
                           gateway_sensor->velocity_rps);
          ++velocities_compared;
        }
      }
    }
  }
  EXPECT_GT(positions_compared, 20);
  EXPECT_GT(wraps_compared, 10);
  EXPECT_GT(velocities_compared, 20);
}

// A motor of a generated follower group and the CANcoder it reads.
struct GroupMotor {
  std::string name;
  bool follower = false;
  enum class Feedback { kRotor, kOwn, kMasters } feedback = Feedback::kRotor;
  double ratio = 1.0;  // its sensor_to_mechanism_ratio
  // Its own CANcoder (kOwn): name, offset and direction.
  std::string cancoder;
  double offset_rot = 0.0;
};

// REQ-DEV-07, REQ-DEV-47: in a follower group (a master and up to two
// followers, each on its rotor, its own remote CANcoder or, a follower, its
// master's; any inverted, oppose_master, ratio and offset; a follower
// maybe listed before its master), SimHardware's ideal motors report each
// CANcoder's one reading as the gateway over SimBackend does: the CANcoder's
// sample, and every reader that does not turn it reporting it over its own
// ratio, an opposed follower's not negated.
TEST(SimHardwareRemoteCANcoderDifferential, FollowerGroupsMatchSimBackend) {
  std::mt19937 rng{20261204};
  const auto chance = [&](double p) {
    return std::bernoulli_distribution{p}(rng);
  };
  const auto pick = [&](std::initializer_list<double> values) {
    const auto i =
        std::uniform_int_distribution<std::size_t>{0, values.size() - 1}(rng);
    return *(values.begin() + i);
  };
  const auto number = [](double value) {
    char text[64];
    std::snprintf(text, sizeof text, "%.17g", value);
    return std::string{text};
  };
  using Feedback = GroupMotor::Feedback;
  int follower_readings_compared = 0;  // followers on a CANcoder: not idle
  int cancoders_compared = 0;
  for (int round_trip = 0; round_trip < 60; ++round_trip) {
    std::vector<GroupMotor> group;
    GroupMotor master{.name = "master"};
    if (chance(0.7)) master.feedback = Feedback::kOwn;
    group.push_back(master);
    const int followers = std::uniform_int_distribution{0, 2}(rng);
    for (int f = 0; f < followers; ++f) {
      GroupMotor follower{.name = (chance(0.5) ? "a_follower" : "z_follower") +
                                  std::to_string(f),
                          .follower = true};
      const int feedback = std::uniform_int_distribution{0, 2}(rng);
      follower.feedback = feedback == 0   ? Feedback::kRotor
                          : feedback == 1 ? Feedback::kOwn
                          : master.feedback == Feedback::kOwn
                              ? Feedback::kMasters
                              : Feedback::kOwn;
      group.push_back(follower);
    }
    std::string toml =
        "[robot]\nperiod_us = 5000\ncommand_timeout_us = 50000\n";
    int can_id = 1;
    for (auto& motor : group) {
      toml += "[subsystems.mech.motors." + motor.name +
              "]\ncan_id = " + std::to_string(can_id++) + "\n";
      if (motor.follower) {
        toml += "follow = \"master\"\n";
        if (chance(0.5)) toml += "oppose_master = true\n";
      } else if (chance(0.5)) {
        toml += "inverted = true\n";
      }
      if (motor.feedback == Feedback::kRotor) continue;
      motor.ratio = pick({1.0, 0.5, 2.0, 3.75});
      motor.cancoder = motor.feedback == Feedback::kOwn
                           ? "cc_" + motor.name
                           : group.front().cancoder;
      toml += "feedback = \"RemoteCANcoder\"\nfeedback_sensor = \"" +
              motor.cancoder +
              "\"\nsensor_to_mechanism_ratio = " + number(motor.ratio) + "\n";
      if (motor.feedback != Feedback::kOwn) continue;
      motor.offset_rot =
          chance(0.5) ? 0.0 : std::uniform_real_distribution{-0.5, 0.5}(rng);
      toml += "[subsystems.mech.sensors." + motor.cancoder +
              "]\ntype = \"CANcoder\"\ncan_id = " + std::to_string(can_id++) +
              "\noffset_rot = " + number(motor.offset_rot) + "\n";
      if (chance(0.5)) toml += "inverted = true\n";
    }
    SCOPED_TRACE(toml);

    auto sim = Sim::FromToml(toml);
    const auto config =
        config::ParseRobotConfig(detail::SimAccess::config_path(sim));
    const auto id = [&](Kind kind, const std::string& name) {
      return detail::HardwareAccess::device_id(config, "mech", kind, name);
    };
    SimHardware hw{sim};
    hw.ideal_motors();
    hw.enable();
    sim.step(0ms);

    hardware::Config gateway_config = config.hardware;
    gateway_config.commissioned = true;  // as SimHardware treats it
    hardware::SimBackend backend;
    hardware::Gateway gateway{gateway_config, backend, kBootId};
    std::uint64_t now_us = 1000;
    std::uint64_t sequence = 0;
    gateway.Tick(now_us, true);
    const auto tick = [&] {
      sim.step(std::chrono::microseconds{kPeriodUs});
      now_us += kPeriodUs;
      gateway.Tick(now_us, true);
    };
    tick();

    std::vector<std::uint16_t> gateway_order;
    for (const auto& motor : gateway_config.motors) {
      gateway_order.push_back(motor.id);
    }
    const auto& subsystem_order = config.subsystems.at("mech").motors;
    const auto master_id = id(Kind::kMotor, "master");
    for (int round = 0; round < 6; ++round) {
      SCOPED_TRACE("round " + std::to_string(round));
      // The master's request; each follower applies the master's mode
      // whatever it is sent (hardware::ResolveFollowers).
      hardware::MotorRequest drive{.id = master_id};
      switch (std::uniform_int_distribution{0, 3}(rng)) {
        case 0:
          break;
        case 1:
          drive.mode = Mode::kVelocity;
          drive.demand = std::uniform_real_distribution{-20.0, 20.0}(rng);
          break;
        case 2:
          drive.mode = Mode::kPosition;
          drive.demand = std::uniform_real_distribution{-5.0, 5.0}(rng);
          break;
        default:
          drive.mode = Mode::kMotionMagic;
          drive.demand = std::uniform_real_distribution{-5.0, 5.0}(rng);
          break;
      }
      std::map<std::uint16_t, hardware::MotorRequest> requests;
      for (const auto& motor : group) {
        const auto motor_id = id(Kind::kMotor, motor.name);
        requests[motor_id] =
            motor.follower
                ? hardware::MotorRequest{.id = motor_id, .mode = drive.mode}
                : drive;
      }
      SendRequest(sim, "mech",
                  CommandFor(LatestState(sim), subsystem_order, requests));
      gateway.Accept(CommandFor(gateway.snapshot(), gateway_order, requests),
                     ++sequence, now_us);
      tick();
      tick();

      const bool position =
          drive.mode == Mode::kPosition || drive.mode == Mode::kMotionMagic;
      const bool velocity = drive.mode == Mode::kVelocity;
      if (!position && !velocity) continue;  // neutral motion differs
      const auto sim_state = LatestState(sim);
      hardware::Packet gw_packet{};
      gw_packet.size = static_cast<std::uint32_t>(
          hardware::Encode(gateway.snapshot(), gw_packet.data));
      ASSERT_GT(gw_packet.size, 0u);
      hardware::State gateway_state{};
      ASSERT_TRUE(hardware::Decode(gw_packet.bytes(), gateway_state));
      for (const auto& motor : group) {
        SCOPED_TRACE(motor.name);
        const auto motor_id = id(Kind::kMotor, motor.name);
        ASSERT_EQ(hw.applied_motor("mech", motor.name).mode, drive.mode);
        const auto* sim_motor = MotorOf(sim_state, motor_id);
        const auto* gateway_motor = MotorOf(gateway_state, motor_id);
        ASSERT_NE(sim_motor, nullptr);
        ASSERT_NE(gateway_motor, nullptr);
        ASSERT_TRUE(sim_motor->valid && gateway_motor->valid);
        if (position) {
          EXPECT_NEAR(sim_motor->position_rot, gateway_motor->position_rot,
                      1e-9);
        } else {
          EXPECT_NEAR(sim_motor->velocity_rps, gateway_motor->velocity_rps,
                      1e-9);
        }
        if (motor.follower && motor.feedback != Feedback::kRotor) {
          ++follower_readings_compared;
        }
        if (motor.feedback != Feedback::kOwn) continue;
        const auto sensor_id = id(Kind::kCANcoder, motor.cancoder);
        const auto* sim_sensor = SensorOf(sim_state, sensor_id);
        const auto* gateway_sensor = SensorOf(gateway_state, sensor_id);
        ASSERT_NE(sim_sensor, nullptr);
        ASSERT_NE(gateway_sensor, nullptr);
        if (position) {
          EXPECT_LE(CircularDistance(sim_sensor->position_rot,
                                     gateway_sensor->position_rot),
                    1e-9)
              << "SimHardware " << sim_sensor->position_rot << ", gateway "
              << gateway_sensor->position_rot;
        } else {
          EXPECT_NEAR(sim_sensor->velocity_rps, gateway_sensor->velocity_rps,
                      1e-9);
        }
        ++cancoders_compared;
      }
    }
  }
  EXPECT_GT(follower_readings_compared, 40);
  EXPECT_GT(cancoders_compared, 60);
}

// REQ-DEV-07: unscripted, SimHardware's first State reports every motor and
// CAN sensor where the gateway over SimBackend starts it: a CANcoder at its
// offset_rot (its magnet at 0), a Pigeon2 at its mount yaw offset_rot,
// negated when inverted, and a motor on a remote CANcoder at that reading
// over its sensor_to_mechanism_ratio; with ideal_motors() or without.
TEST(SimHardwareStartDifferential, SensorsStartWhereTheGatewayStartsThem) {
  std::mt19937 rng{20261205};
  const auto chance = [&](double p) {
    return std::bernoulli_distribution{p}(rng);
  };
  const auto number = [](double value) {
    char text[64];
    std::snprintf(text, sizeof text, "%.17g", value);
    return std::string{text};
  };
  const auto offset = [&] {
    return chance(0.2) ? -0.5 : std::uniform_real_distribution{-0.5, 0.5}(rng);
  };
  int offset_cancoders = 0;  // a nonzero offset compared: not idle
  int offset_gyros = 0;
  int offset_readers = 0;
  for (int round_trip = 0; round_trip < 40; ++round_trip) {
    std::string toml =
        "[robot]\nperiod_us = 5000\ncommand_timeout_us = 50000\n";
    int can_id = 1;
    const int motors = std::uniform_int_distribution{0, 3}(rng);
    for (int i = 0; i < motors; ++i) {
      const std::string name = "m" + std::to_string(i);
      toml += "[subsystems.mech.motors." + name +
              "]\ncan_id = " + std::to_string(can_id++) + "\n";
      if (chance(0.3)) continue;  // on its rotor
      toml += "feedback = \"RemoteCANcoder\"\nfeedback_sensor = \"cc_" + name +
              "\"\nsensor_to_mechanism_ratio = " +
              number(chance(0.5) ? 1.0 : 3.75) + "\n";
      toml += "[subsystems.mech.sensors.cc_" + name +
              "]\ntype = \"CANcoder\"\ncan_id = " + std::to_string(can_id++) +
              "\noffset_rot = " + number(offset()) + "\n";
      if (chance(0.5)) toml += "inverted = true\n";
    }
    const int lone_sensors = std::uniform_int_distribution{1, 3}(rng);
    for (int i = 0; i < lone_sensors; ++i) {
      toml += "[subsystems.mech.sensors.s" + std::to_string(i) +
              "]\ntype = \"" + (chance(0.5) ? "CANcoder" : "Pigeon2") +
              "\"\ncan_id = " + std::to_string(can_id++) +
              "\noffset_rot = " + number(offset()) + "\n";
      if (chance(0.5)) toml += "inverted = true\n";
    }
    SCOPED_TRACE(toml);

    auto sim = Sim::FromToml(toml);
    const auto config =
        config::ParseRobotConfig(detail::SimAccess::config_path(sim));
    SimHardware hw{sim};
    if (chance(0.5)) hw.ideal_motors();
    hw.enable();
    sim.step(0ms);
    const auto sim_state = LatestState(sim);

    hardware::Config gateway_config = config.hardware;
    gateway_config.commissioned = true;  // as SimHardware treats it
    hardware::SimBackend backend;
    hardware::Gateway gateway{gateway_config, backend, kBootId};
    gateway.Tick(1000, true);
    const auto gateway_state = gateway.snapshot();

    for (const auto& sensor : gateway_config.sensors) {
      SCOPED_TRACE(sensor.name.str());
      const auto* sim_sample = SensorOf(sim_state, sensor.id);
      const auto* gateway_sample = SensorOf(gateway_state, sensor.id);
      ASSERT_NE(sim_sample, nullptr);
      ASSERT_NE(gateway_sample, nullptr);
      ASSERT_TRUE(sim_sample->valid && gateway_sample->valid);
      EXPECT_LE(CircularDistance(sim_sample->position_rot,
                                 gateway_sample->position_rot),
                1e-12)
          << "SimHardware " << sim_sample->position_rot << ", gateway "
          << gateway_sample->position_rot;
      EXPECT_EQ(sim_sample->velocity_rps, gateway_sample->velocity_rps);
      if (sensor.offset_rot != 0.0) {
        ++(sensor.kind == hardware::SensorKind::kPigeon2 ? offset_gyros
                                                         : offset_cancoders);
      }
    }
    for (const auto& motor : gateway_config.motors) {
      SCOPED_TRACE(motor.name.str());
      const auto* sim_sample = MotorOf(sim_state, motor.id);
      const auto* gateway_sample = MotorOf(gateway_state, motor.id);
      ASSERT_NE(sim_sample, nullptr);
      ASSERT_NE(gateway_sample, nullptr);
      ASSERT_TRUE(sim_sample->valid && gateway_sample->valid);
      EXPECT_NEAR(sim_sample->position_rot, gateway_sample->position_rot,
                  1e-12);
      EXPECT_EQ(sim_sample->velocity_rps, gateway_sample->velocity_rps);
      if (gateway_sample->position_rot != 0.0) ++offset_readers;
    }
  }
  EXPECT_GT(offset_cancoders, 20);
  EXPECT_GT(offset_gyros, 10);
  EXPECT_GT(offset_readers, 10);
}

// REQ-DEV-07: with ideal_motors(), a remote CANcoder's position is the one
// set_cancoder() scripted until the motor it feeds moves, and the motor's
// motion then moves it on from there; its velocity is the motor's times
// sensor_to_mechanism_ratio. set_cancoder() or set_motor() again pins the
// pair where each then is: a set_motor() moves the motor alone.
TEST(SimHardwareRemoteCANcoder, AScriptedReadingIsWhereMotionContinuesFrom) {
  auto sim = Sim::FromToml(R"(
[robot]
period_us = 5000
command_timeout_us = 50000
[subsystems.mech.sensors.angle]
type = "CANcoder"
can_id = 4
[subsystems.mech.motors.arm]
can_id = 5
feedback = "RemoteCANcoder"
feedback_sensor = "angle"
position_frame = "absolute"
sensor_to_mechanism_ratio = 2.0
)");
  const auto config =
      config::ParseRobotConfig(detail::SimAccess::config_path(sim));
  const auto arm =
      detail::HardwareAccess::device_id(config, "mech", Kind::kMotor, "arm");
  const auto angle = detail::HardwareAccess::device_id(
      config, "mech", Kind::kCANcoder, "angle");
  SimHardware hw{sim};
  hw.ideal_motors();
  hw.enable();
  hw.set_motor("mech", "arm", 1.0, 0);
  hw.set_cancoder("mech", "angle", 0.3, 0.7);
  sim.step(5ms);
  const auto cancoder = [&] { return *SensorOf(LatestState(sim), angle); };
  const auto arm_position = [&] {
    return MotorOf(LatestState(sim), arm)->position_rot;
  };
  // Held as scripted while the motor is at rest, at the motor's velocity.
  EXPECT_DOUBLE_EQ(cancoder().position_rot, 0.3);
  EXPECT_DOUBLE_EQ(cancoder().velocity_rps, 0.0);

  const auto send = [&](Mode mode, double demand) {
    SendRequest(
        sim, "mech",
        CommandFor(LatestState(sim), config.subsystems.at("mech").motors,
                   {{arm, {.id = arm, .mode = mode, .demand = demand}}}));
    sim.step(5ms);
  };
  // 0.1 mechanism rotations on: 0.2 CANcoder rotations, to 0.5, which the
  // CANcoder's window reads as -0.5.
  send(Mode::kPosition, 1.1);
  EXPECT_DOUBLE_EQ(arm_position(), 1.1);
  EXPECT_LE(CircularDistance(cancoder().position_rot, 0.5), 1e-12);
  EXPECT_GE(cancoder().position_rot, -0.5);
  EXPECT_LT(cancoder().position_rot, 0.5);
  send(Mode::kVelocity, 4.0);
  EXPECT_DOUBLE_EQ(cancoder().velocity_rps, 8.0);

  // Scripting the CANcoder pins it; motion goes on from the motor's place.
  hw.set_cancoder("mech", "angle", 0.0, 0.0);
  const double motor_rot = arm_position();
  send(Mode::kPosition, motor_rot + 0.05);
  EXPECT_NEAR(cancoder().position_rot, 0.1, 1e-12);
  // Scripting the motor moves the motor alone.
  hw.set_motor("mech", "arm", -3.0, 0);
  send(Mode::kNeutral, 0);
  EXPECT_DOUBLE_EQ(arm_position(), -3.0);
  EXPECT_NEAR(cancoder().position_rot, 0.1, 1e-12);
  send(Mode::kPosition, -3.1);
  EXPECT_NEAR(cancoder().position_rot, -0.1, 1e-12);
}

// REQ-DEV-07: SimHardware shows a request's effect one State earlier than
// the gateway does. Counted in States after the State the request observed:
// SimHardware applies a request published before its tick in that tick's
// State (Publish collects, then moves the ideal motors, then builds the
// State), so the first State after the observed one shows it; the gateway
// drains it at its next tick only after reading the backend (Endpoint::Tick:
// Gateway::Tick, then Gateway::Accept), so the State of that tick does not
// show it and the one after does. Through the bridge a node sees the
// gateway's later still, by its own phase against the gateway's ticks.
TEST(SimHardwareLatency, ARequestShowsOneStateEarlierThanThroughTheGateway) {
  constexpr std::string_view kToml = R"(
[robot]
period_us = 5000
command_timeout_us = 50000
[subsystems.mech.motors.motor]
can_id = 1
)";
  auto sim = Sim::FromToml(kToml);
  const auto config =
      config::ParseRobotConfig(detail::SimAccess::config_path(sim));
  const auto motor =
      detail::HardwareAccess::device_id(config, "mech", Kind::kMotor, "motor");
  const std::map<std::uint16_t, hardware::MotorRequest> requests{
      {motor, {.id = motor, .mode = Mode::kVelocity, .demand = 10.0}}};
  const std::vector<std::uint16_t> order{motor};
  constexpr int kStates = 4;

  // SimHardware: the request goes out between two ticks.
  SimHardware hw{sim};
  hw.ideal_motors();
  hw.enable();
  sim.step(10ms);
  SendRequest(sim, "mech", CommandFor(LatestState(sim), order, requests));
  int sim_first = 0;
  for (int k = 1; k <= kStates && sim_first == 0; ++k) {
    sim.step(5ms);
    if (MotorOf(LatestState(sim), motor)->velocity_rps == 10.0) sim_first = k;
  }

  // The gateway, ticked in the order Endpoint::Tick runs it: the command,
  // received between two ticks, is drained after the next tick's read.
  hardware::Config gateway_config = config.hardware;
  gateway_config.commissioned = true;
  hardware::SimBackend backend;
  hardware::Gateway gateway{gateway_config, backend, kBootId};
  std::uint64_t now_us = 1000;
  gateway.Tick(now_us, true);
  gateway.Tick(now_us += kPeriodUs, true);
  const hardware::Command command =
      CommandFor(gateway.snapshot(), order, requests);
  int gateway_first = 0;
  for (int k = 1; k <= kStates && gateway_first == 0; ++k) {
    gateway.Tick(now_us += kPeriodUs, true);
    if (k == 1) {
      ASSERT_TRUE(gateway.Accept(command, 1, now_us));
    }
    if (MotorOf(gateway.snapshot(), motor)->velocity_rps == 10.0) {
      gateway_first = k;
    }
  }

  EXPECT_EQ(sim_first, 1);
  EXPECT_EQ(gateway_first, 2);
}

// REQ-DEV-63: over a backend of the caller's, SimHardware drives that backend
// with the gateway's own latency, and refuses the calls that would script it.
TEST(SimHardwarePhysicsBackend, DrivesTheBackendWithTheGatewaysLatency) {
  constexpr std::string_view kToml = R"(
[robot]
period_us = 5000
command_timeout_us = 50000
[subsystems.mech.motors.motor]
can_id = 1
)";
  auto sim = Sim::FromToml(kToml);
  const auto motor = detail::HardwareAccess::device_id(
      detail::SimAccess::config(sim), "mech", Kind::kMotor, "motor");
  const std::map<std::uint16_t, hardware::MotorRequest> requests{
      {motor, {.id = motor, .mode = Mode::kVelocity, .demand = 10.0}}};
  hardware::SimBackend backend;
  SimHardware hw{sim, backend};
  hw.enable();
  sim.step(10ms);
  SendRequest(sim, "mech",
              CommandFor(LatestState(sim), std::vector{motor}, requests));
  sim.step(5ms);
  EXPECT_EQ(MotorOf(LatestState(sim), motor)->velocity_rps, 0.0);
  sim.step(5ms);
  EXPECT_EQ(MotorOf(LatestState(sim), motor)->velocity_rps, 10.0);

  EXPECT_THROW(hw.ideal_motors(), std::logic_error);
  EXPECT_THROW(hw.set_motor("mech", "motor", 0.0, 0.0), std::logic_error);
  EXPECT_THROW(hw.applied_motor("mech", "motor"), std::logic_error);
  EXPECT_THROW(hw.reboot(), std::logic_error);
}

// REQ-DEV-63: over a physics backend, applied_*() throws std::logic_error
// whether disabled or enabled (without submitting commands to Gateway::Accept),
// and read-only getters return the latest admitted request without breaking
// the 1-tick collect_after latency invariant.
TEST(SimHardwarePhysicsBackend,
     AppliedOutputsThrowDisabledAndEnabledWithoutMutatingGateway) {
  constexpr std::string_view kToml = R"(
[robot]
period_us = 5000
command_timeout_us = 50000
[subsystems.mech.motors.motor]
can_id = 1
[subsystems.mech.digital_outputs.led]
dio = 0
[subsystems.mech.pwm_outputs.servo]
channel = 1
[subsystems.mech.leds.lights]
type = "CANdle"
can_id = 2
)";
  auto sim = Sim::FromToml(kToml);
  const auto& cfg = detail::SimAccess::config(sim);
  const auto motor =
      detail::HardwareAccess::device_id(cfg, "mech", Kind::kMotor, "motor");
  const auto led_do = detail::HardwareAccess::device_id(
      cfg, "mech", Kind::kDigitalOutput, "led");
  const auto servo =
      detail::HardwareAccess::device_id(cfg, "mech", Kind::kPwm, "servo");
  const auto lights =
      detail::HardwareAccess::device_id(cfg, "mech", Kind::kCANdle, "lights");

  hardware::SimBackend backend;
  SimHardware hw{sim, backend};
  sim.step(10ms);  // disabled

  EXPECT_THROW(hw.applied_motor("mech", "motor"), std::logic_error);
  EXPECT_THROW(hw.applied_digital_output("mech", "led"), std::logic_error);
  EXPECT_THROW(hw.applied_pwm("mech", "servo"), std::logic_error);
  EXPECT_THROW(hw.applied_led("mech", "lights"), std::logic_error);

  hw.enable();
  sim.step(10ms);

  const hardware::State state = LatestState(sim);
  hardware::Command cmd{};
  cmd.config_id = state.config_id;
  cmd.boot_id = state.boot_id;
  cmd.epoch = state.epoch;
  cmd.observed_time_us = state.sample_time_us;
  cmd.count = 1;
  cmd.motors[0] = {.id = motor, .mode = Mode::kVelocity, .demand = 10.0};
  cmd.digital_output_count = 1;
  cmd.digital_outputs[0] = {.id = led_do, .value = true};
  cmd.pwm_output_count = 1;
  cmd.pwm_outputs[0] = {
      .id = servo, .mode = hardware::PwmMode::kPulse, .output = 0.5};
  cmd.led_count = 1;
  cmd.leds[0] = {.id = lights,
                 .mode = hardware::LedMode::kSolid,
                 .r = 10,
                 .g = 20,
                 .b = 30};
  SendRequest(sim, "mech", cmd);

  // Mid-tick calls must throw for applied_*() and read the pending request for
  // raw getters without prematurely calling Gateway::Accept().
  EXPECT_THROW(hw.applied_motor("mech", "motor"), std::logic_error);
  EXPECT_THROW(hw.applied_digital_output("mech", "led"), std::logic_error);
  EXPECT_THROW(hw.applied_pwm("mech", "servo"), std::logic_error);
  EXPECT_THROW(hw.applied_led("mech", "lights"), std::logic_error);

  EXPECT_EQ(hw.motor_request("mech", "motor").mode, Mode::kVelocity);
  EXPECT_DOUBLE_EQ(hw.motor_request("mech", "motor").demand, 10.0);
  EXPECT_TRUE(hw.digital_output("mech", "led"));
  EXPECT_EQ(hw.pwm("mech", "servo"), 0.5);
  EXPECT_EQ(hw.led("mech", "lights").r, 10);

  // 1-tick collect_after latency invariant must still hold.
  sim.step(5ms);
  EXPECT_EQ(MotorOf(LatestState(sim), motor)->velocity_rps, 0.0);
  sim.step(5ms);
  EXPECT_EQ(MotorOf(LatestState(sim), motor)->velocity_rps, 10.0);
}

// REQ-DEV-07: unscripted motors in SimHardware report temperature_c == 0 and
// supply_current_a == 0 both at rest and under applied voltage, whereas
// hardware::SimBackend reports placeholder ambient 25 °C and
// |voltage| / 12 * supply_limit_a (testing.h, sim_backend.h). Both agree on
// the applied voltage itself.
TEST(SimHardwareDifferences, UnscriptedMotorDefaultsDifferFromSimBackend) {
  constexpr std::string_view kToml = R"(
[robot]
period_us = 5000
command_timeout_us = 50000
[subsystems.mech.motors.motor]
can_id = 1
supply_limit_a = 40.0
max_voltage = 12.0
)";
  auto sim = Sim::FromToml(kToml);
  const auto config =
      config::ParseRobotConfig(detail::SimAccess::config_path(sim));
  const auto motor =
      detail::HardwareAccess::device_id(config, "mech", Kind::kMotor, "motor");
  const std::vector<std::uint16_t> order{motor};

  SimHardware hw{sim};
  hw.ideal_motors();
  hw.enable();
  sim.step(5ms);

  hardware::Config gateway_config = config.hardware;
  gateway_config.commissioned = true;
  hardware::SimBackend backend;
  hardware::Gateway gateway{gateway_config, backend, kBootId};
  std::uint64_t now_us = 1000;
  gateway.Tick(now_us, true);

  // At rest (neutral): SimHardware reports 0 °C / 0 A; SimBackend 25 °C / 0 A.
  {
    const auto sim_state = LatestState(sim);
    const auto gw_state = gateway.snapshot();
    const auto* sim_m = MotorOf(sim_state, motor);
    const auto* gw_m = MotorOf(gw_state, motor);
    ASSERT_NE(sim_m, nullptr);
    ASSERT_NE(gw_m, nullptr);
    EXPECT_DOUBLE_EQ(sim_m->voltage, 0.0);
    EXPECT_DOUBLE_EQ(gw_m->voltage, 0.0);
    EXPECT_DOUBLE_EQ(sim_m->temperature_c, 0.0);
    EXPECT_DOUBLE_EQ(sim_m->supply_current_a, 0.0);
    EXPECT_DOUBLE_EQ(gw_m->temperature_c, 25.0);
    EXPECT_DOUBLE_EQ(gw_m->supply_current_a, 0.0);
  }

  // Under a 6.0 V demand (with supply_limit_a = 40.0 A): both report 6.0 V,
  // SimHardware keeps 0 °C / 0 A, and SimBackend reports 25 °C / 20.0 A.
  const std::map<std::uint16_t, hardware::MotorRequest> drive_6v{
      {motor, {.id = motor, .mode = Mode::kVoltage, .demand = 6.0}}};
  SendRequest(sim, "mech", CommandFor(LatestState(sim), order, drive_6v));
  sim.step(5ms);
  ASSERT_TRUE(gateway.Accept(CommandFor(gateway.snapshot(), order, drive_6v), 1,
                             now_us));
  gateway.Tick(now_us + kPeriodUs, true);

  const auto sim_state = LatestState(sim);
  const auto gw_state = gateway.snapshot();
  const auto* sim_m = MotorOf(sim_state, motor);
  const auto* gw_m = MotorOf(gw_state, motor);
  ASSERT_NE(sim_m, nullptr);
  ASSERT_NE(gw_m, nullptr);
  EXPECT_DOUBLE_EQ(sim_m->voltage, 6.0);
  EXPECT_DOUBLE_EQ(gw_m->voltage, 6.0);
  EXPECT_DOUBLE_EQ(sim_m->temperature_c, 0.0);
  EXPECT_DOUBLE_EQ(sim_m->supply_current_a, 0.0);
  EXPECT_DOUBLE_EQ(gw_m->temperature_c, 25.0);
  EXPECT_DOUBLE_EQ(gw_m->supply_current_a, 6.0 / 12.0 * 40.0);
}

// REQ-DEV-07: SimHardware::reboot() starts a new boot (new boot_id, epoch 1,
// sequence restarted, outputs neutral) while keeping scripted and ideal
// motor/sensor feedback without re-running Configure, whereas a rebooted
// hardware::Gateway + hardware::SimBackend runs Configure and restarts every
// motor and CANcoder at SimMotorStartRot / SimSensorStartRot (testing.h).
TEST(SimHardwareDifferences,
     RebootPreservesFeedbackUnlikeFreshGatewayConfigure) {
  constexpr std::string_view kToml = R"(
[robot]
period_us = 5000
command_timeout_us = 50000
[subsystems.mech.sensors.angle]
type = "CANcoder"
can_id = 2
offset_rot = 0.25
[subsystems.mech.motors.arm]
can_id = 1
feedback = "RemoteCANcoder"
feedback_sensor = "angle"
sensor_to_mechanism_ratio = 2.0
[subsystems.mech.motors.wheel]
can_id = 3
)";
  auto sim = Sim::FromToml(kToml);
  const auto config =
      config::ParseRobotConfig(detail::SimAccess::config_path(sim));
  const auto arm =
      detail::HardwareAccess::device_id(config, "mech", Kind::kMotor, "arm");
  const auto wheel =
      detail::HardwareAccess::device_id(config, "mech", Kind::kMotor, "wheel");
  const auto angle = detail::HardwareAccess::device_id(
      config, "mech", Kind::kCANcoder, "angle");
  const auto& subsystem_order = config.subsystems.at("mech").motors;
  std::vector<std::uint16_t> gateway_order;
  for (const auto& m : config.hardware.motors) gateway_order.push_back(m.id);

  SimHardware hw{sim};
  hw.ideal_motors();
  hw.enable();
  sim.step(5ms);

  hardware::Config gateway_config = config.hardware;
  gateway_config.commissioned = true;
  hardware::SimBackend backend;
  hardware::Gateway gateway{gateway_config, backend, kBootId};
  std::uint64_t now_us = 1000;
  gateway.Tick(now_us, true);

  // Move both motors away from their Configure start positions (wheel: 0 ->
  // 3.5 rot; arm: 0.125 -> 1.25 rot, which puts angle at 2.5 -> -0.5 rot).
  const std::map<std::uint16_t, hardware::MotorRequest> move{
      {arm, {.id = arm, .mode = Mode::kPosition, .demand = 1.25}},
      {wheel, {.id = wheel, .mode = Mode::kPosition, .demand = 3.5}},
  };
  SendRequest(sim, "mech", CommandFor(LatestState(sim), subsystem_order, move));
  sim.step(5ms);
  ASSERT_TRUE(gateway.Accept(
      CommandFor(gateway.snapshot(), gateway_order, move), 1, now_us));
  gateway.Tick(now_us += kPeriodUs, true);

  const auto pre_sim = LatestState(sim);
  const auto pre_gw = gateway.snapshot();
  ASSERT_DOUBLE_EQ(MotorOf(pre_sim, wheel)->position_rot, 3.5);
  ASSERT_DOUBLE_EQ(MotorOf(pre_gw, wheel)->position_rot, 3.5);
  ASSERT_DOUBLE_EQ(MotorOf(pre_sim, arm)->position_rot, 1.25);
  ASSERT_DOUBLE_EQ(MotorOf(pre_gw, arm)->position_rot, 1.25);

  // Reboot both sides: SimHardware calls reboot(); the gateway starts a new
  // boot over a fresh SimBackend (running Configure).
  hw.reboot();
  sim.step(5ms);
  const auto post_sim = LatestState(sim);

  hardware::SimBackend rebooted_backend;
  hardware::Gateway rebooted_gateway{gateway_config, rebooted_backend,
                                     kBootId + 1};
  rebooted_gateway.Tick(now_us + kPeriodUs, true);
  const auto post_gw = rebooted_gateway.snapshot();

  // Both boots start a fresh boot_id, restarted sequence, and neutral outputs
  // (the fresh Gateway's first enabled tick also advances epoch 1 -> 2).
  EXPECT_NE(post_sim.boot_id, pre_sim.boot_id);
  EXPECT_NE(post_gw.boot_id, pre_gw.boot_id);
  EXPECT_EQ(post_sim.epoch, 1u);
  EXPECT_EQ(post_gw.epoch, 2u);
  EXPECT_EQ(post_sim.sequence, 1u);
  EXPECT_EQ(post_gw.sequence, 1u);
  EXPECT_EQ(hw.applied_motor("mech", "wheel").mode, Mode::kNeutral);
  EXPECT_EQ(hw.applied_motor("mech", "arm").mode, Mode::kNeutral);

  // Kept difference: SimHardware preserves the pre-reboot feedback without
  // Configure, whereas the rebooted Gateway + SimBackend re-runs Configure and
  // resets every device to SimMotorStartRot / SimSensorStartRot.
  EXPECT_DOUBLE_EQ(MotorOf(post_sim, wheel)->position_rot, 3.5);
  EXPECT_DOUBLE_EQ(MotorOf(post_sim, arm)->position_rot, 1.25);
  EXPECT_LE(CircularDistance(SensorOf(post_sim, angle)->position_rot, -0.5),
            1e-12);

  EXPECT_DOUBLE_EQ(MotorOf(post_gw, wheel)->position_rot, 0.0);
  EXPECT_DOUBLE_EQ(MotorOf(post_gw, arm)->position_rot, 0.25 / 2.0);
  EXPECT_DOUBLE_EQ(SensorOf(post_gw, angle)->position_rot, 0.25);
}

}  // namespace
}  // namespace talos::testing
