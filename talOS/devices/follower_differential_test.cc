// SimHardware against the gateway it stands in for, on followers: for
// generated follower groups (a master with zero to three followers, each
// maybe oppose_master, each motor maybe disconnected in a round), generated
// per-motor requests in every control mode, and rounds that are disabled or
// in which no request comes (so the command expires), testing::SimHardware
// with ideal_motors() and a real hardware::Gateway over the ideal
// hardware::SimBackend, given the same command observing the same State,
// apply the same motor requests and publish the same motor validity, the
// same applied voltage for every motor, and the same motion for every motor
// that drives. Its motors read their rotors; remote-CANcoder followers are
// simhardware_differential_test.cc's.
//
// Limit: both sides call the helpers below, so a bug inside one is the same
// on both sides and invisible here (a follower keeping its own request
// inside ResolveFollowers passes this test). Each is judged on its own
// against hand-written values by the test named:
// - hardware::ResolveFollowers:
//   SimHardwareFollowers.AFollowerAppliesItsMastersModeNotItsOwn
//   (testing_test.cc);
// - hardware::FollowMasterSample: that test and
//   FollowerFeedback.SimBackendReportsWhatTheRobotReports (its rotor rows,
//   talOS/hardware/follower_feedback_test.cc);
// - hardware::IdealAppliedVoltage:
//   SimHardwareVoltage.AVoltageDemandReadsBackAsAppliedVoltage;
// - hardware::MaskFollowersAndDriveCutoffs and MotorMayDrive:
//   GateTest.MotorMayDriveChecksMasterRemoteCANcoderForRotorFollower
//   (gate_test.cc) and
//   Gateway.NeutralizedMasterAlsoNeutralizesFollowerRegardlessOfOrder
//   (gateway_test.cc);
// - hardware::MarkInvalid: Gateway.InvalidSamplesCarryZeroMeasurements;
// - hardware::AnyFeedbackValid: Gateway.EveryDeviceAtTheTimeoutIsTotalLoss
//   and Gateway.EverySampleMaskedIsTotalLoss;
// - hardware::FeedbackFresh: GateTest.FeedbackFreshBoundary;
// - hardware::ReplaceNonFinite:
//   Messages.EncodeStateSanitizesEveryNonFiniteFieldAndPreservesFiniteBytes.
//
// Intended differences, not compared:
// - supply current: SimBackend derives a placeholder from the applied
//   voltage, SimHardware reports what set_motor() gave it;
// - a neutral motor's motion: SimHardware decays its velocity (brake or
//   coast), SimBackend stops it at once, so the positions of motors that were
//   neutral in an earlier round differ too; positions are compared only under
//   a position demand, velocities only under a velocity demand;
// - range checks: the gateway neutralizes a demand beyond the motor's limits
//   and SimHardware does not (testing.h), so the demands generated here are
//   within every limit;
// - timing: SimHardware applies a request in the State of the tick that
//   collects it, the gateway in the State after the tick that accepts it
//   (SimHardwareLatency in simhardware_differential_test.cc pins the
//   difference); the gateway here accepts each command one tick before the
//   tick it compares, so both have moved the motors by one period.

#include <gtest/gtest.h>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <map>
#include <random>
#include <set>
#include <span>
#include <string>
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

constexpr std::uint64_t kBootId = 0xF0110;
constexpr std::uint64_t kPeriodUs = 5000;

// SimBackend with disconnected motors: their samples read invalid, as a
// device whose frames stopped, and the last Apply is recorded (empty after a
// Neutral()).
class DisconnectingBackend final : public hardware::Backend {
 public:
  std::set<std::uint16_t> disconnected;

  bool Configure(const hardware::Config& config) override {
    applied_.clear();
    return sim_.Configure(config);
  }
  bool Read(hardware::State& state) override {
    sim_.Read(state);
    for (std::size_t i = 0; i < state.motor_count; ++i) {
      if (disconnected.contains(state.motors[i].id)) {
        hardware::MarkInvalid(state.motors[i]);
      }
    }
    return hardware::AnyFeedbackValid(state);
  }
  bool Apply(std::span<const hardware::MotorRequest> requests) override {
    applied_.clear();
    for (const auto& request : requests) applied_[request.id] = request;
    return sim_.Apply(requests);
  }
  std::span<const std::uint16_t> ApplyFailedDevices() const override {
    return sim_.ApplyFailedDevices();
  }
  void Neutral() override {
    applied_.clear();
    sim_.Neutral();
  }
  bool PositionsArePhysical() const override {
    return sim_.PositionsArePhysical();
  }
  // What the gateway last applied to motor `id`, neutral when nothing is.
  hardware::MotorRequest applied(std::uint16_t id) const {
    const auto it = applied_.find(id);
    return it != applied_.end() ? it->second : hardware::MotorRequest{.id = id};
  }

 private:
  hardware::SimBackend sim_;
  std::map<std::uint16_t, hardware::MotorRequest> applied_;
};

hardware::State LatestState(const Sim& sim) {
  const auto packet = sim.latest<hardware::Packet>(hardware::kStateTopic);
  hardware::State state{};
  EXPECT_TRUE(packet && hardware::Decode(packet->bytes(), state));
  return state;
}

const hardware::MotorSample* SampleOf(const hardware::State& state,
                                      std::uint16_t id) {
  for (std::size_t i = 0; i < state.motor_count; ++i) {
    if (state.motors[i].id == id) return &state.motors[i];
  }
  return nullptr;
}

struct Motor {
  std::string name;
  bool follower = false;
  bool oppose = false;
};

// REQ-DEV-07, REQ-SAFE-22: SimHardware's applied requests, applied voltage
// and follower motion equal the gateway's over SimBackend.
TEST(SimHardwareFollowerDifferential, MatchesTheGatewayOverSimBackend) {
  std::mt19937 rng{20261202};
  const auto chance = [&](double p) {
    return std::bernoulli_distribution{p}(rng);
  };
  int driven_voltages = 0;  // nonzero voltages compared: the test is not idle
  for (int round_trip = 0; round_trip < 40; ++round_trip) {
    // A master and zero to three followers; a follower may sort before its
    // master in the manifest.
    std::vector<Motor> group{{"master"}};
    const int followers = std::uniform_int_distribution{0, 3}(rng);
    for (int f = 0; f < followers; ++f) {
      group.push_back(
          {(chance(0.5) ? "a_follower" : "z_follower") + std::to_string(f),
           true, chance(0.5)});
    }
    std::string toml =
        "[robot]\nperiod_us = 5000\ncommand_timeout_us = 50000\n";
    for (std::size_t i = 0; i < group.size(); ++i) {
      toml += "[subsystems.mech.motors." + group[i].name +
              "]\ncan_id = " + std::to_string(i + 1) + "\n";
      if (group[i].follower) toml += "follow = \"master\"\n";
      // Torque-current mode drives a motor no follower follows (config).
      if (followers == 0) toml += "foc = true\nmax_torque_current_a = 40\n";
      if (group[i].oppose) toml += "oppose_master = true\n";
    }
    SCOPED_TRACE(toml);

    auto sim = Sim::FromToml(toml);
    const auto config =
        config::ParseRobotConfig(detail::SimAccess::config_path(sim));
    const auto id = [&](const Motor& motor) {
      return detail::HardwareAccess::device_id(config, "mech", Kind::kMotor,
                                               motor.name);
    };
    SimHardware hw{sim};
    hw.ideal_motors();
    hw.enable();
    sim.step(0ms);

    hardware::Config gateway_config = config.hardware;
    gateway_config.commissioned = true;  // as SimHardware treats it
    DisconnectingBackend backend;
    hardware::Gateway gateway{gateway_config, backend, kBootId};
    std::uint64_t now_us = 1000;
    std::uint64_t sequence = 0;
    gateway.Tick(now_us, true);

    for (int round = 0; round < 4; ++round) {
      SCOPED_TRACE("round " + std::to_string(round));
      // The robot may be disabled for the round, or its request may never
      // come, so the last one expires on both sides.
      const bool enabled = !chance(0.15);
      const bool silent = chance(0.15);
      SCOPED_TRACE(std::string{enabled ? "enabled" : "disabled"} +
                   (silent ? ", silent" : ""));
      hw.enable(enabled);
      const auto tick = [&] {
        sim.step(std::chrono::microseconds{kPeriodUs});
        now_us += kPeriodUs;
        gateway.Tick(now_us, enabled);
      };
      // Connections change, and a tick of each observes them.
      backend.disconnected.clear();
      for (const auto& motor : group) {
        const bool connected = !chance(0.2);
        hw.set_connected("mech", motor.name, connected);
        if (!connected) backend.disconnected.insert(id(motor));
      }
      tick();

      // One request per motor, each built from its own side's latest State.
      std::map<std::uint16_t, hardware::MotorRequest> requests;
      for (const auto& motor : group) {
        hardware::MotorRequest request{.id = id(motor)};
        switch (std::uniform_int_distribution{0, followers == 0 ? 6 : 5}(rng)) {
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
          case 4:
            request.mode = Mode::kVoltage;
            request.demand = std::uniform_real_distribution{-12.0, 12.0}(rng);
            break;
          case 5:
            request.mode = Mode::kDutyCycle;
            request.demand = std::uniform_real_distribution{-1.0, 1.0}(rng);
            break;
          default:
            request.mode = Mode::kTorqueCurrent;
            request.demand = std::uniform_real_distribution{-40.0, 40.0}(rng);
            break;
        }
        requests[request.id] = request;
      }
      const auto command_for = [&](const hardware::State& state,
                                   std::span<const std::uint16_t> order) {
        hardware::Command command{};
        command.config_id = state.config_id;
        command.boot_id = state.boot_id;
        command.epoch = state.epoch;
        command.observed_time_us = state.sample_time_us;
        for (const auto motor_id : order) {
          command.motors[command.count++] = requests.at(motor_id);
        }
        return command;
      };
      std::vector<std::uint16_t> gateway_order;
      for (const auto& motor : gateway_config.motors) {
        gateway_order.push_back(motor.id);
      }
      const auto& subsystem_order = config.subsystems.at("mech").motors;
      if (silent) {
        // Past command_timeout_us with no request: the bridge's owner
        // timeout and the gateway's command expiry both neutralize.
        for (std::uint64_t t = 0; t <= 50000 / kPeriodUs; ++t) tick();
      } else {
        hardware::Packet packet{};
        packet.size = static_cast<std::uint32_t>(hardware::Encode(
            command_for(LatestState(sim), subsystem_order), packet.data));
        ASSERT_GT(packet.size, 0u);
        sim.publish(hardware::RequestTopic("mech"), packet);
        gateway.Accept(command_for(gateway.snapshot(), gateway_order),
                       ++sequence, now_us);
        tick();  // the tick that applies it
      }

      const auto sim_state = LatestState(sim);
      hardware::Packet gw_packet{};
      gw_packet.size = static_cast<std::uint32_t>(
          hardware::Encode(gateway.snapshot(), gw_packet.data));
      ASSERT_GT(gw_packet.size, 0u);
      hardware::State gateway_state{};
      ASSERT_TRUE(hardware::Decode(gw_packet.bytes(), gateway_state));
      for (const auto& motor : group) {
        SCOPED_TRACE(motor.name);
        const auto applied = hw.applied_motor("mech", motor.name);
        EXPECT_EQ(applied, backend.applied(id(motor)));
        const auto* sim_sample = SampleOf(sim_state, id(motor));
        const auto* gateway_sample = SampleOf(gateway_state, id(motor));
        ASSERT_NE(sim_sample, nullptr);
        ASSERT_NE(gateway_sample, nullptr);
        EXPECT_EQ(sim_sample->valid, gateway_sample->valid);
        EXPECT_DOUBLE_EQ(sim_sample->voltage, gateway_sample->voltage);
        if (gateway_sample->voltage != 0) ++driven_voltages;
        if (!sim_sample->valid || !gateway_sample->valid) continue;
        if (applied.mode == Mode::kVelocity) {
          EXPECT_DOUBLE_EQ(sim_sample->velocity_rps,
                           gateway_sample->velocity_rps);
        } else if (applied.mode == Mode::kPosition ||
                   applied.mode == Mode::kMotionMagic) {
          EXPECT_DOUBLE_EQ(sim_sample->position_rot,
                           gateway_sample->position_rot);
        }
      }
    }
  }
  EXPECT_GT(driven_voltages, 0);
}

}  // namespace
}  // namespace talos::testing
