// REQ-DEV-63: RunSteppedSim CLI safety (null/empty argv, --seed overflow and
// [simulation.noise].seed propagation, --speed validation/clamping) and
// same-tick FmsStamp delivery on /hw/state/driver_station with trailing NUL.

#include "talOS/simulation/mujoco/stepped_sim.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

#include "talOS/devices/devices.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/hardware/messages.h"
#include "talOS/hardware/packet.h"
#include "talOS/node/node.h"
#include "talOS/process/test_support.h"
#include "talOS/simulation/mujoco/game.h"
#include "talOS/simulation/mujoco/world_rules.h"

namespace talos::simulation::mujoco {
namespace {

constexpr std::string_view kArmXml = R"(<mujoco model="probe_arm">
  <worldbody>
    <body name="base" pos="0 0 0.5">
      <inertial pos="0 0 0" mass="5" diaginertia="0.1 0.1 0.1"/>
      <body name="link">
        <joint name="arm_jnt" type="hinge" axis="0 1 0"/>
        <inertial pos="0.2 0 0" mass="1" diaginertia="0.02 0.02 0.02"/>
      </body>
    </body>
  </worldbody>
  <actuator>
    <motor name="arm" joint="arm_jnt"/>
  </actuator>
</mujoco>)";

std::string WriteTempRobot(const std::filesystem::path& dir,
                           std::string_view toml) {
  std::ofstream xml(dir / "robot.xml");
  xml << kArmXml;
  const std::filesystem::path cfg_path = dir / "robot.toml";
  std::ofstream cfg(cfg_path);
  cfg << toml;
  return cfg_path.string();
}

int RunWithArgs(const std::vector<std::string>& args,
                const SteppedSimProgram& program) {
  std::vector<char*> argv;
  argv.reserve(args.size() + 1);
  for (const std::string& arg : args) {
    argv.push_back(const_cast<char*>(arg.c_str()));
  }
  argv.push_back(nullptr);
  return RunSteppedSim(static_cast<int>(args.size()), argv.data(), program);
}

// Fake GameRules that stamps a tick-indexed match_time_s and a full 32-byte
// non-NUL-terminated game_specific_message so the test can verify both
// same-tick delivery (no 1-tick lag) and the trailing '\0' clamp.
class StampRules final : public GameRules {
 public:
  void Attach(const mjModel_&, mjData_&) override {}
  bool ObserveMatch(const MatchInput& input) override {
    observed_us_ = input.schedule_us;
    return true;
  }
  bool AfterStep(mjModel_&, mjData_&, uint64_t, const MatchInput&) override {
    return true;
  }
  std::string_view failure() const override { return {}; }
  void Report(::sim::MatchState&) const override {}
  FmsReport Fms() const override {
    FmsReport report{};
    constexpr float kStartTimeS = 100.0F;
    constexpr double kUsPerS = 1e6;
    report.match_time_s =
        kStartTimeS -
        static_cast<float>(static_cast<double>(observed_us_) / kUsPerS);
    report.game_specific_message.fill('R');
    return report;
  }

 private:
  uint64_t observed_us_{0};
};

// REQ-DEV-63: null/empty argv and null argv entries fail closed without UB.
TEST(SteppedSim, NullAndEmptyArgvFailClosed) {
  SteppedSimProgram program{};
  EXPECT_EQ(RunSteppedSim(0, nullptr, program), 1);
  char* null_argv0[] = {nullptr};
  EXPECT_EQ(RunSteppedSim(1, null_argv0, program), 1);
  char prog_name[] = "stepped_sim";
  char* null_entry[] = {prog_name, nullptr};
  EXPECT_EQ(RunSteppedSim(2, null_entry, program), 1);
}

// REQ-DEV-63: --seed updates [simulation.noise].seed and program.seeds, and
// rejects out-of-range or overflowing int64 seeds cleanly.
TEST(SteppedSim, SeedUpdatesNoiseAndRejectsOverflow) {
  const talos::testing::ScopedTempDir tmp;
  constexpr std::string_view kToml = R"(
[robot]
name = "seed_probe"
period_us = 5000
command_timeout_us = 50000
simulation_only = true

[simulation.mujoco]
robot_model = "robot.xml"
seed = 1

[simulation.noise]
seed = 1
encoder_position_noise_rot = 0.05

[subsystems.probe]
period_us = 5000
local_seed = 7

[subsystems.probe.motors.arm]
type = "TalonFX"
bus = "can_s2"
can_id = 1
)";
  const std::string cfg_path = WriteTempRobot(tmp.path(), kToml);

  struct Capture {
    std::int64_t local_seed = 0;
    std::vector<double> positions;
  };
  auto run_seed = [&](std::string_view seed_str, Capture& out) {
    struct ProbeNode {
      explicit ProbeNode(talos::Node& n)
          : motor{n, "arm"},
            local_seed{n.param<std::int64_t>("local_seed", 0)} {}
      void update() {
        capture->local_seed = local_seed;
        capture->positions.push_back(motor.position());
      }
      talos::Motor motor;
      std::int64_t local_seed = 0;
      Capture* capture = nullptr;
    };
    SteppedSimProgram program{
        .nodes = {{"probe",
                   [&out](talos::testing::Sim& sim) {
                     sim.add<ProbeNode>("probe").capture = &out;
                   }}},
        .seeds = {"probe.local_seed"},
    };
    return RunWithArgs(
        {"stepped_sim", "--config", cfg_path, "--mode-schedule", "disabled:1",
         "--duration-s", "0.05", "--seed", std::string{seed_str}},
        program);
  };

  Capture seed1_a;
  Capture seed1_b;
  Capture seed2;
  ASSERT_EQ(run_seed("1", seed1_a), 0);
  ASSERT_EQ(run_seed("1", seed1_b), 0);
  ASSERT_EQ(run_seed("2", seed2), 0);
  EXPECT_EQ(seed1_a.local_seed, 7 + 1'000'003);
  EXPECT_EQ(seed2.local_seed, 7 + 2 * 1'000'003);
  ASSERT_FALSE(seed1_a.positions.empty());
  EXPECT_EQ(seed1_a.positions, seed1_b.positions);
  EXPECT_NE(seed1_a.positions, seed2.positions);

  // Overflow in --seed * kSeedStride is refused cleanly.
  Capture overflow_a;
  EXPECT_EQ(run_seed("9223372036855", overflow_a), 1);

  // Overflow in base + --seed * kSeedStride is refused cleanly.
  const std::string high_base_cfg = WriteTempRobot(tmp.path(),
                                                   R"(
[robot]
name = "seed_overflow"
period_us = 5000
command_timeout_us = 50000
simulation_only = true

[simulation.mujoco]
robot_model = "robot.xml"
seed = 1

[subsystems.probe]
period_us = 5000
local_seed = 9223372036854775800

[subsystems.probe.motors.arm]
type = "TalonFX"
bus = "can_s2"
can_id = 1
)");
  SteppedSimProgram overflow_program{.seeds = {"probe.local_seed"}};
  EXPECT_EQ(
      RunWithArgs({"stepped_sim", "--config", high_base_cfg, "--mode-schedule",
                   "disabled:1", "--duration-s", "0.01", "--seed", "1"},
                  overflow_program),
      1);
}

// REQ-DEV-63: --speed rejects zero, negative, non-finite, and tiny values that
// would overflow steady_clock::duration, and accepts valid positive speeds.
TEST(SteppedSim, SpeedFlagRejectsTinyAndInvalidValues) {
  const talos::testing::ScopedTempDir tmp;
  const std::string cfg_path = WriteTempRobot(tmp.path(), R"(
[robot]
name = "speed_probe"
period_us = 5000
command_timeout_us = 50000
simulation_only = true

[simulation.mujoco]
robot_model = "robot.xml"
seed = 1

[subsystems.probe]
period_us = 5000

[subsystems.probe.motors.arm]
type = "TalonFX"
bus = "can_s2"
can_id = 1
)");
  SteppedSimProgram program{};
  for (const char* bad : {"0", "-1", "nan", "inf", "1e-300", "1e-9"}) {
    EXPECT_EQ(
        RunWithArgs({"stepped_sim", "--config", cfg_path, "--mode-schedule",
                     "disabled:1", "--duration-s", "0.01", "--speed", bad},
                    program),
        1)
        << "speed=" << bad;
  }
  EXPECT_EQ(
      RunWithArgs({"stepped_sim", "--config", cfg_path, "--mode-schedule",
                   "disabled:1", "--duration-s", "0.01", "--speed", "1000"},
                  program),
      0);
}

// REQ-DEV-63: every /hw/state/driver_station packet carries the current tick's
// FmsStamp (not 1-tick stale, including tick 0) with game_specific_message
// NUL-terminated at the final byte, matching gateway_main.cc.
TEST(SteppedSim, DriverStationCarriesCurrentTickFmsStampWithTrailingNul) {
  const talos::testing::ScopedTempDir tmp;
  const std::string cfg_path = WriteTempRobot(tmp.path(), R"(
[robot]
name = "fms_probe"
period_us = 5000
command_timeout_us = 50000
simulation_only = true

[simulation.mujoco]
robot_model = "robot.xml"
seed = 1

[subsystems.probe]
period_us = 5000

[subsystems.probe.motors.arm]
type = "TalonFX"
bus = "can_s2"
can_id = 1
)");
  struct ObservedDs {
    uint64_t sample_time_us = 0;
    float match_time_s = 0.0F;
    std::array<char, driver_station::kMaxGameMessageLength> game_message{};
  };
  std::vector<ObservedDs> observed;
  struct DsObserver {
    explicit DsObserver(talos::Node& n)
        : sub{n.subscribe<hardware::Packet>(hardware::kDriverStationTopic)} {}
    void update() {
      if (!sub.has_value()) return;
      driver_station::DriverStationData data{};
      if (!driver_station::Decode(sub.value().bytes(), data)) return;
      ObservedDs rec{};
      rec.sample_time_us = data.sample_time_us;
      rec.match_time_s = data.fms.match_time_s;
      std::copy(std::begin(data.fms.game_specific_message),
                std::end(data.fms.game_specific_message),
                rec.game_message.begin());
      records->push_back(rec);
    }
    talos::Subscription<hardware::Packet> sub;
    std::vector<ObservedDs>* records = nullptr;
  };

  SteppedSimProgram program{
      .make_rules = [](const GameOptions&) -> std::unique_ptr<GameRules> {
        return std::make_unique<StampRules>();
      },
      .nodes = {{"probe",
                 [&observed](talos::testing::Sim& sim) {
                   sim.add<DsObserver>("probe").records = &observed;
                 }}},
  };
  ASSERT_EQ(RunWithArgs({"stepped_sim", "--config", cfg_path, "--mode-schedule",
                         "disabled:1", "--duration-s", "0.025"},
                        program),
            0);
  ASSERT_GE(observed.size(), 4u);
  constexpr float kStartTimeS = 100.0F;
  constexpr double kUsPerS = 1e6;
  for (std::size_t i = 0; i < observed.size(); ++i) {
    const float expected_s =
        kStartTimeS -
        static_cast<float>(static_cast<double>(observed[i].sample_time_us) /
                           kUsPerS);
    EXPECT_NEAR(observed[i].match_time_s, expected_s, 1e-5F)
        << "tick " << i << " sample_time_us=" << observed[i].sample_time_us;
    EXPECT_EQ(observed[i].game_message[0], 'R') << "tick " << i;
    EXPECT_EQ(
        observed[i].game_message[driver_station::kMaxGameMessageLength - 2],
        'R')
        << "tick " << i;
    EXPECT_EQ(observed[i].game_message.back(), '\0') << "tick " << i;
  }
}

}  // namespace
}  // namespace talos::simulation::mujoco
