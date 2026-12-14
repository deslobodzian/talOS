#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <initializer_list>
#include <limits>
#include <memory>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>
#include <utility>
#include <vector>

#include "bridge/bridge_status_generated.h"
#include "bridge/topics.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/devices/devices.h"
#include "talOS/devices/devices_test_support.h"
#include "talOS/devices/testing.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/hardware/gateway.h"
#include "talOS/hardware/packet.h"
#include "talOS/node/node_detail.h"
#include "talOS/node/testing.h"
#include "talOS/process/test_support.h"

namespace talos {
namespace {

using namespace std::chrono_literals;
using devices_test_support::kRequestTopic;
using devices_test_support::kRobotToml;
using devices_test_support::LastCommand;
using devices_test_support::Mech;
using devices_test_support::Mode;
using devices_test_support::Packet;
using devices_test_support::PublishDs;
using devices_test_support::PublishState;
using devices_test_support::Sent;
using devices_test_support::Sim;
using devices_test_support::SimHardware;

struct Watcher {
  explicit Watcher(Node& n) : node{n}, sw{n, "switch"} {}
  Node& node;
  DigitalInput sw;
};

struct WatcherTest : public ::testing::Test {
  Sim sim = Sim::FromToml(kRobotToml);
  Watcher& watcher = sim.add<Watcher>("watcher");
  Node& node = sim.node("watcher");
  HardwareLink& link = node.extension<HardwareLink>();
  std::uint64_t config_id = hardware::ConfigurationId(link.config().hardware);
};

// Two handles on one node share its subscription and both hear each packet.
struct Pilot {
  explicit Pilot(Node& n)
      : ds{n, [this] { ++packets; }}, second{n, [this] { ++second_packets; }} {}
  DriverStation ds;
  DriverStation second;
  int packets = 0;
  int second_packets = 0;
};

struct PilotTest : public ::testing::Test {
  Sim sim = Sim::FromToml(kRobotToml);
  Pilot& pilot = sim.add<Pilot>("watcher");
};

Packet StatePacket(std::uint64_t config_id, std::uint64_t sample_time_us,
                   bool enabled) {
  hardware::State state{};
  state.config_id = config_id;
  state.boot_id = 7;
  state.sample_time_us = sample_time_us;
  state.flags = hardware::kConfigured | (enabled ? hardware::kEnabled : 0u);
  Packet packet{};
  packet.size =
      static_cast<std::uint32_t>(hardware::Encode(state, packet.data));
  return packet;
}

TEST_F(WatcherTest, AcceptStateRejectsAnotherConfigAndStaleSamples) {
  sim.publish(hardware::kStateTopic, StatePacket(config_id + 1, 1000, true));
  sim.step(2ms);
  EXPECT_FALSE(robot_enabled(node)) << "another config's state was accepted";

  sim.publish(hardware::kStateTopic, StatePacket(config_id, 1000, true));
  sim.step(2ms);
  EXPECT_TRUE(robot_enabled(node));

  sim.publish(hardware::kStateTopic, StatePacket(config_id, 1000, false));
  sim.publish(hardware::kStateTopic, StatePacket(config_id, 500, false));
  sim.step(2ms);
  EXPECT_TRUE(robot_enabled(node)) << "a stale sample replaced a newer one";

  sim.publish(hardware::kStateTopic, StatePacket(config_id, 2000, false));
  sim.step(2ms);
  EXPECT_FALSE(robot_enabled(node));
}

// REQ-SAFE-20: node-side HardwareLink keeps commissioned = false without
// --sim and forces commissioned = true in memory only under --sim, changing
// the config id accepted on /hw/state.
TEST(Devices, HardwareLinkCommissionsConfigIdOnlyUnderSim) {
  auto sim = Sim::FromToml(kRobotToml);
  sim.add<Watcher>("watcher");
  Node& sim_node = sim.node("watcher");
  const std::string config_path = sim_node.config_path();

  const config::RobotConfig parsed = config::ParseRobotConfig(config_path);
  ASSERT_FALSE(parsed.hardware.commissioned);
  const std::uint64_t uncommissioned_id =
      hardware::ConfigurationId(parsed.hardware);
  hardware::Config commissioned_hw = parsed.hardware;
  commissioned_hw.commissioned = true;
  const std::uint64_t commissioned_id =
      hardware::ConfigurationId(commissioned_hw);
  ASSERT_NE(uncommissioned_id, commissioned_id);

  // Under Sim (simulation() == true): HardwareLink sets commissioned = true
  // in memory, rejects an uncommissioned State, and accepts the commissioned
  // one.
  ASSERT_TRUE(sim_node.simulation());
  const auto& sim_link = sim_node.extension<HardwareLink>();
  EXPECT_TRUE(sim_link.config().hardware.commissioned);
  EXPECT_EQ(hardware::ConfigurationId(sim_link.config().hardware),
            commissioned_id);
  sim.publish(hardware::kStateTopic,
              StatePacket(uncommissioned_id, 1000, true));
  sim.step(2ms);
  EXPECT_FALSE(robot_enabled(sim_node));
  sim.publish(hardware::kStateTopic, StatePacket(commissioned_id, 2000, true));
  sim.step(2ms);
  EXPECT_TRUE(robot_enabled(sim_node));

  // Through RunMain --describe without --sim vs with --sim: HardwareLink
  // preserves commissioned = false when simulation() is false and sets it
  // true only when --sim is passed.
  const auto inspect = [&](bool with_sim) {
    bool saw_simulation = false;
    bool saw_commissioned = false;
    std::uint64_t saw_config_id = 0;
    std::vector<std::string> args = {"probe", "--describe", "--config",
                                     config_path};
    if (with_sim) args.push_back("--sim");
    std::vector<char*> argv;
    argv.reserve(args.size());
    for (std::string& arg : args) argv.push_back(arg.data());
    ::testing::internal::CaptureStdout();
    const int status = detail::RunMain(
        static_cast<int>(argv.size()), argv.data(), "watcher",
        "//talOS/devices:probe", [&](Node& node) -> detail::Instance {
          saw_simulation = node.simulation();
          const auto& link = node.extension<HardwareLink>();
          saw_commissioned = link.config().hardware.commissioned;
          saw_config_id = hardware::ConfigurationId(link.config().hardware);
          return std::make_shared<Watcher>(node);
        });
    static_cast<void>(::testing::internal::GetCapturedStdout());
    EXPECT_EQ(status, 0);
    return std::tuple{saw_simulation, saw_commissioned, saw_config_id};
  };

  const auto [no_sim_flag, no_sim_commissioned, no_sim_id] = inspect(false);
  EXPECT_FALSE(no_sim_flag);
  EXPECT_FALSE(no_sim_commissioned);
  EXPECT_EQ(no_sim_id, uncommissioned_id);

  const auto [sim_flag, sim_commissioned, sim_id] = inspect(true);
  EXPECT_TRUE(sim_flag);
  EXPECT_TRUE(sim_commissioned);
  EXPECT_EQ(sim_id, commissioned_id);
}

// REQ-SAFE-11: HardwareLink orders States only within one gateway boot: a new
// boot restarts ordering and drops non-absolute zeros, a recently retired
// boot's delayed State is ignored without rolling back boot_id or wiping
// motor/gyro zeros, and a wrong-config State never retires the current boot.
TEST(Devices, HardwareStateFollowsAGatewayRebootAndIgnoresRetiredBoots) {
  auto sim = Sim::FromToml(kRobotToml);
  auto& mech = sim.add<Mech>("mech");
  Node& node = sim.node("mech");
  const auto& hw_cfg = node.extension<HardwareLink>().config().hardware;
  const std::uint64_t id = hardware::ConfigurationId(hw_cfg);
  std::uint16_t a_id = 0;
  std::uint16_t b_id = 0;
  std::uint16_t gyro_id = 0;
  for (const auto& m : hw_cfg.motors) {
    if (m.name == "a") a_id = m.id;
    if (m.name == "b") b_id = m.id;
  }
  for (const auto& s : hw_cfg.sensors) {
    if (s.name == "gyro") gyro_id = s.id;
  }
  ASSERT_NE(a_id, 0u);
  ASSERT_NE(b_id, 0u);
  ASSERT_NE(gyro_id, 0u);

  const auto publish = [&](std::uint64_t config_id, std::uint64_t boot_id,
                           std::uint64_t sample_time_us, std::uint32_t flags) {
    hardware::State state{};
    state.config_id = config_id;
    state.boot_id = boot_id;
    state.sample_time_us = sample_time_us;
    state.flags = flags;
    state.motor_count = 2;
    state.motors[0] = {.id = a_id, .valid = true, .position_rot = 1.0};
    state.motors[1] = {.id = b_id, .valid = true, .position_rot = 3.0};
    state.sensor_count = 1;
    state.sensors[0] = {.id = gyro_id, .valid = true, .position_rot = 0.25};
    PublishState(sim, state);
    sim.step(5ms);
  };

  constexpr std::uint32_t kEnabledFlags =
      hardware::kConfigured | hardware::kEnabled;
  constexpr std::uint64_t kBootA = 0xA1;
  constexpr std::uint64_t kBootB = 0xB1;
  constexpr std::uint64_t kBootC = 0xC1;

  publish(id, kBootA, 900'000'000, kEnabledFlags);
  ASSERT_TRUE(robot_enabled(node));
  auto command = LastCommand(sim);
  ASSERT_TRUE(command.has_value());
  ASSERT_EQ(command->boot_id, kBootA);
  mech.b.rezero();
  mech.gyro.rezero();
  ASSERT_TRUE(mech.b.zeroed());
  ASSERT_TRUE(mech.gyro.zeroed());

  // Genuine reboot into boot B (clock restarted low): accepted, drops A's
  // zeros, and retires A.
  publish(id, kBootB, 1000, kEnabledFlags);
  command = LastCommand(sim);
  ASSERT_TRUE(command.has_value());
  EXPECT_EQ(command->boot_id, kBootB);
  EXPECT_EQ(command->observed_time_us, 1000u);
  EXPECT_FALSE(mech.b.zeroed());
  EXPECT_FALSE(mech.gyro.zeroed());

  // Establish new zeros in boot B.
  mech.b.rezero();
  mech.gyro.rezero();
  ASSERT_TRUE(mech.b.zeroed());
  ASSERT_TRUE(mech.gyro.zeroed());

  // A delayed State from retired boot A must be ignored: boot_id stays B,
  // enabled stays true, and boot B's motor/gyro zeros are preserved.
  publish(id, kBootA, 900'020'000, hardware::kConfigured);
  EXPECT_TRUE(robot_enabled(node));
  command = LastCommand(sim);
  ASSERT_TRUE(command.has_value());
  EXPECT_EQ(command->boot_id, kBootB);
  EXPECT_EQ(command->observed_time_us, 1000u);
  EXPECT_TRUE(mech.b.zeroed());
  EXPECT_TRUE(mech.gyro.zeroed());

  // Ordering still holds within boot B: duplicate/older ignored, newer taken.
  publish(id, kBootB, 1000, hardware::kConfigured);
  publish(id, kBootB, 500, hardware::kConfigured);
  EXPECT_TRUE(robot_enabled(node));
  publish(id, kBootB, 2000, kEnabledFlags);
  command = LastCommand(sim);
  ASSERT_TRUE(command.has_value());
  EXPECT_EQ(command->boot_id, kBootB);
  EXPECT_EQ(command->observed_time_us, 2000u);
  EXPECT_TRUE(mech.b.zeroed());
  EXPECT_TRUE(mech.gyro.zeroed());

  // A State from another config_id with a fresh boot_id is rejected and never
  // retires boot B.
  publish(id + 1, kBootC, 500, kEnabledFlags);
  command = LastCommand(sim);
  ASSERT_TRUE(command.has_value());
  EXPECT_EQ(command->boot_id, kBootB);
  EXPECT_TRUE(mech.b.zeroed());
  publish(id, kBootB, 3000, kEnabledFlags);
  command = LastCommand(sim);
  ASSERT_TRUE(command.has_value());
  EXPECT_EQ(command->boot_id, kBootB);
  EXPECT_EQ(command->observed_time_us, 3000u);
}

TEST(Devices, FirstDrainCannotReviveOldHardwareOrDriverStationState) {
  struct PeriodicWatcher : Watcher {
    explicit PeriodicWatcher(Node& node) : Watcher{node}, station{node} {}
    void update() {}
    DriverStation station;
  };
  auto sim = Sim::FromToml(R"(
[robot]
period_us = 5000
command_timeout_us = 100000
[subsystems.watcher]
period_us = 200000
[subsystems.watcher.digital_inputs.switch]
dio = 3
[subsystems.mech.motors.m]
can_id = 1
)");
  auto& watcher = sim.add<PeriodicWatcher>("watcher");
  Node& node = sim.node("watcher");
  auto& link = node.extension<HardwareLink>();
  const auto id = hardware::ConfigurationId(link.config().hardware);

  sim.step(10ms);
  sim.publish(hardware::kStateTopic, StatePacket(id, 1000, true));
  PublishDs(sim, testing::DsPacket(driver_station::kEnabled |
                                   driver_station::kTeleop));
  sim.step(190ms);  // Both packets first arrive after the command timeout.

  EXPECT_EQ(link.age(), 190ms);
  EXPECT_FALSE(link.fresh());
  EXPECT_FALSE(robot_enabled(node));
  EXPECT_FALSE(watcher.station.connected());
  EXPECT_FALSE(watcher.station.enabled());
}

// The bridge's clock mapping as /hw/status carries it, for gateway boot
// `boot_id`.
::bridge::BridgeStatus ClockStatus(std::uint64_t boot_id,
                                   std::int64_t offset_us, bool valid) {
  ::bridge::BridgeStatus status{};
  status.mutate_clock_boot_id(boot_id);
  status.mutate_clock_offset_us(offset_us);
  status.mutate_clock_offset_valid(valid);
  return status;
}

// sample_time() is the latched state's sample_time_us plus the offset the
// bridge published for that state's gateway boot, and nothing when the
// bridge has no valid mapping for it.
TEST_F(WatcherTest, SampleTimeMapsTheStateThroughTheBridgesOffset) {
  // A valid mapping but no state yet.
  sim.publish(::bridge::topics::kStatus, ClockStatus(7, 4'000'000, true));
  sim.step(2ms);
  EXPECT_EQ(link.sample_time(), std::nullopt);

  // StatePacket is boot 7. The gateway sampled at its 1000 us; the bridge's
  // clock read 4 s more.
  sim.publish(hardware::kStateTopic, StatePacket(config_id, 1000, false));
  sim.step(2ms);
  ASSERT_TRUE(link.fresh());
  EXPECT_FALSE(robot_enabled(node));
  EXPECT_EQ(link.sample_time(), Time::from_nanos(4'001'000'000));

  // A mapping for another gateway boot, as after a reboot the bridge has
  // not yet reported on, maps nothing.
  sim.publish(::bridge::topics::kStatus, ClockStatus(6, 4'000'000, true));
  sim.step(2ms);
  EXPECT_EQ(link.sample_time(), std::nullopt);

  // Nor does one that has not converged.
  sim.publish(::bridge::topics::kStatus, ClockStatus(7, 4'000'000, false));
  sim.step(2ms);
  EXPECT_EQ(link.sample_time(), std::nullopt);

  // A negative offset (the gateway clock ahead) maps too.
  sim.publish(::bridge::topics::kStatus, ClockStatus(7, -500, true));
  sim.publish(hardware::kStateTopic, StatePacket(config_id, 2000, true));
  sim.step(2ms);
  EXPECT_EQ(link.sample_time(), Time::from_nanos(1'500'000));

  // A state older than [robot] command_timeout_us maps nothing.
  sim.step(110ms);
  ASSERT_FALSE(link.fresh());
  EXPECT_EQ(link.sample_time(), std::nullopt);
}
TEST_F(WatcherTest, SampleTimeRejectsStaleBridgeStatusWithFreshHardware) {
  sim.publish(::bridge::topics::kStatus, ClockStatus(7, 4'000'000, true));
  sim.publish(hardware::kStateTopic, StatePacket(config_id, 1000, false));
  sim.step(2ms);
  ASSERT_TRUE(link.sample_time());
  sim.step(110ms);
  sim.publish(hardware::kStateTopic, StatePacket(config_id, 2000, false));
  sim.step(2ms);
  ASSERT_TRUE(link.fresh());
  EXPECT_EQ(link.sample_time(), std::nullopt);
}

// SimHardware runs the bridge's filter: no sample time until it converges,
// then the sim time each state was sampled at, whatever the gateway's own
// clock reads, enabled or not, until the hardware goes quiet.
TEST_F(WatcherTest, SimHardwareSampleTimeConvergesFollowsLatencyAndGoesStale) {
  auto hw = std::make_unique<SimHardware>(sim);
  // The RoboRIO's clock is 1.25 s ahead of sim time.
  hw->set_gateway_clock(1250ms, 0ms);

  // At most 7 states (0, 5, ..., 30 ms) by 30 ms: not converged.
  sim.step(30ms);
  ASSERT_TRUE(link.fresh());
  EXPECT_EQ(link.sample_time(), std::nullopt);

  // The 8th state went out at 35 ms.
  sim.step(15ms);
  EXPECT_FALSE(robot_enabled(node));
  const std::optional<Time> sampled = link.sample_time();
  ASSERT_TRUE(sampled.has_value());
  const Time now = sim.now();
  EXPECT_LE(*sampled, now);
  EXPECT_LE(now - *sampled, 10ms);  // the node drains before its 5 ms tick
  // A publication time: a multiple of the period in sim time, not the
  // gateway's clock 1.25 s off it.
  EXPECT_EQ(sampled->nanos() % 5'000'000, 0);

  // States now leave 2 ms after sampling; the known simulated clock relation
  // still maps each one to its true sample time.
  hw->set_gateway_clock(1250ms, 2ms);
  sim.step(20ms);
  const std::optional<Time> delayed = link.sample_time();
  ASSERT_TRUE(delayed.has_value());
  EXPECT_EQ(delayed->nanos() % 5'000'000, 3'000'000);
  EXPECT_LE(sim.now() - *delayed, 12ms);

  hw->enable();
  sim.step(10ms);
  EXPECT_TRUE(robot_enabled(node));
  EXPECT_TRUE(link.sample_time().has_value());

  hw.reset();  // the bridge goes silent
  sim.step(150ms);
  EXPECT_FALSE(link.fresh());
  EXPECT_EQ(link.sample_time(), std::nullopt);
}

TEST(Devices, SimHardwareRejectsAGatewayClockBeforeZero) {
  auto sim = Sim::FromToml(kRobotToml);
  SimHardware hw{sim};
  EXPECT_THROW(hw.set_gateway_clock(0ms, -1ms), std::invalid_argument);
  EXPECT_THROW(hw.set_gateway_clock(1ms, 2ms), std::invalid_argument);
  sim.step(10ms);
  EXPECT_NO_THROW(hw.set_gateway_clock(0ms, 2ms));
}

// A read finds its device wherever the newest state put it, including after
// the state reorders its devices or drops one.
TEST_F(WatcherTest, SamplesFollowTheirDeviceAcrossStates) {
  const std::uint16_t own =
      link.config().GetDevices("watcher")->digital_inputs.at(0);
  const std::uint16_t other = own + 100;

  std::uint64_t sample_time_us = 1000;
  auto publish = [&](std::initializer_list<hardware::DigitalInputSample> in) {
    hardware::State state{};
    state.config_id = config_id;
    state.boot_id = 7;
    state.sample_time_us = sample_time_us;
    sample_time_us += 1000;
    state.flags = hardware::kConfigured | hardware::kEnabled;
    for (const auto& sample : in) {
      state.digital_inputs[state.digital_input_count++] = sample;
    }
    PublishState(sim, state);
    sim.step(2ms);
  };

  publish({{.id = other, .valid = true, .value = false},
           {.id = own, .valid = true, .value = true}});
  EXPECT_TRUE(watcher.sw.get());
  EXPECT_TRUE(watcher.sw.get());  // the second read uses the remembered slot

  publish({{.id = own, .valid = true, .value = false},
           {.id = other, .valid = true, .value = true}});
  EXPECT_FALSE(watcher.sw.get());
  EXPECT_TRUE(watcher.sw.connected());

  publish({{.id = other, .valid = true, .value = true}});
  EXPECT_FALSE(watcher.sw.get());
  EXPECT_FALSE(watcher.sw.connected());

  publish({{.id = own, .valid = true, .value = true}});
  EXPECT_TRUE(watcher.sw.get());
}

TEST_F(WatcherTest, InputOnlyNodesSendNoRequest) {
  SimHardware hw{sim};
  hw.enable();
  hw.set_digital_input("watcher", "switch", true);
  sim.step(20ms);
  EXPECT_TRUE(watcher.sw.get());
  EXPECT_EQ(Sent(sim, "/hw/request/watcher"), 0u);
}

driver_station::DriverStationData TeleopStick() {
  driver_station::DriverStationData data{};
  data.fms.flags = driver_station::kDsAttached | driver_station::kEnabled |
                   driver_station::kTeleop;
  data.fms.alliance = driver_station::Alliance::kBlue;
  data.fms.station = 3;
  data.fms.match_time_s = 42.5f;
  auto& stick = data.joysticks[1];
  stick.connected = true;
  stick.axis_count = 2;
  stick.axes = {0.5f, -1.0f, 0.75f};  // the third is past axis_count
  stick.button_count = 4;
  stick.buttons = 0b1001;  // buttons 1 and 4
  stick.pov_count = 1;
  stick.povs[0] = 270;
  std::strncpy(stick.name, "Xbox", sizeof stick.name);
  return data;
}

TEST_F(PilotTest, DriverStationReadsTheForwardedPacket) {
  auto hw = std::make_unique<SimHardware>(sim);
  sim.step(10ms);
  const DriverStation& ds = pilot.ds;
  EXPECT_EQ(pilot.packets, 0);  // nothing set: nothing forwarded
  EXPECT_FALSE(ds.connected());
  EXPECT_FALSE(ds.enabled());
  EXPECT_EQ(ds.alliance(), driver_station::Alliance::kUnknown);

  hw->set_driver_station(TeleopStick());
  sim.step(10ms);
  EXPECT_GT(pilot.packets, 0);
  EXPECT_EQ(pilot.second_packets, pilot.packets);
  EXPECT_TRUE(ds.connected());
  EXPECT_TRUE(ds.enabled());
  EXPECT_TRUE(ds.teleop());
  EXPECT_FALSE(ds.autonomous());
  EXPECT_FALSE(ds.test());
  EXPECT_FALSE(ds.estop());
  EXPECT_FALSE(ds.fms_attached());
  EXPECT_EQ(ds.alliance(), driver_station::Alliance::kBlue);
  EXPECT_EQ(ds.station(), 3);
  EXPECT_DOUBLE_EQ(ds.match_time(), 42.5);
  EXPECT_GT(ds.data().sample_time_us, 0u);  // stamped like the Rio's

  EXPECT_FALSE(ds.joystick(0).connected());
  const Joystick stick = ds.joystick(1);
  EXPECT_TRUE(stick.connected());
  EXPECT_EQ(stick.axis_count(), 2);
  EXPECT_DOUBLE_EQ(stick.axis(0), 0.5);
  EXPECT_DOUBLE_EQ(stick.axis(1), -1.0);
  EXPECT_EQ(stick.axis(2), 0.0);
  EXPECT_EQ(stick.axis(-1), 0.0);
  EXPECT_FALSE(stick.button(0));
  EXPECT_TRUE(stick.button(1));
  EXPECT_FALSE(stick.button(2));
  EXPECT_TRUE(stick.button(4));
  EXPECT_FALSE(stick.button(5));
  EXPECT_EQ(stick.pov(), 270);
  EXPECT_EQ(stick.pov(1), -1);
  EXPECT_EQ(stick.name(), "Xbox");
  EXPECT_THROW(ds.joystick(driver_station::kMaxJoysticks), std::out_of_range);

  // A Driver Station that is not attached reads as disabled, sticks and all.
  auto detached = TeleopStick();
  detached.fms.flags &= ~driver_station::kDsAttached;
  hw->set_driver_station(detached);
  sim.step(10ms);
  EXPECT_FALSE(ds.connected());
  EXPECT_FALSE(ds.enabled());
  EXPECT_FALSE(ds.joystick(1).connected());
  EXPECT_EQ(ds.joystick(1).axis(0), 0.0);

  // Nor does a silent one stay enabled.
  hw->set_driver_station(TeleopStick());
  sim.step(10ms);
  ASSERT_TRUE(ds.enabled());
  hw.reset();
  sim.step(150ms);  // past [robot] command_timeout_us
  EXPECT_FALSE(ds.connected());
  EXPECT_FALSE(ds.enabled());
  EXPECT_FALSE(ds.teleop());
  EXPECT_EQ(ds.data().fms.alliance, driver_station::Alliance::kBlue);  // kept
}

// REQ-CONTRACT-44: the decoder accepts any finite axis and any int16 POV;
// the accessors read them in their documented ranges, both sides of each
// bound: an axis outside [-1, 1] at the nearer bound, a POV that is not -1
// or in [0, 360) as -1 (centred).
TEST_F(PilotTest, JoystickReadsAnAcceptedOutOfRangeValueInRange) {
  SimHardware hw{sim};
  auto data = TeleopStick();
  auto& stick = data.joysticks[1];
  stick.axis_count = 6;
  stick.axes = {40.0f, -1.5f, 1.0f, -1.0f, 0.5f, 1.0001f};
  stick.pov_count = 4;
  stick.povs = {360, -2, 359, 0};
  hw.set_driver_station(data);
  sim.step(10ms);
  const Joystick read = pilot.ds.joystick(1);
  ASSERT_TRUE(read.connected());
  EXPECT_EQ(read.axis(0), 1.0);
  EXPECT_EQ(read.axis(1), -1.0);
  EXPECT_EQ(read.axis(2), 1.0);
  EXPECT_EQ(read.axis(3), -1.0);
  EXPECT_EQ(read.axis(4), 0.5);
  EXPECT_EQ(read.axis(5), 1.0);
  EXPECT_EQ(read.pov(0), -1);
  EXPECT_EQ(read.pov(1), -1);
  EXPECT_EQ(read.pov(2), 359);
  EXPECT_EQ(read.pov(3), 0);
}

// REQ-CONTRACT-44: the decoder accepts any alliance and station byte;
// alliance() reads one outside the enum as kUnknown and the last enumerator
// as itself; station() reads one outside 1-3 as 0 (unknown), both sides of
// each bound. data() keeps the bytes as sent.
TEST_F(PilotTest, DriverStationReadsAnUnknownFmsByteAsUnknown) {
  SimHardware hw{sim};
  auto data = TeleopStick();
  for (const int byte : {3, 255}) {
    data.fms.alliance = static_cast<driver_station::Alliance>(byte);
    hw.set_driver_station(data);
    sim.step(10ms);
    ASSERT_EQ(static_cast<int>(pilot.ds.data().fms.alliance), byte);
    EXPECT_EQ(pilot.ds.alliance(), driver_station::Alliance::kUnknown) << byte;
  }
  data.fms.alliance = driver_station::Alliance::kBlue;
  hw.set_driver_station(data);
  sim.step(10ms);
  EXPECT_EQ(pilot.ds.alliance(), driver_station::Alliance::kBlue);

  const std::pair<int, int> stations[] = {{0, 0}, {1, 1}, {3, 3},
                                          {4, 0}, {7, 0}, {255, 0}};
  for (const auto& [byte, read] : stations) {
    data.fms.station = static_cast<std::uint8_t>(byte);
    hw.set_driver_station(data);
    sim.step(10ms);
    ASSERT_EQ(pilot.ds.data().fms.station, byte);
    EXPECT_EQ(pilot.ds.station(), read) << byte;
  }
}

TEST_F(PilotTest, DriverStationDropsACorruptPacket) {
  Packet corrupt{};
  corrupt.size = 2;  // too small to decode
  corrupt.data[0] = 0xFF;
  sim.publish(hardware::kDriverStationTopic, corrupt);
  sim.step(10ms);
  EXPECT_EQ(pilot.packets, 0);
  EXPECT_FALSE(pilot.ds.connected());
}
// REQ-SAFE-11
TEST_F(PilotTest, DriverStationRejectsReorderedSampleAndModeTimes) {
  auto data = TeleopStick();
  const auto publish = [&] {
    PublishDs(sim, data);
    sim.step(10ms);
  };
  data.sample_time_us = 200;
  data.mode_since_us = 100;
  publish();
  ASSERT_EQ(pilot.packets, 1);
  data.sample_time_us = 199;
  publish();
  data.sample_time_us = 201;
  data.mode_since_us = 99;
  publish();
  // A zero mode_since_us cannot zero out an established generation in the
  // same boot (which would admit an older generation later).
  data.sample_time_us = 201;
  data.mode_since_us = 0;
  publish();
  EXPECT_EQ(pilot.packets, 1);
  EXPECT_EQ(pilot.ds.data().sample_time_us, 200u);
  EXPECT_EQ(pilot.ds.data().mode_since_us, 100u);
  data.mode_since_us = 100;
  publish();
  ASSERT_EQ(pilot.packets, 2);
  ASSERT_TRUE(pilot.ds.connected());
  ASSERT_TRUE(pilot.ds.enabled());

  // Replaying the same nonzero sample_time_us is rejected and must not
  // refresh freshness past [robot] command_timeout_us (100 ms).
  for (int i = 0; i < 12; ++i) publish();
  EXPECT_EQ(pilot.packets, 2);
  EXPECT_FALSE(pilot.ds.connected());
  EXPECT_FALSE(pilot.ds.enabled());
}

// REQ-SAFE-11
// A RoboRIO reboot restarts the gateway clock: boot B's sample and mode times
// start low where boot A's were high. A running consumer takes B's packets
// at once (no restart), keeps ordering within B, and never goes back to A,
// not even for a packet of A's delayed past the reboot.
TEST_F(PilotTest, DriverStationFollowsAGatewayRebootAndRetiresTheOldBoot) {
  const auto publish = [&](uint64_t boot_id, uint64_t sample_time_us,
                           uint64_t mode_since_us, uint32_t flags) {
    auto data = TeleopStick();
    data.fms.flags = flags;
    data.boot_id = boot_id;
    data.sample_time_us = sample_time_us;
    data.mode_since_us = mode_since_us;
    PublishDs(sim, data);
    sim.step(10ms);
  };
  constexpr uint32_t kTeleop = driver_station::kDsAttached |
                               driver_station::kEnabled |
                               driver_station::kTeleop;
  constexpr uint32_t kAuto = driver_station::kDsAttached |
                             driver_station::kEnabled |
                             driver_station::kAutonomous;
  constexpr uint64_t kBootA = 0xA1, kBootB = 0xB1;

  publish(kBootA, 900'000'000, 800'000'000, kTeleop);
  ASSERT_EQ(pilot.packets, 1);
  ASSERT_TRUE(pilot.ds.teleop());

  // Boot B, low uptime, autonomous: taken although every time went back.
  publish(kBootB, 1000, 1000, kAuto);
  EXPECT_EQ(pilot.packets, 2);
  EXPECT_TRUE(pilot.ds.autonomous());
  EXPECT_FALSE(pilot.ds.teleop());
  EXPECT_EQ(pilot.ds.data().boot_id, kBootB);
  EXPECT_EQ(pilot.ds.data().mode_since_us, 1000u);

  // A delayed boot-A packet cannot restore A's mode.
  publish(kBootA, 900'020'000, 800'000'000, kTeleop);
  EXPECT_EQ(pilot.packets, 2);
  EXPECT_TRUE(pilot.ds.autonomous());
  EXPECT_EQ(pilot.ds.data().boot_id, kBootB);

  // Within boot B, ordering holds again, including a delayed sample_time_us=0
  // packet from the start of boot B.
  publish(kBootB, 21000, 1000, kAuto);
  EXPECT_EQ(pilot.packets, 3);
  publish(kBootB, 11000, 1000, kTeleop);
  EXPECT_EQ(pilot.packets, 3);
  EXPECT_TRUE(pilot.ds.autonomous());
  publish(kBootB, 0, 0, kTeleop);
  EXPECT_EQ(pilot.packets, 3);
  EXPECT_TRUE(pilot.ds.autonomous());
  EXPECT_EQ(pilot.ds.data().sample_time_us, 21000u);
  EXPECT_EQ(pilot.ds.data().mode_since_us, 1000u);

  // Disabled in boot B reads disabled; silence reads disconnected.
  publish(kBootB, 41000, 41000, driver_station::kDsAttached);
  EXPECT_EQ(pilot.packets, 4);
  EXPECT_FALSE(pilot.ds.enabled());
  sim.step(150ms);  // past [robot] command_timeout_us
  EXPECT_FALSE(pilot.ds.connected());
  EXPECT_FALSE(pilot.ds.enabled());
}

// REQ-RT-19: a Driver Station listener wakes a timed node on publication
// rather than waiting for its next periodic update() tick.
TEST(Devices, DriverStationListenerWakesATimedNodeOnPublish) {
  struct TimedPilot {
    explicit TimedPilot(Node& n)
        : node{n}, ds{n, [this] { packet_time = node.now(); }} {}
    void update() { ++updates; }
    Node& node;
    DriverStation ds;
    std::optional<Time> packet_time;
    int updates = 0;
  };
  auto sim = Sim::FromToml(R"(
[robot]
period_us = 10000
command_timeout_us = 100000
[subsystems.watcher.digital_inputs.switch]
dio = 3
)");
  auto& pilot = sim.add<TimedPilot>("watcher");
  const Time origin = sim.now();
  sim.step(2ms);
  const int updates_at_2ms = pilot.updates;
  ASSERT_EQ(pilot.packet_time, std::nullopt);

  PublishDs(sim, TeleopStick());
  sim.step(1ms);  // 3 ms, well before the 10 ms update()

  EXPECT_EQ(pilot.updates, updates_at_2ms);
  ASSERT_TRUE(pilot.packet_time.has_value());
  EXPECT_EQ(*pilot.packet_time - origin, 2ms);
  EXPECT_TRUE(pilot.ds.teleop());
}

// REQ-CONTRACT-23: HardwareLink::sample_time returns nullopt on
// clock-mapping overflow rather than signed int64 overflow UB, and
// RezeroAgeBound / ReadinessAgeBound reject invalid or overflowing status_hz.
TEST_F(WatcherTest, SampleTimeAndAgeBoundsGuardAgainstOverflow) {
  // sample_time_us * 1000 overflows int64_t.
  const std::uint64_t huge_us =
      static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max()) /
          1000 +
      5000;
  sim.publish(::bridge::topics::kStatus, ClockStatus(7, 0, true));
  sim.publish(hardware::kStateTopic, StatePacket(config_id, huge_us, false));
  sim.step(2ms);
  EXPECT_EQ(link.sample_time(), std::nullopt);

  // sample_time_us + clock_offset_us overflows int64_t.
  sim.publish(::bridge::topics::kStatus,
              ClockStatus(7, std::numeric_limits<std::int64_t>::max(), true));
  sim.publish(hardware::kStateTopic,
              StatePacket(config_id, huge_us + 1, false));
  sim.step(2ms);
  EXPECT_EQ(link.sample_time(), std::nullopt);

  // Invalid or overflowing status_hz in RezeroAgeBound / ReadinessAgeBound.
  for (const double bad_hz :
       {0.0, -50.0, std::numeric_limits<double>::quiet_NaN(),
        std::numeric_limits<double>::infinity(), 1e-12}) {
    hardware::Config cfg{};
    cfg.status_hz = bad_hz;
    EXPECT_THROW((void)RezeroAgeBound(cfg), std::invalid_argument) << bad_hz;
    EXPECT_THROW((void)ReadinessAgeBound(cfg), std::invalid_argument) << bad_hz;
  }
}

// --- HardwareLink::output_interruptions ------------------------------------

// One motor and nothing else, so a flushed request is a whole command the
// gateway takes as it is (no digital or PWM outputs for a bridge to merge).
// Owner timeout max(2 x 5 ms, 100 ms / 2) = 50 ms.
constexpr const char* kOneMotorToml = R"(
[robot]
period_us = 5000
command_timeout_us = 100000

[subsystems.mech.motors.a]
can_id = 1
)";
constexpr Duration kOwnerTimeout = 50ms;

// Drives motor a on every tick and keeps what each update() read.
struct Interrupted {
  explicit Interrupted(Node& n)
      : node{n}, a{n, "a"}, link{n.extension<HardwareLink>()} {
    AllowUntargetedOutputs(n);
  }
  void update() {
    a.set_duty_cycle(0.5);
    reads.push_back({node.now(), link.output_interruptions()});
  }
  struct Read {
    Time at;
    std::uint64_t count;
  };
  Node& node;
  Motor a;
  HardwareLink& link;
  std::vector<Read> reads;
};

// No state, so no request: 0. Then a steady enabled run, a state every
// period, changes nothing. Mutation: counting each accepted state (or each
// tick) instead of an interruption fails the second half.
// REQ-SAFE-18
TEST(Devices, OutputInterruptionsStayZeroWithoutAnInterruption) {
  auto sim = Sim::FromToml(kOneMotorToml);
  auto& mech = sim.add<Interrupted>("mech");
  sim.step(50ms);
  EXPECT_EQ(Sent(sim), 0u);
  ASSERT_FALSE(mech.reads.empty());
  EXPECT_EQ(mech.reads.back().count, 0u);

  SimHardware hw{sim};
  hw.enable();
  sim.step(500ms);
  EXPECT_EQ(hw.applied_motor("mech", "a").mode, Mode::kDutyCycle);
  for (const Interrupted::Read& read : mech.reads) {
    ASSERT_EQ(read.count, 0u) << "at " << read.at.nanos() << " ns";
  }
  EXPECT_EQ(mech.link.output_interruptions(), 0u);
}

// A request gap of exactly the owner timeout keeps the demand at the bridge
// (MergeOwner::Expire is strict), so it is not counted; 1 us more counts
// once, in the update() whose request ends the gap. Mutation: >= for > fails
// the first row; dropping the gap term fails the second.
// REQ-SAFE-15
TEST(Devices, OutputInterruptionsCountARequestGapPastTheOwnerTimeout) {
  for (const auto& [gap, counted] :
       {std::pair{Duration{kOwnerTimeout}, false},
        std::pair{Duration{kOwnerTimeout + 1us}, true}}) {
    SCOPED_TRACE(::testing::Message() << "gap " << gap.count() << " ns");
    auto sim = Sim::FromToml(kOneMotorToml);
    auto& mech = sim.add<Interrupted>("mech");
    SimHardware hw{sim};
    hw.enable();
    sim.step(100ms);
    ASSERT_EQ(mech.link.output_interruptions(), 0u);
    const Time last = mech.reads.back().at;
    ASSERT_EQ(last, sim.now());  // the update() at this instant has run
    sim.pause("mech", gap);
    sim.step(gap + 1ms);
    const auto after = std::find_if(
        mech.reads.begin(), mech.reads.end(),
        [&](const Interrupted::Read& read) { return read.at > last; });
    ASSERT_NE(after, mech.reads.end());
    ASSERT_EQ(after->at - last, gap);
    EXPECT_EQ(after->count, counted ? 1u : 0u);
    EXPECT_EQ(mech.link.output_interruptions(), counted ? 1u : 0u);
  }
}

// The bridge sends the outputs neutral once a silent owner's last request is
// more than 50 ms old; the update() that builds the first request after the
// gap, which drives again, reads the count advanced. Mutation: counting
// only at the flush (no pending pair) fails it.
// REQ-SAFE-15
TEST(Devices, OutputInterruptionsAdvanceBeforeTheRequestThatDrivesAfterIt) {
  auto sim = Sim::FromToml(kOneMotorToml);
  auto& mech = sim.add<Interrupted>("mech");
  SimHardware hw{sim};
  hw.enable();
  sim.step(100ms);
  ASSERT_EQ(hw.applied_motor("mech", "a").mode, Mode::kDutyCycle);
  ASSERT_EQ(mech.reads.back().at, sim.now());
  const std::size_t before = mech.reads.size();
  sim.pause("mech", 60ms);
  sim.step(55ms);
  ASSERT_EQ(mech.reads.size(), before);  // still paused
  EXPECT_EQ(hw.applied_motor("mech", "a").mode, Mode::kNeutral);
  sim.step(5ms);  // resumes: its update() runs, and its request drives
  ASSERT_EQ(mech.reads.size(), before + 1);
  EXPECT_EQ(hw.applied_motor("mech", "a").mode, Mode::kDutyCycle);
  EXPECT_EQ(mech.reads.back().count, 1u);
}

// Records what the gateway applies to motor a, so a test can tell the first
// command that drives it from one held neutral.
class RecordingBackend final : public hardware::Backend {
 public:
  explicit RecordingBackend(const hardware::State& read) : read_{read} {}
  bool Configure(const hardware::Config& /*config*/) override { return true; }
  bool Read(hardware::State& state) override {
    state.motors = read_.motors;
    return true;
  }
  bool Apply(std::span<const hardware::MotorRequest> requests) override {
    applied = requests.empty() ? Mode::kNeutral : requests[0].mode;
    return true;
  }
  std::span<const std::uint16_t> ApplyFailedDevices() const override {
    return {};
  }
  void Neutral() override { applied = Mode::kNeutral; }

  Mode applied = Mode::kNeutral;

 private:
  hardware::State read_;
};

// A real hardware::Gateway in the bridge's place for the node's one motor.
// Each Period() steps the sim one period (the node's update() at its end
// runs on the State published before), then ticks the gateway, offers it
// the request that update() sent (after the tick, as the RoboRIO's endpoint
// does) and publishes the gateway's State. Its clock is the sim's plus 1 s.
class GatewayLoop {
 public:
  GatewayLoop(Sim& sim, const hardware::Config& config)
      : sim_{sim}, config_{config}, backend_{ValidFeedback()} {
    gateway_.emplace(config_, backend_, boot_id_);
  }

  // A RoboRIO reboot: a new gateway, a new boot id, epoch 1 again.
  void Reboot() { gateway_.emplace(config_, backend_, ++boot_id_); }

  // One gateway period. Returns whether the gateway accepted the request
  // the node's update() just sent and it drove motor a. `deliver` false
  // loses the State, as over a link outage.
  bool Period(bool enabled, bool deliver = true) {
    sim_.step(5ms);
    const auto now_us =
        static_cast<std::uint64_t>(sim_.now().nanos() / 1000) + 1'000'000;
    gateway_->Tick(now_us, enabled);
    bool drove = false;
    const std::uint64_t sent = Sent(sim_);
    for (; cursor_ < sent; ++cursor_) {
      Packet packet{};
      detail::SimAccess::read_raw(sim_, kRequestTopic, sizeof packet, cursor_,
                                  &packet);
      hardware::Command command{};
      if (!hardware::Decode(packet.bytes(), command)) continue;
      drove = gateway_->Accept(command, ++sequence_, now_us) &&
              backend_.applied != Mode::kNeutral;
    }
    if (deliver) {
      Packet packet{};
      packet.size = static_cast<std::uint32_t>(
          hardware::Encode(gateway_->snapshot(), packet.data));
      sim_.publish(hardware::kStateTopic, packet);
    }
    return drove;
  }

  std::uint64_t epoch() const { return gateway_->snapshot().epoch; }

 private:
  static hardware::State ValidFeedback() {
    hardware::State read{};
    read.motors[0].id = 1;
    read.motors[0].valid = true;
    return read;
  }

  Sim& sim_;
  hardware::Config config_;
  RecordingBackend backend_;
  std::uint64_t boot_id_ = 1;
  std::optional<hardware::Gateway> gateway_;
  std::uint64_t cursor_ = 0;
  std::uint64_t sequence_ = 0;
};

// Against the real gateway: a reboot into the same epoch number (only the
// boot differs), a disabled spell (its disable and its enable each start an
// epoch) and a reboot into another epoch number (both differ: still once)
// each advance the count, by what the contract says, in the update() whose
// request is the first the gateway lets drive again. Mutations: comparing
// the epoch alone misses the first reboot; adding a boot term to an epoch
// term counts the second reboot twice; counting only at the flush is one
// update() late.
// REQ-SAFE-18
TEST(Devices, OutputInterruptionsCountEachGatewayEpochAndBootOnce) {
  auto sim = Sim::FromToml(kOneMotorToml);
  auto& mech = sim.add<Interrupted>("mech");
  ASSERT_TRUE(mech.link.config().hardware.commissioned);
  GatewayLoop gateway{sim, mech.link.config().hardware};
  for (int i = 0; i < 10; ++i) gateway.Period(true);
  ASSERT_TRUE(gateway.Period(true));
  ASSERT_EQ(mech.reads.back().count, 0u);

  // Runs the loop until the gateway lets a request drive; returns the count
  // the update() that sent it read.
  const auto first_drive = [&] {
    for (int i = 0; i < 10; ++i) {
      if (gateway.Period(true)) return mech.reads.back().count;
    }
    ADD_FAILURE() << "no request drove";
    return std::uint64_t{0};
  };
  const auto drives_steadily = [&](std::uint64_t count) {
    for (int i = 0; i < 10; ++i) ASSERT_TRUE(gateway.Period(true));
    EXPECT_EQ(mech.reads.back().count, count);
  };

  {
    SCOPED_TRACE("reboot, same epoch number");
    const std::uint64_t epoch = gateway.epoch();
    gateway.Reboot();
    EXPECT_EQ(first_drive(), 1u);
    ASSERT_EQ(gateway.epoch(), epoch);
    drives_steadily(1);
  }
  {
    SCOPED_TRACE("disabled spell");
    for (int i = 0; i < 6; ++i) EXPECT_FALSE(gateway.Period(false));
    EXPECT_EQ(first_drive(), 3u);
    drives_steadily(3);
  }
  {
    SCOPED_TRACE("reboot, another epoch number");
    const std::uint64_t epoch = gateway.epoch();
    gateway.Reboot();
    EXPECT_EQ(first_drive(), 4u);
    ASSERT_NE(gateway.epoch(), epoch);
    drives_steadily(4);
  }
}

// The gateway expires a command whose State is command_timeout_us old with
// no request gap at the node past its owner timeout: States lost after t0,
// the node ticks enabled to t0 + 60 ms on t0's State, pauses 45 ms, and the
// gateway invalidates at t0 + 100 ms. Its first update() back reads the
// count advanced, and that request drives. Mutation: dropping the epoch term
// fails it (45 ms is under the owner timeout).
// REQ-SAFE-18
TEST(Devices, OutputInterruptionsCountACommandExpiryWithoutARequestGap) {
  auto sim = Sim::FromToml(kOneMotorToml);
  auto& mech = sim.add<Interrupted>("mech");
  GatewayLoop gateway{sim, mech.link.config().hardware};
  for (int i = 0; i < 10; ++i) gateway.Period(true);
  ASSERT_TRUE(gateway.Period(true));  // t0: its State is the last delivered
  const std::uint64_t epoch = gateway.epoch();
  ASSERT_EQ(mech.reads.back().count, 0u);

  for (int i = 0; i < 12; ++i) {
    ASSERT_TRUE(gateway.Period(true, /*deliver=*/false)) << "period " << i;
  }
  ASSERT_TRUE(mech.link.enabled());  // t0 + 60 ms on t0's State
  sim.pause("mech", 45ms);
  for (int i = 0; i < 8; ++i) EXPECT_FALSE(gateway.Period(true));
  ASSERT_GT(gateway.epoch(), epoch);  // expired at t0 + 100 ms
  ASSERT_TRUE(gateway.Period(true));  // the update() at t0 + 105 ms
  EXPECT_EQ(mech.reads.back().count, 1u);
  ASSERT_GE(mech.reads.size(), 2u);
  EXPECT_EQ(mech.reads.back().at - mech.reads[mech.reads.size() - 2].at, 45ms);
}

struct PhaseLockedMech {
  explicit PhaseLockedMech(Node& n)
      : node{n}, link{n.extension<HardwareLink>()}, motor{n, "a"} {
    AllowUntargetedOutputs(n);
    EnableHardwarePhaseLock(n);
  }

  void update() {
    tick_times.push_back(node.now());
    enabled_history.push_back(link.enabled());
    if (link.enabled()) {
      motor.set_voltage(3.0);
    }
    if (try_enable_in_update) {
      try_enable_in_update = false;
      try {
        link.EnablePhaseLock(7ms);
      } catch (const std::logic_error&) {
        threw_in_update = true;
      }
    }
  }

  Node& node;
  HardwareLink& link;
  Motor motor;
  std::vector<Time> tick_times;
  std::vector<bool> enabled_history;
  bool try_enable_in_update = false;
  bool threw_in_update = false;
};

struct BadPhaseLockFallbackNode {
  explicit BadPhaseLockFallbackNode(Node& n) : motor{n, "a"} {
    EnableHardwarePhaseLock(n, Duration::zero());
  }
  Motor motor;
};

// Opt-in HardwareLink phase-locking (default OFF): triggers update() ON_PUBLISH
// of every accepted /hw/state with 0 us delay, never double-invokes when a
// state coincides with the fallback boundary or repeats a sample, and falls
// back to bounded fail-closed neutral updates at fallback_period (period + 2 ms
// default = 7 ms for 200 Hz) whenever /hw/state stalls (REQ-RT-06,
// REQ-SAFE-07).
TEST(Devices, HardwareLinkPhaseLockTriggersOnStateAndFallsBackWhenStalled) {
  // Default OFF check: an ordinary node stays on its monotonic period.
  {
    Sim plain_sim = Sim::FromToml(kRobotToml);
    plain_sim.add<Mech>("mech");
    const HardwareLink& plain_link =
        plain_sim.node("mech").extension<HardwareLink>();
    EXPECT_FALSE(plain_link.phase_lock_enabled());
  }

  // Non-positive fallback period is refused in the constructor.
  {
    Sim bad_sim = Sim::FromToml(kRobotToml);
    EXPECT_THROW(bad_sim.add<BadPhaseLockFallbackNode>("mech"),
                 std::invalid_argument);
  }

  Sim sim = Sim::FromToml(kRobotToml);
  auto& mech = sim.add<PhaseLockedMech>("mech");
  ASSERT_TRUE(mech.link.phase_lock_enabled());
  EXPECT_EQ(mech.link.phase_lock_fallback(), 7ms);
  const std::uint64_t config_id =
      hardware::ConfigurationId(mech.link.config().hardware);

  // 1. Fresh /hw/state at t = 2 ms (off both 5 ms and 7 ms grids) wakes
  // update() immediately at 2 ms, with no double-invoke before 9 ms.
  sim.step(2ms);
  ASSERT_TRUE(mech.tick_times.empty());
  sim.publish(hardware::kStateTopic, StatePacket(config_id, 2'000, true));
  sim.step(0ms);
  ASSERT_EQ(mech.tick_times.size(), 1u);
  EXPECT_EQ(mech.tick_times[0], Time::from_nanos(Duration{2ms}.count()));
  EXPECT_TRUE(mech.enabled_history[0]);
  const auto cmd1 = LastCommand(sim);
  ASSERT_TRUE(cmd1.has_value());
  EXPECT_EQ(cmd1->motors[0].mode, Mode::kVoltage);
  EXPECT_DOUBLE_EQ(cmd1->motors[0].demand, 3.0);

  // Stepping to 6 ms must not fire a spurious tick at 5 ms.
  sim.step(4ms);
  EXPECT_EQ(mech.tick_times.size(), 1u);

  // 2. Fresh /hw/state at t = 6 ms triggers immediately and resets the 7 ms
  // fallback to 13 ms (no tick at 9 ms).
  sim.publish(hardware::kStateTopic, StatePacket(config_id, 6'000, true));
  sim.step(0ms);
  ASSERT_EQ(mech.tick_times.size(), 2u);
  EXPECT_EQ(mech.tick_times[1], Time::from_nanos(Duration{6ms}.count()));

  sim.step(6ms);  // now = 12 ms (past old 9 ms fallback, before new 13 ms)
  EXPECT_EQ(mech.tick_times.size(), 2u);

  // 3. /hw/state arriving at the exact fallback instant (13 ms) invokes
  // update() exactly once (zero double-invoke) and resets fallback to 20 ms.
  sim.step(1ms);  // now = 13 ms (fallback fires here if no state)
  // Wait: step(1ms) ran the 13 ms fallback; test exact-boundary arrival on the
  // next boundary (20 ms) by publishing right at 20 ms before stepping past.
  ASSERT_EQ(mech.tick_times.size(), 3u);
  EXPECT_EQ(mech.tick_times[2], Time::from_nanos(Duration{13ms}.count()));

  sim.step(6ms);  // now = 19 ms
  EXPECT_EQ(mech.tick_times.size(), 3u);
  sim.publish(hardware::kStateTopic, StatePacket(config_id, 19'000, true));
  sim.step(0ms);
  ASSERT_EQ(mech.tick_times.size(), 4u);
  EXPECT_EQ(mech.tick_times[3], Time::from_nanos(Duration{19ms}.count()));

  // Duplicate sample_time_us (rejected by AcceptState) must not trigger a tick.
  sim.step(2ms);  // now = 21 ms
  sim.publish(hardware::kStateTopic, StatePacket(config_id, 19'000, true));
  sim.step(0ms);
  EXPECT_EQ(mech.tick_times.size(), 4u);

  // Exact-instant coincidence: publish fresh /hw/state at the exact 26 ms
  // fallback deadline (19 ms + 7 ms) before stepping across 26 ms.
  sim.step(5ms);  // now = 26 ms -> fallback runs once at 26 ms
  ASSERT_EQ(mech.tick_times.size(), 5u);
  EXPECT_EQ(mech.tick_times[4], Time::from_nanos(Duration{26ms}.count()));

  // Publish fresh /hw/state at 26 ms (same timestamp as fallback that just
  // ran): same-instant guard prevents double-invoke on the same tick.
  sim.publish(hardware::kStateTopic, StatePacket(config_id, 26'000, true));
  sim.step(0ms);
  EXPECT_EQ(mech.tick_times.size(), 5u);

  // 4. Calling EnablePhaseLock after start() (inside update()) throws
  // std::logic_error, and stalling /hw/state past command_timeout_us (100 ms)
  // keeps running fallback updates every 7 ms and flushes fail-closed neutral.
  mech.try_enable_in_update = true;
  sim.step(112ms);  // 16 fallback periods (16 * 7 ms = 112 ms, now = 138 ms)
  EXPECT_TRUE(mech.threw_in_update);
  ASSERT_EQ(mech.tick_times.size(), 21u);
  for (std::size_t i = 5; i < mech.tick_times.size(); ++i) {
    EXPECT_EQ(mech.tick_times[i] - mech.tick_times[i - 1], 7ms) << i;
  }
  EXPECT_FALSE(mech.enabled_history.back());
  const auto neutral_cmd = LastCommand(sim);
  ASSERT_TRUE(neutral_cmd.has_value());
  EXPECT_EQ(neutral_cmd->motors[0].mode, Mode::kNeutral);

  // 5. Link recovery wakes immediately mid-fallback (at 140 ms, 2 ms into the
  // 138..145 ms fallback window).
  sim.step(2ms);  // now = 140 ms
  EXPECT_EQ(mech.tick_times.size(), 21u);
  sim.publish(hardware::kStateTopic, StatePacket(config_id, 140'000, true));
  sim.step(0ms);
  ASSERT_EQ(mech.tick_times.size(), 22u);
  EXPECT_EQ(mech.tick_times.back(), Time::from_nanos(Duration{140ms}.count()));
  EXPECT_TRUE(mech.enabled_history.back());
}

}  // namespace
}  // namespace talos
