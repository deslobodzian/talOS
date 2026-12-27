#include "talOS/systemcore/node.h"

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <span>
#include <string>
#include <unordered_map>
#include <vector>

#include "bridge/bridge_status_generated.h"
#include "bridge/topics.h"
#include "talOS/configuration/config_parser.h"
#include "talOS/driver_station/driver_station.h"
#include "talOS/hardware/config.h"
#include "talOS/hardware/gateway.h"
#include "talOS/hardware/messages.h"
#include "talOS/hardware/packet.h"
#include "talOS/introspection/names.h"
#include "talOS/introspection/registry.h"
#include "talOS/ipc/publisher.h"
#include "talOS/ipc/subscriber.h"
#include "talOS/systemcore/ds_adapter.h"
#include "talOS/systemcore/hal_interface.h"

namespace talos::systemcore {
namespace {

constexpr const char* kUncommissionedToml = R"(
[robot]
name = "systemcore_uncomm"
period_us = 20000
command_timeout_us = 100000
commissioned = false
hardware_node = "//talOS/systemcore:hardware_node"

[subsystems.drivetrain]
period_us = 20000

[subsystems.drivetrain.motors.front_left_drive]
type = "TalonFX"
bus = "can_s0"
can_id = 0

[subsystems.drivetrain.sensors.front_left_encoder]
type = "CANcoder"
bus = "can_s0"
can_id = 2

[subsystems.drivetrain.sensors.drivetrain_imu]
type = "Pigeon2"
bus = "can_s0"
can_id = 0
)";

constexpr const char* kCommissionedTwoSubsystemsToml = R"(
[robot]
name = "systemcore_comm"
period_us = 20000
command_timeout_us = 100000
commissioned = true
hardware_node = "//talOS/systemcore:hardware_node"

[subsystems.drivetrain]
period_us = 20000

[subsystems.drivetrain.motors.front_left_drive]
type = "TalonFX"
bus = "can_s0"
can_id = 0
max_voltage = 12.0

[subsystems.drivetrain.sensors.front_left_encoder]
type = "CANcoder"
bus = "can_s0"
can_id = 2

[subsystems.drivetrain.sensors.drivetrain_imu]
type = "Pigeon2"
bus = "can_s0"
can_id = 0

[subsystems.intake]
period_us = 20000

[subsystems.intake.motors.roller]
type = "TalonFX"
bus = "can_s0"
can_id = 10
max_voltage = 12.0
)";

class FakeBackend final : public hardware::Backend {
 public:
  bool Configure(const hardware::Config& cfg) override {
    ++configure_calls;
    configured_config = cfg;
    return configure_ok;
  }

  bool Read(hardware::State& s) override {
    ++read_calls;
    s.health.valid = battery_valid;
    s.health.battery_v = battery_v;
    s.health.brownout = brownout;
    if (s.health.can_bus_count > 0 &&
        s.health.can_bus_index < can_bus_samples.size() &&
        can_bus_samples[s.health.can_bus_index].read_state !=
            hardware::CanBusReadState::kNone) {
      s.health.can_bus = can_bus_samples[s.health.can_bus_index];
    }
    for (std::size_t i = 0; i < s.motor_count; ++i) {
      const uint16_t id = s.motors[i].id;
      const auto it = motor_samples.find(id);
      if (it != motor_samples.end()) {
        s.motors[i] = it->second;
        s.motors[i].id = id;
      } else {
        s.motors[i].valid = true;
        s.motors[i].position_age_us = 1000;
        s.motors[i].velocity_age_us = 1000;
      }
    }
    for (std::size_t i = 0; i < s.sensor_count; ++i) {
      const uint16_t id = s.sensors[i].id;
      const auto it = sensor_samples.find(id);
      if (it != sensor_samples.end()) {
        s.sensors[i] = it->second;
        s.sensors[i].id = id;
      } else {
        s.sensors[i].valid = true;
        s.sensors[i].position_age_us = 1000;
        s.sensors[i].velocity_age_us = 1000;
      }
    }
    return read_ok;
  }

  bool Apply(std::span<const hardware::MotorRequest> requests) override {
    ++apply_calls;
    last_applied.assign(requests.begin(), requests.end());
    return apply_ok;
  }

  std::span<const uint16_t> ApplyFailedDevices() const override { return {}; }

  void Neutral() override {
    ++neutral_calls;
    neutral_since_apply = true;
  }

  hardware::BackendHealth Health() const override { return health; }

  bool configure_ok{true};
  bool read_ok{true};
  bool apply_ok{true};
  bool battery_valid{true};
  double battery_v{12.6};
  bool brownout{false};
  int configure_calls{0};
  int read_calls{0};
  int apply_calls{0};
  int neutral_calls{0};
  bool neutral_since_apply{false};
  hardware::Config configured_config{};
  std::vector<hardware::MotorRequest> last_applied;
  std::unordered_map<uint16_t, hardware::MotorSample> motor_samples;
  std::unordered_map<uint16_t, hardware::SensorSample> sensor_samples;
  std::array<hardware::CanBusSample, hardware::kMaxCanBuses> can_bus_samples{};
  hardware::BackendHealth health{};
};

class FakeSystemCoreHal final : public SystemCoreHal {
 public:
  void SetCanS2FdEnabled(bool enabled) noexcept override {
    can_s2_fd_enabled = enabled;
    ++set_can_s2_fd_calls;
    set_can_s2_fd_before_init = (init_calls == 0);
    set_can_s2_fd_before_configure = (fake_backend.configure_calls == 0);
  }

  bool Init(std::string* error_out) override {
    if (fail_init) {
      if (error_out != nullptr) *error_out = "injected init failure";
      return false;
    }
    ++init_calls;
    return true;
  }

  bool PollDriverStation(RawDsSnapshot& out) override {
    ++poll_ds_calls;
    out = next_ds;
    return true;
  }

  hardware::Backend& backend() override { return fake_backend; }

  void Shutdown() override { ++shutdown_calls; }

  bool fail_init{false};
  bool can_s2_fd_enabled{false};
  bool set_can_s2_fd_before_init{false};
  bool set_can_s2_fd_before_configure{false};
  int set_can_s2_fd_calls{0};
  int init_calls{0};
  int poll_ds_calls{0};
  int shutdown_calls{0};
  RawDsSnapshot next_ds{};
  FakeBackend fake_backend;
};

void PublishMotorRequest(ipc::Publisher<hardware::Packet>& pub,
                         const hardware::State& observed_state,
                         uint16_t motor_id, hardware::Mode mode,
                         double demand) {
  hardware::Command req{};
  req.config_id = observed_state.config_id;
  req.boot_id = observed_state.boot_id;
  req.epoch = observed_state.epoch;
  req.observed_time_us = observed_state.sample_time_us;
  req.count = 1;
  req.motors[0].id = motor_id;
  req.motors[0].mode = mode;
  req.motors[0].demand = demand;
  hardware::Packet pkt{};
  pkt.size = static_cast<uint32_t>(hardware::Encode(req, pkt.data));
  ASSERT_GT(pkt.size, 0u);
  pub.write(pkt);
}

// REQ-CONTRACT-03, REQ-DEV-34
TEST(SystemCoreNodeTest, DescribeMatchesHardwareBridgeContractWithoutInit) {
  auto cfg = config::ParseRobotConfigString(kUncommissionedToml);
  auto fake = std::make_unique<FakeSystemCoreHal>();
  FakeSystemCoreHal* fake_ptr = fake.get();

  SystemCoreNode node{std::move(cfg), std::move(fake)};
  const introspect::Description desc = node.Describe();

  EXPECT_EQ(fake_ptr->init_calls, 0);
  EXPECT_EQ(fake_ptr->fake_backend.configure_calls, 0);
  EXPECT_EQ(desc.name, introspect::naming::kHardwareBridgeNode);
  EXPECT_EQ(desc.target, kNodeTarget);

  bool has_state = false;
  bool has_command_ext = false;
  bool has_ds = false;
  bool has_status = false;
  bool has_drive_req = false;
  for (const auto& s : desc.sources) {
    if (s.name == hardware::kStateTopic &&
        s.kind == event::SourceKind::SENDER) {
      has_state = true;
    }
    if (s.name == hardware::kCommandTopic &&
        s.kind == event::SourceKind::SENDER &&
        (s.flags & introspect::naming::kSourceFlagExternal) != 0) {
      has_command_ext = true;
    }
    if (s.name == hardware::kDriverStationTopic &&
        s.kind == event::SourceKind::SENDER) {
      has_ds = true;
    }
    if (s.name == bridge::topics::kStatus &&
        s.kind == event::SourceKind::SENDER) {
      has_status = true;
    }
    if (s.name == "/hw/request/drivetrain" &&
        s.kind == event::SourceKind::FETCHER) {
      has_drive_req = true;
    }
  }
  EXPECT_TRUE(has_state);
  EXPECT_TRUE(has_command_ext);
  EXPECT_TRUE(has_ds);
  EXPECT_TRUE(has_status);
  EXPECT_TRUE(has_drive_req);
}

// REQ-SAFE-02, REQ-SAFE-10, REQ-OPS-06
TEST(SystemCoreNodeTest, UncommissionedRobotBlocksActuationAndReportsFeedback) {
  auto cfg = config::ParseRobotConfigString(kUncommissionedToml);
  const uint16_t motor_id = cfg.hardware.motors.at(0).id;
  const uint16_t encoder_id = cfg.hardware.sensors.at(0).id;
  const uint16_t gyro_id = cfg.hardware.sensors.at(1).id;
  auto fake = std::make_unique<FakeSystemCoreHal>();
  FakeSystemCoreHal* fake_ptr = fake.get();

  fake_ptr->next_ds.ds_attached = true;
  fake_ptr->next_ds.enabled = true;
  fake_ptr->next_ds.outputs_enabled = true;
  fake_ptr->next_ds.robot_mode = RobotMode2027::kTeleoperated;
  fake_ptr->next_ds.joysticks[0].connected = true;
  fake_ptr->next_ds.joysticks[0].available_axes_mask = 0b11u;
  fake_ptr->next_ds.joysticks[0].axes[0] = 0.75f;
  fake_ptr->next_ds.joysticks[0].available_buttons_mask = 0b1111u;
  fake_ptr->next_ds.joysticks[0].buttons = 0b0101u;
  fake_ptr->next_ds.joysticks[0].available_povs_mask = 0b1u;
  fake_ptr->next_ds.joysticks[0].pov_bitmasks[0] = kPovBitRight;

  fake_ptr->fake_backend.motor_samples[motor_id] = hardware::MotorSample{
      .id = motor_id,
      .valid = true,
      .position_rot = 12.345,
      .velocity_rps = 3.25,
      .position_age_us = 1500,
      .velocity_age_us = 1500,
  };
  fake_ptr->fake_backend.sensor_samples[encoder_id] = hardware::SensorSample{
      .id = encoder_id,
      .valid = true,
      .position_rot = 0.25,
      .velocity_rps = 0.5,
      .position_age_us = 1000,
      .velocity_age_us = 1000,
  };
  fake_ptr->fake_backend.sensor_samples[gyro_id] = hardware::SensorSample{
      .id = gyro_id,
      .valid = true,
      .position_rot = 0.125,
      .velocity_rps = -0.25,
      .position_age_us = 1200,
      .velocity_age_us = 1200,
      .pitch_rot = 0.01,
      .roll_rot = -0.02,
  };

  SystemCoreNode node{std::move(cfg), std::move(fake),
                      SystemCoreNodeOptions{.session_id = 777}};
  ASSERT_TRUE(node.Open());
  EXPECT_EQ(fake_ptr->fake_backend.configure_calls, 1);

  ipc::Publisher<hardware::Packet> req_pub{"/hw/request/drivetrain"};
  node.Tick(50'000);
  PublishMotorRequest(req_pub, node.last_state(), motor_id,
                      hardware::Mode::kVoltage, 6.0);
  node.Tick(70'000);

  // Configure must run only once in Open(), never again in Tick().
  EXPECT_EQ(fake_ptr->fake_backend.configure_calls, 1);
  // Uncommissioned config must NEVER reach Backend::Apply().
  EXPECT_EQ(fake_ptr->fake_backend.apply_calls, 0);
  EXPECT_GE(fake_ptr->fake_backend.neutral_calls, 2);
  EXPECT_EQ(node.commands_accepted(), 0u);
  EXPECT_EQ(node.last_state().flags & hardware::StateFlags::kCommandActive, 0u);
  EXPECT_DOUBLE_EQ(node.last_state().motors[0].position_rot, 12.345);
  EXPECT_DOUBLE_EQ(node.last_state().sensors[0].position_rot, 0.25);
  EXPECT_NEAR(node.last_state().sensors[1].pitch_rot, 0.01, 1e-6);

  const bridge::BridgeStatus status = node.Status(70'000);
  EXPECT_TRUE(status.configured());
  EXPECT_FALSE(status.commissioned());
  EXPECT_TRUE(status.alert_error_uncommissioned());
  EXPECT_FALSE(status.alert_error_motor_fault());
  EXPECT_FALSE(status.alert_warning_sensor_fault());

  node.Close();
  EXPECT_EQ(fake_ptr->shutdown_calls, 1);
}

// REQ-SAFE-01, REQ-SAFE-02, REQ-SAFE-06
TEST(SystemCoreNodeTest,
     CommissionedDrivesWhenEnabledAndStopsImmediatelyOnDisableEstopAndOsLatch) {
  auto cfg = config::ParseRobotConfigString(kCommissionedTwoSubsystemsToml);
  const uint16_t drive_id = cfg.hardware.motors.at(0).id;
  auto fake = std::make_unique<FakeSystemCoreHal>();
  FakeSystemCoreHal* fake_ptr = fake.get();

  fake_ptr->next_ds.ds_attached = true;
  fake_ptr->next_ds.enabled = true;
  fake_ptr->next_ds.outputs_enabled = true;
  fake_ptr->next_ds.robot_mode = RobotMode2027::kTeleoperated;

  SystemCoreNode node{std::move(cfg), std::move(fake),
                      SystemCoreNodeOptions{.session_id = 778}};
  ASSERT_TRUE(node.Open());

  ipc::Publisher<hardware::Packet> drive_pub{"/hw/request/drivetrain"};

  // Tick 1 establishes enabled epoch and publishes State.
  node.Tick(100'000);
  const hardware::State enabled_state = node.last_state();
  EXPECT_NE(enabled_state.flags & hardware::StateFlags::kConfigured, 0u);
  EXPECT_NE(enabled_state.flags & hardware::StateFlags::kEnabled, 0u);

  // Tick 2 accepts a valid request matching epoch & drives the motor.
  PublishMotorRequest(drive_pub, enabled_state, drive_id,
                      hardware::Mode::kVoltage, 4.5);
  node.Tick(120'000);
  EXPECT_EQ(node.commands_accepted(), 1u);
  EXPECT_EQ(fake_ptr->fake_backend.apply_calls, 1);
  ASSERT_EQ(fake_ptr->fake_backend.last_applied.size(), 2u);
  EXPECT_EQ(fake_ptr->fake_backend.last_applied[0].mode,
            hardware::Mode::kVoltage);
  EXPECT_DOUBLE_EQ(fake_ptr->fake_backend.last_applied[0].demand, 4.5);
  EXPECT_EQ(fake_ptr->fake_backend.last_applied[1].mode,
            hardware::Mode::kNeutral);
  EXPECT_NE(node.last_state().flags & hardware::StateFlags::kCommandActive, 0u);
  EXPECT_TRUE(node.Status(120'000).commissioned());
  EXPECT_FALSE(node.Status(120'000).alert_error_uncommissioned());

  // DS disable must immediately neutralize and bump epoch; stale request must
  // NOT drive.
  const int neutral_before_disable = fake_ptr->fake_backend.neutral_calls;
  const int apply_before_disable = fake_ptr->fake_backend.apply_calls;
  fake_ptr->next_ds.enabled = false;
  PublishMotorRequest(drive_pub, enabled_state, drive_id,
                      hardware::Mode::kVoltage, 6.0);
  node.Tick(140'000);
  EXPECT_GT(fake_ptr->fake_backend.neutral_calls, neutral_before_disable);
  EXPECT_EQ(fake_ptr->fake_backend.apply_calls, apply_before_disable);
  EXPECT_GT(node.last_state().epoch, enabled_state.epoch);
  EXPECT_EQ(node.last_state().flags & hardware::StateFlags::kEnabled, 0u);
  EXPECT_EQ(node.last_state().flags & hardware::StateFlags::kCommandActive, 0u);

  // OS /dev/mrccan/enabledro false (outputs_enabled == false) must block drive
  // even when DS enabled bit is true.
  fake_ptr->next_ds.enabled = true;
  fake_ptr->next_ds.outputs_enabled = false;
  node.Tick(160'000);
  PublishMotorRequest(drive_pub, node.last_state(), drive_id,
                      hardware::Mode::kVoltage, 3.0);
  node.Tick(180'000);
  EXPECT_EQ(fake_ptr->fake_backend.apply_calls, apply_before_disable);
  EXPECT_EQ(node.last_state().flags & hardware::StateFlags::kEnabled, 0u);

  // Re-enable cleanly, drive, then assert E-stop neutralizes immediately.
  fake_ptr->next_ds.outputs_enabled = true;
  node.Tick(200'000);
  PublishMotorRequest(drive_pub, node.last_state(), drive_id,
                      hardware::Mode::kVoltage, 2.0);
  node.Tick(220'000);
  EXPECT_EQ(fake_ptr->fake_backend.apply_calls, apply_before_disable + 1);

  const int neutral_before_estop = fake_ptr->fake_backend.neutral_calls;
  fake_ptr->next_ds.estop = true;
  node.Tick(240'000);
  EXPECT_GT(fake_ptr->fake_backend.neutral_calls, neutral_before_estop);
  EXPECT_EQ(node.last_state().flags & hardware::StateFlags::kEnabled, 0u);
  EXPECT_EQ(node.last_state().flags & hardware::StateFlags::kCommandActive, 0u);

  node.Close();
}

// REQ-SAFE-03, REQ-SAFE-04, REQ-SAFE-07
TEST(SystemCoreNodeTest,
     EnforcesSubsystemOwnershipOwnerTimeoutOutOfBoundsAndNaN) {
  auto cfg = config::ParseRobotConfigString(kCommissionedTwoSubsystemsToml);
  const uint16_t drive_id = cfg.hardware.motors.at(0).id;
  const uint16_t roller_id = cfg.hardware.motors.at(1).id;
  auto fake = std::make_unique<FakeSystemCoreHal>();
  FakeSystemCoreHal* fake_ptr = fake.get();

  fake_ptr->next_ds.ds_attached = true;
  fake_ptr->next_ds.enabled = true;
  fake_ptr->next_ds.outputs_enabled = true;
  fake_ptr->next_ds.robot_mode = RobotMode2027::kTeleoperated;

  SystemCoreNode node{std::move(cfg), std::move(fake),
                      SystemCoreNodeOptions{.session_id = 779}};
  ASSERT_TRUE(node.Open());

  ipc::Publisher<hardware::Packet> drive_pub{"/hw/request/drivetrain"};
  ipc::Publisher<hardware::Packet> intake_pub{"/hw/request/intake"};

  node.Tick(100'000);

  // Cross-subsystem ownership violation: intake trying to drive drivetrain's
  // motor must be rejected and counted.
  PublishMotorRequest(intake_pub, node.last_state(), drive_id,
                      hardware::Mode::kVoltage, 5.0);
  node.Tick(120'000);
  EXPECT_EQ(node.ownership_rejected(), 1u);
  EXPECT_EQ(fake_ptr->fake_backend.apply_calls, 0);

  // Out-of-bounds voltage (> max_voltage 12 V) must be neutralized by Gateway.
  PublishMotorRequest(intake_pub, node.last_state(), roller_id,
                      hardware::Mode::kVoltage, 24.0);
  node.Tick(140'000);
  EXPECT_EQ(fake_ptr->fake_backend.apply_calls, 1);
  ASSERT_EQ(fake_ptr->fake_backend.last_applied.size(), 2u);
  EXPECT_EQ(fake_ptr->fake_backend.last_applied[1].mode,
            hardware::Mode::kNeutral);
  EXPECT_GE(node.Status(140'000).gateway_neutralized_motor_count(), 1u);

  // Valid drive on drivetrain, then silence past OwnerTimeoutUs neutralizes
  // immediately.
  PublishMotorRequest(drive_pub, node.last_state(), drive_id,
                      hardware::Mode::kVoltage, 3.0);
  node.Tick(160'000);
  EXPECT_EQ(fake_ptr->fake_backend.last_applied[0].mode,
            hardware::Mode::kVoltage);

  // Advance at 20 ms ticks past OwnerTimeoutUs (50 ms for 20 ms period /
  // 100 ms command timeout) while still inside command_timeout_us: merged
  // command immediately applies neutral and raises owner-timeout warning.
  node.Tick(180'000);
  node.Tick(200'000);
  node.Tick(220'000);
  EXPECT_EQ(fake_ptr->fake_backend.last_applied[0].mode,
            hardware::Mode::kNeutral);
  EXPECT_TRUE(node.Status(220'000).alert_warning_owner_timed_out());

  // Non-finite feedback fails closed into motor_fault_mask / sensor_fault_mask.
  fake_ptr->fake_backend.motor_samples[drive_id] = hardware::MotorSample{
      .id = drive_id,
      .valid = true,
      .position_rot = std::numeric_limits<double>::quiet_NaN(),
      .velocity_rps = 0.0,
      .position_age_us = 1000,
      .velocity_age_us = 1000,
  };
  node.Tick(240'000);
  EXPECT_FALSE(node.last_state().motors[0].valid);
  EXPECT_TRUE(node.Status(240'000).alert_error_motor_fault());
  EXPECT_EQ(node.Status(240'000).motor_fault_mask() & 1u, 1u);

  node.Close();
}

// REQ-SAFE-02
TEST(SystemCoreNodeTest, HalInitFailureReturnsFalseAndNeverOpens) {
  auto cfg = config::ParseRobotConfigString(kUncommissionedToml);
  auto fake = std::make_unique<FakeSystemCoreHal>();
  fake->fail_init = true;

  SystemCoreNode node{std::move(cfg), std::move(fake)};
  EXPECT_FALSE(node.Open());
  node.Tick(10'000);
  EXPECT_EQ(node.states_published(), 0u);
  EXPECT_EQ(node.ds_packets_published(), 0u);
}

// REQ-DEV-34
TEST(SystemCoreNodeTest, PropagatesSystemCoreCanS2FdBeforeInitAndConfigure) {
  const std::string toml = R"(
[robot]
name = "systemcore_fd"
period_us = 20000
command_timeout_us = 100000
commissioned = false
systemcore_can_s2_fd = true
hardware_node = "//talOS/systemcore:hardware_node"

[subsystems.drivetrain]
period_us = 20000

[subsystems.drivetrain.motors.front_left_drive]
type = "TalonFX"
bus = "can_s2"
can_id = 0
)";
  auto cfg = config::ParseRobotConfigString(toml);
  ASSERT_TRUE(cfg.systemcore_can_s2_fd);
  auto fake = std::make_unique<FakeSystemCoreHal>();
  FakeSystemCoreHal* fake_ptr = fake.get();

  SystemCoreNode node{std::move(cfg), std::move(fake)};
  ASSERT_TRUE(node.Open());
  EXPECT_EQ(fake_ptr->set_can_s2_fd_calls, 1);
  EXPECT_TRUE(fake_ptr->can_s2_fd_enabled);
  EXPECT_TRUE(fake_ptr->set_can_s2_fd_before_init);
  EXPECT_TRUE(fake_ptr->set_can_s2_fd_before_configure);
  node.Close();
}

// REQ-SAFE-11, REQ-DEV-34
TEST(SystemCoreNodeTest, ReportsCanBusStatusAndUnreadAlertInBridgeStatus) {
  const std::string toml = R"(
[robot]
name = "systemcore_can_status"
period_us = 20000
command_timeout_us = 100000
commissioned = false
hardware_node = "//talOS/systemcore:hardware_node"

[subsystems.drivetrain]
period_us = 20000

[subsystems.drivetrain.motors.front_left_drive]
type = "TalonFX"
bus = "can_s2"
can_id = 0
)";
  auto cfg = config::ParseRobotConfigString(toml);
  auto fake = std::make_unique<FakeSystemCoreHal>();
  FakeSystemCoreHal* fake_ptr = fake.get();
  fake_ptr->fake_backend.can_bus_samples[0] = hardware::CanBusSample{
      .utilization_frac = 0.28f,
      .bus_off_count = 1,
      .transmit_buffer_full_count = 2,
      .read_failure_count = 0,
      .receive_error_count = 3,
      .transmit_error_count = 4,
      .read_state = hardware::CanBusReadState::kOk,
  };

  SystemCoreNode node{std::move(cfg), std::move(fake)};
  ASSERT_TRUE(node.Open());
  node.Tick(20'000);

  const bridge::BridgeStatus ok_status = node.Status(20'000);
  EXPECT_EQ(ok_status.can_bus_count(), 1u);
  EXPECT_FALSE(ok_status.alert_warning_can_bus_unread());
  const auto& bus0 = *ok_status.can_buses()->Get(0);
  EXPECT_EQ(bus0.read_state(), bridge::CanBusReadState::OK);
  EXPECT_FLOAT_EQ(bus0.utilization_frac(), 0.28f);
  EXPECT_EQ(bus0.bus_off_count(), 1u);
  EXPECT_EQ(bus0.transmit_buffer_full_count(), 2u);
  EXPECT_EQ(bus0.receive_error_count(), 3u);
  EXPECT_EQ(bus0.transmit_error_count(), 4u);

  // Stale/failed bus reading raises alert_warning_can_bus_unread.
  fake_ptr->fake_backend.can_bus_samples[0].read_state =
      hardware::CanBusReadState::kStale;
  fake_ptr->fake_backend.can_bus_samples[0].read_failure_count = 1;
  node.Tick(40'000);
  const bridge::BridgeStatus stale_status = node.Status(40'000);
  EXPECT_EQ(stale_status.can_bus_count(), 1u);
  EXPECT_TRUE(stale_status.alert_warning_can_bus_unread());
  EXPECT_EQ(stale_status.can_buses()->Get(0)->read_state(),
            bridge::CanBusReadState::STALE);
  EXPECT_EQ(stale_status.can_buses()->Get(0)->read_failure_count(), 1u);

  node.Close();
}

}  // namespace
}  // namespace talos::systemcore
