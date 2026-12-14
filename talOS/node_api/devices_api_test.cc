// C ABI tests for devices, motor modes, feedforward validation, sample times,
// freshness, and hardware slot indices.

#include <gtest/gtest.h>

#include <cstdint>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

#include "talOS/node_api/node_api.h"
#include "talOS/node_api/node_api_test_support.h"

namespace {

using talos::node_api::testing::kMs;
using talos::node_api::testing::kRobotToml;
using talos::node_api::testing::NodeApi;

// --- devices -------------------------------------------------------------

struct Roller {
  TalosNode* node = nullptr;
  int64_t wheel = -1;
  int64_t beam = -1;
  int32_t enabled = -1;
};

int32_t BuildRoller(TalosNode* node, void* user) {
  auto& r = *static_cast<Roller*>(user);
  r.node = node;
  r.wheel = talos_device(node, TALOS_DEVICE_MOTOR, "wheel");
  r.beam = talos_device(node, TALOS_DEVICE_DIGITAL_INPUT, "beam");
  if (r.wheel < 0 || r.beam < 0) return 1;
  if (talos_allow_untargeted_outputs(node) != TALOS_OK) return 1;
  return talos_node_set_update(
      node,
      [](void* u) -> int32_t {
        auto& roller = *static_cast<Roller*>(u);
        roller.enabled = talos_robot_enabled(roller.node);
        TalosSample beam{};
        if (talos_digital_input_sample(roller.node, roller.beam, &beam) != 0) {
          return 1;
        }
        if (beam.value) return 0;  // unset: neutral
        return talos_motor_set(roller.node, roller.wheel, TALOS_MODE_VELOCITY,
                               12.0, 0.5, 1);
      },
      &r);
}

// REQ-SAFE-42: through the C ABI, a node that opted out in its factory
// drives on robot_enabled alone, and the opt-out after construction is
// TALOS_ERR.
TEST_F(NodeApi, DevicesCommandOnlyWhenEnabled) {
  Roller roller;
  TalosNode* node = talos_sim_add(sim_, "roller", &BuildRoller, &roller);
  ASSERT_NE(node, nullptr) << talos_last_error();
  // The opt-out is the factory's alone.
  EXPECT_EQ(talos_allow_untargeted_outputs(node), TALOS_ERR);
  TalosSimHardware* hw = talos_sim_hardware_create(sim_);
  ASSERT_NE(hw, nullptr) << talos_last_error();
  ASSERT_EQ(talos_sim_hardware_set_motor(hw, "roller", "wheel", 3.0, 1.5, 0, 0,
                                         0, 0, 0),
            TALOS_OK);

  ASSERT_EQ(talos_sim_step(sim_, 30 * kMs), TALOS_OK) << talos_last_error();
  TalosMotorRequest request{};
  ASSERT_EQ(talos_sim_hardware_motor_request(hw, "roller", "wheel", &request),
            TALOS_OK);
  EXPECT_EQ(roller.enabled, 0);
  EXPECT_EQ(request.mode, TALOS_MODE_NEUTRAL);

  TalosSample wheel{};
  ASSERT_EQ(talos_motor_sample(node, roller.wheel, &wheel), TALOS_OK);
  EXPECT_EQ(wheel.valid, 1);
  EXPECT_DOUBLE_EQ(wheel.position, 3.0);
  EXPECT_DOUBLE_EQ(wheel.velocity, 1.5);
  EXPECT_EQ(wheel.forward_limit, 0);
  EXPECT_EQ(wheel.reverse_limit, 0);

  ASSERT_EQ(talos_sim_hardware_set_limit_switches(hw, "roller", "wheel", 1, 0),
            TALOS_OK);
  ASSERT_EQ(talos_sim_step(sim_, 20 * kMs), TALOS_OK) << talos_last_error();
  ASSERT_EQ(talos_motor_sample(node, roller.wheel, &wheel), TALOS_OK);
  EXPECT_EQ(wheel.forward_limit, 1);
  EXPECT_EQ(wheel.reverse_limit, 0);

  ASSERT_EQ(talos_sim_hardware_set_limit_switches(hw, "roller", "wheel", 0, 1),
            TALOS_OK);
  ASSERT_EQ(talos_sim_step(sim_, 20 * kMs), TALOS_OK) << talos_last_error();
  ASSERT_EQ(talos_motor_sample(node, roller.wheel, &wheel), TALOS_OK);
  EXPECT_EQ(wheel.forward_limit, 0);
  EXPECT_EQ(wheel.reverse_limit, 1);

  ASSERT_EQ(talos_sim_hardware_set_connected(hw, "roller", "wheel", 0),
            TALOS_OK);
  ASSERT_EQ(talos_sim_step(sim_, 20 * kMs), TALOS_OK) << talos_last_error();
  ASSERT_EQ(talos_motor_sample(node, roller.wheel, &wheel), TALOS_OK);
  EXPECT_EQ(wheel.valid, 0);
  EXPECT_EQ(wheel.forward_limit, 0);
  EXPECT_EQ(wheel.reverse_limit, 0);

  ASSERT_EQ(talos_sim_hardware_set_connected(hw, "roller", "wheel", 1),
            TALOS_OK);
  ASSERT_EQ(talos_sim_hardware_set_limit_switches(hw, "roller", "wheel", 0, 0),
            TALOS_OK);

  ASSERT_EQ(talos_sim_hardware_enable(hw, 1), TALOS_OK);
  ASSERT_EQ(talos_sim_step(sim_, 30 * kMs), TALOS_OK) << talos_last_error();
  ASSERT_EQ(talos_sim_hardware_motor_request(hw, "roller", "wheel", &request),
            TALOS_OK);
  EXPECT_EQ(roller.enabled, 1);
  EXPECT_EQ(request.mode, TALOS_MODE_VELOCITY);
  EXPECT_DOUBLE_EQ(request.demand, 12.0);
  EXPECT_DOUBLE_EQ(request.ff_volts, 0.5);
  EXPECT_EQ(request.slot, 1);

  ASSERT_EQ(talos_sim_hardware_set_digital_input(hw, "roller", "beam", 1),
            TALOS_OK);
  ASSERT_EQ(talos_sim_step(sim_, 30 * kMs), TALOS_OK) << talos_last_error();
  ASSERT_EQ(talos_sim_hardware_motor_request(hw, "roller", "wheel", &request),
            TALOS_OK);
  EXPECT_EQ(request.mode, TALOS_MODE_NEUTRAL);
  talos_sim_hardware_destroy(hw);
}

// REQ-CONTRACT-34: before any valid sample, Motor, CANcoder, Encoder and Gyro
// read 0.0; across disconnect and stale link, each holds its last valid
// position/yaw through any rezero offset while rates and efforts read 0.0.
TEST(NodeApiDevices, InvalidAndStaleSamplesHoldPositionAndZeroRatesAndEfforts) {
  constexpr const char* kDevicesToml = R"(
[robot]
period_us = 10000
command_timeout_us = 100000

[subsystems.mech.motors.wheel]
can_id = 1
[subsystems.mech.sensors.cc]
type = "CANcoder"
can_id = 2
[subsystems.mech.sensors.gyro]
type = "Pigeon2"
can_id = 3
[subsystems.mech.encoders.enc]
type = "DutyCycleEncoder"
dio = 2
)";
  struct Handles {
    int64_t wheel = -1;
    int64_t cc = -1;
    int64_t gyro = -1;
    int64_t enc = -1;
  };
  auto build = [](TalosNode* node, void* user) -> int32_t {
    auto& h = *static_cast<Handles*>(user);
    h.wheel = talos_device(node, TALOS_DEVICE_MOTOR, "wheel");
    h.cc = talos_device(node, TALOS_DEVICE_CANCODER, "cc");
    h.gyro = talos_device(node, TALOS_DEVICE_GYRO, "gyro");
    h.enc = talos_device(node, TALOS_DEVICE_ENCODER, "enc");
    if (h.wheel < 0 || h.cc < 0 || h.gyro < 0 || h.enc < 0) return 1;
    return 0;
  };

  TalosSim* sim = talos_sim_from_toml(kDevicesToml);
  ASSERT_NE(sim, nullptr) << talos_last_error();
  Handles h;
  TalosNode* node = talos_sim_add(sim, "mech", build, &h);
  ASSERT_NE(node, nullptr) << talos_last_error();

  // Before the first valid sample: valid == 0 and all reads are 0.0.
  ASSERT_EQ(talos_sim_step(sim, 20 * kMs), TALOS_OK) << talos_last_error();
  TalosSample wheel{}, cc{}, gyro{}, enc{};
  ASSERT_EQ(talos_motor_sample(node, h.wheel, &wheel), TALOS_OK);
  ASSERT_EQ(talos_sensor_sample(node, h.cc, &cc), TALOS_OK);
  ASSERT_EQ(talos_sensor_sample(node, h.gyro, &gyro), TALOS_OK);
  ASSERT_EQ(talos_encoder_sample(node, h.enc, &enc), TALOS_OK);
  for (const TalosSample* s : {&wheel, &cc, &gyro, &enc}) {
    EXPECT_EQ(s->valid, 0);
    EXPECT_EQ(s->position, 0.0);
    EXPECT_EQ(s->velocity, 0.0);
  }
  EXPECT_EQ(wheel.voltage, 0.0);
  EXPECT_EQ(wheel.current, 0.0);
  EXPECT_EQ(wheel.supply_current_a, 0.0);

  // Establish live samples and rezero Motor and Gyro.
  TalosSimHardware* hw = talos_sim_hardware_create(sim);
  ASSERT_NE(hw, nullptr) << talos_last_error();
  ASSERT_EQ(talos_sim_hardware_set_motor(hw, "mech", "wheel", 3.0, 2.0, 0, 0,
                                         40.0, 18.0, 30.0),
            TALOS_OK);
  ASSERT_EQ(talos_sim_hardware_set_cancoder(hw, "mech", "cc", 0.2, 0.3, 0, 0),
            TALOS_OK);
  ASSERT_EQ(talos_sim_hardware_set_gyro(hw, "mech", "gyro", 0.25, -0.5, 0, 0),
            TALOS_OK);
  ASSERT_EQ(talos_sim_hardware_set_encoder(hw, "mech", "enc", 0.4, 0.6),
            TALOS_OK);
  ASSERT_EQ(talos_sim_step(sim, 20 * kMs), TALOS_OK) << talos_last_error();

  // SimHardware::set_motor leaves MotorSample::voltage at 0.0; patch the
  // latest encoded /hw/state packet so the live sample carries a non-zero
  // voltage (11.5 V) before disconnect or staleness, proving voltage -> 0.0
  // is not tautological.
  auto publish_live_motor_voltage = [&](double expected_pos,
                                        double expected_vel, double voltage) {
    constexpr uint32_t kPacketSize = 1436;
    constexpr size_t kWire = 4;  // uint32_t size prefix in hardware::Packet
    std::vector<uint8_t> packet(kPacketSize);
    ASSERT_EQ(
        talos_sim_latest_raw(sim, "/hw/state", packet.data(), kPacketSize), 1);
    uint32_t wire_size = 0;
    std::memcpy(&wire_size, packet.data(), sizeof wire_size);
    ASSERT_GE(wire_size, 78u + 37u);
    ASSERT_LE(wire_size, kPacketSize - kWire);
    const uint8_t motor_count = packet[kWire + 70];
    ASSERT_EQ(motor_count, 1u);
    ASSERT_EQ(packet[kWire + 78 + 2], 1u);  // motors[0].valid
    double pos = 0;
    double vel = 0;
    std::memcpy(&pos, packet.data() + kWire + 78 + 3, sizeof pos);
    std::memcpy(&vel, packet.data() + kWire + 78 + 11, sizeof vel);
    ASSERT_DOUBLE_EQ(pos, expected_pos);
    ASSERT_DOUBLE_EQ(vel, expected_vel);
    uint64_t sample_time_us = 0;
    uint64_t sequence = 0;
    std::memcpy(&sample_time_us, packet.data() + kWire + 24,
                sizeof sample_time_us);
    std::memcpy(&sequence, packet.data() + kWire + 48, sizeof sequence);
    sample_time_us += 1000;
    ++sequence;
    std::memcpy(packet.data() + kWire + 24, &sample_time_us,
                sizeof sample_time_us);
    std::memcpy(packet.data() + kWire + 48, &sequence, sizeof sequence);
    const auto mv = static_cast<int16_t>(voltage * 1000.0);
    std::memcpy(packet.data() + kWire + 78 + 19, &mv, sizeof mv);
    ASSERT_EQ(talos_sim_hardware_lose_states(hw, 1), TALOS_OK);
    ASSERT_EQ(
        talos_sim_publish_raw(sim, "/hw/state", packet.data(), kPacketSize),
        TALOS_OK)
        << talos_last_error();
    ASSERT_EQ(talos_sim_step(sim, 10 * kMs), TALOS_OK) << talos_last_error();
  };

  ASSERT_EQ(talos_motor_rezero(node, h.wheel, 1.0), TALOS_OK);
  ASSERT_EQ(talos_gyro_rezero(node, h.gyro, 0.0), TALOS_OK);
  ASSERT_EQ(talos_motor_zeroed(node, h.wheel), 1);
  ASSERT_EQ(talos_gyro_zeroed(node, h.gyro), 1);
  publish_live_motor_voltage(3.0, 2.0, 11.5);

  ASSERT_EQ(talos_motor_sample(node, h.wheel, &wheel), TALOS_OK);
  ASSERT_EQ(talos_sensor_sample(node, h.cc, &cc), TALOS_OK);
  ASSERT_EQ(talos_sensor_sample(node, h.gyro, &gyro), TALOS_OK);
  ASSERT_EQ(talos_encoder_sample(node, h.enc, &enc), TALOS_OK);
  EXPECT_EQ(wheel.valid, 1);
  EXPECT_DOUBLE_EQ(wheel.position, 1.0);
  EXPECT_DOUBLE_EQ(wheel.velocity, 2.0);
  EXPECT_DOUBLE_EQ(wheel.voltage, 11.5);
  EXPECT_DOUBLE_EQ(wheel.current, 30.0);
  EXPECT_DOUBLE_EQ(wheel.supply_current_a, 18.0);
  EXPECT_EQ(cc.valid, 1);
  EXPECT_DOUBLE_EQ(cc.position, 0.2);
  EXPECT_DOUBLE_EQ(cc.velocity, static_cast<double>(0.3f));
  EXPECT_EQ(gyro.valid, 1);
  EXPECT_DOUBLE_EQ(gyro.position, 0.0);
  EXPECT_DOUBLE_EQ(gyro.velocity, -0.5);
  EXPECT_EQ(enc.valid, 1);
  EXPECT_DOUBLE_EQ(enc.position, 0.4);
  EXPECT_DOUBLE_EQ(enc.velocity, 0.6);

  // Disconnect every device: positions hold through rezero offsets; rates and
  // efforts read 0.0.
  for (const char* dev : {"wheel", "cc", "gyro", "enc"}) {
    ASSERT_EQ(talos_sim_hardware_set_connected(hw, "mech", dev, 0), TALOS_OK);
  }
  ASSERT_EQ(talos_sim_step(sim, 20 * kMs), TALOS_OK) << talos_last_error();
  ASSERT_EQ(talos_motor_sample(node, h.wheel, &wheel), TALOS_OK);
  ASSERT_EQ(talos_sensor_sample(node, h.cc, &cc), TALOS_OK);
  ASSERT_EQ(talos_sensor_sample(node, h.gyro, &gyro), TALOS_OK);
  ASSERT_EQ(talos_encoder_sample(node, h.enc, &enc), TALOS_OK);
  EXPECT_EQ(wheel.valid, 0);
  EXPECT_EQ(cc.valid, 0);
  EXPECT_EQ(gyro.valid, 0);
  EXPECT_EQ(enc.valid, 0);
  EXPECT_DOUBLE_EQ(wheel.position, 1.0);
  EXPECT_DOUBLE_EQ(gyro.position, 0.0);
  EXPECT_DOUBLE_EQ(cc.position, 0.2);
  EXPECT_DOUBLE_EQ(enc.position, 0.4);
  EXPECT_EQ(wheel.velocity, 0.0);
  EXPECT_EQ(wheel.voltage, 0.0);
  EXPECT_EQ(wheel.current, 0.0);
  EXPECT_EQ(wheel.supply_current_a, 0.0);
  EXPECT_EQ(cc.velocity, 0.0);
  EXPECT_EQ(gyro.velocity, 0.0);
  EXPECT_EQ(enc.velocity, 0.0);

  // Reconnect with updated live readings, then drop the hardware link past
  // command_timeout_us (stale link).
  ASSERT_EQ(talos_sim_hardware_set_motor(hw, "mech", "wheel", 5.0, 2.0, 0, 0,
                                         45.0, 18.0, 30.0),
            TALOS_OK);
  ASSERT_EQ(talos_sim_hardware_set_cancoder(hw, "mech", "cc", 0.35, 0.3, 0, 0),
            TALOS_OK);
  ASSERT_EQ(talos_sim_hardware_set_gyro(hw, "mech", "gyro", 0.5, -0.5, 0, 0),
            TALOS_OK);
  ASSERT_EQ(talos_sim_hardware_set_encoder(hw, "mech", "enc", 0.55, 0.6),
            TALOS_OK);
  for (const char* dev : {"wheel", "cc", "gyro", "enc"}) {
    ASSERT_EQ(talos_sim_hardware_set_connected(hw, "mech", dev, 1), TALOS_OK);
  }
  ASSERT_EQ(talos_sim_step(sim, 20 * kMs), TALOS_OK) << talos_last_error();
  publish_live_motor_voltage(5.0, 2.0, 11.5);
  ASSERT_EQ(talos_motor_sample(node, h.wheel, &wheel), TALOS_OK);
  ASSERT_EQ(talos_sensor_sample(node, h.gyro, &gyro), TALOS_OK);
  ASSERT_DOUBLE_EQ(wheel.position, 3.0);
  ASSERT_DOUBLE_EQ(wheel.voltage, 11.5);
  ASSERT_DOUBLE_EQ(gyro.position, 0.25);

  talos_sim_hardware_destroy(hw);
  ASSERT_EQ(talos_sim_step(sim, 150 * kMs), TALOS_OK) << talos_last_error();
  ASSERT_EQ(talos_motor_sample(node, h.wheel, &wheel), TALOS_OK);
  ASSERT_EQ(talos_sensor_sample(node, h.cc, &cc), TALOS_OK);
  ASSERT_EQ(talos_sensor_sample(node, h.gyro, &gyro), TALOS_OK);
  ASSERT_EQ(talos_encoder_sample(node, h.enc, &enc), TALOS_OK);
  EXPECT_EQ(wheel.valid, 0);
  EXPECT_EQ(cc.valid, 0);
  EXPECT_EQ(gyro.valid, 0);
  EXPECT_EQ(enc.valid, 0);
  EXPECT_DOUBLE_EQ(wheel.position, 3.0);
  EXPECT_DOUBLE_EQ(gyro.position, 0.25);
  EXPECT_DOUBLE_EQ(cc.position, 0.35);
  EXPECT_DOUBLE_EQ(enc.position, 0.55);
  EXPECT_EQ(wheel.velocity, 0.0);
  EXPECT_EQ(wheel.voltage, 0.0);
  EXPECT_EQ(wheel.current, 0.0);
  EXPECT_EQ(wheel.supply_current_a, 0.0);
  EXPECT_EQ(cc.velocity, 0.0);
  EXPECT_EQ(gyro.velocity, 0.0);
  EXPECT_EQ(enc.velocity, 0.0);

  talos_sim_destroy(sim);
}

// A PWM output set to 0 pulses at the centre; after talos_pwm_stop it sends
// no pulse, and the inspection calls tell the two apart. Like every setter,
// talos_pwm_stop fails outside update().
// REQ-SAFE-03
TEST_F(NodeApi, PwmStopSendsNoPulseAndSetZeroIsTheCentrePulse) {
  struct Servo {
    TalosNode* node = nullptr;
    int64_t servo = -1;
    bool stop = false;
  };
  auto build = [](TalosNode* node, void* user) -> int32_t {
    auto& s = *static_cast<Servo*>(user);
    s.node = node;
    s.servo = talos_device(node, TALOS_DEVICE_PWM, "servo");
    if (s.servo < 0) return 1;
    if (talos_allow_untargeted_outputs(node) != TALOS_OK) return 1;
    return talos_node_set_update(
        node,
        [](void* u) -> int32_t {
          auto& servo = *static_cast<Servo*>(u);
          return servo.stop ? talos_pwm_stop(servo.node, servo.servo)
                            : talos_pwm_set(servo.node, servo.servo, 0.0);
        },
        &s);
  };
  Servo servo;
  TalosNode* node = talos_sim_add(sim_, "roller", build, &servo);
  ASSERT_NE(node, nullptr) << talos_last_error();
  EXPECT_EQ(talos_pwm_stop(node, servo.servo), TALOS_ERR);
  TalosSimHardware* hw = talos_sim_hardware_create(sim_);
  ASSERT_NE(hw, nullptr) << talos_last_error();
  ASSERT_EQ(talos_sim_hardware_enable(hw, 1), TALOS_OK);
  ASSERT_EQ(talos_sim_step(sim_, 30 * kMs), TALOS_OK) << talos_last_error();
  double out = -1;
  EXPECT_EQ(talos_sim_hardware_pwm(hw, "roller", "servo", &out), 1);
  EXPECT_EQ(out, 0.0);
  out = -1;
  EXPECT_EQ(talos_sim_hardware_applied_pwm(hw, "roller", "servo", &out), 1);
  EXPECT_EQ(out, 0.0);

  servo.stop = true;
  ASSERT_EQ(talos_sim_step(sim_, 30 * kMs), TALOS_OK) << talos_last_error();
  out = -1;
  EXPECT_EQ(talos_sim_hardware_pwm(hw, "roller", "servo", &out), 0);
  EXPECT_EQ(out, 0.0);
  out = -1;
  EXPECT_EQ(talos_sim_hardware_applied_pwm(hw, "roller", "servo", &out), 0);
  EXPECT_EQ(out, 0.0);
  talos_sim_hardware_destroy(hw);
}

// TALOS_MODE_TORQUE_CURRENT, the last mode, reaches the request as stator
// amperes; the value past it is refused.
// REQ-SAFE-43
TEST(NodeApiTorque, TorqueCurrentModeReachesTheRequestAndTheNextIsRefused) {
  struct Torquer {
    TalosNode* node = nullptr;
    int64_t wheel = -1;
    int32_t mode = TALOS_MODE_TORQUE_CURRENT;
    int32_t result = TALOS_OK;
  };
  auto build = [](TalosNode* node, void* user) -> int32_t {
    auto& t = *static_cast<Torquer*>(user);
    t.node = node;
    t.wheel = talos_device(node, TALOS_DEVICE_MOTOR, "wheel");
    if (t.wheel < 0) return 1;
    if (talos_allow_untargeted_outputs(node) != TALOS_OK) return 1;
    return talos_node_set_update(
        node,
        [](void* u) -> int32_t {
          auto& torquer = *static_cast<Torquer*>(u);
          torquer.result = talos_motor_set(torquer.node, torquer.wheel,
                                           torquer.mode, 2.5, 0, 0);
          return 0;
        },
        &t);
  };
  std::string toml{kRobotToml};
  toml.insert(toml.find("can_id = 1\n") + 11,
              "foc = true\nmax_torque_current_a = 5\n");
  TalosSim* sim = talos_sim_from_toml(toml.c_str());
  ASSERT_NE(sim, nullptr) << talos_last_error();
  Torquer torquer;
  ASSERT_NE(talos_sim_add(sim, "roller", build, &torquer), nullptr)
      << talos_last_error();
  TalosSimHardware* hw = talos_sim_hardware_create(sim);
  ASSERT_NE(hw, nullptr) << talos_last_error();
  ASSERT_EQ(talos_sim_hardware_enable(hw, 1), TALOS_OK);
  ASSERT_EQ(talos_sim_step(sim, 30 * kMs), TALOS_OK) << talos_last_error();
  EXPECT_EQ(torquer.result, TALOS_OK) << talos_last_error();
  TalosMotorRequest request{};
  ASSERT_EQ(talos_sim_hardware_motor_request(hw, "roller", "wheel", &request),
            TALOS_OK);
  EXPECT_EQ(request.mode, TALOS_MODE_TORQUE_CURRENT);
  EXPECT_EQ(request.demand, 2.5);
  EXPECT_EQ(request.ff_volts, 0.0);
  EXPECT_EQ(request.slot, 0);

  torquer.mode = TALOS_MODE_MOTION_MAGIC_EXPO_TORQUE_CURRENT + 1;
  ASSERT_EQ(talos_sim_step(sim, 30 * kMs), TALOS_OK) << talos_last_error();
  EXPECT_EQ(torquer.result, TALOS_ERR);
  talos_sim_hardware_destroy(hw);
  talos_sim_destroy(sim);
}

// Only velocity, position and motion magic carry a feedforward. In any other
// mode a nonzero ff_volts is refused, naming the motor, and the motor goes
// neutral: the gateway would neutralize that request on the robot while
// SimHardware applied it as sent, so a binding's Sim test would pass where
// the motor never moves. Scenario: a FOC motor allowed torque current asks
// each mode for 0.5 with 0.5 V of feedforward.
// REQ-SAFE-04
TEST(NodeApiFeedforward, AModeWithoutFeedforwardRefusesOne) {
  struct Asker {
    TalosNode* node = nullptr;
    int64_t wheel = -1;
    int32_t mode = TALOS_MODE_VELOCITY;
    int32_t result = TALOS_OK;
    std::string error;
  };
  auto build = [](TalosNode* node, void* user) -> int32_t {
    auto& a = *static_cast<Asker*>(user);
    a.node = node;
    a.wheel = talos_device(node, TALOS_DEVICE_MOTOR, "wheel");
    if (a.wheel < 0) return 1;
    if (talos_allow_untargeted_outputs(node) != TALOS_OK) return 1;
    return talos_node_set_update(
        node,
        [](void* u) -> int32_t {
          auto& asker = *static_cast<Asker*>(u);
          asker.result =
              talos_motor_set(asker.node, asker.wheel, asker.mode, 0.5, 0.5, 0);
          asker.error =
              asker.result == TALOS_OK ? "" : std::string{talos_last_error()};
          return 0;
        },
        &a);
  };
  std::string toml{kRobotToml};
  toml.insert(toml.find("can_id = 1\n") + 11,
              "foc = true\nmax_torque_current_a = 5\n");
  TalosSim* sim = talos_sim_from_toml(toml.c_str());
  ASSERT_NE(sim, nullptr) << talos_last_error();
  Asker asker;
  ASSERT_NE(talos_sim_add(sim, "roller", build, &asker), nullptr)
      << talos_last_error();
  TalosSimHardware* hw = talos_sim_hardware_create(sim);
  ASSERT_NE(hw, nullptr) << talos_last_error();
  ASSERT_EQ(talos_sim_hardware_enable(hw, 1), TALOS_OK);
  ASSERT_EQ(talos_sim_step(sim, 30 * kMs), TALOS_OK) << talos_last_error();
  ASSERT_EQ(asker.result, TALOS_OK) << asker.error;
  TalosMotorRequest request{};
  ASSERT_EQ(talos_sim_hardware_applied_motor(hw, "roller", "wheel", &request),
            TALOS_OK);
  ASSERT_EQ(request.mode, TALOS_MODE_VELOCITY);
  ASSERT_EQ(request.ff_volts, 0.5);

  for (const int32_t mode : {TALOS_MODE_NEUTRAL, TALOS_MODE_DUTY_CYCLE,
                             TALOS_MODE_VOLTAGE, TALOS_MODE_TORQUE_CURRENT}) {
    asker.mode = mode;
    ASSERT_EQ(talos_sim_step(sim, 30 * kMs), TALOS_OK) << talos_last_error();
    EXPECT_EQ(asker.result, TALOS_ERR) << "mode " << mode;
    EXPECT_NE(asker.error.find("'wheel'"), std::string::npos) << asker.error;
    ASSERT_EQ(talos_sim_hardware_applied_motor(hw, "roller", "wheel", &request),
              TALOS_OK);
    EXPECT_EQ(request.mode, TALOS_MODE_NEUTRAL) << "mode " << mode;
    EXPECT_EQ(request.ff_volts, 0.0) << "mode " << mode;
  }
  talos_sim_hardware_destroy(hw);
  talos_sim_destroy(sim);
}

// REQ-SAFE-04: non-finite ff_volts (NaN, +Inf, -Inf) in modes that carry no
// feedforward (neutral, duty cycle, voltage, torque current) fails closed:
// talos_motor_set returns TALOS_ERR naming the motor, and the motor goes
// neutral.
TEST(NodeApiFeedforward, NonFiniteFeedforwardFailsClosedInNonFeedforwardModes) {
  struct Asker {
    TalosNode* node = nullptr;
    int64_t wheel = -1;
    int32_t mode = TALOS_MODE_VOLTAGE;
    double demand = 3.0;
    double ff_volts = 0.0;
    int32_t result = TALOS_OK;
    std::string error;
  };
  auto build = [](TalosNode* node, void* user) -> int32_t {
    auto& a = *static_cast<Asker*>(user);
    a.node = node;
    a.wheel = talos_device(node, TALOS_DEVICE_MOTOR, "wheel");
    if (a.wheel < 0) return 1;
    if (talos_allow_untargeted_outputs(node) != TALOS_OK) return 1;
    return talos_node_set_update(
        node,
        [](void* u) -> int32_t {
          auto& asker = *static_cast<Asker*>(u);
          asker.result = talos_motor_set(asker.node, asker.wheel, asker.mode,
                                         asker.demand, asker.ff_volts, 0);
          asker.error =
              asker.result == TALOS_OK ? "" : std::string{talos_last_error()};
          return 0;
        },
        &a);
  };
  std::string toml{kRobotToml};
  toml.insert(toml.find("can_id = 1\n") + 11,
              "foc = true\nmax_torque_current_a = 5\n");
  TalosSim* sim = talos_sim_from_toml(toml.c_str());
  ASSERT_NE(sim, nullptr) << talos_last_error();
  Asker asker;
  ASSERT_NE(talos_sim_add(sim, "roller", build, &asker), nullptr)
      << talos_last_error();
  TalosSimHardware* hw = talos_sim_hardware_create(sim);
  ASSERT_NE(hw, nullptr) << talos_last_error();
  ASSERT_EQ(talos_sim_hardware_enable(hw, 1), TALOS_OK);
  ASSERT_EQ(talos_sim_step(sim, 30 * kMs), TALOS_OK) << talos_last_error();
  ASSERT_EQ(asker.result, TALOS_OK) << asker.error;
  TalosMotorRequest request{};
  ASSERT_EQ(talos_sim_hardware_applied_motor(hw, "roller", "wheel", &request),
            TALOS_OK);
  ASSERT_EQ(request.mode, TALOS_MODE_VOLTAGE);
  ASSERT_DOUBLE_EQ(request.demand, 3.0);

  constexpr double kInf = std::numeric_limits<double>::infinity();
  for (const int32_t mode : {TALOS_MODE_NEUTRAL, TALOS_MODE_DUTY_CYCLE,
                             TALOS_MODE_VOLTAGE, TALOS_MODE_TORQUE_CURRENT}) {
    for (const double ff :
         {std::numeric_limits<double>::quiet_NaN(), kInf, -kInf}) {
      asker.mode = mode;
      asker.demand = 0.5;
      asker.ff_volts = ff;
      ASSERT_EQ(talos_sim_step(sim, 20 * kMs), TALOS_OK) << talos_last_error();
      EXPECT_EQ(asker.result, TALOS_ERR) << "mode " << mode << " ff " << ff;
      EXPECT_NE(asker.error.find("'wheel'"), std::string::npos) << asker.error;
      ASSERT_EQ(
          talos_sim_hardware_motor_request(hw, "roller", "wheel", &request),
          TALOS_OK);
      EXPECT_EQ(request.mode, TALOS_MODE_NEUTRAL)
          << "mode " << mode << " ff " << ff;
      EXPECT_EQ(request.demand, 0.0);
      EXPECT_EQ(request.ff_volts, 0.0);
      ASSERT_EQ(
          talos_sim_hardware_applied_motor(hw, "roller", "wheel", &request),
          TALOS_OK);
      EXPECT_EQ(request.mode, TALOS_MODE_NEUTRAL)
          << "mode " << mode << " ff " << ff;
      EXPECT_EQ(request.demand, 0.0);
      EXPECT_EQ(request.ff_volts, 0.0);
    }
  }

  asker.mode = TALOS_MODE_DUTY_CYCLE;
  asker.demand = 0.5;
  asker.ff_volts = 0.0;
  ASSERT_EQ(talos_sim_step(sim, 20 * kMs), TALOS_OK) << talos_last_error();
  EXPECT_EQ(asker.result, TALOS_OK) << asker.error;
  ASSERT_EQ(talos_sim_hardware_applied_motor(hw, "roller", "wheel", &request),
            TALOS_OK);
  EXPECT_EQ(request.mode, TALOS_MODE_DUTY_CYCLE);
  EXPECT_DOUBLE_EQ(request.demand, 0.5);

  talos_sim_hardware_destroy(hw);
  talos_sim_destroy(sim);
}

// The ABI takes raw handles, so it refuses an unknown device name and a
// handle of another kind or out of range.
TEST_F(NodeApi, DeviceHandlesAreCheckedByNameAndKind) {
  auto build = [](TalosNode* node, void* user) -> int32_t {
    if (talos_device(node, TALOS_DEVICE_MOTOR, "flywheel") >= 0) return 1;
    return BuildRoller(node, user);
  };
  Roller roller;
  TalosNode* node = talos_sim_add(sim_, "roller", build, &roller);
  ASSERT_NE(node, nullptr) << talos_last_error();
  TalosSample sample{};
  EXPECT_EQ(talos_motor_sample(node, roller.wheel, &sample), TALOS_OK);
  EXPECT_EQ(talos_motor_sample(node, roller.beam, &sample), TALOS_ERR);
  EXPECT_EQ(talos_gyro_rezero(node, roller.wheel, 0), TALOS_ERR);
  EXPECT_EQ(talos_motor_rezero(node, -1, 0), TALOS_ERR);
}

// REQ-CONTRACT-13: indexed device getters/setters look up HardwareLink without
// attaching it to a non-hardware node, and check Index(index) before lookup.
TEST_F(NodeApi, IndexedDeviceLookupsDoNotAttachHardwareLink) {
  struct Probe {
    int32_t neg_rc = TALOS_OK;
    std::string neg_err;
    int32_t zero_rc = TALOS_OK;
    std::string zero_err;
  } probe;
  auto build = [](TalosNode* node, void* user) -> int32_t {
    auto& p = *static_cast<Probe*>(user);
    TalosSample sample{};
    p.neg_rc = talos_motor_sample(node, -1, &sample);
    p.neg_err = talos_last_error();
    p.zero_rc = talos_motor_sample(node, 0, &sample);
    p.zero_err = talos_last_error();
    return 0;
  };
  TalosNode* node = talos_sim_add(sim_, "relay", build, &probe);
  ASSERT_NE(node, nullptr) << talos_last_error();
  EXPECT_EQ(probe.neg_rc, TALOS_ERR);
  EXPECT_NE(probe.neg_err.find("negative index"), std::string::npos)
      << probe.neg_err;
  EXPECT_EQ(probe.zero_rc, TALOS_ERR);
  EXPECT_NE(probe.zero_err.find("no device handle at index 0"),
            std::string::npos)
      << probe.zero_err;

  // Step with SimHardware running; if HardwareLink had been silently attached
  // during build, talos_hardware_fresh would succeed and report 1. Instead,
  // post-start lazy HardwareLink attachment must fail (registration closed),
  // while indexed device lookups still report out-of-range cleanly.
  TalosSimHardware* hw = talos_sim_hardware_create(sim_);
  ASSERT_NE(hw, nullptr) << talos_last_error();
  ASSERT_EQ(talos_sim_step(sim_, 20 * kMs), TALOS_OK) << talos_last_error();

  TalosSample sample{};
  int64_t ts = 0;
  uint64_t clamped = 0;
  EXPECT_EQ(talos_motor_sample(node, 0, &sample), TALOS_ERR);
  EXPECT_NE(std::string{talos_last_error()}.find("no device handle at index 0"),
            std::string::npos)
      << talos_last_error();
  EXPECT_EQ(talos_sensor_sample(node, 0, &sample), TALOS_ERR);
  EXPECT_EQ(talos_digital_input_sample(node, 0, &sample), TALOS_ERR);
  EXPECT_EQ(talos_analog_input_sample(node, 0, &sample), TALOS_ERR);
  EXPECT_EQ(talos_encoder_sample(node, 0, &sample), TALOS_ERR);
  EXPECT_EQ(talos_motor_time(node, 0, 0, &ts), TALOS_ERR);
  EXPECT_EQ(talos_sensor_time(node, 0, 0, &ts), TALOS_ERR);
  EXPECT_EQ(talos_motor_age(node, 0, 0, &ts), TALOS_ERR);
  EXPECT_EQ(talos_sensor_age(node, 0, 0, &ts), TALOS_ERR);
  EXPECT_EQ(talos_motor_zeroed(node, 0), TALOS_ERR);
  EXPECT_EQ(talos_gyro_zeroed(node, 0), TALOS_ERR);
  EXPECT_EQ(talos_motor_clamped_count(node, 0, &clamped), TALOS_ERR);
  EXPECT_EQ(talos_motor_hardware_index(node, 0), TALOS_ERR);
  EXPECT_EQ(talos_motor_set(node, 0, TALOS_MODE_NEUTRAL, 0.0, 0.0, 0),
            TALOS_ERR);
  EXPECT_EQ(talos_motor_rezero(node, 0, 0.0), TALOS_ERR);
  EXPECT_EQ(talos_gyro_rezero(node, 0, 0.0), TALOS_ERR);
  EXPECT_EQ(talos_digital_output_set(node, 0, 1), TALOS_ERR);
  EXPECT_EQ(talos_pwm_set(node, 0, 0.0), TALOS_ERR);
  EXPECT_EQ(talos_pwm_stop(node, 0), TALOS_ERR);

  // HardwareLink was never attached during build, so EnsureLink fails after
  // start (loop registration is closed).
  EXPECT_EQ(talos_hardware_fresh(node, -1), TALOS_ERR);
  talos_sim_hardware_destroy(hw);
}

TEST_F(NodeApi, HardwareSampleTimeOnceTheClockMappingConverges) {
  struct ClockRoller {
    Roller roller;
    int64_t gyro = -1;
    int64_t cc = -1;
  } state;
  auto build = [](TalosNode* n, void* user) -> int32_t {
    auto& s = *static_cast<ClockRoller*>(user);
    if (BuildRoller(n, &s.roller) != TALOS_OK) return TALOS_ERR;
    s.gyro = talos_device(n, TALOS_DEVICE_GYRO, "gyro");
    s.cc = talos_device(n, TALOS_DEVICE_CANCODER, "cc");
    return (s.gyro >= 0 && s.cc >= 0) ? TALOS_OK : TALOS_ERR;
  };
  TalosNode* node = talos_sim_add(sim_, "roller", build, &state);
  ASSERT_NE(node, nullptr) << talos_last_error();
  TalosSimHardware* hw = talos_sim_hardware_create(sim_);
  ASSERT_NE(hw, nullptr) << talos_last_error();
  const auto gyro = state.gyro;
  const auto cc = state.cc;
  const auto& roller = state.roller;
  (void)roller;
  ASSERT_EQ(talos_sim_hardware_set_motor(hw, "roller", "wheel", 3, 2, 1000,
                                         3000, 0, 0, 0),
            TALOS_OK);
  ASSERT_EQ(
      talos_sim_hardware_set_cancoder(hw, "roller", "cc", 0.2, 0.3, 2000, 4000),
      TALOS_OK);
  ASSERT_EQ(
      talos_sim_hardware_set_gyro(hw, "roller", "gyro", 0.75, -0.5, 5000, 6000),
      TALOS_OK);
  // The gateway clock is 3 s ahead of sim time.
  ASSERT_EQ(talos_sim_hardware_set_gateway_clock(hw, 3000 * kMs, 0), TALOS_OK);
  EXPECT_EQ(talos_sim_hardware_set_gateway_clock(hw, 0, -1), TALOS_ERR);

  // States every 10 ms from 0: at most 6 by 50 ms, short of the 8 the
  // bridge's filter needs.
  ASSERT_EQ(talos_sim_step(sim_, 50 * kMs), TALOS_OK) << talos_last_error();
  int64_t sampled = -1;
  EXPECT_EQ(talos_hardware_sample_time(node, &sampled), 0);
  EXPECT_EQ(sampled, -1);
  int64_t acquired = -1;
  EXPECT_EQ(talos_motor_time(node, roller.wheel, 0, &acquired), 0);
  EXPECT_EQ(acquired, -1);
  EXPECT_EQ(talos_sensor_time(node, cc, 0, &acquired), 0);
  EXPECT_EQ(acquired, -1);
  // Signal ages come from the State itself: known before the mapping.
  int64_t age = -1;
  ASSERT_EQ(talos_motor_age(node, roller.wheel, 0, &age), 1);
  EXPECT_EQ(age, 1 * kMs);
  ASSERT_EQ(talos_motor_age(node, roller.wheel, 1, &age), 1);
  EXPECT_EQ(age, 3 * kMs);
  ASSERT_EQ(talos_sensor_age(node, cc, 0, &age), 1);
  EXPECT_EQ(age, 2 * kMs);
  ASSERT_EQ(talos_sensor_age(node, cc, 1, &age), 1);
  EXPECT_EQ(age, 4 * kMs);

  ASSERT_EQ(talos_sim_step(sim_, 50 * kMs), TALOS_OK) << talos_last_error();
  ASSERT_EQ(talos_hardware_sample_time(node, &sampled), 1);
  // A publication time in sim time, not the gateway clock 3 s off it.
  EXPECT_EQ(sampled % (10 * kMs), 0);
  EXPECT_LE(sampled, talos_sim_now_ns(sim_));
  EXPECT_GE(sampled, talos_sim_now_ns(sim_) - 20 * kMs);
  EXPECT_EQ(roller.enabled, 0);  // independent of enable
  EXPECT_EQ(talos_hardware_sample_time(node, nullptr), TALOS_ERR);
  ASSERT_EQ(talos_motor_time(node, roller.wheel, 0, &acquired), 1);
  EXPECT_EQ(acquired, sampled - kMs);
  ASSERT_EQ(talos_motor_time(node, roller.wheel, 1, &acquired), 1);
  EXPECT_EQ(acquired, sampled - 3 * kMs);
  ASSERT_EQ(talos_sensor_time(node, cc, 0, &acquired), 1);
  EXPECT_EQ(acquired, sampled - 2 * kMs);
  ASSERT_EQ(talos_sensor_time(node, cc, 1, &acquired), 1);
  EXPECT_EQ(acquired, sampled - 4 * kMs);
  ASSERT_EQ(talos_sensor_time(node, gyro, 0, &acquired), 1);
  EXPECT_EQ(acquired, sampled - 5 * kMs);
  ASSERT_EQ(talos_sensor_time(node, gyro, 1, &acquired), 1);
  EXPECT_EQ(acquired, sampled - 6 * kMs);
  EXPECT_EQ(talos_motor_time(node, roller.wheel, 0, nullptr), TALOS_ERR);
  EXPECT_EQ(talos_sensor_time(node, gyro, 0, nullptr), TALOS_ERR);
  EXPECT_EQ(talos_motor_time(node, -1, 0, &acquired), TALOS_ERR);
  EXPECT_EQ(talos_sensor_age(node, cc, 0, nullptr), TALOS_ERR);
  EXPECT_EQ(talos_sensor_age(node, -1, 0, &age), TALOS_ERR);
  EXPECT_EQ(talos_sensor_age(node, roller.wheel, 0, &age), TALOS_ERR);

  // An unknown age invalidates the sample and returns 0.
  ASSERT_EQ(talos_sim_hardware_set_cancoder(hw, "roller", "cc", 0.2, 0.3,
                                            UINT32_MAX, 0),
            TALOS_OK);
  ASSERT_EQ(talos_sim_step(sim_, 20 * kMs), TALOS_OK) << talos_last_error();
  EXPECT_EQ(talos_sensor_age(node, cc, 0, &age), 0);
  EXPECT_EQ(talos_sensor_age(node, cc, 1, &age), 0);
  ASSERT_EQ(
      talos_sim_hardware_set_cancoder(hw, "roller", "cc", 0.2, 0.3, 2000, 4000),
      TALOS_OK);
  ASSERT_EQ(talos_sim_step(sim_, 20 * kMs), TALOS_OK) << talos_last_error();
  ASSERT_EQ(talos_sensor_age(node, cc, 0, &age), 1);
  EXPECT_EQ(age, 2 * kMs);

  talos_sim_hardware_destroy(hw);  // the bridge goes silent
  ASSERT_EQ(talos_sim_step(sim_, 150 * kMs), TALOS_OK) << talos_last_error();
  EXPECT_EQ(talos_hardware_sample_time(node, &sampled), 0);
  EXPECT_EQ(talos_motor_time(node, roller.wheel, 0, &acquired), 0);
  EXPECT_EQ(talos_sensor_time(node, gyro, 0, &acquired), 0);
  EXPECT_EQ(talos_sensor_age(node, cc, 0, &age), 0);
}

TEST_F(NodeApi, HardwareFreshnessAndAge) {
  Roller roller;
  TalosNode* node = talos_sim_add(sim_, "roller", &BuildRoller, &roller);
  ASSERT_NE(node, nullptr) << talos_last_error();
  int64_t age = -1;
  EXPECT_EQ(talos_hardware_fresh(node, -1), 0);
  EXPECT_EQ(talos_hardware_fresh(node, INT64_MAX), 0);
  EXPECT_EQ(talos_hardware_age(node, &age), 0);
  EXPECT_EQ(age, -1);
  EXPECT_EQ(talos_hardware_age(node, nullptr), TALOS_ERR);
  EXPECT_EQ(talos_hardware_age(nullptr, &age), TALOS_ERR);
  EXPECT_EQ(talos_hardware_fresh(nullptr, -1), TALOS_ERR);

  TalosSimHardware* hw = talos_sim_hardware_create(sim_);
  ASSERT_NE(hw, nullptr) << talos_last_error();
  ASSERT_EQ(talos_sim_step(sim_, 30 * kMs), TALOS_OK);
  EXPECT_EQ(talos_robot_enabled(node), 0);
  EXPECT_EQ(talos_hardware_fresh(node, -1), 1);
  ASSERT_EQ(talos_hardware_age(node, &age), 1);
  EXPECT_GE(age, 0);
  EXPECT_LT(age, 100 * kMs);
  EXPECT_EQ(talos_hardware_fresh(node, 0), 0);
  EXPECT_EQ(talos_hardware_fresh(node, age), 0);
  EXPECT_EQ(talos_hardware_fresh(node, age + 1), 1);

  talos_sim_hardware_destroy(hw);
  ASSERT_EQ(talos_sim_step(sim_, 150 * kMs), TALOS_OK);
  EXPECT_EQ(talos_hardware_fresh(node, -1), 0);
  EXPECT_EQ(talos_hardware_fresh(node, 1000 * kMs), 1);
  ASSERT_EQ(talos_hardware_age(node, &age), 1);
  // A queued final state may drain after the hardware publisher is gone.
  EXPECT_GE(age, 100 * kMs);
}

// HardwareLink::output_interruptions through the C ABI: TALOS_ERR for a
// null node or out, leaving *out as it was; 0 before any request and
// through steady ticks; a gateway reboot counted once.
// REQ-CONTRACT-14
TEST_F(NodeApi, HardwareOutputInterruptions) {
  Roller roller;
  TalosNode* node = talos_sim_add(sim_, "roller", &BuildRoller, &roller);
  ASSERT_NE(node, nullptr) << talos_last_error();
  uint64_t count = 7;
  EXPECT_EQ(talos_hardware_output_interruptions(nullptr, &count), TALOS_ERR);
  EXPECT_EQ(talos_hardware_output_interruptions(node, nullptr), TALOS_ERR);
  EXPECT_EQ(count, 7u);
  ASSERT_EQ(talos_hardware_output_interruptions(node, &count), TALOS_OK)
      << talos_last_error();
  EXPECT_EQ(count, 0u);

  TalosSimHardware* hw = talos_sim_hardware_create(sim_);
  ASSERT_NE(hw, nullptr) << talos_last_error();
  ASSERT_EQ(talos_sim_hardware_enable(hw, 1), TALOS_OK);
  ASSERT_EQ(talos_sim_step(sim_, 100 * kMs), TALOS_OK) << talos_last_error();
  ASSERT_EQ(talos_hardware_output_interruptions(node, &count), TALOS_OK);
  EXPECT_EQ(count, 0u);

  ASSERT_EQ(talos_sim_hardware_reboot(hw), TALOS_OK);
  ASSERT_EQ(talos_sim_step(sim_, 100 * kMs), TALOS_OK) << talos_last_error();
  ASSERT_EQ(talos_hardware_output_interruptions(node, &count), TALOS_OK);
  EXPECT_EQ(count, 1u);
  talos_sim_hardware_destroy(hw);
}

// REQ-CONTRACT-13, REQ-OPS-20: talos_motor_hardware_index exposes the
// configured motor slot index and rejects invalid nodes or non-motor indices.
TEST(NodeApiStandalone, MotorHardwareIndexReturnsSlotAndRejectsInvalid) {
  constexpr const char* kMultiToml = R"(
[robot]
period_us = 10000
command_timeout_us = 100000

[subsystems.alpha.motors.first]
can_id = 1

[subsystems.beta.digital_inputs.beam]
dio = 0
[subsystems.beta.motors.second]
can_id = 2
[subsystems.beta.motors.third]
can_id = 3
)";
  TalosSim* sim = talos_sim_from_toml(kMultiToml);
  ASSERT_NE(sim, nullptr) << talos_last_error();

  struct Alpha {
    int64_t first = -1;
  };
  struct Beta {
    int64_t beam = -1;
    int64_t third = -1;
    int64_t second = -1;
  };
  auto build_alpha = [](TalosNode* node, void* user) -> int32_t {
    auto& a = *static_cast<Alpha*>(user);
    a.first = talos_device(node, TALOS_DEVICE_MOTOR, "first");
    return a.first >= 0 ? 0 : 1;
  };
  auto build_beta = [](TalosNode* node, void* user) -> int32_t {
    auto& b = *static_cast<Beta*>(user);
    // Open a non-motor first and motors in reverse order so C ABI device
    // indices differ from hardware motor indices.
    b.beam = talos_device(node, TALOS_DEVICE_DIGITAL_INPUT, "beam");
    b.third = talos_device(node, TALOS_DEVICE_MOTOR, "third");
    b.second = talos_device(node, TALOS_DEVICE_MOTOR, "second");
    return b.beam >= 0 && b.third >= 0 && b.second >= 0 ? 0 : 1;
  };

  Alpha alpha;
  Beta beta;
  TalosNode* alpha_node = talos_sim_add(sim, "alpha", build_alpha, &alpha);
  ASSERT_NE(alpha_node, nullptr) << talos_last_error();
  TalosNode* beta_node = talos_sim_add(sim, "beta", build_beta, &beta);
  ASSERT_NE(beta_node, nullptr) << talos_last_error();

  EXPECT_EQ(talos_motor_hardware_index(nullptr, 0), TALOS_ERR);
  EXPECT_NE(std::string{talos_last_error()}, "");
  EXPECT_EQ(talos_motor_hardware_index(beta_node, -1), TALOS_ERR);
  EXPECT_EQ(talos_motor_hardware_index(beta_node, beta.beam), TALOS_ERR);
  EXPECT_EQ(talos_motor_hardware_index(beta_node, 99), TALOS_ERR);

  const int32_t first_idx = talos_motor_hardware_index(alpha_node, alpha.first);
  EXPECT_STREQ(talos_last_error(), "");
  const int32_t second_idx = talos_motor_hardware_index(beta_node, beta.second);
  const int32_t third_idx = talos_motor_hardware_index(beta_node, beta.third);
  EXPECT_GE(first_idx, 0);
  EXPECT_LT(first_idx, 16);
  EXPECT_GE(second_idx, 0);
  EXPECT_LT(second_idx, 16);
  EXPECT_GE(third_idx, 0);
  EXPECT_LT(third_idx, 16);
  EXPECT_NE(first_idx, second_idx);
  EXPECT_NE(second_idx, third_idx);
  EXPECT_NE(first_idx, third_idx);
  // Every motor slot in this 3-motor config is in {0, 1, 2}.
  EXPECT_EQ((1u << first_idx) | (1u << second_idx) | (1u << third_idx), 0x7u);

  talos_sim_destroy(sim);
}

}  // namespace
