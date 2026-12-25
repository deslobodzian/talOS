#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <functional>
#include <limits>
#include <span>
#include <stdexcept>
#include <string>
#include <vector>

#include "config.h"
#include "config_wire.h"
#include "gateway.h"
#include "gateway_test_helpers.h"
#include "gateway_test_support.h"
#include "sim_backend.h"
#include "talOS/process/test_support.h"
#include "talOS/protocol/frame.h"

namespace talos::hardware {
namespace {

using namespace gateway_test;  // NOLINT(google-build-using-namespace)
using talos::testing::ThrowsContaining;

void ExpectAssembles(ConfigAssembler& assembler,
                     const std::vector<std::vector<uint8_t>>& chunks,
                     const Config& expected, std::size_t start = 0) {
  std::string error;
  for (std::size_t i = start; i < chunks.size(); ++i) {
    EXPECT_EQ(assembler.AddChunk(chunks[i], error),
              i + 1 == chunks.size() ? ConfigAssembler::Status::kComplete
                                     : ConfigAssembler::Status::kIncomplete)
        << error;
  }
  EXPECT_EQ(assembler.config(), expected);
}

void ExpectFinalChunkStatus(ConfigAssembler& assembler,
                            const std::vector<std::vector<uint8_t>>& chunks,
                            ConfigAssembler::Status final_status,
                            std::string& error) {
  for (std::size_t i = 0; i < chunks.size(); ++i) {
    EXPECT_EQ(assembler.AddChunk(chunks[i], error),
              i + 1 == chunks.size() ? final_status
                                     : ConfigAssembler::Status::kIncomplete)
        << error;
  }
}

TEST(Config, ValidatesFollowersAndFingerprintsTheirSettings) {
  auto c = SwerveConfig(true);
  const auto independent_id = ConfigurationId(c);
  c.motors[1].master_id = c.motors[0].id;
  EXPECT_NO_THROW(Validate(c));
  EXPECT_NE(ConfigurationId(c), independent_id);
  const auto follower_id = ConfigurationId(c);
  c.motors[1].oppose_master = true;
  EXPECT_NE(ConfigurationId(c), follower_id);
  c.motors[1].slots[2].gravity_type = GravityType::kArmCosine;
  const auto gravity_id = ConfigurationId(c);
  c.motors[1].slots[2].gravity_type = GravityType::kElevatorStatic;
  EXPECT_NE(ConfigurationId(c), gravity_id);
  c.motors[1].master_id = c.motors[1].id;
  EXPECT_THROW(Validate(c), std::invalid_argument);
  c.motors[1].master_id = 65535;
  EXPECT_THROW(Validate(c), std::invalid_argument);
  c.motors[1].master_id = c.motors[0].id;
  c.motors[0].bus = "other";
  EXPECT_THROW(Validate(c), std::invalid_argument);
  c = SwerveConfig(true);
  c.motors[1].master_id = c.motors[0].id;
  c.motors[2].master_id = c.motors[1].id;
  EXPECT_THROW(Validate(c), std::invalid_argument);
  c.motors[2].master_id = 0;
  c.motors[0].master_id = c.motors[1].id;
  EXPECT_THROW(Validate(c), std::invalid_argument);
  c = SwerveConfig(true);
  // Intentionally cast 2 to GravityType to verify validation rejects it.
  // NOLINTNEXTLINE(clang-analyzer-optin.core.EnumCastOutOfRange)
  c.motors[0].slots[0].gravity_type = static_cast<GravityType>(2);
  EXPECT_THROW(Validate(c), std::invalid_argument);
}

// The TalonFX applies limit-switch settings itself, so both endpoints must
// agree on them: they travel on the config wire and change the config id.
TEST(Config, LimitSwitchesTravelOnTheWireAndFingerprint) {
  auto c = SwerveConfig(true);
  const auto default_id = ConfigurationId(c);
  c.motors[0].forward_limit_switch = LimitSwitch::kNormallyClosed;
  const auto forward_id = ConfigurationId(c);
  EXPECT_NE(forward_id, default_id);
  c.motors[0].reverse_limit_switch = LimitSwitch::kDisabled;
  EXPECT_NE(ConfigurationId(c), forward_id);
  Config decoded;
  ASSERT_TRUE(DeserializeConfig(SerializeConfig(c), decoded));
  EXPECT_EQ(decoded, c);

  // Out-of-range types are rejected by Validate and by the decoder.
  auto bad = c;
  // NOLINTNEXTLINE(clang-analyzer-optin.core.EnumCastOutOfRange)
  bad.motors[0].reverse_limit_switch = static_cast<LimitSwitch>(3);
  EXPECT_THROW(Validate(bad), std::invalid_argument);
  // The one byte that differs from a normally open reverse switch is its type.
  auto bytes = SerializeConfig(c);
  auto open = c;
  open.motors[0].reverse_limit_switch = LimitSwitch::kNormallyOpen;
  const auto open_bytes = SerializeConfig(open);
  ASSERT_EQ(bytes.size(), open_bytes.size());
  const auto at = std::mismatch(bytes.begin(), bytes.end(), open_bytes.begin());
  ASSERT_NE(at.first, bytes.end());
  *at.first = 3;
  EXPECT_FALSE(DeserializeConfig(bytes, decoded));
}

// The RoboRIO sets EnableFOC from foc, so both ends must agree on it: it
// travels on the config wire as one byte, 0 or 1, and changes the config id.
// A follower copies its master's output, so it cannot set foc.
// REQ-CONTRACT-39
TEST(Config, FocTravelsOnTheWireAndFingerprintAndAFollowerCannotSetIt) {
  auto c = SwerveConfig(true);
  const auto default_id = ConfigurationId(c);
  c.motors[0].foc = true;
  EXPECT_NE(ConfigurationId(c), default_id);
  Config decoded;
  ASSERT_TRUE(DeserializeConfig(SerializeConfig(c), decoded));
  EXPECT_EQ(decoded, c);

  // The one byte that differs from foc = false is foc's; 2 is refused.
  auto bytes = SerializeConfig(c);
  auto off = c;
  off.motors[0].foc = false;
  const auto off_bytes = SerializeConfig(off);
  ASSERT_EQ(bytes.size(), off_bytes.size());
  const auto at = std::mismatch(bytes.begin(), bytes.end(), off_bytes.begin());
  ASSERT_NE(at.first, bytes.end());
  EXPECT_EQ(*at.first, 1);
  *at.first = 2;
  EXPECT_FALSE(DeserializeConfig(bytes, decoded));

  auto follower = c;
  follower.motors[1].master_id = follower.motors[0].id;
  EXPECT_NO_THROW(Validate(follower));
  follower.motors[1].foc = true;
  EXPECT_THROW(Validate(follower), std::invalid_argument);
}

// The RoboRIO's saved configuration file is tagged with the protocol version
// that wrote it, which every config codec change bumps. A file of another
// version is refused by that tag, though its body decodes and its CRC holds;
// so is a file written before the tag (the config bytes and their CRC32,
// through protocol 11). Either way the RoboRIO boots unconfigured, as with a
// corrupt file, until the bridge pushes its configuration.
// REQ-CONTRACT-06
TEST(ConfigWire, APersistedConfigOfAnotherFormatIsRefusedByItsTag) {
  const auto c = SwerveConfig(true);
  const auto body = SerializeConfig(c);
  const auto with_crc = [](std::vector<uint8_t> bytes) {
    const uint32_t crc = ComputeCrc32(bytes);
    for (int i = 0; i < 4; ++i)
      bytes.push_back(static_cast<uint8_t>(crc >> (8 * i)));
    return bytes;
  };
  const auto tagged = [&](uint16_t version) {
    std::vector<uint8_t> bytes{'T', 'A', 'L', 'O', 'S', 'C', 'F', 'G'};
    bytes.push_back(static_cast<uint8_t>(version & 0xFFu));
    bytes.push_back(static_cast<uint8_t>(version >> 8));
    bytes.insert(bytes.end(), body.begin(), body.end());
    return with_crc(std::move(bytes));
  };
  Config loaded;
  EXPECT_FALSE(LoadPersistedConfig(with_crc(body), loaded));
  const auto current = tagged(protocol::kProtocolVersion);
  EXPECT_EQ(PersistedConfig(c), current);
  ASSERT_TRUE(LoadPersistedConfig(current, loaded));
  EXPECT_EQ(loaded, c);
  // The same body and a valid CRC; only the version differs.
  constexpr uint16_t kVersion = protocol::kProtocolVersion;
  for (const uint16_t other :
       std::array<uint16_t, 3>{0, kVersion - 1, kVersion + 1}) {
    SCOPED_TRACE(other);
    EXPECT_FALSE(LoadPersistedConfig(tagged(other), loaded));
  }
}

TEST(Config, PigeonMountYawRetainsFiniteHalfTurnBounds) {
  auto config = SwerveConfig(true);
  for (auto& sensor : config.sensors) {
    if (sensor.kind != SensorKind::kPigeon2) continue;
    sensor.inverted = true;
    sensor.offset_rot = -0.5;
    EXPECT_NO_THROW(Validate(config));
    sensor.offset_rot = 0.5;
    EXPECT_THROW(Validate(config), std::invalid_argument);
    sensor.offset_rot = std::numeric_limits<double>::quiet_NaN();
    EXPECT_THROW(Validate(config), std::invalid_argument);
  }
}

TEST(Config, RejectsAmbiguousHardwareAndInvalidFeedback) {
  auto c = SwerveConfig(true);
  EXPECT_NO_THROW(Validate(c));
  c.motors[1].can_id = c.motors[0].can_id;
  EXPECT_THROW(Validate(c), std::invalid_argument);
  c = SwerveConfig(true);
  c.motors[0].id = c.motors[1].id;
  EXPECT_THROW(Validate(c), std::invalid_argument);
  c = SwerveConfig(true);
  c.motors[1].feedback_sensor_id = 999;
  EXPECT_THROW(Validate(c), std::invalid_argument);
  c = SwerveConfig(true);
  c.motors[1].bus = "different_bus";
  EXPECT_THROW(Validate(c), std::invalid_argument);
  c = SwerveConfig(true);
  c.motors[0].slots[0].p = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(Validate(c), std::invalid_argument);
}

// Feedback command_timeout_us old is invalid, so a status rate with fewer than
// four frames in that time would read as a dropout at every frame: 40 Hz at
// the 100 ms timeout loads, anything slower is refused naming both keys.
// REQ-SAFE-26
TEST(Config, StatusRateBelowFourPerTimeoutIsRefused) {
  auto c = SwerveConfig(true);
  ASSERT_EQ(c.command_timeout_us, 100000u);
  c.status_hz = 40;
  EXPECT_NO_THROW(Validate(c));
  c.status_hz = std::nextafter(40.0, 0.0);
  EXPECT_TRUE(ThrowsContaining<std::invalid_argument>(
      [&] { Validate(c); }, {"status_hz", "command_timeout_us"}));
}

// A command timeout above half a second would let a stalled node or a lost
// link keep a motor driving that long: 500000 us loads, one more is refused
// naming the key.
// REQ-SAFE-26
TEST(Config, CommandTimeoutAboveHalfASecondIsRefused) {
  auto c = SwerveConfig(true);
  c.command_timeout_us = 500000;
  EXPECT_NO_THROW(Validate(c));
  c.command_timeout_us = 500001;
  EXPECT_TRUE(ThrowsContaining<std::invalid_argument>([&] { Validate(c); },
                                                      {"command_timeout_us"}));
}
// One device of every kind, every motor setting class (follower, remote
// CANcoder, soft and switch limits, three gain slots) off its default, and
// the main-processor-only motor settings, which never reach the wire, set.
Config EveryDeviceKindConfig() {
  Config c;
  c.commissioned = true;
  MotorConfig arm;
  arm.id = 1;
  arm.name = "arm";
  arm.can_id = 1;
  arm.inverted = true;
  arm.brake = false;
  arm.feedback = Feedback::kRemoteCANcoder;
  arm.feedback_sensor_id = 10;
  arm.rotor_to_sensor_ratio = 12.8;
  arm.sensor_to_mechanism_ratio = 2;
  arm.soft_limits = true;
  arm.reverse_limit_rot = -0.25;
  arm.forward_limit_rot = 0.25;
  arm.forward_limit_switch = LimitSwitch::kNormallyClosed;
  arm.reverse_limit_switch = LimitSwitch::kDisabled;
  arm.jerk_rps3 = 400;
  for (std::size_t slot = 0; slot < arm.slots.size(); ++slot) {
    const double k = static_cast<double>(slot + 1);
    arm.slots[slot] = {k, k / 2, k / 4, k / 8, k / 16, k / 32, k / 64};
  }
  arm.slots[1].gravity_type = GravityType::kArmCosine;
  arm.absolute_position_frame.value = true;
  arm.motor_type.value = MotorType::kFalcon500;
  MotorConfig follower;
  follower.id = 2;
  follower.name = "arm_follower";
  follower.can_id = 2;
  follower.master_id = arm.id;
  follower.oppose_master = true;
  follower.motor_type.value = MotorType::kFalcon500;
  MotorConfig roller;
  roller.id = 3;
  roller.name = "roller";
  roller.can_id = 3;
  roller.continuous_wrap = true;
  roller.supply_limit_a = 30;
  roller.stator_limit_a = 60;
  roller.max_voltage = 10;
  roller.max_velocity_rps = 90;
  roller.cruise_velocity_rps = 30;
  roller.acceleration_rps2 = 60;
  roller.foc = true;
  roller.max_torque_current_a = 40;
  roller.motor_type.value = MotorType::kKrakenX44;
  c.motors = {arm, follower, roller};
  c.sensors = {
      {10, "arm_encoder", SensorKind::kCANcoder, 20, "can_s2", true, 0.125},
      {11, "imu", SensorKind::kPigeon2, 30, "can_s2", false, -0.25}};
  c.digital_inputs = {{20, "beam_break", 0}};
  c.digital_outputs = {{21, "solenoid", 1}};
  c.analog_inputs = {{22, "pressure", 2}};
  c.encoders = {{23, "wheel", EncoderKind::kQuadrature, 2, 3, 2048, 0},
                {24, "turret", EncoderKind::kDutyCycle, 4, -1, 2048, 0.25}};
  c.pwm_outputs = {{25, "servo", 5}};
  return c;
}

// The id the gateway computes for `config` pushed over the config wire: the
// one its States carry and its Accept compares.
uint64_t GatewayConfigId(const Config& config) {
  ConfigAssembler assembler;
  std::string error;
  auto status = ConfigAssembler::Status::kIncomplete;
  for (const auto& chunk : CreateConfigChunks(config)) {
    status = assembler.AddChunk(chunk, error);
  }
  EXPECT_EQ(status, ConfigAssembler::Status::kComplete) << error;
  SimBackend backend;
  Gateway gateway{backend, 1};
  EXPECT_TRUE(gateway.Reconfigure(assembler.config()));
  return gateway.snapshot().config_id;
}

// The main processor (bridge, devices layer) computes the config id from the
// config it parsed, the gateway from the config the wire delivered; one
// function computes both, so they diverge only if it reads a setting the wire
// does not carry (a main-processor-only one included) or the wire carries one
// it does not read. The first: the gateway's id for a config pushed over the
// wire equals the main processor's, commissioned or not. The second: every
// single-bit change to the serialized config that still decodes to another
// valid config changes the id, the commissioned bit among them.
// REQ-CONTRACT-05, REQ-SAFE-20: both ends' id, over every wire setting
TEST(ConfigWire, BothEndsComputeOneIdCoveringEveryWireSetting) {
  const auto config = EveryDeviceKindConfig();
  ASSERT_NO_THROW(Validate(config));
  const uint64_t id = ConfigurationId(config);
  EXPECT_EQ(GatewayConfigId(config), id);
  auto uncommissioned = config;
  uncommissioned.commissioned = false;
  const uint64_t uncommissioned_id = ConfigurationId(uncommissioned);
  EXPECT_NE(uncommissioned_id, id);
  EXPECT_EQ(GatewayConfigId(uncommissioned), uncommissioned_id);

  const auto bytes = SerializeConfig(config);
  std::size_t changed_offsets = 0;
  for (std::size_t offset = 0; offset < bytes.size(); ++offset) {
    bool changed = false;
    for (int bit = 0; bit < 8; ++bit) {
      auto mutated = bytes;
      mutated[offset] ^= static_cast<uint8_t>(1u << bit);
      Config decoded;
      if (!DeserializeConfig(mutated, decoded) || decoded == config) continue;
      try {
        Validate(decoded);
      } catch (const std::invalid_argument&) {
        continue;
      }
      changed = true;
      EXPECT_NE(ConfigurationId(decoded), id)
          << "byte " << offset << " bit " << bit << " of " << bytes.size();
    }
    changed_offsets += changed ? 1 : 0;
  }
  // Counts, text lengths and values at a bound decode to nothing valid when
  // changed; every other byte must, or the sweep proves little.
  EXPECT_GT(changed_offsets, bytes.size() * 3 / 4)
      << changed_offsets << " of " << bytes.size() << " bytes";

  // Constrained wire fields that single-bit flips silently skip because
  // Validate() or DeserializeConfig() rejects a one-byte mutation: mutate each
  // into another valid config and prove ConfigurationId() changes and matches
  // the gateway's id over the wire.
  const auto expect_id_changes = [](const char* label, const Config& base,
                                    const Config& mutated) {
    SCOPED_TRACE(label);
    ASSERT_NO_THROW(Validate(base));
    ASSERT_NO_THROW(Validate(mutated));
    const uint64_t base_id = ConfigurationId(base);
    const uint64_t mutated_id = ConfigurationId(mutated);
    EXPECT_NE(mutated_id, base_id);
    EXPECT_EQ(GatewayConfigId(mutated), mutated_id);
  };
  const auto check_mut = [&](const char* label, auto fn) {
    auto m = config;
    fn(m);
    expect_id_changes(label, config, m);
  };
  check_mut("arm.foc", [](Config& m) { m.motors[0].foc = true; });
  check_mut("roller.max_torque_current_a nonzero",
            [](Config& m) { m.motors[2].max_torque_current_a = 20; });
  {
    auto m = config;
    m.motors[2].max_torque_current_a = 0;
    expect_id_changes("roller.max_torque_current_a zero", config, m);
    auto no_foc = m;
    no_foc.motors[2].foc = false;
    expect_id_changes("roller.foc", m, no_foc);
  }
  check_mut("follower.master_id to 0",
            [](Config& m) { m.motors[1].master_id = 0; });
  {
    auto base = config;
    base.motors[2].max_torque_current_a = 0;
    auto m = base;
    m.motors[1].master_id = m.motors[2].id;
    expect_id_changes("follower.master_id retarget", base, m);
  }
  check_mut("arm.feedback", [](Config& m) {
    m.motors[0].feedback = Feedback::kRotor;
    m.motors[0].feedback_sensor_id = 0;
  });
  {
    auto base = config;
    base.sensors.push_back({12, "arm_encoder_alt", SensorKind::kCANcoder, 21,
                            "can_s2", false, 0.0});
    auto m = base;
    m.motors[0].feedback_sensor_id = 12;
    expect_id_changes("arm.feedback_sensor_id", base, m);
  }
  check_mut("referenced arm.id", [](Config& m) {
    m.motors[0].id = 101;
    m.motors[1].master_id = 101;
  });
  check_mut("referenced sensor.id", [](Config& m) {
    m.sensors[0].id = 110;
    m.motors[0].feedback_sensor_id = 110;
  });
  check_mut("referenced CAN bus", [](Config& m) {
    m.motors[0].bus = "canivore";
    m.motors[1].bus = "canivore";
    m.sensors[0].bus = "canivore";
  });
  check_mut("sensor.kind",
            [](Config& m) { m.sensors[1].kind = SensorKind::kCANcoder; });
  check_mut("encoder.kind",
            [](Config& m) { m.encoders[0].kind = EncoderKind::kDutyCycle; });
  check_mut("motors.size()", [](Config& m) { m.motors.pop_back(); });
  check_mut("sensors.size()", [](Config& m) { m.sensors.pop_back(); });
  check_mut("digital_inputs.size()",
            [](Config& m) { m.digital_inputs.pop_back(); });
  check_mut("digital_outputs.size()",
            [](Config& m) { m.digital_outputs.pop_back(); });
  check_mut("analog_inputs.size()",
            [](Config& m) { m.analog_inputs.pop_back(); });
  check_mut("encoders.size()", [](Config& m) { m.encoders.pop_back(); });
  check_mut("pwm_outputs.size()", [](Config& m) { m.pwm_outputs.pop_back(); });
  // Identical element fields in different device lists (id=1, name="dev",
  // channel/dio=0) must hash differently, proving list counts enter the hash.
  {
    Config with_di;
    with_di.digital_inputs.push_back({1, "dev", 0});
    Config with_do;
    with_do.digital_outputs.push_back({1, "dev", 0});
    Config with_ai;
    with_ai.analog_inputs.push_back({1, "dev", 0});
    Config with_pwm;
    with_pwm.pwm_outputs.push_back({1, "dev", 0});
    const std::array<uint64_t, 4> list_ids{
        ConfigurationId(with_di), ConfigurationId(with_do),
        ConfigurationId(with_ai), ConfigurationId(with_pwm)};
    for (std::size_t i = 0; i < list_ids.size(); ++i) {
      for (std::size_t j = i + 1; j < list_ids.size(); ++j) {
        EXPECT_NE(list_ids[i], list_ids[j]) << "list " << i << " vs " << j;
      }
    }
  }
}

// A robot brought up before its first mechanism has no device at all, and
// one with only a solenoid has no motor: both cross the wire like any other.
TEST(ConfigWire, ChunksAndAssemblesConfigLosslessly) {
  auto swerve = SwerveConfig(false);
  swerve.motors[1].master_id = swerve.motors[0].id;
  swerve.motors[1].oppose_master = true;
  swerve.motors[1].slots[2].gravity_type = GravityType::kArmCosine;
  for (auto& sensor : swerve.sensors) {
    if (sensor.kind != SensorKind::kPigeon2) continue;
    sensor.offset_rot = 0.125;
    sensor.inverted = true;
  }
  Config solenoid_only;
  solenoid_only.digital_outputs.push_back({40, "solenoid", 1});
  const std::pair<const char*, Config> rows[] = {
      {"swerve", swerve},
      {"no device", Config{}},
      {"a digital output and no motor", solenoid_only},
  };
  for (const auto& [label, cfg] : rows) {
    SCOPED_TRACE(label);
    auto chunks = CreateConfigChunks(cfg);
    EXPECT_GT(chunks.size(), 0u);
    for (const auto& ch : chunks) {
      EXPECT_LE(ch.size(), protocol::kMaxPayloadSize);
    }

    ConfigAssembler assembler;
    std::string err;
    ConfigAssembler::Status status = ConfigAssembler::Status::kIncomplete;
    for (const auto& ch : chunks) {
      status = assembler.AddChunk(ch, err);
    }
    EXPECT_EQ(status, ConfigAssembler::Status::kComplete) << err;
    EXPECT_EQ(assembler.config(), cfg);
    EXPECT_EQ(assembler.config_id(), ConfigurationId(cfg));
  }
}

// A valid Config holding every device list at its cap with every name and
// bus at its longest: it serializes to kMaxSerializedConfigSize.
Config FullyCappedConfig() {
  Config config;
  config.motors.resize(kMaxMotors);
  config.sensors.resize(kMaxSensors);
  config.digital_inputs.resize(kMaxDigitalInputs);
  config.digital_outputs.resize(kMaxDigitalOutputs);
  config.analog_inputs.resize(kMaxAnalogInputs);
  config.encoders.resize(kMaxEncoders);
  config.pwm_outputs.resize(kMaxPwmOutputs);
  config.leds.resize(kMaxLeds);
  uint16_t next_id = 1;
  const auto name_devices = [&](auto& devices) {
    for (auto& device : devices) {
      device.id = next_id++;
      const auto suffix = std::to_string(device.id);
      device.name = std::string(63 - suffix.size(), 'n') + suffix;
    }
  };
  name_devices(config.motors);
  name_devices(config.sensors);
  name_devices(config.digital_inputs);
  name_devices(config.digital_outputs);
  name_devices(config.analog_inputs);
  name_devices(config.encoders);
  name_devices(config.pwm_outputs);
  name_devices(config.leds);
  int next_can_id = 0;
  const auto assign_can = [&](auto& devices) {
    for (auto& d : devices) {
      d.bus.assign(63, 'b');
      d.can_id = next_can_id++;
    }
  };
  assign_can(config.motors);
  assign_can(config.sensors);
  assign_can(config.leds);
  int next_dio = 0;
  for (auto& input : config.digital_inputs) input.dio = next_dio++;
  for (auto& output : config.digital_outputs) output.dio = next_dio++;
  for (auto& encoder : config.encoders) {
    encoder.dio_a = next_dio++;
    encoder.dio_b = next_dio++;
  }
  for (std::size_t i = 0; i < config.analog_inputs.size(); ++i)
    config.analog_inputs[i].channel = static_cast<int>(i);
  for (std::size_t i = 0; i < config.pwm_outputs.size(); ++i)
    config.pwm_outputs[i].channel = static_cast<int>(i);
  return config;
}

// REQ-CONTRACT-02: fully capped Config serializes at exact maximum and
// round-trips through chunk assembly
TEST(ConfigWire, FullyCappedSerializationMatchesAssemblyLimit) {
  const auto config = FullyCappedConfig();
  ASSERT_NO_THROW(Validate(config));
  EXPECT_EQ(SerializeConfig(config).size(), kMaxSerializedConfigSize);

  const auto chunks = CreateConfigChunks(config);
  ConfigAssembler assembler;
  std::string error;
  for (std::size_t i = chunks.size(); i > 0; --i) {
    EXPECT_EQ(assembler.AddChunk(chunks[i - 1], error),
              i == 1 ? ConfigAssembler::Status::kComplete
                     : ConfigAssembler::Status::kIncomplete);
  }
  EXPECT_EQ(assembler.config(), config);
}

// REQ-CONTRACT-02: DeserializeConfig rejects every truncated prefix, a
// trailing byte, and each of the 7 device list counts at cap + 1 even when the
// wire buffer carries cap + 1 complete records.
TEST(ConfigWire, DeserializeConfigRejectsTruncatedTrailingAndOverCapCounts) {
  const auto cfg = EveryDeviceKindConfig();
  const auto ser = SerializeConfig(cfg);
  Config decoded;
  ASSERT_TRUE(DeserializeConfig(ser, decoded));
  EXPECT_EQ(decoded, cfg);

  for (std::size_t i = 0; i < ser.size(); ++i) {
    EXPECT_FALSE(
        DeserializeConfig(std::span<const uint8_t>{ser.data(), i}, decoded))
        << "prefix " << i;
  }
  auto trailing = ser;
  trailing.push_back(0);
  EXPECT_FALSE(DeserializeConfig(trailing, decoded));

  struct ListSpec {
    const char* name;
    std::size_t list_index;
    std::size_t cap;
    void (*add_one)(Config&);
  };
  const std::array<ListSpec, 8> lists{{
      {"motors", 0, kMaxMotors,
       [](Config& c) { c.motors.push_back(MotorConfig{}); }},
      {"sensors", 1, kMaxSensors,
       [](Config& c) { c.sensors.push_back(SensorConfig{}); }},
      {"digital_inputs", 2, kMaxDigitalInputs,
       [](Config& c) { c.digital_inputs.push_back(DigitalInputConfig{}); }},
      {"digital_outputs", 3, kMaxDigitalOutputs,
       [](Config& c) { c.digital_outputs.push_back(DigitalOutputConfig{}); }},
      {"analog_inputs", 4, kMaxAnalogInputs,
       [](Config& c) { c.analog_inputs.push_back(AnalogInputConfig{}); }},
      {"encoders", 5, kMaxEncoders,
       [](Config& c) { c.encoders.push_back(EncoderConfig{}); }},
      {"pwm_outputs", 6, kMaxPwmOutputs,
       [](Config& c) { c.pwm_outputs.push_back(PwmConfig{}); }},
      {"leds", 7, kMaxLeds, [](Config& c) { c.leds.push_back(LedConfig{}); }},
  }};

  constexpr std::size_t kHeaderBytes = 17;
  for (const auto& spec : lists) {
    SCOPED_TRACE(spec.name);
    Config one;
    spec.add_one(one);
    const auto one_bytes = SerializeConfig(one);
    const std::size_t count_offset = kHeaderBytes + spec.list_index * 2;
    const std::size_t trailing_count_bytes = (7 - spec.list_index) * 2;
    ASSERT_GT(one_bytes.size(), count_offset + 2 + trailing_count_bytes);
    const std::span<const uint8_t> record{
        one_bytes.data() + count_offset + 2,
        one_bytes.size() - (count_offset + 2) - trailing_count_bytes};

    const auto build_with_count = [&](std::size_t count) {
      std::vector<uint8_t> buf;
      buf.reserve(count_offset + 2 + count * record.size() +
                  trailing_count_bytes);
      buf.insert(buf.end(), one_bytes.begin(),
                 one_bytes.begin() + static_cast<std::ptrdiff_t>(count_offset));
      buf.push_back(static_cast<uint8_t>(count & 0xFFu));
      buf.push_back(static_cast<uint8_t>(count >> 8));
      for (std::size_t i = 0; i < count; ++i) {
        buf.insert(buf.end(), record.begin(), record.end());
      }
      buf.insert(buf.end(), trailing_count_bytes, uint8_t{0});
      return buf;
    };

    const auto at_cap = build_with_count(spec.cap);
    EXPECT_TRUE(DeserializeConfig(at_cap, decoded));
    const auto over_cap = build_with_count(spec.cap + 1);
    EXPECT_FALSE(DeserializeConfig(over_cap, decoded));
  }
}

// UDP reorders and duplicates datagrams: chunks reassemble in any order, a
// repeated chunk is ignored even when its bytes differ, and a transfer whose
// bytes do not match the header's CRC is refused.
// REQ-CONTRACT-04: out-of-order reassembly, duplicates ignored, CRC checked
TEST(ConfigWire, ReassemblesOutOfOrderIgnoresDuplicatesAndChecksTheCrc) {
  const auto config = SwerveConfig(false);
  const auto chunks = CreateConfigChunks(config, 200);
  ASSERT_GT(chunks.size(), 2u);
  const auto corrupted = [](std::vector<uint8_t> chunk) {
    chunk.back() ^= 0xff;  // a data byte; the header stays consistent
    return chunk;
  };
  ConfigAssembler assembler;
  std::string error;
  for (std::size_t i = chunks.size(); i > 0; --i) {
    const bool last = i == 1;
    SCOPED_TRACE(i - 1);
    EXPECT_EQ(assembler.AddChunk(chunks[i - 1], error),
              last ? ConfigAssembler::Status::kComplete
                   : ConfigAssembler::Status::kIncomplete)
        << error;
    if (!last) {
      EXPECT_EQ(assembler.AddChunk(corrupted(chunks[i - 1]), error),
                ConfigAssembler::Status::kIncomplete)
          << error;
    }
  }
  EXPECT_EQ(assembler.config(), config);

  ConfigAssembler damaged;
  for (std::size_t i = 0; i < chunks.size(); ++i) {
    EXPECT_EQ(
        damaged.AddChunk(i == 1 ? corrupted(chunks[i]) : chunks[i], error),
        i + 1 == chunks.size() ? ConfigAssembler::Status::kCrcMismatch
                               : ConfigAssembler::Status::kIncomplete)
        << error;
  }
}

// REQ-CONTRACT-04: oversized chunk metadata is rejected before assembly
TEST(ConfigWire, RejectsUnboundedChunkMetadataAndRecovers) {
  const auto config = SwerveConfig(false);
  const auto chunks = CreateConfigChunks(config, 200);
  ASSERT_GT(chunks.size(), 1u);
  ConfigChunkHeader original;
  std::memcpy(&original, chunks.front().data(), sizeof(original));
  std::vector<ConfigChunkHeader> invalid;
  auto header = original;
  header.total_bytes = std::numeric_limits<uint32_t>::max();
  invalid.push_back(header);
  header = original;
  header.chunk_count = std::numeric_limits<uint16_t>::max();
  invalid.push_back(header);
  header = original;
  header.chunk_index = header.chunk_count;
  invalid.push_back(header);
  header = original;
  header.total_bytes = header.chunk_bytes - 1;
  header.chunk_count = 1;
  header.chunk_index = 0;
  invalid.push_back(header);
  header = original;
  header.total_bytes = header.chunk_bytes - 1;
  header.chunk_count = 2;
  header.chunk_index = 1;
  invalid.push_back(header);
  header = original;
  header.total_bytes = header.chunk_bytes + 1;
  header.chunk_count = 3;
  header.chunk_index = 1;
  invalid.push_back(header);
  header = original;
  header.chunk_bytes = kMaxConfigChunkData + 1;
  invalid.push_back(header);
  header = original;
  header.chunk_bytes = 0;
  invalid.push_back(header);

  for (const auto& bad_header : invalid) {
    SCOPED_TRACE(::testing::Message() << "bytes=" << bad_header.total_bytes
                                      << " count=" << bad_header.chunk_count
                                      << " index=" << bad_header.chunk_index
                                      << " payload=" << bad_header.chunk_bytes);
    std::vector<uint8_t> bad_chunk(sizeof(ConfigChunkHeader) +
                                   bad_header.chunk_bytes);
    std::memcpy(bad_chunk.data(), &bad_header, sizeof(bad_header));
    ConfigAssembler assembler;
    std::string error;
    // AddChunk refuses each of these headers on its own geometry, before it
    // starts a transfer or writes any byte into its fixed assembly buffer,
    // rather than eventually failing CRC or deserialization.
    static_assert(
        noexcept(assembler.AddChunk(std::span<const uint8_t>{}, error)));
    EXPECT_EQ(assembler.AddChunk(bad_chunk, error),
              ConfigAssembler::Status::kInvalidChunk);
    ExpectAssembles(assembler, chunks, config);
  }
}

// A header consistent in every other respect (stride, count, index, final
// chunk size) but describing a transfer one byte past the assembly buffer is
// refused, whatever its stride, so no chunk of it is written; a transfer at
// both ceilings, kMaxSerializedConfigSize bytes in kMaxConfigChunkCount
// one-byte chunks, assembles. (kMaxConfigChunkCount equals
// kMaxSerializedConfigSize, and a chunk carries at least one byte, so a
// consistent header past the count ceiling is past the size ceiling too.)
// REQ-CONTRACT-04: oversized chunk metadata is rejected
TEST(ConfigWire, RefusesAConsistentTransferPastTheCeilingsAndRecovers) {
  const auto config = FullyCappedConfig();
  ASSERT_NO_THROW(Validate(config));
  ConfigAssembler assembler;
  std::string error;
  {
    SCOPED_TRACE("at both ceilings");
    const auto chunks =
        CreateConfigChunks(config, sizeof(ConfigChunkHeader) + 1);
    ASSERT_EQ(chunks.size(), kMaxConfigChunkCount);
    for (std::size_t i = 0; i < chunks.size(); ++i) {
      ASSERT_EQ(assembler.AddChunk(chunks[i], error),
                i + 1 == chunks.size() ? ConfigAssembler::Status::kComplete
                                       : ConfigAssembler::Status::kIncomplete)
          << i << ": " << error;
    }
    EXPECT_EQ(assembler.config(), config);
  }
  constexpr uint32_t kPastSize = kMaxSerializedConfigSize + 1;
  for (const std::size_t stride : {kMaxConfigChunkData, std::size_t{1}}) {
    const auto count = static_cast<uint32_t>((kPastSize + stride - 1) / stride);
    for (const uint32_t index : {uint32_t{0}, count - 1}) {
      ConfigChunkHeader header;
      header.config_id = ConfigurationId(config) + 1;
      header.total_bytes = kPastSize;
      header.chunk_count = static_cast<uint16_t>(count);
      header.chunk_index = static_cast<uint16_t>(index);
      header.chunk_bytes = static_cast<uint32_t>(
          std::min<std::size_t>(stride, kPastSize - index * stride));
      SCOPED_TRACE(::testing::Message()
                   << "stride=" << stride << " count=" << count
                   << " index=" << index << " bytes=" << header.chunk_bytes);
      ASSERT_EQ(static_cast<std::size_t>(header.chunk_count), count);
      std::vector<uint8_t> chunk(sizeof(ConfigChunkHeader) + header.chunk_bytes,
                                 0xa5);
      EncodeConfigChunkHeader(header, chunk.data());
      EXPECT_EQ(assembler.AddChunk(chunk, error),
                ConfigAssembler::Status::kInvalidChunk);
      ExpectAssembles(assembler, CreateConfigChunks(config), config);
    }
  }
}

// REQ-CONTRACT-04: mid-transfer changes to any header field (total_bytes,
// total_crc32, chunk_count, or non-final chunk_bytes/stride) are rejected and
// the assembler recovers for the next transfer.
TEST(ConfigWire, RejectsChangedTransferTotalsAndRecovers) {
  const auto config = SwerveConfig(false);
  const auto chunks = CreateConfigChunks(config, 200);
  ASSERT_GT(chunks.size(), 2u);

  enum class Field { kTotalBytes, kTotalCrc32, kChunkCount, kStride };
  for (const Field field : {Field::kTotalBytes, Field::kTotalCrc32,
                            Field::kChunkCount, Field::kStride}) {
    SCOPED_TRACE(field == Field::kTotalBytes   ? "total_bytes"
                 : field == Field::kTotalCrc32 ? "total_crc32"
                 : field == Field::kChunkCount ? "chunk_count"
                                               : "stride");
    ConfigAssembler assembler;
    std::string error;
    ASSERT_EQ(assembler.AddChunk(chunks.front(), error),
              ConfigAssembler::Status::kIncomplete);

    auto changed = chunks[1];
    ConfigChunkHeader header = DecodeConfigChunkHeader(changed.data());
    if (field == Field::kTotalBytes) {
      const uint32_t stride = header.chunk_bytes;
      header.total_bytes = (header.total_bytes % stride == 1)
                               ? header.total_bytes + 1
                               : header.total_bytes - 1;
    } else if (field == Field::kTotalCrc32) {
      header.total_crc32 ^= 1u;
    } else if (field == Field::kChunkCount) {
      ++header.chunk_count;
    } else {
      const uint32_t stride = header.chunk_bytes;
      const uint32_t total = header.total_bytes;
      const uint16_t count = header.chunk_count;
      uint32_t alt_stride = 0;
      for (const uint32_t cand : {stride - 1, stride + 1}) {
        if (cand > 0 && cand <= kMaxConfigChunkData &&
            (total + cand - 1) / cand == count && cand <= total - cand) {
          alt_stride = cand;
          break;
        }
      }
      ASSERT_NE(alt_stride, 0u);
      header.chunk_bytes = alt_stride;
      changed.resize(sizeof(ConfigChunkHeader) + alt_stride, 0);
    }
    EncodeConfigChunkHeader(header, changed.data());

    if (field != Field::kChunkCount) {
      // Standalone, this chunk passes every single-chunk check, proving
      // rejection below comes from the mid-transfer metadata check itself.
      ConfigAssembler standalone;
      std::string standalone_err;
      ASSERT_EQ(standalone.AddChunk(changed, standalone_err),
                ConfigAssembler::Status::kIncomplete)
          << standalone_err;
    }

    EXPECT_EQ(assembler.AddChunk(changed, error),
              ConfigAssembler::Status::kInvalidChunk);
    ExpectAssembles(assembler, chunks, config);
  }
}

TEST(ConfigWire, RejectsCeilingViolations) {
  auto cfg = SwerveConfig(false);
  cfg.motors[0].stator_limit_a = 200.0;
  auto res = CheckCeilings(cfg);
  EXPECT_FALSE(res.ok);

  auto chunks = CreateConfigChunks(cfg);
  ConfigAssembler assembler;
  std::string err;
  ConfigAssembler::Status status = ConfigAssembler::Status::kIncomplete;
  for (const auto& ch : chunks) {
    status = assembler.AddChunk(ch, err);
  }
  EXPECT_EQ(status, ConfigAssembler::Status::kCeilingExceeded);
}

// Chunk headers and ACKs are little-endian on the wire whatever the host's
// byte order, like every other payload (REQ-CONTRACT-03).
// REQ-CONTRACT-03
TEST(ConfigWire, ChunkHeaderAndAckAreLittleEndian) {
  // Explicit 24-byte LE golden vector with distinct non-zero bytes in every
  // header field (config_id, total_crc32, total_bytes, chunk_index,
  // chunk_count, chunk_bytes).
  ConfigChunkHeader hdr{};
  hdr.config_id = 0x0102030405060708ull;
  hdr.total_crc32 = 0x11121314u;
  hdr.total_bytes = 0x21222324u;
  hdr.chunk_index = 0x3132u;
  hdr.chunk_count = 0x4142u;
  hdr.chunk_bytes = 0x51525354u;
  const std::array<uint8_t, sizeof(ConfigChunkHeader)> expected_hdr{
      0x08, 0x07, 0x06, 0x05, 0x04, 0x03, 0x02, 0x01,  // config_id
      0x14, 0x13, 0x12, 0x11,                          // total_crc32
      0x24, 0x23, 0x22, 0x21,                          // total_bytes
      0x32, 0x31,                                      // chunk_index
      0x42, 0x41,                                      // chunk_count
      0x54, 0x53, 0x52, 0x51,                          // chunk_bytes
  };
  std::array<uint8_t, sizeof(ConfigChunkHeader)> hdr_bytes{};
  EncodeConfigChunkHeader(hdr, hdr_bytes.data());
  EXPECT_EQ(hdr_bytes, expected_hdr);
  const ConfigChunkHeader decoded_hdr =
      DecodeConfigChunkHeader(expected_hdr.data());
  EXPECT_EQ(decoded_hdr.config_id, hdr.config_id);
  EXPECT_EQ(decoded_hdr.total_crc32, hdr.total_crc32);
  EXPECT_EQ(decoded_hdr.total_bytes, hdr.total_bytes);
  EXPECT_EQ(decoded_hdr.chunk_index, hdr.chunk_index);
  EXPECT_EQ(decoded_hdr.chunk_count, hdr.chunk_count);
  EXPECT_EQ(decoded_hdr.chunk_bytes, hdr.chunk_bytes);

  const auto config = SwerveConfig(true);
  const auto chunks = CreateConfigChunks(config);
  ASSERT_FALSE(chunks.empty());
  const auto id = ConfigurationId(config);
  const auto& first = chunks.front();
  ASSERT_GE(first.size(), sizeof(ConfigChunkHeader));
  for (int i = 0; i < 8; ++i)
    EXPECT_EQ(first[i], static_cast<uint8_t>(id >> (8 * i)));
  const auto serialized = SerializeConfig(config);
  const auto crc = ComputeCrc32(serialized);
  for (int i = 0; i < 4; ++i)
    EXPECT_EQ(first[8 + i], static_cast<uint8_t>(crc >> (8 * i)));
  const auto total = static_cast<uint32_t>(serialized.size());
  for (int i = 0; i < 4; ++i)
    EXPECT_EQ(first[12 + i], static_cast<uint8_t>(total >> (8 * i)));
  EXPECT_EQ(first[16], 0);  // chunk_index 0
  EXPECT_EQ(first[17], 0);
  EXPECT_EQ(first[18], static_cast<uint8_t>(chunks.size()));
  EXPECT_EQ(first[19], 0);
  const auto chunk_bytes =
      static_cast<uint32_t>(first.size() - sizeof(ConfigChunkHeader));
  ASSERT_GT(chunk_bytes, 255u);
  for (int i = 0; i < 4; ++i)
    EXPECT_EQ(first[20 + i], static_cast<uint8_t>(chunk_bytes >> (8 * i)));

  ConfigAckPayload ack{};
  ack.config_id = 0x0102030405060708ull;
  ack.status = ConfigAckStatus::kBackendFailed;
  std::memcpy(ack.reason, "backend failed", 14);
  std::array<uint8_t, sizeof(ConfigAckPayload)> bytes{};
  ASSERT_EQ(EncodeConfigAck(ack, bytes), bytes.size());
  std::array<uint8_t, sizeof(ConfigAckPayload)> expected_ack{};
  const std::array<uint8_t, 9> prefix{8, 7, 6, 5, 4, 3, 2, 1, 4};
  std::copy(prefix.begin(), prefix.end(), expected_ack.begin());
  std::memcpy(expected_ack.data() + 9, "backend failed", 14);
  EXPECT_EQ(bytes, expected_ack);

  ConfigAckPayload decoded_ack{};
  ASSERT_TRUE(DecodeConfigAck(expected_ack, decoded_ack));
  EXPECT_EQ(decoded_ack.config_id, ack.config_id);
  EXPECT_EQ(decoded_ack.status, ack.status);
  EXPECT_EQ(std::memcmp(decoded_ack.reason, ack.reason, sizeof(ack.reason)), 0);
}

// The serialized config body both ends agree on byte for byte, one device
// of every kind: each integer (a signed one as its two's-complement bits)
// and IEEE 754 double little-endian, each string a u16 length then its
// bytes, each device list a u16 count.
// REQ-CONTRACT-03
TEST(ConfigWire, SerializedConfigIsLittleEndian) {
  Config config;
  config.period_us = 5000;
  config.command_timeout_us = 100000;
  config.status_hz = 200;
  config.commissioned = true;
  MotorConfig motor;
  motor.id = 0x0102;
  motor.name = "m";
  motor.can_id = 0x01020304;
  motor.feedback = Feedback::kRemoteCANcoder;
  motor.feedback_sensor_id = 0x0506;
  motor.reverse_limit_switch = LimitSwitch::kDisabled;
  motor.slots[0].p = 1.5;
  motor.slots[0].gravity_type = GravityType::kArmCosine;
  motor.motion_magic_expo_kv = 0.25;
  motor.motion_magic_expo_ka = 0.5;
  motor.foc = true;
  motor.max_torque_current_a = 0.5;
  config.motors.push_back(motor);
  SensorConfig sensor{0x0708, "s",  SensorKind::kPigeon2, 0x11121314, "cv",
                      true,   -0.25};
  sensor.proximity_threshold_m = 0.5;
  sensor.proximity_hysteresis_m = 0.25;
  sensor.min_signal_strength = 2048.0;
  sensor.fov_range_x_deg = 16.0;
  sensor.fov_range_y_deg = 16.0;
  config.sensors.push_back(sensor);
  config.digital_inputs.push_back({0x0901, "a", 0x21222324});
  config.digital_outputs.push_back({0x0902, "b", 0x31323334});
  config.analog_inputs.push_back({0x0903, "c", 0x41424344});
  config.encoders.push_back(
      {0x0904, "e", EncoderKind::kDutyCycle, 0x51525354, -1, 2048, 0.5});
  config.pwm_outputs.push_back({0x0905, "p", 0x61626364});
  std::vector<uint8_t> expected{
      0x88, 0x13, 0,    0,    0xA0, 0x86, 0x01, 0,    0,    0,    0,    0,
      0,    0,    0x69, 0x40, 1,    1,    0,    0x02, 0x01, 1,    0,    'm',
      0x04, 0x03, 0x02, 0x01, 6,    0,    'c',  'a',  'n',  '_',  's',  '2',
      0,    1,    0,    0,    0,    0,    0,    0,    0,    0,    0,    0x44,
      0x40, 0,    0,    0,    0,    0,    0,    0x54, 0x40, 0,    0,    0,
      0,    0,    0,    0x28, 0x40, 1,    0x06, 0x05, 0,    0,    0,    0,
      0,    0,    0xF0, 0x3F, 0,    0,    0,    0,    0,    0,    0xF0, 0x3F,
      0,    0,    0,    0,    0,    0,    0,    0,    0xF0, 0xBF, 0,    0,
      0,    0,    0,    0,    0xF0, 0x3F, 0,    2,    0,    0,    0,    0,
      0,    0,    0x59, 0x40, 0,    0,    0,    0,    0,    0,    0x34, 0x40,
      0,    0,    0,    0,    0,    0,    0x44, 0x40, 0,    0,    0,    0,
      0,    0,    0,    0,    0,    0,    0,    0,    0,    0,    0xD0, 0x3F,
      0,    0,    0,    0,    0,    0,    0xE0, 0x3F, 0,    0,    0,    0,
      0,    0,    0xF8, 0x3F};
  expected.insert(expected.end(), size_t{6} * 8, uint8_t{0});
  expected.push_back(1);
  expected.insert(expected.end(), size_t{2} * (7 * 8 + 1), uint8_t{0});
  expected.insert(
      expected.end(),
      {0,    0,    1,    0,    0,    0,    0,    0,    0,    0xE0, 0x3F, 1,
       0,    0x08, 0x07, 1,    0,    's',  2,    0x14, 0x13, 0x12, 0x11, 2,
       0,    'c',  'v',  1,    0,    0,    0,    0,    0,    0,    0xD0, 0xBF,
       0,    0,    0,    0,    0,    0,    0,    0,    0,    0,    0,    0,
       0,    0,    0,    0,    0,    0,    0,    0,    0,    0,    0xE0, 0x3F,
       0,    0,    0,    0,    0,    0,    0xD0, 0x3F, 0,    0,    0,    0,
       0,    0,    0xA0, 0x40, 0,    0,    0,    0,    0,    0,    0,    0,
       0,    0,    0,    0,    0,    0,    0,    0,    0,    0,    0,    0,
       0,    0,    0x30, 0x40, 0,    0,    0,    0,    0,    0,    0x30, 0x40,
       1,    0,    0x01, 0x09, 1,    0,    'a',  0x24, 0x23, 0x22, 0x21, 1,
       0,    0x02, 0x09, 1,    0,    'b',  0x34, 0x33, 0x32, 0x31, 1,    0,
       0x03, 0x09, 1,    0,    'c',  0x44, 0x43, 0x42, 0x41, 1,    0,    0x04,
       0x09, 1,    0,    'e',  2,    0x54, 0x53, 0x52, 0x51, 0xFF, 0xFF, 0xFF,
       0xFF, 0,    0,    0,    0,    0,    0,    0xA0, 0x40, 0,    0,    0,
       0,    0,    0,    0xE0, 0x3F, 1,    0,    0x05, 0x09, 1,    0,    'p',
       0x64, 0x63, 0x62, 0x61, 0,    0});
  EXPECT_EQ(SerializeConfig(config), expected);
  Config decoded;
  ASSERT_TRUE(DeserializeConfig(expected, decoded));
  EXPECT_EQ(decoded, config);
}

TEST(ConfigWire, PersistenceValidatesCrcAndAssemblerResetsAfterCompletion) {
  const auto config = SwerveConfig(true);
  auto bytes = PersistedConfig(config);
  Config loaded;
  ASSERT_TRUE(LoadPersistedConfig(bytes, loaded));
  EXPECT_EQ(loaded, config);
  // period_us's low bit: a body that still decodes and validates.
  bytes[kPersistedConfigHeaderBytes] ^= 1;
  EXPECT_FALSE(LoadPersistedConfig(bytes, loaded));
  EXPECT_FALSE(LoadPersistedConfig({}, loaded));
  auto invalid = config;
  invalid.motors[0].max_voltage = -1;
  EXPECT_FALSE(LoadPersistedConfig(PersistedConfig(invalid), loaded));
  auto chunks = CreateConfigChunks(config, 200);
  ASSERT_GT(chunks.size(), 1u);
  ConfigAssembler assembler;
  ExpectAssembles(assembler, chunks, config);
  std::string error;
  EXPECT_EQ(assembler.AddChunk(chunks[0], error),
            ConfigAssembler::Status::kIncomplete);
}

// Allocation-free config codec helpers match their vector-returning
// counterparts byte for byte, reject undersized output spans, and agree with
// Validate()/ConfigurationId() on valid and invalid configs.
// REQ-CONTRACT-05, REQ-CONTRACT-06
TEST(ConfigWire, AllocationFreeHelpersMatchWireBytesAndValidation) {
  const auto config = SwerveConfig(true);
  const auto expected_ser = SerializeConfig(config);
  const auto expected_persisted = PersistedConfig(config);

  std::array<uint8_t, kMaxSerializedConfigSize> ser_buf{};
  const std::size_t ser_len = SerializeConfigInto(config, ser_buf);
  ASSERT_EQ(ser_len, expected_ser.size());
  EXPECT_TRUE(
      std::equal(expected_ser.begin(), expected_ser.end(), ser_buf.begin()));
  EXPECT_EQ(SerializeConfigInto(config, std::span{ser_buf}.first(ser_len - 1)),
            0u);

  std::array<uint8_t, kMaxPersistedConfigSize> persist_buf{};
  const std::size_t persist_len = PersistedConfigInto(config, persist_buf);
  ASSERT_EQ(persist_len, expected_persisted.size());
  EXPECT_TRUE(std::equal(expected_persisted.begin(), expected_persisted.end(),
                         persist_buf.begin()));
  EXPECT_EQ(PersistedConfigInto(config,
                                std::span{persist_buf}.first(persist_len - 1)),
            0u);

  EXPECT_TRUE(IsValid(config));
  EXPECT_EQ(TryConfigurationId(config), ConfigurationId(config));

  Config bad_name = config;
  bad_name.motors[0].name = std::string(kMaxConfigNameLength + 1, 'a');
  EXPECT_TRUE(bad_name.motors[0].name.overflowed());
  EXPECT_FALSE(IsValid(bad_name));
  EXPECT_EQ(TryConfigurationId(bad_name), 0u);
  EXPECT_THROW(Validate(bad_name), std::invalid_argument);
}

// ConfigAssembler verifies that the deserialized Config is valid and its
// TryConfigurationId matches hdr.config_id before returning kComplete, and
// preserves hdr.config_id across every refusal reset so Endpoint::Tick stamps
// the transfer's id onto refusal ACKs (while clearing assembly state).
// REQ-SAFE-21, REQ-CONTRACT-04, REQ-CONTRACT-05, REQ-OPS-20
TEST(ConfigWire, RefusalsPreserveHeaderConfigIdAndRejectIdMismatch) {
  const auto valid = SwerveConfig(true);
  const uint64_t valid_id = ConfigurationId(valid);
  ASSERT_NE(valid_id, 0u);

  const auto make_single_chunk =
      [](uint64_t config_id, std::span<const uint8_t> body, uint32_t crc) {
        std::vector<uint8_t> chunk(sizeof(ConfigChunkHeader) + body.size());
        ConfigChunkHeader hdr{};
        hdr.config_id = config_id;
        hdr.total_crc32 = crc;
        hdr.total_bytes = static_cast<uint32_t>(body.size());
        hdr.chunk_index = 0;
        hdr.chunk_count = 1;
        hdr.chunk_bytes = static_cast<uint32_t>(body.size());
        EncodeConfigChunkHeader(hdr, chunk.data());
        std::memcpy(chunk.data() + sizeof(ConfigChunkHeader), body.data(),
                    body.size());
        return chunk;
      };

  // 1. Valid payload and valid CRC, but mismatched hdr.config_id must be
  // rejected as kMalformedConfig while preserving the rejected hdr.config_id.
  {
    const uint64_t wrong_id = valid_id ^ 0x55AAULL;
    auto chunks = CreateConfigChunks(valid, 200);
    ASSERT_GT(chunks.size(), 1u);
    for (auto& ch : chunks) {
      ConfigChunkHeader hdr = DecodeConfigChunkHeader(ch.data());
      hdr.config_id = wrong_id;
      EncodeConfigChunkHeader(hdr, ch.data());
    }
    ConfigAssembler assembler;
    std::string error;
    ExpectFinalChunkStatus(assembler, chunks,
                           ConfigAssembler::Status::kMalformedConfig, error);
    EXPECT_EQ(assembler.config_id(), wrong_id);
    EXPECT_FALSE(error.empty());
    // Assembly state was cleared, so a valid transfer completes cleanly next.
    ExpectAssembles(assembler, CreateConfigChunks(valid, 200), valid);
    EXPECT_EQ(assembler.config_id(), valid_id);
  }

  // 2. Deserializable but invalid config (TryConfigurationId == 0) is rejected
  // even when hdr.config_id == 0 (0 must never match 0).
  {
    Config invalid;
    MotorConfig motor = MakeMotor(1, "bad_motor", 1);
    motor.max_voltage = -1.0;
    invalid.motors.push_back(motor);
    ASSERT_EQ(TryConfigurationId(invalid), 0u);
    const auto body = SerializeConfig(invalid);
    ASSERT_LE(body.size(), kMaxConfigChunkData);
    const uint32_t crc = ComputeCrc32(body);
    const auto zero_id_chunk = make_single_chunk(0, body, crc);
    ConfigAssembler assembler;
    std::string error;
    EXPECT_EQ(assembler.AddChunk(zero_id_chunk, error),
              ConfigAssembler::Status::kMalformedConfig);
    EXPECT_EQ(assembler.config_id(), 0u);

    constexpr uint64_t kNonZeroId = 0x123456789ABCDEF0ULL;
    const auto nonzero_id_chunk = make_single_chunk(kNonZeroId, body, crc);
    EXPECT_EQ(assembler.AddChunk(nonzero_id_chunk, error),
              ConfigAssembler::Status::kMalformedConfig);
    EXPECT_EQ(assembler.config_id(), kNonZeroId);
  }

  // 3. CRC mismatch preserves hdr.config_id.
  {
    auto chunks = CreateConfigChunks(valid, 200);
    chunks.front().back() ^= 0xFF;
    ConfigAssembler assembler;
    std::string error;
    ExpectFinalChunkStatus(assembler, chunks,
                           ConfigAssembler::Status::kCrcMismatch, error);
    EXPECT_EQ(assembler.config_id(), valid_id);
  }

  // 4. Undeserializable payload with valid CRC preserves hdr.config_id.
  {
    constexpr uint64_t kMalformedId = 0xCAFEBABE11223344ULL;
    const std::array<uint8_t, 8> garbage{1, 2, 3, 4, 5, 6, 7, 8};
    const auto chunk =
        make_single_chunk(kMalformedId, garbage, ComputeCrc32(garbage));
    ConfigAssembler assembler;
    std::string error;
    EXPECT_EQ(assembler.AddChunk(chunk, error),
              ConfigAssembler::Status::kMalformedConfig);
    EXPECT_EQ(assembler.config_id(), kMalformedId);
  }

  // 5. Ceiling violation preserves hdr.config_id.
  {
    auto ceiling = valid;
    ceiling.motors[0].stator_limit_a = 200.0;
    const uint64_t ceiling_id = ConfigurationId(ceiling);
    ASSERT_NE(ceiling_id, 0u);
    ConfigAssembler assembler;
    std::string error;
    ExpectFinalChunkStatus(assembler, CreateConfigChunks(ceiling, 200),
                           ConfigAssembler::Status::kCeilingExceeded, error);
    EXPECT_EQ(assembler.config_id(), ceiling_id);
  }

  // 6. Mid-transfer inconsistent chunk metadata preserves hdr.config_id and
  // resets assembly state so a subsequent transfer succeeds.
  {
    const auto chunks = CreateConfigChunks(valid, 200);
    ASSERT_GT(chunks.size(), 2u);
    ConfigAssembler assembler;
    std::string error;
    ASSERT_EQ(assembler.AddChunk(chunks[0], error),
              ConfigAssembler::Status::kIncomplete);
    auto bad_meta = chunks[1];
    ConfigChunkHeader hdr = DecodeConfigChunkHeader(bad_meta.data());
    ++hdr.total_bytes;
    EncodeConfigChunkHeader(hdr, bad_meta.data());
    EXPECT_EQ(assembler.AddChunk(bad_meta, error),
              ConfigAssembler::Status::kInvalidChunk);
    EXPECT_EQ(assembler.config_id(), valid_id);
    ExpectAssembles(assembler, chunks, valid);
    EXPECT_EQ(assembler.config_id(), valid_id);
  }

  // 7. A chunk shorter than ConfigChunkHeader reports config_id == 0 (never
  // leaking a prior transfer's id) without disturbing an in-progress assembly,
  // and explicit Reset() clears config_id to 0.
  {
    const auto chunks = CreateConfigChunks(valid, 200);
    ASSERT_GT(chunks.size(), 1u);
    ConfigAssembler assembler;
    std::string error;
    ASSERT_EQ(assembler.AddChunk(chunks[0], error),
              ConfigAssembler::Status::kIncomplete);
    EXPECT_EQ(assembler.config_id(), valid_id);
    const std::array<uint8_t, 4> tiny{1, 2, 3, 4};
    EXPECT_EQ(assembler.AddChunk(tiny, error),
              ConfigAssembler::Status::kInvalidChunk);
    EXPECT_EQ(assembler.config_id(), 0u);
    // Remaining chunks of the in-progress transfer still complete it.
    ExpectAssembles(assembler, chunks, valid, /*start=*/1);
    EXPECT_EQ(assembler.config_id(), valid_id);
    assembler.Reset();
    EXPECT_EQ(assembler.config_id(), 0u);
  }
}

// Validate() rejects non-finite EncoderConfig fields regardless of encoder
// kind (offset_rot on kQuadrature, counts_per_rev on kDutyCycle) so invalid
// values never pass ConfigurationId() and fail later on wire decode.
// REQ-CONTRACT-17
TEST(Config, ValidateRejectsNonFiniteEncoderConfigFields) {
  const double non_finite[] = {
      std::numeric_limits<double>::quiet_NaN(),
      std::numeric_limits<double>::infinity(),
      -std::numeric_limits<double>::infinity(),
  };
  for (const double bad : non_finite) {
    {
      Config c = SwerveConfig(true);
      c.encoders.push_back(
          {40, "quad_enc", EncoderKind::kQuadrature, 0, 1, 2048, bad});
      EXPECT_THROW(Validate(c), std::invalid_argument);
      EXPECT_FALSE(IsValid(c));
      EXPECT_EQ(TryConfigurationId(c), 0u);
    }
    {
      Config c = SwerveConfig(true);
      c.encoders.push_back(
          {41, "duty_enc", EncoderKind::kDutyCycle, 2, -1, bad, 0.25});
      EXPECT_THROW(Validate(c), std::invalid_argument);
      EXPECT_FALSE(IsValid(c));
      EXPECT_EQ(TryConfigurationId(c), 0u);
    }
  }
}

}  // namespace
}  // namespace talos::hardware
