#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <initializer_list>
#include <limits>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>

#include "talOS/hardware/config.h"
#include "talOS/hardware/config_wire.h"

namespace talos::hardware {
namespace {

// A configuration that arrives in a datagram is decoded and then validated
// (ConfigAssembler, Gateway::Reconfigure), not parsed: the decoder refuses a
// non-finite status_hz and otherwise reads it unchecked, so Validate's own
// (0, 1000] check, which config load's parser shadows, is what refuses a
// finite rate past it. Each such rate decodes, and IsValid and Validate
// refuse it naming the key; the edge, 1000, is accepted.
// REQ-CONTRACT-17
TEST(ConfigValidate, DecodedStatusRateOutsideItsRangeIsRefused) {
  Config edge;
  edge.status_hz = 1000;
  Config decoded;
  ASSERT_TRUE(DeserializeConfig(SerializeConfig(edge), decoded));
  EXPECT_TRUE(IsValid(decoded));
  EXPECT_NO_THROW(Validate(decoded));
  for (const double status_hz :
       {std::nextafter(1000.0, 2000.0), 1e9, 0.0, -0.0, -200.0}) {
    SCOPED_TRACE(status_hz);
    Config config;
    config.status_hz = status_hz;
    ASSERT_TRUE(DeserializeConfig(SerializeConfig(config), decoded));
    EXPECT_FALSE(IsValid(decoded));
    EXPECT_EQ(TryConfigurationId(decoded), 0u);
    try {
      Validate(decoded);
      ADD_FAILURE() << "status_hz " << status_hz << " validated";
    } catch (const std::invalid_argument& error) {
      const std::string what = error.what();
      EXPECT_NE(what.find("status_hz"), std::string::npos) << what;
    }
  }
  for (const double status_hz : {std::numeric_limits<double>::quiet_NaN(),
                                 std::numeric_limits<double>::infinity()}) {
    Config config;
    config.status_hz = status_hz;
    EXPECT_FALSE(DeserializeConfig(SerializeConfig(config), decoded))
        << status_hz;
  }
}

// The RoboRIO's HAL (WPILib 2026 athena) allocates PWM and DIO channels from
// one table: an MXP PWM channel takes a DIO pin, a second claim of a pin
// throws, and its whole configure fails. A digital channel past 30 throws
// too. Every gateway refuses (IsValid) what the HAL cannot open, and Validate
// names both devices and the pin; each kind that claims a DIO pin (digital
// input and output, either quadrature channel, a duty-cycle encoder) meets a
// PWM output at each of PWM 0..19 and DIO 0..31. The pairs are the HAL's
// remapMXPPWMChannel, written out rather than computed.
// REQ-CONTRACT-17
TEST(ConfigValidate, MxpPwmChannelsShareTheirDioPin) {
  // {PWM channel, the DIO pin it shares}.
  constexpr std::array<std::pair<int, int>, 10> kSharedPins = {{
      {10, 10},
      {11, 11},
      {12, 12},
      {13, 13},
      {14, 18},
      {15, 19},
      {16, 20},
      {17, 21},
      {18, 22},
      {19, 23},
  }};
  const auto shared = [&](int pwm, int dio) {
    return std::find(kSharedPins.begin(), kSharedPins.end(),
                     std::pair{pwm, dio}) != kSharedPins.end();
  };
  struct Claimant {
    std::string_view device;  // as a refusal names it
    void (*add)(Config&, int dio);
  };
  const Claimant kClaimants[] = {
      {"digital input 'home'",
       [](Config& c, int dio) {
         c.digital_inputs.push_back({.id = 2, .name = "home", .dio = dio});
       }},
      {"digital output 'light'",
       [](Config& c, int dio) {
         c.digital_outputs.push_back({.id = 2, .name = "light", .dio = dio});
       }},
      // The other channel on a header pin (0, else 1), which no PWM shares.
      {"encoder 'quad'",
       [](Config& c, int dio) {
         c.encoders.push_back({.id = 2,
                               .name = "quad",
                               .kind = EncoderKind::kQuadrature,
                               .dio_a = dio,
                               .dio_b = dio == 0 ? 1 : 0});
       }},
      {"encoder 'quad'",
       [](Config& c, int dio) {
         c.encoders.push_back({.id = 2,
                               .name = "quad",
                               .kind = EncoderKind::kQuadrature,
                               .dio_a = dio == 0 ? 1 : 0,
                               .dio_b = dio});
       }},
      {"encoder 'abs'",
       [](Config& c, int dio) {
         c.encoders.push_back({.id = 2,
                               .name = "abs",
                               .kind = EncoderKind::kDutyCycle,
                               .dio_a = dio});
       }},
  };
  int refused_pairs = 0;
  for (const auto& claimant : kClaimants) {
    for (int pwm = 0; pwm <= 19; ++pwm) {
      for (int dio = 0; dio <= 31; ++dio) {
        Config config;
        claimant.add(config, dio);
        config.pwm_outputs.push_back(
            {.id = 1, .name = "servo", .channel = pwm});
        const bool pin_shared = shared(pwm, dio);
        const bool valid = dio <= 30 && !pin_shared;
        SCOPED_TRACE(std::string{claimant.device} + " at DIO " +
                     std::to_string(dio) + ", PWM output at " +
                     std::to_string(pwm));
        EXPECT_EQ(IsValid(config), valid);
        if (valid || !pin_shared) continue;
        ++refused_pairs;
        try {
          Validate(config);
          ADD_FAILURE() << "validated";
        } catch (const std::invalid_argument& error) {
          const std::string what = error.what();
          for (const std::string& named :
               {std::string{claimant.device}, std::string{"PWM output 'servo'"},
                "DIO " + std::to_string(dio)}) {
            EXPECT_NE(what.find(named), std::string::npos)
                << named << ": " << what;
          }
        }
      }
    }
  }
  EXPECT_EQ(refused_pairs, 5 * 10);

  // Two claims of one pin of a kind, an analog input's included, are
  // refused naming both devices too.
  Config two_dio;
  two_dio.digital_inputs.push_back({.id = 1, .name = "home", .dio = 18});
  two_dio.digital_outputs.push_back({.id = 2, .name = "light", .dio = 18});
  Config two_pwm;
  two_pwm.pwm_outputs.push_back({.id = 1, .name = "left", .channel = 14});
  two_pwm.pwm_outputs.push_back({.id = 2, .name = "right", .channel = 14});
  Config two_analog;
  two_analog.analog_inputs.push_back(
      {.id = 1, .name = "pressure", .channel = 7});
  two_analog.analog_inputs.push_back({.id = 2, .name = "range", .channel = 7});
  for (const auto& [config, named] :
       {std::pair{
            two_dio,
            std::array<std::string_view, 3>{
                "digital input 'home'", "digital output 'light'", "DIO 18"}},
        std::pair{two_pwm,
                  std::array<std::string_view, 3>{
                      "PWM output 'left'", "PWM output 'right'", "PWM 14"}},
        std::pair{two_analog, std::array<std::string_view, 3>{
                                  "analog input 'pressure'",
                                  "analog input 'range'", "AI 7"}}}) {
    EXPECT_FALSE(IsValid(config));
    try {
      Validate(config);
      ADD_FAILURE() << named[2] << " claimed twice validated";
    } catch (const std::invalid_argument& error) {
      const std::string what = error.what();
      for (const auto name : named) {
        EXPECT_NE(what.find(name), std::string::npos) << name << ": " << what;
      }
    }
  }
}

// Phoenix opens the bus "*" as any CANivore, so beside a CANivore's own
// name it may be the same bus spelled twice: a duplicate CAN id across the
// two would pass, and its load and health would split over two /hw/status
// slots. Config load refuses "*" beside another CANivore, naming
// both spellings and a device on each; "*" alone, or beside a SystemCore
// port, loads.
// REQ-CONTRACT-17
TEST(ConfigValidate, WildcardCanBusBesideANamedOneIsRefused) {
  const auto on_buses = [](std::initializer_list<std::string_view> buses) {
    Config c;
    uint16_t id = 1;
    for (const std::string_view bus : buses) {
      MotorConfig m;
      m.id = id;
      m.name = "motor" + std::to_string(id);
      m.can_id = id;
      m.bus = bus;
      c.motors.push_back(m);
      ++id;
    }
    return c;
  };
  for (const auto& config : {on_buses({"*"}), on_buses({"*", "can_s2"}),
                             on_buses({"can_s2", "*", "*"})}) {
    EXPECT_TRUE(IsValid(config));
    EXPECT_NO_THROW(Validate(config));
  }
  for (const auto& config : {on_buses({"*", "can_s2", "Shooter"}),
                             on_buses({"Shooter", "can_s2", "*"})}) {
    EXPECT_FALSE(IsValid(config));
    try {
      Validate(config);
      ADD_FAILURE() << "\"*\" beside \"Shooter\" validated";
    } catch (const std::invalid_argument& error) {
      const std::string what = error.what();
      for (const std::string_view named :
           {"\"*\"", "\"Shooter\"", "motor1", "motor3"}) {
        EXPECT_NE(what.find(named), std::string::npos) << named << ": " << what;
      }
    }
  }
}

// Two independent motor groups cannot share a remote CANcoder: only a master
// and its followers drive one physical shaft. A master and its follower(s)
// sharing a CANcoder remain accepted in any manifest order, while two
// independent masters (or motors belonging to different master groups) are
// refused by IsValid and Validate, naming the CANcoder and both motors.
// REQ-CONTRACT-17
TEST(ConfigValidate, RemoteCancoderCannotBeSharedByIndependentMotors) {
  const auto make_cancoder = [] {
    SensorConfig s;
    s.id = 10;
    s.name = "arm_cc";
    s.kind = SensorKind::kCANcoder;
    s.can_id = 10;
    s.bus = "can_s2";
    return s;
  };
  const auto make_motor = [](uint16_t id, std::string_view name, int can_id,
                             uint16_t master_id, uint16_t sensor_id) {
    MotorConfig m;
    m.id = id;
    m.name = name;
    m.can_id = can_id;
    m.bus = "can_s2";
    m.master_id = master_id;
    if (sensor_id != 0) {
      m.feedback = Feedback::kRemoteCANcoder;
      m.feedback_sensor_id = sensor_id;
    }
    return m;
  };

  // Accepted: master + follower on same CANcoder (master first and follower
  // first), and two followers of one master on the same CANcoder.
  {
    Config master_first;
    master_first.sensors.push_back(make_cancoder());
    master_first.motors.push_back(make_motor(1, "left", 1, 0, 10));
    master_first.motors.push_back(make_motor(2, "right", 2, 1, 10));
    EXPECT_TRUE(IsValid(master_first));
    EXPECT_NO_THROW(Validate(master_first));

    Config follower_first;
    follower_first.sensors.push_back(make_cancoder());
    follower_first.motors.push_back(make_motor(2, "right", 2, 1, 10));
    follower_first.motors.push_back(make_motor(1, "left", 1, 0, 10));
    EXPECT_TRUE(IsValid(follower_first));
    EXPECT_NO_THROW(Validate(follower_first));

    Config two_followers_same_master;
    two_followers_same_master.sensors.push_back(make_cancoder());
    two_followers_same_master.motors.push_back(
        make_motor(1, "master", 1, 0, 0));
    two_followers_same_master.motors.push_back(
        make_motor(2, "follow_a", 2, 1, 10));
    two_followers_same_master.motors.push_back(
        make_motor(3, "follow_b", 3, 1, 10));
    EXPECT_TRUE(IsValid(two_followers_same_master));
    EXPECT_NO_THROW(Validate(two_followers_same_master));
  }

  const auto expect_refused = [](const Config& config,
                                 std::string_view first_motor,
                                 std::string_view second_motor) {
    EXPECT_FALSE(IsValid(config));
    EXPECT_EQ(TryConfigurationId(config), 0u);
    try {
      Validate(config);
      ADD_FAILURE() << "independent motors sharing CANcoder validated";
    } catch (const std::invalid_argument& error) {
      const std::string what = error.what();
      for (const std::string_view named :
           {std::string_view{"arm_cc"}, first_motor, second_motor}) {
        EXPECT_NE(what.find(named), std::string::npos) << named << ": " << what;
      }
    }
  };

  // Refused: two independent master motors reading the same CANcoder.
  {
    Config two_masters;
    two_masters.sensors.push_back(make_cancoder());
    two_masters.motors.push_back(make_motor(1, "arm_a", 1, 0, 10));
    two_masters.motors.push_back(make_motor(2, "arm_b", 2, 0, 10));
    expect_refused(two_masters, "arm_a", "arm_b");
    Config decoded;
    ASSERT_TRUE(DeserializeConfig(SerializeConfig(two_masters), decoded));
    expect_refused(decoded, "arm_a", "arm_b");
  }

  // Refused: master A and a follower of independent master B sharing a
  // CANcoder.
  {
    Config master_and_other_follower;
    master_and_other_follower.sensors.push_back(make_cancoder());
    master_and_other_follower.motors.push_back(
        make_motor(1, "arm_a", 1, 0, 10));
    master_and_other_follower.motors.push_back(make_motor(2, "arm_b", 2, 0, 0));
    master_and_other_follower.motors.push_back(
        make_motor(3, "arm_b_follow", 3, 2, 10));
    expect_refused(master_and_other_follower, "arm_a", "arm_b_follow");
  }

  // Refused: two followers of different independent masters sharing a
  // CANcoder.
  {
    Config followers_of_different_masters;
    followers_of_different_masters.sensors.push_back(make_cancoder());
    followers_of_different_masters.motors.push_back(
        make_motor(1, "arm_a", 1, 0, 0));
    followers_of_different_masters.motors.push_back(
        make_motor(2, "arm_a_follow", 2, 1, 10));
    followers_of_different_masters.motors.push_back(
        make_motor(3, "arm_b", 3, 0, 0));
    followers_of_different_masters.motors.push_back(
        make_motor(4, "arm_b_follow", 4, 3, 10));
    expect_refused(followers_of_different_masters, "arm_a_follow",
                   "arm_b_follow");
  }
}

// Phoenix 6 accepts negative static (kS) and gravity (kG) feedforward gains
// (e.g., an over-sprung arm), while proportional/integral/derivative and
// velocity/acceleration gains remain non-negative, and every gain must be
// finite. Validate names the motor, slot and key on every refusal.
// REQ-CONTRACT-17
TEST(ConfigValidate, SlotGainsAllowFiniteNegativeSAndGOnly) {
  const auto with_gain = [](std::size_t slot, char key, double value) {
    Config c;
    MotorConfig m;
    m.id = 1;
    m.name = "arm";
    m.can_id = 1;
    auto& g = m.slots[slot];
    switch (key) {
      case 'p':
        g.p = value;
        break;
      case 'i':
        g.i = value;
        break;
      case 'd':
        g.d = value;
        break;
      case 's':
        g.s = value;
        break;
      case 'v':
        g.v = value;
        break;
      case 'a':
        g.a = value;
        break;
      case 'g':
        g.g = value;
        break;
      default:
        ADD_FAILURE() << "unexpected gain key: " << key;
        break;
    }
    c.motors.push_back(m);
    return c;
  };
  const auto expect_refused = [](const Config& c, std::size_t slot, char key) {
    EXPECT_FALSE(IsValid(c));
    EXPECT_EQ(TryConfigurationId(c), 0u);
    try {
      Validate(c);
      ADD_FAILURE() << "slot" << slot << "." << key << " validated";
    } catch (const std::invalid_argument& error) {
      const std::string what = error.what();
      const std::string field = "slot" + std::to_string(slot) + "." + key;
      EXPECT_NE(what.find("arm"), std::string::npos) << what;
      EXPECT_NE(what.find(field), std::string::npos) << what;
    }
  };

  // Finite negative s and g are accepted across all slots and round-trip on
  // the wire.
  for (std::size_t slot = 0; slot < 3; ++slot) {
    for (const char key : {'s', 'g'}) {
      for (const double value :
           {-0.0, -std::numeric_limits<double>::min(), -0.25, -12.0}) {
        SCOPED_TRACE("slot" + std::to_string(slot) + "." + key + "=" +
                     std::to_string(value));
        const Config c = with_gain(slot, key, value);
        EXPECT_TRUE(IsValid(c));
        EXPECT_NO_THROW(Validate(c));
        Config decoded;
        ASSERT_TRUE(DeserializeConfig(SerializeConfig(c), decoded));
        EXPECT_TRUE(IsValid(decoded));
      }
      for (const double bad : {std::numeric_limits<double>::quiet_NaN(),
                               std::numeric_limits<double>::infinity(),
                               -std::numeric_limits<double>::infinity()}) {
        SCOPED_TRACE("slot" + std::to_string(slot) + "." + key);
        expect_refused(with_gain(slot, key, bad), slot, key);
      }
    }
  }

  // p, i, d, v, a accept 0 (including -0.0) and positive finite values, and
  // refuse any negative or non-finite value.
  for (const char key : {'p', 'i', 'd', 'v', 'a'}) {
    for (const double ok : {0.0, -0.0, 0.5}) {
      const Config c = with_gain(1, key, ok);
      EXPECT_TRUE(IsValid(c));
      EXPECT_NO_THROW(Validate(c));
    }
    for (const double bad : {-std::numeric_limits<double>::min(), -0.5,
                             std::numeric_limits<double>::quiet_NaN(),
                             std::numeric_limits<double>::infinity(),
                             -std::numeric_limits<double>::infinity()}) {
      SCOPED_TRACE(std::string("slot2.") + key);
      expect_refused(with_gain(2, key, bad), 2, key);
    }
  }
}

// FRC 29-bit CAN arbitration IDs namespace the 6-bit device ID per device type
// (HAL_CANDeviceType): a TalonFX, CANcoder, Pigeon2, CANrange, and CANdle may
// all share can_id = 0 on the same bus, while two devices of the same CAN
// class (including TalonFX + TalonFXS) still collide and are refused.
// REQ-CONTRACT-17
TEST(ConfigValidate, CanIdsAreNamespacedPerDeviceTypeOnABus) {
  Config c;
  MotorConfig fx;
  fx.id = 1;
  fx.name = "fl_drive";
  fx.controller = ControllerKind::kTalonFX;
  fx.bus = "DriveTrain";
  fx.can_id = 0;
  c.motors.push_back(fx);

  SensorConfig enc;
  enc.id = 2;
  enc.name = "br_encoder";
  enc.kind = SensorKind::kCANcoder;
  enc.bus = "DriveTrain";
  enc.can_id = 0;
  c.sensors.push_back(enc);

  SensorConfig gyro;
  gyro.id = 3;
  gyro.name = "imu";
  gyro.kind = SensorKind::kPigeon2;
  gyro.bus = "DriveTrain";
  gyro.can_id = 0;
  c.sensors.push_back(gyro);

  SensorConfig range;
  range.id = 4;
  range.name = "front_range";
  range.kind = SensorKind::kCANrange;
  range.bus = "DriveTrain";
  range.can_id = 0;
  c.sensors.push_back(range);

  LedConfig led;
  led.id = 5;
  led.name = "status_led";
  led.bus = "DriveTrain";
  led.can_id = 0;
  c.leds.push_back(led);

  EXPECT_TRUE(IsValid(c));
  EXPECT_NO_THROW(Validate(c));

  // Two motor controllers (TalonFX + TalonFXS) on the same bus still collide.
  Config motor_collision = c;
  MotorConfig fxs;
  fxs.id = 6;
  fxs.name = "roller";
  fxs.controller = ControllerKind::kTalonFXS;
  fxs.motor_arrangement = MotorArrangement::kMinionJst;
  fxs.bus = "DriveTrain";
  fxs.can_id = 0;
  motor_collision.motors.push_back(fxs);
  EXPECT_FALSE(IsValid(motor_collision));
  EXPECT_THROW(Validate(motor_collision), std::invalid_argument);

  // Two CANcoders on the same bus still collide.
  Config enc_collision = c;
  SensorConfig enc2 = enc;
  enc2.id = 7;
  enc2.name = "fl_encoder";
  enc_collision.sensors.push_back(enc2);
  EXPECT_FALSE(IsValid(enc_collision));
  EXPECT_THROW(Validate(enc_collision), std::invalid_argument);
}

// Two devices of one kind on one ID are refused naming both, the ID and the
// bus, and a RoboRIO-era bus name is refused naming its replacement.
// REQ-CONTRACT-17
TEST(ConfigValidate, CanConflictsNameBothDevicesAndTheBus) {
  const auto motor = [](uint16_t id, std::string_view name, int can_id,
                        std::string_view bus) {
    MotorConfig m;
    m.id = id;
    m.name = name;
    m.can_id = can_id;
    m.bus = bus;
    return m;
  };
  const auto expect_refused =
      [](const Config& config, std::initializer_list<std::string_view> named) {
        EXPECT_FALSE(IsValid(config));
        try {
          Validate(config);
          ADD_FAILURE() << "validated";
        } catch (const std::invalid_argument& error) {
          const std::string what = error.what();
          for (const std::string_view part : named) {
            EXPECT_NE(what.find(part), std::string::npos)
                << part << ": " << what;
          }
        }
      };
  Config same;
  same.motors.push_back(motor(1, "elevator", 9, "can_s2"));
  same.motors.push_back(motor(2, "intake", 9, "can_s2"));
  expect_refused(
      same, {"motor 'intake'", "motor 'elevator'", "can_id = 9", "\"can_s2\""});
  // A motor that names no bus is on can_s2, so it collides there too.
  Config defaulted;
  defaulted.motors.push_back(motor(1, "elevator", 9, "can_s2"));
  MotorConfig unnamed_bus;
  unnamed_bus.id = 2;
  unnamed_bus.name = "intake";
  unnamed_bus.can_id = 9;
  defaulted.motors.push_back(unnamed_bus);
  expect_refused(defaulted, {"motor 'intake'", "motor 'elevator'"});

  Config other_bus;
  other_bus.motors.push_back(motor(1, "elevator", 9, "can_s2"));
  other_bus.motors.push_back(motor(2, "intake", 9, "can_s1"));
  EXPECT_TRUE(IsValid(other_bus));

  for (const std::string_view old_name : {"rio", "RIO"}) {
    Config removed;
    removed.motors.push_back(motor(1, "elevator", 9, old_name));
    expect_refused(removed, {"motor 'elevator'", old_name, "\"can_s2\""});
  }
}

}  // namespace
}  // namespace talos::hardware
