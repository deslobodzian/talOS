#include <gtest/gtest.h>

#include <stdexcept>
#include <string>
#include <string_view>

#include "talOS/configuration/config_parser.h"

namespace talos::config {
namespace {

constexpr std::string_view kBaseToml = R"(
[subsystems.test.motors.roller]
can_id = 1
)";

RobotConfig Parse(std::string_view extra) {
  return ParseRobotConfigString(std::string{kBaseToml} + "\n" +
                                std::string{extra});
}

void ExpectRejected(std::string_view extra, std::string_view expected_substr) {
  SCOPED_TRACE(extra);
  try {
    (void)Parse(extra);
    ADD_FAILURE() << "expected rejection for:\n" << extra;
  } catch (const std::invalid_argument& error) {
    const std::string what = error.what();
    EXPECT_NE(what.find(expected_substr), std::string::npos)
        << "error: " << what;
  }
}

// REQ-CONTRACT-17, REQ-CONTRACT-18: analog trigger thresholds accept finite
// non-zero values in [-1.0, 1.0] for while_held, on_toggle, and on_press.
TEST(TeleopConfigTest, AcceptsThresholdedAxisBindings) {
  const RobotConfig cfg = Parse(R"(
[[subsystems.test.teleop.bindings]]
port = 1
axis = 2
threshold = 0.25
while_held = { velocity_rps = 50.0 }

[[subsystems.test.teleop.bindings]]
axis = 3
threshold = -0.5
on_toggle = { velocity_rps = -20.0 }
radio_group = "preset"

[[subsystems.test.teleop.bindings]]
axis = 0
threshold = 1.0
on_press = { velocity_rps = 10.0 }
modifier_button = 5

[[subsystems.test.teleop.bindings]]
axis = 1
threshold = -1
while_held = { velocity_rps = 5.0 }
)");
  const auto it = cfg.teleop.find("test");
  ASSERT_NE(it, cfg.teleop.end());
  ASSERT_EQ(it->second.size(), 4u);

  const auto& b0 = it->second[0];
  EXPECT_EQ(b0.port, 1);
  ASSERT_TRUE(b0.axis.has_value());
  EXPECT_EQ(*b0.axis, 2);
  ASSERT_TRUE(b0.threshold.has_value());
  EXPECT_DOUBLE_EQ(*b0.threshold, 0.25);
  EXPECT_FALSE(b0.while_held.empty());
  EXPECT_EQ(b0.modifier_button, 0);
  EXPECT_TRUE(b0.radio_group.empty());

  const auto& b1 = it->second[1];
  ASSERT_TRUE(b1.axis.has_value());
  EXPECT_EQ(*b1.axis, 3);
  ASSERT_TRUE(b1.threshold.has_value());
  EXPECT_DOUBLE_EQ(*b1.threshold, -0.5);
  EXPECT_FALSE(b1.on_toggle.empty());
  EXPECT_EQ(b1.radio_group, "preset");

  const auto& b2 = it->second[2];
  ASSERT_TRUE(b2.threshold.has_value());
  EXPECT_DOUBLE_EQ(*b2.threshold, 1.0);
  EXPECT_FALSE(b2.on_press.empty());
  EXPECT_EQ(b2.modifier_button, 5);

  const auto& b3 = it->second[3];
  ASSERT_TRUE(b3.threshold.has_value());
  EXPECT_DOUBLE_EQ(*b3.threshold, -1.0);
}

// REQ-CONTRACT-17, REQ-CONTRACT-18: invalid threshold values, threshold on
// non-axis bindings, and mixing threshold with proportional axis keys fail
// closed at config load.
TEST(TeleopConfigTest, RejectsInvalidThresholdBindings) {
  ExpectRejected(R"(
[[subsystems.test.teleop.bindings]]
button = 1
threshold = 0.5
while_held = { velocity_rps = 10.0 }
)",
                 "threshold requires 'axis'");

  ExpectRejected(R"(
[[subsystems.test.teleop.bindings]]
pov = 90
threshold = 0.5
while_held = { velocity_rps = 10.0 }
)",
                 "threshold requires 'axis'");

  for (const std::string_view bad :
       {"0.0", "0", "1.01", "-1.01", "nan", "inf", "-inf"}) {
    ExpectRejected(
        "[[subsystems.test.teleop.bindings]]\naxis = 2\nthreshold = " +
            std::string{bad} + "\nwhile_held = { velocity_rps = 1.0 }\n",
        "threshold");
  }

  ExpectRejected(R"(
[[subsystems.test.teleop.bindings]]
axis = 2
threshold = "0.5"
while_held = { velocity_rps = 1.0 }
)",
                 "threshold must be a number");

  for (const std::string_view prop_key :
       {"field = \"velocity_rps\"", "scale = 2.0", "deadband_frac = 0.1"}) {
    ExpectRejected(
        "[[subsystems.test.teleop.bindings]]\naxis = 2\nthreshold = 0.25\n" +
            std::string{prop_key} + "\nwhile_held = { velocity_rps = 1.0 }\n",
        "proportional axis keys");
  }
}

// REQ-CONTRACT-18: radio_group is only allowed on on_toggle bindings and must
// be a valid lowercase segment identifier.
TEST(TeleopConfigTest, ValidatesRadioGroup) {
  const RobotConfig cfg = Parse(R"(
[[subsystems.test.teleop.bindings]]
button = 1
on_toggle = { velocity_rps = 10.0 }
radio_group = "level_preset"

[[subsystems.test.teleop.bindings]]
pov = 180
on_toggle = { velocity_rps = 20.0 }
radio_group = "level_preset"
)");
  ASSERT_EQ(cfg.teleop.at("test").size(), 2u);
  EXPECT_EQ(cfg.teleop.at("test")[0].radio_group, "level_preset");
  EXPECT_EQ(cfg.teleop.at("test")[1].radio_group, "level_preset");

  ExpectRejected(R"(
[[subsystems.test.teleop.bindings]]
button = 1
while_held = { velocity_rps = 10.0 }
radio_group = "preset"
)",
                 "radio_group requires 'on_toggle'");

  ExpectRejected(R"(
[[subsystems.test.teleop.bindings]]
button = 1
on_press = { velocity_rps = 10.0 }
radio_group = "preset"
)",
                 "radio_group requires 'on_toggle'");

  ExpectRejected(R"(
[[subsystems.test.teleop.bindings]]
axis = 0
field = "velocity_rps"
scale = 1.0
radio_group = "preset"
)",
                 "digital action keys");

  for (const std::string_view bad :
       {"\"\"", "\"Preset\"", "\"bad name\"", "\"a/b\"", "\"a__b\"", "123"}) {
    ExpectRejected(
        "[[subsystems.test.teleop.bindings]]\nbutton = 1\n"
        "on_toggle = { velocity_rps = 1.0 }\nradio_group = " +
            std::string{bad} + "\n",
        "radio_group");
  }
}

// REQ-CONTRACT-18: modifier_button is validated in [1, kMaxButtons] and
// refused on proportional axis bindings.
TEST(TeleopConfigTest, ValidatesModifierButton) {
  const RobotConfig cfg = Parse(R"(
[[subsystems.test.teleop.bindings]]
button = 1
modifier_button = 5
while_held = { velocity_rps = 10.0 }

[[subsystems.test.teleop.bindings]]
pov = 0
modifier_button = 32
on_press = { velocity_rps = 5.0 }
)");
  ASSERT_EQ(cfg.teleop.at("test").size(), 2u);
  EXPECT_EQ(cfg.teleop.at("test")[0].modifier_button, 5);
  EXPECT_EQ(cfg.teleop.at("test")[1].modifier_button, 32);

  for (const std::string_view bad : {"0", "-1", "33", "1.5", "\"5\""}) {
    ExpectRejected(
        "[[subsystems.test.teleop.bindings]]\nbutton = 1\nmodifier_button = " +
            std::string{bad} + "\nwhile_held = { velocity_rps = 1.0 }\n",
        "modifier_button");
  }

  ExpectRejected(R"(
[[subsystems.test.teleop.bindings]]
axis = 0
field = "velocity_rps"
scale = 1.0
modifier_button = 5
)",
                 "digital action keys");
}

// REQ-CONTRACT-18: on_press requires a non-empty scalar assignment table and
// cannot combine with while_held, on_toggle, or proportional axes.
TEST(TeleopConfigTest, ValidatesOnPressAction) {
  const RobotConfig cfg = Parse(R"(
[[subsystems.test.teleop.bindings]]
button = 2
on_press = { velocity_rps = 15.0 }
)");
  ASSERT_EQ(cfg.teleop.at("test").size(), 1u);
  EXPECT_FALSE(cfg.teleop.at("test")[0].on_press.empty());
  EXPECT_TRUE(cfg.teleop.at("test")[0].while_held.empty());
  EXPECT_TRUE(cfg.teleop.at("test")[0].on_toggle.empty());

  ExpectRejected(R"(
[[subsystems.test.teleop.bindings]]
button = 2
on_press = {}
)",
                 "non-empty table");

  ExpectRejected(R"(
[[subsystems.test.teleop.bindings]]
button = 2
on_press = { velocity_rps = 1.0 }
while_held = { velocity_rps = 2.0 }
)",
                 "exactly one of while_held/on_toggle/on_press");

  ExpectRejected(R"(
[[subsystems.test.teleop.bindings]]
axis = 0
field = "velocity_rps"
scale = 1.0
on_press = { velocity_rps = 1.0 }
)",
                 "digital action keys");
}

}  // namespace
}  // namespace talos::config
