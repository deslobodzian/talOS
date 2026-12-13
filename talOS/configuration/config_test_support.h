#pragma once

#include <gtest/gtest.h>

#include <filesystem>
#include <initializer_list>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "talOS/configuration/config_parser.h"
#include "talOS/hardware/config_wire.h"
#include "talOS/process/test_support.h"

namespace talos::config {

using talos::testing::ScopedTempDir;
using talos::testing::ThrowsContaining;

// One valid motor, so a fixture only spells out what it is testing.
inline constexpr std::string_view kMotor = R"(
[subsystems.test.motors.m1]
can_id = 1
)";

// TOML spellings of the doubles next to a bound: the smallest normal doubles,
// since a subnormal's parse is the host C++ library's (libc++'s stream refuses
// one, libstdc++'s accepts it) and config load promises nothing of it.
inline constexpr std::string_view kSmallestPositive = "2.2250738585072014e-308";
inline constexpr std::string_view kSmallestNegative =
    "-2.2250738585072014e-308";
inline constexpr std::string_view kLift =
    "[subsystems.test.motors.lift]\ncan_id = 1\n";

inline RobotConfig Parse(std::string_view body) {
  return ParseRobotConfigString(std::string(kMotor) + std::string(body));
}

inline void ExpectRejected(std::string_view body) {
  EXPECT_THROW(Parse(body), std::invalid_argument) << body;
}

template <typename Fn>
inline void ExpectInvalidNaming(Fn&& fn,
                                std::initializer_list<std::string_view> parts) {
  EXPECT_TRUE(
      ThrowsContaining<std::invalid_argument>(std::forward<Fn>(fn), parts));
}

template <typename Fn, typename Range>
inline void ExpectInvalidNamingRange(Fn&& fn, const Range& parts) {
  try {
    std::forward<Fn>(fn)();
    ADD_FAILURE() << "expected std::invalid_argument";
  } catch (const std::invalid_argument& error) {
    const std::string_view what{error.what()};
    for (const auto& part : parts) {
      EXPECT_NE(what.find(part), std::string_view::npos)
          << part << ": " << what;
    }
  }
}

inline void ExpectRejectedNaming(
    std::string_view body, std::initializer_list<std::string_view> parts) {
  SCOPED_TRACE(body);
  ExpectInvalidNaming([&] { static_cast<void>(Parse(body)); }, parts);
}

inline void ExpectRejectedNaming(std::string_view body, std::string_view key) {
  ExpectRejectedNaming(body, {key});
}

inline void ExpectKeyBadValues(
    std::string_view prefix, std::string_view key,
    std::initializer_list<std::string_view> bad_values) {
  for (const std::string_view value : bad_values) {
    const std::string body = std::string{prefix} + std::string{key} + " = " +
                             std::string{value} + "\n";
    SCOPED_TRACE(body);
    ExpectRejected(body);
  }
}

inline void ExpectOffWire(const RobotConfig& with_setting,
                          const RobotConfig& plain) {
  EXPECT_EQ(hardware::ConfigurationId(with_setting.hardware),
            hardware::ConfigurationId(plain.hardware));
}

// One key of a minimal valid config at its last accepted value, and just past
// it. `config` holds '@' where the value goes; a refusal names each of
// `named`. A row with no `accepted` value checks the refusal only.
struct Bound {
  std::string rule;
  std::string config;
  std::string accepted;
  std::string refused;
  std::vector<std::string> named;
};

inline void ExpectBound(const Bound& row) {
  SCOPED_TRACE("row " + row.rule);
  const auto with = [&](std::string_view value) {
    std::string text = row.config;
    text.replace(text.find('@'), 1, value);
    return text;
  };
  if (!row.accepted.empty()) {
    EXPECT_NO_THROW(ParseRobotConfigString(with(row.accepted)))
        << with(row.accepted);
  }
  ExpectInvalidNamingRange(
      [&] { static_cast<void>(ParseRobotConfigString(with(row.refused))); },
      row.named);
}

// A row for one key of motor `lift`, set after `base`.
inline Bound MotorBound(std::string rule, std::string_view key,
                        std::string_view accepted, std::string_view refused,
                        std::string_view base = "") {
  return {std::move(rule),
          std::string{kLift} + std::string{base} + std::string{key} + " = @\n",
          std::string{accepted},
          std::string{refused},
          {"lift", std::string{key}}};
}

class ManifestTest : public ::testing::Test {
 protected:
  struct OverlayRefusal {
    std::string robot;  // robot.toml before its subsystem
    const char* base;   // base.toml, which robot.toml includes when set
    std::vector<const char*> parts;
  };

  void SetUp() override {
    dir_ = tmp_.path();
    std::filesystem::create_directories(dir_ / "subsystems");
  }

  void Write(const std::string& rel, std::string_view content) {
    tmp_.write(rel, content);
  }

  std::string Robot() const { return (dir_ / "robot.toml").string(); }

  RobotConfig ParseFile(std::string_view rel = "robot.toml") const {
    return ParseRobotConfig((dir_ / rel).string());
  }

  void ExpectRobotRefused(std::initializer_list<std::string_view> parts,
                          std::string_view rel = "robot.toml") const {
    ExpectInvalidNaming([&] { static_cast<void>(ParseFile(rel)); }, parts);
  }

  void ExpectOverlayRefusals(const std::vector<OverlayRefusal>& cases) {
    for (const auto& c : cases) {
      SCOPED_TRACE(c.robot);
      Write("robot.toml", c.robot + std::string(kMotor));
      if (c.base != nullptr) Write("base.toml", c.base);
      ExpectInvalidNamingRange([&] { static_cast<void>(ParseFile()); },
                               c.parts);
    }
  }

  ScopedTempDir tmp_;
  std::filesystem::path dir_;
};

}  // namespace talos::config
