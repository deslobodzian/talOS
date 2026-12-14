#pragma once

// Shared fixture and configuration constants for C ABI tests in talOS/node_api.

#include <gtest/gtest.h>

#include <cstdint>

#include "talOS/node_api/node_api.h"

namespace talos::node_api::testing {

inline constexpr int64_t kMs = 1'000'000;

inline constexpr const char* kRobotToml = R"(
[robot]
period_us = 10000
command_timeout_us = 100000

[subsystems.relay]
gain = 2.5
label = "left"
cameras = ["front", "back"]
offsets_m = [0.5, 1]
none = []
mixed = [1.0, "back"]

[subsystems.roller.motors.wheel]
can_id = 1
[subsystems.roller.digital_inputs.beam]
dio = 0
[subsystems.roller.pwm_outputs.servo]
channel = 0
[subsystems.roller.sensors.gyro]
type = "Pigeon2"
can_id = 2
[subsystems.roller.sensors.cc]
type = "CANcoder"
can_id = 3
)";

inline constexpr TalosSchema kFloatSchema{"node_api_test.Speed", 0x5eedULL,
                                          nullptr, 0};

class NodeApi : public ::testing::Test {
 protected:
  void SetUp() override {
    ASSERT_EQ(talos_abi_version(), TALOS_NODE_ABI_VERSION);
    sim_ = talos_sim_from_toml(kRobotToml);
    ASSERT_NE(sim_, nullptr) << talos_last_error();
  }
  void TearDown() override { talos_sim_destroy(sim_); }
  TalosSim* sim_ = nullptr;
};

}  // namespace talos::node_api::testing
