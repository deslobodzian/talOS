// C ABI v47 tests for talos_tunable_double_*.

#include <gtest/gtest.h>

#include <cstdint>

#include "talOS/devices/tuning.h"
#include "talOS/node/allocation_probe.h"
#include "talOS/node_api/node_api.h"
#include "tuning/topics.h"
#include "tuning/tuning_generated.h"

namespace {

using talos::testing::AllocationProbe;

constexpr int64_t kMs = 1'000'000;

constexpr const char* kRobotToml = R"(
[robot]
period_us = 10000
command_timeout_us = 100000

[subsystems.shooter]
shoot_rps = 48.0

[subsystems.shooter.motors.flywheel]
can_id = 1
)";

struct TunableReader {
  TalosNode* node = nullptr;
  int64_t shoot_idx = -1;
  int64_t idle_idx = -1;
  double last_value = 0.0;
  int32_t errors = 0;
};

int32_t BuildTunableReader(TalosNode* node, void* user) {
  auto& r = *static_cast<TunableReader*>(user);
  r.node = node;
  r.shoot_idx =
      talos_tunable_double_open(node, "shoot_rps", 0, 0.0, 0.0, 120.0);
  if (r.shoot_idx < 0) return 1;
  r.idle_idx = talos_tunable_double_open(node, "idle_rps", 1, 12.0, 0.0, 50.0);
  if (r.idle_idx < 0) return 1;
  return talos_node_set_update(
      node,
      [](void* ctx) -> int32_t {
        auto& reader = *static_cast<TunableReader*>(ctx);
        if (talos_tunable_double_get(reader.node, reader.shoot_idx,
                                     &reader.last_value) != TALOS_OK) {
          ++reader.errors;
        }
        return 0;
      },
      user);
}

// REQ-CONTRACT-13, REQ-SAFE-49, REQ-RT-06: C ABI exposes TunableDouble
// open/get/saved, validates pointers/indices, gates updates on disabled state,
// and allocates nothing in steady-state update().
TEST(TuningApiTest, OpensReadsUpdatesAndRefusesInvalidArgs) {
  ASSERT_EQ(talos_abi_version(), TALOS_NODE_ABI_VERSION);

  TalosSim* sim = talos_sim_from_toml(kRobotToml);
  ASSERT_NE(sim, nullptr) << talos_last_error();
  TunableReader reader;
  TalosNode* node = talos_sim_add(sim, "shooter", &BuildTunableReader, &reader);
  ASSERT_NE(node, nullptr) << talos_last_error();
  TalosSimHardware* hw = talos_sim_hardware_create(sim);
  ASSERT_NE(hw, nullptr) << talos_last_error();
  ASSERT_EQ(talos_sim_hardware_enable(hw, 0), TALOS_OK);
  ASSERT_EQ(talos_sim_step(sim, 30 * kMs), TALOS_OK);

  double value = 0.0;
  double saved = 0.0;
  ASSERT_EQ(talos_tunable_double_get(node, reader.shoot_idx, &value), TALOS_OK);
  ASSERT_EQ(talos_tunable_double_saved(node, reader.shoot_idx, &saved),
            TALOS_OK);
  EXPECT_DOUBLE_EQ(value, 48.0);
  EXPECT_DOUBLE_EQ(saved, 48.0);

  ASSERT_EQ(talos_tunable_double_get(node, reader.idle_idx, &value), TALOS_OK);
  EXPECT_DOUBLE_EQ(value, 12.0);

  // Disabled update applies.
  const ::tuning::ParamTuningCommand cmd{
      1u, talos::TuningParamHash("shooter", "shoot_rps"), 62.5, false};
  ASSERT_EQ(talos_sim_publish_raw(sim, ::tuning::topics::kParamCommand, &cmd,
                                  sizeof(cmd)),
            TALOS_OK);
  ASSERT_EQ(talos_sim_step(sim, 20 * kMs), TALOS_OK);
  ASSERT_EQ(talos_tunable_double_get(node, reader.shoot_idx, &value), TALOS_OK);
  EXPECT_DOUBLE_EQ(value, 62.5);
  EXPECT_DOUBLE_EQ(reader.last_value, 62.5);
  EXPECT_EQ(reader.errors, 0);

  // Enabled update is refused.
  ASSERT_EQ(talos_sim_hardware_enable(hw, 1), TALOS_OK);
  ASSERT_EQ(talos_sim_step(sim, 20 * kMs), TALOS_OK);
  const ::tuning::ParamTuningCommand blocked{
      2u, talos::TuningParamHash("shooter", "shoot_rps"), 80.0, false};
  ASSERT_EQ(talos_sim_publish_raw(sim, ::tuning::topics::kParamCommand,
                                  &blocked, sizeof(blocked)),
            TALOS_OK);
  ASSERT_EQ(talos_sim_step(sim, 20 * kMs), TALOS_OK);
  ASSERT_EQ(talos_tunable_double_get(node, reader.shoot_idx, &value), TALOS_OK);
  EXPECT_DOUBLE_EQ(value, 62.5);

  // Invalid handles/pointers fail cleanly without crashing.
  EXPECT_EQ(talos_tunable_double_get(node, -1, &value), TALOS_ERR);
  EXPECT_EQ(talos_tunable_double_get(node, 99, &value), TALOS_ERR);
  EXPECT_EQ(talos_tunable_double_get(node, reader.shoot_idx, nullptr),
            TALOS_ERR);
  EXPECT_EQ(talos_tunable_double_saved(nullptr, reader.shoot_idx, &saved),
            TALOS_ERR);

  // Steady-state reads allocate nothing (REQ-RT-06).
  if (AllocationProbe::Unsupported().empty()) {
    AllocationProbe probe;
    probe.start();
    ASSERT_EQ(talos_sim_step(sim, 20 * kMs), TALOS_OK);
    EXPECT_EQ(probe.stop(), 0u) << probe.sites();
  }

  talos_sim_hardware_destroy(hw);
  talos_sim_destroy(sim);
}

}  // namespace
