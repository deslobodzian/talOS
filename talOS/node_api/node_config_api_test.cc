#include <gtest/gtest.h>

#include <cstdint>
#include <string>

#include "talOS/node_api/node_api.h"

namespace {

constexpr int64_t kNsPerUs = 1000;

constexpr const char* kConfigWithField = R"(
[robot]
period_us = 10000
command_timeout_us = 250000

[field]
length_m = 12.0
width_m = 6.0

[subsystems.planner]
gain = 2.5
whole = 3
disabled = false
empty_str = ""
cameras = ["front", "back"]
offsets_m = [0.5, 1]
empty_list = []
mixed = [1, "two"]
)";

constexpr const char* kConfigWithoutField = R"(
[robot]
period_us = 20000
command_timeout_us = 150000

[subsystems.planner]
)";

int32_t EmptyFactory(TalosNode*, void*) { return 0; }

// REQ-CONTRACT-13, REQ-CONTRACT-14, REQ-DEV-25: talos_node_command_timeout_ns
// reports [robot] command_timeout_us in nanoseconds and fails closed on NULL.
TEST(NodeConfigApi, CommandTimeoutNsMatchesConfigAndRejectsNull) {
  ASSERT_EQ(talos_abi_version(), TALOS_NODE_ABI_VERSION);

  TalosSim* sim = talos_sim_from_toml(kConfigWithField);
  ASSERT_NE(sim, nullptr) << talos_last_error();
  TalosNode* node = talos_sim_add(sim, "planner", &EmptyFactory, nullptr);
  ASSERT_NE(node, nullptr) << talos_last_error();

  EXPECT_EQ(talos_node_command_timeout_ns(node), 250000 * kNsPerUs);
  EXPECT_STREQ(talos_last_error(), "");

  EXPECT_EQ(talos_node_command_timeout_ns(nullptr), 0);
  EXPECT_STRNE(talos_last_error(), "");

  talos_sim_destroy(sim);
}

// REQ-CONTRACT-14, REQ-DEV-25, REQ-DEV-51: talos_node_field returns 1 with
// configured dimensions, accepts nullable out pointers, returns 0 when [field]
// is absent without overwriting outputs, and returns TALOS_ERR on NULL node.
TEST(NodeConfigApi, FieldReportsConfiguredAbsentAndNullErrors) {
  {
    TalosSim* sim = talos_sim_from_toml(kConfigWithField);
    ASSERT_NE(sim, nullptr) << talos_last_error();
    TalosNode* node = talos_sim_add(sim, "planner", &EmptyFactory, nullptr);
    ASSERT_NE(node, nullptr) << talos_last_error();

    double length_m = 0.0;
    double width_m = 0.0;
    EXPECT_EQ(talos_node_field(node, &length_m, &width_m), 1);
    EXPECT_DOUBLE_EQ(length_m, 12.0);
    EXPECT_DOUBLE_EQ(width_m, 6.0);

    // Nullable out pointers are accepted.
    double only_length_m = 0.0;
    EXPECT_EQ(talos_node_field(node, &only_length_m, nullptr), 1);
    EXPECT_DOUBLE_EQ(only_length_m, 12.0);
    EXPECT_EQ(talos_node_field(node, nullptr, nullptr), 1);

    talos_sim_destroy(sim);
  }
  {
    TalosSim* sim = talos_sim_from_toml(kConfigWithoutField);
    ASSERT_NE(sim, nullptr) << talos_last_error();
    TalosNode* node = talos_sim_add(sim, "planner", &EmptyFactory, nullptr);
    ASSERT_NE(node, nullptr) << talos_last_error();

    double length_m = -1.0;
    double width_m = -2.0;
    EXPECT_EQ(talos_node_field(node, &length_m, &width_m), 0);
    EXPECT_DOUBLE_EQ(length_m, -1.0);
    EXPECT_DOUBLE_EQ(width_m, -2.0);

    EXPECT_EQ(talos_node_field(nullptr, &length_m, &width_m), TALOS_ERR);
    EXPECT_STRNE(talos_last_error(), "");

    talos_sim_destroy(sim);
  }
}

// REQ-CONTRACT-14, REQ-CONTRACT-18, REQ-DEV-25: optional talos_node_param
// (required=0) returns 1 for present values (including falsy/empty), 0 for
// absent keys, and TALOS_ERR on type mismatch.
TEST(NodeConfigApi, OptionalParamPresentAbsentAndTypeMismatchFailsClosed) {
  TalosSim* sim = talos_sim_from_toml(kConfigWithField);
  ASSERT_NE(sim, nullptr) << talos_last_error();
  TalosNode* node = talos_sim_add(sim, "planner", &EmptyFactory, nullptr);
  ASSERT_NE(node, nullptr) << talos_last_error();

  TalosParam p{};
  ASSERT_EQ(talos_node_param(node, "gain", TALOS_PARAM_DOUBLE, 0, &p), 1);
  EXPECT_EQ(p.kind, TALOS_PARAM_DOUBLE);
  EXPECT_DOUBLE_EQ(p.number, 2.5);

  ASSERT_EQ(talos_node_param(node, "disabled", TALOS_PARAM_BOOL, 0, &p), 1);
  EXPECT_EQ(p.kind, TALOS_PARAM_BOOL);
  EXPECT_EQ(p.boolean, 0);

  ASSERT_EQ(talos_node_param(node, "empty_str", TALOS_PARAM_STRING, 0, &p), 1);
  EXPECT_EQ(p.kind, TALOS_PARAM_STRING);
  EXPECT_STREQ(p.string, "");

  ASSERT_EQ(
      talos_node_param(node, "empty_list", TALOS_PARAM_STRING_LIST, 0, &p), 1);
  EXPECT_EQ(p.kind, TALOS_PARAM_STRING_LIST);
  EXPECT_EQ(p.count, 0u);

  EXPECT_EQ(talos_node_param(node, "absent", TALOS_PARAM_DOUBLE, 0, &p), 0);
  EXPECT_EQ(talos_node_param(node, "absent", TALOS_PARAM_STRING_LIST, 0, &p),
            0);

  // Type mismatch fails closed even when required=0.
  EXPECT_EQ(talos_node_param(node, "gain", TALOS_PARAM_INT, 0, &p), TALOS_ERR);
  EXPECT_NE(std::string{talos_last_error()}.find("gain"), std::string::npos);
  EXPECT_EQ(talos_node_param(node, "cameras", TALOS_PARAM_DOUBLE_LIST, 0, &p),
            TALOS_ERR);
  EXPECT_EQ(talos_node_param(node, "mixed", TALOS_PARAM_ANY, 0, &p), TALOS_ERR);

  talos_sim_destroy(sim);
}

}  // namespace
