#include <gtest/gtest.h>

#include <cstdint>
#include <cstring>
#include <string>

#include "talOS/node/allocation_probe.h"
#include "talOS/node_api/node_api.h"

namespace {

using talos::testing::AllocationProbe;

constexpr int64_t kMs = 1'000'000;

constexpr const char* kRobotToml = R"(
[robot]
period_us = 10000
command_timeout_us = 100000

[subsystems.mechanism.motors.unused]
can_id = 1

[subsystems.observer]
)";

struct FmsReader {
  TalosNode* node = nullptr;
  TalosFmsData last{};
  int32_t errors = 0;
};

int32_t BuildFmsReader(TalosNode* node, void* user) {
  auto& r = *static_cast<FmsReader*>(user);
  r.node = node;
  if (talos_driver_station(node, nullptr, nullptr) != TALOS_OK) return 1;
  return talos_node_set_update(
      node,
      [](void* ctx) -> int32_t {
        auto& reader = *static_cast<FmsReader*>(ctx);
        if (talos_driver_station_fms(reader.node, &reader.last) != TALOS_OK) {
          ++reader.errors;
        }
        return 0;
      },
      user);
}

// REQ-CONTRACT-13, REQ-RT-06: talos_driver_station_fms round-trips FMS
// metadata, rejects null output and out-of-range SimHardware inputs, and
// allocates nothing per tick in steady state.
TEST(FmsApiTest, ReadsFmsDataValidatesInputsAndDoesNotAllocate) {
  ASSERT_EQ(talos_abi_version(), TALOS_NODE_ABI_VERSION);

  TalosSim* sim = talos_sim_from_toml(kRobotToml);
  ASSERT_NE(sim, nullptr) << talos_last_error();
  FmsReader reader;
  TalosNode* node = talos_sim_add(sim, "observer", &BuildFmsReader, &reader);
  ASSERT_NE(node, nullptr) << talos_last_error();
  TalosSimHardware* hw = talos_sim_hardware_create(sim);
  ASSERT_NE(hw, nullptr) << talos_last_error();

  EXPECT_EQ(talos_driver_station_fms(node, nullptr), TALOS_ERR);

  // Defaults before any DS packet.
  TalosFmsData fms{};
  ASSERT_EQ(talos_driver_station_fms(node, &fms), TALOS_OK);
  EXPECT_EQ(fms.match_type, TALOS_MATCH_TYPE_NONE);
  EXPECT_EQ(fms.match_number, 0);
  EXPECT_EQ(fms.replay_number, 0);
  EXPECT_FLOAT_EQ(fms.match_time_s, 0.0f);
  EXPECT_STREQ(fms.game_specific_message, "");
  EXPECT_STREQ(fms.event_name, "");

  // Reject out-of-range FMS inputs in SimHardware.
  TalosDriverStationPacket bad{};
  bad.flags = TALOS_DS_ATTACHED;
  bad.match_type = 99;
  EXPECT_EQ(talos_sim_hardware_set_driver_station(hw, &bad), TALOS_ERR);
  bad = TalosDriverStationPacket{};
  bad.match_number = 70000;
  EXPECT_EQ(talos_sim_hardware_set_driver_station(hw, &bad), TALOS_ERR);
  bad = TalosDriverStationPacket{};
  bad.replay_number = 300;
  EXPECT_EQ(talos_sim_hardware_set_driver_station(hw, &bad), TALOS_ERR);

  // Inject valid FMS metadata and verify round-trip.
  TalosDriverStationPacket pkt{};
  pkt.flags = TALOS_DS_ATTACHED | TALOS_DS_FMS_ATTACHED | TALOS_DS_ENABLED |
              TALOS_DS_AUTONOMOUS;
  pkt.alliance = TALOS_ALLIANCE_RED;
  pkt.station = 3;
  pkt.match_time_s = 13.25f;
  pkt.match_type = TALOS_MATCH_TYPE_ELIMINATION;
  pkt.match_number = 7;
  pkt.replay_number = 1;
  std::strncpy(pkt.game_specific_message, "RLR",
               sizeof pkt.game_specific_message - 1);
  std::strncpy(pkt.event_name, "2026champ", sizeof pkt.event_name - 1);
  ASSERT_EQ(talos_sim_hardware_set_driver_station(hw, &pkt), TALOS_OK);
  ASSERT_EQ(talos_sim_step(sim, 30 * kMs), TALOS_OK) << talos_last_error();

  EXPECT_EQ(reader.errors, 0);
  EXPECT_EQ(reader.last.match_type, TALOS_MATCH_TYPE_ELIMINATION);
  EXPECT_EQ(reader.last.match_number, 7);
  EXPECT_EQ(reader.last.replay_number, 1);
  EXPECT_FLOAT_EQ(reader.last.match_time_s, 13.25f);
  EXPECT_STREQ(reader.last.game_specific_message, "RLR");
  EXPECT_STREQ(reader.last.event_name, "2026champ");

  // Steady-state update() calling talos_driver_station_fms allocates nothing.
  if (AllocationProbe::Unsupported().empty()) {
    AllocationProbe probe;
    probe.start();
    const int32_t stepped = talos_sim_step(sim, 60 * kMs);
    EXPECT_EQ(probe.stop(), 0u) << probe.sites();
    ASSERT_EQ(stepped, TALOS_OK) << talos_last_error();
  }

  talos_sim_hardware_destroy(hw);
  talos_sim_destroy(sim);
}

// REQ-SAFE-14: lazy talos_driver_station_fms on a node with an unarmed
// teleop-policy lane fails closed.
TEST(FmsApiTest, LazyFmsReadRefusedOnUnarmedTeleopLane) {
  constexpr const char* kLaneToml = R"(
[robot]
period_us = 10000
command_timeout_us = 100000

[subsystems.roller.motors.wheel]
can_id = 1

[subsystems.operator]
)";
  static constexpr TalosSchema kFloatSchema{"fms_api_test.Speed", 0x1234ULL,
                                            nullptr, 0};
  struct State {
    TalosNode* node = nullptr;
    int32_t fms_status = TALOS_OK;
  } st{};

  TalosSim* sim = talos_sim_from_toml(kLaneToml);
  ASSERT_NE(sim, nullptr) << talos_last_error();
  ASSERT_NE(
      talos_sim_add(
          sim, "operator",
          [](TalosNode* node, void* user) -> int32_t {
            auto& s = *static_cast<State*>(user);
            s.node = node;
            if (talos_target_lane_open(node, "roller", "teleop", sizeof(float),
                                       alignof(float), &kFloatSchema, -1) < 0) {
              return 1;
            }
            return talos_node_set_update(
                node,
                [](void* ctx) -> int32_t {
                  auto& inner = *static_cast<State*>(ctx);
                  TalosFmsData fms{};
                  inner.fms_status = talos_driver_station_fms(inner.node, &fms);
                  return 0;
                },
                user);
          },
          &st),
      nullptr)
      << talos_last_error();

  ASSERT_EQ(talos_sim_step(sim, 20 * kMs), TALOS_OK) << talos_last_error();
  EXPECT_EQ(st.fms_status, TALOS_ERR);
  talos_sim_destroy(sim);
}

}  // namespace
