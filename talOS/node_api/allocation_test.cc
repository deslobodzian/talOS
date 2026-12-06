// The C ABI calls a binding's update() makes (a Python node's tick goes
// through exactly these) allocate nothing in steady state: an operator
// producer reading the Driver Station, evaluating its OperatorArming with the
// blocking input, reading the blocker back and sending its lane, and the
// consumer reading its Target and setting a motor.

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>

#include "control/control_generated.h"
#include "talOS/node/allocation_probe.h"
#include "talOS/node_api/node_api.h"
#include "talOS/schema/descriptor.h"

namespace {

using talos::testing::AllocationProbe;

constexpr int64_t kMs = 1'000'000;

constexpr const char* kRobotToml = R"(
[robot]
period_us = 10000
command_timeout_us = 100000

[subsystems.operator]

[subsystems.roller.motors.wheel]
can_id = 1
)";

constexpr TalosSchema kFloatSchema{"allocation_test.Speed", 0x5eedULL, nullptr,
                                   0};

// Maps joystick 0's axis 0 to the roller's teleop lane, armed by an
// OperatorArming that names the axis while it blocks arming.
struct Operator {
  TalosNode* node = nullptr;
  int64_t arming = -1;
  int64_t lane = -1;
  int32_t armed = -1;
  uint8_t blocker_kind = 0;
  int32_t errors = 0;
};

int32_t OperatorUpdate(void* user) {
  auto& o = *static_cast<Operator*>(user);
  TalosDriverStation ds{};
  if (talos_driver_station_read(o.node, &ds) != TALOS_OK) ++o.errors;
  const float axis = ds.joysticks[0].axes[0];
  const int32_t neutral = std::fabs(axis) < 0.05f ? 1 : 0;
  int32_t may_publish = -1;
  if (talos_operator_arming_evaluate_blocker(o.node, o.arming, neutral,
                                             TALOS_ARMING_INPUT_AXIS, 0, 0,
                                             &may_publish) != TALOS_OK) {
    ++o.errors;
  }
  int8_t port = 0;
  int16_t index = 0;
  if (talos_operator_arming_blocker(o.node, o.arming, &o.blocker_kind, &port,
                                    &index) != TALOS_OK) {
    ++o.errors;
  }
  o.armed = talos_operator_arming_armed(o.node, o.arming);
  if (talos_target_lane_send(o.node, o.lane, &axis, sizeof axis) == TALOS_ERR) {
    ++o.errors;
  }
  return 0;
}

int32_t BuildOperator(TalosNode* node, void* user) {
  auto& o = *static_cast<Operator*>(user);
  o.node = node;
  if (talos_driver_station(node, nullptr, nullptr) != TALOS_OK) return 1;
  o.arming = talos_operator_arming_open(node);
  if (o.arming < 0) return 1;
  o.lane = talos_target_lane_open(node, "roller", "teleop", sizeof(float),
                                  alignof(float), &kFloatSchema, o.arming);
  if (o.lane < 0) return 1;
  return talos_node_set_update(node, &OperatorUpdate, &o);
}

// Drives its wheel at the selected target's duty cycle, neutral without one.
struct Roller {
  TalosNode* node = nullptr;
  int64_t target = -1;
  int64_t wheel = -1;
  int32_t errors = 0;
};

int32_t RollerUpdate(void* user) {
  auto& r = *static_cast<Roller*>(user);
  float demand = 0;
  int32_t source = -1;
  const int32_t got = talos_target_get(r.node, r.target, &demand, &source);
  if (got == TALOS_ERR) ++r.errors;
  const int32_t mode = got == 1 ? TALOS_MODE_DUTY_CYCLE : TALOS_MODE_NEUTRAL;
  if (talos_motor_set(r.node, r.wheel, mode, got == 1 ? demand : 0.0, 0.0, 0) !=
      TALOS_OK) {
    ++r.errors;
  }
  return 0;
}

int32_t BuildRoller(TalosNode* node, void* user) {
  auto& r = *static_cast<Roller*>(user);
  r.node = node;
  r.target =
      talos_target_open(node, sizeof(float), alignof(float), &kFloatSchema);
  r.wheel = talos_device(node, TALOS_DEVICE_MOTOR, "wheel");
  if (r.target < 0 || r.wheel < 0) return 1;
  return talos_node_set_update(node, &RollerUpdate, &r);
}

TalosDriverStationPacket TeleopEnabled(float axis) {
  TalosDriverStationPacket packet{};
  packet.flags = TALOS_DS_ATTACHED | TALOS_DS_ENABLED | TALOS_DS_TELEOP;
  packet.joysticks[0].connected = 1;
  packet.joysticks[0].axis_count = 1;
  packet.joysticks[0].axes[0] = axis;
  return packet;
}

// REQ-OPS-55: a C ABI node's update() evaluating its OperatorArming with the
// blocking input, reading it back and sending its lane, and the consumer's
// Target and motor set, allocate nothing per tick, disarmed and armed.
TEST(NodeApiAllocation, OperatorArmingProducerAndConsumerTicksDoNotAllocate) {
  if (const auto why = AllocationProbe::Unsupported(); !why.empty()) {
    GTEST_SKIP() << why;
  }
  TalosSim* sim = talos_sim_from_toml(kRobotToml);
  ASSERT_NE(sim, nullptr) << talos_last_error();
  Operator op;
  Roller roller;
  ASSERT_NE(talos_sim_add(sim, "roller", &BuildRoller, &roller), nullptr)
      << talos_last_error();
  ASSERT_NE(talos_sim_add(sim, "operator", &BuildOperator, &op), nullptr)
      << talos_last_error();
  TalosSimHardware* hw = talos_sim_hardware_create(sim);
  ASSERT_NE(hw, nullptr) << talos_last_error();
  ASSERT_EQ(talos_sim_hardware_enable(hw, 1), TALOS_OK);

  // Disarmed: the stick is held from the start, so each tick records the
  // axis as the blocker and the lane goes out as a release.
  const TalosDriverStationPacket held = TeleopEnabled(0.5f);
  ASSERT_EQ(talos_sim_hardware_set_driver_station(hw, &held), TALOS_OK);
  ASSERT_EQ(talos_sim_step(sim, 100 * kMs), TALOS_OK) << talos_last_error();
  {
    AllocationProbe probe;
    probe.start();
    const int32_t stepped = talos_sim_step(sim, 100 * kMs);
    EXPECT_EQ(probe.stop(), 0u) << probe.sites();
    ASSERT_EQ(stepped, TALOS_OK) << talos_last_error();
  }
  EXPECT_EQ(op.armed, 0);
  EXPECT_EQ(op.blocker_kind, TALOS_ARMING_INPUT_AXIS);
  TalosMotorRequest request{};
  ASSERT_EQ(talos_sim_hardware_motor_request(hw, "roller", "wheel", &request),
            TALOS_OK);
  EXPECT_EQ(request.mode, TALOS_MODE_NEUTRAL);

  // Armed: the stick returns to rest, then is pushed; each tick sends the
  // lane and the consumer drives the wheel.
  const TalosDriverStationPacket rest = TeleopEnabled(0.0f);
  ASSERT_EQ(talos_sim_hardware_set_driver_station(hw, &rest), TALOS_OK);
  ASSERT_EQ(talos_sim_step(sim, 50 * kMs), TALOS_OK) << talos_last_error();
  ASSERT_EQ(op.armed, 1);
  const TalosDriverStationPacket pushed = TeleopEnabled(0.25f);
  ASSERT_EQ(talos_sim_hardware_set_driver_station(hw, &pushed), TALOS_OK);
  ASSERT_EQ(talos_sim_step(sim, 100 * kMs), TALOS_OK) << talos_last_error();
  {
    AllocationProbe probe;
    probe.start();
    const int32_t stepped = talos_sim_step(sim, 100 * kMs);
    EXPECT_EQ(probe.stop(), 0u) << probe.sites();
    ASSERT_EQ(stepped, TALOS_OK) << talos_last_error();
  }
  EXPECT_EQ(op.armed, 1);
  EXPECT_EQ(op.blocker_kind, TALOS_ARMING_INPUT_NONE);
  ASSERT_EQ(talos_sim_hardware_motor_request(hw, "roller", "wheel", &request),
            TALOS_OK);
  EXPECT_EQ(request.mode, TALOS_MODE_DUTY_CYCLE);
  EXPECT_DOUBLE_EQ(request.demand, 0.25);

  EXPECT_EQ(op.errors, 0);
  EXPECT_EQ(roller.errors, 0);
  talos_sim_hardware_destroy(hw);
  talos_sim_destroy(sim);
}

// REQ-RT-06, REQ-CONTRACT-14: C ABI DynamicActions per-tick calls allocate
// nothing in steady state.
TEST(NodeApiAllocation, DynamicActionsTicksDoNotAllocate) {
  if (const auto why = AllocationProbe::Unsupported(); !why.empty()) {
    GTEST_SKIP() << why;
  }
  constexpr const char* kDynamicToml = R"(
[robot]
period_us = 10000
command_timeout_us = 100000

[subsystems.roller.motors.wheel]
can_id = 1

[subsystems.planner]
)";
  struct VelocityRoller {
    TalosNode* node = nullptr;
    int64_t target = -1;
    int64_t state_pub = -1;
    int32_t errors = 0;
  };
  struct DynamicPlanner {
    TalosNode* node = nullptr;
    int64_t actions = -1;
    int32_t phase = 0;
    int32_t fresh = 0;
    int32_t satisfied = 0;
    int32_t errors = 0;
  };

  auto schema_of = [](auto tag) {
    using M = decltype(tag);
    return TalosSchema{
        talos::Descriptor<M>::kName.data(),
        talos::Descriptor<M>::kHash,
        talos::Descriptor<M>::kBfbs.data(),
        static_cast<uint32_t>(talos::Descriptor<M>::kBfbs.size()),
    };
  };
  const TalosSchema target_schema = schema_of(control::VelocityTarget{});
  const TalosSchema state_schema = schema_of(control::VelocityState{});

  auto roller_update = [](void* user) -> int32_t {
    auto& r = *static_cast<VelocityRoller*>(user);
    control::VelocityTarget tgt{};
    int32_t src = -1;
    if (talos_target_get(r.node, r.target, &tgt, &src) == TALOS_ERR) ++r.errors;
    const control::VelocityState st{50.0, 50.0, 4.0, true, true};
    if (talos_publisher_send(r.node, r.state_pub, &st, sizeof st) ==
        TALOS_ERR) {
      ++r.errors;
    }
    return 0;
  };
  struct RollerBuildCtx {
    VelocityRoller* roller;
    TalosSchema target_schema;
    TalosSchema state_schema;
    TalosCallback update;
  } rctx{nullptr, target_schema, state_schema, roller_update};

  auto planner_update = [](void* user) -> int32_t {
    auto& p = *static_cast<DynamicPlanner*>(user);
    if (talos_dynamic_actions_bound(p.node, p.actions) != 1) ++p.errors;
    if (talos_dynamic_actions_action_count(p.node, p.actions) != 1) ++p.errors;
    if (talos_dynamic_actions_lane_count(p.node, p.actions) != 1) ++p.errors;
    if (talos_dynamic_actions_lane_of(p.node, p.actions, 0) != 0) ++p.errors;
    int64_t found_action = -1;
    if (talos_dynamic_actions_find_action(p.node, p.actions, "spin",
                                          &found_action) != 1 ||
        found_action != 0) {
      ++p.errors;
    }
    int64_t found_lane = -1;
    if (talos_dynamic_actions_find_lane(p.node, p.actions, "roller", "auto",
                                        &found_lane) != 1 ||
        found_lane != 0) {
      ++p.errors;
    }
    if (talos_dynamic_actions_has_until(p.node, p.actions, 0) != 1) ++p.errors;
    p.fresh = talos_dynamic_actions_until_fresh(p.node, p.actions, 0);
    p.satisfied = talos_dynamic_actions_until_satisfied(p.node, p.actions, 0);
    if (p.fresh == TALOS_ERR || p.satisfied == TALOS_ERR) ++p.errors;
    switch (p.phase % 4) {
      case 0:
        if (talos_dynamic_actions_send(p.node, p.actions, 0) == TALOS_ERR) {
          ++p.errors;
        }
        break;
      case 1:
        if (talos_dynamic_actions_release_lane(p.node, p.actions, 0) ==
            TALOS_ERR) {
          ++p.errors;
        }
        break;
      case 2:
        if (talos_dynamic_actions_release_action(p.node, p.actions, 0) ==
            TALOS_ERR) {
          ++p.errors;
        }
        break;
      default:
        if (talos_dynamic_actions_release_all(p.node, p.actions) == TALOS_ERR) {
          ++p.errors;
        }
        break;
    }
    ++p.phase;
    return 0;
  };

  TalosSim* sim = talos_sim_from_toml(kDynamicToml);
  ASSERT_NE(sim, nullptr) << talos_last_error();
  VelocityRoller roller;
  rctx.roller = &roller;
  ASSERT_NE(talos_sim_add(
                sim, "roller",
                [](TalosNode* node, void* user) -> int32_t {
                  auto& c = *static_cast<RollerBuildCtx*>(user);
                  c.roller->node = node;
                  c.roller->target = talos_target_open(
                      node, sizeof(control::VelocityTarget),
                      alignof(control::VelocityTarget), &c.target_schema);
                  c.roller->state_pub = talos_node_publish(
                      node, "state", sizeof(control::VelocityState),
                      &c.state_schema);
                  if (c.roller->target < 0 || c.roller->state_pub < 0) return 1;
                  return talos_node_set_update(node, c.update, c.roller);
                },
                &rctx),
            nullptr)
      << talos_last_error();

  DynamicPlanner planner;
  struct PlannerBuildCtx {
    DynamicPlanner* planner;
    TalosCallback update;
  } pctx{&planner, planner_update};
  ASSERT_NE(
      talos_sim_add(
          sim, "planner",
          [](TalosNode* node, void* user) -> int32_t {
            auto& c = *static_cast<PlannerBuildCtx*>(user);
            c.planner->node = node;
            c.planner->actions = talos_dynamic_actions_open(
                node,
                R"([{"name":"spin","subsystem":"roller",)"
                R"("defaults":{"feedforward_v":0.0},)"
                R"("target":{"velocity_rps":50.0},)"
                R"("until":{"field":"velocity_rps","op":"at_least","value":45.0}}])");
            if (c.planner->actions < 0) return 1;
            return talos_node_set_update(node, c.update, c.planner);
          },
          &pctx),
      nullptr)
      << talos_last_error();

  TalosSimHardware* hw = talos_sim_hardware_create(sim);
  ASSERT_NE(hw, nullptr) << talos_last_error();
  ASSERT_EQ(talos_sim_hardware_enable(hw, 1), TALOS_OK);
  TalosDriverStationPacket auto_pkt{};
  auto_pkt.flags = TALOS_DS_ATTACHED | TALOS_DS_ENABLED | TALOS_DS_AUTONOMOUS;
  ASSERT_EQ(talos_sim_hardware_set_driver_station(hw, &auto_pkt), TALOS_OK);

  ASSERT_EQ(talos_sim_step(sim, 60 * kMs), TALOS_OK) << talos_last_error();
  ASSERT_EQ(planner.fresh, 1);
  ASSERT_EQ(planner.satisfied, 1);
  planner.phase = 0;
  {
    AllocationProbe probe;
    probe.start();
    const int32_t stepped = talos_sim_step(sim, 100 * kMs);
    EXPECT_EQ(probe.stop(), 0u) << probe.sites();
    ASSERT_EQ(stepped, TALOS_OK) << talos_last_error();
  }
  EXPECT_GE(planner.phase, 6);
  EXPECT_EQ(roller.errors, 0);
  EXPECT_EQ(planner.errors, 0);
  talos_sim_hardware_destroy(hw);
  talos_sim_destroy(sim);
}

}  // namespace
