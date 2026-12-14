// C ABI tests for mechanisms_api.cc and dynamic_actions_api.cc: lifecycle,
// error/null/buffer boundaries, caught construction failures, and JSON
// validation.

#include <gtest/gtest.h>

#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <string>
#include <utility>
#include <vector>

#include "control/control_generated.h"
#include "talOS/node_api/node_api.h"
#include "talOS/node_api/node_api_test_support.h"
#include "talOS/schema/identity.h"

namespace {

using talos::node_api::testing::kFloatSchema;
using talos::node_api::testing::kMs;
using talos::node_api::testing::kRobotToml;

// REQ-CONTRACT-13, REQ-SAFE-36, REQ-SAFE-37, REQ-SAFE-38: C++ ABI coverage of
// all mechanisms_api.cc entry points (including error/null/buffer-size/invalid-
// index boundaries and live talos_position_mechanism_homed after reset) plus
// StateMachine, param_of, every, arming_disarm, and sim hardware reboot/reset
// (exercised under ASan/TSan where Python ctypes tests cannot run).
TEST(NodeApiMechanisms, LifecycleStateAndBoundaries) {
  constexpr const char* kMechToml = R"(
[robot]
period_us = 5000
command_timeout_us = 100000

[subsystems.shared]
gain = 3.5

[subsystems.arm.motors.arm]
can_id = 1
[subsystems.arm.digital_inputs.home_sw]
dio = 0
[subsystems.arm.arm]
min_rot = 0.0
max_rot = 1.0
homing = "limit_switch"
limit_switch = "home_sw"
limit_switch_closed_reads = true
homing_v = -1.0
home_rot = 0.0
home_samples = 2
home_margin_rot = 0.2
homing_timeout_us = 1000000
homing_stall_rps = 0.05
homing_stall_us = 200000
tolerance_rot = 0.01
units_per_rot = 360.0

[subsystems.shooter.motors.flywheel]
can_id = 2
max_velocity_rps = 80.0
[subsystems.shooter.flywheel]
at_speed_entry_tick_count = 2

[subsystems.intake.motors.roller]
can_id = 3
[subsystems.intake.digital_inputs.beam]
dio = 1
[subsystems.intake.roller]
sensor = "beam"
intake_v = 6.0
hold_v = 1.0
eject_v = -6.0
eject_us = 100000
)";

  TalosSim* sim = talos_sim_from_toml(kMechToml);
  ASSERT_NE(sim, nullptr) << talos_last_error();
  TalosSimHardware* hw = talos_sim_hardware_create(sim);
  ASSERT_NE(hw, nullptr) << talos_last_error();

  struct ArmCtx {
    TalosNode* node = nullptr;
    int64_t mech = -1;
    int64_t sm = -1;
    int64_t arming = -1;
    double shared_gain = 0.0;
    int every_calls = 0;
    enum class Action {
      kGoal,
      kGoalUnits,
      kHold,
      kStop,
      kClear
    } action = Action::kGoal;
    std::vector<std::pair<int32_t, int32_t>> homed_before_after;
  } arm_ctx;

  auto build_arm = [](TalosNode* node, void* user) -> int32_t {
    auto& a = *static_cast<ArmCtx*>(user);
    a.node = node;
    TalosParam p{};
    if (talos_node_param_of(node, "shared", "gain", TALOS_PARAM_DOUBLE, 1,
                            &p) != 1) {
      return 1;
    }
    a.shared_gain = p.number;
    a.sm = talos_state_machine_create(node, 10);
    a.arming = talos_operator_arming_open(node);
    if (a.sm < 0 || a.arming < 0) return 1;
    if (talos_node_every(
            node, 10 * kMs,
            [](void* ctx) -> int32_t {
              ++static_cast<ArmCtx*>(ctx)->every_calls;
              return 0;
            },
            &a) != TALOS_OK) {
      return 1;
    }
    a.mech = talos_position_mechanism_open(node, "arm");
    if (a.mech < 0) return 1;
    if (talos_allow_untargeted_outputs(node) != TALOS_OK) return 1;
    return talos_node_set_update(
        node,
        [](void* ctx) -> int32_t {
          auto& self = *static_cast<ArmCtx*>(ctx);
          const int32_t before =
              talos_position_mechanism_homed(self.node, self.mech);
          switch (self.action) {
            case ArmCtx::Action::kGoal:
              if (talos_position_mechanism_set_goal(self.node, self.mech, 0.25,
                                                    0.0) != TALOS_OK) {
                return 1;
              }
              break;
            case ArmCtx::Action::kGoalUnits:
              if (talos_position_mechanism_set_goal_units(
                      self.node, self.mech, 180.0, 0.0) != TALOS_OK) {
                return 1;
              }
              break;
            case ArmCtx::Action::kHold:
              if (talos_position_mechanism_hold(self.node, self.mech, 0.0) !=
                  TALOS_OK) {
                return 1;
              }
              break;
            case ArmCtx::Action::kStop:
              if (talos_position_mechanism_stop(self.node, self.mech) !=
                  TALOS_OK) {
                return 1;
              }
              break;
            case ArmCtx::Action::kClear:
              if (talos_position_mechanism_clear_fault(self.node, self.mech) !=
                  TALOS_OK) {
                return 1;
              }
              break;
          }
          if (talos_position_mechanism_update(self.node, self.mech) !=
              TALOS_OK) {
            return 1;
          }
          const int32_t after =
              talos_position_mechanism_homed(self.node, self.mech);
          self.homed_before_after.emplace_back(before, after);
          return 0;
        },
        &a);
  };

  struct ShooterCtx {
    TalosNode* node = nullptr;
    int64_t mech = -1;
    bool stop = false;
  } shooter_ctx;
  auto build_shooter = [](TalosNode* node, void* user) -> int32_t {
    auto& s = *static_cast<ShooterCtx*>(user);
    s.node = node;
    s.mech = talos_velocity_mechanism_open(node, "flywheel");
    if (s.mech < 0) return 1;
    if (talos_allow_untargeted_outputs(node) != TALOS_OK) return 1;
    return talos_node_set_update(
        node,
        [](void* ctx) -> int32_t {
          auto& self = *static_cast<ShooterCtx*>(ctx);
          const int32_t rc =
              self.stop ? talos_velocity_mechanism_stop(self.node, self.mech)
                        : talos_velocity_mechanism_set_goal(
                              self.node, self.mech, 40.0, 0.5);
          if (rc != TALOS_OK) return 1;
          return talos_velocity_mechanism_update(self.node, self.mech);
        },
        &s);
  };

  struct IntakeCtx {
    TalosNode* node = nullptr;
    int64_t mech = -1;
    int32_t cmd = TALOS_ROLLER_COMMAND_INTAKE;
    bool stop = false;
  } intake_ctx;
  auto build_intake = [](TalosNode* node, void* user) -> int32_t {
    auto& i = *static_cast<IntakeCtx*>(user);
    i.node = node;
    i.mech = talos_roller_with_sensor_open(node, "roller");
    if (i.mech < 0) return 1;
    if (talos_allow_untargeted_outputs(node) != TALOS_OK) return 1;
    return talos_node_set_update(
        node,
        [](void* ctx) -> int32_t {
          auto& self = *static_cast<IntakeCtx*>(ctx);
          const int32_t rc =
              self.stop ? talos_roller_with_sensor_stop(self.node, self.mech)
                        : talos_roller_with_sensor_set_goal(
                              self.node, self.mech, self.cmd);
          if (rc != TALOS_OK) return 1;
          return talos_roller_with_sensor_update(self.node, self.mech);
        },
        &i);
  };

  TalosNode* arm = talos_sim_add(sim, "arm", build_arm, &arm_ctx);
  TalosNode* shooter =
      talos_sim_add(sim, "shooter", build_shooter, &shooter_ctx);
  TalosNode* intake = talos_sim_add(sim, "intake", build_intake, &intake_ctx);
  TalosNode* plain = talos_sim_add(
      sim, "shared", [](TalosNode*, void*) { return 0; }, nullptr);
  ASSERT_NE(arm, nullptr) << talos_last_error();
  ASSERT_NE(shooter, nullptr) << talos_last_error();
  ASSERT_NE(intake, nullptr) << talos_last_error();
  ASSERT_NE(plain, nullptr) << talos_last_error();
  EXPECT_DOUBLE_EQ(arm_ctx.shared_gain, 3.5);

  // StateMachine + OperatorArming::disarm C ABI coverage.
  EXPECT_EQ(talos_state_machine_state(arm, arm_ctx.sm), 10);
  EXPECT_EQ(talos_state_machine_previous(arm, arm_ctx.sm), 10);
  EXPECT_EQ(talos_state_machine_just_entered(arm, arm_ctx.sm), 1);
  ASSERT_EQ(talos_state_machine_go(arm, arm_ctx.sm, 20), TALOS_OK);
  EXPECT_EQ(talos_state_machine_state(arm, arm_ctx.sm), 20);
  EXPECT_EQ(talos_state_machine_previous(arm, arm_ctx.sm), 10);
  EXPECT_EQ(talos_state_machine_time_in_state_ns(arm, arm_ctx.sm), 0);
  EXPECT_EQ(talos_state_machine_go(arm, -1, 20), TALOS_ERR);

  // Null / bad name / invalid index / no-mechanism-on-node boundaries.
  EXPECT_EQ(talos_position_mechanism_open(nullptr, "arm"), -1);
  EXPECT_EQ(talos_position_mechanism_open(arm, nullptr), -1);
  EXPECT_EQ(talos_velocity_mechanism_open(nullptr, "flywheel"), -1);
  EXPECT_EQ(talos_velocity_mechanism_open(shooter, nullptr), -1);
  EXPECT_EQ(talos_roller_with_sensor_open(nullptr, "roller"), -1);
  EXPECT_EQ(talos_roller_with_sensor_open(intake, nullptr), -1);

  TalosPositionMechanismState pos_state{};
  TalosVelocityMechanismState vel_state{};
  TalosRollerWithSensorState rol_state{};
  control::PositionState pos_msg{};
  control::VelocityState vel_msg{};
  EXPECT_EQ(talos_position_mechanism_state(plain, 0, &pos_state, nullptr, 0),
            TALOS_ERR);
  EXPECT_EQ(talos_position_mechanism_homed(plain, 0), TALOS_ERR);
  EXPECT_EQ(talos_position_mechanism_homed(arm, -1), TALOS_ERR);
  EXPECT_EQ(talos_position_mechanism_homed(arm, 99), TALOS_ERR);
  EXPECT_EQ(
      talos_position_mechanism_state(arm, arm_ctx.mech, nullptr, nullptr, 0),
      TALOS_ERR);
  // CopyMessage buffer-size mismatch is refused; nullptr message is allowed.
  EXPECT_EQ(talos_position_mechanism_state(arm, arm_ctx.mech, &pos_state,
                                           &pos_msg, 1),
            TALOS_ERR);
  EXPECT_NE(std::string{talos_last_error()}.find("bytes"), std::string::npos);
  EXPECT_EQ(talos_position_mechanism_state(arm, arm_ctx.mech, &pos_state,
                                           nullptr, 999),
            TALOS_OK);
  EXPECT_EQ(talos_position_mechanism_state(arm, arm_ctx.mech, &pos_state,
                                           &pos_msg, sizeof(pos_msg)),
            TALOS_OK);

  EXPECT_EQ(talos_velocity_mechanism_state(shooter, shooter_ctx.mech, nullptr,
                                           nullptr, 0),
            TALOS_ERR);
  EXPECT_EQ(talos_velocity_mechanism_state(shooter, shooter_ctx.mech,
                                           &vel_state, &vel_msg, 1),
            TALOS_ERR);
  EXPECT_EQ(
      talos_velocity_mechanism_state(shooter, shooter_ctx.mech, &vel_state,
                                     &vel_msg, sizeof(vel_msg)),
      TALOS_OK);
  EXPECT_EQ(talos_velocity_mechanism_state(plain, 0, &vel_state, nullptr, 0),
            TALOS_ERR);

  EXPECT_EQ(talos_roller_with_sensor_state(intake, intake_ctx.mech, nullptr),
            TALOS_ERR);
  EXPECT_EQ(talos_roller_with_sensor_state(plain, 0, &rol_state), TALOS_ERR);
  EXPECT_EQ(talos_roller_with_sensor_set_goal(intake, intake_ctx.mech, -1),
            TALOS_ERR);
  EXPECT_EQ(talos_roller_with_sensor_set_goal(intake, intake_ctx.mech, 99),
            TALOS_ERR);

  // Requests / update outside update() fail naming the mechanism.
  EXPECT_EQ(talos_position_mechanism_set_goal(arm, arm_ctx.mech, 0.1, 0.0),
            TALOS_ERR);
  EXPECT_EQ(
      talos_position_mechanism_set_goal_units(arm, arm_ctx.mech, 10.0, 0.0),
      TALOS_ERR);
  EXPECT_EQ(talos_position_mechanism_hold(arm, arm_ctx.mech, 0.0), TALOS_ERR);
  EXPECT_EQ(talos_position_mechanism_stop(arm, arm_ctx.mech), TALOS_ERR);
  EXPECT_EQ(talos_position_mechanism_clear_fault(arm, arm_ctx.mech), TALOS_ERR);
  EXPECT_EQ(talos_position_mechanism_update(arm, arm_ctx.mech), TALOS_ERR);
  EXPECT_EQ(
      talos_velocity_mechanism_set_goal(shooter, shooter_ctx.mech, 10.0, 0.0),
      TALOS_ERR);
  EXPECT_EQ(talos_velocity_mechanism_stop(shooter, shooter_ctx.mech),
            TALOS_ERR);
  EXPECT_EQ(talos_velocity_mechanism_update(shooter, shooter_ctx.mech),
            TALOS_ERR);
  EXPECT_EQ(talos_roller_with_sensor_stop(intake, intake_ctx.mech), TALOS_ERR);
  EXPECT_EQ(talos_roller_with_sensor_update(intake, intake_ctx.mech),
            TALOS_ERR);

  // Drive mechanisms through homing, goals, hold, stop, clear_fault, reset, and
  // reboot.
  ASSERT_EQ(talos_sim_hardware_enable(hw, 1), TALOS_OK);
  ASSERT_EQ(talos_sim_hardware_ideal_motors(hw, 1), TALOS_OK);
  TalosDriverStationPacket ds{};
  ds.flags = TALOS_DS_ATTACHED | TALOS_DS_ENABLED | TALOS_DS_TELEOP;
  ASSERT_EQ(talos_sim_hardware_set_driver_station(hw, &ds), TALOS_OK);
  ASSERT_EQ(talos_sim_hardware_set_digital_input(hw, "arm", "home_sw", 1),
            TALOS_OK);
  ASSERT_EQ(talos_sim_step(sim, 40 * kMs), TALOS_OK) << talos_last_error();
  EXPECT_GT(arm_ctx.every_calls, 0);
  EXPECT_EQ(talos_position_mechanism_homed(arm, arm_ctx.mech), 1);

  // Exercise arming disarm + reboot + reset_device -> live homed == 0 before
  // update().
  ASSERT_EQ(talos_operator_arming_evaluate(arm, arm_ctx.arming, 1), 0);
  EXPECT_EQ(talos_operator_arming_armed(arm, arm_ctx.arming), 1);
  ASSERT_EQ(talos_operator_arming_disarm(arm, arm_ctx.arming), TALOS_OK);
  EXPECT_EQ(talos_operator_arming_armed(arm, arm_ctx.arming), 0);

  // Each forwarded call by its outcome at the C boundary: the state struct
  // and the motor request of its tick (a call forwarded to the wrong method,
  // a units conversion dropped, a state field filled from another). Field
  // by field parity with C++ is differential_parity_test.py's.
  const auto arm_state = [&] {
    TalosPositionMechanismState s{};
    EXPECT_EQ(talos_position_mechanism_state(arm, arm_ctx.mech, &s, nullptr, 0),
              TALOS_OK);
    return s;
  };
  const auto request = [&](const char* node, const char* device) {
    TalosMotorRequest r{};
    EXPECT_EQ(talos_sim_hardware_motor_request(hw, node, device, &r), TALOS_OK);
    return r;
  };
  // The 0.25 goal left the still-closed switch 0.25 from home: latched.
  EXPECT_EQ(arm_state().fault, TALOS_POSITION_FAULT_SWITCH_STUCK);
  // The struct's homed, which no binding reads (Python asks
  // talos_position_mechanism_homed live), on its homed side; the reboot
  // below pins its unhomed side.
  EXPECT_EQ(arm_state().homed, 1);
  ASSERT_EQ(talos_sim_hardware_set_digital_input(hw, "arm", "home_sw", 0),
            TALOS_OK);
  arm_ctx.action = ArmCtx::Action::kClear;  // unlatched, no goal: neutral
  ASSERT_EQ(talos_sim_step(sim, 10 * kMs), TALOS_OK) << talos_last_error();
  EXPECT_EQ(arm_state().phase, TALOS_POSITION_PHASE_READY);
  EXPECT_EQ(request("arm", "arm").mode, TALOS_MODE_NEUTRAL);

  arm_ctx.action = ArmCtx::Action::kGoalUnits;  // 180 deg at 360 per rot
  // The flywheel's stator and supply currents differ, so a current_a
  // filled from the wrong one, or from nothing, shows.
  ASSERT_EQ(talos_sim_hardware_set_motor(hw, "shooter", "flywheel", 0.0, 0.0, 0,
                                         0, 25.0, 3.0, 12.5),
            TALOS_OK);
  ASSERT_EQ(talos_sim_step(sim, 10 * kMs), TALOS_OK) << talos_last_error();
  EXPECT_DOUBLE_EQ(arm_state().goal_rot, 0.5);
  EXPECT_EQ(request("arm", "arm").mode, TALOS_MODE_MOTION_MAGIC);
  EXPECT_DOUBLE_EQ(request("arm", "arm").demand, 0.5);
  EXPECT_DOUBLE_EQ(arm_state().position_units,
                   arm_state().position_rot * 360.0);
  TalosVelocityMechanismState shooter_state{};
  ASSERT_EQ(talos_velocity_mechanism_state(shooter, shooter_ctx.mech,
                                           &shooter_state, nullptr, 0),
            TALOS_OK);
  EXPECT_DOUBLE_EQ(shooter_state.goal_rps, 40.0);
  // The struct's current_a, which no binding reads (Python takes it from
  // state()'s message): the stator current, as the message carries it.
  EXPECT_DOUBLE_EQ(shooter_state.current_a, 12.5);
  EXPECT_EQ(request("shooter", "flywheel").mode, TALOS_MODE_VELOCITY);
  EXPECT_EQ(request("intake", "roller").mode, TALOS_MODE_VOLTAGE);
  EXPECT_DOUBLE_EQ(request("intake", "roller").demand, 6.0);  // intake_v

  arm_ctx.action = ArmCtx::Action::kHold;  // holds where it is
  ASSERT_EQ(talos_sim_step(sim, 10 * kMs), TALOS_OK) << talos_last_error();
  EXPECT_EQ(request("arm", "arm").mode, TALOS_MODE_MOTION_MAGIC);
  EXPECT_DOUBLE_EQ(request("arm", "arm").demand, arm_state().position_rot);
  EXPECT_TRUE(arm_state().driving);

  arm_ctx.action = ArmCtx::Action::kStop;
  shooter_ctx.stop = true;
  intake_ctx.stop = true;
  ASSERT_EQ(talos_sim_step(sim, 10 * kMs), TALOS_OK) << talos_last_error();
  EXPECT_EQ(request("arm", "arm").mode, TALOS_MODE_NEUTRAL);
  EXPECT_FALSE(arm_state().driving);
  EXPECT_DOUBLE_EQ(arm_state().goal_rot, 0.0);  // not driving a goal
  EXPECT_NEAR(arm_state().position_rot, 0.5, 1e-9);
  EXPECT_EQ(request("shooter", "flywheel").mode, TALOS_MODE_NEUTRAL);
  EXPECT_EQ(request("intake", "roller").mode, TALOS_MODE_NEUTRAL);
  TalosRollerWithSensorState intake_state{};
  ASSERT_EQ(
      talos_roller_with_sensor_state(intake, intake_ctx.mech, &intake_state),
      TALOS_OK);
  EXPECT_FALSE(intake_state.driving);

  ASSERT_EQ(talos_sim_hardware_set_digital_input(hw, "arm", "home_sw", 0),
            TALOS_OK);
  ASSERT_EQ(talos_sim_hardware_reset_device(hw, "arm", "arm"), TALOS_OK);
  arm_ctx.homed_before_after.clear();
  ASSERT_EQ(talos_sim_step(sim, 25 * kMs), TALOS_OK) << talos_last_error();
  bool saw_live_drop = false;
  for (const auto& [before, after] : arm_ctx.homed_before_after) {
    if (after == 0) {
      EXPECT_EQ(before, 0) << "homed must drop live before update()";
      saw_live_drop = true;
      break;
    }
  }
  EXPECT_TRUE(saw_live_drop);

  // Re-homed and driving a position goal, then a gateway reboot drops the
  // rezero: the same goal homes (homing_v) and sends no position demand
  // until the frame is set again.
  ASSERT_EQ(talos_sim_hardware_set_digital_input(hw, "arm", "home_sw", 1),
            TALOS_OK);
  arm_ctx.action = ArmCtx::Action::kGoalUnits;
  ASSERT_EQ(talos_sim_step(sim, 40 * kMs), TALOS_OK) << talos_last_error();
  ASSERT_EQ(talos_sim_hardware_set_digital_input(hw, "arm", "home_sw", 0),
            TALOS_OK);
  EXPECT_EQ(arm_state().fault, TALOS_POSITION_FAULT_SWITCH_STUCK);  // again
  arm_ctx.action = ArmCtx::Action::kClear;
  ASSERT_EQ(talos_sim_step(sim, 10 * kMs), TALOS_OK) << talos_last_error();
  arm_ctx.action = ArmCtx::Action::kGoalUnits;
  ASSERT_EQ(talos_sim_step(sim, 10 * kMs), TALOS_OK) << talos_last_error();
  ASSERT_EQ(request("arm", "arm").mode, TALOS_MODE_MOTION_MAGIC);
  ASSERT_EQ(talos_sim_hardware_reboot(hw), TALOS_OK);
  ASSERT_EQ(talos_sim_step(sim, 10 * kMs), TALOS_OK) << talos_last_error();
  EXPECT_EQ(arm_state().homed, 0);
  EXPECT_EQ(request("arm", "arm").mode, TALOS_MODE_VOLTAGE);
  EXPECT_DOUBLE_EQ(request("arm", "arm").demand, -1.0);  // homing_v

  talos_sim_hardware_destroy(hw);
  talos_sim_destroy(sim);
}

// Each mechanism's constructor opens its devices (a hardware request and its
// flush; PositionMechanism a Driver Station reader) before its parameter
// checks, so each config below fails after construction has begun.
constexpr const char* kFailingMechanismsToml = R"(
[robot]
period_us = 5000
command_timeout_us = 100000

[subsystems.roller.motors.wheel]
can_id = 9

[subsystems.arm.motors.arm]
can_id = 1
[subsystems.arm.arm]
tolerance_rot = -1.0

[subsystems.shooter.motors.flywheel]
can_id = 2
[subsystems.shooter.flywheel]
at_speed_exit_frac = 2.0

[subsystems.intake.motors.roller]
can_id = 3
[subsystems.intake.digital_inputs.beam]
dio = 1
[subsystems.intake.roller]
sensor = "beam"
eject_v = -6.0
eject_us = 100000
)";

using MechanismOpen = int64_t (*)(TalosNode*, const char*);

struct CatchingOpener {
  MechanismOpen open = nullptr;
  const char* name = nullptr;
  bool teleop_lane = false;  // also write roller's teleop lane, unarmed
  int64_t rc = 0;
  std::string error;
};

int32_t BuildCatchingOpener(TalosNode* node, void* user) {
  auto& c = *static_cast<CatchingOpener*>(user);
  c.rc = c.open(node, c.name);
  c.error = talos_last_error();
  if (c.teleop_lane &&
      talos_target_lane_open(node, "roller", "teleop", sizeof(float),
                             alignof(float), &kFloatSchema, -1) < 0) {
    return 1;
  }
  return 0;  // the caller carries on, as a Python node that catches does
}

// REQ-DEV-09: a mechanism whose construction threw after it began fails its
// node's start, naming the class and the error, even when the caller caught
// the error, since what it opened stays on the node; the caller sees the
// error as before. A caught refusal before construction (no name, an empty
// one) leaves the node to start.
TEST(NodeApiMechanisms, CaughtFailedOpenFailsTheNodesStart) {
  struct Case {
    const char* node;
    CatchingOpener opener;
    const char* class_name;
    const char* error;
  };
  const Case cases[] = {
      // A Driver Station reader writing an unarmed teleop lane: refused for
      // the mechanism, not for REQ-SAFE-14, which the node never asked for.
      {"arm",
       {&talos_position_mechanism_open, "arm", true},
       "PositionMechanism",
       "arm.tolerance_rot must be > 0"},
      {"shooter",
       {&talos_velocity_mechanism_open, "flywheel"},
       "VelocityMechanism",
       "flywheel.at_speed_exit_frac must be in (0, 1]"},
      {"intake",
       {&talos_roller_with_sensor_open, "roller"},
       "RollerWithSensor",
       "roller.intake_v"},
  };
  for (const Case& c : cases) {
    SCOPED_TRACE(c.class_name);
    TalosSim* sim = talos_sim_from_toml(kFailingMechanismsToml);
    ASSERT_NE(sim, nullptr) << talos_last_error();
    CatchingOpener opener = c.opener;
    EXPECT_EQ(talos_sim_add(sim, c.node, &BuildCatchingOpener, &opener),
              nullptr);
    const std::string refused = talos_last_error();
    EXPECT_NE(refused.find(std::string{"mechanism "} + c.class_name),
              std::string::npos)
        << refused;
    EXPECT_EQ(refused.find("hosted C++ class"), std::string::npos) << refused;
    EXPECT_NE(refused.find(c.error), std::string::npos) << refused;
    EXPECT_EQ(refused.find("REQ-SAFE-14"), std::string::npos) << refused;
    EXPECT_EQ(opener.rc, -1);
    EXPECT_NE(opener.error.find(c.error), std::string::npos) << opener.error;
    talos_sim_destroy(sim);

    for (const char* refusal : {static_cast<const char*>(nullptr), ""}) {
      TalosSim* usable = talos_sim_from_toml(kFailingMechanismsToml);
      ASSERT_NE(usable, nullptr) << talos_last_error();
      CatchingOpener before = c.opener;
      before.name = refusal;
      before.teleop_lane = false;
      EXPECT_NE(talos_sim_add(usable, c.node, &BuildCatchingOpener, &before),
                nullptr)
          << talos_last_error();
      EXPECT_EQ(before.rc, -1);
      EXPECT_EQ(talos_sim_step(usable, 10 * kMs), TALOS_OK)
          << talos_last_error();
      talos_sim_destroy(usable);
    }
  }
}

// REQ-DEV-09: the standalone run's --describe constructs the node as a run
// does, so the same caught failure fails it, naming the class.
TEST(NodeApiMechanisms, CaughtFailedOpenFailsTheNodesDescribe) {
  const char* tmp = std::getenv("TEST_TMPDIR");
  ASSERT_NE(tmp, nullptr);
  const std::string config = std::string{tmp} + "/failing_mechanisms.toml";
  std::ofstream{config} << kFailingMechanismsToml;
  CatchingOpener opener{&talos_position_mechanism_open, "arm", true};
  std::string prog = "arm";
  std::string describe = "--describe";
  std::string flag = "--config";
  std::string path = config;
  char* argv[] = {prog.data(), describe.data(), flag.data(), path.data()};
  ::testing::internal::CaptureStdout();
  ::testing::internal::CaptureStderr();
  const int32_t rc = talos_run(4, argv, "arm", "//talOS/node_api:arm",
                               &BuildCatchingOpener, &opener);
  const std::string out = ::testing::internal::GetCapturedStdout() +
                          ::testing::internal::GetCapturedStderr() +
                          talos_last_error();
  EXPECT_NE(rc, 0) << out;
  EXPECT_NE(out.find("mechanism PositionMechanism"), std::string::npos) << out;
  EXPECT_EQ(out.find("hosted C++ class"), std::string::npos) << out;
  EXPECT_NE(out.find("arm.tolerance_rot must be > 0"), std::string::npos)
      << out;
}

// REQ-DEV-03, REQ-CONTRACT-14: talos_dynamic_actions_open poisons the hosted
// node via FailHostedNode when Stage-4 registration throws after mutating the
// node, while pre-Stage-4 validation errors leave the node usable.
TEST(NodeApiDynamicActions,
     CaughtStage4FailurePoisonsNodeWhileValidationLeavesItUsable) {
  constexpr const char* kToml = R"(
[robot]
period_us = 10000
command_timeout_us = 100000

[subsystems.dummy.motors.unused]
can_id = 1

[subsystems.roller]
[subsystems.planner]
)";
  constexpr const char* kValidRollerSpec =
      R"([{"name":"spin","subsystem":"roller","defaults":{"feedforward_v":0.0},"target":{"velocity_rps":50.0}}])";

  const talos::schema::Identity env =
      talos::schema::Envelope(talos::schema::Of<control::VelocityTarget>());
  const TalosSchema env_schema{env.name.c_str(), env.hash, env.bfbs.data(),
                               static_cast<uint32_t>(env.bfbs.size())};
  const uint32_t env_bytes = static_cast<uint32_t>(
      talos::schema::kEnvelopeHeaderBytes + sizeof(control::VelocityTarget));

  struct StubCtx {
    const TalosSchema* schema;
    uint32_t bytes;
  } stub_ctx{&env_schema, env_bytes};

  auto build_stub_roller = [](TalosNode* node, void* user) -> int32_t {
    const auto& ctx = *static_cast<const StubCtx*>(user);
    // Subscribe directly to the target lane without opening DriverStation, so
    // the test can trigger a Stage-4 throw inside TargetAccess::open_lane
    // after add_target_lane_publisher has already mutated `planner`.
    return talos_node_subscribe(node, "/roller/target/auto", ctx.bytes,
                                ctx.schema, 1, TALOS_WAKE_ON_PUBLISH, nullptr,
                                nullptr) >= 0
               ? 0
               : 1;
  };

  struct CatchingActionsOpener {
    const char* specs_json = nullptr;
    int64_t rc = 0;
    std::string error;
  };
  auto build_catching = [](TalosNode* node, void* user) -> int32_t {
    auto& c = *static_cast<CatchingActionsOpener*>(user);
    c.rc = talos_dynamic_actions_open(node, c.specs_json);
    c.error = talos_last_error();
    return 0;  // Caller ignores the error and lets the node try to start.
  };

  // Stage-4 mid-registration throw: /hw/state/driver_station has a mismatched
  // channel size, so TargetAccess::open_lane registers the /roller/target/auto
  // publisher first and then throws when attaching the internal DriverStation.
  {
    TalosSim* sim = talos_sim_from_toml(kToml);
    ASSERT_NE(sim, nullptr) << talos_last_error();
    ASSERT_NE(talos_sim_add(sim, "roller", build_stub_roller, &stub_ctx),
              nullptr)
        << talos_last_error();
    const uint32_t bad_ds_payload = 0;
    ASSERT_EQ(talos_sim_publish_raw(sim, "/hw/state/driver_station",
                                    &bad_ds_payload, sizeof bad_ds_payload),
              TALOS_OK);

    CatchingActionsOpener opener{kValidRollerSpec};
    EXPECT_EQ(talos_sim_add(sim, "planner", build_catching, &opener), nullptr);
    const std::string start_err = talos_last_error();
    EXPECT_EQ(opener.rc, -1);
    EXPECT_NE(opener.error.find("two different message sizes"),
              std::string::npos)
        << opener.error;
    EXPECT_NE(start_err.find("DynamicActions"), std::string::npos) << start_err;
    EXPECT_NE(start_err.find("two different message sizes"), std::string::npos)
        << start_err;
    talos_sim_destroy(sim);
  }

  // Pre-Stage-4 validation errors never register endpoints, so catching them
  // leaves the node usable and able to start and step.
  const char* const kPreStage4BadSpecs[] = {
      "{",
      R"([{"name":"dup","subsystem":"roller","source":"teleop","source":"auto","defaults":{"feedforward_v":0.0},"target":{"velocity_rps":10.0}}])",
      R"([{"name":"missing_ff","subsystem":"roller","target":{"velocity_rps":10.0}}])",
      R"([{"name":"teleop","subsystem":"roller","source":"teleop","defaults":{"feedforward_v":0.0},"target":{"velocity_rps":10.0}}])",
      R"([{"name":"ghost","subsystem":"ghost","defaults":{"feedforward_v":0.0},"target":{"velocity_rps":10.0}}])",
  };
  for (const char* bad_json : kPreStage4BadSpecs) {
    SCOPED_TRACE(bad_json);
    TalosSim* usable = talos_sim_from_toml(kToml);
    ASSERT_NE(usable, nullptr) << talos_last_error();
    ASSERT_NE(talos_sim_add(usable, "roller", build_stub_roller, &stub_ctx),
              nullptr)
        << talos_last_error();
    CatchingActionsOpener opener{bad_json};
    EXPECT_NE(talos_sim_add(usable, "planner", build_catching, &opener),
              nullptr)
        << talos_last_error();
    EXPECT_EQ(opener.rc, -1);
    EXPECT_FALSE(opener.error.empty());
    EXPECT_EQ(talos_sim_step(usable, 10 * kMs), TALOS_OK) << talos_last_error();
    talos_sim_destroy(usable);
  }
}

// REQ-DEV-03, REQ-SAFE-14: duplicate keys in any JSON object of specs_json
// fail closed rather than silently taking the last value (e.g. overwriting
// "source":"teleop" with "source":"auto").
TEST(NodeApiDynamicActions, RejectsDuplicateJsonKeys) {
  constexpr const char* kToml = R"(
[robot]
period_us = 10000
command_timeout_us = 100000

[subsystems.dummy.motors.unused]
can_id = 1

[subsystems.roller]
[subsystems.planner]
)";
  const talos::schema::Identity tgt =
      talos::schema::Of<control::VelocityTarget>();
  const TalosSchema tgt_schema{tgt.name.c_str(), tgt.hash, tgt.bfbs.data(),
                               static_cast<uint32_t>(tgt.bfbs.size())};
  const talos::schema::Identity st =
      talos::schema::Of<control::VelocityState>();
  const TalosSchema st_schema{st.name.c_str(), st.hash, st.bfbs.data(),
                              static_cast<uint32_t>(st.bfbs.size())};
  struct RollerSchemas {
    const TalosSchema* tgt;
    const TalosSchema* st;
  } schemas{&tgt_schema, &st_schema};

  auto build_roller = [](TalosNode* node, void* user) -> int32_t {
    const auto& s = *static_cast<const RollerSchemas*>(user);
    if (talos_target_open(node, sizeof(control::VelocityTarget),
                          alignof(control::VelocityTarget), s.tgt) < 0) {
      return 1;
    }
    return talos_node_publish(node, "state", sizeof(control::VelocityState),
                              s.st) >= 0
               ? 0
               : 1;
  };

  const std::pair<const char*, const char*> kDuplicateCases[] = {
      {"source",
       R"([{"name":"spin","subsystem":"roller","source":"teleop","source":"auto","defaults":{"feedforward_v":0.0},"target":{"velocity_rps":50.0}}])"},
      {"velocity_rps",
       R"([{"name":"spin","subsystem":"roller","defaults":{"feedforward_v":0.0},"target":{"velocity_rps":10.0,"velocity_rps":50.0}}])"},
      {"feedforward_v",
       R"([{"name":"spin","subsystem":"roller","defaults":{"feedforward_v":0.0,"feedforward_v":1.0},"target":{"velocity_rps":50.0}}])"},
      {"op",
       R"([{"name":"spin","subsystem":"roller","defaults":{"feedforward_v":0.0},"target":{"velocity_rps":50.0},"until":{"field":"velocity_rps","op":"equals","op":"at_least","value":40.0}}])"},
      {"",
       R"([{"name":"spin","subsystem":"roller","defaults":{"feedforward_v":0.0},"target":{"":1.0,"":2.0}}])"},
  };

  struct JsonPayload {
    const char* json;
  };
  auto open_payload = [](TalosNode* node, void* user) -> int32_t {
    return talos_dynamic_actions_open(
               node, static_cast<const JsonPayload*>(user)->json) >= 0
               ? 0
               : 1;
  };

  for (const auto& [dup_key, json] : kDuplicateCases) {
    SCOPED_TRACE(json);
    TalosSim* sim = talos_sim_from_toml(kToml);
    ASSERT_NE(sim, nullptr) << talos_last_error();
    ASSERT_NE(talos_sim_add(sim, "roller", build_roller, &schemas), nullptr)
        << talos_last_error();
    JsonPayload payload{json};
    EXPECT_EQ(talos_sim_add(sim, "planner", open_payload, &payload), nullptr);
    const std::string err = talos_last_error();
    EXPECT_NE(err.find("duplicate key"), std::string::npos) << err;
    EXPECT_NE(err.find(std::string{"'"} + dup_key + "'"), std::string::npos)
        << err;
    talos_sim_destroy(sim);
  }

  // Distinct sibling objects repeating the same keys remain accepted.
  TalosSim* ok_sim = talos_sim_from_toml(kToml);
  ASSERT_NE(ok_sim, nullptr) << talos_last_error();
  ASSERT_NE(talos_sim_add(ok_sim, "roller", build_roller, &schemas), nullptr)
      << talos_last_error();
  JsonPayload valid_two{
      R"([{"name":"fast","subsystem":"roller","defaults":{"feedforward_v":0.0,"velocity_rps":0.0},"target":{"velocity_rps":50.0}},)"
      R"({"name":"slow","subsystem":"roller","defaults":{"feedforward_v":0.0,"velocity_rps":0.0},"target":{"velocity_rps":20.0}}])"};
  EXPECT_NE(talos_sim_add(ok_sim, "planner", open_payload, &valid_two), nullptr)
      << talos_last_error();
  talos_sim_destroy(ok_sim);
}

// REQ-DEV-03, REQ-CONTRACT-14: talos_dynamic_actions_open refuses empty specs
// inside update() (construction-only registration).
TEST(NodeApiDynamicActions, EmptySpecsRefusedInsideUpdate) {
  struct LateCtx {
    TalosNode* node = nullptr;
    bool ran = false;
    int64_t rc = 0;
    std::string error;
  } ctx;

  auto build = [](TalosNode* node, void* user) -> int32_t {
    auto& c = *static_cast<LateCtx*>(user);
    c.node = node;
    return talos_node_set_update(
        node,
        [](void* u) -> int32_t {
          auto& self = *static_cast<LateCtx*>(u);
          if (self.ran) return 0;
          self.ran = true;
          self.rc = talos_dynamic_actions_open(self.node, "[]");
          self.error = talos_last_error();
          return 0;
        },
        user);
  };

  TalosSim* sim = talos_sim_from_toml(kRobotToml);
  ASSERT_NE(sim, nullptr) << talos_last_error();
  ASSERT_NE(talos_sim_add(sim, "relay", build, &ctx), nullptr)
      << talos_last_error();
  ASSERT_EQ(talos_sim_step(sim, 20 * kMs), TALOS_OK) << talos_last_error();
  EXPECT_TRUE(ctx.ran);
  EXPECT_EQ(ctx.rc, -1);
  EXPECT_NE(ctx.error.find("constructor"), std::string::npos) << ctx.error;
  talos_sim_destroy(sim);
}

}  // namespace
