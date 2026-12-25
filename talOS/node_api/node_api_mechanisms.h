#pragma once

// DynamicActions and reusable mechanism C ABI declarations
// (included by talOS/node_api/node_api.h).

#include "talOS/node_api/node_api_core.h"

#ifdef __cplusplus
extern "C" {
#endif

// --- dynamic actions (talos::DynamicActions) -------------------------------
//
// Declarative target-lane actions and `until` watches, configured from a JSON
// array of action objects and bound against DeclaredGraph at construction.
// Opened while the factory runs; lives as long as the node.

enum {  // talos::DynamicCompareOp
  TALOS_DYNAMIC_COMPARE_EQUALS = 0,
  TALOS_DYNAMIC_COMPARE_NOT_EQUALS = 1,
  TALOS_DYNAMIC_COMPARE_AT_LEAST = 2,
  TALOS_DYNAMIC_COMPARE_AT_MOST = 3,
};

// Opens DynamicActions on `node` from JSON specs [{"name", "subsystem",
// "source"?, "target": {...}, "defaults"?: {...}, "until"?: {...}}]. Refuses
// duplicate keys. Returns handle index (>= 0) or -1 on error.
int64_t talos_dynamic_actions_open(TalosNode* node, const char* specs_json);
// 1 once bound against a non-null DeclaredGraph, 0 in Pass 1 or empty,
// TALOS_ERR on error.
int32_t talos_dynamic_actions_bound(const TalosNode* node, int64_t index);
// Action / lane counts (>= 0), or -1 on error.
int64_t talos_dynamic_actions_action_count(const TalosNode* node,
                                           int64_t index);
int64_t talos_dynamic_actions_lane_count(const TalosNode* node, int64_t index);
// Lane index (>= 0) for `action_index`, or -1 on invalid handle or
// out-of-range action_index.
int64_t talos_dynamic_actions_lane_of(const TalosNode* node, int64_t index,
                                      int64_t action_index);
// Finds an action by name: returns 1 with *out_action_index set, 0 if absent,
// TALOS_ERR on error.
int32_t talos_dynamic_actions_find_action(const TalosNode* node, int64_t index,
                                          const char* name,
                                          int64_t* out_action_index);
// Finds a lane by (subsystem, source): returns 1 with *out_lane_index set,
// 0 if absent, TALOS_ERR on error.
int32_t talos_dynamic_actions_find_lane(const TalosNode* node, int64_t index,
                                        const char* subsystem,
                                        const char* source,
                                        int64_t* out_lane_index);
// Per-tick operations (allocation-free in steady state): return 1 on
// sent/released/true, 0 when unbound, out of range, dropped or false, and
// TALOS_ERR on invalid handle or negative index.
int32_t talos_dynamic_actions_send(TalosNode* node, int64_t index,
                                   int64_t action_index);
int32_t talos_dynamic_actions_release_lane(TalosNode* node, int64_t index,
                                           int64_t lane_index);
int32_t talos_dynamic_actions_release_action(TalosNode* node, int64_t index,
                                             int64_t action_index);
int32_t talos_dynamic_actions_release_all(TalosNode* node, int64_t index);
int32_t talos_dynamic_actions_has_until(const TalosNode* node, int64_t index,
                                        int64_t action_index);
int32_t talos_dynamic_actions_until_fresh(const TalosNode* node, int64_t index,
                                          int64_t action_index);
int32_t talos_dynamic_actions_until_satisfied(const TalosNode* node,
                                              int64_t index,
                                              int64_t action_index);

// --- mechanisms (talOS/mechanisms) -----------------------------------------
// PositionMechanism, VelocityMechanism and RollerWithSensor opened by name in
// the factory; requests/update fail outside update(); *_state fills getters
// and optional control::PositionState/VelocityState `message`.

enum {  // talos::mechanisms::PositionPhase
  TALOS_POSITION_PHASE_UNHOMED = 0,
  TALOS_POSITION_PHASE_HOMING = 1,
  TALOS_POSITION_PHASE_READY = 2,
  TALOS_POSITION_PHASE_MOVING = 3,
  TALOS_POSITION_PHASE_AT_GOAL = 4,
  TALOS_POSITION_PHASE_FAULTED = 5,
};
enum {  // talos::mechanisms::PositionFault
  TALOS_POSITION_FAULT_NONE = 0,
  TALOS_POSITION_FAULT_HOMING_TIMEOUT = 1,
  TALOS_POSITION_FAULT_HOMING_STALL = 2,
  TALOS_POSITION_FAULT_SWITCH_STUCK = 3,
  TALOS_POSITION_FAULT_STALL = 4,
  TALOS_POSITION_FAULT_MOVE_TIMEOUT = 5,
};
enum {  // talos::mechanisms::VelocityPhase
  TALOS_VELOCITY_PHASE_STOPPED = 0,
  TALOS_VELOCITY_PHASE_SPINNING_UP = 1,
  TALOS_VELOCITY_PHASE_AT_SPEED = 2,
};
enum {  // talos::mechanisms::RollerCommand
  TALOS_ROLLER_COMMAND_IDLE = 0,
  TALOS_ROLLER_COMMAND_INTAKE = 1,
  TALOS_ROLLER_COMMAND_EJECT = 2,
  TALOS_ROLLER_COMMAND_FEED = 3,
};
enum {  // talos::mechanisms::RollerPhase
  TALOS_ROLLER_PHASE_IDLE = 0,
  TALOS_ROLLER_PHASE_INTAKING = 1,
  TALOS_ROLLER_PHASE_HOLDING = 2,
  TALOS_ROLLER_PHASE_EJECTING = 3,
  TALOS_ROLLER_PHASE_FEEDING = 4,
};

typedef struct TalosPositionMechanismState {
  int32_t phase;  // TALOS_POSITION_PHASE_*
  int32_t fault;  // TALOS_POSITION_FAULT_*
  int32_t homed;  // Retained for C ABI callers (Python calls _homed() live).
  int32_t at_goal;
  int32_t driving;
  int32_t connected;
  double position_rot;
  double position_units;
  double velocity_rps;
  double goal_rot;
  double gravity_v;
  double tolerance_rot;
  double travel_per_rot_m;  // 0 when the config sets none
} TalosPositionMechanismState;
int64_t talos_position_mechanism_open(TalosNode* node, const char* name);
int32_t talos_position_mechanism_set_goal(TalosNode* node, int64_t index,
                                          double position_rot,
                                          double feedforward_v);
int32_t talos_position_mechanism_set_goal_units(TalosNode* node, int64_t index,
                                                double position_units,
                                                double feedforward_v);
int32_t talos_position_mechanism_hold(TalosNode* node, int64_t index,
                                      double feedforward_v);
int32_t talos_position_mechanism_stop(TalosNode* node, int64_t index);
int32_t talos_position_mechanism_update(TalosNode* node, int64_t index);
int32_t talos_position_mechanism_clear_fault(TalosNode* node, int64_t index);
// PositionMechanism::homed() live (queries the motor's current zero state even
// before update() runs on a post-reset tick): 1 homed, 0 unhomed, TALOS_ERR.
int32_t talos_position_mechanism_homed(TalosNode* node, int64_t index);
int32_t talos_position_mechanism_state(TalosNode* node, int64_t index,
                                       TalosPositionMechanismState* out,
                                       void* message, uint32_t message_size);

// current_a is VelocityMechanism::state()'s (stator amps), retained for C ABI
// callers (Python reads it from VelocityState).
typedef struct TalosVelocityMechanismState {
  int32_t phase;  // TALOS_VELOCITY_PHASE_*
  int32_t at_speed;
  int32_t driving;
  int32_t connected;
  double velocity_rps;
  double goal_rps;
  double commanded_rps;
  double current_a;
} TalosVelocityMechanismState;
int64_t talos_velocity_mechanism_open(TalosNode* node, const char* name);
int32_t talos_velocity_mechanism_set_goal(TalosNode* node, int64_t index,
                                          double velocity_rps,
                                          double feedforward_v);
int32_t talos_velocity_mechanism_stop(TalosNode* node, int64_t index);
int32_t talos_velocity_mechanism_update(TalosNode* node, int64_t index);
int32_t talos_velocity_mechanism_state(TalosNode* node, int64_t index,
                                       TalosVelocityMechanismState* out,
                                       void* message, uint32_t message_size);

typedef struct TalosRollerWithSensorState {
  int32_t phase;  // TALOS_ROLLER_PHASE_*
  int32_t has_piece;
  int32_t sensor_connected;
  int32_t driving;
  double output_v;
} TalosRollerWithSensorState;
int64_t talos_roller_with_sensor_open(TalosNode* node, const char* name);
// `command` is a TALOS_ROLLER_COMMAND_*; another value is an error.
int32_t talos_roller_with_sensor_set_goal(TalosNode* node, int64_t index,
                                          int32_t command);
int32_t talos_roller_with_sensor_stop(TalosNode* node, int64_t index);
int32_t talos_roller_with_sensor_update(TalosNode* node, int64_t index);
int32_t talos_roller_with_sensor_state(TalosNode* node, int64_t index,
                                       TalosRollerWithSensorState* out);

#ifdef __cplusplus
}  // extern "C"
#endif
