#pragma once

// talOS node_api: the C door into talos::Node, the devices layer and the test
// harness, for nodes written in other languages (the Python `talos` package,
// talOS/python). Each entry point wraps one C++ operation 1:1; no transport,
// gating or describe logic lives on the far side, and no codec but the
// message struct codec (talos._messages), which reads each struct's layout
// from its .bfbs schema and encodes the bytes flatc's C++ does
// (REQ-CONTRACT-15).
//
//   libtalos_node.so          node + devices + talos_run
//   libtalos_node_testing.so  all of the above, plus the Sim / SimHardware
//                             section (testonly)
//
// Rules:
//   - talos_abi_version() changes whenever the exported surface does; a
//     caller refuses a library whose version differs from its own.
//   - No exception crosses this boundary. Failures return TALOS_ERR (or NULL,
//     or a negative index) with the message in talos_last_error().
//   - A callback returns 0 on success. Any other value makes the C++ side
//     throw, which unwinds to the entry point that ran the callback (a
//     talos_sim_* call, or talos_run, which then exits non-zero). The caller
//     keeps its own copy of what went wrong.
//   - Durations and times are integer nanoseconds.

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define TALOS_NODE_ABI_VERSION 43u

enum {
  TALOS_OK = 0,
  TALOS_ERR = -1,
};

typedef struct TalosNode TalosNode;  // a talos::Node
typedef struct TalosSim TalosSim;    // a talos::testing::Sim
typedef struct TalosSimHardware TalosSimHardware;

typedef int32_t (*TalosCallback)(void* user);
typedef int32_t (*TalosMessageCallback)(const void* data, uint32_t size,
                                        void* user);
// Builds the user's object on `node` (subscribing, publishing, taking
// handles, calling talos_node_set_update).
typedef int32_t (*TalosFactory)(TalosNode* node, void* user);

// A message type's schema identity (talOS/schema/identity.h): Python's
// <Struct>.TALOS_SCHEMA_NAME, TALOS_SCHEMA_HASH and TALOS_SCHEMA_BFBS, as
// C++'s talos::Descriptor<M>. The bytes are copied during the call.
typedef struct TalosSchema {
  const char* name;
  uint64_t hash;
  const void* bfbs;
  uint32_t bfbs_size;
} TalosSchema;

uint32_t talos_abi_version(void);
// Last error on this thread: set by the call that failed, empty after one
// that succeeded, so it tells a failure from a failure value that is also a
// valid result (talos_state_machine_state's 0). Valid until the next call.
// Never NULL.
const char* talos_last_error(void);

// --- running a node ------------------------------------------------------

// talos::Run for a node built by `factory`: flags (--sim --describe --log
// --session-id --config --replay --duration-s), describe, replay, logging.
// Returns the process exit code.
int32_t talos_run(int32_t argc, char** argv, const char* node_name,
                  const char* node_target, TalosFactory factory, void* user);

// --- node ----------------------------------------------------------------

const char* talos_node_name(const TalosNode* node);
int32_t talos_node_simulation(const TalosNode* node);
// 1 while the node is built to answer --describe (Node::describing()).
int32_t talos_node_describing(const TalosNode* node);
int64_t talos_node_now_ns(const TalosNode* node);
uint64_t talos_node_tick(const TalosNode* node);
// The update() index state machines stamp a transition with.
uint64_t talos_node_next_update(const TalosNode* node);
int64_t talos_node_period_ns(const TalosNode* node);
const char* talos_node_config_path(const TalosNode* node);
// The session output directory (the parent of --log), or NULL when there is
// none: without --log (tests), and under --describe, --replay and
// --replay-inputs with or without it. The pointer is valid until the next
// talos_node_session_dir call on this thread.
const char* talos_node_session_dir(const TalosNode* node);
// Copies this subsystem's [trajectories] entry `name`, as an absolute path
// (talos::Node::trajectory_path), NUL-terminated into `out`. TALOS_ERR, with
// `out` untouched, when the config does not declare `name` (the error names
// the node, subsystem and key) or when the path and its NUL do not fit in
// `out_size` bytes (the error gives the size needed); never truncates.
int32_t talos_node_trajectory_path(const TalosNode* node, const char* name,
                                   char* out, uint32_t out_size);

// Parameter kinds. ANY takes the key's own type; LIST takes an array of
// either element kind (an empty array reports DOUBLE_LIST).
enum {
  TALOS_PARAM_ANY = 0,
  TALOS_PARAM_BOOL = 1,
  TALOS_PARAM_INT = 2,
  TALOS_PARAM_DOUBLE = 3,
  TALOS_PARAM_STRING = 4,
  TALOS_PARAM_STRING_LIST = 5,
  TALOS_PARAM_DOUBLE_LIST = 6,
  TALOS_PARAM_LIST = 7,
};
// The pointers are valid until the next talos_node_param call on this thread.
typedef struct TalosParam {
  int32_t kind;  // what was found
  int32_t boolean;
  int64_t integer;
  double number;
  const char* string;
  uint64_t count;              // elements of a list kind
  const double* numbers;       // DOUBLE_LIST: `count` values
  const char* const* strings;  // STRING_LIST: `count` strings
} TalosParam;
// A key of this node's subsystem table as `kind`. Returns 1 when found, 0
// when absent and not `required`, TALOS_ERR when absent and required or of
// the wrong type (the error names the node and key, and for a list the
// offending element's index and type).
int32_t talos_node_param(const TalosNode* node, const char* key, int32_t kind,
                         int32_t required, TalosParam* out);
// talos_node_param on another subsystem's table (talos::Node::param_of):
// only while the factory runs; a subsystem the config lacks is TALOS_ERR
// whether or not the key is `required`.
int32_t talos_node_param_of(const TalosNode* node, const char* subsystem,
                            const char* key, int32_t kind, int32_t required,
                            TalosParam* out);

// Registration: call while the factory runs. Indexes are >= 0; -1 is an
// error. `schema` names the message type; the topic refuses another.
// No on_message: each drain keeps only the newest message, counting skipped
// messages as dropped. With on_message: sequence delivery, capped at 64
// messages per topic per drain, and `wake` (talos::Wake) says when:
// TALOS_WAKE_ON_PUBLISH makes each publication wake the node to run it;
// TALOS_WAKE_AT_DRAIN wakes nothing and delivers at the node's next drain.
// `wake` is ignored without on_message; another value is an error. Both
// kinds measure freshness from publication.
enum {  // talos::Wake
  TALOS_WAKE_ON_PUBLISH = 0,
  TALOS_WAKE_AT_DRAIN = 1,
};
int64_t talos_node_subscribe(TalosNode* node, const char* topic,
                             uint32_t message_bytes, const TalosSchema* schema,
                             int32_t optional, int32_t wake,
                             TalosMessageCallback on_message, void* user);
int64_t talos_node_publish(TalosNode* node, const char* topic,
                           uint32_t message_bytes, const TalosSchema* schema);
int64_t talos_node_publish_bytes(TalosNode* node, const char* topic,
                                 uint32_t max_bytes, uint32_t slots,
                                 int32_t drop_newest, int32_t external);
int32_t talos_node_every(TalosNode* node, int64_t period_ns, TalosCallback fn,
                         void* user);
// The update() the framework calls every period. --describe then reports the
// node's update as one through the C ABI ("abi_update"), which the launcher
// holds to its Python actuator period rule.
int32_t talos_node_set_update(TalosNode* node, TalosCallback fn, void* user);

// Subscription `index`: the latest message (zeros until the first), ...
const void* talos_subscription_value(const TalosNode* node, int64_t index);
int32_t talos_subscription_has_value(const TalosNode* node, int64_t index);
// Consumer now minus writer publication time, in ns; INT64_MAX before the
// first.
int64_t talos_subscription_age_ns(const TalosNode* node, int64_t index);
// max_age_ns < 0: [robot] command_timeout_us.
int32_t talos_subscription_fresh(const TalosNode* node, int64_t index,
                                 int64_t max_age_ns);
int32_t talos_subscription_updated(const TalosNode* node, int64_t index);
// Returns 1 sent, 0 dropped by the transport, TALOS_ERR.
int32_t talos_publisher_send(TalosNode* node, int64_t index, const void* data,
                             uint32_t size);
// Returns 1 sent, 0 dropped or longer than max_bytes, TALOS_ERR.
int32_t talos_byte_publisher_send(TalosNode* node, int64_t index,
                                  const void* data, uint32_t size);

// StateMachine `index`, created with an integer initial state.
int64_t talos_state_machine_create(TalosNode* node, int64_t initial);
int64_t talos_state_machine_state(const TalosNode* node, int64_t index);
int64_t talos_state_machine_previous(const TalosNode* node, int64_t index);
int32_t talos_state_machine_go(TalosNode* node, int64_t index, int64_t next);
int64_t talos_state_machine_time_in_state_ns(const TalosNode* node,
                                             int64_t index);
int32_t talos_state_machine_just_entered(const TalosNode* node, int64_t index);

// --- devices -------------------------------------------------------------

enum {  // talos::detail::DeviceKind
  TALOS_DEVICE_MOTOR = 0,
  TALOS_DEVICE_CANCODER = 1,
  TALOS_DEVICE_GYRO = 2,
  TALOS_DEVICE_DIGITAL_INPUT = 3,
  TALOS_DEVICE_DIGITAL_OUTPUT = 4,
  TALOS_DEVICE_ANALOG_INPUT = 5,
  TALOS_DEVICE_ENCODER = 6,
  TALOS_DEVICE_PWM = 7,
};
enum {  // talos::hardware::Mode
  TALOS_MODE_NEUTRAL = 0,
  TALOS_MODE_DUTY_CYCLE = 1,
  TALOS_MODE_VOLTAGE = 2,
  TALOS_MODE_VELOCITY = 3,
  TALOS_MODE_POSITION = 4,
  TALOS_MODE_MOTION_MAGIC = 5,
  TALOS_MODE_TORQUE_CURRENT = 6,  // stator amperes; ff_volts 0, slot 0
};

// A device of this node's subsystem, by its config key ([motors.roller] is
// "roller"). Returns its index, or -1 naming the device in the error.
int64_t talos_device(TalosNode* node, int32_t kind, const char* name);
int32_t talos_robot_enabled(TalosNode* node);
// AllowUntargetedOutputs (talOS/devices/devices.h). Call while the factory
// runs: TALOS_OK, or TALOS_ERR after it returned.
int32_t talos_allow_untargeted_outputs(TalosNode* node);
// HardwareLink::sample_time: the node-clock time (ns) at which the gateway
// sampled the latest accepted hardware state. Returns 1 with *out_ns set, 0
// when there is none (no fresh state, or the bridge's clock mapping for its
// gateway boot has not converged), TALOS_ERR on error.
int32_t talos_hardware_sample_time(TalosNode* node, int64_t* out_ns);
// HardwareLink::fresh: 1 when an accepted hardware state has arrived and
// is younger than max_age_ns (or [robot] command_timeout_us when
// max_age_ns < 0), 0 when stale or absent, TALOS_ERR on error.
int32_t talos_hardware_fresh(TalosNode* node, int64_t max_age_ns);
// HardwareLink::age: 1 with *out_ns set to the age (ns) of the latest
// accepted hardware state, 0 when none has arrived, TALOS_ERR on error.
int32_t talos_hardware_age(TalosNode* node, int64_t* out_ns);
// HardwareLink::output_interruptions: TALOS_OK with *out set to how many
// times this node's outputs may have gone neutral whatever it requested
// (talOS/devices/devices.h), TALOS_ERR on error.
int32_t talos_hardware_output_interruptions(TalosNode* node, uint64_t* out);

// One motor command for the flush after this update() (Motor::set_* /
// stop). TALOS_MODE_TORQUE_CURRENT is Motor::set_torque_current: it fails,
// naming the motor and the key, unless the motor's config allows the mode.
// A nonzero ff_volts in a mode that carries no feedforward (neutral, duty
// cycle, voltage, torque current) fails with TALOS_ERR, the motor unset.
// Like talos_digital_output_set and talos_pwm_set, it fails (naming the
// device) outside the node's update() callback: the flush sends neutral for
// every output that update() did not set.
int32_t talos_motor_set(TalosNode* node, int64_t index, int32_t mode,
                        double demand, double ff_volts, int32_t slot);
// Monotonic per-device count of adjusted/neutralized motor setter calls.
int32_t talos_motor_clamped_count(TalosNode* node, int64_t index,
                                  uint64_t* out);
// Motor::hardware_index: the motor's slot index in configured motor order
// (0..kMaxMotors-1, the bit position in /hw/status motor_fault_mask), or
// TALOS_ERR (-1) on error.
int32_t talos_motor_hardware_index(TalosNode* node, int64_t index);
// Node-shared software offsets; ignored for disconnected/non-finite samples,
// a motor position older than RezeroAgeBound (devices.h), or non-finite
// inputs. Motor goals translate to hardware coordinates before
// applying configured soft limits, which remain in the hardware frame.
int32_t talos_motor_rezero(TalosNode* node, int64_t index, double position_rot);
int32_t talos_gyro_rezero(TalosNode* node, int64_t index, double yaw_rot);
// Motor::zeroed / Gyro::zeroed: 1 while a rezero holds, 0 before one takes
// and after one was dropped (a gateway boot change, a reset masking this
// device in the next gateway State, or any reset across a sequence gap),
// TALOS_ERR on error. A dropped motor zero holds position and motion-magic
// demands neutral until talos_motor_rezero.
int32_t talos_motor_zeroed(TalosNode* node, int64_t index);
int32_t talos_gyro_zeroed(TalosNode* node, int64_t index);
int32_t talos_digital_output_set(TalosNode* node, int64_t index, int32_t value);
// PwmOutput::set: a pulse for `output`, clamped to [-1, 1]; 0 is the 1.5 ms
// centre pulse, and a non-finite output sends no pulse.
int32_t talos_pwm_set(TalosNode* node, int64_t index, double output);
// PwmOutput::stop: no pulse in this tick's flush. Fails (naming the device)
// outside the node's update() callback, like talos_pwm_set.
int32_t talos_pwm_stop(TalosNode* node, int64_t index);

// The latched feedback of device `index`, zeros (valid == 0) until an
// accepted hardware state carries it. Fields a kind lacks stay 0.
typedef struct TalosSample {
  int32_t valid;
  int32_t value;    // digital input level
  double position;  // rotations (gyro: yaw)
  double velocity;  // rotations/s (gyro: yaw rate)
  double voltage;   // applied volts (motor), input volts (analog input)
  double current;   // stator amps (motor)

  double temperature_c;     // controller temperature, Celsius (motor)
  double supply_current_a;  // supply amps (motor), distinct from stator amps
  // Motor::forward_limit / reverse_limit: 1 while that TalonFX hardware limit
  // switch is asserted; 0 unless the sample is valid and the state fresh.
  int32_t forward_limit;
  int32_t reverse_limit;
} TalosSample;
int32_t talos_motor_sample(TalosNode* node, int64_t index, TalosSample* out);
int32_t talos_sensor_sample(TalosNode* node, int64_t index,
                            TalosSample* out);  // CANcoder, gyro
// Per-signal node-clock acquisition time: velocity selects rate rather than
// position/yaw. Returns 1 with *out_ns, 0 if unavailable (including unknown
// UINT32_MAX age), TALOS_ERR on error. Independent of robot enable.
int32_t talos_motor_time(TalosNode* node, int64_t index, int32_t velocity,
                         int64_t* out_ns);
int32_t talos_sensor_time(TalosNode* node, int64_t index, int32_t velocity,
                          int64_t* out_ns);
// Motor::position_age / velocity_age, CANcoder::position_age / velocity_age
// (velocity selects the rate): the signal's age (ns) at the State it arrived
// in, read from that State, so without the clock mapping. Returns 1 with
// *out_ns, 0 unless the device is connected or when the age is unknown,
// TALOS_ERR on error.
int32_t talos_motor_age(TalosNode* node, int64_t index, int32_t velocity,
                        int64_t* out_ns);
int32_t talos_sensor_age(TalosNode* node, int64_t index, int32_t velocity,
                         int64_t* out_ns);
int32_t talos_digital_input_sample(TalosNode* node, int64_t index,
                                   TalosSample* out);
int32_t talos_analog_input_sample(TalosNode* node, int64_t index,
                                  TalosSample* out);
int32_t talos_encoder_sample(TalosNode* node, int64_t index, TalosSample* out);

// --- Driver Station --------------------------------------------------------

#define TALOS_DS_MAX_JOYSTICKS 6
#define TALOS_DS_MAX_AXES 12
#define TALOS_DS_MAX_POVS 4
#define TALOS_DS_NAME_LENGTH 32

enum {  // talos::driver_station::DsFlags
  TALOS_DS_ATTACHED = 1 << 0,
  TALOS_DS_FMS_ATTACHED = 1 << 1,
  TALOS_DS_ENABLED = 1 << 2,
  TALOS_DS_AUTONOMOUS = 1 << 3,
  TALOS_DS_TELEOP = 1 << 4,
  TALOS_DS_TEST = 1 << 5,
  TALOS_DS_ESTOP = 1 << 6,
};

enum {  // talos::driver_station::Alliance
  TALOS_ALLIANCE_UNKNOWN = 0,
  TALOS_ALLIANCE_RED = 1,
  TALOS_ALLIANCE_BLUE = 2,
};

// One joystick port, as talos::Joystick reads it: axes past axis_count are
// 0, povs past pov_count are -1, and bit n-1 of `buttons` is button n.
typedef struct TalosJoystick {
  int32_t connected;
  int32_t axis_count;
  int32_t button_count;
  int32_t pov_count;
  uint32_t buttons;
  float axes[TALOS_DS_MAX_AXES];
  int32_t povs[TALOS_DS_MAX_POVS];
  char name[TALOS_DS_NAME_LENGTH];  // NUL-terminated unless full
} TalosJoystick;

// What a talos::DriverStation handle reports.
typedef struct TalosDriverStation {
  int32_t connected;
  int32_t enabled;
  int32_t autonomous;
  int32_t teleop;
  int32_t test;
  int32_t estop;
  int32_t fms_attached;
  int32_t alliance;  // talos::driver_station::Alliance
  int32_t station;
  double match_time_s;
  TalosJoystick joysticks[TALOS_DS_MAX_JOYSTICKS];
} TalosDriverStation;

// Takes a DriverStation handle on `node`: call while the factory runs.
// `on_packet`, when not NULL, runs as each packet arrives.
int32_t talos_driver_station(TalosNode* node, TalosCallback on_packet,
                             void* user);
// Fills `out` from the node's DriverStation, taken by talos_driver_station.
int32_t talos_driver_station_read(TalosNode* node, TalosDriverStation* out);

// --- target lanes (talos::Target, talos::TargetLane, OperatorArming) ------

// Opens this node's Target for a message of `message_bytes` aligned to
// `alignment` (the struct's minimum alignment, a power of two <= 8) and of
// `schema`: one lane per source of the node's target policy, plus the
// Driver Station. Call while the factory runs. Returns its index.
int64_t talos_target_open(TalosNode* node, uint32_t message_bytes,
                          uint32_t alignment, const TalosSchema* schema);
// Target::get(): returns 1 and copies the selected message into `out` (when
// not NULL), or 0 when nothing is selected. `*source_index` (when not NULL)
// is the selected source, or -1.
int32_t talos_target_get(TalosNode* node, int64_t target, void* out,
                         int32_t* source_index);
// The name of source `source_index` of `target` ("teleop", ...); NULL on
// error.
const char* talos_target_source_name(TalosNode* node, int64_t target,
                                     int32_t source_index);
// Opens the lane /<subsystem>/target/<source>. Call while the factory runs.
// `arming`: an index from talos_operator_arming_open on this node, whose
// lane sends go out as releases while it is not armed; negative for none.
// Required (non-negative) whenever this node explicitly reads the Driver
// Station (talos_driver_station, talos_driver_station_read, or direct
// /hw/state/driver_station subscription) and `source` is in `subsystem`'s
// teleop target policy (REQ-SAFE-14); otherwise startup and LintGraph refuse.
int64_t talos_target_lane_open(TalosNode* node, const char* subsystem,
                               const char* source, uint32_t message_bytes,
                               uint32_t alignment, const TalosSchema* schema,
                               int64_t arming);
// TargetLane::send (active = 1, stamped with this node's Driver Station mode
// generation) and release (active = 0). Return 1 sent, 0 dropped by the
// transport (or, for send, held to a release by the lane's arming),
// TALOS_ERR.
int32_t talos_target_lane_send(TalosNode* node, int64_t lane,
                               const void* message, uint32_t size);
int32_t talos_target_lane_release(TalosNode* node, int64_t lane);
enum {  // talos::ArmingInputKind
  TALOS_ARMING_INPUT_NONE = 0,
  TALOS_ARMING_INPUT_AXIS = 1,
  TALOS_ARMING_INPUT_BUTTON = 2,
  TALOS_ARMING_INPUT_POV = 3,
  TALOS_ARMING_INPUT_OTHER = 4,
};
// talos::OperatorArming: opens one (call while the factory runs) and returns
// its index. evaluate returns 1 when the producer may publish active targets
// on this reading of its inputs (`neutral` nonzero: every input at rest), 0
// otherwise; evaluate_blocker also records the blocking input (`kind`,
// `port`, `index`) while disarmed and writes 1 or 0 to `*out_armed` (when
// non-NULL), returning TALOS_OK; blocker writes the recorded blocker into any
// non-NULL out pointers and returns TALOS_OK; armed returns 1 or 0 without
// evaluating. All return TALOS_ERR on error.
int64_t talos_operator_arming_open(TalosNode* node);
int32_t talos_operator_arming_evaluate(TalosNode* node, int64_t arming,
                                       int32_t neutral);
int32_t talos_operator_arming_evaluate_blocker(TalosNode* node, int64_t handle,
                                               int32_t inputs_neutral,
                                               uint8_t kind, int8_t port,
                                               int16_t index,
                                               int32_t* out_armed);
int32_t talos_operator_arming_armed(TalosNode* node, int64_t arming);
int32_t talos_operator_arming_blocker(TalosNode* node, int64_t handle,
                                      uint8_t* out_kind, int8_t* out_port,
                                      int16_t* out_index);
int32_t talos_operator_arming_disarm(TalosNode* node, int64_t arming);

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

// Opens a DynamicActions set on `node` from a JSON array of action specs:
// [{"name", "subsystem", "source"?, "target": {...}, "defaults"?: {...},
//   "until"?: {"topic"?, "field", "op"?, "value"}}].
// Duplicate keys in any JSON object are refused. Validation errors before
// endpoint registration leave the node usable; a failure after registration
// has already added endpoints fails the node's start, naming DynamicActions.
// Returns its handle index (>= 0), or -1 on error (with talos_last_error()).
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
//
// PositionMechanism, VelocityMechanism and RollerWithSensor, each opened by
// name on a node (call while the factory runs; the mechanism lives as long
// as the node) and addressed by the index the open returns. Each call is the
// C++ method of the same name: requests (set_goal, hold, stop, clear_fault)
// and update fail, naming the mechanism, outside the node's update(), and
// the open fails, naming the key, on a missing or invalid parameter; once
// the mechanism's constructor has begun (any open but a NULL node or a NULL
// or empty name), a failed open also fails the node's start, naming the
// class, as a failed talos::detail::HostCppNode does. *_state
// fills what the getters return now (as of the last update(), when they
// change) and, for position and velocity, `message`, unless it is NULL, with
// the control message state() returns (control::PositionState,
// control::VelocityState); a `message_size` other than that message's size
// is an error.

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

// --- test harness (libtalos_node_testing.so only) ------------------------

TalosSim* talos_sim_create(const char* config_path);
TalosSim* talos_sim_from_toml(const char* robot_toml);
void talos_sim_destroy(TalosSim* sim);
// Sets the session output directory the nodes this Sim hosts report through
// talos_node_session_dir. `path` NULL or "" clears it. Call before
// talos_sim_add.
int32_t talos_sim_set_session_dir(TalosSim* sim, const char* path);
// Builds a node named `node_name` with `factory`, before or after stepping.
// NULL on error.
TalosNode* talos_sim_add(TalosSim* sim, const char* node_name,
                         TalosFactory factory, void* user);
// Stops and removes the hosted node named `node_name`, destroying it so the
// name may be added again later. Fails if absent or called inside step.
int32_t talos_sim_remove(TalosSim* sim, const char* node_name);
TalosNode* talos_sim_node(TalosSim* sim, const char* node_name);
int32_t talos_sim_step(TalosSim* sim, int64_t duration_ns);
// Pauses only this node for duration_ns; resume ends a pause early.
int32_t talos_sim_pause(TalosSim* sim, const char* node_name,
                        int64_t duration_ns);
int32_t talos_sim_resume(TalosSim* sim, const char* node_name);
int64_t talos_sim_now_ns(const TalosSim* sim);
int32_t talos_sim_publish_raw(TalosSim* sim, const char* topic,
                              const void* data, uint32_t size);
// Copies the newest message on `topic` into `out`: 1 copied, 0 none yet.
int32_t talos_sim_latest_raw(const TalosSim* sim, const char* topic, void* out,
                             uint32_t size);
// Queries or copies the newest byte message on `topic`: sets *out_size to its
// length (0 when none), copies into `out` when non-NULL (error if capacity is
// smaller), and returns 1 when present, 0 when none yet, TALOS_ERR on error.
int32_t talos_sim_latest_bytes(const TalosSim* sim, const char* topic,
                               void* out, uint32_t capacity,
                               uint32_t* out_size);
// The Driver Station mode generation a producer that drained the newest
// packet on /hw/state/driver_station stamps: its mode_since_us when its flags
// name a mode, 0 otherwise or before any packet.
uint64_t talos_sim_driver_station_generation(const TalosSim* sim);
// Publishes a TargetEnvelope around `message` (`size` bytes aligned to
// `alignment`) on /<subsystem>/target/<source>: active = 1, or, with
// `message` NULL, a release (active = 0). Stamped with `*mode_since_us`, or,
// with `mode_since_us` NULL, talos_sim_driver_station_generation.
int32_t talos_sim_publish_target(TalosSim* sim, const char* subsystem,
                                 const char* source, const void* message,
                                 uint32_t size, uint32_t alignment,
                                 const uint64_t* mode_since_us);
// The newest envelope on that lane: 1 and its message copied into `out`
// (`*active` set) when there is one, 0 when none yet.
int32_t talos_sim_latest_target(const TalosSim* sim, const char* subsystem,
                                const char* source, void* out, uint32_t size,
                                uint32_t alignment, int32_t* active);

TalosSimHardware* talos_sim_hardware_create(TalosSim* sim);
void talos_sim_hardware_destroy(TalosSimHardware* hw);
int32_t talos_sim_hardware_enable(TalosSimHardware* hw, int32_t on);
int32_t talos_sim_hardware_ideal_motors(TalosSimHardware* hw, int32_t on);
// Feedback for (node, device), by the names the node uses.
int32_t talos_sim_hardware_set_motor(
    TalosSimHardware* hw, const char* node, const char* device, double position,
    double velocity, uint32_t position_age_us, uint32_t velocity_age_us,
    double temperature_c, double supply_current_a, double stator_current_a);
// SimHardware::set_limit_switches: the motor's forward and reverse TalonFX
// limit switches, asserted (nonzero) or not, from the next state on.
int32_t talos_sim_hardware_set_limit_switches(TalosSimHardware* hw,
                                              const char* node,
                                              const char* device,
                                              int32_t forward, int32_t reverse);
int32_t talos_sim_hardware_set_digital_input(TalosSimHardware* hw,
                                             const char* node,
                                             const char* device, int32_t value);
int32_t talos_sim_hardware_set_analog_input(TalosSimHardware* hw,
                                            const char* node,
                                            const char* device, double volts);
int32_t talos_sim_hardware_set_encoder(TalosSimHardware* hw, const char* node,
                                       const char* device, double position,
                                       double velocity);
int32_t talos_sim_hardware_set_cancoder(TalosSimHardware* hw, const char* node,
                                        const char* device, double position,
                                        double velocity,
                                        uint32_t position_age_us,
                                        uint32_t velocity_age_us);
int32_t talos_sim_hardware_set_gyro(TalosSimHardware* hw, const char* node,
                                    const char* device, double yaw,
                                    double yaw_rate, uint32_t yaw_age_us,
                                    uint32_t yaw_rate_age_us);
// SimHardware::set_gateway_clock: the gateway clock reads sim time +
// gateway_offset_ns, and each state, and the Driver Station packet sent with
// it, is sampled latency_ns before it goes out.
int32_t talos_sim_hardware_set_gateway_clock(TalosSimHardware* hw,
                                             int64_t gateway_offset_ns,
                                             int64_t latency_ns);
// Marks every device of `node` named `device` (dis)connected
// (SimHardware::set_connected).
int32_t talos_sim_hardware_set_connected(TalosSimHardware* hw, const char* node,
                                         const char* device, int32_t connected);
// SimHardware::reset_device: the next state counts a reset of the motor or
// sensor of `node` named `device`, and it and the state after mask it with
// what the gateway masks along with it.
int32_t talos_sim_hardware_reset_device(TalosSimHardware* hw, const char* node,
                                        const char* device);
// SimHardware::lose_states: the next `count` gateway ticks publish nothing.
int32_t talos_sim_hardware_lose_states(TalosSimHardware* hw, int32_t count);
// SimHardware::reboot: a new gateway boot id from the next state on.
int32_t talos_sim_hardware_reboot(TalosSimHardware* hw);
// The Driver Station packet to forward from now on
// (SimHardware::set_driver_station); the rest of the packet is zero. NULL
// stops forwarding: the Driver Station goes silent
// (SimHardware::stop_driver_station).
typedef struct TalosDriverStationPacket {
  uint32_t flags;    // TALOS_DS_*
  int32_t alliance;  // talos::driver_station::Alliance
  int32_t station;
  float match_time_s;
  TalosJoystick joysticks[TALOS_DS_MAX_JOYSTICKS];
} TalosDriverStationPacket;
int32_t talos_sim_hardware_set_driver_station(
    TalosSimHardware* hw, const TalosDriverStationPacket* packet);
// Raw requests: last value explicitly requested, unchanged by expiry,
// omission from a later request, or disable.
typedef struct TalosMotorRequest {
  int32_t mode;  // TALOS_MODE_*
  int32_t slot;
  double demand;
  double ff_volts;
} TalosMotorRequest;
int32_t talos_sim_hardware_motor_request(const TalosSimHardware* hw,
                                         const char* node, const char* device,
                                         TalosMotorRequest* out);
// Returns 0/1, or TALOS_ERR.
int32_t talos_sim_hardware_digital_output(const TalosSimHardware* hw,
                                          const char* node, const char* device);
// SimHardware::pwm, and talos_sim_hardware_applied_pwm below
// (SimHardware::applied_pwm): 1 with *out set while the output pulses, 0
// when it sends no pulse (*out = 0), TALOS_ERR on error.
int32_t talos_sim_hardware_pwm(const TalosSimHardware* hw, const char* node,
                               const char* device, double* out);
// Applied outputs after per-node timeout, omission, and the enabled gate.
// Motor returns TALOS_OK or TALOS_ERR; digital returns 0/1 or TALOS_ERR.
int32_t talos_sim_hardware_applied_motor(const TalosSimHardware* hw,
                                         const char* node, const char* device,
                                         TalosMotorRequest* out);
int32_t talos_sim_hardware_applied_digital_output(const TalosSimHardware* hw,
                                                  const char* node,
                                                  const char* device);
int32_t talos_sim_hardware_applied_pwm(const TalosSimHardware* hw,
                                       const char* node, const char* device,
                                       double* out);

#ifdef __cplusplus
}  // extern "C"
#endif
