#pragma once

// Hardware devices, Driver Station, target lanes, and OperatorArming C ABI
// declarations (included by talOS/node_api/node_api.h).

#include "talOS/node_api/node_api_core.h"

#ifdef __cplusplus
extern "C" {
#endif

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
  TALOS_DEVICE_CANRANGE = 8,
  TALOS_DEVICE_CANDLE = 9,
};
enum {  // talos::hardware::Mode
  TALOS_MODE_NEUTRAL = 0,
  TALOS_MODE_DUTY_CYCLE = 1,
  TALOS_MODE_VOLTAGE = 2,
  TALOS_MODE_VELOCITY = 3,
  TALOS_MODE_POSITION = 4,
  TALOS_MODE_MOTION_MAGIC = 5,
  TALOS_MODE_TORQUE_CURRENT = 6,  // stator A; ff_volts 0, slot 0
  TALOS_MODE_VELOCITY_TORQUE_CURRENT = 7,
  TALOS_MODE_POSITION_TORQUE_CURRENT = 8,
  TALOS_MODE_MOTION_MAGIC_TORQUE_CURRENT = 9,
  TALOS_MODE_MOTION_MAGIC_EXPO = 10,
  TALOS_MODE_MOTION_MAGIC_EXPO_TORQUE_CURRENT = 11,
};
enum {  // talos::hardware::LedMode
  TALOS_LED_MODE_OFF = 0,
  TALOS_LED_MODE_SOLID = 1,
  TALOS_LED_MODE_STROBE = 2,
  TALOS_LED_MODE_RAINBOW = 3,
  TALOS_LED_MODE_SINGLE_FADE = 4,
  TALOS_LED_MODE_LARSON = 5,
  TALOS_LED_MODE_COLOR_FLOW = 6,
};

// Device lookup by config key; returns index >= 0 or -1.
int64_t talos_device(TalosNode* node, int32_t kind, const char* name);
int32_t talos_robot_enabled(TalosNode* node);
// AllowUntargetedOutputs (factory only).
int32_t talos_allow_untargeted_outputs(TalosNode* node);
// HardwareLink::sample_time (1 with *out_ns, 0 unavailable, TALOS_ERR).
int32_t talos_hardware_sample_time(TalosNode* node, int64_t* out_ns);
// HardwareLink::fresh (max_age_ns < 0 uses command_timeout_us).
int32_t talos_hardware_fresh(TalosNode* node, int64_t max_age_ns);
// HardwareLink::age (1 with *out_ns, 0 before first state, TALOS_ERR).
int32_t talos_hardware_age(TalosNode* node, int64_t* out_ns);
// HardwareLink::output_interruptions count.
int32_t talos_hardware_output_interruptions(TalosNode* node, uint64_t* out);

// Motor command for this update() flush. Torque-current modes need TalonFX,
// foc=true, max_torque_current_a>0; nonzero ff fails in open-loop modes.
int32_t talos_motor_set(TalosNode* node, int64_t index, int32_t mode,
                        double demand, double ff_volts, int32_t slot);
int32_t talos_motor_clamped_count(TalosNode* node, int64_t index,
                                  uint64_t* out);
int32_t talos_motor_hardware_index(TalosNode* node, int64_t index);
// Node-shared software zero (ignored unless fresh/valid/finite).
int32_t talos_motor_rezero(TalosNode* node, int64_t index, double position_rot);
int32_t talos_gyro_rezero(TalosNode* node, int64_t index, double yaw_rot);
int32_t talos_motor_zeroed(TalosNode* node, int64_t index);
int32_t talos_gyro_zeroed(TalosNode* node, int64_t index);
int32_t talos_digital_output_set(TalosNode* node, int64_t index, int32_t value);
int32_t talos_pwm_set(TalosNode* node, int64_t index, double output);
int32_t talos_pwm_stop(TalosNode* node, int64_t index);
// CANdle LED status/commands (update() only; start_index/count 0..65535;
// count == 0 targets full strip; invalid bounds/rate_hz fail closed to OFF).
int32_t talos_candle_valid(TalosNode* node, int64_t index);
int32_t talos_candle_set_off(TalosNode* node, int64_t index);
int32_t talos_candle_set_solid(TalosNode* node, int64_t index, uint8_t r,
                               uint8_t g, uint8_t b, uint8_t w,
                               int32_t start_index, int32_t count,
                               uint8_t brightness);
int32_t talos_candle_set_animation(TalosNode* node, int64_t index, int32_t mode,
                                   uint8_t r, uint8_t g, uint8_t b, uint8_t w,
                                   float rate_hz, int32_t start_index,
                                   int32_t count, uint8_t brightness);

// Latched device feedback (zeros until an accepted hardware state arrives).
typedef struct TalosSample {
  int32_t valid;
  int32_t value;    // digital input level
  double position;  // rot (gyro: yaw; CANrange: distance_m)
  double velocity;  // rot/s (gyro: yaw rate; CANrange: signal_strength)
  double voltage;   // applied volts (motor), input volts (analog input)
  double current;   // stator amps (motor)

  double temperature_c;     // controller temperature, Celsius (motor)
  double supply_current_a;  // supply amps (motor)
  int32_t forward_limit;
  int32_t reverse_limit;
  double pitch_rot;  // gyro pitch (rot), or CANrange distance std dev (m)
  double roll_rot;   // gyro roll (rot)
  int32_t detected;  // CANrange proximity detected (0/1)
} TalosSample;
int32_t talos_motor_sample(TalosNode* node, int64_t index, TalosSample* out);
int32_t talos_sensor_sample(TalosNode* node, int64_t index,
                            TalosSample* out);  // CANcoder, gyro, CANrange
// Per-signal node-clock acquisition time (1 with *out_ns, 0 unavailable).
int32_t talos_motor_time(TalosNode* node, int64_t index, int32_t velocity,
                         int64_t* out_ns);
int32_t talos_sensor_time(TalosNode* node, int64_t index, int32_t velocity,
                          int64_t* out_ns);
// Per-signal age (ns) at the State it arrived in (1 with *out_ns, 0 unavail).
int32_t talos_motor_age(TalosNode* node, int64_t index, int32_t velocity,
                        int64_t* out_ns);
int32_t talos_sensor_age(TalosNode* node, int64_t index, int32_t velocity,
                         int64_t* out_ns);
int32_t talos_digital_input_sample(TalosNode* node, int64_t index,
                                   TalosSample* out);
int32_t talos_analog_input_sample(TalosNode* node, int64_t index,
                                  TalosSample* out);
int32_t talos_encoder_sample(TalosNode* node, int64_t index, TalosSample* out);
// Disabled-only live-tunable scalar parameter (talos::TunableDouble,
// REQ-SAFE-49). Returns handle index (>= 0) or -1 on error.
int64_t talos_tunable_double_open(TalosNode* node, const char* key,
                                  int32_t has_fallback, double fallback,
                                  double min_value, double max_value);
int32_t talos_tunable_double_get(const TalosNode* node, int64_t index,
                                 double* out);
int32_t talos_tunable_double_saved(const TalosNode* node, int64_t index,
                                   double* out);

// --- Driver Station --------------------------------------------------------

#define TALOS_DS_MAX_JOYSTICKS 6
#define TALOS_DS_MAX_AXES 12
#define TALOS_DS_MAX_POVS 4
#define TALOS_DS_NAME_LENGTH 32
#define TALOS_DS_GAME_MESSAGE_LENGTH 32
#define TALOS_DS_EVENT_NAME_LENGTH 32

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

enum {  // talos::driver_station::MatchType
  TALOS_MATCH_TYPE_NONE = 0,
  TALOS_MATCH_TYPE_PRACTICE = 1,
  TALOS_MATCH_TYPE_QUALIFICATION = 2,
  TALOS_MATCH_TYPE_ELIMINATION = 3,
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

// FMS match metadata from talos::DriverStation.
typedef struct TalosFmsData {
  int32_t match_type;     // TALOS_MATCH_TYPE_*
  int32_t match_number;   // 0..65535
  int32_t replay_number;  // 0..255
  float match_time_s;
  char game_specific_message[TALOS_DS_GAME_MESSAGE_LENGTH];  // NUL-terminated
  char event_name[TALOS_DS_EVENT_NAME_LENGTH];               // NUL-terminated
} TalosFmsData;

// Takes a DriverStation handle on `node` (call while the factory runs).
int32_t talos_driver_station(TalosNode* node, TalosCallback on_packet,
                             void* user);
int32_t talos_driver_station_read(TalosNode* node, TalosDriverStation* out);
// Fills `out` with FMS match metadata from the node's DriverStation.
int32_t talos_driver_station_fms(TalosNode* node, TalosFmsData* out);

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
// Opens /<subsystem>/target/<source> (factory only). `arming` is an
// OperatorArming index (negative for none; required when reading DS on a
// teleop-policy lane, REQ-SAFE-14).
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
// talos::OperatorArming: factory-only open; evaluate returns 1 when armed and
// arms on neutral DS input; evaluate_blocker also records (kind, port, index)
// while disarmed into *out_armed; blocker reads it; armed queries without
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

#ifdef __cplusplus
}  // extern "C"
#endif
