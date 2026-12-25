"""ctypes binding to libtalos_node (talOS/node_api/node_api.h).

Framework-internal. Every function here is one C entry point; failures
raise, with the C++ message, or with the Python exception a callback raised.
"""

import ctypes
import math
import os
import threading

_EXPECTED_ABI_VERSION = 48
_LIBRARIES = ("libtalos_node_testing.so", "libtalos_node.so")

c_int8, c_uint8, c_int16 = (ctypes.c_int8, ctypes.c_uint8, ctypes.c_int16)
c_int32, c_int64, c_uint32, c_uint64 = (
    ctypes.c_int32, ctypes.c_int64, ctypes.c_uint32, ctypes.c_uint64)
c_double, c_float, c_char_p, c_void_p = (
    ctypes.c_double, ctypes.c_float, ctypes.c_char_p, ctypes.c_void_p)

CALLBACK = ctypes.CFUNCTYPE(c_int32, c_void_p)
MESSAGE_CALLBACK = ctypes.CFUNCTYPE(c_int32, c_void_p, c_uint32, c_void_p)
FACTORY = ctypes.CFUNCTYPE(c_int32, c_void_p, c_void_p)

# The C ABI's enum and #define constants, without the TALOS_ prefix. The one
# Python copy: api_parity_test compares each with node_api.h, and node_api.cc
# static_asserts the header against the C++ enums.
OK = 0
ERR = -1
PARAM_ANY = 0
PARAM_BOOL = 1
PARAM_INT = 2
PARAM_DOUBLE = 3
PARAM_STRING = 4
PARAM_STRING_LIST = 5
PARAM_DOUBLE_LIST = 6
PARAM_LIST = 7
WAKE_ON_PUBLISH = 0
WAKE_AT_DRAIN = 1
DEVICE_MOTOR = 0
DEVICE_CANCODER = 1
DEVICE_GYRO = 2
DEVICE_DIGITAL_INPUT = 3
DEVICE_DIGITAL_OUTPUT = 4
DEVICE_ANALOG_INPUT = 5
DEVICE_ENCODER = 6
DEVICE_PWM = 7
DEVICE_CANRANGE = 8
DEVICE_CANDLE = 9
MODE_NEUTRAL = 0
MODE_DUTY_CYCLE = 1
MODE_VOLTAGE = 2
MODE_VELOCITY = 3
MODE_POSITION = 4
MODE_MOTION_MAGIC = 5
MODE_TORQUE_CURRENT = 6
MODE_VELOCITY_TORQUE_CURRENT = 7
MODE_POSITION_TORQUE_CURRENT = 8
MODE_MOTION_MAGIC_TORQUE_CURRENT = 9
MODE_MOTION_MAGIC_EXPO = 10
MODE_MOTION_MAGIC_EXPO_TORQUE_CURRENT = 11
LED_MODE_OFF = 0
LED_MODE_SOLID = 1
LED_MODE_STROBE = 2
LED_MODE_RAINBOW = 3
LED_MODE_SINGLE_FADE = 4
LED_MODE_LARSON = 5
LED_MODE_COLOR_FLOW = 6
DS_MAX_JOYSTICKS = 6
DS_MAX_AXES = 12
DS_MAX_POVS = 4
DS_NAME_LENGTH = 32
DS_GAME_MESSAGE_LENGTH = 32
DS_EVENT_NAME_LENGTH = 32
DS_ATTACHED = 1 << 0
DS_FMS_ATTACHED = 1 << 1
DS_ENABLED = 1 << 2
DS_AUTONOMOUS = 1 << 3
DS_TELEOP = 1 << 4
DS_TEST = 1 << 5
DS_ESTOP = 1 << 6
ALLIANCE_UNKNOWN = 0
ALLIANCE_RED = 1
ALLIANCE_BLUE = 2
MATCH_TYPE_NONE = 0
MATCH_TYPE_PRACTICE = 1
MATCH_TYPE_QUALIFICATION = 2
MATCH_TYPE_ELIMINATION = 3
POSITION_PHASE_UNHOMED = 0
POSITION_PHASE_HOMING = 1
POSITION_PHASE_READY = 2
POSITION_PHASE_MOVING = 3
POSITION_PHASE_AT_GOAL = 4
POSITION_PHASE_FAULTED = 5
POSITION_FAULT_NONE = 0
POSITION_FAULT_HOMING_TIMEOUT = 1
POSITION_FAULT_HOMING_STALL = 2
POSITION_FAULT_SWITCH_STUCK = 3
POSITION_FAULT_STALL = 4
POSITION_FAULT_MOVE_TIMEOUT = 5
VELOCITY_PHASE_STOPPED = 0
VELOCITY_PHASE_SPINNING_UP = 1
VELOCITY_PHASE_AT_SPEED = 2
ROLLER_COMMAND_IDLE = 0
ROLLER_COMMAND_INTAKE = 1
ROLLER_COMMAND_EJECT = 2
ROLLER_COMMAND_FEED = 3
ROLLER_PHASE_IDLE = 0
ROLLER_PHASE_INTAKING = 1
ROLLER_PHASE_HOLDING = 2
ROLLER_PHASE_EJECTING = 3
ROLLER_PHASE_FEEDING = 4
ARMING_INPUT_NONE = 0
ARMING_INPUT_AXIS = 1
ARMING_INPUT_BUTTON = 2
ARMING_INPUT_POV = 3
ARMING_INPUT_OTHER = 4
DYNAMIC_COMPARE_EQUALS = 0
DYNAMIC_COMPARE_NOT_EQUALS = 1
DYNAMIC_COMPARE_AT_LEAST = 2
DYNAMIC_COMPARE_AT_MOST = 3


class TalosError(RuntimeError):
    """A talOS call failed; the message is the C++ one."""


class Param(ctypes.Structure):
    _fields_ = [("kind", c_int32), ("boolean", c_int32), ("integer", c_int64),
                ("number", c_double), ("string", c_char_p),
                ("count", c_uint64), ("numbers", ctypes.POINTER(c_double)),
                ("strings", ctypes.POINTER(c_char_p))]


class Sample(ctypes.Structure):
    _fields_ = [("valid", c_int32), ("value", c_int32), ("position", c_double),
                ("velocity", c_double), ("voltage", c_double),
                ("current", c_double), ("temperature_c", c_double),
                ("supply_current_a", c_double), ("forward_limit", c_int32),
                ("reverse_limit", c_int32), ("pitch_rot", c_double),
                ("roll_rot", c_double), ("detected", c_int32)]


class MotorRequest(ctypes.Structure):
    _fields_ = [("mode", c_int32), ("slot", c_int32), ("demand", c_double),
                ("ff_volts", c_double)]


class LedRequest(ctypes.Structure):
    _fields_ = [("mode", c_int32), ("r", c_uint8), ("g", c_uint8),
                ("b", c_uint8), ("w", c_uint8), ("start_index", c_int32),
                ("count", c_int32), ("rate_hz", c_float),
                ("brightness", c_int32)]


class Joystick(ctypes.Structure):
    _fields_ = [("connected", c_int32), ("axis_count", c_int32),
                ("button_count", c_int32), ("pov_count", c_int32),
                ("buttons", c_uint32), ("axes", c_float * DS_MAX_AXES),
                ("povs", c_int32 * DS_MAX_POVS),
                ("name", ctypes.c_char * DS_NAME_LENGTH)]


class DriverStation(ctypes.Structure):
    _fields_ = [("connected", c_int32), ("enabled", c_int32),
                ("autonomous", c_int32), ("teleop", c_int32),
                ("test", c_int32), ("estop", c_int32),
                ("fms_attached", c_int32), ("alliance", c_int32),
                ("station", c_int32), ("match_time_s", c_double),
                ("joysticks", Joystick * DS_MAX_JOYSTICKS)]


class FmsData(ctypes.Structure):
    _fields_ = [("match_type", c_int32), ("match_number", c_int32),
                ("replay_number", c_int32), ("match_time_s", c_float),
                ("game_specific_message",
                 ctypes.c_char * DS_GAME_MESSAGE_LENGTH),
                ("event_name", ctypes.c_char * DS_EVENT_NAME_LENGTH)]


class DriverStationPacket(ctypes.Structure):
    _fields_ = [("flags", c_uint32), ("alliance", c_int32),
                ("station", c_int32), ("match_time_s", c_float),
                ("joysticks", Joystick * DS_MAX_JOYSTICKS),
                ("match_type", c_int32), ("match_number", c_int32),
                ("replay_number", c_int32),
                ("game_specific_message",
                 ctypes.c_char * DS_GAME_MESSAGE_LENGTH),
                ("event_name", ctypes.c_char * DS_EVENT_NAME_LENGTH)]


class PositionMechanismState(ctypes.Structure):
    _fields_ = [("phase", c_int32), ("fault", c_int32), ("homed", c_int32),
                ("at_goal", c_int32), ("driving", c_int32),
                ("connected", c_int32), ("position_rot", c_double),
                ("position_units", c_double), ("velocity_rps", c_double),
                ("goal_rot", c_double), ("gravity_v", c_double),
                ("tolerance_rot", c_double),
                ("travel_per_rot_m", c_double)]


class VelocityMechanismState(ctypes.Structure):
    _fields_ = [("phase", c_int32), ("at_speed", c_int32),
                ("driving", c_int32), ("connected", c_int32),
                ("velocity_rps", c_double), ("goal_rps", c_double),
                ("commanded_rps", c_double), ("current_a", c_double)]


class RollerWithSensorState(ctypes.Structure):
    _fields_ = [("phase", c_int32), ("has_piece", c_int32),
                ("sensor_connected", c_int32), ("driving", c_int32),
                ("output_v", c_double)]


class Schema(ctypes.Structure):
    """TalosSchema: a message class's TALOS_SCHEMA_NAME/HASH/BFBS."""
    _fields_ = [("name", c_char_p), ("hash", c_uint64), ("bfbs", c_char_p),
                ("bfbs_size", c_uint32)]


def schema_of(mtype):
    """The TalosSchema of a talos._messages.MessageType."""
    bfbs = mtype.cls.TALOS_SCHEMA_BFBS
    return Schema(mtype.schema_name.encode(), mtype.schema_hash, bfbs,
                  len(bfbs))

_P = ctypes.POINTER
_SIGNATURES = {
    "talos_abi_version": (c_uint32, []),
    "talos_last_error": (c_char_p, []),
    "talos_run": (c_int32, [c_int32, _P(c_char_p), c_char_p, c_char_p,
                            FACTORY, c_void_p]),
    "talos_node_name": (c_char_p, [c_void_p]),
    "talos_node_simulation": (c_int32, [c_void_p]),
    "talos_node_describing": (c_int32, [c_void_p]),
    "talos_node_now_ns": (c_int64, [c_void_p]),
    "talos_node_tick": (c_uint64, [c_void_p]),
    "talos_node_next_update": (c_uint64, [c_void_p]),
    "talos_node_period_ns": (c_int64, [c_void_p]),
    "talos_node_command_timeout_ns": (c_int64, [c_void_p]),
    "talos_node_field": (c_int32, [c_void_p, _P(c_double), _P(c_double)]),
    "talos_node_config_path": (c_char_p, [c_void_p]),
    "talos_node_session_dir": (c_char_p, [c_void_p]),
    "talos_node_trajectory_path": (c_int32, [c_void_p, c_char_p, c_char_p,
                                             c_uint32]),
    "talos_node_param": (c_int32, [c_void_p, c_char_p, c_int32, c_int32,
                                   _P(Param)]),
    "talos_node_param_of": (c_int32, [c_void_p, c_char_p, c_char_p, c_int32,
                                      c_int32, _P(Param)]),
    "talos_node_subscribe": (c_int64, [c_void_p, c_char_p, c_uint32,
                                       _P(Schema), c_int32, c_int32,
                                       MESSAGE_CALLBACK, c_void_p]),
    "talos_node_publish": (c_int64, [c_void_p, c_char_p, c_uint32,
                                     _P(Schema)]),
    "talos_node_publish_bytes": (c_int64, [c_void_p, c_char_p, c_uint32,
                                           c_uint32, c_int32, c_int32]),
    "talos_node_every": (c_int32, [c_void_p, c_int64, CALLBACK, c_void_p]),
    "talos_node_set_update": (c_int32, [c_void_p, CALLBACK, c_void_p]),
    "talos_subscription_value": (c_void_p, [c_void_p, c_int64]),
    "talos_subscription_has_value": (c_int32, [c_void_p, c_int64]),
    "talos_subscription_age_ns": (c_int64, [c_void_p, c_int64]),
    "talos_subscription_fresh": (c_int32, [c_void_p, c_int64, c_int64]),
    "talos_subscription_updated": (c_int32, [c_void_p, c_int64]),
    "talos_publisher_send": (c_int32, [c_void_p, c_int64, c_char_p, c_uint32]),
    "talos_byte_publisher_send": (c_int32, [c_void_p, c_int64, c_char_p,
                                            c_uint32]),
    "talos_state_machine_create": (c_int64, [c_void_p, c_int64]),
    "talos_state_machine_state": (c_int64, [c_void_p, c_int64]),
    "talos_state_machine_previous": (c_int64, [c_void_p, c_int64]),
    "talos_state_machine_go": (c_int32, [c_void_p, c_int64, c_int64]),
    "talos_state_machine_time_in_state_ns": (c_int64, [c_void_p, c_int64]),
    "talos_state_machine_just_entered": (c_int32, [c_void_p, c_int64]),
    "talos_device": (c_int64, [c_void_p, c_int32, c_char_p]),
    "talos_robot_enabled": (c_int32, [c_void_p]),
    "talos_allow_untargeted_outputs": (c_int32, [c_void_p]),
    "talos_hardware_sample_time": (c_int32, [c_void_p, _P(c_int64)]),
    "talos_hardware_fresh": (c_int32, [c_void_p, c_int64]),
    "talos_hardware_age": (c_int32, [c_void_p, _P(c_int64)]),
    "talos_hardware_output_interruptions": (c_int32,
                                            [c_void_p, _P(c_uint64)]),
    "talos_motor_set": (c_int32, [c_void_p, c_int64, c_int32, c_double,
                                  c_double, c_int32]),
    "talos_motor_clamped_count": (c_int32, [c_void_p, c_int64, _P(c_uint64)]),
    "talos_motor_hardware_index": (c_int32, [c_void_p, c_int64]),
    "talos_motor_rezero": (c_int32, [c_void_p, c_int64, c_double]),
    "talos_gyro_rezero": (c_int32, [c_void_p, c_int64, c_double]),
    "talos_motor_zeroed": (c_int32, [c_void_p, c_int64]),
    "talos_gyro_zeroed": (c_int32, [c_void_p, c_int64]),
    "talos_digital_output_set": (c_int32, [c_void_p, c_int64, c_int32]),
    "talos_pwm_set": (c_int32, [c_void_p, c_int64, c_double]),
    "talos_pwm_stop": (c_int32, [c_void_p, c_int64]),
    "talos_candle_valid": (c_int32, [c_void_p, c_int64]),
    "talos_candle_set_off": (c_int32, [c_void_p, c_int64]),
    "talos_candle_set_solid": (c_int32, [
        c_void_p, c_int64, c_uint8, c_uint8, c_uint8, c_uint8, c_int32,
        c_int32, c_uint8]),
    "talos_candle_set_animation": (c_int32, [
        c_void_p, c_int64, c_int32, c_uint8, c_uint8, c_uint8, c_uint8,
        c_float, c_int32, c_int32, c_uint8]),
    "talos_motor_sample": (c_int32, [c_void_p, c_int64, _P(Sample)]),
    "talos_sensor_sample": (c_int32, [c_void_p, c_int64, _P(Sample)]),
    "talos_motor_time": (c_int32, [c_void_p, c_int64, c_int32, _P(c_int64)]),
    "talos_sensor_time": (c_int32, [c_void_p, c_int64, c_int32, _P(c_int64)]),
    "talos_motor_age": (c_int32, [c_void_p, c_int64, c_int32, _P(c_int64)]),
    "talos_sensor_age": (c_int32, [c_void_p, c_int64, c_int32, _P(c_int64)]),
    "talos_digital_input_sample": (c_int32, [c_void_p, c_int64, _P(Sample)]),
    "talos_analog_input_sample": (c_int32, [c_void_p, c_int64, _P(Sample)]),
    "talos_encoder_sample": (c_int32, [c_void_p, c_int64, _P(Sample)]),
    "talos_tunable_double_open": (c_int64, [c_void_p, c_char_p, c_int32,
                                            c_double, c_double, c_double]),
    "talos_tunable_double_get": (c_int32, [c_void_p, c_int64, _P(c_double)]),
    "talos_tunable_double_saved": (c_int32, [c_void_p, c_int64, _P(c_double)]),
    "talos_driver_station": (c_int32, [c_void_p, CALLBACK, c_void_p]),
    "talos_driver_station_read": (c_int32, [c_void_p, _P(DriverStation)]),
    "talos_driver_station_fms": (c_int32, [c_void_p, _P(FmsData)]),
    "talos_target_open": (c_int64, [c_void_p, c_uint32, c_uint32,
                                    _P(Schema)]),
    "talos_target_get": (c_int32, [c_void_p, c_int64, c_void_p,
                                   _P(c_int32)]),
    "talos_target_source_name": (c_char_p, [c_void_p, c_int64, c_int32]),
    "talos_target_lane_open": (c_int64, [c_void_p, c_char_p, c_char_p,
                                         c_uint32, c_uint32, _P(Schema),
                                         c_int64]),
    "talos_target_lane_send": (c_int32, [c_void_p, c_int64, c_char_p,
                                         c_uint32]),
    "talos_target_lane_release": (c_int32, [c_void_p, c_int64]),
    "talos_operator_arming_open": (c_int64, [c_void_p]),
    "talos_operator_arming_evaluate": (c_int32, [c_void_p, c_int64, c_int32]),
    "talos_operator_arming_evaluate_blocker": (c_int32, [
        c_void_p, c_int64, c_int32, c_uint8, c_int8, c_int16, _P(c_int32)]),
    "talos_operator_arming_armed": (c_int32, [c_void_p, c_int64]),
    "talos_operator_arming_blocker": (c_int32, [
        c_void_p, c_int64, _P(c_uint8), _P(c_int8), _P(c_int16)]),
    "talos_operator_arming_disarm": (c_int32, [c_void_p, c_int64]),
    "talos_dynamic_actions_open": (c_int64, [c_void_p, c_char_p]),
    "talos_dynamic_actions_bound": (c_int32, [c_void_p, c_int64]),
    "talos_dynamic_actions_action_count": (c_int64, [c_void_p, c_int64]),
    "talos_dynamic_actions_lane_count": (c_int64, [c_void_p, c_int64]),
    "talos_dynamic_actions_lane_of": (c_int64, [c_void_p, c_int64, c_int64]),
    "talos_dynamic_actions_find_action": (c_int32, [
        c_void_p, c_int64, c_char_p, _P(c_int64)]),
    "talos_dynamic_actions_find_lane": (c_int32, [
        c_void_p, c_int64, c_char_p, c_char_p, _P(c_int64)]),
    "talos_dynamic_actions_send": (c_int32, [c_void_p, c_int64, c_int64]),
    "talos_dynamic_actions_release_lane": (c_int32, [
        c_void_p, c_int64, c_int64]),
    "talos_dynamic_actions_release_action": (c_int32, [
        c_void_p, c_int64, c_int64]),
    "talos_dynamic_actions_release_all": (c_int32, [c_void_p, c_int64]),
    "talos_dynamic_actions_has_until": (c_int32, [c_void_p, c_int64, c_int64]),
    "talos_dynamic_actions_until_fresh": (c_int32, [
        c_void_p, c_int64, c_int64]),
    "talos_dynamic_actions_until_satisfied": (c_int32, [
        c_void_p, c_int64, c_int64]),
    "talos_position_mechanism_open": (c_int64, [c_void_p, c_char_p]),
    "talos_position_mechanism_set_goal": (c_int32, [c_void_p, c_int64,
                                                    c_double, c_double]),
    "talos_position_mechanism_set_goal_units": (c_int32, [c_void_p, c_int64,
                                                          c_double,
                                                          c_double]),
    "talos_position_mechanism_hold": (c_int32, [c_void_p, c_int64, c_double]),
    "talos_position_mechanism_stop": (c_int32, [c_void_p, c_int64]),
    "talos_position_mechanism_update": (c_int32, [c_void_p, c_int64]),
    "talos_position_mechanism_clear_fault": (c_int32, [c_void_p, c_int64]),
    "talos_position_mechanism_homed": (c_int32, [c_void_p, c_int64]),
    "talos_position_mechanism_state": (c_int32, [
        c_void_p, c_int64, _P(PositionMechanismState), c_void_p, c_uint32]),
    "talos_velocity_mechanism_open": (c_int64, [c_void_p, c_char_p]),
    "talos_velocity_mechanism_set_goal": (c_int32, [c_void_p, c_int64,
                                                    c_double, c_double]),
    "talos_velocity_mechanism_stop": (c_int32, [c_void_p, c_int64]),
    "talos_velocity_mechanism_update": (c_int32, [c_void_p, c_int64]),
    "talos_velocity_mechanism_state": (c_int32, [
        c_void_p, c_int64, _P(VelocityMechanismState), c_void_p, c_uint32]),
    "talos_roller_with_sensor_open": (c_int64, [c_void_p, c_char_p]),
    "talos_roller_with_sensor_set_goal": (c_int32, [c_void_p, c_int64,
                                                    c_int32]),
    "talos_roller_with_sensor_stop": (c_int32, [c_void_p, c_int64]),
    "talos_roller_with_sensor_update": (c_int32, [c_void_p, c_int64]),
    "talos_roller_with_sensor_state": (c_int32, [
        c_void_p, c_int64, _P(RollerWithSensorState)]),
}
_TESTING_SIGNATURES = {
    "talos_sim_create": (c_void_p, [c_char_p]),
    "talos_sim_from_toml": (c_void_p, [c_char_p]),
    "talos_sim_destroy": (None, [c_void_p]),
    "talos_sim_set_session_dir": (c_int32, [c_void_p, c_char_p]),
    "talos_sim_add": (c_void_p, [c_void_p, c_char_p, FACTORY, c_void_p]),
    "talos_sim_remove": (c_int32, [c_void_p, c_char_p]),
    "talos_sim_node": (c_void_p, [c_void_p, c_char_p]),
    "talos_sim_step": (c_int32, [c_void_p, c_int64]),
    "talos_sim_pause": (c_int32, [c_void_p, c_char_p, c_int64]),
    "talos_sim_resume": (c_int32, [c_void_p, c_char_p]),
    "talos_sim_now_ns": (c_int64, [c_void_p]),
    "talos_sim_publish_raw": (c_int32, [c_void_p, c_char_p, c_char_p,
                                        c_uint32]),
    "talos_sim_latest_raw": (c_int32, [c_void_p, c_char_p, c_void_p,
                                       c_uint32]),
    "talos_sim_latest_bytes": (c_int32, [c_void_p, c_char_p, c_void_p,
                                         c_uint32, _P(c_uint32)]),
    "talos_sim_driver_station_generation": (c_uint64, [c_void_p]),
    "talos_sim_publish_target": (c_int32, [c_void_p, c_char_p, c_char_p,
                                           c_char_p, c_uint32, c_uint32,
                                           _P(c_uint64)]),
    "talos_sim_latest_target": (c_int32, [c_void_p, c_char_p, c_char_p,
                                          c_void_p, c_uint32, c_uint32,
                                          _P(c_int32)]),
    "talos_sim_hardware_create": (c_void_p, [c_void_p]),
    "talos_sim_hardware_destroy": (None, [c_void_p]),
    "talos_sim_hardware_enable": (c_int32, [c_void_p, c_int32]),
    "talos_sim_hardware_ideal_motors": (c_int32, [c_void_p, c_int32]),
    "talos_sim_hardware_set_motor": (c_int32, [c_void_p, c_char_p, c_char_p,
                                               c_double, c_double,
                                               c_uint32, c_uint32,
                                               c_double, c_double,
                                               c_double]),
    "talos_sim_hardware_set_limit_switches": (c_int32, [c_void_p, c_char_p,
                                                        c_char_p, c_int32,
                                                        c_int32]),
    "talos_sim_hardware_set_digital_input": (c_int32, [c_void_p, c_char_p,
                                                       c_char_p, c_int32]),
    "talos_sim_hardware_set_analog_input": (c_int32, [c_void_p, c_char_p,
                                                      c_char_p, c_double]),
    "talos_sim_hardware_set_encoder": (c_int32, [c_void_p, c_char_p, c_char_p,
                                                 c_double, c_double]),
    "talos_sim_hardware_set_cancoder": (c_int32, [c_void_p, c_char_p,
                                                  c_char_p, c_double,
                                                  c_double, c_uint32, c_uint32]),
    "talos_sim_hardware_set_gyro": (c_int32, [c_void_p, c_char_p, c_char_p,
                                              c_double, c_double,
                                              c_uint32, c_uint32]),
    "talos_sim_hardware_set_gyro_attitude": (
        c_int32, [c_void_p, c_char_p, c_char_p, c_double, c_double]),
    "talos_sim_hardware_set_canrange": (
        c_int32, [c_void_p, c_char_p, c_char_p, c_double, c_int32,
                  c_double, c_double]),
    "talos_sim_hardware_set_gateway_clock": (c_int32, [c_void_p, c_int64,
                                                       c_int64]),
    "talos_sim_hardware_set_connected": (c_int32, [c_void_p, c_char_p,
                                                   c_char_p, c_int32]),
    "talos_sim_hardware_reset_device": (c_int32, [c_void_p, c_char_p,
                                                  c_char_p]),
    "talos_sim_hardware_lose_states": (c_int32, [c_void_p, c_int32]),
    "talos_sim_hardware_reboot": (c_int32, [c_void_p]),
    "talos_sim_hardware_set_driver_station": (
        c_int32, [c_void_p, _P(DriverStationPacket)]),
    "talos_sim_hardware_motor_request": (c_int32, [c_void_p, c_char_p,
                                                   c_char_p,
                                                   _P(MotorRequest)]),
    "talos_sim_hardware_digital_output": (c_int32, [c_void_p, c_char_p,
                                                    c_char_p]),
    "talos_sim_hardware_pwm": (c_int32, [c_void_p, c_char_p, c_char_p,
                                         _P(c_double)]),
    "talos_sim_hardware_led": (c_int32, [c_void_p, c_char_p, c_char_p,
                                         _P(LedRequest)]),
    "talos_sim_hardware_applied_motor": (c_int32, [c_void_p, c_char_p,
                                                   c_char_p,
                                                   _P(MotorRequest)]),
    "talos_sim_hardware_applied_digital_output": (
        c_int32, [c_void_p, c_char_p, c_char_p]),
    "talos_sim_hardware_applied_pwm": (c_int32, [c_void_p, c_char_p, c_char_p,
                                                 _P(c_double)]),
    "talos_sim_hardware_applied_led": (c_int32, [c_void_p, c_char_p, c_char_p,
                                                 _P(LedRequest)]),
}


def _candidates():
    """TALOS_NODE_LIB, else the libraries beside this package in runfiles
    (<repo>/talOS/python/talos/ and <repo>/talOS/node_api/), the testing one
    first: a test depends on it, a deployed node never ships it."""
    override = os.environ.get("TALOS_NODE_LIB")
    if override:
        return [override]
    node_api = os.path.join(os.path.dirname(__file__), "..", "..", "node_api")
    return [os.path.join(node_api, library) for library in _LIBRARIES]


def _load():
    for path in _candidates():
        if not os.path.isfile(path):
            continue
        library = ctypes.CDLL(path)
        version = library.talos_abi_version()
        if version != _EXPECTED_ABI_VERSION:
            raise TalosError(f"{path} has ABI {version}, talos wants "
                             f"{_EXPECTED_ABI_VERSION}")
        signatures = dict(_SIGNATURES)
        if hasattr(library, "talos_sim_create"):
            signatures.update(_TESTING_SIGNATURES)
        for name, (restype, argtypes) in signatures.items():
            function = getattr(library, name)
            function.restype, function.argtypes = restype, argtypes
        return library
    raise TalosError(f"none of {_candidates()} exists (set TALOS_NODE_LIB, "
                     "or depend on //talOS/python:talos)")


lib = _load()

# The first exception a Python callback raised during the current C call, per
# thread like talos_last_error(): a callback runs on the thread whose C call
# ran it, and a failure there is raised by that call, never by another
# thread's.
_local = threading.local()


def callback(fn):
    """fn as a C callback body: an exception is kept and reported as 1."""
    def body(*args):
        try:
            fn(*args)
            return 0
        except BaseException as error:  # noqa: B902 - re-raised by fail()
            if pending() is None:
                _local.pending = error
            return 1
    return body


def pending():
    """The exception a callback raised during this thread's C call, or None."""
    return getattr(_local, "pending", None)


def fail():
    """Raise what made this thread's last C call fail."""
    error, _local.pending = pending(), None
    if error is not None:
        raise error
    raise TalosError(lib.talos_last_error().decode())


def ok(status):
    """For int32 status returns: TALOS_ERR (-1) raises."""
    if status < 0:
        fail()
    return status


index = ok


def boolean(status):
    """For int32 boolean/status returns: TALOS_ERR (-1) raises, else bool."""
    return bool(ok(status))


def value(result, failure):
    """For returns whose failure value is also a valid result (0 from
    talos_state_machine_state): the call failed only when it also left a
    talos_last_error(), which a call that succeeds clears."""
    if result == failure and lib.talos_last_error():
        fail()
    return result


def handle(pointer):
    if not pointer:
        fail()
    return pointer


def encode(text):
    return text.encode() if isinstance(text, str) else text


INT32_MIN, INT32_MAX = -(1 << 31), (1 << 31) - 1
INT64_MIN, INT64_MAX = -(1 << 63), (1 << 63) - 1
UINT32_MAX = (1 << 32) - 1
UINT64_MAX = (1 << 64) - 1


def check_int(value, lo, hi, what):
    """Checks that `value` is an int (not bool) in [lo, hi], preventing silent
    ctypes modulo wraparound."""
    if isinstance(value, bool) or not isinstance(value, int):
        raise TypeError(f"{what} must be an int, got {type(value).__name__}")
    if not lo <= value <= hi:
        raise ValueError(f"{what} out of range [{lo}, {hi}]: {value}")
    return int(value)


def duration_ns(seconds, what):
    """Converts a finite duration in seconds to int64 nanoseconds without
    letting ctypes wrap c_int64."""
    if isinstance(seconds, bool) or not isinstance(seconds, (int, float)):
        raise TypeError(
            f"{what} must be a number, got {type(seconds).__name__}")
    if isinstance(seconds, int):
        ns = seconds * 1_000_000_000
    else:
        scaled = seconds * 1e9
        if not math.isfinite(scaled):
            raise ValueError(
                f"{what} overflows int64 nanoseconds: {seconds!r}")
        ns = round(scaled)
    if not INT64_MIN <= ns <= INT64_MAX:
        raise ValueError(f"{what} overflows int64 nanoseconds: {seconds!r}")
    return ns
