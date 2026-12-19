"""RoboRIO UDP wire frame, State, Command, Driver Station, and boot-id decoders.

Leaf module of `tools/rio_loop`: standard library only (`re`, `struct`).
Decodes protocol version 15 frames matching `talOS/hardware/messages.cc`,
`talOS/hardware/gateway_health.cc`, `talOS/protocol/frame.h`, and
`talOS/driver_station/driver_station.cc`, plus gateway boot-id agreement checks
(REQ-SAFE-11).
"""

import re
import struct

# What the scenario decodes of the RoboRIO link, as talOS/hardware/messages.cc
# and talOS/protocol/frame.h encode it at protocol version 15. A frame of
# another version fails the run rather than being misread: a layout change
# updates this decoder (AGENTS.md#hard-boundaries).
PROTOCOL_VERSION = 15
FRAME_MAGIC = 0x4F4952534F4C4154
FRAME_HEADER = struct.Struct("<QHHHHQQII")
STATE_FRAME, COMMAND_FRAME, DRIVER_STATION_FRAME = 20, 21, 24
TUNING_FRAME, TUNING_ACK_FRAME, GATEWAY_HEALTH_FRAME = 26, 27, 28
# boot, config, sample_time_us; overrun, max_tick_us, watchdog_stall,
# neutral_send_failure, restore_attempt, sensor_fault_mask, encoder_fault_mask,
# motor_unlicensed_mask, flags.
GATEWAY_HEALTH = struct.Struct("<3Q9I")
# config, boot, epoch, sample time, last command sequence, clock probe, tick
# sequence, build revision; build program and dirty; flags; eight u8 counts.
STATE_BASE = struct.Struct("<8QBBI8B")
# id, valid, position (f64), velocity (f64), voltage_mv (i16), stator tenths
# (i16), two 24-bit ages (6 B), faults, temperature tenths (i16), supply (i16).
MOTOR_SAMPLE = struct.Struct("<HBddhh6sIhh")
SENSOR_SAMPLE_SIZE = 29
DIGITAL_INPUT_SAMPLE_SIZE = 3
DIGITAL_OUTPUT_SAMPLE = struct.Struct("<HB")
ANALOG_INPUT_SAMPLE_SIZE = 14
ENCODER_SAMPLE_SIZE = 22
PWM_SAMPLE = struct.Struct("<HBf")
LED_SAMPLE = struct.Struct("<HB")
HEALTH_SAMPLE_SIZE = 31
# rejected commands, neutralized motors, apply failures, device resets.
COUNTERS = struct.Struct("<4I")
# config, boot, epoch, observed time; motor, digital, PWM, and LED counts.
COMMAND_BASE = struct.Struct("<4Q4H")
MOTOR_REQUEST = struct.Struct("<HBBdd")
DIGITAL_OUTPUT_REQUEST = struct.Struct("<HB")
DIGITAL_OUTPUT_REQUEST_SIZE = DIGITAL_OUTPUT_REQUEST.size
# id, mode (0 no pulse, 1 a pulse), output.
PWM_REQUEST = struct.Struct("<HBd")
PWM_REQUEST_SIZE = PWM_REQUEST.size
# id, mode, r, g, b, w, start_index, count, rate_hz, brightness.
LED_REQUEST = struct.Struct("<HB4BHHfB")
LED_REQUEST_SIZE = LED_REQUEST.size
NEUTRAL_MODE = 0
FLAG_CONFIGURED, FLAG_ENABLED = 1, 2
FLAG_COMMAND_ACTIVE, FLAG_HARDWARE_FAULT = 4, 8
# The Driver Station payload's fixed start (talOS/driver_station/
# driver_station.cc Encode): sample time, mode since, boot, FMS flags.
DRIVER_STATION_PREFIX = struct.Struct("<3QI")
DS_ATTACHED, DS_ENABLED, DS_ESTOP = 1, 4, 64
# The bridge's line for each gateway boot it accepts a State of.
GATEWAY_BOOT = re.compile(r"^hardware_node: gateway boot (\d+): ",
                          re.MULTILINE)


def decode_frame(data):
    """(type, sequence, payload) of one talOS frame, or None if not one."""
    if len(data) < FRAME_HEADER.size:
        return None
    (magic, version, header_size, frame_type, _flags, sequence, _time_us,
     payload_size, _reserved) = FRAME_HEADER.unpack_from(data)
    if magic != FRAME_MAGIC:
        return None
    if version != PROTOCOL_VERSION or header_size != FRAME_HEADER.size:
        raise RuntimeError(
            f"frame of protocol version {version} (header {header_size} "
            f"bytes); this script decodes version {PROTOCOL_VERSION}: "
            f"update its decoder with the layout change")
    payload = data[header_size:]
    if len(payload) != payload_size:
        raise RuntimeError(f"frame payload of {len(payload)} bytes, header "
                           f"says {payload_size}")
    return frame_type, sequence, payload


def decode_state(payload):
    """The fields of a State this scenario judges, as a dict."""
    (config, boot, epoch, sample_us, last_command_sequence, _probe,
     sequence, _revision, _program, _dirty, flags, motor_count, sensor_count,
     digital_input_count, digital_output_count, analog_input_count,
     encoder_count, pwm_count, led_count) = STATE_BASE.unpack_from(payload)
    expected = (STATE_BASE.size + motor_count * MOTOR_SAMPLE.size +
                sensor_count * SENSOR_SAMPLE_SIZE +
                digital_input_count * DIGITAL_INPUT_SAMPLE_SIZE +
                digital_output_count * DIGITAL_OUTPUT_SAMPLE.size +
                analog_input_count * ANALOG_INPUT_SAMPLE_SIZE +
                encoder_count * ENCODER_SAMPLE_SIZE +
                pwm_count * PWM_SAMPLE.size + led_count * LED_SAMPLE.size +
                HEALTH_SAMPLE_SIZE + COUNTERS.size)
    if len(payload) != expected:
        raise RuntimeError(f"State of {len(payload)} bytes, its counts give "
                           f"{expected}: update this script's decoder")
    offset = STATE_BASE.size
    motors = []
    for _ in range(motor_count):
        (motor_id, valid, _position, velocity_rps, voltage_mv, *_rest) = (
            MOTOR_SAMPLE.unpack_from(payload, offset))
        motors.append((motor_id, bool(valid), velocity_rps,
                       voltage_mv * 0.001))
        offset += MOTOR_SAMPLE.size
    offset += (sensor_count * SENSOR_SAMPLE_SIZE +
               digital_input_count * DIGITAL_INPUT_SAMPLE_SIZE)
    digital_outputs = []
    for _ in range(digital_output_count):
        output_id, dflags = DIGITAL_OUTPUT_SAMPLE.unpack_from(payload, offset)
        digital_outputs.append((output_id, dflags & 1, (dflags >> 1) & 1))
        offset += DIGITAL_OUTPUT_SAMPLE.size
    offset += (analog_input_count * ANALOG_INPUT_SAMPLE_SIZE +
               encoder_count * ENCODER_SAMPLE_SIZE)
    pwm_outputs = []
    for _ in range(pwm_count):
        pwm_outputs.append(PWM_SAMPLE.unpack_from(payload, offset))
        offset += PWM_SAMPLE.size
    leds = []
    for _ in range(led_count):
        leds.append(LED_SAMPLE.unpack_from(payload, offset))
        offset += LED_SAMPLE.size
    rejected, _neutralized, apply_failures, resets = COUNTERS.unpack_from(
        payload, len(payload) - COUNTERS.size)
    return {
        "sequence": sequence, "sample_us": sample_us, "epoch": epoch,
        "flags": flags, "last_command_sequence": last_command_sequence,
        "motors": motors, "digital_outputs": digital_outputs,
        "pwm_outputs": pwm_outputs, "leds": leds,
        "apply_failures": apply_failures, "resets": resets,
        "rejected": rejected, "boot": boot, "config": config,
    }


def decode_command(payload):
    """(observed_time_us, [(motor id, mode)]) of a Command."""
    (_config, _boot, _epoch, observed_us, motor_count, digital_count,
     pwm_count, led_count) = COMMAND_BASE.unpack_from(payload)
    expected = (COMMAND_BASE.size + motor_count * MOTOR_REQUEST.size +
                digital_count * DIGITAL_OUTPUT_REQUEST_SIZE +
                pwm_count * PWM_REQUEST_SIZE + led_count * LED_REQUEST_SIZE)
    if len(payload) != expected:
        raise RuntimeError(f"Command of {len(payload)} bytes, its counts give "
                           f"{expected}: update this script's decoder")
    motors = []
    for i in range(motor_count):
        offset = COMMAND_BASE.size + i * MOTOR_REQUEST.size
        motor_id, mode, _slot, _demand, _feedforward = (
            MOTOR_REQUEST.unpack_from(payload, offset))
        motors.append((motor_id, mode))
    return observed_us, motors


def command_identity(payload):
    """What Gateway::Accept's count turns on in a Command besides its
    observation and sequence, as a dict: its config, boot and epoch, its
    device ids (motors, digital outputs, PWM outputs, LEDs, in order), and
    whether it drives nothing by gateway.cc's DrivesNothing."""
    (config, boot, epoch, _observed, motor_count, digital_count,
     pwm_count, led_count) = COMMAND_BASE.unpack_from(payload)
    offset = COMMAND_BASE.size
    nothing = True
    motor_ids, digital_ids, pwm_ids, led_ids = [], [], [], []
    for _ in range(motor_count):
        motor_id, mode, slot, demand, feedforward = (
            MOTOR_REQUEST.unpack_from(payload, offset))
        motor_ids.append(motor_id)
        nothing = (nothing and mode == NEUTRAL_MODE and slot <= 2 and
                   demand == 0 and feedforward == 0)
        offset += MOTOR_REQUEST.size
    for _ in range(digital_count):
        output_id, value = DIGITAL_OUTPUT_REQUEST.unpack_from(payload, offset)
        digital_ids.append(output_id)
        nothing = nothing and not value
        offset += DIGITAL_OUTPUT_REQUEST.size
    for _ in range(pwm_count):
        output_id, mode, _output = PWM_REQUEST.unpack_from(payload, offset)
        pwm_ids.append(output_id)
        nothing = nothing and mode == 0
        offset += PWM_REQUEST.size
    for _ in range(led_count):
        led_id, mode, *_rest = LED_REQUEST.unpack_from(payload, offset)
        led_ids.append(led_id)
        nothing = nothing and mode == 0
        offset += LED_REQUEST.size
    return {"config": config, "boot": boot, "epoch": epoch,
            "ids": (tuple(motor_ids), tuple(digital_ids), tuple(pwm_ids),
                    tuple(led_ids)),
            "drives_nothing": nothing}


def state_ids(state):
    """A State's device ids in the order command_identity gives a
    Command's: the configuration's motors, digital outputs, PWM outputs, LEDs."""
    return (tuple(m[0] for m in state["motors"]),
            tuple(d[0] for d in state["digital_outputs"]),
            tuple(p[0] for p in state["pwm_outputs"]),
            tuple(l[0] for l in state.get("leds", ())))


def decode_gateway_health(payload):
    """The fields of a GatewayHealth frame (type 28), as a dict."""
    if len(payload) != GATEWAY_HEALTH.size:
        raise RuntimeError(
            f"GatewayHealth of {len(payload)} bytes, expected "
            f"{GATEWAY_HEALTH.size}: update this script's decoder")
    (boot, config, sample_us, loop_overruns, max_tick_us, watchdog_stalls,
     neutral_send_failures, restore_attempts, sensor_fault_mask,
     encoder_fault_mask, motor_unlicensed_mask, flags) = (
         GATEWAY_HEALTH.unpack_from(payload))
    return {
        "boot": boot, "config": config, "sample_us": sample_us,
        "loop_overrun_count": loop_overruns, "max_tick_us": max_tick_us,
        "watchdog_stall_count": watchdog_stalls,
        "neutral_send_failure_count": neutral_send_failures,
        "restore_attempt_count": restore_attempts,
        "sensor_fault_mask": sensor_fault_mask,
        "encoder_fault_mask": encoder_fault_mask,
        "motor_unlicensed_mask": motor_unlicensed_mask, "flags": flags,
    }


def decode_driver_station(payload):
    """The mode fields of a Driver Station packet, as a dict."""
    if len(payload) < DRIVER_STATION_PREFIX.size:
        raise RuntimeError(f"Driver Station packet of {len(payload)} bytes: "
                           f"update this script's decoder")
    sample_us, mode_since_us, boot, flags = (
        DRIVER_STATION_PREFIX.unpack_from(payload))
    return {"sample_us": sample_us, "mode_since_us": mode_since_us,
            "boot": boot, "flags": flags}


def gateway_boot(bridge_text, states):
    """The boot id of one scenario's RoboRIO program run.

    The bridge prints a line for each gateway boot it accepts a State of
    (HardwareNode::ReportGatewayBuild), and every State the relay recorded
    carries the boot too: both must name the same one, and it is never 0.
    """
    printed = {int(boot) for boot in GATEWAY_BOOT.findall(bridge_text)}
    recorded = {state["boot"] for state in states}
    if len(printed) != 1 or recorded != printed:
        raise RuntimeError(
            f"one RoboRIO program run is one gateway boot, but the bridge "
            f"reported boots {sorted(printed)} and the States carried "
            f"{sorted(recorded)}")
    boot = printed.pop()
    if boot == 0:
        raise RuntimeError("the RoboRIO program ran with boot id 0")
    return boot


def check_boots_differ(boots):
    """Every RoboRIO program start of a run has its own boot id ({scenario:
    boot id}): a reused one would let a command built against one start's
    State pass the next start's boot check, and a consumer would order the
    new start's restarted clock after the old one (REQ-SAFE-11)."""
    if len(set(boots.values())) != len(boots):
        raise RuntimeError(f"RoboRIO program starts reused a boot id: "
                           f"{boots}")


def gateway_enabled(flags):
    """driver_station::GatewayEnabled: attached, enabled, not e-stopped."""
    return (flags & (DS_ATTACHED | DS_ENABLED | DS_ESTOP) ==
            DS_ATTACHED | DS_ENABLED)
