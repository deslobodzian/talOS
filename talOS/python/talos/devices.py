"""Robot hardware for talOS nodes, over talOS/devices (C++).

    self.roller = talos.Motor(node, "roller")    # [motors.roller]
    self.beam = talos.DigitalInput(node, "beam")  # [digital_inputs.beam]
    self.ds = talos.DriverStation(node)          # what the bridge forwards

Take handles in __init__. Output commands (Motor.set_* and stop(),
DigitalOutput.set, PwmOutput.set and stop()) are taken only inside update()
and apply to the flush right after it; outputs that update() did not set are
neutral (a PWM output's neutral is off: no pulse; set(0.0) is the centre
pulse). From __init__, an every() timer or a callback they raise TalosError
naming the device, since such a command would reach the hardware for at most
one tick. Motors, digital outputs and PWM outputs are neutral while
talos.robot_enabled(node) is false, and in any tick in which no talos.Target
of the node returned a target from a get() (or source) made during that
update(): drive only from what get() returns. The request still goes out,
and the first such tick of an enabled spell in which update() set an output
non-neutral prints one line on the node's stderr. talos.allow_untargeted_outputs(node) lifts the
target half for a test or bench fixture. Motor demands clamp to configured
limits; non-finite input neutralizes the motor. Feedback is in mechanism
units and reads 0 (connected False) until the first state.
"""

from __future__ import annotations

from collections.abc import Callable
import ctypes
import dataclasses
from datetime import timedelta
import enum
import math
from typing import TYPE_CHECKING, Any

from talos import _abi
from talos._abi import TalosError, lib
from talos._dynamic_actions import (DynamicActionSpec, DynamicActions,
                                    DynamicCompareOp, DynamicUntilSpec)
from talos._messages import message_type
from talos.units import (Angle, AngleLike, AngularVelocity, Current,
                         CurrentLike, VelocityLike, Voltage, VoltageLike,
                         base_value)

if TYPE_CHECKING:
    from talos import Message, Node


class Mode(enum.IntEnum):
    """A motor request's control mode (talos::hardware::Mode)."""
    NEUTRAL = _abi.MODE_NEUTRAL
    DUTY_CYCLE = _abi.MODE_DUTY_CYCLE
    VOLTAGE = _abi.MODE_VOLTAGE
    VELOCITY = _abi.MODE_VELOCITY
    POSITION = _abi.MODE_POSITION
    MOTION_MAGIC = _abi.MODE_MOTION_MAGIC
    TORQUE_CURRENT = _abi.MODE_TORQUE_CURRENT
    VELOCITY_TORQUE_CURRENT = _abi.MODE_VELOCITY_TORQUE_CURRENT
    POSITION_TORQUE_CURRENT = _abi.MODE_POSITION_TORQUE_CURRENT
    MOTION_MAGIC_TORQUE_CURRENT = _abi.MODE_MOTION_MAGIC_TORQUE_CURRENT
    MOTION_MAGIC_EXPO = _abi.MODE_MOTION_MAGIC_EXPO
    MOTION_MAGIC_EXPO_TORQUE_CURRENT = _abi.MODE_MOTION_MAGIC_EXPO_TORQUE_CURRENT


class LedMode(enum.IntEnum):
    """A CANdle LED request mode (talos::hardware::LedMode)."""
    OFF = _abi.LED_MODE_OFF
    SOLID = _abi.LED_MODE_SOLID
    STROBE = _abi.LED_MODE_STROBE
    RAINBOW = _abi.LED_MODE_RAINBOW
    SINGLE_FADE = _abi.LED_MODE_SINGLE_FADE
    LARSON = _abi.LED_MODE_LARSON
    COLOR_FLOW = _abi.LED_MODE_COLOR_FLOW


def robot_enabled(node: Node) -> bool:
    """Whether this node's outputs reach the hardware."""
    return _abi.boolean(lib.talos_robot_enabled(node._handle))


def allow_untargeted_outputs(node: Node) -> None:
    """Lifts the live-target half of the flush's gate for this node
    (talos::AllowUntargetedOutputs, AGENTS.md): its outputs are then sent
    as set whenever talos.robot_enabled(node), whether or not a talos.Target
    returned a target that tick. For a test or bench fixture with no
    producer by design; --describe and the registry mark its hardware
    request "untargeted_outputs". Call in __init__; afterwards it raises
    TalosError."""
    _abi.ok(lib.talos_allow_untargeted_outputs(node._handle))


def hardware_sample_time_ns(node: Node) -> int | None:
    """When the gateway sampled the latest accepted hardware state, as an
    int of nanoseconds on the node clock (the one node.now reads in
    seconds), or None: before any state, while it is stale, and until the
    bridge's clock mapping has converged (HardwareLink::sample_time).
    Absolute mapping error is bounded by /hw/status clock_offset_uncertainty_us
    under the documented relative oscillator drift assumption."""
    sampled = ctypes.c_int64()
    found = _abi.ok(lib.talos_hardware_sample_time(node._handle,
                                                   ctypes.byref(sampled)))
    return sampled.value if found else None


class _OnNode:
    """A wrapper over one native node's endpoint or device. It holds the
    talos.Node (`_owner`), which holds the node's owner (a talos.testing.Sim),
    so the native node lives as long as any wrapper that can reach it. Its
    handle reads raise TalosError once the node has been torn down."""

    def __init__(self, node: Node) -> None:
        self._owner = node

    @property
    def _node(self):
        return self._owner._handle


_INT64_MAX = (1 << 63) - 1


def _max_age_ns(max_age):
    """Converts a fresh(max_age) bound (seconds, timedelta, or None) to
    int64 nanoseconds for the C ABI: -1 for None (default command timeout),
    None for NaN or negative (caller returns False), clamped to INT64_MAX
    for +inf or values >= INT64_MAX ns so c_int64 never wraps negative."""
    if max_age is None:
        return -1
    if isinstance(max_age, timedelta):
        ns = ((max_age.days * 86400 + max_age.seconds) * 1_000_000
              + max_age.microseconds) * 1000
        return None if ns < 0 else min(ns, _INT64_MAX)
    if isinstance(max_age, bool) or not isinstance(max_age, (int, float)):
        raise TypeError(
            f"max_age must be a number, timedelta, or None, got "
            f"{type(max_age).__name__}")
    if isinstance(max_age, int):
        if max_age < 0:
            return None
        return min(max_age * 1_000_000_000, _INT64_MAX)
    if math.isnan(max_age) or max_age < 0:
        return None
    if math.isinf(max_age) or max_age >= _INT64_MAX / 1e9:
        return _INT64_MAX
    return min(round(max_age * 1e9), _INT64_MAX)


class HardwareLink(_OnNode):
    """Accepted hardware state; ages are seconds since publication."""

    def __init__(self, node: Node) -> None:
        super().__init__(node)
        # Attach the C++ extension during construction, before the loop starts.
        _abi.ok(lib.talos_hardware_fresh(self._node, -1))

    @property
    def enabled(self) -> bool:
        """Whether this node's outputs reach the hardware."""
        return robot_enabled(self._owner)

    def fresh(self, max_age: float | timedelta | None = None) -> bool:
        """Whether state is younger than max_age (default command timeout)."""
        node = self._node
        ns = _max_age_ns(max_age)
        if ns is None:
            return False
        return _abi.boolean(lib.talos_hardware_fresh(node, ns))

    @property
    def age(self) -> float:
        """Seconds since the accepted state was published; inf before any."""
        ns = ctypes.c_int64()
        found = _abi.ok(lib.talos_hardware_age(self._node, ctypes.byref(ns)))
        return ns.value / 1e9 if found else math.inf

    @property
    def sample_time(self) -> int | None:
        """Gateway sample time as integer node-clock nanoseconds, or None."""
        return hardware_sample_time_ns(self._owner)

    @property
    def output_interruptions(self) -> int:
        """How many times this node's outputs may have gone neutral whatever
        it requested: an int that never decreases, already advanced in the
        update() that builds the first request able to drive after one
        (HardwareLink::output_interruptions in talOS/devices/devices.h says
        what it counts and what it does not)."""
        count = ctypes.c_uint64()
        _abi.ok(lib.talos_hardware_output_interruptions(self._node,
                                                        ctypes.byref(count)))
        return count.value


class _Device(_OnNode):
    _KIND = None

    def __init__(self, node: Node, name: str) -> None:
        super().__init__(node)
        self._index = _abi.index(
            lib.talos_device(self._node, self._KIND, _abi.encode(name)))


class _Input(_Device):
    _SAMPLE = None  # its talos_*_sample entry point

    def _sample(self):
        sample = _abi.Sample()
        _abi.ok(self._SAMPLE(self._node, self._index, sample))
        return sample

    @property
    def connected(self) -> bool:
        return bool(self._sample().valid)


class _TimedInput(_Input):
    _TIME = None  # its talos_*_time entry point

    def _time(self, velocity):
        sampled = ctypes.c_int64()
        found = _abi.ok(self._TIME(
            self._node, self._index, velocity, ctypes.byref(sampled)))
        return sampled.value if found else None


class _Rotations:
    """position and velocity of a rotational sensor's sample."""

    @property
    def position(self) -> float:  # rotations
        return self._sample().position

    @property
    def velocity(self) -> float:  # rotations/s
        return self._sample().velocity


class _PositionTimedInput(_Rotations, _TimedInput):
    _AGE = None  # its talos_*_age entry point

    def _age(self, velocity):
        age = ctypes.c_int64()
        found = _abi.ok(self._AGE(
            self._node, self._index, velocity, ctypes.byref(age)))
        return age.value if found else None

    @property
    def position_time(self) -> int | None:
        """Acquisition time, integer node-clock ns, or None if unavailable."""
        return self._time(False)

    @property
    def velocity_time(self) -> int | None:
        """Acquisition time, integer node-clock ns, or None if unavailable."""
        return self._time(True)

    @property
    def position_age(self) -> int | None:
        """The position sample's age at the State it arrived in, integer ns:
        read from the State, so known without the clock mapping position_time
        needs. None unless connected, or when the age is unknown."""
        return self._age(False)

    @property
    def velocity_age(self) -> int | None:
        """The velocity sample's age at its State, integer ns, or None, as
        position_age."""
        return self._age(True)


class _Rezeroable:
    _REZERO = None
    _ZEROED = None

    def _rezero(self, offset_rot=0):
        _abi.ok(self._REZERO(self._node, self._index, offset_rot))

    @property
    def zeroed(self) -> bool:
        """Whether a rezero holds: False until one takes (a restarted node
        starts unzeroed), and again once one is dropped: on a gateway boot
        change, a reset that masks this device in the next gateway State, or
        any device reset across a sequence gap. A disconnect keeps it, and so
        does every reset of a motor whose config sets
        position_frame = "absolute". A dropped zero keeps its offset
        (dropping does not move position or yaw). Motor set_position and
        set_motion_magic go out neutral while no rezero holds, unless
        position_frame = "absolute" (a remote CANcoder's frame, usable from
        the first state)."""
        return _abi.boolean(self._ZEROED(self._node, self._index))


class Motor(_Rezeroable, _PositionTimedInput):
    _KIND = _abi.DEVICE_MOTOR
    _SAMPLE = lib.talos_motor_sample
    _TIME = lib.talos_motor_time
    _AGE = lib.talos_motor_age
    _REZERO = lib.talos_motor_rezero
    _ZEROED = lib.talos_motor_zeroed

    def rezero(self, position_rot: float = 0) -> None:
        """Set the node-shared software position on connected finite feedback.

        Position goals use this frame; soft limits remain hardware coordinates.
        Disconnected/non-finite feedback or input, or a position sample older
        than two status periods at its State (C++ RezeroAgeBound), leaves the
        offset unchanged: zeroed stays as it was, so retry on a later tick.
        """
        self._rezero(position_rot)

    @property
    def clamped_count(self) -> int:
        """Number of setter calls clamped or neutralized for non-finite input."""
        count = _abi.c_uint64()
        _abi.ok(lib.talos_motor_clamped_count(
            self._node, self._index, ctypes.byref(count)))
        return count.value

    @property
    def hardware_index(self) -> int:
        """This motor's slot index in configured motor order (0..kMaxMotors-1,
        the bit position in /hw/status motor_fault_mask)."""
        return _abi.ok(lib.talos_motor_hardware_index(self._node, self._index))

    def set_duty_cycle(self, fraction: float) -> None:  # [-1, 1]
        self._set(Mode.DUTY_CYCLE, fraction)

    def set_voltage(self, volts: VoltageLike) -> None:
        self._set(Mode.VOLTAGE, base_value(volts, Voltage))

    def set_velocity(
        self, rps: VelocityLike, ff_volts: VoltageLike = 0.0, slot: int = 0
    ) -> None:  # onboard PID
        self._loop(Mode.VELOCITY, rps, AngularVelocity, ff_volts, Voltage, slot)

    def set_position(
        self, rot: AngleLike, ff_volts: VoltageLike = 0.0, slot: int = 0
    ) -> None:  # onboard PID
        self._loop(Mode.POSITION, rot, Angle, ff_volts, Voltage, slot)

    def set_motion_magic(
        self, rot: AngleLike, ff_volts: VoltageLike = 0.0, slot: int = 0
    ) -> None:  # onboard profile
        self._loop(Mode.MOTION_MAGIC, rot, Angle, ff_volts, Voltage, slot)

    def set_velocity_torque_current(
        self, rps: VelocityLike, ff_amps: CurrentLike = 0.0, slot: int = 0
    ) -> None:
        self._loop(Mode.VELOCITY_TORQUE_CURRENT, rps, AngularVelocity, ff_amps, Current, slot)

    def set_position_torque_current(
        self, rot: AngleLike, ff_amps: CurrentLike = 0.0, slot: int = 0
    ) -> None:
        self._loop(Mode.POSITION_TORQUE_CURRENT, rot, Angle, ff_amps, Current, slot)

    def set_motion_magic_torque_current(
        self, rot: AngleLike, ff_amps: CurrentLike = 0.0, slot: int = 0
    ) -> None:
        self._loop(Mode.MOTION_MAGIC_TORQUE_CURRENT, rot, Angle, ff_amps, Current, slot)

    def set_motion_magic_expo(
        self, rot: AngleLike, ff_volts: VoltageLike = 0.0, slot: int = 0
    ) -> None:
        self._loop(Mode.MOTION_MAGIC_EXPO, rot, Angle, ff_volts, Voltage, slot)

    def set_motion_magic_expo_torque_current(
        self, rot: AngleLike, ff_amps: CurrentLike = 0.0, slot: int = 0
    ) -> None:
        self._loop(Mode.MOTION_MAGIC_EXPO_TORQUE_CURRENT, rot, Angle, ff_amps, Current, slot)

    def set_torque_current(self, amperes: CurrentLike) -> None:
        """Stator current, amperes, through Phoenix TorqueCurrentFOC
        (Motor::set_torque_current). Raises TalosError naming the motor and
        the key unless its config sets foc = true and
        max_torque_current_a > 0; clamped to +-max_torque_current_a
        (clamped_count counts it); non-finite is neutral. 0.0 is a driving
        request, not neutral; stop() is neutral. What the motor does at
        exactly 0 A: talOS/hardware/README.md, Supported Hardware Requests."""
        self._set(Mode.TORQUE_CURRENT, base_value(amperes, Current))

    def stop(self) -> None:
        self._set(Mode.NEUTRAL, 0.0)

    @property
    def voltage(self) -> float:  # applied volts
        return self._sample().voltage

    @property
    def current(self) -> float:  # stator amps
        return self._sample().current

    @property
    def temperature_c(self) -> float:
        """Motor controller temperature in Celsius."""
        return self._sample().temperature_c

    @property
    def supply_current_a(self) -> float:
        """Supply current in amps, distinct from current (stator amps)."""
        return self._sample().supply_current_a

    @property
    def forward_limit(self) -> bool:
        """Whether the TalonFX's forward hardware limit switch is asserted
        (Motor::forward_limit): False unless connected; otherwise read from a
        FaultField signal under 50 ms old (cleared once it is staler)."""
        return bool(self._sample().forward_limit)

    @property
    def reverse_limit(self) -> bool:
        """Whether the TalonFX's reverse hardware limit switch is asserted
        (Motor::reverse_limit): False unless connected; otherwise read from a
        FaultField signal under 50 ms old (cleared once it is staler)."""
        return bool(self._sample().reverse_limit)

    def _loop(self, mode, demand, kind, ff, ff_kind, slot):
        self._set(mode, base_value(demand, kind),
                  base_value(ff, ff_kind), slot)

    def _set(self, mode, demand, ff_volts=0.0, slot=0):
        slot = _abi.check_int(slot, _abi.INT32_MIN, _abi.INT32_MAX, "slot")
        _abi.ok(lib.talos_motor_set(self._node, self._index, mode, demand,
                                    ff_volts, slot))


class CANcoder(_PositionTimedInput):
    _KIND = _abi.DEVICE_CANCODER
    _SAMPLE = lib.talos_sensor_sample
    _TIME = lib.talos_sensor_time
    _AGE = lib.talos_sensor_age


class Gyro(_Rezeroable, _TimedInput):
    """A Pigeon2. Rotations and rotations/s, CCW+."""
    _KIND = _abi.DEVICE_GYRO
    _SAMPLE = lib.talos_sensor_sample
    _TIME = lib.talos_sensor_time
    _REZERO = lib.talos_gyro_rezero
    _ZEROED = lib.talos_gyro_zeroed

    @property
    def yaw_time(self) -> int | None:
        """Acquisition time, integer node-clock ns, or None if unavailable."""
        return self._time(False)

    @property
    def yaw_rate_time(self) -> int | None:
        """Acquisition time, integer node-clock ns, or None if unavailable."""
        return self._time(True)

    def rezero(self, yaw_rot: float = 0) -> None:
        """Set node-shared software yaw on connected finite feedback/input."""
        self._rezero(yaw_rot)

    @property
    def yaw(self) -> float:
        return self._sample().position

    @property
    def yaw_rate(self) -> float:
        return self._sample().velocity

    @property
    def pitch(self) -> float:
        return self._sample().pitch_rot

    @property
    def roll(self) -> float:
        return self._sample().roll_rot


class CANrange(_Device):
    """CANrange Time-of-Flight distance and proximity sensor (talos::CANrange)."""
    _KIND = _abi.DEVICE_CANRANGE
    _SAMPLE = lib.talos_sensor_sample

    def _sample(self):
        sample = _abi.Sample()
        _abi.ok(self._SAMPLE(self._node, self._index, sample))
        return sample

    @property
    def valid(self) -> bool:
        return bool(self._sample().valid)

    @property
    def distance_m(self) -> float:
        return self._sample().position

    @property
    def detected(self) -> bool:
        return bool(self._sample().detected)

    @property
    def signal_strength(self) -> float:
        return self._sample().velocity

    @property
    def distance_std_dev_m(self) -> float:
        return self._sample().pitch_rot


_UINT8_MAX = 255
_UINT16_MAX = 65535
_DEFAULT_LED_RATE_HZ = 4.0
_DEFAULT_LED_BRIGHTNESS = 255


class CANdle(_Device):
    """CANdle addressable LED controller (talos::CANdle)."""
    _KIND = _abi.DEVICE_CANDLE

    @property
    def valid(self) -> bool:
        return _abi.boolean(lib.talos_candle_valid(self._node, self._index))

    def set_off(self) -> None:
        _abi.ok(lib.talos_candle_set_off(self._node, self._index))

    def set_solid(self, r: int, g: int, b: int, w: int = 0,
                  start_index: int = 0, count: int = 0,
                  brightness: int = _DEFAULT_LED_BRIGHTNESS) -> None:
        r = _abi.check_int(r, 0, _UINT8_MAX, "r")
        g = _abi.check_int(g, 0, _UINT8_MAX, "g")
        b = _abi.check_int(b, 0, _UINT8_MAX, "b")
        w = _abi.check_int(w, 0, _UINT8_MAX, "w")
        start_index = _abi.check_int(
            start_index, 0, _UINT16_MAX, "start_index")
        count = _abi.check_int(count, 0, _UINT16_MAX, "count")
        brightness = _abi.check_int(brightness, 0, _UINT8_MAX, "brightness")
        _abi.ok(lib.talos_candle_set_solid(
            self._node, self._index, r, g, b, w, start_index, count,
            brightness))

    def set_animation(self, mode: LedMode | int, r: int = 0, g: int = 0,
                      b: int = 0, w: int = 0,
                      rate_hz: float = _DEFAULT_LED_RATE_HZ,
                      start_index: int = 0, count: int = 0,
                      brightness: int = _DEFAULT_LED_BRIGHTNESS) -> None:
        mode = _abi.check_int(mode, _abi.INT32_MIN, _abi.INT32_MAX, "mode")
        r = _abi.check_int(r, 0, _UINT8_MAX, "r")
        g = _abi.check_int(g, 0, _UINT8_MAX, "g")
        b = _abi.check_int(b, 0, _UINT8_MAX, "b")
        w = _abi.check_int(w, 0, _UINT8_MAX, "w")
        start_index = _abi.check_int(
            start_index, 0, _UINT16_MAX, "start_index")
        count = _abi.check_int(count, 0, _UINT16_MAX, "count")
        brightness = _abi.check_int(brightness, 0, _UINT8_MAX, "brightness")
        _abi.ok(lib.talos_candle_set_animation(
            self._node, self._index, mode, r, g, b, w, rate_hz,
            start_index, count, brightness))


class DigitalInput(_Input):
    _KIND = _abi.DEVICE_DIGITAL_INPUT
    _SAMPLE = lib.talos_digital_input_sample

    @property
    def value(self) -> bool:
        return bool(self._sample().value)


class AnalogInput(_Input):
    _KIND = _abi.DEVICE_ANALOG_INPUT
    _SAMPLE = lib.talos_analog_input_sample

    @property
    def voltage(self) -> float:
        return self._sample().voltage


class Encoder(_Rotations, _Input):
    _KIND = _abi.DEVICE_ENCODER
    _SAMPLE = lib.talos_encoder_sample


class DigitalOutput(_Device):
    _KIND = _abi.DEVICE_DIGITAL_OUTPUT

    def set(self, value: bool) -> None:
        _abi.ok(lib.talos_digital_output_set(self._node, self._index,
                                             int(bool(value))))


class PwmOutput(_Device):
    _KIND = _abi.DEVICE_PWM

    def set(self, output: float) -> None:
        """A pulse for `output`, clamped to [-1, 1]: 0 is the 1.5 ms centre
        pulse. A non-finite output sends no pulse."""
        _abi.ok(lib.talos_pwm_set(self._node, self._index, output))

    def stop(self) -> None:
        """No pulse in this tick's flush, the same as not calling set() in
        this update()."""
        _abi.ok(lib.talos_pwm_stop(self._node, self._index))


class Alliance(enum.IntEnum):
    """talos::driver_station::Alliance."""
    UNKNOWN = _abi.ALLIANCE_UNKNOWN
    RED = _abi.ALLIANCE_RED
    BLUE = _abi.ALLIANCE_BLUE


class MatchType(enum.IntEnum):
    """talos::driver_station::MatchType."""
    NONE = _abi.MATCH_TYPE_NONE
    PRACTICE = _abi.MATCH_TYPE_PRACTICE
    QUALIFICATION = _abi.MATCH_TYPE_QUALIFICATION
    ELIMINATION = _abi.MATCH_TYPE_ELIMINATION


class Joystick:
    """One Driver Station joystick as a DriverStation saw it; a snapshot."""

    def __init__(self, data: Any) -> None:
        self._data = data  # an _abi.Joystick

    @property
    def connected(self) -> bool:
        return bool(self._data.connected)

    @property
    def axis_count(self) -> int:
        return self._data.axis_count

    @property
    def button_count(self) -> int:
        return self._data.button_count

    @property
    def pov_count(self) -> int:
        return self._data.pov_count

    @property
    def name(self) -> str:
        return self._data.name.decode(errors="replace")

    def axis(self, index: int) -> float:
        """[-1, 1], whatever the packet carried (Joystick::axis clamps it;
        non-finite reads 0); 0 past axis_count."""
        return self._data.axes[index] if 0 <= index < _abi.DS_MAX_AXES else 0.0

    def button(self, number: int) -> bool:
        """1-based, as the Driver Station numbers them."""
        if not 1 <= number <= 32:
            return False
        return bool(self._data.buttons >> (number - 1) & 1)

    def pov(self, index: int = 0) -> int:
        """Degrees clockwise from up, in [0, 360); -1 centred, absent, or
        any other value the packet carried (Joystick::pov)."""
        return self._data.povs[index] if 0 <= index < _abi.DS_MAX_POVS else -1


class DriverStation(_OnNode):
    """The Driver Station packet the bridge forwards, decoded and latched.

        self.ds = talos.DriverStation(node)
        ...
        if self.ds.teleop and self.ds.joystick(0).button(1): ...

    Mode properties are False unless connected (a packet younger than
    [robot] command_timeout_us says the DS is attached), and joystick() is
    disconnected, so a silent Driver Station reads as disabled.
    on_packet() runs as each packet arrives.
    """

    def __init__(
        self, node: Node, on_packet: Callable[[], Any] | None = None
    ) -> None:
        super().__init__(node)
        callback = _abi.CALLBACK()
        if on_packet is not None:
            callback = node._keep(_abi.CALLBACK(
                _abi.callback(lambda _: on_packet())))
        _abi.ok(lib.talos_driver_station(self._node, callback, None))

    def _read(self):
        out = _abi.DriverStation()
        _abi.ok(lib.talos_driver_station_read(self._node, out))
        return out

    def _read_fms(self):
        out = _abi.FmsData()
        _abi.ok(lib.talos_driver_station_fms(self._node, out))
        return out

    @property
    def connected(self) -> bool: return bool(self._read().connected)
    @property
    def enabled(self) -> bool: return bool(self._read().enabled)
    @property
    def autonomous(self) -> bool: return bool(self._read().autonomous)
    @property
    def teleop(self) -> bool: return bool(self._read().teleop)
    @property
    def test(self) -> bool: return bool(self._read().test)
    @property
    def estop(self) -> bool: return bool(self._read().estop)
    @property
    def fms_attached(self) -> bool: return bool(self._read().fms_attached)
    # UNKNOWN for a byte outside the enum: talos::DriverStation::alliance
    # maps it before the C ABI copies it.
    @property
    def alliance(self) -> Alliance: return Alliance(self._read().alliance)
    # 1-3; 0 unknown, and for a byte outside 1-3: talos::DriverStation::station
    # maps it before the C ABI copies it.
    @property
    def station(self) -> int: return self._read().station
    @property
    def match_time(self) -> float: return self._read().match_time_s
    @property
    def match_time_s(self) -> float: return float(self._read_fms().match_time_s)
    @property
    def match_type(self) -> MatchType:
        return MatchType(self._read_fms().match_type)
    @property
    def match_number(self) -> int: return int(self._read_fms().match_number)
    @property
    def replay_number(self) -> int: return int(self._read_fms().replay_number)
    @property
    def game_specific_message(self) -> str:
        return self._read_fms().game_specific_message.decode(errors="replace")
    @property
    def event_name(self) -> str:
        return self._read_fms().event_name.decode(errors="replace")

    def joystick(self, port: int) -> Joystick:
        if not 0 <= port < _abi.DS_MAX_JOYSTICKS:
            raise IndexError(f"no Driver Station joystick port {port} "
                             f"(ports are 0-{_abi.DS_MAX_JOYSTICKS - 1})")
        return Joystick(self._read().joysticks[port])


class Target(_OnNode):
    """The lanes of this node's target policy, resolved (talos::Target in
    talOS/devices/target.h). Take it in __init__:

        self.target = talos.Target(node, PositionTarget)
        ...
        t = self.target.get()   # None: disabled, stale or no live lane
        if t is not None:       # motor needs a position frame (below)
            self.motor.set_motion_magic(t.position_rot)

    get() returns the message of the first lane, in the current Driver
    Station mode's priority order ([robot.targets], the subsystem's
    [targets]), that is active, fresh and stamped with the current mode
    generation, while robot_enabled(node) and the Driver Station packet that
    generation came from was sampled no earlier than where the node's
    hardware States bound the start of the enable spell the latest shows
    (ARCHITECTURE.md "Targets"); otherwise None. `source` names that lane,
    or "".

    Motion magic needs a position frame: position_frame = "absolute" on a
    remote CANcoder, or a rezero first; until then it goes out neutral.
    """

    def __init__(self, node: Node, msg: type[Any]) -> None:
        super().__init__(node)
        self._type = message_type(msg)
        self._index = _abi.index(lib.talos_target_open(
            self._node, self._type.size, self._type.alignment,
            _abi.schema_of(self._type)))
        self._buffer = ctypes.create_string_buffer(self._type.size)
        self._source = ctypes.c_int32(-1)

    def get(self) -> Message | None:
        if not _abi.ok(lib.talos_target_get(self._node, self._index,
                                            self._buffer, self._source)):
            return None
        return self._type.decode(self._buffer.raw)

    @property
    def source(self) -> str:
        if not _abi.ok(lib.talos_target_get(self._node, self._index, None,
                                            self._source)):
            return ""
        name = lib.talos_target_source_name(
            self._node, self._index, self._source.value)
        if name is None:
            _abi.fail()
        return name.decode()


class ArmingInputKind(enum.IntEnum):
    """Which kind of operator input blocks OperatorArming (REQ-OPS-55)."""
    NONE = _abi.ARMING_INPUT_NONE
    AXIS = _abi.ARMING_INPUT_AXIS
    BUTTON = _abi.ARMING_INPUT_BUTTON
    POV = _abi.ARMING_INPUT_POV
    OTHER = _abi.ARMING_INPUT_OTHER


@dataclasses.dataclass(frozen=True)
class ArmingBlocker:
    """Fixed-size description of the input blocking OperatorArming."""
    kind: ArmingInputKind = ArmingInputKind.NONE
    port: int = -1
    index: int = -1

    def __post_init__(self) -> None:
        if (isinstance(self.port, bool) or not isinstance(self.port, int) or
                not -128 <= self.port <= 127):
            raise ValueError(
                f"ArmingBlocker.port must be an int8 (-128..127), "
                f"got {self.port!r}")
        if (isinstance(self.index, bool) or not isinstance(self.index, int) or
                not -32768 <= self.index <= 32767):
            raise ValueError(
                f"ArmingBlocker.index must be an int16 (-32768..32767), "
                f"got {self.index!r}")


class OperatorArming(_OnNode):
    """Whether an operator-input producer may publish active targets
    (talos::OperatorArming): armed by a reading that found every input it
    maps at rest, and only for the Driver Station view it was armed under.

        self.arming = talos.OperatorArming(node)
        self.climb = talos.TargetLane(node, ClimbTarget, "climber",
                                      "operator", arming=self.arming)
        ...
        held = self.ds.joystick(1).button(3)
        blocker = (talos.ArmingBlocker(talos.ArmingInputKind.BUTTON, 1, 3)
                   if held else talos.ArmingBlocker())
        if self.arming.evaluate(neutral=not held, blocker=blocker) and held:
            self.climb.send(...)
        else:
            self.climb.release()

    evaluate() is True when this reading may publish: armed by an earlier
    one, and not disarmed since. Otherwise it is False, and a neutral
    reading under a Driver Station mode arms it at once. It disarms at
    startup; when the Driver Station shows no mode, a new mode generation or
    a new gateway boot (so after any disable or mode switch, sampled or
    not); after the link recovers from a stale spell; when readings stop
    for command_timeout_us; and on disarm(). Evaluate on every reading.
    """

    def __init__(self, node: Node) -> None:
        super().__init__(node)
        self._index = _abi.index(lib.talos_operator_arming_open(self._node))
        self._armed_out = ctypes.c_int32(0)
        self._kind_out = ctypes.c_uint8(0)
        self._port_out = ctypes.c_int8(-1)
        self._index_out = ctypes.c_int16(-1)

    def evaluate(
        self, neutral: bool, blocker: ArmingBlocker | None = None
    ) -> bool:
        if blocker is None:
            return _abi.boolean(lib.talos_operator_arming_evaluate(
                self._node, self._index, 1 if neutral else 0))
        if not isinstance(blocker, ArmingBlocker):
            blocker = ArmingBlocker(blocker.kind, blocker.port, blocker.index)
        _abi.ok(lib.talos_operator_arming_evaluate_blocker(
            self._node, self._index, 1 if neutral else 0,
            int(ArmingInputKind(blocker.kind)), blocker.port,
            blocker.index, ctypes.byref(self._armed_out)))
        return bool(self._armed_out.value)

    @property
    def armed(self) -> bool:
        """Armed now, without evaluating: what an armed lane's send()
        checks."""
        return _abi.boolean(lib.talos_operator_arming_armed(
            self._node, self._index))

    @property
    def blocker(self) -> ArmingBlocker:
        """The blocking input recorded while disarmed, or NONE/-1/-1 when
        armed or neutral."""
        _abi.ok(lib.talos_operator_arming_blocker(
            self._node, self._index, ctypes.byref(self._kind_out),
            ctypes.byref(self._port_out), ctypes.byref(self._index_out)))
        return ArmingBlocker(
            ArmingInputKind(self._kind_out.value),
            self._port_out.value,
            self._index_out.value)

    def disarm(self) -> None:
        _abi.ok(lib.talos_operator_arming_disarm(self._node, self._index))


class TargetLane(_OnNode):
    """One producer's lane, /<subsystem>/target/<source> (talos::TargetLane):

        self.lane = talos.TargetLane(node, PositionTarget, "wrist", "auto")
        self.lane.send(position_rot=0.25, feedforward_v=0.0)  # every period
        self.lane.release()                 # nothing to say

    send() stamps the mode generation this node's Driver Station shows (0,
    which no consumer accepts, while it shows no mode), so a target from an
    earlier enable or mode does not drive this one (ARCHITECTURE.md
    "Targets" states the enabled mode switch it leaves open). A lane of
    operator input takes arming=OperatorArming(node): while that is not
    armed, send()
    publishes a release and returns False. Any node that reads DriverStation
    (or directly subscribes to /hw/state/driver_station) and writes a lane in
    the target subsystem's teleop policy must pass arming=OperatorArming(node);
    otherwise startup and LintGraph refuse it (REQ-SAFE-14).
    """

    def __init__(
        self,
        node: Node,
        msg: type[Any],
        subsystem: str,
        source: str,
        arming: OperatorArming | None = None,
    ) -> None:
        super().__init__(node)
        self._type = message_type(msg)
        if arming is not None:
            if not isinstance(arming, OperatorArming):
                raise TypeError(
                    f"{subsystem}/target/{source}: arming must be an "
                    f"OperatorArming, got {type(arming).__name__}")
            if arming._owner is not node:
                raise TalosError(f"{subsystem}/target/{source}: the lane's "
                                 "OperatorArming belongs to another node")
        self._index = _abi.index(lib.talos_target_lane_open(
            self._node, _abi.encode(subsystem), _abi.encode(source),
            self._type.size, self._type.alignment, _abi.schema_of(self._type),
            -1 if arming is None else arming._index))

    def send(
        self, message: Message | None = None, /, **fields: Any
    ) -> bool:
        """send(field=value, ...) with the .fbs field names, or send(message)
        to forward a received one. False when the transport dropped it or the
        lane's arming held it to a release."""
        data = self._type.payload("send", message, fields)
        return _abi.boolean(lib.talos_target_lane_send(
            self._node, self._index, data, len(data)))

    def release(self) -> bool:
        return _abi.boolean(lib.talos_target_lane_release(
            self._node, self._index))


def _check_float(value, what):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise TypeError(f"{what} must be a number, got {type(value).__name__}")
    return float(value)


class TunableFloat(_OnNode):
    """Disabled-only live-tunable scalar parameter backed by TOML (REQ-SAFE-49).

    Reads its initial value from this subsystem's TOML table at construction,
    accepts finite in-range updates on /talos/command/param only while
    HardwareLink reports fresh & disabled, and does zero heap allocation on
    the C++ path during update().
    """

    def __init__(
        self,
        node: Node,
        key: str,
        min_value: float,
        max_value: float,
        *,
        default: float | None = None,
    ) -> None:
        super().__init__(node)
        lo = _check_float(min_value, "min_value")
        hi = _check_float(max_value, "max_value")
        has_fallback = default is not None
        fb = _check_float(default, "default") if has_fallback else 0.0
        self._index = _abi.index(lib.talos_tunable_double_open(
            self._node, _abi.encode(key), 1 if has_fallback else 0, fb, lo, hi))
        self._min_value = lo
        self._max_value = hi
        self._out = _abi.c_double(0.0)

    @property
    def value(self) -> float:
        _abi.ok(lib.talos_tunable_double_get(
            self._node, self._index, ctypes.byref(self._out)))
        return self._out.value

    @property
    def saved_value(self) -> float:
        _abi.ok(lib.talos_tunable_double_saved(
            self._node, self._index, ctypes.byref(self._out)))
        return self._out.value

    @property
    def min_value(self) -> float:
        return self._min_value

    @property
    def max_value(self) -> float:
        return self._max_value

    @property
    def modified(self) -> bool:
        return self.value != self.saved_value
