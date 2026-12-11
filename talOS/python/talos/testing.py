"""talos.testing: nodes on a simulated clock, for unit and multi-node tests.

    sim = talos.testing.Sim.from_toml(ROBOT_TOML)
    intake = sim.add(Intake, "intake")
    hw = talos.testing.SimHardware(sim)
    hw.enable()
    hw.set_driver_station(enabled=True, teleop=True)
    sim.step(0.01)
    sim.publish_target(IntakeTarget, "intake", "teleop",
                       roller_velocity_rps=30.0)
    sim.step(0.1)
    assert hw.motor_request("intake", "roller").mode == talos.Mode.VELOCITY

The same C++ talos::testing::Sim and SimHardware the C++ tests use
(talOS/node/testing.h, talOS/devices/testing.h). Durations are seconds.
"""

from __future__ import annotations

from collections.abc import Sequence
import ctypes
from typing import Any, NamedTuple, TypeVar
import weakref

import talos
from talos import _abi
from talos._abi import lib
from talos._messages import message_type

if not hasattr(lib, "talos_sim_create"):
    raise _abi.TalosError("talos.testing needs libtalos_node_testing.so: "
                          "depend on //talOS/python:testing")

_NS = 1e9
_DEFAULT_CANRANGE_SIGNAL_STRENGTH = 5000.0
_NodeObjT = TypeVar("_NodeObjT")


class MotorRequest(NamedTuple):
    mode: talos.Mode
    demand: float
    ff_volts: float
    slot: int


class LedRequest(NamedTuple):
    mode: talos.LedMode
    r: int
    g: int
    b: int
    w: int
    start_index: int
    count: int
    rate_hz: float
    brightness: int


# One joystick for SimHardware.set_driver_station: axes in [-1, 1], the
# pressed buttons by their 1-based numbers (button_count defaults to the
# highest), and POV angles (-1 centred).
class Stick(NamedTuple):
    axes: Sequence[float] = ()
    buttons: Sequence[int] = ()
    povs: Sequence[int] = ()
    name: str = ""
    button_count: int | None = None


def _generation(mode_since_us):
    """The C ABI's optional explicit generation: NULL derives it."""
    if mode_since_us is None:
        return None
    return ctypes.byref(ctypes.c_uint64(
        _abi.check_int(mode_since_us, 0, _abi.UINT64_MAX, "mode_since_us")))


def _destroy_hardware_cell(cell, sim_ref=None,
                           fallback_destroy=lib.talos_sim_hardware_destroy):
    """Destroys the native SimHardware in `cell` at most once and drops it
    from its Sim's registry if the Sim is still alive."""
    handle = cell[0]
    if handle is not None:
        cell[0] = None
        destroy = getattr(lib, "talos_sim_hardware_destroy", fallback_destroy)
        destroy(handle)
    if sim_ref is not None:
        sim = sim_ref()
        if sim is not None:
            sim._hardwares.pop(id(cell), None)


class Sim:
    """One simulated clock hosting several nodes; topics are in memory.

    Every talos.Node it hosts keeps it alive, as does every wrapper made from
    one (subscriptions, publishers, devices), so the native Sim is destroyed
    only once nothing can reach its nodes."""

    def __init__(
        self, config_path: str | bytes | None = None, *, _handle: Any = None
    ) -> None:
        self._handle = _handle or _abi.handle(
            lib.talos_sim_create(_abi.encode(config_path)))
        self._nodes = {}  # node_name -> (Node, object), alive while hosted
        self._hardwares = {}  # id(cell) -> [TalosSimHardware handle or None]

    @classmethod
    def from_toml(cls, robot_toml: str | bytes) -> Sim:
        """A Sim over an inline single-file robot.toml."""
        return cls(_handle=_abi.handle(
            lib.talos_sim_from_toml(_abi.encode(robot_toml))))

    def set_session_dir(self, path: str | bytes | None) -> None:
        """The session output directory (str) the nodes report via
        Node.session_dir; None clears it. Call before add()."""
        _abi.ok(lib.talos_sim_set_session_dir(
            self._handle, None if path is None else _abi.encode(path)))

    def __del__(self, _destroy_hw=_destroy_hardware_cell,
                _destroy_sim=lib.talos_sim_destroy):
        handle = getattr(self, "_handle", None)
        if handle:
            self._handle = None
            # Garbage collection may finalize this Sim while other objects
            # of the same unreachable cycle still hold its SimHardware or
            # nodes: destroy attached SimHardwares via their shared handle
            # cells first (weakrefs to SimHardware are cleared before __del__
            # under PEP 442), and invalidate every handle so none reaches
            # freed memory.
            hardwares = getattr(self, "_hardwares", None)
            if hardwares is not None:
                for cell in list(hardwares.values()):
                    _destroy_hw(cell)
                hardwares.clear()
            nodes = getattr(self, "_nodes", None)
            if nodes is not None:
                for node, _ in nodes.values():
                    node._native = None
                    node._callbacks.clear()
                nodes.clear()
            destroy = getattr(lib, "talos_sim_destroy", _destroy_sim)
            destroy(handle)

    def add(self, cls: type[_NodeObjT], node_name: str | bytes) -> _NodeObjT:
        """Builds cls on a node named node_name; returns the object.

        May be called before or after step(): a node added mid-run starts at
        now_ns and receives only messages published after it attached."""
        key = node_name.decode() if isinstance(node_name, bytes) else node_name
        built = []
        factory = talos._factory(cls, built, self)
        try:
            _abi.handle(lib.talos_sim_add(self._handle, _abi.encode(node_name),
                                          factory, None))
        except BaseException:
            for node, _ in built:
                node._native = None
                node._callbacks.clear()
                node._owner = None
            raise
        node, obj = built[0]
        self._nodes[key] = (node, obj)
        return obj

    def remove(self, node_name: str | bytes) -> None:
        """Stops and removes node_name, destroying its native node.

        The name may be added again later; any existing wrapper for the
        removed node raises TalosError."""
        _abi.ok(lib.talos_sim_remove(self._handle, _abi.encode(node_name)))
        key = node_name.decode() if isinstance(node_name, bytes) else node_name
        entry = self._nodes.pop(key, None)
        if entry is not None:
            node, _ = entry
            node._native = None
            node._callbacks.clear()
            node._owner = None

    def node(self, node_name: str | bytes) -> talos.Node:
        """The talos.Node add() built for node_name."""
        handle = _abi.handle(
            lib.talos_sim_node(self._handle, _abi.encode(node_name)))
        return next(node for node, _ in self._nodes.values()
                    if node._native == handle)

    def step(self, seconds: float) -> None:
        """Advances virtual time, running every node's timers and messages."""
        _abi.ok(lib.talos_sim_step(
            self._handle, _abi.duration_ns(seconds, "seconds")))

    def _step_ns(self, duration_ns: int) -> None:
        """Advances virtual time by exact integer nanoseconds."""
        _abi.ok(lib.talos_sim_step(
            self._handle,
            _abi.check_int(duration_ns, _abi.INT64_MIN, _abi.INT64_MAX,
                           "duration_ns")))

    def pause(self, node_name: str | bytes, seconds: float) -> None:
        """Stops one node's timers and deliveries while its clock advances."""
        _abi.ok(lib.talos_sim_pause(
            self._handle, _abi.encode(node_name),
            _abi.duration_ns(seconds, "seconds")))

    def resume(self, node_name: str | bytes) -> None:
        """Ends a pause early; missed timers coalesce, as after SIGCONT."""
        _abi.ok(lib.talos_sim_resume(self._handle, _abi.encode(node_name)))

    @property
    def now(self) -> float:
        """The Sim clock in float seconds; exact below 2**51 ns (26 days).
        Compare times, and build message times, with now_ns."""
        return self.now_ns / _NS

    @property
    def now_ns(self) -> int:
        """The Sim clock in integer nanoseconds (C++ sim.now().nanos()),
        equal to every node's now_ns."""
        return _abi.value(lib.talos_sim_now_ns(self._handle), 0)

    def publish(
        self,
        msg: type[Any],
        topic: str | bytes,
        message: talos.Message | None = None,
        /,
        **fields: Any,
    ) -> None:
        """Publishes on `topic`, like Publisher.send."""
        data = message_type(msg).payload("publish", message, fields)
        _abi.ok(lib.talos_sim_publish_raw(self._handle, _abi.encode(topic),
                                          data, len(data)))

    def latest(
        self, msg: type[Any], topic: str | bytes
    ) -> talos.Message | None:
        """The newest `msg` on `topic`, or None."""
        mtype = message_type(msg)
        buffer = ctypes.create_string_buffer(mtype.size)
        found = _abi.ok(lib.talos_sim_latest_raw(
            self._handle, _abi.encode(topic), buffer, mtype.size))
        return mtype.decode(buffer.raw) if found else None

    @property
    def driver_station_generation(self) -> int:
        """The Driver Station mode generation a producer that has drained
        the newest /hw/state/driver_station packet stamps on its lanes: the
        packet's mode_since_us while it names a mode, else 0."""
        return _abi.value(
            lib.talos_sim_driver_station_generation(self._handle), 0)

    def publish_target(
        self,
        msg: type[Any],
        subsystem: str | bytes,
        source: str | bytes,
        message: talos.Message | None = None,
        /,
        *,
        mode_since_us: int | None = None,
        **fields: Any,
    ) -> None:
        """Publishes an active target on /<subsystem>/target/<source>, as a
        talos.TargetLane would: stamped with driver_station_generation, or
        with `mode_since_us` for a producer that has not seen the current
        mode (a target queued from an earlier one, a stale view: 0)."""
        mtype = message_type(msg)
        data = mtype.payload("publish_target", message, fields)
        _abi.ok(lib.talos_sim_publish_target(
            self._handle, _abi.encode(subsystem), _abi.encode(source), data,
            mtype.size, mtype.alignment, _generation(mode_since_us)))

    def release_target(
        self, msg: type[Any], subsystem: str | bytes, source: str | bytes
    ) -> None:
        """Publishes a release (nothing to say) on that lane."""
        mtype = message_type(msg)
        _abi.ok(lib.talos_sim_publish_target(
            self._handle, _abi.encode(subsystem), _abi.encode(source), None,
            mtype.size, mtype.alignment, None))

    def latest_target(
        self, msg: type[Any], subsystem: str | bytes, source: str | bytes
    ) -> talos.Message | None:
        """The newest `msg` on /<subsystem>/target/<source>: the message
        when active, None when released or never sent."""
        mtype = message_type(msg)
        buffer = ctypes.create_string_buffer(mtype.size)
        active = ctypes.c_int32()
        found = _abi.ok(lib.talos_sim_latest_target(
            self._handle, _abi.encode(subsystem), _abi.encode(source), buffer,
            mtype.size, mtype.alignment, active))
        return mtype.decode(buffer.raw) if found and active.value else None

    def latest_bytes(self, topic: str | bytes) -> bytes | None:
        """The newest byte message on `topic`, or None."""
        topic_bytes = _abi.encode(topic)
        size = ctypes.c_uint32()
        found = _abi.ok(lib.talos_sim_latest_bytes(
            self._handle, topic_bytes, None, 0, size))
        if not found:
            return None
        buffer = ctypes.create_string_buffer(size.value)
        _abi.ok(lib.talos_sim_latest_bytes(
            self._handle, topic_bytes, buffer, size.value, size))
        return buffer.raw


class SimHardware:
    """Plays the bridge for a Sim: publishes /hw/state every robot period
    (configured; enabled after enable()) and records each node's requests.
    It also publishes /hw/status with the exact known simulated clock relation,
    retaining the 8-State convergence gate. hardware_sample_time_ns(node) is None
    until then, and subsequently gives the true simulated sample instant.
    In-process clock uncertainty and RTT are zero (no transport estimation).
    Applied outputs merge by the bridge's rules: a node's outputs expire
    once its last request is older than the bridge's owner timeout
    (ARCHITECTURE.md, "The tick"), and every output stops at a gateway tick
    that finds the oldest observation of any node still merged
    command_timeout_us old; omitted outputs and disabled hardware are
    neutral. Raw inspection retains the last explicitly requested value for
    each device."""

    def __init__(self, sim: Sim) -> None:
        self._sim = sim  # outlives this
        if getattr(sim, "_handle", None) is None:
            raise _abi.TalosError("this Sim has been destroyed")
        cell = [_abi.handle(lib.talos_sim_hardware_create(sim._handle))]
        self._cell = cell
        sim._hardwares[id(cell)] = cell
        self._finalizer = weakref.finalize(
            self, _destroy_hardware_cell, cell, weakref.ref(sim))

    @property
    def _handle(self):
        cell = getattr(self, "_cell", None)
        sim = getattr(self, "_sim", None)
        if (cell is None or cell[0] is None or sim is None
                or getattr(sim, "_handle", None) is None):
            raise _abi.TalosError(
                "this SimHardware or its Sim has been destroyed")
        return cell[0]

    def enable(self, on: bool = True) -> None:
        _abi.ok(lib.talos_sim_hardware_enable(self._handle, bool(on)))

    def ideal_motors(self, on: bool = True) -> None:
        """Velocity/position/motion-magic requests are reached each period.
        Neutral decays velocity with tau=50 ms (brake) or 1 s (coast);
        below 0.01 rps it stops. Voltage/duty-cycle drive does not move
        the motor; a voltage demand is reported as its applied voltage,
        with or without ideal motors."""
        _abi.ok(lib.talos_sim_hardware_ideal_motors(self._handle, bool(on)))

    def set_motor(
        self,
        node: str | bytes,
        device: str | bytes,
        position: float,
        velocity: float,
        position_age_us: int = 0,
        velocity_age_us: int = 0,
        temperature_c: float = 0,
        supply_current_a: float = 0,
        stator_current_a: float = 0,
    ) -> None:
        """Inject feedback, including controller Celsius, supply amps and
        stator amps (Motor.current)."""
        position_age_us = _abi.check_int(
            position_age_us, 0, _abi.UINT32_MAX, "position_age_us")
        velocity_age_us = _abi.check_int(
            velocity_age_us, 0, _abi.UINT32_MAX, "velocity_age_us")
        self._set(lib.talos_sim_hardware_set_motor, node, device, position,
                  velocity, position_age_us, velocity_age_us,
                  temperature_c, supply_current_a, stator_current_a)

    def set_limit_switches(
        self,
        node: str | bytes,
        device: str | bytes,
        forward: bool = False,
        reverse: bool = False,
    ) -> None:
        """The motor's TalonFX limit switches, asserted or not, from the next
        state on (SimHardware::set_limit_switches); reported only, the
        request and the ideal motor are not stopped."""
        self._set(lib.talos_sim_hardware_set_limit_switches, node, device,
                  bool(forward), bool(reverse))

    def set_digital_input(
        self, node: str | bytes, device: str | bytes, value: bool
    ) -> None:
        self._set(lib.talos_sim_hardware_set_digital_input, node, device,
                  bool(value))

    def set_analog_input(
        self, node: str | bytes, device: str | bytes, volts: float
    ) -> None:
        self._set(lib.talos_sim_hardware_set_analog_input, node, device, volts)

    def set_encoder(
        self,
        node: str | bytes,
        device: str | bytes,
        position: float,
        velocity: float,
    ) -> None:
        self._set(lib.talos_sim_hardware_set_encoder, node, device, position,
                  velocity)

    def set_cancoder(
        self,
        node: str | bytes,
        device: str | bytes,
        position: float,
        velocity: float,
        position_age_us: int = 0,
        velocity_age_us: int = 0,
    ) -> None:
        position_age_us = _abi.check_int(
            position_age_us, 0, _abi.UINT32_MAX, "position_age_us")
        velocity_age_us = _abi.check_int(
            velocity_age_us, 0, _abi.UINT32_MAX, "velocity_age_us")
        self._set(lib.talos_sim_hardware_set_cancoder, node, device, position,
                  velocity, position_age_us, velocity_age_us)

    def set_gyro(
        self,
        node: str | bytes,
        device: str | bytes,
        yaw: float,
        yaw_rate: float,
        yaw_age_us: int = 0,
        yaw_rate_age_us: int = 0,
    ) -> None:
        yaw_age_us = _abi.check_int(
            yaw_age_us, 0, _abi.UINT32_MAX, "yaw_age_us")
        yaw_rate_age_us = _abi.check_int(
            yaw_rate_age_us, 0, _abi.UINT32_MAX, "yaw_rate_age_us")
        self._set(lib.talos_sim_hardware_set_gyro, node, device, yaw, yaw_rate,
                  yaw_age_us, yaw_rate_age_us)

    def set_gyro_attitude(
        self,
        node: str | bytes,
        device: str | bytes,
        pitch_rot: float,
        roll_rot: float,
    ) -> None:
        self._set(lib.talos_sim_hardware_set_gyro_attitude, node, device,
                  pitch_rot, roll_rot)

    def set_canrange(
        self,
        node: str | bytes,
        device: str | bytes,
        distance_m: float,
        detected: bool,
        signal_strength: float = _DEFAULT_CANRANGE_SIGNAL_STRENGTH,
        std_dev_m: float = 0.0,
    ) -> None:
        self._set(lib.talos_sim_hardware_set_canrange, node, device,
                  distance_m, bool(detected), signal_strength, std_dev_m)

    def set_gateway_clock(
        self, offset: float = 0.0, latency: float = 0.0
    ) -> None:
        """From now on the gateway clock reads sim time + `offset` seconds,
        and each state, and the Driver Station packet sent with it, is
        sampled `latency` seconds before it goes out."""
        offset_ns = _abi.duration_ns(offset, "offset")
        latency_ns = _abi.duration_ns(latency, "latency")
        handle = self._handle
        if getattr(self._sim, "_handle", None) is None:
            raise _abi.TalosError(
                "this SimHardware or its Sim has been destroyed")
        _abi.ok(lib.talos_sim_hardware_set_gateway_clock(
            handle, offset_ns, latency_ns))

    def set_connected(
        self, node: str | bytes, device: str | bytes, connected: bool
    ) -> None:
        """A disconnected device reports connected False (a motor's sample
        is invalid) and reads 0; a motor's or CAN sensor's ages grow from
        the last state that read it connected, and a motor's limit bits
        clear DiagnosticMaxAgeUs(status_hz) after it (50 ms at status_hz
        >= 50), as on the RoboRIO (which counts that age from the fault
        signal's last frame, so it can clear them sooner).
        Every device of `node` named `device`."""
        self._set(lib.talos_sim_hardware_set_connected, node, device,
                  bool(connected))

    def reset_device(self, node: str | bytes, device: str | bytes) -> None:
        """A device reset as the gateway reports one: the next state counts
        it in device_reset_count, and it and the state after mask the motor
        or sensor of `node` named `device` with its followers and the motors
        it feeds as a remote CANcoder. Raises TalosError when `node` has no
        motor, CANcoder or gyro of that name."""
        self._set(lib.talos_sim_hardware_reset_device, node, device)

    def lose_states(self, count: int) -> None:
        """The next `count` gateway ticks (and their sequence numbers) pass
        with nothing published, as over a link outage. Each lost tick still
        observes the Driver Station mode, as the RoboRIO does."""
        count = _abi.check_int(count, _abi.INT32_MIN, _abi.INT32_MAX, "count")
        _abi.ok(lib.talos_sim_hardware_lose_states(self._handle, count))

    def reboot(self) -> None:
        """A new gateway boot id from the next state on; every applied output
        is neutral until a request built from the new boot's state, and the
        tick sequence, the device reset count and the Driver Station mode
        generation start over."""
        _abi.ok(lib.talos_sim_hardware_reboot(self._handle))

    def set_driver_station(
        self,
        *,
        enabled: bool = False,
        autonomous: bool = False,
        teleop: bool = False,
        test: bool = False,
        estop: bool = False,
        attached: bool = True,
        fms_attached: bool = False,
        alliance: talos.Alliance | int = talos.Alliance.UNKNOWN,
        station: int = 0,
        match_time: float = 0.0,
        match_time_s: float | None = None,
        match_type: talos.MatchType | int = talos.MatchType.NONE,
        match_number: int = 0,
        replay_number: int = 0,
        game_specific_message: str | bytes = "",
        event_name: str | bytes = "",
        joysticks: Sequence[Stick] = (),
    ) -> None:
        """The Driver Station packet to forward every period from now on.

            hw.set_driver_station(enabled=True, teleop=True,
                                  joysticks=[Stick(axes=(0.0, -1.0),
                                                   buttons=(1,))])
        """
        if len(joysticks) > _abi.DS_MAX_JOYSTICKS:
            raise ValueError(f"at most {_abi.DS_MAX_JOYSTICKS} joysticks")
        alliance = _abi.check_int(
            alliance, _abi.INT32_MIN, _abi.INT32_MAX, "alliance")
        station = _abi.check_int(
            station, _abi.INT32_MIN, _abi.INT32_MAX, "station")
        match_type = _abi.check_int(
            match_type, _abi.INT32_MIN, _abi.INT32_MAX, "match_type")
        match_number = _abi.check_int(
            match_number, _abi.INT32_MIN, _abi.INT32_MAX, "match_number")
        replay_number = _abi.check_int(
            replay_number, _abi.INT32_MIN, _abi.INT32_MAX, "replay_number")
        effective_match_time = (match_time if match_time_s is None
                                else match_time_s)
        flags = 0
        for on, flag in ((attached, _abi.DS_ATTACHED),
                         (fms_attached, _abi.DS_FMS_ATTACHED),
                         (enabled, _abi.DS_ENABLED),
                         (autonomous, _abi.DS_AUTONOMOUS),
                         (teleop, _abi.DS_TELEOP), (test, _abi.DS_TEST),
                         (estop, _abi.DS_ESTOP)):
            flags |= flag if on else 0
        game_msg_bytes = _abi.encode(game_specific_message)[
            :_abi.DS_GAME_MESSAGE_LENGTH - 1]
        event_bytes = _abi.encode(event_name)[:_abi.DS_EVENT_NAME_LENGTH - 1]
        packet = _abi.DriverStationPacket(
            flags=flags, alliance=alliance, station=station,
            match_time_s=effective_match_time, match_type=match_type,
            match_number=match_number, replay_number=replay_number,
            game_specific_message=game_msg_bytes, event_name=event_bytes)
        for port, stick in enumerate(joysticks):
            packet.joysticks[port] = _joystick(stick)
        _abi.ok(lib.talos_sim_hardware_set_driver_station(self._handle,
                                                          packet))

    def stop_driver_station(self) -> None:
        """Stops forwarding: the Driver Station goes silent, as when its link
        drops, while /hw/state keeps coming."""
        _abi.ok(lib.talos_sim_hardware_set_driver_station(self._handle, None))

    def close(self) -> None:
        """Destroy this simulated hardware bridge immediately instead of
        relying on CPython refcount/GC finalization."""
        self._finalizer()

    def __enter__(self) -> SimHardware:
        return self

    def __exit__(self, *exc: object) -> bool:
        self.close()
        return False

    def motor_request(
        self, node: str | bytes, device: str | bytes
    ) -> MotorRequest:
        """Last explicitly requested (mode, demand, ff_volts, slot), neutral
        before any request. Expiry, omitted outputs and disable do not alter
        it."""
        return self._motor(lib.talos_sim_hardware_motor_request, node, device)

    def digital_output(
        self, node: str | bytes, device: str | bytes
    ) -> bool:
        """Last explicitly requested digital value (False before any)."""
        return self._digital_output(
            lib.talos_sim_hardware_digital_output, node, device)

    def pwm(
        self, node: str | bytes, device: str | bytes
    ) -> float | None:
        """The pulse the last request carrying this PWM output asked for (0
        is the centre pulse), None when it asked for no pulse or none
        carried it."""
        return self._pwm(lib.talos_sim_hardware_pwm, node, device)

    def led(
        self, node: str | bytes, device: str | bytes
    ) -> LedRequest:
        """Last explicitly requested CANdle LedRequest (OFF before any)."""
        return self._led(lib.talos_sim_hardware_led, node, device)

    def applied_motor(
        self, node: str | bytes, device: str | bytes
    ) -> MotorRequest:
        """Applied (mode, demand, ff_volts, slot), after expiry/neutral gates."""
        return self._motor(lib.talos_sim_hardware_applied_motor, node, device)

    def applied_digital_output(
        self, node: str | bytes, device: str | bytes
    ) -> bool:
        """Applied digital value, False on expiry, omission or disable."""
        return self._digital_output(
            lib.talos_sim_hardware_applied_digital_output, node, device)

    def applied_pwm(
        self, node: str | bytes, device: str | bytes
    ) -> float | None:
        """Applied PWM pulse; None (no pulse) on expiry, omission, disable,
        stop() or a non-finite set."""
        return self._pwm(lib.talos_sim_hardware_applied_pwm, node, device)

    def applied_led(
        self, node: str | bytes, device: str | bytes
    ) -> LedRequest:
        """Applied CANdle LedRequest, OFF on expiry, omission or disable."""
        return self._led(lib.talos_sim_hardware_applied_led, node, device)

    def _motor(self, function, node, device):
        out = _abi.MotorRequest()
        self._set(function, node, device, out)
        return MotorRequest(talos.Mode(out.mode), out.demand, out.ff_volts,
                            out.slot)

    def _led(self, function, node, device):
        out = _abi.LedRequest()
        self._set(function, node, device, out)
        return LedRequest(
            talos.LedMode(out.mode), out.r, out.g, out.b, out.w,
            out.start_index, out.count, out.rate_hz, out.brightness)

    def _digital_output(self, function, node, device):
        return _abi.boolean(function(
            self._handle, _abi.encode(node), _abi.encode(device)))

    def _pwm(self, function, node, device):
        out = ctypes.c_double()
        pulsing = self._set(function, node, device, out)
        return out.value if pulsing else None

    def _set(self, function, node, device, *values):
        return _abi.ok(function(
            self._handle, _abi.encode(node), _abi.encode(device), *values))


def _joystick(stick):
    axes, buttons, povs = tuple(stick.axes), tuple(stick.buttons), tuple(
        stick.povs)
    if (len(axes) > _abi.DS_MAX_AXES or len(povs) > _abi.DS_MAX_POVS
            or not all(1 <= b <= 32 for b in buttons)):
        raise ValueError(f"{stick}: at most {_abi.DS_MAX_AXES} axes and "
                         f"{_abi.DS_MAX_POVS} POVs, buttons 1-32")
    checked_povs = [
        _abi.check_int(pov, _abi.INT32_MIN, _abi.INT32_MAX, "pov")
        for pov in povs
    ]
    button_count = (
        _abi.check_int(stick.button_count, _abi.INT32_MIN, _abi.INT32_MAX,
                       "button_count")
        if stick.button_count is not None
        else max(buttons, default=0)
    )
    out = _abi.Joystick(
        connected=1, axis_count=len(axes), pov_count=len(checked_povs),
        button_count=button_count,
        buttons=sum(1 << (b - 1) for b in set(buttons)),
        name=stick.name.encode()[:_abi.DS_NAME_LENGTH])
    out.axes[:len(axes)] = axes
    out.povs[:len(checked_povs)] = checked_povs
    return out
