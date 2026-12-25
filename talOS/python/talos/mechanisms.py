"""The talOS/mechanisms building blocks (C++), for Python nodes.

    from talos.mechanisms import PositionMechanism

    class Arm:
        def __init__(self, node):
            self.arm = PositionMechanism(node, "arm")  # [motors.arm], [arm]
            self.target = talos.Target(node, PositionTarget)
            self.state = node.publish(PositionState, "state")

        def update(self):
            t = self.target.get()
            if t is not None:
                self.arm.set_goal(t.position_rot, t.feedforward_v)
            else:
                self.arm.stop()
            self.arm.update()
            self.state.send(self.arm.state())

Each class is the C++ one in talOS/mechanisms, run through
libtalos_node's C ABI: the same parameters ([<name>] table), the same
control, homing, readiness and faults (talOS/mechanisms/README.md). Take
them in __init__; the C++ object lives as long as the node. A constructor
that fails (a bad parameter) raises TalosError, and the node then never
starts, even if __init__ caught it: the C++ constructor had already opened
its devices on the node, so its start fails naming the class. Requests
(set_goal, hold, stop, clear_fault) and update() are taken only inside the
node's update() and raise TalosError, naming the mechanism, anywhere else;
a request lasts that tick only. Call set_goal only with a live talos.Target.
The C++ getters are properties here, and state() is the control message the
C++ state() returns, read from one snapshot that update() (and clear_fault())
takes in a single C call (as of the last update(), when the C++ values
change); PositionMechanism.homed queries the live motor zero state directly,
matching C++ PositionMechanism::homed() even before update() on a post-reset
tick.
"""

from __future__ import annotations

import ctypes
import enum
from typing import TYPE_CHECKING

from control.PositionState import PositionState
from control.VelocityState import VelocityState
from talos import _abi
from talos._abi import lib
from talos._messages import message_type
from talos.devices import _OnNode
from talos.units import (Angle, AngularVelocity, Length, Quantity, Voltage,
                         base_value)

if TYPE_CHECKING:
    from talos import Message, Node


class PositionPhase(enum.IntEnum):
    """talos::mechanisms::PositionPhase."""
    UNHOMED = _abi.POSITION_PHASE_UNHOMED
    HOMING = _abi.POSITION_PHASE_HOMING
    READY = _abi.POSITION_PHASE_READY
    MOVING = _abi.POSITION_PHASE_MOVING
    AT_GOAL = _abi.POSITION_PHASE_AT_GOAL
    FAULTED = _abi.POSITION_PHASE_FAULTED


class PositionFault(enum.IntEnum):
    """talos::mechanisms::PositionFault."""
    NONE = _abi.POSITION_FAULT_NONE
    HOMING_TIMEOUT = _abi.POSITION_FAULT_HOMING_TIMEOUT
    HOMING_STALL = _abi.POSITION_FAULT_HOMING_STALL
    SWITCH_STUCK = _abi.POSITION_FAULT_SWITCH_STUCK
    STALL = _abi.POSITION_FAULT_STALL
    MOVE_TIMEOUT = _abi.POSITION_FAULT_MOVE_TIMEOUT


class VelocityPhase(enum.IntEnum):
    """talos::mechanisms::VelocityPhase."""
    STOPPED = _abi.VELOCITY_PHASE_STOPPED
    SPINNING_UP = _abi.VELOCITY_PHASE_SPINNING_UP
    AT_SPEED = _abi.VELOCITY_PHASE_AT_SPEED


class RollerCommand(enum.IntEnum):
    """talos::mechanisms::RollerCommand."""
    IDLE = _abi.ROLLER_COMMAND_IDLE
    INTAKE = _abi.ROLLER_COMMAND_INTAKE
    EJECT = _abi.ROLLER_COMMAND_EJECT
    FEED = _abi.ROLLER_COMMAND_FEED


class RollerPhase(enum.IntEnum):
    """talos::mechanisms::RollerPhase."""
    IDLE = _abi.ROLLER_PHASE_IDLE
    INTAKING = _abi.ROLLER_PHASE_INTAKING
    HOLDING = _abi.ROLLER_PHASE_HOLDING
    EJECTING = _abi.ROLLER_PHASE_EJECTING
    FEEDING = _abi.ROLLER_PHASE_FEEDING


class _Mechanism(_OnNode):
    _PREFIX = None   # talos_<kind>_
    _STATE = None    # its ctypes state struct
    _MESSAGE = None  # the MessageType of its C++ state(), if it has one

    def __init__(self, node: Node, name: str) -> None:
        super().__init__(node)
        self._index = _abi.index(self._call("open", _abi.encode(name)))
        self._snapshot = self._STATE()
        self._message = (None if self._MESSAGE is None else
                         ctypes.create_string_buffer(self._MESSAGE.size))
        self._refresh()

    def _call(self, method, *args):
        function = getattr(lib, self._PREFIX + method)
        if method == "open":
            return function(self._node, *args)
        return _abi.ok(function(self._node, self._index, *args))

    def _refresh(self):
        """Reads every getter, and the state() message, into the snapshot."""
        if self._message is None:
            self._call("state", self._snapshot)
        else:
            self._call("state", self._snapshot, self._message,
                       len(self._message))

    def stop(self) -> None:
        """This tick's request: drive nothing (neutral)."""
        self._call("stop")

    def update(self) -> None:
        """Applies this tick's request; once per update()."""
        self._call("update")
        self._refresh()

    @property
    def _live_snapshot(self):
        _ = self._node
        return self._snapshot

    @property
    def driving(self) -> bool:
        return bool(self._live_snapshot.driving)


class PositionMechanism(_Mechanism):
    """talos::mechanisms::PositionMechanism: one motor to a position."""
    _PREFIX = "talos_position_mechanism_"
    _STATE = _abi.PositionMechanismState
    _MESSAGE = message_type(PositionState)

    def set_goal(
        self, position_rot: float | Angle | Length,
        feedforward_v: float | Voltage = 0.0
    ) -> None:
        """Mechanism rotations, or a talos.units quantity: 45 * deg, or
        24 * inch when the config sets travel_per_rot_m."""
        if type(position_rot) is Length:
            position_rot = position_rot.to(self._travel_per_rot())
        self._call("set_goal", base_value(position_rot, Angle),
                   base_value(feedforward_v, Voltage))

    def set_goal_units(
        self, position_units: float, feedforward_v: float | Voltage = 0.0
    ) -> None:
        if isinstance(position_units, Quantity):
            raise TypeError("set_goal_units takes a plain number in the "
                            "config's units; pass a quantity to set_goal")
        self._call("set_goal_units", position_units,
                   base_value(feedforward_v, Voltage))

    def hold(self, feedforward_v: float | Voltage = 0.0) -> None:
        self._call("hold", base_value(feedforward_v, Voltage))

    def _travel_per_rot(self) -> Length:
        travel_per_rot_m = self._live_snapshot.travel_per_rot_m
        if travel_per_rot_m <= 0:
            raise ValueError(
                "needs travel_per_rot_m (meters moved per mechanism rotation) "
                "in its parameter table to use a distance")
        return Length(travel_per_rot_m)

    def clear_fault(self) -> None:
        self._call("clear_fault")
        self._refresh()

    @property
    def phase(self) -> PositionPhase:
        return PositionPhase(self._live_snapshot.phase)

    @property
    def fault(self) -> PositionFault:
        return PositionFault(self._live_snapshot.fault)

    @property
    def homed(self) -> bool:
        return _abi.boolean(
            lib.talos_position_mechanism_homed(self._node, self._index))

    @property
    def at_goal(self) -> bool:
        return bool(self._live_snapshot.at_goal)

    @property
    def connected(self) -> bool:
        return bool(self._live_snapshot.connected)

    @property
    def position(self) -> Angle:
        return Angle(self.position_rot)

    @property
    def travel(self) -> Length:
        """The position as a distance; needs travel_per_rot_m."""
        return self.position_rot * self._travel_per_rot()

    @property
    def position_rot(self) -> float:
        return self._live_snapshot.position_rot

    @property
    def position_units(self) -> float:
        return self._live_snapshot.position_units

    @property
    def velocity(self) -> AngularVelocity:
        return AngularVelocity(self.velocity_rps)

    @property
    def velocity_rps(self) -> float:
        return self._live_snapshot.velocity_rps

    @property
    def goal_rot(self) -> float:
        return self._live_snapshot.goal_rot

    @property
    def gravity_v(self) -> float:
        return self._live_snapshot.gravity_v

    @property
    def tolerance_rot(self) -> float:
        return self._live_snapshot.tolerance_rot

    def state(self) -> Message:
        """control.PositionState, as the C++ state() returns it."""
        _ = self._node
        return self._MESSAGE.decode(self._message.raw)


class VelocityMechanism(_Mechanism):
    """talos::mechanisms::VelocityMechanism: one motor at a velocity."""
    _PREFIX = "talos_velocity_mechanism_"
    _STATE = _abi.VelocityMechanismState
    _MESSAGE = message_type(VelocityState)

    def set_goal(
        self, velocity_rps: float | AngularVelocity,
        feedforward_v: float | Voltage = 0.0
    ) -> None:
        """Rotations per second, or a talos.units quantity: 3000 * rpm."""
        self._call("set_goal", base_value(velocity_rps, AngularVelocity),
                   base_value(feedforward_v, Voltage))

    @property
    def phase(self) -> VelocityPhase:
        return VelocityPhase(self._live_snapshot.phase)

    @property
    def at_speed(self) -> bool:
        return bool(self._live_snapshot.at_speed)

    @property
    def connected(self) -> bool:
        return bool(self._live_snapshot.connected)

    @property
    def velocity(self) -> AngularVelocity:
        return AngularVelocity(self.velocity_rps)

    @property
    def velocity_rps(self) -> float:
        return self._live_snapshot.velocity_rps

    @property
    def goal_rps(self) -> float:
        return self._live_snapshot.goal_rps

    @property
    def commanded_rps(self) -> float:
        return self._live_snapshot.commanded_rps

    def state(self) -> Message:
        """control.VelocityState, as the C++ state() returns it."""
        _ = self._node
        return self._MESSAGE.decode(self._message.raw)


class RollerWithSensor(_Mechanism):
    """talos::mechanisms::RollerWithSensor: a roller and a piece sensor."""
    _PREFIX = "talos_roller_with_sensor_"
    _STATE = _abi.RollerWithSensorState

    def set_goal(self, command: RollerCommand | int) -> None:
        """This tick's request: a RollerCommand."""
        self._call("set_goal", int(RollerCommand(command)))

    @property
    def phase(self) -> RollerPhase:
        return RollerPhase(self._live_snapshot.phase)

    @property
    def has_piece(self) -> bool:
        return bool(self._live_snapshot.has_piece)

    @property
    def sensor_connected(self) -> bool:
        return bool(self._live_snapshot.sensor_connected)

    @property
    def output_v(self) -> float:
        return self._live_snapshot.output_v
