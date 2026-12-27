"""talOS nodes in Python.

    import talos
    from elevator.ElevatorGoal import ElevatorGoal      # flatc structs
    from elevator.ElevatorStatus import ElevatorStatus

    class Elevator:
        def __init__(self, node):
            self.lift = talos.Motor(node, "lift")
            self.goal = talos.Target(node, ElevatorGoal)  # its target lanes
            self.status = node.publish(ElevatorStatus, "/elevator/status")

        def update(self):  # every node.period seconds
            goal = self.goal.get()  # None: disabled, stale or released
            if goal is not None:  # neutral until the lift is rezeroed
                self.lift.set_motion_magic(goal.height_rot)
            self.status.send(height_rot=self.lift.position)

The class is built with the node and registers everything in __init__;
update(), when present, runs every period. This is a thin binding over the
C++ talos::Node (talOS/node), so both languages behave the same. Times are
float seconds (node.now, node.period, node.command_timeout, Subscription.age,
HardwareLink.age, StateMachine.time_in_state), except integer nanoseconds in:
- names ending in _ns (node.now_ns, hardware_sample_time_ns, and message
  fields such as sample_time_ns);
- the hardware sample times, integer node-clock nanoseconds or None:
  HardwareLink.sample_time, Motor and CANcoder position_time and
  velocity_time, Gyro yaw_time and yaw_rate_time (compare them with
  node.now_ns, not node.now);
- Motor and CANcoder position_age and velocity_age, integer nanoseconds or
  None.

These un-suffixed integer-nanosecond hardware accessors beside float-second
ages (HardwareLink.age, Subscription.age) are intentional, documented
exceptions retained for Python API stability.
"""

from __future__ import annotations

from collections.abc import Callable, Sequence
import ctypes
import dataclasses
from datetime import timedelta
import enum
import gc
import hashlib
import importlib.util
import math
import os
import sys
from types import ModuleType
import typing
from typing import Any, Generic, Protocol, TypeVar, overload

from talos import _abi
from talos._abi import TalosError, lib
from talos._messages import Message, enum_names, message_type
from talos.devices import (Alliance, AnalogInput, ArmingBlocker,
                           ArmingInputKind, CANcoder, CANdle, CANrange,
                           DigitalInput, DigitalOutput, DriverStation,
                           DynamicActionSpec, DynamicActions, DynamicCompareOp,
                           DynamicUntilSpec, Encoder, Gyro, HardwareLink,
                           Joystick, LedMode, MatchType, Mode, Motor,
                           OperatorArming, PwmOutput, Target, TargetLane,
                           TunableFloat, _INT64_MAX, _OnNode, _max_age_ns,
                           allow_untargeted_outputs, hardware_sample_time_ns,
                           robot_enabled)
from talos.params import (MAX_SLOT_INDEX, Params, param_error, read_bounded_int,
                          read_finite, read_in_range, read_micros_s,
                          read_non_empty_string, read_non_negative,
                          read_non_negative_int, read_non_zero,
                          read_optional_finite, read_optional_positive,
                          read_positive, read_positive_int, read_slot)

__all__ = [
    "Alliance", "AnalogInput", "ArmingBlocker", "ArmingInputKind",
    "BytePublisher", "CANcoder", "CANdle", "CANrange", "DigitalInput",
    "DigitalOutput", "DriverStation", "DynamicActionSpec", "DynamicActions",
    "DynamicCompareOp", "DynamicUntilSpec", "Encoder", "FieldConfig", "Gyro",
    "HardwareLink", "Joystick", "LedMode", "MAX_SLOT_INDEX", "MatchType",
    "Message", "Mode", "Motor", "Node", "OperatorArming", "Params",
    "Publisher", "PwmOutput", "StateMachine", "Subscription", "TalosError",
    "Target", "TargetLane", "TunableFloat", "Wake", "allow_untargeted_outputs",
    "cpp_node", "hardware_sample_time_ns", "load", "param_error",
    "read_bounded_int", "read_finite", "read_in_range", "read_micros_s",
    "read_non_empty_string", "read_non_negative", "read_non_negative_int",
    "read_non_zero", "read_optional_finite", "read_optional_positive",
    "read_positive", "read_positive_int", "read_slot", "robot_enabled", "run",
]


class Wake(enum.IntEnum):
    """When a subscription's callback runs (talos::Wake). Either way it gets
    every message in sequence, at most 64 per topic per drain."""
    # Each publication wakes the node to run the callback as it arrives.
    ON_PUBLISH = _abi.WAKE_ON_PUBLISH
    # Publications wake nothing: the messages wait for the node's next
    # drain (before its next update() or every(), or another topic's wake).
    AT_DRAIN = _abi.WAKE_AT_DRAIN


_NS = 1e9
_REQUIRED = object()
_PATH_BYTES = 4096  # Linux PATH_MAX, NUL included
_PARAM_KINDS = {bool: _abi.PARAM_BOOL, int: _abi.PARAM_INT,
                float: _abi.PARAM_DOUBLE, str: _abi.PARAM_STRING}
_StateT = TypeVar("_StateT")


class _StrPathLike(Protocol):
    def __fspath__(self) -> str: ...


@dataclasses.dataclass(frozen=True)
class FieldConfig:
    """Optional [field] floor dimensions in metres (talos::config::FieldConfig)."""
    length_m: float
    width_m: float


def _param_kind(key, default):
    """The talos_node_param kind a default asks for."""
    if not isinstance(default, list):
        return _PARAM_KINDS.get(type(default), _abi.PARAM_ANY)
    if not default:
        return _abi.PARAM_LIST
    if all(isinstance(v, str) for v in default):
        return _abi.PARAM_STRING_LIST
    if all(isinstance(v, (int, float)) and not isinstance(v, bool)
           for v in default):
        return _abi.PARAM_DOUBLE_LIST
    raise TypeError(f"param {key!r}: a list default must hold only strings "
                    "or only numbers")


def _param_kind_for_type(key, param_type):
    """The talos_node_param kind an optional_param type asks for."""
    if param_type is None:
        return _abi.PARAM_ANY
    if isinstance(param_type, type) and param_type in _PARAM_KINDS:
        return _PARAM_KINDS[param_type]
    if param_type is list:
        return _abi.PARAM_LIST
    if typing.get_origin(param_type) is list:
        args = typing.get_args(param_type)
        if args == (str,):
            return _abi.PARAM_STRING_LIST
        if args == (float,):
            return _abi.PARAM_DOUBLE_LIST
    raise TypeError(
        f"optional_param {key!r}: expected bool, int, float, str, list, "
        f"list[str], list[float], or None, got {param_type!r}")


def _param_value(out):
    """The Python value of a found talos_node_param result."""
    if out.kind == _abi.PARAM_BOOL:
        return bool(out.boolean)
    if out.kind == _abi.PARAM_INT:
        return out.integer
    if out.kind == _abi.PARAM_DOUBLE:
        return out.number
    if out.kind == _abi.PARAM_STRING_LIST:
        return [out.strings[i].decode() for i in range(out.count)]
    if out.kind == _abi.PARAM_DOUBLE_LIST:
        return [out.numbers[i] for i in range(out.count)]
    return out.string.decode()


class Node:
    """The framework's side of one node. Made by talos, handed to __init__.

    A Node keeps its owner (the talos.testing.Sim hosting it) alive, and
    every wrapper made from it keeps the Node, so the native node outlives
    anything that can reach it.
    """

    def __init__(self, handle: Any, owner: Any = None) -> None:
        self._native = handle
        self._owner = owner
        self._callbacks = []  # C callbacks live as long as the node

    @property
    def _handle(self):
        if self._native is None:
            raise TalosError(
                "this node has been removed or its Sim has been destroyed")
        return self._native

    @property
    def name(self) -> str:
        return _abi.value(lib.talos_node_name(self._handle), b"").decode()

    @property
    def simulation(self) -> bool:
        return _abi.boolean(lib.talos_node_simulation(self._handle))

    @property
    def describing(self) -> bool:
        """True only while the node is built to answer --describe: skip
        building heavy native backends, but validate every parameter and
        declare the same endpoints as in a run."""
        return _abi.boolean(lib.talos_node_describing(self._handle))

    @property
    def now(self) -> float:
        """The node clock in float seconds. round(now * 1e9) recovers the
        integer clock only below 2**51 ns (26 days); a message time such as
        sample_time_ns takes now_ns."""
        return self.now_ns / _NS

    @property
    def now_ns(self) -> int:
        """The node clock in integer nanoseconds (C++ node.now().nanos())."""
        return _abi.value(lib.talos_node_now_ns(self._handle), 0)

    @property
    def tick(self) -> int:  # update() calls so far, one that threw included
        return _abi.value(lib.talos_node_tick(self._handle), 0)

    @property
    def period(self) -> float:
        return _abi.value(lib.talos_node_period_ns(self._handle), 0) / _NS

    @property
    def command_timeout(self) -> float:
        """[robot] command_timeout_us in float seconds (C++ node.command_timeout())."""
        return _abi.value(
            lib.talos_node_command_timeout_ns(self._handle), 0) / _NS

    @property
    def field(self) -> FieldConfig | None:
        """Optional [field] floor dimensions as FieldConfig, or None when unset."""
        length_m = _abi.c_double(0.0)
        width_m = _abi.c_double(0.0)
        present = _abi.ok(lib.talos_node_field(
            self._handle, ctypes.byref(length_m), ctypes.byref(width_m)))
        if not present:
            return None
        return FieldConfig(length_m=length_m.value, width_m=width_m.value)

    @property
    def config_path(self) -> str:
        return _abi.value(lib.talos_node_config_path(self._handle),
                          b"").decode()

    @property
    def session_dir(self) -> str | None:
        """The session output directory (parent of --log), or None without
        --log (tests) and in --describe, --replay and --replay-inputs."""
        path = _abi.value(lib.talos_node_session_dir(self._handle), None)
        return None if path is None else path.decode()

    def trajectory_path(self, name: str) -> str:
        """The absolute path (str) of this subsystem's [trajectories] entry
        `name`, resolved by the C++ config (Node::trajectory_path); raises
        TalosError naming the key when the config does not declare it."""
        out = ctypes.create_string_buffer(_PATH_BYTES)
        _abi.ok(lib.talos_node_trajectory_path(
            self._handle, _abi.encode(name), out, _PATH_BYTES))
        return out.value.decode()

    @overload
    def param(self, key: str) -> Any: ...
    @overload
    def param(self, key: str, default: bool) -> bool: ...
    @overload
    def param(self, key: str, default: int) -> int: ...
    @overload
    def param(self, key: str, default: float) -> float: ...
    @overload
    def param(self, key: str, default: str) -> str: ...
    @overload
    def param(self, key: str, default: list[str]) -> list[str]: ...
    @overload
    def param(self, key: str, default: list[float]) -> list[float]: ...
    @overload
    def param(self, key: str, default: Any) -> Any: ...

    def param(self, key: str, default: Any = _REQUIRED) -> Any:
        """A key of this subsystem's config table, typed like `default`.

        Without a default the key must exist. Dotted keys reach nested tables
        and an index reaches an array element ("geometry.modules[0].x_m";
        past the end is absent). A TOML array comes back as a list: of str,
        or of float (integer elements convert). A list default asks for an
        array; its elements pick the element type, and [] accepts either.
        """
        kind = _param_kind(key, default)
        out = _abi.Param()
        found = _abi.ok(lib.talos_node_param(
            self._handle, _abi.encode(key), kind, default is _REQUIRED, out))
        return _param_value(out) if found else default

    @overload
    def optional_param(
        self, key: str, param_type: None = None
    ) -> Any | None: ...
    @overload
    def optional_param(
        self, key: str, param_type: type[bool]
    ) -> bool | None: ...
    @overload
    def optional_param(
        self, key: str, param_type: type[int]
    ) -> int | None: ...
    @overload
    def optional_param(
        self, key: str, param_type: type[float]
    ) -> float | None: ...
    @overload
    def optional_param(
        self, key: str, param_type: type[str]
    ) -> str | None: ...
    @overload
    def optional_param(self, key: str, param_type: Any) -> Any | None: ...

    def optional_param(
        self, key: str, param_type: Any = None
    ) -> Any | None:
        """A key of this subsystem's config table, or None when absent.

        When `param_type` is given (bool, int, float, str, list, list[str],
        or list[float]), a present key of another type raises TalosError
        (matching C++ Node::optional_param<T>).
        """
        kind = _param_kind_for_type(key, param_type)
        out = _abi.Param()
        found = _abi.ok(lib.talos_node_param(
            self._handle, _abi.encode(key), kind, False, out))
        return _param_value(out) if found else None

    @overload
    def param_of(self, subsystem: str, key: str) -> Any: ...
    @overload
    def param_of(self, subsystem: str, key: str, default: bool) -> bool: ...
    @overload
    def param_of(self, subsystem: str, key: str, default: int) -> int: ...
    @overload
    def param_of(self, subsystem: str, key: str, default: float) -> float: ...
    @overload
    def param_of(self, subsystem: str, key: str, default: str) -> str: ...
    @overload
    def param_of(
        self, subsystem: str, key: str, default: list[str]
    ) -> list[str]: ...
    @overload
    def param_of(
        self, subsystem: str, key: str, default: list[float]
    ) -> list[float]: ...
    @overload
    def param_of(self, subsystem: str, key: str, default: Any) -> Any: ...

    def param_of(
        self, subsystem: str, key: str, default: Any = _REQUIRED
    ) -> Any:
        """param() of another subsystem's table, [subsystems.<subsystem>].

        For a value that subsystem owns, so it is configured once. Read-only
        and only in __init__; a subsystem the config lacks raises TalosError
        even with a default.
        """
        kind = _param_kind(key, default)
        out = _abi.Param()
        found = _abi.ok(lib.talos_node_param_of(
            self._handle, _abi.encode(subsystem), _abi.encode(key), kind,
            default is _REQUIRED, out))
        return _param_value(out) if found else default

    def subscribe(
        self,
        msg: type[Any],
        topic: str,
        callback: Callable[[Message], Any] | None = None,
        optional: bool = False,
        *,
        wake: Wake = Wake.ON_PUBLISH,
    ) -> Subscription:
        """The latest `msg` on `topic`; callback(message) on each arrival.

        optional: the graph lint tolerates no publisher. wake, with a
        callback: Wake.ON_PUBLISH (the default) wakes the node on each
        publication to run it; Wake.AT_DRAIN wakes nothing and runs it at
        the node's next drain, for a node that needs every message but acts
        on them at its tick. A node with no timer is woken either way.
        """
        mtype = message_type(msg)
        on_message = _abi.MESSAGE_CALLBACK()
        if callback is not None:
            on_message = self._keep(_abi.MESSAGE_CALLBACK(_abi.callback(
                lambda data, size, _: callback(
                    mtype.decode(ctypes.string_at(data, size))))))
        index = _abi.index(lib.talos_node_subscribe(
            self._handle, _abi.encode(topic), mtype.size,
            _abi.schema_of(mtype), bool(optional), int(Wake(wake)),
            on_message, None))
        return Subscription(self, mtype, index)

    def publish(self, msg: type[Any], topic: str) -> Publisher:
        mtype = message_type(msg)
        index = _abi.index(lib.talos_node_publish(
            self._handle, _abi.encode(topic), mtype.size,
            _abi.schema_of(mtype)))
        return Publisher(self, mtype, index)

    def publish_bytes(
        self,
        topic: str,
        max_bytes: int,
        *,
        slots: int = 1024,
        drop_newest: bool = False,
        external: bool = False,
    ) -> BytePublisher:
        """A topic of variable-length messages, each at most `max_bytes`."""
        max_bytes = _abi.check_int(max_bytes, 0, _abi.UINT32_MAX, "max_bytes")
        slots = _abi.check_int(slots, 0, _abi.UINT32_MAX, "slots")
        index = _abi.index(lib.talos_node_publish_bytes(
            self._handle, _abi.encode(topic), max_bytes,
            slots, bool(drop_newest), bool(external)))
        return BytePublisher(self, index)

    def every(self, period: float, fn: Callable[[], Any]) -> None:
        """Calls fn() every `period` seconds, besides update()."""
        _abi.ok(lib.talos_node_every(
            self._handle, _abi.duration_ns(period, "period"),
            self._keep(_abi.CALLBACK(_abi.callback(lambda _: fn()))), None))

    def _keep(self, c_callback):
        self._callbacks.append(c_callback)
        return c_callback


class Subscription(_OnNode):
    """Latest value on a topic, aged from publication, not delivery.

    Without a callback each drain skips to the newest message. With a callback
    the framework delivers in sequence, up to 64 messages per topic per drain.
    """

    def __init__(self, node: Node, mtype: Any, index: int) -> None:
        super().__init__(node)
        self._type, self._index = mtype, index

    @property
    def value(self) -> Message | None:
        """The latest message, or None before the first."""
        if not self.has_value:
            return None
        data = lib.talos_subscription_value(self._node, self._index)
        if not data:
            _abi.fail()
        return self._type.decode(ctypes.string_at(data, self._type.size))

    @property
    def has_value(self) -> bool:
        return _abi.boolean(
            lib.talos_subscription_has_value(self._node, self._index))

    def fresh(self, max_age: float | timedelta | None = None) -> bool:
        """has_value and age < max_age (default [robot] command_timeout)."""
        node = self._node
        max_age_ns = _max_age_ns(max_age)
        if max_age_ns is None:
            _ = self.has_value
            return False
        return _abi.boolean(lib.talos_subscription_fresh(
            node, self._index, max_age_ns))

    @property
    def age(self) -> float:  # seconds since publication; inf before the first
        if not self.has_value:
            return math.inf
        return _abi.value(
            lib.talos_subscription_age_ns(self._node, self._index),
            _INT64_MAX) / _NS

    @property
    def updated(self) -> bool:  # a message arrived since the previous update() began
        return _abi.boolean(
            lib.talos_subscription_updated(self._node, self._index))


class Publisher(_OnNode):
    def __init__(self, node: Node, mtype: Any, index: int) -> None:
        super().__init__(node)
        self._type, self._index = mtype, index

    def send(
        self, message: Message | None = None, /, **fields: Any
    ) -> bool:
        """send(field=value, ...) naming every .fbs field (an omitted one
        raises TypeError), or send(message) to re-send a received one."""
        data = self._type.payload("send", message, fields)
        return _abi.boolean(lib.talos_publisher_send(
            self._node, self._index, data, len(data)))


class BytePublisher(_OnNode):
    """A variable-length message topic; see Node.publish_bytes."""

    def __init__(self, node: Node, index: int) -> None:
        super().__init__(node)
        self._index = index

    def send(self, data: bytes | bytearray | memoryview) -> bool:
        """Publishes `data` (bytes, bytearray, or memoryview); False when
        dropped or longer than max_bytes."""
        if not isinstance(data, (bytes, bytearray, memoryview)):
            raise TypeError(f"expected bytes-like object, got "
                            f"{type(data).__name__}")
        raw = bytes(data)
        if len(raw) > _abi.UINT32_MAX:
            raise ValueError(f"message too large: {len(raw)} bytes")
        return _abi.boolean(lib.talos_byte_publisher_send(
            self._node, self._index, raw, len(raw)))


class StateMachine(_OnNode, Generic[_StateT]):
    """A state plus when it was entered, ticking with the node.

    States are enum.Enum members, or the int values of a flatc enum class
    given as `states`:

        self.sm = talos.StateMachine(node, State.STOWED, states=State)

    With either, repr names the states and go() refuses a value that is not
    one of them.
    """

    def __init__(
        self, node: Node, initial: _StateT, states: type[Any] | None = None
    ) -> None:
        if states is None and isinstance(initial, enum.Enum):
            states = type(initial)
        self._states = states
        self._names = enum_names(states) if states is not None else None
        self._check(initial)
        super().__init__(node)
        self._enum_type = type(initial) if isinstance(initial, enum.Enum) else None
        self._index = _abi.index(lib.talos_state_machine_create(
            self._node, self._to_int(initial)))

    def _to_int(self, state):
        raw = state.value if isinstance(state, enum.Enum) else state
        return _abi.check_int(raw, _abi.INT64_MIN, _abi.INT64_MAX, "state")

    def _from_int(self, raw):
        return self._enum_type(raw) if self._enum_type is not None else int(raw)

    @property
    def state(self) -> _StateT:
        return self._from_int(_abi.value(
            lib.talos_state_machine_state(self._node, self._index), 0))

    @property
    def previous(self) -> _StateT:
        return self._from_int(_abi.value(
            lib.talos_state_machine_previous(self._node, self._index), 0))

    def is_(self, state: _StateT) -> bool:
        return self.state == state

    def go(self, state: _StateT) -> None:
        """Switch to `state`; a no-op when already in it."""
        self._check(state)
        _abi.ok(lib.talos_state_machine_go(
            self._node, self._index, self._to_int(state)))

    def __repr__(self) -> str:
        return (f"StateMachine({self._name(self.state)}, "
                f"previous={self._name(self.previous)}, "
                f"time_in_state={self.time_in_state:g}s)")

    def _name(self, state):
        if self._names is not None and state in self._names:
            return self._names[state]
        return repr(state)

    def _check(self, state):
        if self._names is not None and state not in self._names:
            raise ValueError(f"{self._states.__qualname__} has no state "
                             f"{state!r}; it has "
                             f"{', '.join(self._names.values())}")

    @property
    def time_in_state(self) -> float:
        """Seconds since go() entered the state: elapsed time, so it
        includes a stall the node did not observe (a state entered 30 ms
        before a 600 ms stall reads 0.63 s on the first tick back). Do not
        let it permit an action across a stall."""
        return _abi.value(lib.talos_state_machine_time_in_state_ns(
            self._node, self._index), 0) / _NS

    @property
    def just_entered(self) -> bool:
        """True during the first update() tick that starts in this state."""
        return _abi.boolean(lib.talos_state_machine_just_entered(
            self._node, self._index))

def _factory(cls, built, owner=None, freeze=False):
    """A C factory: builds cls on a new Node and installs its update().

    Appends (node, object) to `built`, which must outlive the C++ node: the
    Node holds the C callbacks. `owner` is what owns the native node (a
    talos.testing.Sim), kept alive by the Node. `freeze` calls
    _freeze_construction() once the object is built.
    """
    def build(handle, _):
        node = Node(handle, owner)
        built.append((node, None))
        obj = cls(node)
        update = getattr(obj, "update", None)
        if update is not None:
            _abi.ok(lib.talos_node_set_update(
                handle,
                node._keep(_abi.CALLBACK(_abi.callback(lambda _: update()))),
                None))
        built[-1] = (node, obj)
        if freeze:
            _freeze_construction()
    return _abi.FACTORY(_abi.callback(build))


def _freeze_construction():
    """Collects construction's garbage, then moves every surviving object
    (modules, config, the node and what its constructor built) to the
    collector's permanent generation, so no later collection rescans them.
    A cycle created before this call and dropped after it is never freed.
    """
    gc.collect()
    gc.freeze()


def run(
    cls: type[Any],
    node_name: str,
    node_target: str,
    argv: Sequence[str] | None = None,
) -> int:
    """Runs cls as this process's node (what talos_py_node's main calls).

    Same flags as a C++ node: --sim --describe --log --session-id --config
    --replay --duration-s. Freezes the garbage collector's heap once the node
    is built, before its loop runs (_freeze_construction). Returns the exit
    code.
    """
    argv = sys.argv if argv is None else argv
    c_argv = (ctypes.c_char_p * (len(argv) + 1))(
        *[_abi.encode(a) for a in argv], None)
    built = []
    try:
        code = lib.talos_run(len(argv), c_argv, _abi.encode(node_name),
                             _abi.encode(node_target),
                             _factory(cls, built, freeze=True), None)
    finally:
        for node, _ in built:
            node._native = None
            node._callbacks.clear()
            node._owner = None
    if code != 0 and _abi.pending() is not None:
        _abi.fail()
    return code


def load(path: str | _StrPathLike) -> ModuleType:
    """The Python file at `path`, as a module.

    A node file is loaded by path, not imported by name: intake.py shares
    its name with the `intake` message package it imports, and must not
    shadow it.
    """
    path = os.path.abspath(os.fspath(path))
    if not os.path.exists(path):
        raise FileNotFoundError(f"no such Python file: {path}")
    if not os.path.isfile(path):
        raise ValueError(f"cannot load {path}: not a file")
    stem = os.path.splitext(os.path.basename(path))[0]
    digest = hashlib.sha256(
        path.encode("utf-8", errors="surrogateescape")).hexdigest()[:16]
    name = f"_talos_node_{stem}_{digest}"
    spec = importlib.util.spec_from_file_location(name, path)
    if spec is None or spec.loader is None:
        raise ValueError(f"cannot load Python module from {path}")
    directory = os.path.dirname(path)
    sys.path[:] = [p for p in sys.path if os.path.abspath(p) != directory]
    module = importlib.util.module_from_spec(spec)
    previous = sys.modules.get(name)
    sys.modules[name] = module
    try:
        spec.loader.exec_module(module)
    except BaseException:
        if previous is None:
            sys.modules.pop(name, None)
        else:
            sys.modules[name] = previous
        raise
    return module


def _resolve_library(library_path):
    candidates = [library_path]
    repo_root = os.path.abspath(
        os.path.join(os.path.dirname(__file__), "..", "..", ".."))
    candidates.append(os.path.join(repo_root, library_path))
    runfiles_dir = os.environ.get("RUNFILES_DIR")
    if runfiles_dir:
        candidates.append(os.path.join(runfiles_dir, "_main", library_path))
        candidates.append(os.path.join(runfiles_dir, library_path))
    if sys.argv and sys.argv[0]:
        candidates.append(
            os.path.join(f"{sys.argv[0]}.runfiles", "_main", library_path))
    for candidate in candidates:
        if os.path.exists(candidate):
            return candidate
    raise TalosError(f"C++ node library not found: {library_path}")


def cpp_node(library_path: str, name: str = "main") -> type[Any]:
    """Wraps a C++ node exported with TALOS_EXPORT_NODE(name, Class) as a
    Python node class.

    The library must be a talos_cc_shared_node: it then needs
    libtalos_node.so, which _abi loaded at import, and the loader reuses that
    image (macOS by install name, Linux by soname) rather than a second copy
    of the framework.

    Built inside a Python node class, the hosted class's update() runs each
    tick before the Python class's own update(), and several hosted classes
    run in the order they were built."""
    resolved = _resolve_library(library_path)
    cdll = ctypes.CDLL(resolved)
    fn = getattr(cdll, f"talos_cpp_node_{name}")
    fn.argtypes = [_abi.c_void_p, _abi.c_void_p]
    fn.restype = _abi.c_int32

    class CppNode:
        def __init__(self, node):
            if fn(node._handle, None) < 0:
                err = lib.talos_last_error().decode()
                raise TalosError(err or "C++ node initialization failed")

    return CppNode
