"""Type stubs for the public talos Python API."""

from collections.abc import Callable, Sequence
import dataclasses
from datetime import timedelta
import enum
import os
from types import ModuleType
from typing import Any, Generic, TypeVar, overload

from talos.devices import (
    Alliance as Alliance,
    AnalogInput as AnalogInput,
    ArmingBlocker as ArmingBlocker,
    ArmingInputKind as ArmingInputKind,
    CANcoder as CANcoder,
    CANdle as CANdle,
    CANrange as CANrange,
    DigitalInput as DigitalInput,
    DigitalOutput as DigitalOutput,
    DriverStation as DriverStation,
    DynamicActions as DynamicActions,
    DynamicActionSpec as DynamicActionSpec,
    DynamicCompareOp as DynamicCompareOp,
    DynamicUntilSpec as DynamicUntilSpec,
    Encoder as Encoder,
    Gyro as Gyro,
    HardwareLink as HardwareLink,
    Joystick as Joystick,
    LedMode as LedMode,
    MatchType as MatchType,
    Mode as Mode,
    Motor as Motor,
    OperatorArming as OperatorArming,
    PwmOutput as PwmOutput,
    Target as Target,
    TargetLane as TargetLane,
    TunableFloat as TunableFloat,
    allow_untargeted_outputs as allow_untargeted_outputs,
    hardware_sample_time_ns as hardware_sample_time_ns,
    robot_enabled as robot_enabled,
)

__all__: list[str]

_StateT = TypeVar("_StateT")

class TalosError(RuntimeError):
    """A talOS C++ call failed; the message is the C++ error."""

class Message:
    """Decoded FlatBuffers struct message view with dynamic field access."""

    def __init__(self, mtype: Any, data: bytes | bytearray | memoryview) -> None: ...
    def __getattr__(self, name: str) -> Any: ...
    def __eq__(self, other: object) -> bool: ...
    def __repr__(self) -> str: ...

class Wake(enum.IntEnum):
    """When a subscription callback runs (talos::Wake)."""

    ON_PUBLISH: int
    AT_DRAIN: int

@dataclasses.dataclass(frozen=True)
class FieldConfig:
    """Optional [field] floor dimensions in metres."""

    length_m: float
    width_m: float

class Node:
    """Framework handle passed to a Python node's __init__(self, node)."""

    def __init__(self, handle: Any, owner: Any = None) -> None: ...
    @property
    def name(self) -> str: ...
    @property
    def simulation(self) -> bool: ...
    @property
    def describing(self) -> bool: ...
    @property
    def now(self) -> float: ...
    @property
    def now_ns(self) -> int: ...
    @property
    def tick(self) -> int: ...
    @property
    def period(self) -> float: ...
    @property
    def command_timeout(self) -> float: ...
    @property
    def field(self) -> FieldConfig | None: ...
    @property
    def config_path(self) -> str: ...
    @property
    def session_dir(self) -> str | None: ...
    def trajectory_path(self, name: str) -> str: ...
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
    @overload
    def optional_param(self, key: str, param_type: None = None) -> Any | None: ...
    @overload
    def optional_param(self, key: str, param_type: type[bool]) -> bool | None: ...
    @overload
    def optional_param(self, key: str, param_type: type[int]) -> int | None: ...
    @overload
    def optional_param(
        self, key: str, param_type: type[float]
    ) -> float | None: ...
    @overload
    def optional_param(self, key: str, param_type: type[str]) -> str | None: ...
    @overload
    def optional_param(self, key: str, param_type: Any) -> Any | None: ...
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
    def subscribe(
        self,
        msg: type[Any],
        topic: str,
        callback: Callable[[Message], Any] | None = None,
        optional: bool = False,
        *,
        wake: Wake = ...,
    ) -> Subscription: ...
    def publish(self, msg: type[Any], topic: str) -> Publisher: ...
    def publish_bytes(
        self,
        topic: str,
        max_bytes: int,
        *,
        slots: int = 1024,
        drop_newest: bool = False,
        external: bool = False,
    ) -> BytePublisher: ...
    def every(self, period: float, fn: Callable[[], Any]) -> None: ...

class Subscription:
    """Latest value on a topic, aged from publication."""

    def __init__(self, node: Node, mtype: Any, index: int) -> None: ...
    @property
    def value(self) -> Message | None: ...
    @property
    def has_value(self) -> bool: ...
    def fresh(self, max_age: float | timedelta | None = None) -> bool: ...
    @property
    def age(self) -> float: ...
    @property
    def updated(self) -> bool: ...

class Publisher:
    """Typed FlatBuffers struct publisher."""

    def __init__(self, node: Node, mtype: Any, index: int) -> None: ...
    def send(self, message: Message | None = None, /, **fields: Any) -> bool: ...

class BytePublisher:
    """Variable-length byte publisher."""

    def __init__(self, node: Node, index: int) -> None: ...
    def send(self, data: bytes | bytearray | memoryview) -> bool: ...

class StateMachine(Generic[_StateT]):
    """Node-clocked state machine supporting enum.Enum or flatc int states."""

    def __init__(
        self, node: Node, initial: _StateT, states: type[Any] | None = None
    ) -> None: ...
    @property
    def state(self) -> _StateT: ...
    @property
    def previous(self) -> _StateT: ...
    def is_(self, state: _StateT) -> bool: ...
    def go(self, state: _StateT) -> None: ...
    @property
    def time_in_state(self) -> float: ...
    @property
    def just_entered(self) -> bool: ...

def run(
    cls: type[Any],
    node_name: str,
    node_target: str,
    argv: Sequence[str] | None = None,
) -> int: ...

def load(path: str | os.PathLike[str]) -> ModuleType: ...

def cpp_node(library_path: str, name: str = "main") -> type[Any]: ...
