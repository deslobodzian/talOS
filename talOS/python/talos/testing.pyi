"""Type stubs for talos.testing (simulated clock & SimHardware test harness)."""

from collections.abc import Sequence
from typing import Any, NamedTuple, TypeVar

from talos import Alliance, LedMode, MatchType, Message, Mode, Node

_NodeObjT = TypeVar("_NodeObjT")

class MotorRequest(NamedTuple):
    mode: Mode
    demand: float
    ff_volts: float
    slot: int

class LedRequest(NamedTuple):
    mode: LedMode
    r: int
    g: int
    b: int
    w: int
    start_index: int
    count: int
    rate_hz: float
    brightness: int

class Stick(NamedTuple):
    axes: Sequence[float] = ()
    buttons: Sequence[int] = ()
    povs: Sequence[int] = ()
    name: str = ""
    button_count: int | None = None

class Sim:
    """Virtual-time simulation harness hosting one or more nodes."""

    def __init__(
        self, config_path: str | bytes | None = None, *, _handle: Any = None
    ) -> None: ...
    @classmethod
    def from_toml(cls, robot_toml: str | bytes) -> Sim: ...
    def set_session_dir(self, path: str | bytes | None) -> None: ...
    def add(self, cls: type[_NodeObjT], node_name: str | bytes) -> _NodeObjT: ...
    def remove(self, node_name: str | bytes) -> None: ...
    def node(self, node_name: str | bytes) -> Node: ...
    def step(self, seconds: float) -> None: ...
    def pause(self, node_name: str | bytes, seconds: float) -> None: ...
    def resume(self, node_name: str | bytes) -> None: ...
    @property
    def now(self) -> float: ...
    @property
    def now_ns(self) -> int: ...
    def publish(
        self,
        msg: type[Any],
        topic: str | bytes,
        message: Message | None = None,
        /,
        **fields: Any,
    ) -> None: ...
    def latest(self, msg: type[Any], topic: str | bytes) -> Message | None: ...
    @property
    def driver_station_generation(self) -> int: ...
    def publish_target(
        self,
        msg: type[Any],
        subsystem: str | bytes,
        source: str | bytes,
        message: Message | None = None,
        /,
        *,
        mode_since_us: int | None = None,
        **fields: Any,
    ) -> None: ...
    def release_target(
        self, msg: type[Any], subsystem: str | bytes, source: str | bytes
    ) -> None: ...
    def latest_target(
        self, msg: type[Any], subsystem: str | bytes, source: str | bytes
    ) -> Message | None: ...
    def latest_bytes(self, topic: str | bytes) -> bytes | None: ...

class SimHardware:
    """Simulated hardware bridge and Driver Station feeder for a Sim."""

    def __init__(self, sim: Sim) -> None: ...
    def enable(self, on: bool = True) -> None: ...
    def ideal_motors(self, on: bool = True) -> None: ...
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
    ) -> None: ...
    def set_limit_switches(
        self,
        node: str | bytes,
        device: str | bytes,
        forward: bool = False,
        reverse: bool = False,
    ) -> None: ...
    def set_digital_input(
        self, node: str | bytes, device: str | bytes, value: bool
    ) -> None: ...
    def set_analog_input(
        self, node: str | bytes, device: str | bytes, volts: float
    ) -> None: ...
    def set_encoder(
        self,
        node: str | bytes,
        device: str | bytes,
        position: float,
        velocity: float,
    ) -> None: ...
    def set_cancoder(
        self,
        node: str | bytes,
        device: str | bytes,
        position: float,
        velocity: float,
        position_age_us: int = 0,
        velocity_age_us: int = 0,
    ) -> None: ...
    def set_gyro(
        self,
        node: str | bytes,
        device: str | bytes,
        yaw: float,
        yaw_rate: float,
        yaw_age_us: int = 0,
        yaw_rate_age_us: int = 0,
    ) -> None: ...
    def set_gyro_attitude(
        self,
        node: str | bytes,
        device: str | bytes,
        pitch_rot: float,
        roll_rot: float,
    ) -> None: ...
    def set_canrange(
        self,
        node: str | bytes,
        device: str | bytes,
        distance_m: float,
        detected: bool,
        signal_strength: float = 5000.0,
        std_dev_m: float = 0.0,
    ) -> None: ...
    def set_gateway_clock(
        self, offset: float = 0.0, latency: float = 0.0
    ) -> None: ...
    def set_connected(
        self, node: str | bytes, device: str | bytes, connected: bool
    ) -> None: ...
    def reset_device(self, node: str | bytes, device: str | bytes) -> None: ...
    def lose_states(self, count: int) -> None: ...
    def reboot(self) -> None: ...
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
        alliance: Alliance | int = ...,
        station: int = 0,
        match_time: float = 0.0,
        match_time_s: float | None = None,
        match_type: MatchType | int = ...,
        match_number: int = 0,
        replay_number: int = 0,
        game_specific_message: str | bytes = "",
        event_name: str | bytes = "",
        joysticks: Sequence[Stick] = (),
    ) -> None: ...
    def stop_driver_station(self) -> None: ...
    def close(self) -> None: ...
    def __enter__(self) -> SimHardware: ...
    def __exit__(self, *exc: object) -> bool: ...
    def motor_request(
        self, node: str | bytes, device: str | bytes
    ) -> MotorRequest: ...
    def digital_output(
        self, node: str | bytes, device: str | bytes
    ) -> bool: ...
    def pwm(self, node: str | bytes, device: str | bytes) -> float | None: ...
    def led(self, node: str | bytes, device: str | bytes) -> LedRequest: ...
    def applied_motor(
        self, node: str | bytes, device: str | bytes
    ) -> MotorRequest: ...
    def applied_digital_output(
        self, node: str | bytes, device: str | bytes
    ) -> bool: ...
    def applied_pwm(
        self, node: str | bytes, device: str | bytes
    ) -> float | None: ...
    def applied_led(
        self, node: str | bytes, device: str | bytes
    ) -> LedRequest: ...
