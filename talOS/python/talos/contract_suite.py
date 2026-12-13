"""Shared node-contract verification helpers for Python node tests.

Mirrors ``talOS/node/contract_test_suite.h`` over ``talos.testing.Sim`` and
``talos.testing.SimHardware`` so Python actuator node test suites can express
the docs/TESTING.md §7 node test matrix without repeating Sim/hardware/target
plumbing.
"""

from __future__ import annotations

from collections.abc import Callable, Iterable, Sequence
import math
from typing import Any
import unittest

import talos
from talos.testing import Sim, SimHardware

DEFAULT_DS_SETTLE_S = 0.01
DEFAULT_DISABLE_STEP_S = 0.04
DEFAULT_REENABLE_STEP_S = 0.02
DEFAULT_STALE_GEN_STEP_S = 0.02
US_PER_S = 1_000_000
UINT64_MAX = (1 << 64) - 1
NON_FINITE_FLOATS: tuple[float, ...] = (
    float("nan"),
    float("inf"),
    float("-inf"),
)

__all__ = (
    "ActuatorNodeTestCase",
    "DEFAULT_DISABLE_STEP_S",
    "DEFAULT_DS_SETTLE_S",
    "DEFAULT_REENABLE_STEP_S",
    "DEFAULT_STALE_GEN_STEP_S",
    "NON_FINITE_FLOATS",
    "verify_actuator_disabled_neutrality",
    "verify_actuator_driver_station_loss_neutrality",
    "verify_actuator_estop_neutrality",
    "verify_actuator_fault_neutrality",
    "verify_actuator_never_sent_neutrality",
    "verify_actuator_non_finite_neutrality",
    "verify_actuator_released_lane_neutrality",
    "verify_actuator_stale_target_neutrality",
    "verify_bad_parameter_fails_construction",
    "verify_describe_contract",
    "verify_earlier_generation_target_ignored",
    "verify_hardware_age_until_stale",
    "verify_motors_neutral",
    "verify_other_modes_lane_ignored",
)


def verify_motors_neutral(
    case: unittest.TestCase,
    hw: SimHardware,
    node_name: str,
    motors: Sequence[str],
) -> None:
    """Asserts every motor in ``motors`` is neutral in request and applied."""
    for motor in motors:
        with case.subTest(motor=motor):
            case.assertEqual(
                hw.motor_request(node_name, motor).mode, talos.Mode.NEUTRAL
            )
            case.assertEqual(
                hw.applied_motor(node_name, motor).mode, talos.Mode.NEUTRAL
            )


def verify_actuator_disabled_neutrality(
    hw: SimHardware,
    drive_live: Callable[[], None],
    hold_disabled: Callable[[], None],
    expect_neutral: Callable[[], None],
) -> None:
    """Matrix case 2: drives live, disables hardware, holds, checks neutral."""
    drive_live()
    hw.enable(False)
    hold_disabled()
    expect_neutral()


def verify_actuator_estop_neutrality(
    hw: SimHardware,
    drive_live: Callable[[], None],
    hold_estopped: Callable[[], None],
    expect_neutral: Callable[[], None],
) -> None:
    """Drives live, engages hardware disable + DS E-stop, checks neutral."""
    drive_live()
    hw.enable(False)
    hw.set_driver_station(enabled=False, estop=True)
    hold_estopped()
    expect_neutral()


def verify_actuator_stale_target_neutrality(
    sim: Sim,
    drive_live: Callable[[], None],
    stale_wait_s: float,
    expect_neutral: Callable[[], None],
) -> None:
    """Matrix case 3: drives live, lets the lane go stale, checks neutral."""
    drive_live()
    sim.step(stale_wait_s)
    expect_neutral()


def verify_actuator_released_lane_neutrality(
    sim: Sim,
    drive_live: Callable[[], None],
    release_lane: Callable[[], None],
    settle_s: float,
    expect_neutral: Callable[[], None],
) -> None:
    """Matrix case 4: drives live, releases the lane, settles, checks neutral."""
    drive_live()
    release_lane()
    sim.step(settle_s)
    expect_neutral()


def verify_actuator_never_sent_neutrality(
    sim: Sim,
    prepare: Callable[[], None],
    wait_s: float,
    expect_neutral: Callable[[], None],
) -> None:
    """Matrix case 5: enables without sending a target, steps, checks neutral."""
    prepare()
    sim.step(wait_s)
    expect_neutral()


def verify_actuator_driver_station_loss_neutrality(
    hw: SimHardware,
    drive_live: Callable[[], None],
    hold_without_ds: Callable[[], None],
    expect_neutral: Callable[[], None],
) -> None:
    """Matrix case 6: drives live, stops DS packets, holds, checks neutral."""
    drive_live()
    hw.stop_driver_station()
    hold_without_ds()
    expect_neutral()


def verify_actuator_fault_neutrality(
    hw: SimHardware,
    node_name: str,
    device_name: str,
    drive_live: Callable[[], None],
    hold_disconnected: Callable[[], None],
    expect_neutral: Callable[[], None],
    *,
    reconnect_after: bool = False,
) -> None:
    """Matrix case 7: drives live, disconnects device feedback, checks neutral."""
    drive_live()
    hw.set_connected(node_name, device_name, False)
    hold_disconnected()
    expect_neutral()
    if reconnect_after:
        hw.set_connected(node_name, device_name, True)


def verify_actuator_non_finite_neutrality(
    case: unittest.TestCase,
    bad_inputs: Iterable[Any],
    drive_live: Callable[[], None],
    send_bad: Callable[[Any], None],
    expect_neutral: Callable[[], None],
) -> None:
    """Matrix case 8: drives live before each bad input, then checks neutral."""
    for bad in bad_inputs:
        with case.subTest(bad=bad):
            drive_live()
            send_bad(bad)
            expect_neutral()


def verify_bad_parameter_fails_construction(
    case: unittest.TestCase,
    node_cls: type[Any],
    node_name: str,
    robot_toml: str,
    expected_substrings: Sequence[str] | str,
) -> None:
    """Matrix case 9: checks invalid TOML refuses node construction cleanly."""
    substrings = (
        (expected_substrings,)
        if isinstance(expected_substrings, str)
        else tuple(expected_substrings)
    )
    sim = Sim.from_toml(robot_toml)
    with case.assertRaises((ValueError, talos.TalosError)) as raised:
        sim.add(node_cls, node_name)
    message = str(raised.exception)
    for expected in substrings:
        if expected:
            case.assertIn(expected, message)


def verify_other_modes_lane_ignored(
    sim: Sim,
    hw: SimHardware,
    drive_other_in_teleop: Callable[[], None],
    release_other: Callable[[], None],
    drive_teleop_live: Callable[[], None],
    drive_teleop_in_auto: Callable[[], None],
    expect_neutral: Callable[[], None],
    *,
    mode_settle_s: float = DEFAULT_REENABLE_STEP_S,
) -> None:
    """Matrix case 10: verifies auto lane ignored in teleop and vice versa."""
    drive_other_in_teleop()
    expect_neutral()
    release_other()
    drive_teleop_live()
    hw.set_driver_station(enabled=True, autonomous=True)
    sim.step(mode_settle_s)
    drive_teleop_in_auto()
    expect_neutral()


def verify_earlier_generation_target_ignored(
    case: unittest.TestCase,
    sim: Sim,
    hw: SimHardware,
    drive_live: Callable[[], None],
    publish_stale_gen: Callable[[int], None],
    expect_neutral: Callable[[], None],
    drive_current_gen: Callable[[], None],
    *,
    disable_step_s: float = DEFAULT_DISABLE_STEP_S,
    reenable_step_s: float = DEFAULT_REENABLE_STEP_S,
    stale_step_s: float = DEFAULT_STALE_GEN_STEP_S,
) -> None:
    """Matrix case 11: rejects targets stamped with an earlier DS generation."""
    drive_live()
    before = sim.driver_station_generation
    hw.set_driver_station(enabled=False, teleop=True)
    sim.step(disable_step_s)
    hw.set_driver_station(enabled=True, teleop=True)
    sim.step(reenable_step_s)
    case.assertNotEqual(sim.driver_station_generation, before)
    publish_stale_gen(before)
    sim.step(stale_step_s)
    expect_neutral()
    drive_current_gen()


def verify_describe_contract(
    case: unittest.TestCase,
    sim: Sim,
    node_name: str,
    expected_period_s: float,
    expected_command_timeout_s: float,
) -> None:
    """Verifies node metadata hosted inside a Sim."""
    node = sim.node(node_name)
    case.assertEqual(node.name, node_name)
    case.assertFalse(node.describing)
    case.assertTrue(math.isclose(node.period, expected_period_s, rel_tol=1e-9))
    case.assertTrue(
        math.isclose(
            node.command_timeout, expected_command_timeout_s, rel_tol=1e-9
        )
    )


def verify_hardware_age_until_stale(
    case: unittest.TestCase,
    sim: Sim,
    hw: SimHardware,
    read_age_us: Callable[[], int],
    period_s: float,
    lost_states: int,
) -> None:
    """Verifies hardware_age_us climbs per lost state and hits UINT64_MAX."""
    period_us = round(period_s * US_PER_S)
    case.assertEqual(read_age_us(), period_us)
    hw.lose_states(lost_states)
    sim.step(period_s * lost_states)
    case.assertEqual(read_age_us(), period_us * lost_states)
    sim.step(period_s)
    case.assertEqual(read_age_us(), UINT64_MAX)


class ActuatorNodeTestCase(unittest.TestCase):
    """Base TestCase hosting one Python actuator node on Sim + SimHardware."""

    sim: Sim
    hw: SimHardware
    node_name: str

    def start_node(
        self,
        config_path: str,
        node_cls: type[Any],
        node_name: str,
    ) -> Any:
        """Creates Sim, adds ``node_cls`` under ``node_name``, and binds hw."""
        self.node_name = node_name
        self.sim = Sim(config_path)
        node_obj = self.sim.add(node_cls, node_name)
        self.hw = SimHardware(self.sim)
        return node_obj

    def enable_teleop(
        self,
        *,
        enabled: bool = True,
        settle_s: float = DEFAULT_DS_SETTLE_S,
    ) -> None:
        """Enables hardware and forwards an enabled teleop DS packet."""
        self.hw.enable(enabled)
        self.hw.set_driver_station(enabled=True, teleop=True)
        self.sim.step(settle_s)

    def hold_lane(
        self,
        duration_s: float,
        period_s: float,
        publish_once: Callable[[], None],
    ) -> None:
        """Republishes a target lane every ``period_s`` for ``duration_s``."""
        for _ in range(round(duration_s / period_s)):
            publish_once()
            self.sim.step(period_s)

    def assert_motors_neutral(self, motors: Sequence[str]) -> None:
        """Asserts every named motor is neutral in request and applied."""
        verify_motors_neutral(self, self.hw, self.node_name, motors)
