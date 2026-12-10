"""Tests for Python DriverStation FMS getters and .pyi type-stub parity."""

import ast
import enum
import inspect
import os
from pathlib import Path
import unittest

from python.runfiles import runfiles

import talos
import talos.devices
import talos.mechanisms
import talos.testing
from talos.testing import Sim, SimHardware

ROBOT_TOML = """
[robot]
period_us = 10000
command_timeout_us = 100000

[subsystems.mechanism.motors.unused]
can_id = 1

[subsystems.observer]
"""


class Observer:
    def __init__(self, node):
        self.ds = talos.DriverStation(node)


class DriverStationFmsTest(unittest.TestCase):
    # REQ-CONTRACT-13: Python DriverStation exposes FMS match metadata over
    # the C ABI, and SimHardware injects it cleanly.
    def test_fms_getters_round_trip_and_validate(self):
        sim = Sim.from_toml(ROBOT_TOML)
        obs = sim.add(Observer, "observer")
        hw = SimHardware(sim)
        sim.step(0.02)

        # Safe defaults before any DS packet arrives.
        ds = obs.ds
        self.assertEqual(ds.game_specific_message, "")
        self.assertEqual(ds.match_number, 0)
        self.assertEqual(ds.match_type, talos.MatchType.NONE)
        self.assertIsInstance(ds.match_type, int)
        self.assertEqual(ds.replay_number, 0)
        self.assertEqual(ds.event_name, "")
        self.assertEqual(ds.match_time_s, 0.0)

        # Inject full FMS metadata via SimHardware.
        hw.set_driver_station(
            enabled=True,
            autonomous=True,
            fms_attached=True,
            alliance=talos.Alliance.BLUE,
            station=1,
            match_time_s=14.75,
            match_type=talos.MatchType.QUALIFICATION,
            match_number=42,
            replay_number=2,
            game_specific_message="LRL",
            event_name="2026week1",
        )
        sim.step(0.02)

        self.assertTrue(ds.fms_attached)
        self.assertEqual(ds.game_specific_message, "LRL")
        self.assertEqual(ds.match_number, 42)
        self.assertEqual(ds.match_type, talos.MatchType.QUALIFICATION)
        self.assertEqual(int(ds.match_type), 2)
        self.assertEqual(ds.replay_number, 2)
        self.assertEqual(ds.event_name, "2026week1")
        self.assertAlmostEqual(ds.match_time_s, 14.75, places=5)
        self.assertAlmostEqual(ds.match_time, 14.75, places=5)

        # Oversized strings truncate cleanly to max wire length (31 bytes).
        hw.set_driver_station(
            enabled=True,
            teleop=True,
            match_type=talos.MatchType.ELIMINATION,
            game_specific_message="G" * 50,
            event_name="E" * 50,
        )
        sim.step(0.02)
        self.assertEqual(ds.match_type, talos.MatchType.ELIMINATION)
        self.assertEqual(ds.game_specific_message, "G" * 31)
        self.assertEqual(ds.event_name, "E" * 31)

        # Out-of-range match metadata fails closed via TalosError.
        with self.assertRaises(talos.TalosError):
            hw.set_driver_station(match_type=99)
        with self.assertRaises(talos.TalosError):
            hw.set_driver_station(match_number=70000)
        with self.assertRaises(talos.TalosError):
            hw.set_driver_station(replay_number=300)


def _stub_exports(tree):
    """Returns (top_level_symbols, class_members, function_params) from a .pyi
    AST."""
    symbols = set()
    classes = {}
    func_params = {}
    overloaded_funcs = set()

    def is_overload(node):
        return any(
            (isinstance(d, ast.Name) and d.id == "overload")
            or (isinstance(d, ast.Attribute) and d.attr == "overload")
            for d in node.decorator_list
        )

    def param_names(args):
        names = [a.arg for a in args.posonlyargs + args.args + args.kwonlyargs]
        if args.vararg is not None:
            names.append("*" + args.vararg.arg)
        if args.kwarg is not None:
            names.append("**" + args.kwarg.arg)
        return names

    for stmt in tree.body:
        if isinstance(stmt, ast.ImportFrom):
            for alias in stmt.names:
                if alias.asname is not None and not alias.asname.startswith("_"):
                    symbols.add(alias.asname)
        elif isinstance(stmt, ast.FunctionDef):
            if not stmt.name.startswith("_"):
                symbols.add(stmt.name)
                if is_overload(stmt):
                    overloaded_funcs.add(stmt.name)
                elif stmt.name not in overloaded_funcs:
                    func_params[stmt.name] = param_names(stmt.args)
        elif isinstance(stmt, ast.AnnAssign) and isinstance(stmt.target, ast.Name):
            if not stmt.target.id.startswith("_"):
                symbols.add(stmt.target.id)
        elif isinstance(stmt, ast.ClassDef):
            if stmt.name.startswith("_"):
                continue
            symbols.add(stmt.name)
            members = set()
            methods = {}
            overloaded_methods = set()
            for item in stmt.body:
                if isinstance(item, ast.FunctionDef):
                    if item.name.startswith("_") and not (
                        item.name.startswith("__") and item.name.endswith("__")
                    ):
                        continue
                    members.add(item.name)
                    if is_overload(item):
                        overloaded_methods.add(item.name)
                    elif (
                        item.name not in overloaded_methods
                        and not any(
                            isinstance(d, ast.Name) and d.id == "property"
                            for d in item.decorator_list
                        )
                    ):
                        methods[item.name] = param_names(item.args)
                elif isinstance(item, ast.AnnAssign) and isinstance(
                    item.target, ast.Name
                ):
                    if not item.target.id.startswith("_"):
                        members.add(item.target.id)
            classes[stmt.name] = (members, methods)
    return symbols, classes, func_params


def _runtime_param_names(callable_obj):
    sig = inspect.signature(callable_obj)
    names = []
    for p in sig.parameters.values():
        if p.kind == inspect.Parameter.VAR_POSITIONAL:
            names.append("*" + p.name)
        elif p.kind == inspect.Parameter.VAR_KEYWORD:
            names.append("**" + p.name)
        else:
            names.append(p.name)
    return names


class TypeStubParityTest(unittest.TestCase):
    # REQ-CONTRACT-13: every symbol, class member, and parameter list declared
    # in talos/*.pyi exists on the live runtime module (preventing stub drift).
    def test_all_stub_symbols_and_signatures_match_runtime(self):
        rf = runfiles.Create()
        cases = (
            ("TALOS_STUB_INIT", talos),
            ("TALOS_STUB_DEVICES", talos.devices),
            ("TALOS_STUB_MECHANISMS", talos.mechanisms),
            ("TALOS_STUB_TESTING", talos.testing),
        )
        for env_key, module in cases:
            with self.subTest(module=module.__name__):
                path = Path(rf.Rlocation(os.environ[env_key]))
                tree = ast.parse(path.read_text(), filename=str(path))
                symbols, classes, func_params = _stub_exports(tree)
                self.assertTrue(symbols, f"no exported symbols in {path}")
                for sym in sorted(symbols):
                    self.assertTrue(
                        hasattr(module, sym),
                        f"{path.name} stubs {sym!r}, missing on {module.__name__}",
                    )
                for fn_name, stub_params in func_params.items():
                    rt_fn = getattr(module, fn_name)
                    self.assertEqual(
                        stub_params,
                        _runtime_param_names(rt_fn),
                        f"{module.__name__}.{fn_name} parameter mismatch",
                    )
                for cls_name, (members, methods) in classes.items():
                    rt_cls = getattr(module, cls_name)
                    for member in sorted(members):
                        has_member = hasattr(rt_cls, member) or (
                            hasattr(rt_cls, "__dataclass_fields__")
                            and member in rt_cls.__dataclass_fields__
                        )
                        self.assertTrue(
                            has_member,
                            f"{path.name} stubs {cls_name}.{member}, missing at runtime",
                        )
                    if issubclass(rt_cls, enum.Enum):
                        continue
                    for m_name, stub_params in methods.items():
                        rt_member = getattr(rt_cls, m_name)
                        # Drop leading `self` or `cls` for bound classmethods.
                        rt_params = _runtime_param_names(rt_member)
                        expected_stub = stub_params
                        if (
                            isinstance(inspect.getattr_static(rt_cls, m_name),
                                       classmethod)
                            and expected_stub
                            and expected_stub[0] == "cls"
                        ):
                            expected_stub = expected_stub[1:]
                        self.assertEqual(
                            expected_stub,
                            rt_params,
                            f"{module.__name__}.{cls_name}.{m_name} parameter mismatch",
                        )

        # Two-way check: every public export in talos.__all__ must appear in
        # talos/__init__.pyi.
        init_path = Path(rf.Rlocation(os.environ["TALOS_STUB_INIT"]))
        init_symbols, _, _ = _stub_exports(ast.parse(init_path.read_text()))
        missing = sorted(set(talos.__all__) - init_symbols)
        self.assertEqual(
            missing,
            [],
            f"talos.__all__ symbols missing from __init__.pyi: {missing}",
        )


if __name__ == "__main__":
    unittest.main()
