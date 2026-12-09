"""Unit tests for Node.command_timeout, Node.field, and Node.optional_param."""

import dataclasses
import typing
import unittest

import talos
from talos.testing import Sim


ROBOT_WITH_FIELD = """
[robot]
period_us = 10000
command_timeout_us = 250000

[field]
length_m = 12.0
width_m = 6.0

[subsystems.planner]
gain = 2.5
whole = 3
zero = 0
tag = "left"
empty_str = ""
enabled = true
disabled = false
cameras = ["front", "back"]
offsets_m = [0.5, 1, -2.25]
empty_list = []
mixed = [1, "two"]
limits = { max = 4.0 }
modules = [{ x_m = 0.25 }, { x_m = -0.25 }]
"""

ROBOT_WITHOUT_FIELD = """
[robot]
period_us = 20000
command_timeout_us = 150000

[subsystems.planner]
"""


class _Empty:
    def __init__(self, node):
        self.node = node


class NodeConfigTest(unittest.TestCase):
    # REQ-CONTRACT-14, REQ-DEV-25: Node.command_timeout returns float seconds
    # matching Node.period's convention in both __init__ and update().
    def test_command_timeout_matches_config_in_init_and_update(self):
        seen = {}

        class Reader:
            def __init__(self, node):
                self._node = node
                seen["init"] = node.command_timeout

            def update(self):
                seen["update"] = self._node.command_timeout

        sim = Sim.from_toml(ROBOT_WITH_FIELD)
        sim.add(Reader, "planner")
        self.assertAlmostEqual(seen["init"], 0.25)
        self.assertAlmostEqual(sim.node("planner").command_timeout, 0.25)
        sim.step(0.01)
        self.assertAlmostEqual(seen["update"], 0.25)

        sim_other = Sim.from_toml(ROBOT_WITHOUT_FIELD)
        sim_other.add(_Empty, "planner")
        self.assertAlmostEqual(sim_other.node("planner").command_timeout, 0.15)

    # REQ-CONTRACT-14, REQ-DEV-25, REQ-DEV-51: Node.field returns a frozen
    # FieldConfig when [field] is configured and None when absent.
    def test_field_present_and_absent(self):
        self.assertIn("FieldConfig", talos.__all__)

        sim_with = Sim.from_toml(ROBOT_WITH_FIELD)
        sim_with.add(_Empty, "planner")
        floor = sim_with.node("planner").field
        self.assertIsInstance(floor, talos.FieldConfig)
        self.assertEqual(floor, talos.FieldConfig(length_m=12.0, width_m=6.0))
        self.assertAlmostEqual(floor.length_m, 12.0)
        self.assertAlmostEqual(floor.width_m, 6.0)
        with self.assertRaises(dataclasses.FrozenInstanceError):
            floor.length_m = 1.0

        sim_without = Sim.from_toml(ROBOT_WITHOUT_FIELD)
        sim_without.add(_Empty, "planner")
        self.assertIsNone(sim_without.node("planner").field)

    # REQ-CONTRACT-14, REQ-CONTRACT-18, REQ-DEV-25: Node.optional_param returns
    # present values (distinguishing falsy values from absence), None when
    # absent, and fails closed on type mismatch or invalid param_type.
    def test_optional_param_present_absent_and_type_mismatch(self):
        sim = Sim.from_toml(ROBOT_WITH_FIELD)
        sim.add(_Empty, "planner")
        node = sim.node("planner")

        # Untyped optional_param (param_type=None).
        self.assertEqual(node.optional_param("gain"), 2.5)
        self.assertEqual(node.optional_param("whole"), 3)
        self.assertEqual(node.optional_param("zero"), 0)
        self.assertEqual(node.optional_param("tag"), "left")
        self.assertEqual(node.optional_param("empty_str"), "")
        self.assertIs(node.optional_param("enabled"), True)
        self.assertIs(node.optional_param("disabled"), False)
        self.assertEqual(node.optional_param("cameras"), ["front", "back"])
        self.assertEqual(node.optional_param("offsets_m"), [0.5, 1.0, -2.25])
        self.assertEqual(node.optional_param("empty_list"), [])
        self.assertEqual(node.optional_param("limits.max"), 4.0)
        self.assertEqual(node.optional_param("modules[1].x_m"), -0.25)
        self.assertIsNone(node.optional_param("absent"))
        self.assertIsNone(node.optional_param("modules[2].x_m"))

        # Existing node.param(key, None) remains consistent.
        self.assertEqual(node.param("gain", None), 2.5)
        self.assertIsNone(node.param("absent", None))

        # Typed optional_param across every supported type.
        self.assertIs(node.optional_param("disabled", bool), False)
        self.assertEqual(node.optional_param("zero", int), 0)
        self.assertEqual(node.optional_param("whole", float), 3.0)
        self.assertIsInstance(node.optional_param("whole", float), float)
        self.assertEqual(node.optional_param("empty_str", str), "")
        self.assertEqual(node.optional_param("cameras", list),
                         ["front", "back"])
        self.assertEqual(node.optional_param("cameras", list[str]),
                         ["front", "back"])
        self.assertEqual(node.optional_param("cameras", typing.List[str]),
                         ["front", "back"])
        self.assertEqual(node.optional_param("offsets_m", list[float]),
                         [0.5, 1.0, -2.25])
        self.assertEqual(node.optional_param("offsets_m", typing.List[float]),
                         [0.5, 1.0, -2.25])
        self.assertEqual(node.optional_param("empty_list", list[str]), [])
        self.assertEqual(node.optional_param("empty_list", list[float]), [])

        for typ in (bool, int, float, str, list, list[str], list[float]):
            with self.subTest(absent_type=typ):
                self.assertIsNone(node.optional_param("absent", typ))

        # Type mismatches fail closed with TalosError naming key and subsystem.
        mismatches = (
            ("tag", bool),
            ("gain", int),
            ("tag", float),
            ("whole", str),
            ("tag", list),
            ("cameras", list[float]),
            ("offsets_m", list[str]),
            ("mixed", None),
            ("mixed", list),
            ("limits", None),
            ("limits", list[float]),
        )
        for key, typ in mismatches:
            with self.subTest(key=key, param_type=typ):
                with self.assertRaisesRegex(
                        talos.TalosError,
                        rf"planner.*'{key}'.*\[subsystems\.planner\]"):
                    node.optional_param(key, typ)

        # Unsupported param_type values raise TypeError without hitting C++.
        for bad_type in (dict, object, list[int], list[bool], 3.5, True, [], {}):
            with self.subTest(bad_type=bad_type):
                with self.assertRaises(TypeError):
                    node.optional_param("gain", bad_type)

    # REQ-CONTRACT-14, REQ-DEV-25: removed node handles fail closed on the new
    # config accessors.
    def test_removed_node_raises_talos_error(self):
        sim = Sim.from_toml(ROBOT_WITH_FIELD)
        sim.add(_Empty, "planner")
        node = sim.node("planner")
        sim.remove("planner")
        with self.assertRaises(talos.TalosError):
            _ = node.command_timeout
        with self.assertRaises(talos.TalosError):
            _ = node.field
        with self.assertRaises(talos.TalosError):
            node.optional_param("gain", float)


if __name__ == "__main__":
    unittest.main()
