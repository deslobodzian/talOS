"""Tests for talos.params (REQ-DEV-03, REQ-CONTRACT-18)."""

import math
import unittest

import talos
from talos.testing import Sim

CONFIG = """
[robot]
period_us = 10000
command_timeout_us = 250000

[subsystems.shoulder]
finite_ok = -3.25
zero_val = 0.0
neg_val = -1.5
pos_val = 4.5
in_range_val = 0.75
out_of_range_val = 1.5
pos_int = 7
zero_int = 0
neg_int = -2
slot_zero = 0
slot_two = 2
slot_neg = -1
slot_high = 3
label = "arm"
empty_label = ""
dwell_us = 25000
neg_us = -10

[subsystems.shoulder.nested]
k_p = 12.5
pid_slot = 1

[subsystems.shoulder.nested.deep]
scale = -2.0
"""


class ParamsTest(unittest.TestCase):

    def test_free_functions_validate_values_and_fallbacks(self):
        tc = self
        ran = False

        class Shoulder:
            def __init__(self, node):
                nonlocal ran
                ran = True
                tc.assertEqual(talos.read_finite(node, "finite_ok"), -3.25)
                tc.assertEqual(talos.read_finite(node, "missing_finite", 1.25), 1.25)
                with _ExpectValueError(node.name, "missing_nan", "must be finite"):
                    talos.read_finite(node, "missing_nan", math.nan)
                with _ExpectValueError(node.name, "missing_bool", "must be a number"):
                    talos.read_finite(node, "missing_bool", True)

                tc.assertEqual(talos.read_positive(node, "pos_val"), 4.5)
                tc.assertEqual(talos.read_positive(node, "missing_pos", 2.0), 2.0)
                with _ExpectValueError(node.name, "zero_val", "must be > 0"):
                    talos.read_positive(node, "zero_val")
                with _ExpectValueError(node.name, "missing_bad_pos", "must be > 0"):
                    talos.read_positive(node, "missing_bad_pos", 0.0)

                tc.assertEqual(talos.read_non_negative(node, "zero_val"), 0.0)
                tc.assertEqual(talos.read_non_negative(node, "missing_nonneg", 0.0), 0.0)
                with _ExpectValueError(node.name, "neg_val", "must be >= 0"):
                    talos.read_non_negative(node, "neg_val", 0.0)

                tc.assertEqual(talos.read_non_zero(node, "neg_val"), -1.5)
                tc.assertEqual(talos.read_non_zero(node, "missing_nonzero", -0.5), -0.5)
                with _ExpectValueError(node.name, "zero_val", "must be nonzero"):
                    talos.read_non_zero(node, "zero_val", 1.0)

                tc.assertEqual(talos.read_in_range(node, "in_range_val", 0.0, 1.0), 0.75)
                tc.assertEqual(
                    talos.read_in_range(node, "missing_range", 0.0, 1.0, 0.5),
                    0.5,
                )
                with _ExpectValueError(
                    node.name, "out_of_range_val", "must be within"
                ):
                    talos.read_in_range(
                        node, "out_of_range_val", 0.0, 1.0, 0.5
                    )

                tc.assertEqual(talos.read_optional_finite(node, "finite_ok"), -3.25)
                tc.assertIsNone(talos.read_optional_finite(node, "missing_opt"))
                tc.assertEqual(talos.read_optional_positive(node, "pos_val"), 4.5)
                tc.assertIsNone(talos.read_optional_positive(node, "missing_opt_pos"))
                with _ExpectValueError(node.name, "zero_val", "must be > 0"):
                    talos.read_optional_positive(node, "zero_val")

                tc.assertEqual(talos.read_positive_int(node, "pos_int"), 7)
                tc.assertEqual(talos.read_positive_int(node, "missing_pos_int", 3), 3)
                with _ExpectValueError(node.name, "zero_int", "must be > 0"):
                    talos.read_positive_int(node, "zero_int", 1)

                tc.assertEqual(talos.read_non_negative_int(node, "zero_int"), 0)
                with _ExpectValueError(node.name, "neg_int", "must be >= 0"):
                    talos.read_non_negative_int(node, "neg_int", 0)

                tc.assertEqual(talos.read_bounded_int(node, "pos_int", 1, 10), 7)
                with _ExpectValueError(
                    node.name, "pos_int", "must be within [1, 5]"
                ):
                    talos.read_bounded_int(node, "pos_int", 1, 5, 2)

                tc.assertEqual(talos.read_slot(node, "slot_zero"), 0)
                tc.assertEqual(talos.read_slot(node, "slot_two", 0), 2)
                tc.assertEqual(talos.read_slot(node, "missing_slot", 1), 1)
                with _ExpectValueError(
                    node.name, "slot_neg", "must be 0, 1, or 2"
                ):
                    talos.read_slot(node, "slot_neg", 0)
                with _ExpectValueError(
                    node.name, "slot_high", "must be 0, 1, or 2"
                ):
                    talos.read_slot(node, "slot_high", 0)

                tc.assertEqual(talos.read_non_empty_string(node, "label"), "arm")
                tc.assertEqual(
                    talos.read_non_empty_string(
                        node, "missing_label", "fallback"
                    ),
                    "fallback",
                )
                with _ExpectValueError(
                    node.name, "empty_label", "must not be empty"
                ):
                    talos.read_non_empty_string(node, "empty_label", "fallback")

                tc.assertTrue(math.isclose(
                    talos.read_micros_s(node, "dwell_us"), 0.025
                ))
                tc.assertTrue(math.isclose(
                    talos.read_micros_s(node, "missing_us", 5000), 0.005
                ))
                with _ExpectValueError(node.name, "neg_us", "must be >= 0"):
                    talos.read_micros_s(node, "neg_us", 0)

        sim = Sim.from_toml(CONFIG)
        sim.add(Shoulder, "shoulder")
        self.assertTrue(ran)

    def test_scoped_params_and_sections(self):
        tc = self
        ran = False

        class Shoulder:
            def __init__(self, node):
                nonlocal ran
                ran = True
                root = talos.Params(node)
                tc.assertEqual(root.finite("finite_ok"), -3.25)
                tc.assertEqual(root.slot("slot_two"), 2)

                nested = talos.Params(node, "nested.")
                tc.assertEqual(nested.key("k_p"), "nested.k_p")
                tc.assertEqual(nested.positive("k_p", 1.0), 12.5)
                tc.assertEqual(nested.slot("pid_slot", 0), 1)

                deep = root.section("nested").section("deep")
                tc.assertEqual(deep.key("scale"), "nested.deep.scale")
                tc.assertEqual(deep.non_zero("scale", 1.0), -2.0)
                with _ExpectValueError(
                    "shoulder", "nested.deep.scale", "is bad"
                ):
                    deep.fail("scale", "is bad")

        sim = Sim.from_toml(CONFIG)
        sim.add(Shoulder, "shoulder")
        self.assertTrue(ran)


class _ExpectValueError:
    def __init__(self, node_name: str, key: str, problem: str):
        self._parts = (node_name, key, problem, f"[subsystems.{node_name}]")

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, _tb):
        if exc_type is None:
            raise AssertionError("expected ValueError")
        if not issubclass(exc_type, ValueError):
            return False
        msg = str(exc)
        for part in self._parts:
            if part not in msg:
                raise AssertionError(f"{part!r} not in {msg!r}")
        return True


if __name__ == "__main__":
    unittest.main()
