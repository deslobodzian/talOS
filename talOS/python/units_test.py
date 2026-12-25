"""talos.units: conversions, and refusing to mix kinds. REQ-DEV-58"""

import math
import unittest

from talos.units import (Angle, AngularVelocity, amp, base_value, deg, ft,
                         inch, meter, rad, rot, rpm, volt)


class UnitsTest(unittest.TestCase):
    def test_converts_to_what_the_motor_takes(self):
        self.assertAlmostEqual(base_value(45 * deg, Angle), 0.125)
        self.assertAlmostEqual(base_value(math.pi * rad, Angle), 0.5)
        self.assertAlmostEqual(base_value(3000 * rpm, AngularVelocity), 50.0)
        self.assertAlmostEqual((2 * ft).to(inch), 24.0)
        self.assertAlmostEqual((10 * inch).to(meter), 0.254)

    def test_plain_numbers_pass_through(self):
        self.assertEqual(base_value(0.25, Angle), 0.25)

    def test_mixed_kinds_are_refused(self):
        with self.assertRaisesRegex(TypeError, "expected an Angle, got a Volt"):
            base_value(3 * volt, Angle)
        for mix in (lambda: 1 * deg + 1 * meter, lambda: 1 * deg < 1 * rpm,
                    lambda: (1 * deg).to(amp), lambda: 1 * deg + 0.5,
                    lambda: (1 * deg) * (1 * deg)):
            with self.assertRaises(TypeError):
                mix()
        self.assertNotEqual(1 * rot, 1 * meter)

    def test_arithmetic(self):
        self.assertEqual(0.5 * rot - 0.25 * rot, 0.25 * rot)
        self.assertEqual(abs(-(1 * rot)) / 2, 0.5 * rot)
        self.assertLess(1 * deg, 1 * rad)
        with self.assertRaises(AttributeError):
            deg._base = 1.0  # A shared unit must not change under its users.


if __name__ == "__main__":
    unittest.main()
