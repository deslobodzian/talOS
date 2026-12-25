"""Tests of convert_path_to_field_centre.py."""

import json
import math
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

from tools import convert_path_to_field_centre as converter

_LENGTH_M = 16.0
_WIDTH_M = 8.0
_TOLERANCE = 1e-6

_VERSION_1 = """{
  "version": 1,
  "name": "keep my spacing",
  "waypoints": [
    {"x_m": 3.4, "y_m": 5.3, "yaw_rad": 2.705, "tangent_rad": 0},
    {"x_m": 8, "y_m": 4.0, "heading_rad": -1.5}
  ],
  "gates": [
    {"entry_x_m": 2.0, "entry_y_m": 1.0, "exit_x_m": 9.0, "exit_y_m": 7.5,
     "allowed_headings_rad": [0.0, 1.5]}
  ],
  "obstacles": [{"x_m": 0.0, "y_m": 0.0, "radius_m": 0.4}]
}
"""


class ConvertTest(unittest.TestCase):
    # REQ-CONTRACT-18
    def test_turns_every_pose_about_the_field_and_keeps_the_rest(self):
        text = converter.convert(_VERSION_1, _LENGTH_M, _WIDTH_M)
        path = json.loads(text)
        self.assertEqual(path["version"], 2)
        self.assertEqual(path["name"], "keep my spacing")
        first, second = path["waypoints"]
        self.assertAlmostEqual(first["x_m"], 4.6, delta=_TOLERANCE)
        self.assertAlmostEqual(first["y_m"], -1.3, delta=_TOLERANCE)
        self.assertAlmostEqual(
            first["yaw_rad"], 2.705 - math.pi, delta=_TOLERANCE
        )
        self.assertAlmostEqual(
            abs(first["tangent_rad"]), math.pi, delta=_TOLERANCE
        )
        self.assertEqual((second["x_m"], second["y_m"]), (0, 0))
        self.assertAlmostEqual(
            second["heading_rad"], math.pi - 1.5, delta=_TOLERANCE
        )
        gate = path["gates"][0]
        self.assertEqual(
            [
                gate[key]
                for key in ("entry_x_m", "entry_y_m", "exit_x_m", "exit_y_m")
            ],
            [6, 3, -1, -3.5],
        )
        self.assertAlmostEqual(
            gate["allowed_headings_rad"][1], 1.5 - math.pi, delta=_TOLERANCE
        )
        self.assertEqual(
            path["obstacles"], [{"x_m": 8, "y_m": 4, "radius_m": 0.4}]
        )
        self.assertEqual(len(text.splitlines()), len(_VERSION_1.splitlines()))

    # REQ-CONTRACT-18
    def test_a_second_run_changes_no_file(self):
        with tempfile.TemporaryDirectory() as directory:
            old = Path(directory) / "old.path.json"
            done = Path(directory) / "done.path.json"
            old.write_text(_VERSION_1, encoding="utf-8")
            converted = converter.convert(_VERSION_1, _LENGTH_M, _WIDTH_M)
            done.write_text(converted, encoding="utf-8")
            command = [
                sys.executable,
                converter.__file__,
                f"--length-m={_LENGTH_M}",
                f"--width-m={_WIDTH_M}",
            ]
            # One bad file leaves the good one before it untouched too.
            both = subprocess.run(
                [*command, str(old), str(done)],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(both.returncode, 1)
            self.assertIn("got version 2", both.stderr)
            self.assertEqual(old.read_text(encoding="utf-8"), _VERSION_1)
            self.assertEqual(done.read_text(encoding="utf-8"), converted)

            subprocess.run(
                [*command, str(old)], capture_output=True, check=True
            )
            self.assertEqual(old.read_text(encoding="utf-8"), converted)


if __name__ == "__main__":
    unittest.main()
