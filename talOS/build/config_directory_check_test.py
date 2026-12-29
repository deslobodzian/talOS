"""config_directory_check.sh on the generated directories config_source_test's
fixtures put in a sim's runfiles (REQ-DEV-33)."""

import os
import subprocess
import sys
import tempfile
import unittest

from python.runfiles import runfiles

_RUNFILES = runfiles.Create()


def _path(env):
    return _RUNFILES.Rlocation(os.environ[env])


def _check(*pairs):
    """Runs the check on (directory, carriers) `pairs`; returns (exit code, stderr, stamped)."""
    with tempfile.TemporaryDirectory() as tmp:
        stamp = os.path.join(tmp, "stamp")
        result = subprocess.run(
            [sys.executable, _path("CHECK"), stamp, "talos_sim //pkg:sim"] +
            [arg for pair in pairs for arg in pair],
            capture_output=True, text=True, check=False)
        return result.returncode, result.stderr, os.path.exists(stamp)


class ConfigDirectoryCheckTest(unittest.TestCase):

    # REQ-DEV-33
    def test_a_directory_holding_a_toml_fails_naming_it_and_its_node(self):
        code, stderr, stamped = _check(
            (_path("TREE_OF_PAGES"), "//pkg:pages"),
            (_path("TREE_WITH_CONFIG"), "//pkg:arm_node"))
        self.assertEqual(code, 1, stderr)
        self.assertFalse(stamped)
        self.assertIn("talos_sim //pkg:sim", stderr)
        self.assertIn("subsystems/arm.toml, brought by //pkg:arm_node", stderr)
        self.assertNotIn("//pkg:pages", stderr)
        self.assertIn("check_commissioning", stderr)

    # REQ-DEV-33
    def test_a_directory_of_pages_passes(self):
        code, stderr, stamped = _check((_path("TREE_OF_PAGES"), "//pkg:pages"))
        self.assertEqual(code, 0, stderr)
        self.assertTrue(stamped)
        # Bazel ran the same check on a sim's real data to build this.
        self.assertTrue(os.path.exists(_path("PAGES_STAMP")))


if __name__ == "__main__":
    unittest.main()
