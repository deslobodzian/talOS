"""config_directory_check.sh on the generated directories config_source_test's
fixtures put in a sim's data (REQ-DEV-33)."""

import os
import subprocess
import tempfile
import unittest

from python.runfiles import runfiles

_RUNFILES = runfiles.Create()


def _path(env):
    return _RUNFILES.Rlocation(os.environ[env])


def _check(directory):
    """Runs the check on `directory`; returns (exit code, stderr, stamped)."""
    with tempfile.TemporaryDirectory() as tmp:
        stamp = os.path.join(tmp, "stamp")
        result = subprocess.run(
            ["/bin/sh", _path("CHECK"), stamp, "talos_sim //pkg:sim", directory],
            capture_output=True, text=True, check=False)
        return result.returncode, result.stderr, os.path.exists(stamp)


class ConfigDirectoryCheckTest(unittest.TestCase):

    # REQ-DEV-33
    def test_a_directory_holding_a_toml_fails_naming_it(self):
        code, stderr, stamped = _check(_path("TREE_WITH_CONFIG"))
        self.assertEqual(code, 1, stderr)
        self.assertFalse(stamped)
        self.assertIn("talos_sim //pkg:sim", stderr)
        self.assertIn("subsystems/arm.toml", stderr)
        self.assertIn("check_commissioning", stderr)

    # REQ-DEV-33
    def test_a_directory_of_pages_passes(self):
        code, stderr, stamped = _check(_path("TREE_OF_PAGES"))
        self.assertEqual(code, 0, stderr)
        self.assertTrue(stamped)
        # Bazel ran the same check on a sim's real data to build this.
        self.assertTrue(os.path.exists(_path("PAGES_STAMP")))


if __name__ == "__main__":
    unittest.main()
