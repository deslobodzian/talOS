"""This repository builds talOS the way talOS builds itself.

A robot repository that depends on talOS through @talos builds and tests
it. Three things that decide how talOS's code compiles and runs
belong to the workspace, not to the @talos module, so a dependent repository
names them itself; each must agree with the talOS that MODULE.bazel's
override makes @talos:

- `.bazelrc` imports that talOS's `talos.bazelrc` (C++23 for target and
  exec configuration, the Python runfiles flags,
  the sanitizer, release and lane configs): `import <talOS>/talos.bazelrc`,
  the same checkout `local_path_override`'s `path` names. Where @talos is
  Bazel's fetched copy (`git_override`), there is no checkout to import from,
  and the imported file must hold the same text as that talOS's;
- `.bazelversion` is talOS's: another Bazel can resolve the module graph
  differently;
- the default Python toolchain (`python.toolchain(is_default = True)`) is
  talOS's version: the root module picks the interpreter, and talOS's pip
  wheels are built for its own.

The truth is the talOS @talos is built from, found through its MODULE.bazel
in this test's runfiles; reading it does not run Bazel. Bazel does not see
that checkout's `talos.bazelrc` and `.bazelversion` as inputs, so the target
is tagged `external` (never cached). Every `--workspace_status_command` the
`.bazelrc` names must also exist, so `--config=release` can stamp a bundle.
"""

import os
import unittest

from tools import robot_pin_lib as pin


class TalosPinTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        # This repository's files, through the runfiles links to its
        # checkout; %workspace% is the directory they are in.
        cls.bazelrc = os.path.realpath(pin.rlocation("_main/.bazelrc"))
        cls.workspace = os.path.dirname(cls.bazelrc)
        # The talOS @talos is built from: a checkout (local_path_override),
        # or Bazel's copy under the output base's external/ (git_override).
        cls.talos_module = os.path.realpath(pin.rlocation("talos/MODULE.bazel"))
        cls.talos = os.path.dirname(cls.talos_module)

    def test_bazelrc_imports_the_talos_bazelrc_of_the_pinned_talos(self):
        err = pin.check_bazelrc_imports_talos(
            self.bazelrc, self.workspace, self.talos
        )
        self.assertIsNone(err, err)

    def test_bazel_version_is_talos_own(self):
        err = pin.check_bazel_version_matches(
            pin.rlocation("_main/.bazelversion"), self.talos
        )
        self.assertIsNone(err, err)

    def test_default_python_is_talos_own(self):
        err = pin.check_default_python_matches(
            pin.rlocation("_main/MODULE.bazel"), self.talos_module
        )
        self.assertIsNone(err, err)

    def test_workspace_status_command_exists(self):
        err = pin.check_workspace_status_commands(self.bazelrc, self.workspace)
        self.assertIsNone(err, err)


if __name__ == "__main__":
    unittest.main()
