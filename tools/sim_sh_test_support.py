"""The scratch workspace //tools:sim_sh_test and :sim_sh_stop_test run
sim.sh in.

sim.sh runs from a copy at the root of a scratch workspace, with a `bazel`
on PATH that runs the real manifest check (//tools:sync_manifest --check)
and a resolver stub that stops sim.sh right after it (or stubs a failing
build into a test-local TALOS_SIM_LOG_DIR), so no simulation starts and
nothing is written outside the workspace.
"""

import json
import os
import shlex
import shutil
import subprocess
import sys
import tempfile
import unittest

from python.runfiles import runfiles

from tools import sync_manifest

CONFIG = "bot/robot.toml"
ROBOT = """\
[robot]
name = "bot"

[subsystems.arm]
node = "//bot:node"

[subsystems.arm.motors.arm_motor]
can_id = 1
"""


def put(path, text, mode=None):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        f.write(text)
    if mode is not None:
        os.chmod(path, mode)


class SimShTestCase(unittest.TestCase):
    """A scratch workspace holding a copy of sim.sh, per test."""

    @classmethod
    def setUpClass(cls):
        cls._runfiles = runfiles.Create()
        cls._sim_src = cls._runfiles.Rlocation("_main/sim.sh")
        cls._manifest_rel = sync_manifest.manifest_path(CONFIG)
        # Generate the current manifest once per shard rather than spawning
        # the C++ resolver in every test's setUp().
        with tempfile.TemporaryDirectory() as tmpl:
            put(os.path.join(tmpl, "bot", "BUILD"), "")
            put(os.path.join(tmpl, CONFIG), ROBOT)
            sync_manifest.write(tmpl, CONFIG)
            with open(os.path.join(tmpl, cls._manifest_rel),
                      encoding="utf-8") as f:
                cls._manifest_text = f.read()

    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.tmp = os.path.realpath(tmp.name)
        self.root = os.path.join(self.tmp, "ws")
        self.sim = os.path.join(self.root, "sim.sh")
        os.makedirs(self.root)
        shutil.copy(self._sim_src, self.sim)
        put(os.path.join(self.root, "bot", "BUILD"), "")
        put(os.path.join(self.root, CONFIG), ROBOT)
        put(os.path.join(self.root, self._manifest_rel), self._manifest_text)
        os.makedirs(os.path.join(self.root, "sub"))

        self.log = os.path.join(self.tmp, "checked")
        check = ("import sys; from tools import sync_manifest; "
                 "sys.exit(sync_manifest.main(sys.argv[1:]))")
        bin_dir = os.path.join(self.tmp, "bin")
        put(os.path.join(bin_dir, "bazel"),
            "#!/bin/sh\n"
            '[ "$1" = run ] || { echo "bazel stub: $*" >&2; exit 97; }\n'
            'while [ "$1" != -- ]; do shift; done; shift\n'
            f'printf "%s\\n" "$*" >> {shlex.quote(self.log)}\n'
            f"BUILD_WORKSPACE_DIRECTORY={shlex.quote(self.root)} "
            f"PYTHONPATH={shlex.quote(os.pathsep.join(sys.path[1:]))} "
            f'exec {shlex.quote(sys.executable)} -c {shlex.quote(check)} "$@"\n',
            0o755)
        put(os.path.join(self.root, "bazel-bin", "talOS", "configuration",
                         "resolve"),
            '#!/bin/sh\necho "resolver stub: stop here" >&2\nexit 1\n',
            0o755)
        self.env = dict(os.environ, **self._runfiles.EnvVars())
        self.env["PATH"] = bin_dir + os.pathsep + os.environ.get("PATH", "")
        self.env.pop("BUILD_WORKSPACE_DIRECTORY", None)

    def run_sim(self, config, cwd):
        """sim.sh --config `config` from `cwd`: (exit status, output, the
        configs the manifest check was run on)."""
        if os.path.exists(self.log):
            os.remove(self.log)
        proc = subprocess.run(
            ["bash", self.sim, "--config", config, "--sim-gateway",
             "--no-studio"],
            cwd=cwd, env=dict(self.env, PWD=cwd), capture_output=True,
            text=True, timeout=60)
        checked = []
        if os.path.exists(self.log):
            with open(self.log, encoding="utf-8") as f:
                checked = f.read().split()
        return proc.returncode, proc.stdout + proc.stderr, checked

    def _setup_fast_stubs(self, effective=None):
        resolved = json.dumps({
            "nodes": ["//bot:node"],
            "effective": effective or {
                "robot": {"sim_gateway": "//talOS/simulation:sim_gateway"},
                "studio": {},
            },
        })
        put(os.path.join(self.root, "bazel-bin", "talOS", "configuration",
                         "resolve"),
            f"#!/bin/sh\nprintf '%s\\n' {shlex.quote(resolved)}\n",
            0o755)
        bin_dir = os.path.join(self.tmp, "bin")
        put(os.path.join(bin_dir, "bazel"),
            '#!/bin/sh\n[ "$1" = run ] || [ "$1" = build ] && exit 0\n'
            'echo "bazel stub: $*" >&2; exit 97\n',
            0o755)
        return bin_dir
