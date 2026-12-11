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
import socket
import sys
import tempfile
import unittest

from python.runfiles import runfiles

from tools import sync_manifest
from tools.test_support import FakeBinDir, run_cli, write_tree

CONFIG = "bot/robot.toml"
ROBOT = """\
[robot]
name = "bot"

[subsystems.arm]
node = "//bot:node"

[subsystems.arm.motors.arm_motor]
can_id = 1
"""

DEFAULT_SIM_TIMEOUT_S = 60
LAUNCHER_SLEEP_S = 30
_LAUNCHER_ARG_PARSER = (
    'out_dir=""\n'
    'session_id=""\n'
    'while [ $# -gt 0 ]; do\n'
    '  case "$1" in\n'
    '    --output-dir) out_dir="$2"; shift ;;\n'
    '    --session-id) session_id="$2"; shift ;;\n'
    '  esac\n'
    '  shift\n'
    'done\n'
    'mkdir -p "$out_dir/$session_id"\n'
    'printf "{}\\n" > "$out_dir/$session_id/graph.json"\n'
)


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
            write_tree(tmpl, {"bot/BUILD": "", CONFIG: ROBOT})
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
        write_tree(self.root, {
            "bot/BUILD": "",
            CONFIG: ROBOT,
            self._manifest_rel: self._manifest_text,
            "bazel-bin/talOS/configuration/resolve":
                '#!/bin/sh\necho "resolver stub: stop here" >&2\nexit 1\n',
        }, executable=["bazel-bin/talOS/configuration/resolve"])
        shutil.copy(self._sim_src, self.sim)
        os.makedirs(os.path.join(self.root, "sub"))

        self.log = os.path.join(self.tmp, "checked")
        check = ("import sys; from tools import sync_manifest; "
                 "sys.exit(sync_manifest.main(sys.argv[1:]))")
        self.fake_bin = FakeBinDir()
        self.addCleanup(self.fake_bin.close)
        self.fake_bin.add(
            "bazel",
            '[ "$1" = run ] || { echo "bazel stub: $*" >&2; exit 97; }\n'
            'while [ "$1" != -- ]; do shift; done; shift\n'
            f'printf "%s\\n" "$*" >> {shlex.quote(self.log)}\n'
            f"BUILD_WORKSPACE_DIRECTORY={shlex.quote(self.root)} "
            f"PYTHONPATH={shlex.quote(os.pathsep.join(sys.path[1:]))} "
            f'exec {shlex.quote(sys.executable)} -c {shlex.quote(check)} "$@"\n',
        )
        base_env = dict(os.environ, **self._runfiles.EnvVars())
        base_env.pop("BUILD_WORKSPACE_DIRECTORY", None)
        self.env = self.fake_bin.env(base_env)

    @property
    def launcher_path(self):
        return os.path.join(self.root, "bazel-bin", "talOS", "launcher",
                            "launcher")

    def write_launcher(self, body):
        script = body if body.startswith("#!") else "#!/bin/sh\n" + body
        put(self.launcher_path, script, 0o755)
        return self.launcher_path

    def write_graph_launcher(self, *, pid_file=None, argv_file=None,
                             argv_lines=False, after_graph="",
                             term_body=None, sleep_s=None):
        """Writes a stub launcher that parses --output-dir/--session-id and
        emits graph.json, then runs `after_graph` or sleeps with a TERM trap."""
        parts = ["#!/bin/sh\n"]
        if argv_file is not None:
            fmt = '"$@"' if argv_lines else '"$*"'
            parts.append(f'printf "%s\\n" {fmt} > {shlex.quote(argv_file)}\n')
        parts.append(_LAUNCHER_ARG_PARSER)
        if pid_file is not None:
            parts.append(f"echo $$ > {shlex.quote(pid_file)}\n")
        if after_graph:
            parts.append(after_graph)
        if term_body is not None or sleep_s is not None:
            secs = LAUNCHER_SLEEP_S if sleep_s is None else sleep_s
            trap_cmd = ('[ -n "$sp" ] && kill "$sp" 2>/dev/null; '
                        + (term_body if term_body is not None else "exit 0"))
            parts.append(
                'sp=""\n'
                f"trap {shlex.quote(trap_cmd)} TERM\n"
                f"sleep {secs} &\n"
                'sp=$!\n'
                'wait "$sp"\n'
            )
        return self.write_launcher("".join(parts))

    def write_gradlew(self, body):
        script = body if body.startswith("#!") else "#!/bin/sh\n" + body
        path = os.path.join(self.root, "controller_processor", "rio", "gradlew")
        put(path, script, 0o755)
        return path

    def sim_env(self, log_name=None, **extra):
        env = dict(self.env, PWD=self.root, **extra)
        if log_name is not None:
            env["TALOS_SIM_LOG_DIR"] = os.path.join(self.tmp, log_name)
        return env

    def listening_port(self):
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        sock.bind(("127.0.0.1", 0))
        sock.listen(4)
        self.addCleanup(sock.close)
        return sock.getsockname()[1]

    def unused_port(self):
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
            sock.bind(("127.0.0.1", 0))
            return sock.getsockname()[1]

    def run_sim(self, config, cwd):
        """sim.sh --config `config` from `cwd`: (exit status, output, the
        configs the manifest check was run on)."""
        if os.path.exists(self.log):
            os.remove(self.log)
        proc = run_cli(
            ["bash", self.sim, "--config", config, "--sim-gateway",
             "--no-studio"],
            cwd=cwd, env=dict(self.env, PWD=cwd),
            timeout=DEFAULT_SIM_TIMEOUT_S)
        checked = []
        if os.path.exists(self.log):
            with open(self.log, encoding="utf-8") as f:
                checked = f.read().split()
        return proc.returncode, proc.stdout + proc.stderr, checked

    def _setup_fast_stubs(self, effective=None, bazel_body=None):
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
        self.fake_bin.add(
            "bazel",
            bazel_body if bazel_body is not None else (
                '[ "$1" = run ] || [ "$1" = build ] && exit 0\n'
                'echo "bazel stub: $*" >&2; exit 97\n'
            ),
        )
        return str(self.fake_bin.path)
