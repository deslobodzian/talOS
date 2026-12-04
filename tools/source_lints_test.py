"""Tests for tools/source_lints.sh, the one entry point of CI's lint job and
of tools/prepush.sh's source-lints step.

The pre-push checks and CI fail naming each failed step. The script runs here,
with the real lints it names, against a throwaway git repository built to pass
every lint; each case then commits a change that breaks exactly one lint, and
the script must exit 1 naming that lint while every other lint still runs and
passes. A script that always exits 0, drops a lint or swallows one's status
fails a case.

The steps, in order, are held here rather than read from the script: a step
added to or dropped from the script without this list fails.
"""

import os
import re
import shutil
import subprocess
import sys
import tempfile
import unittest

from python.runfiles import runfiles
from tools import sharded_test_loader

STEPS = ("test-time", "testing-rules", "links", "todo-citations", "trace",
         "node-matrix", "deps", "layers-src", "wire-byte-order",
         "commissioning")

# The script and the lints it runs, with the modules they import.
TOOLS = ("source_lints.sh", "bazel_query.py", "check_commissioning.py",
         "check_deps_listed.py", "check_layers.py", "check_links.py",
         "check_node_matrix.py", "check_testing_rules.py",
         "check_todo_citations.py", "check_wire_byte_order.py",
         "lint_test_time.py", "trace.py")

# A repository every lint passes: a bench robot (so the robot roots the
# node matrix and the layer scan walk exist), the CLI beside its swerve
# module that check_layers' exemptions name, and the docs the trace and
# dependency lints read.
CLEAN = {
    "tools/lint_test_time_allowlist.txt": "",
    "tools/check_node_matrix_baseline.txt": "",
    "tools/wire_codecs.txt": "",
    # One pid-derived shared name, baselined: the testing-rules step's
    # --base case raises it.
    "tools/pid_name_baseline.txt": "tools/pid_name_test.py 1\n",
    "tools/pid_name_test.py": 'import os\na = f"/tmp/a_{os.getpid()}"\n',
    "tools/scaffold_testdata/README.md": "# Scaffold\n",
    "examples/README.md": "# Examples\n",
    "bench/main_processor/configuration/robot.toml":
        "[robot]\ncommissioned = false\n",
    "bench/main_processor/swerve_module/send_target.cc":
        '#include "talOS/hardware/packet.h"\n'
        '#include "talOS/ipc/publisher.h"\n'
        '#include "talOS/ipc/subscriber.h"\n',
    "MODULE.bazel": 'module(name = "fixture")\n',
    "TODO.md": "# Backlog\n\n- [ ] **TOOLS" + "-1 — A gap.**\n",
    "README.md": "# Fixture\n\n[methodology](docs/METHODOLOGY.md)\n",
    "docs/METHODOLOGY.md":
        "# Methodology\n\n## 13. Dependencies\n\n"
        "| Bazel module | Why |\n|---|---|\n",
    "docs/REQUIREMENTS.md":
        "# Requirements\n\n## Package scope\n\n"
        "| Package | Rows |\n|---|---|\n| `bench`, `tools` | none |\n",
}

# For each step, the smallest change only that lint refuses.
VIOLATIONS = {
    "test-time": {"tools/wait_test.py": "import time\n\ntime." + "sleep(1)\n"},
    "testing-rules": {
        "bench/BUILD": 'py_test(name = "p_test", srcs = ["p_test.py"], '
                       'tags = ["perf"])\n',
        "bench/p_test.py": "pass\n",
    },
    "links": {"docs/BROKEN.md": "# Broken\n\n[gone](gone.md)\n"},
    "todo-citations": {"docs/CITES.md": "# Cites\n\nTOOLS" + "-2\n"},
    "trace": {"tools/tagged_test.py": "# REQ-" + "NOPE-1\npass\n"},
    "node-matrix": {"tools/check_node_matrix_baseline.txt":
                    "bench/gone_test.cc 1\n"},
    "deps": {"MODULE.bazel": 'module(name = "fixture")\n'
                             'bazel_dep(name = "unlisted", version = "1")\n'},
    "layers-src": {"bench/main_processor/arm/arm.cc":
                   '#include "talOS/rtms/ring.h"\n'},
    # Not under talOS/: any file there makes layers-src walk talOS's BUILD
    # files, which the fixture does not have.
    "wire-byte-order": {"controller_processor/rio/codec.cc":
                        "LittleEndianWriter writer{out};\n"},
    "commissioning": {"bench/main_processor/configuration/robot.toml":
                      "[robot]\ncommissioned = true\n"},
}

STATUS = re.compile(r"^source-lints: (\S+) (.*)$")


def put(root, path, text):
    path = os.path.join(root, path)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        f.write(text)


class SourceLintsTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        r = runfiles.Create()
        cls.script = r.Rlocation("_main/tools/source_lints.sh")
        tmpl = tempfile.TemporaryDirectory()
        cls.addClassCleanup(tmpl.cleanup)
        # As CI runs them: each lint imports its neighbours from its own
        # directory, which the test runner's PYTHONSAFEPATH would hide.
        cls.env = {k: v for k, v in os.environ.items()
                   if not k.startswith("GIT_")
                   and k not in ("PYTHONSAFEPATH", "PYTHONPATH")}
        cls.env.update(
            HOME=tmpl.name, GIT_CONFIG_GLOBAL=os.devnull,
            GIT_CONFIG_NOSYSTEM="1", GIT_AUTHOR_NAME="t",
            GIT_AUTHOR_EMAIL="t@example.com", GIT_COMMITTER_NAME="t",
            GIT_COMMITTER_EMAIL="t@example.com")
        # The lints run under this test's own Python, not whatever
        # `python3` the host has (macOS's is 3.9, without tomllib): a
        # `python3` on PATH that refuses to run proves it.
        stub = os.path.join(tmpl.name, "bin", "python3")
        put(tmpl.name, "bin/python3",
            "#!/bin/sh\necho 'host python3 used' >&2\nexit 97\n")
        os.chmod(stub, 0o755)
        cls.env["PATH"] = (os.path.dirname(stub) + os.pathsep +
                           cls.env.get("PATH", ""))
        cls.env["TALOS_PYTHON"] = sys.executable
        cls.template = os.path.join(os.path.realpath(tmpl.name), "repo")
        for tool in TOOLS:
            dest = os.path.join(cls.template, "tools", tool)
            os.makedirs(os.path.dirname(dest), exist_ok=True)
            shutil.copy(r.Rlocation(f"_main/tools/{tool}"), dest)
        for path, text in CLEAN.items():
            put(cls.template, path, text)
        for args in (["init", "-q", "--template="], ["add", "."],
                     ["commit", "-qm", "clean"]):
            cls.git(cls.template, *args)
        cls.base = cls.git(cls.template, "rev-parse", "HEAD").strip()

    @classmethod
    def git(cls, cwd, *args):
        return subprocess.run(["git", *args], cwd=cwd, env=cls.env,
                              capture_output=True, text=True,
                              check=True).stdout

    def setUp(self):
        self.fresh_repo()

    def fresh_repo(self):
        """A copy of the clean repository, for one case."""
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.repo = os.path.join(os.path.realpath(tmp.name), "repo")
        shutil.copytree(self.template, self.repo, symlinks=True)

    def commit(self, files):
        for path, text in files.items():
            put(self.repo, path, text)
        self.git(self.repo, "add", ".")
        self.git(self.repo, "commit", "-qm", "change")

    def lints(self, *args):
        """Runs the copy's script from outside the repository: it must find
        its workspace itself. Returns (exit, {step: status}, output)."""
        proc = subprocess.run(
            ["bash", os.path.join(self.repo, "tools", "source_lints.sh"),
             *args],
            cwd=os.path.dirname(self.repo), env=self.env,
            capture_output=True, text=True, timeout=60)
        out = proc.stdout + proc.stderr
        status = {}
        for line in proc.stdout.splitlines():
            match = STATUS.match(line)
            if match:
                self.assertNotIn(match.group(1), status,
                                 f"{match.group(1)} reported twice:\n{out}")
                status[match.group(1)] = match.group(2)
        return proc.returncode, status, out

    def test_a_clean_repository_passes_every_step(self):
        self.assertEqual(sorted(VIOLATIONS), sorted(STEPS))
        code, status, out = self.lints("--base", self.base)
        self.assertEqual(list(status), list(STEPS), out)
        self.assertEqual(set(status.values()), {"ok"}, out)
        self.assertEqual(code, 0, out)

    def _assert_failing_step(self, step):
        self.commit(VIOLATIONS[step])
        code, status, out = self.lints("--base", self.base)
        self.assertEqual(list(status), list(STEPS), out)
        self.assertRegex(status[step], r"^FAILED\b", out)
        self.assertEqual(
            {s: v for s, v in status.items() if s != step},
            {s: "ok" for s in STEPS if s != step}, out)
        self.assertEqual(code, 1, out)

    # REQ-DEV-25 (each lint's own requirement, such as REQ-DEV-33 for
    # commissioning, REQ-DEV-44 for links and REQ-SAFE-27 for layers-src,
    # is its own test's): a failed lint fails the run naming it, and the
    # others still run and report.
    def test_failing_test_time(self):
        self._assert_failing_step("test-time")

    def test_failing_testing_rules(self):
        self._assert_failing_step("testing-rules")

    def test_failing_links(self):
        self._assert_failing_step("links")

    def test_failing_todo_citations(self):
        self._assert_failing_step("todo-citations")

    def test_failing_trace(self):
        self._assert_failing_step("trace")

    def test_failing_node_matrix(self):
        self._assert_failing_step("node-matrix")

    def test_failing_deps(self):
        self._assert_failing_step("deps")

    def test_failing_layers_src(self):
        self._assert_failing_step("layers-src")

    def test_failing_wire_byte_order(self):
        self._assert_failing_step("wire-byte-order")

    def test_failing_commissioning(self):
        self._assert_failing_step("commissioning")

    # Under --base the pid-name baseline only shrinks, so a
    # commit that adds a hit and raises its line together passes the exact
    # count alone and fails the testing-rules step only with --base.
    def test_testing_rules_holds_the_pid_name_baseline_to_its_base(self):
        self.commit({
            "tools/pid_name_baseline.txt": "tools/pid_name_test.py 2\n",
            "tools/pid_name_test.py":
                'import os\na = f"/tmp/a_{os.getpid()}"\n'
                'b = f"/tmp/b_{os.getpid()}"\n'})
        code, status, out = self.lints()
        self.assertEqual(status.get("testing-rules"), "ok", out)
        code, status, out = self.lints("--base", self.base)
        self.assertRegex(status.get("testing-rules", ""), r"^FAILED\b", out)
        self.assertIn("tools/pid_name_test.py 2`, 1 at the base", out)
        self.assertEqual(
            {s: v for s, v in status.items() if s != "testing-rules"},
            {s: "ok" for s in STEPS if s != "testing-rules"}, out)
        self.assertEqual(code, 1, out)

    # Under --base the TODO-citation baseline only shrinks, so a commit that
    # adds a dead citation and its baseline line together passes without
    # --base and fails todo-citations under --base.
    def test_todo_citations_holds_its_baseline_to_its_base(self):
        dead = "TOOLS" + "-2"
        self.commit({
            "docs/CITES.md": f"# Cites\n\n{dead}\n",
            "tools/todo_citations_baseline.txt": f"{dead} docs/CITES.md\n",
        })
        code, status, out = self.lints()
        self.assertEqual(status.get("todo-citations"), "ok", out)
        code, status, out = self.lints("--base", self.base)
        self.assertRegex(status.get("todo-citations", ""), r"^FAILED\b", out)
        self.assertIn(f"{dead} docs/CITES.md", out)
        self.assertEqual(
            {s: v for s, v in status.items() if s != "todo-citations"},
            {s: "ok" for s in STEPS if s != "todo-citations"}, out)
        self.assertEqual(code, 1, out)

    # Under --base the test-time frozen baseline only shrinks, so a commit
    # that adds a hit and lists it in both the allowlist and the frozen file
    # passes without --base and fails test-time under --base.
    def test_test_time_holds_its_frozen_baseline_to_its_base(self):
        self.commit({
            "tools/wait_test.py": "import time\n\ntime." + "sleep(1)\n",
            "tools/lint_test_time_allowlist.txt":
                "tools/wait_test.py sleep 1 baseline: observed\n",
            "tools/lint_test_time_frozen.txt":
                "tools/wait_test.py sleep 1\n",
        })
        code, status, out = self.lints()
        self.assertEqual(status.get("test-time"), "ok", out)
        code, status, out = self.lints("--base", self.base)
        self.assertRegex(status.get("test-time", ""), r"^FAILED\b", out)
        self.assertIn("not in the frozen list at the base", out)
        self.assertEqual(
            {s: v for s, v in status.items() if s != "test-time"},
            {s: "ok" for s in STEPS if s != "test-time"}, out)
        self.assertEqual(code, 1, out)

    # Under --base the trace unattached list only shrinks even when the base
    # lacks the file: a commit that introduces an unattached tag and lists it
    # passes without --base and fails trace under --base.
    def test_trace_holds_its_unattached_baseline_to_its_base(self):
        self.commit({
            "docs/REQUIREMENTS.md":
                "# Requirements\n\n## Catalogue\n\n### OPS\n\n"
                "| ID | Requirement | P | Source | Observable | Cheapest tier |\n"
                "|---|---|---|---|---|---|\n"
                "| REQ-OPS-01 | Works. | P2 | ARCH | x | unit |\n\n"
                "## Package scope\n\n"
                "| Package | Rows |\n|---|---|\n| `bench`, `tools` | none |\n",
            "tools/unattached_test.py": "# REQ-OPS-01\npass\n",
            "tools/trace_unattached.txt":
                "tools/unattached_test.py REQ-OPS-01 1\n",
        })
        code, status, out = self.lints()
        self.assertEqual(status.get("trace"), "ok", out)
        code, status, out = self.lints("--base", self.base)
        self.assertRegex(status.get("trace", ""), r"^FAILED\b", out)
        self.assertIn("is not in the list at the base", out)
        self.assertEqual(
            {s: v for s, v in status.items() if s != "trace"},
            {s: "ok" for s in STEPS if s != "trace"}, out)
        self.assertEqual(code, 1, out)

    # REQ-DEV-25: commissioning diffs against --base; without one (prepush
    # with no origin/main and no upstream) the script says it did not run
    # rather than passing it, and a --base naming nothing is a usage error.
    def test_commissioning_needs_a_base(self):
        self.commit(VIOLATIONS["commissioning"])
        code, status, out = self.lints()
        self.assertEqual(status.get("commissioning"), "not run (no --base)",
                         out)
        self.assertEqual(code, 0, out)

        for args in (["--base", ""], ["--base"], ["--other"]):
            with self.subTest(args=args):
                code, status, out = self.lints(*args)
                self.assertEqual(code, 2, out)
                self.assertEqual(status, {}, out)


if __name__ == "__main__":
    unittest.main(testLoader=sharded_test_loader.bazel_test_loader())
