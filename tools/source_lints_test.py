"""Tests for tools/source_lints.sh, the one entry point of CI's lint job and
of tools/prepush.sh's source-lints step.

REQ-DEV-25: the pre-push checks and CI fail naming each failed step. The
script runs here, with the real lints it names, against a throwaway git
repository built to pass every lint; each case then commits a change that
breaks exactly one lint, and the script must exit 1 naming that lint while
every other lint still runs and passes. A script that always exits 0,
drops a lint or swallows one's status fails a case.

The steps, in order, are held here rather than read from the script, and
tools/prepush.sh's header and docs/DEVELOPMENT.md §5 must name each of them:
a step added to the script without this list and those docs fails.
"""

import os
import re
import shutil
import subprocess
import tempfile
import unittest

from python.runfiles import runfiles

STEPS = ("test-time", "testing-rules", "links", "trace", "node-matrix",
         "deps", "layers-src", "wire-byte-order", "commissioning")

# The script and the lints it runs, with the modules they import.
TOOLS = ("source_lints.sh", "bazel_query.py", "check_commissioning.py",
         "check_deps_listed.py", "check_layers.py", "check_links.py",
         "check_node_matrix.py", "check_testing_rules.py",
         "check_wire_byte_order.py", "lint_test_time.py", "trace.py")

# A repository every lint passes: a bench robot (so the robot roots the
# node matrix and the layer scan walk exist), the CLI beside its swerve
# module that check_layers' exemptions name, and the docs the trace and
# dependency lints read.
CLEAN = {
    "tools/lint_test_time_allowlist.txt": "",
    "tools/check_node_matrix_baseline.txt": "",
    "tools/wire_codecs.txt": "",
    "tools/scaffold_testdata/README.md": "# Scaffold\n",
    "examples/README.md": "# Examples\n",
    "bench/main_processor/configuration/robot.toml":
        "[robot]\ncommissioned = false\n",
    "bench/main_processor/swerve_module/send_target.cc":
        '#include "talOS/hardware/packet.h"\n'
        '#include "talOS/ipc/publisher.h"\n'
        '#include "talOS/ipc/subscriber.h"\n',
    "MODULE.bazel": 'module(name = "fixture")\n',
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
    "trace": {"tools/tagged_test.py": "# REQ-" + "NOPE-1\npass\n"},
    "node-matrix": {"tools/check_node_matrix_baseline.txt":
                    "bench/gone_test.cc 1\n"},
    "deps": {"MODULE.bazel": 'module(name = "fixture")\n'
                             'bazel_dep(name = "unlisted", version = "1")\n'},
    "layers-src": {"bench/main_processor/arm/arm.cc":
                   '#include "talOS/rtms/ring.h"\n'},
    "wire-byte-order": {"talOS/protocol/codec.cc":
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

    # REQ-DEV-25
    def test_a_clean_repository_passes_every_step(self):
        code, status, out = self.lints("--base", self.base)
        self.assertEqual(list(status), list(STEPS), out)
        self.assertEqual(set(status.values()), {"ok"}, out)
        self.assertEqual(code, 0, out)

    # REQ-DEV-25 (each lint's own requirement, such as REQ-DEV-33 for
    # commissioning, REQ-DEV-44 for links and REQ-SAFE-27 for layers-src,
    # is its own test's): a failed lint fails the run naming it, and the
    # others still run and report.
    def test_each_failing_lint_fails_the_run_and_the_others_still_run(self):
        self.assertEqual(sorted(VIOLATIONS), sorted(STEPS))
        for step in STEPS:
            with self.subTest(step=step):
                self.fresh_repo()
                self.commit(VIOLATIONS[step])
                code, status, out = self.lints("--base", self.base)
                self.assertEqual(list(status), list(STEPS), out)
                self.assertRegex(status[step], r"^FAILED\b", out)
                self.assertEqual(
                    {s: v for s, v in status.items() if s != step},
                    {s: "ok" for s in STEPS if s != step}, out)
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


    # REQ-DEV-25: the docs that list the script's steps name each one.
    def test_prepush_and_the_development_guide_name_every_step(self):
        r = runfiles.Create()
        prepush = r.Rlocation("_main/tools/prepush.sh")
        with open(prepush, encoding="utf-8") as f:
            header = f.read().split("\nset -uo pipefail", 1)[0]
        # The header's source-lints step, up to the next step.
        lints = header[header.index("source-lints (tools/source_lints.sh"):]
        lints = lints[:lints.index("\n# format\n")]
        # The guide is no Bazel input: it is read from the source tree the
        # runfiles link into (the target is `external`, never cached).
        root = os.path.dirname(os.path.dirname(os.path.realpath(prepush)))
        with open(os.path.join(root, "docs", "DEVELOPMENT.md"),
                  encoding="utf-8") as f:
            guide = f.read()
        rung3 = guide[guide.index("Rung 3 is `tools/prepush.sh"):]
        rung3 = rung3[:rung3.index("\n\n")]
        for step in STEPS:
            with self.subTest(step=step):
                self.assertRegex(lints, rf"(?<![\w-]){re.escape(step)}"
                                 rf"(?![\w-])", "tools/prepush.sh header")
                self.assertIn(f"`{step}`", rung3,
                              "docs/DEVELOPMENT.md §5 rung 3")


if __name__ == "__main__":
    unittest.main()
