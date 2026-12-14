"""Tests for tools/prepush.sh with a stub `bazel`, so nothing builds.

CI tests with every tracked file read-only, and a test that rewrote a copy of
a source passed on the workstation and failed in CI. The pre-push command
must test a clean worktree of the commit under CI's read-only step, leave the
checkout as it was, and fail naming the step.

prepush.sh runs against a throwaway repository built here, with TMPDIR in
the test's own directory, so the worktree it makes is the test's to inspect.
"""

import os
import shlex
import shutil
import signal
import subprocess
import sys
import tempfile
import unittest

from python.runfiles import runfiles

from tools import sharded_test_loader
from tools.test_support import FakeBinDir, ScratchGitRepo, run_cli, write_tree

DEPFILE = "x.o: x.cc /usr/include/stdio.h\n"
PREPUSH_TIMEOUT_S = 60
COMMISSIONING_FILES = (
    "check_commissioning.py",
    "commissioning/__init__.py",
    "commissioning/evaluator.py",
    "commissioning/git_stream.py",
    "commissioning/reach.py",
    "commissioning/toml_guard.py",
)


def _clang_stub(tool, var):
    return (
        "#!/bin/sh\n"
        'if [ -w src/a.txt ]; then mode=writable; else mode=read-only; fi\n'
        f'echo "$PWD|$mode|{tool} $*" >> "$STUB_CLANG_LOG"\n'
        f'status="${{{var}:-0}}"\n'
        '[ "$status" = 3 ] && {\n'
        '  echo "tidy: cannot run here: clang 18 cannot parse this'
        ' host\'s C++ standard library:" >&2\n'
        '  echo "  bits/atomic_wait.h:1:1: error: x" >&2; }\n'
        f'[ "$status" = 0 ] || echo "stub: {tool} exited $status"\n'
        'exit "$status"\n'
    )


class PrepushTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        r = runfiles.Create()
        cls.script = r.Rlocation("_main/tools/prepush.sh")

        # Shared stub binaries, parameterized per test through STUB_* env vars.
        cls._bin = FakeBinDir()
        cls.addClassCleanup(cls._bin.close)
        cls._bin.add(
            "bazel",
            'if [ -w src/a.txt ]; then mode=writable; else mode=read-only; fi\n'
            'echo "$PWD|$mode|$*" >> "$STUB_BAZEL_LOG"\n'
            'if [ "$1" = build ] && [ -n "${STUB_BUILD_READY_FIFO:-}" ]; then\n'
            '  echo ready > "$STUB_BUILD_READY_FIFO"\n'
            '  exec cat "$STUB_BUILD_HOLD_FIFO"\n'
            "fi\n"
            '[ "$1" = info ] && echo "$STUB_OUT_PATH"\n'
            '[ "$1" = build ] && mkdir -p "$STUB_OUT_PATH" &&'
            ' cp -R "$STUB_BUILT"/. "$STUB_OUT_PATH"/\n'
            'if [ "$1" = build ] && [ -n "${STUB_STUDIO_GENERATED:-}" ]; then\n'
            '  mkdir -p bazel-bin/studio/src/generated\n'
            '  cp -R "$STUB_STUDIO_GENERATED"/. bazel-bin/studio/src/generated/\n'
            "fi\n"
            '[ "$1" = "${STUB_FAIL:-}" ] && { echo "stub: $1 failed"; exit 1; }\n'
            "exit 0\n",
        )
        cls._bin.add(
            "buildifier",
            'if [ -w src/a.txt ]; then mode=writable; else mode=read-only; fi\n'
            'echo "$PWD|$mode|$*" >> "$STUB_BUILDIFIER_LOG"\n'
            'status="${STUB_BUILDIFIER:-0}"\n'
            '[ "$status" = 0 ] || echo "stub: buildifier exited $status"\n'
            'exit "$status"\n',
        )
        cls._bin.add(
            "python3",
            'echo "$*" >> "$STUB_HOST_PYTHON_LOG"\n'
            f'exec {shlex.quote(sys.executable)} "$@"\n',
        )
        cls._bin.add("unshare", '[ "${STUB_NETNS:-yes}" = yes ]\n')
        cls._bin.add(
            "pnpm",
            'echo "$*" >> "$STUB_PNPM_LOG"\n'
            '[ "$1" = install ] && [ "${STUB_PNPM_INSTALL:-}" = fail ] && exit 1\n'
            'if [ "$1" = build ] && [ -n "${STUB_PNPM_TOUCH:-}" ]; then\n'
            '  chmod u+w "$STUB_PNPM_TOUCH" && echo changed >> "$STUB_PNPM_TOUCH"\n'
            "fi\n"
            "exit 0\n",
        )

        # Template repository initialized once and copied per test via
        # ScratchGitRepo.copy().
        cls._template = ScratchGitRepo()
        cls.addClassCleanup(cls._template.close)
        cls._template.git("config", "gc.auto", "0")
        cls._template.git("config", "maintenance.auto", "false")
        cls._template.write_tree({
            "src/a.txt": "a\n",
            "MODULE.bazel.lock": "{}\n",
            "tools/source_lints.sh": "#!/bin/sh\nexit 0\n",
            "tools/format.sh": _clang_stub("format", "STUB_FORMAT"),
            "tools/tidy.sh": _clang_stub("tidy", "STUB_TIDY"),
            "tools/test_rio_in_the_loop.py": (
                "import os, sys\n"
                "with open(os.environ['STUB_FULL_LOG'], 'a', encoding='utf-8') as f:\n"
                "    f.write('|'.join([os.getcwd(), 'rio', *sys.argv[1:]]) + '\\n')\n"
                "if 'STUB_RIO_NS_LOG' in os.environ:\n"
                "    with open(os.environ['STUB_RIO_NS_LOG'], 'a', encoding='utf-8') as f:\n"
                "        f.write(os.environ.get('TALOS_SHM_NAMESPACE', '') + '\\n')\n"
            ),
        }, executable=["tools/source_lints.sh", "tools/format.sh", "tools/tidy.sh"])
        for rel_tool in COMMISSIONING_FILES:
            dest = cls._template.path / "tools" / rel_tool
            dest.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy(r.Rlocation(f"_main/tools/{rel_tool}"), dest)
        cls._template.commit("one")

    def setUp(self):
        self._scratch = self._template.copy()
        self.addCleanup(self._scratch.close)
        self.tmp = str(self._scratch.root)
        self.repo = str(self._scratch.path)
        self.tmpdir = os.path.join(self.tmp, "tmp")
        os.makedirs(self.tmpdir)
        self.log = os.path.join(self.tmp, "bazel_calls")
        self.out_path = os.path.join(self.tmp, "bazel-out")
        self.built = os.path.join(self.tmp, "built")
        write_tree(self.built, {"x.d": DEPFILE})
        self.pnpm_log = os.path.join(self.tmp, "pnpm_calls")
        self.full_log = os.path.join(self.tmp, "full_calls")
        self.rio_ns_log = os.path.join(self.tmp, "rio_namespaces")
        self.clang_log = os.path.join(self.tmp, "clang_calls")
        self.buildifier_log = os.path.join(self.tmp, "buildifier_calls")
        self.host_python_log = os.path.join(self.tmp, "host_python_calls")

        base_env = {k: v for k, v in self._scratch.env.items()
                    if k != "TALOS_ROBOT_REPOSITORY"}
        self.env = self._bin.env(
            base_env,
            TMPDIR=self.tmpdir,
            GIT_AUTHOR_NAME="t", GIT_AUTHOR_EMAIL="t@example.com",
            GIT_COMMITTER_NAME="t", GIT_COMMITTER_EMAIL="t@example.com",
            STUB_BAZEL_LOG=self.log, STUB_OUT_PATH=self.out_path,
            STUB_BUILT=self.built, STUB_PNPM_LOG=self.pnpm_log,
            STUB_CLANG_LOG=self.clang_log,
            STUB_BUILDIFIER_LOG=self.buildifier_log,
            STUB_FULL_LOG=self.full_log,
            STUB_RIO_NS_LOG=self.rio_ns_log,
            STUB_HOST_PYTHON_LOG=self.host_python_log,
            # prepush's Python tools run under Bazel's interpreter.
            TALOS_PYTHON=sys.executable,
        )

    def git(self, *args):
        return self._scratch.git(*args)

    def _worktree_dir(self):
        return os.path.join(self.tmpdir, f"talos-prepush-{os.getuid()}")

    def _lock_dir(self):
        return self._worktree_dir() + ".lock"

    def _wrap_tool(self, name, body):
        wrap = FakeBinDir()
        self.addCleanup(wrap.close)
        wrap.add(name, body)
        return str(wrap.path) + os.pathsep + self.env["PATH"]

    def prepush(self, *args, cwd=None, **env):
        proc = run_cli(
            ["bash", self.script, *(args or ("--skip-gradle", "--skip-studio"))],
            cwd=cwd or self.repo, env=dict(self.env, **env),
            timeout=PREPUSH_TIMEOUT_S)
        calls = []
        if os.path.exists(self.log):
            with open(self.log, encoding="utf-8") as f:
                calls = [line.rstrip("\n").split("|", 2) for line in f]
        return proc.returncode, proc.stdout + proc.stderr, calls

    def commit(self, path, message, *, executable=False):
        """Commits a new file at `path` (relative to the repository), staging
        only `path` so untracked fixtures like studio/node_modules stay untracked."""
        self._scratch.write_tree(
            {path: message + "\n"}, executable=[path] if executable else ())
        self.git("add", path)
        self.git("commit", "-qm", message)
        return self.git("rev-parse", "HEAD").strip()

    def commit_many(self, items):
        """Commits each (path, message) pair in order via one git fast-import."""
        branch = self.git("symbolic-ref", "HEAD").strip()
        chunks = []
        for i, (path, message) in enumerate(items):
            body = (message + "\n").encode("utf-8")
            msg = message.encode("utf-8")
            chunks.append(
                f"commit {branch}\n"
                f"committer t <t@example.com> {1700000000 + i} +0000\n"
                f"data {len(msg)}\n".encode("utf-8"))
            chunks.append(msg + b"\n")
            if i == 0:
                chunks.append(b"from HEAD^0\n")
            chunks.append(
                f"M 100644 inline {path}\n"
                f"data {len(body)}\n".encode("utf-8"))
            chunks.append(body + b"\n")
        subprocess.run(
            ["git", "fast-import", "--quiet"],
            input=b"".join(chunks), cwd=self.repo, env=self.env,
            capture_output=True, check=True)
        self.git("reset", "--hard", "-q", "HEAD")

    def add_gradlew(self):
        self.gradle_log = os.path.join(self.tmp, "gradle_calls")
        self._scratch.commit(
            "gradlew",
            {"controller_processor/rio/gradlew":
                f'#!/bin/sh\necho "$*" >> {shlex.quote(self.gradle_log)}\n'},
            executable=["controller_processor/rio/gradlew"],
        )

    def gradle_ran(self):
        ran = os.path.exists(self.gradle_log)
        if ran:
            os.remove(self.gradle_log)
        return ran

    def add_sanitizer_lane(self):
        self._scratch.commit(
            "sanitizer lane",
            {"tools/sanitizer_lane.sh": (
                f'#!/bin/sh\necho "$PWD|lane|$*" >> {shlex.quote(self.full_log)}\n'
                '[ "$1" = "${STUB_LANE_FAIL:-}" ] && { echo "stub: $1 failed"; exit 1; }\n'
                "exit 0\n"
            )},
            executable=["tools/sanitizer_lane.sh"],
        )

    def add_scaffold_check(self):
        self._scratch.commit(
            "scaffold check",
            {"tools/check_robot_repo_scaffold.sh": "#!/bin/sh\nexit 0\n"},
            executable=["tools/check_robot_repo_scaffold.sh"],
        )

    def _push_remote(self, remote_name, bare_name, ref, branch):
        remote = os.path.join(self.tmp, bare_name)
        if not os.path.exists(remote):
            self.git("init", "-q", "--bare", remote)
            self.git("remote", "add", remote_name, remote)
        self.git("push", "-q", "-f", remote_name, f"{ref}:refs/heads/{branch}")
        self.git("fetch", "-q", remote_name)

    def push_origin(self, ref, branch):
        self._push_remote("origin", "remote.git", ref, branch)

    def push_origin_main(self, ref):
        self.push_origin(ref, "main")

    def push_fork_main(self, ref):
        self.push_origin(ref, "fork_main")

    def push_upstream(self, branch, ref="HEAD"):
        self.push_origin(ref, branch)
        self.git("branch", f"--set-upstream-to=origin/{branch}")

    def push_peer(self, branch):
        self._push_remote("mac", "mac.git", "HEAD", branch)
        self.git("branch", f"--set-upstream-to=mac/{branch}")

    def _consume_log(self, path, maxsplit=-1):
        if not os.path.exists(path):
            return []
        with open(path, encoding="utf-8") as f:
            rows = [line.rstrip("\n").split("|", maxsplit) for line in f]
        os.remove(path)
        return rows

    def full_calls(self):
        return self._consume_log(self.full_log)

    def clang_calls(self):
        return self._consume_log(self.clang_log, 2)

    def buildifier_calls(self):
        return self._consume_log(self.buildifier_log, 2)

    def pnpm_cmds(self):
        if not os.path.exists(self.pnpm_log):
            return []
        with open(self.pnpm_log, encoding="utf-8") as f:
            cmds = [line.split()[0] for line in f]
        os.remove(self.pnpm_log)
        return cmds

    def worktree_paths(self):
        return [line.split(" ", 1)[1]
                for line in self.git("worktree", "list", "--porcelain")
                .splitlines() if line.startswith("worktree ")]

    def assert_reported(self, out, step, status, *tokens):
        lines = [line for line in out.splitlines()
                 if line.startswith(f"prepush: {step} {status}")]
        self.assertTrue(lines, f"no 'prepush: {step} {status}' line:\n{out}")
        for token in tokens:
            self.assertTrue(any(token in line for line in lines),
                            f"{token!r} not in {lines}")

    def assert_cleaned_up(self):
        self.assertEqual(os.listdir(self.tmpdir),
                         [n for n in os.listdir(self.tmpdir)
                          if n.startswith("talos-prepush-logs.")])
        self.assertEqual(self.worktree_paths(), [self.repo])
        self.assertTrue(os.access(os.path.join(self.repo, "src", "a.txt"),
                                  os.W_OK))

    # REQ-DEV-25
    def test_builds_and_tests_a_read_only_worktree_then_removes_it(self):
        self.push_origin_main("HEAD")
        status, out, calls = self.prepush()
        self.assertEqual(status, 0, out)
        steps = {args.split()[0]: (cwd, mode, args) for cwd, mode, args in calls}
        for step in ("build", "test"):
            self.assertIn(step, steps, out)
            cwd, mode, args = steps[step]
            self.assertNotEqual(cwd, self.repo)
            self.assertTrue(cwd.startswith(self.tmpdir + os.sep), cwd)
            self.assertEqual(mode, "read-only", f"{step} ran on writable sources")
            self.assertIn("//...", args.split())
        self.assertIn("--nocache_test_results", steps["test"][2].split())
        # Without these a compile that hit the disk cache leaves no `.d`
        # file on disk, and host-includes cannot see what it read.
        self.assertIn("--experimental_inmemory_dotd_files=false",
                      steps["build"][2].split())
        self.assertIn(r"--remote_download_regex=.*\.d$",
                      steps["build"][2].split())
        self.assertIn("prepush: host-includes ok", out)
        self.assertIn("prepush: test ok", out)
        self.assert_cleaned_up()

    # REQ-DEV-32: a contributor without the robot repository is unaffected.
    def test_robot_repository_is_skipped_without_its_variable(self):
        self.push_origin_main("HEAD")
        code, out, _ = self.prepush()
        self.assertEqual(code, 0, out)
        self.assertIn(
            "prepush: robot-repository skipped (TALOS_ROBOT_REPOSITORY unset)",
            out)

    # REQ-DEV-32: set but empty fails the step rather than skipping it.
    def test_robot_repository_set_empty_fails_the_step(self):
        self.push_origin_main("HEAD")
        code, out, _ = self.prepush(TALOS_ROBOT_REPOSITORY="")
        self.assertEqual(code, 1, out)
        self.assert_reported(out, "robot-repository", "FAILED",
                             "TALOS_ROBOT_REPOSITORY", "''")
        self.assertNotIn("prepush: robot-repository skipped", out)
        self.assertIn("prepush: test ok", out)
        self.assert_cleaned_up()

    # REQ-DEV-32: set to a directory, checks that robot repository with
    # tools/check_robot_repository.sh and refuses one without talos dep.
    def test_robot_repository_directory_runs_its_check(self):
        self.push_origin_main("HEAD")
        r = runfiles.Create()
        for name in ("check_robot_repository.sh", "check_copy_lock.sh"):
            shutil.copy(r.Rlocation(f"_main/tools/{name}"),
                        os.path.join(self.repo, "tools", name))
        self._scratch.commit("robot check")
        copy = os.path.join(self.tmpdir, f"talos-robot-check-{os.getuid()}")
        for depends in (True, False):
            with self.subTest(depends_on_talos=depends):
                if os.path.exists(self.log):
                    os.remove(self.log)
                with ScratchGitRepo({
                    "MODULE.bazel": (
                        'module(name = "robot")\n'
                        + ('bazel_dep(name = "talos", version = "0.0.0")\n'
                           if depends else "")
                    ),
                    "BUILD": "",
                }) as robot_repo:
                    code, out, calls = self.prepush(
                        TALOS_ROBOT_REPOSITORY=str(robot_repo.path))
                robot_calls = [args.split() for cwd, _, args in calls
                               if cwd == copy]
                if depends:
                    self.assertEqual(code, 0, out)
                    self.assertRegex(out, r"prepush: robot-repository ok ")
                    self.assertEqual(
                        [c[0] for c in robot_calls],
                        ["build", "test", "shutdown"], out)
                    for c in robot_calls[:2]:
                        self.assertEqual(c[-1], "//...", out)
                        self.assertIn("--nocache_test_results", c, out)
                        self.assertTrue(
                            c[1].startswith("--override_module=talos="
                                            + self.tmpdir + os.sep), c)
                else:
                    self.assertEqual(code, 1, out)
                    self.assertIn("prepush: robot-repository FAILED", out)
                    self.assertIn('has no bazel_dep(name = "talos")', out)
                    self.assertEqual(robot_calls, [], out)
                self.assertIn("prepush: test ok", out)
                self.assert_cleaned_up()

    # REQ-DEV-25
    def test_a_failing_step_fails_the_run_naming_it(self):
        self.push_origin_main("HEAD")
        write_tree(self.built,
                   {"y.d": "y.o: y.cc /usr/include/toml++/toml.hpp\n"})
        status, out, _ = self.prepush(STUB_FAIL="test")
        self.assertNotEqual(status, 0, out)
        self.assertIn("prepush: host-includes FAILED", out)
        self.assertIn("y.cc: /usr/include/toml++/toml.hpp", out)
        self.assertIn("prepush: test FAILED", out)
        self.assertIn("prepush: build ok", out)
        self.assert_cleaned_up()

    # REQ-DEV-25
    def test_a_failing_source_lint_fails_the_run(self):
        self.push_origin_main("HEAD")
        self._scratch.commit(
            "lints",
            {"tools/source_lints.sh": (
                '#!/bin/sh\n[ -w src/a.txt ] && echo "lint: writable"\n'
                'echo "lint: node-matrix FAILED"; exit 1\n'
            )},
            executable=["tools/source_lints.sh"],
        )
        status, out, _ = self.prepush()
        self.assertEqual(status, 1, out)
        self.assertIn("prepush: source-lints FAILED", out)
        self.assertIn("lint: node-matrix FAILED", out)
        self.assertNotIn("lint: writable", out)
        self.assertIn("prepush: build ok", out)
        self.assert_cleaned_up()

    # REQ-DEV-25: CI's clang-format job failed on a pushed commit that
    # prepush had passed, since prepush never ran clang-format.
    def test_format_checks_the_branch_against_main_and_fails_the_run(self):
        self.push_origin_main("HEAD")
        main = self.git("rev-parse", "origin/main").strip()
        self.commit("talOS/x.cc", "source")
        status, out, _ = self.prepush()
        self.assertEqual(status, 0, out)
        self.assertIn("prepush: format ok", out)
        ran = {args.split()[0]: (cwd, mode, args.split()[1:])
               for cwd, mode, args in self.clang_calls()}
        for tool in ("format", "tidy"):
            cwd, mode, _ = ran[tool]
            self.assertTrue(cwd.startswith(self.tmpdir + os.sep), cwd)
            self.assertEqual(mode, "read-only", out)
        self.assertEqual(ran["format"][2], ["--check", "--base", main], out)
        self.assertEqual(ran["tidy"][2], ["--base", main], out)

        for code in ("1", "2"):
            status, out, _ = self.prepush(STUB_FORMAT=code)
            self.assertEqual(status, 1, out)
            self.assertIn("prepush: format FAILED", out)
            self.assertIn(f"stub: format exited {code}", out)
            self.assertIn("prepush: test ok", out)
        self.assert_cleaned_up()

    # REQ-DEV-25: with no origin/main and no upstream there is no branch
    # diff, so format and tidy check every file.
    def test_format_and_tidy_check_every_file_without_a_base(self):
        self.push_fork_main("HEAD")
        status, out, _ = self.prepush()
        self.assertEqual(status, 0, out)
        ran = {args.split()[0]: args.split()[1:]
               for _, _, args in self.clang_calls()}
        self.assertEqual(ran["format"], ["--check", "--all"], out)
        self.assertEqual(ran["tidy"], ["--all"], out)

    # REQ-DEV-33, RULES.md 4: prepush judges commits on no branch of origin
    # when no base reaches source_lints.sh, and fails without an origin branch.
    def test_commissioning_is_judged_without_origin_main_or_upstream(self):
        config = "bench/main_processor/configuration/robot.toml"
        self.commit(config, "[robot]\ncommissioned = false")
        status, out, _ = self.prepush()
        self.assertEqual(status, 1, out)
        self.assertIn("prepush: commissioning FAILED", out)
        self.assertIn("no remote-tracking branch of origin", out)

        self.push_fork_main("HEAD")
        self.commit("docs/a.md", "docs")
        status, out, _ = self.prepush()
        self.assertEqual(status, 0, out)
        self.assertIn("prepush: commissioning ok", out)

        self.commit(config, "[robot]\ncommissioned = true")
        status, out, _ = self.prepush()
        self.assertEqual(status, 1, out)
        self.assertIn("prepush: commissioning FAILED", out)
        self.assertIn(f"{config}: changes commissioned at robot.commissioned "
                      "from false to true", out)
        self.assertIn("prepush: test ok", out)
        self.assert_cleaned_up()

    # REQ-DEV-33, RULES.md 4: a branch whose upstream is a peer's remote is
    # judged as one with no upstream.
    def test_a_commit_only_a_peer_remote_holds_is_judged(self):
        self.add_gradlew()
        config = "bench/main_processor/configuration/robot.toml"
        self.commit(config, "[robot]\ncommissioned = false")
        self.push_peer("feature")
        status, out, _ = self.prepush()
        self.assertEqual(status, 1, out)
        self.assertIn("prepush: commissioning FAILED", out)
        self.assertIn("no remote-tracking branch of origin", out)

        self.push_fork_main("HEAD")
        self.commit(config, "[robot]\ncommissioned = true")
        self.push_peer("feature")
        status, out, _ = self.prepush("--skip-studio")
        self.assertEqual(status, 1, out)
        self.assertIn("prepush: commissioning FAILED", out)
        self.assertIn(f"{config}: changes commissioned at robot.commissioned "
                      "from false to true", out)
        ran = {args.split()[0]: args.split()[1:]
               for _, _, args in self.clang_calls()}
        self.assertEqual(ran["format"], ["--check", "--all"], out)
        self.assertTrue(self.gradle_ran(), out)
        self.assert_cleaned_up()

    # REQ-DEV-33, RULES.md 4: the commissioning step runs under $TALOS_PYTHON
    # when set, else `python3`, and fails closed on an interpreter < 3.11.
    def test_commissioning_runs_under_talos_python_and_fails_closed(self):
        self.push_fork_main("HEAD")
        fake = FakeBinDir()
        self.addCleanup(fake.close)
        too_old = fake.add(
            "old_python",
            'case "$1" in *check_commissioning.py)\n'
            '  echo "check_commissioning: needs Python 3.11 or later'
            ' (tomllib)" >&2; exit 2;;\n'
            "esac\n"
            f'exec {shlex.quote(sys.executable)} "$@"\n',
        )
        status, out, _ = self.prepush(TALOS_PYTHON=str(too_old))
        self.assertEqual(status, 1, out)
        self.assertIn("prepush: commissioning FAILED", out)
        self.assertIn("needs Python 3.11 or later", out)
        self.assertFalse(os.path.exists(self.host_python_log), out)
        self.assert_cleaned_up()

        env = dict(self.env)
        del env["TALOS_PYTHON"]
        proc = run_cli(
            ["bash", self.script, "--skip-gradle", "--skip-studio"],
            cwd=self.repo, env=env, timeout=PREPUSH_TIMEOUT_S)
        out = proc.stdout + proc.stderr
        self.assertEqual(proc.returncode, 0, out)
        self.assertIn("prepush: commissioning ok", out)
        with open(self.host_python_log, encoding="utf-8") as f:
            self.assertIn("tools/check_commissioning.py --unpushed",
                          f.read(), out)

    # REQ-DEV-25: tidy.sh exit 3 reports NOT RUN; findings (1) or error (2)
    # fail; failed build skips tidy.
    def test_tidy_findings_fail_and_a_host_it_cannot_run_on_is_named(self):
        self.push_origin_main("HEAD")
        status, out, _ = self.prepush(STUB_TIDY="3")
        self.assertEqual(status, 0, out)
        self.assert_reported(out, "tidy", "NOT RUN", "clang 18")

        for code in ("1", "2"):
            status, out, _ = self.prepush(STUB_TIDY=code)
            self.assertEqual(status, 1, out)
            self.assertIn("prepush: tidy FAILED", out)
            self.assertIn(f"stub: tidy exited {code}", out)

        self.clang_calls()
        status, out, _ = self.prepush(STUB_FAIL="build")
        self.assertEqual(status, 1, out)
        self.assert_reported(out, "tidy", "SKIPPED", "build failed")
        self.assertEqual([a.split()[0] for _, _, a in self.clang_calls()],
                         ["format"], out)
        self.assert_cleaned_up()

    # REQ-DEV-25
    def test_host_includes_reads_only_this_builds_depfiles(self):
        self.push_origin_main("HEAD")
        write_tree(self.out_path,
                   {"gone.d": "gone.o: gone.cc /usr/include/toml++/toml.hpp\n"})
        status, out, _ = self.prepush()
        self.assertEqual(status, 0, out)
        self.assertIn("prepush: host-includes ok", out)

    # REQ-DEV-25
    def test_tests_require_network_namespaces_where_the_host_allows(self):
        self.push_origin_main("HEAD")
        require = "--test_env=TALOS_REQUIRE_NETNS=1"
        for netns, required in (("yes", True), ("no", False)):
            if os.path.exists(self.log):
                os.remove(self.log)
            status, out, calls = self.prepush(STUB_NETNS=netns)
            self.assertEqual(status, 0, out)
            test = [args for _, _, args in calls if args.startswith("test")]
            self.assertEqual(len(test), 1, out)
            self.assertEqual(require in test[0].split(), required, out)

    # REQ-DEV-25
    def test_studio_does_not_use_modules_installed_for_another_lockfile(self):
        write_tree(self.repo, {"studio/node_modules/m": "\n"})
        self.push_upstream("pushed")
        self.commit("studio/pnpm-lock.yaml", "lockfile")
        status, out, _ = self.prepush("--skip-gradle",
                                      STUB_PNPM_INSTALL="fail")
        self.assertEqual(status, 1, out)
        self.assertIn("prepush: studio SKIPPED", out)
        self.assertEqual(self.pnpm_cmds(), ["install"])

    # REQ-DEV-25: studio reuses node_modules only when recorded lockfile matches.
    def test_studio_reuses_modules_only_when_recorded_lockfile_matches(self):
        self.push_origin_main("HEAD")
        self.commit("studio/pnpm-lock.yaml", "lockfile-v1")
        write_tree(self.repo,
                   {"studio/node_modules/.pnpm/lock.yaml": "lockfile-v1\n"})
        status, out, _ = self.prepush("--skip-gradle",
                                      STUB_PNPM_INSTALL="fail")
        self.assertEqual(status, 0, out)
        self.assertIn("prepush: studio-test ok", out)
        self.assertIn("prepush: studio-build ok", out)
        self.assertEqual(self.pnpm_cmds(), ["test", "build"])

        write_tree(self.repo,
                   {"studio/node_modules/.pnpm/lock.yaml": "lockfile-old\n"})
        status, out, _ = self.prepush("--skip-gradle",
                                      STUB_PNPM_INSTALL="fail")
        self.assertEqual(status, 1, out)
        self.assertIn("prepush: studio SKIPPED", out)
        self.assertEqual(self.pnpm_cmds(), ["install"])

    # REQ-DEV-25: a Studio step that rewrites a tracked file fails the run.
    def test_a_studio_step_that_changes_the_checkout_fails_the_run(self):
        self.push_origin_main("HEAD")
        self.commit("studio/pnpm-lock.yaml", "lockfile-v1")
        write_tree(self.repo,
                   {"studio/node_modules/.pnpm/lock.yaml": "lockfile-v1\n"})
        status, out, _ = self.prepush("--skip-gradle",
                                      STUB_PNPM_TOUCH="pnpm-lock.yaml")
        self.assertEqual(status, 1, out)
        self.assertIn("prepush: studio-build ok", out)
        self.assertIn("prepush: checkout-unchanged FAILED", out)
        self.assertIn("  |  M studio/pnpm-lock.yaml", out)
        self.assert_cleaned_up()

    # REQ-DEV-25: optional steps fall back to origin/main without upstream, and
    # run everything when origin/main is absent.
    def test_optional_steps_fall_back_to_origin_main_without_upstream(self):
        self.add_gradlew()
        self.commit("studio/pnpm-lock.yaml", "lockfile-v1")
        write_tree(self.repo,
                   {"studio/node_modules/.pnpm/lock.yaml": "lockfile-v1\n"})

        # Neither upstream nor origin/main: every optional step runs.
        self.push_fork_main("HEAD")
        self.commit("docs/before_remote.md", "docs before remote")
        status, out, _ = self.prepush("--ref", "HEAD",
                                      STUB_PNPM_INSTALL="fail")
        self.assertEqual(status, 0, out)
        self.assertTrue(self.gradle_ran(), out)
        self.assertEqual([c[1] for c in self.full_calls()], ["rio"], out)
        self.assertEqual(self.pnpm_cmds(), ["test", "build"])

        # With origin/main present and no upstream, doc-only skips optional steps.
        self.push_origin_main("HEAD")
        self.commit("docs/only_docs.md", "docs only")
        status, out, _ = self.prepush("--ref", "HEAD")
        self.assertEqual(status, 0, out)
        self.assertFalse(self.gradle_ran(), out)
        self.assertEqual(self.full_calls(), [], out)
        self.assertEqual(self.pnpm_cmds(), [])
        self.assert_reported(out, "gradle", "not needed")
        self.assert_reported(out, "studio", "not needed")

        # Touching talOS/ runs gradle and rio-in-the-loop, skips studio.
        self.commit("talOS/x.h", "talos header")
        status, out, _ = self.prepush("--ref", "HEAD")
        self.assertEqual(status, 0, out)
        self.assertTrue(self.gradle_ran(), out)
        self.assertEqual([c[1] for c in self.full_calls()], ["rio"], out)
        self.assertEqual(self.pnpm_cmds(), [])

        # Touching studio/ runs studio too.
        self.commit("studio/x.ts", "studio source")
        status, out, _ = self.prepush("--ref", "HEAD",
                                      STUB_PNPM_INSTALL="fail")
        self.assertEqual(status, 0, out)
        self.assertTrue(self.gradle_ran(), out)
        self.assertEqual([c[1] for c in self.full_calls()], ["rio"], out)
        self.assertEqual(self.pnpm_cmds(), ["test", "build"])

    # REQ-DEV-25
    def test_gradle_runs_for_any_source_the_roborio_program_compiles(self):
        self.add_gradlew()
        self.push_upstream("pushed")
        self.commit("talOS/driver_station/x.h", "driver station")
        status, out, _ = self.prepush("--skip-studio")
        self.assertEqual(status, 0, out)
        self.assertTrue(self.gradle_ran(), out)

        self.push_origin("HEAD", "pushed")
        self.commit("docs/x.md", "docs")
        status, out, _ = self.prepush("--skip-studio")
        self.assertEqual(status, 0, out)
        self.assertFalse(self.gradle_ran(), out)

    # REQ-DEV-25
    def test_rio_in_the_loop_runs_when_the_commits_touch_what_it_runs(self):
        self.add_gradlew()
        self.push_upstream("pushed")
        self.commit("talOS/bridge/x.h", "bridge")
        status, out, _ = self.prepush("--skip-studio")
        self.assertEqual(status, 0, out)
        rio = [c for c in self.full_calls() if c[1] == "rio"]
        self.assertEqual(len(rio), 1, out)
        cwd, _, *args = rio[0]
        self.assertTrue(cwd.startswith(self.tmpdir + os.sep), cwd)
        self.assertEqual(args[:2], ["--wpilib", "--output-dir"], out)
        self.assertTrue(args[2].startswith(self.tmpdir + os.sep), args)
        self.assertIn("prepush: rio-in-the-loop ok", out)
        with open(self.rio_ns_log, encoding="utf-8") as f:
            namespaces = [line.rstrip("\n") for line in f]
        self.assertEqual(len(namespaces), 1, namespaces)
        self.assertTrue(namespaces[0],
                        "prepush must run rio-in-the-loop in its own "
                        "TALOS_SHM_NAMESPACE")

        self.push_origin("HEAD", "pushed")
        self.commit("docs/x.md", "docs")
        status, out, _ = self.prepush("--skip-studio")
        self.assertEqual(status, 0, out)
        self.assertEqual(self.full_calls(), [], out)

        self.push_origin("HEAD", "pushed")
        self.commit("talOS/events/x.h", "events")
        status, out, _ = self.prepush("--skip-studio")
        self.assertEqual(status, 0, out)
        self.assertEqual([c[1] for c in self.full_calls()], ["rio"], out)

    # REQ-DEV-25
    def test_full_runs_rio_in_the_loop_the_sanitizer_lanes_and_a_soak(self):
        self.add_sanitizer_lane()
        self.push_upstream("pushed")
        self.commit("docs/x.md", "docs")
        status, out, calls = self.prepush("--full", "--skip-studio")
        self.assertEqual(status, 0, out)
        ran = self.full_calls()
        self.assertEqual([c[1] for c in ran], ["rio", "lane", "lane"], out)
        self.assertEqual([c[2].split()[0] for c in ran[1:]],
                         ["tsan", "asan"], out)
        self.assertIn("--nocache_test_results", ran[1][2].split())
        soak = [args.split() for _, _, args in calls
                if "//bench/main_processor/simulation:soak_test" in args]
        self.assertEqual(len(soak), 1, out)
        self.assertIn("--test_env=TALOS_SOAK_SECONDS=48", soak[0])
        self.assertIn("--nocache_test_results", soak[0])

    # REQ-DEV-25
    def test_full_fails_naming_a_failed_lane_and_skips_lanes_after_a_failed_build(self):
        self.push_origin_main("HEAD")
        self.add_sanitizer_lane()
        status, out, _ = self.prepush("--full", "--skip-studio",
                                      STUB_LANE_FAIL="tsan")
        self.assertEqual(status, 1, out)
        self.assertIn("prepush: tsan FAILED", out)
        self.assertIn("stub: tsan failed", out)
        self.assertIn("prepush: asan ok", out)
        self.assert_cleaned_up()

        self.full_calls()
        os.remove(self.log)
        status, out, calls = self.prepush("--full", "--skip-studio",
                                          STUB_FAIL="build")
        self.assertEqual(status, 1, out)
        for step in ("rio-in-the-loop", "tsan", "asan", "soak"):
            self.assertIn(f"prepush: {step} SKIPPED (the build failed)", out)
        self.assertEqual(self.full_calls(), [], out)
        self.assertFalse([a for _, _, a in calls if "soak_test" in a], out)

    # REQ-DEV-25
    def test_more_than_twenty_commits_since_upstream_or_on_no_remote_need_full(self):
        self.add_sanitizer_lane()
        self.push_origin_main("HEAD")
        self.push_upstream("pushed")
        self.commit_many([(f"docs/{i}.md", f"docs {i}") for i in range(20)])
        status, out, _ = self.prepush()
        self.assertEqual(status, 0, out)
        self.assertNotIn("prepush: full", out)

        self.commit("docs/20.md", "docs 20")
        status, out, _ = self.prepush()
        self.assertEqual(status, 1, out)
        self.assert_reported(out, "full", "SKIPPED", "21 commits",
                             "since origin/pushed", "--full")
        self.assertIn("prepush: test ok", out)

        status, out, _ = self.prepush("--full", "--skip-studio")
        self.assertEqual(status, 0, out)

        self.git("branch", "--unset-upstream")
        status, out, _ = self.prepush()
        self.assertEqual(status, 1, out)
        self.assert_reported(out, "full", "SKIPPED", "21 commits",
                             "no branch of origin", "upstream", "--full")

        self.push_peer("feature")
        status, out, _ = self.prepush()
        self.assertEqual(status, 1, out)
        self.assert_reported(out, "full", "SKIPPED", "21 commits",
                             "no branch of origin", "--full")

    # REQ-DEV-25
    def test_a_missing_tool_fails_the_run_unless_the_commit_predates_it(self):
        self.push_fork_main("HEAD")
        self.add_gradlew()
        old = self.git("rev-parse", "HEAD").strip()
        status, out, _ = self.prepush("--full", "--skip-studio")
        self.assertEqual(status, 1, out)
        for lane in ("tsan", "asan"):
            self.assertIn(f"prepush: {lane} SKIPPED (this commit has no "
                          "tools/sanitizer_lane.sh", out)

        self.add_sanitizer_lane()
        status, out, _ = self.prepush("--ref", old, "--full", "--skip-studio")
        self.assertEqual(status, 1, out)
        self.assert_reported(out, "tsan", "SKIPPED", "tools/sanitizer_lane.sh")

        self.push_origin_main("HEAD")
        status, out, _ = self.prepush("--ref", old, "--full", "--skip-studio")
        self.assertEqual(status, 0, out)
        self.assertIn("prepush: tsan skipped", out)

        self.git("branch", "has_lints")
        self.git("checkout", "-q", "-b", "deletes_lints")
        self.git("rm", "-q", "tools/source_lints.sh")
        self.git("commit", "-qm", "delete lints")
        self.git("branch", "--set-upstream-to=has_lints")
        self.git("checkout", "-q", "-")
        status, out, _ = self.prepush("--ref", "deletes_lints")
        self.assertEqual(status, 1, out)
        self.assert_reported(out, "source-lints", "SKIPPED",
                             "tools/source_lints.sh")

        self.git("branch", "--unset-upstream", "deletes_lints")
        status, out, _ = self.prepush("--ref", "deletes_lints",
                                      "--skip-gradle", "--skip-studio")
        self.assertEqual(status, 1, out)
        self.assert_reported(out, "source-lints", "SKIPPED",
                             "tools/source_lints.sh")

        self.push_origin_main("has_lints")
        self.git("checkout", "-q", "--orphan", "unrelated")
        self.git("rm", "-q", "--cached", "tools/source_lints.sh")
        self.git("commit", "-qm", "unrelated root")
        self.git("checkout", "-q", "-f", "has_lints")
        status, out, _ = self.prepush("--ref", "unrelated", "--skip-gradle",
                                      "--skip-studio")
        self.assertEqual(status, 1, out)
        self.assert_reported(out, "source-lints", "SKIPPED",
                             "tools/source_lints.sh")

    # Deleting or omitting tools/check_robot_repo_scaffold.sh fails closed on
    # HEAD, and is skipped cleanly only on an older commit predating it.
    def test_missing_scaffold_script_fails_closed_unless_predated(self):
        self.push_origin_main("HEAD")
        self.commit("examples/robot_repo/MODULE.bazel", "robot_repo")
        self.commit("examples/wrist_repo/MODULE.bazel", "wrist_repo")
        old = self.git("rev-parse", "HEAD").strip()

        status, out, _ = self.prepush()
        self.assertEqual(status, 1, out)
        self.assert_reported(out, "scaffold-robot_repo", "SKIPPED",
                             "tools/check_robot_repo_scaffold.sh")

        self.add_scaffold_check()
        status, out, _ = self.prepush()
        self.assertEqual(status, 0, out)
        self.assertIn("prepush: scaffold-robot_repo ok", out)

        self.push_origin_main(f"{old}~2")
        status, out, _ = self.prepush("--ref", old, "--skip-gradle",
                                      "--skip-studio")
        self.assertEqual(status, 0, out)
        self.assertIn("prepush: scaffold-robot_repo skipped", out)

    # REQ-DEV-29: prepush builds and tests @talos//talOS/configuration:config_fuzz_test
    # inside both dependent repositories whenever MODULE.bazel or third_party/
    # changes, and fails the run if either dependent fails.
    def test_dependents_run_config_fuzz_test_when_module_or_third_party_changes(
            self):
        self.commit("examples/robot_repo/MODULE.bazel", "robot_repo")
        self.commit("examples/wrist_repo/MODULE.bazel", "wrist_repo")
        self.add_scaffold_check()
        self.push_upstream("pushed")

        def clear_log():
            if os.path.exists(self.log):
                os.remove(self.log)

        def dependent_calls(calls, name):
            suffix = os.sep + os.path.join("examples", name)
            return [args.split() for cwd, _, args in calls
                    if cwd.endswith(suffix)]

        self.commit("docs/note.md", "docs only")
        clear_log()
        status, out, calls = self.prepush()
        self.assertEqual(status, 0, out)
        self.assertIn("prepush: dependents not needed", out)
        self.assertEqual(dependent_calls(calls, "robot_repo"), [])
        self.assertEqual(dependent_calls(calls, "wrist_repo"), [])

        # Touching anything the dependents build from @talos runs
        # config_fuzz_test inside both dependents and the scaffold check
        # (REQ-DEV-25, REQ-DEV-30).
        for path, msg in (("MODULE.bazel", "module change"),
                          ("third_party/tomlplusplus_parser_ub.patch",
                           "toml patch change"),
                          ("studio/bridge/x.cc", "studio bridge change"),
                          ("controller_processor/rio/gradlew_runner.py",
                           "rio runner change"),
                          ("BUILD.bazel", "root package change"),
                          ("docs/REQUIREMENTS.md", "catalogue change"),
                          (".bazelignore", "ignore change"),
                          (".gitattributes", "archive attributes change")):
            with self.subTest(path=path):
                self.push_origin("HEAD", "pushed")
                self.commit(path, msg)
                clear_log()
                status, out, calls = self.prepush()
                self.assertEqual(status, 0, out)
                wt = self._worktree_dir()
                shutdown_cwds = [cwd for cwd, _, args in calls
                                 if args == "shutdown"]
                self.assertIn(wt, shutdown_cwds, calls)
                self.assertIn("prepush: scaffold-robot_repo ok", out)
                for dep in ("robot_repo", "wrist_repo"):
                    self.assertIn(f"prepush: dependent-{dep} ok", out)
                    self.assertIn(
                        os.path.join(wt, "examples", dep), shutdown_cwds, calls)
                    dep_calls = dependent_calls(calls, dep)
                    test_calls = [c for c in dep_calls if c[0] == "test"]
                    self.assertEqual(len(test_calls), 1, calls)
                    self.assertIn("//...", test_calls[0])
                    self.assertIn(
                        "@talos//talOS/configuration:config_fuzz_test",
                        test_calls[0])

        clear_log()
        status, out, _ = self.prepush(STUB_FAIL="test")
        self.assertEqual(status, 1, out)
        self.assertIn("prepush: dependent-robot_repo FAILED", out)
        self.assertIn("prepush: dependent-wrist_repo FAILED", out)
        self.assert_cleaned_up()

    # REQ-DEV-25, REQ-DEV-52: prepush path gating delegates to ci_changes.py,
    # so an unknown top-level file fails closed across dependents, gradle, and
    # rio-in-the-loop rather than being skipped by a fixed allowlist.
    def test_unknown_path_fails_closed_via_ci_changes(self):
        self.add_gradlew()
        self.commit("examples/robot_repo/MODULE.bazel", "robot_repo")
        self.add_scaffold_check()
        self.push_upstream("pushed")

        self.commit("unexpected_top_level.bin", "unknown file")
        status, out, _ = self.prepush("--skip-studio")
        self.assertEqual(status, 0, out)
        self.assertIn("prepush: dependent-robot_repo ok", out)
        self.assertIn("prepush: scaffold-robot_repo ok", out)
        self.assertTrue(self.gradle_ran(), out)
        self.assertEqual([c[1] for c in self.full_calls()], ["rio"], out)
        self.assert_cleaned_up()

    # REQ-DEV-25
    def test_full_is_refused_with_skip_gradle(self):
        status, out, calls = self.prepush("--full", "--skip-gradle")
        self.assertEqual(status, 2, out)
        self.assertIn("drop --skip-gradle", out)
        self.assertEqual(calls, [], out)

    # REQ-DEV-25
    def test_optional_steps_follow_the_checked_refs_own_upstream(self):
        self.add_gradlew()
        self.push_origin("HEAD", "feature_pushed")
        change = self.commit("talOS/hardware/x.h", "hardware")
        self.git("branch", "feature", change)
        self.git("branch", "--set-upstream-to=origin/feature_pushed",
                 "feature")
        self.push_upstream("current_pushed")
        status, out, _ = self.prepush("--ref", "feature", "--skip-studio")
        self.assertEqual(status, 0, out)
        self.assertTrue(self.gradle_ran(), out)

    # REQ-DEV-25
    def test_a_relative_tmpdir_from_a_subdirectory(self):
        self.push_origin_main("HEAD")
        cwd = os.path.join(self.repo, "src")
        status, out, calls = self.prepush(
            cwd=cwd, TMPDIR=os.path.relpath(self.tmpdir, cwd))
        self.assertEqual(status, 0, out)
        build_cwd = [c for c, _, args in calls if args.startswith("build")]
        self.assertEqual(len(build_cwd), 1, out)
        self.assertTrue(build_cwd[0].startswith(self.tmpdir + os.sep),
                        build_cwd[0])
        self.assert_cleaned_up()

    # REQ-DEV-25
    def test_refuses_to_run_from_inside_its_own_worktree(self):
        wt = self._worktree_dir()
        self.git("worktree", "add", "-q", "--detach", wt)
        status, out, calls = self.prepush(cwd=wt)
        self.assertEqual(status, 2, out)
        self.assertEqual(calls, [], out)
        self.assertTrue(os.path.isfile(os.path.join(wt, "src", "a.txt")), out)
        self.assertFalse(os.path.exists(wt + ".lock"), out)

    # REQ-DEV-25
    def test_a_lock_without_a_pid_is_held(self):
        lock = self._lock_dir()
        os.makedirs(lock)
        status, out, calls = self.prepush()
        self.assertEqual(status, 2, out)
        self.assertEqual(calls, [], out)
        self.assertTrue(os.path.isdir(lock), out)

    # REQ-DEV-25: two runs that both read a dead holder's pid must not both
    # take the lock; the retake is one at a time.
    def test_a_dead_holders_lock_is_retaken_by_one_run_only(self):
        self.push_origin_main("HEAD")
        lock = self._lock_dir()
        dead = subprocess.Popen(["true"])
        dead.wait()
        write_tree(lock, {"pid": f"{dead.pid}\n"})
        os.makedirs(lock + ".retake")
        status, out, calls = self.prepush()
        self.assertEqual(status, 2, out)
        self.assertIn("retaking", out)
        self.assertEqual(calls, [], out)
        with open(os.path.join(lock, "pid"), encoding="utf-8") as f:
            self.assertEqual(f.read(), f"{dead.pid}\n")

        os.rmdir(lock + ".retake")
        status, out, _ = self.prepush()
        self.assertEqual(status, 0, out)
        self.assert_cleaned_up()

    # REQ-DEV-25: if $lock/pid disappears or reads empty between `[ -f ]` and
    # `cat`, prepush fails closed without removing a concurrent live lock.
    def test_empty_holder_fails_closed_without_removing_concurrent_lock(self):
        lock = self._lock_dir()
        write_tree(lock, {"pid": "999999\n"})
        marker = os.path.join(lock, "concurrent_holder")
        real_cat = shutil.which("cat")
        state = os.path.join(self.tmp, "cat_tripped")
        path_env = self._wrap_tool(
            "cat",
            f'if [ "$1" = {shlex.quote(os.path.join(lock, "pid"))} ] && '
            f"[ ! -e {shlex.quote(state)} ]; then\n"
            f"  : > {shlex.quote(state)}\n"
            f"  rm -rf {shlex.quote(lock)}\n"
            f"  mkdir -p {shlex.quote(lock)}\n"
            f"  : > {shlex.quote(marker)}\n"
            "  exit 1\n"
            "fi\n"
            f'exec {shlex.quote(real_cat)} "$@"\n',
        )
        status, out, calls = self.prepush(PATH=path_env)
        self.assertEqual(status, 2, out)
        self.assertEqual(calls, [], out)
        self.assertTrue(os.path.exists(marker),
                        "concurrent holder's live lock was removed")
        self.assertFalse(os.path.exists(lock + ".retake"), out)

    # REQ-DEV-25
    def test_leaves_other_worktrees_registered(self):
        self.push_origin_main("HEAD")
        other = os.path.join(self.tmp, "other")
        self.git("worktree", "add", "-q", "--detach", other)
        os.rename(other, other + ".away")
        status, out, _ = self.prepush()
        self.assertEqual(status, 0, out)
        self.assertIn(other, self.worktree_paths())
        os.rename(other + ".away", other)

    # REQ-DEV-25: checkout-unchanged must fail closed when `git status` errors.
    def test_checkout_unchanged_fails_closed_when_git_status_errors(self):
        self.push_origin_main("HEAD")
        real_git = shutil.which("git")
        path_env = self._wrap_tool(
            "git",
            'if [ "$1" = status ] && [ "$2" = --porcelain ] && '
            '[ "$3" = --untracked-files=all ]; then\n'
            '  echo "fatal: broken index" >&2\n'
            "  exit 128\n"
            "fi\n"
            f'exec {shlex.quote(real_git)} "$@"\n',
        )
        status, out, _ = self.prepush(PATH=path_env)
        self.assertEqual(status, 1, out)
        self.assertIn("prepush: checkout-unchanged FAILED", out)

    # REQ-DEV-25: each dependent workspace is guarded individually and only
    # started dependents receive bazel shutdown before worktree removal.
    def test_missing_wrist_repo_is_guarded_and_present_dependent_shuts_down(self):
        self.push_origin_main("HEAD")
        self.commit("examples/robot_repo/MODULE.bazel", "robot_repo")
        self.add_scaffold_check()
        status, out, calls = self.prepush()
        self.assertEqual(status, 0, out)
        self.assertIn("prepush: dependent-robot_repo ok", out)
        self.assertIn(
            "prepush: dependent-wrist_repo not needed (this commit has no "
            "examples/wrist_repo)", out)
        wt = self._worktree_dir()
        shutdown_cwds = [cwd for cwd, _, args in calls if args == "shutdown"]
        self.assertIn(wt, shutdown_cwds, calls)
        self.assertIn(os.path.join(wt, "examples", "robot_repo"),
                      shutdown_cwds, calls)
        self.assertNotIn(os.path.join(wt, "examples", "wrist_repo"),
                         shutdown_cwds, calls)
        self.assert_cleaned_up()

    # REQ-DEV-25: a failure while writing $lock/pid cleans up the empty lock
    # directory immediately so future runs are not permanently wedged.
    def test_write_pid_failure_cleans_up_lock_directory(self):
        self.push_origin_main("HEAD")
        lock = self._lock_dir()
        real_mv = shutil.which("mv")
        path_env = self._wrap_tool(
            "mv",
            'for a in "$@"; do\n'
            f'  if [ "$a" = {shlex.quote(os.path.join(lock, "pid"))} ]; then\n'
            "    exit 1\n"
            "  fi\n"
            "done\n"
            f'exec {shlex.quote(real_mv)} "$@"\n',
        )
        status, out, calls = self.prepush(PATH=path_env)
        self.assertEqual(status, 2, out)
        self.assertIn("cannot write", out)
        self.assertEqual(calls, [], out)
        self.assertFalse(os.path.exists(lock), "empty lock directory leaked")

        status, out, _ = self.prepush()
        self.assertEqual(status, 0, out)
        self.assert_cleaned_up()

    # REQ-DEV-25: SIGHUP mid-run triggers cleanup of both $lock and $wt.
    def test_sighup_mid_run_cleans_up_lock_and_worktree(self):
        ready_fifo = os.path.join(self.tmp, "prepush_ready.fifo")
        hold_fifo = os.path.join(self.tmp, "prepush_hold.fifo")
        os.mkfifo(ready_fifo)
        os.mkfifo(hold_fifo)
        env = dict(
            self.env,
            STUB_BUILD_READY_FIFO=ready_fifo,
            STUB_BUILD_HOLD_FIFO=hold_fifo,
        )
        proc = subprocess.Popen(
            ["bash", self.script, "--skip-gradle", "--skip-studio"],
            cwd=self.repo, env=env,
            stdout=subprocess.PIPE, stderr=subprocess.PIPE,
            text=True, start_new_session=True,
        )
        try:
            with open(ready_fifo, encoding="utf-8") as f:
                self.assertEqual(f.read().strip(), "ready")
            os.killpg(proc.pid, signal.SIGHUP)
            out, err = proc.communicate(timeout=30)
        finally:
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait()
        self.assertEqual(proc.returncode, 129, out + err)
        self.assert_cleaned_up()

    # REQ-DEV-25: CDPATH set in the environment must not corrupt captured cd
    # paths in prepush.sh.
    def test_cdpath_does_not_break_directory_resolution(self):
        self.push_origin_main("HEAD")
        cwd = os.path.join(self.repo, "src")
        status, out, _ = self.prepush(
            cwd=cwd,
            TMPDIR=os.path.relpath(self.tmpdir, cwd),
            CDPATH=self.tmp,
        )
        self.assertEqual(status, 0, out)
        self.assert_cleaned_up()

    # REQ-DEV-25: buildifier checks changed Starlark files with CI's flags,
    # fails on lint/format violations, reports NOT RUN when absent, and fails
    # when absent under --require-buildifier.
    def test_buildifier_checks_changed_starlark_and_handles_absence(self):
        self.push_origin_main("HEAD")
        self.commit("talOS/foo/BUILD", "# build\n")
        status, out, _ = self.prepush()
        self.assertEqual(status, 0, out)
        self.assertIn("prepush: buildifier ok", out)
        calls = self.buildifier_calls()
        self.assertEqual(len(calls), 1, calls)
        cwd, mode, args = calls[0]
        self.assertTrue(cwd.startswith(self.tmpdir + os.sep), cwd)
        self.assertEqual(mode, "read-only", out)
        self.assertEqual(
            args.split(), ["--mode=check", "--lint=warn", "talOS/foo/BUILD"])

        status, out, _ = self.prepush(STUB_BUILDIFIER="4")
        self.assertEqual(status, 1, out)
        self.assertIn("prepush: buildifier FAILED", out)
        self.assertIn("stub: buildifier exited 4", out)
        self.assertIn("prepush: test ok", out)

        # Remove buildifier from PATH by shadowing with a clean bin dir holding
        # only the other stubs plus system utilities (excluding any buildifier).
        no_buildifier = FakeBinDir()
        self.addCleanup(no_buildifier.close)
        for name in ("bazel", "python3", "unshare", "pnpm"):
            os.symlink(os.path.join(str(self._bin.path), name),
                       os.path.join(str(no_buildifier.path), name))
        sys_dirs = [
            d for d in os.environ.get("PATH", "").split(os.pathsep)
            if d and not os.path.exists(os.path.join(d, "buildifier"))
        ]
        no_bf_path = os.pathsep.join([str(no_buildifier.path), *sys_dirs])

        status, out, _ = self.prepush(PATH=no_bf_path)
        self.assertEqual(status, 0, out)
        self.assert_reported(out, "buildifier", "NOT RUN", "not in PATH")

        status, out, _ = self.prepush(
            "--skip-gradle", "--skip-studio", "--require-buildifier",
            PATH=no_bf_path)
        self.assertEqual(status, 1, out)
        self.assert_reported(out, "buildifier", "SKIPPED",
                             "--require-buildifier")
        self.assert_cleaned_up()

    # REQ-DEV-25: checked-in studio/src/generated bindings must match
    # bazel-bin/studio/src/generated after build, matching CI's linux job.
    def test_studio_generated_freshness_matches_ci_diff(self):
        self.push_origin_main("HEAD")
        self.commit("studio/src/generated/frame.ts", "export const v = 1;")
        self.commit(".gitignore", "bazel-*\n")

        fresh = os.path.join(self.tmp, "studio_gen_fresh")
        write_tree(fresh, {"frame.ts": "export const v = 1;\n"})
        status, out, _ = self.prepush(STUB_STUDIO_GENERATED=fresh)
        self.assertEqual(status, 0, out)
        self.assertIn("prepush: studio-generated ok", out)

        stale = os.path.join(self.tmp, "studio_gen_stale")
        write_tree(stale, {"frame.ts": "export const v = 2;\n"})
        status, out, _ = self.prepush(STUB_STUDIO_GENERATED=stale)
        self.assertEqual(status, 1, out)
        self.assertIn("prepush: studio-generated FAILED", out)

        status, out, _ = self.prepush(STUB_FAIL="build")
        self.assertEqual(status, 1, out)
        self.assert_reported(out, "studio-generated", "SKIPPED", "build failed")
        self.assert_cleaned_up()


if __name__ == "__main__":
    unittest.main(testLoader=sharded_test_loader.bazel_test_loader())
