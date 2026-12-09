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

DEPFILE = "x.o: x.cc /usr/include/stdio.h\n"


def put(path, text, mode=None):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        f.write(text)
    if mode is not None:
        os.chmod(path, mode)


class PrepushTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        r = runfiles.Create()
        cls.script = r.Rlocation("_main/tools/prepush.sh")
        tmpl = tempfile.TemporaryDirectory()
        cls.addClassCleanup(tmpl.cleanup)
        tmpl_root = os.path.realpath(tmpl.name)

        # Shared stub binaries, parameterized per test through STUB_* env vars.
        # Each bazel call records its working directory, its arguments, and
        # whether the tracked file is writable there; a build writes the `.d`
        # files under STUB_BUILT to STUB_OUT_PATH; STUB_FAIL fails that
        # subcommand.
        cls._bin_dir = os.path.join(tmpl_root, "bin")
        put(os.path.join(cls._bin_dir, "bazel"),
            "#!/bin/sh\n"
            'if [ -w src/a.txt ]; then mode=writable; else mode=read-only; fi\n'
            'echo "$PWD|$mode|$*" >> "$STUB_BAZEL_LOG"\n'
            'if [ "$1" = build ] && [ -n "${STUB_BUILD_READY_FIFO:-}" ]; then\n'
            '  echo ready > "$STUB_BUILD_READY_FIFO"\n'
            '  exec cat "$STUB_BUILD_HOLD_FIFO"\n'
            'fi\n'
            '[ "$1" = info ] && echo "$STUB_OUT_PATH"\n'
            '[ "$1" = build ] && mkdir -p "$STUB_OUT_PATH" &&'
            ' cp -R "$STUB_BUILT"/. "$STUB_OUT_PATH"/\n'
            '[ "$1" = "${STUB_FAIL:-}" ] && { echo "stub: $1 failed"; exit 1; }\n'
            "exit 0\n",
            0o755)
        # The host's `python3`, as anything prepush or a tool it calls
        # starts by that name finds it: each run is recorded in
        # STUB_HOST_PYTHON_LOG, then handed to this test's own interpreter,
        # so no case depends on the host's (macOS's is 3.9, without
        # tomllib).
        put(os.path.join(cls._bin_dir, "python3"),
            "#!/bin/sh\n"
            'echo "$*" >> "$STUB_HOST_PYTHON_LOG"\n'
            f"exec {shlex.quote(sys.executable)} \"$@\"\n",
            0o755)
        # The network-namespace probe: STUB_NETNS=no refuses it.
        put(os.path.join(cls._bin_dir, "unshare"),
            '#!/bin/sh\n[ "${STUB_NETNS:-yes}" = yes ]\n', 0o755)
        # pnpm: records each run; STUB_PNPM_INSTALL=fail fails an install,
        # and a build appends to the file STUB_PNPM_TOUCH names (relative to
        # studio/), as a build regenerating a tracked file would.
        put(os.path.join(cls._bin_dir, "pnpm"),
            '#!/bin/sh\necho "$*" >> "$STUB_PNPM_LOG"\n'
            '[ "$1" = install ] && [ "${STUB_PNPM_INSTALL:-}" = fail ] && exit 1\n'
            'if [ "$1" = build ] && [ -n "${STUB_PNPM_TOUCH:-}" ]; then\n'
            '  chmod u+w "$STUB_PNPM_TOUCH" && echo changed >> "$STUB_PNPM_TOUCH"\n'
            'fi\n'
            "exit 0\n",
            0o755)

        # Template repository initialized once and copied per test to avoid
        # repeating `git init` + `git add` + initial `git commit` for every
        # test method.
        cls._template_repo = os.path.join(tmpl_root, "repo")
        put(os.path.join(cls._template_repo, "src", "a.txt"), "a\n")
        put(os.path.join(cls._template_repo, "MODULE.bazel.lock"), "{}\n")
        # The commit's own tools prepush runs; a commit without one fails
        # the run. The RoboRIO-in-the-loop stub records each run in
        # STUB_FULL_LOG (full_calls()).
        put(os.path.join(cls._template_repo, "tools", "source_lints.sh"),
            "#!/bin/sh\nexit 0\n", 0o755)
        # The real commissioning check, which prepush runs itself when no
        # base reaches source_lints.sh.
        for rel_tool in (
            "check_commissioning.py",
            "commissioning/__init__.py",
            "commissioning/evaluator.py",
            "commissioning/git_stream.py",
            "commissioning/reach.py",
            "commissioning/toml_guard.py",
        ):
            dest = os.path.join(cls._template_repo, "tools", rel_tool)
            os.makedirs(os.path.dirname(dest), exist_ok=True)
            shutil.copy(r.Rlocation(f"_main/tools/{rel_tool}"), dest)
        # format.sh and tidy.sh record their working directory, whether the
        # tracked file is writable there, and their arguments in
        # STUB_CLANG_LOG; STUB_FORMAT and STUB_TIDY are their exit codes,
        # and tidy's 3 prints tidy.sh's own reason it cannot run.
        for tool, var in (("format", "STUB_FORMAT"), ("tidy", "STUB_TIDY")):
            put(os.path.join(cls._template_repo, "tools", f"{tool}.sh"),
                "#!/bin/sh\n"
                'if [ -w src/a.txt ]; then mode=writable; else mode=read-only; fi\n'
                f'echo "$PWD|$mode|{tool} $*" >> "$STUB_CLANG_LOG"\n'
                f'status="${{{var}:-0}}"\n'
                '[ "$status" = 3 ] && {\n'
                '  echo "tidy: cannot run here: clang 18 cannot parse this'
                ' host\'s C++ standard library:" >&2\n'
                '  echo "  bits/atomic_wait.h:1:1: error: x" >&2; }\n'
                f'[ "$status" = 0 ] || echo "stub: {tool} exited $status"\n'
                'exit "$status"\n', 0o755)
        put(os.path.join(cls._template_repo, "tools",
                         "test_rio_in_the_loop.py"),
            "import os, sys\n"
            "with open(os.environ['STUB_FULL_LOG'], 'a', encoding='utf-8') as f:\n"
            "    f.write('|'.join([os.getcwd(), 'rio', *sys.argv[1:]]) + '\\n')\n"
            "if 'STUB_RIO_NS_LOG' in os.environ:\n"
            "    with open(os.environ['STUB_RIO_NS_LOG'], 'a', encoding='utf-8') as f:\n"
            "        f.write(os.environ.get('TALOS_SHM_NAMESPACE', '') + '\\n')\n")
        git_env = {k: v for k, v in os.environ.items()
                   if not k.startswith("GIT_")}
        git_env.update(
            HOME=tmpl_root, GIT_CONFIG_GLOBAL=os.devnull,
            GIT_CONFIG_NOSYSTEM="1", GIT_AUTHOR_NAME="t",
            GIT_AUTHOR_EMAIL="t@example.com", GIT_COMMITTER_NAME="t",
            GIT_COMMITTER_EMAIL="t@example.com")
        # Disable git auto-gc / background maintenance in the template repo
        # (and every copy) so git never creates/removes .git/objects/
        # maintenance.lock asynchronously while setUp copies the tree.
        for args in (["init", "-q", "--template="],
                     ["config", "gc.auto", "0"],
                     ["config", "maintenance.auto", "false"],
                     ["add", "."],
                     ["commit", "-qm", "one"]):
            subprocess.run(
                ["git", "-c", "gc.auto=0", "-c", "maintenance.auto=false", *args],
                cwd=cls._template_repo, env=git_env,
                capture_output=True, text=True, check=True)

    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.tmp = os.path.realpath(tmp.name)
        self.repo = os.path.join(self.tmp, "repo")
        shutil.copytree(self._template_repo, self.repo)
        self.tmpdir = os.path.join(self.tmp, "tmp")
        os.makedirs(self.tmpdir)
        self.log = os.path.join(self.tmp, "bazel_calls")
        self.out_path = os.path.join(self.tmp, "bazel-out")
        # What the stub's build writes under the output path.
        self.built = os.path.join(self.tmp, "built")
        put(os.path.join(self.built, "x.d"), DEPFILE)
        self.pnpm_log = os.path.join(self.tmp, "pnpm_calls")
        self.full_log = os.path.join(self.tmp, "full_calls")
        self.rio_ns_log = os.path.join(self.tmp, "rio_namespaces")
        self.clang_log = os.path.join(self.tmp, "clang_calls")
        self.host_python_log = os.path.join(self.tmp, "host_python_calls")

        self.env = {k: v for k, v in os.environ.items()
                    if not k.startswith("GIT_")
                    and k != "TALOS_ROBOT_REPOSITORY"}
        self.env.update(
            PATH=self._bin_dir + os.pathsep + os.environ.get("PATH", ""),
            TMPDIR=self.tmpdir, HOME=self.tmp, GIT_CONFIG_GLOBAL=os.devnull,
            GIT_CONFIG_NOSYSTEM="1", GIT_AUTHOR_NAME="t",
            GIT_AUTHOR_EMAIL="t@example.com", GIT_COMMITTER_NAME="t",
            GIT_COMMITTER_EMAIL="t@example.com",
            STUB_BAZEL_LOG=self.log, STUB_OUT_PATH=self.out_path,
            STUB_BUILT=self.built, STUB_PNPM_LOG=self.pnpm_log,
            STUB_CLANG_LOG=self.clang_log, STUB_FULL_LOG=self.full_log,
            STUB_RIO_NS_LOG=self.rio_ns_log,
            STUB_HOST_PYTHON_LOG=self.host_python_log,
            # prepush's Python tools run under the interpreter Bazel gave
            # this test, as source_lints_test's lints do.
            TALOS_PYTHON=sys.executable)

    def git(self, *args):
        return subprocess.run(["git", *args], cwd=self.repo, env=self.env,
                              capture_output=True, text=True,
                              check=True).stdout

    def prepush(self, *args, cwd=None, **env):
        proc = subprocess.run(
            ["bash", self.script, *(args or ("--skip-gradle", "--skip-studio"))],
            cwd=cwd or self.repo, env=dict(self.env, **env),
            capture_output=True, text=True, timeout=60)
        calls = []
        if os.path.exists(self.log):
            with open(self.log, encoding="utf-8") as f:
                calls = [line.rstrip("\n").split("|", 2) for line in f]
        return proc.returncode, proc.stdout + proc.stderr, calls

    def commit(self, path, message):
        """Commits a new file at `path` (relative to the repository)."""
        put(os.path.join(self.repo, path), message + "\n")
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
        """Commits a stub gradlew that records each run in self.gradle_log."""
        self.gradle_log = os.path.join(self.tmp, "gradle_calls")
        path = "controller_processor/rio/gradlew"
        put(os.path.join(self.repo, path),
            f'#!/bin/sh\necho "$*" >> {shlex.quote(self.gradle_log)}\n',
            0o755)
        self.git("add", path)
        self.git("commit", "-qm", "gradlew")

    def gradle_ran(self):
        ran = os.path.exists(self.gradle_log)
        if ran:
            os.remove(self.gradle_log)
        return ran

    def add_sanitizer_lane(self):
        """Commits a stub sanitizer lane script that records each run in
        self.full_log; STUB_LANE_FAIL fails that lane."""
        put(os.path.join(self.repo, "tools", "sanitizer_lane.sh"),
            f'#!/bin/sh\necho "$PWD|lane|$*" >> {shlex.quote(self.full_log)}\n'
            '[ "$1" = "${STUB_LANE_FAIL:-}" ] && { echo "stub: $1 failed"; exit 1; }\n'
            "exit 0\n", 0o755)
        self.git("add", "tools")
        self.git("commit", "-qm", "sanitizer lane")

    def push_origin_main(self, ref):
        """Points origin/main, in a bare remote made on first use, at ref.

        A test not about a missing origin/main starts with it, as a clone
        does: with no remote-tracking branch of origin, prepush's commissioning
        step cannot tell which commits are new and fails."""
        self.push_origin(ref, "main")

    def push_fork_main(self, ref):
        """Points origin/fork_main, a branch of origin other than main (a
        fork's clone, whose origin has no main), at ref: no origin/main,
        and still the commits on no branch of origin are known."""
        self.push_origin(ref, "fork_main")

    def push_origin(self, ref, branch):
        """Points origin/<branch>, in a bare remote made on first use, at
        ref."""
        remote = os.path.join(self.tmp, "remote.git")
        if not os.path.exists(remote):
            self.git("init", "-q", "--bare", remote)
            self.git("remote", "add", "origin", remote)
        self.git("push", "-q", "-f", "origin", f"{ref}:refs/heads/{branch}")
        self.git("fetch", "-q", "origin")

    def push_upstream(self, branch, ref="HEAD"):
        """Pushes ref to origin's branch and makes origin/<branch> the
        checked-out branch's upstream."""
        self.push_origin(ref, branch)
        self.git("branch", f"--set-upstream-to=origin/{branch}")

    def push_peer(self, branch):
        """Pushes HEAD to branch of `mac`, a peer's remote (not origin),
        and makes mac/<branch> the checked branch's upstream."""
        remote = os.path.join(self.tmp, "mac.git")
        if not os.path.exists(remote):
            self.git("init", "-q", "--bare", remote)
            self.git("remote", "add", "mac", remote)
        self.git("push", "-q", "-f", "mac", f"HEAD:refs/heads/{branch}")
        self.git("fetch", "-q", "mac")
        self.git("branch", f"--set-upstream-to=mac/{branch}")

    def full_calls(self):
        """The runs the rio and lane stubs recorded since the last call."""
        if not os.path.exists(self.full_log):
            return []
        with open(self.full_log, encoding="utf-8") as f:
            calls = [line.rstrip("\n").split("|") for line in f]
        os.remove(self.full_log)
        return calls

    def worktree_paths(self):
        return [line.split(" ", 1)[1]
                for line in self.git("worktree", "list", "--porcelain")
                .splitlines() if line.startswith("worktree ")]

    def assert_reported(self, out, step, status, *tokens):
        """The run reported `step` with `status` on one line that names each
        of `tokens`: what a reader acts on, not the sentence around it."""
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

    # REQ-DEV-32: set but empty, as `TALOS_ROBOT_REPOSITORY="$MISSPELT"`
    # passes it, the run fails the step rather than skipping it or checking
    # the directory prepush was started in.
    def test_robot_repository_set_empty_fails_the_step(self):
        self.push_origin_main("HEAD")
        code, out, _ = self.prepush(TALOS_ROBOT_REPOSITORY="")
        self.assertEqual(code, 1, out)
        self.assert_reported(out, "robot-repository", "FAILED",
                             "TALOS_ROBOT_REPOSITORY", "''")
        self.assertNotIn("prepush: robot-repository skipped", out)
        self.assertIn("prepush: test ok", out)
        self.assert_cleaned_up()

    # REQ-DEV-32: set to a directory, the run checks that robot repository
    # with the commit's own tools/check_robot_repository.sh (its build and
    # test in a copy, against the worktree's talOS) and fails the step when
    # the check refuses it: a repository whose MODULE.bazel has no
    # bazel_dep(name = "talos") would never read this talOS.
    def test_robot_repository_directory_runs_its_check(self):
        self.push_origin_main("HEAD")
        r = runfiles.Create()
        for name in ("check_robot_repository.sh", "check_copy_lock.sh"):
            shutil.copy(r.Rlocation(f"_main/tools/{name}"),
                        os.path.join(self.repo, "tools", name))
        self.git("add", "tools")
        self.git("commit", "-qm", "robot check")
        robot = os.path.join(self.tmp, "robot")
        copy = os.path.join(self.tmpdir, f"talos-robot-check-{os.getuid()}")
        for depends in (True, False):
            with self.subTest(depends_on_talos=depends):
                if os.path.exists(self.log):
                    os.remove(self.log)
                shutil.rmtree(robot, ignore_errors=True)
                put(os.path.join(robot, "MODULE.bazel"),
                    'module(name = "robot")\n' +
                    ('bazel_dep(name = "talos", version = "0.0.0")\n'
                     if depends else ""))
                put(os.path.join(robot, "BUILD"), "")
                for args in (["init", "-q"], ["add", "."],
                             ["commit", "-qm", "robot"]):
                    subprocess.run(["git", *args], cwd=robot, env=self.env,
                                   capture_output=True, check=True)
                code, out, calls = self.prepush(TALOS_ROBOT_REPOSITORY=robot)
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
                    self.assertIn(
                        "has no bazel_dep(name = \"talos\")", out)
                    self.assertEqual(robot_calls, [], out)
                self.assertIn("prepush: test ok", out)
                self.assert_cleaned_up()

    # REQ-DEV-25
    def test_a_failing_step_fails_the_run_naming_it(self):
        self.push_origin_main("HEAD")
        put(os.path.join(self.built, "y.d"),
            "y.o: y.cc /usr/include/toml++/toml.hpp\n")
        status, out, _ = self.prepush(STUB_FAIL="test")
        self.assertNotEqual(status, 0, out)
        self.assertIn("prepush: host-includes FAILED", out)
        self.assertIn("y.cc: /usr/include/toml++/toml.hpp", out)
        self.assertIn("prepush: test FAILED", out)
        self.assertIn("prepush: build ok", out)
        self.assert_cleaned_up()

    # REQ-DEV-25
    def test_a_failing_source_lint_fails_the_run(self):
        # CI's lint job runs tools/source_lints.sh; a pushed commit whose
        # lint failed there passed a prepush that never ran it.
        self.push_origin_main("HEAD")
        path = "tools/source_lints.sh"
        put(os.path.join(self.repo, path),
            '#!/bin/sh\n[ -w src/a.txt ] && echo "lint: writable"\n'
            'echo "lint: node-matrix FAILED"; exit 1\n', 0o755)
        self.git("add", path)
        self.git("commit", "-qm", "lints")
        status, out, _ = self.prepush()
        self.assertEqual(status, 1, out)
        self.assertIn("prepush: source-lints FAILED", out)
        self.assertIn("lint: node-matrix FAILED", out)
        self.assertNotIn("lint: writable", out)
        self.assertIn("prepush: build ok", out)
        self.assert_cleaned_up()

    def clang_calls(self):
        """The format.sh and tidy.sh runs recorded since the last call."""
        if not os.path.exists(self.clang_log):
            return []
        with open(self.clang_log, encoding="utf-8") as f:
            calls = [line.rstrip("\n").split("|", 2) for line in f]
        os.remove(self.clang_log)
        return calls

    # REQ-DEV-25: CI's clang-format job failed on a pushed commit that
    # prepush had passed, since prepush never ran clang-format.
    def test_format_checks_the_branch_against_main_and_fails_the_run(self):
        remote = os.path.join(self.tmp, "remote.git")
        self.git("init", "-q", "--bare", remote)
        self.git("remote", "add", "origin", remote)
        self.git("push", "-q", "origin", "HEAD:refs/heads/main")
        self.git("fetch", "-q", "origin")
        main = self.git("rev-parse", "origin/main").strip()
        self.commit("talOS/x.cc", "source")
        status, out, _ = self.prepush()
        self.assertEqual(status, 0, out)
        self.assertIn("prepush: format ok", out)
        ran = {args.split()[0]: (cwd, mode, args.split()[1:])
               for cwd, mode, args in self.clang_calls()}
        for tool in ("format", "tidy"):
            cwd, mode, args = ran[tool]
            self.assertTrue(cwd.startswith(self.tmpdir + os.sep), cwd)
            self.assertEqual(mode, "read-only", out)
        self.assertEqual(ran["format"][2], ["--check", "--base", main], out)
        self.assertEqual(ran["tidy"][2], ["--base", main], out)

        # Unformatted files (1), and clang-format-18 missing or not
        # installable (format.sh's 2), both fail the run.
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

    # REQ-DEV-33, RULES.md 4: a clone with no origin/main and no upstream
    # (a fork's origin without main, a detached worktree) gives
    # source_lints.sh no base, so its commissioning lint does not run;
    # prepush itself judges the commits on no branch of origin, and with
    # no remote-tracking branch of origin fails naming why.
    def test_commissioning_is_judged_without_origin_main_or_upstream(self):
        config = "bench/main_processor/configuration/robot.toml"
        self.commit(config, "[robot]\ncommissioned = false")
        status, out, _ = self.prepush()
        self.assertEqual(status, 1, out)
        self.assertIn("prepush: commissioning FAILED", out)
        self.assertIn("no remote-tracking branch of origin", out)

        # The config is on the fork's branch; a clean commit after it
        # passes.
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

    # REQ-DEV-33, RULES.md 4: a branch whose upstream is a peer's remote
    # (one that has met no CI) is judged as one with no upstream: only a
    # branch of origin excuses a commit, and with no remote-tracking branch
    # of origin the step fails rather than being skipped.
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
        # The peer's branch holds every commit, and still the optional
        # steps run as for a branch with no upstream.
        self.assertTrue(self.gradle_ran(), out)
        self.assert_cleaned_up()

    # REQ-DEV-33, RULES.md 4: the commissioning step runs under
    # $TALOS_PYTHON when set, else `python3`, as the source lints do; an
    # interpreter that cannot run the check (one older than 3.11, as
    # macOS's python3) fails the step and the run, never skips it.
    def test_commissioning_runs_under_talos_python_and_fails_closed(self):
        self.push_fork_main("HEAD")
        too_old = os.path.join(self.tmp, "old_python")
        put(too_old,
            "#!/bin/sh\n"
            'case "$1" in *check_commissioning.py)\n'
            '  echo "check_commissioning: needs Python 3.11 or later'
            ' (tomllib)" >&2; exit 2;;\n'
            "esac\n"
            f"exec {shlex.quote(sys.executable)} \"$@\"\n",
            0o755)
        status, out, _ = self.prepush(TALOS_PYTHON=too_old)
        self.assertEqual(status, 1, out)
        self.assertIn("prepush: commissioning FAILED", out)
        self.assertIn("needs Python 3.11 or later", out)
        self.assertFalse(os.path.exists(self.host_python_log), out)
        self.assert_cleaned_up()

        env = dict(self.env)
        del env["TALOS_PYTHON"]
        proc = subprocess.run(
            ["bash", self.script, "--skip-gradle", "--skip-studio"],
            cwd=self.repo, env=env, capture_output=True, text=True,
            timeout=60)
        out = proc.stdout + proc.stderr
        self.assertEqual(proc.returncode, 0, out)
        self.assertIn("prepush: commissioning ok", out)
        with open(self.host_python_log, encoding="utf-8") as f:
            self.assertIn("tools/check_commissioning.py --unpushed",
                          f.read(), out)

    # REQ-DEV-25: tidy.sh cannot run where clang 18 cannot parse the host's
    # standard library (exit 3); prepush says so instead of nothing, and
    # findings fail the run.
    def test_tidy_findings_fail_and_a_host_it_cannot_run_on_is_named(self):
        self.push_origin_main("HEAD")
        status, out, _ = self.prepush(STUB_TIDY="3")
        self.assertEqual(status, 0, out)
        self.assert_reported(out, "tidy", "NOT RUN", "clang 18")

        # Findings (1), and a tool error such as a compilation database
        # bazel failed to make (2), fail the run.
        for code in ("1", "2"):
            status, out, _ = self.prepush(STUB_TIDY=code)
            self.assertEqual(status, 1, out)
            self.assertIn("prepush: tidy FAILED", out)
            self.assertIn(f"stub: tidy exited {code}", out)

        # Tidy reads the build's generated headers.
        self.clang_calls()
        status, out, _ = self.prepush(STUB_FAIL="build")
        self.assertEqual(status, 1, out)
        self.assert_reported(out, "tidy", "SKIPPED", "build failed")
        self.assertEqual([a.split()[0] for _, _, a in self.clang_calls()],
                         ["format"], out)
        self.assert_cleaned_up()

    # REQ-DEV-25
    def test_host_includes_reads_only_this_builds_depfiles(self):
        # A `.d` file an earlier run left in the reused output base, for a
        # target this commit no longer has.
        self.push_origin_main("HEAD")
        put(os.path.join(self.out_path, "gone.d"),
            "gone.o: gone.cc /usr/include/toml++/toml.hpp\n")
        status, out, _ = self.prepush()
        self.assertEqual(status, 0, out)
        self.assertIn("prepush: host-includes ok", out)


    # REQ-DEV-25
    def test_tests_require_network_namespaces_where_the_host_allows(self):
        # CI's Linux job allows them and sets TALOS_REQUIRE_NETNS=1, so
        # udp_address_change_test fails rather than skips there.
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
        put(os.path.join(self.repo, "studio", "node_modules", "m"), "\n")
        self.push_upstream("pushed")
        self.commit("studio/pnpm-lock.yaml", "lockfile")
        status, out, _ = self.prepush("--skip-gradle",
                                      STUB_PNPM_INSTALL="fail")
        self.assertEqual(status, 1, out)
        self.assertIn("prepush: studio SKIPPED", out)
        with open(self.pnpm_log, encoding="utf-8") as f:
            self.assertEqual([line.split()[0] for line in f], ["install"])

    # REQ-DEV-25: on a branch without an upstream, studio reuses the checkout's
    # node_modules when its recorded .pnpm/lock.yaml matches the committed
    # pnpm-lock.yaml, and refuses stale node_modules whose recorded lockfile
    # differs.
    def test_studio_reuses_modules_only_when_recorded_lockfile_matches(self):
        self.push_origin_main("HEAD")
        self.commit("studio/pnpm-lock.yaml", "lockfile-v1")
        put(os.path.join(self.repo, "studio", "node_modules", ".pnpm",
                         "lock.yaml"), "lockfile-v1\n")
        status, out, _ = self.prepush("--skip-gradle",
                                      STUB_PNPM_INSTALL="fail")
        self.assertEqual(status, 0, out)
        self.assertIn("prepush: studio-test ok", out)
        self.assertIn("prepush: studio-build ok", out)
        with open(self.pnpm_log, encoding="utf-8") as f:
            self.assertEqual([line.split()[0] for line in f],
                             ["test", "build"])

        # Stale node_modules recorded an older lockfile: must not symlink.
        os.remove(self.pnpm_log)
        put(os.path.join(self.repo, "studio", "node_modules", ".pnpm",
                         "lock.yaml"), "lockfile-old\n")
        status, out, _ = self.prepush("--skip-gradle",
                                      STUB_PNPM_INSTALL="fail")
        self.assertEqual(status, 1, out)
        self.assertIn("prepush: studio SKIPPED", out)
        with open(self.pnpm_log, encoding="utf-8") as f:
            self.assertEqual([line.split()[0] for line in f], ["install"])

    # REQ-DEV-25: a Studio step that rewrites a tracked file (generated
    # bindings, the lockfile) fails the run naming the file: CI checks out
    # the commit, not what the step left.
    def test_a_studio_step_that_changes_the_checkout_fails_the_run(self):
        self.push_origin_main("HEAD")
        self.commit("studio/pnpm-lock.yaml", "lockfile-v1")
        put(os.path.join(self.repo, "studio", "node_modules", ".pnpm",
                         "lock.yaml"), "lockfile-v1\n")
        status, out, _ = self.prepush("--skip-gradle",
                                      STUB_PNPM_TOUCH="pnpm-lock.yaml")
        self.assertEqual(status, 1, out)
        self.assertIn("prepush: studio-build ok", out)
        self.assertIn("prepush: checkout-unchanged FAILED", out)
        self.assertIn("  |  M studio/pnpm-lock.yaml", out)
        self.assert_cleaned_up()

    # REQ-DEV-25: an unpushed branch with no upstream falls back to the merge
    # base with origin/main for optional steps, and still runs everything when
    # origin/main is absent.
    def test_optional_steps_fall_back_to_origin_main_without_upstream(self):
        self.add_gradlew()
        self.commit("studio/pnpm-lock.yaml", "lockfile-v1")
        put(os.path.join(self.repo, "studio", "node_modules", ".pnpm",
                         "lock.yaml"), "lockfile-v1\n")

        # Neither upstream nor origin/main: every optional step runs.
        self.push_fork_main("HEAD")
        self.commit("docs/before_remote.md", "docs before remote")
        status, out, _ = self.prepush("--ref", "HEAD",
                                      STUB_PNPM_INSTALL="fail")
        self.assertEqual(status, 0, out)
        self.assertTrue(self.gradle_ran(), out)
        self.assertEqual([c[1] for c in self.full_calls()], ["rio"], out)
        with open(self.pnpm_log, encoding="utf-8") as f:
            self.assertEqual([line.split()[0] for line in f],
                             ["test", "build"])
        os.remove(self.pnpm_log)

        # With origin/main present and no upstream, a doc-only change skips
        # gradle, rio-in-the-loop and studio.
        self.push_origin_main("HEAD")
        self.commit("docs/only_docs.md", "docs only")
        status, out, _ = self.prepush("--ref", "HEAD")
        self.assertEqual(status, 0, out)
        self.assertFalse(self.gradle_ran(), out)
        self.assertEqual(self.full_calls(), [], out)
        self.assertFalse(os.path.exists(self.pnpm_log), out)
        self.assert_reported(out, "gradle", "not needed")
        self.assert_reported(out, "studio", "not needed")

        # Touching talOS/ runs gradle and rio-in-the-loop, still skips studio.
        self.commit("talOS/x.h", "talos header")
        status, out, _ = self.prepush("--ref", "HEAD")
        self.assertEqual(status, 0, out)
        self.assertTrue(self.gradle_ran(), out)
        self.assertEqual([c[1] for c in self.full_calls()], ["rio"], out)
        self.assertFalse(os.path.exists(self.pnpm_log), out)

        # Touching studio/ runs studio too.
        self.commit("studio/x.ts", "studio source")
        status, out, _ = self.prepush("--ref", "HEAD",
                                      STUB_PNPM_INSTALL="fail")
        self.assertEqual(status, 0, out)
        self.assertTrue(self.gradle_ran(), out)
        self.assertEqual([c[1] for c in self.full_calls()], ["rio"], out)
        with open(self.pnpm_log, encoding="utf-8") as f:
            self.assertEqual([line.split()[0] for line in f],
                             ["test", "build"])

    # REQ-DEV-25
    def test_gradle_runs_for_any_source_the_roborio_program_compiles(self):
        # build.gradle compiles talOS/driver_station/driver_station.cc and
        # takes headers from all of talOS/.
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
        # A RoboRIO-in-the-loop scenario broken by an unpushed change was
        # seen only in CI's job, after the push.
        self.add_gradlew()
        self.push_upstream("pushed")
        self.commit("talOS/bridge/x.h", "bridge")
        status, out, _ = self.prepush("--skip-studio")
        self.assertEqual(status, 0, out)
        rio = [c for c in self.full_calls() if c[1] == "rio"]
        self.assertEqual(len(rio), 1, out)
        cwd, _, *args = rio[0]
        self.assertTrue(cwd.startswith(self.tmpdir + os.sep), cwd)
        self.assertEqual(args[0], "--wpilib", out)
        self.assertEqual(args[1], "--output-dir", out)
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

        # Anything the scenario's binaries are built from, not only the
        # packages on its command path.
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

        # After a failed build every later Bazel step is skipped, failing
        # the run, rather than spending a quarter hour on a failed run.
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
        # 110 commits passed the default steps and were red in CI on a
        # sanitizer lane and the RoboRIO-in-the-loop job.
        self.add_sanitizer_lane()
        # What is already on origin, for the count without an upstream.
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

        # A new branch: the commits on no branch of origin.
        self.git("branch", "--unset-upstream")
        status, out, _ = self.prepush()
        self.assertEqual(status, 1, out)
        self.assert_reported(out, "full", "SKIPPED", "21 commits",
                             "no branch of origin", "upstream", "--full")

        # Pushed first to a peer's remote, they are still on no branch of
        # origin: a peer upstream does not lift --full.
        self.push_peer("feature")
        status, out, _ = self.prepush()
        self.assertEqual(status, 1, out)
        self.assert_reported(out, "full", "SKIPPED", "21 commits",
                             "no branch of origin", "--full")

    # REQ-DEV-25
    def test_a_missing_tool_fails_the_run_unless_the_commit_predates_it(self):
        # A commit that deletes a tool prepush runs must not pass with the
        # step unrun. The fixture has no tools/sanitizer_lane.sh.
        self.push_fork_main("HEAD")
        self.add_gradlew()
        old = self.git("rev-parse", "HEAD").strip()
        status, out, _ = self.prepush("--full", "--skip-studio")
        self.assertEqual(status, 1, out)
        for lane in ("tsan", "asan"):
            self.assertIn(f"prepush: {lane} SKIPPED (this commit has no "
                          "tools/sanitizer_lane.sh", out)

        # An older commit than the tool, checked by --ref, with no
        # origin/main: nothing shows it shares history with the tool's.
        self.add_sanitizer_lane()
        status, out, _ = self.prepush("--ref", old, "--full", "--skip-studio")
        self.assertEqual(status, 1, out)
        self.assert_reported(out, "tsan", "SKIPPED",
                             "tools/sanitizer_lane.sh")

        # Sharing history with origin/main, it predates the tool.
        self.push_origin_main("HEAD")
        status, out, _ = self.prepush("--ref", old, "--full", "--skip-studio")
        self.assertEqual(status, 0, out)
        self.assertIn("prepush: tsan skipped", out)

        # Another branch deleting a tool its upstream has fails the run.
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

        # So does a new branch with no upstream yet: its own history had
        # the tool, so the commit does not predate it.
        self.git("branch", "--unset-upstream", "deletes_lints")
        status, out, _ = self.prepush("--ref", "deletes_lints",
                                      "--skip-gradle", "--skip-studio")
        self.assertEqual(status, 1, out)
        self.assert_reported(out, "source-lints", "SKIPPED",
                             "tools/source_lints.sh")

        # And a commit with no history of the tool and none shared with
        # origin/main, which has it: nothing shows it predates the tool.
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

    # Deleting or omitting tools/check_robot_repo_scaffold.sh fails
    # closed on HEAD, and is skipped cleanly only on an older commit predating it.
    def test_missing_scaffold_script_fails_closed_unless_predated(self):
        self.push_origin_main("HEAD")
        self.commit("examples/robot_repo/MODULE.bazel", "robot_repo")
        self.commit("examples/wrist_repo/MODULE.bazel", "wrist_repo")
        old = self.git("rev-parse", "HEAD").strip()

        status, out, _ = self.prepush()
        self.assertEqual(status, 1, out)
        self.assert_reported(out, "scaffold-robot_repo", "SKIPPED",
                             "tools/check_robot_repo_scaffold.sh")

        put(os.path.join(self.repo, "tools", "check_robot_repo_scaffold.sh"),
            "#!/bin/sh\nexit 0\n", 0o755)
        self.git("add", "tools/check_robot_repo_scaffold.sh")
        self.git("commit", "-qm", "add scaffold check")

        status, out, _ = self.prepush()
        self.assertEqual(status, 0, out)
        self.assertIn("prepush: scaffold-robot_repo ok", out)

        # Sharing history with origin/main, from before the two examples.
        self.push_origin_main(f"{old}~2")
        status, out, _ = self.prepush("--ref", old, "--skip-gradle",
                                      "--skip-studio")
        self.assertEqual(status, 0, out)
        self.assertIn("prepush: scaffold-robot_repo skipped", out)

    # REQ-DEV-29: prepush builds and tests @talos//talOS/configuration:config_fuzz_test
    # inside both dependent repositories (examples/robot_repo and
    # examples/wrist_repo) whenever MODULE.bazel or third_party/ changes, and
    # fails the run if either dependent fails.
    def test_dependents_run_config_fuzz_test_when_module_or_third_party_changes(
            self):
        self.commit("examples/robot_repo/MODULE.bazel", "robot_repo")
        self.commit("examples/wrist_repo/MODULE.bazel", "wrist_repo")
        put(os.path.join(self.repo, "tools", "check_robot_repo_scaffold.sh"),
            "#!/bin/sh\nexit 0\n", 0o755)
        self.git("add", "tools/check_robot_repo_scaffold.sh")
        self.git("commit", "-qm", "scaffold check")
        self.push_upstream("pushed")

        def clear_log():
            if os.path.exists(self.log):
                os.remove(self.log)

        def dependent_calls(calls, name):
            suffix = os.sep + os.path.join("examples", name)
            return [args.split() for cwd, _, args in calls
                    if cwd.endswith(suffix)]

        # A doc-only change skips dependent repositories.
        self.commit("docs/note.md", "docs only")
        clear_log()
        status, out, calls = self.prepush()
        self.assertEqual(status, 0, out)
        self.assertIn("prepush: dependents not needed", out)
        self.assertEqual(dependent_calls(calls, "robot_repo"), [])
        self.assertEqual(dependent_calls(calls, "wrist_repo"), [])

        # Touching anything the dependents build from @talos runs
        # config_fuzz_test inside both dependent repositories and the
        # scaffold check (REQ-DEV-25, REQ-DEV-30): examples/robot_repo
        # depends on @talos//studio/bridge and @talos//studio:web_dist; its
        # rio_gradlew_test on @talos//controller_processor/rio:gradlew; its
        # talos_pin_test on @talos//:MODULE.bazel, which the root BUILD.bazel
        # exports; and its trace_test reads talOS's docs/REQUIREMENTS.md.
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
                wt = os.path.join(self.tmpdir, f"talos-prepush-{os.getuid()}")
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

        # A failure in dependent test runs fails prepush naming both steps.
        clear_log()
        status, out, _ = self.prepush(STUB_FAIL="test")
        self.assertEqual(status, 1, out)
        self.assertIn("prepush: dependent-robot_repo FAILED", out)
        self.assertIn("prepush: dependent-wrist_repo FAILED", out)
        self.assert_cleaned_up()

    # REQ-DEV-25
    def test_full_is_refused_with_skip_gradle(self):
        # --full promises rio-in-the-loop, which runs through Gradle.
        status, out, calls = self.prepush("--full", "--skip-gradle")
        self.assertEqual(status, 2, out)
        self.assertIn("drop --skip-gradle", out)
        self.assertEqual(calls, [], out)

    # REQ-DEV-25
    def test_optional_steps_follow_the_checked_refs_own_upstream(self):
        # The current branch's upstream already holds the change; the
        # branch checked, whose upstream does not, still runs gradle.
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
        # TMPDIR names self.tmpdir relative to the subdirectory run from,
        # not to the repository's top level.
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
        wt = os.path.join(self.tmpdir, f"talos-prepush-{os.getuid()}")
        self.git("worktree", "add", "-q", "--detach", wt)
        status, out, calls = self.prepush(cwd=wt)
        self.assertEqual(status, 2, out)
        self.assertEqual(calls, [], out)
        self.assertTrue(os.path.isfile(os.path.join(wt, "src", "a.txt")), out)
        self.assertFalse(os.path.exists(wt + ".lock"), out)

    # REQ-DEV-25
    def test_a_lock_without_a_pid_is_held(self):
        # Another run between its mkdir and its pid write.
        lock = os.path.join(self.tmpdir, f"talos-prepush-{os.getuid()}.lock")
        os.makedirs(lock)
        status, out, calls = self.prepush()
        self.assertEqual(status, 2, out)
        self.assertEqual(calls, [], out)
        self.assertTrue(os.path.isdir(lock), out)

    # REQ-DEV-25: two runs that both read a dead holder's pid must not both
    # take the lock; the retake is one at a time.
    def test_a_dead_holders_lock_is_retaken_by_one_run_only(self):
        self.push_origin_main("HEAD")
        lock = os.path.join(self.tmpdir, f"talos-prepush-{os.getuid()}.lock")
        dead = subprocess.Popen(["true"])
        dead.wait()
        put(os.path.join(lock, "pid"), f"{dead.pid}\n")
        # Another run in the middle of retaking it.
        os.makedirs(lock + ".retake")
        status, out, calls = self.prepush()
        self.assertEqual(status, 2, out)
        self.assertIn("retaking", out)
        self.assertEqual(calls, [], out)
        with open(os.path.join(lock, "pid"), encoding="utf-8") as f:
            self.assertEqual(f.read(), f"{dead.pid}\n")

        # Alone, a run retakes it and leaves neither directory behind.
        os.rmdir(lock + ".retake")
        status, out, _ = self.prepush()
        self.assertEqual(status, 0, out)
        self.assert_cleaned_up()

    # REQ-DEV-25: if $lock/pid disappears or reads empty between `[ -f ]` and
    # `cat`, prepush must fail closed immediately instead of matching empty
    # `holder` against a concurrent holder's freshly mkdir'd lock and
    # `rm -rf`-ing it.
    def test_empty_holder_fails_closed_without_removing_concurrent_lock(self):
        lock = os.path.join(self.tmpdir, f"talos-prepush-{os.getuid()}.lock")
        put(os.path.join(lock, "pid"), "999999\n")
        marker = os.path.join(lock, "concurrent_holder")
        real_cat = shutil.which("cat")
        wrap_dir = os.path.join(self.tmp, "wrap_cat")
        state = os.path.join(self.tmp, "cat_tripped")
        put(os.path.join(wrap_dir, "cat"),
            "#!/bin/sh\n"
            f'if [ "$1" = {shlex.quote(os.path.join(lock, "pid"))} ] && '
            f'[ ! -e {shlex.quote(state)} ]; then\n'
            f'  : > {shlex.quote(state)}\n'
            f'  rm -rf {shlex.quote(lock)}\n'
            f'  mkdir -p {shlex.quote(lock)}\n'
            f'  : > {shlex.quote(marker)}\n'
            '  exit 1\n'
            'fi\n'
            f'exec {shlex.quote(real_cat)} "$@"\n',
            0o755)
        status, out, calls = self.prepush(
            PATH=wrap_dir + os.pathsep + self.env["PATH"])
        self.assertEqual(status, 2, out)
        self.assertEqual(calls, [], out)
        self.assertTrue(os.path.exists(marker),
                        "concurrent holder's live lock was removed")
        self.assertFalse(os.path.exists(lock + ".retake"), out)

    # REQ-DEV-25
    def test_leaves_other_worktrees_registered(self):
        # Another worktree whose directory is missing for now (an unmounted
        # disk): `git worktree prune` would drop its registration.
        self.push_origin_main("HEAD")
        other = os.path.join(self.tmp, "other")
        self.git("worktree", "add", "-q", "--detach", other)
        os.rename(other, other + ".away")
        status, out, _ = self.prepush()
        self.assertEqual(status, 0, out)
        self.assertIn(other, self.worktree_paths())
        os.rename(other + ".away", other)

    # REQ-DEV-25: checkout-unchanged must fail closed when `git status` fails
    # with empty stdout rather than treating empty output as a clean tree.
    def test_checkout_unchanged_fails_closed_when_git_status_errors(self):
        self.push_origin_main("HEAD")
        real_git = shutil.which("git")
        wrap_dir = os.path.join(self.tmp, "wrap_git")
        put(os.path.join(wrap_dir, "git"),
            "#!/bin/sh\n"
            'if [ "$1" = status ] && [ "$2" = --porcelain ] && '
            '[ "$3" = --untracked-files=all ]; then\n'
            '  echo "fatal: broken index" >&2\n'
            '  exit 128\n'
            'fi\n'
            f'exec {shlex.quote(real_git)} "$@"\n',
            0o755)
        status, out, _ = self.prepush(
            PATH=wrap_dir + os.pathsep + self.env["PATH"])
        self.assertEqual(status, 1, out)
        self.assertIn("prepush: checkout-unchanged FAILED", out)

    # REQ-DEV-25: each dependent workspace is guarded individually and only
    # started dependents receive bazel shutdown before worktree removal.
    def test_missing_wrist_repo_is_guarded_and_present_dependent_shuts_down(self):
        self.push_origin_main("HEAD")
        self.commit("examples/robot_repo/MODULE.bazel", "robot_repo")
        put(os.path.join(self.repo, "tools", "check_robot_repo_scaffold.sh"),
            "#!/bin/sh\nexit 0\n", 0o755)
        self.git("add", "tools/check_robot_repo_scaffold.sh")
        self.git("commit", "-qm", "scaffold check")
        status, out, calls = self.prepush()
        self.assertEqual(status, 0, out)
        self.assertIn("prepush: dependent-robot_repo ok", out)
        self.assertIn(
            "prepush: dependent-wrist_repo not needed (this commit has no "
            "examples/wrist_repo)", out)
        wt = os.path.join(self.tmpdir, f"talos-prepush-{os.getuid()}")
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
        lock = os.path.join(self.tmpdir, f"talos-prepush-{os.getuid()}.lock")
        real_mv = shutil.which("mv")
        wrap_dir = os.path.join(self.tmp, "wrap_mv")
        put(os.path.join(wrap_dir, "mv"),
            "#!/bin/sh\n"
            f'for a in "$@"; do\n'
            f'  if [ "$a" = {shlex.quote(os.path.join(lock, "pid"))} ]; then\n'
            '    exit 1\n'
            '  fi\n'
            'done\n'
            f'exec {shlex.quote(real_mv)} "$@"\n',
            0o755)
        status, out, calls = self.prepush(
            PATH=wrap_dir + os.pathsep + self.env["PATH"])
        self.assertEqual(status, 2, out)
        self.assertIn("cannot write", out)
        self.assertEqual(calls, [], out)
        self.assertFalse(os.path.exists(lock), "empty lock directory leaked")

        # Subsequent run succeeds rather than being wedged.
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
            cwd=self.repo,
            env=env,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            start_new_session=True,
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


if __name__ == "__main__":
    unittest.main(testLoader=sharded_test_loader.bazel_test_loader())
