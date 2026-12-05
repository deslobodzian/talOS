"""Tests for tools/check_robot_repository.sh with a stub `bazel`.

A talOS change is checked against a robot repository that consumes it. The
check must refuse a path that is not a git repository, or one whose
MODULE.bazel does not depend on talOS, and must never write into the robot
repository it reads (it builds a copy of its committed tree). The Bazel path
itself is proved by running the script against a real robot repository by hand.
"""

import os
import shlex
import shutil
import subprocess
import tempfile
import unittest

from python.runfiles import runfiles


def put(path, text, mode=None):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        f.write(text)
    if mode is not None:
        os.chmod(path, mode)


def git(cwd, *args):
    subprocess.run(["git", *args], cwd=cwd, check=True, capture_output=True)


def listing(root):
    # The index too: a plain `git status` rewrites it to refresh its stat
    # cache, and the check only reads the repository.
    index = os.stat(os.path.join(root, ".git", "index"))
    out = [(".git/index", index.st_mode, index.st_mtime_ns)]
    for d, dirs, files in os.walk(root):
        if d == root:
            dirs.remove(".git")
        for name in dirs + files:
            path = os.path.join(d, name)
            st = os.lstat(path)
            out.append((os.path.relpath(path, root), st.st_mode, st.st_mtime_ns))
    return sorted(out)


class CheckRobotRepositoryTest(unittest.TestCase):
    def setUp(self):
        r = runfiles.Create()
        self.script = r.Rlocation("_main/tools/check_robot_repository.sh")
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.tmp = os.path.realpath(tmp.name)
        self.tmpdir = os.path.join(self.tmp, "tmp")
        os.makedirs(self.tmpdir)
        self.log = os.path.join(self.tmp, "bazel_calls")
        bin_dir = os.path.join(self.tmp, "bin")
        # Records where it ran and its arguments, and writes into its
        # working directory as a real build would.
        put(os.path.join(bin_dir, "bazel"),
            "#!/bin/sh\n"
            f'echo "$PWD|$*" >> {shlex.quote(self.log)}\n'
            # The flags Bazel would read there.
            f"[ -f .bazelrc ] && cp .bazelrc {shlex.quote(self.tmp)}/seen_rc\n"
            'if [ -n "${STUB_SNAPSHOT:-}" ] && [ "$1" = "build" ]; then\n'
            '  find . -maxdepth 8 -type f | sort | while IFS= read -r p; do\n'
            '    printf "%s=%s\\n" "$p" "$(head -n 1 "$p")"\n'
            '  done > "$STUB_SNAPSHOT"\n'
            'fi\n'
            "touch bazel-out MODULE.bazel.lock\n"
            # A failing test: its log, as --test_output=errors prints it,
            # then Bazel's result line.
            '[ "$1" = "${STUB_FAIL:-}" ] && { '
            'echo "//x/y_test.cc:3: error: expected 1"; '
            'echo "//x:y_test FAILED in 1s"; exit 3; }\n'
            "exit 0\n",
            0o755)
        self.env = dict(os.environ,
                        PATH=bin_dir + os.pathsep + os.environ["PATH"],
                        TMPDIR=self.tmpdir,
                        GIT_CONFIG_GLOBAL="/dev/null",
                        GIT_CONFIG_NOSYSTEM="1")

        self.robot = os.path.join(self.tmp, "robot")
        put(os.path.join(self.robot, "MODULE.bazel"),
            'module(name = "robot")\n\nbazel_dep(\n    name = "talos",\n    version = "0.0.0",\n)\n')
        put(os.path.join(self.robot, "BUILD"), "")
        git(self.robot, "init", "-q")
        git(self.robot, "-c", "user.name=t", "-c", "user.email=t@t",
            "add", ".")
        git(self.robot, "-c", "user.name=t", "-c", "user.email=t@t",
            "commit", "-q", "-m", "init")
        # An uncommitted change, which the check reports and leaves alone.
        put(os.path.join(self.robot, "BUILD"), "# edited\n")

    def run_script(self, *args, **env):
        return subprocess.run(["bash", self.script, *args],
                              env=dict(self.env, **env), capture_output=True,
                              text=True, check=False)

    def calls(self):
        if not os.path.exists(self.log):
            return []
        with open(self.log, encoding="utf-8") as f:
            return f.read().splitlines()

    def test_refuses_a_path_that_is_not_a_git_repository(self):
        plain = os.path.join(self.tmp, "plain")
        os.makedirs(plain)
        result = self.run_script(plain)
        self.assertEqual(result.returncode, 2, result.stderr)
        self.assertIn("not a git repository", result.stderr)
        self.assertEqual(self.calls(), [])

    # REQ-DEV-32
    def test_refuses_a_repository_that_does_not_depend_on_talos(self):
        # Built with Bzlmod off, Bazel would ignore --override_module and
        # report a pass that never read this checkout. Any spelling of a
        # talos bazel_dep that Bazel accepts is a dependency.
        for module, depends in (
                ('# bazel_dep(name = "talos", version = "0.0.0")\n', False),
                ('local_path_override(module_name = "talos", path = "t")\n',
                 False),
                ('not_bazel_dep(name = "talos", version = "0.0.0")\n', False),
                ('"""bazel_dep(name = "talos", version = "0.0.0")"""\n', False),
                ('bazel_dep(name = "talos\', version = "0.0.0")\n', False),
                ("bazel_dep(name = 'talos', version = '0.0.0')\n", True),
                ('bazel_dep(version = "0.0.0", name = "talos")\n', True),
                ('bazel_dep(version = ("0.0.0"), name = "talos")\n', True),
                ('bazel_dep(\n    name = "talos",\n'
                 '    dev_dependency = True,\n)\n', True)):
            with self.subTest(module=module):
                put(os.path.join(self.robot, "MODULE.bazel"),
                    'module(name = "robot")\n' + module)
                git(self.robot, "-c", "user.name=t", "-c", "user.email=t@t",
                    "commit", "-q", "-m", "module", "MODULE.bazel")
                if os.path.exists(self.log):
                    os.remove(self.log)
                result = self.run_script(self.robot)
                if depends:
                    self.assertEqual(result.returncode, 0,
                                     result.stdout + result.stderr)
                    self.assertNotEqual(self.calls(), [])
                else:
                    self.assertEqual(result.returncode, 2,
                                     result.stdout + result.stderr)
                    self.assertIn("not a talOS-dependent repository",
                                  result.stderr)
                    self.assertEqual(self.calls(), [])

    # REQ-DEV-32: a TALOS_PYTHON interpreter that cannot start (missing,
    # non-executable, failing on startup, or not running Python) must be
    # reported as an interpreter failure rather than blaming MODULE.bazel.
    def test_names_python_interpreter_failure_instead_of_blaming_repository(self):
        missing = os.path.join(self.tmp, "no_such_python")
        non_exec = os.path.join(self.tmp, "non_exec_python")
        put(non_exec, "#!/bin/sh\nexit 0\n", 0o644)
        broken = os.path.join(self.tmp, "broken_python")
        put(broken, "#!/bin/sh\necho 'libpython missing' >&2\nexit 1\n", 0o755)
        noop = os.path.join(self.tmp, "noop_python")
        put(noop, "#!/bin/sh\nexit 0\n", 0o755)

        for label, interp in (
            ("missing", missing),
            ("non_executable", non_exec),
            ("exits_nonzero", broken),
            ("exits_zero_without_running", noop),
        ):
            with self.subTest(case=label):
                result = self.run_script(self.robot, TALOS_PYTHON=interp)
                self.assertEqual(result.returncode, 2,
                                 result.stdout + result.stderr)
                self.assertIn("Python interpreter", result.stderr)
                self.assertIn(interp, result.stderr)
                self.assertNotIn("not a talOS-dependent repository",
                                 result.stderr)
                self.assertEqual(self.calls(), [])

    # REQ-DEV-32: the check builds a copy of the committed tree and never
    # writes the robot repository it reads.
    def test_builds_a_copy_and_never_writes_the_source(self):
        def status():
            return subprocess.run(
                ["git", "--no-optional-locks", "status", "--porcelain", "--untracked-files=all"],
                cwd=self.robot, capture_output=True, text=True,
                check=True).stdout

        before = (status(), listing(self.robot))
        for fail in ("", "test"):
            result = self.run_script(self.robot, "--jobs=1", STUB_FAIL=fail)
            self.assertEqual(result.returncode, 1 if fail else 0,
                             result.stdout + result.stderr)
            self.assertEqual((status(), listing(self.robot)), before)
            self.assertIn("uncommitted changes", result.stdout)
        calls = self.calls()
        self.assertTrue(calls)
        for call in calls:
            cwd, args = call.split("|", 1)
            self.assertNotEqual(os.path.realpath(cwd), self.robot)
            if args.startswith(("build", "test")):
                self.assertIn("--override_module=talos=", args)
                self.assertIn("--jobs=1", args)
        # The failing run names the failing target, and only it, and keeps
        # its copy.
        lines = result.stdout.splitlines()
        self.assertIn("FAILED", lines[-1])
        listed = lines[lines.index("robot-check: failing targets:") + 1:]
        listed = listed[:next(i for i, line in enumerate(listed)
                              if not line.startswith("  "))]
        self.assertEqual(listed, ["  //x:y_test FAILED in 1s"], result.stdout)

    # REQ-DEV-32
    def test_the_copy_reads_this_checkouts_flags(self):
        # A robot repository imports talos.bazelrc from its talos/ submodule:
        # the pinned commit's flags, and in the archive copy an empty
        # directory, so the import would fail. The copy Bazel runs in
        # imports this checkout's talos.bazelrc and runs its status script;
        # the repository's own lines stay as they are.
        put(os.path.join(self.robot, ".bazelrc"),
            "import %workspace%/talos/talos.bazelrc\n"
            "build --jobs=2\n"
            "build:release "
            "--workspace_status_command=talos/tools/workspace_status.sh\n")
        git(self.robot, "add", ".bazelrc")
        git(self.robot, "-c", "user.name=t", "-c", "user.email=t@t",
            "commit", "-q", "-m", "import talos.bazelrc")
        result = self.run_script(self.robot)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        talos = os.path.realpath(
            os.path.join(os.path.dirname(self.script), ".."))
        with open(os.path.join(self.tmp, "seen_rc"), encoding="utf-8") as f:
            self.assertEqual(
                f.read(),
                f"import {talos}/talos.bazelrc\n"
                "build --jobs=2\n"
                "build:release "
                f"--workspace_status_command={talos}/tools/workspace_status.sh\n")

    # REQ-DEV-32
    def test_mounts_talos_in_linux_sandbox_when_under_tmp(self):
        # Bazel 8's Linux sandbox mounts a private tmpfs over /tmp
        # (--incompatible_sandbox_hermetic_tmp), hiding a prepush worktree
        # under /tmp unless --sandbox_add_mount_pair exposes it.
        if os.uname().sysname != "Linux":
            self.skipTest("Linux sandbox tmpfs isolation only")
        with tempfile.TemporaryDirectory(dir="/tmp") as tmp_talos:
            tmp_talos = os.path.realpath(tmp_talos)
            for name in ("check_copy_lock.sh", "check_robot_repository.sh"):
                src = os.path.join(os.path.dirname(self.script), name)
                with open(src, encoding="utf-8") as f:
                    put(os.path.join(tmp_talos, "tools", name), f.read(), 0o755)
            result = subprocess.run(
                ["bash",
                 os.path.join(tmp_talos, "tools", "check_robot_repository.sh"),
                 self.robot],
                env=self.env, capture_output=True, text=True, check=False)
            self.assertEqual(result.returncode, 0,
                             result.stdout + result.stderr)
            flag = f"--sandbox_add_mount_pair={tmp_talos}"
            build_and_test = [
                call.split("|", 1)[1] for call in self.calls()
                if call.split("|", 1)[1].startswith(("build ", "test "))
            ]
            self.assertEqual(len(build_and_test), 2, self.calls())
            for args in build_and_test:
                self.assertIn(flag, args)

    # Two runs that both read a dead holder's pid must not both
    # remove and retake the copy lock; the retake is serialized via $lock.retake.
    def test_a_dead_holders_lock_is_retaken_by_one_run_only(self):
        lock = os.path.join(
            self.tmpdir, f"talos-robot-check-{os.getuid()}.lock")
        dead = subprocess.Popen(["true"])
        dead.wait()
        put(os.path.join(lock, "pid"), f"{dead.pid}\n")
        # Another run in the middle of retaking it.
        os.makedirs(lock + ".retake")
        result = self.run_script(self.robot)
        self.assertEqual(result.returncode, 2, result.stdout + result.stderr)
        self.assertIn("retaking", result.stderr)
        self.assertEqual(self.calls(), [])
        with open(os.path.join(lock, "pid"), encoding="utf-8") as f:
            self.assertEqual(f.read(), f"{dead.pid}\n")

        # Alone, a run retakes it and leaves neither lock directory behind.
        os.rmdir(lock + ".retake")
        result = self.run_script(self.robot)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertFalse(os.path.exists(lock))
        self.assertFalse(os.path.exists(lock + ".retake"))

    # REQ-DEV-32: if $lock/pid disappears or reads empty between `[ -f ]` and
    # `cat`, take_copy_lock must fail closed immediately instead of matching
    # empty `holder` against a concurrent holder's freshly mkdir'd lock and
    # `rm -rf`-ing it.
    def test_empty_holder_fails_closed_without_removing_concurrent_lock(self):
        lock = os.path.join(
            self.tmpdir, f"talos-robot-check-{os.getuid()}.lock")
        put(os.path.join(lock, "pid"), "999999\n")
        marker = os.path.join(lock, "concurrent_holder")
        real_cat = shutil.which("cat")
        wrap_dir = os.path.join(self.tmp, "wrap_cat")
        state = os.path.join(self.tmp, "cat_tripped")
        # First read of $lock/pid simulates the old holder releasing $lock and
        # a concurrent check immediately taking $lock (before writing pid).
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
        result = self.run_script(
            self.robot,
            PATH=wrap_dir + os.pathsep + self.env["PATH"])
        self.assertEqual(result.returncode, 2, result.stdout + result.stderr)
        self.assertEqual(self.calls(), [])
        self.assertTrue(os.path.exists(marker),
                        "concurrent holder's live lock was removed")
        self.assertFalse(os.path.exists(lock + ".retake"))

    def _init_sub_repo(self, path, files):
        os.makedirs(path, exist_ok=True)
        git(path, "init", "-q")
        for rel, text in files.items():
            put(os.path.join(path, rel), text)
        git(path, "add", ".")
        git(path, "-c", "user.name=t", "-c", "user.email=t@t",
            "commit", "-q", "-m", "init")

    # REQ-DEV-32: non-talos committed submodules (including nested ones) are
    # archived at their committed gitlink SHAs into the build copy, while
    # top-level talos/ is skipped (supplied by --override_module) and the
    # source repository is never modified.
    def test_archives_nested_non_talos_submodules_at_committed_sha_and_skips_talos(self):
        # 3-level nested submodule tree: robot -> vision -> third_party/gpu-apriltags -> third_party/apriltag
        apriltag_origin = os.path.join(self.tmp, "apriltag_origin")
        self._init_sub_repo(apriltag_origin, {"tag.h": "committed-v1"})

        gpu_origin = os.path.join(self.tmp, "gpu_origin")
        self._init_sub_repo(gpu_origin, {"gpu.h": "gpu-v1"})
        git(gpu_origin, "-c", "protocol.file.allow=always",
            "submodule", "add", "-q", apriltag_origin, "third_party/apriltag")
        git(gpu_origin, "-c", "user.name=t", "-c", "user.email=t@t",
            "commit", "-q", "-m", "add apriltag")

        vision_origin = os.path.join(self.tmp, "vision_origin")
        self._init_sub_repo(vision_origin, {"vision.h": "vision-v1"})
        git(vision_origin, "-c", "protocol.file.allow=always",
            "submodule", "add", "-q", gpu_origin, "third_party/gpu-apriltags")
        git(vision_origin, "-c", "user.name=t", "-c", "user.email=t@t",
            "commit", "-q", "-m", "add gpu-apriltags")

        talos_origin = os.path.join(self.tmp, "talos_origin")
        self._init_sub_repo(talos_origin, {"sentinel.txt": "from-submodule"})

        git(self.robot, "-c", "protocol.file.allow=always",
            "submodule", "add", "-q", talos_origin, "talos")
        git(self.robot, "-c", "protocol.file.allow=always",
            "submodule", "add", "-q", vision_origin, "vision")
        git(self.robot, "-c", "protocol.file.allow=always",
            "submodule", "update", "--init", "--recursive", "-q")
        git(self.robot, "-c", "user.name=t", "-c", "user.email=t@t",
            "commit", "-q", "-m", "add talos and vision submodules")

        # Advance the deepest nested submodule in the working tree to an
        # unpinned commit and dirty vision.h; the copy must still receive the
        # committed gitlink SHAs only.
        nested_dir = os.path.join(
            self.robot, "vision", "third_party", "gpu-apriltags",
            "third_party", "apriltag")
        put(os.path.join(nested_dir, "tag.h"), "unpinned-v2")
        git(nested_dir, "-c", "user.name=t", "-c", "user.email=t@t",
            "commit", "-q", "-am", "unpinned commit")
        put(os.path.join(self.robot, "vision", "vision.h"), "dirty-vision")

        # Deinitialize top-level talos/: skipping it must work even when
        # uninitialized because --override_module supplies talOS.
        git(self.robot, "submodule", "deinit", "-f", "-q", "talos")

        before = listing(self.robot)
        snapshot = os.path.join(self.tmp, "snapshot.txt")
        result = self.run_script(self.robot, STUB_SNAPSHOT=snapshot)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertEqual(listing(self.robot), before)

        seen = {}
        with open(snapshot, encoding="utf-8") as f:
            for line in f.read().splitlines():
                k, _, v = line.partition("=")
                seen[k] = v
        self.assertEqual(seen.get("./vision/vision.h"), "vision-v1", seen)
        self.assertEqual(
            seen.get("./vision/third_party/gpu-apriltags/gpu.h"),
            "gpu-v1", seen)
        self.assertEqual(
            seen.get("./vision/third_party/gpu-apriltags/third_party/apriltag/tag.h"),
            "committed-v1", seen)
        self.assertNotIn("./talos/sentinel.txt", seen)

    # REQ-DEV-32: an uninitialized non-talos submodule (top-level or nested)
    # or one missing its committed gitlink SHA must fail closed (exit 2)
    # before invoking bazel.
    def test_fails_closed_when_non_talos_submodule_is_uninitialized_or_missing_commit(self):
        nested_origin = os.path.join(self.tmp, "nested_origin")
        self._init_sub_repo(nested_origin, {"nested.h": "nested-v1"})

        vision_origin = os.path.join(self.tmp, "vision_origin_fail")
        self._init_sub_repo(vision_origin, {"vision.h": "vision-v1"})
        git(vision_origin, "-c", "protocol.file.allow=always",
            "submodule", "add", "-q", nested_origin, "third_party/nested")
        git(vision_origin, "-c", "user.name=t", "-c", "user.email=t@t",
            "commit", "-q", "-m", "add nested")

        git(self.robot, "-c", "protocol.file.allow=always",
            "submodule", "add", "-q", vision_origin, "vision")
        git(self.robot, "-c", "protocol.file.allow=always",
            "submodule", "update", "--init", "--recursive", "-q")
        git(self.robot, "-c", "user.name=t", "-c", "user.email=t@t",
            "commit", "-q", "-m", "add vision")

        # 1. Nested submodule uninitialized.
        git(os.path.join(self.robot, "vision"),
            "submodule", "deinit", "-f", "-q", "third_party/nested")
        res = self.run_script(self.robot)
        self.assertEqual(res.returncode, 2, res.stdout + res.stderr)
        self.assertIn("vision/third_party/nested", res.stderr)
        self.assertIn("not initialized", res.stderr)
        self.assertEqual(self.calls(), [])

        # 2. Top-level non-talos submodule uninitialized.
        git(self.robot, "submodule", "deinit", "-f", "-q", "vision")
        res = self.run_script(self.robot)
        self.assertEqual(res.returncode, 2, res.stdout + res.stderr)
        self.assertIn("vision", res.stderr)
        self.assertIn("not initialized", res.stderr)
        self.assertEqual(self.calls(), [])

        # 3. Initialized submodule missing the committed gitlink SHA.
        unrelated = os.path.join(self.robot, "vision")
        shutil.rmtree(unrelated)
        self._init_sub_repo(unrelated, {"other.h": "unrelated"})
        res = self.run_script(self.robot)
        self.assertEqual(res.returncode, 2, res.stdout + res.stderr)
        self.assertIn("vision", res.stderr)
        self.assertIn("missing commit", res.stderr)
        self.assertEqual(self.calls(), [])


if __name__ == "__main__":
    unittest.main()
