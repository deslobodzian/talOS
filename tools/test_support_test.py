"""Unit tests for tools/test_support.py: tree writing and its refusals,
scratch git repositories' isolation, commits, copies and teardown, PATH
stubs, and run_cli's capture."""

import os
from pathlib import Path
import stat
import tempfile
import unittest
from unittest import mock

from tools import test_support
from tools.test_support import FakeBinDir, ScratchGitRepo, run_cli, write_tree


def is_executable(path):
    return bool(Path(path).stat().st_mode & stat.S_IXUSR)


class WriteTreeTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)

    def test_writes_nested_files_and_marks_only_executables(self):
        root = write_tree(self.root, {"a.txt": "a\n", "bin/run.sh": "exit 0\n"},
                          executable=["bin/run.sh"])
        self.assertEqual(root, self.root)
        self.assertEqual((root / "a.txt").read_text(encoding="utf-8"), "a\n")
        self.assertTrue(is_executable(root / "bin/run.sh"))
        self.assertFalse(is_executable(root / "a.txt"))

    def test_refuses_escaping_paths_and_unknown_executables_before_writing(self):
        for files, executable in (({"../out.txt": "x"}, ()),
                                  ({"/abs.txt": "x"}, ()),
                                  ({"": "x"}, ()),
                                  ({"ok.txt": "x"}, ["missing.sh"])):
            with self.subTest(files=files, executable=executable):
                with self.assertRaises(ValueError):
                    write_tree(self.root, {"first.txt": "x", **files},
                               executable=executable)
                self.assertEqual(list(self.root.iterdir()), [])


class ScratchGitRepoTest(unittest.TestCase):
    def test_initial_commit_on_main_with_local_identity(self):
        with ScratchGitRepo({"src/a.txt": "a\n", "run.sh": "exit 0\n"},
                            executable=["run.sh"]) as repo:
            self.assertEqual(repo.git("branch", "--show-current").strip(),
                             test_support.SCRATCH_GIT_BRANCH)
            self.assertEqual(repo.git("log", "--format=%s|%ae").strip(),
                             f"initial|{test_support.SCRATCH_GIT_EMAIL}")
            self.assertEqual(repo.git("ls-files", "-s", "run.sh").split()[0],
                             "100755")
            self.assertEqual(repo.git("status", "--porcelain"), "")

    def test_commit_returns_head_and_stages_every_change(self):
        with ScratchGitRepo() as repo:
            first = repo.commit("one", {"a.txt": "1\n"})
            repo.write_tree({"b.txt": "2\n"})
            second = repo.commit("two")
            self.assertNotEqual(first, second)
            self.assertEqual(repo.git("rev-parse", "HEAD").strip(), second)
            self.assertEqual(repo.git("ls-files").split(), ["a.txt", "b.txt"])

    def test_ignores_inherited_git_variables_and_global_config(self):
        # A GIT_DIR from a calling hook would redirect every command.
        with mock.patch.dict(os.environ, {"GIT_DIR": "/nonexistent/.git"}):
            with ScratchGitRepo({"a.txt": "a\n"}) as repo:
                self.assertNotIn("GIT_DIR", repo.env)
                self.assertEqual(repo.env["GIT_CONFIG_GLOBAL"], os.devnull)
                self.assertEqual(repo.git("rev-parse", "--show-toplevel").strip(),
                                 str(repo.path))
                self.assertEqual(list((repo.path / ".git").glob("hooks/*")), [])

    def test_failed_git_raises_with_output_unless_unchecked(self):
        with ScratchGitRepo() as repo:
            with self.assertRaisesRegex(AssertionError, "no-such-ref"):
                repo.git("rev-parse", "--verify", "no-such-ref")
            self.assertEqual(
                repo.git("rev-parse", "--verify", "-q", "no-such-ref",
                         check=False), "")

    def test_copy_is_independent_and_close_removes_both(self):
        repo = ScratchGitRepo({"a.txt": "a\n"})
        clone = repo.copy()
        try:
            head = repo.git("rev-parse", "HEAD").strip()
            self.assertEqual(clone.git("rev-parse", "HEAD").strip(), head)
            clone.commit("clone only", {"b.txt": "b\n"})
            self.assertEqual(repo.git("rev-parse", "HEAD").strip(), head)
            self.assertFalse((repo.path / "b.txt").exists())
        finally:
            repo.close()
            clone.close()
        self.assertFalse(repo.root.exists())
        self.assertFalse(clone.root.exists())


class FakeBinDirTest(unittest.TestCase):
    def test_stub_shadows_path_and_close_removes_it(self):
        with FakeBinDir() as bins:
            stub = bins.add("git", 'echo "stub $*"\n')
            self.assertTrue(is_executable(stub))
            env = bins.env(STUB_FLAG="1")
            self.assertTrue(env["PATH"].startswith(str(bins.path) + os.pathsep))
            self.assertEqual(env["STUB_FLAG"], "1")
            proc = run_cli(["git", "status"], env=env)
            self.assertEqual((proc.returncode, proc.stdout), (0, "stub status\n"))
        self.assertFalse(bins.path.exists())

    def test_shebang_body_is_kept_and_bad_names_refused(self):
        with FakeBinDir() as bins:
            body = "#!/bin/sh\necho kept\n"
            stub = bins.add("tool", body)
            self.assertEqual(stub.read_text(encoding="utf-8"), body)
            self.assertEqual(bins.env(base={})["PATH"], str(bins.path))
            for name in ("", ".", "..", "a/b"):
                with self.subTest(name=name), self.assertRaises(ValueError):
                    bins.add(name, "exit 0\n")


class RunCliTest(unittest.TestCase):
    def test_captures_streams_status_and_input_without_raising(self):
        proc = run_cli(["sh", "-c", 'read line; echo "out $line"; echo err >&2; exit 3'],
                       input="in\n")
        self.assertEqual((proc.returncode, proc.stdout, proc.stderr),
                         (3, "out in\n", "err\n"))

    def test_runs_in_cwd_with_path_like_arguments(self):
        with FakeBinDir() as bins:
            proc = run_cli(["sh", "-c", 'pwd; ls "$1"', "sh", bins.add("x", "")],
                           cwd=bins.path)
            self.assertEqual(proc.stdout,
                             f"{bins.path}\n{bins.path / 'x'}\n")


if __name__ == "__main__":
    unittest.main()
