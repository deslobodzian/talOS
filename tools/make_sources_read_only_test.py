"""Tests for tools/make_sources_read_only.py against a throwaway git repository.

REQ-DEV-25: CI and tools/prepush.sh run the tests with every tracked file
read-only, so a test that writes into the source tree fails before the push
rather than after it. The step must clear the write bits of every tracked
regular file, executable or not, in any directory, and keep its other bits;
leave writable what the build writes (directories, MODULE.bazel.lock) and
what git does not track (untracked and ignored files, a symlink's target);
be safe to run twice; and fail outside a git checkout rather than do
nothing.
"""

import os
import stat
import subprocess
import tempfile
import unittest

from python.runfiles import runfiles


def put(path, text, mode=0o644):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        f.write(text)
    os.chmod(path, mode)


class MakeSourcesReadOnlyTest(unittest.TestCase):
    def setUp(self):
        self.script = runfiles.Create().Rlocation(
            "_main/tools/make_sources_read_only.py")
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        # Write bits back, so the cleanup can remove the tree.
        self.addCleanup(lambda: subprocess.run(
            ["chmod", "-R", "u+w", tmp.name], check=False))
        self.tmp = os.path.realpath(tmp.name)
        self.repo = os.path.join(self.tmp, "repo")
        self.env = {k: v for k, v in os.environ.items()
                    if not k.startswith("GIT_")}
        self.env.update(
            HOME=self.tmp, GIT_CONFIG_GLOBAL=os.devnull,
            GIT_CONFIG_NOSYSTEM="1", GIT_AUTHOR_NAME="t",
            GIT_AUTHOR_EMAIL="t@example.com", GIT_COMMITTER_NAME="t",
            GIT_COMMITTER_EMAIL="t@example.com")

    def path(self, name):
        return os.path.join(self.repo, name)

    def mode(self, name):
        return stat.S_IMODE(os.lstat(self.path(name)).st_mode)

    def run_script(self, cwd):
        return subprocess.run(["python3", self.script], cwd=cwd, env=self.env,
                              capture_output=True, text=True, timeout=30)

    def make_repo(self):
        put(self.path("src/a.cc"), "a\n")
        put(self.path("src/deep/name with space.h"), "b\n")
        put(self.path("tools/run.sh"), "#!/bin/sh\n", 0o755)
        put(self.path("MODULE.bazel.lock"), "{}\n")
        put(self.path(".gitignore"), "ignored.txt\n")
        put(self.path("outside.txt"), "untracked target\n")
        os.symlink("outside.txt", self.path("link"))
        for args in (["init", "-q", "--template="],
                     ["add", "src", "tools", "MODULE.bazel.lock",
                      ".gitignore", "link"],
                     ["commit", "-qm", "one"]):
            subprocess.run(["git", *args], cwd=self.repo, env=self.env,
                           capture_output=True, check=True)
        put(self.path("untracked.txt"), "u\n")
        put(self.path("ignored.txt"), "i\n")

    # REQ-DEV-25
    def test_tracked_files_lose_their_write_bits_and_nothing_else_does(self):
        self.make_repo()
        for attempt in ("first", "again"):
            with self.subTest(run=attempt):
                proc = self.run_script(self.repo)
                self.assertEqual(proc.returncode, 0, proc.stderr)
                for name, mode in (("src/a.cc", 0o444),
                                   ("src/deep/name with space.h", 0o444),
                                   ("tools/run.sh", 0o555),
                                   (".gitignore", 0o444)):
                    self.assertEqual(oct(self.mode(name)), oct(mode), name)
                for writable in ("MODULE.bazel.lock", "outside.txt",
                                 "untracked.txt", "ignored.txt", "src",
                                 "src/deep", "."):
                    self.assertTrue(self.mode(writable) & stat.S_IWUSR,
                                    writable)
                self.assertTrue(os.path.islink(self.path("link")))

    # REQ-DEV-25: run where git finds no checkout, it fails rather than
    # leaving the sources writable with exit 0.
    def test_outside_a_git_checkout_it_fails(self):
        outside = os.path.join(self.tmp, "plain")
        put(os.path.join(outside, "a.cc"), "a\n")
        self.env["GIT_CEILING_DIRECTORIES"] = self.tmp
        proc = self.run_script(outside)
        self.assertNotEqual(proc.returncode, 0, proc.stderr)
        self.assertTrue(os.stat(os.path.join(outside, "a.cc")).st_mode
                        & stat.S_IWUSR)


if __name__ == "__main__":
    unittest.main()
