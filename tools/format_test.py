"""Tests for tools/format.sh against a throwaway git repository.

The local pre-push checks find what CI finds. CI formats every C/C++ file the
pushed commits add, so a new file not yet `git add`-ed must not pass the local
`format.sh --check` and then fail CI's.

The test proves format.sh's file selection, not clang-format's behaviour,
so the formatter is a stub placed in format.sh's private cache
(`$XDG_CACHE_HOME/talos/clang-18`): `bazel test //...` runs on hosts with no
clang-format 18, and installing the wheels needs the network.
"""

import os
import shlex
import shutil
import subprocess
import sys
import tempfile
import unittest

from python.runfiles import runfiles

BAD = "int f();  // MARKER_BAD\n"
GOOD = "int g() { return 2; }\n"


def put(path, text):
    os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        f.write(text)


# Stands in for clang-format. tools/clang18.sh's clang18_setup checks only
# that `--version` prints "version 18."; format.sh's check loop runs
# `clang-format-18 --dry-run --Werror "$f"` once per file (recorded in
# STUB_LOG, nonzero when MARKER_BAD is present) and invokes `clang-format-18 "$f"`
# on failing files to produce a bounded unified diff.
STUB = """#!/bin/sh
if [ "$1" = --version ]; then echo "clang-format version 18.1.8"; exit 0; fi
dry_run=0
for a; do
  if [ "$a" = --dry-run ]; then dry_run=1; fi
  f="$a"
done
if [ "$dry_run" = 1 ]; then
  echo "$f" >> "$STUB_LOG"
  if grep -q MARKER_BAD "$f"; then
    echo "$f:1:1: error: code should be clang-formatted [-Wclang-format-violations]" >&2
    exit 1
  fi
  exit 0
fi
sed 's/MARKER_BAD/MARKER_FIXED/g' "$f"
"""


class FormatTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.tmp = os.path.realpath(tmp.name)
        cache = os.path.join(self.tmp, "cache", "talos", "clang-18")
        os.makedirs(os.path.join(cache, "venv", "bin"))
        for tool, text in (("clang-format", STUB),
                           ("clang-tidy", "#!/bin/sh\nexit 0\n")):
            path = os.path.join(cache, "venv", "bin", tool)
            put(path, text)
            os.chmod(path, 0o755)
        self.stub_log = os.path.join(self.tmp, "formatted")
        put(os.path.join(cache, "version"), "18.1.8\n")

        self.repo = os.path.join(self.tmp, "repo")
        os.makedirs(os.path.join(self.repo, "tools"))
        for f in ("format.sh", "clang18.sh"):
            shutil.copy(runfiles.Create().Rlocation(f"_main/tools/{f}"),
                        os.path.join(self.repo, "tools", f))
        self.env = {k: v for k, v in os.environ.items()
                    if not k.startswith("GIT_")}
        self.env.update(
            HOME=self.tmp, XDG_CACHE_HOME=os.path.join(self.tmp, "cache"),
            GIT_CONFIG_GLOBAL=os.devnull, GIT_CONFIG_NOSYSTEM="1",
            GIT_AUTHOR_NAME="t", GIT_AUTHOR_EMAIL="t@example.com",
            GIT_COMMITTER_NAME="t", GIT_COMMITTER_EMAIL="t@example.com",
            STUB_LOG=self.stub_log)

    def git(self, *args):
        return subprocess.run(["git", *args], cwd=self.repo, env=self.env,
                              check=True, capture_output=True,
                              text=True).stdout.strip()

    def run_check(self, *args):
        if os.path.exists(self.stub_log):
            os.remove(self.stub_log)
        r = subprocess.run(["bash", "tools/format.sh", "--check", *args],
                           cwd=self.repo, env=self.env, capture_output=True,
                           text=True, check=False)
        listed = sorted(line.strip() for line in r.stdout.splitlines()
                        if line.startswith("  "))
        with open(self.stub_log, encoding="utf-8") as f:
            given = sorted(f.read().split())
        return r, listed, given

    # REQ-DEV-36: --check names every changed C/C++ file and
    # every untracked one git does not ignore, and nothing else.
    def test_check_names_changed_and_untracked_sources_only(self):
        self.git("init", "-q", "-b", "main")
        put(os.path.join(self.repo, ".clang-format"), "BasedOnStyle: Google\n")
        put(os.path.join(self.repo, ".gitignore"), "ignored/\n")
        put(os.path.join(self.repo, "tracked.cc"), GOOD)
        put(os.path.join(self.repo, "gone.cc"), GOOD)
        put(os.path.join(self.repo, "third_party", "vendored.h"), BAD)
        self.git("add", "-A")
        self.git("commit", "-q", "-m", "base")
        base = self.git("rev-parse", "HEAD")

        # Committed since the base: every extension CI checks (a), a
        # vendored file CI skips (f) and a deleted file (g).
        for name in ("a.c", "b.cpp", "c.hpp"):
            put(os.path.join(self.repo, name), BAD)              # (a)
        put(os.path.join(self.repo, "third_party", "x.h"), BAD)  # (f)
        self.git("rm", "-q", "gone.cc")                         # (g)
        self.git("add", "-A")
        self.git("commit", "-q", "-m", "change")

        put(os.path.join(self.repo, "tracked.cc"), BAD)          # (a)
        put(os.path.join(self.repo, "new", "bad.cc"), BAD)       # (b)
        put(os.path.join(self.repo, "new", "bad.h"), BAD)        # (b)
        put(os.path.join(self.repo, "new", "good.cc"), GOOD)     # (c)
        put(os.path.join(self.repo, "ignored", "bad.cc"), BAD)   # (d)
        put(os.path.join(self.repo, "new", "notes.txt"), BAD)    # (e)
        put(os.path.join(self.repo, "third_party", "y.hpp"), BAD)  # (f)

        r, listed, given = self.run_check("--base", base)
        out = r.stdout + r.stderr
        self.assertEqual(r.returncode, 1, out)
        bad = ["a.c", "b.cpp", "c.hpp", "new/bad.cc", "new/bad.h",
               "tracked.cc"]
        self.assertEqual(listed, bad, out)
        self.assertEqual(given, sorted(bad + ["new/good.cc"]), out)

        # --all: every tracked C/C++ file but third_party/, untracked ones
        # not included.
        r, listed, given = self.run_check("--all")
        out = r.stdout + r.stderr
        self.assertEqual(r.returncode, 1, out)
        tracked = ["a.c", "b.cpp", "c.hpp", "tracked.cc"]
        self.assertEqual(listed, tracked, out)
        self.assertEqual(given, tracked, out)

    # Failing git diff / git ls-files must fail format.sh (not
    # silently report "no C/C++ files to check") and clean up its temp file.
    def test_fails_when_git_listing_fails_and_cleans_up_temp_file(self):
        self.git("init", "-q", "-b", "main")
        put(os.path.join(self.repo, "tracked.cc"), GOOD)
        self.git("add", "-A")
        self.git("commit", "-q", "-m", "base")
        base = self.git("rev-parse", "HEAD")

        real_git = shutil.which("git")
        self.assertIsNotNone(real_git)
        bin_dir = os.path.join(self.tmp, "bin")
        git_stub = os.path.join(bin_dir, "git")
        put(git_stub,
            "#!/bin/sh\n"
            'if [ "${1:-}" = "${STUB_FAIL_GIT:-}" ]; then\n'
            '  echo "fatal: simulated git $1 failure" >&2\n'
            '  exit 128\n'
            'fi\n'
            f'exec "{real_git}" "$@"\n')
        os.chmod(git_stub, 0o755)

        fmt_tmp = os.path.join(self.tmp, "fmt_tmp")
        os.makedirs(fmt_tmp)
        env = dict(self.env,
                   PATH=bin_dir + os.pathsep + self.env.get("PATH", ""),
                   TMPDIR=fmt_tmp)

        for args, fail_subcmd in (
                (["--check", "--all"], "ls-files"),
                (["--check", "--base", base], "diff"),
                (["--check", "--base", base], "ls-files")):
            with self.subTest(args=args, fail_subcmd=fail_subcmd):
                r = subprocess.run(
                    ["bash", "tools/format.sh", *args],
                    cwd=self.repo,
                    env=dict(env, STUB_FAIL_GIT=fail_subcmd),
                    capture_output=True, text=True, check=False)
                self.assertNotEqual(r.returncode, 0, r.stdout + r.stderr)
                self.assertIn(f"simulated git {fail_subcmd} failure", r.stderr)
                self.assertEqual(os.listdir(fmt_tmp), [])

    # REQ-DEV-36: invoking format.sh by relative path from a
    # subdirectory (even with CDPATH set) still resolves sibling clang18.sh.
    def test_relative_invocation_from_subdirectory(self):
        self.git("init", "-q", "-b", "main")
        put(os.path.join(self.repo, "sub", "ok.cc"), GOOD)
        self.git("add", "-A")
        self.git("commit", "-q", "-m", "base")
        base = self.git("rev-parse", "HEAD")

        put(os.path.join(self.repo, "sub", "ok.cc"), GOOD + "\n")
        env = dict(self.env, CDPATH=self.tmp)
        r = subprocess.run(
            ["bash", "../tools/format.sh", "--check", "--base", base],
            cwd=os.path.join(self.repo, "sub"),
            env=env,
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        self.assertIn("1 file(s) clean", r.stdout)

    # REQ-DEV-36: concurrent format.sh runs on a cold or
    # version-bumped cache serialize install via lock + staging atomic swap and
    # rewrite staged console-script shebangs to the final cache path.
    def test_concurrent_cold_and_version_bump_setup_is_serialized(self):
        self.git("init", "-q", "-b", "main")
        put(os.path.join(self.repo, "tracked.cc"), GOOD)
        self.git("add", "-A")
        self.git("commit", "-q", "-m", "base")
        base = self.git("rev-parse", "HEAD")

        cache_root = os.path.join(self.tmp, "cold_cache")
        uv_log = os.path.join(self.tmp, "uv_installs")
        bin_dir = os.path.join(self.tmp, "uv_bin")
        uv_stub = os.path.join(bin_dir, "uv")
        put(
            uv_stub,
            "#!/bin/sh\n"
            'if [ "$1" = venv ]; then\n'
            '  venv_dir="$3"\n'
            '  mkdir -p "$venv_dir/bin"\n'
            f'  ln -sf {shlex.quote(sys.executable)} "$venv_dir/bin/python"\n'
            '  exit 0\n'
            'fi\n'
            'if [ "$1" = pip ] && [ "$2" = install ]; then\n'
            '  py_path="$5"\n'
            '  bin_path="$(dirname "$py_path")"\n'
            '  echo "install" >> "$UV_LOG"\n'
            '  sleep 0.2\n'
            '  cat > "$bin_path/clang-format" <<EOF\n'
            '#!/bin/sh\n'
            '# VENV_PY=$py_path\n'
            'if [ "\\$1" = --version ]; then echo "clang-format version 18.1.8"; exit 0; fi\n'
            'exit 0\n'
            'EOF\n'
            '  printf "#!/bin/sh\\n# VENV_PY=%s\\nexit 0\\n" "$py_path" > "$bin_path/clang-tidy"\n'
            '  chmod 755 "$bin_path/clang-format" "$bin_path/clang-tidy"\n'
            '  exit 0\n'
            'fi\n'
            'exit 1\n',
        )
        os.chmod(uv_stub, 0o755)

        env = dict(
            self.env,
            XDG_CACHE_HOME=cache_root,
            PATH=bin_dir + os.pathsep + self.env.get("PATH", ""),
            UV_LOG=uv_log,
        )
        home = os.path.join(cache_root, "talos", "clang-18")

        for label in ("cold", "version_bump"):
            with self.subTest(phase=label):
                if label == "version_bump":
                    put(os.path.join(home, "version"), "18.0.0\n")
                    os.remove(uv_log)
                procs = [
                    subprocess.Popen(
                        ["bash", "tools/format.sh", "--check", "--base", base],
                        cwd=self.repo,
                        env=env,
                        stdout=subprocess.PIPE,
                        stderr=subprocess.PIPE,
                        text=True,
                    )
                    for _ in range(2)
                ]
                results = [p.communicate(timeout=30) for p in procs]
                for p, (out, err) in zip(procs, results):
                    self.assertEqual(p.returncode, 0, out + err)
                with open(uv_log, encoding="utf-8") as f:
                    installs = f.read().splitlines()
                self.assertEqual(len(installs), 1, installs)
                with open(os.path.join(home, "version"), encoding="utf-8") as f:
                    self.assertEqual(f.read().strip(), "18.1.8")
                with open(os.path.join(home, "venv", "bin", "clang-format"),
                          encoding="utf-8") as f:
                    cf_text = f.read()
                self.assertIn(os.path.join(home, "venv", "bin", "python"),
                              cf_text)
                self.assertNotIn(".staging.", cf_text)

    # REQ-DEV-36: --all prints `bash tools/format.sh --fix --all` (never
    # `--base --all`), refuses `--base --all`, prints a unified diff on check
    # mismatch, and cleans up all temp files.
    def test_all_fix_hint_and_unified_diff_output(self):
        self.git("init", "-q", "-b", "main")
        put(os.path.join(self.repo, "bad.cc"), BAD)
        self.git("add", "-A")
        self.git("commit", "-q", "-m", "base")
        base = self.git("rev-parse", "HEAD")

        fmt_tmp = os.path.join(self.tmp, "fmt_diff_tmp")
        os.makedirs(fmt_tmp)
        env = dict(self.env, TMPDIR=fmt_tmp)

        r_all = subprocess.run(
            ["bash", "tools/format.sh", "--check", "--all"],
            cwd=self.repo, env=env, capture_output=True, text=True, check=False,
        )
        self.assertEqual(r_all.returncode, 1, r_all.stdout + r_all.stderr)
        self.assertIn("fix with: bash tools/format.sh --fix --all", r_all.stdout)
        self.assertNotIn("--base --all", r_all.stdout + r_all.stderr)
        self.assertIn("--- a/bad.cc", r_all.stderr)
        self.assertIn("+++ b/bad.cc", r_all.stderr)
        self.assertIn("-int f();  // MARKER_BAD", r_all.stderr)
        self.assertIn("+int f();  // MARKER_FIXED", r_all.stderr)
        self.assertEqual(os.listdir(fmt_tmp), [])

        # --base <ref> keeps printing --fix --base <ref>.
        put(os.path.join(self.repo, "added.cc"), BAD)
        r_base = subprocess.run(
            ["bash", "tools/format.sh", "--check", "--base", base],
            cwd=self.repo, env=env, capture_output=True, text=True, check=False,
        )
        self.assertEqual(r_base.returncode, 1, r_base.stdout + r_base.stderr)
        self.assertIn(f"fix with: bash tools/format.sh --fix --base {base}", r_base.stdout)
        self.assertIn("--- a/added.cc", r_base.stderr)

        # Invalid `--base --all` fails closed with exit 2.
        r_bad = subprocess.run(
            ["bash", "tools/format.sh", "--check", "--base", "--all"],
            cwd=self.repo, env=env, capture_output=True, text=True, check=False,
        )
        self.assertEqual(r_bad.returncode, 2, r_bad.stdout + r_bad.stderr)
        self.assertIn("use --all instead of --base --all", r_bad.stderr)

    # REQ-DEV-36: --check bounds large unified diffs and falls back to
    # clang-format's stderr diagnostics instead of swallowing them when
    # formatting fails.
    def test_check_bounds_large_diff_and_surfaces_formatter_errors(self):
        self.git("init", "-q", "-b", "main")
        big_bad = "".join(f"int f_{i}();  // MARKER_BAD\n" for i in range(250))
        put(os.path.join(self.repo, "big.cc"), big_bad)
        self.git("add", "-A")
        self.git("commit", "-q", "-m", "base")

        r = subprocess.run(
            ["bash", "tools/format.sh", "--check", "--all"],
            cwd=self.repo, env=self.env, capture_output=True, text=True, check=False,
        )
        self.assertEqual(r.returncode, 1, r.stdout + r.stderr)
        self.assertIn("diff truncated after 200 lines", r.stderr)
        self.assertIn("bash tools/format.sh --fix --all", r.stderr)
        self.assertLessEqual(len(r.stderr.splitlines()), 205)

        # Formatter error (no stdout emitted) surfaces stderr diagnostics.
        cf_path = os.path.join(
            self.tmp, "cache", "talos", "clang-18", "venv", "bin", "clang-format"
        )
        put(
            cf_path,
            "#!/bin/sh\n"
            'if [ "$1" = --version ]; then echo "clang-format version 18.1.8"; exit 0; fi\n'
            'echo "YAML:1:1: error: invalid .clang-format option" >&2\n'
            "exit 1\n",
        )
        os.chmod(cf_path, 0o755)
        r_err = subprocess.run(
            ["bash", "tools/format.sh", "--check", "--all"],
            cwd=self.repo, env=self.env, capture_output=True, text=True, check=False,
        )
        self.assertEqual(r_err.returncode, 1, r_err.stdout + r_err.stderr)
        self.assertIn("invalid .clang-format option", r_err.stderr)


if __name__ == "__main__":
    unittest.main()
