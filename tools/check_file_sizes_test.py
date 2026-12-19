"""Hermetic unit and CLI tests for tools/check_file_sizes.py."""

import io
import os
import subprocess
import sys
import tempfile
import unittest

from tools import check_file_sizes as sizes

SCRIPT_PATH = os.path.join(
    os.path.dirname(os.path.abspath(__file__)), "check_file_sizes.py"
)


def make_lines(count, trailing_newline=True):
    """Generates deterministic source bytes with exactly `count` lines."""
    if count <= 0:
        return b""
    body = "\n".join(f"// line {i}" for i in range(1, count + 1))
    if trailing_newline:
        body += "\n"
    return body.encode("utf-8")


def run_check(files, baseline_text="", base_state=None):
    out = io.StringIO()
    findings = sizes.check(
        sorted(files), files.get, baseline_text, out=out, base_state=base_state
    )
    return findings, out.getvalue()


def clean_git_env():
    env = {k: v for k, v in os.environ.items() if not k.startswith("GIT_")}
    env.update(
        GIT_CONFIG_GLOBAL=os.devnull,
        GIT_CONFIG_NOSYSTEM="1",
        GIT_AUTHOR_NAME="t",
        GIT_AUTHOR_EMAIL="t@example.com",
        GIT_COMMITTER_NAME="t",
        GIT_COMMITTER_EMAIL="t@example.com",
    )
    return env


class TempGitRepo:
    """Minimal hermetic scratch git repository for CLI tests."""

    def __init__(self, path, env):
        self.path = path
        self.env = env
        os.makedirs(self.path, exist_ok=True)
        self.git("init", "-q", "--template=", "-b", "main")

    def git(self, *args):
        proc = subprocess.run(
            ["git", *args],
            cwd=self.path,
            env=self.env,
            capture_output=True,
            text=True,
            check=True,
        )
        return proc.stdout.strip()

    def write(self, relpath, content):
        full = os.path.join(self.path, relpath)
        os.makedirs(os.path.dirname(full), exist_ok=True)
        mode = "wb" if isinstance(content, bytes) else "w"
        kwargs = {} if isinstance(content, bytes) else {"encoding": "utf-8"}
        with open(full, mode, **kwargs) as handle:
            handle.write(content)

    def commit_all(self, message="commit"):
        self.git("add", "-A")
        self.git("commit", "-qm", message)
        return self.git("rev-parse", "HEAD")

    def run_cli(self, *args, cwd=None):
        proc = subprocess.run(
            [sys.executable, SCRIPT_PATH, *args],
            cwd=self.path if cwd is None else cwd,
            env=self.env,
            capture_output=True,
            text=True,
        )
        return proc.returncode, proc.stdout + proc.stderr


class CheckFileSizesUnitTest(unittest.TestCase):
    # REQ-DEV-25: classify_path enforces thin headers (400), cohesive prod
    # sources (1000), test sources (1500), and skips excluded/generated/data
    # paths.
    def test_classification_and_exclusions(self):
        expected = (
            ("talOS/foo.h", ("header", sizes.HEADER_MAX_LINES)),
            ("talOS/foo.hpp", ("header", sizes.HEADER_MAX_LINES)),
            ("talOS/tests/helper.h", ("header", sizes.HEADER_MAX_LINES)),
            ("talOS/foo_test.h", ("header", sizes.HEADER_MAX_LINES)),
            ("talOS/foo.cc", ("prod", sizes.PROD_MAX_LINES)),
            ("controller_processor/rio/bar.cpp", ("prod", sizes.PROD_MAX_LINES)),
            ("tools/helper.py", ("prod", sizes.PROD_MAX_LINES)),
            ("tools/deploy.sh", ("prod", sizes.PROD_MAX_LINES)),
            ("tools/helper_test.sh", ("test", sizes.TEST_MAX_LINES)),
            ("studio/src/app.ts", ("prod", sizes.PROD_MAX_LINES)),
            ("studio/src/App.tsx", ("prod", sizes.PROD_MAX_LINES)),
            ("tools/test_rio_in_the_loop.py", ("prod", sizes.PROD_MAX_LINES)),
            ("talOS/foo_test.cc", ("test", sizes.TEST_MAX_LINES)),
            ("tools/bar_test.py", ("test", sizes.TEST_MAX_LINES)),
            ("talOS/rtms/test.cc", ("test", sizes.TEST_MAX_LINES)),
            ("studio/tests/drive.test.ts", ("test", sizes.TEST_MAX_LINES)),
            ("studio/src/foo.spec.tsx", ("test", sizes.TEST_MAX_LINES)),
            ("controller_processor/rio/src/test/cpp/a.cpp",
             ("test", sizes.TEST_MAX_LINES)),
            ("studio/src/__tests__/a.ts", ("test", sizes.TEST_MAX_LINES)),
            ("third_party/eigen/matrix.h", None),
            ("sub/third_party/x.cc", None),
            ("controller_processor/rio/vendordeps/x.h", None),
            ("studio/node_modules/pkg/index.ts", None),
            ("studio/src/generated/talos/frame.ts", None),
            ("talOS/schema/msg_generated.h", None),
            ("studio/src/api.generated.ts", None),
            ("docs/BENCH.md", None),
            ("talOS/config/robot.toml", None),
            ("tools/BUILD", None),
        )
        for path, verdict in expected:
            with self.subTest(path=path):
                self.assertEqual(sizes.classify_path(path), verdict)

    # REQ-DEV-25: exact boundary checks for header, prod, and test caps,
    # including files without trailing newlines and binary files.
    def test_category_caps_at_exact_boundaries(self):
        passing_files = {
            "a/thin.h": make_lines(sizes.HEADER_MAX_LINES),
            "a/thin_no_nl.hpp": make_lines(sizes.HEADER_MAX_LINES,
                                           trailing_newline=False),
            "a/prod.cc": make_lines(sizes.PROD_MAX_LINES),
            "a/prod.py": make_lines(sizes.PROD_MAX_LINES),
            "a/prod.sh": make_lines(sizes.PROD_MAX_LINES),
            "a/prod.tsx": make_lines(sizes.PROD_MAX_LINES),
            "a/unit_test.cc": make_lines(sizes.TEST_MAX_LINES),
            "a/tests/suite.ts": make_lines(sizes.TEST_MAX_LINES),
            "a/blob.h": b"\0" + make_lines(sizes.HEADER_MAX_LINES + 50),
        }
        findings, out = run_check(passing_files)
        self.assertEqual(findings, 0, out)
        self.assertIn("file-sizes: ok", out)

        for label, path, count, expected_cap in (
            ("oversized header", "a/fat.h", sizes.HEADER_MAX_LINES + 1,
             sizes.HEADER_MAX_LINES),
            ("oversized header no nl", "a/fat.hpp", sizes.HEADER_MAX_LINES + 1,
             sizes.HEADER_MAX_LINES),
            ("oversized prod cc", "a/big.cc", sizes.PROD_MAX_LINES + 1,
             sizes.PROD_MAX_LINES),
            ("oversized prod py", "a/big.py", sizes.PROD_MAX_LINES + 1,
             sizes.PROD_MAX_LINES),
            ("oversized prod sh", "a/big.sh", sizes.PROD_MAX_LINES + 1,
             sizes.PROD_MAX_LINES),
            ("oversized prod ts", "a/big.ts", sizes.PROD_MAX_LINES + 1,
             sizes.PROD_MAX_LINES),
            ("oversized test", "a/big_test.cc", sizes.TEST_MAX_LINES + 1,
             sizes.TEST_MAX_LINES),
            ("oversized test dir", "a/tests/big.py", sizes.TEST_MAX_LINES + 1,
             sizes.TEST_MAX_LINES),
        ):
            with self.subTest(label):
                no_nl = label.endswith("no nl")
                files = {path: make_lines(count, trailing_newline=not no_nl)}
                findings, out = run_check(files)
                self.assertEqual(findings, 1, out)
                self.assertIn(f"{path}: {count} lines exceeds", out)
                self.assertIn(str(expected_cap), out)

    # REQ-DEV-25: shrink-only baseline accepts exact matches, refuses growth by
    # 1 line, flags shrinking for ratchet-down, flags stale/non-oversized
    # entries, and rejects malformed/duplicate baselines.
    def test_baseline_ratchet_and_malformed_rejection(self):
        path = "talOS/legacy.h"
        base_lines = sizes.HEADER_MAX_LINES + 50
        baseline = f"# comment\n{path} {base_lines}\n"

        findings, out = run_check({path: make_lines(base_lines)}, baseline)
        self.assertEqual(findings, 0, out)
        self.assertIn("1 baselined: 1 header", out)

        # Growing by even 1 line fails.
        findings, out = run_check({path: make_lines(base_lines + 1)}, baseline)
        self.assertEqual(findings, 1, out)
        self.assertIn(f"exceeds baseline {base_lines}", out)

        # Shrinking while still oversized requires lowering the baseline.
        findings, out = run_check({path: make_lines(base_lines - 1)}, baseline)
        self.assertEqual(findings, 1, out)
        self.assertIn(f"shrank to {base_lines - 1}", out)

        # Shrinking to <= cap requires deleting the stale entry.
        findings, out = run_check(
            {path: make_lines(sizes.HEADER_MAX_LINES)}, baseline
        )
        self.assertEqual(findings, 1, out)
        self.assertIn("remove stale baseline entry", out)

        # Deleted or non-source file requires deleting the stale entry.
        findings, out = run_check({}, baseline)
        self.assertEqual(findings, 1, out)
        self.assertIn("remove stale baseline entry", out)

        # Malformed or duplicate baseline lines raise CannotCheck.
        for bad in ("bad_line_no_count\n", f"{path} 0\n", f"{path} abc\n",
                    f"{path} 450\n{path} 450\n"):
            with self.subTest(bad=bad):
                with self.assertRaises(sizes.CannotCheck):
                    sizes.parse_baseline(bad)


class CheckFileSizesCliTest(unittest.TestCase):
    # REQ-DEV-25: --base refuses raising an existing cap, adding a new baseline
    # entry, or bypassing via a merge commit, while allowing shrinking,
    # deletion, and true git renames that do not raise their cap.
    def test_cli_base_refuses_growth_and_allows_shrink_and_rename(self):
        env = clean_git_env()
        with tempfile.TemporaryDirectory() as tmp:
            repo = TempGitRepo(os.path.join(tmp, "repo"), env)
            cap_h = sizes.HEADER_MAX_LINES + 20
            repo.write("pkg/legacy.h", make_lines(cap_h))
            repo.write(
                sizes.DEFAULT_BASELINE_RELPATH,
                sizes.format_baseline({"pkg/legacy.h": cap_h}),
            )
            base_rev = repo.commit_all("initial with baseline")

            code, out = repo.run_cli("--base", base_rev)
            self.assertEqual(code, sizes.EXIT_OK, out)
            self.assertIn("baseline held to base", out)

            # Raising cap + growing file in one commit passes without --base
            # and fails under --base.
            repo.write("pkg/legacy.h", make_lines(cap_h + 1))
            repo.write(
                sizes.DEFAULT_BASELINE_RELPATH,
                sizes.format_baseline({"pkg/legacy.h": cap_h + 1}),
            )
            repo.commit_all("raise cap")
            code, out = repo.run_cli()
            self.assertEqual(code, sizes.EXIT_OK, out)
            code, out = repo.run_cli("--base", base_rev)
            self.assertEqual(code, sizes.EXIT_FINDINGS, out)
            self.assertIn(f"cap {cap_h + 1} exceeds {cap_h}", out)

            # Reset to base_rev and try adding a new oversized file + entry.
            repo.git("reset", "--hard", base_rev)
            repo.write("pkg/new_fat.cc", make_lines(sizes.PROD_MAX_LINES + 5))
            repo.write(
                sizes.DEFAULT_BASELINE_RELPATH,
                sizes.format_baseline({
                    "pkg/legacy.h": cap_h,
                    "pkg/new_fat.cc": sizes.PROD_MAX_LINES + 5,
                }),
            )
            repo.commit_all("add new entry")
            code, out = repo.run_cli("--base", base_rev)
            self.assertEqual(code, sizes.EXIT_FINDINGS, out)
            self.assertIn("not in the baseline at the base", out)

            # Merge-commit bypass: feature adds entry, main moves on, feature
            # merges main; --base main still catches it.
            repo.git("checkout", "-q", "-b", "feature")
            repo.git("checkout", "-q", "main")
            repo.git("reset", "--hard", base_rev)
            repo.write("pkg/unrelated.py", make_lines(10))
            repo.commit_all("main advances")
            repo.git("checkout", "-q", "feature")
            repo.git("merge", "-q", "--no-ff", "-m", "merge main", "main")
            code, out = repo.run_cli("--base", "main")
            self.assertEqual(code, sizes.EXIT_FINDINGS, out)
            self.assertIn("pkg/new_fat.cc", out)

            # Shrinking and true git rename keeping or lowering cap pass.
            repo.git("checkout", "-q", "main")
            repo.git("mv", "pkg/legacy.h", "pkg/renamed.h")
            repo.write("pkg/renamed.h", make_lines(cap_h - 5))
            repo.write(
                sizes.DEFAULT_BASELINE_RELPATH,
                sizes.format_baseline({"pkg/renamed.h": cap_h - 5}),
            )
            repo.commit_all("rename and shrink")
            code, out = repo.run_cli("--base", base_rev)
            self.assertEqual(code, sizes.EXIT_OK, out)

            # Rename that raises its cap fails under --base.
            repo.write("pkg/renamed.h", make_lines(cap_h + 2))
            repo.write(
                sizes.DEFAULT_BASELINE_RELPATH,
                sizes.format_baseline({"pkg/renamed.h": cap_h + 2}),
            )
            repo.commit_all("rename grew past old cap")
            code, out = repo.run_cli("--base", base_rev)
            self.assertEqual(code, sizes.EXIT_FINDINGS, out)
            self.assertIn("renamed from `pkg/legacy.h`", out)

    # REQ-DEV-25: --base handles absence of the baseline file at the merge base
    # cleanly: pre-existing oversized files may be baselined at <= their base
    # line count, while newly oversized or grown files are refused.
    def test_cli_base_when_baseline_absent_at_base(self):
        env = clean_git_env()
        with tempfile.TemporaryDirectory() as tmp:
            repo = TempGitRepo(os.path.join(tmp, "repo"), env)
            pre_lines = sizes.HEADER_MAX_LINES + 30
            repo.write("pkg/preexisting.h", make_lines(pre_lines))
            repo.write("pkg/small.h", make_lines(sizes.HEADER_MAX_LINES - 10))
            base_no_file = repo.commit_all("before baseline existed")

            # Bootstrapping the baseline for pre-existing debt passes --base.
            code, out = repo.run_cli("--update-baseline")
            self.assertEqual(code, sizes.EXIT_OK, out)
            repo.commit_all("introduce baseline")
            code, out = repo.run_cli("--base", base_no_file)
            self.assertEqual(code, sizes.EXIT_OK, out)

            # Growing the pre-existing file in the bootstrap branch fails.
            repo.write("pkg/preexisting.h", make_lines(pre_lines + 1))
            code, out = repo.run_cli("--update-baseline")
            self.assertEqual(code, sizes.EXIT_OK, out)
            code, out = repo.run_cli("--base", base_no_file)
            self.assertEqual(code, sizes.EXIT_FINDINGS, out)
            self.assertIn(f"exceeds {pre_lines}", out)

            # Growing a previously small file past the cap fails.
            repo.write("pkg/preexisting.h", make_lines(pre_lines))
            repo.write("pkg/small.h", make_lines(sizes.HEADER_MAX_LINES + 5))
            code, out = repo.run_cli("--update-baseline")
            self.assertEqual(code, sizes.EXIT_OK, out)
            code, out = repo.run_cli("--base", base_no_file)
            self.assertEqual(code, sizes.EXIT_FINDINGS, out)
            self.assertIn("pkg/small.h", out)
            self.assertIn("not oversized at the base", out)

            # Adding a brand-new oversized file + baseline in one commit fails.
            repo.write("pkg/small.h", make_lines(sizes.HEADER_MAX_LINES - 10))
            repo.write("pkg/brand_new.cc", make_lines(sizes.PROD_MAX_LINES + 10))
            repo.git("add", "pkg/brand_new.cc")
            code, out = repo.run_cli("--update-baseline")
            self.assertEqual(code, sizes.EXIT_OK, out)
            repo.commit_all("add brand-new oversized file with baseline")
            code, out = repo.run_cli("--base", base_no_file)
            self.assertEqual(code, sizes.EXIT_FINDINGS, out)
            self.assertIn("pkg/brand_new.cc", out)
            self.assertIn("not oversized at the base", out)

    # REQ-DEV-25: --root and --baseline support checking an external repository
    # from another working directory, and --update-baseline regenerates cleanly.
    def test_cli_external_root_custom_baseline_and_update(self):
        env = clean_git_env()
        with tempfile.TemporaryDirectory() as tmp:
            caller_dir = os.path.join(tmp, "caller")
            os.makedirs(caller_dir)
            ext = TempGitRepo(os.path.join(tmp, "external_repo"), env)
            ext.write("src/big.h", make_lines(sizes.HEADER_MAX_LINES + 15))
            ext.write("src/big_test.py", make_lines(sizes.TEST_MAX_LINES + 20))
            ext.write("src/ok.cc", make_lines(200))
            base_rev = ext.commit_all("initial external repo")

            custom = "config/file_sizes.txt"
            # Explicit missing --baseline fails closed with exit 2.
            code, out = ext.run_cli(
                "--root", ext.path, "--baseline", custom, cwd=caller_dir
            )
            self.assertEqual(code, sizes.EXIT_CANNOT_CHECK, out)
            self.assertIn("baseline not found", out)

            # --update-baseline writes sorted entries into the external repo.
            code, out = ext.run_cli(
                "--root", ext.path, "--baseline", custom, "--update-baseline",
                cwd=caller_dir,
            )
            self.assertEqual(code, sizes.EXIT_OK, out)
            self.assertIn("wrote 2 entries", out)
            self.assertIn("1 header, 0 prod, 1 test", out)
            ext.commit_all("add external baseline")

            code, out = ext.run_cli(
                "--root", ext.path, "--baseline", custom, "--base", base_rev,
                cwd=caller_dir,
            )
            self.assertEqual(code, sizes.EXIT_OK, out)

            # Shrink one below cap and one still above cap: check flags both,
            # then --update-baseline drops the first and lowers the second.
            ext.write("src/big.h", make_lines(sizes.HEADER_MAX_LINES - 5))
            ext.write("src/big_test.py", make_lines(sizes.TEST_MAX_LINES + 5))
            code, out = ext.run_cli(
                "--root", ext.path, "--baseline", custom, cwd=caller_dir
            )
            self.assertEqual(code, sizes.EXIT_FINDINGS, out)
            self.assertIn("remove stale baseline entry", out)
            self.assertIn(f"shrank to {sizes.TEST_MAX_LINES + 5}", out)

            code, out = ext.run_cli(
                "--root", ext.path, "--baseline", custom, "--update-baseline",
                cwd=caller_dir,
            )
            self.assertEqual(code, sizes.EXIT_OK, out)
            self.assertIn("wrote 1 entries", out)

            code, out = ext.run_cli(
                "--root", ext.path, "--baseline", custom, "--base", base_rev,
                cwd=caller_dir,
            )
            self.assertEqual(code, sizes.EXIT_OK, out)

    # REQ-DEV-25: CLI fails closed (exit 2) on bad arguments, unknown --base,
    # non-git/missing --root, and symlinked baselines.
    def test_cli_fails_closed_on_invalid_inputs_and_symlinks(self):
        env = clean_git_env()
        with tempfile.TemporaryDirectory() as tmp:
            repo = TempGitRepo(os.path.join(tmp, "repo"), env)
            repo.write("src/ok.h", make_lines(20))
            base_rev = repo.commit_all("clean")

            for bad_args in (
                ("--unknown",),
                ("--base",),
                ("--base", ""),
                ("--root",),
                ("--baseline",),
                ("--update-baseline", "--base", base_rev),
                ("--base", "no-such-revision"),
                ("--root", os.path.join(tmp, "does-not-exist")),
                ("--root", tmp),
            ):
                with self.subTest(bad_args=bad_args):
                    code, _ = repo.run_cli(*bad_args)
                    self.assertEqual(code, sizes.EXIT_CANNOT_CHECK)

            # Symlinked baseline refused in check and --update-baseline modes.
            link_path = os.path.join(repo.path, sizes.DEFAULT_BASELINE_RELPATH)
            os.makedirs(os.path.dirname(link_path), exist_ok=True)
            os.symlink(os.path.join(repo.path, "src/ok.h"), link_path)
            for args in ((), ("--update-baseline",)):
                with self.subTest(symlink_args=args):
                    code, out = repo.run_cli(*args)
                    self.assertEqual(code, sizes.EXIT_CANNOT_CHECK, out)
                    self.assertIn("symlinked baseline", out)


if __name__ == "__main__":
    unittest.main()
