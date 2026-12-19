"""Unit, git-integration, and workflow-contract tests for tools/ci_changes.py."""

from __future__ import annotations

import io
import json
import os
import re
import subprocess
import sys
import tempfile
import unittest
from unittest import mock

from python.runfiles import Runfiles

from tools import ci_changes


def _runfile(rel_path: str) -> str:
    rf = Runfiles.Create()
    assert rf is not None
    resolved = rf.Rlocation(f"_main/{rel_path}")
    assert resolved and os.path.isfile(resolved), f"missing runfile: {rel_path}"
    return resolved


def _git(repo: str, *args: str) -> str:
    env = {
        **os.environ,
        "GIT_AUTHOR_NAME": "Test",
        "GIT_AUTHOR_EMAIL": "test@example.com",
        "GIT_COMMITTER_NAME": "Test",
        "GIT_COMMITTER_EMAIL": "test@example.com",
        "GIT_CONFIG_NOSYSTEM": "1",
        "GIT_CONFIG_GLOBAL": "/dev/null",
    }
    proc = subprocess.run(
        ["git", "-C", repo, *args],
        env=env,
        capture_output=True,
        text=True,
        check=True,
    )
    return proc.stdout.strip()


def _write(repo: str, rel: str, content: str) -> None:
    full = os.path.join(repo, rel)
    os.makedirs(os.path.dirname(full), exist_ok=True)
    with open(full, "w", encoding="utf-8") as f:
        f.write(content)


def _workflow_text() -> str:
    with open(
        _runfile(".github/workflows/continuous-integration.yaml"),
        encoding="utf-8",
    ) as f:
        return f.read()


class ClassifyChangesTest(unittest.TestCase):
    # REQ-DEV-52
    def test_non_pr_events_enable_every_key(self) -> None:
        for event in ("push", "workflow_dispatch", "schedule", "unknown"):
            flags, _ = ci_changes.classify_changes(
                ["docs/BENCH.md"], event=event, base_ref="main"
            )
            self.assertEqual(flags, ci_changes.all_true(), event)

    # REQ-DEV-52
    def test_non_main_pr_base_fails_closed_to_all_true(self) -> None:
        for base_ref in ("hardening/audit-wave-3", "feature/stacked", ""):
            flags, _ = ci_changes.classify_changes(
                ["docs/BENCH.md"], event="pull_request", base_ref=base_ref
            )
            self.assertEqual(flags, ci_changes.all_true(), base_ref)

    # REQ-DEV-52
    def test_empty_diff_fails_closed_to_all_true(self) -> None:
        for paths in ([], [""], ["./"]):
            with self.subTest(paths=paths):
                flags, _ = ci_changes.classify_changes(
                    paths, event="pull_request", base_ref="main"
                )
                self.assertEqual(flags, ci_changes.all_true(), paths)

    # REQ-DEV-52
    def test_pure_docs_pr_recommends_skipping_unrelated_jobs(self) -> None:
        flags, _ = ci_changes.classify_changes(
            [
                "docs/BENCH.md",
                "README.md",
                "TODO.md",
                ".agents/agents/reviewer.md",
                "scripts/README.md",
            ],
            event="pull_request",
            base_ref="main",
        )
        self.assertEqual(
            flags,
            {
                "rio_adapter": False,
                "rio_in_the_loop": False,
                "robot_repo": False,
                "buildifier": False,
                "cpp": False,
                "sanitizers": False,
            },
        )

    # REQ-DEV-52
    def test_requirements_and_robot_repo_docs_trigger_robot_repo_only(self) -> None:
        for path in ("docs/REQUIREMENTS.md", "examples/robot_repo/README.md"):
            with self.subTest(path=path):
                flags, _ = ci_changes.classify_changes(
                    [path], event="pull_request", base_ref="main"
                )
                self.assertEqual(
                    flags,
                    {
                        "rio_adapter": False,
                        "rio_in_the_loop": False,
                        "robot_repo": True,
                        "buildifier": False,
                        "cpp": False,
                        "sanitizers": False,
                    },
                    path,
                )

    # REQ-DEV-52
    def test_studio_frontend_web_assets_skip_cpp_rio_and_sanitizers(self) -> None:
        flags, _ = ci_changes.classify_changes(
            [
                "studio/src/app.ts",
                "studio/src/panels/drive.tsx",
                "studio/src/style.css",
                "studio/tests/core.test.ts",
                "studio/agent/server.ts",
                "studio/package.json",
                "studio/pnpm-lock.yaml",
            ],
            event="pull_request",
            base_ref="main",
        )
        self.assertTrue(flags["robot_repo"])
        self.assertFalse(flags["rio_adapter"])
        self.assertFalse(flags["rio_in_the_loop"])
        self.assertFalse(flags["buildifier"])
        self.assertFalse(flags["cpp"])
        self.assertFalse(flags["sanitizers"])

    # REQ-DEV-52
    def test_studio_non_web_paths_fail_closed_to_sanitizers(self) -> None:
        non_web_paths = (
            "studio/tests/faults/robot.toml",
            "studio/tests/browser/robot.toml",
            "studio/tests/browser/robot_manifest.bzl",
            "studio/tests/faults/robot_manifest.bzl",
            "studio/tests/browser/helpers_test.py",
            "studio/tests/launcher_graph_test.py",
            "studio/tests/foo_test.cc",
            "studio/src/native.cc",
            "studio/src/BUILD.bazel",
            "studio/agent/examples/rpc_client.py",
            "studio/BUILD.bazel",
        )
        for path in non_web_paths:
            with self.subTest(path=path):
                flags, _ = ci_changes.classify_changes(
                    [path], event="pull_request", base_ref="main"
                )
                self.assertTrue(flags["sanitizers"], path)
                self.assertTrue(flags["robot_repo"], path)

    # REQ-DEV-52
    def test_studio_bench_and_example_cpp_skip_only_unaffected_jobs(self) -> None:
        cases = (
            (
                "studio/bridge/main.cc",
                {
                    "rio_adapter": False,
                    "rio_in_the_loop": False,
                    "robot_repo": True,
                    "buildifier": False,
                    "cpp": True,
                    "sanitizers": True,
                },
            ),
            (
                "bench/main_processor/swerve_module/swerve_module.cc",
                {
                    "rio_adapter": False,
                    "rio_in_the_loop": True,
                    "robot_repo": False,
                    "buildifier": False,
                    "cpp": True,
                    "sanitizers": True,
                },
            ),
            (
                "examples/superstructure/cpp/elevator.cc",
                {
                    "rio_adapter": False,
                    "rio_in_the_loop": False,
                    "robot_repo": False,
                    "buildifier": False,
                    "cpp": True,
                    "sanitizers": True,
                },
            ),
        )
        for path, expected in cases:
            with self.subTest(path=path):
                flags, _ = ci_changes.classify_changes(
                    [path], event="pull_request", base_ref="main"
                )
                self.assertEqual(flags, expected, path)

    # REQ-DEV-52
    def test_frc_tree_classification_and_fail_closed(self) -> None:
        cases = (
            (
                "frc/drivetrain/swerve_drivetrain.cc",
                {
                    "rio_adapter": False,
                    "rio_in_the_loop": True,
                    "robot_repo": True,
                    "buildifier": False,
                    "cpp": True,
                    "sanitizers": True,
                },
            ),
            (
                "frc/kinematics/swerve.h",
                {
                    "rio_adapter": False,
                    "rio_in_the_loop": True,
                    "robot_repo": True,
                    "buildifier": False,
                    "cpp": True,
                    "sanitizers": True,
                },
            ),
            (
                "frc/drivetrain/BUILD",
                {
                    "rio_adapter": False,
                    "rio_in_the_loop": True,
                    "robot_repo": True,
                    "buildifier": True,
                    "cpp": False,
                    "sanitizers": True,
                },
            ),
            (
                "frc/simulation/field_glb.py",
                {
                    "rio_adapter": False,
                    "rio_in_the_loop": True,
                    "robot_repo": True,
                    "buildifier": False,
                    "cpp": False,
                    "sanitizers": True,
                },
            ),
            (
                "frc/drivetrain/drive_message.fbs",
                {
                    "rio_adapter": False,
                    "rio_in_the_loop": True,
                    "robot_repo": True,
                    "buildifier": False,
                    "cpp": False,
                    "sanitizers": True,
                },
            ),
            (
                "frc/trajectory/testdata/curve.traj",
                {
                    "rio_adapter": False,
                    "rio_in_the_loop": True,
                    "robot_repo": True,
                    "buildifier": False,
                    "cpp": False,
                    "sanitizers": True,
                },
            ),
            (
                "frc/unknown.xyz",
                {
                    "rio_adapter": False,
                    "rio_in_the_loop": True,
                    "robot_repo": True,
                    "buildifier": True,
                    "cpp": True,
                    "sanitizers": True,
                },
            ),
        )
        for path, expected in cases:
            with self.subTest(path=path):
                flags, _ = ci_changes.classify_changes(
                    [path], event="pull_request", base_ref="main"
                )
                self.assertEqual(flags, expected, path)

    # REQ-DEV-52
    def test_clang_configs_module_bazel_and_bazelrc_trigger_dependents(self) -> None:
        for path in ("studio/bridge/.clang-tidy", "MODULE.bazel", "user.bazelrc"):
            with self.subTest(path=path):
                flags, _ = ci_changes.classify_changes(
                    [path], event="pull_request", base_ref="main"
                )
                self.assertTrue(flags["cpp"], path)
                self.assertTrue(flags["sanitizers"], path)

        bazelrc_flags, _ = ci_changes.classify_changes(
            ["user.bazelrc"], event="pull_request", base_ref="main"
        )
        self.assertEqual(bazelrc_flags, ci_changes.all_true())

        root_tidy, _ = ci_changes.classify_changes(
            [".clang-tidy"], event="pull_request", base_ref="main"
        )
        self.assertTrue(root_tidy["rio_adapter"])
        self.assertTrue(root_tidy["cpp"])
        self.assertTrue(root_tidy["sanitizers"])
        self.assertFalse(root_tidy["buildifier"])

        root_fmt, _ = ci_changes.classify_changes(
            [".clang-format"], event="pull_request", base_ref="main"
        )
        self.assertEqual(
            root_fmt,
            {
                "rio_adapter": False,
                "rio_in_the_loop": False,
                "robot_repo": False,
                "buildifier": False,
                "cpp": True,
                "sanitizers": False,
            },
        )

    # REQ-DEV-52
    def test_unknown_files_new_workflows_scripts_and_clang18_fail_closed_across_all_keys(
        self,
    ) -> None:
        fail_closed_paths = (
            "unexpected_new_top_level_file.bin",
            "WORKSPACE",
            "Makefile",
            "new_dir/foo.txt",
            "new_dir/foo.cc",
            ".github/workflows/new-check.yaml",
            ".github/actions/other/action.yml",
            "sim.sh",
            "tools/clang18.sh",
            "tools/setup.sh",
            "tools/run_rio_clang_tidy.py",
            "tools/test_rio_in_the_loop.py",
            "tools/unknown_new_tool.py",
            "tools/unknown_new_tool.sh",
            "scripts/build-ci-image.sh",
            "scripts/cache-vm-cloud-init.yaml",
            "../talOS/node.cc",
            "bench/../talOS/node.cc",
            "bench/./foo.cc",
            ".",
            "docs/weird\nname.md",
            "/talOS/node.cc",
            "bench//foo.cc",
        )
        for path in fail_closed_paths:
            with self.subTest(path=path):
                flags, _ = ci_changes.classify_changes(
                    [path], event="pull_request", base_ref="main"
                )
                self.assertEqual(flags, ci_changes.all_true(), path)
                # Mixing with a safe doc file never masks a fail-closed path.
                mixed, _ = ci_changes.classify_changes(
                    ["docs/BENCH.md", path], event="pull_request", base_ref="main"
                )
                self.assertEqual(mixed, ci_changes.all_true(), path)

        # An unknown subdirectory under examples/ fails closed on robot_repo.
        new_ex, _ = ci_changes.classify_changes(
            ["examples/new_robot_repo/foo.cc"],
            event="pull_request",
            base_ref="main",
        )
        self.assertTrue(new_ex["robot_repo"])
        self.assertTrue(new_ex["cpp"])
        self.assertTrue(new_ex["sanitizers"])

    # REQ-DEV-52
    def test_self_change_triggers_every_key(self) -> None:
        for path in (
            "tools/ci_changes.py",
            ".github/workflows/continuous-integration.yaml",
            ".github/actions/gcp-spot-run/action.yml",
            "scripts/gcp-spot-run.sh",
            "scripts/gcp-cicd.env.sh",
        ):
            flags, _ = ci_changes.classify_changes(
                [path], event="pull_request", base_ref="main"
            )
            self.assertEqual(flags, ci_changes.all_true(), path)

    # REQ-DEV-52
    def test_buildifier_and_starlark_detection(self) -> None:
        flags, _ = ci_changes.classify_changes(
            ["bench/main_processor/BUILD"],
            event="pull_request",
            base_ref="main",
        )
        self.assertTrue(flags["buildifier"])
        self.assertTrue(flags["rio_in_the_loop"])
        self.assertTrue(flags["sanitizers"])
        self.assertFalse(flags["cpp"])
        self.assertFalse(flags["rio_adapter"])
        self.assertFalse(flags["robot_repo"])

        # REPO.bazel is excluded from buildifier (buildifier treats it as .bzl),
        # but still triggers bazel-dependent jobs and sanitizers.
        repo_flags, _ = ci_changes.classify_changes(
            ["REPO.bazel"],
            event="pull_request",
            base_ref="main",
        )
        self.assertFalse(repo_flags["buildifier"])
        self.assertFalse(repo_flags["rio_adapter"])
        self.assertFalse(repo_flags["cpp"])
        self.assertTrue(repo_flags["rio_in_the_loop"])
        self.assertTrue(repo_flags["robot_repo"])
        self.assertTrue(repo_flags["sanitizers"])


class GitDiffAdversarialTest(unittest.TestCase):
    def _init_repo(self, root: str) -> str:
        _git(root, "init", "-b", "main")
        _write(root, "docs/guide.md", "hello\n")
        _write(root, "talOS/core.cc", "int f() { return 0; }\n")
        _write(root, "talOS/BUILD", "# build\n")
        _git(root, "add", ".")
        _git(root, "commit", "-m", "base")
        return _git(root, "rev-parse", "HEAD")

    # REQ-DEV-52
    def test_rename_from_docs_to_tools_triggers_destination(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            base = self._init_repo(tmp)
            os.makedirs(os.path.join(tmp, "tools"), exist_ok=True)
            _git(tmp, "mv", "docs/guide.md", "tools/guide.py")
            _git(tmp, "commit", "-m", "move docs to tools")
            paths = ci_changes.git_changed_paths(tmp, base)
            self.assertIn("docs/guide.md", paths)
            self.assertIn("tools/guide.py", paths)
            flags, _ = ci_changes.classify_changes(
                paths, event="pull_request", base_ref="main"
            )
            self.assertEqual(flags, ci_changes.all_true())

    # REQ-DEV-52
    def test_rename_from_cpp_to_docs_triggers_source(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            base = self._init_repo(tmp)
            _git(tmp, "mv", "talOS/core.cc", "docs/core.md")
            _git(tmp, "commit", "-m", "move cpp to docs")
            paths = ci_changes.git_changed_paths(tmp, base)
            self.assertIn("talOS/core.cc", paths)
            self.assertIn("docs/core.md", paths)
            flags, _ = ci_changes.classify_changes(
                paths, event="pull_request", base_ref="main"
            )
            self.assertTrue(flags["cpp"])
            self.assertTrue(flags["rio_adapter"])
            self.assertTrue(flags["rio_in_the_loop"])
            self.assertTrue(flags["robot_repo"])
            self.assertTrue(flags["sanitizers"])

    # REQ-DEV-52
    def test_deleted_cpp_and_build_files_still_trigger_jobs(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            base = self._init_repo(tmp)
            _git(tmp, "rm", "talOS/core.cc", "talOS/BUILD")
            _git(tmp, "commit", "-m", "delete cpp and BUILD")
            paths = ci_changes.git_changed_paths(tmp, base)
            self.assertIn("talOS/core.cc", paths)
            self.assertIn("talOS/BUILD", paths)
            flags, _ = ci_changes.classify_changes(
                paths, event="pull_request", base_ref="main"
            )
            self.assertEqual(flags, ci_changes.all_true())

    # REQ-DEV-52
    def test_spaces_and_quotes_in_filename_not_bypassed(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            base = self._init_repo(tmp)
            weird = 'talOS/weird "quoted" name.cc'
            _write(tmp, weird, "int g() { return 1; }\n")
            _git(tmp, "add", weird)
            _git(tmp, "commit", "-m", "quoted filename")
            paths = ci_changes.git_changed_paths(tmp, base)
            self.assertEqual(paths, [weird])
            flags, _ = ci_changes.classify_changes(
                paths, event="pull_request", base_ref="main"
            )
            self.assertTrue(flags["cpp"])
            self.assertTrue(flags["sanitizers"])

    # REQ-DEV-52
    def test_merge_commit_sees_all_branch_changes(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            base = self._init_repo(tmp)
            _git(tmp, "checkout", "-b", "side")
            _write(tmp, "controller_processor/rio/src/x.cpp", "// change\n")
            _git(tmp, "add", ".")
            _git(tmp, "commit", "-m", "rio change")
            _git(tmp, "checkout", "main")
            _write(tmp, "docs/other.md", "doc\n")
            _git(tmp, "add", ".")
            _git(tmp, "commit", "-m", "doc change")
            _git(tmp, "merge", "--no-ff", "side", "-m", "merge side")
            paths = ci_changes.git_changed_paths(tmp, base)
            flags, _ = ci_changes.classify_changes(
                paths, event="pull_request", base_ref="main"
            )
            self.assertTrue(flags["rio_adapter"])
            self.assertTrue(flags["cpp"])
            self.assertTrue(flags["sanitizers"])

    # REQ-DEV-52
    def test_empty_commit_and_cli_github_output(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            base = self._init_repo(tmp)
            _git(tmp, "commit", "--allow-empty", "-m", "empty")
            out_file = os.path.join(tmp, "gh_out")
            rc = ci_changes.main([
                "--event", "pull_request",
                "--base-ref", "main",
                "--base-sha", base,
                "--repo", tmp,
                "--github-output", out_file,
            ])
            self.assertEqual(rc, 0)
            with open(out_file, encoding="utf-8") as f:
                lines = dict(line.strip().split("=", 1) for line in f if line.strip())
            self.assertEqual(lines, {k: "true" for k in ci_changes.OUTPUT_KEYS})

    # REQ-DEV-52
    def test_main_fails_closed_on_git_error_without_writing_outputs(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            self._init_repo(tmp)
            for bad_base in (
                "0000000000000000000000000000000000000000",
                "--cached",
                "",
            ):
                with self.subTest(bad_base=bad_base):
                    out_file = os.path.join(tmp, f"gh_out_{len(bad_base)}")
                    err = io.StringIO()
                    with mock.patch("sys.stderr", err):
                        rc = ci_changes.main([
                            "--event", "pull_request",
                            "--base-ref", "main",
                            f"--base-sha={bad_base}",
                            "--repo", tmp,
                            "--github-output", out_file,
                        ])
                    self.assertNotEqual(rc, 0)
                    self.assertIn("ci_changes:", err.getvalue())
                    self.assertFalse(os.path.exists(out_file))


class ContractParityTest(unittest.TestCase):
    # REQ-DEV-52
    def test_prepush_delegates_path_gating_to_ci_changes(self) -> None:
        with open(_runfile("tools/prepush.sh"), encoding="utf-8") as f:
            prepush = f.read()
        self.assertIn("ci_changes.py", prepush)
        for stale_array in ("dependent_paths=(", "rio_paths=(", "rio_loop_paths=("):
            self.assertNotIn(
                stale_array,
                prepush,
                f"tools/prepush.sh should delegate to ci_changes.py instead of {stale_array}",
            )
        for key in ("robot_repo", "rio_adapter", "rio_in_the_loop"):
            self.assertIn(key, prepush)
        samples_by_key = {
            "robot_repo": (
                "examples/robot_repo/BUILD.bazel",
                "talOS/build/contract.bzl",
                "tools/new_robot.py",
            ),
            "rio_adapter": (
                "controller_processor/rio/src/main/cpp/Robot.cpp",
                "talOS/hardware/gateway.cc",
                "talOS/protocol/messages.h",
            ),
            "rio_in_the_loop": (
                "controller_processor/rio/src/main/cpp/Robot.cpp",
                "tools/test_rio_in_the_loop.py",
                "talOS/bridge/hardware_node.cc",
            ),
        }
        for key, samples in samples_by_key.items():
            predicate = ci_changes.SKIP_PREDICATES[key]
            for sample in samples:
                with self.subTest(key=key, sample=sample):
                    self.assertFalse(predicate(sample))
                    flags, _ = ci_changes.classify_changes(
                        [sample], event="pull_request", base_ref="main"
                    )
                    self.assertTrue(flags[key])

    def _split_workflow_jobs(self, wf: str) -> dict[str, str]:
        jobs_section = wf.split("\njobs:\n", 1)[1]
        jobs: dict[str, str] = {}
        current: str | None = None
        buf: list[str] = []
        for line in jobs_section.splitlines():
            if line.startswith("  ") and not line.startswith("   ") and line.rstrip().endswith(":"):
                if current is not None:
                    jobs[current] = "\n".join(buf)
                current = line.strip()[:-1]
                buf = []
            elif current is not None:
                buf.append(line)
        if current is not None:
            jobs[current] = "\n".join(buf)
        return jobs

    # REQ-DEV-52
    def test_workflow_declares_outputs_skip_guards_and_glob_parity(self) -> None:
        wf = _workflow_text()
        self.assertIn("name: Continuous Integration", wf)
        self.assertIn("name: Classify changed paths\n", wf)
        self.assertNotIn("(observing)", wf)
        self.assertIn("name: CI gate", wf)
        for key in ci_changes.OUTPUT_KEYS:
            self.assertIn(f"{key}: ${{{{ steps.classify.outputs.{key} }}}}", wf)

        # CI gate's gated_keys values must cover OUTPUT_KEYS exactly.
        gate_m = re.search(r"gated_keys\s*=\s*\{(.*?)\}", wf, re.S)
        self.assertIsNotNone(gate_m, "gated_keys dict missing from CI gate")
        gated_dict = dict(re.findall(r"'([^']+)'\s*:\s*'([^']+)'", gate_m.group(1)))
        self.assertEqual(set(gated_dict.values()), set(ci_changes.OUTPUT_KEYS))

        # Every gated job depends on `changes` with the exact fail-closed `if:`
        # guard, while `linux`, `macos`, and `lint` remain ungated.
        jobs = self._split_workflow_jobs(wf)
        for ungated in ("linux", "macos", "lint"):
            self.assertIn(ungated, jobs)
            body = jobs[ungated]
            self.assertNotIn("\n    needs:", "\n" + body, ungated)
            self.assertNotIn("needs.changes.", body, ungated)
        self.assertNotIn("\n    if:", "\n" + jobs["macos"])
        self.assertNotIn("workflow_dispatch", jobs["macos"])

        for job, key in gated_dict.items():
            self.assertIn(job, jobs)
            body = jobs[job]
            expected_if = (
                "    if: ${{ needs.changes.result == 'success' && "
                "(github.event_name != 'pull_request' || github.base_ref != 'main' || "
                f"needs.changes.outputs.{key} == 'true') }}}}"
            )
            self.assertIn("    needs: changes\n", body, job)
            self.assertIn(expected_if, body, job)

        # Bidirectional parity between buildifier job globs and BUILDIFIER_*.
        bf_m = re.search(
            r"Check changed Starlark files.*?git diff --name-only --diff-filter=d -z \"\$BASE\" HEAD -- \\\n(.*?)\|\s*xargs",
            wf,
            re.S,
        )
        self.assertIsNotNone(bf_m, "buildifier git diff block missing from workflow")
        bf_globs = re.findall(r"'([^']+)'", bf_m.group(1))
        self.assertTrue(bf_globs)
        for glob in bf_globs:
            sample = glob.replace("*", "pkg/sub")
            self.assertFalse(
                ci_changes.can_skip_buildifier(sample),
                f"buildifier glob {glob!r} ({sample!r}) skipped by can_skip_buildifier",
            )
            flags, _ = ci_changes.classify_changes(
                [sample], event="pull_request", base_ref="main"
            )
            self.assertTrue(flags["buildifier"], sample)
        for name in ci_changes.BUILDIFIER_BASENAMES:
            self.assertIn(name, bf_globs)
            self.assertIn(f"*/{name}", bf_globs)
        for suffix in ci_changes.BUILDIFIER_SUFFIXES:
            self.assertIn(f"*{suffix}", bf_globs)

        # Every positive extension glob in clang-format's git diff triggers cpp.
        cf_m = re.search(
            r"Check changed C/C\+\+ files.*?git diff --name-only --diff-filter=d -z \"\$BASE\" HEAD -- \\\n(.*?)\|\s*xargs",
            wf,
            re.S,
        )
        self.assertIsNotNone(cf_m, "clang-format git diff block missing from workflow")
        cf_globs = re.findall(r"'([^']+)'", cf_m.group(1))
        for glob in cf_globs:
            if glob.startswith(":!"):
                continue
            sample = "talOS/" + glob.replace("*", "sample")
            self.assertFalse(
                ci_changes.can_skip_cpp(sample),
                f"clang-format glob {glob!r} ({sample!r}) skipped by can_skip_cpp",
            )
            flags, _ = ci_changes.classify_changes(
                [sample], event="pull_request", base_ref="main"
            )
            self.assertTrue(flags["cpp"], sample)

    # REQ-DEV-52
    def test_ci_gate_script_enforces_fail_closed_skip_rules(
        self,
    ) -> None:
        wf = _workflow_text()
        m = re.search(
            r"name: Every required job passed[\s\S]*?python3 - <<'EOF'\n([\s\S]*?)\n        EOF",
            wf,
        )
        self.assertIsNotNone(m, "CI gate python block missing from workflow")
        gate_script = "\n".join(
            line[8:] if line.startswith("        ") else line
            for line in m.group(1).splitlines()
        )

        gated_jobs = (
            "sanitizers",
            "robot-repo",
            "rio-adapter",
            "rio-in-the-loop",
            "buildifier",
            "clang-format",
        )
        ungated_jobs = ("linux", "macos", "lint")

        _UNSET = object()

        def base_needs(
            changes_outputs: dict[str, str] | None | object = _UNSET,
            overrides: dict[str, str] | None = None,
        ) -> dict[str, dict[str, object]]:
            jobs = ("changes",) + ungated_jobs + gated_jobs
            needs: dict[str, dict[str, object]] = {
                j: {"result": "success"} for j in jobs
            }
            needs["changes"] = {
                "result": "success",
                "outputs": {k: "true" for k in ci_changes.OUTPUT_KEYS}
                if changes_outputs is _UNSET
                else changes_outputs,
            }
            for job, res in (overrides or {}).items():
                needs[job]["result"] = res
            return needs

        def run_gate(
            event: str, base_ref: str, needs: dict[str, dict[str, object]]
        ) -> subprocess.CompletedProcess[str]:
            env = {
                **os.environ,
                "EVENT": event,
                "BASE_REF": base_ref,
                "NEEDS": json.dumps(needs),
            }
            return subprocess.run(
                [sys.executable, "-c", gate_script],
                env=env,
                capture_output=True,
                text=True,
                check=False,
            )

        all_false = {k: "false" for k in ci_changes.OUTPUT_KEYS}
        all_true = {k: "true" for k in ci_changes.OUTPUT_KEYS}

        # PR to main: all 6 gated jobs skipped when outputs are 'false' passes.
        all_gated_skipped = run_gate(
            "pull_request",
            "main",
            base_needs(all_false, {j: "skipped" for j in gated_jobs}),
        )
        self.assertEqual(
            all_gated_skipped.returncode,
            0,
            all_gated_skipped.stdout + all_gated_skipped.stderr,
        )
        self.assertIn("sanitizers: skipped  (skipped by changes)", all_gated_skipped.stdout)

        # PR to main: partial skip (one gated job skipped, others succeeded) passes.
        partial_outputs = {**all_true, "sanitizers": "false"}
        partial_ok = run_gate(
            "pull_request",
            "main",
            base_needs(partial_outputs, {"sanitizers": "skipped"}),
        )
        self.assertEqual(partial_ok.returncode, 0, partial_ok.stdout + partial_ok.stderr)

        # PR to main: all jobs succeeding passes.
        all_ok = run_gate("pull_request", "main", base_needs(all_true))
        self.assertEqual(all_ok.returncode, 0, all_ok.stdout + all_ok.stderr)

        # Skipping linux, macos, or lint ALWAYS fails CI gate on every event.
        self.assertNotIn("allowed_manual_skip", wf)
        for always_required in ("linux", "macos", "lint"):
            for event, base_ref in (
                ("pull_request", "main"),
                ("push", ""),
                ("workflow_dispatch", ""),
            ):
                with self.subTest(always_required_skipped=always_required, event=event):
                    res = run_gate(
                        event,
                        base_ref,
                        base_needs(all_false, {always_required: "skipped"}),
                    )
                    self.assertNotEqual(res.returncode, 0, res.stdout)

        for event, base_ref in (
            ("pull_request", "main"),
            ("push", ""),
            ("workflow_dispatch", ""),
        ):
            for bad_result in ("failure", "cancelled"):
                with self.subTest(macos_event=event, bad_result=bad_result):
                    res = run_gate(
                        event,
                        base_ref,
                        base_needs(all_false, {"macos": bad_result}),
                    )
                    self.assertNotEqual(res.returncode, 0, res.stdout)

        # Skipping a gated job when its output is 'true', missing, null, empty, or wrong case fails.
        for bad_outputs in (
            all_true,
            None,
            {k: "false" for k in ci_changes.OUTPUT_KEYS if k != "sanitizers"},
            {**all_false, "sanitizers": ""},
            {**all_false, "sanitizers": "False"},
        ):
            with self.subTest(bad_outputs=bad_outputs):
                res = run_gate(
                    "pull_request",
                    "main",
                    base_needs(bad_outputs, {"sanitizers": "skipped"}),
                )
                self.assertNotEqual(res.returncode, 0, res.stdout)

        # Any non-success result for `changes` fails CI gate even if outputs are 'false'.
        for bad_changes_res in ("failure", "cancelled", "skipped"):
            with self.subTest(changes_result=bad_changes_res):
                res = run_gate(
                    "pull_request",
                    "main",
                    base_needs(
                        all_false,
                        {"changes": bad_changes_res, "sanitizers": "skipped"},
                    ),
                )
                self.assertNotEqual(res.returncode, 0, res.stdout)

        # Missing `changes` job entry in NEEDS fails closed.
        missing_changes = base_needs(all_true)
        del missing_changes["changes"]
        self.assertNotEqual(
            run_gate("pull_request", "main", missing_changes).returncode, 0
        )

        # Non-PR events and stacked PRs (base_ref != 'main') NEVER accept skipped jobs.
        for event, base_ref in (
            ("push", "main"),
            ("push", ""),
            ("workflow_dispatch", ""),
            ("pull_request", "hardening/wave"),
        ):
            with self.subTest(event=event, base_ref=base_ref):
                res = run_gate(
                    event,
                    base_ref,
                    base_needs(all_false, {"sanitizers": "skipped"}),
                )
                self.assertNotEqual(res.returncode, 0, res.stdout)

        # Failure or cancellation of any job fails CI gate even if output is 'false'.
        for bad_result in ("failure", "cancelled"):
            with self.subTest(bad_result=bad_result):
                res = run_gate(
                    "pull_request",
                    "main",
                    base_needs(all_false, {"rio-adapter": bad_result}),
                )
                self.assertNotEqual(res.returncode, 0, res.stdout)

    # REQ-DEV-52
    def test_classify_step_runs_merge_base_copy_not_pr_head(self) -> None:
        wf = _workflow_text()
        m = re.search(
            r"name: Classify changed paths for downstream jobs[\s\S]*?run:\s*\|\n((?:        [^\n]*\n)+)",
            wf,
        )
        self.assertIsNotNone(m, "Classify changed paths run block missing from workflow")
        script = "\n".join(
            line[8:] if line.startswith("        ") else line
            for line in m.group(1).splitlines()
        )
        with open(ci_changes.__file__, encoding="utf-8") as f:
            real_classifier = f.read()

        def run_step(repo: str, base_sha: str) -> tuple[dict[str, str], str]:
            gh_out = os.path.join(repo, ".gh_out")
            if os.path.exists(gh_out):
                os.unlink(gh_out)
            with tempfile.TemporaryDirectory() as runner_tmp:
                env = {
                    **os.environ,
                    "EVENT": "pull_request",
                    "BASE_REF": "main",
                    "BASE": base_sha,
                    "GITHUB_OUTPUT": gh_out,
                    "RUNNER_TEMP": runner_tmp,
                }
                proc = subprocess.run(
                    ["bash", "-euo", "pipefail", "-c", script],
                    cwd=repo,
                    env=env,
                    capture_output=True,
                    text=True,
                    check=False,
                )
                self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
            with open(gh_out, encoding="utf-8") as f:
                outputs = dict(line.strip().split("=", 1) for line in f if line.strip())
            return outputs, proc.stdout + proc.stderr

        # Case 1: `$BASE` lacks tools/ci_changes.py; HEAD's malicious copy is ignored.
        with tempfile.TemporaryDirectory() as tmp:
            _git(tmp, "init", "-b", "main")
            _write(tmp, "README.md", "v1\n")
            _git(tmp, "add", ".")
            _git(tmp, "commit", "-m", "base without classifier")
            base = _git(tmp, "rev-parse", "HEAD")
            _write(tmp, "tools/ci_changes.py", "raise SystemExit(99)\n")
            _write(tmp, "talOS/node.cc", "// edit\n")
            _git(tmp, "add", ".")
            _git(tmp, "commit", "-m", "pr adding broken classifier")
            outputs, _ = run_step(tmp, base)
            self.assertEqual(outputs, {k: "true" for k in ci_changes.OUTPUT_KEYS})

        # Case 2: `$BASE` holds the real classifier; tampering HEAD's copy
        # cannot bypass classification.
        with tempfile.TemporaryDirectory() as tmp:
            _git(tmp, "init", "-b", "main")
            _write(tmp, "tools/ci_changes.py", real_classifier)
            _write(tmp, "docs/guide.md", "v1\n")
            _git(tmp, "add", ".")
            _git(tmp, "commit", "-m", "base with classifier")
            base = _git(tmp, "rev-parse", "HEAD")
            _write(
                tmp,
                "tools/ci_changes.py",
                "import sys; [print(f'{k}=false') for k in ('sanitizers',)]\n",
            )
            _write(tmp, "talOS/node.cc", "// edit\n")
            _git(tmp, "add", ".")
            _git(tmp, "commit", "-m", "pr tampering classifier")
            outputs, _ = run_step(tmp, base)
            self.assertEqual(outputs, {k: "true" for k in ci_changes.OUTPUT_KEYS})

        # Case 3: docs-only PR against `$BASE` holding the real classifier.
        with tempfile.TemporaryDirectory() as tmp:
            _git(tmp, "init", "-b", "main")
            _write(tmp, "tools/ci_changes.py", real_classifier)
            _write(tmp, "docs/guide.md", "v1\n")
            _git(tmp, "add", ".")
            _git(tmp, "commit", "-m", "base with classifier")
            base = _git(tmp, "rev-parse", "HEAD")
            _write(tmp, "docs/guide.md", "v2\n")
            _git(tmp, "add", ".")
            _git(tmp, "commit", "-m", "docs only")
            outputs, _ = run_step(tmp, base)
            self.assertEqual(outputs, {k: "false" for k in ci_changes.OUTPUT_KEYS})

        # Case 4: crashing `$BASE` copy warns and falls back to clean all-true
        # rather than failing `changes` or corrupting `$GITHUB_OUTPUT`.
        with tempfile.TemporaryDirectory() as tmp:
            _git(tmp, "init", "-b", "main")
            _write(
                tmp,
                "tools/ci_changes.py",
                "import sys\n"
                "out = sys.argv[sys.argv.index('--github-output') + 1]\n"
                "open(out, 'w').write('sanitizers=false\\n')\n"
                "raise SystemExit(1)\n",
            )
            _write(tmp, "docs/guide.md", "v1\n")
            _git(tmp, "add", ".")
            _git(tmp, "commit", "-m", "base with crashing classifier")
            base = _git(tmp, "rev-parse", "HEAD")
            _write(tmp, "tools/ci_changes.py", real_classifier)
            _git(tmp, "add", ".")
            _git(tmp, "commit", "-m", "fix classifier")
            outputs, log = run_step(tmp, base)
            self.assertEqual(outputs, {k: "true" for k in ci_changes.OUTPUT_KEYS})
            self.assertIn(
                "::warning::ci_changes: base copy exited nonzero",
                log,
            )

    def test_diff_base_step_handles_pull_request_dispatch_and_push_on_main(
        self,
    ) -> None:
        wf = _workflow_text()
        m = re.search(
            r"- &diff-base[\s\S]*?run:\s*\|\n((?:        [^\n]*\n)+)", wf
        )
        self.assertIsNotNone(m, "&diff-base run block missing from workflow")
        script = "\n".join(
            line[8:] if line.startswith("        ") else line
            for line in m.group(1).splitlines()
        )
        with tempfile.TemporaryDirectory() as tmp:
            _git(tmp, "init", "-b", "main")
            _write(tmp, "README.md", "v1\n")
            _git(tmp, "add", ".")
            _git(tmp, "commit", "-m", "c1")
            c1 = _git(tmp, "rev-parse", "HEAD")

            # Create a topic branch from c1, then advance main to c2 so
            # origin/main != merge-base(origin/main, topic).
            _git(tmp, "checkout", "-b", "topic")
            _write(tmp, "docs/topic.md", "topic1\n")
            _git(tmp, "add", ".")
            _git(tmp, "commit", "-m", "t1")
            _write(tmp, "docs/topic.md", "topic2\n")
            _git(tmp, "add", ".")
            _git(tmp, "commit", "-m", "t2")
            topic_head = _git(tmp, "rev-parse", "HEAD")

            _git(tmp, "checkout", "main")
            _write(tmp, "README.md", "v2\n")
            _git(tmp, "add", ".")
            _git(tmp, "commit", "-m", "c2")
            c2 = _git(tmp, "rev-parse", "HEAD")
            _git(tmp, "update-ref", "refs/remotes/origin/main", c2)

            def run_diff_base(
                event: str,
                before: str,
                base_ref: str = "",
                github_ref: str = "refs/heads/main",
            ) -> dict[str, str]:
                gh_env = os.path.join(tmp, f"gh_env_{event}_{len(before)}_{base_ref}")
                if os.path.exists(gh_env):
                    os.unlink(gh_env)
                env = {
                    **os.environ,
                    "EVENT": event,
                    "BEFORE": before,
                    "BASE_REF": base_ref,
                    "GITHUB_REF": github_ref,
                    "GITHUB_ENV": gh_env,
                    "DIFF_SCOPE": "branch",
                }
                proc = subprocess.run(
                    ["bash", "-euo", "pipefail", "-c", script],
                    cwd=tmp,
                    env=env,
                    capture_output=True,
                    text=True,
                    check=False,
                )
                self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
                with open(gh_env, encoding="utf-8") as f:
                    return dict(
                        line.rstrip("\n").split("=", 1) for line in f if "=" in line
                    )

            # Pull request on topic branch targeting main: BASE is merge-base c1
            # (not origin/main tip c2 and not HEAD~1), with no gap.
            _git(tmp, "checkout", "topic")
            pr = run_diff_base(
                "pull_request", "", base_ref="main", github_ref="refs/pull/1/merge"
            )
            self.assertEqual(pr["BASE"], c1)
            self.assertEqual(pr["COMMISSIONING_BASE"], c1)
            self.assertEqual(pr["COMMISSIONING_GAP"], "")
            self.assertNotEqual(pr["BASE"], topic_head)

            # Manual dispatch on main (empty BEFORE): diffs HEAD~1..HEAD, no gap.
            _git(tmp, "checkout", "main")
            dispatch = run_diff_base("workflow_dispatch", "")
            self.assertEqual(dispatch["BASE"], c1)
            self.assertEqual(dispatch["COMMISSIONING_BASE"], c1)
            self.assertEqual(dispatch["COMMISSIONING_GAP"], "")

            # Push to main creating main (all-zero BEFORE): must record a gap.
            create_push = run_diff_base("push", "0" * 40)
            self.assertNotEqual(create_push["COMMISSIONING_GAP"], "")

            # Fast-forward push to main with valid BEFORE: no gap, base is BEFORE.
            ff_push = run_diff_base("push", c1)
            self.assertEqual(ff_push["BASE"], c1)
            self.assertEqual(ff_push["COMMISSIONING_BASE"], c1)
            self.assertEqual(ff_push["COMMISSIONING_GAP"], "")

    # REQ-DEV-52
    def test_all_workflows_and_actions_are_sha_pinned_without_eval(self) -> None:
        gh_files = (
            ".github/actions/gcp-spot-run/action.yml",
            ".github/workflows/ci-cd.yml",
            ".github/workflows/code-proofs.yaml",
            ".github/workflows/continuous-integration.yaml",
            ".github/workflows/nightly.yaml",
            ".github/workflows/retry-unacquired.yaml",
            ".github/workflows/soak.yaml",
        )
        pinned_re = re.compile(
            r"^[A-Za-z0-9._-]+/[A-Za-z0-9._/-]+@[0-9a-f]{40}(?:\s+#\s*\S.*)?$"
        )
        for rel in gh_files:
            with open(_runfile(rel), encoding="utf-8") as f:
                text = f.read()
            self.assertNotRegex(
                text,
                r"(?<![A-Za-z0-9_])eval(?:\s|$)",
                f"{rel} must not invoke shell eval",
            )
            uses_count = 0
            for lineno, raw in enumerate(text.splitlines(), 1):
                m = re.match(r"^\s*(?:-\s*)?uses:\s*(.+?)\s*$", raw)
                if not m:
                    continue
                uses_count += 1
                ref = m.group(1)
                if ref.startswith("./"):
                    continue
                self.assertRegex(
                    ref,
                    pinned_re,
                    f"{rel}:{lineno}: third-party action must be 40-hex SHA-pinned: {ref!r}",
                )
            self.assertGreater(uses_count, 0, f"expected uses: entries in {rel}")

    # REQ-DEV-52
    def test_buildifier_pin_parser_validates_setup_sh_without_eval(self) -> None:
        wf = _workflow_text()
        m = re.search(
            r"name: Parse buildifier pin[\s\S]*?python3 - <<'EOF'\n([\s\S]*?)\n        EOF",
            wf,
        )
        self.assertIsNotNone(m, "Parse buildifier pin python block missing from workflow")
        parser_script = "\n".join(
            line[8:] if line.startswith("        ") else line
            for line in m.group(1).splitlines()
        )
        with open(_runfile("tools/setup.sh"), encoding="utf-8") as f:
            real_setup_sh = f.read()

        def run_parser(setup_content: str) -> tuple[subprocess.CompletedProcess[str], dict[str, str]]:
            with tempfile.TemporaryDirectory() as tmp:
                os.makedirs(os.path.join(tmp, "tools"), exist_ok=True)
                with open(os.path.join(tmp, "tools", "setup.sh"), "w", encoding="utf-8") as f:
                    f.write(setup_content)
                gh_env = os.path.join(tmp, "gh_env")
                proc = subprocess.run(
                    [sys.executable, "-c", parser_script],
                    cwd=tmp,
                    env={**os.environ, "GITHUB_ENV": gh_env},
                    capture_output=True,
                    text=True,
                    check=False,
                )
                parsed: dict[str, str] = {}
                if os.path.exists(gh_env):
                    with open(gh_env, encoding="utf-8") as f:
                        for line in f:
                            if "=" in line:
                                k, v = line.rstrip("\n").split("=", 1)
                                parsed[k] = v
                return proc, parsed

        proc, parsed = run_parser(real_setup_sh)
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
        self.assertRegex(parsed.get("BUILDIFIER_VERSION", ""), r"^[0-9]+\.[0-9]+\.[0-9]+$")
        self.assertRegex(parsed.get("BUILDIFIER_SHA256_amd64", ""), r"^[0-9a-f]{64}$")

        bad_cases = (
            'BUILDIFIER_VERSION="8.2.1; id"\nBUILDIFIER_SHA256_amd64="' + ("a" * 64) + '"\n',
            'BUILDIFIER_VERSION="8.2.1"\nBUILDIFIER_SHA256_amd64="not-a-sha"\n',
            'BUILDIFIER_VERSION="8.2.1"\n',
            'BUILDIFIER_VERSION="8.2.1"\nBUILDIFIER_VERSION="8.2.2"\nBUILDIFIER_SHA256_amd64="' + ("a" * 64) + '"\n',
        )
        for bad in bad_cases:
            with self.subTest(bad=bad):
                bad_proc, bad_parsed = run_parser(bad)
                self.assertNotEqual(bad_proc.returncode, 0)
                self.assertEqual(bad_parsed, {})

    # REQ-CONTRACT-48, REQ-DEV-32, REQ-DEV-52
    def test_downstream_robot_repo_is_parameterized(self) -> None:
        wf = _workflow_text()
        self.assertIn("vars.DOWNSTREAM_ROBOT_REPO", wf)
        self.assertIn("secrets.DOWNSTREAM_ROBOT_TOKEN", wf)
        self.assertIn("extra_repos:", wf)
        self.assertIn("tools/check_robot_repository.sh", wf)


if __name__ == "__main__":
    unittest.main()
