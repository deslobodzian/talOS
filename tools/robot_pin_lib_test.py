"""Unit tests for tools/robot_pin_lib.py."""

import os
import subprocess
import tempfile
import unittest
from unittest import mock

from tools import robot_pin_lib as pin

SAMPLE_LOCAL_OVERRIDES = {
    "extra_mod": "extra_mod",
    "nested_mod": "extra_mod/third_party/nested-mod",
}


def _git_env():
    return dict(
        os.environ,
        GIT_AUTHOR_NAME="test",
        GIT_AUTHOR_EMAIL="test@example.com",
        GIT_COMMITTER_NAME="test",
        GIT_COMMITTER_EMAIL="test@example.com",
    )


class RobotPinLibUnitTest(unittest.TestCase):
    # REQ-DEV-30
    def test_bazel_deps_parses_literals_and_ignores_comments(self):
        sample = """
# bazel_dep(name = "rules_cc", version = "0.0.1")
bazel_dep(name = "apple_support", version = "2.0.0")
bazel_dep(name = "rules_cc", version = "0.2.22")
bazel_dep("nlohmann_json", "3.12.0.bcr.1")
bazel_dep(name = "unversioned")
"""
        parsed = pin.bazel_deps(sample)
        self.assertEqual(
            parsed,
            {
                "apple_support": "2.0.0",
                "rules_cc": "0.2.22",
                "nlohmann_json": "3.12.0.bcr.1",
                "unversioned": None,
            },
        )
        self.assertEqual(
            list(parsed),
            ["apple_support", "rules_cc", "nlohmann_json", "unversioned"],
        )
        self.assertIsNone(pin.check_apple_support_order(parsed))

    # REQ-DEV-30
    def test_bazel_deps_rejects_duplicates_and_non_literals(self):
        with self.assertRaises(ValueError):
            pin.bazel_deps(
                'bazel_dep(name = "rules_cc", version = "1.0")\n'
                'bazel_dep(name = "rules_cc", version = "2.0")\n'
            )
        with self.assertRaises(ValueError):
            pin.bazel_deps("bazel_dep(name = VAR, version = '1.0')\n")
        with self.assertRaises(ValueError):
            pin.bazel_deps("bazel_dep(name = 'rules_cc', version = VER)\n")

    # REQ-DEV-30
    def test_apple_support_order_rejects_reversed_or_missing(self):
        reversed_deps = pin.bazel_deps(
            """
bazel_dep(name = "rules_cc", version = "0.2.22")
bazel_dep(name = "apple_support", version = "2.0.0", repo_name = "build_bazel_apple_support")
"""
        )
        err = pin.check_apple_support_order(reversed_deps)
        self.assertIsNotNone(err)
        self.assertIn("before rules_cc", err)
        missing_deps = pin.bazel_deps(
            'bazel_dep(name = "rules_cc", version = "0.2.22")\n'
        )
        self.assertIn(
            "apple_support", pin.check_apple_support_order(missing_deps)
        )

    # REQ-DEV-30
    def test_local_path_overrides_and_shared_deps_reject_mismatches(self):
        sample = """
# local_path_override(module_name = "extra_mod", path = "wrong")
local_path_override(module_name = "extra_mod", path = "extra_mod")
local_path_override("nested_mod", "extra_mod/third_party/nested-mod")
"""
        parsed = pin.local_path_overrides(sample)
        self.assertEqual(parsed, SAMPLE_LOCAL_OVERRIDES)
        with self.assertRaises(ValueError):
            pin.local_path_overrides(
                sample + 'local_path_override("extra_mod", "x")\n'
            )

        with tempfile.TemporaryDirectory() as tmp:
            mod_dir = os.path.join(tmp, "extra_mod")
            nested_dir = os.path.join(mod_dir, "third_party", "nested-mod")
            os.makedirs(nested_dir)
            open(os.path.join(mod_dir, "MODULE.bazel"), "w").close()
            open(os.path.join(nested_dir, "MODULE.bazel"), "w").close()

            self.assertIsNone(
                pin.check_local_path_overrides(
                    parsed, SAMPLE_LOCAL_OVERRIDES, tmp
                )
            )
            self.assertIn(
                "missing local_path_override",
                pin.check_local_path_overrides(
                    {"extra_mod": "extra_mod"}, SAMPLE_LOCAL_OVERRIDES, tmp
                ),
            )
            self.assertIn(
                "expected 'extra_mod'",
                pin.check_local_path_overrides(
                    {
                        "extra_mod": "../extra_mod",
                        "nested_mod": "extra_mod/third_party/nested-mod",
                    },
                    SAMPLE_LOCAL_OVERRIDES,
                    tmp,
                ),
            )

            os.remove(os.path.join(nested_dir, "MODULE.bazel"))
            self.assertIn(
                "has no MODULE.bazel",
                pin.check_local_path_overrides(
                    parsed, SAMPLE_LOCAL_OVERRIDES, tmp
                ),
            )

            external = os.path.join(tmp, "outside")
            os.makedirs(external)
            open(os.path.join(external, "MODULE.bazel"), "w").close()
            os.rmdir(nested_dir)
            os.symlink(external, nested_dir)
            self.assertIn(
                "resolves to",
                pin.check_local_path_overrides(
                    parsed, SAMPLE_LOCAL_OVERRIDES, tmp
                ),
            )

        robot = {"apple_support": "2.0.0", "rules_cc": "0.2.22", "extra": "1.0"}
        other = {"apple_support": "2.0.0", "rules_cc": "0.2.22", "extra": "2.0"}
        self.assertIn(
            "extra",
            pin.check_shared_deps(
                robot,
                other,
                ("apple_support", "rules_cc"),
                "robot/MODULE.bazel",
                "other/MODULE.bazel",
                "other",
            ),
        )
        self.assertIn(
            "expected shared bazel_deps",
            pin.check_shared_deps(
                {"apple_support": "2.0.0"},
                {"apple_support": "2.0.0"},
                ("apple_support", "rules_cc"),
                "robot/MODULE.bazel",
                "other/MODULE.bazel",
                "other",
            ),
        )

    # REQ-DEV-30
    def test_default_python_and_bazelrc_parity_helpers(self):
        sample = """
# python.toolchain(python_version = "3.9", is_default = True)
python.toolchain(python_version = "3.11", is_default = False)
python.toolchain(python_version = "3.12", is_default = True)
"""
        self.assertEqual(pin.default_python(sample), "3.12")
        self.assertIsNone(
            pin.default_python(
                'python.toolchain(python_version = "3.12", is_default = False)\n'
            )
        )

        with tempfile.TemporaryDirectory() as tmp:
            ws = os.path.join(tmp, "robot")
            talos = os.path.join(ws, "talos")
            os.makedirs(os.path.join(talos, "tools"))
            with open(
                os.path.join(talos, "talos.bazelrc"), "w", encoding="utf-8"
            ) as handle:
                handle.write("build --cxxopt=-std=c++23\n")
            with open(
                os.path.join(talos, ".bazelversion"), "w", encoding="utf-8"
            ) as handle:
                handle.write("8.2.1\n")
            with open(
                os.path.join(ws, ".bazelversion"), "w", encoding="utf-8"
            ) as handle:
                handle.write("8.2.1\n")

            status_script = os.path.join(talos, "tools", "workspace_status.sh")
            with open(status_script, "w", encoding="utf-8") as handle:
                handle.write("#!/bin/sh\necho STABLE_X 1\n")
            os.chmod(status_script, 0o755)

            bazelrc = os.path.join(ws, ".bazelrc")
            with open(bazelrc, "w", encoding="utf-8") as handle:
                handle.write(
                    "# comment\n"
                    "import %workspace%/talos/talos.bazelrc\n"
                    "build:release --workspace_status_command=%workspace%/talos/tools/workspace_status.sh\n"
                )
            self.assertIsNone(
                pin.check_bazelrc_imports_talos(
                    bazelrc, ws, talos, fetched=False
                )
            )
            self.assertIsNone(
                pin.check_bazel_version_matches(
                    os.path.join(ws, ".bazelversion"), talos
                )
            )
            self.assertIsNone(pin.check_workspace_status_commands(bazelrc, ws))

            # try-import must be rejected.
            with open(bazelrc, "w", encoding="utf-8") as handle:
                handle.write("try-import %workspace%/talos/talos.bazelrc\n")
            self.assertIn(
                "try-import does not count",
                pin.check_bazelrc_imports_talos(
                    bazelrc, ws, talos, fetched=False
                ),
            )

            # Fetched (@talos in external/) accepts a byte-identical copy.
            copied = os.path.join(ws, "copied.bazelrc")
            with open(copied, "w", encoding="utf-8") as handle:
                handle.write("build --cxxopt=-std=c++23\n")
            with open(bazelrc, "w", encoding="utf-8") as handle:
                handle.write("import %workspace%/copied.bazelrc\n")
            self.assertIsNone(
                pin.check_bazelrc_imports_talos(
                    bazelrc, ws, talos, fetched=True
                )
            )

            # Mismatched .bazelversion is caught.
            with open(
                os.path.join(ws, ".bazelversion"), "w", encoding="utf-8"
            ) as handle:
                handle.write("7.4.0\n")
            self.assertIn(
                "8.2.1",
                pin.check_bazel_version_matches(
                    os.path.join(ws, ".bazelversion"), talos
                ),
            )

            # Non-executable workspace_status_command is caught.
            os.chmod(status_script, 0o644)
            with open(bazelrc, "w", encoding="utf-8") as handle:
                handle.write(
                    "build --workspace_status_command %workspace%/talos/tools/workspace_status.sh\n"
                )
            self.assertIn(
                "not an executable file",
                pin.check_workspace_status_commands(bazelrc, ws),
            )

            # Bare `talos-workspace-status` passes when talOS ships workspace_status.py.
            with open(bazelrc, "w", encoding="utf-8") as handle:
                handle.write(
                    "build:release --workspace_status_command=talos-workspace-status\n"
                )
            self.assertIsNone(pin.check_workspace_status_commands(bazelrc, ws))

            # Unknown bare command not on PATH fails closed.
            with open(bazelrc, "w", encoding="utf-8") as handle:
                handle.write(
                    "build:release --workspace_status_command=definitely-not-a-real-talos-cmd-xyz\n"
                )
            self.assertIn(
                "not an executable on PATH",
                pin.check_workspace_status_commands(bazelrc, ws),
            )

    # REQ-DEV-30
    def test_talos_pin_fixture_and_default_python_match_checks(self):
        with tempfile.TemporaryDirectory() as tmp:
            talos = os.path.join(tmp, "talos")
            fixture = os.path.join(
                talos, "examples", "robot_repo", "talos_pin_test.py"
            )
            os.makedirs(os.path.dirname(fixture))
            with open(fixture, "w", encoding="utf-8") as handle:
                handle.write("fixture-body\n")
            ours = os.path.join(tmp, "talos_pin_test.py")
            with open(ours, "w", encoding="utf-8") as handle:
                handle.write("fixture-body\n")
            self.assertIsNone(pin.check_talos_pin_test_fixture(ours, talos))

            with open(ours, "w", encoding="utf-8") as handle:
                handle.write("drifted\n")
            self.assertIn(
                "differs from", pin.check_talos_pin_test_fixture(ours, talos)
            )

            robot_mod = os.path.join(tmp, "MODULE.bazel")
            talos_mod = os.path.join(talos, "MODULE.bazel")
            with open(robot_mod, "w", encoding="utf-8") as handle:
                handle.write(
                    'python.toolchain(python_version = "3.12", is_default = True)\n'
                )
            with open(talos_mod, "w", encoding="utf-8") as handle:
                handle.write(
                    'python.toolchain(python_version = "3.12", is_default = True)\n'
                )
            self.assertIsNone(
                pin.check_default_python_matches(robot_mod, talos_mod)
            )
            with open(robot_mod, "w", encoding="utf-8") as handle:
                handle.write(
                    'python.toolchain(python_version = "3.11", is_default = True)\n'
                )
            self.assertIn(
                "3.12", pin.check_default_python_matches(robot_mod, talos_mod)
            )

    # REQ-DEV-30
    def test_submodule_commit_helpers_detect_mismatch(self):
        env = _git_env()
        with tempfile.TemporaryDirectory() as tmp:
            nested_src = os.path.join(tmp, "nested_src")
            sub_src = os.path.join(tmp, "extra_src")
            super_repo = os.path.join(tmp, "super")
            for path in (nested_src, sub_src, super_repo):
                os.makedirs(path)
            for cmd, cwd in (
                (["git", "init", "-q"], nested_src),
                (
                    ["git", "commit", "-q", "--allow-empty", "-m", "n1"],
                    nested_src,
                ),
                (
                    ["git", "commit", "-q", "--allow-empty", "-m", "n2"],
                    nested_src,
                ),
                (["git", "init", "-q"], sub_src),
                (
                    [
                        "git",
                        "-c",
                        "protocol.file.allow=always",
                        "submodule",
                        "-q",
                        "add",
                        nested_src,
                        "third_party/nested-mod",
                    ],
                    sub_src,
                ),
                (["git", "commit", "-q", "-m", "s1"], sub_src),
                (
                    ["git", "commit", "-q", "--allow-empty", "-m", "s2"],
                    sub_src,
                ),
                (["git", "init", "-q"], super_repo),
                (
                    [
                        "git",
                        "-c",
                        "protocol.file.allow=always",
                        "submodule",
                        "-q",
                        "add",
                        sub_src,
                        "extra_mod",
                    ],
                    super_repo,
                ),
                (["git", "commit", "-q", "-m", "pin s2"], super_repo),
                (
                    [
                        "git",
                        "-c",
                        "protocol.file.allow=always",
                        "submodule",
                        "-q",
                        "update",
                        "--init",
                        "--recursive",
                    ],
                    super_repo,
                ),
            ):
                subprocess.run(cmd, cwd=cwd, env=env, check=True)

            mod_dir = os.path.join(super_repo, "extra_mod")
            nested_dir = os.path.join(mod_dir, "third_party", "nested-mod")

            recorded_mod = pin.recorded_submodule_commit(super_repo, "extra_mod")
            self.assertEqual(pin.checkout_head_commit(mod_dir), recorded_mod)
            self.assertIsNone(
                pin.check_submodule_at_recorded_commit(super_repo, "extra_mod")
            )
            recorded_nested = pin.recorded_submodule_commit(
                mod_dir, "third_party/nested-mod"
            )
            self.assertEqual(
                pin.checkout_head_commit(nested_dir), recorded_nested
            )
            self.assertIsNone(
                pin.check_submodule_at_recorded_commit(
                    mod_dir, "third_party/nested-mod"
                )
            )

            subprocess.run(
                ["git", "checkout", "-q", "HEAD~1"],
                cwd=nested_dir,
                env=env,
                check=True,
            )
            self.assertNotEqual(
                pin.checkout_head_commit(nested_dir), recorded_nested
            )
            self.assertIn(
                recorded_nested,
                pin.check_submodule_at_recorded_commit(
                    mod_dir, "third_party/nested-mod"
                ),
            )

            subprocess.run(
                ["git", "checkout", "-q", "HEAD~1"],
                cwd=mod_dir,
                env=env,
                check=True,
            )
            self.assertNotEqual(pin.checkout_head_commit(mod_dir), recorded_mod)

            uninit_dir = os.path.join(super_repo, "uninitialized")
            os.makedirs(uninit_dir)
            with self.assertRaises(RuntimeError):
                pin.checkout_head_commit(uninit_dir)

    # REQ-DEV-30
    def test_make_robot_pin_test_case_runs_declarative_suite(self):
        env = _git_env()
        with tempfile.TemporaryDirectory() as tmp:
            talos_src = os.path.join(tmp, "talos_src")
            robot_repo = os.path.join(tmp, "robot_repo")
            os.makedirs(os.path.join(talos_src, "examples", "robot_repo"))
            os.makedirs(robot_repo)
            with open(
                os.path.join(talos_src, "MODULE.bazel"), "w", encoding="utf-8"
            ) as handle:
                handle.write(
                    'bazel_dep(name = "apple_support", version = "2.0.0")\n'
                    'bazel_dep(name = "rules_cc", version = "0.2.22")\n'
                )
            with open(
                os.path.join(
                    talos_src, "examples", "robot_repo", "talos_pin_test.py"
                ),
                "w",
                encoding="utf-8",
            ) as handle:
                handle.write("# pin test fixture\n")
            for cmd, cwd in (
                (["git", "init", "-q"], talos_src),
                (["git", "add", "."], talos_src),
                (["git", "commit", "-q", "-m", "talos"], talos_src),
                (["git", "init", "-q"], robot_repo),
                (
                    [
                        "git",
                        "-c",
                        "protocol.file.allow=always",
                        "submodule",
                        "-q",
                        "add",
                        talos_src,
                        "talos",
                    ],
                    robot_repo,
                ),
            ):
                subprocess.run(cmd, cwd=cwd, env=env, check=True)
            with open(
                os.path.join(robot_repo, "MODULE.bazel"), "w", encoding="utf-8"
            ) as handle:
                handle.write(
                    'bazel_dep(name = "apple_support", version = "2.0.0")\n'
                    'bazel_dep(name = "rules_cc", version = "0.2.22")\n'
                    'local_path_override(module_name = "talos", path = "talos")\n'
                )
            with open(
                os.path.join(robot_repo, "talos_pin_test.py"),
                "w",
                encoding="utf-8",
            ) as handle:
                handle.write("# pin test fixture\n")
            subprocess.run(["git", "add", "."], cwd=robot_repo, env=env, check=True)
            subprocess.run(
                ["git", "commit", "-q", "-m", "robot"],
                cwd=robot_repo,
                env=env,
                check=True,
            )

            case_cls = pin.make_robot_pin_test_case(
                shared_deps=(
                    pin.SharedDepsSpec(
                        label="talOS",
                        required_deps=("apple_support", "rules_cc"),
                        use_talos_module=True,
                    ),
                ),
                local_overrides={"talos": "talos"},
                submodules=(
                    pin.SubmodulePinSpec(
                        submodule_rel="talos", skip_if_outside_workspace=True
                    ),
                ),
            )
            fake_paths = {
                "ROBOT_MODULE_BAZEL": os.path.join(robot_repo, "MODULE.bazel"),
                "TALOS_MODULE_BAZEL": os.path.join(
                    robot_repo, "talos", "MODULE.bazel"
                ),
                "TALOS_PIN_TEST": os.path.join(robot_repo, "talos_pin_test.py"),
            }
            with mock.patch.object(
                pin, "rlocation_from_env", side_effect=fake_paths.__getitem__
            ):
                suite = unittest.defaultTestLoader.loadTestsFromTestCase(
                    case_cls
                )
                result = unittest.TestResult()
                suite.run(result)
            self.assertEqual(result.testsRun, 5)
            self.assertEqual(result.failures, [], result.failures)
            self.assertEqual(result.errors, [], result.errors)
            self.assertEqual(result.skipped, [], result.skipped)


if __name__ == "__main__":
    unittest.main()
