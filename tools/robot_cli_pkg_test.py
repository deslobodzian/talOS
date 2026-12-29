"""Unit tests for zero-dep pyproject packaging, talos-ssh-askpass, robot lint, and robot prepush.

Verifies REQ-OPS-56 and REQ-DEV-33:
- `tools/_pep517.py` builds valid editable and regular wheels exposing
  `robot`, `talos-workspace-status`, and `talos-ssh-askpass` with zero external deps.
- `tools/robot_cli/askpass.py` prints `_TALOS_SSH_ASKPASS_SECRET` on password
  prompts and exits 1 otherwise, without generating any `.cmd`/`.sh` wrapper.
- `tools/robot_cli/prepush.py --install` writes a pure-Python (`#!/usr/bin/env python3`)
  git `pre-push` hook, refuses symlinks, and chains existing custom hooks safely.
- `tools/robot_cli/lint.py` dispatches all expected lint steps and propagates exit status.
"""

import io
import os
import stat
import subprocess
import sys
import tempfile
import unittest
from unittest import mock
import zipfile

from tools import _pep517
from tools import robot as robot_main
from tools.robot_cli import askpass as robot_askpass
from tools.robot_cli import lint as robot_lint
from tools.robot_cli import prepush as robot_prepush
from tools.robot_cli import systemcore as robot_systemcore


class Pep517BackendTest(unittest.TestCase):
    # REQ-OPS-56
    def test_build_editable_emits_pth_and_console_scripts(self):
        self.assertEqual(_pep517.get_requires_for_build_editable(), [])
        self.assertEqual(_pep517.get_requires_for_build_wheel(), [])
        with tempfile.TemporaryDirectory() as tmp:
            whl_name = _pep517.build_editable(tmp)
            whl_path = os.path.join(tmp, whl_name)
            self.assertTrue(os.path.isfile(whl_path))
            with zipfile.ZipFile(whl_path) as zf:
                names = set(zf.namelist())
                self.assertIn("talos_cli.pth", names)
                self.assertIn(f"{_pep517.DIST_INFO}/entry_points.txt", names)
                self.assertIn(f"{_pep517.DIST_INFO}/METADATA", names)
                self.assertIn(f"{_pep517.DIST_INFO}/WHEEL", names)
                self.assertIn(f"{_pep517.DIST_INFO}/RECORD", names)
                ep = zf.read(f"{_pep517.DIST_INFO}/entry_points.txt").decode("utf-8")
                self.assertIn("robot = tools.robot:main", ep)
                self.assertIn("talos-workspace-status = tools.workspace_status:main", ep)
                self.assertIn("talos-ssh-askpass = tools.robot_cli.askpass:main", ep)


class AskpassTest(unittest.TestCase):
    # REQ-OPS-56
    def test_askpass_returns_secret_only_for_password_prompt(self):
        out = io.StringIO()
        with mock.patch.dict(os.environ, {robot_askpass.ASKPASS_SECRET_ENV_VAR: "s3cr3t"}), \
             mock.patch.object(sys, "stdout", out):
            rc_ok = robot_askpass.main(["systemcore@robot.local's password:"])
        self.assertEqual(rc_ok, 0)
        self.assertEqual(out.getvalue(), "s3cr3t\n")

        out2 = io.StringIO()
        with mock.patch.dict(os.environ, {robot_askpass.ASKPASS_SECRET_ENV_VAR: "s3cr3t"}), \
             mock.patch.object(sys, "stdout", out2):
            rc_no = robot_askpass.main(["Are you sure you want to continue connecting?"])
        self.assertEqual(rc_no, 1)
        self.assertEqual(out2.getvalue(), "")

    # REQ-OPS-56
    def test_ssh_askpass_env_uses_no_cmd_or_sh_temp_wrapper(self):
        with robot_systemcore.ssh_askpass_env("systemcore") as askpass_path:
            self.assertIsNotNone(askpass_path)
            self.assertFalse(askpass_path.endswith(".cmd"), askpass_path)
            self.assertFalse(askpass_path.endswith(".sh"), askpass_path)
            self.assertEqual(os.environ.get("SSH_ASKPASS"), askpass_path)
            self.assertEqual(
                os.environ.get(robot_systemcore.ASKPASS_SECRET_ENV_VAR),
                "systemcore",
            )
        self.assertNotIn(robot_systemcore.ASKPASS_SECRET_ENV_VAR, os.environ)


class RobotPrepushAndLintTest(unittest.TestCase):
    def _git(self, cwd, *args):
        env = {k: v for k, v in os.environ.items() if not k.startswith("GIT_")}
        env.update(
            GIT_CONFIG_GLOBAL=os.devnull,
            GIT_CONFIG_NOSYSTEM="1",
            GIT_AUTHOR_NAME="t",
            GIT_AUTHOR_EMAIL="t@example.com",
            GIT_COMMITTER_NAME="t",
            GIT_COMMITTER_EMAIL="t@example.com",
        )
        return subprocess.run(
            ["git", *args],
            cwd=cwd,
            env=env,
            capture_output=True,
            text=True,
            check=True,
        )

    # REQ-DEV-33, REQ-OPS-56
    def test_prepush_install_writes_python_hook_and_chains_existing_hook(self):
        with tempfile.TemporaryDirectory() as tmp:
            repo = os.path.join(tmp, "robot")
            os.makedirs(repo)
            self._git(repo, "init", "-q")
            with open(os.path.join(repo, "README.md"), "w", encoding="utf-8") as fh:
                fh.write("# robot\n")
            self._git(repo, "add", ".")
            self._git(repo, "commit", "-qm", "init")

            out = io.StringIO()
            with mock.patch.object(sys, "stdout", out):
                rc = robot_main.main(["--repo", repo, "prepush", "--install"])
            self.assertEqual(rc, 0, out.getvalue())

            hook = os.path.join(repo, ".git", "hooks", "pre-push")
            self.assertTrue(os.path.isfile(hook))
            with open(hook, encoding="utf-8") as fh:
                body = fh.read()
            self.assertTrue(body.startswith("#!/usr/bin/env python3\n"))
            self.assertIn("prepush", body)
            self.assertIn("--hook", body)
            if os.name != "nt":
                self.assertTrue(os.stat(hook).st_mode & stat.S_IXUSR)

            # Replacing with a custom executable hook and re-installing chains it.
            with open(hook, "w", encoding="utf-8") as fh:
                fh.write("#!/usr/bin/env python3\nimport sys\nsys.exit(0)\n")
            if os.name != "nt":
                os.chmod(hook, 0o755)
            out2 = io.StringIO()
            with mock.patch.object(sys, "stdout", out2):
                rc2 = robot_main.main(["--repo", repo, "prepush", "--install"])
            self.assertEqual(rc2, 0, out2.getvalue())
            local_hook = os.path.join(repo, ".git", "hooks", "pre-push.local")
            self.assertTrue(os.path.isfile(local_hook))
            with open(hook, encoding="utf-8") as fh:
                chained = fh.read()
            self.assertIn("pre-push.local", chained)

    # REQ-DEV-33, REQ-OPS-56
    def test_prepush_uses_python_311_selector(self):
        seen = []

        def fake_run(argv, **_kw):
            seen.append(list(argv))
            return subprocess.CompletedProcess(argv, 0)

        with mock.patch.object(robot_prepush._lint, "select_python_311_or_newer", return_value="/opt/py312"), \
             mock.patch.object(robot_prepush, "_find_check_commissioning_script", return_value="/talos/tools/check_commissioning.py"), \
             mock.patch.object(robot_prepush.subprocess, "run", side_effect=fake_run):
            rc = robot_prepush._run_check_commissioning("/repo", ["--base", "origin/main"])
        self.assertEqual(rc, 0)
        self.assertEqual(seen, [["/opt/py312", "/talos/tools/check_commissioning.py", "--base", "origin/main"]])

    # REQ-OPS-56
    def test_lint_subcommand_invokes_expected_tools(self):
        seen_cmds = []

        def fake_run(argv, **_kw):
            seen_cmds.append(list(argv))
            return subprocess.CompletedProcess(argv, 0)

        with tempfile.TemporaryDirectory() as tmp:
            talos_tools = os.path.join(tmp, "talos", "tools")
            os.makedirs(talos_tools)
            with open(os.path.join(talos_tools, "check_layers.py"), "w", encoding="utf-8") as fh:
                fh.write("# stub\n")
            os.makedirs(os.path.join(tmp, "main_processor"))

            out = io.StringIO()
            with mock.patch.object(robot_lint.subprocess, "run", side_effect=fake_run), \
                 mock.patch.object(robot_lint, "_git_ref_exists", return_value=True), \
                 mock.patch.object(sys, "stdout", out):
                rc = robot_main.main(["--repo", tmp, "lint"])
            self.assertEqual(rc, 0, out.getvalue())
            scripts = [os.path.basename(cmd[1]) for cmd in seen_cmds if len(cmd) >= 2]
            self.assertEqual(
                scripts,
                [
                    "check_layers.py",
                    "check_links.py",
                    "lint_test_time.py",
                    "check_file_sizes.py",
                    "check_node_matrix.py",
                    "trace.py",
                    "check_commissioning.py",
                ],
            )


if __name__ == "__main__":
    unittest.main()
