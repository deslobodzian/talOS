"""Unit tests for launcher_runner local-sim workspace resolution (REQ-SAFE-49)."""

import importlib.util
import os
import tempfile
import unittest
from unittest import mock

from python.runfiles import runfiles


def _load_runner():
    path = runfiles.Create().Rlocation("_main/talOS/build/launcher_runner.py")
    spec = importlib.util.spec_from_file_location("launcher_runner_test_mod", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _write_file(path, text):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8") as handle:
        handle.write(text)


class LauncherRunnerSimWorkspaceTest(unittest.TestCase):
    # REQ-SAFE-49: sim_workspace_dir resolves symlinked runfiles configs inside
    # BUILD_WORKSPACE_DIRECTORY and rejects escapes and bundle manifests.
    def test_sim_workspace_dir_confines_to_workspace_and_rejects_bundles(self):
        runner = _load_runner()
        with tempfile.TemporaryDirectory() as tmp:
            ws = os.path.join(tmp, "ws")
            outside = os.path.join(tmp, "outside")
            work = os.path.join(tmp, "work")
            os.makedirs(work)

            in_ws_cfg = os.path.join(ws, "config", "robot.toml")
            _write_file(in_ws_cfg, "[robot]\nperiod_us = 10000\n")

            bundle_cfg = os.path.join(ws, "bundle", "robot.toml")
            _write_file(bundle_cfg, "[robot]\nperiod_us = 10000\n")
            _write_file(os.path.join(ws, "bundle", "bundle_manifest.toml"), "v = 1\n")

            outside_cfg = os.path.join(outside, "robot.toml")
            _write_file(outside_cfg, "[robot]\nperiod_us = 10000\n")

            os.symlink(in_ws_cfg, os.path.join(work, "in_ws.toml"))
            os.symlink(bundle_cfg, os.path.join(work, "bundle.toml"))
            os.symlink(outside_cfg, os.path.join(work, "escape.toml"))

            self.assertEqual(
                runner.sim_workspace_dir(work, "in_ws.toml", workspace_dir=ws),
                os.path.realpath(ws),
            )
            self.assertIsNone(
                runner.sim_workspace_dir(work, "escape.toml", workspace_dir=ws)
            )
            self.assertIsNone(
                runner.sim_workspace_dir(work, "bundle.toml", workspace_dir=ws)
            )
            self.assertIsNone(
                runner.sim_workspace_dir(work, "in_ws.toml", workspace_dir="")
            )

    # REQ-SAFE-49: sim() forwards TALOS_SIM_WORKSPACE_DIR while keeping
    # BUILD_WORKSPACE_DIRECTORY stripped so launcher stays in work_dir.
    def test_sim_forwards_sim_workspace_dir_without_build_workspace_dir(self):
        runner = _load_runner()
        with tempfile.TemporaryDirectory() as tmp:
            ws = os.path.join(tmp, "checkout")
            root = os.path.join(tmp, "runfiles")
            real_cfg = os.path.join(ws, "robot.toml")
            _write_file(real_cfg, "[robot]\nperiod_us = 10000\n")
            os.makedirs(os.path.join(root, "_main"), exist_ok=True)
            os.symlink(real_cfg, os.path.join(root, "_main", "robot.toml"))

            launcher = os.path.join(root, "_main", "talOS", "launcher", "launcher")
            _write_file(launcher, "")

            captured_env = {}

            class _DummyChild:
                def wait(self):
                    return 0

            def _fake_popen(_cmd, **_kwargs):
                captured_env.update(_kwargs.get("env", {}))
                return _DummyChild()

            env_patch = {
                "RUNFILES_DIR": root,
                "BUILD_WORKSPACE_DIRECTORY": ws,
                "TALOS_SIM_WORKSPACE_DIR": "/stale/path",
            }
            with mock.patch.dict(os.environ, env_patch):
                _, _, ws_env = runner.workspace(
                    os.path.join(tmp, "ws_check"), launcher, "_main/robot.toml"
                )
                self.assertNotIn("BUILD_WORKSPACE_DIRECTORY", ws_env)
                self.assertNotIn("TALOS_SIM_WORKSPACE_DIR", ws_env)

                with mock.patch.object(
                    runner.subprocess, "Popen", side_effect=_fake_popen
                ):
                    rc = runner.sim(launcher, "_main/robot.toml", [])

            self.assertEqual(rc, 0)
            self.assertNotIn("BUILD_WORKSPACE_DIRECTORY", captured_env)
            self.assertEqual(
                captured_env.get("TALOS_SIM_WORKSPACE_DIR"), os.path.realpath(ws)
            )


if __name__ == "__main__":
    unittest.main()
