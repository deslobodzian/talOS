"""Unit tests for `./robot auto` (`tools/robot_cli/auto.py`, REQ-OPS-56).

Verifies Python 3.9 syntax compatibility, workspace/config/demo resolution and
fail-closed refusals, port bounds (including ephemeral port 0 and default 5807
disjoint from Theia 5806), cross-platform macOS/Linux/Windows app-browser
discovery, listening-line URL validation, detached app-window launch and
browser fallback, and clean Ctrl+C shutdown.
"""

import ast
import io
import os
import signal
import subprocess
import sys
import tempfile
import unittest
from unittest import mock

from python.runfiles import runfiles
from tools import robot as robot_main
from tools.robot_cli import auto as robot_auto, ops as robot_ops
from tools.test_support import ScratchGitRepo, write_tree


class _FakePopen:
    """Hermetic stand-in for subprocess.Popen streaming fixed stdout lines."""

    def __init__(self, lines, returncode=0, raise_on_line=None, pid=4242):
        self._lines = list(lines)
        self._raise_on_line = raise_on_line
        self.pid = pid
        self.returncode = None
        self._final_rc = returncode
        self.terminated = False
        self.killed = False
        self.stdout_closed = False
        self.stdout = self._iter_stdout()

    def _iter_stdout(self):
        outer = self

        class _Stream:
            def __iter__(self_s):
                for idx, line in enumerate(outer._lines):
                    if outer._raise_on_line is not None and idx == outer._raise_on_line:
                        raise KeyboardInterrupt()
                    yield line
                outer.returncode = outer._final_rc

            def close(self_s):
                outer.stdout_closed = True

        return _Stream()

    def poll(self):
        return self.returncode

    def wait(self, timeout=None):
        del timeout
        if self.returncode is None:
            self.returncode = self._final_rc
        return self.returncode

    def terminate(self):
        self.terminated = True
        self.returncode = 0

    def kill(self):
        self.killed = True
        self.returncode = -9


class RobotAutoTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rf = runfiles.Create()
        cls.robot_py = rf.Rlocation("_main/tools/robot.py")

    def setUp(self):
        tmp = tempfile.TemporaryDirectory(ignore_cleanup_errors=True)
        self.addCleanup(tmp.cleanup)
        self.tmp = os.path.realpath(tmp.name)

    def _make_robot_repo(self, config_rel="main_processor/configuration/robot.toml"):
        files = {
            ".gitignore": "bazel-*\n",
            "MODULE.bazel": (
                'module(name = "robot_repo")\n'
                'local_path_override(module_name = "talos", path = "../talos")\n'
            ),
        }
        if config_rel is not None:
            files[config_rel] = '[robot]\nname = "test_bot"\n'
        scratch = ScratchGitRepo(files)
        self.addCleanup(scratch.close)
        talos_dir = os.path.join(str(scratch.root), "talos")
        write_tree(talos_dir, {"studio/BUILD.bazel": "# stub\n"})
        return os.path.realpath(str(scratch.path)), os.path.realpath(talos_dir)

    # REQ-OPS-56: auto.py stays strict Python 3.9 syntax and avoids Theia's port.
    def test_python_3_9_syntax_and_port_disjoint_from_theia(self):
        auto_py = os.path.join(
            os.path.dirname(os.path.realpath(self.robot_py)),
            "robot_cli",
            "auto.py",
        )
        with open(auto_py, encoding="utf-8") as fh:
            ast.parse(fh.read(), filename=auto_py, feature_version=(3, 9))
        self.assertNotEqual(robot_auto.DEFAULT_AUTO_PORT, robot_ops.DEFAULT_THEIA_PORT)
        self.assertEqual(robot_auto.DEFAULT_AUTO_PORT, 5807)

    # REQ-OPS-56: listening-line parser accepts only valid loopback 127.0.0.1 URLs.
    def test_parse_listening_url_validation(self):
        self.assertEqual(
            robot_auto.parse_listening_url("listening 127.0.0.1:5807\n"),
            "http://127.0.0.1:5807",
        )
        self.assertEqual(
            robot_auto.parse_listening_url("listening 127.0.0.1:49152\r\n"),
            "http://127.0.0.1:49152",
        )
        for bad in (
            "",
            "INFO: Running command line",
            "listening 0.0.0.0:5807",
            "listening localhost:5807",
            "listening 127.0.0.1:0",
            "listening 127.0.0.1:70000",
            "listening 127.0.0.1:5807 extra",
        ):
            self.assertIsNone(robot_auto.parse_listening_url(bad), bad)

    # REQ-OPS-56: cross-platform browser discovery supports macOS, Windows, Linux, and $TALOS_BROWSER.
    def test_find_app_browser_cross_platform(self):
        macos_chrome = "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome"
        self.assertEqual(
            robot_auto.find_app_browser(
                platform_name="darwin",
                environ={"HOME": "/Users/dev"},
                which=lambda _n: None,
                isfile=lambda p: p == macos_chrome,
            ),
            macos_chrome,
        )

        win_edge = r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe"
        self.assertEqual(
            robot_auto.find_app_browser(
                platform_name="win32",
                environ={
                    "PROGRAMFILES": r"C:\Program Files",
                    "PROGRAMFILES(X86)": r"C:\Program Files (x86)",
                    "LOCALAPPDATA": r"C:\Users\dev\AppData\Local",
                },
                which=lambda _n: None,
                isfile=lambda p: p == win_edge,
            ),
            win_edge,
        )

        self.assertEqual(
            robot_auto.find_app_browser(
                platform_name="linux",
                environ={},
                which=lambda n: "/usr/bin/chromium" if n == "chromium" else None,
                isfile=lambda _p: False,
            ),
            "/usr/bin/chromium",
        )

        # $TALOS_BROWSER overrides standard discovery when present.
        self.assertEqual(
            robot_auto.find_app_browser(
                platform_name="linux",
                environ={"TALOS_BROWSER": "/opt/custom/chrome"},
                which=lambda _n: "/usr/bin/chromium",
                isfile=lambda p: p == "/opt/custom/chrome",
            ),
            "/opt/custom/chrome",
        )

        # Missing $TALOS_BROWSER warns and falls back to platform detection.
        err = io.StringIO()
        with mock.patch.object(sys, "stderr", err):
            found = robot_auto.find_app_browser(
                platform_name="linux",
                environ={"TALOS_BROWSER": "/nonexistent/browser"},
                which=lambda n: "/usr/bin/google-chrome" if n == "google-chrome" else None,
                isfile=lambda _p: False,
            )
        self.assertEqual(found, "/usr/bin/google-chrome")
        self.assertIn("TALOS_BROWSER", err.getvalue())

    # REQ-OPS-56: open_auto_ui launches detached --app=<url> on POSIX/Windows and falls back cleanly.
    def test_open_auto_ui_app_window_and_fallbacks(self):
        spawned = []

        def fake_popen(cmd, **kwargs):
            spawned.append((list(cmd), kwargs))
            return object()

        opened_tabs = []
        mode = robot_auto.open_auto_ui(
            "http://127.0.0.1:5807",
            platform_name="darwin",
            environ={},
            which=lambda _n: None,
            isfile=lambda p: p == "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome",
            popen=fake_popen,
            browser_open=lambda u: opened_tabs.append(u) or True,
        )
        self.assertEqual(mode, "app")
        self.assertEqual(len(spawned), 1)
        self.assertEqual(
            spawned[0][0],
            [
                "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome",
                "--app=http://127.0.0.1:5807",
            ],
        )
        self.assertTrue(spawned[0][1].get("start_new_session"))
        self.assertEqual(opened_tabs, [])

        # Windows detached creationflags path.
        spawned.clear()
        mode_win = robot_auto.open_auto_ui(
            "http://127.0.0.1:5807",
            platform_name="win32",
            environ={},
            which=lambda n: r"C:\Edge\msedge.exe" if n == "msedge" else None,
            isfile=lambda _p: False,
            popen=fake_popen,
            browser_open=lambda u: opened_tabs.append(u) or True,
        )
        self.assertEqual(mode_win, "app")
        self.assertEqual(spawned[0][0], [r"C:\Edge\msedge.exe", "--app=http://127.0.0.1:5807"])
        self.assertIn("creationflags", spawned[0][1])

        # --browser skips app discovery and uses default browser directly.
        spawned.clear()
        mode_browser = robot_auto.open_auto_ui(
            "http://127.0.0.1:5807",
            prefer_browser=True,
            platform_name="darwin",
            popen=fake_popen,
            browser_open=lambda u: opened_tabs.append(u) or True,
        )
        self.assertEqual(mode_browser, "browser")
        self.assertEqual(spawned, [])
        self.assertEqual(opened_tabs, ["http://127.0.0.1:5807"])

        # Missing Chromium browser falls back to default browser.
        opened_tabs.clear()
        mode_fb = robot_auto.open_auto_ui(
            "http://127.0.0.1:5807",
            platform_name="linux",
            environ={},
            which=lambda _n: None,
            isfile=lambda _p: False,
            popen=fake_popen,
            browser_open=lambda u: opened_tabs.append(u) or True,
        )
        self.assertEqual(mode_fb, "browser")
        self.assertEqual(opened_tabs, ["http://127.0.0.1:5807"])

    # REQ-OPS-56: ./robot auto launches //studio/auto:auto_builder for workspace, --demo, --config, and --port 0.
    def test_cmd_auto_modes_and_readiness_gating(self):
        repo, talos_dir = self._make_robot_repo()
        popen_calls = []
        ui_calls = []

        def make_popen_stub(lines, returncode=0):
            def _stub(cmd, cwd=None, **_kw):
                popen_calls.append((list(cmd), os.path.realpath(cwd) if cwd else None))
                return _FakePopen(lines, returncode=returncode)
            return _stub

        # 1. Default workspace mode opens app window once `listening` appears.
        out = io.StringIO()
        with mock.patch.object(robot_auto.subprocess, "Popen", side_effect=make_popen_stub(["listening 127.0.0.1:5807\n"])), \
             mock.patch.object(robot_auto, "open_auto_ui", side_effect=lambda u, prefer_browser=False: ui_calls.append((u, prefer_browser)) or "app"), \
             mock.patch.object(sys, "stdout", out):
            rc = robot_main.main(["--repo", repo, "auto"])
        self.assertEqual(rc, 0)
        self.assertEqual(popen_calls, [(
            ["bazel", "run", "//studio/auto:auto_builder", "--",
             "--robot-dir", repo, "--port", "5807"],
            talos_dir,
        )])
        self.assertEqual(ui_calls, [("http://127.0.0.1:5807", False)])
        self.assertIn("http://127.0.0.1:5807", out.getvalue())

        # 2. --demo + --port 0 + --browser passes ephemeral port and opens the bound port.
        popen_calls.clear()
        ui_calls.clear()
        with mock.patch.object(robot_auto.subprocess, "Popen", side_effect=make_popen_stub(["listening 127.0.0.1:51234\n"])), \
             mock.patch.object(robot_auto, "open_auto_ui", side_effect=lambda u, prefer_browser=False: ui_calls.append((u, prefer_browser)) or "browser"), \
             mock.patch.object(sys, "stdout", io.StringIO()):
            rc = robot_main.main(["--repo", repo, "auto", "--demo", "--port", "0", "--browser"])
        self.assertEqual(rc, 0)
        self.assertEqual(popen_calls, [(
            ["bazel", "run", "//studio/auto:auto_builder", "--", "--demo", "--port", "0"],
            talos_dir,
        )])
        self.assertEqual(ui_calls, [("http://127.0.0.1:51234", True)])

        # 3. --no-open + explicit --config suppresses UI launch.
        popen_calls.clear()
        ui_calls.clear()
        explicit_cfg = os.path.join(repo, "main_processor", "configuration", "robot.toml")
        with mock.patch.object(robot_auto.subprocess, "Popen", side_effect=make_popen_stub(["listening 127.0.0.1:5807\n"])), \
             mock.patch.object(robot_auto, "open_auto_ui", side_effect=lambda u, prefer_browser=False: ui_calls.append((u, prefer_browser)) or "app"), \
             mock.patch.object(sys, "stdout", io.StringIO()):
            rc = robot_main.main(["--repo", repo, "auto", "--config", explicit_cfg, "--no-open"])
        self.assertEqual(rc, 0)
        self.assertEqual(popen_calls, [(
            ["bazel", "run", "//studio/auto:auto_builder", "--",
             "--config", explicit_cfg, "--port", "5807"],
            talos_dir,
        )])
        self.assertEqual(ui_calls, [])

        # 4. Failed auto_builder never opens a browser/app window.
        popen_calls.clear()
        ui_calls.clear()
        with mock.patch.object(robot_auto.subprocess, "Popen", side_effect=make_popen_stub([], returncode=1)), \
             mock.patch.object(robot_auto, "open_auto_ui", side_effect=lambda u, prefer_browser=False: ui_calls.append((u, prefer_browser)) or "app"), \
             mock.patch.object(sys, "stdout", io.StringIO()):
            rc = robot_main.main(["--repo", repo, "auto", "--demo"])
        self.assertEqual(rc, 1)
        self.assertEqual(ui_calls, [])

    # REQ-OPS-56: Ctrl+C after listening terminates auto_builder's process group cleanly and exits 0.
    def test_cmd_auto_ctrl_c_clean_shutdown(self):
        repo, _talos_dir = self._make_robot_repo()
        fake_proc = _FakePopen(["listening 127.0.0.1:5807\n", "next\n"], raise_on_line=1, pid=9876)
        killpg_calls = []

        def fake_killpg(pgid, sig):
            killpg_calls.append((pgid, sig))
            fake_proc.returncode = 0

        out = io.StringIO()
        with mock.patch.object(robot_auto.subprocess, "Popen", return_value=fake_proc) as popen_mock, \
             mock.patch.object(robot_auto, "open_auto_ui", return_value="app"), \
             mock.patch.object(robot_auto.os, "killpg", side_effect=fake_killpg), \
             mock.patch.object(sys, "stdout", out):
            rc = robot_main.main(["--repo", repo, "auto"])
        self.assertEqual(rc, 0)
        self.assertTrue(fake_proc.stdout_closed)
        if os.name != "nt":
            self.assertEqual(killpg_calls, [(9876, signal.SIGTERM)])
            self.assertTrue(popen_mock.call_args.kwargs.get("start_new_session"))
        else:
            self.assertTrue(fake_proc.terminated)
        self.assertIn("Auto Builder stopped", out.getvalue())

    # REQ-OPS-56: invalid ports, conflicting flags, and missing robot.toml fail closed before Bazel.
    def test_cmd_auto_fail_closed_validation(self):
        repo_no_cfg, _talos_dir = self._make_robot_repo(config_rel=None)
        popen_mock = mock.MagicMock()

        cases = [
            ["--repo", repo_no_cfg, "auto"],  # missing robot.toml
            ["--repo", repo_no_cfg, "auto", "--demo", "--config", "/tmp/x.toml"],
            ["--repo", repo_no_cfg, "auto", "--demo", repo_no_cfg],
            ["--repo", repo_no_cfg, "auto", "--demo", "--port", "-1"],
            ["--repo", repo_no_cfg, "auto", "--demo", "--port", "70000"],
            ["--repo", repo_no_cfg, "auto", "--config", os.path.join(self.tmp, "missing.toml")],
            ["--repo", repo_no_cfg, "auto", os.path.join(self.tmp, "missing_dir")],
        ]
        for argv in cases:
            err = io.StringIO()
            with mock.patch.object(robot_auto.subprocess, "Popen", popen_mock), \
                 mock.patch.object(sys, "stderr", err):
                rc = robot_main.main(argv)
            self.assertEqual(rc, 1, f"expected failure for {argv}: {err.getvalue()}")
        popen_mock.assert_not_called()


if __name__ == "__main__":
    unittest.main()
