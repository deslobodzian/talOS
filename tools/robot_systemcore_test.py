"""Unit and integration tests for universal SystemCore + companion support (REQ-OPS-56).

Verifies:
- `deploy.toml` `[main_processor].platform` validation and optional `[companion]`
  section parsing/resolution (`--companion` and `--all`).
- SystemCore auto-detection (`stage0_probe`), automatic local cross-compile +
  push with `--config=release --config=systemcore` and `AARCH64` ELF check, and
  fail-closed refusal of `--mode remote-build` / `--build-host` on SystemCore.
- SystemCore remote-agent probes (`systemcore.mrccan`, `systemcore.mrclib`,
  `systemcore.can_services`, embedded 4 GiB / 1 GiB disk thresholds) while
  keeping generic Linux probes unchanged.
- Windows-safe `SshSession` options (no Unix `ControlMaster` sockets on `win32`)
  and streaming `tar`-over-SSH upload fallback when `rsync` is unavailable.
- Python 3.9 AST compliance across every modified CLI and remote_agent module.
"""

import ast
import io
import json
import os
import shutil
import struct
import subprocess
import sys
import tempfile
import unittest
from unittest import mock

from python.runfiles import runfiles
from tools import remote_agent as ra_mod, robot as robot_main
from tools.remote_agent_lib import (
    host as ra_host,
    items as ra_items,
)
from tools.robot_cli import (
    config as robot_config,
    deploy as robot_deploy,
    ops as robot_ops,
    systemcore as robot_systemcore,
    transport as robot_transport,
)
from tools.test_support import ScratchGitRepo, write_tree


def _elf_aarch64():
    return b"\x7fELF\x02\x01\x01" + b"\x00" * 11 + struct.pack("<H", 183) + b"\x00" * 44


class RobotSystemCoreTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rf = runfiles.Create()
        cls.robot_py = rf.Rlocation("_main/tools/robot.py")
        cls.agent_py = rf.Rlocation("_main/tools/remote_agent.py")

    def setUp(self):
        tmp = tempfile.TemporaryDirectory(ignore_cleanup_errors=True)
        self.addCleanup(tmp.cleanup)
        self.tmp = os.path.realpath(tmp.name)

    def _make_dual_host_repo(self, *, main_platform="systemcore", with_companion=True):
        toml_lines = [
            "[robot]\n",
            "team = 1234\n\n",
            "[main_processor]\n",
            'address = "10.12.34.2"\n',
            'ssh_user = "systemcore"\n',
            f'platform = "{main_platform}"\n',
            "studio_port = 5800\n\n",
            "[bundles]\n",
            'default = "//main_processor:robot_bundle"\n',
            'no_studio = "//main_processor:robot_bundle_no_studio"\n',
        ]
        if with_companion:
            toml_lines += [
                "\n[companion]\n",
                'address = "10.12.34.11"\n',
                'ssh_user = "vision"\n',
                'platform = "macos"\n',
                "studio_port = 5800\n",
                'bundle = "//vision:vision_bundle"\n',
                'no_studio = "//vision:vision_bundle_no_studio"\n',
            ]
        files = {
            ".gitignore": "bazel-*\n",
            "MODULE.bazel": 'module(name = "sc_robot")\n',
            "deploy.toml": "".join(toml_lines),
        }
        scratch = ScratchGitRepo(files)
        self.addCleanup(scratch.close)
        return os.path.realpath(str(scratch.path))

    # REQ-OPS-56: all robot_cli and remote_agent_lib modules parse under Python 3.9.
    def test_python_3_9_syntax_and_standalone_bundle(self):
        for root_file, subdir in ((self.robot_py, "robot_cli"), (self.agent_py, "remote_agent_lib")):
            with open(root_file, encoding="utf-8") as fh:
                ast.parse(fh.read(), filename=root_file, feature_version=(3, 9))
            pkg_dir = os.path.join(os.path.dirname(os.path.realpath(root_file)), subdir)
            for fn in sorted(os.listdir(pkg_dir)):
                if fn.endswith(".py"):
                    p = os.path.join(pkg_dir, fn)
                    with open(p, encoding="utf-8") as fh:
                        ast.parse(fh.read(), filename=p, feature_version=(3, 9))
        standalone = ra_mod.build_standalone_source()
        ast.parse(standalone, filename="<standalone_remote_agent>", feature_version=(3, 9))
        self.assertIn("SYSTEMCORE_ITEMS", standalone)

    # REQ-OPS-56: deploy.toml parses platform and [companion] and rejects invalid values.
    def test_deploy_toml_platform_and_companion_resolution(self):
        repo = self._make_dual_host_repo()
        main_cfg = robot_config.resolve_config(repo, role="main_processor")
        self.assertEqual(main_cfg["role"], "main_processor")
        self.assertEqual(main_cfg["platform"], "systemcore")
        self.assertEqual(main_cfg["address"], "10.12.34.2")
        self.assertEqual(main_cfg["bundle"], "//main_processor:robot_bundle")
        self.assertTrue(main_cfg["has_companion"])

        comp_cfg = robot_config.resolve_config(repo, role="companion")
        self.assertEqual(comp_cfg["role"], "companion")
        self.assertEqual(comp_cfg["platform"], "macos")
        self.assertEqual(comp_cfg["address"], "10.12.34.11")
        self.assertEqual(comp_cfg["ssh_user"], "vision")
        self.assertEqual(comp_cfg["bundle"], "//vision:vision_bundle")

        comp_ns = robot_config.resolve_config(repo, role="companion", no_studio=True)
        self.assertEqual(comp_ns["bundle"], "//vision:vision_bundle_no_studio")

        # Missing [companion] fails closed when role='companion'.
        repo_single = self._make_dual_host_repo(with_companion=False)
        with self.assertRaises(ValueError):
            robot_config.resolve_config(repo_single, role="companion")

        # Unknown platform fails closed.
        bad_repo = tempfile.mkdtemp(dir=self.tmp, prefix="bad_plat_")
        write_tree(bad_repo, {"deploy.toml": '[main_processor]\nplatform = "roborio"\n'})
        with self.assertRaises(ValueError):
            robot_config.resolve_config(bad_repo)

    # REQ-OPS-56: SystemCore auto mode cross-compiles locally with --config=systemcore and pushes ELF aarch64.
    def test_deploy_systemcore_cross_compile_push_and_refusals(self):
        repo = self._make_dual_host_repo(main_platform="auto", with_companion=False)
        bazel_calls = []
        upload_calls = []
        agent_calls = []

        real_subproc_run = subprocess.run

        def fake_bazel(cmd, cwd=None, **kw):
            if cmd and cmd[0] != "bazel":
                return real_subproc_run(cmd, cwd=cwd, **kw)
            bazel_calls.append(list(cmd))
            out_dir = os.path.join(cwd, "bazel-bin", "main_processor", "robot_bundle")
            if cmd[:2] == ["bazel", "build"]:
                os.makedirs(os.path.join(out_dir, "bin"), exist_ok=True)
                with open(os.path.join(out_dir, "run.sh"), "w", encoding="utf-8") as fh:
                    fh.write("#!/usr/bin/env bash\nexit 0\n")
                with open(os.path.join(out_dir, "launcher"), "wb") as fh:
                    fh.write(_elf_aarch64())
                with open(os.path.join(out_dir, "bin", "hardware_node"), "wb") as fh:
                    fh.write(_elf_aarch64())
                with open(os.path.join(out_dir, "bundle_manifest.toml"), "w", encoding="utf-8") as fh:
                    fh.write('bundle_version = 1\nconfig_sha256 = "aaaa"\n')
                return subprocess.CompletedProcess(cmd, 0)
            if cmd[:2] == ["bazel", "cquery"]:
                return subprocess.CompletedProcess(cmd, 0, stdout="bazel-bin/main_processor/robot_bundle\n", stderr="")
            raise AssertionError(f"unexpected subprocess.run: {cmd}")

        class _FakeSsh:
            def __init__(self, target, dry_run=False):
                self.target = target
                self.dry_run = dry_run

            def __enter__(self):
                return self

            def __exit__(self, *_a):
                return None

            def stage0_probe(self):
                return {
                    "os": "Linux",
                    "arch": "aarch64",
                    "home": "/home/systemcore",
                    "ssh_connection": "",
                    "clt_ok": True,
                    "filevault": "",
                    "systemcore": True,
                }

            def run_const(self, argv, **_kw):
                return subprocess.CompletedProcess(argv, 0, b"", b"")

            def upload_dir(self, local_dir, remote_rel, **_kw):
                upload_calls.append((self.target, local_dir, remote_rel))

            def call_agent(self, verb, req, use_sudo=False, **_kw):
                agent_calls.append((verb, use_sudo, req))
                if verb == "gate-and-restart" and req.get("action") == "none":
                    return {"ok": True, "gate": {"classification": "CONFIRMED_SAFE", "code": "DISABLED"}}
                if verb == "install":
                    return {"ok": True}
                if verb == "gate-and-restart":
                    return {"ok": True, "action_taken": "restarted"}
                if verb == "verify-session":
                    return {
                        "ok": True,
                        "bundle": "2026-12-23",
                        "session_id": "s1",
                        "git_revision": "abcdef123456",
                        "config_sha256": "a" * 64,
                    }
                raise AssertionError(f"unexpected agent verb: {verb}")

        out = io.StringIO()
        with mock.patch.object(robot_systemcore, "open_systemcore_ssh", side_effect=lambda t, **_kw: _FakeSsh(t)), \
             mock.patch.object(robot_systemcore.subprocess, "run", side_effect=fake_bazel), \
             mock.patch.object(robot_systemcore.deploy_ui, "probe_systemcore_health", return_value={
                 "can": [{"name": "can_s2", "fd": True, "state": "ERROR-ACTIVE", "bitrate": 1000000, "dbitrate": 10000000, "errors": 0}],
                 "phoenix": {"total": 13, "pro": 13, "fd": 13, "unlicensed": []},
                 "hardware_log": {"error_count": 0, "samples": []},
             }), \
             mock.patch.object(sys, "stdout", out):
            rc = robot_main.main(["--repo", repo, "deploy", "--no-color"])
        self.assertEqual(rc, 0, out.getvalue())
        self.assertEqual(
            bazel_calls,
            [
                ["bazel", "build", "--config=release", "--config=systemcore", "//main_processor:robot_bundle"],
                ["bazel", "cquery", "--config=release", "--config=systemcore", "--output=files", "//main_processor:robot_bundle"],
            ],
        )
        self.assertEqual(len(upload_calls), 1)
        self.assertEqual(upload_calls[0][0], "systemcore@10.12.34.2")
        rendered = out.getvalue()
        self.assertIn("talOS SystemCore Deploy", rendered)
        self.assertIn("SystemCore deployed and verified", rendered)
        self.assertIn("can_s2 (CAN FD 1M/10M, ERROR-ACTIVE, 0 err)", rendered)
        self.assertIn("13/13 Pro licensed, 13/13 CAN FD", rendered)

        # --mode remote-build on SystemCore fails closed without touching Bazel.
        bazel_calls.clear()
        err = io.StringIO()
        with mock.patch.object(robot_systemcore, "open_systemcore_ssh", side_effect=lambda t, **_kw: _FakeSsh(t)), \
             mock.patch.object(robot_systemcore.subprocess, "run", side_effect=fake_bazel), \
             mock.patch.object(sys, "stderr", err):
            rc_rb = robot_main.main(["--repo", repo, "deploy", "--mode", "remote-build", "--no-color"])
        self.assertEqual(rc_rb, 1)
        self.assertEqual(bazel_calls, [])
        self.assertIn("remote-build", err.getvalue())

        # --build-host on SystemCore provision fails closed.
        err_p = io.StringIO()
        with mock.patch.object(robot_deploy.transport, "SshSession", _FakeSsh), \
             mock.patch.object(sys, "stderr", err_p):
            rc_p = robot_main.main(["--repo", repo, "provision", "--build-host", "--dry-run"])
        self.assertEqual(rc_p, 0)  # platform="auto" dry-run hasn't probed yet
        repo_sc = self._make_dual_host_repo(main_platform="systemcore", with_companion=False)
        err_p2 = io.StringIO()
        with mock.patch.object(sys, "stderr", err_p2):
            rc_p2 = robot_main.main(["--repo", repo_sc, "provision", "--build-host", "--dry-run"])
        self.assertEqual(rc_p2, 1)
        self.assertIn("--build-host", err_p2.getvalue())

    # REQ-OPS-56: --companion and --all route status/deploy across SystemCore + companion hosts.
    def test_multi_host_companion_and_all_routing(self):
        repo = self._make_dual_host_repo()
        # Both `./robot --companion status --dry-run` and `./robot status --companion --dry-run` work.
        for argv in (
            ["--repo", repo, "--companion", "status", "--dry-run"],
            ["--repo", repo, "status", "--companion", "--dry-run"],
        ):
            out = io.StringIO()
            with mock.patch.object(sys, "stdout", out):
                rc = robot_main.main(argv)
            self.assertEqual(rc, 0)
            self.assertIn("vision@10.12.34.11", out.getvalue())
            self.assertNotIn("10.12.34.2", out.getvalue())

        # `--all` visits main_processor (pretty SystemCore card) then companion.
        out_all = io.StringIO()
        with mock.patch.object(sys, "stdout", out_all):
            rc_all = robot_main.main(["--repo", repo, "deploy", "--all", "--dry-run", "--no-color"])
        self.assertEqual(rc_all, 0)
        text = out_all.getvalue()
        self.assertIn("=== main_processor ===", text)
        self.assertIn("talOS SystemCore Deploy", text)
        self.assertIn("--config=systemcore", text)
        self.assertIn("=== companion ===", text)
        self.assertIn("vision@10.12.34.11", text)
        self.assertIn("//vision:vision_bundle", text)

        # `--all` and `--companion` cannot be combined.
        err = io.StringIO()
        with mock.patch.object(sys, "stderr", err):
            rc_bad = robot_main.main(["--repo", repo, "status", "--all", "--companion", "--dry-run"])
        self.assertEqual(rc_bad, 1)

    # REQ-OPS-56: SystemCore remote-agent probes verify mrccan, mrclib, CAN services, and embedded disk bounds.
    def test_remote_agent_systemcore_probes(self):
        sc_root = tempfile.mkdtemp(dir=self.tmp, prefix="sc_root_")
        prefix = os.path.join(self.tmp, "opt_talos")
        home_dir = os.path.join(self.tmp, "home_sc")
        write_tree(sc_root, {
            "dev/mrccan/enabledro": "0\n",
            "usr/lib/aarch64-linux-gnu/libMrcLib.so": "ELF\n",
        })
        write_tree(home_dir, {".ssh/authorized_keys": "ssh-ed25519 AAAA sc@pit\n"})
        write_tree(prefix, {"bundles/.keep": "", "logs/.keep": ""})

        def fake_run_cmd(argv, **_kw):
            if argv[:2] == ["uname", "-s"]:
                return subprocess.CompletedProcess(argv, 0, "Linux\n", "")
            if argv[:2] == ["uname", "-m"]:
                return subprocess.CompletedProcess(argv, 0, "aarch64\n", "")
            if argv[:2] == ["df", "-k"]:
                # 5 GiB free: passes SystemCore (>= 4 GiB) though it would fail Mac Mini (< 10 GiB).
                kib = 5 * 1024 * 1024
                return subprocess.CompletedProcess(
                    argv, 0, f"Filesystem 1K-blocks Used Available Use% Mounted on\n/dev/mmcblk0p2 16777216 11534336 {kib} 69% /\n", ""
                )
            if argv[:2] == ["systemctl", "is-active"]:
                return subprocess.CompletedProcess(argv, 0, "active\n", "")
            if argv[:2] == ["systemctl", "show"]:
                return subprocess.CompletedProcess(argv, 0, "LoadState=loaded\nActiveState=active\nMainPID=123\n", "")
            if argv[:2] == ["id", "-u"]:
                return subprocess.CompletedProcess(argv, 0, "1000\n", "")
            if argv[:2] == ["bash", "/fake/deploy.sh"]:
                return subprocess.CompletedProcess(argv, 0, json.dumps({"ok": True, "checks": []}), "")
            return subprocess.CompletedProcess(argv, 0, "", "")

        env_patch = {
            "TALOS_SYSTEMCORE_ROOT": sc_root,
            "TALOS_HOME_OVERRIDE": home_dir,
            "TALOS_CURRENT_USER_OVERRIDE": "systemcore",
        }
        with mock.patch.dict(os.environ, env_patch, clear=False), \
             mock.patch.object(ra_items.common, "run_cmd", side_effect=fake_run_cmd), \
             mock.patch.object(ra_host.common, "run_cmd", side_effect=fake_run_cmd), \
             mock.patch.object(ra_items.os.path, "isfile", side_effect=lambda p: True if p == "/fake/deploy.sh" else os.path.exists(p)):
            res = ra_items.verb_probe({
                "prefix": prefix,
                "user": "systemcore",
                "studio_port": 0,
                "deploy_sh": "/fake/deploy.sh",
            })
        self.assertTrue(res["systemcore"])
        by_id = {it["id"]: it for it in res["items"]}
        self.assertEqual(by_id["platform.os"]["status"], "ok")
        self.assertIn("SystemCore", by_id["platform.os"]["actual"])
        self.assertEqual(by_id["systemcore.mrccan"]["status"], "ok")
        self.assertEqual(by_id["systemcore.mrclib"]["status"], "ok")
        self.assertEqual(by_id["systemcore.can_services"]["status"], "ok")
        self.assertEqual(by_id["disk.free_gib"]["status"], "ok")
        self.assertEqual(by_id["disk.free_gib"]["expected"], ">= 4 GiB")

        # Missing /dev/mrccan/enabledro fails systemcore.mrccan.
        os.remove(os.path.join(sc_root, "dev", "mrccan", "enabledro"))
        with mock.patch.dict(os.environ, env_patch, clear=False), \
             mock.patch.object(ra_items.common, "run_cmd", side_effect=fake_run_cmd), \
             mock.patch.object(ra_host.common, "run_cmd", side_effect=fake_run_cmd), \
             mock.patch.object(ra_items.os.path, "isfile", side_effect=lambda p: True if p == "/fake/deploy.sh" else os.path.exists(p)):
            res_missing = ra_items.verb_probe({
                "prefix": prefix,
                "user": "systemcore",
                "studio_port": 0,
                "deploy_sh": "/fake/deploy.sh",
            })
        by_id_missing = {it["id"]: it for it in res_missing["items"]}
        self.assertEqual(by_id_missing["systemcore.mrccan"]["status"], "fail")

    # REQ-OPS-56: Windows SshSession omits Unix ControlMaster opts and upload_dir falls back to tar-over-SSH.
    def test_windows_ssh_opts_and_tar_upload_fallback(self):
        with mock.patch.object(robot_transport.sys, "platform", "win32"):
            with robot_transport.SshSession("systemcore@10.12.34.2", dry_run=True) as sess:
                opts = sess.ssh_opts()
                self.assertFalse(any("ControlMaster" in o or "ControlPath" in o for o in opts))

        src_dir = tempfile.mkdtemp(dir=self.tmp, prefix="bundle_src_")
        write_tree(src_dir, {"run.sh": "#!/bin/sh\nexit 0\n"})
        popen_cmds = []

        class _StubTarProc:
            def __init__(self, cmd, **_kw):
                popen_cmds.append(list(cmd))
                self.stdout = io.BytesIO(b"tar-stream")
                self.returncode = 0

            def communicate(self, timeout=None):
                del timeout
                return (b"", b"")

            def poll(self):
                return 0

            def kill(self):
                pass

            def wait(self):
                return 0

        with robot_transport.SshSession("systemcore@10.12.34.2", dry_run=False) as sess:
            with mock.patch.object(robot_transport.shutil, "which", return_value=None), \
                 mock.patch.object(robot_transport.subprocess, "Popen", side_effect=_StubTarProc):
                sess.upload_dir(src_dir, ".cache/talos-remote-build/stage_abc")
        self.assertEqual(len(popen_cmds), 2)
        self.assertEqual(popen_cmds[0][:3], ["tar", "-cf", "-"])
        self.assertEqual(popen_cmds[1][0], "ssh")
        self.assertIn("tar -xf -", popen_cmds[1][-1])

    # REQ-OPS-56: SystemCore auto-discovery, --build-only, systemcore-cleanup, and clean --systemcore.
    def test_systemcore_discovery_build_only_and_cleanup_verbs(self):
        self.assertEqual(
            robot_systemcore.systemcore_discovery_candidates(1234),
            ["robot.local", "10.12.34.2", "172.27.0.1", "172.26.0.1"],
        )
        addr, note = robot_systemcore.resolve_systemcore_address(
            "robot.local", None, 1234, dry_run=False,
            probe_fn=lambda h, _t: h == "10.12.34.2",
        )
        self.assertEqual(addr, "10.12.34.2")
        self.assertIn("discovered SystemCore at 10.12.34.2", note or "")

        repo = self._make_dual_host_repo(main_platform="systemcore", with_companion=False)
        out_bo = io.StringIO()
        with mock.patch.object(sys, "stdout", out_bo):
            rc_bo = robot_main.main(["--repo", repo, "deploy", "--build-only", "--dry-run", "--no-color"])
        self.assertEqual(rc_bo, 0)
        self.assertIn("SystemCore build-only", out_bo.getvalue())
        self.assertIn("--config=systemcore", out_bo.getvalue())

        for argv in (
            ["--repo", repo, "systemcore-cleanup", "--dry-run", "--no-color"],
            ["--repo", repo, "clean", "--systemcore", "--dry-run", "--no-color"],
            ["--repo", repo, "deploy", "--cleanup", "--dry-run", "--no-color"],
        ):
            out_cl = io.StringIO()
            with mock.patch.object(sys, "stdout", out_cl):
                rc_cl = robot_main.main(argv)
            self.assertEqual(rc_cl, 0, argv)
            self.assertIn("SystemCore Cleanup & WPILib Restore", out_cl.getvalue())

        # Verify bundle ELF checker rejects non-aarch64 binaries.
        bad_bundle = tempfile.mkdtemp(dir=self.tmp, prefix="bad_elf_")
        write_tree(bad_bundle, {
            "run.sh": "#!/bin/sh\nexit 0\n",
            "bundle_manifest.toml": "bundle_version = 1\n",
        })
        with open(os.path.join(bad_bundle, "launcher"), "wb") as fh:
            fh.write(b"\xcf\xfa\xed\xfe" + b"\x00" * 60)  # Mach-O, not ELF
        with self.assertRaisesRegex(RuntimeError, "not a Linux ELF"):
            robot_systemcore.verify_systemcore_bundle(bad_bundle)

    # REQ-OPS-56: SystemCore status and deploy summary focus on configured can_s2 without false warnings on idle ports.
    def test_systemcore_status_and_deploy_can_health_summary(self):
        repo = self._make_dual_host_repo(main_platform="systemcore", with_companion=False)

        def _idle_port(name):
            return {
                "name": name,
                "fd": False,
                "state": "ERROR-PASSIVE",
                "bitrate": 1_000_000,
                "dbitrate": 0,
                "errors": 0,
                "rx_packets": 0,
                "tx_packets": 0,
                "tx_err": 0,
                "rx_err": 0,
            }

        healthy_snapshot = {
            "can": [
                _idle_port("can_s4"),
                _idle_port("can_s3"),
                {
                    "name": "can_s2",
                    "fd": True,
                    "state": "ERROR-ACTIVE",
                    "bitrate": 1_000_000,
                    "dbitrate": 10_000_000,
                    "errors": 1,
                    "rx_packets": 5000,
                    "tx_packets": 1000,
                    "tx_err": 0,
                    "rx_err": 0,
                },
                _idle_port("can_s1"),
                _idle_port("can_s0"),
            ],
            "configured_buses": ["can_s2"],
            "can_s2_fd_expected": True,
            "phoenix": {"total": 13, "pro": 13, "fd": 13, "unlicensed": []},
            "hardware_log": {"error_count": 0, "samples": []},
        }

        class _StatusSsh:
            def __init__(self, target, **_kw):
                self.target = target

            def __enter__(self):
                return self

            def __exit__(self, *_a):
                return None

            def stage0_probe(self):
                return {
                    "os": "Linux",
                    "arch": "aarch64",
                    "home": "/home/systemcore",
                    "ssh_connection": "",
                    "clt_ok": True,
                    "filevault": "",
                    "systemcore": True,
                }

            def call_agent(self, verb, _req, **_kw):
                self.assertEqual(verb, "probe")
                return {
                    "ok": True,
                    "runtime": {
                        "service": {"current": "b1", "state": "active", "pid": 42},
                        "bundle_manifest": {"config_sha256": "a" * 64, "git_revision": "abcdef123456"},
                        "live_manifest": {"session_id": "s1", "config_sha256": "a" * 64},
                        "telemetry": {"enabled": False, "age_ms": 10, "protocol_version_id": 1},
                    },
                    "boot_check": {"ok": True},
                }

        status_ssh = _StatusSsh("systemcore@10.12.34.2")
        status_ssh.assertEqual = self.assertEqual
        out = io.StringIO()
        with mock.patch.object(robot_ops.systemcore, "open_systemcore_ssh", return_value=status_ssh), \
             mock.patch.object(robot_ops.deploy_ui, "probe_systemcore_health", return_value=healthy_snapshot), \
             mock.patch.object(sys, "stdout", out):
            rc = robot_main.main(["--repo", repo, "status"])
        self.assertEqual(rc, 0, out.getvalue())
        rendered_status = out.getvalue()
        self.assertIn("can_s2 (CAN FD 1M/10M, ERROR-ACTIVE, 1 err); +4 idle ports", rendered_status)
        self.assertNotIn("can_s0", rendered_status)
        self.assertNotIn("can_s4", rendered_status)

        # Deploy summary grades the same 5-port snapshot as "ok" (not "warn").
        rows, notices = robot_systemcore.deploy_ui.build_deploy_summary(
            bare_host="10.12.34.2",
            studio_url="http://10.12.34.2:5804/",
            studio_enabled=True,
            studio_verified=True,
            vres={
                "bundle": "b1",
                "session_id": "s1",
                "git_revision": "abcdef123456",
                "config_sha256": "a" * 64,
            },
            rev_len=12,
            sha_len=16,
            health=healthy_snapshot,
        )
        self.assertEqual(notices, [])
        row_map = {k: (v, t) for k, v, t in rows}
        self.assertEqual(
            row_map["CAN bus"],
            ("can_s2 (CAN FD 1M/10M, ERROR-ACTIVE, 1 err); +4 idle ports", "ok"),
        )

    # REQ-OPS-56: a reflashed SystemCore never needs `ssh-keygen -R`, while
    # the companion keeps OpenSSH host-key checks and gets no password.
    def test_every_remote_verb_opens_systemcore_like_deploy(self):
        repo = self._make_dual_host_repo()
        dest = os.path.join(self.tmp, "fetched")
        verbs = {
            "provision": ["provision"],
            "status": ["status"],
            "check": ["check"],
            "rollback": ["rollback"],
            "logs": ["logs"],
            "fetch": ["fetch", dest],
            "fetch --latest": ["fetch", dest, "--latest"],
            "diagnose": ["diagnose", "--remote"],
            "clean": ["clean"],
        }
        secret_var = robot_systemcore.ASKPASS_SECRET_ENV_VAR
        for name, argv in verbs.items():
            for companion in (False, True):
                with self.subTest(verb=name, companion=companion):
                    calls = []

                    def refuse(cmd, *_args, _calls=calls, **_kwargs):
                        if cmd[0] in ("ssh", "rsync") and "-O" not in cmd:
                            _calls.append((" ".join(cmd), os.environ.get(secret_var)))
                            raise RuntimeError("refused")
                        return subprocess.CompletedProcess(cmd, 255, b"", b"refused")

                    extra = ["--companion"] if companion else []
                    with mock.patch.object(robot_transport.subprocess, "run", side_effect=refuse), \
                         mock.patch.object(robot_systemcore, "resolve_systemcore_address",
                                           side_effect=lambda addr, *_a, **_kw: (addr, "")), \
                         mock.patch.dict(os.environ), \
                         mock.patch.object(sys, "stdout", io.StringIO()), \
                         mock.patch.object(sys, "stderr", io.StringIO()):
                        os.environ.pop(robot_systemcore.PASSWORD_ENV_VAR, None)
                        rc = robot_main.main(["--repo", repo, *argv, *extra])
                    self.assertNotEqual(rc, 0)
                    self.assertTrue(calls)
                    for command, secret in calls:
                        for opt in ("StrictHostKeyChecking=no", "UserKnownHostsFile=/dev/null"):
                            self.assertEqual(opt in command, not companion, command)
                        self.assertEqual(
                            secret, None if companion else robot_systemcore.SYSTEMCORE_DEFAULT_PASSWORD
                        )
                    self.assertNotIn(secret_var, os.environ)

    # REQ-OPS-56: Companion auto-discovery orders configured mDNS, 10.TE.AM.11,
    # and default mDNS fallbacks across deploy and operational verbs.
    def test_companion_auto_discovery_candidates_and_verbs(self):
        from tools.robot_cli import discovery as robot_discovery

        self.assertEqual(
            robot_discovery.companion_discovery_candidates(5687, configured_address="auto"),
            ["10.56.87.11", "vision-mini.local", "companion.local"],
        )
        self.assertEqual(
            robot_discovery.companion_discovery_candidates(
                5687, hostname="outliers", configured_address="auto"
            ),
            ["outliers.local", "10.56.87.11", "vision-mini.local", "companion.local"],
        )
        self.assertEqual(
            robot_discovery.companion_discovery_candidates(
                5687, hostname="vision-mini", configured_address="vision-mini.local"
            ),
            ["vision-mini.local", "10.56.87.11", "companion.local"],
        )
        self.assertEqual(
            robot_discovery.companion_discovery_candidates(None, configured_address="auto"),
            ["vision-mini.local", "companion.local"],
        )

        # Dry-run returns primary candidate and full auto-discover order without probing.
        probed = []
        addr_dr, note_dr = robot_discovery.resolve_companion_address(
            "auto", None, 5687, dry_run=True,
            probe_fn=lambda h, _t: probed.append(h) or False,
        )
        self.assertEqual(addr_dr, "10.56.87.11")
        self.assertEqual(
            note_dr,
            "auto-discover order: 10.56.87.11, vision-mini.local, companion.local",
        )
        self.assertEqual(probed, [])

        # Live resolution returns the first reachable candidate and preserves user@.
        addr_ip, note_ip = robot_discovery.resolve_companion_address(
            "robot@auto", None, 5687, dry_run=False,
            probe_fn=lambda h, _t: h == "10.56.87.11",
        )
        self.assertEqual(addr_ip, "robot@10.56.87.11")
        self.assertIn("discovered companion at 10.56.87.11", note_ip or "")

        addr_fb, note_fb = robot_discovery.resolve_companion_address(
            "vision-mini.local", None, 5687, dry_run=False,
            probe_fn=lambda h, _t: h == "10.56.87.11",
        )
        self.assertEqual(addr_fb, "10.56.87.11")
        self.assertIn("vision-mini.local unreachable; discovered companion at 10.56.87.11", note_fb or "")

        # Explicit IPv4 or CLI host override skips probing completely.
        addr_static, note_static = robot_discovery.resolve_companion_address(
            "10.56.87.11", None, 5687, dry_run=False,
            probe_fn=lambda h, _t: probed.append(h) or False,
        )
        self.assertEqual((addr_static, note_static), ("10.56.87.11", None))
        addr_ovr, note_ovr = robot_discovery.resolve_companion_address(
            "auto", "10.0.0.99", 5687, dry_run=False,
            probe_fn=lambda h, _t: probed.append(h) or False,
        )
        self.assertEqual((addr_ovr, note_ovr), ("auto", None))
        self.assertEqual(probed, [])

        with self.assertRaisesRegex(RuntimeError, "could not auto-discover companion"):
            robot_discovery.resolve_companion_address(
                "auto", None, 5687, dry_run=False, probe_fn=lambda _h, _t: False
            )

        # CLI dry-run across deploy --all, deploy --companion, and operational verbs.
        scratch = ScratchGitRepo({
            "MODULE.bazel": 'module(name = "comp_auto_robot")\n',
            "deploy.toml": (
                "[robot]\nteam = 5687\n\n"
                "[main_processor]\nplatform = \"systemcore\"\naddress = \"robot.local\"\n"
                "ssh_user = \"systemcore\"\nstudio_port = 5804\n\n"
                "[companion]\nplatform = \"macos\"\naddress = \"auto\"\n"
                "prefix = \"/opt/talos\"\nstudio_port = 0\n"
                "bundle = \"//main_processor:vision_bundle\"\n"
                "no_studio = \"//main_processor:vision_bundle\"\n\n"
                "[bundles]\ndefault = \"//main_processor:robot_bundle_studio\"\n"
                "no_studio = \"//main_processor:robot_bundle\"\n"
            ),
        })
        self.addCleanup(scratch.close)
        repo = os.path.realpath(str(scratch.path))

        dest = os.path.join(self.tmp, "comp_fetch")
        for argv, needle in (
            (["deploy", "--companion", "--dry-run"], "auto-discover order: 10.56.87.11, vision-mini.local, companion.local"),
            (["deploy", "--all", "--dry-run", "--no-color"], "10.56.87.11"),
            (["status", "--companion", "--dry-run"], "10.56.87.11"),
            (["provision", "--companion", "--dry-run"], "10.56.87.11"),
            (["rollback", "--companion", "--dry-run"], "10.56.87.11"),
            (["logs", "--companion", "--dry-run"], "10.56.87.11"),
            (["fetch", dest, "--companion", "--dry-run"], "10.56.87.11"),
            (["diagnose", "--companion", "--dry-run"], "10.56.87.11"),
        ):
            with self.subTest(argv=argv):
                out = io.StringIO()
                err = io.StringIO()
                with mock.patch.object(sys, "stdout", out), mock.patch.object(sys, "stderr", err):
                    rc = robot_main.main(["--repo", repo, *argv])
                self.assertEqual(rc, 0, f"{argv}: {out.getvalue()}\n{err.getvalue()}")
                self.assertIn(needle, out.getvalue())

        # Parallel probe honors priority order and bounds slow failures.
        with mock.patch.object(
            robot_discovery,
            "_tcp_ssh_reachable_sync",
            side_effect=lambda h, _t: h in ("10.56.87.11", "companion.local"),
        ):
            self.assertEqual(
                robot_discovery._probe_candidates(
                    ["vision-mini.local", "10.56.87.11", "companion.local"],
                    robot_discovery._tcp_ssh_reachable,
                    timeout_s=0.25,
                ),
                "10.56.87.11",
            )

        # Companion dry-run plan reports zero-sudo Aqua LaunchAgent, and SshSession
        # uses StrictHostKeyChecking=accept-new (no yes/no prompt on fresh laptops
        # while still rejecting changed host keys).
        out_plan = io.StringIO()
        with mock.patch.object(sys, "stdout", out_plan):
            rc_plan = robot_main.main(["--repo", repo, "deploy", "--companion", "--dry-run"])
        self.assertEqual(rc_plan, 0)
        self.assertIn("[no sudo] Aqua LaunchAgent", out_plan.getvalue())
        self.assertNotIn("[sudo]", out_plan.getvalue())

        with robot_transport.SshSession("outliers@10.56.87.11", dry_run=True) as comp_sess:
            comp_opts = comp_sess.ssh_opts()
            self.assertIn("StrictHostKeyChecking=accept-new", comp_opts)
            self.assertNotIn("StrictHostKeyChecking=no", comp_opts)
        with robot_systemcore.open_systemcore_ssh("systemcore@robot.local", dry_run=True) as sc_sess:
            sc_opts = sc_sess.ssh_opts()
            self.assertIn("StrictHostKeyChecking=no", sc_opts)
            self.assertNotIn("StrictHostKeyChecking=accept-new", sc_opts)

        # Live macOS companion deploy invokes gate-and-restart with use_sudo=False,
        # user_agent=True, and auto-enables the LaunchAgent when unloaded.
        seen_agent = []
        fake_bundle = tempfile.mkdtemp(dir=self.tmp, prefix="mac_vis_bundle_")
        write_tree(fake_bundle, {
            "run.sh": "#!/bin/sh\nexit 0\n",
            "bundle_manifest.toml": 'bundle_version = 1\nconfig_sha256 = "abc"\n',
        })
        with open(os.path.join(fake_bundle, "launcher"), "wb") as fh:
            fh.write(b"\xcf\xfa\xed\xfe" + b"\x00" * 60)

        class _FakeMacCompanionSsh:
            def __init__(self, target, dry_run=False):
                self.target = target
                self.dry_run = dry_run

            def __enter__(self):
                return self

            def __exit__(self, *_a):
                pass

            def stage0_probe(self):
                return {"os": "Darwin", "arch": "arm64", "clt_ok": True, "systemcore": False}

            def run_const(self, argv, **_kw):
                return subprocess.CompletedProcess(argv, 0, b"", b"")

            def upload_dir(self, *_a, **_kw):
                pass

            def call_agent(self, verb, payload, use_sudo=False, **_kw):
                seen_agent.append((verb, dict(payload), bool(use_sudo)))
                if verb == "gate-and-restart" and payload.get("action") == "none":
                    return {"ok": True, "gate": {"classification": "CONFIRMED_SAFE", "code": "STOPPED", "service_loaded": False, "service_domain": ""}}
                if verb == "install":
                    return {"ok": True}
                if verb == "gate-and-restart":
                    return {"ok": True, "action_taken": "enabled_boot"}
                if verb == "verify-session":
                    return {"ok": True, "bundle": "b1", "session_id": "s1", "config_sha256": "abc123", "git_revision": "deadbeef"}
                return {"ok": True}

        def fake_subproc(cmd, **_kw):
            if cmd[:2] == ["bazel", "build"]:
                return subprocess.CompletedProcess(cmd, 0, "", "")
            if cmd[:2] == ["bazel", "cquery"]:
                return subprocess.CompletedProcess(cmd, 0, fake_bundle + "\n", "")
            return subprocess.CompletedProcess(cmd, 0, "", "")

        with mock.patch.object(robot_discovery, "resolve_companion_address", return_value=("10.56.87.11", None)), \
             mock.patch.object(robot_deploy.transport, "SshSession", _FakeMacCompanionSsh), \
             mock.patch.object(robot_deploy.subprocess, "run", side_effect=fake_subproc), \
             mock.patch.object(robot_deploy.workspace, "verify_launcher_binary"), \
             mock.patch.object(robot_deploy.platform, "system", return_value="Darwin"), \
             mock.patch.object(robot_deploy.platform, "machine", return_value="arm64"), \
             mock.patch.object(sys, "stdout", io.StringIO()), \
             mock.patch.object(sys, "stderr", io.StringIO()):
            rc_live = robot_main.main(["--repo", repo, "deploy", "--companion"])
        self.assertEqual(rc_live, 0)
        restarts = [entry for entry in seen_agent if entry[0] == "gate-and-restart" and entry[1].get("action") != "none"]
        self.assertEqual(len(restarts), 1, seen_agent)
        self.assertEqual(restarts[0][1]["action"], "enable-boot")
        self.assertTrue(restarts[0][1]["user_agent"])
        self.assertFalse(restarts[0][2])  # use_sudo must be False


if __name__ == "__main__":
    unittest.main()
