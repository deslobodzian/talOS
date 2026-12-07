"""Unit tests for tools/remote_agent.py and tools/deploy.sh boot-check --json.

Exercises:
- Python 3.9 syntax enforcement (`ast.parse(..., feature_version=(3, 9))`),
- Parsers against real captured macOS 26.3 M4 outputs,
- `deploy.sh boot-check --json` contract (Darwin pass/fail and Linux),
- macOS hardening convergence + Wi-Fi SSH self-lockout guard + root refusal,
- Transactional `apply-network` / `confirm-network`,
- Linux report-only table (zero unsupported network/power mutations),
- 3-way enabled-robot safety gate (`CONFIRMED_SAFE`, `UNKNOWN_ENABLED`, `REFUSED`),
- `verify-session` new-session check and Phase-1 refusal detection,
- `clean` size preview, `deploy.sh prune` delegation, and log preservation.
"""

import ast
import http.server
import json
import os
import shlex
import shutil
import subprocess
import tempfile
import threading
import unittest
from unittest import mock

from python.runfiles import runfiles
from tools import remote_agent
from tools.sharded_test_loader import bazel_test_loader


def put(path, text, mode=None):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        f.write(text)
    if mode is not None:
        os.chmod(path, mode)


class LoopbackStudio:
    def __init__(self, responses):
        self.responses = dict(responses)
        outer = self

        class Handler(http.server.BaseHTTPRequestHandler):
            def do_GET(self):
                entry = outer.responses.get(self.path)
                if entry is None:
                    self.send_response(404)
                    self.end_headers()
                    return
                code, body = entry
                raw = (json.dumps(body) if isinstance(body, (dict, list)) else body).encode("utf-8")
                self.send_response(code)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(raw)))
                self.end_headers()
                self.wfile.write(raw)

            def log_message(self, fmt, *args):
                pass

        self.server = http.server.HTTPServer(("127.0.0.1", 0), Handler)
        self.port = self.server.server_address[1]
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()

    def close(self):
        self.server.shutdown()
        self.server.server_close()


# Verbatim outputs captured from an Apple Silicon M4 Pro running macOS 26.3
# (read-only probe), plus one synthetic manual-Ethernet fixture below.
CAPTURED_PMSET_G = """System-wide power settings:
Currently in use:
 standby              0
 Sleep On Power Button 1
 autorestart          0
 powernap             1
 networkoversleep     0
 disksleep            10
 sleep                0
 ttyskeepawake        1
 displaysleep         10
 tcpkeepalive         1
 powermode            0
 womp                 1
"""

CAPTURED_HWPORTS = """
Hardware Port: Ethernet
Device: en0
Ethernet Address: d0:11:e5:10:63:aa

Hardware Port: Wi-Fi
Device: en1
Ethernet Address: d0:11:e5:05:d5:68

Hardware Port: Thunderbolt Bridge
Device: bridge0
Ethernet Address: 36:7c:bb:50:84:80
"""

CAPTURED_SERVICES = """An asterisk (*) denotes that a network service is disabled.
Ethernet
*Thunderbolt Bridge
Wi-Fi
"""

# Synthetic `networksetup -getinfo` output for a manual static Ethernet layout.
SYNTHETIC_ETH_MANUAL = """Manual Configuration
IP address: 10.12.34.11
Subnet mask: 255.255.255.0
Router: 10.12.34.1
IPv6: Automatic
"""

CAPTURED_BT_ON = """Bluetooth:
      Bluetooth Controller:
          Address: D0:11:E5:05:D5:69
          State: On
"""

CAPTURED_DF = """Filesystem     1024-blocks      Used Available Capacity iused      ifree %iused  Mounted on
/dev/disk3s1s1   482797652  17567328 279498896     6%  453127 2794988960    0%   /
"""


class RemoteAgentTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rf = runfiles.Create()
        cls.agent_path = rf.Rlocation("_main/tools/remote_agent.py")
        cls.deploy_sh = rf.Rlocation("_main/tools/deploy.sh")

    def setUp(self):
        tmp = tempfile.TemporaryDirectory(ignore_cleanup_errors=True)
        self.addCleanup(tmp.cleanup)
        self.tmp = os.path.realpath(tmp.name)

    # REQ-OPS-56
    def test_remote_agent_is_strict_python_3_9_syntax(self):
        with open(self.agent_path, encoding="utf-8") as f:
            src = f.read()
        ast.parse(src, filename=self.agent_path, feature_version=(3, 9))

    # REQ-OPS-56
    def test_parsers_against_captured_macos_m4_fixtures(self):
        pm = remote_agent.parse_pmset_g(CAPTURED_PMSET_G)
        self.assertEqual(pm["autorestart"], "0")
        self.assertEqual(pm["powernap"], "1")
        self.assertEqual(pm["powermode"], "0")
        self.assertEqual(pm["ttyskeepawake"], "1")

        hp = remote_agent.parse_hardware_ports(CAPTURED_HWPORTS)
        self.assertEqual(hp["Ethernet"], "en0")
        self.assertEqual(hp["Wi-Fi"], "en1")

        svcs = remote_agent.parse_network_services(CAPTURED_SERVICES)
        self.assertEqual(svcs["Ethernet"], "enabled")
        self.assertEqual(svcs["Thunderbolt Bridge"], "disabled")
        self.assertEqual(svcs["Wi-Fi"], "enabled")

        ni = remote_agent.parse_networksetup_getinfo(SYNTHETIC_ETH_MANUAL)
        self.assertEqual(ni, {"mode": "manual", "ip": "10.12.34.11", "mask": "255.255.255.0", "router": "10.12.34.1"})

        self.assertEqual(remote_agent.parse_bluetooth_profiler(CAPTURED_BT_ON), "On")
        self.assertEqual(remote_agent.parse_bluetooth_profiler("Bluetooth:\n  Address: 00\n"), "Unknown")
        self.assertEqual(remote_agent.parse_df_free_gib(CAPTURED_DF), 266)
        self.assertEqual(remote_agent.parse_macos_version("26.3"), (26, 3))
        self.assertEqual(remote_agent.parse_macos_version("13.4.1"), (13, 4))

    # REQ-OPS-56
    def test_deploy_sh_boot_check_json_contract(self):
        for label, os_name, fv, expect_ok in (
            ("darwin_ok", "Darwin", "FileVault is Off.", True),
            ("darwin_fv_on", "Darwin", "FileVault is On.", False),
            ("linux_ok", "Linux", "", True),
        ):
            with self.subTest(case=label):
                bin_dir = tempfile.mkdtemp(dir=self.tmp)
                put(os.path.join(bin_dir, "uname"), f'#!/bin/sh\necho {shlex.quote(os_name)}\n', 0o755)
                put(os.path.join(bin_dir, "fdesetup"), f'#!/bin/sh\necho {shlex.quote(fv)}\n', 0o755)
                put(os.path.join(bin_dir, "pmset"),
                    '#!/bin/sh\nprintf " autorestart 1\\n sleep 0\\n"\n', 0o755)
                put(os.path.join(bin_dir, "defaults"), "#!/bin/sh\necho 0\n", 0o755)
                env = os.environ.copy()
                env["PATH"] = bin_dir + ":" + env.get("PATH", "")
                p = subprocess.run(
                    ["bash", self.deploy_sh, "boot-check", "--json"],
                    env=env, capture_output=True, text=True, timeout=30,
                )
                self.assertEqual(p.returncode == 0, expect_ok, p.stdout + p.stderr)
                parsed = json.loads(p.stdout)
                self.assertEqual(parsed["ok"], expect_ok)
                self.assertEqual(parsed["platform"], os_name)

    # REQ-OPS-56
    def test_validators_fail_closed(self):
        for bad_prefix in ("rel/path", "/opt/../etc", "/opt/a$b", "/opt/a`id`", "/opt/a|b"):
            with self.assertRaises(ValueError):
                remote_agent.validate_prefix(bad_prefix)
        for bad_user in ("root", "Admin", "-bad", "a;b"):
            with self.assertRaises(ValueError):
                remote_agent.validate_user(bad_user)
        for bad_ip in ("127.0.0.1", "0.0.0.1", "224.0.0.1", "10.0.0.01", "10.0.0.256"):
            with self.assertRaises(ValueError):
                remote_agent.validate_ipv4_host(bad_ip)
        for bad_mask in ("0.0.0.0", "255.255.255.255", "255.0.255.0"):
            with self.assertRaises(ValueError):
                remote_agent.validate_netmask(bad_mask)
        for bad_host in ("-bad", "bad-", "bad.local", "a" * 64):
            with self.assertRaises(ValueError):
                remote_agent.validate_hostname(bad_host)

    # REQ-OPS-56
    def test_wifi_disable_refuses_active_wifi_ssh_session(self):
        ctx = {"wifi_dev": "en1"}
        # Case 1: under real sudo (Defaults env_reset strips SSH_CONNECTION from env),
        # req['ssh_connection'] captured before sudo still blocks disabling Wi-Fi.
        with mock.patch.dict(os.environ, {}, clear=False), \
             mock.patch.object(remote_agent, "run_cmd") as m_run:
            os.environ.pop("SSH_CONNECTION", None)
            m_run.return_value = subprocess.CompletedProcess(["ipconfig"], 0, "10.0.0.99\n", "")
            err = remote_agent._mac_apply_radios(
                {"competition_radios_off": True, "ssh_connection": "10.0.0.5 51234 10.0.0.99 22"},
                ctx,
            )
            self.assertIsNotNone(err)
            self.assertIn("SSH session arrived over Wi-Fi", err)
            called_cmds = [c.args[0][0] for c in m_run.call_args_list]
            self.assertNotIn("networksetup", called_cmds)

        # Case 2: direct invocation with SSH_CONNECTION in environment also refuses.
        with mock.patch.dict(os.environ, {"SSH_CONNECTION": "10.0.0.5 51234 10.0.0.99 22"}), \
             mock.patch.object(remote_agent, "run_cmd") as m_run:
            m_run.return_value = subprocess.CompletedProcess(["ipconfig"], 0, "10.0.0.99\n", "")
            err = remote_agent._mac_apply_radios({"competition_radios_off": True}, ctx)
            self.assertIsNotNone(err)
            self.assertIn("SSH session arrived over Wi-Fi", err)

        # Case 3: wired-only host (wifi_dev == "") with failing blueutil reports bp.stderr cleanly.
        with mock.patch.object(remote_agent.shutil, "which", return_value="/opt/homebrew/bin/blueutil"), \
             mock.patch.object(remote_agent, "run_cmd") as m_run:
            m_run.return_value = subprocess.CompletedProcess(["blueutil"], 1, "", "bluetooth locked")
            err = remote_agent._mac_apply_radios({"competition_radios_off": True}, {"wifi_dev": ""})
            self.assertIsNotNone(err)
            self.assertIn("bluetooth locked", err)

        # user_home_dir preserves spaces in macOS dscl NFSHomeDirectory output.
        with mock.patch.object(remote_agent, "host_os", return_value="Darwin"), \
             mock.patch.object(remote_agent, "run_cmd") as m_run:
            m_run.return_value = subprocess.CompletedProcess([], 0, "NFSHomeDirectory: /Users/remote home\n", "")
            self.assertEqual(remote_agent.user_home_dir("robot"), "/Users/remote home")

    # REQ-OPS-56
    def test_apply_network_confirm_mismatch_wrong_tx_midway_failure_and_rollback(self):
        calls = []
        net_state = {"mode": "dhcp", "ip": "192.168.1.50", "mask": "255.255.255.0", "router": "192.168.1.1"}
        host_state = {"ComputerName": "Mac", "LocalHostName": "Mac", "HostName": "Mac"}
        fail_setmanual = [False]

        def fake_run(argv, **kwargs):
            calls.append(argv)
            if argv[:2] == ["networksetup", "-listallnetworkservices"]:
                return subprocess.CompletedProcess(argv, 0, CAPTURED_SERVICES, "")
            if argv[:2] == ["networksetup", "-getinfo"]:
                hdr = "Manual Configuration" if net_state["mode"] == "manual" else "DHCP Configuration"
                return subprocess.CompletedProcess(
                    argv, 0,
                    f"{hdr}\nIP address: {net_state['ip']}\nSubnet mask: {net_state['mask']}\nRouter: {net_state['router']}\n",
                    "",
                )
            if argv[:2] == ["networksetup", "-setmanual"]:
                if fail_setmanual[0]:
                    return subprocess.CompletedProcess(argv, 1, "", "simulated setmanual failure")
                net_state.update({"mode": "manual", "ip": argv[3], "mask": argv[4], "router": argv[5]})
                return subprocess.CompletedProcess(argv, 0, "", "")
            if argv[:2] == ["networksetup", "-setdhcp"]:
                net_state.update({"mode": "dhcp", "ip": "192.168.1.50"})
                return subprocess.CompletedProcess(argv, 0, "", "")
            if argv[:2] == ["scutil", "--get"]:
                return subprocess.CompletedProcess(argv, 0, host_state[argv[2]] + "\n", "")
            if argv[:2] == ["scutil", "--set"]:
                host_state[argv[2]] = argv[3]
                return subprocess.CompletedProcess(argv, 0, "", "")
            return subprocess.CompletedProcess(argv, 0, "", "")

        tx_id = "abcd1234ef56"
        with mock.patch.object(remote_agent, "NET_TX_DIR", self.tmp), \
             mock.patch.object(remote_agent, "host_os", return_value="Darwin"), \
             mock.patch.object(remote_agent, "run_cmd", side_effect=fake_run):
            res = remote_agent.verb_apply_network({
                "interface": "Ethernet",
                "ip": "10.12.34.11",
                "mask": "255.255.255.0",
                "router": "10.12.34.1",
                "hostname": "robot-mini",
                "tx_id": tx_id,
                "rollback_timeout_s": 30,
                "apply_delay_s": 0,
                "no_rollback_timer": True,
            })
            self.assertTrue(res["ok"], res)
            self.assertTrue(res["changed"])
            tok = os.path.join(self.tmp, f"talos_net_tx_{tx_id}.pending")
            self.assertTrue(os.path.isfile(tok))

            # Wrong tx_id fails closed (ok=False, confirmed=False) and keeps real token armed.
            bad_tx = remote_agent.verb_confirm_network({
                "tx_id": "deadbeef0000",
                "interface": "Ethernet",
                "ip": "10.12.34.11",
            })
            self.assertFalse(bad_tx["ok"])
            self.assertFalse(bad_tx["confirmed"])
            self.assertTrue(os.path.isfile(tok))

            # Mismatched IP fails closed WITHOUT unlinking the rollback token.
            bad_ip = remote_agent.verb_confirm_network({
                "tx_id": tx_id,
                "interface": "Ethernet",
                "ip": "10.99.99.99",
            })
            self.assertFalse(bad_ip["ok"])
            self.assertFalse(bad_ip["confirmed"])
            self.assertTrue(os.path.isfile(tok))

            # Matching IP + hostname confirms via non-root .ack file (no root unlink needed),
            # and the root rollback timer exits cleanly without restoring when it sees the ack.
            ack = os.path.join(self.tmp, f"talos_net_tx_{tx_id}.ack")
            self.assertTrue(os.path.isfile(ack))
            cres = remote_agent.verb_confirm_network({
                "tx_id": tx_id,
                "interface": "Ethernet",
                "ip": "10.12.34.11",
                "hostname": "robot-mini",
            })
            self.assertTrue(cres["ok"], cres)
            self.assertTrue(cres["confirmed"])
            self.assertEqual(remote_agent._run_rollback_timer(tok, 0), 0)
            self.assertEqual(net_state["mode"], "manual")
            self.assertEqual(net_state["ip"], "10.12.34.11")
            self.assertFalse(os.path.exists(tok))
            self.assertFalse(os.path.exists(ack))

            # Unconfirmed transaction rolled back by _run_rollback_timer restores DHCP & hostname.
            net_state.update({"mode": "dhcp", "ip": "192.168.1.50"})
            host_state.update({"ComputerName": "OrigMac", "LocalHostName": "OrigMac", "HostName": "OrigMac"})
            tx_rb = "111122223333"
            res_rb = remote_agent.verb_apply_network({
                "interface": "Ethernet",
                "ip": "10.12.34.11",
                "mask": "255.255.255.0",
                "router": "10.12.34.1",
                "hostname": "new-mini",
                "tx_id": tx_rb,
                "rollback_timeout_s": 10,
                "apply_delay_s": 0,
                "no_rollback_timer": True,
            })
            self.assertTrue(res_rb["ok"], res_rb)
            tok_rb = os.path.join(self.tmp, f"talos_net_tx_{tx_rb}.pending")
            self.assertTrue(os.path.isfile(tok_rb))
            rc = remote_agent._run_rollback_timer(tok_rb, 0)
            self.assertEqual(rc, 0)
            self.assertFalse(os.path.exists(tok_rb))
            self.assertFalse(os.path.exists(os.path.join(self.tmp, f"talos_net_tx_{tx_rb}.ack")))
            self.assertEqual(net_state["mode"], "dhcp")
            self.assertEqual(host_state["LocalHostName"], "OrigMac")

            # Deferred commit mode (default apply_delay_s > 0) returns BEFORE mutating Ethernet IP,
            # then _run_commit_network applies and rolls back if unconfirmed.
            tx_def = "def012345678"
            res_def = remote_agent.verb_apply_network({
                "interface": "Ethernet",
                "ip": "10.12.34.11",
                "mask": "255.255.255.0",
                "router": "10.12.34.1",
                "hostname": "deferred-mini",
                "tx_id": tx_def,
                "rollback_timeout_s": 10,
                "apply_delay_s": 2,
                "no_rollback_timer": True,
            })
            self.assertTrue(res_def["ok"] and res_def["deferred"])
            # Old IP is STILL active when apply-network returns!
            self.assertEqual(net_state["mode"], "dhcp")
            self.assertEqual(net_state["ip"], "192.168.1.50")
            tok_def = os.path.join(self.tmp, f"talos_net_tx_{tx_def}.pending")
            self.assertEqual(remote_agent._run_commit_network(tok_def, 0, 0), 0)
            self.assertFalse(os.path.exists(tok_def))
            self.assertEqual(net_state["mode"], "dhcp")
            self.assertEqual(host_state["LocalHostName"], "OrigMac")

            # Mid-way networksetup failure cleans up pending token + ack and restores hostname.
            fail_setmanual[0] = True
            tx_fail = "999988887777"
            res_fail = remote_agent.verb_apply_network({
                "interface": "Ethernet",
                "ip": "10.12.34.11",
                "mask": "255.255.255.0",
                "router": "10.12.34.1",
                "hostname": "broken-mini",
                "tx_id": tx_fail,
                "rollback_timeout_s": 10,
                "apply_delay_s": 0,
                "no_rollback_timer": True,
            })
            self.assertFalse(res_fail["ok"])
            self.assertFalse(os.path.exists(os.path.join(self.tmp, f"talos_net_tx_{tx_fail}.pending")))
            self.assertFalse(os.path.exists(os.path.join(self.tmp, f"talos_net_tx_{tx_fail}.ack")))
            self.assertEqual(host_state["LocalHostName"], "OrigMac")

    # REQ-OPS-56
    def test_build_host_apfs_errors_and_linux_enable_boot_restarts_service(self):
        setup_sh = os.path.join(self.tmp, "setup.sh")
        setup_log = os.path.join(self.tmp, "setup.log")
        put(setup_sh, f'#!/bin/sh\necho "$@" > {shlex.quote(setup_log)}\nexit 0\n', 0o755)
        bres = remote_agent.verb_setup_build_host({"setup_sh": setup_sh})
        self.assertTrue(bres["ok"], bres)
        with open(setup_log, encoding="utf-8") as f:
            args_seen = f.read().strip().split()
        self.assertIn("--yes", args_seen)
        self.assertIn("--no-rio", args_seen)

        # _mac_apply_apfs_bg surfaces mdutil/tmutil failures instead of silently returning None.
        with mock.patch.object(remote_agent.shutil, "which", return_value="/usr/bin/tool"), \
             mock.patch.object(remote_agent, "run_cmd", return_value=subprocess.CompletedProcess([], 1, "", "permission denied")):
            apfs_err = remote_agent._mac_apply_apfs_bg({}, {})
        self.assertIsNotNone(apfs_err)
        self.assertIn("mdutil", apfs_err)
        self.assertIn("tmutil", apfs_err)

        # Local-snapshot-only warning points at tmutil deletelocalsnapshots (not ./robot provision).
        def fake_apfs_probe(argv, **kwargs):
            if argv[0] == "mdutil":
                return subprocess.CompletedProcess(argv, 0, "/:\n\tIndexing disabled.\n", "")
            if argv[0] == "defaults":
                return subprocess.CompletedProcess(argv, 0, "0\n", "")
            if argv[:2] == ["tmutil", "listlocalsnapshots"]:
                return subprocess.CompletedProcess(argv, 0, "com.apple.TimeMachine.2026-01-01-000000.local\n", "")
            return subprocess.CompletedProcess(argv, 0, "", "")

        with mock.patch.object(remote_agent, "run_cmd", side_effect=fake_apfs_probe):
            snap_item = remote_agent._mac_probe_apfs_bg({}, {})
        self.assertEqual(snap_item["status"], "warn")
        self.assertIn("deletelocalsnapshots", snap_item["fix"])
        self.assertNotIn("robot provision", snap_item["fix"])

        # Linux enable-boot must invoke deploy.sh enable-boot AND systemctl restart talos.service.
        prefix = os.path.join(self.tmp, "linux_boot_prefix")
        os.makedirs(prefix, exist_ok=True)
        seen_cmds = []

        def fake_run(argv, **kwargs):
            seen_cmds.append(argv)
            return subprocess.CompletedProcess(argv, 0, "", "")

        safe_svc = {
            "platform": "Linux", "loaded": False, "running": False,
            "state": "not_loaded", "pid": "", "running_bundle": "",
            "current": "", "previous": "", "raw": "",
        }
        with mock.patch.object(remote_agent, "host_os", return_value="Linux"), \
             mock.patch.object(remote_agent, "detect_service_state", return_value=safe_svc), \
             mock.patch.object(remote_agent, "run_cmd", side_effect=fake_run):
            res = remote_agent.verb_gate_and_restart({
                "prefix": prefix,
                "studio_port": 0,
                "action": "enable-boot",
                "user": "robot",
                "deploy_sh": self.deploy_sh,
            })
        self.assertTrue(res["ok"], res)
        self.assertTrue(any(c[:3] == ["bash", self.deploy_sh, "enable-boot"] for c in seen_cmds), seen_cmds)
        self.assertIn(["systemctl", "restart", "talos.service"], seen_cmds)

    # REQ-OPS-56
    def test_linux_probe_and_apply_leave_network_and_power_unmanaged(self):
        prefix = os.path.join(self.tmp, "linux_prefix")
        home = os.path.join(self.tmp, "linux_home")
        os.makedirs(home, exist_ok=True)
        with mock.patch.object(remote_agent, "host_os", return_value="Linux"), \
             mock.patch.object(remote_agent, "user_home_dir", return_value=home), \
             mock.patch.object(remote_agent, "current_user_name", return_value="robot"), \
             mock.patch.object(remote_agent, "run_cmd") as m_run:
            def fake_run(argv, **kwargs):
                if argv[:2] == ["id", "-u"]:
                    return subprocess.CompletedProcess(argv, 0, "1000\n", "")
                if argv[:2] == ["id", "-gn"]:
                    return subprocess.CompletedProcess(argv, 0, "robot\n", "")
                if argv[0] == "df":
                    return subprocess.CompletedProcess(argv, 0, CAPTURED_DF, "")
                if argv[:2] == ["bash", self.deploy_sh]:
                    return subprocess.CompletedProcess(
                        argv, 0, json.dumps({"platform": "Linux", "ok": True, "note": "Linux uses systemd", "checks": []}), ""
                    )
                if argv[0] == "systemctl":
                    return subprocess.CompletedProcess(argv, 0, "LoadState=not-found\n", "")
                return subprocess.CompletedProcess(argv, 0, "", "")
            m_run.side_effect = fake_run

            res = remote_agent.verb_apply({
                "prefix": prefix,
                "user": "robot",
                "deploy_sh": self.deploy_sh,
                "ssh_public_key": "ssh-ed25519 AAAA test@pit",
                "studio_port": 0,
            })
            self.assertTrue(res["ok"], res)
            by_id = {it["id"]: it for it in res["items"]}
            self.assertEqual(by_id["boot.deploy_sh"]["actual"], "Linux uses systemd")
            self.assertNotIn("FileVault", by_id["boot.deploy_sh"].get("expected") or "")
            self.assertEqual(by_id["linux.power"]["status"], "unmanaged")
            self.assertEqual(by_id["linux.updates"]["status"], "unmanaged")
            self.assertEqual(by_id["linux.network"]["status"], "unmanaged")
            self.assertTrue(os.path.isdir(os.path.join(prefix, "bundles")))
            self.assertTrue(os.path.isfile(os.path.join(home, ".ssh", "authorized_keys")))
            nres = remote_agent.verb_apply_network({"ip": "10.12.34.11", "tx_id": "abcd1234ef56"})
            self.assertTrue(nres["ok"] and nres.get("unmanaged"))

    # REQ-OPS-56
    def test_safety_gate_three_way_classification_and_verify_session(self):
        prefix = os.path.join(self.tmp, "gate_prefix")
        cur_studio = os.path.join(prefix, "bundles", "b_studio")
        cur_nostudio = os.path.join(prefix, "bundles", "b_nostudio")
        put(os.path.join(cur_studio, "bundle_manifest.toml"),
            'config_sha256 = "' + "a" * 64 + '"\ngit_revision = "deadbeef"\n\n[studio]\nbridge = "studio/studio_bridge"\n')
        put(os.path.join(cur_nostudio, "bundle_manifest.toml"),
            'config_sha256 = "' + "b" * 64 + '"\ngit_revision = "feedface"\n')
        cur_link = os.path.join(prefix, "current")
        os.symlink(cur_studio, cur_link)

        running_svc = {
            "platform": "Darwin", "loaded": True, "running": True,
            "state": "running", "pid": "42", "running_bundle": cur_studio,
            "current": cur_studio, "previous": "", "raw": "",
        }

        cases = [
            ("disabled_fresh", (200, {"age_ms": 15, "channels": {"hw/state/driver_station/enabled": {"value": 0}}}),
             "CONFIRMED_SAFE", "DISABLED"),
            ("no_ds_missing_key", (200, {"age_ms": 15, "channels": {}}),
             "UNKNOWN_ENABLED", "NO_DS"),
            ("no_ds_null_value", (200, {"age_ms": 15, "channels": {"hw/state/driver_station/enabled": {"value": None}}}),
             "UNKNOWN_ENABLED", "NO_DS"),
            ("enabled_refused", (200, {"age_ms": 15, "channels": {"hw/state/driver_station/enabled": {"value": 1}}}),
             "REFUSED", "ENABLED"),
            ("stale_refused", (200, {"age_ms": 5000, "channels": {"hw/state/driver_station/enabled": {"value": 0}}}),
             "REFUSED", "STALE"),
            ("http_503_refused", (503, "starting"),
             "REFUSED", "BRIDGE_NO_TELEMETRY"),
        ]
        for label, resp, want_cls, want_code in cases:
            with self.subTest(case=label):
                srv = LoopbackStudio({"/telemetry.json": resp})
                self.addCleanup(srv.close)
                with mock.patch.object(remote_agent, "detect_service_state", return_value=running_svc):
                    g = remote_agent.evaluate_safety_gate(prefix, srv.port)
                self.assertEqual(g["classification"], want_cls, g)
                self.assertEqual(g["code"], want_code, g)

        # NO_STUDIO on dead port classifies as UNKNOWN_ENABLED (not CONFIRMED_SAFE!).
        dead = LoopbackStudio({})
        dead_port = dead.port
        dead.close()
        nostudio_svc = dict(running_svc, running_bundle=cur_nostudio)
        with mock.patch.object(remote_agent, "detect_service_state", return_value=nostudio_svc):
            g_ns = remote_agent.evaluate_safety_gate(prefix, dead_port)
            self.assertEqual(g_ns["classification"], "UNKNOWN_ENABLED")
            self.assertEqual(g_ns["code"], "NO_STUDIO")
            # Refused without allow_unknown_enabled, permitted with it.
            r_no = remote_agent.verb_gate_and_restart({"prefix": prefix, "studio_port": dead_port, "action": "none"})
            self.assertFalse(r_no["ok"])
            r_yes = remote_agent.verb_gate_and_restart({
                "prefix": prefix, "studio_port": dead_port, "action": "none", "allow_unknown_enabled": True,
            })
            self.assertTrue(r_yes["ok"])

        # UNREACHABLE on running Studio bundle classifies as REFUSED (even with allow_unknown_enabled!).
        with mock.patch.object(remote_agent, "detect_service_state", return_value=running_svc):
            r_unr = remote_agent.verb_gate_and_restart({
                "prefix": prefix, "studio_port": dead_port, "action": "none", "allow_unknown_enabled": True,
            })
            self.assertFalse(r_unr["ok"])
            self.assertEqual(r_unr["gate"]["code"], "UNREACHABLE")

        # verify-session rejects Phase-1 launch_refused immediately and accepts matching new session.
        srv_ref = LoopbackStudio({
            "/drive/summary.json": (200, {"launch_refused": True, "refusal_reason": "duplicate writer"}),
        })
        self.addCleanup(srv_ref.close)
        v_ref = remote_agent.verb_verify_session({"prefix": prefix, "studio_port": srv_ref.port, "timeout_s": 2})
        self.assertFalse(v_ref["ok"])
        self.assertIn("duplicate writer", v_ref["error"])

        # verify-session rejects wrong config_sha256, wrong git_revision, and crashed/stopped service.
        srv_wrong_sha = LoopbackStudio({
            "/drive/summary.json": (200, {"launch_refused": False}),
            "/manifest.json": (200, {
                "session_id": "s_bad_sha",
                "start_wall_ns": 1900000000000000000,
                "config_sha256": "9" * 64,
                "git_revision": "deadbeef",
            }),
        })
        self.addCleanup(srv_wrong_sha.close)
        with mock.patch.object(remote_agent, "detect_service_state", return_value=running_svc):
            v_bad_sha = remote_agent.verb_verify_session({
                "prefix": prefix, "studio_port": srv_wrong_sha.port, "timeout_s": 0.4,
                "pre_session_id": "s_old", "pre_start_wall_ns": 1700000000000000000,
            })
        self.assertFalse(v_bad_sha["ok"], "verify-session must reject wrong config_sha256")

        srv_wrong_rev = LoopbackStudio({
            "/drive/summary.json": (200, {"launch_refused": False}),
            "/manifest.json": (200, {
                "session_id": "s_bad_rev",
                "start_wall_ns": 1900000000000000000,
                "config_sha256": "a" * 64,
                "git_revision": "00000000",
            }),
        })
        self.addCleanup(srv_wrong_rev.close)
        with mock.patch.object(remote_agent, "detect_service_state", return_value=running_svc):
            v_bad_rev = remote_agent.verb_verify_session({
                "prefix": prefix, "studio_port": srv_wrong_rev.port, "timeout_s": 0.4,
                "pre_session_id": "s_old", "pre_start_wall_ns": 1700000000000000000,
            })
        self.assertFalse(v_bad_rev["ok"], "verify-session must reject wrong git_revision")

        srv_ok = LoopbackStudio({
            "/drive/summary.json": (200, {"launch_refused": False}),
            "/manifest.json": (200, {
                "session_id": "s_new",
                "start_wall_ns": 1900000000000000000,
                "config_sha256": "a" * 64,
                "git_revision": "deadbeef",
            }),
        })
        self.addCleanup(srv_ok.close)
        stopped_svc = dict(running_svc, running=False, state="stopped")
        with mock.patch.object(remote_agent, "detect_service_state", return_value=stopped_svc):
            v_stopped = remote_agent.verb_verify_session({
                "prefix": prefix, "studio_port": srv_ok.port, "timeout_s": 0.4,
                "pre_session_id": "s_old", "pre_start_wall_ns": 1700000000000000000,
            })
        self.assertFalse(v_stopped["ok"], "verify-session must not claim running when service stopped")

        with mock.patch.object(remote_agent, "detect_service_state", return_value=running_svc):
            v_ok = remote_agent.verb_verify_session({
                "prefix": prefix, "studio_port": srv_ok.port, "timeout_s": 2,
                "pre_session_id": "s_old", "pre_start_wall_ns": 1700000000000000000,
            })
        self.assertTrue(v_ok["ok"], v_ok)
        self.assertEqual(v_ok["session_id"], "s_new")

    # REQ-OPS-56
    def test_clean_previews_delegates_to_deploy_sh_prune_and_preserves_logs(self):
        prefix = os.path.join(self.tmp, "clean_prefix")
        for stamp in ("20260101_000000_1", "20260102_000000_2", "20260103_000000_3"):
            put(os.path.join(prefix, "bundles", stamp, "run.sh"), "#!/bin/sh\n", 0o755)
        os.symlink(os.path.join(prefix, "bundles", "20260103_000000_3"), os.path.join(prefix, "current"))
        os.symlink(os.path.join(prefix, "bundles", "20260102_000000_2"), os.path.join(prefix, "previous"))
        log_file = os.path.join(prefix, "logs", "match_01", "manifest.json")
        put(log_file, "{}\n")

        fake_home = os.path.join(self.tmp, "clean_home")
        build_root = os.path.join(fake_home, ".cache", "talos-remote-build")
        disk_cache = os.path.join(fake_home, ".cache", "talos-bazel-disk")
        victim_dir = os.path.join(self.tmp, "do_not_delete")
        put(os.path.join(build_root, "scratch.bin"), "x" * 2048)
        put(os.path.join(disk_cache, "cas", "obj"), "y" * 4096)
        put(os.path.join(victim_dir, "keep.txt"), "safe\n")

        with mock.patch.dict(os.environ, {"HOME": fake_home}):
            preview = remote_agent.verb_clean({
                "prefix": prefix, "keep": 1, "apply": False,
                "deploy_sh": self.deploy_sh, "build_root": victim_dir,
            })
            self.assertTrue(preview["ok"], preview)
            self.assertEqual(len(preview["prunable_bundles"]), 1)
            self.assertIn("20260101_000000_1", preview["prunable_bundles"][0]["path"])
            cache_paths = {c["path"] for c in preview["cache_targets"]}
            self.assertEqual(cache_paths, {build_root, disk_cache})
            self.assertNotIn(victim_dir, cache_paths)
            self.assertTrue(os.path.isdir(os.path.join(prefix, "bundles", "20260101_000000_1")))

            applied = remote_agent.verb_clean({
                "prefix": prefix, "keep": 1, "apply": True,
                "deploy_sh": self.deploy_sh, "build_root": victim_dir,
            })
            self.assertTrue(applied["ok"], applied)
            self.assertFalse(os.path.exists(os.path.join(prefix, "bundles", "20260101_000000_1")))
            self.assertTrue(os.path.isdir(os.path.join(prefix, "bundles", "20260102_000000_2")))
            self.assertTrue(os.path.isdir(os.path.join(prefix, "bundles", "20260103_000000_3")))
            self.assertFalse(os.path.exists(build_root))
            self.assertFalse(os.path.exists(disk_cache))
            self.assertTrue(os.path.isfile(os.path.join(victim_dir, "keep.txt")))
            self.assertTrue(os.path.isfile(log_file))

        # _force_writable must never chmod the target of a symlink.
        target_f = os.path.join(self.tmp, "symlink_target.txt")
        put(target_f, "keep\n", 0o444)
        link_p = os.path.join(self.tmp, "dangling_or_live_link")
        os.symlink(target_f, link_p)
        remote_agent._force_writable(os.unlink, link_p, None)
        self.assertFalse(os.path.lexists(link_p))
        self.assertEqual(os.stat(target_f).st_mode & 0o777, 0o444)


if __name__ == "__main__":
    unittest.main(testLoader=bazel_test_loader())
