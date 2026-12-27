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
import sys
import tempfile
import threading
import unittest
from unittest import mock

from python.runfiles import runfiles
from tools import remote_agent
from tools.remote_agent_lib import (
    common as ra_common,
    host as ra_host,
    items as ra_items,
    lifecycle as ra_lifecycle,
    network_tx as ra_network_tx,
    parsers as ra_parsers,
)
from tools.sharded_test_loader import bazel_test_loader
from tools.test_support import FakeBinDir, run_cli, write_tree

STDIN_LOADER = (
    "import json,sys\n"
    "def _rx(n):\n"
    " b=bytearray()\n"
    " while len(b)<n:\n"
    "  c=sys.stdin.buffer.read(n-len(b))\n"
    "  if not c:raise EOFError()\n"
    "  b.extend(c)\n"
    " return bytes(b)\n"
    "h=sys.stdin.buffer.readline().decode('ascii').split()\n"
    "ab=_rx(int(h[1]));rb=_rx(int(h[2]))\n"
    "ns={'__name__':'__talos_remote_agent__'}\n"
    "exec(compile(ab,'remote_agent.py','exec'),ns)\n"
    "sys.exit(ns['run_stdin_framed'](sys.argv[1],json.loads(rb.decode('utf-8')),ab.decode('utf-8')))\n"
)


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
                raw = (json.dumps(body) if isinstance(body, (dict, list))
                       else body).encode("utf-8")
                self.send_response(code)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(raw)))
                self.end_headers()
                self.wfile.write(raw)

            def log_message(self, fmt, *args):
                pass

        self.server = http.server.HTTPServer(("127.0.0.1", 0), Handler)
        self.port = self.server.server_address[1]
        threading.Thread(target=self.server.serve_forever, daemon=True).start()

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

    def _start_studio(self, responses):
        srv = LoopbackStudio(responses)
        self.addCleanup(srv.close)
        return srv

    def _net_req(self, tx_id, **overrides):
        req = {
            "user": "robot", "interface": "Ethernet",
            "ip": "10.12.34.11", "mask": "255.255.255.0", "router": "10.12.34.1",
            "hostname": "robot-mini", "tx_id": tx_id,
            "rollback_timeout_s": 10, "apply_delay_s": 0,
            "no_rollback_timer": True,
        }
        req.update(overrides)
        return req

    def _run_framed_agent(self, verb, payload, *, cwd=None, env=None):
        agent_bytes = remote_agent.build_standalone_source().encode("utf-8")
        req_bytes = json.dumps(payload).encode("utf-8")
        stdin_data = (
            f"TALOS_AGENT_STDIN_V1 {len(agent_bytes)} {len(req_bytes)}\n".encode("ascii")
            + agent_bytes + req_bytes
        )
        return subprocess.run(
            [shutil.which("python3"), "-I", "-c", STDIN_LOADER, verb],
            input=stdin_data, cwd=cwd, env=env,
            stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=30)

    # REQ-OPS-56
    def test_remote_agent_is_strict_python_3_9_syntax(self):
        with open(self.agent_path, encoding="utf-8") as f:
            ast.parse(f.read(), filename=self.agent_path, feature_version=(3, 9))
        lib_dir = os.path.join(os.path.dirname(os.path.realpath(self.agent_path)), "remote_agent_lib")
        lib_files = sorted(fn for fn in os.listdir(lib_dir) if fn.endswith(".py"))
        self.assertGreaterEqual(len(lib_files), 8, lib_files)
        for fn in lib_files:
            path = os.path.join(lib_dir, fn)
            with open(path, encoding="utf-8") as f:
                ast.parse(f.read(), filename=path, feature_version=(3, 9))
        standalone = remote_agent.build_standalone_source()
        self.assertNotIn("base64", standalone)
        ast.parse(standalone, filename="<standalone:remote_agent.py>", feature_version=(3, 9))

    # REQ-OPS-56
    def test_parsers_against_captured_macos_m4_fixtures(self):
        pm = ra_parsers.parse_pmset_g(CAPTURED_PMSET_G)
        for k, v in (("autorestart", "0"), ("powernap", "1"), ("powermode", "0"), ("ttyskeepawake", "1")):
            self.assertEqual(pm[k], v)
        hp = ra_parsers.parse_hardware_ports(CAPTURED_HWPORTS)
        self.assertEqual((hp["Ethernet"], hp["Wi-Fi"]), ("en0", "en1"))
        svcs = ra_parsers.parse_network_services(CAPTURED_SERVICES)
        self.assertEqual(svcs, {"Ethernet": "enabled", "Thunderbolt Bridge": "disabled", "Wi-Fi": "enabled"})
        self.assertEqual(
            ra_parsers.parse_networksetup_getinfo(SYNTHETIC_ETH_MANUAL),
            {"mode": "manual", "ip": "10.12.34.11", "mask": "255.255.255.0", "router": "10.12.34.1"})
        self.assertEqual(ra_parsers.parse_bluetooth_profiler(CAPTURED_BT_ON), "On")
        self.assertEqual(ra_parsers.parse_bluetooth_profiler("Bluetooth:\n  Address: 00\n"), "Unknown")
        self.assertEqual(ra_parsers.parse_df_free_gib(CAPTURED_DF), 266)
        self.assertEqual(ra_parsers.parse_macos_version("26.3"), (26, 3))
        self.assertEqual(ra_parsers.parse_macos_version("13.4.1"), (13, 4))

        # macOS 26.5 `launchctl print` nests `resource coalition = { state = active }`
        # inside the outer service block; nested blocks must NOT overwrite top-level
        # `state = running` or `pid`.
        macos_26_5_launchctl = (
            "gui/501/org.talos.robot = {\n"
            "\tactive count = 1\n"
            "\tpath = /Users/outliers/Library/LaunchAgents/org.talos.robot.plist\n"
            "\ttype = LaunchAgent\n"
            "\tstate = running\n"
            "\tpid = 4242\n"
            "\tresource coalition = {\n"
            "\t\tID = 99\n"
            "\t\ttype = resource\n"
            "\t\tstate = active\n"
            "\t\tactive count = 2\n"
            "\t}\n"
            "\tjetsam coalition {\n"
            "\t\tstate = active\n"
            "\t}\n"
            "\tenvironment = {\n"
            "\t\tTALOS_LOG_DIR => /opt/talos/logs\n"
            "\t}\n"
            "}\n"
        )
        parsed_lc = ra_parsers.parse_launchctl_print(macos_26_5_launchctl)
        self.assertEqual(parsed_lc.get("state"), "running")
        self.assertEqual(parsed_lc.get("pid"), "4242")
        self.assertEqual(parsed_lc.get("type"), "LaunchAgent")
        self.assertEqual(parsed_lc.get("active count"), "1")

        # detect_service_state must report running=True on macOS 26.5 output.
        def fake_26_5_print(argv, **_kw):
            if argv == ["launchctl", "print", "gui/501/org.talos.robot"]:
                return subprocess.CompletedProcess(argv, 0, macos_26_5_launchctl, "")
            return subprocess.CompletedProcess(argv, 1, "", "")

        with mock.patch.dict(os.environ, {"TALOS_UID_OVERRIDE": "501"}, clear=False), \
             mock.patch.object(ra_host, "host_os", return_value="Darwin"), \
             mock.patch.object(ra_common, "run_cmd", side_effect=fake_26_5_print):
            svc_26_5 = ra_host.detect_service_state(os.path.join(self.tmp, "mac26_prefix"))
        self.assertTrue(svc_26_5["loaded"])
        self.assertTrue(svc_26_5["running"])
        self.assertEqual(svc_26_5["state"], "running")
        self.assertEqual(svc_26_5["pid"], "4242")
        self.assertEqual(svc_26_5["service_domain"], "gui/501")

    # REQ-OPS-56
    def test_deploy_sh_boot_check_json_contract(self):
        for label, os_name, fv, expect_ok in (
            ("darwin_ok", "Darwin", "FileVault is Off.", True),
            ("darwin_fv_on", "Darwin", "FileVault is On.", False),
            ("linux_ok", "Linux", "", True),
        ):
            with self.subTest(case=label), FakeBinDir() as fb:
                fb.add("uname", f"echo {shlex.quote(os_name)}\n")
                fb.add("fdesetup", f"echo {shlex.quote(fv)}\n")
                fb.add("pmset", 'printf " autorestart 1\\n sleep 0\\n"\n')
                fb.add("defaults", "echo 0\n")
                p = run_cli(["bash", self.deploy_sh, "boot-check", "--json"], env=fb.env())
                self.assertEqual(p.returncode == 0, expect_ok, p.stdout + p.stderr)
                parsed = json.loads(p.stdout)
                self.assertEqual(parsed["ok"], expect_ok)
                self.assertEqual(parsed["platform"], os_name)

    # REQ-OPS-56
    def test_validators_fail_closed(self):
        groups = (
            (ra_common.validate_prefix, (
                "rel/path", "/", "/opt/talos/", "/opt/talos/.", "/opt//talos",
                "/opt/../etc", "/opt/a$b", "/opt/a`id`", "/opt/a|b")),
            (ra_common.validate_user, ("root", "Admin", "-bad", "a;b")),
            (ra_common.validate_ipv4_host, ("127.0.0.1", "0.0.0.1", "224.0.0.1", "10.0.0.01", "10.0.0.256")),
            (ra_common.validate_netmask, ("0.0.0.0", "255.255.255.255", "255.0.255.0")),
            (ra_common.validate_hostname, ("-bad", "bad-", "bad.local", "a" * 64)),
        )
        for fn, bad_vals in groups:
            for val in bad_vals:
                with self.assertRaises(ValueError, msg=val):
                    fn(val)

    # REQ-OPS-56
    def test_wifi_disable_refuses_active_wifi_ssh_session(self):
        ctx = {"wifi_dev": "en1"}
        # Case 1: under sudo (env_reset strips SSH_CONNECTION), req['ssh_connection'] still blocks.
        with mock.patch.dict(os.environ, {}, clear=False), \
             mock.patch.object(ra_common, "run_cmd") as m_run:
            os.environ.pop("SSH_CONNECTION", None)
            m_run.return_value = subprocess.CompletedProcess(["ipconfig"], 0, "10.0.0.99\n", "")
            err = ra_items._mac_apply_radios(
                {"competition_radios_off": True, "ssh_connection": "10.0.0.5 51234 10.0.0.99 22"}, ctx)
            self.assertIsNotNone(err)
            self.assertIn("SSH session arrived over Wi-Fi", err)
            self.assertNotIn("networksetup", [c.args[0][0] for c in m_run.call_args_list])

        # Case 2: direct invocation with SSH_CONNECTION in environment also refuses.
        with mock.patch.dict(os.environ, {"SSH_CONNECTION": "10.0.0.5 51234 10.0.0.99 22"}), \
             mock.patch.object(ra_common, "run_cmd") as m_run:
            m_run.return_value = subprocess.CompletedProcess(["ipconfig"], 0, "10.0.0.99\n", "")
            err = ra_items._mac_apply_radios({"competition_radios_off": True}, ctx)
            self.assertIsNotNone(err)
            self.assertIn("SSH session arrived over Wi-Fi", err)

        # Case 3: wired-only host with failing blueutil reports stderr cleanly.
        with mock.patch.object(shutil, "which", return_value="/opt/homebrew/bin/blueutil"), \
             mock.patch.object(ra_common, "run_cmd",
                               return_value=subprocess.CompletedProcess(["blueutil"], 1, "", "bluetooth locked")):
            err = ra_items._mac_apply_radios({"competition_radios_off": True}, {"wifi_dev": ""})
            self.assertIsNotNone(err)
            self.assertIn("bluetooth locked", err)

        # user_home_dir preserves spaces in macOS dscl NFSHomeDirectory output.
        with mock.patch.object(ra_host, "host_os", return_value="Darwin"), \
             mock.patch.object(ra_common, "run_cmd",
                               return_value=subprocess.CompletedProcess([], 0, "NFSHomeDirectory: /Users/remote home\n", "")):
            self.assertEqual(ra_host.user_home_dir("robot"), "/Users/remote home")

    # REQ-OPS-56
    def test_apply_network_confirm_mismatch_wrong_tx_midway_failure_and_rollback(self):
        net_state = {"mode": "dhcp", "ip": "192.168.1.50", "mask": "255.255.255.0", "router": "192.168.1.1"}
        host_state = {"ComputerName": "Mac", "LocalHostName": "Mac", "HostName": "Mac"}
        fail_setmanual = [False]

        def fake_run(argv, **kwargs):
            if argv[:2] == ["networksetup", "-listallnetworkservices"]:
                return subprocess.CompletedProcess(argv, 0, CAPTURED_SERVICES, "")
            if argv[:2] == ["networksetup", "-getinfo"]:
                hdr = "Manual Configuration" if net_state["mode"] == "manual" else "DHCP Configuration"
                return subprocess.CompletedProcess(
                    argv, 0,
                    f"{hdr}\nIP address: {net_state['ip']}\nSubnet mask: {net_state['mask']}\nRouter: {net_state['router']}\n",
                    "")
            if argv[:2] == ["networksetup", "-setmanual"]:
                if fail_setmanual[0]:
                    return subprocess.CompletedProcess(argv, 1, "", "simulated setmanual failure")
                net_state.update({"mode": "manual", "ip": argv[3], "mask": argv[4], "router": argv[5]})
            elif argv[:2] == ["networksetup", "-setdhcp"]:
                net_state.update({"mode": "dhcp", "ip": "192.168.1.50"})
            elif argv[:2] == ["scutil", "--get"]:
                return subprocess.CompletedProcess(argv, 0, host_state[argv[2]] + "\n", "")
            elif argv[:2] == ["scutil", "--set"]:
                host_state[argv[2]] = argv[3]
            return subprocess.CompletedProcess(argv, 0, "", "")

        tx_id = "abcd1234ef56"
        tx_dir = os.path.join(self.tmp, "net_tx")
        fake_home = os.path.join(self.tmp, "robot_home")
        os.makedirs(fake_home)
        tok_path = lambda tid: os.path.join(tx_dir, f"talos_net_tx_{tid}.pending")

        with mock.patch.object(ra_network_tx, "NET_TX_DIR", tx_dir), \
             mock.patch.object(ra_network_tx, "NET_RECOVER_AGENT", ""), \
             mock.patch.object(ra_host, "user_home_dir", return_value=fake_home), \
             mock.patch.object(ra_host, "host_os", return_value="Darwin"), \
             mock.patch.object(ra_common, "run_cmd", side_effect=fake_run):
            res = ra_network_tx.verb_apply_network(self._net_req(tx_id, rollback_timeout_s=30))
            self.assertTrue(res["ok"] and res["changed"], res)
            tok = tok_path(tx_id)
            self.assertTrue(os.path.isfile(tok))
            self.assertEqual(os.stat(tx_dir).st_mode & 0o777, 0o711)
            self.assertEqual(os.stat(tok).st_mode & 0o777, 0o600)
            self.assertFalse(os.path.exists(os.path.join(tx_dir, f"talos_net_tx_{tx_id}.ack")))

            # PermissionError on token stat fails closed.
            with mock.patch.object(os, "lstat", side_effect=PermissionError("EACCES")):
                perm_res = ra_network_tx.verb_confirm_network(
                    {"user": "robot", "tx_id": "deadbeef0000", "interface": "Ethernet", "ip": "10.12.34.11"})
            self.assertFalse(perm_res["ok"] or perm_res["confirmed"])
            self.assertIn("cannot verify pending transaction", perm_res["error"])

            # Wrong tx_id and mismatched IP fail closed without unlinking token.
            for bad_req in (
                {"user": "robot", "tx_id": "deadbeef0000", "interface": "Ethernet", "ip": "10.12.34.11"},
                {"user": "robot", "tx_id": tx_id, "interface": "Ethernet", "ip": "10.99.99.99"},
            ):
                bad = ra_network_tx.verb_confirm_network(bad_req)
                self.assertFalse(bad["ok"] or bad["confirmed"])
                self.assertTrue(os.path.isfile(tok))

            # Tampered ack_path in token JSON is ignored.
            ack = os.path.join(fake_home, ".cache", "talos", "net_ack", f"talos_net_tx_{tx_id}.ack")
            bogus_ack = os.path.join(self.tmp, "bogus.ack")
            write_tree(self.tmp, {"bogus.ack": tx_id + "\n"})
            os.chmod(bogus_ack, 0o600)
            with open(tok, encoding="utf-8") as f:
                tok_data = json.load(f)
            tok_data["ack_path"] = bogus_ack
            with open(tok, "w", encoding="utf-8") as f:
                json.dump(tok_data, f)
            parsed_tok = ra_network_tx._read_and_validate_tx_token(tok)
            self.assertIsNotNone(parsed_tok)
            self.assertEqual(parsed_tok["ack_path"], ack)

            # Matching IP + hostname confirms and rollback timer keeps manual IP.
            cres = ra_network_tx.verb_confirm_network({
                "user": "robot", "tx_id": tx_id, "interface": "Ethernet",
                "ip": "10.12.34.11", "hostname": "robot-mini",
            })
            self.assertTrue(cres["ok"] and cres["confirmed"], cres)
            self.assertTrue(os.path.isfile(ack))
            self.assertEqual(ra_network_tx._run_rollback_timer(tok, 0), 0)
            self.assertEqual((net_state["mode"], net_state["ip"]), ("manual", "10.12.34.11"))
            self.assertFalse(os.path.exists(tok))
            self.assertFalse(os.path.exists(ack))

            # Unconfirmed transaction rolled back restores DHCP & hostname.
            net_state.update({"mode": "dhcp", "ip": "192.168.1.50"})
            host_state.update({"ComputerName": "OrigMac", "LocalHostName": "OrigMac", "HostName": "OrigMac"})
            tx_rb = "111122223333"
            self.assertTrue(ra_network_tx.verb_apply_network(self._net_req(tx_rb, hostname="new-mini"))["ok"])
            tok_rb = tok_path(tx_rb)
            self.assertTrue(os.path.isfile(tok_rb))
            self.assertEqual(ra_network_tx._run_rollback_timer(tok_rb, 0), 0)
            self.assertFalse(os.path.exists(tok_rb))
            self.assertEqual((net_state["mode"], host_state["LocalHostName"]), ("dhcp", "OrigMac"))

            # Deferred commit mode returns BEFORE mutating Ethernet IP.
            tx_def = "def012345678"
            res_def = ra_network_tx.verb_apply_network(
                self._net_req(tx_def, hostname="deferred-mini", apply_delay_s=2))
            self.assertTrue(res_def["ok"] and res_def["deferred"])
            self.assertEqual((net_state["mode"], net_state["ip"]), ("dhcp", "192.168.1.50"))
            tok_def = tok_path(tx_def)
            self.assertEqual(ra_network_tx._run_commit_network(tok_def, 0, 0), 0)
            self.assertFalse(os.path.exists(tok_def))
            self.assertEqual((net_state["mode"], host_state["LocalHostName"]), ("dhcp", "OrigMac"))

            # Failing to stage rollback script refuses before mutating network.
            tx_sf = "555566667777"
            with mock.patch.object(ra_network_tx, "_stage_net_recover_agent", side_effect=OSError("disk full")):
                res_sf = ra_network_tx.verb_apply_network(
                    self._net_req(tx_sf, hostname="unmutated-mini", no_rollback_timer=False))
            self.assertFalse(res_sf["ok"])
            self.assertIn("rollback recovery script", res_sf["error"])
            self.assertEqual((net_state["mode"], host_state["LocalHostName"]), ("dhcp", "OrigMac"))
            self.assertFalse(os.path.exists(tok_path(tx_sf)))

            # Dotted prior HostName FQDN + DHCP placeholder router succeed through rollback.
            net_state.update({"mode": "dhcp", "ip": "192.168.1.50", "router": "none"})
            host_state.update({"ComputerName": "Mac mini", "LocalHostName": "Mac-mini", "HostName": "Mac-mini.local"})
            tx_fqdn = "aa11bb22cc33"
            res_fqdn = ra_network_tx.verb_apply_network(self._net_req(tx_fqdn, apply_delay_s=2))
            self.assertTrue(res_fqdn["ok"] and res_fqdn["deferred"], res_fqdn)
            self.assertEqual(ra_network_tx._run_commit_network(tok_path(tx_fqdn), 0, 0), 0)
            self.assertEqual((net_state["mode"], host_state["HostName"]), ("dhcp", "Mac-mini.local"))

            # FIFO ack, symlinked net_ack dir, and mismatched uid under root all fail closed.
            tx_fifo = "ff11ee22dd33"
            ack_dir_u = os.path.join(fake_home, ".cache", "talos", "net_ack")
            os.makedirs(ack_dir_u, mode=0o700, exist_ok=True)
            tok_fifo = tok_path(tx_fifo)
            write_tree(tx_dir, {os.path.basename(tok_fifo): "{}"})
            os.chmod(tok_fifo, 0o600)
            fifo_ack = os.path.join(ack_dir_u, f"talos_net_tx_{tx_fifo}.ack")
            os.mkfifo(fifo_ack, 0o600)
            self.assertFalse(ra_network_tx._tx_is_confirmed(tok_fifo, fifo_ack, tx_fifo, user="robot"))
            os.unlink(fifo_ack)
            os.unlink(tok_fifo)

            decoy_ack_dir = os.path.join(self.tmp, "decoy_ack_dir")
            victim_ack = os.path.join(decoy_ack_dir, f"talos_net_tx_{tx_fifo}.ack")
            write_tree(decoy_ack_dir, {os.path.basename(victim_ack): tx_fifo + "\n"})
            os.chmod(victim_ack, 0o600)
            shutil.rmtree(ack_dir_u)
            os.symlink(decoy_ack_dir, ack_dir_u)
            write_tree(tx_dir, {os.path.basename(tok_fifo): "{}"})
            self.assertFalse(ra_network_tx._tx_is_confirmed(tok_fifo, fifo_ack, tx_fifo, user="robot"))
            ra_network_tx._cleanup_tx_files(tok_fifo, fifo_ack, user="robot")
            self.assertTrue(os.path.isfile(victim_ack), "_cleanup_tx_files must never unlink through symlinked net_ack")
            os.unlink(ack_dir_u)

            os.makedirs(ack_dir_u, mode=0o700, exist_ok=True)
            write_tree(tx_dir, {os.path.basename(tok_fifo): "{}"})
            write_tree(ack_dir_u, {os.path.basename(fifo_ack): tx_fifo + "\n"})
            with mock.patch.object(os, "geteuid", return_value=0), \
                 mock.patch.object(ra_host, "user_uid", return_value=999999):
                self.assertIsNone(ra_network_tx._open_verified_net_ack_dir("robot"))
                self.assertFalse(ra_network_tx._tx_is_confirmed(tok_fifo, fifo_ack, tx_fifo, user="robot"))
            os.unlink(tok_fifo)

            # Mid-way networksetup failure cleans up pending token and restores hostname.
            net_state.update({"mode": "dhcp", "ip": "192.168.1.50", "router": "192.168.1.1"})
            host_state.update({"ComputerName": "OrigMac", "LocalHostName": "OrigMac", "HostName": "OrigMac"})
            fail_setmanual[0] = True
            tx_fail = "999988887777"
            res_fail = ra_network_tx.verb_apply_network(self._net_req(tx_fail, hostname="broken-mini"))
            self.assertFalse(res_fail["ok"])
            self.assertFalse(os.path.exists(tok_path(tx_fail)))
            self.assertEqual(host_state["LocalHostName"], "OrigMac")

    # REQ-OPS-56
    def test_build_host_apfs_errors_and_linux_enable_boot_restarts_service(self):
        setup_log = os.path.join(self.tmp, "setup.log")
        write_tree(self.tmp, {
            "setup.sh": f'#!/bin/sh\necho "$@" > {shlex.quote(setup_log)}\nexit 0\n',
        }, executable=["setup.sh"])
        bres = ra_lifecycle.verb_setup_build_host({"setup_sh": os.path.join(self.tmp, "setup.sh")})
        self.assertTrue(bres["ok"], bres)
        with open(setup_log, encoding="utf-8") as f:
            args_seen = f.read().strip().split()
        self.assertIn("--yes", args_seen)

        with mock.patch.object(shutil, "which", return_value="/usr/bin/tool"), \
             mock.patch.object(ra_common, "run_cmd",
                               return_value=subprocess.CompletedProcess([], 1, "", "permission denied")):
            apfs_err = ra_items._mac_apply_apfs_bg({}, {})
        self.assertIsNotNone(apfs_err)
        self.assertIn("mdutil", apfs_err)
        self.assertIn("tmutil", apfs_err)

        def fake_apfs_probe(argv, **kwargs):
            outs = {
                "mdutil": "/:\n\tIndexing disabled.\n",
                "defaults": "0\n",
                "tmutil": "com.apple.TimeMachine.2026-01-01-000000.local\n",
            }
            return subprocess.CompletedProcess(argv, 0, outs.get(argv[0], ""), "")

        with mock.patch.object(ra_common, "run_cmd", side_effect=fake_apfs_probe):
            snap_item = ra_items._mac_probe_apfs_bg({}, {})
        self.assertEqual(snap_item["status"], "warn")
        self.assertIn("deletelocalsnapshots", snap_item["fix"])
        self.assertNotIn("robot provision", snap_item["fix"])

        prefix = os.path.join(self.tmp, "linux_boot_prefix")
        os.makedirs(prefix)
        seen_cmds = []
        safe_svc = {
            "platform": "Linux", "loaded": False, "running": False,
            "state": "not_loaded", "pid": "", "running_bundle": "",
            "current": "", "previous": "", "raw": "",
        }
        with mock.patch.object(ra_host, "host_os", return_value="Linux"), \
             mock.patch.object(ra_host, "detect_service_state", return_value=safe_svc), \
             mock.patch.object(ra_common, "run_cmd",
                               side_effect=lambda argv, **kw: (seen_cmds.append(argv), subprocess.CompletedProcess(argv, 0, "", ""))[1]):
            res = ra_lifecycle.verb_gate_and_restart({
                "prefix": prefix, "studio_port": 0, "action": "enable-boot",
                "user": "robot", "deploy_sh": self.deploy_sh,
            })
        self.assertTrue(res["ok"], res)
        self.assertTrue(any(c[:3] == ["bash", self.deploy_sh, "enable-boot"] for c in seen_cmds), seen_cmds)
        self.assertIn(["systemctl", "restart", "talos.service"], seen_cmds)

        # Zero-sudo macOS Aqua user LaunchAgent enable-boot + restart + fail-closed guards.
        mac_prefix = os.path.join(self.tmp, "mac_agent_prefix")
        mac_home = os.path.join(self.tmp, "mac_agent_home")
        os.makedirs(os.path.join(mac_prefix, "current"), exist_ok=True)
        os.makedirs(mac_home, exist_ok=True)
        run_sh = os.path.join(mac_prefix, "current", "run.sh")
        with open(run_sh, "w", encoding="utf-8") as fh:
            fh.write("#!/bin/sh\nexit 0\n")
        os.chmod(run_sh, 0o755)

        mac_cmds = []

        def fake_mac_launchctl(argv, **_kw):
            mac_cmds.append(list(argv))
            if argv == ["launchctl", "print", "gui/501"]:
                return subprocess.CompletedProcess(argv, 0, "gui/501 = {\n}\n", "")
            if argv == ["launchctl", "print", "system/org.talos.robot"]:
                return subprocess.CompletedProcess(argv, 113, "", "Could not find service")
            if argv == ["launchctl", "print", "gui/501/org.talos.robot"]:
                return subprocess.CompletedProcess(argv, 113, "", "Could not find service")
            return subprocess.CompletedProcess(argv, 0, "", "")

        with mock.patch.dict(os.environ, {"TALOS_UID_OVERRIDE": "501"}, clear=False), \
             mock.patch.object(ra_host, "host_os", return_value="Darwin"), \
             mock.patch.object(ra_host, "user_home_dir", return_value=mac_home), \
             mock.patch.object(ra_common, "run_cmd", side_effect=fake_mac_launchctl):
            res_ua = ra_lifecycle.verb_gate_and_restart({
                "prefix": mac_prefix, "studio_port": 0, "action": "enable-boot",
                "user": "outliers", "user_agent": True,
            })
        self.assertTrue(res_ua["ok"], res_ua)
        plist_path = os.path.join(mac_home, "Library", "LaunchAgents", "org.talos.robot.plist")
        self.assertTrue(os.path.isfile(plist_path))
        with open(plist_path, encoding="utf-8") as fh:
            plist_body = fh.read()
        self.assertIn("<string>Aqua</string>", plist_body)
        self.assertIn("<key>AssociatedBundleIdentifiers</key>", plist_body)
        self.assertIn("<string>com.frc.vision.server</string>", plist_body)
        self.assertIn(run_sh, plist_body)
        self.assertIn(["launchctl", "bootstrap", "gui/501", plist_path], mac_cmds)
        self.assertFalse(any(c[0] == "sudo" for c in mac_cmds), mac_cmds)

        # Restart targets gui/501/org.talos.robot when user LaunchAgent is loaded.
        restart_cmds = []

        def fake_mac_loaded(argv, **_kw):
            restart_cmds.append(list(argv))
            if argv == ["launchctl", "print", "gui/501/org.talos.robot"]:
                return subprocess.CompletedProcess(argv, 0, "state = running\npid = 4242\n", "")
            return subprocess.CompletedProcess(argv, 0, "", "")

        with mock.patch.dict(os.environ, {"TALOS_UID_OVERRIDE": "501"}, clear=False), \
             mock.patch.object(ra_host, "host_os", return_value="Darwin"), \
             mock.patch.object(ra_common, "run_cmd", side_effect=fake_mac_loaded):
            res_rs = ra_lifecycle.verb_gate_and_restart({
                "prefix": mac_prefix, "studio_port": 0, "action": "restart",
                "user_agent": True, "allow_unknown_enabled": True,
            })
        self.assertTrue(res_rs["ok"], res_rs)
        self.assertIn(["launchctl", "kickstart", "-k", "gui/501/org.talos.robot"], restart_cmds)

        # Restart upgrades a legacy LaunchAgent plist missing AssociatedBundleIdentifiers.
        with open(plist_path, "w", encoding="utf-8") as fh:
            fh.write("<plist><dict><key>Label</key><string>org.talos.robot</string></dict></plist>\n")
        upgrade_cmds = []
        upgrade_state = {"loaded": True}

        def fake_mac_upgrade(argv, **_kw):
            upgrade_cmds.append(list(argv))
            if argv == ["launchctl", "print", "gui/501"]:
                return subprocess.CompletedProcess(argv, 0, "gui/501 = {}\n", "")
            if argv == ["launchctl", "print", "system/org.talos.robot"]:
                return subprocess.CompletedProcess(argv, 113, "", "")
            if argv == ["launchctl", "print", "gui/501/org.talos.robot"]:
                return subprocess.CompletedProcess(
                    argv, 0 if upgrade_state["loaded"] else 113,
                    "state = running\npid = 4242\n" if upgrade_state["loaded"] else "", "",
                )
            if argv == ["launchctl", "bootout", "gui/501/org.talos.robot"]:
                upgrade_state["loaded"] = False
                return subprocess.CompletedProcess(argv, 0, "", "")
            return subprocess.CompletedProcess(argv, 0, "", "")

        with mock.patch.dict(os.environ, {"TALOS_UID_OVERRIDE": "501"}, clear=False), \
             mock.patch.object(ra_host, "host_os", return_value="Darwin"), \
             mock.patch.object(ra_host, "user_home_dir", return_value=mac_home), \
             mock.patch.object(ra_lifecycle.time, "sleep"), \
             mock.patch.object(ra_common, "run_cmd", side_effect=fake_mac_upgrade):
            res_up = ra_lifecycle.verb_gate_and_restart({
                "prefix": mac_prefix, "studio_port": 0, "action": "restart",
                "user": "outliers", "user_agent": True, "allow_unknown_enabled": True,
            })
        self.assertTrue(res_up["ok"], res_up)
        self.assertIn(["launchctl", "bootstrap", "gui/501", plist_path], upgrade_cmds)
        with open(plist_path, encoding="utf-8") as fh:
            upgraded_plist = fh.read()
        self.assertIn("<key>AssociatedBundleIdentifiers</key>", upgraded_plist)
        self.assertIn("<string>com.frc.vision.server</string>", upgraded_plist)

        # Fail closed if a conflicting root LaunchDaemon system/org.talos.robot is loaded.
        def fake_mac_conflict(argv, **_kw):
            if argv == ["launchctl", "print", "gui/501"]:
                return subprocess.CompletedProcess(argv, 0, "gui/501 = {}\n", "")
            if argv == ["launchctl", "print", "system/org.talos.robot"]:
                return subprocess.CompletedProcess(argv, 0, "state = running\n", "")
            return subprocess.CompletedProcess(argv, 113, "", "")

        with mock.patch.dict(os.environ, {"TALOS_UID_OVERRIDE": "501"}, clear=False), \
             mock.patch.object(ra_host, "host_os", return_value="Darwin"), \
             mock.patch.object(ra_host, "user_home_dir", return_value=mac_home), \
             mock.patch.object(ra_common, "run_cmd", side_effect=fake_mac_conflict):
            res_cf = ra_lifecycle.verb_gate_and_restart({
                "prefix": mac_prefix, "studio_port": 0, "action": "enable-boot",
                "user": "outliers", "user_agent": True, "allow_unknown_enabled": True,
            })
        self.assertFalse(res_cf["ok"])
        self.assertIn("conflicting root LaunchDaemon", res_cf["error"])

        # Peer handover: when standalone Theia com.frc.vision.plist is present,
        # enable-boot disables + boots it out and enables org.talos.robot without sudo.
        peer_plist = os.path.join(mac_home, "Library", "LaunchAgents", "com.frc.vision.plist")
        with open(peer_plist, "w", encoding="utf-8") as fh:
            fh.write("<plist/>\n")
        handover_cmds = []
        peer_state = {"loaded": True}

        def fake_mac_handover(argv, **_kw):
            handover_cmds.append(list(argv))
            if argv == ["launchctl", "print", "gui/501"]:
                return subprocess.CompletedProcess(argv, 0, "gui/501 = {}\n", "")
            if argv == ["launchctl", "print", "gui/501/com.frc.vision"]:
                return subprocess.CompletedProcess(argv, 0 if peer_state["loaded"] else 113, "state = running\n" if peer_state["loaded"] else "", "")
            if argv == ["launchctl", "bootout", "gui/501/com.frc.vision"]:
                peer_state["loaded"] = False
                return subprocess.CompletedProcess(argv, 0, "", "")
            if argv in (["launchctl", "print", "system/org.talos.robot"], ["launchctl", "print", "gui/501/org.talos.robot"]):
                return subprocess.CompletedProcess(argv, 113, "", "")
            return subprocess.CompletedProcess(argv, 0, "", "")

        with mock.patch.dict(os.environ, {"TALOS_UID_OVERRIDE": "501"}, clear=False), \
             mock.patch.object(ra_host, "host_os", return_value="Darwin"), \
             mock.patch.object(ra_host, "user_home_dir", return_value=mac_home), \
             mock.patch.object(ra_lifecycle.time, "sleep"), \
             mock.patch.object(ra_common, "run_cmd", side_effect=fake_mac_handover):
            res_ho = ra_lifecycle.verb_gate_and_restart({
                "prefix": mac_prefix, "studio_port": 0, "action": "enable-boot",
                "user": "outliers", "user_agent": True,
            })
        self.assertTrue(res_ho["ok"], res_ho)
        self.assertIn(["launchctl", "disable", "gui/501/com.frc.vision"], handover_cmds)
        self.assertIn(["launchctl", "bootout", "gui/501/com.frc.vision"], handover_cmds)
        self.assertIn(["launchctl", "enable", "gui/501/org.talos.robot"], handover_cmds)
        self.assertIn(["launchctl", "bootstrap", "gui/501", plist_path], handover_cmds)
        self.assertFalse(any(c[0] == "sudo" for c in handover_cmds), handover_cmds)

    # REQ-OPS-56
    def test_linux_probe_and_apply_leave_network_and_power_unmanaged(self):
        prefix = os.path.join(self.tmp, "linux_prefix")
        home = os.path.join(self.tmp, "linux_home")
        os.makedirs(home)

        def fake_run(argv, **kwargs):
            if argv[:2] == ["id", "-u"]: return subprocess.CompletedProcess(argv, 0, "1000\n", "")
            if argv[:2] == ["id", "-gn"]: return subprocess.CompletedProcess(argv, 0, "robot\n", "")
            if argv[0] == "df": return subprocess.CompletedProcess(argv, 0, CAPTURED_DF, "")
            if argv[:2] == ["bash", self.deploy_sh]:
                return subprocess.CompletedProcess(
                    argv, 0, json.dumps({"platform": "Linux", "ok": True, "note": "Linux uses systemd", "checks": []}), "")
            if argv[0] == "systemctl": return subprocess.CompletedProcess(argv, 0, "LoadState=not-found\n", "")
            return subprocess.CompletedProcess(argv, 0, "", "")

        with mock.patch.object(ra_host, "host_os", return_value="Linux"), \
             mock.patch.object(ra_host, "user_home_dir", return_value=home), \
             mock.patch.object(ra_host, "current_user_name", return_value="robot"), \
             mock.patch.object(ra_common, "run_cmd", side_effect=fake_run):
            res = ra_items.verb_apply({
                "prefix": prefix, "user": "robot", "deploy_sh": self.deploy_sh,
                "ssh_public_key": "ssh-ed25519 AAAA test@pit", "studio_port": 0,
            })
            self.assertTrue(res["ok"], res)
            by_id = {it["id"]: it for it in res["items"]}
            self.assertEqual(by_id["boot.deploy_sh"]["actual"], "Linux uses systemd")
            self.assertNotIn("FileVault", by_id["boot.deploy_sh"].get("expected") or "")
            for key in ("linux.power", "linux.updates", "linux.network"):
                self.assertEqual(by_id[key]["status"], "unmanaged")
            self.assertTrue(os.path.isdir(os.path.join(prefix, "bundles")))
            self.assertTrue(os.path.isfile(os.path.join(home, ".ssh", "authorized_keys")))
            nres = ra_network_tx.verb_apply_network({"ip": "10.12.34.11", "tx_id": "abcd1234ef56"})
            self.assertTrue(nres["ok"] and nres.get("unmanaged"))

    # REQ-OPS-56
    def test_safety_gate_three_way_classification_and_verify_session(self):
        prefix = os.path.join(self.tmp, "gate_prefix")
        cur_studio = os.path.join(prefix, "bundles", "b_studio")
        cur_nostudio = os.path.join(prefix, "bundles", "b_nostudio")
        write_tree(prefix, {
            "bundles/b_studio/bundle_manifest.toml": (
                f'config_sha256 = "{"a" * 64}"\ngit_revision = "deadbeef"\n\n'
                '[studio]\nbridge = "studio/studio_bridge"\n'
            ),
            "bundles/b_nostudio/bundle_manifest.toml": (
                f'config_sha256 = "{"b" * 64}"\ngit_revision = "feedface"\n'
            ),
        })
        os.symlink(cur_studio, os.path.join(prefix, "current"))
        running_svc = {
            "platform": "Darwin", "loaded": True, "running": True,
            "state": "running", "pid": "42", "running_bundle": cur_studio,
            "current": cur_studio, "previous": "", "raw": "",
        }

        cases = (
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
        )
        for label, resp, want_cls, want_code in cases:
            with self.subTest(case=label):
                srv = self._start_studio({"/telemetry.json": resp})
                with mock.patch.object(ra_host, "detect_service_state", return_value=running_svc):
                    g = ra_lifecycle.evaluate_safety_gate(prefix, srv.port)
                self.assertEqual((g["classification"], g["code"]), (want_cls, want_code), g)

        # NO_STUDIO on dead port -> UNKNOWN_ENABLED; UNREACHABLE on running Studio -> REFUSED.
        dead = LoopbackStudio({})
        dead_port = dead.port
        dead.close()
        nostudio_svc = dict(running_svc, running_bundle=cur_nostudio)
        with mock.patch.object(ra_host, "detect_service_state", return_value=nostudio_svc):
            g_ns = ra_lifecycle.evaluate_safety_gate(prefix, dead_port)
            self.assertEqual((g_ns["classification"], g_ns["code"]), ("UNKNOWN_ENABLED", "NO_STUDIO"))
            self.assertFalse(ra_lifecycle.verb_gate_and_restart(
                {"prefix": prefix, "studio_port": dead_port, "action": "none"})["ok"])
            self.assertTrue(ra_lifecycle.verb_gate_and_restart(
                {"prefix": prefix, "studio_port": dead_port, "action": "none", "allow_unknown_enabled": True})["ok"])

        with mock.patch.object(ra_host, "detect_service_state", return_value=running_svc):
            r_unr = ra_lifecycle.verb_gate_and_restart(
                {"prefix": prefix, "studio_port": dead_port, "action": "none", "allow_unknown_enabled": True})
            self.assertFalse(r_unr["ok"])
            self.assertEqual(r_unr["gate"]["code"], "UNREACHABLE")

        # verify-session rejects Phase-1 launch_refused immediately.
        srv_ref = self._start_studio({
            "/drive/summary.json": (200, {"launch_refused": True, "refusal_reason": "duplicate writer"}),
        })
        v_ref = ra_lifecycle.verb_verify_session({"prefix": prefix, "studio_port": srv_ref.port, "timeout_s": 2})
        self.assertFalse(v_ref["ok"])
        self.assertIn("duplicate writer", v_ref["error"])

        # verify-session rejects wrong sha, wrong rev, stopped service; accepts matching new session.
        stopped_svc = dict(running_svc, running=False, state="stopped")
        verify_cases = (
            ("wrong_sha", "s_bad_sha", "9" * 64, "deadbeef", running_svc, 0.4, False),
            ("wrong_rev", "s_bad_rev", "a" * 64, "00000000", running_svc, 0.4, False),
            ("stopped_svc", "s_new", "a" * 64, "deadbeef", stopped_svc, 0.4, False),
            ("matching_ok", "s_new", "a" * 64, "deadbeef", running_svc, 2, True),
        )
        for label, sid, sha, rev, svc, timeout_s, want_ok in verify_cases:
            with self.subTest(verify=label):
                srv = self._start_studio({
                    "/drive/summary.json": (200, {"launch_refused": False}),
                    "/manifest.json": (200, {
                        "session_id": sid, "start_wall_ns": 1900000000000000000,
                        "config_sha256": sha, "git_revision": rev,
                    }),
                })
                with mock.patch.object(ra_host, "detect_service_state", return_value=svc):
                    vres = ra_lifecycle.verb_verify_session({
                        "prefix": prefix, "studio_port": srv.port, "timeout_s": timeout_s,
                        "pre_session_id": "s_old", "pre_start_wall_ns": 1700000000000000000,
                    })
                self.assertEqual(vres["ok"], want_ok, (label, vres))
                if want_ok:
                    self.assertEqual(vres["session_id"], "s_new")

    # REQ-OPS-56
    def test_clean_previews_delegates_to_deploy_sh_prune_and_preserves_logs(self):
        prefix = os.path.join(self.tmp, "clean_prefix")
        stamps = ("20260101_000000_1", "20260102_000000_2", "20260103_000000_3")
        write_tree(prefix, {
            **{f"bundles/{s}/run.sh": "#!/bin/sh\n" for s in stamps},
            "logs/match_01/manifest.json": "{}\n",
        }, executable=[f"bundles/{s}/run.sh" for s in stamps])
        os.symlink(os.path.join(prefix, "bundles", stamps[2]), os.path.join(prefix, "current"))
        os.symlink(os.path.join(prefix, "bundles", stamps[1]), os.path.join(prefix, "previous"))
        log_file = os.path.join(prefix, "logs", "match_01", "manifest.json")

        fake_home = os.path.join(self.tmp, "clean_home")
        build_root = os.path.join(fake_home, ".cache", "talos-remote-build")
        disk_cache = os.path.join(fake_home, ".cache", "talos-bazel-disk")
        victim_dir = os.path.join(self.tmp, "do_not_delete")
        write_tree(fake_home, {
            ".cache/talos-remote-build/scratch.bin": "x" * 2048,
            ".cache/talos-bazel-disk/cas/obj": "y" * 4096,
        })
        write_tree(victim_dir, {"keep.txt": "safe\n"})

        with mock.patch.dict(os.environ, {"HOME": fake_home}):
            base_req = {"prefix": prefix, "keep": 1, "deploy_sh": self.deploy_sh, "build_root": victim_dir}
            preview = ra_lifecycle.verb_clean(dict(base_req, apply=False))
            self.assertTrue(preview["ok"], preview)
            self.assertEqual(len(preview["prunable_bundles"]), 1)
            self.assertIn(stamps[0], preview["prunable_bundles"][0]["path"])
            cache_paths = {c["path"] for c in preview["cache_targets"]}
            self.assertEqual(cache_paths, {build_root, disk_cache})
            self.assertNotIn(victim_dir, cache_paths)
            self.assertTrue(os.path.isdir(os.path.join(prefix, "bundles", stamps[0])))

            applied = ra_lifecycle.verb_clean(dict(base_req, apply=True))
            self.assertTrue(applied["ok"], applied)
            self.assertFalse(os.path.exists(os.path.join(prefix, "bundles", stamps[0])))
            self.assertTrue(os.path.isdir(os.path.join(prefix, "bundles", stamps[1])))
            self.assertTrue(os.path.isdir(os.path.join(prefix, "bundles", stamps[2])))
            self.assertFalse(os.path.exists(build_root))
            self.assertFalse(os.path.exists(disk_cache))
            self.assertTrue(os.path.isfile(os.path.join(victim_dir, "keep.txt")))
            self.assertTrue(os.path.isfile(log_file))

        # _force_writable must never chmod the target of a symlink.
        target_f = os.path.join(self.tmp, "symlink_target.txt")
        write_tree(self.tmp, {"symlink_target.txt": "keep\n"})
        os.chmod(target_f, 0o444)
        link_p = os.path.join(self.tmp, "dangling_or_live_link")
        os.symlink(target_f, link_p)
        ra_common._force_writable(os.unlink, link_p, None)
        self.assertFalse(os.path.lexists(link_p))
        self.assertEqual(os.stat(target_f).st_mode & 0o777, 0o444)

    # REQ-OPS-56
    def test_storage_and_authorized_keys_refuse_symlinks_and_drop_privileges(self):
        decoy = os.path.join(self.tmp, "decoy_etc")
        os.makedirs(decoy)
        sym_parent = os.path.join(self.tmp, "sym_parent")
        os.symlink(decoy, sym_parent)
        sym_prefix = os.path.join(self.tmp, "sym_prefix")
        os.symlink(decoy, sym_prefix)
        real_prefix = os.path.join(self.tmp, "real_prefix")
        os.makedirs(os.path.join(real_prefix, "bundles"))
        os.symlink(decoy, os.path.join(real_prefix, "logs"))
        for bad_prefix in (os.path.join(sym_parent, "talos"), sym_prefix, real_prefix):
            err = ra_items._apply_storage({}, {"prefix": bad_prefix, "user": "robot"})
            self.assertIsNotNone(err)
            self.assertIn("refusing symlink", err)
        self.assertFalse(os.path.exists(os.path.join(decoy, "talos")))

        # Under root, _apply_storage only fchowns newly created or root-owned dirs.
        owned_prefix = os.path.join(self.tmp, "owned_prefix")
        os.makedirs(os.path.join(owned_prefix, "bundles"))
        os.makedirs(os.path.join(owned_prefix, "logs"))
        owned_st = os.stat(owned_prefix)
        target_uid = owned_st.st_uid + 1
        target_gid = owned_st.st_gid + 1
        fchown_calls = []
        with mock.patch.object(os, "geteuid", return_value=0), \
             mock.patch.object(ra_host, "user_uid", return_value=target_uid), \
             mock.patch.object(ra_host, "user_gid", return_value=target_gid), \
             mock.patch.object(os, "fchown", side_effect=lambda fd, u, g: fchown_calls.append((fd, u, g))):
            self.assertIsNone(ra_items._apply_storage({}, {"prefix": owned_prefix, "user": "robot"}))
            self.assertEqual(fchown_calls, [])
            fresh_prefix = os.path.join(self.tmp, "fresh_prefix")
            self.assertIsNone(ra_items._apply_storage({}, {"prefix": fresh_prefix, "user": "robot"}))
            self.assertEqual(len(fchown_calls), 3)
            self.assertTrue(all(u == target_uid and g == target_gid for _, u, g in fchown_calls))

        # _apply_authorized_key refuses symlink ~/.ssh and symlink ~/.ssh/authorized_keys.
        home_sym_dir = os.path.join(self.tmp, "home_sym_dir")
        os.makedirs(home_sym_dir)
        os.symlink(decoy, os.path.join(home_sym_dir, ".ssh"))
        home_sym_ak = os.path.join(self.tmp, "home_sym_ak")
        os.makedirs(os.path.join(home_sym_ak, ".ssh"))
        victim = os.path.join(self.tmp, "victim.txt")
        write_tree(self.tmp, {"victim.txt": "untouched\n"})
        os.chmod(victim, 0o600)
        os.symlink(victim, os.path.join(home_sym_ak, ".ssh", "authorized_keys"))
        for bad_home in (home_sym_dir, home_sym_ak):
            with mock.patch.object(ra_host, "user_home_dir", return_value=bad_home):
                err = ra_items._apply_authorized_key({"ssh_public_key": "ssh-ed25519 AAAA k@h"}, {"user": "robot"})
            self.assertIsNotNone(err)
            self.assertIn("refusing symlink", err)
        with open(victim, encoding="utf-8") as f:
            self.assertEqual(f.read(), "untouched\n")

        # Under root, _apply_authorized_key drops privileges via subprocess(user, group, extra_groups=[]).
        seen_subproc = []
        with mock.patch.object(os, "geteuid", return_value=0), \
             mock.patch.object(ra_host, "user_uid", return_value=501), \
             mock.patch.object(ra_host, "user_gid", return_value=20), \
             mock.patch.object(ra_host, "user_home_dir", return_value=home_sym_ak), \
             mock.patch.object(subprocess, "run",
                               side_effect=lambda argv, **kw: (seen_subproc.append((argv, kw)),
                                                               subprocess.CompletedProcess(argv, 0, b'{"ok": true}', b""))[1]):
            self.assertIsNone(ra_items._apply_authorized_key({"ssh_public_key": "ssh-ed25519 AAAA k@h"}, {"user": "robot"}))
        self.assertEqual(len(seen_subproc), 1)
        cmd_argv, kw = seen_subproc[0]
        self.assertEqual(cmd_argv[:3], [sys.executable, "-I", "-c"], cmd_argv)
        self.assertEqual((kw["user"], kw["group"], kw["extra_groups"]), (501, 20, []))
        self.assertIsInstance(kw["input"], bytes)

        # Real subprocess execution under LC_ALL=POSIX with in-memory & auto-built standalone source.
        real_home = os.path.join(self.tmp, "real_userop_home")
        os.makedirs(real_home)
        agent_src = remote_agent.build_standalone_source()
        for src_val, key_text in (
            (agent_src, "ssh-ed25519 AAAAPOSIX test@pit"),
            (None, "ssh-ed25519 AAAABUILDER test@pit"),
        ):
            with mock.patch.object(ra_common, "_IN_MEMORY_AGENT_SOURCE", src_val), \
                 mock.patch.object(ra_host, "user_home_dir", return_value=real_home), \
                 mock.patch.dict(os.environ, {"LC_ALL": "POSIX", "LANG": "C"}):
                out = ra_host._run_as_dropped_user_op(
                    "robot", "apply-authorized-key", {"user": "robot", "pubkey": key_text})
            self.assertTrue(out["ok"], out)
        with open(os.path.join(real_home, ".ssh", "authorized_keys"), encoding="utf-8") as f:
            ak_text = f.read()
        self.assertIn("ssh-ed25519 AAAAPOSIX test@pit", ak_text)
        self.assertIn("ssh-ed25519 AAAABUILDER test@pit", ak_text)

        # Staging rollback agent creates a 0700 root-only agent/ subdirectory.
        stage_dir = os.path.join(self.tmp, "stage_net_tx")
        for src_val in (agent_src, None):
            with mock.patch.object(ra_network_tx, "NET_TX_DIR", stage_dir), \
                 mock.patch.object(ra_network_tx, "NET_RECOVER_AGENT", ""), \
                 mock.patch.object(ra_common, "_IN_MEMORY_AGENT_SOURCE", src_val):
                staged = ra_network_tx._stage_net_recover_agent()
            self.assertTrue(os.path.isfile(staged))
            self.assertEqual(os.stat(os.path.dirname(staged)).st_mode & 0o777, 0o700)
            self.assertEqual(os.stat(staged).st_mode & 0o777, 0o700)

    # REQ-OPS-56
    def test_stdin_framed_materializes_deploy_sh_cleans_up_and_direct_cli_refused(self):
        self.assertEqual(remote_agent.main(["probe", "--request", "a.json", "--result", "b.json"]), 2)
        marker_file = os.path.join(self.tmp, "deploy_path_seen.txt")
        fake_deploy = (
            "#!/usr/bin/env bash\n"
            f'printf "%s\\n" "$0" > {shlex.quote(marker_file)}\n'
            'echo "logs ok"\n'
        )
        prefix = os.path.join(self.tmp, "framed_prefix")
        os.makedirs(prefix)
        p = self._run_framed_agent("logs", {"prefix": prefix, "deploy_sh_source": fake_deploy})
        self.assertEqual(p.returncode, 0, p.stderr.decode("utf-8", "replace"))
        res = json.loads(p.stdout.decode("utf-8"))
        self.assertTrue(res["ok"], res)
        self.assertIn("logs ok", res["output"])
        with open(marker_file, encoding="utf-8") as f:
            staged_deploy = f.read().strip()
        self.assertTrue(staged_deploy.endswith("/deploy.sh"))
        self.assertFalse(os.path.exists(staged_deploy), "temp deploy.sh dir must be removed after run_stdin_framed")
        self.assertFalse(os.path.exists(os.path.dirname(staged_deploy)))

    # REQ-OPS-56
    def test_isolated_mode_blocks_rogue_imports_and_rollback_children_use_dash_i(self):
        real_py = shutil.which("python3")
        evil_cwd = os.path.join(self.tmp, "evil_cwd")
        evil_pypath = os.path.join(self.tmp, "evil_pypath")
        marker = os.path.join(self.tmp, "hijacked.marker")
        rogue_code = (
            f"with open({marker!r}, 'w', encoding='utf-8') as _f:\n"
            "    _f.write('pwned\\n')\n"
            "raise SystemExit(99)\n"
        )
        write_tree(evil_cwd, {"json.py": rogue_code, "subprocess.py": rogue_code})
        write_tree(evil_pypath, {"json.py": rogue_code})

        evil_env = dict(os.environ, PYTHONPATH=evil_pypath)
        ctrl = run_cli([real_py, "-c", "import json"], cwd=evil_cwd, env=evil_env, timeout=15)
        self.assertEqual(ctrl.returncode, 99)
        self.assertTrue(os.path.exists(marker))
        os.unlink(marker)

        # 1. Stdin-framed execution under python3 -I ignores rogue cwd & PYTHONPATH.
        prefix = os.path.join(self.tmp, "iso_prefix")
        os.makedirs(prefix)
        proc = self._run_framed_agent(
            "logs", {"prefix": prefix, "deploy_sh_source": "#!/usr/bin/env bash\necho iso_logs_ok\n"},
            cwd=evil_cwd, env=evil_env)
        self.assertEqual(proc.returncode, 0, proc.stderr.decode("utf-8", "replace"))
        self.assertTrue(json.loads(proc.stdout.decode("utf-8"))["ok"])
        self.assertFalse(os.path.exists(marker), "rogue json.py/subprocess.py must never be imported under -I")

        # 2. _run_as_dropped_user_op passes -I and resists rogue cwd + PYTHONPATH.
        iso_home = os.path.join(self.tmp, "iso_home")
        os.makedirs(iso_home)
        orig_cwd = os.getcwd()
        os.chdir(evil_cwd)
        self.addCleanup(os.chdir, orig_cwd)
        with mock.patch.object(ra_common, "_IN_MEMORY_AGENT_SOURCE", None), \
             mock.patch.object(ra_host, "user_home_dir", return_value=iso_home), \
             mock.patch.dict(os.environ, {"PYTHONPATH": evil_pypath}):
            out = ra_host._run_as_dropped_user_op(
                "robot", "apply-authorized-key",
                {"user": "robot", "pubkey": "ssh-ed25519 AAAAISO test@pit"})
        self.assertTrue(out["ok"], out)
        self.assertFalse(os.path.exists(marker))

        # 3. verb_apply_network spawns BOTH _commit-network and _rollback-network with -I.
        tx_dir = os.path.join(self.tmp, "iso_net_tx")
        popen_calls = []

        def fake_net_run(argv, **kwargs):
            if argv[:2] == ["networksetup", "-listallnetworkservices"]:
                return subprocess.CompletedProcess(argv, 0, CAPTURED_SERVICES, "")
            if argv[:2] == ["networksetup", "-getinfo"]:
                return subprocess.CompletedProcess(
                    argv, 0, "DHCP Configuration\nIP address: 192.168.1.50\nSubnet mask: 255.255.255.0\nRouter: 192.168.1.1\n", "")
            if argv[:2] == ["scutil", "--get"]:
                return subprocess.CompletedProcess(argv, 0, "Mac\n", "")
            return subprocess.CompletedProcess(argv, 0, "", "")

        with mock.patch.object(ra_network_tx, "NET_TX_DIR", tx_dir), \
             mock.patch.object(ra_network_tx, "NET_RECOVER_AGENT", ""), \
             mock.patch.object(ra_common, "_IN_MEMORY_AGENT_SOURCE", None), \
             mock.patch.object(ra_host, "user_home_dir", return_value=iso_home), \
             mock.patch.object(ra_host, "host_os", return_value="Darwin"), \
             mock.patch.object(ra_common, "run_cmd", side_effect=fake_net_run), \
             mock.patch.object(subprocess, "Popen",
                               side_effect=lambda argv, **kw: (popen_calls.append(argv), mock.MagicMock())[1]):
            r_def = ra_network_tx.verb_apply_network(
                self._net_req("aaaa1111bbbb", apply_delay_s=2, no_rollback_timer=False))
            r_imm = ra_network_tx.verb_apply_network(
                self._net_req("cccc2222dddd", apply_delay_s=0, no_rollback_timer=False))
        self.assertTrue(r_def["ok"] and r_imm["ok"], (r_def, r_imm))
        self.assertEqual(len(popen_calls), 2, popen_calls)
        staged_script = os.path.join(tx_dir, "agent", "net_recover_agent.py")
        self.assertEqual(popen_calls[0][:4], [sys.executable, "-I", staged_script, "_commit-network"])
        self.assertEqual(popen_calls[1][:4], [sys.executable, "-I", staged_script, "_rollback-network"])

        rb_proc = run_cli(
            [real_py, "-I", staged_script, "_rollback-network", os.path.join(tx_dir, "missing.pending"), "0"],
            cwd=evil_cwd, env=evil_env)
        self.assertEqual(rb_proc.returncode, 0, rb_proc.stderr)
        self.assertFalse(os.path.exists(marker))

    # REQ-OPS-56: verb_logs forwards validated --session/--node/--tail flags and
    # verb_list_sessions orders sessions chronologically by start_wall_ns while
    # refusing symlinked log roots.
    def test_verb_logs_flags_and_list_sessions_ordering(self):
        prefix = os.path.join(self.tmp, "pit_prefix")
        sec = 1_000_000_000
        write_tree(prefix, {
            "logs/z_old/manifest.json": json.dumps({"session_id": "z_old", "start_wall_ns": 1_700_000_100 * sec, "nodes": []}),
            "logs/a_new/manifest.json": json.dumps({"session_id": "a_new", "start_wall_ns": 1_700_000_200 * sec, "nodes": []}),
            "logs/a_new/intake.log": "line1\nline2\nline3\n",
        })
        decoy_dir = os.path.join(self.tmp, "decoy_sess")
        os.makedirs(decoy_dir)
        os.symlink(decoy_dir, os.path.join(prefix, "logs", "symlink_sess"))

        listed = ra_lifecycle.verb_list_sessions({"prefix": prefix})
        self.assertTrue(listed["ok"], listed)
        self.assertEqual([s["id"] for s in listed["sessions"]], ["z_old", "a_new"])

        sym_prefix = os.path.join(self.tmp, "sym_list_prefix")
        os.makedirs(sym_prefix)
        os.symlink(decoy_dir, os.path.join(sym_prefix, "logs"))
        bad_list = ra_lifecycle.verb_list_sessions({"prefix": sym_prefix})
        self.assertFalse(bad_list["ok"])
        self.assertIn("refusing symlink", bad_list["error"])

        res = ra_lifecycle.verb_logs({
            "prefix": prefix, "deploy_sh": self.deploy_sh,
            "session": "a_new", "node": "intake", "tail": 2,
        })
        self.assertTrue(res["ok"], res)
        self.assertIn("last 2 of 3 lines", res["output"])
        self.assertIn("line2\nline3\n", res["output"])
        self.assertNotIn("line1\n", res["output"])

        for bad_req in (
            {"prefix": prefix, "deploy_sh": self.deploy_sh, "node": "../evil"},
            {"prefix": prefix, "deploy_sh": self.deploy_sh, "session": "a/b"},
            {"prefix": prefix, "deploy_sh": self.deploy_sh, "tail": 0},
            {"prefix": prefix, "deploy_sh": self.deploy_sh, "tail": True},
        ):
            with self.assertRaises(ValueError, msg=repr(bad_req)):
                ra_lifecycle.verb_logs(bad_req)


if __name__ == "__main__":
    unittest.main(testLoader=bazel_test_loader())
