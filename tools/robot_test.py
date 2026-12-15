"""Unit and stub-transport tests for tools/robot.py (REQ-OPS-56).

Verifies deploy.toml parsing and derivation, missing-fact refusal, RoboRIO
-Pcompanion/-PteamNumber derivation, Stage 0 constant preflight before Python
on fresh Macs lacking CLT, SSH ControlMaster cleanup, transactional static
network confirmation, pre-build & atomic post-sudo enabled-robot gating,
UNKNOWN_ENABLED confirmation gate, push/remote-build modes, rollback safety,
status protocol-mismatch reporting, logs, fetch, and clean.
"""

import ast
import getpass
import http.server
import io
import json
import os
import platform
import shlex
import shutil
import struct
import subprocess
import sys
import tempfile
import threading
import unittest
from unittest import mock

from python.runfiles import runfiles
from tools import robot as robot_main
from tools.remote_agent_lib import common as ra_common
from tools.robot_cli import (
    config as robot_config,
    controls as robot_controls,
    ops as robot_ops,
    transport as robot_transport,
    workspace as robot_workspace,
)
from tools.sharded_test_loader import bazel_test_loader
from tools.test_support import FakeBinDir, ScratchGitRepo, run_cli, write_tree

CLI_TIMEOUT_S = 60
SSH_TIMEOUT_S = 30.0


def _macho(cpu_type):
    return b"\xcf\xfa\xed\xfe" + struct.pack("<I", cpu_type) + b"\x00" * 56


def _elf(machine):
    return b"\x7fELF" + b"\x00" * 14 + struct.pack("<H", machine) + b"\x00" * 44


def make_arm64_macho():
    return _macho(0x01000007)


def make_elf_x86_64():
    return _elf(62)


def make_host_launcher_bytes():
    os_name, arch = platform.system(), platform.machine()
    if os_name == "Darwin":
        return _macho(0x01000007 if arch == "arm64" else 0x01000007 - 5)
    return _elf(183 if arch in ("aarch64", "arm64") else 62)


class LoopbackStudio:
    def __init__(self, responses, on_request=None):
        self.responses = dict(responses)
        self.on_request = on_request
        self.counts = {}
        outer = self

        class Handler(http.server.BaseHTTPRequestHandler):
            def do_GET(self):
                n = outer.counts.get(self.path, 0) + 1
                outer.counts[self.path] = n
                entry = (outer.on_request(self.path, n) if outer.on_request
                         else outer.responses.get(self.path))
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


class RobotCliTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rf = runfiles.Create()
        cls.robot_py = rf.Rlocation("_main/tools/robot.py")
        cls.agent_py = rf.Rlocation("_main/tools/remote_agent.py")
        cls.deploy_sh = rf.Rlocation("_main/tools/deploy.sh")

    def setUp(self):
        tmp = tempfile.TemporaryDirectory(ignore_cleanup_errors=True)
        self.addCleanup(tmp.cleanup)
        self.tmp = os.path.realpath(tmp.name)

    def _start_studio(self, responses=None, on_request=None):
        srv = LoopbackStudio(responses or {}, on_request=on_request)
        self.addCleanup(srv.close)
        return srv

    def _deploy_toml(self, prefix=None, *, address="10.12.34.11", team=1234,
                     ssh_user="robot", studio_port=None,
                     bundle="//main_processor:robot_bundle", no_studio=None,
                     extra_main=""):
        lines = [f"[robot]\nteam = {team}\n", "[main_processor]\n"]
        if address is not None:
            lines.append(f"address = {json.dumps(address)}\n")
        if ssh_user is not None:
            lines.append(f"ssh_user = {json.dumps(ssh_user)}\n")
        if prefix is not None:
            lines.append(f"prefix = {json.dumps(prefix)}\n")
        if studio_port is not None:
            lines.append(f"studio_port = {studio_port}\n")
        if extra_main:
            lines.append(extra_main)
        if bundle is not None or no_studio is not None:
            lines.append("[bundles]\n")
            if bundle is not None:
                lines.append(f"default = {json.dumps(bundle)}\n")
            if no_studio is not None:
                lines.append(f"no_studio = {json.dumps(no_studio)}\n")
        return "".join(lines)

    def _seed_bundle(self, prefix, stamp, sha, *, studio=True):
        bundle = os.path.join(prefix, "bundles", stamp)
        manifest = (
            f'bundle_version = 1\nconfig_path = "c.toml"\n'
            f'config_sha256 = "{sha}"\n'
            + ('\n[studio]\nbridge = "studio/studio_bridge"\n' if studio else "")
        )
        write_tree(bundle, {
            "run.sh": "#!/usr/bin/env bash\nexit 0\n",
            "bundle_manifest.toml": manifest,
        }, executable=["run.sh"])
        return bundle

    def _make_repo(self, deploy_toml="", layout="siblings", dirty=False):
        files = {".gitignore": "bazel-*\n"}
        if deploy_toml:
            files["deploy.toml"] = deploy_toml
        if layout == "siblings":
            files["MODULE.bazel"] = (
                'module(name = "robot_repo")\n'
                'local_path_override(module_name = "talos", path = "../talos")\n'
                'studio_web(name = "studio_web", path = "../talos/bazel-bin/studio/dist")\n'
            )
        else:
            files["MODULE.bazel"] = 'module(name = "solo")\n'
        scratch = ScratchGitRepo(files)
        self.addCleanup(scratch.close)
        if layout == "siblings":
            write_tree(scratch.root / "talos", {
                "studio/BUILD": "# stub\n",
                "tools/mac_qualify.sh": (
                    '#!/usr/bin/env bash\nROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"\n'
                    '[ -f "$ROOT/studio/BUILD" ] || { echo "missing talos root: $ROOT" >&2; exit 1; }\n'
                    'echo "qualify ok root=$ROOT"\n'
                ),
            }, executable=["tools/mac_qualify.sh"])
        if dirty:
            scratch.write_tree({"DIRTY.txt": "dirty\n"})
        return str(scratch.path), str(scratch.root)

    def _make_harness(self, remote_os="Darwin", remote_arch="arm64", clt_ok=True,
                      launchd_state="running", bundle_sha="a" * 64,
                      bundle_rev="deadbeef1234", bundle_studio=True,
                      launcher_bytes=None, remote_home_name="remote_home",
                      ssh_connection="", wifi_ip="192.168.1.99",
                      eth_mode="manual", eth_ip="10.12.34.11",
                      strict_ip_routing=False):
        case_dir = tempfile.mkdtemp(dir=self.tmp, prefix="h_")
        local_bin = FakeBinDir()
        remote_bin = FakeBinDir()
        self.addCleanup(local_bin.close)
        self.addCleanup(remote_bin.close)
        remote_home = os.path.join(case_dir, remote_home_name)
        remote_prefix = os.path.join(case_dir, "remote_prefix")
        local_home = os.path.join(case_dir, "local_home")
        clt_dir = os.path.join(case_dir, "clt")
        net_tx_dir = os.path.join(case_dir, "net_tx")
        kickstart_log = os.path.join(case_dir, "kickstart.log")
        systemctl_log = os.path.join(case_dir, "systemctl.log")
        sudo_log = os.path.join(case_dir, "sudo.log")
        ssh_targets_log = os.path.join(case_dir, "ssh_targets.log")
        bazel_log = os.path.join(case_dir, "bazel.log")
        net_state_file = os.path.join(case_dir, "net_state.txt")
        host_state_file = os.path.join(case_dir, "host_state.txt")
        for d in (remote_home, remote_prefix, local_home, clt_dir, net_tx_dir):
            os.makedirs(d, exist_ok=True)
        os.chmod(net_tx_dir, 0o700)
        write_tree(case_dir, {
            "net_state.txt": f"{eth_mode}\n{eth_ip}\n255.255.255.0\n10.12.34.1\n",
            "host_state.txt": "robot-mini\n",
        })
        write_tree(remote_home, {".ssh/authorized_keys": "ssh-ed25519 AAAA t@pit\n"})

        real_python = shutil.which("python3")
        real_rsync = shutil.which("rsync")
        real_chmod = shutil.which("chmod")

        manifest_lines = [
            "bundle_version = 1",
            'config_path = "config/robot.toml"',
            f"config_sha256 = {json.dumps(bundle_sha)}",
            f"git_revision = {json.dumps(bundle_rev)}",
            "git_dirty = false",
        ]
        if bundle_studio:
            manifest_lines += ["", "[studio]", 'bridge = "studio/studio_bridge"',
                               'webroot = "studio/webroot"']
        manifest_text = "\n".join(manifest_lines) + "\n"
        payload = launcher_bytes if launcher_bytes is not None else make_arm64_macho()

        bazel_script = f"""#!{real_python}
# BAZELISK_SKIP_WRAPPER (recognized by tools/setup.sh detect_bazel)
import os, sys
with open({bazel_log!r}, "a", encoding="utf-8") as f:
    f.write(" ".join(sys.argv[1:]) + "\\n")
if "cquery" in sys.argv:
    print("bazel-bin/main_processor/robot_bundle")
    sys.exit(0)
if "run" in sys.argv and any(a.endswith("//controller_processor/rio:gradlew") for a in sys.argv):
    print("stub gradlew deploy ok:", " ".join(sys.argv[1:]))
    sys.exit(0)
if "build" in sys.argv:
    if "//studio:web_dist" in sys.argv:
        d = os.path.join(os.getcwd(), "bazel-bin", "studio", "dist")
        os.makedirs(d, exist_ok=True)
        with open(os.path.join(d, "index.html"), "w") as f:
            f.write("<html>ok</html>\\n")
        sys.exit(0)
    out = os.path.join(os.getcwd(), "bazel-bin", "main_processor", "robot_bundle")
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, "run.sh"), "w") as f:
        f.write("#!/usr/bin/env bash\\nexit 0\\n")
    os.chmod(os.path.join(out, "run.sh"), 0o755)
    with open(os.path.join(out, "launcher"), "wb") as f:
        f.write({payload!r})
    os.chmod(os.path.join(out, "launcher"), 0o755)
    with open(os.path.join(out, "bundle_manifest.toml"), "w") as f:
        f.write({manifest_text!r})
    sys.exit(0)
"""
        local_bin.add("bazel", bazel_script)
        remote_bin.add("bazel", bazel_script)

        remote_stubs = {
            "uname": (
                f'if [ "$1" = -s ]; then echo {shlex.quote(remote_os)}; exit 0; fi\n'
                f'if [ "$1" = -m ]; then echo {shlex.quote(remote_arch)}; exit 0; fi\n'
                f'echo {shlex.quote(remote_os + " " + remote_arch)}\n'
            ),
            "sw_vers": "echo 26.3\n",
            "brew": 'echo "Homebrew 4.4.0"\n',
            "xcode-select": f"echo {shlex.quote(clt_dir)}\n" if clt_ok else "exit 2\n",
            "fdesetup": 'echo "FileVault is Off."\n',
            "pmset": 'printf " autorestart 1\\n sleep 0\\n displaysleep 0\\n disksleep 0\\n powernap 0\\n standby 0\\n womp 0\\n tcpkeepalive 0\\n ttyskeepawake 1\\n powermode 0\\n"\n',
            "defaults": "echo 0\n",
            "df": 'echo "Filesystem 1024-blocks Used Available Capacity Mounted on"\necho "/dev/disk3s1 250000000 50000000 180000000 20% /"\n',
            "id": 'case "$1" in -un) echo robot ;; -gn) echo staff ;; *) echo 501 ;; esac\n',
            "dscl": f'case "$*" in *list*) echo "robot 501" ;; *NFSHomeDirectory*) echo "NFSHomeDirectory: {remote_home}" ;; esac\n',
            "ipconfig": f'if [ "$1" = "getifaddr" ] && [ "$2" = "en1" ]; then echo {shlex.quote(wifi_ip)}; exit 0; fi\nexit 1\n',
            "mdutil": 'printf "/:\\n\\tIndexing disabled.\\n"\n',
            "tmutil": 'echo "Snapshots:"\n',
            "blueutil": "echo 0\n",
            "tee": "cat >/dev/null\n",
            "chown": "exit 0\n",
            "install": '#!/usr/bin/env bash\nif [ "$1" = "-d" ]; then mkdir -p "${@: -1}"; fi\nexit 0\n',
            "chmod": (
                '#!/usr/bin/env bash\n'
                'for a in "$@"; do case "$a" in /etc/systemd/*|/Library/*) exit 0 ;; esac; done\n'
                f'exec {shlex.quote(real_chmod)} "$@"\n'
            ),
            "launchctl": (
                "#!/usr/bin/env bash\n"
                'if [ "$1" = "print" ] && [ "$2" = "system/org.talos.robot" ]; then\n'
                f'  if [ {shlex.quote(launchd_state)} = "not_loaded" ]; then exit 113; fi\n'
                f'  printf \'system/org.talos.robot = {{\\n\\tstate = %s\\n\\tpid = 4242\\n}}\\n\' {shlex.quote(launchd_state)}\n'
                "  exit 0\nfi\n"
                'if [ "$1" = "print" ] && [ "$2" = "system/com.openssh.sshd" ]; then\n'
                '  echo "system/com.openssh.sshd = { state = not running }"; exit 0\nfi\n'
                f'if [ "$1" = "kickstart" ]; then printf \'%s\\n\' "$*" >> {shlex.quote(kickstart_log)}; exit 0; fi\n'
                "exit 0\n"
            ),
            "systemctl": (
                "#!/usr/bin/env bash\n"
                f'printf \'%s\\n\' "$*" >> {shlex.quote(systemctl_log)}\n'
                'if [ "$1" = "show" ]; then\n'
                f'  if [ {shlex.quote(launchd_state)} = "not_loaded" ] && ! grep -q "restart talos.service" {shlex.quote(systemctl_log)} 2>/dev/null; then\n'
                '    printf "LoadState=not-found\\nActiveState=inactive\\nMainPID=0\\n"\n'
                '  else\n    printf "LoadState=loaded\\nActiveState=active\\nMainPID=4242\\n"\n  fi\n  exit 0\nfi\n'
                "exit 0\n"
            ),
            # Stub sudo strips SSH_CONNECTION (matching real sudoers env_reset).
            "sudo": (
                "#!/usr/bin/env bash\nunset SSH_CONNECTION\n"
                f'printf "%s\\n" "$*" >> {shlex.quote(sudo_log)}\n'
                'read_pw=0\nwhile [ $# -gt 0 ]; do case "$1" in\n'
                '  -n|-H) shift ;; -S) read_pw=1; shift ;; -u|-p) shift 2 ;; *) break ;;\n'
                'esac; done\n'
                'if [ "$read_pw" = 1 ]; then IFS= read -r _sudo_pw || true; fi\n'
                'exec "$@"\n'
            ),
            "networksetup": f"""#!{real_python}
import sys
st_file = {net_state_file!r}
args = sys.argv[1:]
if args[:1] == ["-listallhardwareports"]:
    print("Hardware Port: Ethernet\\nDevice: en0\\n\\nHardware Port: Wi-Fi\\nDevice: en1")
elif args[:1] == ["-listallnetworkservices"]:
    print("An asterisk (*) denotes that a network service is disabled.\\nEthernet\\nWi-Fi")
elif args[:1] == ["-getairportpower"]:
    print(f"Wi-Fi Power ({{args[1]}}): Off")
elif args[:1] == ["-getinfo"]:
    mode, ip, mask, router = open(st_file).read().splitlines()[:4]
    hdr = "Manual Configuration" if mode == "manual" else "DHCP Configuration"
    print(f"{{hdr}}\\nIP address: {{ip}}\\nSubnet mask: {{mask}}\\nRouter: {{router}}")
elif args[:1] == ["-setmanual"]:
    with open(st_file, "w") as f:
        f.write(f"manual\\n{{args[2]}}\\n{{args[3]}}\\n{{args[4]}}\\n")
""",
            "scutil": f"""#!{real_python}
import sys
hf = {host_state_file!r}
args = sys.argv[1:]
if args[:1] == ["--get"]: print(open(hf).read().strip())
elif args[:1] == ["--set"]: open(hf, "w").write(args[2] + "\\n")
""",
        }
        for name, body in remote_stubs.items():
            remote_bin.add(name, body)

        local_bin.add("ssh", f"""#!{real_python}
import os, subprocess, sys
args = sys.argv[1:]
if "-O" in args: sys.exit(0)
i = 0
while i < len(args):
    if args[i] == "--": i += 1; break
    i += 2 if args[i] == "-o" else 1
host = args[i]
if {strict_ip_routing!r}:
    bare = host.split("@", 1)[-1]
    live_ip = open({net_state_file!r}).read().splitlines()[1].strip()
    if bare != live_ip:
        sys.stderr.write(f"ssh: connect to host {{bare}} failed (live ip is {{live_ip}})\\n")
        sys.exit(255)
with open({ssh_targets_log!r}, "a", encoding="utf-8") as f:
    f.write(host + "\\n")
env = os.environ.copy()
env["HOME"] = {remote_home!r}
env["PATH"] = {str(remote_bin.path)!r} + ":" + env.get("PATH", "")
if {ssh_connection!r}: env["SSH_CONNECTION"] = {ssh_connection!r}
else: env.pop("SSH_CONNECTION", None)
sys.exit(subprocess.run(["/bin/sh", "-c", " ".join(args[i + 1:])], cwd={remote_home!r}, env=env).returncode)
""")
        local_bin.add("scp", f"""#!{real_python}
import os, shutil, sys
args = sys.argv[1:]
i = 0
while i < len(args):
    if args[i] == "--": i += 1; break
    i += 2 if args[i] == "-o" else 1
def map_p(p):
    if ":" in p and not os.path.exists(p):
        h, r = p.split(":", 1)
        if {strict_ip_routing!r}:
            bare = h.split("@", 1)[-1]
            live_ip = open({net_state_file!r}).read().splitlines()[1].strip()
            if bare != live_ip:
                sys.stderr.write(f"scp: host {{bare}} unreachable (live ip is {{live_ip}})\\n")
                sys.exit(1)
        return r if r.startswith("/") else os.path.join({remote_home!r}, r)
    return p
s, d = map_p(args[i]), map_p(args[i + 1])
os.makedirs(os.path.dirname(d), exist_ok=True)
shutil.copy2(s, d)
""")
        local_bin.add("rsync", f"""#!{real_python}
import os, subprocess, sys
args, out, i = sys.argv[1:], [], 0
while i < len(args):
    if args[i] == "-e": i += 2; continue
    a = args[i]
    if ":" in a and not a.startswith("-") and not os.path.exists(a):
        _, r = a.split(":", 1)
        out.append(r if r.startswith("/") else os.path.join({remote_home!r}, r))
    else:
        out.append(a)
    i += 1
sys.exit(subprocess.run([{real_rsync!r}] + out).returncode)
""")

        env = local_bin.env(
            HOME=local_home,
            TALOS_REMOTE_PYTHON3=real_python,
            TALOS_NET_TX_DIR=net_tx_dir,
            NO_COLOR="1",
        )
        return {
            "env": env, "local_home": local_home, "remote_home": remote_home,
            "remote_prefix": remote_prefix, "net_tx_dir": net_tx_dir,
            "kickstart_log": kickstart_log, "systemctl_log": systemctl_log,
            "sudo_log": sudo_log, "ssh_targets_log": ssh_targets_log,
            "bazel_log": bazel_log,
        }

    def run_cli(self, harness, repo, *args, extra_env=None, cwd=None):
        env = dict(harness["env"], **(extra_env or {}))
        return run_cli(
            [shutil.which("python3"), self.robot_py, "--repo", repo, *args],
            cwd=cwd, env=env, timeout=CLI_TIMEOUT_S)

    # REQ-OPS-56
    def test_deploy_toml_parsing_no_silent_defaults_and_comment_preservation(self):
        # team alone does NOT invent a .11 companion IP or .1 router.
        team_only, _ = self._make_repo(
            deploy_toml=self._deploy_toml(
                address=None, bundle="//main_processor:robot_bundle_studio",
                no_studio="//main_processor:robot_bundle"),
            layout="solo",
        )
        cfg_t = robot_config.resolve_config(team_only)
        self.assertEqual(cfg_t["team"], 1234)
        self.assertEqual(cfg_t["address"], "")
        self.assertEqual(cfg_t["static_ip"], "")
        self.assertEqual(cfg_t["router"], "")
        self.assertEqual(cfg_t["bundle"], "//main_processor:robot_bundle_studio")
        self.assertEqual(
            robot_config.resolve_config(team_only, no_studio=True)["bundle"],
            "//main_processor:robot_bundle")

        # `provision --dry-run <host>` without `--network` NEVER schedules Stage 4.
        h = self._make_harness()
        p_shop = self.run_cli(h, team_only, "provision", "robot@192.168.1.50", "--dry-run")
        self.assertEqual(p_shop.returncode, 0, p_shop.stdout + p_shop.stderr)
        self.assertNotIn("Stage 4", p_shop.stdout)

        # Explicit IPv4 + inline comments parsed deterministically.
        repo, _ = self._make_repo(
            deploy_toml='# Header comment\n[robot]\nteam = 1234 # team comment\n'
                        '[main_processor]\naddress = "10.12.34.11" # explicit static IP\n'
                        'router = "10.12.34.1"\nssh_user = "robot"\n',
            layout="solo",
        )
        cfg = robot_config.resolve_config(repo)
        self.assertEqual((cfg["address"], cfg["static_ip"], cfg["router"]),
                         ("10.12.34.11", "10.12.34.11", "10.12.34.1"))

        # _insert_toml_key inserts one key while preserving comments and formatting.
        commented = '# Top comment\n\n[main_processor]\n# address = "10.TE.AM.11"\nprefix = "/opt/talos"\n'
        updated = robot_config._insert_toml_key(commented, "main_processor", "address", "10.12.34.11")
        for needle in ("# Top comment", '# address = "10.TE.AM.11"', 'address = "10.12.34.11"'):
            self.assertIn(needle, updated)
        parsed = robot_config.parse_deploy_toml(updated)
        self.assertEqual(parsed["main_processor"]["address"], "10.12.34.11")
        self.assertEqual(parsed["main_processor"]["prefix"], "/opt/talos")

        # Unknown section, unknown key, or duplicate key fails closed.
        for bad_toml in (
            "[robot]\nteam = 1234\nbogus = 1\n",
            "[robot]\nteam = 1234\nteam = 5678\n",
            "bare_key = 1\n",
        ):
            bad_repo, _ = self._make_repo(deploy_toml=bad_toml, layout="solo")
            with self.assertRaises(ValueError):
                robot_config.resolve_config(bad_repo)

        # Missing required fact in non-TTY fails naming the deploy.toml key.
        empty_repo, _ = self._make_repo(deploy_toml="", layout="solo")
        p = self.run_cli(h, empty_repo, "deploy", "--dry-run")
        self.assertNotEqual(p.returncode, 0)
        self.assertIn("main_processor.address", p.stderr)

        # Non-Bazel directory returns exit 1 immediately.
        non_ws = tempfile.mkdtemp(dir=self.tmp, prefix="not_ws_")
        write_tree(non_ws, {
            "deploy.toml": '[main_processor]\naddress = "10.12.34.11"\n[bundles]\ndefault = "//a:b"\n',
        })
        p_nws = self.run_cli(h, non_ws, "deploy", "--dry-run")
        self.assertEqual(p_nws.returncode, 1, p_nws.stdout + p_nws.stderr)
        self.assertIn("not a Bazel workspace", p_nws.stderr)

        # Shared validators agree across robot_cli and remote_agent_lib.
        for bad_pref in ("/", "/opt/talos/", "/opt/talos/.", "/opt//talos", "/opt/../etc", "rel/path"):
            for mod in (robot_config, ra_common):
                with self.assertRaises(ValueError, msg=bad_pref):
                    mod.validate_prefix(bad_pref)
        for good in ("//main_processor:robot_bundle", "//main_processor", "@//main_processor:c++_node", "@repo//a/b:c"):
            self.assertEqual(robot_config.validate_target(good), good)
            self.assertEqual(ra_common.validate_target(good), good)
        for bad in ("//", "//main_processor/", "//main_processor:", "//bad;rm", "not_a_target"):
            for mod in (robot_config, ra_common):
                with self.assertRaises(ValueError, msg=bad):
                    mod.validate_target(bad)
        for non_str in (None, 123, ["10.0.0.2"]):
            for mod in (robot_config, ra_common):
                with self.assertRaises(ValueError, msg=repr(non_str)):
                    mod.validate_ipv4_host(non_str)  # type: ignore[arg-type]

    # REQ-OPS-56
    def test_deploy_rio_requires_explicit_ipv4_companion_and_team(self):
        repo_mdns, _ = self._make_repo(
            deploy_toml=self._deploy_toml(address="robot-mini.local", ssh_user=None, bundle=None),
            layout="solo",
        )
        h = self._make_harness()
        ref = self.run_cli(h, repo_mdns, "deploy", "--rio", "--dry-run")
        self.assertNotEqual(ref.returncode, 0, ref.stdout + ref.stderr)
        self.assertIn("explicit IPv4", ref.stderr)

        srv_dis = self._start_studio({
            "/telemetry.json": (200, {"age_ms": 10, "channels": {"hw/state/driver_station/enabled": {"value": 0}}}),
        })
        repo, _ = self._make_repo(
            deploy_toml=self._deploy_toml(
                h["remote_prefix"], address="10.12.34.15",
                studio_port=srv_dis.port, bundle=None),
            layout="solo",
        )
        p = self.run_cli(h, repo, "deploy", "--rio")
        self.assertEqual(p.returncode, 0, p.stdout + p.stderr)
        with open(h["bazel_log"], encoding="utf-8") as f:
            logged = f.read()
        for needle in ("-Pcompanion=10.12.34.15", "-PteamNumber=1234",
                       "@talos//controller_processor/rio:gradlew"):
            self.assertIn(needle, logged)

    # REQ-OPS-56
    def test_stage0_detects_missing_clt_before_invoking_remote_python(self):
        h = self._make_harness(clt_ok=False)
        repo, _ = self._make_repo(
            deploy_toml=self._deploy_toml(h["remote_prefix"]), layout="solo")
        p = self.run_cli(h, repo, "check")
        self.assertNotEqual(p.returncode, 0, p.stdout + p.stderr)
        self.assertIn("Command Line Tools missing", p.stdout + p.stderr)

    # REQ-OPS-56
    # REQ-OPS-50
    def test_deploy_remote_build_gates_installs_restarts_and_verifies(self):
        sha, rev = "b" * 64, "abcdef012345"
        # Include a space in remote $HOME to prove OpenSSH quoting holds end-to-end.
        h = self._make_harness(
            remote_os="Darwin", remote_arch="arm64", bundle_sha=sha,
            bundle_rev=rev, remote_home_name="remote home")

        def serve(path, _n, klog=h["kickstart_log"]):
            if path == "/telemetry.json":
                return (200, {"age_ms": 10, "channels": {"hw/state/driver_station/enabled": {"value": 0}}})
            if path == "/drive/summary.json":
                return (200, {"launch_refused": False})
            if path == "/manifest.json":
                if os.path.exists(klog):
                    return (200, {"session_id": "s_new", "start_wall_ns": 1900000000000000000,
                                  "config_sha256": sha, "git_revision": rev})
                return (200, {"session_id": "s_old", "start_wall_ns": 1700000000000000000,
                              "config_sha256": "0" * 64})
            return None

        srv = self._start_studio(on_request=serve)
        repo, _ = self._make_repo(
            deploy_toml=self._deploy_toml(
                h["remote_prefix"], studio_port=srv.port,
                extra_main="disk_cache_max_gb = 15\n"),
            layout="siblings",
        )
        p = self.run_cli(h, repo, "deploy", "--mode", "remote-build", "--no-warm-up")
        out = p.stdout + p.stderr
        self.assertEqual(p.returncode, 0, out)
        self.assertIn("service running bundle", out)
        self.assertIn(sha[:16], out)
        self.assertTrue(os.path.isfile(h["kickstart_log"]))
        with open(h["bazel_log"], encoding="utf-8") as f:
            self.assertIn("--experimental_disk_cache_gc_max_size=15G", f.read())

    # REQ-OPS-56
    def test_deploy_push_mode_auto_selection_and_gates_no_restart(self):
        sha, rev = "c" * 64, "112233445566"
        h = self._make_harness(
            remote_os=platform.system(), remote_arch=platform.machine(),
            bundle_sha=sha, bundle_rev=rev,
            launcher_bytes=make_host_launcher_bytes())
        restart_log = (h["kickstart_log"] if platform.system() == "Darwin"
                       else h["systemctl_log"])

        def serve(path, _n, rlog=restart_log):
            if path == "/telemetry.json":
                return (200, {"age_ms": 8, "channels": {"hw/state/driver_station/enabled": {"value": 0}}})
            if path == "/drive/summary.json":
                return (200, {"launch_refused": False})
            if path == "/manifest.json":
                if os.path.exists(rlog):
                    with open(rlog, encoding="utf-8") as f:
                        txt = f.read()
                    if "restart" in txt or "kickstart" in txt:
                        return (200, {"session_id": "s_push_new", "start_wall_ns": 1900000000000000000,
                                      "config_sha256": sha, "git_revision": rev})
                return (200, {"session_id": "s_push_old", "start_wall_ns": 1700000000000000000,
                              "config_sha256": "0" * 64})
            return None

        srv = self._start_studio(on_request=serve)
        repo, _ = self._make_repo(
            deploy_toml=self._deploy_toml(h["remote_prefix"], studio_port=srv.port),
            layout="solo")
        p = self.run_cli(h, repo, "deploy", "--no-warm-up")
        out = p.stdout + p.stderr
        self.assertEqual(p.returncode, 0, out)
        self.assertIn("Mode: push", out)
        self.assertIn("service running bundle", out)
        rb_dir = os.path.join(h["remote_home"], ".cache", "talos-remote-build")
        self.assertEqual(os.listdir(rb_dir) if os.path.isdir(rb_dir) else [], [])

        # Push --no-restart MUST STILL refuse while robot is enabled (never flip current).
        prev_target = os.readlink(os.path.join(h["remote_prefix"], "current"))
        srv_en = self._start_studio({
            "/telemetry.json": (200, {"age_ms": 5, "channels": {"hw/state/driver_station/enabled": {"value": 1}}}),
        })
        repo_en, _ = self._make_repo(
            deploy_toml=self._deploy_toml(h["remote_prefix"], studio_port=srv_en.port),
            layout="solo")
        blk = self.run_cli(h, repo_en, "deploy", "--mode", "push", "--no-restart", "--no-warm-up")
        self.assertNotEqual(blk.returncode, 0, blk.stdout + blk.stderr)
        self.assertIn("REFUSED", blk.stdout + blk.stderr)
        self.assertEqual(os.readlink(os.path.join(h["remote_prefix"], "current")), prev_target)

        # --force overrides confirmed ENABLED refusal cleanly.
        forced = self.run_cli(h, repo_en, "deploy", "--mode", "push", "--no-restart", "--no-warm-up", "--force")
        self.assertEqual(forced.returncode, 0, forced.stdout + forced.stderr)
        self.assertIn("bypassing safety refusal", forced.stdout + forced.stderr)

        # Deploying bundles.no_studio target skips //studio:web_dist even without --no-studio.
        h_ns = self._make_harness(
            remote_os=platform.system(), remote_arch=platform.machine(),
            launchd_state="not_loaded", launcher_bytes=make_host_launcher_bytes())
        repo_ns, _ = self._make_repo(
            deploy_toml=self._deploy_toml(
                h_ns["remote_prefix"], studio_port=0,
                bundle="//main_processor:robot_bundle_studio",
                no_studio="//main_processor:robot_bundle"),
            layout="siblings")
        p_ns = self.run_cli(
            h_ns, repo_ns, "deploy", "--target", "//main_processor:robot_bundle",
            "--no-restart", "--no-warm-up")
        self.assertEqual(p_ns.returncode, 0, p_ns.stdout + p_ns.stderr)
        with open(h_ns["bazel_log"], encoding="utf-8") as f:
            self.assertNotIn("//studio:web_dist", f.read())

    # REQ-OPS-56
    def test_post_build_toctou_blocks_install_when_robot_enabled_mid_build(self):
        for mode in ("push", "remote-build"):
            with self.subTest(mode=mode):
                h = self._make_harness(
                    remote_os=platform.system(), remote_arch=platform.machine(),
                    launcher_bytes=make_host_launcher_bytes())
                existing_b = self._seed_bundle(
                    h["remote_prefix"], "20260101_000000_0", "0" * 64)
                cur_link = os.path.join(h["remote_prefix"], "current")
                os.symlink(existing_b, cur_link)

                # Disabled before bazel build starts; flips to enabled as soon as bazel runs.
                def serve(path, _n, blog=h["bazel_log"]):
                    if path == "/telemetry.json":
                        en = 1 if os.path.isfile(blog) else 0
                        return (200, {"age_ms": 5, "channels": {"hw/state/driver_station/enabled": {"value": en}}})
                    return None

                srv = self._start_studio(on_request=serve)
                repo, _ = self._make_repo(
                    deploy_toml=self._deploy_toml(h["remote_prefix"], studio_port=srv.port),
                    layout="solo")
                p = self.run_cli(h, repo, "deploy", "--mode", mode, "--no-restart", "--no-warm-up")
                out = p.stdout + p.stderr
                self.assertNotEqual(p.returncode, 0, out)
                self.assertIn("post-build safety gate", out)
                self.assertEqual(os.readlink(cur_link), existing_b)

    # REQ-OPS-56
    def test_deploy_enable_boot_linux_starts_service_and_verifies(self):
        sha, rev = "e" * 64, "feedface0001"
        h = self._make_harness(
            remote_os="Linux", remote_arch="x86_64", launchd_state="not_loaded",
            bundle_sha=sha, bundle_rev=rev, launcher_bytes=make_elf_x86_64())

        def serve(path, _n, slog=h["systemctl_log"]):
            if path == "/drive/summary.json":
                return (200, {"launch_refused": False})
            if path == "/manifest.json" and os.path.isfile(slog):
                with open(slog, encoding="utf-8") as f:
                    if "restart talos.service" in f.read():
                        return (200, {"session_id": "s_linux_boot", "start_wall_ns": 1900000000000000000,
                                      "config_sha256": sha, "git_revision": rev})
            return None

        srv = self._start_studio(on_request=serve)
        repo, _ = self._make_repo(
            deploy_toml=self._deploy_toml(h["remote_prefix"], studio_port=srv.port),
            layout="solo")
        p = self.run_cli(h, repo, "deploy", "--mode", "remote-build", "--enable-boot", "--no-warm-up")
        out = p.stdout + p.stderr
        self.assertEqual(p.returncode, 0, out)
        self.assertIn("service running bundle", out)
        with open(h["systemctl_log"], encoding="utf-8") as f:
            slog = f.read()
        self.assertIn("enable talos.service", slog)
        self.assertIn("restart talos.service", slog)

    # REQ-OPS-56
    def test_provision_wifi_guard_under_sudo_build_host_network_reconnect_and_qualify(self):
        # 1. Wi-Fi SSH self-lockout refuses --radios-off even though stub sudo strips SSH_CONNECTION.
        h_wifi = self._make_harness(
            ssh_connection="192.168.1.5 55555 192.168.1.99 22", wifi_ip="192.168.1.99")
        repo_w, _ = self._make_repo(
            deploy_toml=self._deploy_toml(h_wifi["remote_prefix"], bundle=None), layout="solo")
        pw = self.run_cli(h_wifi, repo_w, "provision", "--radios-off")
        self.assertNotEqual(pw.returncode, 0, pw.stdout + pw.stderr)
        self.assertIn("SSH session arrived over Wi-Fi", pw.stdout + pw.stderr)

        # 2. Local subnet check refuses --network up front when workstation is on another subnet.
        with mock.patch.object(robot_config, "_local_ipv4_addresses", return_value=["192.168.1.42"]), \
             mock.patch.dict(os.environ, {}, clear=False):
            os.environ.pop("TALOS_SKIP_SUBNET_CHECK", None)
            with self.assertRaises(ValueError) as cm:
                robot_config._check_local_subnet_reachable("10.12.34.11", "255.255.255.0")
            self.assertIn("10.12.34.0/24", str(cm.exception))

        # 3. Provision with --build-host, explicit --network (strict_ip_routing), and --write-ssh-config.
        h = self._make_harness(eth_mode="dhcp", eth_ip="192.168.1.50", strict_ip_routing=True)
        write_tree(h["local_home"], {".ssh/id_ed25519.pub": "ssh-ed25519 AAAATEST pit@laptop\n"})
        repo, _ = self._make_repo(
            deploy_toml=self._deploy_toml(
                h["remote_prefix"], ssh_user=None,
                bundle="//main_processor:robot_bundle_studio",
                extra_main='router = "10.12.34.1"\nhostname = "robot-mini"\n'),
            layout="siblings")
        p = self.run_cli(
            h, repo, "provision", "robot@192.168.1.50", "--build-host", "--network", "--write-ssh-config",
            extra_env={"TALOS_TEST_APPLY_DELAY_S": "1", "TALOS_SKIP_SUBNET_CHECK": "1"})
        out = p.stdout + p.stderr
        self.assertEqual(p.returncode, 0, out)
        self.assertIn("verified offline `--nofetch` bundle build succeeded", out)
        self.assertIn("confirmed static network on robot@10.12.34.11", out)
        with open(h["sudo_log"], encoding="utf-8") as f:
            sudo_calls = f.read()
        for forbidden in ("confirm-network", "setup-build-host", ".cache/talos",
                          "agent-", "--request", "--result"):
            self.assertNotIn(forbidden, sudo_calls)
        talos_cache = os.path.join(h["remote_home"], ".cache", "talos")
        if os.path.isdir(talos_cache):
            cache_entries = [
                os.path.relpath(os.path.join(root_d, fn), talos_cache)
                for root_d, _dirs, files in os.walk(talos_cache)
                for fn in files
            ]
            self.assertFalse(any(
                e.startswith(("agent-", "req-", "res-")) or e.endswith("deploy.sh")
                for e in cache_entries), cache_entries)
        with open(h["bazel_log"], encoding="utf-8") as f:
            blog = f.read()
        self.assertIn("//studio:web_dist", blog)
        self.assertIn("--nofetch", blog)
        with open(h["ssh_targets_log"], encoding="utf-8") as f:
            targets = f.read().splitlines()
        self.assertIn("robot@192.168.1.50", targets)
        self.assertIn("robot@10.12.34.11", targets)
        ssh_conf = os.path.join(h["local_home"], ".ssh", "config.d", "talos-robot-mini.conf")
        self.assertTrue(os.path.isfile(ssh_conf))
        with open(ssh_conf, encoding="utf-8") as f:
            conf_txt = f.read()
        self.assertIn("HostName 10.12.34.11", conf_txt)
        self.assertIn("User robot", conf_txt)
        self.assertNotIn("HostName robot@", conf_txt)

        # 4. check --qualify syncs sibling talos checkout and runs mac_qualify.sh inside it.
        q = self.run_cli(h, repo, "check", "--qualify")
        self.assertEqual(q.returncode, 0, q.stdout + q.stderr)
        self.assertIn("qualify ok root=", q.stdout + q.stderr)

    # REQ-OPS-56
    def test_enabled_robot_blocks_remote_build_and_unknown_enabled_requires_confirm(self):
        h = self._make_harness()
        srv_en = self._start_studio({
            "/telemetry.json": (200, {"age_ms": 5, "channels": {"hw/state/driver_station/enabled": {"value": 1}}}),
        })
        repo, _ = self._make_repo(
            deploy_toml=self._deploy_toml(h["remote_prefix"], studio_port=srv_en.port),
            layout="solo")
        blocked = self.run_cli(h, repo, "deploy", "--mode", "remote-build", "--no-restart")
        self.assertNotEqual(blocked.returncode, 0, blocked.stdout + blocked.stderr)
        self.assertIn("REFUSED", blocked.stdout + blocked.stderr)
        self.assertFalse(os.path.exists(h["bazel_log"]))

        self.assertEqual(self.run_cli(h, repo, "deploy", "--enable-boot", "--no-restart").returncode, 2)

        repo_unk, _ = self._make_repo(
            deploy_toml=self._deploy_toml(h["remote_prefix"], studio_port=0), layout="solo")
        unk = self.run_cli(h, repo_unk, "deploy", "--mode", "remote-build", "--no-warm-up")
        self.assertNotEqual(unk.returncode, 0, unk.stdout + unk.stderr)
        self.assertIn("enabled state unknown", unk.stdout + unk.stderr)
        self.assertIn("--allow-unknown-enabled", unk.stdout + unk.stderr)

        unk_ok = self.run_cli(
            h, repo_unk, "deploy", "--mode", "remote-build", "--no-restart",
            "--no-warm-up", "--allow-unknown-enabled")
        self.assertEqual(unk_ok.returncode, 0, unk_ok.stdout + unk_ok.stderr)

    # REQ-OPS-56
    def test_status_reports_protocol_mismatch_and_rollback_preserves_links_on_refusal(self):
        h = self._make_harness()
        old_sha, new_sha = "1" * 64, "2" * 64
        old_b = self._seed_bundle(h["remote_prefix"], "20260101_000000_1", old_sha)
        new_b = self._seed_bundle(h["remote_prefix"], "20260102_000000_2", new_sha)
        cur_link = os.path.join(h["remote_prefix"], "current")
        prev_link = os.path.join(h["remote_prefix"], "previous")
        os.symlink(new_b, cur_link)
        os.symlink(old_b, prev_link)

        srv_mm = self._start_studio({
            "/manifest.json": (200, {"session_id": "s1", "start_wall_ns": 1700000000000000000, "config_sha256": new_sha}),
            "/telemetry.json": (200, {
                "age_ms": 12,
                "channels": {
                    "hw/state/driver_station/enabled": {"value": 1},
                    "hw/status/protocol_version_id": {"value": 12},
                    "hw/status/alert_error_protocol_mismatch": {"value": 1},
                    "hw/status/mismatched_protocol_version_id": {"value": 11},
                },
            }),
        })
        repo, _ = self._make_repo(
            deploy_toml=self._deploy_toml(h["remote_prefix"], studio_port=srv_mm.port, bundle=None),
            layout="solo")
        st = self.run_cli(h, repo, "status")
        out = st.stdout + st.stderr
        self.assertEqual(st.returncode, 0, out)
        self.assertIn("PROTOCOL MISMATCH", out)
        self.assertIn("./robot deploy --rio", out)

        for extra in ((), ("--no-restart",)):
            rb = self.run_cli(h, repo, "rollback", "--no-warm-up", *extra)
            self.assertNotEqual(rb.returncode, 0, rb.stdout + rb.stderr)
            self.assertEqual(os.readlink(cur_link), new_b)
            self.assertEqual(os.readlink(prev_link), old_b)

        # Rollback when boot service is not_loaded succeeds cleanly.
        h_nl = self._make_harness(launchd_state="not_loaded")
        old_b2 = self._seed_bundle(h_nl["remote_prefix"], "20260101_000000_1", old_sha, studio=False)
        new_b2 = self._seed_bundle(h_nl["remote_prefix"], "20260102_000000_2", new_sha, studio=False)
        os.symlink(new_b2, os.path.join(h_nl["remote_prefix"], "current"))
        os.symlink(old_b2, os.path.join(h_nl["remote_prefix"], "previous"))
        repo_nl, _ = self._make_repo(
            deploy_toml=self._deploy_toml(h_nl["remote_prefix"], bundle=None), layout="solo")
        rb_nl = self.run_cli(h_nl, repo_nl, "rollback", "--no-warm-up")
        self.assertEqual(rb_nl.returncode, 0, rb_nl.stdout + rb_nl.stderr)
        self.assertIn("not loaded yet", rb_nl.stdout + rb_nl.stderr)
        self.assertEqual(os.readlink(os.path.join(h_nl["remote_prefix"], "current")), old_b2)

    # REQ-OPS-56
    def test_verify_launcher_binary_and_controlmaster_cleanup_and_logs_fetch_clean(self):
        elf_p = os.path.join(self.tmp, "elf_bin")
        with open(elf_p, "wb") as f:
            f.write(make_elf_x86_64())
        robot_workspace.verify_launcher_binary(elf_p, "Linux", "x86_64")
        with self.assertRaises(RuntimeError):
            robot_workspace.verify_launcher_binary(elf_p, "Darwin", "arm64")

        sess = robot_transport.SshSession("robot@10.12.34.11", dry_run=True)
        ctl_dir = sess._ctl_dir
        self.assertTrue(os.path.isdir(ctl_dir))
        sess.close()
        self.assertFalse(os.path.exists(ctl_dir))

        repo_dirty, _ = self._make_repo(deploy_toml="[robot]\nteam = 1234\n", layout="solo")
        write_tree(repo_dirty, {
            "deploy.toml": '[robot]\nteam = 1234\n[main_processor]\nssh_user = "robot"\n',
        })
        robot_workspace.check_git_clean(repo_dirty, allow_dirty=False, ignore_paths={"deploy.toml"})
        write_tree(repo_dirty, {"other.txt": "dirty\n"})
        with self.assertRaises(RuntimeError):
            robot_workspace.check_git_clean(repo_dirty, allow_dirty=False, ignore_paths={"deploy.toml"})

        h = self._make_harness()
        write_tree(h["remote_prefix"], {
            "logs/sess_01/manifest.json": json.dumps({
                "session_id": "sess_01", "start_wall_ns": 1700000000000000000,
                "config_path": "c.toml", "config_sha256": "a" * 64, "nodes": [],
            }),
        })
        write_tree(h["remote_home"], {".cache/talos-remote-build/junk.dat": "x" * 1024})
        repo, _ = self._make_repo(
            deploy_toml=self._deploy_toml(h["remote_prefix"]), layout="solo")

        dr = self.run_cli(h, repo, "deploy", "--dry-run")
        self.assertEqual(dr.returncode, 0, dr.stdout + dr.stderr)
        self.assertIn("auto (push if remote matches", dr.stdout)

        lg = self.run_cli(h, repo, "logs")
        self.assertEqual(lg.returncode, 0, lg.stdout + lg.stderr)
        self.assertIn("sess_01", lg.stdout)

        bwd = os.path.join(self.tmp, "caller_cwd")
        other_cwd = os.path.join(self.tmp, "runfiles_cwd")
        os.makedirs(bwd)
        os.makedirs(other_cwd)
        ft = self.run_cli(h, repo, "fetch", "./fetched",
                          extra_env={"BUILD_WORKING_DIRECTORY": bwd}, cwd=other_cwd)
        self.assertEqual(ft.returncode, 0, ft.stdout + ft.stderr)
        self.assertTrue(os.path.isfile(os.path.join(bwd, "fetched", "sess_01", "manifest.json")))
        self.assertFalse(os.path.exists(os.path.join(other_cwd, "fetched")))

        cl = self.run_cli(h, repo, "clean", "--yes")
        self.assertEqual(cl.returncode, 0, cl.stdout + cl.stderr)
        self.assertFalse(os.path.exists(os.path.join(h["remote_home"], ".cache", "talos-remote-build")))
        self.assertTrue(os.path.isfile(os.path.join(h["remote_prefix"], "logs", "sess_01", "manifest.json")))

    # REQ-OPS-56
    def test_robot_is_strict_python_3_9_syntax(self):
        with open(self.robot_py, encoding="utf-8") as f:
            ast.parse(f.read(), filename=self.robot_py, feature_version=(3, 9))
        cli_dir = os.path.join(os.path.dirname(os.path.realpath(self.robot_py)), "robot_cli")
        cli_files = sorted(fn for fn in os.listdir(cli_dir) if fn.endswith(".py"))
        self.assertGreaterEqual(len(cli_files), 7, cli_files)
        for fn in cli_files:
            path = os.path.join(cli_dir, fn)
            with open(path, encoding="utf-8") as f:
                ast.parse(f.read(), filename=path, feature_version=(3, 9))

    # REQ-OPS-56
    def test_sudo_stdin_framing_interactive_sudo_s_and_password_redaction(self):
        with robot_transport.SshSession("robot@10.12.34.11", dry_run=True) as sess:
            with self.assertRaises(ValueError):
                sess.call_agent("apply", {}, use_sudo=True, tty_if_interactive=True)

        h = self._make_harness()
        secret_pw = "s3cr3t-pit-pass!"
        seen_cmds, seen_probes = [], []
        orig_run_const = robot_transport.SshSession.run_const
        orig_subproc_run = subprocess.run

        def fake_run_const(self_sess, argv, **kwargs):
            if argv[:2] == ["sudo", "-n"]:
                seen_probes.append(argv)
                return subprocess.CompletedProcess(argv, 1, b"", b"sudo: a password is required\n")
            return orig_run_const(self_sess, argv, **kwargs)

        def spy_subproc_run(cmd, *args, **kwargs):
            seen_cmds.append(cmd)
            return orig_subproc_run(cmd, *args, **kwargs)

        with mock.patch.dict(os.environ, h["env"], clear=True), \
             mock.patch.object(sys.stdin, "isatty", return_value=True), \
             mock.patch.object(getpass, "getpass", return_value=secret_pw), \
             mock.patch.object(robot_transport.SshSession, "run_const", fake_run_const), \
             mock.patch.object(subprocess, "run", side_effect=spy_subproc_run):
            with robot_transport.SshSession("robot@10.12.34.11") as sess:
                res = sess.call_agent("probe", {
                    "prefix": h["remote_prefix"], "user": "robot", "studio_port": 0,
                }, use_sudo=True, timeout=SSH_TIMEOUT_S)
        self.assertIsInstance(res, dict)
        self.assertIn("items", res, res)
        self.assertTrue(any(p[2:] == [h["env"]["TALOS_REMOTE_PYTHON3"], "-I", "-c", "pass"] for p in seen_probes), seen_probes)
        self.assertTrue(any("sudo -S -p ''" in " ".join(c) and " -I -c " in " ".join(c) for c in seen_cmds), seen_cmds)
        self.assertFalse(any(secret_pw in " ".join(c) for c in seen_cmds), "sudo password must never appear in argv")

        with mock.patch.dict(os.environ, h["env"], clear=True), \
             mock.patch.object(sys.stdin, "isatty", return_value=True), \
             mock.patch.object(getpass, "getpass", side_effect=EOFError), \
             mock.patch.object(robot_transport.SshSession, "run_const", fake_run_const):
            with robot_transport.SshSession("robot@10.12.34.11") as sess:
                with self.assertRaises(RuntimeError) as cm:
                    sess.call_agent("probe", {"prefix": h["remote_prefix"]}, use_sudo=True, timeout=SSH_TIMEOUT_S)
                self.assertIn("cancelled (EOF)", str(cm.exception))

        fail_proc = subprocess.CompletedProcess(["ssh"], 1, b"", f"bad auth: {secret_pw}\n".encode("utf-8"))
        with mock.patch.dict(os.environ, h["env"], clear=True), \
             mock.patch.object(sys.stdin, "isatty", return_value=True), \
             mock.patch.object(getpass, "getpass", return_value=secret_pw), \
             mock.patch.object(robot_transport.SshSession, "run_const", fake_run_const), \
             mock.patch.object(subprocess, "run", return_value=fail_proc):
            with robot_transport.SshSession("robot@10.12.34.11") as sess:
                err_res = sess.call_agent("probe", {"prefix": h["remote_prefix"]}, use_sudo=True, timeout=SSH_TIMEOUT_S)
        self.assertFalse(err_res["ok"])
        self.assertNotIn(secret_pw, err_res["error"])
        self.assertIn("<redacted>", err_res["error"])

        write_tree(h["remote_home"], {
            ".cache/talos-remote-build/talos/tools/mac_qualify.sh": "#!/bin/sh\necho interactive_qualify_ok\n",
        }, executable=[".cache/talos-remote-build/talos/tools/mac_qualify.sh"])
        tty_cmds = []
        with mock.patch.dict(os.environ, h["env"], clear=True), \
             mock.patch.object(sys.stdin, "isatty", return_value=True), \
             mock.patch.object(subprocess, "run", side_effect=lambda cmd, *a, **kw: (tty_cmds.append(cmd), orig_subproc_run(cmd, *a, **kw))[1]):
            with robot_transport.SshSession("robot@10.12.34.11") as sess:
                q_tty = sess.call_agent(
                    "qualify", {"talos_rel": ".cache/talos-remote-build/talos"},
                    use_sudo=False, tty_if_interactive=True, timeout=SSH_TIMEOUT_S)
                self.assertTrue(q_tty["ok"], q_tty)
                with self.assertRaises(ValueError):
                    sess.call_agent(
                        "qualify", {"talos_rel": "-bad/talos"},
                        use_sudo=False, tty_if_interactive=True, timeout=SSH_TIMEOUT_S)
                s_tty = sess.call_agent(
                    "setup-build-host", {}, use_sudo=False, need_setup_sh=True,
                    tty_if_interactive=True, timeout=SSH_TIMEOUT_S)
                self.assertTrue(s_tty["ok"], s_tty)
        self.assertTrue(any("-tt" in c and "bash -- " in " ".join(c) for c in tty_cmds), tty_cmds)
        self.assertFalse(os.path.exists(os.path.join(h["remote_home"], ".cache", "talos", "tools", "deploy.sh")))

    # REQ-OPS-56
    def test_remote_python_isolated_mode_blocks_rogue_cwd_and_pythonpath_hijack(self):
        h = self._make_harness()
        evil_pypath = os.path.join(self.tmp, "evil_pypath")
        marker = os.path.join(self.tmp, "remote_hijacked.marker")
        rogue_code = (
            f"with open({marker!r}, 'w', encoding='utf-8') as _f:\n"
            "    _f.write('pwned\\n')\n"
            "raise SystemExit(99)\n"
        )
        write_tree(h["remote_home"], {"json.py": rogue_code, "subprocess.py": rogue_code})
        write_tree(evil_pypath, {"json.py": rogue_code})

        ctrl_env = dict(h["env"], PYTHONPATH=evil_pypath)
        ctrl = run_cli([h["env"]["TALOS_REMOTE_PYTHON3"], "-c", "import json"],
                       cwd=h["remote_home"], env=ctrl_env, timeout=15)
        self.assertEqual(ctrl.returncode, 99)
        self.assertTrue(os.path.exists(marker))
        os.unlink(marker)

        with mock.patch.dict(os.environ, ctrl_env, clear=True):
            with robot_transport.SshSession("robot@10.12.34.11") as sess:
                res = sess.call_agent("probe", {
                    "prefix": h["remote_prefix"], "user": "robot", "studio_port": 0,
                }, use_sudo=True, timeout=SSH_TIMEOUT_S)
        self.assertIsInstance(res, dict)
        self.assertIn("items", res, res)
        self.assertFalse(os.path.exists(marker), "rogue json.py/subprocess.py hijacked sudo python3")
        with open(h["sudo_log"], encoding="utf-8") as f:
            self.assertIn(" -I -c ", f.read())

        repo, _ = self._make_repo(
            deploy_toml=self._deploy_toml(h["remote_prefix"], studio_port=0, bundle=None),
            layout="solo")
        st = self.run_cli(h, repo, "status")
        self.assertEqual(st.returncode, 0, st.stdout + st.stderr)
        self.assertFalse(os.path.exists(marker), "rogue json.py/subprocess.py hijacked CLI remote python3")

    # REQ-OPS-56: _ensure_studio_web_built always invokes bazel build //studio:web_dist
    # even when index.html already exists (so a talos pin bump never ships stale pages).
    def test_ensure_studio_web_built_rebuilds_even_when_index_html_exists(self):
        repo, root = self._make_repo(layout="siblings")
        talos_dir = os.path.realpath(os.path.join(root, "talos"))
        stale_index = os.path.join(talos_dir, "bazel-bin", "studio", "dist", "index.html")
        write_tree(os.path.dirname(stale_index), {"index.html": "<html>stale</html>\n"})
        self.assertTrue(os.path.isfile(stale_index))

        siblings = robot_workspace.discover_sibling_deps(os.path.realpath(repo))
        calls = []

        def fake_run(cmd, cwd=None, **_kwargs):
            calls.append((cmd, os.path.realpath(cwd) if cwd else None))
            return subprocess.CompletedProcess(cmd, 0)

        with mock.patch.object(robot_workspace.subprocess, "run", side_effect=fake_run):
            robot_workspace._ensure_studio_web_built(os.path.realpath(repo), siblings, no_studio=False)
            robot_workspace._ensure_studio_web_built(os.path.realpath(repo), siblings, no_studio=True)

        self.assertEqual(calls, [(["bazel", "build", "//studio:web_dist"], talos_dir)])

    # REQ-OPS-56: _ensure_studio_web_built short-circuits when STUDIO_STAMP.txt
    # matches webroot_stamp.py over current Studio sources, and fails closed to
    # building on any source edit, missing page, or corrupt stamp.
    def test_ensure_studio_web_built_short_circuits_on_matching_stamp_only(self):
        repo, root = self._make_repo(layout="siblings")
        talos_dir = os.path.realpath(os.path.join(root, "talos"))
        dist_dir = os.path.join(talos_dir, "bazel-bin", "studio", "dist")

        # Copy real webroot_stamp.py and seed minimal Studio inputs under talos_dir.
        rf = runfiles.Create()
        stamp_src = rf.Rlocation("_main/studio/bridge/webroot_stamp.py") if rf else None
        if not stamp_src or not os.path.isfile(stamp_src):
            stamp_src = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                                     "studio", "bridge", "webroot_stamp.py")
        with open(stamp_src, encoding="utf-8") as fh:
            stamp_py_text = fh.read()
        write_tree(talos_dir, {
            "studio/bridge/webroot_stamp.py": stamp_py_text,
            "studio/agent/rpc.ts": "export const v = 1;\n",
            "studio/drive.html": "<html>drive</html>\n",
            "studio/index.html": "<html>studio</html>\n",
            "studio/package.json": "{}\n",
            "studio/pnpm-lock.yaml": "lockfileVersion: '9.0'\n",
            "studio/tsconfig.json": "{}\n",
            "studio/vite.config.mjs": "export default {};\n",
            "studio/src/app.ts": "export const app = 1;\n",
            "talOS/telemetry/telemetry.fbs": "table Frame {}\n",
        })
        stamp_proc = subprocess.run(
            [sys.executable, os.path.join(talos_dir, "studio", "bridge", "webroot_stamp.py"),
             "--root", talos_dir, "--hash-only"],
            capture_output=True, text=True, check=True,
        )
        good_stamp = stamp_proc.stdout.strip()
        write_tree(dist_dir, {
            "index.html": "<html>built</html>\n",
            "drive.html": "<html>built-drive</html>\n",
            "STUDIO_STAMP.txt": good_stamp + "\n",
        })

        siblings = robot_workspace.discover_sibling_deps(os.path.realpath(repo))
        calls = []

        def fake_run(cmd, cwd=None, **_kwargs):
            calls.append((cmd, os.path.realpath(cwd) if cwd else None))
            return subprocess.CompletedProcess(cmd, 0)

        # 1. Matching stamp + both pages present -> skips bazel build.
        with mock.patch.object(robot_workspace.subprocess, "run", side_effect=fake_run):
            robot_workspace._ensure_studio_web_built(os.path.realpath(repo), siblings, no_studio=False)
        self.assertEqual(calls, [])

        # 2. Corrupt stamp -> fails closed and rebuilds.
        write_tree(dist_dir, {"STUDIO_STAMP.txt": "not-a-valid-sha256\n"})
        with mock.patch.object(robot_workspace.subprocess, "run", side_effect=fake_run):
            robot_workspace._ensure_studio_web_built(os.path.realpath(repo), siblings, no_studio=False)
        self.assertEqual(len(calls), 1)

        # 3. Restore valid stamp, then modify a Studio source file -> stamp mismatch -> rebuilds.
        write_tree(dist_dir, {"STUDIO_STAMP.txt": good_stamp + "\n"})
        write_tree(talos_dir, {"studio/src/app.ts": "export const app = 2;\n"})
        calls.clear()
        with mock.patch.object(robot_workspace.subprocess, "run", side_effect=fake_run):
            robot_workspace._ensure_studio_web_built(os.path.realpath(repo), siblings, no_studio=False)
        self.assertEqual(calls, [(["bazel", "build", "//studio:web_dist"], talos_dir)])

    # REQ-OPS-56: ./robot sim and ./robot review dispatch cleanly via mocked subprocess.run.
    def test_sim_and_review_verbs(self):
        repo, root = self._make_repo(layout="siblings")
        repo_abs = os.path.realpath(repo)
        talos_dir = os.path.realpath(os.path.join(root, "talos"))

        # 1. Default `sim`: builds //studio:web_dist, runs //:sim -- --start-studio-bridge,
        #    forwards extra args, and prints Studio URL hints.
        calls = []

        def fake_run(cmd, cwd=None, **_kwargs):
            calls.append((list(cmd), os.path.realpath(cwd) if cwd else None))
            return subprocess.CompletedProcess(cmd, 0)

        buf = io.StringIO()
        with mock.patch.object(robot_workspace.subprocess, "run", side_effect=fake_run), \
             mock.patch.object(robot_ops.subprocess, "run", side_effect=fake_run), \
             mock.patch.object(sys, "stdout", buf):
            rc = robot_main.main(["--repo", repo, "sim", "--duration-s", "10"])
        self.assertEqual(rc, 0)
        self.assertEqual(calls, [
            (["bazel", "build", "//studio:web_dist"], talos_dir),
            (["bazel", "run", "//:sim", "--", "--start-studio-bridge", "--duration-s", "10"], repo_abs),
        ])
        self.assertIn("http://localhost:5800", buf.getvalue())
        self.assertIn("/drive", buf.getvalue())

        # 2. `sim --no-studio`: skips //studio:web_dist but still starts studio bridge.
        calls.clear()
        with mock.patch.object(robot_workspace.subprocess, "run", side_effect=fake_run), \
             mock.patch.object(robot_ops.subprocess, "run", side_effect=fake_run), \
             mock.patch.object(sys, "stdout", io.StringIO()):
            rc = robot_main.main(["--repo", repo, "sim", "--no-studio", "--", "--physics"])
        self.assertEqual(rc, 0)
        self.assertEqual(calls, [
            (["bazel", "run", "//:sim", "--", "--start-studio-bridge", "--physics"], repo_abs),
        ])

        # 3. `sim --headless`: skips //studio:web_dist and omits --start-studio-bridge.
        calls.clear()
        buf_hd = io.StringIO()
        with mock.patch.object(robot_workspace.subprocess, "run", side_effect=fake_run), \
             mock.patch.object(robot_ops.subprocess, "run", side_effect=fake_run), \
             mock.patch.object(sys, "stdout", buf_hd):
            rc = robot_main.main(["--repo", repo, "sim", "--headless", "--duration-s", "5"])
        self.assertEqual(rc, 0)
        self.assertEqual(calls, [
            (["bazel", "run", "//:sim", "--", "--duration-s", "5"], repo_abs),
        ])
        self.assertNotIn("http://localhost:5800", buf_hd.getvalue())

        # 4. `review`: defaults to ./logs when present, else /tmp/talos_logs; supports explicit dir & --port.
        cwd_with_logs = os.path.join(self.tmp, "rev_with_logs")
        cwd_no_logs = os.path.join(self.tmp, "rev_no_logs")
        os.makedirs(os.path.join(cwd_with_logs, "logs"))
        os.makedirs(cwd_no_logs)

        calls.clear()
        with mock.patch.dict(os.environ, {"BUILD_WORKING_DIRECTORY": cwd_with_logs}, clear=False), \
             mock.patch.object(robot_ops.subprocess, "run", side_effect=fake_run), \
             mock.patch.object(sys, "stdout", io.StringIO()):
            rc = robot_main.main(["--repo", repo, "review"])
        self.assertEqual(rc, 0)
        self.assertEqual(calls, [(
            ["bazel", "run", "//studio/review:studio_review", "--",
             "--library", os.path.abspath(os.path.join(cwd_with_logs, "logs"))],
            talos_dir,
        )])

        calls.clear()
        with mock.patch.dict(os.environ, {"BUILD_WORKING_DIRECTORY": cwd_no_logs}, clear=False), \
             mock.patch.object(robot_ops.subprocess, "run", side_effect=fake_run), \
             mock.patch.object(sys, "stdout", io.StringIO()):
            rc = robot_main.main(["--repo", repo, "review", "--port", "5900"])
        self.assertEqual(rc, 0)
        self.assertEqual(calls, [(
            ["bazel", "run", "//studio/review:studio_review", "--",
             "--library", "/tmp/talos_logs", "--port", "5900"],
            talos_dir,
        )])

        calls.clear()
        explicit_dir = os.path.join(self.tmp, "custom_sessions")
        with mock.patch.dict(os.environ, {"BUILD_WORKING_DIRECTORY": cwd_no_logs}, clear=False), \
             mock.patch.object(robot_ops.subprocess, "run", side_effect=fake_run), \
             mock.patch.object(sys, "stdout", io.StringIO()):
            rc = robot_main.main(["--repo", repo, "review", explicit_dir])
        self.assertEqual(rc, 0)
        self.assertEqual(calls, [(
            ["bazel", "run", "//studio/review:studio_review", "--",
             "--library", os.path.abspath(explicit_dir)],
            talos_dir,
        )])

        # Invalid --port fails closed without invoking bazel.
        calls.clear()
        with mock.patch.object(robot_ops.subprocess, "run", side_effect=fake_run), \
             mock.patch.object(sys, "stderr", io.StringIO()):
            rc = robot_main.main(["--repo", repo, "review", "--port", "0"])
        self.assertEqual(rc, 1)
        self.assertEqual(calls, [])

    # REQ-OPS-56: ./robot sim auto-launches companion Theia vision_server + pose_bridge
    # when present, copies sim_config.json to a temp file, cleans up on exit, and honors --no-vision.
    def test_sim_theia_companion_lifecycle_and_no_vision(self):
        repo, _root = self._make_repo(layout="siblings")
        repo_abs = os.path.realpath(repo)
        write_tree(repo_abs, {
            "vision/server/BUILD.bazel": "# stub\n",
            "vision/web/package.json": '{"name": "theia-web"}\n',
            "vision/web/dist/index.html": "<html>theia</html>\n",
            "tools/theia_sim/BUILD": "# stub\n",
            "tools/theia_sim/sim_config.json": json.dumps({"cameras": [{"device_key": "u1"}, {"device_key": "u2"}]}),
            "main_processor/configuration/mujoco/2026-rebuilt-welded.json": '{"tags": []}\n',
            "bazel-bin/sim": "#!/bin/sh\nexit 0\n",
            "bazel-bin/tools/theia_sim/pose_bridge": "#!/bin/sh\nexit 0\n",
            "bazel-bin/external/vision+/server/vision_server": "#!/bin/sh\nexit 0\n",
        })
        run_calls, popen_cmds, stopped = [], [], []

        class FakeProc:
            def __init__(self, cmd):
                self.cmd, self._rc = list(cmd), None
            def poll(self): return self._rc
            def send_signal(self, sig):
                stopped.append((self.cmd[0], sig))
                self._rc = 0
            def wait(self, timeout=None): return 0

        fake_run = lambda cmd, cwd=None, env=None, **_kw: (
            run_calls.append((list(cmd), os.path.realpath(cwd) if cwd else None, env)),
            subprocess.CompletedProcess(cmd, 0),
        )[1]
        fake_popen = lambda cmd, cwd=None, **_kw: (popen_cmds.append(list(cmd)), FakeProc(cmd))[1]

        buf = io.StringIO()
        with mock.patch.object(robot_ops.subprocess, "run", side_effect=fake_run), \
             mock.patch.object(robot_ops.subprocess, "Popen", side_effect=fake_popen), \
             mock.patch.object(robot_ops, "_wait_tcp_ready", return_value=None), \
             mock.patch.object(sys, "stdout", buf):
            rc = robot_main.main(["--repo", repo, "sim", "--no-studio", "--duration-s", "3"])
        self.assertEqual(rc, 0)
        self.assertEqual(run_calls[0][:2], (
            ["bazel", "build", "//:sim", "@vision//server:vision_server", "//tools/theia_sim:pose_bridge"], repo_abs))
        self.assertEqual(run_calls[1][0], [os.path.join(repo_abs, "bazel-bin", "sim"), "--start-studio-bridge", "--duration-s", "3"])
        self.assertEqual(run_calls[1][2]["BUILD_WORKSPACE_DIRECTORY"], repo_abs)
        bridge_cmd, vision_cmd = popen_cmds
        self.assertEqual(bridge_cmd[0], os.path.join(repo_abs, "bazel-bin", "tools", "theia_sim", "pose_bridge"))
        self.assertEqual(vision_cmd[vision_cmd.index("--demo-cameras") + 1], "2")
        self.assertEqual(vision_cmd[vision_cmd.index("--layout") + 1],
                         os.path.join(repo_abs, "main_processor", "configuration", "mujoco", "2026-rebuilt-welded.json"))
        cfg_passed = vision_cmd[vision_cmd.index("--config") + 1]
        self.assertNotEqual(cfg_passed, os.path.join(repo_abs, "tools", "theia_sim", "sim_config.json"))
        self.assertFalse(os.path.exists(cfg_passed))
        self.assertEqual(len(stopped), 2)
        self.assertIn("http://localhost:5806", buf.getvalue())

        run_calls.clear(); popen_cmds.clear()
        with mock.patch.object(robot_ops.subprocess, "run", side_effect=fake_run), \
             mock.patch.object(robot_ops.subprocess, "Popen", side_effect=fake_popen), \
             mock.patch.object(sys, "stdout", io.StringIO()):
            rc_nv = robot_main.main(["--repo", repo, "sim", "--no-studio", "--no-vision", "--duration-s", "2"])
        self.assertEqual(rc_nv, 0)
        self.assertEqual(popen_cmds, [])
        self.assertEqual([c[:2] for c in run_calls], [(["bazel", "run", "//:sim", "--", "--start-studio-bridge", "--duration-s", "2"], repo_abs)])

    # REQ-OPS-56: ./robot controls renders multi-subsystem controls grouped by port,
    # resolves symbolic Xbox names, distinguishes modifier chords, and parses via
    # the Python 3.9 TOML fallback identically to tomllib.
    def test_controls_multi_subsystem_rendering_and_chords(self):
        repo = tempfile.mkdtemp(dir=self.tmp, prefix="ctrl_ok_")
        files = {
            "deploy.toml": '[bundles]\ndefault = "//:robot_bundle"\n',
            "BUILD.bazel": 'talos_bundle(name = "robot_bundle", config = "robot.toml")\n',
            "robot.toml": (
                '[robot]\nname = "ctrl_bot"\n\n'
                '[[subsystems]]\nname = "driver"\npath = "subsystems/driver.toml"\n\n'
                '[[subsystems]]\nname = "autonomous"\npath = "subsystems/autonomous.toml"\n\n'
                '[[subsystems]]\nname = "intake"\npath = "subsystems/intake.toml"\n\n'
                '[[subsystems]]\nname = "shooter"\npath = "subsystems/shooter.toml"\n'
            ),
            "subsystems/driver.toml": (
                '[subsystem]\nname = "driver"\nport = 0\n'
                'forward_axis_index = "LEFT_Y"\n'
                'strafe_axis_index = 0\n'
                'turn_axis_index = "RIGHT_X"\n'
                'rezero_button_id = "Y"\n'
                'slow_mode_button_id = "LEFT_BUMPER"\n'
                'robot_relative_button_id = 0\n'
            ),
            "subsystems/autonomous.toml": (
                '[subsystem]\nname = "autonomous"\n'
                'selection_port = 0\n'
                'selection_pov_index = 0\n'
                'selection_next_direction_index = 2\n'
                'selection_previous_deg = 270\n'
            ),
            "subsystems/intake.toml": (
                '[subsystem]\nname = "intake"\n\n'
                '[[teleop.bindings]]\nport = 0\nbutton = "A"\n'
                'while_held = { velocity_rps = 30.0 }\n\n'
                '[[teleop.bindings]]\nport = 0\nbutton = 4\n'
                'modifier_button = "LEFT_BUMPER"\n'
                'on_toggle = { preset = "high", active = true }\n'
                'radio_group = "preset"\n'
            ),
            "subsystems/shooter.toml": (
                '[subsystem]\nname = "shooter"\n\n'
                '[[teleop.bindings]]\nport = 1\nbutton = "B"\n'
                'on_press = { fire = true }\n\n'
                '[[teleop.bindings]]\nport = 1\naxis = "RIGHT_TRIGGER"\n'
                'field = "hood_rad"\nscale = 0.5\n'
            ),
        }
        write_tree(repo, files)

        # Python 3.9 TOML fallback agrees with stdlib tomllib on every file.
        for rel_p, body in files.items():
            if rel_p.endswith(".toml"):
                self.assertEqual(
                    robot_controls._parse_toml_fallback(body, source=rel_p),
                    robot_controls.parse_toml(body, source=rel_p),
                    rel_p,
                )

        out = io.StringIO()
        err = io.StringIO()
        with mock.patch.object(sys, "stdout", out), mock.patch.object(sys, "stderr", err):
            rc = robot_main.main(["--repo", repo, "controls"])
        self.assertEqual(rc, 0, out.getvalue() + err.getvalue())
        text = out.getvalue()
        self.assertIn("Port 0:", text)
        self.assertIn("Port 1:", text)
        self.assertIn("Axis 0 (LEFT_X)", text)
        self.assertIn("Axis 1 (LEFT_Y)", text)
        self.assertIn("Axis 4 (RIGHT_X)", text)
        self.assertIn("Axis 3 (RIGHT_TRIGGER)", text)
        self.assertIn("Button 1 (A)", text)
        self.assertIn("Button 4 (Y)", text)
        self.assertIn("Button 5 (LEFT_BUMPER) + Button 4 (Y)", text)
        self.assertIn("[radio: preset]", text)
        self.assertIn("Button 2 (B)", text)
        self.assertIn("POV 0 @ 90° (E)", text)
        self.assertIn("POV 0 @ 270° (W)", text)
        self.assertNotIn("robot-relative drive", text)
        self.assertIn("No control collisions detected.", text)

    # REQ-OPS-56: ./robot controls detects symbolic-vs-integer button collisions
    # (plain and chorded) and exits 1 with clear collision diagnostics.
    def test_controls_symbolic_vs_integer_button_collision_detection(self):
        repo = tempfile.mkdtemp(dir=self.tmp, prefix="ctrl_btn_col_")
        write_tree(repo, {
            "robot.toml": (
                '[robot]\nname = "col_bot"\n\n'
                '[[subsystems]]\nname = "driver"\npath = "subsystems/driver.toml"\n\n'
                '[[subsystems]]\nname = "intake"\npath = "subsystems/intake.toml"\n\n'
                '[[subsystems]]\nname = "shooter"\npath = "subsystems/shooter.toml"\n'
            ),
            "subsystems/driver.toml": (
                '[subsystem]\nname = "driver"\nport = 0\nrezero_button_id = "Y"\n'
            ),
            "subsystems/intake.toml": (
                '[subsystem]\nname = "intake"\n\n'
                '[[teleop.bindings]]\nport = 0\nbutton = 4\n'
                'while_held = { velocity_rps = 20.0 }\n\n'
                '[[teleop.bindings]]\nport = 0\nbutton = "RIGHT_STICK"\n'
                'modifier_button = "LEFT_BUMPER"\n'
                'on_press = { eject = true }\n'
            ),
            "subsystems/shooter.toml": (
                '[subsystem]\nname = "shooter"\n\n'
                '[[teleop.bindings]]\nport = 0\nbutton = 10\n'
                'modifier_button = 5\n'
                'on_press = { fire = true }\n'
            ),
        })

        out = io.StringIO()
        err = io.StringIO()
        with mock.patch.object(sys, "stdout", out), mock.patch.object(sys, "stderr", err):
            rc = robot_main.main(["--repo", repo, "controls", "--config", os.path.join(repo, "robot.toml")])
        self.assertEqual(rc, 1)
        text = out.getvalue()
        self.assertIn("Collisions (2):", text)
        self.assertIn("COLLISION Port 0, Button 4 (Y):", text)
        self.assertIn("driver: rezero heading", text)
        self.assertIn("intake: while_held", text)
        self.assertIn("COLLISION Port 0, Button 5 (LEFT_BUMPER) + Button 10 (RIGHT_STICK):", text)
        self.assertIn("shooter: on_press", text)
        self.assertIn("2 control collision(s) detected", err.getvalue())

    # REQ-OPS-56: ./robot controls detects POV degree vs eighth-turn index collisions.
    def test_controls_pov_degree_vs_eighth_turn_index_collision_detection(self):
        repo = tempfile.mkdtemp(dir=self.tmp, prefix="ctrl_pov_col_")
        write_tree(repo, {
            "main_processor/configuration/robot.toml": (
                '[robot]\nname = "pov_bot"\n\n'
                '[[subsystems]]\nname = "autonomous"\npath = "subsystems/autonomous.toml"\n\n'
                '[[subsystems]]\nname = "shooter"\npath = "subsystems/shooter.toml"\n'
            ),
            "main_processor/configuration/subsystems/autonomous.toml": (
                '[subsystem]\nname = "autonomous"\n'
                'selection_port = 0\n'
                'selection_pov_index = 1\n'
                'selection_next_direction_index = 2\n'
                'selection_previous_direction_index = 6\n'
            ),
            "main_processor/configuration/subsystems/shooter.toml": (
                '[subsystem]\nname = "shooter"\n\n'
                '[[teleop.bindings]]\nport = 0\npov_index = 1\npov = 90\n'
                'while_held = { velocity_rps = 50.0 }\n'
            ),
        })

        out = io.StringIO()
        err = io.StringIO()
        with mock.patch.object(sys, "stdout", out), mock.patch.object(sys, "stderr", err):
            rc = robot_main.main(["--repo", repo, "controls"])
        self.assertEqual(rc, 1)
        text = out.getvalue()
        self.assertIn("Collisions (1):", text)
        self.assertIn("COLLISION Port 0, POV 1 @ 90° (E):", text)
        self.assertIn("autonomous: select next auto routine", text)
        self.assertIn("shooter: while_held", text)

        # Moving shooter's POV to a different angle resolves the collision.
        write_tree(repo, {
            "main_processor/configuration/subsystems/shooter.toml": (
                '[subsystem]\nname = "shooter"\n\n'
                '[[teleop.bindings]]\nport = 0\npov_index = 1\npov = 180\n'
                'while_held = { velocity_rps = 50.0 }\n'
            ),
        })
        out_ok = io.StringIO()
        err_ok = io.StringIO()
        with mock.patch.object(sys, "stdout", out_ok), mock.patch.object(sys, "stderr", err_ok):
            rc_ok = robot_main.main(["--repo", repo, "controls"])
        self.assertEqual(rc_ok, 0, out_ok.getvalue() + err_ok.getvalue())
        self.assertIn("No control collisions detected.", out_ok.getvalue())


if __name__ == "__main__":
    unittest.main(testLoader=bazel_test_loader())
