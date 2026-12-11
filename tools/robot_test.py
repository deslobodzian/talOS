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
from tools.remote_agent_lib import common as ra_common
from tools.robot_cli import (
    config as robot_config,
    transport as robot_transport,
    workspace as robot_workspace,
)
from tools.sharded_test_loader import bazel_test_loader


def put(path, text, mode=None):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        f.write(text)
    if mode is not None:
        os.chmod(path, mode)


def make_arm64_macho():
    return b"\xcf\xfa\xed\xfe" + struct.pack("<I", 0x01000007) + b"\x00" * 56


def make_x86_64_macho():
    return b"\xcf\xfa\xed\xfe" + struct.pack("<I", 0x01000007 - 5) + b"\x00" * 56


def make_elf_x86_64():
    return b"\x7fELF" + b"\x00" * 14 + struct.pack("<H", 62) + b"\x00" * 44


def make_elf_aarch64():
    return b"\x7fELF" + b"\x00" * 14 + struct.pack("<H", 183) + b"\x00" * 44


def make_host_launcher_bytes():
    os_name, arch = platform.system(), platform.machine()
    if os_name == "Darwin":
        return make_arm64_macho() if arch == "arm64" else make_x86_64_macho()
    return make_elf_aarch64() if arch in ("aarch64", "arm64") else make_elf_x86_64()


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
                entry = outer.on_request(self.path, n) if outer.on_request else outer.responses.get(self.path)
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

    def _make_repo(self, deploy_toml="", layout="siblings", dirty=False):
        root = tempfile.mkdtemp(dir=self.tmp, prefix="ws_")
        repo = os.path.join(root, "robot_repo")
        os.makedirs(repo, exist_ok=True)
        if layout == "siblings":
            talos = os.path.join(root, "talos")
            os.makedirs(os.path.join(talos, "studio"), exist_ok=True)
            put(os.path.join(talos, "studio", "BUILD"), "# stub\n")
            put(
                os.path.join(talos, "tools", "mac_qualify.sh"),
                '#!/usr/bin/env bash\nROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"\n'
                '[ -f "$ROOT/studio/BUILD" ] || { echo "missing talos root: $ROOT" >&2; exit 1; }\n'
                'echo "qualify ok root=$ROOT"\n',
                0o755,
            )
            put(
                os.path.join(repo, "MODULE.bazel"),
                'module(name = "robot_repo")\n'
                'local_path_override(module_name = "talos", path = "../talos")\n'
                'studio_web(name = "studio_web", path = "../talos/bazel-bin/studio/dist")\n',
            )
        else:
            put(os.path.join(repo, "MODULE.bazel"), 'module(name = "solo")\n')
        put(os.path.join(repo, ".gitignore"), "bazel-*\n")
        if deploy_toml:
            put(os.path.join(repo, "deploy.toml"), deploy_toml)
        subprocess.run(["git", "init", "-q"], cwd=repo, check=True)
        subprocess.run(["git", "config", "user.email", "t@example.com"], cwd=repo, check=True)
        subprocess.run(["git", "config", "user.name", "T"], cwd=repo, check=True)
        subprocess.run(["git", "add", "."], cwd=repo, check=True)
        subprocess.run(["git", "commit", "-q", "-m", "init"], cwd=repo, check=True)
        if dirty:
            put(os.path.join(repo, "DIRTY.txt"), "dirty\n")
        return repo, root

    def _make_harness(self, remote_os="Darwin", remote_arch="arm64", clt_ok=True,
                      launchd_state="running", bundle_sha="a" * 64,
                      bundle_rev="deadbeef1234", bundle_studio=True,
                      launcher_bytes=None, remote_home_name="remote_home",
                      ssh_connection="", wifi_ip="192.168.1.99",
                      eth_mode="manual", eth_ip="10.12.34.11",
                      strict_ip_routing=False):
        case_dir = tempfile.mkdtemp(dir=self.tmp, prefix="h_")
        bin_dir = os.path.join(case_dir, "bin")
        remote_bin = os.path.join(case_dir, "remote_bin")
        remote_home = os.path.join(case_dir, remote_home_name)
        remote_prefix = os.path.join(case_dir, "remote_prefix")
        local_home = os.path.join(case_dir, "local_home")
        clt_dir = os.path.join(case_dir, "clt")
        kickstart_log = os.path.join(case_dir, "kickstart.log")
        systemctl_log = os.path.join(case_dir, "systemctl.log")
        sudo_log = os.path.join(case_dir, "sudo.log")
        ssh_targets_log = os.path.join(case_dir, "ssh_targets.log")
        bazel_log = os.path.join(case_dir, "bazel.log")
        net_tx_dir = os.path.join(case_dir, "net_tx")
        net_state_file = os.path.join(case_dir, "net_state.txt")
        host_state_file = os.path.join(case_dir, "host_state.txt")
        for d in (bin_dir, remote_bin, remote_home, remote_prefix, local_home, clt_dir, net_tx_dir):
            os.makedirs(d, exist_ok=True)
        os.chmod(net_tx_dir, 0o700)
        put(net_state_file, f"{eth_mode}\n{eth_ip}\n255.255.255.0\n10.12.34.1\n")
        put(host_state_file, "robot-mini\n")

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
            manifest_lines += ["", "[studio]", 'bridge = "studio/studio_bridge"', 'webroot = "studio/webroot"']
        manifest_text = "\n".join(manifest_lines) + "\n"
        payload = launcher_bytes if launcher_bytes is not None else make_arm64_macho()

        def write_bazel(dest):
            put(
                dest,
                f"""#!{real_python}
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
""",
                0o755,
            )

        write_bazel(os.path.join(bin_dir, "bazel"))
        write_bazel(os.path.join(remote_bin, "bazel"))

        put(
            os.path.join(remote_bin, "uname"),
            f'#!/bin/sh\n'
            f'if [ "$1" = -s ]; then echo {shlex.quote(remote_os)}; exit 0; fi\n'
            f'if [ "$1" = -m ]; then echo {shlex.quote(remote_arch)}; exit 0; fi\n'
            f'echo {shlex.quote(remote_os + " " + remote_arch)}\n',
            0o755,
        )
        put(os.path.join(remote_bin, "sw_vers"), "#!/bin/sh\necho 26.3\n", 0o755)
        put(os.path.join(remote_bin, "brew"), '#!/bin/sh\necho "Homebrew 4.4.0"\n', 0o755)
        put(
            os.path.join(remote_bin, "xcode-select"),
            '#!/bin/sh\n' + (f'echo {shlex.quote(clt_dir)}\n' if clt_ok else 'exit 2\n'),
            0o755,
        )
        put(os.path.join(remote_bin, "fdesetup"), '#!/bin/sh\necho "FileVault is Off."\n', 0o755)
        put(os.path.join(remote_bin, "pmset"),
            '#!/bin/sh\nprintf " autorestart 1\\n sleep 0\\n displaysleep 0\\n disksleep 0\\n powernap 0\\n standby 0\\n womp 0\\n tcpkeepalive 0\\n ttyskeepawake 1\\n powermode 0\\n"\n',
            0o755)
        put(os.path.join(remote_bin, "defaults"), "#!/bin/sh\necho 0\n", 0o755)
        put(os.path.join(remote_bin, "df"),
            '#!/bin/sh\necho "Filesystem 1024-blocks Used Available Capacity Mounted on"\necho "/dev/disk3s1 250000000 50000000 180000000 20% /"\n',
            0o755)
        put(
            os.path.join(remote_bin, "launchctl"),
            f"""#!/usr/bin/env bash
if [ "$1" = "print" ] && [ "$2" = "system/org.talos.robot" ]; then
  if [ {shlex.quote(launchd_state)} = "not_loaded" ]; then exit 113; fi
  printf 'system/org.talos.robot = {{\\n\\tstate = %s\\n\\tpid = 4242\\n}}\\n' {shlex.quote(launchd_state)}
  exit 0
fi
if [ "$1" = "print" ] && [ "$2" = "system/com.openssh.sshd" ]; then
  echo "system/com.openssh.sshd = {{ state = not running }}"
  exit 0
fi
if [ "$1" = "kickstart" ]; then
  printf '%s\\n' "$*" >> {shlex.quote(kickstart_log)}
  exit 0
fi
exit 0
""",
            0o755,
        )
        put(
            os.path.join(remote_bin, "systemctl"),
            f"""#!/usr/bin/env bash
printf '%s\\n' "$*" >> {shlex.quote(systemctl_log)}
if [ "$1" = "show" ]; then
  if [ {shlex.quote(launchd_state)} = "not_loaded" ] && ! grep -q "restart talos.service" {shlex.quote(systemctl_log)} 2>/dev/null; then
    echo "LoadState=not-found"
    echo "ActiveState=inactive"
    echo "MainPID=0"
  else
    echo "LoadState=loaded"
    echo "ActiveState=active"
    echo "MainPID=4242"
  fi
  exit 0
fi
exit 0
""",
            0o755,
        )
        # Stub sudo strips SSH_CONNECTION (matching real sudoers `Defaults env_reset`),
        # supports `-S` (consuming one password line from stdin) and `-p <prompt>`, and logs calls.
        put(
            os.path.join(remote_bin, "sudo"),
            f'#!/usr/bin/env bash\nunset SSH_CONNECTION\n'
            f'printf "%s\\n" "$*" >> {shlex.quote(sudo_log)}\n'
            f'read_pw=0\n'
            f'while [ $# -gt 0 ]; do\n'
            f'  case "$1" in\n'
            f'    -n|-H) shift ;;\n'
            f'    -S) read_pw=1; shift ;;\n'
            f'    -u|-p) shift 2 ;;\n'
            f'    *) break ;;\n'
            f'  esac\n'
            f'done\n'
            f'if [ "$read_pw" = 1 ]; then IFS= read -r _sudo_pw || true; fi\n'
            f'exec "$@"\n',
            0o755,
        )
        put(os.path.join(remote_bin, "id"),
            '#!/bin/sh\ncase "$1" in -un) echo robot ;; -gn) echo staff ;; *) echo 501 ;; esac\n', 0o755)
        put(os.path.join(remote_bin, "dscl"),
            f'#!/bin/sh\ncase "$*" in *list*) echo "robot 501" ;; *NFSHomeDirectory*) echo "NFSHomeDirectory: {remote_home}" ;; esac\n',
            0o755)
        put(os.path.join(remote_bin, "ipconfig"),
            f'#!/bin/sh\nif [ "$1" = "getifaddr" ] && [ "$2" = "en1" ]; then echo {shlex.quote(wifi_ip)}; exit 0; fi\nexit 1\n',
            0o755)
        put(
            os.path.join(remote_bin, "networksetup"),
            f"""#!{real_python}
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
            0o755,
        )
        put(
            os.path.join(remote_bin, "scutil"),
            f"""#!{real_python}
import sys
hf = {host_state_file!r}
args = sys.argv[1:]
if args[:1] == ["--get"]:
    print(open(hf).read().strip())
elif args[:1] == ["--set"]:
    with open(hf, "w") as f:
        f.write(args[2] + "\\n")
""",
            0o755,
        )
        put(os.path.join(remote_bin, "mdutil"), '#!/bin/sh\nprintf "/:\\n\\tIndexing disabled.\\n"\n', 0o755)
        put(os.path.join(remote_bin, "tmutil"), '#!/bin/sh\necho "Snapshots:"\n', 0o755)
        put(os.path.join(remote_bin, "blueutil"), '#!/bin/sh\necho 0\n', 0o755)
        put(
            os.path.join(remote_bin, "install"),
            '#!/usr/bin/env bash\n'
            'if [ "$1" = "-d" ]; then mkdir -p "${@: -1}"; fi\n'
            'exit 0\n',
            0o755,
        )
        put(
            os.path.join(remote_bin, "chmod"),
            f'#!/usr/bin/env bash\n'
            f'for a in "$@"; do case "$a" in /etc/systemd/*|/Library/*) exit 0 ;; esac; done\n'
            f'exec {shlex.quote(real_chmod)} "$@"\n',
            0o755,
        )
        put(os.path.join(remote_bin, "tee"),
            '#!/bin/sh\ncat >/dev/null\n', 0o755)
        put(os.path.join(remote_bin, "chown"), '#!/bin/sh\nexit 0\n', 0o755)
        put(os.path.join(remote_home, ".ssh", "authorized_keys"), "ssh-ed25519 AAAA t@pit\n")

        # Stub ssh mirroring REAL OpenSSH: joins trailing remote_argv with spaces
        # and passes the single string to `/bin/sh -c`. When strict_ip_routing=True,
        # refuses connections whose host IP != live IP in net_state_file.
        put(
            os.path.join(bin_dir, "ssh"),
            f"""#!{real_python}
import os, subprocess, sys
args = sys.argv[1:]
if "-O" in args:
    sys.exit(0)
i = 0
while i < len(args):
    if args[i] == "--":
        i += 1
        break
    if args[i] == "-o":
        i += 2
    else:
        i += 1
host = args[i]
if {strict_ip_routing!r}:
    bare = host.split("@", 1)[-1]
    live_ip = open({net_state_file!r}).read().splitlines()[1].strip()
    if bare != live_ip:
        sys.stderr.write(f"ssh: connect to host {{bare}} failed (live ip is {{live_ip}})\\n")
        sys.exit(255)
with open({ssh_targets_log!r}, "a", encoding="utf-8") as f:
    f.write(host + "\\n")
remote_argv = args[i + 1:]
env = os.environ.copy()
env["HOME"] = {remote_home!r}
env["PATH"] = {remote_bin!r} + ":" + env.get("PATH", "")
if {ssh_connection!r}:
    env["SSH_CONNECTION"] = {ssh_connection!r}
else:
    env.pop("SSH_CONNECTION", None)
cmd_str = " ".join(remote_argv)
p = subprocess.run(["/bin/sh", "-c", cmd_str], cwd={remote_home!r}, env=env)
sys.exit(p.returncode)
""",
            0o755,
        )

        # Stub scp mapping <host>:<path> into remote_home (respecting strict_ip_routing).
        put(
            os.path.join(bin_dir, "scp"),
            f"""#!{real_python}
import os, shutil, sys
args = sys.argv[1:]
i = 0
while i < len(args):
    if args[i] == "--":
        i += 1
        break
    if args[i] == "-o":
        i += 2
    else:
        i += 1
src, dst = args[i], args[i + 1]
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
s, d = map_p(src), map_p(dst)
os.makedirs(os.path.dirname(d), exist_ok=True)
shutil.copy2(s, d)
""",
            0o755,
        )

        put(
            os.path.join(bin_dir, "rsync"),
            f"""#!{real_python}
import os, subprocess, sys
args = sys.argv[1:]
out = []
i = 0
while i < len(args):
    if args[i] == "-e":
        i += 2
        continue
    a = args[i]
    if ":" in a and not a.startswith("-") and not os.path.exists(a):
        _, r = a.split(":", 1)
        out.append(r if r.startswith("/") else os.path.join({remote_home!r}, r))
    else:
        out.append(a)
    i += 1
sys.exit(subprocess.run([{real_rsync!r}] + out).returncode)
""",
            0o755,
        )

        env = os.environ.copy()
        env["HOME"] = local_home
        env["PATH"] = bin_dir + ":" + env.get("PATH", "")
        env["TALOS_REMOTE_PYTHON3"] = real_python
        env["TALOS_NET_TX_DIR"] = net_tx_dir
        env["NO_COLOR"] = "1"
        return {
            "env": env,
            "local_home": local_home,
            "remote_home": remote_home,
            "remote_prefix": remote_prefix,
            "net_tx_dir": net_tx_dir,
            "kickstart_log": kickstart_log,
            "systemctl_log": systemctl_log,
            "sudo_log": sudo_log,
            "ssh_targets_log": ssh_targets_log,
            "bazel_log": bazel_log,
        }

    def run_cli(self, harness, repo, *args, extra_env=None, cwd=None):
        env = dict(harness["env"])
        if extra_env:
            env.update(extra_env)
        return subprocess.run(
            [shutil.which("python3"), self.robot_py, "--repo", repo, *args],
            env=env,
            cwd=cwd,
            capture_output=True,
            text=True,
            timeout=60,
        )

    # REQ-OPS-56
    def test_deploy_toml_parsing_no_silent_defaults_and_comment_preservation(self):
        # team alone does NOT invent a .11 companion IP or .1 router.
        team_only, _ = self._make_repo(
            deploy_toml='[robot]\nteam = 1234\n[main_processor]\nssh_user = "robot"\n'
                        '[bundles]\ndefault = "//main_processor:robot_bundle_studio"\n'
                        'no_studio = "//main_processor:robot_bundle"\n',
            layout="solo",
        )
        cfg_t = robot_config.resolve_config(team_only)
        self.assertEqual(cfg_t["team"], 1234)
        self.assertEqual(cfg_t["address"], "")
        self.assertEqual(cfg_t["static_ip"], "")
        self.assertEqual(cfg_t["router"], "")
        self.assertEqual(cfg_t["bundle"], "//main_processor:robot_bundle_studio")
        self.assertEqual(robot_config.resolve_config(team_only, no_studio=True)["bundle"], "//main_processor:robot_bundle")

        # `provision --dry-run <host>` without `--network` NEVER schedules Stage 4.
        h = self._make_harness()
        p_shop = self.run_cli(h, team_only, "provision", "robot@192.168.1.50", "--dry-run")
        self.assertEqual(p_shop.returncode, 0, p_shop.stdout + p_shop.stderr)
        self.assertNotIn("Stage 4", p_shop.stdout)

        # Explicit IPv4 + inline comments parsed deterministically across all Python versions.
        repo, _ = self._make_repo(
            deploy_toml='# Header comment\n[robot]\nteam = 1234 # team comment\n'
                        '[main_processor]\naddress = "10.12.34.11" # explicit static IP\n'
                        'router = "10.12.34.1"\nssh_user = "robot"\n',
            layout="solo",
        )
        cfg = robot_config.resolve_config(repo)
        self.assertEqual(cfg["address"], "10.12.34.11")
        self.assertEqual(cfg["static_ip"], "10.12.34.11")
        self.assertEqual(cfg["router"], "10.12.34.1")

        # _insert_toml_key inserts one key while preserving all existing comments and formatting.
        commented = "# Top comment\n\n[main_processor]\n# address = \"10.TE.AM.11\"\nprefix = \"/opt/talos\"\n"
        updated = robot_config._insert_toml_key(commented, "main_processor", "address", "10.12.34.11")
        self.assertIn("# Top comment", updated)
        self.assertIn('# address = "10.TE.AM.11"', updated)
        self.assertIn('address = "10.12.34.11"', updated)
        parsed = robot_config.parse_deploy_toml(updated)
        self.assertEqual(parsed["main_processor"]["address"], "10.12.34.11")
        self.assertEqual(parsed["main_processor"]["prefix"], "/opt/talos")

        # Unknown section, unknown key, or duplicate key fails closed.
        for bad_toml in (
            '[robot]\nteam = 1234\nbogus = 1\n',
            '[robot]\nteam = 1234\nteam = 5678\n',
            'bare_key = 1\n',
        ):
            bad_repo, _ = self._make_repo(deploy_toml=bad_toml, layout="solo")
            with self.assertRaises(ValueError):
                robot_config.resolve_config(bad_repo)

        # Missing required fact in non-TTY fails naming the deploy.toml key.
        empty_repo, _ = self._make_repo(deploy_toml="", layout="solo")
        p = self.run_cli(h, empty_repo, "deploy", "--dry-run")
        self.assertNotEqual(p.returncode, 0)
        self.assertIn("main_processor.address", p.stderr)

        # Non-Bazel directory returns exit 1 immediately instead of carrying on.
        non_ws = tempfile.mkdtemp(dir=self.tmp, prefix="not_ws_")
        put(os.path.join(non_ws, "deploy.toml"),
            '[main_processor]\naddress = "10.12.34.11"\n[bundles]\ndefault = "//a:b"\n')
        p_nws = self.run_cli(h, non_ws, "deploy", "--dry-run")
        self.assertEqual(p_nws.returncode, 1, p_nws.stdout + p_nws.stderr)
        self.assertIn("not a Bazel workspace", p_nws.stderr)

        # robot.validate_prefix rejects '/', trailing '/', '//', and '.'/'..' segments.
        for bad_pref in ("/", "/opt/talos/", "/opt/talos/.", "/opt//talos", "/opt/../etc", "rel/path"):
            with self.assertRaises(ValueError, msg=bad_pref):
                robot_config.validate_prefix(bad_pref)
            with self.assertRaises(ValueError, msg=bad_pref):
                ra_common.validate_prefix(bad_pref)

        # robot.validate_target and remote_agent.validate_target agree on valid/invalid targets.
        for good in ("//main_processor:robot_bundle", "//main_processor", "@//main_processor:c++_node", "@repo//a/b:c"):
            self.assertEqual(robot_config.validate_target(good), good)
            self.assertEqual(ra_common.validate_target(good), good)
        for bad in ("//", "//main_processor/", "//main_processor:", "//bad;rm", "not_a_target"):
            with self.assertRaises(ValueError, msg=bad):
                robot_config.validate_target(bad)
            with self.assertRaises(ValueError, msg=bad):
                ra_common.validate_target(bad)

        # Shared validate_ipv4_host rejects non-string inputs cleanly with ValueError.
        for non_str in (None, 123, ["10.0.0.2"]):
            with self.assertRaises(ValueError, msg=repr(non_str)):
                robot_config.validate_ipv4_host(non_str)  # type: ignore[arg-type]
            with self.assertRaises(ValueError, msg=repr(non_str)):
                ra_common.validate_ipv4_host(non_str)  # type: ignore[arg-type]

    # REQ-OPS-56
    def test_deploy_rio_requires_explicit_ipv4_companion_and_team(self):
        # Hostname address + team refuses --rio instead of silently inventing .11!
        repo_mdns, _ = self._make_repo(
            deploy_toml='[robot]\nteam = 1234\n[main_processor]\naddress = "robot-mini.local"\n',
            layout="solo",
        )
        h = self._make_harness()
        ref = self.run_cli(h, repo_mdns, "deploy", "--rio", "--dry-run")
        self.assertNotEqual(ref.returncode, 0, ref.stdout + ref.stderr)
        self.assertIn("explicit IPv4", ref.stderr)

        # Explicit IPv4 in deploy.toml passes -Pcompanion and -PteamNumber cleanly
        # once the pre-flight safety gate confirms the robot is disabled.
        srv_dis = LoopbackStudio({
            "/telemetry.json": (200, {"age_ms": 10, "channels": {"hw/state/driver_station/enabled": {"value": 0}}}),
        })
        self.addCleanup(srv_dis.close)
        repo, _ = self._make_repo(
            deploy_toml=(
                f'[robot]\nteam = 1234\n[main_processor]\naddress = "10.12.34.15"\n'
                f'ssh_user = "robot"\nprefix = {json.dumps(h["remote_prefix"])}\n'
                f'studio_port = {srv_dis.port}\n'
            ),
            layout="solo",
        )
        p = self.run_cli(h, repo, "deploy", "--rio")
        self.assertEqual(p.returncode, 0, p.stdout + p.stderr)
        with open(h["bazel_log"], encoding="utf-8") as f:
            logged = f.read()
        self.assertIn("-Pcompanion=10.12.34.15", logged)
        self.assertIn("-PteamNumber=1234", logged)
        self.assertIn("@talos//controller_processor/rio:gradlew", logged)

    # REQ-OPS-56
    def test_stage0_detects_missing_clt_before_invoking_remote_python(self):
        h = self._make_harness(clt_ok=False)
        repo, _ = self._make_repo(
            deploy_toml=f'[robot]\nteam = 1234\n[main_processor]\naddress = "10.12.34.11"\nssh_user = "robot"\nprefix = {json.dumps(h["remote_prefix"])}\n'
                        '[bundles]\ndefault = "//main_processor:robot_bundle"\n',
            layout="solo",
        )
        p = self.run_cli(h, repo, "check")
        self.assertNotEqual(p.returncode, 0, p.stdout + p.stderr)
        self.assertIn("Command Line Tools missing", p.stdout + p.stderr)

    # REQ-OPS-56
    # REQ-OPS-50
    def test_deploy_remote_build_gates_installs_restarts_and_verifies(self):
        sha = "b" * 64
        rev = "abcdef012345"
        # Include a space in remote $HOME to prove OpenSSH quoting holds end-to-end.
        h = self._make_harness(
            remote_os="Darwin", remote_arch="arm64", bundle_sha=sha, bundle_rev=rev,
            remote_home_name="remote home",
        )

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

        srv = LoopbackStudio({}, on_request=serve)
        self.addCleanup(srv.close)

        repo, _ = self._make_repo(
            deploy_toml=(
                f'[robot]\nteam = 1234\n[main_processor]\naddress = "10.12.34.11"\nssh_user = "robot"\n'
                f'prefix = {json.dumps(h["remote_prefix"])}\nstudio_port = {srv.port}\n'
                f'disk_cache_max_gb = 15\n[bundles]\ndefault = "//main_processor:robot_bundle"\n'
            ),
            layout="siblings",
        )
        p = self.run_cli(h, repo, "deploy", "--mode", "remote-build", "--no-warm-up")
        out = p.stdout + p.stderr
        self.assertEqual(p.returncode, 0, out)
        self.assertIn("service running bundle", out)
        self.assertIn(sha[:16], out)
        self.assertTrue(os.path.isfile(h["kickstart_log"]))
        with open(h["bazel_log"], encoding="utf-8") as f:
            blog = f.read()
        self.assertIn("--experimental_disk_cache_gc_max_size=15G", blog)

    # REQ-OPS-56
    def test_deploy_push_mode_auto_selection_and_gates_no_restart(self):
        sha = "c" * 64
        rev = "112233445566"
        h = self._make_harness(
            remote_os=platform.system(),
            remote_arch=platform.machine(),
            bundle_sha=sha,
            bundle_rev=rev,
            launcher_bytes=make_host_launcher_bytes(),
        )
        restart_log = h["kickstart_log"] if platform.system() == "Darwin" else h["systemctl_log"]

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

        srv = LoopbackStudio({}, on_request=serve)
        self.addCleanup(srv.close)

        repo, _ = self._make_repo(
            deploy_toml=(
                f'[robot]\nteam = 1234\n[main_processor]\naddress = "10.12.34.11"\nssh_user = "robot"\n'
                f'prefix = {json.dumps(h["remote_prefix"])}\nstudio_port = {srv.port}\n'
                f'[bundles]\ndefault = "//main_processor:robot_bundle"\n'
            ),
            layout="solo",
        )
        # --mode auto selects push when local OS/arch matches remote OS/arch.
        p = self.run_cli(h, repo, "deploy", "--no-warm-up")
        out = p.stdout + p.stderr
        self.assertEqual(p.returncode, 0, out)
        self.assertIn("Mode: push", out)
        self.assertIn("service running bundle", out)
        # Staging directory was cleaned up after install.
        rb_dir = os.path.join(h["remote_home"], ".cache", "talos-remote-build")
        self.assertEqual(os.listdir(rb_dir) if os.path.isdir(rb_dir) else [], [])

        # Push --no-restart MUST STILL refuse while robot is enabled (never flip current).
        prev_target = os.readlink(os.path.join(h["remote_prefix"], "current"))
        srv_en = LoopbackStudio({
            "/telemetry.json": (200, {"age_ms": 5, "channels": {"hw/state/driver_station/enabled": {"value": 1}}}),
        })
        self.addCleanup(srv_en.close)
        repo_en, _ = self._make_repo(
            deploy_toml=(
                f'[robot]\nteam = 1234\n[main_processor]\naddress = "10.12.34.11"\nssh_user = "robot"\n'
                f'prefix = {json.dumps(h["remote_prefix"])}\nstudio_port = {srv_en.port}\n'
                f'[bundles]\ndefault = "//main_processor:robot_bundle"\n'
            ),
            layout="solo",
        )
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
            launchd_state="not_loaded", launcher_bytes=make_host_launcher_bytes(),
        )
        repo_ns, _ = self._make_repo(
            deploy_toml=(
                f'[robot]\nteam = 1234\n[main_processor]\naddress = "10.12.34.11"\nssh_user = "robot"\n'
                f'prefix = {json.dumps(h_ns["remote_prefix"])}\nstudio_port = 0\n'
                f'[bundles]\ndefault = "//main_processor:robot_bundle_studio"\n'
                f'no_studio = "//main_processor:robot_bundle"\n'
            ),
            layout="siblings",
        )
        p_ns = self.run_cli(
            h_ns, repo_ns, "deploy", "--target", "//main_processor:robot_bundle",
            "--no-restart", "--no-warm-up",
        )
        self.assertEqual(p_ns.returncode, 0, p_ns.stdout + p_ns.stderr)
        with open(h_ns["bazel_log"], encoding="utf-8") as f:
            self.assertNotIn("//studio:web_dist", f.read())

    # REQ-OPS-56
    def test_post_build_toctou_blocks_install_when_robot_enabled_mid_build(self):
        for mode in ("push", "remote-build"):
            with self.subTest(mode=mode):
                h = self._make_harness(
                    remote_os=platform.system(),
                    remote_arch=platform.machine(),
                    launcher_bytes=make_host_launcher_bytes(),
                )
                existing_b = os.path.join(h["remote_prefix"], "bundles", "20260101_000000_0")
                put(os.path.join(existing_b, "run.sh"), "#!/bin/sh\nexit 0\n", 0o755)
                put(os.path.join(existing_b, "bundle_manifest.toml"),
                    'config_sha256 = "' + "0" * 64 + '"\n\n[studio]\nbridge = "studio/studio_bridge"\n')
                cur_link = os.path.join(h["remote_prefix"], "current")
                os.symlink(existing_b, cur_link)

                # Disabled before bazel build starts; flips to enabled as soon as bazel runs!
                def serve(path, _n, blog=h["bazel_log"]):
                    if path == "/telemetry.json":
                        en = 1 if os.path.isfile(blog) else 0
                        return (200, {"age_ms": 5, "channels": {"hw/state/driver_station/enabled": {"value": en}}})
                    return None

                srv = LoopbackStudio({}, on_request=serve)
                self.addCleanup(srv.close)
                repo, _ = self._make_repo(
                    deploy_toml=(
                        f'[robot]\nteam = 1234\n[main_processor]\naddress = "10.12.34.11"\nssh_user = "robot"\n'
                        f'prefix = {json.dumps(h["remote_prefix"])}\nstudio_port = {srv.port}\n'
                        f'[bundles]\ndefault = "//main_processor:robot_bundle"\n'
                    ),
                    layout="solo",
                )
                p = self.run_cli(h, repo, "deploy", "--mode", mode, "--no-restart", "--no-warm-up")
                out = p.stdout + p.stderr
                self.assertNotEqual(p.returncode, 0, out)
                self.assertIn("post-build safety gate", out)
                self.assertEqual(os.readlink(cur_link), existing_b)

    # REQ-OPS-56
    def test_deploy_enable_boot_linux_starts_service_and_verifies(self):
        sha = "e" * 64
        rev = "feedface0001"
        h = self._make_harness(
            remote_os="Linux", remote_arch="x86_64", launchd_state="not_loaded",
            bundle_sha=sha, bundle_rev=rev, launcher_bytes=make_elf_x86_64(),
        )

        def serve(path, _n, slog=h["systemctl_log"]):
            if path == "/drive/summary.json":
                return (200, {"launch_refused": False})
            if path == "/manifest.json":
                if os.path.isfile(slog):
                    with open(slog, encoding="utf-8") as f:
                        if "restart talos.service" in f.read():
                            return (200, {"session_id": "s_linux_boot", "start_wall_ns": 1900000000000000000,
                                          "config_sha256": sha, "git_revision": rev})
            return None

        srv = LoopbackStudio({}, on_request=serve)
        self.addCleanup(srv.close)
        repo, _ = self._make_repo(
            deploy_toml=(
                f'[robot]\nteam = 1234\n[main_processor]\naddress = "10.12.34.11"\nssh_user = "robot"\n'
                f'prefix = {json.dumps(h["remote_prefix"])}\nstudio_port = {srv.port}\n'
                f'[bundles]\ndefault = "//main_processor:robot_bundle"\n'
            ),
            layout="solo",
        )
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
            ssh_connection="192.168.1.5 55555 192.168.1.99 22",
            wifi_ip="192.168.1.99",
        )
        repo_w, _ = self._make_repo(
            deploy_toml=(
                f'[robot]\nteam = 1234\n[main_processor]\naddress = "10.12.34.11"\nssh_user = "robot"\n'
                f'prefix = {json.dumps(h_wifi["remote_prefix"])}\n'
            ),
            layout="solo",
        )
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

        # 3. Provision with --build-host (user-session setup.sh --yes, builds //studio:web_dist,
        #    Stage 3 --nofetch via verb_remote_build), explicit --network with strict_ip_routing
        #    (deferred commit, non-root confirm-network — never calls sudo!), and --write-ssh-config.
        h = self._make_harness(eth_mode="dhcp", eth_ip="192.168.1.50", strict_ip_routing=True)
        put(os.path.join(h["local_home"], ".ssh", "id_ed25519.pub"), "ssh-ed25519 AAAATEST pit@laptop\n")
        repo, _ = self._make_repo(
            deploy_toml=(
                f'[robot]\nteam = 1234\n[main_processor]\naddress = "10.12.34.11"\n'
                f'router = "10.12.34.1"\nhostname = "robot-mini"\n'
                f'prefix = {json.dumps(h["remote_prefix"])}\n'
                f'[bundles]\ndefault = "//main_processor:robot_bundle_studio"\n'
            ),
            layout="siblings",
        )
        p = self.run_cli(
            h, repo, "provision", "robot@192.168.1.50", "--build-host", "--network", "--write-ssh-config",
            extra_env={"TALOS_TEST_APPLY_DELAY_S": "1", "TALOS_SKIP_SUBNET_CHECK": "1"},
        )
        out = p.stdout + p.stderr
        self.assertEqual(p.returncode, 0, out)
        self.assertIn("verified offline `--nofetch` bundle build succeeded", out)
        self.assertIn("confirmed static network on robot@10.12.34.11", out)
        with open(h["sudo_log"], encoding="utf-8") as f:
            sudo_calls = f.read()
        self.assertNotIn("confirm-network", sudo_calls, "confirm-network must not require sudo")
        self.assertNotIn("setup-build-host", sudo_calls, "setup-build-host must run in user session")
        # Privileged sudo calls NEVER execute scripts or read/write JSON under user-owned ~/.cache/talos.
        self.assertNotIn(".cache/talos", sudo_calls)
        self.assertNotIn("agent-", sudo_calls)
        self.assertNotIn("--request", sudo_calls)
        self.assertNotIn("--result", sudo_calls)
        talos_cache = os.path.join(h["remote_home"], ".cache", "talos")
        if os.path.isdir(talos_cache):
            cache_entries = []
            for root_d, _dirs, files in os.walk(talos_cache):
                for fn in files:
                    cache_entries.append(os.path.relpath(os.path.join(root_d, fn), talos_cache))
            self.assertFalse(any(e.startswith("agent-") or e.startswith("req-") or e.startswith("res-") or e.endswith("deploy.sh") for e in cache_entries), cache_entries)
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

        # 4. check --qualify syncs sibling talos checkout and runs mac_qualify.sh inside it
        #    (against the new static IP 10.12.34.11 now active on the host).
        q = self.run_cli(h, repo, "check", "--qualify")
        qout = q.stdout + q.stderr
        self.assertEqual(q.returncode, 0, qout)
        self.assertIn("qualify ok root=", qout)

    # REQ-OPS-56
    def test_enabled_robot_blocks_remote_build_and_unknown_enabled_requires_confirm(self):
        h = self._make_harness()
        srv_en = LoopbackStudio({
            "/telemetry.json": (200, {"age_ms": 5, "channels": {"hw/state/driver_station/enabled": {"value": 1}}}),
        })
        self.addCleanup(srv_en.close)

        repo, _ = self._make_repo(
            deploy_toml=(
                f'[robot]\nteam = 1234\n[main_processor]\naddress = "10.12.34.11"\nssh_user = "robot"\n'
                f'prefix = {json.dumps(h["remote_prefix"])}\nstudio_port = {srv_en.port}\n'
                f'[bundles]\ndefault = "//main_processor:robot_bundle"\n'
            ),
            layout="solo",
        )
        # Even --no-restart refuses remote-build on an enabled realtime host!
        blocked = self.run_cli(h, repo, "deploy", "--mode", "remote-build", "--no-restart")
        self.assertNotEqual(blocked.returncode, 0, blocked.stdout + blocked.stderr)
        self.assertIn("REFUSED", blocked.stdout + blocked.stderr)
        self.assertFalse(os.path.exists(h["bazel_log"]))

        # --enable-boot + --no-restart refuses immediately.
        bad = self.run_cli(h, repo, "deploy", "--enable-boot", "--no-restart")
        self.assertEqual(bad.returncode, 2)

        # UNKNOWN_ENABLED (studio_port = 0) refuses without --allow-unknown-enabled.
        repo_unk, _ = self._make_repo(
            deploy_toml=(
                f'[robot]\nteam = 1234\n[main_processor]\naddress = "10.12.34.11"\nssh_user = "robot"\n'
                f'prefix = {json.dumps(h["remote_prefix"])}\nstudio_port = 0\n'
                f'[bundles]\ndefault = "//main_processor:robot_bundle"\n'
            ),
            layout="solo",
        )
        unk = self.run_cli(h, repo_unk, "deploy", "--mode", "remote-build", "--no-warm-up")
        self.assertNotEqual(unk.returncode, 0, unk.stdout + unk.stderr)
        self.assertIn("enabled state unknown", unk.stdout + unk.stderr)
        self.assertIn("--allow-unknown-enabled", unk.stdout + unk.stderr)

        # Passing --allow-unknown-enabled proceeds past UNKNOWN_ENABLED cleanly.
        unk_ok = self.run_cli(h, repo_unk, "deploy", "--mode", "remote-build", "--no-restart", "--no-warm-up", "--allow-unknown-enabled")
        self.assertEqual(unk_ok.returncode, 0, unk_ok.stdout + unk_ok.stderr)

    # REQ-OPS-56
    def test_status_reports_protocol_mismatch_and_rollback_preserves_links_on_refusal(self):
        h = self._make_harness()
        old_sha, new_sha = "1" * 64, "2" * 64
        old_b = os.path.join(h["remote_prefix"], "bundles", "20260101_000000_1")
        new_b = os.path.join(h["remote_prefix"], "bundles", "20260102_000000_2")
        for b, sha in ((old_b, old_sha), (new_b, new_sha)):
            put(os.path.join(b, "run.sh"), "#!/usr/bin/env bash\nexit 0\n", 0o755)
            put(os.path.join(b, "bundle_manifest.toml"),
                f'bundle_version = 1\nconfig_path = "c.toml"\nconfig_sha256 = "{sha}"\n\n[studio]\nbridge = "studio/studio_bridge"\n')
        cur_link = os.path.join(h["remote_prefix"], "current")
        prev_link = os.path.join(h["remote_prefix"], "previous")
        os.symlink(new_b, cur_link)
        os.symlink(old_b, prev_link)

        srv_mm = LoopbackStudio({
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
        self.addCleanup(srv_mm.close)
        repo, _ = self._make_repo(
            deploy_toml=(
                f'[robot]\nteam = 1234\n[main_processor]\naddress = "10.12.34.11"\nssh_user = "robot"\n'
                f'prefix = {json.dumps(h["remote_prefix"])}\nstudio_port = {srv_mm.port}\n'
            ),
            layout="solo",
        )
        st = self.run_cli(h, repo, "status")
        out = st.stdout + st.stderr
        self.assertEqual(st.returncode, 0, out)
        self.assertIn("PROTOCOL MISMATCH", out)
        self.assertIn("./robot deploy --rio", out)

        # Rollback while enabled refuses BEFORE touching current/previous (even with --no-restart).
        for extra in ((), ("--no-restart",)):
            rb = self.run_cli(h, repo, "rollback", "--no-warm-up", *extra)
            self.assertNotEqual(rb.returncode, 0, rb.stdout + rb.stderr)
            self.assertEqual(os.readlink(cur_link), new_b)
            self.assertEqual(os.readlink(prev_link), old_b)

        # Rollback when boot service is not_loaded succeeds cleanly without timing out in verify-session.
        h_nl = self._make_harness(launchd_state="not_loaded")
        old_b2 = os.path.join(h_nl["remote_prefix"], "bundles", "20260101_000000_1")
        new_b2 = os.path.join(h_nl["remote_prefix"], "bundles", "20260102_000000_2")
        for b, sha in ((old_b2, old_sha), (new_b2, new_sha)):
            put(os.path.join(b, "run.sh"), "#!/usr/bin/env bash\nexit 0\n", 0o755)
            put(os.path.join(b, "bundle_manifest.toml"),
                f'bundle_version = 1\nconfig_path = "c.toml"\nconfig_sha256 = "{sha}"\n')
        os.symlink(new_b2, os.path.join(h_nl["remote_prefix"], "current"))
        os.symlink(old_b2, os.path.join(h_nl["remote_prefix"], "previous"))
        repo_nl, _ = self._make_repo(
            deploy_toml=f'[robot]\nteam = 1234\n[main_processor]\naddress = "10.12.34.11"\nssh_user = "robot"\nprefix = {json.dumps(h_nl["remote_prefix"])}\n',
            layout="solo",
        )
        rb_nl = self.run_cli(h_nl, repo_nl, "rollback", "--no-warm-up")
        self.assertEqual(rb_nl.returncode, 0, rb_nl.stdout + rb_nl.stderr)
        self.assertIn("not loaded yet", rb_nl.stdout + rb_nl.stderr)
        self.assertEqual(os.readlink(os.path.join(h_nl["remote_prefix"], "current")), old_b2)

    # REQ-OPS-56
    def test_verify_launcher_binary_and_controlmaster_cleanup_and_logs_fetch_clean(self):
        # Binary architecture guard catches cross-OS binaries.
        elf_p = os.path.join(self.tmp, "elf_bin")
        with open(elf_p, "wb") as f:
            f.write(make_elf_x86_64())
        robot_workspace.verify_launcher_binary(elf_p, "Linux", "x86_64")
        with self.assertRaises(RuntimeError):
            robot_workspace.verify_launcher_binary(elf_p, "Darwin", "arm64")

        # SshSession cleans up its private ControlMaster socket dir on exit.
        sess = robot_transport.SshSession("robot@10.12.34.11", dry_run=True)
        ctl_dir = sess._ctl_dir
        self.assertTrue(os.path.isdir(ctl_dir))
        sess.close()
        self.assertFalse(os.path.exists(ctl_dir))

        # check_git_clean ignores only freshly updated deploy.toml while still refusing other dirty files.
        repo_dirty, _ = self._make_repo(deploy_toml='[robot]\nteam = 1234\n', layout="solo")
        put(os.path.join(repo_dirty, "deploy.toml"), '[robot]\nteam = 1234\n[main_processor]\nssh_user = "robot"\n')
        robot_workspace.check_git_clean(repo_dirty, allow_dirty=False, ignore_paths={"deploy.toml"})
        put(os.path.join(repo_dirty, "other.txt"), "dirty\n")
        with self.assertRaises(RuntimeError):
            robot_workspace.check_git_clean(repo_dirty, allow_dirty=False, ignore_paths={"deploy.toml"})

        # logs, fetch (with BUILD_WORKING_DIRECTORY resolution), dry-run auto mode, and clean end-to-end.
        h = self._make_harness()
        put(os.path.join(h["remote_prefix"], "logs", "sess_01", "manifest.json"),
            json.dumps({"session_id": "sess_01", "start_wall_ns": 1700000000000000000,
                        "config_path": "c.toml", "config_sha256": "a" * 64, "nodes": []}))
        put(os.path.join(h["remote_home"], ".cache", "talos-remote-build", "junk.dat"), "x" * 1024)
        repo, _ = self._make_repo(
            deploy_toml=f'[robot]\nteam = 1234\n[main_processor]\naddress = "10.12.34.11"\nssh_user = "robot"\nprefix = {json.dumps(h["remote_prefix"])}\n[bundles]\ndefault = "//main_processor:robot_bundle"\n',
            layout="solo",
        )
        dr = self.run_cli(h, repo, "deploy", "--dry-run")
        self.assertEqual(dr.returncode, 0, dr.stdout + dr.stderr)
        self.assertIn("auto (push if remote matches", dr.stdout)

        lg = self.run_cli(h, repo, "logs")
        self.assertEqual(lg.returncode, 0, lg.stdout + lg.stderr)
        self.assertIn("sess_01", lg.stdout)

        bwd = os.path.join(self.tmp, "caller_cwd")
        other_cwd = os.path.join(self.tmp, "runfiles_cwd")
        os.makedirs(bwd, exist_ok=True)
        os.makedirs(other_cwd, exist_ok=True)
        ft = self.run_cli(h, repo, "fetch", "./fetched", extra_env={"BUILD_WORKING_DIRECTORY": bwd}, cwd=other_cwd)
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
            src = f.read()
        ast.parse(src, filename=self.robot_py, feature_version=(3, 9))

        cli_dir = os.path.join(os.path.dirname(os.path.realpath(self.robot_py)), "robot_cli")
        cli_files = sorted(fn for fn in os.listdir(cli_dir) if fn.endswith(".py"))
        self.assertGreaterEqual(len(cli_files), 7, cli_files)
        for fn in cli_files:
            path = os.path.join(cli_dir, fn)
            with open(path, encoding="utf-8") as f:
                ast.parse(f.read(), filename=path, feature_version=(3, 9))

    # REQ-OPS-56
    def test_sudo_stdin_framing_interactive_sudo_s_and_password_redaction(self):
        # Privileged calls refuse tty_if_interactive.
        with robot_transport.SshSession("robot@10.12.34.11", dry_run=True) as sess:
            with self.assertRaises(ValueError):
                sess.call_agent("apply", {}, use_sudo=True, tty_if_interactive=True)

        # Interactive sudo -S -p "" probes python3 directly (not `true`), feeds password + framed
        # payload over stdin (never in argv), executes cleanly through stub sudo -S, and redacts
        # any password echoed on stderr.
        h = self._make_harness()
        secret_pw = "s3cr3t-pit-pass!"
        seen_cmds = []
        seen_probes = []

        def fake_run_const(self_sess, argv, **kwargs):
            if argv[:2] == ["sudo", "-n"]:
                seen_probes.append(argv)
                return subprocess.CompletedProcess(argv, 1, b"", b"sudo: a password is required\n")
            return orig_run_const(self_sess, argv, **kwargs)

        orig_run_const = robot_transport.SshSession.run_const
        orig_subproc_run = subprocess.run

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
                    "prefix": h["remote_prefix"],
                    "user": "robot",
                    "studio_port": 0,
                }, use_sudo=True, timeout=30.0)
        self.assertIsInstance(res, dict)
        self.assertIn("items", res, res)
        self.assertTrue(any(p[2:] == [h["env"]["TALOS_REMOTE_PYTHON3"], "-I", "-c", "pass"] for p in seen_probes), seen_probes)
        self.assertTrue(any("sudo -S -p ''" in " ".join(c) and " -I -c " in " ".join(c) for c in seen_cmds), seen_cmds)
        self.assertFalse(any(secret_pw in " ".join(c) for c in seen_cmds), "sudo password must never appear in argv")

        # Ctrl-D (EOFError) at sudo password prompt converts to a clean RuntimeError.
        with mock.patch.dict(os.environ, h["env"], clear=True), \
             mock.patch.object(sys.stdin, "isatty", return_value=True), \
             mock.patch.object(getpass, "getpass", side_effect=EOFError), \
             mock.patch.object(robot_transport.SshSession, "run_const", fake_run_const):
            with robot_transport.SshSession("robot@10.12.34.11") as sess:
                with self.assertRaises(RuntimeError) as cm:
                    sess.call_agent("probe", {"prefix": h["remote_prefix"]}, use_sudo=True, timeout=30.0)
                self.assertIn("cancelled (EOF)", str(cm.exception))

        # When sudo -S fails and echoes the password in stderr, call_agent redacts it completely.
        fail_proc = subprocess.CompletedProcess(["ssh"], 1, b"", f"bad auth: {secret_pw}\n".encode("utf-8"))
        with mock.patch.dict(os.environ, h["env"], clear=True), \
             mock.patch.object(sys.stdin, "isatty", return_value=True), \
             mock.patch.object(getpass, "getpass", return_value=secret_pw), \
             mock.patch.object(robot_transport.SshSession, "run_const", fake_run_const), \
             mock.patch.object(subprocess, "run", return_value=fail_proc):
            with robot_transport.SshSession("robot@10.12.34.11") as sess:
                err_res = sess.call_agent("probe", {"prefix": h["remote_prefix"]}, use_sudo=True, timeout=30.0)
        self.assertFalse(err_res["ok"])
        self.assertNotIn(secret_pw, err_res["error"])
        self.assertIn("<redacted>", err_res["error"])

        # Interactive user-session TTY path (use_sudo=False, tty_if_interactive=True, isatty=True)
        # runs setup-build-host and qualify via `ssh -tt` without staging remote_agent.py, and
        # rejects leading-dash talos_rel.
        put(
            os.path.join(h["remote_home"], ".cache", "talos-remote-build", "talos", "tools", "mac_qualify.sh"),
            "#!/bin/sh\necho interactive_qualify_ok\n",
            0o755,
        )
        tty_cmds = []

        def spy_tty_run(cmd, *args, **kwargs):
            tty_cmds.append(cmd)
            return orig_subproc_run(cmd, *args, **kwargs)

        with mock.patch.dict(os.environ, h["env"], clear=True), \
             mock.patch.object(sys.stdin, "isatty", return_value=True), \
             mock.patch.object(subprocess, "run", side_effect=spy_tty_run):
            with robot_transport.SshSession("robot@10.12.34.11") as sess:
                q_tty = sess.call_agent(
                    "qualify",
                    {"talos_rel": ".cache/talos-remote-build/talos"},
                    use_sudo=False,
                    tty_if_interactive=True,
                    timeout=30.0,
                )
                self.assertTrue(q_tty["ok"], q_tty)
                with self.assertRaises(ValueError):
                    sess.call_agent(
                        "qualify",
                        {"talos_rel": "-bad/talos"},
                        use_sudo=False,
                        tty_if_interactive=True,
                        timeout=30.0,
                    )
                s_tty = sess.call_agent(
                    "setup-build-host",
                    {},
                    use_sudo=False,
                    need_setup_sh=True,
                    tty_if_interactive=True,
                    timeout=30.0,
                )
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
        # Drop rogue json.py and subprocess.py in the remote user's $HOME (SSH cwd) AND PYTHONPATH.
        put(os.path.join(h["remote_home"], "json.py"), rogue_code)
        put(os.path.join(h["remote_home"], "subprocess.py"), rogue_code)
        put(os.path.join(evil_pypath, "json.py"), rogue_code)

        # Control check: without -I, Python launched in remote_home + PYTHONPATH IS hijacked.
        ctrl_env = dict(h["env"], PYTHONPATH=evil_pypath)
        ctrl = subprocess.run(
            [h["env"]["TALOS_REMOTE_PYTHON3"], "-c", "import json"],
            cwd=h["remote_home"],
            env=ctrl_env,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            timeout=15,
        )
        self.assertEqual(ctrl.returncode, 99)
        self.assertTrue(os.path.exists(marker))
        os.unlink(marker)

        # 1. Direct privileged call_agent (sudo -n python3 -I -c ...) ignores rogue cwd & PYTHONPATH.
        with mock.patch.dict(os.environ, ctrl_env, clear=True):
            with robot_transport.SshSession("robot@10.12.34.11") as sess:
                res = sess.call_agent("probe", {
                    "prefix": h["remote_prefix"],
                    "user": "robot",
                    "studio_port": 0,
                }, use_sudo=True, timeout=30.0)
        self.assertIsInstance(res, dict)
        self.assertIn("items", res, res)
        self.assertFalse(os.path.exists(marker), "rogue json.py/subprocess.py hijacked sudo python3")
        with open(h["sudo_log"], encoding="utf-8") as f:
            sudo_calls = f.read()
        self.assertIn(" -I -c ", sudo_calls)

        # 2. Full CLI run (`robot status`) with rogue remote_home (remote SSH cwd) succeeds unhijacked.
        repo, _ = self._make_repo(
            deploy_toml=(
                f'[robot]\nteam = 1234\n[main_processor]\naddress = "10.12.34.11"\nssh_user = "robot"\n'
                f'prefix = {json.dumps(h["remote_prefix"])}\nstudio_port = 0\n'
            ),
            layout="solo",
        )
        st = self.run_cli(h, repo, "status")
        self.assertEqual(st.returncode, 0, st.stdout + st.stderr)
        self.assertFalse(os.path.exists(marker), "rogue json.py/subprocess.py hijacked CLI remote python3")


if __name__ == "__main__":
    unittest.main(testLoader=bazel_test_loader())
