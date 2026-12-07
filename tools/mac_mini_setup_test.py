"""Unit tests for tools/mac_mini_setup.sh validation, audit, dry-run, and apply.

Runs the real tools/mac_mini_setup.sh (and its delegated tools/deploy.sh
boot-check) against stubbed macOS system binaries on PATH so nothing touches
the host and every check runs identically on Linux and macOS.
"""

import json
import os
import shlex
import shutil
import subprocess
import tempfile
import unittest

from python.runfiles import runfiles
from tools.sharded_test_loader import bazel_test_loader


def put(path, text, mode=None):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        f.write(text)
    if mode is not None:
        os.chmod(path, mode)


class MacMiniSetupTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rf = runfiles.Create()
        cls.script = rf.Rlocation("_main/tools/mac_mini_setup.sh")
        cls.deploy = rf.Rlocation("_main/tools/deploy.sh")
        cls.setup = rf.Rlocation("_main/tools/setup.sh")

    def setUp(self):
        tmp = tempfile.TemporaryDirectory(ignore_cleanup_errors=True)
        self.addCleanup(tmp.cleanup)
        self.tmp = os.path.realpath(tmp.name)

    def _make_stub_env(self, overrides=None, stateful=False):
        """Build a stubbed macOS host environment on PATH.

        Returns (env, script_path, sudo_log, prefix_dir).
        """
        case_dir = tempfile.mkdtemp(dir=self.tmp)
        bin_dir = os.path.join(case_dir, "bin")
        home_dir = os.path.join(case_dir, "home")
        prefix_dir = os.path.join(case_dir, "opt_talos")
        state_path = os.path.join(case_dir, "host_state.json")
        sudo_log = os.path.join(case_dir, "sudo.log")
        os.makedirs(bin_dir, exist_ok=True)
        os.makedirs(os.path.join(home_dir, ".ssh"), exist_ok=True)
        put(os.path.join(home_dir, ".ssh", "authorized_keys"), "ssh-ed25519 AAAA test@pit\n")

        state = {
            "os": "Darwin",
            "arch": "arm64",
            "macos_ver": "26.3",
            "free_kib": 180 * 1048576,
            "clt": "/Library/Developer/CommandLineTools",
            "boot_python_ok": True,
            "filevault": "FileVault is Off.",
            "accounts": ["robot"],
            "pmset": {
                "autorestart": "1",
                "sleep": "0",
                "displaysleep": "0",
                "disksleep": "0",
                "powernap": "0",
                "standby": "0",
                "womp": "0",
                "tcpkeepalive": "0",
                "ttyskeepawake": "1",
                "powermode": "0",
            },
            "su": {
                "AutomaticCheckEnabled": "0",
                "AutomaticDownload": "0",
                "AutomaticallyInstallMacOSUpdates": "0",
                "ConfigDataInstall": "0",
                "CriticalUpdateInstall": "0",
                "SplatEnabled": "0",
            },
            "spotlight": "Indexing disabled.",
            "tm_autobackup": "0",
            "tm_snapshots": [],
            "appnap": "1",
            "crash_dialog": "none",
            "sshd_enabled": True,
            "wifi_power": "Off",
            "bt_power": "Off",
            "firewall": "Firewall is disabled. (State = 0)",
            "services": ["Ethernet", "Wi-Fi"],
            "eth_manual": True,
            "eth_ip": "10.12.34.11",
            "eth_mask": "255.255.255.0",
            "eth_router": "10.12.34.1",
            "hostname": "robot-mini",
            "launchd_robot": False,
            "create_prefix": True,
            "has_blueutil": True,
        }
        if overrides:
            for k, v in overrides.items():
                if isinstance(v, dict) and isinstance(state.get(k), dict):
                    state[k].update(v)
                else:
                    state[k] = v

        if state["create_prefix"]:
            for sub in ("", "bundles", "logs"):
                os.makedirs(os.path.join(prefix_dir, sub), exist_ok=True)

        with open(state_path, "w", encoding="utf-8") as f:
            json.dump(state, f)

        real_python = shutil.which("python3")
        real_install = shutil.which("install")
        # Copy the scripts into a temp tools dir so SCRIPT_DIR resolves deploy.sh & setup.sh.
        tools_dir = os.path.join(case_dir, "tools")
        os.makedirs(tools_dir, exist_ok=True)
        shutil.copy2(self.script, os.path.join(tools_dir, "mac_mini_setup.sh"))
        shutil.copy2(self.deploy, os.path.join(tools_dir, "deploy.sh"))
        # Stub setup.sh cleanly so --dev-build-host checks delegation without Homebrew.
        put(
            os.path.join(tools_dir, "setup.sh"),
            f"""#!/usr/bin/env bash
printf 'setup.sh %s\\n' "$*" >> {shlex.quote(sudo_log)}
exit 0
""",
            0o755,
        )

        boot_py = os.path.join(case_dir, "boot_python3")
        fw_bin = os.path.join(case_dir, "socketfilterfw")

        if not stateful:
            # Fast pure-shell stubs for read-only / dry-run cases (avoids ~25
            # Python startups per invocation so tests stay well under 2 s).
            put(
                os.path.join(bin_dir, "uname"),
                f'#!/bin/sh\n'
                f'if [ "$1" = -s ]; then echo {shlex.quote(state["os"])}; exit 0; fi\n'
                f'if [ "$1" = -m ]; then echo {shlex.quote(state["arch"])}; exit 0; fi\n'
                f'echo {shlex.quote(state["os"] + " " + state["arch"])}\n',
                0o755,
            )
            put(os.path.join(bin_dir, "sw_vers"), f'#!/bin/sh\necho {shlex.quote(state["macos_ver"])}\n', 0o755)
            put(
                os.path.join(bin_dir, "df"),
                f'#!/bin/sh\necho "Filesystem 1024-blocks Used Available Capacity Mounted on"\n'
                f'echo "/dev/disk3s1 250000000 50000000 {state["free_kib"]} 20% /"\n',
                0o755,
            )
            put(
                os.path.join(bin_dir, "xcode-select"),
                f'#!/bin/sh\n' + (f'echo {shlex.quote(state["clt"])}\n' if state["clt"] else 'exit 2\n'),
                0o755,
            )
            put(
                boot_py,
                '#!/bin/sh\n' + ('echo "Python 3.9.6"\n' if state["boot_python_ok"] else 'exit 1\n'),
                0o755,
            )
            first_acct = state["accounts"][0] if state["accounts"] else "robot"
            acct_cases = "|".join(shlex.quote(a) for a in state["accounts"]) or "''"
            put(
                os.path.join(bin_dir, "id"),
                f'#!/bin/sh\n'
                f'case "$1" in\n'
                f'  -un) echo {shlex.quote(first_acct)} ;;\n'
                f'  -gn) echo staff ;;\n'
                f'  -u) u="${{2:-{first_acct}}}"; case "$u" in {acct_cases}) echo 501 ;; *) exit 1 ;; esac ;;\n'
                f'  *) echo 501 ;;\n'
                f'esac\n',
                0o755,
            )
            dscl_lines = "\\n".join(f"{a} {501 + i}" for i, a in enumerate(state["accounts"]))
            put(
                os.path.join(bin_dir, "dscl"),
                f'#!/bin/sh\n'
                f'case "$*" in\n'
                f'  *"list"*) printf "{dscl_lines}\\n" ;;\n'
                f'  *"NFSHomeDirectory"*) echo "NFSHomeDirectory: {home_dir}" ;;\n'
                f'esac\n',
                0o755,
            )
            put(os.path.join(bin_dir, "fdesetup"), f'#!/bin/sh\necho {shlex.quote(state["filevault"])}\n', 0o755)
            pm_lines = "\\n".join(f" {k} {v}" for k, v in state["pmset"].items())
            put(
                os.path.join(bin_dir, "pmset"),
                f'#!/bin/sh\n'
                f'if [ "$1" = -g ]; then printf "System-wide power settings:\\nCurrently in use:\\n{pm_lines}\\n"; fi\n',
                0o755,
            )
            def_cases = []
            for k, v in state["su"].items():
                if v is not None:
                    def_cases.append(f'  *SoftwareUpdate*:{k}) echo {shlex.quote(v)} ;;')
            if state["tm_autobackup"] is not None:
                def_cases.append(f'  *TimeMachine*:AutoBackup) echo {shlex.quote(state["tm_autobackup"])} ;;')
            if state["appnap"] is not None:
                def_cases.append(f'  *:NSAppSleepDisabled) echo {shlex.quote(state["appnap"])} ;;')
            if state["crash_dialog"] is not None:
                def_cases.append(f'  *:DialogType) echo {shlex.quote(state["crash_dialog"])} ;;')
            put(
                os.path.join(bin_dir, "defaults"),
                "#!/bin/sh\n"
                'if [ "$1" = read ]; then\n'
                '  case "$2:$3" in\n'
                + "\n".join(def_cases)
                + "\n  *) exit 1 ;;\n  esac\nfi\n",
                0o755,
            )
            put(
                os.path.join(bin_dir, "mdutil"),
                f'#!/bin/sh\nprintf "/:\\n\\t%s\\n" {shlex.quote(state["spotlight"])}\n',
                0o755,
            )
            snap_lines = "\\n".join(state["tm_snapshots"])
            put(
                os.path.join(bin_dir, "tmutil"),
                f'#!/bin/sh\nif [ "$1" = listlocalsnapshots ]; then\n'
                f'  echo "Snapshots for volume group containing disk /:"\n'
                + (f'  printf "{snap_lines}\\n"\n' if snap_lines else "")
                + 'fi\n',
                0o755,
            )
            put(
                os.path.join(bin_dir, "launchctl"),
                '#!/bin/sh\n'
                'if [ "$1" = print ] && [ "$2" = system/com.openssh.sshd ]; then\n'
                + ('  echo "system/com.openssh.sshd = { state = not running }"; exit 0\n'
                   if state["sshd_enabled"] else '  exit 113\n')
                + 'fi\n'
                'if [ "$1" = print ] && [ "$2" = system/org.talos.robot ]; then\n'
                + ('  echo "system/org.talos.robot = { state = running }"; exit 0\n'
                   if state["launchd_robot"] else '  exit 113\n')
                + 'fi\nexit 0\n',
                0o755,
            )
            put(os.path.join(bin_dir, "systemsetup"), "#!/bin/sh\nexit 0\n", 0o755)
            svc_lines = "\\n".join(state["services"])
            eth_hdr = "Manual Configuration" if state["eth_manual"] else "DHCP Configuration"
            put(
                os.path.join(bin_dir, "networksetup"),
                f'#!/bin/sh\n'
                f'case "$1" in\n'
                f'  -listallhardwareports) printf "Hardware Port: Ethernet\\nDevice: en0\\n\\nHardware Port: Wi-Fi\\nDevice: en1\\n" ;;\n'
                f'  -listallnetworkservices) printf "An asterisk (*) denotes that a network service is disabled.\\n{svc_lines}\\n" ;;\n'
                f'  -getairportpower) echo "Wi-Fi Power ($2): {state["wifi_power"]}" ;;\n'
                f'  -getinfo) printf "{eth_hdr}\\nIP address: {state["eth_ip"]}\\nSubnet mask: {state["eth_mask"]}\\nRouter: {state["eth_router"]}\\n" ;;\n'
                f'esac\n',
                0o755,
            )
            put(os.path.join(bin_dir, "scutil"), f'#!/bin/sh\necho {shlex.quote(state["hostname"])}\n', 0o755)
            if state["has_blueutil"]:
                put(
                    os.path.join(bin_dir, "blueutil"),
                    f'#!/bin/sh\necho {"0" if state["bt_power"] == "Off" else "1"}\n',
                    0o755,
                )
            put(
                os.path.join(bin_dir, "system_profiler"),
                f'#!/bin/sh\n'
                f'case "$*" in\n'
                f'  *SPBluetoothDataType*) printf "Bluetooth:\\n          State: {state["bt_power"]}\\n" ;;\n'
                f'  *SPCameraDataType*) printf "Camera:\\n    Global Shutter Cam:\\n      Model ID: UVC\\n      Unique ID: 0x1234\\n" ;;\n'
                f'esac\n',
                0o755,
            )
            put(fw_bin, f'#!/bin/sh\necho {shlex.quote(state["firewall"])}\n', 0o755)
        else:
            # Stateful Python helper for full --apply convergence tests.
            helper = os.path.join(case_dir, "stub_host.py")
            put(
                helper,
                f"""import json, os, sys

STATE_PATH = {state_path!r}
STATEFUL = {stateful!r}
HOME_DIR = {home_dir!r}

def load():
    with open(STATE_PATH, encoding="utf-8") as f:
        return json.load(f)

def save(st):
    if STATEFUL:
        with open(STATE_PATH, "w", encoding="utf-8") as f:
            json.dump(st, f)

cmd = sys.argv[1]
args = sys.argv[2:]
st = load()

if cmd == "uname":
    if args == ["-s"]:
        print(st["os"])
    elif args == ["-m"]:
        print(st["arch"])
    else:
        print(st["os"], st["arch"])
elif cmd == "sw_vers":
    print(st["macos_ver"])
elif cmd == "df":
    print("Filesystem 1024-blocks Used Available Capacity Mounted on")
    print(f"/dev/disk3s1 250000000 50000000 {{st['free_kib']}} 20% /")
elif cmd == "xcode-select":
    if st["clt"]:
        print(st["clt"])
    else:
        sys.exit(2)
elif cmd == "boot_python3":
    if st["boot_python_ok"]:
        print("Python 3.9.6")
    else:
        sys.exit(1)
elif cmd == "id":
    if args == ["-un"]:
        print(st["accounts"][0] if st["accounts"] else "robot")
    elif args[:1] == ["-gn"]:
        print("staff")
    elif args[:1] == ["-u"]:
        u = args[1] if len(args) > 1 else st["accounts"][0]
        if u in st["accounts"]:
            print("501")
        else:
            sys.exit(1)
    else:
        print("501")
elif cmd == "dscl":
    if "list" in args:
        for i, acc in enumerate(st["accounts"], 501):
            print(f"{{acc}} {{i}}")
    elif "-read" in args and "NFSHomeDirectory" in args:
        print(f"NFSHomeDirectory: {{HOME_DIR}}")
elif cmd == "fdesetup":
    print(st["filevault"])
elif cmd == "pmset":
    if args == ["-g"]:
        print("System-wide power settings:")
        print("Currently in use:")
        for k, v in st["pmset"].items():
            print(f" {{k}} {{v}}")
    elif args[:1] == ["-a"]:
        i = 1
        while i + 1 < len(args):
            k, v = args[i], args[i + 1]
            if k == "lowpowermode":
                st["pmset"]["powermode"] = "0" if v == "0" else "1"
            else:
                st["pmset"][k] = v
            i += 2
        save(st)
elif cmd == "defaults":
    if args[:1] == ["read"]:
        domain, key = args[1], args[2]
        if "SoftwareUpdate" in domain:
            val = st["su"].get(key)
        elif "TimeMachine" in domain:
            val = st["tm_autobackup"]
        elif key == "NSAppSleepDisabled":
            val = st["appnap"]
        elif key == "DialogType":
            val = st["crash_dialog"]
        else:
            val = None
        if val is None:
            sys.exit(1)
        print(val)
    elif args[:1] == ["write"]:
        domain, key = args[1], args[2]
        val = args[-1]
        if val == "false":
            val = "0"
        elif val == "true":
            val = "1"
        if "SoftwareUpdate" in domain:
            st["su"][key] = val
        elif key == "NSAppSleepDisabled":
            st["appnap"] = val
        elif key == "DialogType":
            st["crash_dialog"] = val
        save(st)
elif cmd == "mdutil":
    if args[:1] == ["-s"]:
        print("/:")
        print("\\t" + st["spotlight"])
    elif "-i" in args and "off" in args:
        st["spotlight"] = "Indexing disabled."
        save(st)
elif cmd == "tmutil":
    if args[:1] == ["listlocalsnapshots"]:
        print("Snapshots for volume group containing disk /:")
        for s in st["tm_snapshots"]:
            print(s)
    elif args[:1] == ["disable"]:
        st["tm_autobackup"] = "0"
        save(st)
elif cmd == "launchctl":
    if args == ["print", "system/com.openssh.sshd"]:
        if st["sshd_enabled"]:
            print("system/com.openssh.sshd = {{ state = not running }}")
        else:
            sys.exit(113)
    elif args == ["print", "system/org.talos.robot"]:
        if st["launchd_robot"]:
            print("system/org.talos.robot = {{ state = running }}")
        else:
            sys.exit(113)
elif cmd == "systemsetup":
    if args == ["-setremotelogin", "on"]:
        st["sshd_enabled"] = True
        save(st)
elif cmd == "networksetup":
    if args == ["-listallhardwareports"]:
        print("Hardware Port: Ethernet\\nDevice: en0\\n")
        print("Hardware Port: Wi-Fi\\nDevice: en1\\n")
    elif args == ["-listallnetworkservices"]:
        print("An asterisk (*) denotes that a network service is disabled.")
        for s in st["services"]:
            print(s)
    elif args[:1] == ["-getairportpower"]:
        print(f"Wi-Fi Power ({{args[1]}}): {{st['wifi_power']}}")
    elif args[:1] == ["-setairportpower"]:
        st["wifi_power"] = "Off" if args[2].lower() == "off" else "On"
        save(st)
    elif args[:1] == ["-getinfo"]:
        print("Manual Configuration" if st["eth_manual"] else "DHCP Configuration")
        print(f"IP address: {{st['eth_ip']}}")
        print(f"Subnet mask: {{st['eth_mask']}}")
        print(f"Router: {{st['eth_router']}}")
    elif args[:1] == ["-setmanual"]:
        st["eth_manual"] = True
        st["eth_ip"], st["eth_mask"], st["eth_router"] = args[2], args[3], args[4]
        save(st)
elif cmd == "scutil":
    if args[:1] == ["--get"]:
        print(st["hostname"])
    elif args[:1] == ["--set"]:
        st["hostname"] = args[2]
        save(st)
elif cmd == "blueutil":
    if args == ["--power"]:
        print("0" if st["bt_power"] == "Off" else "1")
    elif args[:1] == ["--power"]:
        st["bt_power"] = "Off" if args[1] == "0" else "On"
        save(st)
elif cmd == "system_profiler":
    if "SPBluetoothDataType" in args:
        print(f"Bluetooth:\\n          State: {{st['bt_power']}}")
    elif "SPCameraDataType" in args:
        print("Camera:\\n    Global Shutter Cam:\\n      Model ID: UVC\\n      Unique ID: 0x1234")
elif cmd == "socketfilterfw":
    print(st["firewall"])
""",
            )
            stubs = [
                "uname", "sw_vers", "df", "xcode-select", "id", "dscl", "fdesetup",
                "pmset", "defaults", "mdutil", "tmutil", "launchctl", "systemsetup",
                "networksetup", "scutil", "system_profiler",
            ]
            if state["has_blueutil"]:
                stubs.append("blueutil")
            for name in stubs:
                put(
                    os.path.join(bin_dir, name),
                    f'#!/bin/sh\nexec {shlex.quote(real_python)} {shlex.quote(helper)} {shlex.quote(name)} "$@"\n',
                    0o755,
                )
            put(
                boot_py,
                f'#!/bin/sh\nexec {shlex.quote(real_python)} {shlex.quote(helper)} boot_python3 "$@"\n',
                0o755,
            )
            put(
                fw_bin,
                f'#!/bin/sh\nexec {shlex.quote(real_python)} {shlex.quote(helper)} socketfilterfw "$@"\n',
                0o755,
            )

        # Stub sudo: logs every call, strips -H/-u/-o/-g for unprivileged execution,
        # and executes the stubbed binary or real install.
        put(
            os.path.join(bin_dir, "sudo"),
            f"""#!/usr/bin/env bash
printf '%s\\n' "$*" >> {shlex.quote(sudo_log)}
while [ $# -gt 0 ]; do
  case "$1" in
    -H) shift ;;
    -u) shift 2 ;;
    *) break ;;
  esac
done
cmd="$1"
shift
if [ "$cmd" = "install" ]; then
  args=()
  while [ $# -gt 0 ]; do
    case "$1" in
      -o|-g) shift 2 ;;
      *) args+=("$1"); shift ;;
    esac
  done
  exec {shlex.quote(real_install)} "${{args[@]}}"
fi
exec "$cmd" "$@"
""",
            0o755,
        )

        env = os.environ.copy()
        env["PATH"] = bin_dir + ":" + env.get("PATH", "")
        env["HOME"] = home_dir
        env["TALOS_BOOT_PYTHON3"] = boot_py
        env["TALOS_SOCKETFILTERFW"] = fw_bin
        return env, os.path.join(tools_dir, "mac_mini_setup.sh"), sudo_log, prefix_dir

    def run_setup(self, script_path, *args, env=None):
        return subprocess.run(
            ["bash", script_path, *args],
            env=env,
            capture_output=True,
            text=True,
            timeout=60,
        )

    def test_syntax_and_refuses_non_darwin(self):
        syn = subprocess.run(["bash", "-n", self.script], capture_output=True, text=True)
        self.assertEqual(syn.returncode, 0, syn.stderr)

        env, script, _, prefix = self._make_stub_env({"os": "Linux"})
        proc = self.run_setup(script, "--check", "--prefix", prefix, env=env)
        self.assertEqual(proc.returncode, 2)
        self.assertIn("macOS hosts only", proc.stderr)

    def test_rejects_invalid_arguments_fail_closed(self):
        env, script, sudo_log, prefix = self._make_stub_env()
        bad_invocations = [
            (),
            ("--check", "--apply"),
            ("--check", "--dry-run"),
            ("--check", "--enable-boot"),
            ("--check", "--prefix", "relative/path"),
            ("--check", "--prefix", "/opt/../etc"),
            ("--check", "--prefix", "/opt/talos$HOME"),
            ("--check", "--prefix", "/opt/talos;id"),
            ("--check", "--prefix", "/opt/talos`id`"),
            ("--check", "--prefix", "/opt/talos|id"),
            ("--check", "--user", "root"),
            ("--check", "--user", "Root"),
            ("--check", "--user", "-bad"),
            ("--check", "--team", "0"),
            ("--check", "--team", "0123"),
            ("--check", "--team", "25600"),
            ("--check", "--team", "1234", "--ip", "10.12.34.11"),
            ("--check", "--host-octet", "11"),
            ("--check", "--team", "1234", "--host-octet", "2"),
            ("--check", "--team", "1234", "--host-octet", "255"),
            ("--check", "--ip", "127.0.0.1"),
            ("--check", "--ip", "0.0.0.1"),
            ("--check", "--ip", "224.0.0.1"),
            ("--check", "--ip", "10.12.34.01"),
            ("--check", "--ip", "10.12.34.11."),
            ("--check", "--ip", "10.12.34.11", "--mask", "255.0.255.0"),
            ("--check", "--ip", "10.12.34.11", "--mask", "255.255.255.255"),
            ("--check", "--mask", "255.255.255.0"),
            ("--check", "--router", "10.12.34.1"),
            ("--check", "--hostname", "-bad"),
            ("--check", "--hostname", "bad.local"),
            ("--check", "--hostname", "a" * 64),
            ("--check", "--interface", "-Ethernet"),
            ("--check", "--interface", "Ethernet;id"),
            ("--check", "--min-free-gib", "0"),
            ("--check", "--unknown-flag"),
        ]
        for args in bad_invocations:
            with self.subTest(args=args):
                proc = self.run_setup(script, *args, env=env)
                self.assertEqual(proc.returncode, 2, proc.stdout + proc.stderr)
        self.assertFalse(os.path.exists(sudo_log))

    # REQ-DEV-12
    def test_check_passes_clean_host_without_sudo(self):
        env, script, sudo_log, prefix = self._make_stub_env()
        proc = self.run_setup(
            script,
            "--check",
            "--prefix", prefix,
            "--user", "robot",
            "--team", "1234",
            "--hostname", "robot-mini",
            "--competition-radios-off",
            "--dev-build-host",
            "--cameras",
            env=env,
        )
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
        self.assertIn("PASS: all required checks passed", proc.stdout)
        self.assertIn("10.12.34.11 / 255.255.255.0 gw 10.12.34.1", proc.stdout)
        self.assertIn("Global Shutter Cam", proc.stdout)
        # Check mode never calls sudo (setup.sh stub logs to sudo_log only for setup.sh).
        if os.path.exists(sudo_log):
            with open(sudo_log, encoding="utf-8") as f:
                logged = f.read()
            self.assertEqual(logged.strip(), "setup.sh --check --no-rio --no-studio --no-lint")

    def test_check_fails_on_competition_blockers(self):
        cases = [
            ("filevault_on", {"filevault": "FileVault is On."}, [], "FileVault"),
            ("pmset_powernap", {"pmset": {"powernap": "1"}}, [], "pmset powernap"),
            ("low_power_mode", {"pmset": {"powermode": "1"}}, [], "Low Power Mode"),
            ("auto_update", {"su": {"AutomaticallyInstallMacOSUpdates": "1"}}, [], "AutomaticallyInstallMacOSUpdates"),
            ("splat_on", {"su": {"SplatEnabled": "1"}}, [], "SplatEnabled"),
            ("sshd_off", {"sshd_enabled": False}, [], "com.openssh.sshd"),
            ("disk_full", {"free_kib": 5 * 1048576}, [], "only 5 GiB free"),
            ("wifi_on_strict", {"wifi_power": "On"}, ["--competition-radios-off"], "Wi-Fi (en1) is On"),
            ("wifi_unknown_strict", {"wifi_power": "ERROR"}, ["--competition-radios-off"], "could not confirm Wi-Fi"),
            ("bt_on_strict", {"bt_power": "On"}, ["--competition-radios-off"], "Bluetooth is On"),
            ("bt_unknown_strict", {"bt_power": "Unknown", "has_blueutil": False}, ["--competition-radios-off"], "could not confirm Bluetooth is Off"),
            ("dhcp_when_team", {"eth_manual": False}, ["--team", "1234"], "want static 10.12.34.11"),
            ("wrong_hostname", {"hostname": "Mac-mini"}, ["--hostname", "robot-mini"], "want 'robot-mini'"),
            ("missing_prefix", {"create_prefix": False}, [], "directory missing"),
        ]
        for label, overrides, extra_args, expected in cases:
            with self.subTest(case=label):
                env, script, _, prefix = self._make_stub_env(overrides)
                proc = self.run_setup(
                    script, "--check", "--prefix", prefix, "--user", "robot", *extra_args, env=env
                )
                out = proc.stdout + proc.stderr
                self.assertEqual(proc.returncode, 1, out)
                self.assertIn(expected, out)

    def test_check_warns_non_fatal_on_shop_radios_and_multi_account(self):
        env, script, _, prefix = self._make_stub_env({
            "wifi_power": "On",
            "bt_power": "On",
            "accounts": ["robot", "coach"],
            "spotlight": "Indexing enabled.",
            "tm_snapshots": ["com.apple.os.update-123"],
        })
        proc = self.run_setup(script, "--check", "--prefix", prefix, "--user", "robot", env=env)
        out = proc.stdout + proc.stderr
        self.assertEqual(proc.returncode, 0, out)
        self.assertIn("Wi-Fi (en1) is On", out)
        self.assertIn("Bluetooth is On", out)
        self.assertIn("2 interactive macOS accounts", out)
        self.assertIn("Spotlight indexing enabled", out)
        self.assertIn("1 APFS local snapshot", out)

    def test_apply_dry_run_prints_commands_and_never_calls_sudo(self):
        env, script, sudo_log, prefix = self._make_stub_env({
            "create_prefix": False,
            "wifi_power": "On",
            "bt_power": "On",
            "sshd_enabled": False,
            "eth_manual": False,
        })
        proc = self.run_setup(
            script,
            "--apply",
            "--dry-run",
            "--prefix", prefix,
            "--user", "robot",
            "--team", "1234",
            "--hostname", "robot-mini",
            "--competition-radios-off",
            "--dev-build-host",
            "--enable-boot",
            env=env,
        )
        out = proc.stdout + proc.stderr
        self.assertEqual(proc.returncode, 0, out)
        for snippet in (
            "+ sudo pmset -a autorestart 1 sleep 0",
            "lowpowermode 0",
            "SplatEnabled -bool false",
            "+ sudo mdutil -i off /",
            "+ sudo tmutil disable",
            "+ sudo networksetup -setairportpower en1 off",
            "+ sudo networksetup -setmanual Ethernet 10.12.34.11 255.255.255.0 10.12.34.1",
            "+ sudo scutil --set HostName robot-mini",
            "setup.sh --no-rio --no-studio --no-lint",
            "deploy.sh enable-boot --prefix",
            "--dry-run",
        ):
            self.assertIn(snippet, out)
        self.assertFalse(os.path.exists(sudo_log))
        self.assertFalse(os.path.exists(prefix))

    def test_apply_converges_fresh_mini_to_passing_audit(self):
        env, script, sudo_log, prefix = self._make_stub_env(
            overrides={
                "create_prefix": False,
                "pmset": {
                    "autorestart": "0",
                    "sleep": "1",
                    "displaysleep": "10",
                    "disksleep": "10",
                    "powernap": "1",
                    "standby": "1",
                    "womp": "1",
                    "tcpkeepalive": "1",
                    "ttyskeepawake": "0",
                    "powermode": "1",
                },
                "su": {
                    "AutomaticCheckEnabled": "1",
                    "AutomaticDownload": "1",
                    "AutomaticallyInstallMacOSUpdates": "1",
                    "ConfigDataInstall": "1",
                    "CriticalUpdateInstall": "1",
                    "SplatEnabled": "1",
                },
                "spotlight": "Indexing enabled.",
                "tm_autobackup": "1",
                "appnap": None,
                "crash_dialog": None,
                "sshd_enabled": False,
                "wifi_power": "On",
                "bt_power": "On",
                "eth_manual": False,
                "eth_ip": "192.168.1.50",
                "hostname": "Mac-mini",
            },
            stateful=True,
        )
        proc = self.run_setup(
            script,
            "--apply",
            "--prefix", prefix,
            "--user", "robot",
            "--team", "1234",
            "--hostname", "robot-mini",
            "--competition-radios-off",
            "--dev-build-host",
            env=env,
        )
        out = proc.stdout + proc.stderr
        self.assertEqual(proc.returncode, 0, out)
        self.assertIn("PASS: all required checks passed", out)
        self.assertTrue(os.path.isdir(os.path.join(prefix, "bundles")))
        self.assertTrue(os.path.isdir(os.path.join(prefix, "logs")))
        with open(sudo_log, encoding="utf-8") as f:
            logged = f.read()
        self.assertIn("pmset -a autorestart 1 sleep 0", logged)
        self.assertIn("networksetup -setmanual Ethernet 10.12.34.11 255.255.255.0 10.12.34.1", logged)

    def test_apply_with_filevault_on_still_fails_post_audit(self):
        env, script, _, prefix = self._make_stub_env(
            overrides={"filevault": "FileVault is On.", "create_prefix": False},
            stateful=True,
        )
        proc = self.run_setup(
            script, "--apply", "--prefix", prefix, "--user", "robot", env=env
        )
        out = proc.stdout + proc.stderr
        self.assertEqual(proc.returncode, 1, out)
        self.assertIn("FileVault is On.", out)
        self.assertIn("FAILED:", out)

    def test_refuses_root_invoker_and_uses_sudo_H_for_other_user(self):
        # Running as root without SUDO_USER must refuse rather than chown to root.
        env_root, script_root, _, prefix_root = self._make_stub_env({"accounts": ["root"]})
        env_root.pop("SUDO_USER", None)
        proc_root = self.run_setup(script_root, "--check", "--prefix", prefix_root, env=env_root)
        self.assertEqual(proc_root.returncode, 2, proc_root.stdout + proc_root.stderr)
        self.assertIn("refusing root", proc_root.stderr)

        # Running as admin targeting --user robot must invoke `sudo -H -u robot defaults write ...`.
        env, script, sudo_log, prefix = self._make_stub_env(
            overrides={"accounts": ["admin", "robot"], "appnap": None, "crash_dialog": None},
            stateful=True,
        )
        proc = self.run_setup(
            script, "--apply", "--prefix", prefix, "--user", "robot", env=env
        )
        out = proc.stdout + proc.stderr
        self.assertEqual(proc.returncode, 0, out)
        with open(sudo_log, encoding="utf-8") as f:
            logged = f.read()
        self.assertIn("-H -u robot defaults write -g NSAppSleepDisabled -bool true", logged)
        self.assertIn("-H -u robot defaults write com.apple.CrashReporter DialogType none", logged)


if __name__ == "__main__":
    unittest.main(testLoader=bazel_test_loader())
