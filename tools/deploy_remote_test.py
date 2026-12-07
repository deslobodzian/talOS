"""Unit and integration-stub tests for tools/deploy_remote.sh.

Runs tools/deploy_remote.sh against a stubbed ssh/rsync/bazel/launchctl
harness that executes remote commands inside an isolated temp remote HOME and
speaks real HTTP to a local loopback stub Studio bridge on an ephemeral port.
Zero wall-clock calls (fast-lane lint_test_time.py clean).
"""

import http.server
import json
import os
import shlex
import shutil
import struct
import subprocess
import tempfile
import threading
import unittest

from python.runfiles import runfiles
from tools.sharded_test_loader import bazel_test_loader


def put(path, text, mode=None):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        f.write(text)
    if mode is not None:
        os.chmod(path, mode)


def put_bytes(path, data, mode=None):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "wb") as f:
        f.write(data)
    if mode is not None:
        os.chmod(path, mode)


def make_arm64_macho_bytes():
    # MH_MAGIC_64 (little-endian) + CPU_TYPE_ARM64 (0x01000007)
    return b"\xcf\xfa\xed\xfe" + struct.pack("<I", 0x01000007) + b"\x00" * 56


def make_fat_arm64_macho_bytes():
    # FAT_MAGIC (big-endian) with 2 slices: x86_64 then arm64
    hdr = b"\xca\xfe\xba\xbe" + struct.pack(">I", 2)
    slice_x86 = struct.pack(">IIIII", 0x01000007 - 5, 3, 4096, 64, 12)
    slice_arm = struct.pack(">IIIII", 0x01000007, 0, 8192, 64, 12)
    return hdr + slice_x86 + slice_arm + b"\x00" * 16


def make_x86_64_macho_bytes():
    return b"\xcf\xfa\xed\xfe" + struct.pack("<I", 0x01000007 - 0x00000005) + b"\x00" * 56


def make_elf_bytes():
    return b"\x7fELF" + b"\x00" * 60


class StubStudioServer:
    """Loopback HTTP server mimicking studio_bridge endpoints for safety tests."""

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
                if isinstance(body, (dict, list)):
                    raw = json.dumps(body).encode("utf-8")
                    ctype = "application/json"
                else:
                    raw = body.encode("utf-8")
                    ctype = "text/plain"
                self.send_response(code)
                self.send_header("Content-Type", ctype)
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


class DeployRemoteTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rf = runfiles.Create()
        cls.script = rf.Rlocation("_main/tools/deploy_remote.sh")
        cls.deploy = rf.Rlocation("_main/tools/deploy.sh")
        cls.mac_setup = rf.Rlocation("_main/tools/mac_mini_setup.sh")

    def setUp(self):
        tmp = tempfile.TemporaryDirectory(ignore_cleanup_errors=True)
        self.addCleanup(tmp.cleanup)
        self.tmp = os.path.realpath(tmp.name)

    def _make_bundle(self, bundle_dir, sha="a" * 64, rev="deadbeef1234",
                     launcher_bytes=None, with_studio=True, run_sh_rc=0):
        os.makedirs(bundle_dir, exist_ok=True)
        put(
            os.path.join(bundle_dir, "run.sh"),
            f"#!/usr/bin/env bash\nexit {run_sh_rc}\n",
            0o755,
        )
        put_bytes(
            os.path.join(bundle_dir, "launcher"),
            launcher_bytes if launcher_bytes is not None else make_arm64_macho_bytes(),
            0o755,
        )
        manifest = [
            "bundle_version = 1",
            'config_path = "config/robot.toml"',
            f'config_sha256 = "{sha}"',
            f'git_revision = "{rev}"',
            "git_dirty = false",
        ]
        if with_studio:
            manifest += [
                "",
                "[studio]",
                'bridge = "studio/studio_bridge"',
                'webroot = "studio/webroot"',
            ]
        put(os.path.join(bundle_dir, "bundle_manifest.toml"), "\n".join(manifest) + "\n")

    def _make_harness(self, host_os="Linux", host_arch="x86_64",
                      launchd_state="running", bundle_sha="a" * 64,
                      bundle_rev="deadbeef1234", launcher_bytes=None,
                      bundle_with_studio=True, remote_build_fails=False,
                      remote_install_rc=0):
        """Build isolated local + simulated remote Mac mini environment."""
        case_dir = tempfile.mkdtemp(dir=self.tmp)
        bin_dir = os.path.join(case_dir, "bin")
        remote_bin = os.path.join(case_dir, "remote_bin")
        remote_home = os.path.join(case_dir, "remote_home")
        remote_prefix = os.path.join(case_dir, "remote_prefix")
        tools_dir = os.path.join(case_dir, "tools")
        kickstart_log = os.path.join(case_dir, "kickstart.log")
        bootout_log = os.path.join(case_dir, "bootout.log")
        ssh_log = os.path.join(case_dir, "ssh.log")
        for d in (bin_dir, remote_bin, remote_home, remote_prefix, tools_dir):
            os.makedirs(d, exist_ok=True)

        shutil.copy2(self.script, os.path.join(tools_dir, "deploy_remote.sh"))
        shutil.copy2(self.deploy, os.path.join(tools_dir, "deploy.sh"))
        shutil.copy2(self.mac_setup, os.path.join(tools_dir, "mac_mini_setup.sh"))

        real_python = shutil.which("python3")
        real_rsync = shutil.which("rsync")
        real_uname = shutil.which("uname")

        put(
            os.path.join(bin_dir, "uname"),
            f'#!/bin/sh\n'
            f'if [ "$1" = -s ]; then echo {shlex.quote(host_os)}; exit 0; fi\n'
            f'if [ "$1" = -m ]; then echo {shlex.quote(host_arch)}; exit 0; fi\n'
            f'exec {shlex.quote(real_uname)} "$@"\n',
            0o755,
        )

        manifest_lines = [
            "bundle_version = 1",
            'config_path = "config/robot.toml"',
            f"config_sha256 = {json.dumps(bundle_sha)}",
            f"git_revision = {json.dumps(bundle_rev)}",
            "git_dirty = false",
        ]
        if bundle_with_studio:
            manifest_lines += [
                "",
                "[studio]",
                'bridge = "studio/studio_bridge"',
                'webroot = "studio/webroot"',
            ]
        manifest_text = "\n".join(manifest_lines) + "\n"
        launcher_payload = launcher_bytes if launcher_bytes is not None else make_arm64_macho_bytes()

        def write_bazel_stub(dest, fail_build=False):
            put(
                dest,
                f"""#!{real_python}
import os, sys
if {fail_build!r}:
    sys.stderr.write("stub bazel: build failed\\n")
    sys.exit(1)
if "cquery" in sys.argv:
    print("bazel-bin/main_processor/robot_bundle")
    sys.exit(0)
if "build" in sys.argv:
    if "//studio:web_dist" in sys.argv:
        dist = os.path.join(os.getcwd(), "bazel-bin", "studio", "dist")
        os.makedirs(dist, exist_ok=True)
        with open(os.path.join(dist, "index.html"), "w") as f:
            f.write("<html>ok</html>\\n")
        sys.exit(0)
    out = os.path.join(os.getcwd(), "bazel-bin", "main_processor", "robot_bundle")
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, "run.sh"), "w") as f:
        f.write("#!/usr/bin/env bash\\nexit {remote_install_rc}\\n")
    os.chmod(os.path.join(out, "run.sh"), 0o755)
    with open(os.path.join(out, "launcher"), "wb") as f:
        f.write({launcher_payload!r})
    os.chmod(os.path.join(out, "launcher"), 0o755)
    with open(os.path.join(out, "bundle_manifest.toml"), "w") as f:
        f.write({manifest_text!r})
    sys.exit(0)
""",
                0o755,
            )

        write_bazel_stub(os.path.join(bin_dir, "bazel"), fail_build=False)
        write_bazel_stub(os.path.join(remote_bin, "bazel"), fail_build=remote_build_fails)

        put(
            os.path.join(remote_bin, "uname"),
            '#!/bin/sh\nif [ "$1" = -s ]; then echo Darwin; exit 0; fi\n'
            'if [ "$1" = -m ]; then echo arm64; exit 0; fi\necho Darwin arm64\n',
            0o755,
        )
        put(
            os.path.join(remote_bin, "launchctl"),
            f"""#!/usr/bin/env bash
if [ "$1" = "print" ] && [ "$2" = "system/org.talos.robot" ]; then
  if [ {shlex.quote(launchd_state)} = "not_loaded" ]; then
    exit 113
  fi
  printf 'system/org.talos.robot = {{\\n\\tstate = %s\\n\\tpid = 4242\\n}}\\n' {shlex.quote(launchd_state)}
  exit 0
fi
if [ "$1" = "kickstart" ]; then
  printf '%s\\n' "$*" >> {shlex.quote(kickstart_log)}
  exit 0
fi
if [ "$1" = "bootout" ] || [ "$1" = "bootstrap" ]; then
  printf '%s\\n' "$*" >> {shlex.quote(bootout_log)}
  exit 0
fi
exit 0
""",
            0o755,
        )
        put(
            os.path.join(remote_bin, "sudo"),
            '#!/usr/bin/env bash\n'
            'while [ $# -gt 0 ]; do\n'
            '  case "$1" in -H) shift ;; -u) shift 2 ;; *) break ;; esac\n'
            'done\n'
            'exec "$@"\n',
            0o755,
        )
        put(
            os.path.join(remote_bin, "fdesetup"),
            '#!/bin/sh\necho "FileVault is Off."\n',
            0o755,
        )
        put(
            os.path.join(remote_bin, "pmset"),
            '#!/bin/sh\nif [ "$1" = -g ]; then printf " autorestart 1\\n sleep 0\\n"; fi\nexit 0\n',
            0o755,
        )
        put(os.path.join(remote_bin, "defaults"), "#!/bin/sh\necho 0\n", 0o755)

        put(
            os.path.join(bin_dir, "ssh"),
            f"""#!{real_python}
import os, subprocess, sys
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
host = args[i]
cmd = " ".join(args[i + 1:])
with open({ssh_log!r}, "a", encoding="utf-8") as f:
    f.write(f"{{host}} :: {{cmd}}\\n")
env = os.environ.copy()
env["HOME"] = {remote_home!r}
env["PATH"] = {remote_bin!r} + ":" + env.get("PATH", "")
p = subprocess.run(["bash", "-c", cmd], cwd={remote_home!r}, env=env)
sys.exit(p.returncode)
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
    arg = args[i]
    if ":" in arg and not arg.startswith("-") and not os.path.exists(arg):
        host, rpath = arg.split(":", 1)
        if rpath.startswith("/"):
            out.append(rpath)
        else:
            out.append(os.path.join({remote_home!r}, rpath))
    else:
        out.append(arg)
    i += 1
p = subprocess.run([{real_rsync!r}] + out)
sys.exit(p.returncode)
""",
            0o755,
        )

        env = os.environ.copy()
        env["PATH"] = bin_dir + ":" + env.get("PATH", "")
        return {
            "env": env,
            "script": os.path.join(tools_dir, "deploy_remote.sh"),
            "remote_home": remote_home,
            "remote_prefix": remote_prefix,
            "kickstart_log": kickstart_log,
            "bootout_log": bootout_log,
            "ssh_log": ssh_log,
        }

    def _make_workspace(self, name="robot_repo", layout="siblings", dirty=False):
        root = tempfile.mkdtemp(dir=self.tmp, prefix="ws_")
        repo = os.path.join(root, name)
        os.makedirs(repo, exist_ok=True)
        if layout == "siblings":
            talos = os.path.join(root, "talos")
            vision = os.path.join(root, "vision")
            os.makedirs(os.path.join(talos, "studio"), exist_ok=True)
            put(os.path.join(talos, "studio", "BUILD"), "# stub\n")
            os.makedirs(os.path.join(vision, "adapters", "talos"), exist_ok=True)
            put(os.path.join(vision, "adapters", "talos", "BUILD"), "# stub\n")
            put(
                os.path.join(repo, "MODULE.bazel"),
                'module(name = "robot_repo")\n'
                'local_path_override(module_name = "talos", path = "../talos")\n'
                'local_path_override(module_name = "vision", path = "../vision")\n'
                'local_path_override(module_name = "talos_vision", path = "../vision/adapters/talos")\n'
                'studio_web(name = "studio_web", path = "../talos/bazel-bin/studio/dist")\n',
            )
        elif layout == "submodule":
            talos = os.path.join(repo, "talos")
            os.makedirs(os.path.join(talos, "studio"), exist_ok=True)
            put(os.path.join(talos, "studio", "BUILD"), "# stub\n")
            put(
                os.path.join(repo, "MODULE.bazel"),
                'module(name = "robot_repo")\n'
                'local_path_override(module_name = "talos", path = "talos")\n'
                'studio_web(name = "studio_web", path = "talos/bazel-bin/studio/dist")\n',
            )
        else:
            put(os.path.join(repo, "MODULE.bazel"), 'module(name = "solo")\n')
        put(os.path.join(repo, ".gitignore"), "bazel-*\n")

        subprocess.run(["git", "init", "-q"], cwd=repo, check=True)
        subprocess.run(["git", "config", "user.email", "test@example.com"], cwd=repo, check=True)
        subprocess.run(["git", "config", "user.name", "Test"], cwd=repo, check=True)
        subprocess.run(["git", "add", "."], cwd=repo, check=True)
        subprocess.run(["git", "commit", "-q", "-m", "init"], cwd=repo, check=True)
        if dirty:
            put(os.path.join(repo, "UNCOMMITTED.txt"), "dirty\n")
        return repo, root

    def run_cmd(self, harness, *args):
        return subprocess.run(
            ["bash", harness["script"], *args],
            env=harness["env"],
            capture_output=True,
            text=True,
            timeout=60,
        )

    def test_syntax_and_fail_closed_validation(self):
        syn = subprocess.run(["bash", "-n", self.script], capture_output=True, text=True)
        self.assertEqual(syn.returncode, 0, syn.stderr)

        h = self._make_harness()
        bad = [
            ("unknown", "robot-mini"),
            ("deploy", "-oProxyCommand=id", "//main_processor:robot_bundle"),
            ("deploy", "robot;id", "//main_processor:robot_bundle"),
            ("deploy", "user@host", "//main_processor:robot_bundle", "--user", "other"),
            ("deploy", "robot-mini", "not_a_label"),
            ("deploy", "robot-mini", "//bad;target"),
            ("deploy", "robot-mini", "//a:b", "--prefix", "relative"),
            ("deploy", "robot-mini", "//a:b", "--prefix", "/opt/talos$HOME"),
            ("deploy", "robot-mini", "//a:b", "--prefix", "/opt/a`id`"),
            ("deploy", "robot-mini", "//a:b", "--prefix", "/opt/a|id"),
            ("deploy", "robot-mini", "//a:b", "--prefix", "/opt/a(b)"),
            ("deploy", "robot-mini", "//a:b", "--remote-build-root", "../escape"),
            ("deploy", "robot-mini", "//a:b", "--remote-build-root", ".cache/{a,b}"),
            ("deploy", "robot-mini", "//a:b", "--studio-port", "70000"),
            ("deploy", "robot-mini", "//a:b", "--verify-timeout-s", "0"),
            ("deploy", "robot-mini", "//a:b", "--ssh-opt", "ProxyCommand=sh -c id"),
            ("deploy", "robot-mini", "//a:b", "--ssh-opt", "ProxyCommand=/usr/bin/id"),
            ("deploy", "robot-mini", "//a:b", "--ssh-opt", "localcommand=/bin/true"),
            ("deploy", "robot-mini", "//a:b", "--enable-boot", "--no-restart"),
            ("deploy", "robot-mini", "//a:b", "--repo", "-P"),
            ("status", "robot-mini", "--", "--extra"),
        ]
        for args in bad:
            with self.subTest(args=args):
                proc = self.run_cmd(h, *args)
                self.assertNotEqual(proc.returncode, 0, proc.stdout + proc.stderr)
        self.assertFalse(os.path.exists(h["ssh_log"]))

    def test_refuses_dirty_tree_and_aborts_on_invalid_module_override(self):
        repo, _ = self._make_workspace(layout="solo", dirty=True)
        h = self._make_harness()
        proc = self.run_cmd(
            h, "deploy", "robot-mini", "//main_processor:robot_bundle",
            "--repo", repo, "--prefix", h["remote_prefix"], "--dry-run",
        )
        self.assertNotEqual(proc.returncode, 0, proc.stdout + proc.stderr)
        self.assertIn("working tree is dirty", proc.stderr)

        ok = self.run_cmd(
            h, "deploy", "robot-mini", "//main_processor:robot_bundle",
            "--repo", repo, "--prefix", h["remote_prefix"], "--allow-dirty", "--dry-run",
        )
        self.assertEqual(ok.returncode, 0, ok.stdout + ok.stderr)

        # Missing sibling local_path_override MUST fail closed (never swallowed).
        bad_repo, _ = self._make_workspace(layout="solo")
        put(
            os.path.join(bad_repo, "MODULE.bazel"),
            'module(name = "broken")\n'
            'local_path_override(module_name = "missing", path = "../does_not_exist")\n',
        )
        bad_proc = self.run_cmd(
            h, "deploy", "robot-mini", "//main_processor:robot_bundle",
            "--repo", bad_repo, "--prefix", h["remote_prefix"], "--allow-dirty", "--dry-run",
        )
        self.assertNotEqual(bad_proc.returncode, 0, bad_proc.stdout + bad_proc.stderr)
        self.assertIn("does not exist", bad_proc.stderr)

    def test_push_mode_refuses_non_arm64_binary_before_upload(self):
        repo, _ = self._make_workspace(layout="solo")
        for label, bad_bytes in (("elf", make_elf_bytes()), ("x86_64", make_x86_64_macho_bytes())):
            with self.subTest(binary=label):
                h = self._make_harness(
                    host_os="Darwin", host_arch="arm64", launcher_bytes=bad_bytes
                )
                proc = self.run_cmd(
                    h, "deploy", "robot-mini", "//main_processor:robot_bundle",
                    "--repo", repo, "--prefix", h["remote_prefix"], "--no-restart",
                )
                out = proc.stdout + proc.stderr
                self.assertNotEqual(proc.returncode, 0, out)
                self.assertIn("remote-build", out)

    def test_remote_build_syncs_siblings_and_submodule_layouts(self):
        sha = "b" * 64
        rev = "abcdef0123456789"
        for layout in ("siblings", "submodule"):
            with self.subTest(layout=layout):
                repo, _ = self._make_workspace(layout=layout)
                h = self._make_harness(
                    host_os="Linux", host_arch="x86_64", bundle_sha=sha, bundle_rev=rev
                )

                def serve(path, _count, klog=h["kickstart_log"]):
                    if path == "/telemetry.json":
                        return (200, {"kind": "talos.telemetry", "age_ms": 12,
                                      "channels": {"hw/state/driver_station/enabled": {"value": 0, "unit": ""}}})
                    if path == "/drive/summary.json":
                        return (200, {"kind": "talos.drive.summary"})
                    if path == "/manifest.json":
                        if os.path.exists(klog):
                            return (200, {"session_id": "session_new", "start_wall_ns": 1900000000000000000,
                                          "config_sha256": sha, "git_revision": rev})
                        return (200, {"session_id": "session_old", "start_wall_ns": 1700000000000000000,
                                      "config_sha256": "0" * 64, "git_revision": "000000000000"})
                    return None

                srv = StubStudioServer({}, on_request=serve)
                self.addCleanup(srv.close)

                proc = self.run_cmd(
                    h, "deploy", "robot-mini", "//main_processor:robot_bundle",
                    "--repo", repo,
                    "--prefix", h["remote_prefix"],
                    "--studio-port", str(srv.port),
                    "--build-studio",
                    "--no-warm-up",
                    "--verify-timeout-s", "5",
                )
                out = proc.stdout + proc.stderr
                self.assertEqual(proc.returncode, 0, out)
                self.assertIn("mode=remote-build", out)
                self.assertIn(f"verified live session session_new: config_sha256={sha[:16]}", out)
                rb_root = os.path.join(h["remote_home"], ".cache", "talos-remote-build")
                if layout == "siblings":
                    self.assertTrue(os.path.isfile(os.path.join(rb_root, "talos", "bazel-bin", "studio", "dist", "index.html")))
                    self.assertTrue(os.path.isfile(os.path.join(rb_root, "vision", "adapters", "talos", "BUILD")))
                else:
                    self.assertTrue(os.path.isfile(os.path.join(rb_root, "robot_repo", "talos", "bazel-bin", "studio", "dist", "index.html")))

    def test_safety_gate_refuses_enabled_stale_503_enable_boot_and_toctou(self):
        repo, _ = self._make_workspace(layout="solo")
        sha = "c" * 64
        rev = "112233445566"

        # (a) ENABLED blocks both plain deploy AND deploy --enable-boot BEFORE mutating current.
        srv_en = StubStudioServer({
            "/telemetry.json": (200, {
                "kind": "talos.telemetry",
                "age_ms": 8,
                "channels": {"hw/state/driver_station/enabled": {"value": 1, "unit": ""}},
            }),
            "/drive/summary.json": (200, {"kind": "talos.drive.summary"}),
            "/manifest.json": (200, {
                "session_id": "session_99",
                "start_wall_ns": 1900000000000000000,
                "config_sha256": sha,
                "git_revision": rev,
            }),
        })
        self.addCleanup(srv_en.close)

        for extra in ([], ["--enable-boot"]):
            with self.subTest(enabled_extra=extra):
                h = self._make_harness(host_os="Darwin", host_arch="arm64", bundle_sha=sha, bundle_rev=rev)
                blocked = self.run_cmd(
                    h, "deploy", "robot-mini", "//main_processor:robot_bundle",
                    "--repo", repo, "--prefix", h["remote_prefix"],
                    "--studio-port", str(srv_en.port), "--no-warm-up", *extra,
                )
                out = blocked.stdout + blocked.stderr
                self.assertNotEqual(blocked.returncode, 0, out)
                self.assertIn("REFUSED: robot is currently ENABLED", out)
                self.assertFalse(os.path.exists(h["kickstart_log"]))
                self.assertFalse(os.path.exists(h["bootout_log"]))
                self.assertFalse(os.path.exists(os.path.join(h["remote_prefix"], "current")))

        # (b) Stale telemetry (age_ms > 2000) and HTTP 503 BOTH fail closed.
        for label, resp in (
            ("stale", (200, {"age_ms": 5000, "channels": {"hw/state/driver_station/enabled": {"value": 0}}})),
            ("http_503", (503, "no telemetry")),
        ):
            with self.subTest(gate_case=label):
                srv = StubStudioServer({"/telemetry.json": resp})
                self.addCleanup(srv.close)
                h = self._make_harness(host_os="Darwin", host_arch="arm64", bundle_sha=sha, bundle_rev=rev)
                proc = self.run_cmd(
                    h, "deploy", "robot-mini", "//main_processor:robot_bundle",
                    "--repo", repo, "--prefix", h["remote_prefix"],
                    "--studio-port", str(srv.port), "--no-warm-up",
                )
                out = proc.stdout + proc.stderr
                self.assertNotEqual(proc.returncode, 0, out)
                self.assertIn("REFUSED:", out)
                self.assertFalse(os.path.exists(h["kickstart_log"]))

        # (c) Mid-deploy TOCTOU: disabled at preflight (call 1), enabled before kickstart (call 2).
        def flip_to_enabled(path, count):
            if path == "/telemetry.json":
                val = 0 if count == 1 else 1
                return (200, {"age_ms": 5, "channels": {"hw/state/driver_station/enabled": {"value": val}}})
            if path == "/manifest.json":
                return (200, {"session_id": "old_sess", "start_wall_ns": 1700000000000000000, "config_sha256": "0" * 64})
            return None

        srv_race = StubStudioServer({}, on_request=flip_to_enabled)
        self.addCleanup(srv_race.close)
        h_race = self._make_harness(host_os="Darwin", host_arch="arm64", bundle_sha=sha, bundle_rev=rev)
        race = self.run_cmd(
            h_race, "deploy", "robot-mini", "//main_processor:robot_bundle",
            "--repo", repo, "--prefix", h_race["remote_prefix"],
            "--studio-port", str(srv_race.port), "--no-warm-up",
        )
        rout = race.stdout + race.stderr
        self.assertNotEqual(race.returncode, 0, rout)
        self.assertIn("REFUSED right before restart: ENABLED", rout)
        self.assertFalse(os.path.exists(h_race["kickstart_log"]))

        # (d) --force overrides ENABLED and succeeds once kickstart brings up a new session.
        h_force = self._make_harness(host_os="Darwin", host_arch="arm64", bundle_sha=sha, bundle_rev=rev)

        def serve_forced(path, _count, klog=h_force["kickstart_log"]):
            if path == "/telemetry.json":
                return (200, {"age_ms": 8, "channels": {"hw/state/driver_station/enabled": {"value": 1}}})
            if path == "/drive/summary.json":
                return (200, {"kind": "talos.drive.summary"})
            if path == "/manifest.json":
                if os.path.exists(klog):
                    return (200, {"session_id": "session_forced_new", "start_wall_ns": 1900000000000000000,
                                  "config_sha256": sha, "git_revision": rev})
                return (200, {"session_id": "session_old", "start_wall_ns": 1700000000000000000,
                              "config_sha256": "0" * 64})
            return None

        srv_force = StubStudioServer({}, on_request=serve_forced)
        self.addCleanup(srv_force.close)
        forced = self.run_cmd(
            h_force, "deploy", "robot-mini", "//main_processor:robot_bundle",
            "--repo", repo, "--prefix", h_force["remote_prefix"],
            "--studio-port", str(srv_force.port), "--no-warm-up", "--force", "--verify-timeout-s", "5",
        )
        self.assertEqual(forced.returncode, 0, forced.stdout + forced.stderr)
        self.assertTrue(os.path.isfile(h_force["kickstart_log"]))

    # REQ-OPS-50
    def test_failed_install_and_phase1_refusal(self):
        repo, _ = self._make_workspace(layout="solo")
        h = self._make_harness(host_os="Linux", host_arch="x86_64", remote_install_rc=1)
        proc = self.run_cmd(
            h, "deploy", "robot-mini", "//main_processor:robot_bundle",
            "--repo", repo, "--prefix", h["remote_prefix"], "--studio-port", "0", "--no-warm-up",
        )
        self.assertNotEqual(proc.returncode, 0, proc.stdout + proc.stderr)
        self.assertFalse(os.path.exists(h["kickstart_log"]))

        sha = "d" * 64
        srv = StubStudioServer({
            "/telemetry.json": (200, {"age_ms": 5, "channels": {"hw/state/driver_station/enabled": {"value": 0}}}),
            "/drive/summary.json": (200, {
                "kind": "talos.drive.summary",
                "launch_refused": True,
                "refusal_reason": "graph lint error: duplicate writer",
            }),
        })
        self.addCleanup(srv.close)
        h2 = self._make_harness(host_os="Darwin", host_arch="arm64", bundle_sha=sha)
        ref = self.run_cmd(
            h2, "deploy", "robot-mini", "//main_processor:robot_bundle",
            "--repo", repo, "--prefix", h2["remote_prefix"],
            "--studio-port", str(srv.port), "--no-warm-up", "--verify-timeout-s", "5",
        )
        out = ref.stdout + ref.stderr
        self.assertNotEqual(ref.returncode, 0, out)
        self.assertIn("launcher refused the session: graph lint error: duplicate writer", out)

    # REQ-OPS-50
    def test_rollback_preserves_symlinks_on_enabled_refusal_and_status_logs_are_readonly(self):
        h = self._make_harness()
        old_sha = "1" * 64
        new_sha = "2" * 64
        old_bundle = os.path.join(h["remote_prefix"], "bundles", "20260101_000000_1")
        new_bundle = os.path.join(h["remote_prefix"], "bundles", "20260102_000000_2")
        self._make_bundle(old_bundle, sha=old_sha, rev="111111111111")
        self._make_bundle(new_bundle, sha=new_sha, rev="222222222222")
        cur_link = os.path.join(h["remote_prefix"], "current")
        prev_link = os.path.join(h["remote_prefix"], "previous")
        os.symlink(new_bundle, cur_link)
        os.symlink(old_bundle, prev_link)

        sess_dir = os.path.join(h["remote_prefix"], "logs", "session_01")
        put(
            os.path.join(sess_dir, "manifest.json"),
            json.dumps({
                "session_id": "session_01",
                "start_wall_ns": 1700000000000000000,
                "config_path": "config/robot.toml",
                "config_sha256": new_sha,
                "git_revision": "222222222222",
                "nodes": [],
            }),
        )

        # status and logs MUST NOT write to ~/.cache/talos-deploy-tools.
        srv_en = StubStudioServer({
            "/telemetry.json": (200, {"age_ms": 10, "channels": {"hw/state/driver_station/enabled": {"value": 1}}}),
            "/manifest.json": (200, {"session_id": "session_01", "start_wall_ns": 1700000000000000000, "config_sha256": new_sha}),
        })
        self.addCleanup(srv_en.close)

        st = self.run_cmd(h, "status", "robot-mini", "--prefix", h["remote_prefix"], "--studio-port", str(srv_en.port))
        self.assertEqual(st.returncode, 0, st.stdout + st.stderr)
        self.assertIn("state=running pid=4242", st.stdout)
        self.assertIn("enabled=1", st.stdout)
        self.assertIn("FileVault is off", st.stdout)

        lg = self.run_cmd(h, "logs", "robot-mini", "--prefix", h["remote_prefix"])
        self.assertEqual(lg.returncode, 0, lg.stdout + lg.stderr)
        self.assertIn("session_01", lg.stdout)
        self.assertFalse(os.path.exists(os.path.join(h["remote_home"], ".cache", "talos-deploy-tools")))

        # Rollback while ENABLED must refuse BEFORE swapping current/previous.
        rb_blocked = self.run_cmd(
            h, "rollback", "robot-mini", "--prefix", h["remote_prefix"],
            "--studio-port", str(srv_en.port), "--no-warm-up",
        )
        self.assertNotEqual(rb_blocked.returncode, 0, rb_blocked.stdout + rb_blocked.stderr)
        self.assertEqual(os.readlink(cur_link), new_bundle)
        self.assertEqual(os.readlink(prev_link), old_bundle)

        # Once disabled, retrying rollback swaps ONCE into old_bundle and verifies.
        def serve_rollback(path, _count, klog=h["kickstart_log"]):
            if path == "/telemetry.json":
                return (200, {"age_ms": 10, "channels": {"hw/state/driver_station/enabled": {"value": 0}}})
            if path == "/drive/summary.json":
                return (200, {"kind": "talos.drive.summary"})
            if path == "/manifest.json":
                if os.path.exists(klog):
                    return (200, {"session_id": "session_02", "start_wall_ns": 1800000000000000000,
                                  "config_sha256": old_sha, "git_revision": "111111111111"})
                return (200, {"session_id": "session_01", "start_wall_ns": 1700000000000000000,
                              "config_sha256": new_sha, "git_revision": "222222222222"})
            return None

        srv_dis = StubStudioServer({}, on_request=serve_rollback)
        self.addCleanup(srv_dis.close)
        rb = self.run_cmd(
            h, "rollback", "robot-mini", "--prefix", h["remote_prefix"],
            "--studio-port", str(srv_dis.port), "--no-warm-up", "--verify-timeout-s", "5",
        )
        rout = rb.stdout + rb.stderr
        self.assertEqual(rb.returncode, 0, rout)
        self.assertEqual(os.readlink(cur_link), old_bundle)
        self.assertEqual(os.readlink(prev_link), new_bundle)
        self.assertIn(f"verified live session session_02: config_sha256={old_sha[:16]}", rout)

        # fetch copies session directory to local machine.
        fetch_dest = os.path.join(self.tmp, "fetched_logs")
        ft = self.run_cmd(h, "fetch", "robot-mini", fetch_dest, "--prefix", h["remote_prefix"])
        self.assertEqual(ft.returncode, 0, ft.stdout + ft.stderr)
        self.assertTrue(os.path.isfile(os.path.join(fetch_dest, "session_01", "manifest.json")))

    def test_studio_upgrade_transition_and_unreachable_studio_and_check_passthrough(self):
        repo, _ = self._make_workspace(layout="solo")
        srv = StubStudioServer({})
        dead_port = srv.port
        srv.close()

        # Case 1: running bundle HAS [studio] -> deploying --no-studio bundle still
        # checks the RUNNING bundle and refuses on unreachable bridge.
        h1 = self._make_harness(
            host_os="Darwin", host_arch="arm64",
            launcher_bytes=make_fat_arm64_macho_bytes(),
            bundle_with_studio=False,
        )
        running_studio = os.path.join(h1["remote_prefix"], "bundles", "running_studio")
        self._make_bundle(running_studio, with_studio=True)
        os.symlink(running_studio, os.path.join(h1["remote_prefix"], "current"))
        proc1 = self.run_cmd(
            h1, "deploy", "robot-mini", "//main_processor:robot_bundle",
            "--repo", repo, "--prefix", h1["remote_prefix"],
            "--studio-port", str(dead_port), "--no-warm-up",
        )
        self.assertNotEqual(proc1.returncode, 0, proc1.stdout + proc1.stderr)
        self.assertIn("UNREACHABLE", proc1.stdout + proc1.stderr)
        self.assertFalse(os.path.exists(h1["kickstart_log"]))

        # Case 2: running bundle has NO [studio] -> upgrading to a Studio bundle
        # treats dead_port as NO_STUDIO (not a false UNREACHABLE refusal) and installs.
        sha = "e" * 64
        rev = "eeeeeeeeeeee"
        h2 = self._make_harness(
            host_os="Darwin", host_arch="arm64",
            bundle_sha=sha, bundle_rev=rev,
            launcher_bytes=make_fat_arm64_macho_bytes(),
            bundle_with_studio=True,
        )
        running_nostudio = os.path.join(h2["remote_prefix"], "bundles", "running_nostudio")
        self._make_bundle(running_nostudio, with_studio=False)
        os.symlink(running_nostudio, os.path.join(h2["remote_prefix"], "current"))
        # Write an older pre-kickstart manifest and have stub launchctl kickstart
        # create the new post-restart disk manifest so verification sees a new session.
        put(
            os.path.join(h2["remote_prefix"], "logs", "sess_before", "manifest.json"),
            json.dumps({
                "session_id": "sess_before",
                "start_wall_ns": 1700000000000000000,
                "config_sha256": "0" * 64,
                "git_revision": "000000000000",
            }),
        )
        remote_lc = os.path.join(os.path.dirname(h2["remote_prefix"]), "remote_bin", "launchctl")
        after_manifest = os.path.join(h2["remote_prefix"], "logs", "sess_after", "manifest.json")
        after_json = json.dumps({
            "session_id": "sess_after",
            "start_wall_ns": 1950000000000000000,
            "config_sha256": sha,
            "git_revision": rev,
        })
        put(
            remote_lc,
            f"""#!/usr/bin/env bash
if [ "$1" = "print" ] && [ "$2" = "system/org.talos.robot" ]; then
  printf 'system/org.talos.robot = {{\\n\\tstate = running\\n\\tpid = 4242\\n}}\\n'
  exit 0
fi
if [ "$1" = "kickstart" ]; then
  printf '%s\\n' "$*" >> {shlex.quote(h2["kickstart_log"])}
  mkdir -p {shlex.quote(os.path.dirname(after_manifest))}
  printf '%s\\n' {shlex.quote(after_json)} > {shlex.quote(after_manifest)}
  exit 0
fi
exit 0
""",
            0o755,
        )
        proc2 = self.run_cmd(
            h2, "deploy", "robot-mini", "//main_processor:robot_bundle",
            "--repo", repo, "--prefix", h2["remote_prefix"],
            "--studio-port", str(dead_port), "--no-warm-up", "--verify-timeout-s", "5",
        )
        self.assertEqual(proc2.returncode, 0, proc2.stdout + proc2.stderr)
        self.assertIn("NO_STUDIO", proc2.stdout + proc2.stderr)
        self.assertTrue(os.path.isfile(h2["kickstart_log"]))

        # check forwards pass-through flags to mac_mini_setup.sh.
        chk = self.run_cmd(
            h2, "check", "robot-mini", "--prefix", h2["remote_prefix"], "--", "--help",
        )
        self.assertEqual(chk.returncode, 0, chk.stdout + chk.stderr)
        self.assertIn("mac_mini_setup.sh --check", chk.stdout)


if __name__ == "__main__":
    unittest.main(testLoader=bazel_test_loader())
