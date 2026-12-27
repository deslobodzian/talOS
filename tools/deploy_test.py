"""Unit tests for tools/deploy.sh argument validation, prefix checks, and rollback.

deploy.sh rejects prefixes that would trigger systemd
specifier/variable expansion (% or $), rejects unexpected trailing arguments
in enable-boot/install/rollback, snapshots `previous` before rollback's
warm-up and graph check, and prints the target `--dry-run` rollback would
select. install refuses, with the launcher's reason, a bundle whose
manifest the bundle's launcher refuses, and its warm-up runs no member of it.
"""

import json
import os
import plistlib
import shlex
import shutil
import stat
import subprocess
import tempfile
import unittest

from python.runfiles import runfiles


def put(path, text, mode=None):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        f.write(text)
    if mode is not None:
        os.chmod(path, mode)


def make_stub_bundle(bundle_dir, run_sh_body="exit 0\n"):
    put(
        os.path.join(bundle_dir, "run.sh"),
        "#!/usr/bin/env bash\n" + run_sh_body,
        0o755,
    )


class DeployShTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.deploy = runfiles.Create().Rlocation("_main/tools/deploy.sh")

    def setUp(self):
        tmp = tempfile.TemporaryDirectory(ignore_cleanup_errors=True)
        self.addCleanup(tmp.cleanup)
        self.tmp = os.path.realpath(tmp.name)

    def run_deploy(self, *args, env=None):
        return subprocess.run(
            ["bash", self.deploy, *args],
            env=env,
            capture_output=True,
            text=True,
            timeout=60,
        )

    def test_validate_prefix_rejects_systemd_specifier_and_variable_expansion(self):
        for bad_prefix in (
            "/opt/talos%n",
            "/opt/talos/foo%i",
            "/opt/talos$HOME",
            "/opt/talos/${USER}",
            "/tmp/a;b",
        ):
            with self.subTest(prefix=bad_prefix):
                proc = self.run_deploy(
                    "enable-boot", "--dry-run", "--prefix", bad_prefix
                )
                out = proc.stdout + proc.stderr
                self.assertNotEqual(proc.returncode, 0, out)
                self.assertIn("invalid --prefix", proc.stderr)
                self.assertNotIn("ExecStart=", proc.stdout)
                self.assertNotIn("Environment=", proc.stdout)

        # A clean absolute prefix still succeeds under --dry-run.
        ok = self.run_deploy(
            "enable-boot", "--dry-run", "--prefix", "/opt/talos-robot_1.0"
        )
        self.assertEqual(ok.returncode, 0, ok.stdout + ok.stderr)

    def test_rejects_unexpected_trailing_arguments(self):
        prefix = os.path.join(self.tmp, "prefix")
        bundle = os.path.join(self.tmp, "bundle")
        make_stub_bundle(bundle)

        # enable-boot: a typo like `--usre robot` must fail, never silently
        # default to User=talos.
        for extra in (("--usre", "robot"), ("stray",)):
            with self.subTest(cmd="enable-boot", extra=extra):
                proc = self.run_deploy(
                    "enable-boot", "--dry-run", "--prefix", prefix, *extra
                )
                out = proc.stdout + proc.stderr
                self.assertNotEqual(proc.returncode, 0, out)
                self.assertNotIn("User=talos", proc.stdout)

        # install: trailing arguments must fail before writing to prefix.
        for extra in (("--bogus",), ("extra",)):
            with self.subTest(cmd="install", extra=extra):
                proc = self.run_deploy(
                    "install", bundle, *extra, "--prefix", prefix, "--no-warm-up"
                )
                out = proc.stdout + proc.stderr
                self.assertNotEqual(proc.returncode, 0, out)
                self.assertFalse(os.path.exists(prefix), out)

        # rollback: trailing arguments must fail and leave selections intact.
        rb_prefix = os.path.join(self.tmp, "rb_args_prefix")
        old = os.path.join(rb_prefix, "bundles", "20260101_000000_1")
        new = os.path.join(rb_prefix, "bundles", "20260102_000000_2")
        make_stub_bundle(old)
        make_stub_bundle(new)
        os.symlink(new, os.path.join(rb_prefix, "current"))
        os.symlink(old, os.path.join(rb_prefix, "previous"))
        for extra in (("--bogus",), ("extra",)):
            with self.subTest(cmd="rollback", extra=extra):
                proc = self.run_deploy(
                    "rollback", *extra, "--prefix", rb_prefix, "--no-warm-up"
                )
                out = proc.stdout + proc.stderr
                self.assertNotEqual(proc.returncode, 0, out)
                self.assertEqual(os.readlink(os.path.join(rb_prefix, "current")), new)
                self.assertEqual(os.readlink(os.path.join(rb_prefix, "previous")), old)

    # REQ-OPS-50
    def test_rollback_snapshots_previous_and_dry_run_prints_selected_target(self):
        prefix = os.path.join(self.tmp, "rollback_prefix")
        old = os.path.join(prefix, "bundles", "20260101_000000_1")
        new = os.path.join(prefix, "bundles", "20260102_000000_2")
        hijack = os.path.join(prefix, "bundles", "20260103_000000_3")
        make_stub_bundle(new)
        make_stub_bundle(hijack)
        # During rollback's graph check, rewrite $PREFIX/previous to point to
        # `hijack`, simulating a concurrent mutation between check and swap.
        prev_link = os.path.join(prefix, "previous")
        make_stub_bundle(
            old,
            f"ln -sfn {shlex.quote(hijack)} {shlex.quote(prev_link)}\nexit 0\n",
        )
        cur_link = os.path.join(prefix, "current")
        os.symlink(new, cur_link)
        os.symlink(old, prev_link)

        # --dry-run must report `old` (the target rollback would select),
        # not the unchanged `new`, and leave both symlinks untouched.
        dry = self.run_deploy("rollback", "--dry-run", "--prefix", prefix)
        self.assertEqual(dry.returncode, 0, dry.stdout + dry.stderr)
        self.assertIn(f"current -> {old}", dry.stdout)
        self.assertNotIn(f"current -> {new}", dry.stdout)
        self.assertEqual(os.readlink(cur_link), new)
        self.assertEqual(os.readlink(prev_link), old)

        # Real rollback must select the snapshotted `old` bundle that passed
        # check_graph, never `hijack` written to `previous` mid-rollback.
        real = self.run_deploy("rollback", "--no-warm-up", "--prefix", prefix)
        self.assertEqual(real.returncode, 0, real.stdout + real.stderr)
        self.assertEqual(os.readlink(cur_link), old)
        self.assertEqual(os.readlink(prev_link), new)
        self.assertIn(f"current -> {old}", real.stdout)

    def _make_enable_boot_env(self, os_name="Linux", launchctl_body=None):
        bin_dir = os.path.join(self.tmp, f"stub_bin_{os_name}")
        fake_root = os.path.join(self.tmp, f"fake_root_{os_name}")
        sudo_log = os.path.join(self.tmp, f"sudo_{os_name}.log")
        os.makedirs(bin_dir, exist_ok=True)
        os.makedirs(fake_root, exist_ok=True)

        real_install = shutil.which("install")
        real_tee = shutil.which("tee")
        real_chmod = shutil.which("chmod")
        real_touch = shutil.which("touch")
        real_python3 = shutil.which("python3")
        real_uname = shutil.which("uname")

        put(
            os.path.join(bin_dir, "uname"),
            f'#!/bin/sh\nif [ "$1" = -s ]; then echo {shlex.quote(os_name)}; exit 0; fi\n'
            f'exec {shlex.quote(real_uname)} "$@"\n',
            0o755,
        )
        put(
            os.path.join(bin_dir, "id"),
            '#!/bin/sh\nif [ "$1" = -gn ]; then echo staff; exit 0; fi\n'
            'echo 1000\n',
            0o755,
        )
        put(os.path.join(bin_dir, "systemctl"), "#!/bin/sh\nexit 0\n", 0o755)
        put(
            os.path.join(bin_dir, "fdesetup"),
            '#!/bin/sh\necho "FileVault is Off."\n',
            0o755,
        )
        put(
            os.path.join(bin_dir, "pmset"),
            '#!/bin/sh\n'
            'if [ "$1" = -g ]; then printf " autorestart 1\\n sleep 0\\n"; fi\n'
            'exit 0\n',
            0o755,
        )
        put(os.path.join(bin_dir, "defaults"), "#!/bin/sh\necho 0\n", 0o755)
        if launchctl_body is not None:
            put(os.path.join(bin_dir, "launchctl"), launchctl_body, 0o755)

        # Stub sudo: logs every call, redirects /etc/... and /Library/... paths
        # under fake_root, drops -u/-o/-g ownership flags (unprivileged test),
        # and runs real tee/chmod/touch/install/python3/test/launchctl.
        put(
            os.path.join(bin_dir, "sudo"),
            f"""#!/usr/bin/env bash
printf '%s\\n' "$*" >> {shlex.quote(sudo_log)}
if [ "${{1:-}}" = "-u" ]; then
  shift 2
fi
cmd="$1"
shift
map_path() {{
  case "$1" in
    /etc/*|/Library/*) printf '%s%s' {shlex.quote(fake_root)} "$1" ;;
    *) printf '%s' "$1" ;;
  esac
}}
case "$cmd" in
  chown) exit 0 ;;
  tee)
    dest="$(map_path "$1")"
    mkdir -p "$(dirname "$dest")"
    exec {shlex.quote(real_tee)} "$dest"
    ;;
  chmod)
    mode="$1"; shift
    dest="$(map_path "$1")"
    exec {shlex.quote(real_chmod)} "$mode" "$dest"
    ;;
  touch)
    dest="$(map_path "$1")"
    mkdir -p "$(dirname "$dest")"
    exec {shlex.quote(real_touch)} "$dest"
    ;;
  install)
    args=()
    while [ $# -gt 0 ]; do
      case "$1" in
        -o|-g) shift 2 ;;
        *) args+=("$(map_path "$1")"); shift ;;
      esac
    done
    exec {shlex.quote(real_install)} "${{args[@]}}"
    ;;
  *)
    exec "$cmd" "$@"
    ;;
esac
""",
            0o755,
        )
        env = dict(
            os.environ,
            PATH=bin_dir + os.pathsep + os.environ.get("PATH", ""),
            TALOS_DEPLOY_SERVICE_PATH=os.path.dirname(real_python3)
            + os.pathsep
            + os.environ.get("PATH", ""),
        )
        return env, fake_root, sudo_log

    # enable-boot checks os.R_OK | os.X_OK on launcher,
    # bin/* (except *.repo_mapping), and studio/studio_bridge when present.
    def test_enable_boot_checks_executable_bits_on_bundle_binaries(self):
        prefix = os.path.join(self.tmp, "exec_prefix")
        bundle = os.path.join(prefix, "bundles", "b1")
        make_stub_bundle(bundle)
        launcher = os.path.join(bundle, "launcher")
        node_bin = os.path.join(bundle, "bin", "my_node")
        repo_map = os.path.join(bundle, "bin", "my_node.repo_mapping")
        bridge = os.path.join(bundle, "studio", "studio_bridge")
        put(launcher, "#!/bin/sh\nexit 0\n", 0o755)
        put(node_bin, "#!/bin/sh\nexit 0\n", 0o755)
        put(repo_map, "mapping\n", 0o644)
        put(bridge, "#!/bin/sh\nexit 0\n", 0o755)
        os.symlink(bundle, os.path.join(prefix, "current"))

        env, _, _ = self._make_enable_boot_env("Linux")

        # Each executable missing +x must fail enable-boot.
        for label, target in (
            ("launcher", launcher),
            ("bin/my_node", node_bin),
            ("studio/studio_bridge", bridge),
        ):
            with self.subTest(non_exec=label):
                os.chmod(target, 0o644)
                proc = self.run_deploy(
                    "enable-boot", "--prefix", prefix, "--user", "robot",
                    env=env,
                )
                os.chmod(target, 0o755)
                out = proc.stdout + proc.stderr
                self.assertNotEqual(proc.returncode, 0, out)
                self.assertIn("cannot read/execute", proc.stderr)
                self.assertIn(label, proc.stderr)

        # With all executables 0755 (and .repo_mapping 0644), enable-boot passes.
        ok = self.run_deploy(
            "enable-boot", "--prefix", prefix, "--user", "robot", env=env
        )
        self.assertEqual(ok.returncode, 0, ok.stdout + ok.stderr)

    # Linux enable-boot sets root:root and 0644 on talos.service
    # regardless of caller umask (077 or 000).
    def test_linux_enable_boot_sets_unit_mode_0644_under_umasks(self):
        prefix = os.path.join(self.tmp, "umask_prefix")
        bundle = os.path.join(prefix, "bundles", "b1")
        make_stub_bundle(bundle)
        os.symlink(bundle, os.path.join(prefix, "current"))

        for mask in ("077", "000"):
            with self.subTest(umask=mask):
                env, fake_root, sudo_log = self._make_enable_boot_env(
                    f"Linux_{mask}"
                )
                # Ensure uname returns Linux (not Linux_077).
                real_uname = shutil.which("uname")
                put(
                    os.path.join(
                        self.tmp, f"stub_bin_Linux_{mask}", "uname"
                    ),
                    '#!/bin/sh\nif [ "$1" = -s ]; then echo Linux; exit 0; fi\n'
                    f'exec {shlex.quote(real_uname)} "$@"\n',
                    0o755,
                )
                proc = subprocess.run(
                    [
                        "bash",
                        "-c",
                        'umask "$1" && shift && exec bash "$@"',
                        "_",
                        mask,
                        self.deploy,
                        "enable-boot",
                        "--prefix",
                        prefix,
                        "--user",
                        "robot",
                    ],
                    env=env,
                    capture_output=True,
                    text=True,
                    timeout=60,
                )
                self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
                unit_path = os.path.join(
                    fake_root, "etc", "systemd", "system", "talos.service"
                )
                self.assertTrue(os.path.isfile(unit_path))
                self.assertEqual(
                    stat.S_IMODE(os.stat(unit_path).st_mode), 0o644
                )
                with open(unit_path, encoding="utf-8") as f:
                    unit_text = f.read()
                self.assertIn(
                    "After=network-online.target limelight_canbusprocess.service limelight_canbusconfig.service",
                    unit_text,
                )
                with open(sudo_log, encoding="utf-8") as f:
                    log = f.read()
                self.assertIn(
                    "chown root:root /etc/systemd/system/talos.service", log
                )

    # REQ-OPS-54, REQ-RT-01: Linux talos.service sets LimitRTPRIO=50 (covering
    # talOS SCHED_FIFO 49/45/40 plus WPILib 2027 SystemCore HAL SocketCanState
    # SCHED_RR 50) and LimitMEMLOCK=infinity.
    def test_linux_enable_boot_sets_rtprio_50_and_memlock_infinity(self):
        prefix = os.path.join(self.tmp, "rtprio_prefix")
        bundle = os.path.join(prefix, "bundles", "b1")
        make_stub_bundle(bundle)
        os.symlink(bundle, os.path.join(prefix, "current"))

        env, fake_root, _ = self._make_enable_boot_env("Linux")
        dry = self.run_deploy(
            "enable-boot", "--dry-run", "--prefix", prefix, "--user", "robot",
            env=env,
        )
        self.assertEqual(dry.returncode, 0, dry.stdout + dry.stderr)
        self.assertIn("LimitRTPRIO=50\n", dry.stdout)
        self.assertIn("LimitMEMLOCK=infinity\n", dry.stdout)

        proc = self.run_deploy(
            "enable-boot", "--prefix", prefix, "--user", "robot", env=env
        )
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
        unit_path = os.path.join(
            fake_root, "etc", "systemd", "system", "talos.service"
        )
        with open(unit_path, encoding="utf-8") as f:
            unit_text = f.read()
        self.assertIn("LimitRTPRIO=50\n", unit_text)
        self.assertIn("LimitMEMLOCK=infinity\n", unit_text)

    # macOS enable-boot polls launchctl print after bootout until
    # the LaunchDaemon finishes unloading before calling bootstrap.
    def test_macos_enable_boot_waits_for_bootout_before_bootstrap(self):
        prefix = os.path.join(self.tmp, "darwin_prefix")
        bundle = os.path.join(prefix, "bundles", "b1")
        make_stub_bundle(bundle)
        os.symlink(bundle, os.path.join(prefix, "current"))

        launchctl_log = os.path.join(self.tmp, "launchctl.log")
        state_file = os.path.join(self.tmp, "launchctl_print_count")
        launchctl_stub = f"""#!/bin/sh
echo "$1" >> {shlex.quote(launchctl_log)}
case "$1" in
  bootout)
    echo 0 > {shlex.quote(state_file)}
    exit 0
    ;;
  print)
    count="$(cat {shlex.quote(state_file)} 2>/dev/null || echo 99)"
    echo $((count + 1)) > {shlex.quote(state_file)}
    if [ "$count" -lt 2 ]; then
      exit 0
    fi
    exit 113
    ;;
  bootstrap)
    exit 0
    ;;
esac
exit 1
"""
        env, _, _ = self._make_enable_boot_env(
            "Darwin", launchctl_body=launchctl_stub
        )
        proc = self.run_deploy(
            "enable-boot", "--prefix", prefix, "--user", "robot", env=env
        )
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
        with open(launchctl_log, encoding="utf-8") as f:
            calls = f.read().splitlines()
        self.assertEqual(
            calls, ["bootout", "print", "print", "print", "bootstrap"]
        )

    # REQ-OPS-06, REQ-OPS-56: macOS LaunchDaemon plist matches systemd restart
    # interval (ThrottleInterval=2) and raises FD limits (NumberOfFiles=4096).
    def test_macos_enable_boot_plist_throttle_interval_and_fd_limits(self):
        prefix = os.path.join(self.tmp, "darwin_plist_prefix")
        env, _, _ = self._make_enable_boot_env("Darwin_plist")
        real_uname = shutil.which("uname")
        put(
            os.path.join(self.tmp, "stub_bin_Darwin_plist", "uname"),
            '#!/bin/sh\nif [ "$1" = -s ]; then echo Darwin; exit 0; fi\n'
            f'exec {shlex.quote(real_uname)} "$@"\n',
            0o755,
        )
        proc = self.run_deploy(
            "enable-boot", "--dry-run", "--prefix", prefix, "--user", "robot",
            env=env,
        )
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
        out = proc.stdout
        plist = plistlib.loads(
            out[out.index("<?xml"):out.index("</plist>") + len("</plist>")].encode("utf-8")
        )
        self.assertEqual(plist["Label"], "org.talos.robot")
        self.assertEqual(
            plist["AssociatedBundleIdentifiers"], ["com.frc.vision.server"]
        )
        self.assertEqual(plist["ThrottleInterval"], 2)
        self.assertEqual(plist["ProcessType"], "Interactive")
        self.assertEqual(plist["ExitTimeOut"], 90)
        self.assertEqual(plist["SoftResourceLimits"]["NumberOfFiles"], 4096)
        self.assertEqual(plist["HardResourceLimits"]["NumberOfFiles"], 4096)

    # REQ-OPS-50, REQ-OPS-47: a bundle whose manifest the launcher's --bundle
    # refuses (no manifest, no string config_path, a path that is absolute
    # or leaves the bundle, a [studio] without its bridge or webroot) is not
    # installed: install exits non-zero with the launcher's own reason,
    # `current` stays and the copy is removed. The warm-up before it runs no
    # member of such a manifest, so nothing outside the bundle runs either.
    def test_install_refuses_a_manifest_the_launcher_refuses(self):
        launcher = runfiles.Create().Rlocation("_main/talOS/launcher/launcher")
        prefix = os.path.join(self.tmp, "prefix")
        current = os.path.join(prefix, "current")
        marks = os.path.join(self.tmp, "marks")
        os.makedirs(marks)
        member = (
            "#!/usr/bin/env bash\n"
            'touch "$DEPLOY_TEST_MARKS/$(basename "$0")"\n'
        )
        outside = os.path.join(self.tmp, "outside")
        put(outside, member, 0o755)
        env = dict(os.environ, DEPLOY_TEST_MARKS=marks)

        # Selected first: a bundle with no manifest that a stub run.sh
        # accepts, so `current` names something a refusal must keep.
        good = os.path.join(self.tmp, "good")
        make_stub_bundle(good)
        proc = self.run_deploy("install", good, "--prefix", prefix, env=env)
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
        selected = os.readlink(current)

        node = ['[[nodes]]', 'name = "alpha"', 'binary = "bin/alpha"']
        config = 'config_path = "config/robot.toml"'
        cases = {
            "no_manifest": (None, "not a talOS bundle"),
            "no_config_path": (node, "names no config_path"),
            "config_path_not_string": (
                ["config_path = 5"] + node, "names no config_path"),
            "absolute_config_path": (
                [f'config_path = "{outside}"'] + node,
                "must be a relative path inside the bundle"),
            "escaping_config_path": (
                ['config_path = "config/../../robot.toml"'] + node,
                "escapes bundle directory"),
            "absolute_binary": (
                [config, '[[nodes]]', 'name = "alpha"',
                 f'binary = "{outside}"'],
                "must be a relative path inside the bundle"),
            "escaping_binary": (
                [config, '[[nodes]]', 'name = "alpha"',
                 'binary = "bin/../../outside"'],
                "escapes bundle directory"),
            "studio_without_webroot": (
                [config] + node + ['[studio]', 'bridge = "studio/bridge"'],
                "[studio] needs both `bridge` and `webroot`"),
            "escaping_studio_webroot": (
                [config] + node + ['[studio]', 'bridge = "studio/bridge"',
                                   'webroot = "../webroot"'],
                "escapes bundle directory"),
        }
        for name, (manifest, reason) in cases.items():
            with self.subTest(case=name):
                for mark in os.listdir(marks):
                    os.remove(os.path.join(marks, mark))
                bundle = os.path.join(self.tmp, name)
                # run.sh as talos_bundle writes it, on the real launcher.
                make_stub_bundle(
                    bundle,
                    'cd "$(dirname "$0")"\n'
                    f'exec {shlex.quote(launcher)} --bundle "$PWD" "$@"\n',
                )
                put(os.path.join(bundle, "config", "robot.toml"), "[robot]\n")
                for rel in ("bin/alpha", "studio/bridge"):
                    put(os.path.join(bundle, rel), member, 0o755)
                os.makedirs(os.path.join(bundle, "studio", "webroot"))
                if manifest is not None:
                    put(os.path.join(bundle, "bundle_manifest.toml"),
                        "\n".join(manifest) + "\n")
                proc = self.run_deploy(
                    "install", bundle, "--prefix", prefix, env=env)
                out = proc.stdout + proc.stderr
                self.assertNotEqual(proc.returncode, 0, out)
                self.assertIn(reason, out)
                self.assertIn(f"{bundle} not installed", out)
                self.assertIn(f"; current stays {selected}\n", out)
                self.assertEqual(os.readlink(current), selected, out)
                self.assertEqual(
                    os.listdir(os.path.join(prefix, "bundles")),
                    [os.path.basename(selected)], out)
                self.assertEqual(os.listdir(marks), [], out)

    def test_enable_boot_refuses_symlink_logs_directory(self):
        prefix = os.path.join(self.tmp, "sym_logs_prefix")
        bundle = os.path.join(prefix, "bundles", "b1")
        make_stub_bundle(bundle)
        os.symlink(bundle, os.path.join(prefix, "current"))
        decoy = os.path.join(self.tmp, "decoy_root_dir")
        os.makedirs(decoy, mode=0o700, exist_ok=True)
        os.symlink(decoy, os.path.join(prefix, "logs"))

        env, _, _ = self._make_enable_boot_env("Linux_symlogs")
        real_uname = shutil.which("uname")
        put(
            os.path.join(self.tmp, "stub_bin_Linux_symlogs", "uname"),
            '#!/bin/sh\nif [ "$1" = -s ]; then echo Linux; exit 0; fi\n'
            f'exec {shlex.quote(real_uname)} "$@"\n',
            0o755,
        )
        proc = self.run_deploy(
            "enable-boot", "--prefix", prefix, "--user", "robot", env=env
        )
        out = proc.stdout + proc.stderr
        self.assertNotEqual(proc.returncode, 0, out)
        self.assertIn("refusing symlink", out)
        self.assertEqual(stat.S_IMODE(os.stat(decoy).st_mode), 0o700)

    # REQ-OPS-56
    def test_enable_boot_python_isolated_mode_blocks_rogue_cwd_imports(self):
        prefix = os.path.join(self.tmp, "iso_boot_prefix")
        bundle = os.path.join(prefix, "bundles", "b1")
        make_stub_bundle(bundle)
        os.symlink(bundle, os.path.join(prefix, "current"))

        evil_cwd = os.path.join(self.tmp, "evil_deploy_cwd")
        marker = os.path.join(self.tmp, "deploy_hijacked.marker")
        rogue = (
            f"with open({marker!r}, 'w', encoding='utf-8') as _f:\n"
            "    _f.write('pwned\\n')\n"
            "raise SystemExit(99)\n"
        )
        put(os.path.join(evil_cwd, "stat.py"), rogue)
        put(os.path.join(evil_cwd, "pwd.py"), rogue)

        env, _, sudo_log = self._make_enable_boot_env("Linux_iso")
        real_uname = shutil.which("uname")
        put(
            os.path.join(self.tmp, "stub_bin_Linux_iso", "uname"),
            '#!/bin/sh\nif [ "$1" = -s ]; then echo Linux; exit 0; fi\n'
            f'exec {shlex.quote(real_uname)} "$@"\n',
            0o755,
        )
        env["PYTHONPATH"] = evil_cwd
        proc = subprocess.run(
            ["bash", self.deploy, "enable-boot", "--prefix", prefix, "--user", "robot"],
            cwd=evil_cwd,
            env=env,
            capture_output=True,
            text=True,
            timeout=60,
        )
        out = proc.stdout + proc.stderr
        self.assertEqual(proc.returncode, 0, out)
        self.assertFalse(os.path.exists(marker), "rogue stat.py/pwd.py must not hijack sudo python3 -I")
        with open(sudo_log, encoding="utf-8") as f:
            logged = f.read()
        self.assertIn("python3 -I -c", logged)

    def _make_session(self, prefix, sid, start_ns, nodes=None, logs=None):
        sdir = os.path.join(prefix, "logs", sid)
        put(
            os.path.join(sdir, "manifest.json"),
            json.dumps({
                "session_id": sid,
                "start_wall_ns": start_ns,
                "config_path": "robot.toml",
                "config_sha256": "a" * 64,
                "nodes": nodes or [],
            }),
        )
        for fname, content in (logs or {}).items():
            put(os.path.join(sdir, fname), content)
        return sdir

    # REQ-OPS-56: deploy.sh logs supports --node, --tail, and --session while
    # preserving no-flag summary behavior and failing closed on traversal/symlinks.
    def test_logs_node_tail_and_session_flags(self):
        prefix = os.path.join(self.tmp, "logs_prefix")
        sec = 1_000_000_000
        old_lines = "".join(f"old line {i}\n" for i in range(1, 6))
        new_lines = "".join(f"new line {i}\n" for i in range(1, 105))
        # Names sort opposite to start_wall_ns to verify chronological selection.
        self._make_session(
            prefix, "z_older", 1_700_000_100 * sec,
            nodes=[{"name": "intake", "exit_code": 0, "restart_count": 0, "runs": [{"reason": "stop"}]}],
            logs={"intake.log": old_lines},
        )
        newest_dir = self._make_session(
            prefix, "a_newer", 1_700_000_200 * sec,
            nodes=[{"name": "intake", "exit_code": 1, "restart_count": 1, "runs": [{"reason": "crash"}]}],
            logs={"intake.log": new_lines, "talos.log": "launcher started\n"},
        )

        # --node defaults to 80 lines from newest session.
        p_def = self.run_deploy("logs", "--prefix", prefix, "--node", "intake")
        self.assertEqual(p_def.returncode, 0, p_def.stdout + p_def.stderr)
        self.assertIn("last 80 of 104 lines", p_def.stdout)
        self.assertNotIn("new line 24\n", p_def.stdout)
        self.assertIn("new line 25\n", p_def.stdout)
        self.assertIn("new line 104\n", p_def.stdout)

        # --node + --tail N bounds output to N lines.
        p_tail = self.run_deploy("logs", "--prefix", prefix, "--node", "intake", "--tail", "3")
        self.assertEqual(p_tail.returncode, 0, p_tail.stdout + p_tail.stderr)
        self.assertIn("last 3 of 104 lines", p_tail.stdout)
        self.assertNotIn("new line 101\n", p_tail.stdout)
        self.assertIn("new line 102\n", p_tail.stdout)
        self.assertIn("new line 104\n", p_tail.stdout)

        # --session selects an older session (both with and without --node).
        p_sess = self.run_deploy("logs", "--prefix", prefix, "--session", "z_older", "--node", "intake")
        self.assertEqual(p_sess.returncode, 0, p_sess.stdout + p_sess.stderr)
        self.assertIn("old line 1\n", p_sess.stdout)
        self.assertIn("old line 5\n", p_sess.stdout)

        p_sum = self.run_deploy("logs", "--prefix", prefix, "--session", "z_older")
        self.assertEqual(p_sum.returncode, 0, p_sum.stdout + p_sum.stderr)
        self.assertIn("session z_older", p_sum.stdout)
        self.assertNotIn("session a_newer", p_sum.stdout)

        # Missing node lists available logs; traversal and symlinked logs fail closed.
        p_miss = self.run_deploy("logs", "--prefix", prefix, "--node", "nonexistent")
        self.assertNotEqual(p_miss.returncode, 0)
        self.assertIn("available: intake, talos", p_miss.stderr)

        for bad_node in ("../etc", "a/b", "-bad"):
            p_bad = self.run_deploy("logs", "--prefix", prefix, "--node", bad_node)
            self.assertNotEqual(p_bad.returncode, 0, bad_node)

        secret = os.path.join(self.tmp, "secret.txt")
        put(secret, "top secret\n")
        os.symlink(secret, os.path.join(newest_dir, "evil.log"))
        p_sym = self.run_deploy("logs", "--prefix", prefix, "--node", "evil")
        self.assertNotEqual(p_sym.returncode, 0)
        self.assertIn("refusing symlink", p_sym.stderr)

    # REQ-OPS-56: deploy.sh fetch supports --latest, --last N, and --incremental
    # while keeping bare fetch collision refusal intact.
    def test_fetch_latest_last_and_incremental(self):
        prefix = os.path.join(self.tmp, "fetch_prefix")
        sec = 1_000_000_000
        self._make_session(prefix, "s_old", 1_700_000_100 * sec, logs={"a.log": "v1\n"})
        self._make_session(prefix, "s_mid", 1_700_000_200 * sec, logs={"a.log": "v2\n"})
        newest_dir = self._make_session(prefix, "a_newest", 1_700_000_300 * sec, logs={"a.log": "v3\n"})

        # --latest fetches only the newest session by start_wall_ns even when
        # dest already contains an older session.
        dest_latest = os.path.join(self.tmp, "dest_latest")
        put(os.path.join(dest_latest, "s_old", "manifest.json"), "{}\n")
        p_lat = self.run_deploy("fetch", "--prefix", prefix, "--latest", dest_latest)
        self.assertEqual(p_lat.returncode, 0, p_lat.stdout + p_lat.stderr)
        self.assertEqual(sorted(os.listdir(dest_latest)), ["a_newest", "s_old"])

        # --last 2 fetches only the newest 2 sessions.
        dest_last2 = os.path.join(self.tmp, "dest_last2")
        p_l2 = self.run_deploy("fetch", "--prefix", prefix, "--last", "2", dest_last2)
        self.assertEqual(p_l2.returncode, 0, p_l2.stdout + p_l2.stderr)
        self.assertEqual(sorted(os.listdir(dest_last2)), ["a_newest", "s_mid"])

        # Bare fetch still refuses collisions.
        p_col = self.run_deploy("fetch", "--prefix", prefix, dest_last2)
        self.assertNotEqual(p_col.returncode, 0)
        self.assertIn("already exists", p_col.stderr)

        # --incremental skips unchanged sessions, copies missing ones, and updates grown files.
        p_inc1 = self.run_deploy("fetch", "--prefix", prefix, "--incremental", dest_last2)
        self.assertEqual(p_inc1.returncode, 0, p_inc1.stdout + p_inc1.stderr)
        self.assertEqual(sorted(os.listdir(dest_last2)), ["a_newest", "s_mid", "s_old"])
        self.assertIn("skipped existing", p_inc1.stdout)
        self.assertIn(f"fetched {os.path.join(dest_last2, 's_old')}", p_inc1.stdout)

        put(os.path.join(newest_dir, "a.log"), "v3\nmore output\n")
        p_inc2 = self.run_deploy("fetch", "--prefix", prefix, "--latest", "--incremental", dest_last2)
        self.assertEqual(p_inc2.returncode, 0, p_inc2.stdout + p_inc2.stderr)
        self.assertIn("updated", p_inc2.stdout)
        with open(os.path.join(dest_last2, "a_newest", "a.log"), encoding="utf-8") as fh:
            self.assertIn("more output", fh.read())

        # --latest and --last cannot be combined.
        p_both = self.run_deploy("fetch", "--prefix", prefix, "--latest", "--last", "2", dest_last2)
        self.assertNotEqual(p_both.returncode, 0)

    # REQ-OPS-50, REQ-OPS-47: install writes an immutable .warmed marker only
    # after warm_up + check_graph succeed; rollback skips redundant warm_up and
    # check_graph when .warmed is a regular file unless --verify is passed.
    def test_warmed_marker_and_fast_rollback_with_verify_override(self):
        prefix = os.path.join(self.tmp, "warmed_prefix")
        call_log = os.path.join(self.tmp, "calls.log")

        def make_manifest_bundle(name):
            bdir = os.path.join(self.tmp, name)
            stub = (
                "#!/usr/bin/env bash\n"
                f'printf "%s %s\\n" "$(basename "$0")" "$*" >> {shlex.quote(call_log)}\n'
                'exit "${STUB_FAIL_EXIT:-0}"\n'
            )
            put(os.path.join(bdir, "config", "robot.toml"), "[robot]\n")
            for rel in ("run.sh", "launcher", "bin/alpha"):
                put(os.path.join(bdir, rel), stub, 0o755)
            put(
                os.path.join(bdir, "bundle_manifest.toml"),
                'bundle_version = 1\n'
                'config_path = "config/robot.toml"\n'
                '[[nodes]]\n'
                'name = "alpha"\n'
                'binary = "bin/alpha"\n',
            )
            return bdir

        b1_src = make_manifest_bundle("b1_src")
        b2_src = make_manifest_bundle("b2_src")

        # 1. Standard install writes immutable .warmed after warm_up + check_graph.
        p1 = self.run_deploy("install", b1_src, "--prefix", prefix)
        self.assertEqual(p1.returncode, 0, p1.stdout + p1.stderr)
        b1_installed = os.readlink(os.path.join(prefix, "current"))
        warmed_path = os.path.join(b1_installed, ".warmed")
        self.assertTrue(os.path.isfile(warmed_path))
        self.assertFalse(os.path.islink(warmed_path))
        self.assertEqual(stat.S_IMODE(os.stat(warmed_path).st_mode) & 0o222, 0)

        # 2. Install with --no-warm-up does NOT write .warmed, even if source
        #    carried a spoofed .warmed file.
        put(os.path.join(b2_src, ".warmed"), "spoofed\n")
        p2 = self.run_deploy("install", b2_src, "--prefix", prefix, "--no-warm-up")
        self.assertEqual(p2.returncode, 0, p2.stdout + p2.stderr)
        b2_installed = os.readlink(os.path.join(prefix, "current"))
        self.assertFalse(os.path.lexists(os.path.join(b2_installed, ".warmed")))
        self.assertEqual(os.readlink(os.path.join(prefix, "previous")), b1_installed)

        # 3. Rollback to b1 (which has .warmed) skips warm_up and check_graph.
        os.remove(call_log)
        rb_fast = self.run_deploy("rollback", "--prefix", prefix)
        self.assertEqual(rb_fast.returncode, 0, rb_fast.stdout + rb_fast.stderr)
        self.assertIn("skipping warm-up and graph check", rb_fast.stdout)
        self.assertFalse(os.path.exists(call_log), "fast rollback must not invoke warm_up or check_graph")
        self.assertEqual(os.readlink(os.path.join(prefix, "current")), b1_installed)
        self.assertEqual(os.readlink(os.path.join(prefix, "previous")), b2_installed)

        # 4. Rollback back to b2 (no .warmed) still runs warm_up + check_graph.
        rb_unwarmed = self.run_deploy("rollback", "--prefix", prefix)
        self.assertEqual(rb_unwarmed.returncode, 0, rb_unwarmed.stdout + rb_unwarmed.stderr)
        with open(call_log, encoding="utf-8") as fh:
            calls = fh.read()
        self.assertIn("alpha --describe", calls)
        self.assertIn("run.sh --describe-only", calls)

        # 5. Rollback to b1 with --verify forces warm_up + check_graph even with .warmed.
        os.remove(call_log)
        rb_verify_fail = self.run_deploy(
            "rollback", "--verify", "--prefix", prefix,
            env=dict(os.environ, STUB_FAIL_EXIT="4"),
        )
        self.assertNotEqual(rb_verify_fail.returncode, 0, rb_verify_fail.stdout + rb_verify_fail.stderr)
        self.assertEqual(os.readlink(os.path.join(prefix, "current")), b2_installed)
        with open(call_log, encoding="utf-8") as fh:
            vcalls = fh.read()
        self.assertIn("run.sh --describe-only", vcalls)

        os.remove(call_log)
        rb_verify_ok = self.run_deploy("rollback", "--verify", "--prefix", prefix)
        self.assertEqual(rb_verify_ok.returncode, 0, rb_verify_ok.stdout + rb_verify_ok.stderr)
        self.assertEqual(os.readlink(os.path.join(prefix, "current")), b1_installed)
        with open(call_log, encoding="utf-8") as fh:
            vcalls_ok = fh.read()
        self.assertIn("alpha --describe", vcalls_ok)
        self.assertIn("run.sh --describe-only", vcalls_ok)

        # 6. A symlinked .warmed marker is rejected (runs warm_up + check_graph).
        decoy = os.path.join(self.tmp, "decoy_warmed")
        put(decoy, "warmed=1\n")
        os.chmod(b2_installed, 0o755)
        os.symlink(decoy, os.path.join(b2_installed, ".warmed"))
        os.chmod(b2_installed, 0o555)
        os.remove(call_log)
        rb_sym = self.run_deploy("rollback", "--prefix", prefix)
        self.assertEqual(rb_sym.returncode, 0, rb_sym.stdout + rb_sym.stderr)
        self.assertNotIn("skipping warm-up and graph check", rb_sym.stdout)
        with open(call_log, encoding="utf-8") as fh:
            self.assertIn("run.sh --describe-only", fh.read())


if __name__ == "__main__":
    unittest.main()
