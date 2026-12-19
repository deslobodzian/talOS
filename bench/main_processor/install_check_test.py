"""tools/deploy.sh install selects only a bundle its own launcher accepts.

The bench robot's deployable bundle installs and is selected, showing
nothing of the launcher's but its warnings; a copy whose graph the launcher
accepts with a warning installs and shows it; a copy with a misspelled
parameter is refused with the launcher's own finding, and `current` stays
on the bundle installed before."""

import getpass
import os
import select
import shutil
import signal
import subprocess
import sys
import tempfile
import tomllib
import unittest

from python.runfiles import runfiles

from bench.main_processor.bundle_test_support import (
    SHORT_DEPLOY_TIMEOUT_S,
    assert_empty_install,
    deploy_script,
    make_minimal_bundle,
    refresh_bundle_config_sha256,
    replace_in_file,
    run_deploy,
    write_executable,
    write_file,
)


class InstallCheckTest(unittest.TestCase):
    def setUp(self):
        self.src = runfiles.Create().Rlocation("_main/bench/main_processor/bench_bundle")
        with open(os.path.join(self.src, "bundle_manifest.toml"), "rb") as f:
            self.config = tomllib.load(f)["config_path"]
        tmp = tempfile.TemporaryDirectory(ignore_cleanup_errors=True)
        self.addCleanup(tmp.cleanup)
        self.tmp = tmp.name

    def deploy(self, *args, prefix=None, env=None, timeout=120):
        return run_deploy(
            *args, "--no-warm-up",
            prefix=prefix or os.path.join(self.tmp, "prefix"),
            env=env, timeout=timeout)

    def copy_bench(self, name):
        dest = os.path.join(self.tmp, name)
        shutil.copytree(self.src, dest)
        return dest

    def add_motor_typo(self, bundle_dir):
        motor = os.path.join(bundle_dir, os.path.dirname(self.config),
                             "subsystems", "motor.toml")
        replace_in_file(
            self, motor, "max_bench_voltage_v = 2.0\n",
            "max_bench_voltage_v = 2.0\nmax_bench_voltag_v = 2.0\n")
        refresh_bundle_config_sha256(bundle_dir)

    def simulation_only(self, bundle):
        robot = os.path.join(bundle, os.path.dirname(self.config), "robot.toml")
        replace_in_file(self, robot, "[robot]\n",
                        "[robot]\nsimulation_only = true\n", count=1)
        refresh_bundle_config_sha256(bundle)

    # REQ-OPS-50, REQ-OPS-01, REQ-CONTRACT-09: install selects only a bundle its own
    # launcher accepts, so the boot service never restarts a launcher that
    # refuses every launch.
    def test_install_refuses_a_bundle_the_launcher_refuses(self):
        prefix = os.path.join(self.tmp, "prefix")
        current = os.path.join(prefix, "current")
        shown = lambda proc: [line for line in proc.stdout.splitlines()
                              if line.startswith("  | ")]

        proc = self.deploy("install", self.src, prefix=prefix)
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
        good = os.readlink(current)
        for line in shown(proc):
            self.assertTrue(line.startswith("  |   warning: "), proc.stdout)

        # A graph accepted with a warning installs and shows the warning.
        warned = self.copy_bench("warned")
        replace_in_file(
            self, os.path.join(warned, os.path.dirname(self.config), "robot.toml"),
            'teleop = ["teleop"]\n', 'teleop = ["teleop", "align"]\n')
        refresh_bundle_config_sha256(warned)
        proc = self.deploy("install", warned,
                           prefix=os.path.join(self.tmp, "warned_prefix"))
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
        lines = shown(proc)
        self.assertTrue(any("/target/align" in line for line in lines), proc.stdout)
        for line in lines:
            self.assertTrue(line.startswith("  |   warning: "), proc.stdout)

        # Misspelled parameter is refused; `current` stays on `good`.
        bad = self.copy_bench("bad")
        self.add_motor_typo(bad)
        proc = self.deploy("install", bad, prefix=prefix)
        out = proc.stdout + proc.stderr
        self.assertNotEqual(proc.returncode, 0, out)
        for needle in ("max_bench_voltag_v", "refusing to start",
                       f"{bad} not installed", f"; current stays {good}\n"):
            self.assertIn(needle, out)
        self.assertNotIn("did not answer --describe", out)
        self.assertNotIn("(not described)", out)
        self.assertEqual(os.readlink(current), good, out)
        self.assertFalse(os.path.lexists(os.path.join(prefix, "previous")), out)
        self.assertEqual(os.listdir(os.path.join(prefix, "bundles")),
                         [os.path.basename(good)], out)

    # REQ-OPS-50, REQ-SAFE-40: install and rollback refuse simulation_only configs.
    def test_install_and_rollback_refuse_a_simulation_only_config(self):
        prefix = os.path.join(self.tmp, "prefix")
        current = os.path.join(prefix, "current")
        previous = os.path.join(prefix, "previous")
        reason = "sets [robot] simulation_only = true"
        simulation = self.copy_bench("simulation")
        self.simulation_only(simulation)
        proc = self.deploy("install", simulation)
        out = proc.stdout + proc.stderr
        self.assertNotEqual(proc.returncode, 0, out)
        self.assertIn(reason, out)
        self.assertIn(f"{simulation} not installed", out)
        self.assertFalse(os.path.lexists(current), out)

        for _ in range(2):
            proc = self.deploy("install", self.src)
            self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
        old, new = os.readlink(previous), os.readlink(current)
        self.simulation_only(os.path.join(prefix, old))
        proc = self.deploy("rollback")
        out = proc.stdout + proc.stderr
        self.assertNotEqual(proc.returncode, 0, out)
        self.assertIn(reason, out)
        self.assertEqual(os.readlink(current), new, out)
        self.assertEqual(os.readlink(previous), old, out)

    # REQ-OPS-50: fallback --describe-only when launcher predates --describe-as-launch.
    def test_a_launcher_without_describe_as_launch_is_checked_without_it(self):
        def wrap_old_launcher(bundle_dir):
            launcher = os.path.join(bundle_dir, "launcher")
            os.rename(launcher, launcher + ".real")
            write_executable(
                launcher,
                '#!/usr/bin/env bash\nfor arg in "$@"; do\n'
                '  if [ "$arg" = --describe-as-launch ]; then\n'
                '    echo "launcher error: unknown argument: $arg" >&2\n'
                "    exit 1\n  fi\ndone\n"
                'exec "$(dirname "$0")/launcher.real" "$@"\n',
            )

        old = self.copy_bench("old")
        wrap_old_launcher(old)
        proc = self.deploy("install", old)
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
        self.assertIn("predates --describe-as-launch", proc.stderr)
        self.assertIn("the launcher accepts the graph", proc.stdout)

        broken = self.copy_bench("old_broken")
        wrap_old_launcher(broken)
        self.add_motor_typo(broken)
        broken_prefix = os.path.join(self.tmp, "broken_prefix")
        proc = self.deploy("install", broken, prefix=broken_prefix)
        out = proc.stdout + proc.stderr
        self.assertNotEqual(proc.returncode, 0, out)
        self.assertIn("predates --describe-as-launch", proc.stderr)
        for needle in ("max_bench_voltag_v", "refusing to start", f"{broken} not installed"):
            self.assertIn(needle, out)
        assert_empty_install(self, broken_prefix, out)

    # REQ-OPS-48: install copies leaving links as files, keeps internal links,
    # and refuses broken/looping/special/ancestor links before writing.
    def test_install_copies_links_that_leave_the_bundle_as_files(self):
        src = make_minimal_bundle(os.path.join(self.tmp, "bundle"),
                                  {"config/robot.toml": "[robot]\n"})
        build_tree = os.path.join(self.tmp, "build_tree")
        write_file(os.path.join(build_tree, "node"), "built\n")
        os.symlink(os.path.join(build_tree, "node"), os.path.join(src, "node"))
        os.symlink("config/robot.toml", os.path.join(src, "robot.toml"))
        prefix = os.path.join(self.tmp, "link_prefix")
        current = os.path.join(prefix, "current")

        proc = self.deploy("install", src, prefix=prefix, timeout=SHORT_DEPLOY_TIMEOUT_S)
        out = proc.stdout + proc.stderr
        self.assertEqual(proc.returncode, 0, out)
        installed = os.readlink(current)
        node = os.path.join(installed, "node")
        self.assertFalse(os.path.islink(node), out)
        self.assertEqual(open(node, encoding="utf-8").read(), "built\n")
        self.assertEqual(os.readlink(os.path.join(installed, "robot.toml")),
                         "config/robot.toml", out)

        libs = os.path.join(build_tree, "libs")
        os.makedirs(libs)
        os.symlink(os.path.join(build_tree, "cleaned"), os.path.join(libs, "gone"))
        loop = os.path.join(build_tree, "loop")
        os.makedirs(loop)
        os.symlink(".", os.path.join(loop, "self"))
        os.mkfifo(os.path.join(build_tree, "pipe"))

        for link, target, named in (
            ("missing_library", os.path.join(build_tree, "cleaned"), "missing_library"),
            ("libs", libs, "libs/gone"),
            ("loop", loop, "loop/self"),
            ("pipe", os.path.join(build_tree, "pipe"), "pipe"),
            ("up", self.tmp, "up"),
        ):
            os.symlink(target, os.path.join(src, link))
            proc = self.deploy("install", src, prefix=prefix, timeout=SHORT_DEPLOY_TIMEOUT_S)
            os.unlink(os.path.join(src, link))
            out = f"{link}: " + proc.stdout + proc.stderr
            self.assertNotEqual(proc.returncode, 0, out)
            self.assertIn(f"error: {named} -> ", out)
            self.assertEqual(os.readlink(current), installed, out)
            self.assertEqual(os.listdir(os.path.join(prefix, "bundles")),
                             [os.path.basename(installed)], out)

    # REQ-OPS-48: install refuses a bundle whose #!/usr/bin/env python3 cannot
    # be found on the boot service PATH, and succeeds once it can.
    def test_install_refuses_an_interpreter_the_service_cannot_find(self):
        src = make_minimal_bundle(
            os.path.join(self.tmp, "bundle"),
            {"bin/vision": ("#!/usr/bin/env python3\n", 0o755)})
        service_bin = os.path.join(self.tmp, "service_bin")
        os.makedirs(service_bin)
        prefix = os.path.join(self.tmp, "svc_prefix")
        env = dict(os.environ, TALOS_DEPLOY_SERVICE_PATH=service_bin)

        proc = self.deploy("install", src, prefix=prefix, env=env,
                           timeout=SHORT_DEPLOY_TIMEOUT_S)
        out = proc.stdout + proc.stderr
        self.assertNotEqual(proc.returncode, 0, out)
        for needle in ("python3", "bin/vision", service_bin):
            self.assertIn(needle, out)
        self.assertFalse(os.path.lexists(prefix), out)

        os.symlink(os.path.realpath(sys.executable), os.path.join(service_bin, "python3"))
        proc = self.deploy("install", src, prefix=prefix, env=env,
                           timeout=SHORT_DEPLOY_TIMEOUT_S)
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
        self.assertTrue(os.path.islink(os.path.join(prefix, "current")))

    def test_enable_boot_checks_access_with_the_service_python(self):
        prefix = os.path.join(self.tmp, "boot_prefix")
        current = make_minimal_bundle(os.path.join(prefix, "current"))
        fake = os.path.join(self.tmp, "fake")
        service_bin = os.path.join(self.tmp, "service_bin")
        marker = os.path.join(self.tmp, "service_python_ran")
        write_executable(os.path.join(fake, "sudo"), '[ "$1" = "-u" ] || exit 1\nshift 2\nexec "$@"\n')
        write_executable(os.path.join(fake, "fdesetup"), "echo 'FileVault is Off.'\n")
        write_executable(
            os.path.join(service_bin, "python3"),
            f'echo "$@" > \'{marker}\'\nexec \'{os.path.realpath(sys.executable)}\' "$@"\n')
        proc = run_deploy(
            "enable-boot", "--user", getpass.getuser(), prefix=prefix,
            env=dict(os.environ, TALOS_DEPLOY_SERVICE_PATH=service_bin,
                     PATH=fake + os.pathsep + os.environ["PATH"]),
            timeout=SHORT_DEPLOY_TIMEOUT_S)
        out = proc.stdout + proc.stderr
        self.assertTrue(os.path.exists(marker), out)
        self.assertIn(current, open(marker, encoding="utf-8").read(), out)
        self.assertNotIn("service account cannot", out)

    def test_a_stopped_copy_is_removed(self):
        real_cp = shutil.which("cp")
        for number in (signal.SIGTERM, signal.SIGINT, signal.SIGHUP):
            with self.subTest(signal=number.name), tempfile.TemporaryDirectory(
                    ignore_cleanup_errors=True) as tmp:
                src = make_minimal_bundle(os.path.join(tmp, "bundle"))
                fake = os.path.join(tmp, "fake")
                write_executable(
                    os.path.join(fake, "cp"),
                    f'"{real_cp}" "$@" || exit\n'
                    'echo $$ > "$COPY_FIFO"\n'
                    "exec tail -f /dev/null\n")
                fifo = os.path.join(tmp, "copied")
                os.mkfifo(fifo)
                reader = os.open(fifo, os.O_RDWR | os.O_NONBLOCK)
                self.addCleanup(os.close, reader)
                prefix = os.path.join(tmp, "prefix")
                deploy = subprocess.Popen(
                    ["bash", deploy_script(), "install", src, "--prefix",
                     prefix, "--no-warm-up"],
                    env=dict(os.environ, COPY_FIFO=fifo,
                             PATH=fake + os.pathsep + os.environ["PATH"]),
                    stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
                self.addCleanup(deploy.kill)
                ready, _, _ = select.select([reader], [], [], 60)
                self.assertTrue(ready, "the copy never reached its end")
                copier = int(os.read(reader, 64).split()[0])
                deploy.send_signal(number)
                out, err = deploy.communicate(timeout=20)
                self.assertEqual(deploy.returncode, 128 + number, out + err)
                assert_empty_install(self, prefix, out + err)
                with self.assertRaises(ProcessLookupError,
                                       msg="the copy outlived deploy.sh"):
                    os.kill(copier, 0)

    def test_an_install_failing_after_its_copy_removes_it(self):
        real_cp = shutil.which("cp")
        fakes = {
            "run_sh": ("cp", f'"{real_cp}" "$@" || exit\nchmod a-x "$3/run.sh"\n'),
            "mktemp": ("mktemp", "exit 1\n"),
        }
        for case, (program, script) in fakes.items():
            with self.subTest(case=case), tempfile.TemporaryDirectory(
                    ignore_cleanup_errors=True) as tmp:
                src = make_minimal_bundle(os.path.join(tmp, "bundle"))
                fake = os.path.join(tmp, "fake")
                write_executable(os.path.join(fake, program), script)
                prefix = os.path.join(tmp, "prefix")
                proc = self.deploy(
                    "install", src, prefix=prefix,
                    env=dict(os.environ, PATH=fake + os.pathsep + os.environ["PATH"]),
                    timeout=SHORT_DEPLOY_TIMEOUT_S)
                out = proc.stdout + proc.stderr
                self.assertNotEqual(proc.returncode, 0, out)
                assert_empty_install(self, prefix, out)


if __name__ == "__main__":
    unittest.main()
