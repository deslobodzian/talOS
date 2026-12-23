"""Tests for sim.sh --config, failed-build diagnostics, CLI flags and
fast-path stops.

Each runs sim.sh in sim_sh_test_support's scratch workspace. The cases that
wait on sim.sh's real-time stop are //tools:sim_sh_stop_test's.
"""

import glob
import os
import shlex
import shutil
import unittest

from tools import sharded_test_loader
from tools.sim_sh_test_support import CONFIG, ROBOT, SimShTestCase, put
from tools.test_support import run_cli

NO_GATEWAY_EFFECTIVE = {"robot": {}, "studio": {}}
DEFAULT_TIMEOUT_S = 60
FAST_TIMEOUT_S = 15
SHORT_TIMEOUT_S = 8


class SimShConfigTest(SimShTestCase):
    def _run_sim_args(self, *args, log_name=None, timeout=DEFAULT_TIMEOUT_S,
                      drop_log_dir=False):
        env = self.sim_env(log_name)
        if drop_log_dir:
            env.pop("TALOS_SIM_LOG_DIR", None)
        return run_cli(["bash", self.sim, *args], cwd=self.root, env=env,
                       timeout=timeout)

    # REQ-DEV-23
    def test_a_config_path_names_one_file_in_the_repository(self):
        # Relative to the root or the caller's directory, or absolute: the
        # manifest check and the launcher get it relative to the root, and
        # a current manifest passes the check (the resolver stub then stops
        # sim.sh).
        for config, cwd in ((CONFIG, self.root),
                            (CONFIG, os.path.join(self.root, "sub")),
                            ("robot.toml", os.path.join(self.root, "bot")),
                            (os.path.join(self.root, CONFIG), self.tmp)):
            with self.subTest(config=config, cwd=cwd):
                status, output, checked = self.run_sim(config, cwd)
                self.assertEqual(checked, ["--check", CONFIG], output)
                self.assertNotEqual(status, 0)
                self.assertIn(f"cannot resolve {CONFIG}", output)

    # REQ-DEV-23
    def test_a_resolver_failure_is_one_line_with_its_reason(self):
        # The resolver stub fails as the real one does on a config it cannot
        # load: its reason on stderr, nothing on stdout, exit 1. sim.sh
        # reports that reason in its own one line and exits 1, without
        # handing the empty output to its JSON reader.
        status, output, _ = self.run_sim(CONFIG, self.root)
        self.assertEqual(status, 1, output)
        lines = [line for line in output.splitlines()
                 if line.strip() and not line.startswith("\x1b[1;36m==>")]
        self.assertEqual(len(lines), 1, output)
        self.assertIn(f"cannot resolve {CONFIG}", lines[0])
        self.assertIn("resolver stub: stop here", lines[0])

    # REQ-DEV-23
    def test_refuses_an_ambiguous_missing_or_outside_config_unchecked(self):
        # A relative path naming a different file under the root and under
        # the caller's directory would silently run the root's.
        shadow = os.path.join(self.root, "sub", CONFIG)
        put(shadow, ROBOT)
        outside = os.path.join(self.tmp, "elsewhere", "robot.toml")
        put(outside, ROBOT)
        for config, cwd, named in (
                (CONFIG, os.path.join(self.root, "sub"), shadow),
                ("missing.toml", self.root, "missing.toml"),
                (outside, self.root, outside)):
            with self.subTest(config=config):
                status, output, checked = self.run_sim(config, cwd)
                self.assertEqual(status, 1, output)
                self.assertEqual(checked, [], output)
                self.assertIn(named, output)

    # REQ-DEV-23
    def test_refuses_a_stale_manifest_naming_the_regenerate_command(self):
        with open(os.path.join(self.root, CONFIG), "a",
                  encoding="utf-8") as f:
            f.write('\n[subsystems.wrist]\nnode = "//bot:wrist"\n')
        status, output, checked = self.run_sim(CONFIG, self.root)
        self.assertEqual(status, 1, output)
        self.assertEqual(checked, ["--check", CONFIG])
        self.assertIn(f"bazel run //tools:sync_manifest -- {CONFIG}", output)
        self.assertNotIn("cannot resolve", output)

    # REQ-DEV-05
    def test_failed_build_prints_last_60_lines_and_build_log_path(self):
        # A failing `bazel build` in sim.sh writes its full output to
        # $TALOS_SIM_LOG_DIR/<session_id>/sim/build.log, prints only the last
        # 60 lines to stderr, and names the log's path in the fatal error.
        self._setup_fast_stubs(bazel_body=(
            'if [ "$1" = build ]; then\n'
            '  i=1\n'
            '  while [ "$i" -le 80 ]; do\n'
            '    printf "build-line-%02d\\n" "$i"\n'
            '    i=$((i + 1))\n'
            '  done\n'
            '  exit 1\n'
            'fi\n'
            '[ "$1" = run ] && exit 0\n'
            'echo "bazel stub: $*" >&2; exit 97\n'
        ))
        log_root = os.path.join(self.tmp, "sim_logs")
        proc = self._run_sim_args("--config", CONFIG, "--sim-gateway",
                                  "--no-studio", log_name="sim_logs")
        self.assertEqual(proc.returncode, 1, proc.stdout + proc.stderr)
        logs = glob.glob(os.path.join(log_root, "*", "sim", "build.log"))
        self.assertEqual(len(logs), 1,
                         f"expected build.log under {log_root}: {proc.stderr}")
        build_log = logs[0]
        self.assertIn(build_log, proc.stderr)
        self.assertNotIn("build-line-20", proc.stderr)
        self.assertIn("build-line-21", proc.stderr)
        self.assertIn("build-line-80", proc.stderr)
        with open(build_log, encoding="utf-8") as f:
            recorded = f.read().splitlines()
        self.assertEqual(len(recorded), 80)
        self.assertEqual(recorded[0], "build-line-01")
        self.assertEqual(recorded[-1], "build-line-80")

    # REQ-DEV-05
    def test_missing_value_for_duration_s_or_http_port_exits_2(self):
        for flag in ("--duration-s", "--http-port"):
            with self.subTest(flag=flag):
                proc = self._run_sim_args(flag, timeout=FAST_TIMEOUT_S)
                self.assertEqual(proc.returncode, 2, proc.stdout + proc.stderr)
                self.assertIn(f"{flag} needs an argument", proc.stderr)
                self.assertNotIn("unbound variable", proc.stderr)

    # REQ-DEV-05, REQ-DEV-23
    def test_defaults_http_port_from_resolved_studio_config(self):
        port_cfg = self.listening_port()
        port_cli = self.listening_port()
        self._setup_fast_stubs(effective={
            "robot": {"sim_gateway": "//talOS/simulation:sim_gateway"},
            "studio": {"http_port": port_cfg},
        })
        launcher_args = os.path.join(self.tmp, "launcher_args")
        self.write_graph_launcher(argv_file=launcher_args, after_graph="exit 0\n")

        # Without --http-port: sim.sh must poll the config's [studio] http_port
        # (and not override it on the launcher command line).
        proc = self._run_sim_args("--config", CONFIG, "--sim-gateway",
                                  "--no-open", log_name="sim_logs_studio_port",
                                  timeout=SHORT_TIMEOUT_S)
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
        self.assertIn(f"Studio on http://localhost:{port_cfg}", proc.stdout)
        with open(launcher_args, encoding="utf-8") as f:
            args_default = f.read()
        self.assertNotIn("--studio-http-port", args_default)

        # With explicit --http-port: sim.sh polls and forwards that port.
        proc2 = self._run_sim_args("--config", CONFIG, "--sim-gateway",
                                   "--no-open", "--http-port", str(port_cli),
                                   log_name="sim_logs_studio_port",
                                   timeout=SHORT_TIMEOUT_S)
        self.assertEqual(proc2.returncode, 0, proc2.stdout + proc2.stderr)
        self.assertIn(f"Studio on http://localhost:{port_cli}", proc2.stdout)
        with open(launcher_args, encoding="utf-8") as f:
            args_cli = f.read()
        self.assertIn(f"--studio-http-port {port_cli}", args_cli)

    # REQ-DEV-05
    def test_sim_gateway_forwards_schedules_gateway_args_and_default_output_dir(
            self):
        # sim.sh --sim-gateway forwards --mode-schedule, --joystick-schedule,
        # and repeatable --gateway-arg (e.g. --fault-schedule) to the launcher
        # via --sim-gateway-arg, and defaults --output-dir to /tmp/talos_logs
        # when TALOS_SIM_LOG_DIR is unset.
        self._setup_fast_stubs()
        launcher_args = os.path.join(self.tmp, "launcher_argv")
        self.write_graph_launcher(argv_file=launcher_args, argv_lines=True,
                                  after_graph="exit 0\n")

        mode_schedule = "disabled:1,teleop:5"
        joystick_schedule = (
            "0:axes=0;buttons=0;pov=-1|2:axes=0;buttons=4;pov=-1")
        fault_schedule = "1.0:disconnect:arm_motor"

        proc = self._run_sim_args(
            "--config", CONFIG, "--sim-gateway", "--no-studio",
            "--mode-schedule", mode_schedule,
            "--joystick-schedule", joystick_schedule,
            "--gateway-arg", "--fault-schedule",
            "--gateway-arg", fault_schedule,
            timeout=FAST_TIMEOUT_S, drop_log_dir=True)
        if os.path.exists(launcher_args):
            with open(launcher_args, encoding="utf-8") as f:
                argv = f.read().splitlines()
            if "--output-dir" in argv and "--session-id" in argv:
                out_dir = argv[argv.index("--output-dir") + 1]
                session_id = argv[argv.index("--session-id") + 1]
                self.addCleanup(
                    shutil.rmtree, os.path.join(out_dir, session_id), True)
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
        with open(launcher_args, encoding="utf-8") as f:
            argv = f.read().splitlines()

        self.assertIn("--start-sim-gateway", argv)
        out_dir = argv[argv.index("--output-dir") + 1]
        session_id = argv[argv.index("--session-id") + 1]
        self.assertEqual(out_dir, "/tmp/talos_logs", argv)
        self.assertIn(f"session logs in /tmp/talos_logs/{session_id}",
                      proc.stdout)

        gateway_args = [
            argv[i + 1] for i in range(len(argv) - 1)
            if argv[i] == "--sim-gateway-arg"
        ]
        self.assertIn("--physics", gateway_args)
        for flag, value in (
                ("--mode-schedule", mode_schedule),
                ("--joystick-schedule", joystick_schedule),
                ("--fault-schedule", fault_schedule)):
            with self.subTest(flag=flag):
                self.assertIn(flag, gateway_args)
                idx = gateway_args.index(flag)
                self.assertLess(idx + 1, len(gateway_args), gateway_args)
                self.assertEqual(gateway_args[idx + 1], value, gateway_args)

    # REQ-DEV-05, REQ-OPS-08
    def test_clean_launcher_exit_skips_cleanup_sleep(self):
        self._setup_fast_stubs()
        real_sleep = shutil.which("sleep")
        self.assertIsNotNone(real_sleep)
        exited_marker = os.path.join(self.tmp, "launcher_exited")
        post_sleep_log = os.path.join(self.tmp, "post_exit_sleeps.log")
        self.fake_bin.add(
            "sleep",
            f'if [ -f {shlex.quote(exited_marker)} ] && [ "$1" != "0.5" ]; then\n'
            f'  printf "%s\\n" "$*" >> {shlex.quote(post_sleep_log)}\n'
            "fi\n"
            f'exec {shlex.quote(real_sleep)} "$@"\n',
        )
        self.write_graph_launcher(
            after_graph=f"echo done > {shlex.quote(exited_marker)}\nexit 0\n")
        proc = self._run_sim_args("--config", CONFIG, "--sim-gateway",
                                  "--no-studio", log_name="sim_logs_clean_exit",
                                  timeout=10)
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
        self.assertFalse(
            os.path.exists(post_sleep_log),
            "teardown should not sleep after the launcher already exited",
        )

    # REQ-DEV-05, REQ-DEV-06
    def test_studio_wait_exits_promptly_when_launcher_exits_early(self):
        unused_port = self.unused_port()
        self._setup_fast_stubs()
        self.write_graph_launcher(after_graph="exit 1\n")
        proc = self._run_sim_args(
            "--config", CONFIG, "--sim-gateway", "--no-open",
            "--http-port", str(unused_port),
            log_name="sim_logs_studio_early", timeout=5)
        self.assertEqual(proc.returncode, 1, proc.stdout + proc.stderr)

    # REQ-DEV-05
    def test_sim_gateway_forwards_gamepad_alliance_duration_and_no_studio(self):
        self._setup_fast_stubs()
        launcher_args = os.path.join(self.tmp, "launcher_argv_flags")
        self.write_graph_launcher(argv_file=launcher_args, argv_lines=True,
                                  after_graph="exit 0\n")

        # Default --gamepad (auto when followed by another flag), --alliance,
        # --duration-s, --no-studio, and --gateway-arg forwarding.
        proc = self._run_sim_args(
            "--config", CONFIG, "--sim-gateway", "--gamepad", "--no-studio",
            "--alliance", "red", "--duration-s", "30",
            "--gateway-arg", "--seed", "--gateway-arg", "42",
            log_name="sim_logs_flags_1", timeout=FAST_TIMEOUT_S)
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
        with open(launcher_args, encoding="utf-8") as f:
            argv = f.read().splitlines()
        self.assertNotIn("--start-studio-bridge", argv)
        self.assertIn("--duration-s", argv)
        self.assertEqual(argv[argv.index("--duration-s") + 1], "30")
        gw = [argv[i + 1] for i in range(len(argv) - 1)
              if argv[i] == "--sim-gateway-arg"]
        for flag, val in (("--gamepad", "auto"), ("--alliance", "red"),
                          ("--seed", "42")):
            self.assertIn(flag, gw)
            self.assertEqual(gw[gw.index(flag) + 1], val, gw)

        # Explicit --gamepad=/dev/input/js0 and trailing --gamepad (end of argv).
        for gp_args, expected_gp in (
                (["--gamepad=/dev/input/js0"], "/dev/input/js0"),
                (["--gamepad"], "auto")):
            with self.subTest(gp_args=gp_args):
                proc2 = self._run_sim_args(
                    "--config", CONFIG, "--sim-gateway", "--no-studio",
                    *gp_args, log_name="sim_logs_flags_gp",
                    timeout=FAST_TIMEOUT_S)
                self.assertEqual(proc2.returncode, 0, proc2.stdout + proc2.stderr)
                with open(launcher_args, encoding="utf-8") as f:
                    argv2 = f.read().splitlines()
                gw2 = [argv2[i + 1] for i in range(len(argv2) - 1)
                       if argv2[i] == "--sim-gateway-arg"]
                self.assertIn("--gamepad", gw2)
                self.assertEqual(gw2[gw2.index("--gamepad") + 1], expected_gp)

    # REQ-DEV-05
    def test_cli_validation_and_error_exit_paths(self):
        for args, expected_rc, needle in (
                (("--unknown-flag",), 2, "unknown argument"),
                (("--rio",), 2, "unknown argument"),
                (("--no-gateway", "--gateway-arg", "--foo"), 2,
                 "--gateway-arg requires --sim-gateway"),
                (("--no-gateway", "--gamepad"), 2,
                 "--gamepad requires --sim-gateway"),
                (("--gamepad=",), 2, "--gamepad needs a non-empty spec"),
                (("--no-gateway", "--alliance", "red"), 2,
                 "--alliance requires --sim-gateway"),
                (("--no-gateway", "--mode-schedule", "teleop:5"), 2,
                 "--mode-schedule requires --sim-gateway"),
                (("--no-gateway", "--joystick-schedule",
                  "0:axes=0;buttons=0;pov=-1"), 2,
                 "--joystick-schedule requires --sim-gateway"),
                (("--config",), 2, "--config needs an argument"),
                (("--gateway-arg",), 2, "--gateway-arg needs an argument"),
                (("--mode-schedule",), 2, "--mode-schedule needs an argument"),
                (("--joystick-schedule",), 2,
                 "--joystick-schedule needs an argument"),
                (("--alliance",), 2, "--alliance needs an argument"),
        ):
            with self.subTest(args=args):
                proc = self._run_sim_args(*args, timeout=FAST_TIMEOUT_S)
                self.assertEqual(proc.returncode, expected_rc,
                                 proc.stdout + proc.stderr)
                self.assertIn(needle, proc.stderr)

        # --sim-gateway fails closed when config sets no [robot] sim_gateway.
        self._setup_fast_stubs(effective=NO_GATEWAY_EFFECTIVE)
        proc = self._run_sim_args(
            "--config", CONFIG, "--sim-gateway", "--no-studio",
            log_name="sim_logs_no_gw", timeout=FAST_TIMEOUT_S)
        self.assertEqual(proc.returncode, 1, proc.stdout + proc.stderr)
        self.assertIn("sets no [robot] sim_gateway", proc.stderr)


if __name__ == "__main__":
    unittest.main(testLoader=sharded_test_loader.bazel_test_loader())
