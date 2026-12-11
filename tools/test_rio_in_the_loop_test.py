"""Tests for tools/test_rio_in_the_loop.py's subject config and bring-up.

The RoboRIO-in-the-loop run (the real RoboRIO program against the Bazel-built
bridge and node) judges the subject on the robot's own settings. subject_config
narrows the bench config to the subject's subsystem by text; it must keep every
robot table, and refuse a table it does not know rather than drop it unseen.
Each scenario's RoboRIO program must start unconfigured: one that restored a
saved configuration enables on it and refuses the bridge's push of another, so
the run is refused. The judges of the RoboRIO program's States fail on the
readings a program without its own Driver Station gate would give. The run
waits for, then holds, its shared-memory namespace's launcher session lock,
the launcher's own, so it never shares topics with a session that is ending
or starting.

The module's real-clock reads and sleeps are for CI's rio-in-the-loop job;
this fast test replaces its `time` with fake_time(), so it reads no real clock
and waits for nothing (tools/lint_test_time_allowlist.txt's `fast:` lines).
"""

import fcntl
import os
import signal
import socket
import subprocess
import sys
import tempfile
import time
import types
import unittest
from pathlib import Path
from unittest import mock

from python.runfiles import runfiles

from tools import test_rio_in_the_loop as rio
from tools.rio_loop import (
    config as rio_config,
    judges as rio_judges,
    protocol as rio_protocol,
    session_lock as rio_lock,
)


def _refuse_to_wait(seconds):
    raise AssertionError(f"the fast lane waits for nothing: asked to wait "
                         f"{seconds} s")


def fake_time():
    """The module's `time` in this test: every clock reads one fixed
    instant, and a wait fails the test. A name of `time` the module starts
    to use and this lacks fails too."""
    now_s = 1_000.0
    return types.SimpleNamespace(
        CLOCK_MONOTONIC=time.CLOCK_MONOTONIC,
        CLOCK_BOOTTIME=getattr(time, "CLOCK_BOOTTIME", 7),
        CLOCK_UPTIME_RAW=getattr(time, "CLOCK_UPTIME_RAW", 8),
        monotonic=lambda: now_s,
        monotonic_ns=lambda: int(now_s * 1e9),
        # Every clock at one instant: the host never slept.
        clock_gettime=lambda clock: now_s,
        sleep=_refuse_to_wait)


_FAKE_TIME = mock.patch.object(rio, "time", fake_time())


def setUpModule():
    _FAKE_TIME.start()


def tearDownModule():
    _FAKE_TIME.stop()


class NoRealClockTest(unittest.TestCase):
    # REQ-RT-17, REQ-DEV-06: the module reaches the clock only through its
    # `time`, which this test replaces, so the fast lane reads no real clock
    # and waits nowhere; a name bound from `time` (`from time import ...`)
    # would escape the fake.
    def test_the_module_reaches_time_only_through_the_fake(self):
        real = {id(value) for value in vars(time).values()
                if isinstance(value, types.BuiltinFunctionType)}
        escaped = sorted(name for name, value in vars(rio).items()
                         if value is time or id(value) in real)
        self.assertEqual(escaped, [])
        self.assertEqual(rio.host_sleep_seconds(), 0.0)

    def test_a_wait_fails_the_fast_lane(self):
        # On the real clock this would wait WPILIB_STARTUP_TIMEOUT.
        self.assertIsNot(rio.time, time)
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        scenario = rio.Scenario(Path(tmp.name), Path(tmp.name),
                                Path(tmp.name) / "robot.toml")
        running = mock.MagicMock(pid=101)
        running.poll.return_value = None
        with self.assertRaisesRegex(AssertionError, "waits for nothing"):
            scenario.wait_for("(waiting for config push)", running)


CONFIG = """\
# A comment before the first table.
[robot]
name = "bench"
period_us = 5000

[robot.targets]
teleop = ["teleop"]

[studio]
webroot = "bazel-bin/studio/dist"

[[subsystems]]
name = "motor"
path = "subsystems/motor.toml"

[[subsystems]]
name = "{subject}"
path = "subsystems/{subject}.toml"
"""


class SubjectConfigTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.dir = Path(tmp.name)

    def narrow(self, text):
        config = self.dir / "robot.toml"
        config.write_text(text)
        return rio_config.subject_config(config, self.dir).read_text()

    # REQ-DEV-06
    def test_keeps_the_robot_tables_and_the_subjects_entry(self):
        out = self.narrow(CONFIG.format(subject=rio_config.SUBJECT))
        self.assertIn('[robot]\nname = "bench"\nperiod_us = 5000\n', out)
        self.assertIn('[robot.targets]\nteleop = ["teleop"]\n', out)
        subject = self.dir.resolve() / "subsystems" / f"{rio_config.SUBJECT}.toml"
        self.assertIn(f'[[subsystems]]\nname = "{rio_config.SUBJECT}"\n'
                      f'path = "{subject}"\n', out)
        self.assertNotIn('"motor"', out)
        self.assertNotIn("[studio]", out)

    # REQ-DEV-06
    def test_refuses_a_table_it_does_not_know(self):
        # A hardware table the subject's devices might need, which a
        # narrowed config would otherwise lose without a word.
        text = CONFIG.format(subject=rio_config.SUBJECT) + (
            "\n[can_buses.rio]\nbitrate_bps = 1000000\n")
        with self.assertRaisesRegex(RuntimeError, r"\[can_buses\.rio\]"):
            self.narrow(text)
        self.assertFalse(os.path.exists(self.dir / "subject.toml"))

    # REQ-DEV-06, REQ-DEV-51
    def test_drops_field_table_and_still_refuses_unknown_tables(self):
        # [field] holds display-only Studio dimensions; the RoboRIO adapter
        # never reads it, so subject_config drops it like [studio] and
        # [simulation] while still failing closed on unknown or malformed
        # tables.
        base = CONFIG.format(subject=rio_config.SUBJECT)
        out = self.narrow(
            base + "\n[field]\nlength_m = 16.0\nwidth_m = 8.0\n")
        self.assertIn('[robot]\nname = "bench"\nperiod_us = 5000\n', out)
        self.assertNotIn("[field]", out)
        self.assertNotIn("length_m", out)
        self.assertNotIn("width_m", out)

        for header, body in (
            ("[mystery]", "\n[mystery]\nfoo = 1\n"),
            ("[field.extra]", "\n[field.extra]\na = 1\n"),
            ("[[field]]", "\n[[field]]\nlength_m = 16.0\n"),
        ):
            with self.subTest(header=header):
                subject_file = self.dir / "subject.toml"
                if subject_file.exists():
                    subject_file.unlink()
                with self.assertRaisesRegex(RuntimeError,
                                            r"\[field\]") as ctx:
                    self.narrow(base + body)
                self.assertIn(header, str(ctx.exception))
                self.assertFalse(subject_file.exists())

    def test_refuses_mismatched_toml_header_brackets(self):
        for bad_header in ("[[robot]\nname = \"bench\"\n",
                           "[subsystems]]\nname = \"swerve_module\"\n"):
            with self.subTest(bad_header=bad_header), \
                    self.assertRaises(RuntimeError):
                self.narrow(bad_header)


class RotationsAndSilenceJudgmentTest(unittest.TestCase):
    # REQ-DEV-06
    def test_rotations_of_handles_signed_scientific_and_rejects_non_finite(self):
        self.assertAlmostEqual(
            rio_config.rotations_of("sim_gateway: first_wheel_rotations=1e-05 x=0"),
            1e-5,
        )
        self.assertAlmostEqual(
            rio_config.rotations_of("sim_gateway: first_wheel_rotations=-2.500000"),
            -2.5,
        )
        for bad in ("first_wheel_rotations=nan", "first_wheel_rotations=inf"):
            with self.subTest(bad=bad), self.assertRaises(RuntimeError):
                rio_config.rotations_of(f"sim_gateway: {bad}")

    # REQ-DEV-06
    def test_judge_silence_rejects_invalid_digital_or_pwm_samples(self):
        def make_state(seq, sample_us, epoch, active, volts, rps,
                       digital_outputs=(), pwm_outputs=()):
            flags = rio_protocol.FLAG_CONFIGURED | rio_protocol.FLAG_ENABLED
            if active:
                flags |= rio_protocol.FLAG_COMMAND_ACTIVE
            return {
                "sequence": seq,
                "sample_us": sample_us,
                "epoch": epoch,
                "flags": flags,
                "last_command_sequence": 1,
                "motors": [(1, True, rps, volts)],
                "digital_outputs": list(digital_outputs),
                "pwm_outputs": list(pwm_outputs),
                "apply_failures": 0,
                "resets": 0,
            }

        commands = {1: (100_000, [(1, 1)])}
        base_states = [
            make_state(1, 100_000, 1, True, 3.0, 10.0),
            make_state(2, 195_000, 1, True, 3.0, 10.0),
            make_state(3, 200_000, 2, False, 0.0, 0.0),
        ]
        # Settled at 200_000 + 4 * 5_000 = 220_000 (status_hz = 200).
        for label, extra in (
            ("invalid_digital_output",
             make_state(4, 225_000, 2, False, 0.0, 0.0,
                        digital_outputs=[(2, 0, 0)])),
            ("invalid_pwm_output",
             make_state(4, 225_000, 2, False, 0.0, 0.0,
                        pwm_outputs=[(3, 0, 0.0)])),
        ):
            with self.subTest(label=label), self.assertRaises(RuntimeError):
                rio_judges.judge_silence(base_states + [extra], commands,
                                  timeout_us=100_000, status_hz=200)


def gate_state(sequence, arrival, flags, last_command=0, rejected=0,
               sample_us=None, motors=((1, True, 0.0, 0.0),), epoch=1):
    """A decoded State as the relay records it, read 100 us after its
    sample."""
    sample_us = sequence * 5_000 if sample_us is None else sample_us
    return {
        "sequence": sequence, "arrival": arrival, "sample_us": sample_us,
        "received_us": sample_us + 100, "config": 9, "boot": 7,
        "epoch": epoch, "flags": flags, "last_command_sequence": last_command,
        "motors": list(motors), "digital_outputs": [], "pwm_outputs": [],
        "apply_failures": 0, "resets": 0, "rejected": rejected,
    }


def sent_command(forwarded_us, drives_nothing=False, epoch=1):
    """A forwarded command's command_identity, as the relay records it."""
    return {"config": 9, "boot": 7, "epoch": epoch, "ids": ((1,), (), (), ()),
            "drives_nothing": drives_nothing, "forwarded_us": forwarded_us}


class NeverEnabledJudgmentTest(unittest.TestCase):
    # REQ-DEV-06, REQ-SAFE-18: a RoboRIO program whose Driver Station never
    # enabled takes no command. The node flushes only neutral then, so this
    # is the one reading that a program ignoring its own gate changes.
    def test_a_command_taken_while_disabled_fails_the_run(self):
        configured = rio_protocol.FLAG_CONFIGURED
        states = [gate_state(1, 1, 0), gate_state(2, 3, configured),
                  gate_state(3, 6, configured)]
        commands = [(2, 1), (4, 2), (5, 3)]
        measured = rio_judges.judge_never_enabled(states, commands)
        self.assertEqual(measured["offered"], 2)

        for label, taken in (
                ("accepted", gate_state(4, 7, configured, last_command=3)),
                ("in force", gate_state(4, 7, configured |
                                        rio_protocol.FLAG_COMMAND_ACTIVE)),
                ("enabled", gate_state(4, 7, configured | rio_protocol.FLAG_ENABLED))):
            with self.subTest(label=label), \
                    self.assertRaisesRegex(RuntimeError, "while disabled"):
                rio_judges.judge_never_enabled(states + [taken], commands)

    # REQ-DEV-06: a refusal proves nothing before the push lands or with
    # nothing offered after it.
    def test_needs_a_configured_program_offered_commands(self):
        with self.assertRaisesRegex(RuntimeError, "never landed"):
            rio_judges.judge_never_enabled([gate_state(1, 1, 0)], [(2, 1)])
        with self.assertRaisesRegex(RuntimeError, "no command reached"):
            rio_judges.judge_never_enabled(
                [gate_state(1, 5, rio_protocol.FLAG_CONFIGURED)], [(2, 1), (4, 2)])


class DisableWhileDrivenJudgmentTest(unittest.TestCase):
    DRIVING = rio_protocol.FLAG_CONFIGURED | rio_protocol.FLAG_ENABLED | rio_protocol.FLAG_COMMAND_ACTIVE
    TURNING = ((1, True, 10.0, 1.2),)
    STOPPED = ((1, True, 0.0, 0.0),)
    DRIVE, NEUTRAL = [(1, 1)], [(1, 0)]

    def run_judge(self, after, late=(), rejected=1, before_flags=None,
                  read_lag_us=None):
        # States every 5 ms, State n sampled at n * 5 ms - 4 ms and read by
        # the relay third among its frames (arrival 3n); the Driver Station
        # disables at 20 ms, observed by the tick whose State (sequence 5) is
        # sampled at 21 ms. Command 3 drove before it. `late` lists
        # (arrival, sequence, motors, forwarded_us, observed_us) of the
        # commands forwarded after it; a neutral one carries epoch 2.
        ds_enabled = rio_protocol.DS_ATTACHED | rio_protocol.DS_ENABLED
        driver_station = [
            {"arrival": 1, "sample_us": 0, "mode_since_us": 1, "boot": 7,
             "flags": ds_enabled},
            {"arrival": 15, "sample_us": 20_000, "mode_since_us": 20_000,
             "boot": 7, "flags": rio_protocol.DS_ATTACHED}]
        before_flags = self.DRIVING if before_flags is None else before_flags
        states = [gate_state(n, n * 3, before_flags, last_command=3,
                             sample_us=n * 5_000 - 4_000,
                             motors=self.TURNING) for n in range(1, 5)]
        states += after
        states[-1] = dict(states[-1], rejected=rejected)
        if read_lag_us is not None:
            states = [dict(s, received_us=s["sample_us"] + read_lag_us)
                      for s in states]
        commands = {3: (1_000, self.DRIVE)}
        arrivals = [(4, 3, sent_command(3_000))]
        for arrival, sequence, motors, forwarded_us, observed_us in late:
            commands[sequence] = (observed_us, motors)
            neutral = motors == self.NEUTRAL
            arrivals.append((arrival, sequence, sent_command(
                forwarded_us, drives_nothing=neutral,
                epoch=2 if neutral else 1)))
        return rio_judges.judge_disable(states, commands, arrivals, driver_station,
                                 timeout_us=100_000, status_hz=200)

    def neutral_after(self, flags=0, last_command=3, volts=0.0, count=6):
        # Sequence 5 on, sampled from 21 ms; settled from 41 ms.
        return [gate_state(n, n * 3, rio_protocol.FLAG_CONFIGURED | flags,
                           last_command=last_command,
                           sample_us=n * 5_000 - 4_000, epoch=2,
                           motors=((1, True, 0.0, volts if n > 5 else 0.0),))
                for n in range(5, 5 + count)]

    # Driving command 4 is forwarded after State 5 was read (arrival 16), at
    # 22 ms, so tick 6 (sampled at 26 ms, read at arrival 18) drained it at
    # the latest; the node's neutral 5 follows after State 6 was read: 4 was
    # the highest command of its tick.
    ALONE = ((16, 4, DRIVE, 22_000, 16_000),
             (19, 5, NEUTRAL, 27_000, 21_000))

    # REQ-DEV-06, REQ-SAFE-18: a disable while driven stops the RoboRIO
    # program on the tick that observed it, and every output reads neutral
    # once the voltage signal has settled.
    def test_a_program_that_stops_on_the_disable_passes(self):
        measured = self.run_judge(self.neutral_after(), late=self.ALONE)
        self.assertEqual(measured["stop_after_disable_us"], 1_000)
        self.assertEqual(measured["late_driving_commands"], 1)
        self.assertEqual(measured["countable"], 1)

    # REQ-SAFE-17: a tick shows Gateway::Accept only its highest-sequence
    # command when that one fails the identity checks, so two late driving
    # commands drained in one tick (both forwarded before that tick's State
    # was read) are counted once, and a driving command drained with the
    # node's newer neutral not at all. Neither is a fault of the program.
    def test_commands_sharing_a_tick_are_counted_once(self):
        two_driving = ((16, 4, self.DRIVE, 22_000, 16_000),
                       (17, 5, self.DRIVE, 22_500, 16_000),
                       (19, 6, self.NEUTRAL, 27_000, 21_000))
        measured = self.run_judge(self.neutral_after(), late=two_driving,
                                  rejected=1)
        self.assertEqual(measured["late_driving_commands"], 1)
        self.assertEqual(measured["countable"], 2)
        with_neutral = ((16, 4, self.DRIVE, 22_000, 16_000),
                        (17, 5, self.NEUTRAL, 22_500, 21_000))
        measured = self.run_judge(self.neutral_after(), late=with_neutral,
                                  rejected=0)
        self.assertEqual(measured["late_driving_commands"], 0)

    # REQ-SAFE-17: a driving command that was the highest of its tick must
    # be counted, and a neutral current one the disable refuses must not;
    # a neutral one whose observation may be command_timeout_us old when
    # drained may be. Tick 25 drained neutral 5, forwarded at 120 ms, at the
    # latest, and tick 26's sample, 126 ms, bounds the drain.
    def test_the_count_stays_within_its_bounds(self):
        with self.assertRaisesRegex(RuntimeError, r"\[4\] .* counted 0"):
            self.run_judge(self.neutral_after(), late=self.ALONE, rejected=0)
        with self.assertRaisesRegex(RuntimeError, "counted 2 rejected .* "
                                    "at most 1"):
            self.run_judge(self.neutral_after(), late=self.ALONE, rejected=2)
        for observed_us, countable in ((26_001, 1), (26_000, 2)):
            stale = ((16, 4, self.DRIVE, 22_000, 16_000),
                     (73, 5, self.NEUTRAL, 120_000, observed_us))
            with self.subTest(observed_us=observed_us):
                measured = self.run_judge(self.neutral_after(count=25),
                                          late=stale)
                self.assertEqual(measured["countable"], countable)

    # REQ-SAFE-17: the drain bound needs the program's clock to be the
    # relay's; a State sampled after the relay read it shows it is not.
    def test_a_foreign_clock_fails_the_run(self):
        after = self.neutral_after()
        after[2] = dict(after[2], received_us=after[2]["sample_us"] - 1)
        with self.assertRaisesRegex(RuntimeError, "clock is not the relay"):
            self.run_judge(after, late=self.ALONE)

    # REQ-SAFE-17: a program clock behind the relay's places every drain in
    # too late a tick, which loosens both bounds (no command is then alone,
    # and the lower bound is 0): every State read more than one command
    # timeout (100 ms) after its sample shows it.
    def test_a_clock_behind_the_relays_fails_the_run(self):
        # Every relay time 200 ms later: the uncounted late driving command
        # 4, refused above on one clock, would no longer be alone.
        behind_us = 200_000
        late = tuple((arrival, sequence, motors, forwarded_us + behind_us,
                      observed_us) for arrival, sequence, motors,
                     forwarded_us, observed_us in self.ALONE)
        with self.assertRaisesRegex(RuntimeError, "clock is not the relay"):
            self.run_judge(self.neutral_after(), late=late, rejected=0,
                           read_lag_us=100 + behind_us)
        # The bound: every State read one command timeout after its sample
        # passes; a microsecond more fails.
        self.run_judge(self.neutral_after(), late=self.ALONE,
                       read_lag_us=100_000)
        with self.assertRaisesRegex(RuntimeError, "clock is not the relay"):
            self.run_judge(self.neutral_after(), late=self.ALONE,
                           read_lag_us=100_001)

    # REQ-DEV-06, REQ-SAFE-18: the readings of a program that ignores its
    # Driver Station's disable each fail the run, whatever it counted.
    def test_a_program_ignoring_the_disable_fails(self):
        for label, after in (
                ("still enabled", self.neutral_after(flags=rio_protocol.FLAG_ENABLED)),
                ("command kept",
                 self.neutral_after(flags=rio_protocol.FLAG_COMMAND_ACTIVE)),
                ("command taken", self.neutral_after(last_command=4)),
                ("output driven", self.neutral_after(volts=1.2))):
            with self.subTest(label=label), \
                    self.assertRaisesRegex(RuntimeError, "disabled"):
                self.run_judge(after, late=self.ALONE)

    # REQ-DEV-06: a disable that came before the wheel was driven proves
    # nothing about stopping it.
    def test_needs_the_wheel_driven_at_the_disable(self):
        with self.assertRaisesRegex(RuntimeError, "while the wheel was"):
            self.run_judge(self.neutral_after(),
                           before_flags=rio_protocol.FLAG_CONFIGURED |
                           rio_protocol.FLAG_ENABLED)


class CommandIdentityTest(unittest.TestCase):
    # REQ-SAFE-17: the disable judge's upper bound turns on whether a
    # command drives nothing by Gateway::Accept's DrivesNothing; any motor
    # demand or feedforward, a digital output on or a PWM pulse drives.
    def test_drives_nothing_by_the_gateways_rule(self):
        def payload(motor=(0, 0, 0.0, 0.0), digital=0, pwm=0, led_mode=0):
            mode, slot, demand, feedforward = motor
            return (rio_protocol.COMMAND_BASE.pack(9, 7, 2, 1_000, 1, 1, 1, 1) +
                    rio_protocol.MOTOR_REQUEST.pack(1, mode, slot, demand,
                                           feedforward) +
                    rio_protocol.DIGITAL_OUTPUT_REQUEST.pack(2, digital) +
                    rio_protocol.PWM_REQUEST.pack(3, pwm, 0.0) +
                    rio_protocol.LED_REQUEST.pack(4, led_mode, 0, 0, 0, 0, 0, 0, 0.0,
                                         0))

        identity = rio_protocol.command_identity(payload())
        self.assertEqual(rio_protocol.decode_command(payload())[0], 1_000)
        self.assertEqual(
            (identity["config"], identity["boot"], identity["epoch"],
             identity["ids"], identity["drives_nothing"]),
            (9, 7, 2, ((1,), (2,), (3,), (4,)), True))
        for label, driving in (
                ("mode", payload(motor=(1, 0, 0.0, 0.0))),
                ("slot", payload(motor=(0, 3, 0.0, 0.0))),
                ("demand", payload(motor=(0, 0, 0.5, 0.0))),
                ("feedforward", payload(motor=(0, 0, 0.0, 0.1))),
                ("digital output", payload(digital=1)),
                ("PWM pulse", payload(pwm=1)),
                ("LED mode", payload(led_mode=1))):
            with self.subTest(label=label):
                self.assertFalse(
                    rio_protocol.command_identity(driving)["drives_nothing"])


class BootIdTest(unittest.TestCase):
    LINE = ("hardware_node: gateway boot {}: roborio_simulation build "
            "611a626e37a2912c (dirty)\n")

    def states(self, *boots):
        return [dict(gate_state(n + 1, n + 1, 0), boot=boot)
                for n, boot in enumerate(boots)]

    # REQ-SAFE-11: a RoboRIO program that started with the boot id of its
    # previous start, or with 0, fails the run.
    def test_a_reused_or_zero_boot_id_fails(self):
        boot = rio_protocol.gateway_boot("other line\n" + self.LINE.format(7),
                                self.states(7, 7))
        self.assertEqual(boot, 7)
        rio_protocol.check_boots_differ({"driving": 7, "disabled": 9, "silent": 11})
        with self.assertRaisesRegex(RuntimeError, "reused a boot id"):
            rio_protocol.check_boots_differ({"driving": 7, "disabled": 9,
                                    "silent": 7})
        with self.assertRaisesRegex(RuntimeError, "boot id 0"):
            rio_protocol.gateway_boot(self.LINE.format(0), self.states(0))

    # REQ-SAFE-11: the bridge's report and the States must agree on one boot.
    def test_one_run_is_one_boot(self):
        for label, text, boots in (
                ("none printed", "", (7,)),
                ("two printed", self.LINE.format(7) + self.LINE.format(8),
                 (7, 8)),
                ("States disagree", self.LINE.format(7), (7, 8))):
            with self.subTest(label=label), \
                    self.assertRaisesRegex(RuntimeError, "one gateway boot"):
                rio_protocol.gateway_boot(text, self.states(*boots))


class NothingRestoredTest(unittest.TestCase):
    # REQ-DEV-06: a scenario's RoboRIO program must start unconfigured.
    def test_refuses_a_program_that_restored_a_configuration(self):
        saved = Path("talos_config.bin")
        line = ("banner\n[13967.318] hardware gateway config={} "
                "commissioned={} (waiting for config push)\n")
        rio_config.check_nothing_restored(line.format(0, 0), saved)
        with self.assertRaisesRegex(RuntimeError, "9664505023115029081"):
            rio_config.check_nothing_restored(
                line.format(9664505023115029081, 1), saved)


class PortsTest(unittest.TestCase):
    # REQ-DEV-06: a held port fails the run naming the port, not with a
    # bare OSError that names none.
    def test_a_held_port_is_named(self):
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as holder:
            holder.bind(("0.0.0.0", 0))
            port = holder.getsockname()[1]
            with self.assertRaises(RuntimeError) as raised:
                rio_lock.check_ports((port,))
            self.assertIn(str(port), str(raised.exception))


HOLD_LOCK = """\
import fcntl, os, sys
fd = os.open(sys.argv[1], os.O_RDWR | os.O_CREAT, 0o666)
fcntl.lockf(fd, fcntl.LOCK_EX)
print("held", flush=True)
sys.stdin.readline()
"""

TRY_LOCK = """\
import fcntl, os, sys
fd = os.open(sys.argv[1], os.O_RDWR)
try:
    fcntl.lockf(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
except OSError:
    sys.exit(1)
"""


class SessionLockTest(unittest.TestCase):
    """The run waits for, then holds, its namespace's launcher session lock.

    A launcher session that is still ending holds its lock until it has
    unlinked its topics' segments; a run started before then attaches to
    segments about to be unlinked, and its target lane splits.
    """

    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        # Bazel's TEST_TMPDIR namespace, in a directory of this test's own:
        # the lock file lives there, isolated from every real session.
        patched = mock.patch.dict(os.environ, {"TEST_TMPDIR": tmp.name})
        patched.start()
        self.addCleanup(patched.stop)
        os.environ.pop("TALOS_SHM_NAMESPACE", None)
        self.path = rio_lock.session_lock_path()
        self.assertEqual(self.path.parent, Path(tmp.name))

    def hold_in_child(self):
        child = subprocess.Popen(
            [sys.executable, "-c", HOLD_LOCK, str(self.path)],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
        self.addCleanup(child.wait)
        self.addCleanup(child.stdin.close)
        self.assertEqual(child.stdout.readline(), "held\n")
        return child

    def held_elsewhere(self):
        """Whether another process is refused the lock."""
        return subprocess.run(
            [sys.executable, "-c", TRY_LOCK, str(self.path)]).returncode != 0

    # REQ-DEV-06
    def test_waits_for_the_holder_names_it_on_the_bound_then_holds(self):
        child = self.hold_in_child()
        # The bound's alarm, delivered while the wait blocks, at once: the
        # fast lane waits on no clock.
        with mock.patch.object(fcntl, "lockf",
                               side_effect=rio_lock._SessionLockWaitExpired), \
                self.assertRaises(RuntimeError) as raised:
            rio_lock.hold_session_lock(bound_s=30)
        self.assertIn(f"pid {child.pid}", str(raised.exception))
        # The holder ends; the wait ends on its release.
        child.stdin.close()
        with rio_lock.hold_session_lock(bound_s=30):
            child.wait()
            self.assertTrue(self.held_elsewhere())
        self.assertFalse(self.held_elsewhere())

    # REQ-DEV-06: a namespaced launcher unlinks its lock file before it
    # releases the lock, so a lock taken on the old file excludes nobody.
    def test_holds_the_file_the_path_names_when_it_was_replaced(self):
        real_open = rio_lock._open_lock_file
        opened = []

        def replaced_after_first_open(path):
            fd, created = real_open(path)
            if not opened:
                os.unlink(path)
                replacement_fd, _ = real_open(path)
                os.close(replacement_fd)
            opened.append(fd)
            return fd, created

        with mock.patch.object(rio_lock, "_open_lock_file",
                               side_effect=replaced_after_first_open):
            lock = rio_lock.hold_session_lock(bound_s=30)
        self.addCleanup(lock.close)
        self.assertEqual(len(opened), 2)
        self.assertEqual(os.fstat(lock.fd).st_ino, os.stat(self.path).st_ino)
        self.assertTrue(self.held_elsewhere())

    # REQ-DEV-06, REQ-OPS-03: under TALOS_SHM_NAMESPACE, closing a session
    # lock removes a lock file this run created (while still holding the
    # lock), never removes a pre-existing file or a replacement inode, and
    # leaves non-namespaced lock files in place.
    def test_removes_lock_file_created_under_shm_namespace(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        namespace = f"rio-lock-cleanup-{os.path.basename(tmp.name)}"
        with mock.patch.dict(
            os.environ,
            {"TEST_TMPDIR": tmp.name, "TALOS_SHM_NAMESPACE": namespace},
        ):
            path = rio_lock.session_lock_path()
            self.addCleanup(path.unlink, missing_ok=True)
            self.assertFalse(path.exists())
            with rio_lock.hold_session_lock(bound_s=30) as lock:
                self.assertTrue(lock.created)
                self.assertTrue(path.exists())
            self.assertFalse(
                path.exists(),
                "lock file created under TALOS_SHM_NAMESPACE was left behind",
            )

            # A pre-existing lock file is not removed by a run that did not
            # create it.
            path.touch()
            with rio_lock.hold_session_lock(bound_s=30) as lock:
                self.assertFalse(lock.created)
            self.assertTrue(path.exists())
            path.unlink()

            # A lock file replaced on disk while held must not unlink the
            # replacement inode.
            with rio_lock.hold_session_lock(bound_s=30) as lock:
                self.assertTrue(lock.created)
                path.unlink()
                path.write_text("replacement")
                replacement_ino = os.stat(path).st_ino
            self.assertTrue(path.exists())
            self.assertEqual(os.stat(path).st_ino, replacement_ino)
            path.unlink()

        # Without TALOS_SHM_NAMESPACE, the lock file stays in place on close.
        self.assertFalse(self.path.exists())
        with rio_lock.hold_session_lock(bound_s=30) as lock:
            self.assertTrue(lock.created)
        self.assertTrue(self.path.exists())


class SessionLockLauncherTest(unittest.TestCase):
    """The run's session lock is the launcher's: the same file, and a lock
    the launcher's own check (`launcher --check-session-lock`) is refused."""

    # REQ-DEV-06
    def test_the_launcher_is_refused_while_the_run_holds_the_lock(self):
        launcher = runfiles.Create().Rlocation(
            "_main/talOS/launcher/launcher")
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        # Unique to this run: a pid repeats across sandboxes sharing /dev/shm.
        namespace = tmp.name
        for env in ({"TEST_TMPDIR": tmp.name},
                    {"TEST_TMPDIR": tmp.name,
                     "TALOS_SHM_NAMESPACE": namespace}):
            with self.subTest(env=env), \
                    mock.patch.dict(os.environ, env, clear=False):
                if "TALOS_SHM_NAMESPACE" not in env:
                    os.environ.pop("TALOS_SHM_NAMESPACE", None)
                path = rio_lock.session_lock_path()
                self.addCleanup(path.unlink, missing_ok=True)
                with rio_lock.hold_session_lock(bound_s=30):
                    refused = subprocess.run(
                        [launcher, "--check-session-lock"],
                        capture_output=True, text=True, env=dict(os.environ))
                if "TALOS_SHM_NAMESPACE" in env:
                    self.assertFalse(
                        path.exists(),
                        "namespaced session lock file was not removed on close",
                    )
                self.assertEqual(refused.returncode, 1, refused.stderr)
                self.assertIn(f"pid {os.getpid()}", refused.stderr)
                self.assertIn(f"({path})", refused.stderr)
                checked = subprocess.run(
                    [launcher, "--check-session-lock"],
                    capture_output=True, text=True, env=dict(os.environ))
                self.assertEqual(checked.returncode, 0, checked.stderr)


class ScenarioProcessControlTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.dir = Path(tmp.name)
        (self.dir / "controller_processor" / "rio").mkdir(parents=True)
        (self.dir / "gateway.txt").write_text(
            "hardware gateway config=0 commissioned=0 (waiting for config push)\n"
        )

    # REQ-DEV-06, REQ-SAFE-16: an inherited TALOS_SIM_DS_DISABLE_AFTER_MS must
    # not leak into a WPILib scenario that passes disable_after_ms=None.
    def test_start_wpilib_gateway_pops_inherited_disable_after_ms(self):
        scenario = rio.Scenario(self.dir, self.dir, self.dir / "robot.toml",
                                wpilib=True)
        captured_envs = []

        def fake_start(name, argv, cwd=None, env=None):
            captured_envs.append(env)
            return mock.MagicMock()

        with mock.patch.dict(os.environ,
                             {"TALOS_SIM_DS_DISABLE_AFTER_MS": "500"}), \
                mock.patch.object(scenario, "start", side_effect=fake_start), \
                mock.patch.object(scenario, "wait_for"):
            scenario.start_wpilib_gateway(6, disable_after_ms=None)
            scenario.start_wpilib_gateway(6, disable_after_ms=250)

        self.assertNotIn("TALOS_SIM_DS_DISABLE_AFTER_MS", captured_envs[0])
        self.assertEqual(captured_envs[1]["TALOS_SIM_DS_DISABLE_AFTER_MS"],
                         "250")

    # REQ-DEV-06, REQ-SAFE-16: Scenario.stop() must not signal an already-exited
    # process (whose PID/PGID may have been reused).
    def test_stop_skips_terminate_group_for_already_exited_process(self):
        scenario = rio.Scenario(self.dir, self.dir, self.dir / "robot.toml")
        exited = mock.MagicMock(pid=101)
        exited.poll.return_value = 0
        exited.wait.return_value = 0
        running = mock.MagicMock(pid=102)
        running.poll.return_value = None
        running.wait.return_value = 0
        scenario.names = {101: "exited", 102: "running"}

        with mock.patch.object(rio, "_terminate_group") as term:
            failed = scenario.stop([exited, running])

        self.assertEqual(failed, [])
        term.assert_called_once_with(running, signal.SIGTERM)
        self.assertEqual(scenario.stopped, {101, 102})


if __name__ == "__main__":
    unittest.main()
