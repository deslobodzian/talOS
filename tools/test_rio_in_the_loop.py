"""Run the loopback-only, multi-process RoboRIO-in-the-loop test.

Its subject is the bench's swerve module (bench/main_processor/swerve_module:
a C++ node driving two Talon FXs from its target lane, fed by that package's
send_target) on bench's loopback config
(bench/main_processor/configuration/robot.toml), and the node's log is
replayed. Two gateways can stand at the RoboRIO end of the UDP link, and
both are tested the same way because both run the same
`talos::hardware::Gateway`:

    python3 tools/test_rio_in_the_loop.py            # //talOS/simulation:sim_gateway
    python3 tools/test_rio_in_the_loop.py --wpilib   # controller_processor/rio/, under WPILib simulation

Implementation is organized into cohesive, acyclic modules under
`tools/rio_loop/`:
- `protocol.py`: UDP wire framing and State/Command/Driver Station codecs,
  command neutrality decoding, and gateway boot-id checks (REQ-SAFE-11).
- `config.py`: bench `robot.toml` narrowing (`subject_config`), `[robot]`
  setting reads, restored-config startup check, summary rotation parsing, and
  RoboRIO loop timing/phase/latency log verification.
- `session_lock.py`: launcher POSIX session-lock acquisition/cleanup and UDP
  port availability checks.
- `relay.py`: loopback UDP relay recording States, commands, arrivals, and
  Driver Station traffic with atomic link-cut support (`Relay`).
- `judges.py`: safety judges for disable-while-driven, never-enabled, and
  silent-main-processor command-timeout stop (REQ-SAFE-16..18).

Process supervision, real-clock waits, scenarios, and the CLI live here so
`//tools:test_rio_in_the_loop_test` replaces `time` once on this module and
every fast-lane test runs without reading a real clock or sleeping.

First build: bazel build //bench/main_processor/swerve_module:all \
                         //talOS/simulation:sim_gateway \
                         //talOS/bridge:hardware_node
             (for --wpilib, Gradle builds the robot program itself)
Run from any directory.
"""

import argparse
import contextlib
import fcntl  # noqa: F401 - re-exported for test patching (`rio.fcntl.lockf`)
import os
import signal
import subprocess
import sys
import tempfile
import time
import types
from pathlib import Path

if __package__:
    from .rio_loop import (
        config as _config,
        judges as _judges,
        protocol as _protocol,
        relay as _relay,
        session_lock as _session_lock,
    )
else:
    try:
        from tools.rio_loop import (
            config as _config,
            judges as _judges,
            protocol as _protocol,
            relay as _relay,
            session_lock as _session_lock,
        )
    except ModuleNotFoundError as _err:
        if _err.name not in ("tools", "tools.rio_loop"):
            raise
        for _candidate in (
            os.path.dirname(os.path.abspath(__file__)),
            os.path.dirname(os.path.realpath(__file__)),
        ):
            if os.path.isdir(os.path.join(_candidate, "rio_loop")):
                if _candidate not in sys.path:
                    sys.path.insert(0, _candidate)
                break
        from rio_loop import (
            config as _config,
            judges as _judges,
            protocol as _protocol,
            relay as _relay,
            session_lock as _session_lock,
        )

# Protocol wire codecs, constants, and boot-id checks.
ANALOG_INPUT_SAMPLE_SIZE = _protocol.ANALOG_INPUT_SAMPLE_SIZE
COMMAND_BASE = _protocol.COMMAND_BASE
COMMAND_FRAME = _protocol.COMMAND_FRAME
COUNTERS = _protocol.COUNTERS
DIGITAL_INPUT_SAMPLE_SIZE = _protocol.DIGITAL_INPUT_SAMPLE_SIZE
DIGITAL_OUTPUT_REQUEST = _protocol.DIGITAL_OUTPUT_REQUEST
DIGITAL_OUTPUT_REQUEST_SIZE = _protocol.DIGITAL_OUTPUT_REQUEST_SIZE
DIGITAL_OUTPUT_SAMPLE = _protocol.DIGITAL_OUTPUT_SAMPLE
DRIVER_STATION_FRAME = _protocol.DRIVER_STATION_FRAME
DRIVER_STATION_PREFIX = _protocol.DRIVER_STATION_PREFIX
DS_ATTACHED = _protocol.DS_ATTACHED
DS_ENABLED = _protocol.DS_ENABLED
DS_ESTOP = _protocol.DS_ESTOP
ENCODER_SAMPLE_SIZE = _protocol.ENCODER_SAMPLE_SIZE
FLAG_COMMAND_ACTIVE = _protocol.FLAG_COMMAND_ACTIVE
FLAG_CONFIGURED = _protocol.FLAG_CONFIGURED
FLAG_ENABLED = _protocol.FLAG_ENABLED
FLAG_HARDWARE_FAULT = _protocol.FLAG_HARDWARE_FAULT
FRAME_HEADER = _protocol.FRAME_HEADER
FRAME_MAGIC = _protocol.FRAME_MAGIC
GATEWAY_BOOT = _protocol.GATEWAY_BOOT
HEALTH_SAMPLE_SIZE = _protocol.HEALTH_SAMPLE_SIZE
LED_REQUEST = _protocol.LED_REQUEST
LED_REQUEST_SIZE = _protocol.LED_REQUEST_SIZE
LED_SAMPLE = _protocol.LED_SAMPLE
MOTOR_REQUEST = _protocol.MOTOR_REQUEST
MOTOR_SAMPLE = _protocol.MOTOR_SAMPLE
NEUTRAL_MODE = _protocol.NEUTRAL_MODE
PROTOCOL_VERSION = _protocol.PROTOCOL_VERSION
PWM_REQUEST = _protocol.PWM_REQUEST
PWM_REQUEST_SIZE = _protocol.PWM_REQUEST_SIZE
PWM_SAMPLE = _protocol.PWM_SAMPLE
SENSOR_SAMPLE_SIZE = _protocol.SENSOR_SAMPLE_SIZE
STATE_BASE = _protocol.STATE_BASE
STATE_FRAME = _protocol.STATE_FRAME
check_boots_differ = _protocol.check_boots_differ
command_identity = _protocol.command_identity
decode_command = _protocol.decode_command
decode_driver_station = _protocol.decode_driver_station
decode_frame = _protocol.decode_frame
decode_state = _protocol.decode_state
gateway_boot = _protocol.gateway_boot
gateway_enabled = _protocol.gateway_enabled
state_ids = _protocol.state_ids

# Config narrowing, startup/timing checks, and summary parsing.
GATEWAY_STARTED = _config.GATEWAY_STARTED
LOOP_INTERVAL_LIMIT_US = _config.LOOP_INTERVAL_LIMIT_US
LOOP_STALLED = _config.LOOP_STALLED
LOOP_TIMING = _config.LOOP_TIMING
RIO_LATENCY = _config.RIO_LATENCY
SIM_SAVED_CONFIG = _config.SIM_SAVED_CONFIG
SUBJECT = _config.SUBJECT
SUBJECT_CONFIG = _config.SUBJECT_CONFIG
SUBJECT_PACKAGE = _config.SUBJECT_PACKAGE
SUMMARY = _config.SUMMARY
TICK_PHASES = _config.TICK_PHASES
TOML_HEADER = _config.TOML_HEADER
TOML_NAME = _config.TOML_NAME
TOML_PATH = _config.TOML_PATH
check_nothing_restored = _config.check_nothing_restored
robot_settings = _config.robot_settings
rotations_of = _config.rotations_of
subject_config = _config.subject_config

# Session lock and UDP port checks.
LOCK_FILE_MODE = _session_lock.LOCK_FILE_MODE
SESSION_LOCK_NAME = _session_lock.SESSION_LOCK_NAME
SESSION_LOCK_SECONDS = _session_lock.SESSION_LOCK_SECONDS
SessionLock = _session_lock.SessionLock
_SessionLockWaitExpired = _session_lock._SessionLockWaitExpired
_lock_file_is_current = _session_lock._lock_file_is_current
_lock_holder = _session_lock._lock_holder
_open_lock_file = _session_lock._open_lock_file
_session_lock_wait_expired = _session_lock._session_lock_wait_expired
check_ports = _session_lock.check_ports
hold_session_lock = _session_lock.hold_session_lock
lock_file_path = _session_lock.lock_file_path
session_lock_path = _session_lock.session_lock_path

# Loopback UDP relay.
Relay = _relay.Relay
SILENT_WAIT_SECONDS = _relay.SILENT_WAIT_SECONDS

# Safety judges and drive thresholds.
DISABLE_JUDGED_US = _judges.DISABLE_JUDGED_US
DRIVEN_RPS = _judges.DRIVEN_RPS
DRIVEN_VOLTS = _judges.DRIVEN_VOLTS
DRIVE_RPS = _judges.DRIVE_RPS
STEER_ROT = _judges.STEER_ROT
driven = _judges.driven
judge_disable = _judges.judge_disable
judge_disable_count = _judges.judge_disable_count
judge_never_enabled = _judges.judge_never_enabled
judge_silence = _judges.judge_silence
turning = _judges.turning

# Keep test patches on `test_rio_in_the_loop._open_lock_file` synchronized
# with `tools.rio_loop.session_lock` without shallow wrapper functions.
_PATCH_TARGETS = {
    "_open_lock_file": _session_lock,
}


class _RioLoopFacade(types.ModuleType):
    def __setattr__(self, name, value):
        super().__setattr__(name, value)
        target = _PATCH_TARGETS.get(name)
        if target is not None:
            setattr(target, name, value)


sys.modules[__name__].__class__ = _RioLoopFacade

# The gateway outlives the bridge and the bridge outlives the node, so the
# driving scenario's final State comes after commands stop arriving. That
# State does not single out the gateway's own stop: the target is released
# and the node and bridge exit first, and under --wpilib the Driver Station
# has disabled while the wheel was driven (judge_disable). The
# silent-main-processor scenario checks the gateway's own stop.
GATEWAY_SECONDS = 10
BRIDGE_SECONDS = 8
NODE_SECONDS = 6
# Under --wpilib the Driver Station's schedule holds teleop this long from the
# configuration push, then disables. The node starts at the enable and
# send_target half a second later; its target, held WPILIB_TARGET_SECONDS,
# drives the wheel from about a second after the push until well past the
# disable, so the disable lands about two seconds into the drive, with two
# seconds of target left.
DRIVEN_DISABLE_SECONDS = 3
WPILIB_TARGET_SECONDS = 4
# A host that sleeps mid-run freezes every process while steady clocks keep
# counting (a headless Mac's DarkWake maintenance sleep lasts 6 to 8 s), which
# reads as a RoboRIO loop stall. More than this much sleep fails the run as a
# host fault.
HOST_SLEEP_LIMIT_SECONDS = 0.05
# Gradle, a JVM and WPILib startup. Generous, because a cold Gradle daemon on a
# loaded machine is slow and starting the bridge early would fail the run for
# the wrong reason.
WPILIB_STARTUP_TIMEOUT = 180
# The silent-main-processor scenario. The robot runs this long from its
# gateway socket opening: bring-up and driving take about 2 s, the judged
# silence a quarter second.
SILENT_GATEWAY_SECONDS = 6
# How long the bridge and node would run; they are stopped first.
SILENT_MAIN_SECONDS = 30
# send_target has no stop handler, so it ends on its own: its target holds
# this long, through the cut (about half a second after it starts), and its
# exit closes its queues.
SILENT_TARGET_SECONDS = 3
# Bounds a stop handler that hangs; past it the process is SIGKILLed and the
# run fails, since a killed holder leaves its shared memory behind.
STOP_SECONDS = 10
_WAIT_POLL_INTERVAL_S = 0.25
_NODE_TARGET_STAGGER_S = 0.5
_CHILD_CLOSE_TIMEOUT_S = 5
_REPLAY_TIMEOUT_S = 15
_DISABLED_GATEWAY_S = 6
_DISABLED_BRIDGE_S = 4
_DISABLED_NODE_S = 3


def host_sleep_seconds():
    """Seconds this host has spent asleep since boot, or None if unknown.

    The difference between a clock that counts sleep and one that does not.
    """
    if sys.platform == "darwin":
        return (time.clock_gettime(time.CLOCK_MONOTONIC) -
                time.clock_gettime(time.CLOCK_UPTIME_RAW))
    if hasattr(time, "CLOCK_BOOTTIME"):
        return (time.clock_gettime(time.CLOCK_BOOTTIME) -
                time.clock_gettime(time.CLOCK_MONOTONIC))
    return None


def monotonic_us():
    """CLOCK_MONOTONIC in microseconds: on Linux both Python's monotonic
    clock and libstdc++'s steady_clock, the RoboRIO program's NowUs()
    (Robot.cpp), read it, so the relay's times and a State's sample_us
    compare."""
    return time.monotonic_ns() // 1000


def _terminate_group(process, sig):
    try:
        os.killpg(os.getpgid(process.pid), sig)
    except (ProcessLookupError, PermissionError):
        pass


class Scenario:
    """One full run of gateway + bridge + node, cleaned up on the way out."""

    def __init__(self, root, output, config, wpilib=False):
        self.root = root
        self.wpilib = wpilib
        self.slept_at_start = host_sleep_seconds()
        self.binaries = root / "bazel-bin" / SUBJECT_PACKAGE
        # sim_gateway and the bridge are talOS's (talOS/simulation,
        # talOS/bridge), not the subject package's, so each is spelled out
        # by its own package: a stale binary of that name left in the subject
        # package would otherwise be picked up silently.
        self.sim_gateway = (
            root / "bazel-bin/talOS/simulation/sim_gateway")
        self.bridge = root / "bazel-bin/talOS/bridge/hardware_node"
        self.config = config
        self.output = output
        self.children = []
        self.names = {}
        self.stopped = set()
        self.files = []

    def start(self, name, argv, cwd=None, env=None):
        log = (self.output / (name + ".txt")).open("w")
        self.files.append(log)
        # Its own process group, so a signal reaches the whole child. Gradle
        # is the exception: the simulated robot runs under the Gradle daemon,
        # in the daemon's group, not the wrapper's. It stops on its own at
        # TALOS_SIM_RUN_MS; when the wrapper's group is signalled first, the
        # wrapper exits and the daemon cancels the build, which stops the
        # robot and frees port 5802.
        process = subprocess.Popen(
            argv, stdout=log, stderr=subprocess.STDOUT,
            cwd=cwd or self.root, env=env, start_new_session=True,
        )
        self.children.append(process)
        self.names[process.pid] = name
        return process

    def start_sim_gateway(self, seconds):
        # --config is required: without it sim_gateway exits with a usage
        # error before any simulation traffic exists.
        self.start("gateway", [str(self.sim_gateway),
                               "--config", str(self.config),
                               "--duration-s", str(seconds)])

    def start_wpilib_gateway(self, seconds, enabled=True, disable_after_ms=None,
                             enable_when_configured=False, schedule=None):
        environment = dict(os.environ)
        # The simulated robot has no Driver Station of its own, and it must stop
        # on its own rather than be killed, so that its summary line is written.
        environment.pop("TALOS_SIM_DS_SCHEDULE", None)
        if schedule is not None:
            # SimDriverStation's mode schedule, whose clock starts when a push
            # acknowledged in this boot configures the gateway; it takes
            # neither TALOS_SIM_DS nor a disable time.
            environment.pop("TALOS_SIM_DS", None)
            environment["TALOS_SIM_DS_SCHEDULE"] = schedule
        elif enable_when_configured:
            # The gateway refuses hardware configuration while enabled, so an
            # enabled-at-startup robot wedges: the bridge's config push is
            # refused forever and no command is ever accepted. Start disabled
            # and let the robot enable once the push lands instead.
            environment["TALOS_SIM_DS"] = "auto"
        else:
            environment["TALOS_SIM_DS"] = "1" if enabled else "0"
        environment["TALOS_SIM_RUN_MS"] = str(seconds * 1000)
        if disable_after_ms is not None:
            environment["TALOS_SIM_DS_DISABLE_AFTER_MS"] = str(disable_after_ms)
        else:
            environment.pop("TALOS_SIM_DS_DISABLE_AFTER_MS", None)
        # A fresh RoboRIO: nothing to restore (SIM_SAVED_CONFIG).
        (self.root / SIM_SAVED_CONFIG).unlink(missing_ok=True)

        gateway = self.start(
            "gateway",
            # -Pheadless keeps the simulation GUI out of an automated run; the
            # TALOS_SIM_DS variables above stand in for it. The task is the
            # plain simulateNative the rest of the repo uses (sim.sh and the
            # hardware README), run from the Gradle project that owns the
            # RoboRIO program.
            ["./gradlew", "--offline", "--quiet", "-Pheadless",
             "simulateNative"],
            cwd=self.root / "controller_processor/rio",
            env=environment,
        )
        # The robot prints this once its gateway socket is open, which is the
        # only moment it is safe to start the bridge.
        self.wait_for("(waiting for config push)", gateway)
        check_nothing_restored((self.output / "gateway.txt").read_text(),
                               self.root / SIM_SAVED_CONFIG)
        return gateway

    def wait_for(self, needle, process, others=()):
        path = self.output / "gateway.txt"
        deadline = time.monotonic() + WPILIB_STARTUP_TIMEOUT
        while time.monotonic() < deadline:
            if path.exists() and needle in path.read_text():
                return
            if process.poll() is not None:
                raise RuntimeError(f"Gateway exited early; see {self.output}")
            ended = self.exited(others)
            if ended:
                raise RuntimeError(f"waiting for '{needle}': {ended}; see "
                                   f"{self.output}")
            time.sleep(_WAIT_POLL_INTERVAL_S)
        raise RuntimeError(f"Gateway never started; see {self.output}")

    def drive(self, log_path, bridge_seconds, node_seconds):
        self.start_bridge(bridge_seconds)
        self.start_node(log_path, node_seconds)

    def start_bridge(self, bridge_seconds, link=()):
        # --config is required: without it the bridge exits with a usage error
        # before any simulation traffic exists. --sim, as on the node, treats
        # the config as commissioned; one without the other would give them
        # different config ids, and the node would drop every State.
        return self.start("bridge", [str(self.bridge), "--sim",
                                     "--config", str(self.config),
                                     "--duration-s", str(bridge_seconds),
                                     *link])

    def start_node(self, log_path, node_seconds, target_seconds=2):
        # The node requires --config like the bridge does.
        node = self.start("node", [str(self.binaries / "node"), "--sim",
                                   "--config", str(self.config),
                                   "--duration-s", str(node_seconds),
                                   "--log", str(log_path)])
        time.sleep(_NODE_TARGET_STAGGER_S)
        sender = self.start("send_target",
                            [str(self.binaries / "send_target"),
                             str(DRIVE_RPS), str(STEER_ROT),
                             str(target_seconds)])
        return node, sender

    def stop(self, processes):
        """SIGTERM each process's group and wait for its stop handler.

        Returns the names of those that did not exit 0 within STOP_SECONDS
        (SIGKILLed then). A clean exit closes their shared-memory queues, and
        the last closer unlinks each; a killed holder would leave it.
        """
        for process in processes:
            if process.poll() is None:
                _terminate_group(process, signal.SIGTERM)
        failed = []
        deadline = time.monotonic() + STOP_SECONDS
        for process in processes:
            try:
                code = process.wait(
                    timeout=max(0.0, deadline - time.monotonic()))
            except subprocess.TimeoutExpired:
                _terminate_group(process, signal.SIGKILL)
                code = process.wait()
            self.stopped.add(process.pid)
            if code != 0:
                failed.append(f"{self.names[process.pid]} ({code})")
        return failed

    def exited(self, processes):
        """The name and exit code of the first of these that has exited."""
        for process in processes:
            if process.poll() is not None:
                name = self.names[process.pid]
                return f"{name} exited ({process.returncode})"
        return None

    def wait(self):
        failed = False
        for child in self.children:
            code = child.wait(timeout=WPILIB_STARTUP_TIMEOUT)
            if code != 0 and child.pid not in self.stopped:
                failed = True
        # A host sleep explains a failed process or a loop stall, so it is
        # reported first.
        self.check_host_sleep()
        if self.wpilib:
            self.check_loop_timing()
        if failed:
            raise RuntimeError(f"Process failed; see {self.output}")

    def check_host_sleep(self):
        if self.slept_at_start is None:
            return
        slept = host_sleep_seconds() - self.slept_at_start
        if slept > HOST_SLEEP_LIMIT_SECONDS:
            raise RuntimeError(
                f"host slept {slept:.2f} s during the run; not a robot result "
                f"(see {self.output})")

    def check_loop_timing(self):
        log_path = self.output / "gateway.txt"
        _config.check_loop_timing_text(log_path.read_text(), log_path)

    def summary(self):
        text = (self.output / "gateway.txt").read_text()
        # The last match: sim_gateway prints a startup line ("backend=...") in
        # the same "sim_gateway:" shape before its exit summary, so the first
        # match is not the summary. A gateway that dies mid-run exits nonzero
        # and is already rejected by wait() before this runs.
        found = SUMMARY.findall(text)
        if not found:
            raise RuntimeError(f"The gateway printed no summary; see "
                               f"{self.output}")
        return found[-1].strip()

    def replay(self, log_path):
        return subprocess.run(
            [str(self.binaries / "node"), "--sim",
             "--config", str(self.config), "--replay", str(log_path)],
            capture_output=True, text=True, timeout=_REPLAY_TIMEOUT_S,
            check=True,
        ).stdout.strip()

    def close(self):
        for child in self.children:
            if child.poll() is None:
                _terminate_group(child, signal.SIGTERM)
        for child in self.children:
            try:
                child.wait(timeout=_CHILD_CLOSE_TIMEOUT_S)
            except subprocess.TimeoutExpired:
                _terminate_group(child, signal.SIGKILL)
                child.wait()
        for file in self.files:
            file.close()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()
        return False


def run_driving_scenario(root, wpilib, output_root):
    """The robot is enabled, is told to drive, and then loses its commands.

    Under --wpilib the Driver Station disables while the wheel is driven, and
    the RoboRIO program's States, read at a relay in front of the bridge,
    must show it stopping on that tick (judge_disable).
    """
    output = Path(tempfile.mkdtemp(prefix="talos-drive-", dir=output_root))
    log_path = output / "drive.tlog"
    config = subject_config(root / SUBJECT_CONFIG, output)

    with contextlib.ExitStack() as stack:
        relay = (stack.enter_context(Relay(clock_us=monotonic_us))
                 if wpilib else None)
        scenario = stack.enter_context(Scenario(root, output, config, wpilib))
        if wpilib:
            # Explicit bring-up order: the robot starts disabled, the bridge's
            # config push lands while it is disabled, and only then does the
            # schedule enable it. Driving starts after the enable print, and
            # the schedule disables it while the wheel is driven.
            gateway = scenario.start_wpilib_gateway(
                GATEWAY_SECONDS,
                schedule=f"teleop:{DRIVEN_DISABLE_SECONDS},disabled:1")
            scenario.start_bridge(BRIDGE_SECONDS, relay.link())
            scenario.wait_for("simulated Driver Station: teleop", gateway)
            scenario.start_node(log_path, NODE_SECONDS,
                                target_seconds=WPILIB_TARGET_SECONDS)
        else:
            scenario.start_sim_gateway(GATEWAY_SECONDS)
            scenario.drive(log_path, BRIDGE_SECONDS, NODE_SECONDS)

        try:
            scenario.wait()
        finally:
            if relay is not None:
                relay.dump(output)

        print(scenario.replay(log_path))
        summary = scenario.summary()

        if rotations_of(summary) <= 1:
            raise RuntimeError("The simulated swerve module did not move")
        if "first_wheel_rps=0.000000 command_active=0" not in summary:
            raise RuntimeError(
                "The gateway did not neutralize after communication stopped")
        if wpilib:
            # Driving must record both accepted commands and Driver Station
            # packets across the run's latency windows.
            gateway_text = (output / "gateway.txt").read_text()
            latencies = RIO_LATENCY.findall(gateway_text)
            accepted = sum(int(a) for a, _r, _ds in latencies)
            driver_station = sum(int(ds) for _a, _r, ds in latencies)
            if accepted == 0:
                raise RuntimeError(
                    f"The RoboRIO reported no accepted command latency "
                    f"samples; see {output / 'gateway.txt'}")
            if driver_station == 0:
                raise RuntimeError(
                    f"The RoboRIO reported no Driver Station latency samples; "
                    f"see {output / 'gateway.txt'}")
            states, commands, command_arrivals, driver_station = (
                relay.recorded())
            timeout_us, status_hz = robot_settings(
                config, "command_timeout_us", "status_hz")
            measured = judge_disable(states, commands, command_arrivals,
                                     driver_station, timeout_us, status_hz)
            boot = gateway_boot((output / "bridge.txt").read_text(), states)

        print(summary)
        print((output / "bridge.txt").read_text().strip())
        print((output / "node.txt").read_text().strip())
        if wpilib:
            least = measured["late_driving_commands"]
            lower = (f"at least {least} (driving, each the highest of its "
                     f"tick)" if least else
                     "no driving command was the highest of its tick, so "
                     "the count is judged from above only")
            print(f"disabled while driven at {measured['driven_volts']:.2f} V: "
                  f"command dropped and gateway disabled in the State "
                  f"{measured['stop_after_disable_us']} us after the disable "
                  f"tick began; motors at 0 V "
                  f"{measured['zero_volts_after_disable_us']} us after it, "
                  f"{measured['settled_states']} settled States all neutral; "
                  f"{measured['rejected']} commands counted rejected while "
                  f"disabled: {lower}; at most {measured['countable']}")

    return output, boot if wpilib else None


def run_disabled_scenario(root, output_root):
    """The same drive request, with the Driver Station never enabled.

    Runs against the WPILib RoboRIO program and judges that program's own
    Driver Station gate from its States, read at a relay in front of the
    bridge (judge_never_enabled): configured and offered the node's
    commands, it takes none. The wheel must not move either, which the
    node's disabled flush ensures by itself. sim_gateway's disabled
    schedules (`--mode-schedule`) are covered by
    //talOS/simulation:sim_gateway_test.
    """
    output = Path(tempfile.mkdtemp(prefix="talos-disabled-", dir=output_root))
    config = subject_config(root / SUBJECT_CONFIG, output)

    with Relay(clock_us=monotonic_us) as relay, Scenario(
            root, output, config, wpilib=True) as scenario:
        scenario.start_wpilib_gateway(_DISABLED_GATEWAY_S, enabled=False)
        scenario.start_bridge(_DISABLED_BRIDGE_S, relay.link())
        scenario.start_node(output / "drive.tlog", _DISABLED_NODE_S)
        try:
            scenario.wait()
        finally:
            relay.dump(output)

        summary = scenario.summary()
        if rotations_of(summary) != 0:
            raise RuntimeError("A disabled robot moved")
        if "command_active=0" not in summary:
            raise RuntimeError("A disabled robot accepted a command")
        states, _commands, command_arrivals, _ds = relay.recorded()
        measured = judge_never_enabled(states, command_arrivals)
        boot = gateway_boot((output / "bridge.txt").read_text(), states)

        print(summary)
        print(f"never enabled: {measured['offered']} commands reached the "
              f"configured RoboRIO program and it took none over "
              f"{measured['states']} States ({measured['rejected']} counted "
              f"as rejected)")

    return output, boot


# Composition evidence that the RoboRIO program's own loop (Robot.cpp, its
# Endpoint, Gateway and Phoenix backend, on its real clock) stops a driven
# robot when the main processor dies, the Driver Station still enabled.
# gateway_test.cc pins the expiry tick and the neutral refresh on a fake clock;
# nothing below this runs Robot.cpp.
def run_silent_main_processor_scenario(root, output_root):
    """The main processor dies while the robot drives, enabled.

    The relay cuts the link while a wheel turns: from then on nothing the
    main processor sends reaches the RoboRIO program, and the Driver Station
    stays enabled, so only the RoboRIO program can stop the wheel. Its
    States are read at the relay, not through the bridge.

    It runs bench's robot.toml whole, not narrowed: it judges every output
    from the States, so the bench's other devices, which nothing drives,
    must read neutral too.
    """
    output = Path(tempfile.mkdtemp(prefix="talos-silent-", dir=output_root))
    config = root / SUBJECT_CONFIG
    timeout_us, status_hz = robot_settings(config, "command_timeout_us",
                                           "status_hz")

    with Relay(clock_us=monotonic_us) as relay, Scenario(
            root, output, config, wpilib=True) as scenario:
        gateway = scenario.start_wpilib_gateway(SILENT_GATEWAY_SECONDS,
                                                enable_when_configured=True)
        bridge = scenario.start_bridge(SILENT_MAIN_SECONDS, relay.link())
        scenario.wait_for("simulated Driver Station: enabling", gateway,
                          [bridge])
        node, sender = scenario.start_node(
            output / "drive.tlog", SILENT_MAIN_SECONDS,
            target_seconds=SILENT_TARGET_SECONDS)
        relay.wait(lambda: driven(relay),
                   "no State showed a driven, turning motor",
                   lambda: scenario.exited([gateway, bridge, node, sender]),
                   cut=True)
        with relay.condition:
            cut_sample_us = relay.states[-1]["sample_us"]
            driven_volts = max(abs(volts) for *_, volts in
                               relay.states[-1]["motors"])

        failure = None
        try:
            unclean = scenario.stop([bridge, node])
            # Every command the RoboRIO had was built from a State the relay
            # passed before the cut, so the expiry is at most one timeout
            # past cut_sample_us; one more covers the stop and the settled
            # outputs.
            relay.wait(lambda: relay.states[-1]["sample_us"] >=
                       cut_sample_us + 2 * timeout_us,
                       "States through the expiry",
                       lambda: scenario.exited([gateway]))
            with relay.condition:
                if relay.forwarded_after_cut:
                    raise RuntimeError(f"the relay forwarded "
                                       f"{relay.forwarded_after_cut} "
                                       f"datagrams after the cut")
                if relay.driver_station_after_cut == 0:
                    raise RuntimeError("the Driver Station sent nothing after "
                                       "the main processor died")
                measured = judge_silence(list(relay.states),
                                         dict(relay.commands), timeout_us,
                                         status_hz)
            states, *_ = relay.recorded()
            boot = gateway_boot((output / "bridge.txt").read_text(), states)
            if unclean:
                raise RuntimeError(
                    f"not stopped cleanly within {STOP_SECONDS} s by SIGTERM "
                    f"(exit code; SIGKILLed past the bound): "
                    f"{', '.join(unclean)}")
        except RuntimeError as error:
            failure = error
        finally:
            relay.dump(output)
        # The robot's exit, a host sleep or a late tick explains a judgement
        # failure, so they are checked first and the judgement follows them.
        try:
            scenario.wait()
        except RuntimeError as error:
            if failure is None:
                raise
            raise RuntimeError(f"{error}; then: {failure}") from failure
        if failure is not None:
            raise RuntimeError(f"{failure} (see {output})") from failure

    print(f"silent main processor: driven at {driven_volts:.2f} V when it "
          f"died; neutral {measured['stop_after_observed_us']}"
          f" us after the last command's observed State (command_timeout_us "
          f"{timeout_us}), {measured['stop_after_expiry_us']} us past its "
          f"expiry, on a tick {measured['stop_tick_interval_us']} us after "
          f"the last driven one; motors at 0 V "
          f"{measured['zero_volts_after_stop_us']} us after the stop, "
          f"{measured['settled_states']} settled States all neutral")
    return output, boot


def _exit_on_sigterm(signum, _frame):
    # Raised in the main thread, so every Scenario and Relay `with` block
    # stops its processes and closes its sockets on the way out.
    raise SystemExit(128 + signum)


def main():
    signal.signal(signal.SIGTERM, _exit_on_sigterm)
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--wpilib",
        action="store_true",
        help="use the RoboRIO program under WPILib simulation as the gateway",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        help="create each scenario's log directory under this directory",
    )
    args = parser.parse_args()
    if args.output_dir is not None:
        args.output_dir.mkdir(parents=True, exist_ok=True)

    root = Path(__file__).resolve().parents[1]
    binaries = root / "bazel-bin" / SUBJECT_PACKAGE
    sim_gateway = (
        root / "bazel-bin/talOS/simulation/sim_gateway")

    needed = [binaries / "node", binaries / "send_target",
              root / "bazel-bin/talOS/bridge/hardware_node",
              root / SUBJECT_CONFIG]
    if not args.wpilib:
        needed.append(sim_gateway)
    for path in needed:
        if not path.is_file():
            raise RuntimeError(
                f"Build //{SUBJECT_PACKAGE}:all, "
                "//talOS/simulation:sim_gateway, and "
                "//talOS/bridge:hardware_node first")

    if args.wpilib:
        gradlew = root / "controller_processor/rio/gradlew"
        if not gradlew.is_file():
            raise RuntimeError(f"No Gradle wrapper at {gradlew}")

    # Holds the Mac awake for the run, including DarkWake maintenance sleep,
    # which a plain idle-sleep assertion (as Bazel takes) does not prevent;
    # -w ends it with this process, however that ends.
    caffeinate = None
    if sys.platform == "darwin":
        caffeinate = subprocess.Popen(
            ["caffeinate", "-s", "-i", "-w", str(os.getpid())])
    session_lock = None
    try:
        # Before the ports: a session's ports free before its topics do.
        # Held to the end, across every scenario; the run starts no
        # launcher of its own, so nothing it starts needs the lock.
        session_lock = hold_session_lock()
        check_ports()
        output, boot = run_driving_scenario(root, args.wpilib,
                                            args.output_dir)

        if args.wpilib:
            boots = {"driving": boot}
            check_ports()
            _, boots["disabled"] = run_disabled_scenario(root,
                                                         args.output_dir)
            check_ports()
            _, boots["silent"] = run_silent_main_processor_scenario(
                root, args.output_dir)
            check_boots_differ(boots)
            print(f"PASS (WPILib simulation): separate processes, motion, "
                  f"the stop on a disable while driven, watchdog stop, "
                  f"replay, no command taken while never enabled, the "
                  f"RoboRIO's own stop when the main processor dies, and a "
                  f"new boot id each start ({len(boots)}). Logs: {output}")
        else:
            print(f"PASS (sim_gateway): separate processes, motion, watchdog "
                  f"stop, replay. Logs: {output}")
    finally:
        if session_lock is not None:
            session_lock.close()
        if caffeinate is not None:
            caffeinate.terminate()
            caffeinate.wait()


if __name__ == "__main__":
    main()
