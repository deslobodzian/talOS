"""e2e: pure-C++ bench full-graph simulation under plain, ASan and TSan.

Runs the launcher on testdata/robot_cpp_sim.toml with every member a C++ binary:
hardware_node, sim_gateway --physics, studio_bridge, swerve_module, motor,
teleop and telemetry (no Python nodes, so every launched process runs
instrumented inside tools/sanitizer_lane.sh asan|tsan).

Two sessions, each its own launch: a disabled -> teleop driving -> released
-> disabled session with the Studio bridge, and a session (without the
Studio bridge) whose stick is held through a disable and through the
re-enable after it.

Schedules count from a node-clock time zero written via --schedule-start-file
only after wait_ready() observes the bridge's first accepted State, every
member's loop running, and (with the Studio bridge) studio_bridge bound and
settled, so sanitizer start-up overhead never races the scripted phases.
"""

import contextlib
from dataclasses import dataclass
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import unittest
import urllib.request

from python.runfiles import runfiles

import support
from talOS.build import sim_check

READY_TIMEOUT_S = 45
STOP_WAIT_S = 15
EXIT_WAIT_S = 5
LOG_DUMP_TIMEOUT_S = 15
NODE_CLOCK = (time.CLOCK_MONOTONIC_RAW if sys.platform == "darwin"
              else time.CLOCK_MONOTONIC)

# Teleop rescales axis -0.6 through deadband_frac = 0.1 -> (0.6 - 0.1) / 0.9.
TELEOP_DRIVE_RPS = (0.6 - 0.1) / (1.0 - 0.1) * 10.0  # ~5.56 rps
TELEOP_MOTOR_V = (0.6 - 0.1) / (1.0 - 0.1) * 2.0  # ~1.11 V

# Joystick 0 snapshots: centred, and driving (axis 1 drives the motor's
# voltage, axis 5 the swerve drive, button 6 is its hold-to-run).
STICK_NEUTRAL = "axes=0,0,0,0,0,0;buttons=0;pov=-1"
STICK_DRIVE = "axes=0,-0.6,0,0,0,-0.6;buttons=32;pov=-1"

DRIVE_SESSION_S = 3.2
DRIVE_MODES = "disabled:0.3,teleop:2.0,disabled:0.5"
DRIVE_STICK = f"0:{STICK_NEUTRAL}|0.6:{STICK_DRIVE}|2.0:{STICK_NEUTRAL}"

# The held-stick session, in seconds from the schedule's time zero. Teleop
# arms on the centred stick (0.3 to 0.5) and drives from 0.5; the stick is
# still held when the robot disables at 1.0 and when it re-enables at 1.4;
# it returns to centre at 1.8, drives again from 1.9 and is released at 2.05,
# 150 ms before the last disable, so only the first disable has a driving
# command in flight across it.
HELD_DISABLE_S = 1.0
HELD_REENABLE_S = 1.4
HELD_RELEASE_S = 1.8
HELD_PUSH_S = 1.9
HELD_LET_GO_S = 2.05
HELD_END_DISABLE_S = 2.2
HELD_SESSION_S = 2.6
HELD_MODES = ("disabled:0.3,teleop:0.7,disabled:0.4,teleop:0.8,"
              "disabled:0.3")
HELD_STICK = (f"0:{STICK_NEUTRAL}|0.5:{STICK_DRIVE}|"
              f"{HELD_RELEASE_S}:{STICK_NEUTRAL}|{HELD_PUSH_S}:{STICK_DRIVE}|"
              f"{HELD_LET_GO_S}:{STICK_NEUTRAL}")
# |applied volts| above which a State shows a motor driven by the stick
# (the bench motor's 1.11 V, the swerve drive's ~5.56 rps velocity loop).
DRIVING_V = 0.1

EXPECTED_MEMBERS = frozenset({
    "hardware_node",
    "sim_gateway",
    "studio_bridge",
    "motor",
    "swerve_module",
    "teleop",
    "telemetry",
})


def rlocation(path):
    found = runfiles.Create().Rlocation(path, source_repo="")
    if not found or not os.path.exists(found):
        raise FileNotFoundError(f"missing runfile: {path}")
    return found


def start_schedule(path):
    """Writes the schedule's time zero, now on the node clock, and returns
    it in nanoseconds."""
    pending = path + ".pending"
    start_ns = time.clock_gettime_ns(NODE_CLOCK)
    with open(pending, "w", encoding="utf-8") as f:
        f.write(str(start_ns))
    os.rename(pending, path)
    return start_ns


def dump_jsonl(log_dump, session, topic, node=None):
    args = [log_dump, "--format", "jsonl"]
    if node:
        args += ["--node", node]
    args += ["--topic", topic, session]
    proc = subprocess.run(
        args, capture_output=True, text=True, timeout=LOG_DUMP_TIMEOUT_S,
        check=True)
    return [json.loads(line) for line in proc.stdout.splitlines()
            if line.startswith("{")]


def parse_decoded_fields(row):
    fields = {}
    for item in row["decoded"].strip("{}").split(", "):
        key, value = item.split(": ", 1)
        fields[key] = value
    return fields


def fetch_studio_docs(output):
    """(/channels.json, /system.json) from the live session's studio_bridge,
    None for each it could not fetch."""
    live_sessions = [os.path.join(output, d) for d in os.listdir(output)
                     if os.path.isdir(os.path.join(output, d))]
    if len(live_sessions) != 1:
        return None, None
    with open(os.path.join(live_sessions[0], "manifest.json"),
              encoding="utf-8") as mf:
        live_manifest = json.load(mf)
    bridge_entry = next((n for n in live_manifest.get("nodes", [])
                         if n.get("name") == "studio_bridge"), None)
    if not bridge_entry or not sim_check.valid_http_port(
            bridge_entry.get("http_port")):
        return None, None
    base_url = f"http://127.0.0.1:{bridge_entry['http_port']}"
    docs = []
    for page in ("channels.json", "system.json"):
        with urllib.request.urlopen(f"{base_url}/{page}", timeout=5) as resp:
            docs.append(json.loads(resp.read().decode("utf-8")))
    return tuple(docs)


def drives(motors):
    """Whether any motor of a request or command is not neutral."""
    return any(req != support.NEUTRAL for req in motors.values())


@dataclass
class Session:
    path: str
    diagnostics: str
    # The schedule's time zero on the node clock, which is also the clock of
    # the simulator's State and Driver Station stamps.
    start_ns: int
    live: object


class CppFullGraphSimTest(unittest.TestCase):

    def setUp(self):
        self.launcher = rlocation(os.environ["LAUNCHER"])
        self.log_dump = rlocation(os.environ["LOG_DUMP"])
        self.registry_unlink = rlocation(os.environ["REGISTRY_UNLINK"])
        self.report = sim_check.load_session_report(
            rlocation("_main/talOS/launcher/session_report.py"))
        self.config_path = Path(rlocation(os.environ["CONFIG"]))
        self.root = Path(self.launcher).parents[2]
        layout = support.device_layout(self.config_path)
        drive_ids = [i for i, sub, name, kind in layout
                     if sub == "swerve_module" and kind == "motors"
                     and name == "drive"]
        motor_ids = [i for i, sub, _, kind in layout
                     if sub == "motor" and kind == "motors"]
        self.assertEqual(len(drive_ids), 1, layout)
        self.assertEqual(len(motor_ids), 1, layout)
        self.drive_id = drive_ids[0]
        self.motor_id = motor_ids[0]

    @contextlib.contextmanager
    def session(self, modes, stick, session_s, studio, live=None):
        """Runs one launch of the config under `modes` and `stick` for
        `session_s` after its schedule starts, checks that it started,
        stopped in order and passes the session judge, and yields the
        Session; `live(output)` runs while the session is still running.
        A failure keeps the launch log and session as test outputs."""
        gateway_port, bridge_port = sim_check.udp_ports()
        with tempfile.TemporaryDirectory(
                dir=os.environ.get("TEST_TMPDIR")) as tmp:
            work = os.path.join(tmp, "work")
            os.makedirs(work)
            os.symlink(str(self.root), os.path.join(work, "bazel-bin"))
            output = os.path.join(tmp, "sessions")
            os.makedirs(output)
            log = os.path.join(tmp, "launch.log")
            start_file = os.path.join(tmp, "schedule_start")

            env = os.environ.copy()
            env.pop("TALOS_SHM_NAMESPACE", None)
            env["TEST_TMPDIR"] = os.environ.get("TEST_TMPDIR") or tmp

            gateway_args = [
                "--physics",
                "--mode-schedule", modes,
                "--joystick-schedule", stick,
                "--schedule-start-file", start_file,
            ]
            args = [
                self.launcher, "--config", str(self.config_path),
                "--sim", "--start-sim-gateway",
            ]
            if studio:
                args += ["--start-studio-bridge", "--studio-http-port", "0"]
            args += [
                "--remote", "127.0.0.1",
                "--remote-port", str(gateway_port),
                "--local-port", str(bridge_port),
                "--output-dir", output,
                "--duration-s",
                str(READY_TIMEOUT_S + int(session_s) + 30),
            ]
            for arg in gateway_args:
                args += ["--sim-gateway-arg", arg]

            try:
                live_result = None
                start_ns = None
                try:
                    with open(log, "wb") as out, \
                            sim_check.Launch(args, out, cwd=work,
                                             env=env) as launch:
                        unready = sim_check.wait_ready(
                            launch, output, READY_TIMEOUT_S, studio=studio)
                        ended = launch.process.poll()
                        if not unready and ended is None:
                            start_ns = start_schedule(start_file)
                            try:
                                ended = launch.process.wait(timeout=session_s)
                            except subprocess.TimeoutExpired:
                                pass
                        if not unready and ended is None and live:
                            live_result = live(output)
                        in_order, killed = launch.finish(
                            STOP_WAIT_S, EXIT_WAIT_S)
                finally:
                    subprocess.run([self.registry_unlink], env=env,
                                   check=False)

                with open(log, encoding="utf-8", errors="replace") as f:
                    diagnostics = f.read()
                self.assertEqual(unready, "", diagnostics)
                self.assertIsNone(
                    ended, f"launch exited early ({ended}):\n{diagnostics}")
                self.assertTrue(
                    in_order,
                    f"launch did not stop in order:\n{diagnostics}")
                self.assertEqual(killed, [], diagnostics)
                self.assertEqual(launch.process.returncode, 0, diagnostics)

                sessions = [os.path.join(output, d)
                            for d in os.listdir(output)
                            if os.path.isdir(os.path.join(output, d))]
                self.assertEqual(len(sessions), 1, os.listdir(output))
                path = sessions[0]

                problems = sim_check.judge(
                    path, self.log_dump, self.report, studio=studio)
                self.assertEqual(
                    problems, [],
                    f"session judge failed: {problems}\n{diagnostics}")

                with open(os.path.join(path, "manifest.json"),
                          encoding="utf-8") as f:
                    manifest = json.load(f)
                names = {n["name"] for n in manifest["nodes"]}
                expected = (EXPECTED_MEMBERS if studio
                            else EXPECTED_MEMBERS - {"studio_bridge"})
                self.assertEqual(names, expected, diagnostics)
                yield Session(path, diagnostics, start_ns, live_result)
            except BaseException:
                kept = sim_check.preserve_failure_artifacts(
                    log, output, subdir=f"{self._testMethodName}_failure")
                if kept:
                    print(f"failure artifacts preserved: {kept}",
                          file=sys.stderr)
                raise

    def owner_requests(self, session, owner):
        """(now_ms, decoded request) of each request `owner` sent."""
        return [(r["now_ms"], support.hardware(r))
                for r in dump_jsonl(self.log_dump, session,
                                    f"/hw/request/{owner}", owner)
                if r["kind"] == "SEND"]

    # REQ-OPS-30: full-graph C++ composition evidence under plain, ASan and
    # TSan (disabled -> teleop actuation -> disabled, with supervised Studio
    # bridge).
    def test_cpp_full_graph_drives_and_neutralizes_cleanly(self):
        drive_id, motor_id = self.drive_id, self.motor_id
        with self.session(DRIVE_MODES, DRIVE_STICK, DRIVE_SESSION_S,
                          studio=True, live=fetch_studio_docs) as run:
            session, diagnostics = run.path, run.diagnostics
            channels_doc, system_doc = run.live or (None, None)

            # Hardware link health at end of session.
            status_rows = dump_jsonl(self.log_dump, session, "/hw/status")
            self.assertTrue(status_rows, f"no /hw/status:\n{diagnostics}")
            last_status = parse_decoded_fields(status_rows[-1])
            self.assertEqual(last_status["configured"], "true", last_status)
            for field, value in last_status.items():
                if field.startswith("alert_"):
                    self.assertEqual(
                        value, "false", f"{field}: {last_status}")
                if field in ("motor_fault_mask",
                             "gateway_rejected_command_count",
                             "gateway_apply_failure_count",
                             "gateway_device_reset_count"):
                    self.assertEqual(value, "0", f"{field}: {last_status}")

            # Both C++ actuator owners drive under teleop and return to
            # neutral when the stick is released at 2.0 s, while teleop
            # is still enabled (it ends at 2.3 s), and send only neutral
            # from then to the end of the session. The release, not the
            # disable, ends their driving, so this session has no command
            # in flight across a disable and is held above to no rejected
            # command; test_stick_held_through_disable_and_reenable holds
            # the stick through one.
            swerve_reqs = [
                (t, support.motor_requests({"hardware": req})[drive_id])
                for t, req in self.owner_requests(session, "swerve_module")
            ]
            motor_reqs = [
                (t, support.motor_requests({"hardware": req})[motor_id])
                for t, req in self.owner_requests(session, "motor")
            ]
            swerve_active = [
                t for t, req in swerve_reqs
                if req[0] == "velocity"
                and abs(abs(req[2]) - TELEOP_DRIVE_RPS) < 0.1
            ]
            motor_active = [
                t for t, req in motor_reqs
                if req[0] == "voltage"
                and abs(req[2] - TELEOP_MOTOR_V) < 0.1
            ]
            self.assertGreater(
                len(swerve_active), 10,
                f"swerve_module did not drive in teleop "
                f"({len(swerve_reqs)} total requests)\n{diagnostics}")
            self.assertGreater(
                len(motor_active), 10,
                f"motor did not drive in teleop "
                f"({len(motor_reqs)} total requests)\n{diagnostics}")

            for owner, requests, active in (
                    ("swerve_module", swerve_reqs, swerve_active),
                    ("motor", motor_reqs, motor_active)):
                tail = [req for t, req in requests if t > active[-1]]
                self.assertGreater(
                    len(tail), 5,
                    f"{owner} sent {len(tail)} requests after the "
                    "release")
                self.assertTrue(
                    all(req == support.NEUTRAL for req in tail),
                    f"{owner} did not return to neutral on the release")

            # Physics simulator applied the commands and returned nonzero
            # motor motion in /hw/state.
            state_rows = [
                r for r in dump_jsonl(self.log_dump, session, "/hw/state",
                                      "hardware_node")
                if r["kind"] == "SEND"
            ]
            self.assertTrue(state_rows, "no /hw/state records")
            max_vel = {drive_id: 0.0, motor_id: 0.0}
            for row in state_rows:
                for motor in support.hardware(row)["motors"]:
                    mid = motor["id"]
                    if mid in max_vel:
                        max_vel[mid] = max(
                            max_vel[mid], abs(motor["velocity_rps"]))
            self.assertGreater(
                max_vel[drive_id], 0.5,
                f"swerve drive motor never moved in physics sim: {max_vel}")
            self.assertGreater(
                max_vel[motor_id], 0.5,
                f"bench motor never moved in physics sim: {max_vel}")

            # Telemetry node received live subsystem states and published
            # its dictionary over /talos/telemetry to studio_bridge.
            telemetry_inputs = [
                r for r in dump_jsonl(
                    self.log_dump, session,
                    "/motor/state,/swerve_module/state", "telemetry")
                if r["kind"] == "MESSAGE"
            ]
            telemetry_topics = {r["topic"] for r in telemetry_inputs}
            self.assertEqual(
                telemetry_topics, {"/motor/state", "/swerve_module/state"},
                f"telemetry missed expected subsystem state topics: "
                f"{telemetry_topics}\n{diagnostics}")
            self.assertIsNotNone(
                channels_doc,
                f"failed to fetch /channels.json from studio_bridge\n"
                f"{diagnostics}")
            channel_names = {
                ch["name"] for ch in channels_doc.get("channels", [])
            }
            self.assertTrue(
                any(name.startswith("motor/state/")
                    for name in channel_names),
                f"/channels.json missing motor/state/*: "
                f"{sorted(channel_names)[:20]}")
            self.assertTrue(
                any(name.startswith("swerve_module/state/")
                    for name in channel_names),
                f"/channels.json missing swerve_module/state/*: "
                f"{sorted(channel_names)[:20]}")
            self.assertIsNotNone(
                system_doc,
                f"failed to fetch /system.json from studio_bridge\n"
                f"{diagnostics}")
            self.assertTrue(
                system_doc.get("nodes"),
                f"/system.json reported no live nodes: {system_doc}")

    # REQ-SAFE-18: from the disable's own State every output is neutral, and
    # the commands in flight across it are refused.
    # REQ-SAFE-17: those in-flight driving commands are the only commands
    # the gateway counts as rejected.
    # REQ-SAFE-02: no owner's request built from a disabled State drives.
    # REQ-SAFE-14: the stick held through the disable drives nothing after
    # the re-enable until it has been centred once.
    # REQ-SAFE-10: the re-enable starts a new mode generation, end to end.
    def test_stick_held_through_disable_and_reenable(self):
        with self.session(HELD_MODES, HELD_STICK, HELD_SESSION_S,
                          studio=False) as run:
            self.judge_held_stick(run)

    def judge_held_stick(self, run):
        session, diagnostics = run.path, run.diagnostics
        owned = {"swerve_module": self.drive_id, "motor": self.motor_id}

        def at_s(time_us):
            """Seconds from the schedule's time zero of a node-clock stamp
            in microseconds (the simulator stamps State and Driver Station
            packets on the node clock)."""
            return (time_us * 1000 - run.start_ns) / 1e9

        def volts(state):
            return {m["id"]: m["voltage"] for m in state["motors"]}

        # The bridge's log, in its order: every accepted State and every
        # merged command it sent, each with the node-clock time it was
        # published (log_dump's now_ms, counted from the session's earliest
        # record, support.log_baseline_ns); a command's is read after its
        # sendto returned (HardwareNode::Publish follows SendToGateway).
        origin_ns = support.log_baseline_ns(Path(session))
        bridge = [(r["topic"], origin_ns + r["now_ms"] * 1e6,
                   support.hardware(r))
                  for r in dump_jsonl(self.log_dump, session,
                                      "/hw/state,/hw/command",
                                      "hardware_node")
                  if r["kind"] == "SEND"]
        states = [s for topic, _, s in bridge if topic == "/hw/state"]
        state_rows = [i for i, (topic, _, _) in enumerate(bridge)
                      if topic == "/hw/state"]
        self.assertTrue(states, f"no /hw/state records\n{diagnostics}")
        enabled_at = [i for i, s in enumerate(states) if s["enabled"]]
        self.assertTrue(enabled_at, "the gateway never enabled")
        # k: the disable's State, the first disabled one after an enabled
        # one; r: the re-enable's.
        k = next((i for i in range(enabled_at[0], len(states))
                  if not states[i]["enabled"]), None)
        self.assertIsNotNone(k, "the gateway never disabled")
        r = next((i for i in range(k, len(states)) if states[i]["enabled"]),
                 None)
        self.assertIsNotNone(r, "the gateway never re-enabled")
        self.assertTrue(
            HELD_DISABLE_S <= at_s(states[k]["sample_time_us"])
            < HELD_REENABLE_S <= at_s(states[r]["sample_time_us"])
            < HELD_RELEASE_S,
            f"disable at {at_s(states[k]['sample_time_us']):.4f} s, "
            f"re-enable at {at_s(states[r]['sample_time_us']):.4f} s: "
            f"not the scripted {HELD_DISABLE_S} s and {HELD_REENABLE_S} s")
        sequences = [s["sequence"] for s in states[k - 1:k + 2]]
        self.assertEqual(
            sequences, list(range(sequences[0], sequences[0] + 3)),
            "the bridge missed a State next to the disable")

        # The stick was held, and both owners driving, up to the disable:
        # the last enabled State shows both motors under voltage.
        before = volts(states[k - 1])
        for owner, motor in owned.items():
            self.assertGreater(
                abs(before[motor]), DRIVING_V,
                f"{owner} was not driving when the robot disabled: "
                f"{before}")

        # Simulator truth, the State: from the disable's own State to the
        # re-enable every output is neutral and no command is in force
        # (REQ-SAFE-18 states no delay: the gateway neutralizes in the tick
        # that sees the disable, before it reads the State).
        for state in states[k:r]:
            when = at_s(state["sample_time_us"])
            self.assertFalse(state["enabled"], f"enabled at {when:.4f} s")
            self.assertFalse(
                state["command_active"],
                f"a command was in force while disabled, at {when:.4f} s")
            self.assertTrue(
                all(v == 0.0 for v in volts(state).values()),
                f"output driven while disabled, at {when:.4f} s: "
                f"{volts(state)}")
        # From the re-enable until the stick is centred at HELD_RELEASE_S,
        # every output stays neutral: the held stick has not armed teleop.
        held = [s for s in states[r:]
                if at_s(s["sample_time_us"]) < HELD_RELEASE_S]
        self.assertGreater(len(held), 40, "too few States with the stick "
                           "held after the re-enable")
        for state in held:
            self.assertTrue(
                state["enabled"] and all(
                    v == 0.0 for v in volts(state).values()),
                f"output driven with the stick held after the re-enable, at "
                f"{at_s(state['sample_time_us']):.4f} s: {volts(state)}")
        # Centred once, then moved: both motors drive again.
        resumed = [s for s in states
                   if HELD_PUSH_S <= at_s(s["sample_time_us"])
                   < HELD_END_DISABLE_S]
        for owner, motor in owned.items():
            self.assertTrue(
                any(abs(volts(s)[motor]) > DRIVING_V for s in resumed),
                f"{owner} did not drive again after the stick was centred "
                "and moved")

        # The commands in flight across the disable. The gateway advances
        # its epoch in the disable's tick k before it drains that tick's
        # commands, and sends State k after the drain (Endpoint::Tick), so
        # every command of the old epoch it drains from tick k on is
        # refused. The bridge builds none once it has State k
        # (HardwareNode::InvalidateRequests): from then on it sends only
        # neutral commands, of the new epoch, which the gateway refuses
        # while disabled without counting them (REQ-SAFE-17). Per tick the
        # gateway counts at most one refusal, the tick's newest command;
        # with the stick held every old-epoch command drives. So the count
        # rises only in the ticks that drain an old-epoch driving command
        # sent after tick k-1's drain: tick k, whose batch holds only those
        # (State k, and so any new-epoch command, comes after its drain),
        # and tick k+1 for one sent between tick k's drain and the bridge's
        # receipt of State k. Nominally, then, N = 2: at most two counted,
        # in ticks k and k+1 (5 ms gateway and owner periods, a bridge that
        # reads a State within one gateway period). A bridge pass that sent
        # an old-epoch command later than that widens the window to the
        # tick that drained it, and only by that: each command's last
        # possible tick is the first whose sample time is send_slack_ns past
        # the command's publication time. That time is read after sendto
        # returns, so a bridge preempted before or during its send only
        # moves it later, and the gateway samples a tick's time before it
        # drains its socket (Endpoint::Tick), so a command on the socket by
        # then is drained in that tick. Loopback delivery normally completes
        # inside sendto; send_slack_ns allows for the kernel deferring it
        # (softirq work handed to ksoftirqd on a loaded host), the one
        # host-timing allowance left: no record says which tick drained a
        # refused command (State's last_command_sequence advances only on
        # an accepted one, and sim_gateway logs no frames). This 2.5 ms e2e
        # loopback slack is accepted rather than widening hardware::Endpoint
        # on the RoboRIO path, because deterministic component tests
        # (//talOS/hardware:gateway_test) prove REQ-SAFE-17 at exact ticks.
        # Nothing is counted before tick k (the stick was steady), at the
        # re-enable (only neutral commands are in flight across it) or at
        # the last disable (the stick was released 150 ms before it).
        send_slack_ns = 2_500_000
        old_epoch = states[k - 1]["epoch"]
        last_ticks = []
        sent_in_tick_k = []
        for row, (topic, sent_ns, command) in enumerate(bridge):
            if (topic != "/hw/command" or command["epoch"] != old_epoch
                    or not any(m["mode"] != "neutral"
                               for m in command["motors"])):
                continue
            last = next((j for j, s in enumerate(states)
                         if s["sample_time_us"] * 1000
                         >= sent_ns + send_slack_ns), len(states) - 1)
            if last >= k:
                last_ticks.append(last)
            # Sent after the bridge had State k-1 (so after tick k-1's
            # drain) and send_slack_ns before State k's sample: tick k
            # drained it as its newest command.
            if row > state_rows[k - 1] and last == k:
                sent_in_tick_k.append(command)
        rejected = [s["counters"]["rejected_command_count"] for s in states]
        self.assertEqual(
            rejected[:k], [0] * k,
            "the gateway rejected a command before the disable")
        self.assertTrue(last_ticks, "no evidence: no driving command could "
                        "be in flight across the disable")
        window_end = max(last_ticks)
        counted = rejected[window_end]
        late = [(states[i]["sequence"], rejected[i])
                for i in range(window_end, len(states))
                if rejected[i] != counted]
        self.assertEqual(
            late, [], "the gateway rejected a command after the disable's "
            f"in-flight window (ticks {states[k]['sequence']} to "
            f"{states[window_end]['sequence']}, {counted} counted in it)")
        self.assertLessEqual(
            counted, min(len(last_ticks), window_end - k + 1),
            f"more commands rejected at the disable than were in flight "
            f"across it: {len(last_ticks)} commands over ticks "
            f"{states[k]['sequence']} to {states[window_end]['sequence']}")
        if sent_in_tick_k:
            self.assertEqual(
                rejected[k], 1, "the disable's tick drained a driving "
                "command of the old epoch and did not count it rejected")
        print(f"disable at tick {states[k]['sequence']}: "
              f"{len(last_ticks)} driving commands in flight across it, "
              f"{len(sent_in_tick_k)} surely in its own tick; {counted} "
              f"counted, over ticks {states[k]['sequence']} to "
              f"{states[window_end]['sequence']}", flush=True)
        # Nothing that drives leaves the bridge while the gateway is
        # disabled.
        for topic, _, command in bridge[state_rows[k]:state_rows[r]]:
            if topic == "/hw/command":
                self.assertTrue(
                    all(m["mode"] == "neutral" and m["demand"] == 0.0
                        for m in command["motors"]),
                    f"the bridge sent a driving command while disabled: "
                    f"{command}")

        # Each owner's requests, by the State each was built from (its
        # observed_time_us is that State's sample time).
        by_sample = {s["sample_time_us"]: i for i, s in enumerate(states)}
        for owner in owned:
            disabled, held_after = 0, 0
            for now_ms, request in self.owner_requests(session, owner):
                i = by_sample.get(request["observed_time_us"])
                if i is None:
                    continue
                in_disable = k <= i < r
                in_held = (i >= r and at_s(states[i]["sample_time_us"])
                           < HELD_RELEASE_S)
                if not (in_disable or in_held):
                    continue
                disabled += in_disable
                held_after += in_held
                why = ("disabled" if in_disable
                       else "stick held after the re-enable")
                self.assertFalse(
                    any(m["mode"] != "neutral" or m["demand"] != 0.0
                        for m in request["motors"]),
                    f"{owner} sent a driving request at {now_ms:.1f} ms "
                    f"built from the State of tick {states[i]['sequence']} "
                    f"({why}): {request['motors']}")
            self.assertGreater(disabled, 40, f"{owner}: too few requests "
                               "built from disabled States")
            self.assertGreater(held_after, 40, f"{owner}: too few requests "
                               "with the stick held after the re-enable")

        # The Driver Station packets teleop received: the re-enable starts
        # a generation of its own, later than the one the stick was pushed
        # in, so no target of that one can be selected after it.
        packets = [support.hardware(r)
                   for r in dump_jsonl(self.log_dump, session,
                                       "/hw/state/driver_station", "teleop")
                   if r["kind"] == "MESSAGE"]
        first = {p["mode_since_us"] for p in packets
                 if p["enabled"] and at_s(p["sample_time_us"])
                 < HELD_DISABLE_S}
        between = {p["mode_since_us"] for p in packets
                   if not p["enabled"] and HELD_DISABLE_S
                   <= at_s(p["sample_time_us"]) < HELD_REENABLE_S}
        second = {p["mode_since_us"] for p in packets
                  if p["enabled"] and HELD_REENABLE_S
                  <= at_s(p["sample_time_us"]) < HELD_END_DISABLE_S}
        self.assertEqual(len(first), 1, f"teleop generations before the "
                         f"disable: {first}")
        self.assertEqual(len(second), 1, f"teleop generations after the "
                         f"re-enable: {second}")
        self.assertTrue(between, "teleop received no disabled packet")
        self.assertGreater(
            min(second), max(first | between),
            f"the re-enable did not start a new generation: before "
            f"{first}, disabled {between}, after {second}")


if __name__ == "__main__":
    unittest.main()
