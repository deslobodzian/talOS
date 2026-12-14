"""The talos package, end to end through libtalos_node on talos.testing.Sim."""

import ctypes
import enum
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import textwrap
import threading
import unittest
from unittest import mock

from python.runfiles import runfiles
import talos
from talos import _abi
from talos.testing import Sim
from demo.Goal import Goal
from demo.Phase import Phase
from demo.Report import Report
from demo.Status import Status
from talOS.python.talos_test_support import ROBOT_TOML


class Planner:
    """Publishes a goal every tick."""

    def __init__(self, node):
        self.node = node
        self.height = node.param("height_rot", 0.0)
        self.goal = node.publish(Goal, "/planner/goal")

    def update(self):
        self.goal.send(height_rot=self.height, enabled=True,
                       tick_count=self.node.tick)


class Follower:
    """Reports the planner's goal, scaled by its gain."""

    def __init__(self, node):
        self.node = node
        self.gain = node.param("gain")
        self.received = []
        self.goal = node.subscribe(Goal, "/planner/goal",
                                   callback=self.received.append)
        self.status = node.publish(Status, "/follower/status")

    def update(self):
        goal = self.goal.value
        if goal is not None:
            self.status.send(height_rot=goal.height_rot * self.gain,
                             at_goal=goal.enabled, tick_count=self.node.tick)


class Stepper:
    class State(enum.Enum):
        IDLE = 1
        MOVING = 2

    def __init__(self, node):
        self.node = node
        self.sm = talos.StateMachine(node, Stepper.State.IDLE)
        self.seen = []  # (tick, state, just_entered) at each update

    def update(self):
        self.seen.append((self.node.tick, self.sm.state, self.sm.just_entered))
        if self.node.tick == 2:
            self.sm.go(Stepper.State.MOVING)


class Clock:
    """No update(), so stepping weeks of virtual time runs no timer."""

    def __init__(self, node):
        self.node = node


class TwoNodesTest(unittest.TestCase):
    # REQ-CONTRACT-14: Python reads the node clock, and a test the Sim
    # clock, as integer nanoseconds, as C++ does with now().nanos().
    def test_now_ns_is_the_exact_node_clock(self):
        sim = Sim.from_toml(ROBOT_TOML)
        clock = sim.add(Clock, "planner")
        # 50.7 days, where float seconds no longer round-trip: each step
        # converts exactly, their sum does not.
        sim.step(4_000_000.0)
        sim.step(378_605.124704419)
        expected = 4_378_605_124_704_419
        self.assertEqual(clock.node.now_ns, expected)
        self.assertEqual(sim.now_ns, expected)
        self.assertNotEqual(round(clock.node.now * 1e9), expected)

    def test_python_nodes_talk_over_a_topic(self):
        sim = Sim.from_toml(ROBOT_TOML)
        sim.add(Planner, "planner")
        follower = sim.add(Follower, "follower")
        sim.step(0.055)

        status = sim.latest(Status, "/follower/status")
        self.assertEqual(status.height_rot, 2.5)
        self.assertTrue(status.at_goal)
        self.assertEqual(status.tick_count, 4)  # ticks 0..4 ran by 50 ms
        self.assertEqual([g.tick_count for g in follower.received],
                         [0, 1, 2, 3, 4])
        self.assertTrue(follower.goal.fresh())
        self.assertFalse(follower.goal.fresh(max_age=0.001))
        self.assertFalse(follower.goal.fresh(max_age=-0.01))
        self.assertLess(follower.goal.age, 0.01)
        self.assertEqual(sim.node("follower").period, 0.01)
        self.assertAlmostEqual(sim.now, 0.055)

    # REQ-RT-02, REQ-RT-19
    def test_an_at_drain_callback_hears_every_message_at_the_next_tick(self):
        """wake=Wake.AT_DRAIN reaches the node: goals published at 2 and 3
        ms reach the callback in order at the 10 ms tick's drain, not as
        they are published."""
        sim = Sim.from_toml(ROBOT_TOML)
        collector = sim.add(AtDrainCollector, "collector")
        sim.step(0.002)
        for tick in (7, 8):
            sim.publish(Goal, "/planner/goal", height_rot=0.0, enabled=True,
                        tick_count=tick)
            sim.step(0.001)
        self.assertEqual(collector.heard, [])
        sim.step(0.007)
        self.assertEqual(collector.heard, [(7, 10), (8, 10)])

    # REQ-RT-19: omitting wake= defaults to Wake.ON_PUBLISH; in a timed node
    # (10 ms update()), a publication at 2 ms runs the callback at now == 2 ms
    # before the 10 ms tick.
    def test_default_subscribe_callback_wakes_timed_node_on_publish(self):
        class PromptCollector:
            def __init__(self, node):
                self.node = node
                self.heard = []
                self.updates = 0
                node.subscribe(Goal, "/planner/goal", callback=self.hear)

            def hear(self, goal):
                self.heard.append((goal.tick_count, self.node.now_ns))

            def update(self):
                self.updates += 1

        sim = Sim.from_toml(ROBOT_TOML)
        collector = sim.add(PromptCollector, "collector")
        sim.step(0.002)
        sim.publish(Goal, "/planner/goal", height_rot=0.0, enabled=True,
                    tick_count=7)
        sim.step(0.001)
        self.assertEqual(collector.heard, [(7, 2_000_000)])
        self.assertEqual(collector.updates, 0)
        sim.step(0.008)
        self.assertEqual(collector.updates, 1)
        self.assertEqual(collector.heard, [(7, 2_000_000)])

    # REQ-SAFE-31: Sim.remove destroys the hosted node and invalidates its
    # Python wrappers; mid-run Sim.add starts at now_ns with no catch-up ticks
    # and delivers only messages published after attach.
    def test_remove_and_mid_run_add_restart_node_cleanly(self):
        import gc
        import weakref

        sim = Sim.from_toml(ROBOT_TOML)
        first = sim.add(Follower, "follower")
        first_node = sim.node("follower")
        first_sub = first.goal
        first_ref = weakref.ref(first)

        sim.publish(Goal, "/planner/goal", height_rot=1.0, enabled=True,
                    tick_count=1)
        sim.step(0.025)
        self.assertEqual(len(first.received), 1)
        self.assertEqual(first_node.tick, 2)

        sim.remove("follower")
        # Stale handles raise TalosError rather than touching freed memory.
        with self.assertRaises(talos.TalosError):
            _ = first_node.name
        with self.assertRaises(talos.TalosError):
            _ = first_sub.has_value
        with self.assertRaises(talos.TalosError):
            sim.remove("follower")
        with self.assertRaises(talos.TalosError):
            sim.node("follower")

        # Callback tables were cleared so the removed node object is collectible.
        del first, first_node, first_sub
        gc.collect()
        self.assertIsNone(first_ref())

        # Publications before re-add must not reach the restarted node.
        sim.publish(Goal, "/planner/goal", height_rot=2.0, enabled=True,
                    tick_count=2)
        sim.step(0.01)
        self.assertEqual(sim.now_ns, 35_000_000)

        restarted = sim.add(Follower, "follower")
        restarted_node = sim.node("follower")
        self.assertEqual(restarted_node.now_ns, 35_000_000)
        self.assertEqual(restarted_node.tick, 0)
        sim.step(0.01)
        self.assertEqual(restarted_node.tick, 1)
        self.assertEqual(restarted.received, [])
        self.assertFalse(restarted.goal.has_value)

        sim.publish(Goal, "/planner/goal", height_rot=3.0, enabled=True,
                    tick_count=3)
        sim.step(0.01)
        self.assertEqual([g.tick_count for g in restarted.received], [3])
        status = sim.latest(Status, "/follower/status")
        self.assertEqual(status.height_rot, 6.0)

        # Calling remove() or add() from inside step() raises TalosError.
        class Reenter:
            def __init__(self, node):
                self.action = None

            def update(self):
                if self.action is not None:
                    self.action()

        reenter = sim.add(Reenter, "planner")
        reenter.action = lambda: sim.remove("follower")
        with self.assertRaises(talos.TalosError):
            sim.step(0.01)
        reenter.action = lambda: sim.add(Clock, "vision")
        with self.assertRaises(talos.TalosError):
            sim.step(0.02)
        reenter.action = None
        sim.step(0.02)


class AtDrainCollector:
    """Hears every /planner/goal at the node's drains, never woken by one:
    (tick_count, node time in ms) per goal."""

    def __init__(self, node):
        self.node = node
        self.heard = []
        node.subscribe(Goal, "/planner/goal", callback=self.hear,
                       wake=talos.Wake.AT_DRAIN)

    def hear(self, goal):
        self.heard.append((goal.tick_count, round(self.node.now * 1000)))

    def update(self):
        pass


class RunTest(unittest.TestCase):
    def test_run_freezes_the_built_node_out_of_collection(self):
        # gc.freeze is process-wide: run in a child process.
        probe = textwrap.dedent("""
            import gc, sys, tempfile
            import talos

            built = []

            class Probe:
                def __init__(self, node):
                    assert gc.get_freeze_count() == 0
                    built.append(self)

            with tempfile.NamedTemporaryFile("w", suffix=".toml") as config:
                config.write(sys.argv[1])
                config.flush()
                code = talos.run(Probe, "planner", "//talOS/python:probe",
                                 ["probe", "--describe", "--config",
                                  config.name])
            assert code == 0, code
            assert gc.get_freeze_count() > 0
            assert not any(o is built[0] for o in gc.get_objects())
        """)
        result = subprocess.run([sys.executable, "-c", probe, ROBOT_TOML],
                                capture_output=True, text=True, timeout=30)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)


    # REQ-OPS-06: holds_stop, by which the launcher holds a stop through a
    # Python node's start-up, reaches its --describe as params do.
    def test_describe_reports_every_param_the_constructor_read(self):
        # The launcher refuses a subsystem key no node reads, so a Python
        # node's reads (set or not, its own table or another's) must reach
        # --describe through the C ABI.
        probe = textwrap.dedent("""
            import sys, tempfile
            import talos

            class Probe:
                def __init__(self, node):
                    node.param("height_rot")
                    node.param("absent_v", 0.0)
                    node.param_of("follower", "gain", 1.0)

            with tempfile.NamedTemporaryFile("w", suffix=".toml") as config:
                config.write(sys.argv[1])
                config.flush()
                sys.exit(talos.run(Probe, "planner", "//talOS/python:probe",
                                   ["probe", "--describe", "--config",
                                    config.name]))
        """)
        result = subprocess.run([sys.executable, "-c", probe, ROBOT_TOML],
                                capture_output=True, text=True, timeout=30)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        described = json.loads(result.stdout[result.stdout.index("{"):])
        self.assertTrue(described["holds_stop"])
        self.assertEqual(described["params"], [
            {"subsystem": "planner", "key": "height_rot"},
            {"subsystem": "planner", "key": "absent_v"},
            {"subsystem": "follower", "key": "gain"},
        ])

    # REQ-RT-23: a Python update() reaches --describe as abi_update, by which
    # the launcher holds a Python actuator owner to 20 ms or slower.
    def test_describe_reports_a_python_update(self):
        probe = textwrap.dedent("""
            import sys, tempfile
            import talos

            class Probe:
                def __init__(self, node):
                    pass

                def update(self):
                    pass

            with tempfile.NamedTemporaryFile("w", suffix=".toml") as config:
                config.write(sys.argv[1])
                config.flush()
                sys.exit(talos.run(Probe, "planner", "//talOS/python:probe",
                                   ["probe", "--describe", "--config",
                                    config.name]))
        """)
        result = subprocess.run([sys.executable, "-c", probe, ROBOT_TOML],
                                capture_output=True, text=True, timeout=30)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        described = json.loads(result.stdout[result.stdout.index("{"):])
        self.assertTrue(described["abi_update"])

    # REQ-SAFE-42: the opt-out reaches --describe through the C ABI, on the
    # hardware request only, which the graph lint and the registry read.
    def test_describe_reports_untargeted_outputs(self):
        probe = textwrap.dedent("""
            import sys, tempfile
            import talos

            class Probe:
                def __init__(self, node):
                    self.lift = talos.Motor(node, "lift")
                    talos.allow_untargeted_outputs(node)

            with tempfile.NamedTemporaryFile("w", suffix=".toml") as config:
                config.write(sys.argv[1])
                config.flush()
                sys.exit(talos.run(Probe, "lift", "//talOS/python:probe",
                                   ["probe", "--describe", "--config",
                                    config.name]))
        """)
        result = subprocess.run([sys.executable, "-c", probe, ROBOT_TOML],
                                capture_output=True, text=True, timeout=30)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        described = json.loads(result.stdout[result.stdout.index("{"):])
        marked = {source["name"] for source in described["sources"]
                  if source.get("untargeted_outputs")}
        self.assertEqual(marked, {"/hw/request/lift"})

    # REQ-SAFE-42: under --targeted-outputs (passed by the launcher when
    # --describe declared a hardware request without untargeted_outputs),
    # talos.allow_untargeted_outputs raises TalosError at construction so the
    # Python node exits non-zero before update() runs; without the flag, the
    # same node constructs and ticks.
    def test_targeted_outputs_refuses_allow_untargeted_outputs_at_construction(
        self,
    ):
        probe = textwrap.dedent("""
            import os, signal, sys, tempfile
            import talos

            mode = sys.argv[1]
            robot_toml = sys.argv[2]
            ticks = []

            class Probe:
                def __init__(self, node):
                    self.lift = talos.Motor(node, "lift")
                    talos.allow_untargeted_outputs(node)

                def update(self):
                    ticks.append(1)
                    os.kill(os.getpid(), signal.SIGTERM)

            with tempfile.TemporaryDirectory() as tmp:
                config = os.path.join(tmp, "robot.toml")
                log = os.path.join(tmp, "lift.tlog")
                with open(config, "w") as f:
                    f.write(robot_toml)
                argv = ["probe", "--sim", "--duration-s", "5",
                        "--log", log, "--config", config]
                if mode == "targeted":
                    argv.insert(2, "--targeted-outputs")
                    try:
                        code = talos.run(Probe, "lift", "//talOS/python:probe",
                                         argv)
                    except talos.TalosError as err:
                        assert not ticks, f"refused node ticked: {len(ticks)}"
                        print(f"TALOS_ERROR:{err}", flush=True)
                        raise
                    raise AssertionError(
                        f"expected TalosError, got exit code {code} "
                        f"(ticks={len(ticks)})"
                    )
                code = talos.run(Probe, "lift", "//talOS/python:probe", argv)
                assert code == 0, f"expected exit 0, got {code}"
                assert ticks, "expected update() to run"
        """)

        refused = subprocess.run(
            [sys.executable, "-c", probe, "targeted", ROBOT_TOML],
            capture_output=True, text=True, timeout=30,
        )
        self.assertNotEqual(refused.returncode, 0,
                            refused.stdout + refused.stderr)
        self.assertIn("TALOS_ERROR:", refused.stdout,
                      refused.stdout + refused.stderr)
        self.assertIn("lift", refused.stdout)
        self.assertIn("AllowUntargetedOutputs", refused.stdout)
        self.assertIn("--targeted-outputs", refused.stdout)
        self.assertIn("TalosError", refused.stderr)

        allowed = subprocess.run(
            [sys.executable, "-c", probe, "standalone", ROBOT_TOML],
            capture_output=True, text=True, timeout=30,
        )
        self.assertEqual(allowed.returncode, 0,
                         allowed.stdout + allowed.stderr)


class BorrowedLifetimeTest(unittest.TestCase):
    def test_wrappers_keep_sim_alive_until_native_teardown(self):
        # A bad lifetime implementation may segfault: isolate the probe and
        # check collection tears down the Sim after the last wrapper goes.
        probe = textwrap.dedent("""
            import gc
            import weakref
            import talos
            from talos.testing import Sim
            from demo.Goal import Goal

            class Endpoints:
                def __init__(self, node):
                    self.node = node
                    self.sub = node.subscribe(Goal, "/probe/input")
                    self.pub = node.publish(Goal, "/probe/output")
                    self.bytes = node.publish_bytes("/probe/bytes", 64)
                    self.motor = talos.Motor(node, "m")
                    self.hardware = talos.HardwareLink(node)
                    self.ds = talos.DriverStation(node)
                    self.target = talos.Target(node, Goal)
                    self.arming = talos.OperatorArming(node)
                    self.lane = talos.TargetLane(
                        node, Goal, "probe", "teleop", arming=self.arming)
                    self.sm = talos.StateMachine(node, 0)

            config = '''
            [robot]
            period_us = 1000
            [subsystems.probe.motors.m]
            can_id = 1
            [subsystems.probe.targets]
            teleop = ["teleop"]
            '''
            for kind in ("node", "lookup", "sub", "pub", "bytes", "motor",
                         "hardware", "ds", "target", "arming", "lane", "sm"):
                sim = Sim.from_toml(config)
                obj = sim.add(Endpoints, "probe")
                wrapper = sim.node("probe") if kind == "lookup" else getattr(obj, kind)
                sim.step(0.002)
                owner = weakref.ref(sim)
                del obj, sim
                gc.collect()
                assert owner() is not None, kind
                if kind in ("node", "lookup"):
                    assert wrapper.name == "probe"
                elif kind == "sub":
                    assert not wrapper.has_value
                elif kind == "pub":
                    wrapper.send(height_rot=0.0, enabled=False, tick_count=1)
                elif kind == "bytes":
                    assert wrapper.send(b"offline")
                elif kind == "motor":
                    assert not wrapper.connected
                elif kind == "hardware":
                    assert not wrapper.fresh()
                elif kind == "ds":
                    assert not wrapper.enabled
                elif kind == "target":
                    assert wrapper.get() is None
                elif kind == "arming":
                    assert not wrapper.armed
                elif kind == "lane":
                    wrapper.release()
                elif kind == "sm":
                    assert wrapper.state == 0
                del wrapper
                gc.collect()
                assert owner() is None, kind
        """)
        result = subprocess.run([sys.executable, "-c", probe],
                                capture_output=True, text=True, timeout=30)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)


class AbiErrorsTest(unittest.TestCase):
    def test_abi_errors_are_not_values_states_or_true_flags(self):
        sim = Sim.from_toml(ROBOT_TOML)
        follower = sim.add(Follower, "follower")
        class LinkedStepper(Stepper):
            def __init__(self, node):
                super().__init__(node)
                self.link = talos.HardwareLink(node)

        stepper = sim.add(LinkedStepper, "planner")
        # A failed state read returns 0, a valid state: only the error
        # string set by the failed call tells them apart.
        stepper.sm._index = 99  # no such state machine: every C call fails
        for name in ("state", "previous", "time_in_state", "just_entered"):
            with self.subTest(state_machine=name):
                with self.assertRaises(talos.TalosError):
                    getattr(stepper.sm, name)
        subscription = follower.goal
        node = sim.node("follower")
        self.assertIsNone(subscription.value)
        with mock.patch.object(talos.lib, "talos_last_error",
                               return_value=b"abi call failed"):
            for symbol, read in (
                ("talos_node_simulation", lambda: node.simulation),
                ("talos_node_describing", lambda: node.describing),
                ("talos_subscription_has_value",
                 lambda: subscription.has_value),
                ("talos_subscription_fresh", lambda: subscription.fresh()),
                ("talos_subscription_updated", lambda: subscription.updated),
            ):
                with self.subTest(symbol=symbol):
                    with mock.patch.object(talos.lib, symbol, return_value=-1):
                        with self.assertRaises(talos.TalosError):
                            read()
            with mock.patch.object(talos.lib, "talos_subscription_has_value",
                                   return_value=1):
                with mock.patch.object(talos.lib, "talos_subscription_value",
                                       return_value=None):
                    with self.assertRaises(talos.TalosError):
                        _ = subscription.value
        # Negative max_age still validates handle/index before returning False.
        subscription._index = 99
        with self.assertRaises(talos.TalosError):
            subscription.fresh(-0.01)
        node._native = None
        with self.assertRaises(talos.TalosError):
            subscription.fresh(-0.01)
        link = stepper.link
        sim.node("planner")._native = None
        with self.assertRaises(talos.TalosError):
            link.fresh(-0.01)


class CallbackErrorTest(unittest.TestCase):
    def test_a_callback_exception_is_raised_only_on_its_thread(self):
        # Like the C error string, a callback's exception belongs to the
        # thread whose C call ran it: another thread's failed call must not
        # raise it, nor take it from the call it failed.
        def boom(_):
            raise ValueError("boom")

        self.assertEqual(_abi.callback(boom)(None), 1)
        raised = []

        def other_thread():
            try:
                _abi.fail()
            except BaseException as error:  # noqa: B902 - inspected below
                raised.append(error)

        thread = threading.Thread(target=other_thread)
        thread.start()
        thread.join()
        with self.assertRaises(ValueError):
            _abi.fail()
        self.assertEqual([type(error) for error in raised], [talos.TalosError])


class AbiLayoutTest(unittest.TestCase):
    def test_ctypes_mirrors_match_the_layouts_node_api_pins(self):
        # node_api.cc pins each ABI struct's size and field offsets with
        # static_asserts; the ctypes mirror must read the same bytes.
        source = Path(runfiles.Create().Rlocation(
            os.environ["TALOS_ABI_SOURCE"])).read_text()
        sizes = {name: int(size) for name, size in re.findall(
            r"static_assert\(\s*sizeof\((Talos\w+)\)\s*==\s*(\d+)\s*\);",
            source)}
        offsets = {}
        for name, field, offset in re.findall(
                r"static_assert\(\s*offsetof\((Talos\w+),\s*(\w+)\)\s*==\s*"
                r"(\d+)\s*\);", source):
            offsets.setdefault(name, {})[field] = int(offset)
        mirrors = {"Talos" + cls.__name__: cls for cls in vars(_abi).values()
                   if isinstance(cls, type)
                   and issubclass(cls, ctypes.Structure)}
        self.assertEqual(sorted(mirrors), sorted(sizes))
        self.assertEqual(sorted(mirrors), sorted(offsets))
        for name, cls in mirrors.items():
            with self.subTest(struct=name):
                self.assertEqual(ctypes.sizeof(cls), sizes[name])
                self.assertEqual({field: getattr(cls, field).offset
                                  for field, _ in cls._fields_},
                                 offsets[name])


class StateMachineTest(unittest.TestCase):
    """Transitions are StateMachine's (node_test.cc); these prove each
    accessor crosses the ABI as the state's Python type."""

    def test_enum_states_cross_the_abi(self):
        sim = Sim.from_toml(ROBOT_TOML)
        stepper = sim.add(Stepper, "planner")
        sim.step(0.045)
        idle, moving = Stepper.State.IDLE, Stepper.State.MOVING
        # go(MOVING) in tick 2's update(); tick 3 is the first in MOVING.
        self.assertEqual(stepper.seen[-2:],
                         [(2, idle, False), (3, moving, True)])
        self.assertIs(stepper.sm.previous, idle)
        # Entered at the 30 ms tick; now is 45 ms.
        self.assertAlmostEqual(stepper.sm.time_in_state, 0.015)
        with self.assertRaises(ValueError):
            stepper.sm.go(2)

    def test_flatc_enum_states_are_named(self):
        class Mover:
            def __init__(self, node):
                self.sm = talos.StateMachine(node, Phase.IDLE, states=Phase)

            def update(self):
                self.sm.go(Phase.HOLDING)

        sim = Sim.from_toml(ROBOT_TOML)
        mover = sim.add(Mover, "planner")
        sim.step(0.015)
        self.assertEqual(mover.sm.state, Phase.HOLDING)
        self.assertIs(type(mover.sm.state), int)  # flatc values stay ints
        with self.assertRaises(ValueError):
            mover.sm.go(3)
        with self.assertRaises(ValueError):
            talos.StateMachine(sim.node("planner"), 7, states=Phase)


class ParamTest(unittest.TestCase):
    """Lookup, fallbacks and type checks are the C++ Node's (node_test.cc);
    these prove the kind each default asks for, and each kind's value, cross
    talos_node_param and talos_node_param_of as their Python types."""

    def test_each_kind_reads_as_its_python_type(self):
        seen = {}

        class Scalars:
            def __init__(self, node):
                seen["gain"] = node.param("gain", 1.0)
                seen["mode"] = node.param("mode")
                seen["retries"] = node.param("retries", 0)
                seen["verbose"] = node.param("verbose")
                seen["absent"] = node.param("absent", 7.5)

        class Lists:
            def __init__(self, node):
                seen["cameras"] = node.param("cameras")
                seen["offsets_m"] = node.param("offsets_m", [0.0])
                seen["no_cameras"] = node.param("no_cameras", ["x"])
                seen["absent_list"] = node.param("absent", ["left"])

        sim = Sim.from_toml(ROBOT_TOML)
        sim.add(Scalars, "follower")
        sim.add(Lists, "vision")
        self.assertEqual(seen, {
            "gain": 2.0, "mode": "fast", "retries": 3, "verbose": True,
            "absent": 7.5, "cameras": ["front", "back"],
            "offsets_m": [0.5, 1.0, -2.25], "no_cameras": [],
            "absent_list": ["left"]})
        self.assertEqual(
            [type(seen[key]) for key in ("retries", "verbose")], [int, bool])
        self.assertEqual([type(v) for v in seen["offsets_m"]], [float] * 3)

        def reading(key, *default):
            class Reader:
                def __init__(self, node):
                    node.param(key, *default)
            return Reader

        # Each refusal is C++'s, reached through the kind the default asked
        # for; a list default of mixed types never leaves Python.
        for key, default, error in (
                ("absent", (), talos.TalosError),
                ("offsets_m", (0,), talos.TalosError),
                ("cameras", ([0.0],), talos.TalosError),
                ("cameras", (["a", 1.0],), TypeError)):
            with self.subTest(key=key, default=default):
                with self.assertRaises(error):
                    Sim.from_toml(ROBOT_TOML).add(reading(key, *default),
                                                  "vision")

    def test_param_of_reads_another_subsystem(self):
        seen = {}

        class Reader:
            def __init__(self, node):
                seen["offsets_m"] = node.param_of("vision", "offsets_m")
                seen["absent"] = node.param_of("follower", "absent", 7.5)

        sim = Sim.from_toml(ROBOT_TOML)
        sim.add(Reader, "planner")
        self.assertEqual(seen, {"offsets_m": [0.5, 1.0, -2.25],
                                "absent": 7.5})

        class Missing:
            def __init__(self, node):
                node.param_of("absent", "gain", 1.0)

        with self.assertRaises(talos.TalosError):
            Sim.from_toml(ROBOT_TOML).add(Missing, "planner")


class TrajectoryPathTest(unittest.TestCase):
    """Resolution is the C++ config's (config_test.cc); this proves a Python
    node gets the path and the refusal through the C ABI.
    REQ-CONTRACT-14 REQ-CONTRACT-31"""

    def test_a_node_opens_its_configured_trajectory(self):
        traj = Path(os.environ["TEST_TMPDIR"]) / "two_piece.traj"
        traj.write_text('{"version": 3}\n')
        toml = (ROBOT_TOML + "[subsystems.planner.trajectories]\n"
                f'two_piece = "{traj}"\n')
        opened = {}

        class Auto:
            def __init__(self, node):
                with open(node.trajectory_path("two_piece")) as f:
                    opened["two_piece"] = json.load(f)

        Sim.from_toml(toml).add(Auto, "planner")
        self.assertEqual(opened, {"two_piece": {"version": 3}})

        class Undeclared:
            def __init__(self, node):
                node.trajectory_path("three_piece")

        with self.assertRaisesRegex(talos.TalosError,
                                    r"planner.*trajectories\.three_piece"):
            Sim.from_toml(toml).add(Undeclared, "planner")


class MessageTest(unittest.TestCase):
    def test_forwarding_checks_schema_and_payload_in_every_send_path(self):
        from talos._messages import message_type

        class Outputs:
            def __init__(self, node):
                self.publisher = node.publish(Goal, "/forward/goal")
                self.lane = talos.TargetLane(node, Goal, "lift", "teleop")

        sim = Sim.from_toml(ROBOT_TOML)
        outputs = sim.add(Outputs, "planner")
        goal_type = message_type(Goal)
        report_type = message_type(Report)
        self.assertEqual(goal_type.size, report_type.size)
        goal = goal_type.decode(goal_type.encode(
            {"height_rot": 2.5, "enabled": True, "tick_count": 0}))
        report = report_type.decode(report_type.encode(
            {"phase": Phase.IDLE, "height_rot": 9.0}))

        paths = (
            ("publisher", outputs.publisher.send, "talos_publisher_send"),
            ("lane", outputs.lane.send, "talos_target_lane_send"),
            ("sim", lambda msg: sim.publish(
                Goal, "/forward/injected", msg), "talos_sim_publish_raw"),
            ("sim_target", lambda msg: sim.publish_target(
                Goal, "lift", "align", msg), "talos_sim_publish_target"),
        )
        for name, send, symbol in paths:
            with self.subTest(path=name):
                send(goal)
                with mock.patch.object(talos.lib, symbol) as forward:
                    with self.assertRaises(TypeError):
                        send(report)
                    forward.assert_not_called()

        self.assertEqual(sim.latest(Goal, "/forward/goal"), goal)
        self.assertEqual(sim.latest(Goal, "/forward/injected"), goal)
        self.assertEqual(sim.latest_target(Goal, "lift", "teleop"), goal)
        self.assertEqual(sim.latest_target(Goal, "lift", "align"), goal)

        changed_hash = type("ChangedGoal", (Goal,), {
            "TALOS_SCHEMA_HASH": Goal.TALOS_SCHEMA_HASH ^ 1,
        })
        alternate_class = type("EquivalentGoal", (Goal,), {})
        alternate_type = message_type(alternate_class)
        equivalent = alternate_type.decode(goal._bytes)
        def tampered(raw):
            msg = goal_type.decode(goal._bytes)
            msg._bytes = raw
            return msg

        mismatches = (
            message_type(changed_hash).decode(goal._bytes),
            tampered(goal._bytes[:-1]),
            tampered(goal._bytes + b"\0"),
        )
        for name, send, symbol in paths:
            with self.subTest(path=name, identity="equivalent"):
                # Schema identity, not Python class identity, is the contract.
                send(equivalent)
            for bad in mismatches:
                with self.subTest(path=name, payload=bad._bytes,
                                  schema_hash=bad._type.schema_hash):
                    with mock.patch.object(talos.lib, symbol) as forward:
                        with self.assertRaises(TypeError):
                            send(bad)
                        forward.assert_not_called()
            with self.subTest(path=name, identity="not_a_message"):
                with mock.patch.object(talos.lib, symbol) as forward:
                    with self.assertRaises(TypeError):
                        send(object())
                    forward.assert_not_called()

    # REQ-CONTRACT-14: passing both a received message and **fields raises
    # TypeError in every send/publish path instead of silently dropping fields;
    # publish_target still accepts mode_since_us alongside a message.
    def test_send_and_publish_reject_message_together_with_fields(self):
        from talos._messages import message_type

        class Outputs:
            def __init__(self, node):
                self.publisher = node.publish(Goal, "/combo/goal")
                self.lane = talos.TargetLane(node, Goal, "lift", "teleop")

        sim = Sim.from_toml(ROBOT_TOML)
        outputs = sim.add(Outputs, "planner")
        goal_type = message_type(Goal)
        goal = goal_type.decode(goal_type.encode(
            {"height_rot": 2.5, "enabled": True, "tick_count": 0}))

        paths = (
            ("publisher",
             lambda **kw: outputs.publisher.send(goal, **kw),
             "talos_publisher_send"),
            ("lane",
             lambda **kw: outputs.lane.send(goal, **kw),
             "talos_target_lane_send"),
            ("sim",
             lambda **kw: sim.publish(Goal, "/combo/injected", goal, **kw),
             "talos_sim_publish_raw"),
            ("sim_target",
             lambda **kw: sim.publish_target(Goal, "lift", "align", goal, **kw),
             "talos_sim_publish_target"),
        )
        for name, call, symbol in paths:
            with self.subTest(path=name):
                with mock.patch.object(talos.lib, symbol) as native:
                    with self.assertRaises(TypeError):
                        call(height_rot=9.0)
                    native.assert_not_called()

        # publish_target accepts mode_since_us with a forwarded message, and
        # still rejects extra message fields alongside both.
        sim.publish_target(Goal, "lift", "align", goal, mode_since_us=42)
        self.assertEqual(sim.latest_target(Goal, "lift", "align"), goal)
        with mock.patch.object(talos.lib, "talos_sim_publish_target") as native:
            with self.assertRaises(TypeError):
                sim.publish_target(Goal, "lift", "align", goal,
                                   mode_since_us=42, height_rot=9.0)
            native.assert_not_called()

    def test_byte_publisher_takes_buffers_and_reports_oversize(self):
        class Telemeter:
            def __init__(self, node):
                self.frames = node.publish_bytes("frames", 6)

        sim = Sim.from_toml(ROBOT_TOML)
        telemeter = sim.add(Telemeter, "planner")
        self.assertIsNone(sim.latest_bytes("/planner/frames"))
        self.assertTrue(telemeter.frames.send(memoryview(bytearray(b"\0\1\2"))))
        self.assertEqual(sim.latest_bytes("/planner/frames"), b"\0\1\2")

        # Oversize returns False and preserves the last valid frame; empty works.
        self.assertFalse(telemeter.frames.send(b"1234567"))
        self.assertEqual(sim.latest_bytes("/planner/frames"), b"\0\1\2")
        self.assertTrue(telemeter.frames.send(b""))
        self.assertEqual(sim.latest_bytes("/planner/frames"), b"")
        with self.assertRaises(TypeError):
            telemeter.frames.send("not bytes")

    # REQ-SAFE-27: publish and publish_bytes refuse any /hw/request topic at
    # construction, direct or remapped.
    def test_publish_and_publish_bytes_refuse_hardware_request_topics(self):
        toml = ROBOT_TOML + """
[subsystems.remapped.remap]
state = "/hw/request/remapped"
[subsystems.remapped_bytes.remap]
frames = "/hw/request/remapped_bytes"
"""
        cases = (
            ("planner", lambda n: n.publish(Goal, "/hw/request/planner")),
            ("planner", lambda n: n.publish_bytes("/hw/request/planner", 64)),
            ("remapped", lambda n: n.publish(Goal, "state")),
            ("remapped_bytes", lambda n: n.publish_bytes("frames", 64)),
        )
        for subsystem, register in cases:
            with self.subTest(subsystem=subsystem):
                class BadWriter:
                    def __init__(self, node):
                        register(node)

                sim = Sim.from_toml(toml)
                with self.assertRaisesRegex(talos.TalosError, r"/hw/request"):
                    sim.add(BadWriter, subsystem)


class LoadTest(unittest.TestCase):
    # REQ-CONTRACT-14: talos.load() disambiguates same-basename files by path
    # hash, raises FileNotFoundError/ValueError on invalid paths instead of
    # AttributeError, and cleans sys.modules when exec_module fails.
    def test_load_disambiguates_same_basename_files(self):
        root = Path(os.environ["TEST_TMPDIR"]) / "load_same_basename"
        dir_a = root / "a"
        dir_b = root / "b"
        dir_a.mkdir(parents=True, exist_ok=True)
        dir_b.mkdir(parents=True, exist_ok=True)
        file_a = dir_a / "node.py"
        file_b = dir_b / "node.py"
        file_a.write_text('VALUE = "from_a"\n', encoding="utf-8")
        file_b.write_text('VALUE = "from_b"\n', encoding="utf-8")

        mod_a = talos.load(str(file_a))
        mod_b = talos.load(str(file_b))
        self.addCleanup(sys.modules.pop, mod_a.__name__, None)
        self.addCleanup(sys.modules.pop, mod_b.__name__, None)

        self.assertNotEqual(mod_a.__name__, mod_b.__name__)
        self.assertIs(sys.modules[mod_a.__name__], mod_a)
        self.assertIs(sys.modules[mod_b.__name__], mod_b)
        self.assertEqual(mod_a.VALUE, "from_a")
        self.assertEqual(mod_b.VALUE, "from_b")

    def test_load_rejects_missing_and_non_python_paths(self):
        root = Path(os.environ["TEST_TMPDIR"]) / "load_invalid"
        root.mkdir(parents=True, exist_ok=True)
        missing = root / "does_not_exist.py"
        txt = root / "notes.txt"
        txt.write_text("VALUE = 1\n", encoding="utf-8")

        with self.assertRaises(FileNotFoundError):
            talos.load(str(missing))
        with self.assertRaises(ValueError):
            talos.load(str(txt))
        with self.assertRaises(ValueError):
            talos.load(str(root))

    def test_load_removes_module_from_sys_modules_on_exec_failure(self):
        root = Path(os.environ["TEST_TMPDIR"]) / "load_fail"
        root.mkdir(parents=True, exist_ok=True)
        broken = root / "broken.py"
        broken.write_text(
            'PARTIAL = 1\nraise RuntimeError("broken module")\n',
            encoding="utf-8",
        )
        before = set(sys.modules)
        with self.assertRaisesRegex(RuntimeError, "broken module"):
            talos.load(str(broken))
        self.assertEqual(set(sys.modules), before)


if __name__ == "__main__":
    unittest.main()
