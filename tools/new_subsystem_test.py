"""Unit tests for //tools:new_subsystem."""

import ast
import collections
import contextlib
import io
import os
import posixpath
import re
import subprocess
import tempfile
import textwrap
import tomllib
import unittest
from unittest import mock

from python.runfiles import runfiles

from tools import new_subsystem
from tools.scaffold.roller_wire_sim_test import RollerAndWireSimTest  # noqa: F401

GOLDEN_FILEGROUP = """
# Golden copy of //tools:new_subsystem output; only this target is not generated.
filegroup(
    name = "golden",
    srcs = glob(["**"]),
    visibility = ["//tools:__pkg__"],
)
"""

# examples/wrist_repo/BUILD's last target, which hands its files to
# test_standalone_matches_wrist_repo_and_exports_module_and_defaults.
WRIST_FILEGROUP = """
# The files //tools:new_subsystem_test compares with plan_standalone's
# output; only this target is not generated.
filegroup(
    name = "scaffold_files",
    srcs = [
        ".bazelrc",
        ".bazelversion",
        "BUILD",
        "MODULE.bazel",
        "defaults.toml",
        "node_test.cc",
        "testdata/neighbor.toml",
        "testdata/robot.toml",
        "testdata/wrist.toml",
        "wrist.cc",
        "wrist.h",
        "wrist_main.cc",
        "wrist_message.fbs",
    ],
    visibility = ["@talos//tools:__pkg__"],
)
"""


def manifest_text(root, config):
    """The text of `config`'s manifest under `root`."""
    path = new_subsystem.sync_manifest.manifest_path(config)
    with open(os.path.join(root, path), encoding="utf-8") as f:
        return f.read()


# A robot config with one subsystem of its own, and that subsystem's file.
ROBOT_WITH_ROLLER = ('[robot]\nname = "robot_repo"\n\n[[subsystems]]\n'
                     'name = "roller"\npath = "subsystems/roller.toml"\n')
ROLLER = '[subsystem]\nname = "roller"\nnode = "//roller:node"\n'


class NewSubsystemTest(unittest.TestCase):
    def test_check_name_accepts_valid_names_and_rejects_invalid_ones(self):
        self.assertIsNone(new_subsystem.check_name("wrist"))
        self.assertIsNone(new_subsystem.check_name("climber_arm_2"))

        # Empty, uppercase, bad characters, underscores
        self.assertIsNotNone(new_subsystem.check_name(""))
        self.assertIsNotNone(new_subsystem.check_name("Wrist"))
        self.assertIsNotNone(new_subsystem.check_name("1wrist"))
        self.assertIsNotNone(new_subsystem.check_name("wrist-arm"))
        self.assertIsNotNone(new_subsystem.check_name("wrist__arm"))
        self.assertIsNotNone(new_subsystem.check_name("wrist_"))

        # Abbreviations, reserved owners and language/module collisions.
        for name in ("tgt", "drive", "wrist_out", "hw", "class", "sys",
                     "python", "node"):
            with self.subTest(name=name):
                self.assertIsNotNone(new_subsystem.check_name(name))

        # Too long to leave room for /<name>/target/teleop (31 bytes max)
        self.assertIsNotNone(new_subsystem.check_name("a" * 17))
        self.assertIsNone(new_subsystem.check_name("a" * 16))

    # REQ-DEV-01: a member the launcher adds itself cannot name a subsystem
    # (talOS/introspection/names.h): hardware_node always, sim_gateway and
    # studio_bridge under the flags ./sim.sh and talos_sim pass, so a
    # scaffold of that name would write a graph its own sim run refuses.
    def test_check_name_refuses_members_the_launcher_adds(self):
        for name in ("hardware_node", "sim_gateway", "studio_bridge"):
            with self.subTest(name=name):
                problem = new_subsystem.check_name(name)
                self.assertIsNotNone(problem)
                self.assertIn("the launcher adds", problem)

    def test_check_name_uses_the_rules_of_names_h(self):
        # check_name copies talOS/introspection/names.h's limits and lists;
        # a rule changed on one side only fails here.
        with open(os.path.join("talOS", "introspection", "names.h"),
                  encoding="utf-8") as f:
            header = f.read()

        def number(constant):
            return int(re.search(rf"\b{constant} = (\d+);", header).group(1))

        def strings(array):
            body = re.search(rf"\b{array}\[\] = \{{(.*?)\}};", header,
                             re.DOTALL).group(1)
            return re.findall(r'"([^"]*)"', body)

        self.assertEqual(number("kMaxSegmentBytes"),
                         new_subsystem.MAX_SEGMENT_BYTES)
        self.assertEqual(number("kMaxTopicBytes"),
                         new_subsystem.MAX_TOPIC_BYTES)
        self.assertEqual(set(strings("kReservedOwners")),
                         new_subsystem.RESERVED_OWNERS)
        pairs = strings("kAbbreviations")
        self.assertEqual(dict(zip(pairs[::2], pairs[1::2])),
                         new_subsystem.ABBREVIATIONS)
        self.assertEqual(set(strings("kDirectionSuffixes")),
                         set(new_subsystem.DIRECTION_SUFFIXES))

    # REQ-DEV-01: check_node_name is names.h's CheckNodeName, verdict and
    # message, on names at and across each of its rules' boundaries.
    def test_check_node_name_agrees_with_names_h(self):
        n = new_subsystem
        probes = ["wrist", "climber_arm_2", "", "Wrist", "wRist", "1wrist",
                  "_wrist", "wrist-arm", "wrist arm", "wrist__arm", "wrist_",
                  "a" * n.MAX_SEGMENT_BYTES, "a" * (n.MAX_SEGMENT_BYTES + 1),
                  "a" * 17, "wrist_inner", "z9", "a_b_c"]
        probes += list(n.ABBREVIATIONS) + [a + "s" for a in n.ABBREVIATIONS]
        probes += list(n.RESERVED_OWNERS) + [o + "_x" for o in
                                             n.RESERVED_OWNERS]
        for suffix in n.DIRECTION_SUFFIXES:
            probes += [suffix, suffix[1:], "wrist" + suffix,
                       "wrist" + suffix + "x"]
        probes += list(n.LAUNCHER_MEMBERS) + list(n.PACKAGE_TARGETS)
        verdicts = subprocess.run(
            [os.environ["NODE_NAME_VERDICTS"]], input="\n".join(probes) + "\n",
            capture_output=True, text=True, check=True).stdout.splitlines()
        self.assertEqual(len(verdicts), len(probes))
        for name, verdict in zip(probes, verdicts):
            with self.subTest(name=name):
                self.assertEqual(n.check_node_name(name) or "ok", verdict)

    # REQ-DEV-01: the names check_name refuses as launcher members are the
    # ones the launcher adds.
    def test_launcher_members_are_the_roster_names(self):
        with open(os.path.join("talOS", "introspection", "names.h"),
                  encoding="utf-8") as f:
            names = f.read()
        with open(os.path.join("talOS", "launcher", "roster.h"),
                  encoding="utf-8") as f:
            roster = f.read()

        def value(text, constant):
            return re.search(rf'\b{constant} =\s*"([^"]*)";', text).group(1)

        self.assertEqual(set(new_subsystem.LAUNCHER_MEMBERS), {
            value(names, "kHardwareBridgeNode"),
            value(roster, "kSimGatewayName"),
            value(roster, "kStudioBridgeName")})

    # REQ-DEV-01
    def test_subsystem_file_keys_are_the_keys_of_config_parser_h(self):
        # A position node's parameter table is [<name>], so check_kind
        # refuses a name the config parser reads or refuses in a subsystem
        # file. SUBSYSTEM_FILE_KEYS copies those lists; a key added on one
        # side only fails here, before a scaffold's table collides with it.
        with open(os.path.join("talOS", "configuration", "config_parser.h"),
                  encoding="utf-8") as f:
            header = f.read()

        def strings(pattern):
            body = re.search(pattern, header, re.DOTALL).group(1)
            return re.findall(r'"([^"]*)"', body)

        framework = strings(
            r"\bkFrameworkSubsystemKeys\[\] = \{(.*?)\};")
        pairs = strings(r"\bkSections\[\] = \{(.*?)\};")
        robot = strings(r"\bkRobotConfigSections\[\] = \{(.*?)\};")
        self.assertTrue(framework and pairs and robot)
        self.assertEqual(new_subsystem.SUBSYSTEM_FILE_KEYS,
                         {"subsystem", *framework, *pairs[::2], *robot})

    # REQ-DEV-01
    def test_motor_limit_ceilings_comment_states_the_gateways_ceilings(self):
        # The generated subsystem file tells a student where config load
        # refuses a raised limit; the numbers are config.h's kCeiling*, so a
        # ceiling changed there fails here instead of leaving the comment
        # wrong.
        with open(os.path.join("talOS", "hardware", "config.h"),
                  encoding="utf-8") as f:
            header = f.read()

        def ceiling(name):
            return float(re.search(
                rf"\b{name} = ([0-9.]+);", header).group(1))

        stated = {key: float(value) for key, value in re.findall(
            r"(\w+) = ([0-9.]+)", new_subsystem.MOTOR_LIMIT_CEILINGS)}
        self.assertEqual(stated, {
            "supply_limit_a": ceiling("kCeilingMaxSupplyCurrentA"),
            "stator_limit_a": ceiling("kCeilingMaxStatorCurrentA"),
            "max_voltage": ceiling("kCeilingMaxVoltageV"),
            "max_velocity_rps": ceiling("kCeilingMaxVelocityRps"),
        })
        for template in (new_subsystem.SUBSYSTEM_TOML,
                         new_subsystem.POSITION_SUBSYSTEM_TOML,
                         new_subsystem.POSITION_RAW_SUBSYSTEM_TOML,
                         new_subsystem.ROLLER_SUBSYSTEM_TOML):
            self.assertIn(new_subsystem.MOTOR_LIMIT_CEILINGS, template)

    def test_plan_scaffolds_into_custom_robot_and_assigns_lowest_free_can_id(self):
        with tempfile.TemporaryDirectory() as root:
            proc = os.path.join(root, "custom-bot", "main_processor")
            cfg = os.path.join(proc, "configuration")
            subs = os.path.join(cfg, "subsystems")
            os.makedirs(subs)
            with open(os.path.join(cfg, "robot.toml"), "w", encoding="utf-8") as f:
                f.write(
                    '[robot]\nname = "custom"\n\n'
                    '[[subsystems]]\nname = "shooter"\npath = "subsystems/shooter.toml"\n'
                )
            with open(os.path.join(subs, "shooter.toml"), "w", encoding="utf-8") as f:
                f.write('[subsystem]\nname = "shooter"\n'
                        'node = "//custom-bot/main_processor/shooter:node"\n'
                        '[motors.flywheel]\ncan_id = 1\n')
            with open(os.path.join(cfg, "BUILD"), "w", encoding="utf-8") as f:
                f.write('exports_files(glob(["subsystems/*.toml"]))\n')
            # A config including robot.toml goes stale with it; one that does
            # not must be left alone.
            for path, text in (
                    ("practice/BUILD", ""),
                    # It requires target coverage, so the new subsystem's
                    # file lists no lane until its producer is added.
                    ("practice/robot.toml",
                     'include = "../configuration/robot.toml"\n'
                     '[robot]\nrequire_target_coverage = true\n'),
                    ("practice/robot_manifest.bzl", ""),
                    ("other/BUILD", ""),
                    ("other/robot.toml", '[subsystems.x]\nnode = "//x:node"\n'),
                    ("other/robot_manifest.bzl", "")):
                os.makedirs(os.path.dirname(os.path.join(proc, path)), exist_ok=True)
                with open(os.path.join(proc, path), "w", encoding="utf-8") as f:
                    f.write(text)

            writes, can_id = new_subsystem.plan(root, "custom-bot", "wrist", "cpp")
            self.assertEqual(can_id, 2)
            by_rel = {
                os.path.relpath(path, root).replace(os.sep, "/"): content
                for path, _, content in writes
            }
            self.assertIn("custom-bot/main_processor/wrist/BUILD", by_rel)
            build = by_rel["custom-bot/main_processor/wrist/BUILD"]
            # Only the state topic: producers own their target lanes.
            self.assertIn('"state": "/wrist/state"', build)
            self.assertNotIn("target", build.split("topics = {")[1].split("}")[0])
            subsystem = by_rel[
                "custom-bot/main_processor/configuration/subsystems/wrist.toml"]
            self.assertEqual(tomllib.loads(subsystem)["targets"],
                             {"teleop": [], "autonomous": [], "test": []})
            self.assertNotIn("arbitrat", subsystem)
            self.assertIn(
                "can_id = 2",
                by_rel["custom-bot/main_processor/configuration/subsystems/wrist.toml"],
            )
            self.assertIn(
                '[[subsystems]]\nname = "wrist"\npath = "subsystems/wrist.toml"\n',
                by_rel["custom-bot/main_processor/configuration/robot.toml"],
            )
            # No BUILD file is edited: the manifest carries the node and file.
            self.assertNotIn("custom-bot/main_processor/BUILD", by_rel)
            self.assertNotIn("custom-bot/main_processor/configuration/BUILD", by_rel)
            manifest = by_rel["custom-bot/main_processor/configuration/robot_manifest.bzl"]
            self.assertIn('    "//custom-bot/main_processor/wrist:node",\n', manifest)
            self.assertIn('    "//custom-bot/main_processor/shooter:node",\n', manifest)
            self.assertIn(
                '    "//custom-bot/main_processor/configuration:subsystems/wrist.toml",\n',
                manifest,
            )
            # The robot had no manifest yet, so it is written as a new file.
            self.assertIn((os.path.join(cfg, "robot_manifest.bzl"), None, manifest),
                          writes)
            practice = "custom-bot/main_processor/practice/robot_manifest.bzl"
            self.assertEqual(
                sorted(p for p in by_rel if p.endswith(".bzl")),
                ["custom-bot/main_processor/configuration/robot_manifest.bzl",
                 practice])
            self.assertIn('    "//custom-bot/main_processor/wrist:node",\n',
                          by_rel[practice])

    # REQ-DEV-01
    def test_each_mechanism_gets_its_own_teleop_button(self):
        # Two mechanisms on one button both move on one press. Each scaffold
        # binds a button no other binding of the robot uses: neither one
        # live in the simulation config (the first mechanism's, appended as
        # its `Next:` says) nor one still commented in a subsystem file (the
        # second's, not appended yet). Its `Next:` runs the simulation with
        # that button held.
        with tempfile.TemporaryDirectory() as root:
            configuration = os.path.join(root, "bot", "main_processor",
                                         "configuration")
            os.makedirs(os.path.join(configuration, "subsystems"))
            sim = os.path.join(configuration, "robot_sim.toml")
            for path, text in (
                    ("BUILD", ""),
                    ("robot.toml",
                     '[robot]\nname = "bot"\n\n[[subsystems]]\n'
                     'name = "teleop"\npath = "subsystems/teleop.toml"\n'),
                    ("subsystems/teleop.toml",
                     '[subsystem]\nname = "teleop"\n'
                     'node = "//talOS/teleop:node"\n'),
                    ("robot_sim.toml", new_subsystem.fill(
                        new_subsystem.SIM_CONFIG_HEADER,
                        CONFIG="bot/main_processor/configuration/"
                        "robot_sim.toml")),
                    ("robot_sim_manifest.bzl", "")):
                with open(os.path.join(configuration, path), "w",
                          encoding="utf-8") as f:
                    f.write(text)

            def scaffold(name, *args):
                out = io.StringIO()
                with mock.patch.dict(os.environ,
                                     BUILD_WORKSPACE_DIRECTORY=root), \
                        contextlib.redirect_stdout(out):
                    status = new_subsystem.main(
                        [name, "--robot", "bot", *args])
                self.assertEqual(status, 0, out.getvalue())
                return out.getvalue()

            def button(steps):
                (bound,) = re.findall(r"^ +button = (\d+)$", steps, re.M)
                (mask,) = re.findall(r"\|3:axes=0;buttons=(\d+);", steps)
                self.assertEqual(int(mask), 1 << (int(bound) - 1), steps)
                return int(bound)

            first = scaffold("wrist", "--lang", "py")
            block = first.split("gains zero:\n")[1].split("  Then")[0]
            with open(sim, "a", encoding="utf-8") as f:
                f.write(textwrap.dedent(block))
            second = scaffold("arm", "--lang", "cpp", "--type", "position")
            third = scaffold("roller", "--lang", "py")
            buttons = [button(steps) for steps in (first, second, third)]
            self.assertEqual(len(set(buttons)), 3, buttons)

    # REQ-DEV-01
    def test_next_creates_a_missing_simulation_config_that_resolves(self):
        # A talOS robot with no simulation config: `Next:` says to create
        # one and prints its whole text and the command that generates its
        # manifest. Done as printed, the config includes the robot's, holds
        # the new subsystem beside the robot's own, and is the one the
        # printed graph check names.
        with tempfile.TemporaryDirectory() as root:
            configuration = "bot/main_processor/configuration"
            for path, text in (
                    ("BUILD", ""),
                    ("robot.toml",
                     '[robot]\nname = "bot"\n\n[[subsystems]]\n'
                     'name = "teleop"\npath = "subsystems/teleop.toml"\n'),
                    ("subsystems/teleop.toml",
                     '[subsystem]\nname = "teleop"\n'
                     'node = "//talOS/teleop:node"\n')):
                os.makedirs(os.path.dirname(
                    os.path.join(root, configuration, path)), exist_ok=True)
                with open(os.path.join(root, configuration, path), "w",
                          encoding="utf-8") as f:
                    f.write(text)
            out = io.StringIO()
            with mock.patch.dict(os.environ, BUILD_WORKSPACE_DIRECTORY=root), \
                    contextlib.redirect_stdout(out):
                status = new_subsystem.main(
                    ["wrist", "--robot", "bot", "--lang", "py"])
            steps = out.getvalue()
            self.assertEqual(status, 0, steps)
            (created,) = re.findall(r"To see it move in simulation, create "
                                    r"(\S+),", steps)
            self.assertFalse(os.path.exists(os.path.join(root, created)))
            text = steps.split("gains zero:\n")[1].split(
                "\n  and generate its manifest")[0]
            with open(os.path.join(root, created), "w",
                      encoding="utf-8") as f:
                f.write(textwrap.dedent(text) + "\n")
            (sync,) = re.findall(r"bazel run //tools:sync_manifest -- (\S+)$",
                                 steps, re.M)
            self.assertEqual(sync, created)
            new_subsystem.sync_manifest.write(root, sync)
            self.assertEqual(
                new_subsystem.sync_manifest.check(root, created), "", steps)
            subsystems, _ = new_subsystem.sync_manifest.effective(root,
                                                                 created)
            self.assertLessEqual({"teleop", "wrist"}, set(subsystems))
            self.assertIn(f"--config $PWD/{created} --describe-only", steps)

    # REQ-DEV-01
    def test_talos_names_its_robots_when_none_is_given(self):
        # Inside talOS no robot is the default: without --robot (or
        # --standalone) the scaffold is refused, naming the robot
        # directories at the workspace root, and nothing is written.
        with tempfile.TemporaryDirectory() as root:
            for robot in ("my_robot", "bench"):
                configuration = os.path.join(root, robot, "main_processor",
                                             "configuration")
                os.makedirs(configuration)
                with open(os.path.join(configuration, "robot.toml"), "w",
                          encoding="utf-8") as f:
                    f.write(f'[robot]\nname = "{robot}"\n')
            os.makedirs(os.path.join(root, "examples", "main_processor"))

            def tree():
                return sorted(os.path.relpath(os.path.join(d, f), root)
                              for d, _, files in os.walk(root) for f in files)

            before = tree()
            out = io.StringIO()
            with mock.patch.dict(os.environ, BUILD_WORKSPACE_DIRECTORY=root), \
                    contextlib.redirect_stdout(out), \
                    contextlib.redirect_stderr(out):
                status = new_subsystem.main(["wrist", "--lang", "py"])
            self.assertEqual(status, 1, out.getvalue())
            self.assertIn("--robot", out.getvalue())
            self.assertIn("bench, my_robot", out.getvalue())
            self.assertEqual(tree(), before)

    def test_plan_sees_inherited_subsystems_and_can_ids(self):
        # Ids and names reach robot.toml only through an include, a custom
        # path outside subsystems/ and a parent-directory defaults file.
        files = {
            "bot/main_processor/configuration/BUILD": "",
            "bot/main_processor/configuration/robot.toml":
                'include = "base.toml"\n',
            "bot/main_processor/configuration/base.toml":
                '[[subsystems]]\nname = "shooter"\npath = "mech/shooter.toml"\n'
                'defaults = "../../shared/shooter_defaults.toml"\n\n'
                '[[subsystems]]\nname = "feeder"\npath = "mech/feeder.toml"\n',
            "bot/main_processor/configuration/mech/shooter.toml":
                '[subsystem]\nname = "shooter"\n',
            "bot/main_processor/configuration/mech/feeder.toml":
                '[subsystem]\nname = "feeder"\nnode = "//f:node"\n'
                '[motors.feed]\ncan_id = 2\n',
            "bot/shared/BUILD": "",
            "bot/shared/shooter_defaults.toml":
                '[subsystem]\nname = "shooter"\nnode = "//s:node"\n'
                '[motors.flywheel]\ncan_id = 1\n',
        }
        with tempfile.TemporaryDirectory() as root:
            for path, text in files.items():
                os.makedirs(os.path.dirname(os.path.join(root, path)),
                            exist_ok=True)
                with open(os.path.join(root, path), "w", encoding="utf-8") as f:
                    f.write(text)
            _, can_id = new_subsystem.plan(root, "bot", "wrist", "py")
            self.assertEqual(can_id, 3)
            for inherited in ("shooter", "feeder"):
                with self.assertRaises(new_subsystem.Refused):
                    new_subsystem.plan(root, "bot", inherited, "py")

    def test_plan_homes_a_position_mechanism_and_confines_its_travel(self):
        # Positions count from a home switch, never from the power-on frame:
        # the motor requires a zero, has no hardware soft limits (which act
        # in that frame and can stop homing), and its placeholder travel,
        # clamped by the node, is narrower than the at-goal tolerance. The
        # homing parameters pass PositionMechanism's checks (home at
        # min_rot, |homing_v| toward the switch and at most half max_voltage,
        # homing on the generated switch), in both languages, and the switch
        # gets the lowest free DIO channel, as the motor gets the lowest free
        # CAN id.
        for lang in ("cpp", "py"):
            with self.subTest(lang=lang), tempfile.TemporaryDirectory() as root:
                configuration = os.path.join(root, "bot", "main_processor",
                                             "configuration")
                os.makedirs(os.path.join(configuration, "subsystems"))
                for path, text in (
                        ("BUILD", ""),
                        ("robot.toml",
                         '[robot]\nname = "bot"\n\n[[subsystems]]\n'
                         'name = "shooter"\npath = "subsystems/shooter.toml"\n'),
                        ("subsystems/shooter.toml",
                         '[subsystem]\nname = "shooter"\n'
                         '[digital_inputs.beam]\ndio = 0\n'
                         '[encoders.angle]\ndio_a = 1\ndio_b = 3\n')):
                    with open(os.path.join(configuration, path), "w",
                              encoding="utf-8") as f:
                        f.write(text)
                writes, _ = new_subsystem.plan(root, "bot", "wrist", lang,
                                               kind="position")
                subsystem = tomllib.loads(next(
                    new for path, _, new in writes
                    if path == os.path.join(configuration, "subsystems",
                                            "wrist.toml")))
                motor = subsystem["motors"]["wrist"]
                params = subsystem["wrist"]
                self.assertEqual(params["homing"], "limit_switch")
                self.assertIn(params["limit_switch"],
                              subsystem["digital_inputs"])
                self.assertEqual(params["min_rot"], 0)
                travel = params["max_rot"] - params["min_rot"]
                self.assertLessEqual(abs(params["homing_v"]),
                                     motor["max_voltage"] / 2)
                self.assertEqual(motor["position_frame"], "rezero")
                self.assertIs(motor["soft_limits"], False)
                self.assertGreater(travel, 0)
                self.assertLess(travel, params["tolerance_rot"])
                self.assertLess(params["homing_v"], 0)
                for key in ("homing_timeout_us", "homing_stall_rps",
                            "homing_stall_us", "home_margin_rot"):
                    self.assertGreater(params[key], 0, key)
                self.assertEqual(
                    subsystem["digital_inputs"]["wrist_home"]["dio"], 2)

    # REQ-DEV-01: the home switch's channel must load. The RoboRIO has DIO
    # 0..30, and an MXP PWM channel holds its DIO pin (PWM 10..13 on DIO
    # 10..13, PWM 14..19 on DIO 18..23; header PWM 0..9 on none), so the
    # picker skips those and refuses a robot with no channel left.
    def test_plan_picks_a_dio_channel_config_load_accepts(self):
        def plan_position(devices):
            with tempfile.TemporaryDirectory() as root:
                configuration = os.path.join(root, "bot", "main_processor",
                                             "configuration")
                os.makedirs(os.path.join(configuration, "subsystems"))
                for path, text in (
                        ("BUILD", ""),
                        ("robot.toml",
                         '[robot]\nname = "bot"\n\n[[subsystems]]\n'
                         'name = "shooter"\npath = "subsystems/shooter.toml"\n'),
                        ("subsystems/shooter.toml",
                         '[subsystem]\nname = "shooter"\n' + devices)):
                    with open(os.path.join(configuration, path), "w",
                              encoding="utf-8") as f:
                        f.write(text)
                writes, _ = new_subsystem.plan(root, "bot", "wrist", "py",
                                               kind="position")
                subsystem = tomllib.loads(next(
                    new for path, _, new in writes
                    if path == os.path.join(configuration, "subsystems",
                                            "wrist.toml")))
                return subsystem["digital_inputs"]["wrist_home"]["dio"]

        # Up to the gateway's caps, leaving the switch one digital input:
        # seven digital inputs, then quadrature encoders, then digital
        # outputs, DIO 0..last.
        def taken(last):
            dio = list(range(last + 1))
            text = "".join(f"[digital_inputs.b{pin}]\ndio = {pin}\n"
                           for pin in dio[:7])
            pairs = dio[7:15]
            text += "".join(f"[encoders.e{a}]\ndio_a = {a}\ndio_b = {b}\n"
                            for a, b in zip(pairs[::2], pairs[1::2]))
            return text + "".join(f"[digital_outputs.d{pin}]\ndio = {pin}\n"
                                  for pin in dio[15:])

        # DIO 0..17 taken; MXP PWM 14 holds DIO 18, header PWM 5 none.
        self.assertEqual(plan_position(
            taken(17) + "[pwm_outputs.light]\nchannel = 14\n"
            "[pwm_outputs.fan]\nchannel = 5\n"), 19)
        # DIO 0..9 taken; MXP PWM 10 holds DIO 10.
        self.assertEqual(plan_position(
            taken(8) + "[digital_outputs.d9]\ndio = 9\n"
            "[pwm_outputs.light]\nchannel = 10\n"), 11)
        # Device caps keep a loadable robot from holding all 31, so the
        # last channel and the refusal are pinned on the picker itself.
        self.assertEqual(new_subsystem.free_dio_channel(set(range(30))), 30)
        self.assertIsNone(new_subsystem.free_dio_channel(set(range(31))))

    def test_position_name_cannot_shadow_a_subsystem_file_key(self):
        # A position node's parameter table is [<name>] in its subsystem
        # file (C++ and Python alike), so a name the framework reads there
        # ([targets]), refuses ([motor]) or heads it with ([subsystem]) is
        # refused.
        for name in ("targets", "motor", "subsystem"):
            for lang in ("cpp", "py"):
                with self.subTest(name=name, lang=lang):
                    self.assertIsNotNone(
                        new_subsystem.check_kind(name, lang, "position"))
        self.assertIsNone(new_subsystem.check_kind("wrist", "py", "position"))
        self.assertIsNone(new_subsystem.check_kind("targets", "py", "velocity"))

    def test_test_robot_has_a_neighbor_even_for_a_subsystem_so_named(self):
        # The generated feedback case disconnects the node's motor while
        # another subsystem's stays valid; a scaffold named like that
        # neighbor must not merge into it (its test would lose the
        # neighbor, or the config would name one subsystem twice).
        for lang in ("cpp", "py"):
            for kind in ("velocity", "position", "roller"):
                with self.subTest(lang=lang, kind=kind):
                    files = new_subsystem.package_files("neighbor", lang,
                                                        kind=kind)
                    robot = tomllib.loads(files["testdata/robot.toml"])
                    subsystems = robot["subsystems"]
                    names = ([entry["name"] for entry in subsystems]
                             if lang == "cpp" else list(subsystems))
                    self.assertEqual(len(set(names)), 2, names)
                    self.assertIn("neighbor", names)

    def test_generated_packages_match_the_built_golden_packages(self):
        # tools/scaffold_testdata holds the generator's output, built and
        # tested by `bazel test //...`: the templates compile and their
        # tests pass only while this equality holds. Each golden BUILD adds
        # one filegroup, which hands the files to this test.
        for name, lang, kind, raw in (
                ("gripper", "cpp", "velocity", False), ("scaffold_py", "py", "velocity", False),
                ("position_cpp", "cpp", "position", False), ("position_py", "py", "position", False),
                ("position_raw_cpp", "cpp", "position", True), ("position_raw_py", "py", "position", True),
                ("roller_cpp", "cpp", "roller", False), ("roller_py", "py", "roller", False),
                ("localizer", "cpp", "estimator", False), ("py_localizer", "py", "estimator", False)):
            golden = os.path.join("tools", "scaffold_testdata", name)
            on_disk = {}
            for directory, _, files in os.walk(golden):
                for f in files:
                    path = os.path.join(directory, f)
                    with open(path, encoding="utf-8") as text:
                        on_disk[os.path.relpath(path, golden).replace(
                            os.sep, "/")] = text.read()
            generated = new_subsystem.package_files(name, lang, kind=kind,
                                                    raw=raw)
            generated["BUILD"] += GOLDEN_FILEGROUP
            with self.subTest(name):
                self.assertEqual(sorted(on_disk), sorted(generated))
                for path, content in generated.items():
                    self.assertEqual(
                        on_disk[path], content,
                        f"{golden}/{path} differs from the generator's "
                        f"output, new_subsystem.package_files({name!r}, "
                        f"{lang!r}, kind={kind!r}, raw={raw!r}) (plus the "
                        f"golden filegroup in BUILD)")

    # REQ-DEV-01
    def test_raw_position_node_is_the_students_own_code(self):
        # --raw writes the homing and limits into the node's own file: the
        # package depends on no mechanism library, and the subsystem file
        # (robot and standalone) has no [<name>] table, which no node would
        # read and the launcher would refuse. --raw without --type position
        # is refused before anything is read.
        for lang in ("cpp", "py"):
            with self.subTest(lang=lang), tempfile.TemporaryDirectory() as root:
                configuration = os.path.join(root, "bot", "main_processor",
                                             "configuration")
                os.makedirs(os.path.join(configuration, "subsystems"))
                for path, text in (
                        ("BUILD", ""),
                        ("robot.toml",
                         '[robot]\nname = "bot"\n\n[[subsystems]]\n'
                         'name = "shooter"\npath = "subsystems/shooter.toml"\n'),
                        ("subsystems/shooter.toml",
                         '[subsystem]\nname = "shooter"\n')):
                    with open(os.path.join(configuration, path), "w",
                              encoding="utf-8") as f:
                        f.write(text)
                writes, _ = new_subsystem.plan(root, "bot", "arm", lang,
                                               kind="position", raw=True)
                by_rel = {os.path.relpath(path, root).replace(os.sep, "/"): new
                          for path, _, new in writes}
                for path, content in by_rel.items():
                    if path.startswith("bot/main_processor/arm/"):
                        for library in ("talOS/mechanisms", "talos.mechanisms",
                                        "PositionMechanism"):
                            self.assertNotIn(library, content, path)
                subsystem = tomllib.loads(by_rel[
                    "bot/main_processor/configuration/subsystems/arm.toml"])
                self.assertNotIn("arm", subsystem)
                self.assertIn("arm_home", subsystem["digital_inputs"])
                self.assertEqual(subsystem["motors"]["arm"]["position_frame"],
                                 "rezero")
                defaults = tomllib.loads(new_subsystem.package_files(
                    "arm", lang, standalone=True, kind="position",
                    raw=True)["defaults.toml"])
                self.assertNotIn("arm", defaults)
        for kind in ("velocity", "estimator"):
            with self.subTest(kind=kind), \
                    contextlib.redirect_stderr(io.StringIO()) as err, \
                    self.assertRaises(SystemExit) as exit_:
                new_subsystem.main(["arm", "--lang", "cpp", "--type", kind,
                                    "--raw"])
            self.assertEqual(exit_.exception.code, 2)
            self.assertIn("--raw", err.getvalue())

    # REQ-DEV-01
    def test_scaffolds_into_a_robot_repository_that_depends_on_talos(self):
        # `bazel run @talos//tools:new_subsystem` from a robot repository
        # (talOS a dependency: sync_manifest.current_repository() is
        # `talos+`) writes the package where the config's own nodes are,
        # names talOS by @talos// and its own packages relative to its root,
        # and regenerates every manifest of a config that includes the edited
        # one, as manifest_sync_test checks it, without reading the talOS
        # submodule's configs. Two layouts: examples/robot_repo's (config and
        # packages at the root) and a talOS robot's moved into its own
        # repository (main_processor/configuration/robot.toml beside a
        # config including it, packages in main_processor/).
        def node(name, label):
            return (f'[subsystem]\nname = "{name}"\nnode = "{label}"\n'
                    'period_us = 20000\n')

        def robot(entries, coverage=False):
            return ('[robot]\nname = "robot_repo"\n'
                    + ("require_target_coverage = true\n" if coverage
                       else "")) + "".join(
                f'\n[[subsystems]]\nname = "{name}"\n'
                f'path = "subsystems/{name}.toml"\n' for name in entries)

        fixture = {
            "MODULE.bazel": 'module(name = "robot")\n',
            "BUILD.bazel": 'exports_files(glob(["subsystems/*.toml"]))\n',
            "robot.toml": robot(["teleop", "roller"]),
            "subsystems/teleop.toml":
                node("teleop", "@talos//talOS/teleop:node"),
            "subsystems/roller.toml": node("roller", "//roller:node")
                + '[motors.roller_motor]\ncan_id = 1\n',
            "roller/BUILD": "",
        }
        configuration = "main_processor/configuration"
        real = {
            "MODULE.bazel": 'module(name = "robot_2026")\n',
            "BUILD.bazel": "",
            f"{configuration}/BUILD":
                'exports_files(glob(["*.toml", "subsystems/*.toml"]))\n',
            f"{configuration}/robot.toml": robot(["teleop", "shooter"],
                                                 coverage=True),
            f"{configuration}/robot_field.toml":
                'include = "robot.toml"\n',
            f"{configuration}/subsystems/teleop.toml":
                node("teleop", "@talos//talOS/teleop:node"),
            f"{configuration}/subsystems/shooter.toml":
                node("shooter", "//main_processor/shooter:node"),
            "main_processor/shooter/BUILD": "",
        }
        # The talOS submodule: its configs are not the robot's, and this one
        # cannot even be read.
        submodule = {
            "talos/MODULE.bazel": 'module(name = "talos")\n',
            "talos/BUILD": "",
            "talos/robot.toml": 'include = "missing.toml"\n',
            "talos/robot_manifest.bzl": "",
        }
        talos_label = re.compile(r"(?<![@\w])//talOS/")
        for layout, files, packages, configs, scaffolds in (
                ("robot_repo", fixture, "", ["robot.toml"],
                 [("intake", "cpp"), ("arm", "py")]),
                ("2026", real, "main_processor",
                 [f"{configuration}/robot.toml",
                  f"{configuration}/robot_field.toml"],
                 [("climber", "py")])):
            with self.subTest(layout=layout), \
                    tempfile.TemporaryDirectory() as root, \
                    mock.patch.object(new_subsystem.sync_manifest,
                                      "current_repository",
                                      return_value="talos+"):
                for path, text in {**files, **submodule}.items():
                    os.makedirs(os.path.dirname(os.path.join(root, path)),
                                exist_ok=True)
                    with open(os.path.join(root, path), "w",
                              encoding="utf-8") as f:
                        f.write(text)
                for config in configs:
                    new_subsystem.sync_manifest.write(root, config)
                for name, lang in scaffolds:
                    out = io.StringIO()
                    with mock.patch.dict(os.environ,
                                         BUILD_WORKSPACE_DIRECTORY=root), \
                            contextlib.redirect_stdout(out), \
                            contextlib.redirect_stderr(out):
                        status = new_subsystem.main([name, "--lang", lang])
                    self.assertEqual(status, 0, out.getvalue())
                    package = posixpath.join(packages, name)
                    self.assertTrue(os.path.isfile(
                        os.path.join(root, package,
                                     {"cpp": "node_test.cc",
                                      "py": "node_test.py"}[lang])),
                        out.getvalue())
                    written = {}
                    for path in (posixpath.join(package, "BUILD"),
                                 posixpath.join(
                                     posixpath.dirname(configs[0]),
                                     "subsystems", f"{name}.toml")):
                        with open(os.path.join(root, path),
                                  encoding="utf-8") as f:
                            written[path] = f.read()
                    for path, text in written.items():
                        self.assertIsNone(talos_label.search(text), path)
                    self.assertIn(
                        'load("@talos//talOS/build:contract.bzl"',
                        written[posixpath.join(package, "BUILD")])
                    subsystem = tomllib.loads(written[posixpath.join(
                        posixpath.dirname(configs[0]), "subsystems",
                        f"{name}.toml")])
                    self.assertEqual(subsystem["subsystem"]["node"],
                                     f"//{package}:node")
                    # A robot that requires target coverage lints a mode
                    # only when its policy lists a lane: the new subsystem,
                    # with no producer yet, lists none in any mode (and
                    # stays neutral); otherwise [robot.targets] applies.
                    if layout == "2026":
                        self.assertEqual(subsystem.get("targets"),
                                         {"teleop": [], "autonomous": [],
                                          "test": []})
                    else:
                        self.assertNotIn("targets", subsystem)
                    with open(os.path.join(root, configs[0]), "rb") as f:
                        entries = tomllib.load(f)["subsystems"]
                    self.assertIn({"name": name,
                                   "path": f"subsystems/{name}.toml"},
                                  entries)
                    for config in configs:
                        # Current as manifest_sync_test sees it, and as
                        # sync_manifest itself writes it.
                        self.assertEqual(
                            new_subsystem.sync_manifest.check(root, config),
                            "", config)
                        manifest = manifest_text(root, config)
                        self.assertEqual(
                            manifest,
                            new_subsystem.sync_manifest.generate(root,
                                                                 config))
                        self.assertIn(f'    "//{package}:node",\n', manifest)
                # The first mechanism gave the repository its simulation
                # config; the second kept its manifest current.
                sim = posixpath.join(posixpath.dirname(configs[0]),
                                     "robot_sim.toml")
                self.assertEqual(
                    new_subsystem.sync_manifest.check(root, sim), "", sim)
                with open(os.path.join(root, "talos", "robot_manifest.bzl"),
                          encoding="utf-8") as f:
                    self.assertEqual(f.read(), "")

    # REQ-DEV-01
    def test_robot_repository_paths_stay_in_the_repository(self):
        # --config and --package-dir name places in the robot repository:
        # one that is absolute outside it, escapes it through `..`, or lies
        # in a nested repository (the talos/ submodule) is refused before
        # anything is written; such a path would write outside the robot,
        # or label its node `///tmp/...:node` or `//../x:node`.
        files = {
            "MODULE.bazel": 'module(name = "robot")\n',
            "BUILD.bazel": 'exports_files(glob(["subsystems/*.toml"]))\n',
            "robot.toml": ROBOT_WITH_ROLLER,
            "subsystems/roller.toml": ROLLER,
            "talos/MODULE.bazel": 'module(name = "talos")\n',
            "talos/bot/BUILD": "",
            "talos/bot/robot.toml": ROBOT_WITH_ROLLER,
            "talos/bot/subsystems/roller.toml": ROLLER,
        }

        def snapshot(directory):
            tree = {}
            for current, _, names in os.walk(directory):
                for f in names:
                    path = os.path.join(current, f)
                    with open(path, "rb") as text:
                        tree[path] = text.read()
            return tree

        for flag, value in (
                ("--config", "{outside}/robot.toml"),
                ("--config", "../outside/robot.toml"),
                ("--config", "talos/bot/robot.toml"),
                ("--package-dir", "{outside}"),
                ("--package-dir", "../outside"),
                ("--package-dir", "talos/bot")):
            with self.subTest(flag=flag, value=value), \
                    tempfile.TemporaryDirectory() as top, \
                    mock.patch.object(new_subsystem.sync_manifest,
                                      "current_repository",
                                      return_value="talos+"):
                root = os.path.join(top, "robot")
                outside = os.path.join(top, "outside")
                for path, text in {
                        **{f"robot/{p}": t for p, t in files.items()},
                        "outside/robot.toml": ROBOT_WITH_ROLLER,
                        "outside/subsystems/roller.toml": ROLLER,
                        "outside/BUILD": ""}.items():
                    os.makedirs(os.path.dirname(os.path.join(top, path)),
                                exist_ok=True)
                    with open(os.path.join(top, path), "w",
                              encoding="utf-8") as f:
                        f.write(text)
                before = snapshot(top)
                out = io.StringIO()
                with mock.patch.dict(os.environ,
                                     BUILD_WORKSPACE_DIRECTORY=root), \
                        contextlib.redirect_stdout(out), \
                        contextlib.redirect_stderr(out):
                    status = new_subsystem.main(
                        ["feeder", "--lang", "py", flag,
                         value.format(outside=outside)])
                self.assertNotEqual(status, 0, out.getvalue())
                self.assertIn(flag, out.getvalue())
                self.assertEqual(snapshot(top), before, out.getvalue())

    # REQ-DEV-01
    def test_standalone_from_a_robot_repository_builds_against_talos(self):
        # --standalone run from a robot repository writes a repository that
        # overrides @talos with the talOS checkout the tool runs from (the
        # robot's talos/ submodule) and whose .bazelrc imports that
        # checkout's talos.bazelrc by the same path, not the robot
        # repository's flags (no copied talOS-only lines);
        # when that talOS is Bazel's copy of a fetched module (a real
        # directory under an output base's external/, or a symlink there
        # into Bazel's repository contents cache), it refuses and writes
        # nothing; reached through an external/ symlink to a checkout (a
        # local_path_override), it is that checkout.
        def write(path, text):
            os.makedirs(os.path.dirname(path), exist_ok=True)
            with open(path, "w", encoding="utf-8") as f:
                f.write(text)

        for case in ("checkout", "fetched", "cached", "override"):
            with self.subTest(case=case), \
                    tempfile.TemporaryDirectory() as top, \
                    mock.patch.object(new_subsystem.sync_manifest,
                                      "current_repository",
                                      return_value="talos+"):
                talos = {
                    "checkout": os.path.join(top, "robot", "talos"),
                    "fetched": os.path.join(top, "base", "external",
                                            "talos+"),
                    # Bazel's layout: <repository cache>/contents (with
                    # its gc_lock) / <hash> / <uuid>.
                    "cached": os.path.join(top, "cache", "repos", "v1",
                                           "contents", "ab12", "cd34"),
                    "override": os.path.join(top, "robot", "talos"),
                }[case]
                os.makedirs(os.path.join(top, "base", "execroot"))
                script_root = talos
                if case in ("cached", "override"):
                    script_root = os.path.join(top, "base", "external",
                                               "talos+")
                    os.makedirs(talos)
                    os.makedirs(os.path.dirname(script_root))
                    os.symlink(talos, script_root)
                if case == "cached":
                    write(os.path.join(top, "cache", "repos", "v1",
                                       "contents", "gc_lock"), "")
                for directory, name in ((talos, "talos"),
                                        (os.path.join(top, "robot"),
                                         "robot")):
                    write(os.path.join(directory, "MODULE.bazel"),
                          f'module(name = "{name}")\n')
                    write(os.path.join(directory, "talos.bazelrc"),
                          f"# {name}\n")
                    write(os.path.join(directory, ".bazelversion"), "8.4.2\n")
                script = os.path.join(script_root, "tools",
                                      "new_subsystem.py")
                write(script, "")
                target = os.path.join(top, "arm")
                out = io.StringIO()
                with mock.patch.dict(os.environ,
                                     BUILD_WORKSPACE_DIRECTORY=os.path.join(
                                         top, "robot")), \
                        mock.patch.object(new_subsystem, "__file__", script), \
                        contextlib.redirect_stdout(out), \
                        contextlib.redirect_stderr(out):
                    status = new_subsystem.main(
                        ["arm", "--lang", "py", "--standalone", "../arm"])
                if case in ("fetched", "cached"):
                    self.assertNotEqual(status, 0, out.getvalue())
                    self.assertFalse(os.path.exists(target), out.getvalue())
                    continue
                self.assertEqual(status, 0, out.getvalue())
                with open(os.path.join(target, "MODULE.bazel"),
                          encoding="utf-8") as f:
                    (path,) = re.findall(
                        r'module_name = "talos",\n\s*path = "([^"]*)"',
                        f.read())
                self.assertEqual(
                    os.path.realpath(os.path.join(target, path)),
                    os.path.realpath(talos))
                # Bazel's reading of the import: %workspace% is the new
                # repository's root.
                with open(os.path.join(target, ".bazelrc"),
                          encoding="utf-8") as f:
                    (imported,) = re.findall(r"^import (\S+)$", f.read(),
                                             re.MULTILINE)
                imported = imported.replace("%workspace%", target)
                with open(imported, encoding="utf-8") as f:
                    self.assertEqual(f.read(), "# talos\n", imported)

    # REQ-DEV-02
    def test_standalone_refuses_a_checkout_without_a_bazel_version(self):
        # The new repository takes the checkout's .bazelversion; a checkout
        # without one is refused, naming the file, not a traceback.
        with tempfile.TemporaryDirectory() as top:
            talos = os.path.join(top, "talos")
            os.makedirs(talos)
            for name, text in (("MODULE.bazel", 'module(name = "talos")\n'),
                               ("talos.bazelrc", "# talos\n")):
                with open(os.path.join(talos, name), "w",
                          encoding="utf-8") as f:
                    f.write(text)
            with self.assertRaisesRegex(new_subsystem.Refused,
                                        r"\.bazelversion"):
                new_subsystem.plan_standalone(os.path.join(top, "arm"),
                                              "arm", "py", talos)

    # REQ-DEV-02
    def test_standalone_refuses_symlinks_non_dirs_and_paths_inside_talos(self):
        with tempfile.TemporaryDirectory() as top:
            talos = os.path.join(top, "talos")
            os.makedirs(talos)
            for name, text in (("MODULE.bazel", 'module(name = "talos")\n'),
                               ("talos.bazelrc", "# talos\n"),
                               (".bazelversion", "8.4.2\n")):
                with open(os.path.join(talos, name), "w",
                          encoding="utf-8") as f:
                    f.write(text)

            regular_file = os.path.join(top, "regular_file")
            with open(regular_file, "w", encoding="utf-8") as f:
                f.write("not a dir\n")
            dangling = os.path.join(top, "dangling")
            os.symlink(os.path.join(top, "missing"), dangling)
            empty_dir = os.path.join(top, "empty_dir")
            os.makedirs(empty_dir)
            dir_link = os.path.join(top, "dir_link")
            os.symlink(empty_dir, dir_link)
            inside = os.path.join(talos, "sub", "arm")

            for label, target in (
                ("regular_file", regular_file),
                ("dangling_symlink", dangling),
                ("dir_symlink", dir_link),
                ("dir_symlink_slash", dir_link + os.sep),
                ("talos_root", talos),
                ("inside_talos", inside),
            ):
                with self.subTest(case=label):
                    with self.assertRaises(new_subsystem.Refused):
                        new_subsystem.plan_standalone(target, "arm", "py", talos)

            # An existing empty real directory and a new target inside a
            # symlinked parent (like macOS /tmp) are still accepted.
            writes_empty = new_subsystem.plan_standalone(
                empty_dir, "arm", "py", talos)
            self.assertTrue(writes_empty)
            writes_via_parent = new_subsystem.plan_standalone(
                os.path.join(dir_link, "arm"), "arm", "py", talos)
            self.assertTrue(writes_via_parent)

    # REQ-DEV-02
    def test_standalone_matches_wrist_repo_and_exports_module_and_defaults(self):
        # plan_standalone(..., "wrist", "cpp", ...) must stay aligned with the
        # committed examples/wrist_repo fixture (consumed via bazel_dep +
        # local_path_override by //examples/external_subsystem), and both C++
        # and Python standalone repos must declare module(name = ...), export
        # defaults.toml with node = "@<name>//:node", and keep :node public.
        # Both trees come from the runfiles (the test's data), so an edit to
        # either reruns it.
        r = runfiles.Create()
        repo_root = os.path.dirname(r.Rlocation("_main/talos.bazelrc"))
        wrist_dir = os.path.dirname(r.Rlocation("wrist/MODULE.bazel"))

        def read_file(path):
            with open(path, encoding="utf-8") as f:
                return f.read()

        with tempfile.TemporaryDirectory() as tmp:
            target = os.path.join(tmp, "wrist_repo")
            writes = new_subsystem.plan_standalone(target, "wrist", "cpp",
                                                   repo_root)
            generated = {
                os.path.relpath(path, target).replace(os.sep, "/"): content
                for path, _, content in writes
            }
            talos_rel = os.path.relpath(
                os.path.realpath(repo_root),
                os.path.realpath(target)).replace(os.sep, "/")

            # Every generated file is in the example (and its filegroup),
            # and all but three are equal whole.
            self.assertEqual(
                sorted(generated),
                sorted(re.findall(r'^        "([^"]+)",$', WRIST_FILEGROUP,
                                  re.MULTILINE)))
            for rel_path in sorted(set(generated) - {
                    "MODULE.bazel", ".bazelrc", "BUILD"}):
                with self.subTest(golden=rel_path):
                    self.assertEqual(
                        generated[rel_path],
                        read_file(os.path.join(wrist_dir, rel_path)))

            self.assertEqual(
                generated["MODULE.bazel"].replace(
                    f'path = "{talos_rel}"', 'path = "../.."'),
                read_file(os.path.join(wrist_dir, "MODULE.bazel")))
            self.assertEqual(
                generated[".bazelrc"].replace(
                    f"import %workspace%/{talos_rel}/talos.bazelrc",
                    "import %workspace%/../../talos.bazelrc"),
                read_file(os.path.join(wrist_dir, ".bazelrc")))

            # examples/wrist_repo/BUILD differs only in exposing node_test
            # publicly for //examples/external_subsystem:wrist_tests and
            # ending with the filegroup that hands its files to this test.
            wrist_build = read_file(os.path.join(wrist_dir, "BUILD"))
            self.assertTrue(wrist_build.endswith(WRIST_FILEGROUP))
            wrist_build_norm = wrist_build[:-len(WRIST_FILEGROUP)].replace(
                "    # Run from the consuming workspace too "
                "(//examples/external_subsystem).\n"
                '    visibility = ["//visibility:public"],\n',
                "")
            self.assertEqual(generated["BUILD"], wrist_build_norm)

        # Verify both C++ and Python standalone scaffolds expose the Bzlmod
        # module, @<name>//:node in defaults.toml, exports_files, and a
        # non-private :node target.
        for lang, node_rule, expected_deps in (
                ("cpp", "talos_cc_node", {"talos", "rules_cc", "googletest"}),
                ("py", "talos_py_node", {"talos", "rules_python"})):
            with self.subTest(lang=lang), tempfile.TemporaryDirectory() as tmp:
                target = os.path.join(tmp, "arm_repo")
                writes = new_subsystem.plan_standalone(target, "arm", lang,
                                                       repo_root)
                by_rel = {
                    os.path.relpath(path, target).replace(os.sep, "/"): content
                    for path, _, content in writes
                }

                defaults = tomllib.loads(by_rel["defaults.toml"])
                self.assertEqual(defaults["subsystem"]["name"], "arm")
                self.assertEqual(defaults["subsystem"]["node"], "@arm//:node")

                mod_tree = ast.parse(by_rel["MODULE.bazel"],
                                     filename="MODULE.bazel")
                module_names = []
                dep_names = set()
                override_paths = {}
                for stmt in mod_tree.body:
                    if not (isinstance(stmt, ast.Expr)
                            and isinstance(stmt.value, ast.Call)
                            and isinstance(stmt.value.func, ast.Name)):
                        continue
                    call = stmt.value
                    kwargs = {
                        kw.arg: kw.value.value
                        for kw in call.keywords
                        if (isinstance(kw.value, ast.Constant)
                            and isinstance(kw.value.value, str))
                    }
                    if call.func.id == "module":
                        module_names.append(kwargs.get("name"))
                    elif call.func.id == "bazel_dep":
                        dep_names.add(kwargs.get("name"))
                    elif call.func.id == "local_path_override":
                        override_paths[kwargs.get("module_name")] = kwargs.get(
                            "path")
                self.assertEqual(module_names, ["arm"])
                self.assertEqual(dep_names, expected_deps)
                self.assertIn("talos", override_paths)
                self.assertEqual(
                    os.path.realpath(
                        os.path.join(target, override_paths["talos"])),
                    os.path.realpath(repo_root))

                build_tree = ast.parse(by_rel["BUILD"], filename="BUILD")
                exported = []
                node_calls = []
                for stmt in build_tree.body:
                    if not (isinstance(stmt, ast.Expr)
                            and isinstance(stmt.value, ast.Call)
                            and isinstance(stmt.value.func, ast.Name)):
                        continue
                    call = stmt.value
                    if (call.func.id == "exports_files" and call.args
                            and isinstance(call.args[0], ast.List)):
                        exported.extend(
                            elt.value for elt in call.args[0].elts
                            if isinstance(elt, ast.Constant)
                            and isinstance(elt.value, str))
                    elif call.func.id == node_rule:
                        node_calls.append(call)
                self.assertIn("defaults.toml", exported)
                self.assertEqual(len(node_calls), 1)
                node_kwargs = {kw.arg: kw.value for kw in node_calls[0].keywords}
                self.assertEqual(node_kwargs["name"].value, "node")
                if "visibility" in node_kwargs:
                    vis = [
                        elt.value for elt in node_kwargs["visibility"].elts
                        if isinstance(elt, ast.Constant)
                    ]
                    self.assertIn("//visibility:public", vis)
                    self.assertNotIn("//visibility:private", vis)

    # REQ-DEV-01
    def test_talos_checkout_flag_is_held_to_the_checkout_check(self):
        # --talos-checkout DIR (relative to the robot repository's root)
        # passes the check the default checkout does: a directory that is
        # not a talOS checkout (the robot repository itself, a missing
        # directory) or that is Bazel's copy of a fetched module is
        # refused, naming the path, and nothing is written.
        def write(path, text):
            os.makedirs(os.path.dirname(path), exist_ok=True)
            with open(path, "w", encoding="utf-8") as f:
                f.write(text)

        # ../base/external/linked+ is a local_path_override's symlink to
        # the checkout.
        cases = {".": False, "missing": False,
                 "../base/external/talos+": False, "talos": True,
                 "../base/external/linked+": True}
        for flag, accepted in cases.items():
            with self.subTest(flag=flag), \
                    tempfile.TemporaryDirectory() as top, \
                    mock.patch.object(new_subsystem.sync_manifest,
                                      "current_repository",
                                      return_value="talos+"):
                robot = os.path.join(top, "robot")
                os.makedirs(os.path.join(top, "base", "execroot"))
                for directory, name in (
                        (os.path.join(robot, "talos"), "talos"),
                        (os.path.join(top, "base", "external", "talos+"),
                         "talos"),
                        (robot, "robot")):
                    write(os.path.join(directory, "MODULE.bazel"),
                          f'module(name = "{name}")\n')
                    write(os.path.join(directory, "talos.bazelrc"),
                          f"# {name}\n")
                    write(os.path.join(directory, ".bazelversion"), "8.4.2\n")
                os.symlink(os.path.join(robot, "talos"),
                           os.path.join(top, "base", "external", "linked+"))
                script = os.path.join(robot, "talos", "tools",
                                      "new_subsystem.py")
                write(script, "")
                target = os.path.join(top, "arm")
                out = io.StringIO()
                with mock.patch.dict(os.environ,
                                     BUILD_WORKSPACE_DIRECTORY=robot), \
                        mock.patch.object(new_subsystem, "__file__", script), \
                        contextlib.redirect_stdout(out), \
                        contextlib.redirect_stderr(out):
                    status = new_subsystem.main(
                        ["arm", "--lang", "py", "--standalone", "../arm",
                         "--talos-checkout", flag])
                if accepted:
                    self.assertEqual(status, 0, out.getvalue())
                    continue
                self.assertEqual(status, 1, out.getvalue())
                self.assertIn(f"--talos-checkout {flag}", out.getvalue())
                self.assertFalse(os.path.exists(target), out.getvalue())

    # REQ-DEV-01
    def test_robot_repository_simulation_steps_run_the_simulation_config(self):
        # A robot repository has no simulation config until its first
        # mechanism, whose scaffold writes one: it includes
        # the robot config by its own name, from its own directory, so it
        # resolves with the new subsystem in it; its manifest is current;
        # and the config's BUILD gains the manifest_sync_test and
        # talos_graph_test that make `bazel test //...` check it, with
        # their loads among the BUILD's own (buildifier's order, one load
        # per file). The block `Next:` prints is appended to it, and the
        # printed run runs that config: `bazel run //:sim` only when the
        # root talos_sim names it, else the launcher on it with --sim.
        files = {
            "MODULE.bazel": 'module(name = "robot")\n',
            "cfg/practice.toml": ROBOT_WITH_ROLLER,
            "cfg/subsystems/roller.toml": ROLLER,
            "cfg/BUILD": ('load("@talos//talOS/build:contract.bzl", '
                          '"talos_bundle")\n'
                          'load(":practice_manifest.bzl", "NODES")\n\n'
                          'exports_files(["practice.toml"])\n'),
            "roller/BUILD": "",
        }
        def talos_sim(name, config):
            return (f'talos_sim(\n    name = "{name}",\n'
                    f'    config = {config},\n)\n')

        # A //:sim whose config is no string literal runs a config the
        # scaffold cannot read, even beside another talos_sim that names
        # the simulation config.
        builds = {
            "practice": (talos_sim("sim", '"//cfg:practice.toml"'), False),
            "sim": (talos_sim("sim", '"//cfg:robot_sim.toml"'), True),
            "unread sim": (talos_sim("sim", "SIM_CONFIG")
                           + talos_sim("sim_alone", '"//cfg:robot_sim.toml"'),
                           False),
        }
        for case, (build, runs_sim) in builds.items():
            with self.subTest(case=case), \
                    tempfile.TemporaryDirectory() as root, \
                    mock.patch.object(new_subsystem.sync_manifest,
                                      "current_repository",
                                      return_value="talos+"):
                for path, text in {**files, "BUILD.bazel": build}.items():
                    os.makedirs(os.path.dirname(os.path.join(root, path)),
                                exist_ok=True)
                    with open(os.path.join(root, path), "w",
                              encoding="utf-8") as f:
                        f.write(text)
                out = io.StringIO()
                with mock.patch.dict(os.environ,
                                     BUILD_WORKSPACE_DIRECTORY=root), \
                        contextlib.redirect_stdout(out), \
                        contextlib.redirect_stderr(out):
                    status = new_subsystem.main(
                        ["feeder", "--lang", "py", "--config",
                         "cfg/practice.toml"])
                steps = out.getvalue()
                self.assertEqual(status, 0, steps)
                self.assertEqual(new_subsystem.sync_manifest.check(
                    root, "cfg/robot_sim.toml"), "", steps)
                with open(os.path.join(root, "cfg", "BUILD"),
                          encoding="utf-8") as f:
                    build = f.read()
                self.assertEqual(
                    re.findall(r"^load\((.*)\)$", build, re.M),
                    ['"@talos//talOS/build:contract.bzl", "talos_bundle", '
                     '"talos_graph_test"',
                     '"@talos//tools:sync_manifest.bzl", "manifest_sync_test"',
                     '":practice_manifest.bzl", "NODES"',
                     '":robot_sim_manifest.bzl", SIM_CONFIG_FILES = '
                     '"CONFIG_FILES", SIM_NODES = "NODES"'])
                for rule, name in (("manifest_sync_test",
                                    "sim_manifest_sync_test"),
                                   ("talos_graph_test", "sim_graph_test")):
                    self.assertRegex(
                        build, rf'\n{rule}\(\n    name = "{name}",\n'
                        r'    config = "robot_sim\.toml",\n')
                block = steps.split("gains zero:\n")[1].split("\n  Then")[0]
                with open(os.path.join(root, "cfg", "robot_sim.toml"), "a",
                          encoding="utf-8") as f:
                    f.write(textwrap.dedent(block))
                # Every comment saying which config never reads it names
                # the one it includes, the robot's.
                with open(os.path.join(root, "cfg", "robot_sim.toml"),
                          encoding="utf-8") as f:
                    sim_text = f.read()
                self.assertEqual(
                    set(re.findall(r"(\S+) never reads", sim_text)),
                    {"practice.toml"}, sim_text)
                subsystems, _ = new_subsystem.sync_manifest.effective(
                    root, "cfg/robot_sim.toml")
                self.assertIn("feeder", subsystems)
                (run,) = [line.strip() for line in steps.splitlines()
                          if line.strip().startswith("bazel run")
                          and "--duration-s" in line]
                if runs_sim:
                    self.assertTrue(run.startswith("bazel run //:sim --"),
                                    steps)
                else:
                    self.assertIn("--config $PWD/cfg/robot_sim.toml --sim",
                                  run)

    # REQ-DEV-01, REQ-DEV-23
    def test_standalone_scaffold_retargets_sim_and_is_idempotent(self):
        # Scaffolding a first mechanism into a standalone robot repository
        # retargets root `talos_sim(name = "sim")` from robot.toml /
        # CONFIG_FILES / NODES to robot_sim.toml / SIM_CONFIG_FILES /
        # SIM_NODES while keeping extra data entries and leaving non-sim
        # rules on CONFIG_FILES and NODES, so `Next:` prints `bazel run
        # //:sim -- ...` (even under --dry-run). Scaffolding a second
        # mechanism leaves BUILD.bazel unchanged and both manifests synced.
        build_before = (
            'load("@talos//talOS/build:contract.bzl", "talos_bundle", '
            '"talos_graph_test", "talos_sim", "talos_sim_test")\n'
            'load("@talos//tools:sync_manifest.bzl", "manifest_sync_test")\n'
            'load(":robot_manifest.bzl", "CONFIG_FILES", "NODES")\n\n'
            'SIMULATOR = "@talos//talOS/simulation:sim_gateway"\n'
            'STUDIO_BRIDGE = "@talos//studio/bridge:studio_bridge"\n\n'
            'manifest_sync_test(\n'
            '    name = "manifest_sync_test",\n'
            '    config = "robot.toml",\n'
            '    config_files = CONFIG_FILES,\n'
            '    manifest = "robot_manifest.bzl",\n'
            ')\n\n'
            'talos_graph_test(\n'
            '    name = "graph_test",\n'
            '    config = "robot.toml",\n'
            '    data = CONFIG_FILES,\n'
            '    nodes = NODES,\n'
            ')\n\n'
            'talos_bundle(\n'
            '    name = "robot_bundle",\n'
            '    config = "robot.toml",\n'
            '    config_files = CONFIG_FILES,\n'
            '    nodes = ["@talos//talOS/bridge:hardware_node"] + NODES,\n'
            ')\n\n'
            'talos_sim(\n'
            '    name = "sim",\n'
            '    config = "robot.toml",\n'
            '    data = CONFIG_FILES + [\n'
            '        SIMULATOR,\n'
            '        STUDIO_BRIDGE,\n'
            '        ":studio_webroot",\n'
            '    ],\n'
            '    nodes = NODES,\n'
            ')\n\n'
            'talos_sim_test(\n'
            '    name = "sim_smoke_test",\n'
            '    sim = ":sim",\n'
            ')\n'
        )
        robot_toml = (
            '[robot]\nname = "my_robot"\nperiod_us = 20000\n'
            'command_timeout_us = 100000\n'
            'hardware_node = "@talos//talOS/bridge:hardware_node"\n'
            'sim_gateway = "@talos//talOS/simulation:sim_gateway"\n\n'
            '[[subsystems]]\nname = "teleop"\n'
            'path = "subsystems/teleop.toml"\n'
        )
        teleop_toml = (
            '[subsystem]\nname = "teleop"\n'
            'node = "@talos//talOS/teleop:node"\nperiod_us = 20000\n'
        )
        with tempfile.TemporaryDirectory() as root, \
                mock.patch.object(new_subsystem.sync_manifest,
                                  "current_repository",
                                  return_value="talos+"):
            for path, text in (
                    ("MODULE.bazel", 'module(name = "my_robot")\n'),
                    ("BUILD.bazel", build_before),
                    ("robot.toml", robot_toml),
                    ("subsystems/teleop.toml", teleop_toml),
            ):
                full = os.path.join(root, path)
                os.makedirs(os.path.dirname(full), exist_ok=True)
                with open(full, "w", encoding="utf-8") as f:
                    f.write(text)

            def run_tool(*argv):
                out = io.StringIO()
                with mock.patch.dict(os.environ,
                                     BUILD_WORKSPACE_DIRECTORY=root), \
                        contextlib.redirect_stdout(out), \
                        contextlib.redirect_stderr(out):
                    code = new_subsystem.main(list(argv))
                return code, out.getvalue()

            # --dry-run predicts the retargeted `bazel run //:sim --` command
            # without touching BUILD.bazel on disk.
            code, dry_out = run_tool("flywheel", "--lang", "py", "--dry-run")
            self.assertEqual(code, 0, dry_out)
            self.assertIn("bazel run //:sim -- --duration-s", dry_out)
            self.assertNotIn("--start-sim-gateway", dry_out)
            with open(os.path.join(root, "BUILD.bazel"),
                      encoding="utf-8") as f:
                self.assertEqual(f.read(), build_before)

            # First mechanism: retargets //:sim and keeps extra data entries.
            code, first_out = run_tool("flywheel", "--lang", "py")
            self.assertEqual(code, 0, first_out)
            self.assertIn("bazel run //:sim -- --duration-s", first_out)
            self.assertNotIn("--start-sim-gateway", first_out)
            with open(os.path.join(root, "BUILD.bazel"),
                      encoding="utf-8") as f:
                build_after_first = f.read()
            ast.parse(build_after_first)
            expected_sim = (
                'talos_sim(\n'
                '    name = "sim",\n'
                '    config = "robot_sim.toml",\n'
                '    data = SIM_CONFIG_FILES + [\n'
                '        SIMULATOR,\n'
                '        STUDIO_BRIDGE,\n'
                '        ":studio_webroot",\n'
                '    ],\n'
                '    nodes = SIM_NODES,\n'
                ')\n'
            )
            self.assertIn(expected_sim, build_after_first)
            # Non-sim rules stay on robot.toml / CONFIG_FILES / NODES.
            self.assertIn(
                'talos_graph_test(\n'
                '    name = "graph_test",\n'
                '    config = "robot.toml",\n'
                '    data = CONFIG_FILES,\n'
                '    nodes = NODES,\n'
                ')\n',
                build_after_first)
            self.assertEqual(
                new_subsystem.sync_manifest.check(root, "robot_sim.toml"), "")

            # Second mechanism: BUILD.bazel stays identical, manifests sync,
            # and Next: still uses `bazel run //:sim --`.
            code, second_out = run_tool("claw", "--lang", "cpp")
            self.assertEqual(code, 0, second_out)
            self.assertIn("bazel run //:sim -- --duration-s", second_out)
            self.assertNotIn("--start-sim-gateway", second_out)
            with open(os.path.join(root, "BUILD.bazel"),
                      encoding="utf-8") as f:
                self.assertEqual(f.read(), build_after_first)
            for cfg in ("robot.toml", "robot_sim.toml"):
                self.assertEqual(
                    new_subsystem.sync_manifest.check(root, cfg), "", cfg)
                subsystems, _ = new_subsystem.sync_manifest.effective(
                    root, cfg)
                self.assertIn("flywheel", subsystems)
                self.assertIn("claw", subsystems)

    # REQ-DEV-01, REQ-DEV-23
    def test_retarget_talos_sim_bails_out_on_non_literal_or_custom_layout(
            self):
        # A root talos_sim with a non-literal config, a different config,
        # custom data/nodes, or a non-top-level call is left untouched and
        # uncorrupted, while sim_manifest_sync_test and sim_graph_test are
        # still added and Next: falls back to the launcher command.
        base_loads = (
            'load("@talos//talOS/build:contract.bzl", "talos_sim")\n'
            'load(":robot_manifest.bzl", "CONFIG_FILES", "NODES")\n\n'
            'SIMULATOR = "@talos//talOS/simulation:sim_gateway"\n\n'
        )
        cases = {
            "non-literal config": (
                base_loads + 'SIM_CONFIG = "robot.toml"\n\n',
                'talos_sim(\n    name = "sim",\n    config = SIM_CONFIG,\n'
                '    data = CONFIG_FILES + [SIMULATOR],\n'
                '    nodes = NODES,\n)\n',
            ),
            "different config": (
                base_loads,
                'talos_sim(\n    name = "sim",\n    config = "other.toml",\n'
                '    data = CONFIG_FILES + [SIMULATOR],\n'
                '    nodes = NODES,\n)\n',
            ),
            "custom data": (
                base_loads,
                'talos_sim(\n    name = "sim",\n    config = "robot.toml",\n'
                '    data = [SIMULATOR],\n    nodes = NODES,\n)\n',
            ),
            "custom nodes": (
                base_loads,
                'talos_sim(\n    name = "sim",\n    config = "robot.toml",\n'
                '    data = CONFIG_FILES + [SIMULATOR],\n'
                '    nodes = ["@talos//talOS/teleop:node"],\n)\n',
            ),
            "hand-written CONFIG_FILES": (
                'load("@talos//talOS/build:contract.bzl", "talos_sim")\n'
                'load(":robot_manifest.bzl", "NODES")\n\n'
                'CONFIG_FILES = ["extra.toml"]\n\n',
                'talos_sim(\n    name = "sim",\n    config = "robot.toml",\n'
                '    data = CONFIG_FILES,\n    nodes = NODES,\n)\n',
            ),
            "loop-generated talos_sim": (
                base_loads,
                'for target in ["sim"]:\n'
                '    talos_sim(\n        name = "sim",\n'
                '        config = "robot.toml",\n'
                '        data = CONFIG_FILES,\n'
                '        nodes = NODES,\n    )\n',
            ),
        }
        robot_toml = (
            '[robot]\nname = "my_robot"\nperiod_us = 20000\n'
            'command_timeout_us = 100000\n'
            'hardware_node = "@talos//talOS/bridge:hardware_node"\n'
            'sim_gateway = "@talos//talOS/simulation:sim_gateway"\n\n'
            '[[subsystems]]\nname = "teleop"\n'
            'path = "subsystems/teleop.toml"\n'
        )
        teleop_toml = (
            '[subsystem]\nname = "teleop"\n'
            'node = "@talos//talOS/teleop:node"\nperiod_us = 20000\n'
        )
        for case, (prefix, sim_block) in cases.items():
            with self.subTest(case=case), \
                    tempfile.TemporaryDirectory() as root, \
                    mock.patch.object(new_subsystem.sync_manifest,
                                      "current_repository",
                                      return_value="talos+"):
                for path, text in (
                        ("MODULE.bazel", 'module(name = "my_robot")\n'),
                        ("BUILD.bazel", prefix + sim_block),
                        ("robot.toml", robot_toml),
                        ("subsystems/teleop.toml", teleop_toml),
                ):
                    full = os.path.join(root, path)
                    os.makedirs(os.path.dirname(full), exist_ok=True)
                    with open(full, "w", encoding="utf-8") as f:
                        f.write(text)
                out = io.StringIO()
                with mock.patch.dict(os.environ,
                                     BUILD_WORKSPACE_DIRECTORY=root), \
                        contextlib.redirect_stdout(out), \
                        contextlib.redirect_stderr(out):
                    code = new_subsystem.main(["intake", "--lang", "py"])
                steps = out.getvalue()
                self.assertEqual(code, 0, steps)
                with open(os.path.join(root, "BUILD.bazel"),
                          encoding="utf-8") as f:
                    after = f.read()
                ast.parse(after)
                self.assertIn(sim_block, after)
                self.assertIn('name = "sim_graph_test"', after)
                self.assertIn("--config $PWD/robot_sim.toml --sim", steps)
                self.assertNotIn("bazel run //:sim --", steps)

    # REQ-DEV-01
    def test_node_tests_spawn_no_binary(self):
        # A generated node_test runs the node's class on Sim; the binary's
        # logged run and replay is proved once per language by
        # //tools:scaffold_replay_cc_test and :scaffold_replay_py_test
        # A node_test without the binary in its runfiles cannot
        # spawn it.
        for lang in ("cpp", "py"):
            for kind, raw in (("velocity", False), ("position", False),
                              ("position", True), ("roller", False),
                              ("estimator", False)):
                with self.subTest(lang=lang, kind=kind, raw=raw):
                    files = new_subsystem.package_files("arm", lang,
                                                        kind=kind, raw=raw)
                    rule = files["BUILD"].split('name = "node_test"')[1]
                    self.assertNotIn('":node"', rule)
                    test = files["node_test.cc" if lang == "cpp"
                                 else "node_test.py"]
                    self.assertNotIn("--replay", test)

    # REQ-DEV-05
    def test_sim_run_outlasts_its_schedule_however_late_the_gateway_starts(
            self):
        # The launcher counts --duration-s from its first spawn, while
        # sim_gateway's schedules count from the schedule start the launcher
        # writes once every non-observer member's loop has started, which the
        # launcher bounds for unregistered members by its startup grace
        # (talOS/launcher/roster.h heartbeat_startup_grace_ms, 5000 ms). Each
        # printed run must outlast that grace plus the joystick schedule's
        # last event, or a slow start ends the session before the button is
        # held.
        startup_grace_s = 5
        for run in (new_subsystem.sim_run(3),
                    new_subsystem.launcher_sim_run("@talos", "robot_sim.toml",
                                                   3),
                    new_subsystem.dependent_sim_run(3)):
            duration_s = int(re.search(r"--duration-s (\d+)", run).group(1))
            schedule = re.search(
                r"--joystick-schedule (?:--sim-gateway-arg )?'([^']*)'",
                run).group(1)
            last_s = max(float(event.split(":", 1)[0])
                         for event in schedule.split("|"))
            self.assertGreater(duration_s, startup_grace_s + last_s, run)

    # REQ-DEV-01
    def test_simulation_test_loads_keep_the_build_parsing(self):
        # The loads the first mechanism adds to a robot repository's config
        # BUILD (sim_test_loads) never leave it unparsable, never bind a
        # name twice, keep its comments, and go below a header comment or
        # docstring. A load the merger does not rewrite (a comment inside,
        # single quotes) gains a separate load of the missing symbols; a
        # name bound to something else leaves the BUILD alone (None: the
        # scaffold writes nothing to it and `Next:` says nothing checks the
        # simulation config).
        contract = 'load("@talos//talOS/build:contract.bzl", "talos_graph_test")'
        sync = 'load("@talos//tools:sync_manifest.bzl", "manifest_sync_test")'
        manifest = ('load(":robot_sim_manifest.bzl", SIM_CONFIG_FILES = '
                    '"CONFIG_FILES", SIM_NODES = "NODES")')
        body = 'exports_files(["robot.toml"])\n'
        rows = (
            ("comment inside a multi-line load",
             'load(\n    "@talos//talOS/build:contract.bzl",\n'
             '    "talos_bundle",  # the robot bundle\n)\n\n' + body,
             'load(\n    "@talos//talOS/build:contract.bzl",\n'
             '    "talos_bundle",  # the robot bundle\n)\n'
             f"{contract}\n{sync}\n{manifest}\n\n" + body),
            ("comment after the load",
             f"{contract}  # the graph lint\n\n" + body,
             f"{contract}  # the graph lint\n{sync}\n{manifest}\n\n" + body),
            ("single quotes",
             "load('@talos//talOS/build:contract.bzl', 'talos_graph_test')\n"
             "\n" + body,
             "load('@talos//talOS/build:contract.bzl', 'talos_graph_test')\n"
             f"{sync}\n{manifest}\n\n" + body),
            ("no final newline", contract,
             f"{contract}\n{sync}\n{manifest}\n"),
            ("no loads below a header and docstring",
             '# The robot configuration.\n\n"""Its configs."""\n\n' + body,
             '# The robot configuration.\n\n"""Its configs."""\n\n'
             f"{contract}\n{sync}\n{manifest}\n\n" + body),
            ("plain load merged",
             'load("@talos//talOS/build:contract.bzl", "talos_bundle")\n\n'
             + body,
             'load("@talos//talOS/build:contract.bzl", "talos_bundle", '
             f'"talos_graph_test")\n{sync}\n{manifest}\n\n' + body),
            ("name bound elsewhere",
             'load("//rules:graph.bzl", talos_graph_test = "graph_test")\n\n'
             + body, None),
        )

        def comments(text):
            return [line.split("#", 1)[1] for line in text.splitlines()
                    if "#" in line]

        def bindings(text):
            bound = collections.Counter()
            for call in ast.walk(ast.parse(text)):
                if (isinstance(call, ast.Call)
                        and getattr(call.func, "id", None) == "load"):
                    bound.update(arg.value for arg in call.args[1:])
                    bound.update(keyword.arg for keyword in call.keywords)
            return bound

        for shape, before, after in rows:
            with self.subTest(shape=shape):
                build = new_subsystem.sim_test_loads(
                    before, "@talos", "robot_sim_manifest.bzl")
                self.assertEqual(build, after)
                if after is None:
                    continue
                bound = bindings(build)  # parses
                for name in ("talos_graph_test", "manifest_sync_test",
                             "SIM_CONFIG_FILES", "SIM_NODES"):
                    self.assertEqual(bound[name], 1, name)
                self.assertEqual(comments(build), comments(before))

    def test_plan_wires_an_estimator_without_a_can_id(self):
        with tempfile.TemporaryDirectory() as root:
            configuration = os.path.join(root, "bot", "main_processor",
                                         "configuration")
            os.makedirs(os.path.join(configuration, "subsystems"))
            with open(os.path.join(configuration, "robot.toml"), "w") as f:
                f.write('[robot]\nname = "bot"\nperiod_us = 5000\n'
                        'command_timeout_us = 100000\n\n[[subsystems]]\n'
                        'name = "drivetrain"\n'
                        'path = "subsystems/drivetrain.toml"\n')
            with open(os.path.join(configuration, "subsystems",
                                   "drivetrain.toml"), "w") as f:
                f.write('[subsystem]\nname = "drivetrain"\n\n'
                        '[motors.drive]\ntype = "TalonFX"\nbus = "rio"\n'
                        'can_id = 1\n')
            open(os.path.join(configuration, "BUILD"), "w").close()
            writes, can_id = new_subsystem.plan(root, "bot", "localizer", "py",
                                                kind="estimator")
            self.assertIsNone(can_id)
            by_rel = {os.path.relpath(path, root): new
                      for path, _, new in writes}
            subsystem = by_rel[
                "bot/main_processor/configuration/subsystems/localizer.toml"]
            self.assertIn("cameras = []", subsystem)
            self.assertNotIn("can_id", subsystem)
            self.assertIn('name = "localizer"', by_rel[
                "bot/main_processor/configuration/robot.toml"])

    # REQ-DEV-01
    def test_estimator_wired_into_a_robot_ends_with_its_next_steps(self):
        # An estimator has no motor, so no teleop button: wiring one into a
        # talOS robot or a robot repository (both languages, --dry-run or
        # not) succeeds and prints its next steps, which hold no
        # joystick-driven simulation command.
        talos_robot = {
            "bot/main_processor/configuration/BUILD": "",
            "bot/main_processor/configuration/robot.toml":
                '[robot]\nname = "bot"\n\n[[subsystems]]\n'
                'name = "drivetrain"\npath = "subsystems/drivetrain.toml"\n',
            "bot/main_processor/configuration/subsystems/drivetrain.toml":
                '[subsystem]\nname = "drivetrain"\n\n[motors.drive]\n'
                'type = "TalonFX"\nbus = "rio"\ncan_id = 1\n',
        }
        robot_repository = {
            "MODULE.bazel": 'module(name = "robot")\n',
            "BUILD.bazel": 'exports_files(glob(["subsystems/*.toml"]))\n',
            "robot.toml": ROBOT_WITH_ROLLER,
            "subsystems/roller.toml": ROLLER,
            "roller/BUILD": "",
        }
        for layout, files, flags, repository in (
                ("talos", talos_robot, ["--robot", "bot"], ""),
                ("robot_repository", robot_repository, [], "talos+")):
            for lang, dry_run in (("cpp", False), ("py", True)):
                with self.subTest(layout=layout, lang=lang, dry_run=dry_run), \
                        tempfile.TemporaryDirectory() as root, \
                        mock.patch.object(new_subsystem.sync_manifest,
                                          "current_repository",
                                          return_value=repository), \
                        mock.patch.dict(os.environ,
                                        BUILD_WORKSPACE_DIRECTORY=root):
                    for path, text in files.items():
                        os.makedirs(os.path.dirname(os.path.join(root, path)),
                                    exist_ok=True)
                        with open(os.path.join(root, path), "w",
                                  encoding="utf-8") as f:
                            f.write(text)
                    out = io.StringIO()
                    with contextlib.redirect_stdout(out), \
                            contextlib.redirect_stderr(out):
                        status = new_subsystem.main(
                            ["localizer", "--lang", lang, "--type",
                             "estimator", *flags]
                            + (["--dry-run"] if dry_run else []))
                    self.assertEqual(status, 0, out.getvalue())
                    self.assertIn("\nNext:\n", out.getvalue())
                    self.assertNotIn("joystick", out.getvalue())

    # REQ-DEV-01
    def test_talos_module_and_build_templates_support_custom_repo_name(self):
        # talos_module() reads sync_manifest.talos_repo_prefix() (backed by
        # _repo_mapping) and inspects BUILD_WORKSPACE_DIRECTORY/MODULE.bazel's
        # bazel_dep(name = "talos", repo_name = ...) via ast.
        with mock.patch.object(new_subsystem.sync_manifest,
                               "current_repository", return_value=""):
            self.assertEqual(new_subsystem.talos_module(), "")

        for canonical, apparent in (("talos+", "my_talos"),
                                    ("talos~", "my_talos7")):
            with self.subTest(source="repo_mapping", canonical=canonical), \
                    tempfile.TemporaryDirectory() as rf_dir:
                with open(os.path.join(rf_dir, "_repo_mapping"), "w",
                          encoding="utf-8") as f:
                    f.write(f",{apparent},{canonical}\n")
                with mock.patch.dict(os.environ, {"RUNFILES_DIR": rf_dir},
                                     clear=False), \
                        mock.patch.object(new_subsystem.sync_manifest,
                                          "current_repository",
                                          return_value=canonical):
                    self.assertEqual(new_subsystem.talos_module(""),
                                     f"@{apparent}")

        for module_text, expected in (
                ('module(name = "bot")\n'
                 'bazel_dep(name = "talos", version = "0.1.0", '
                 'repo_name = "custom_talos")\n', "@custom_talos"),
                ('module(name = "bot")\n'
                 'bazel_dep("talos", repo_name = "pos_talos")\n',
                 "@pos_talos")):
            with self.subTest(expected=expected), \
                    tempfile.TemporaryDirectory() as ws:
                with open(os.path.join(ws, "MODULE.bazel"), "w",
                          encoding="utf-8") as f:
                    f.write(module_text)
                with mock.patch.object(new_subsystem.sync_manifest,
                                       "current_repository",
                                       return_value="talos+"), \
                        mock.patch.dict(os.environ,
                                        {"BUILD_WORKSPACE_DIRECTORY": ws}):
                    self.assertEqual(new_subsystem.talos_module(), expected)

        # BUILD templates substitute @TALOS@ directly and sort deps with
        # string_list() (no TALOS_LABEL regex post-rewrite).
        self.assertFalse(hasattr(new_subsystem, "TALOS_LABEL"))
        bare_talos = re.compile(r"(?<![@\w])//talOS/")
        for lang in ("cpp", "py"):
            for kind in ("velocity", "position", "roller", "estimator"):
                with self.subTest(lang=lang, kind=kind):
                    build = new_subsystem.package_files(
                        "intake", lang, kind=kind,
                        talos="@my_talos")["BUILD"]
                    self.assertIsNone(bare_talos.search(build), build)
                    self.assertIn(
                        'load("@my_talos//talOS/build:contract.bzl"', build)
                    if lang == "cpp":
                        # @googletest < @my_talos < @rules_cc in buildifier order
                        self.assertLess(
                            build.index('"@googletest//:gtest_main"'),
                            build.index('"@my_talos//talOS/devices:testing"'))
                        self.assertLess(
                            build.index('"@my_talos//talOS/node:testing"'),
                            build.index('"@rules_cc//cc/runfiles"'))

    # REQ-DEV-02, REQ-DEV-01
    def test_standalone_python_module_declares_default_python_toolchain(self):
        # A standalone Python subsystem repository must register the default
        # Python 3.11 toolchain matching @talos's MODULE.bazel so its pip
        # wheels resolve under `bazel test //...`.
        py_module = new_subsystem.package_files(
            "arm", "py", standalone=True)["MODULE.bazel"]
        ast.parse(py_module)
        self.assertIn(
            'python = use_extension("@rules_python//python/extensions:python.bzl", "python")',
            py_module,
        )
        toolchain = re.search(r"python\.toolchain\(([^)]*)\)", py_module)
        self.assertIsNotNone(toolchain, py_module)
        self.assertRegex(toolchain.group(1), r"is_default\s*=\s*True")
        self.assertRegex(toolchain.group(1), r'python_version\s*=\s*"3\.11"')

        cpp_module = new_subsystem.package_files(
            "arm", "cpp", standalone=True)["MODULE.bazel"]
        ast.parse(cpp_module)
        self.assertNotIn("python.toolchain", cpp_module)

    # REQ-DEV-01
    def test_estimator_avoids_camera_and_chassis_fixture_collisions(self):
        # Naming an estimator after any default fixture camera or chassis
        # subsystem must pick collision-free fixture names so its own
        # /<name>/state PoseEstimate topic never collides with a camera's
        # PoseObservation topic or the chassis motor table.
        for name in ("front_camera", "back_camera", "side_camera", "chassis"):
            for lang in ("cpp", "py"):
                with self.subTest(name=name, lang=lang):
                    files = new_subsystem.package_files(
                        name, lang, kind="estimator")
                    robot = tomllib.loads(files["testdata/robot.toml"])
                    subsystems = robot["subsystems"]
                    self.assertIn(name, subsystems)
                    self.assertEqual(len(subsystems), 2, subsystems)
                    cameras = subsystems[name]["cameras"]
                    self.assertEqual(len(set(cameras)), 2, cameras)
                    self.assertNotIn(name, cameras)
                    chassis_names = [k for k in subsystems if k != name]
                    self.assertEqual(len(chassis_names), 1, subsystems)
                    self.assertNotEqual(chassis_names[0], name)

                    test_file = ("node_test.cc" if lang == "cpp"
                                 else "node_test.py")
                    test_text = files[test_file]
                    self.assertNotIn(f'Observe("{name}"', test_text)
                    self.assertNotIn(f'self.observe("{name}"', test_text)
                    self.assertNotIn(f"[subsystems.{name}.motors.", test_text)
                    for cam in cameras:
                        self.assertIn(f'"{cam}"', test_text)


if __name__ == "__main__":
    unittest.main()
