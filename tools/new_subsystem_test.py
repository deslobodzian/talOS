"""Unit tests for //tools:new_subsystem."""

import ast
import collections
import contextlib
import io
import os
import posixpath
import re
import tempfile
import textwrap
import tomllib
import unittest
from unittest import mock

from python.runfiles import runfiles

from tools import new_subsystem
from tools.scaffold.roller_wire_sim_test import RollerAndWireSimTest  # noqa: F401
from tools.test_support import run_cli, write_tree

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

ROBOT_WITH_ROLLER = ('[robot]\nname = "robot_repo"\n\n[[subsystems]]\n'
                     'name = "roller"\npath = "subsystems/roller.toml"\n')
ROLLER = '[subsystem]\nname = "roller"\nnode = "//roller:node"\n'

STANDALONE_ROBOT_TOML = (
    '[robot]\nname = "my_robot"\nperiod_us = 20000\n'
    'command_timeout_us = 100000\n'
    'hardware_node = "@talos//talOS/bridge:hardware_node"\n'
    'sim_gateway = "@talos//talOS/simulation:sim_gateway"\n\n'
    '[[subsystems]]\nname = "teleop"\npath = "subsystems/teleop.toml"\n'
)
STANDALONE_TELEOP_TOML = (
    '[subsystem]\nname = "teleop"\n'
    'node = "@talos//talOS/teleop:node"\nperiod_us = 20000\n'
)


def manifest_text(root, config):
    """The text of `config`'s manifest under `root`."""
    path = new_subsystem.sync_manifest.manifest_path(config)
    with open(os.path.join(root, path), encoding="utf-8") as f:
        return f.read()


def _rel_writes(root, writes):
    return {
        os.path.relpath(path, root).replace(os.sep, "/"): content
        for path, _, content in writes
    }


def _snapshot(directory):
    tree = {}
    for current, _, names in os.walk(directory):
        for f in names:
            path = os.path.join(current, f)
            with open(path, "rb") as stream:
                tree[path] = stream.read()
    return tree


def _write_talos_checkout(directory, name="talos", *, include_version=True):
    files = {"MODULE.bazel": f'module(name = "{name}")\n',
             "talos.bazelrc": f"# {name}\n"}
    if include_version:
        files[".bazelversion"] = "8.4.2\n"
    write_tree(directory, files)


def _bot_files(robot="bot", subsystems=(("shooter", '[subsystem]\nname = "shooter"\n'),),
               extra=None, robot_header=None):
    cfg = f"{robot}/main_processor/configuration"
    header = robot_header or f'[robot]\nname = "{robot}"\n'
    entries = "".join(
        f'\n[[subsystems]]\nname = "{name}"\npath = "subsystems/{name}.toml"\n'
        for name, _ in subsystems)
    files = {f"{cfg}/BUILD": "", f"{cfg}/robot.toml": header + entries}
    for name, body in subsystems:
        files[f"{cfg}/subsystems/{name}.toml"] = body
    if extra:
        files.update(extra)
    return files


class NewSubsystemTest(unittest.TestCase):
    def _run_main(self, root, argv, *, repository=None, script_file=None):
        out = io.StringIO()
        stack = contextlib.ExitStack()
        with stack:
            stack.enter_context(
                mock.patch.dict(os.environ, BUILD_WORKSPACE_DIRECTORY=root))
            if repository is not None:
                stack.enter_context(mock.patch.object(
                    new_subsystem.sync_manifest, "current_repository",
                    return_value=repository))
            if script_file is not None:
                stack.enter_context(
                    mock.patch.object(new_subsystem, "__file__", script_file))
            stack.enter_context(contextlib.redirect_stdout(out))
            stack.enter_context(contextlib.redirect_stderr(out))
            status = new_subsystem.main(list(argv))
        return status, out.getvalue()

    def test_check_name_accepts_valid_names_and_rejects_invalid_ones(self):
        for ok in ("wrist", "climber_arm_2", "a" * 16):
            self.assertIsNone(new_subsystem.check_name(ok), ok)
        for bad in ("", "Wrist", "1wrist", "wrist-arm", "wrist__arm", "wrist_",
                    "tgt", "drive", "wrist_out", "hw", "class", "sys",
                    "python", "node", "a" * 17):
            with self.subTest(name=bad):
                self.assertIsNotNone(new_subsystem.check_name(bad))

    # REQ-DEV-01: a member the launcher adds itself cannot name a subsystem.
    def test_check_name_refuses_members_the_launcher_adds(self):
        for name in ("hardware_node", "sim_gateway", "studio_bridge"):
            with self.subTest(name=name):
                problem = new_subsystem.check_name(name)
                self.assertIsNotNone(problem)
                self.assertIn("the launcher adds", problem)

    def test_check_name_uses_the_rules_of_names_h(self):
        with open(os.path.join("talOS", "introspection", "names.h"),
                  encoding="utf-8") as f:
            header = f.read()

        number = lambda c: int(re.search(rf"\b{c} = (\d+);", header).group(1))
        strings = lambda a: re.findall(
            r'"([^"]*)"',
            re.search(rf"\b{a}\[\] = \{{(.*?)\}};", header, re.DOTALL).group(1))

        self.assertEqual(number("kMaxSegmentBytes"), new_subsystem.MAX_SEGMENT_BYTES)
        self.assertEqual(number("kMaxTopicBytes"), new_subsystem.MAX_TOPIC_BYTES)
        self.assertEqual(set(strings("kReservedOwners")), new_subsystem.RESERVED_OWNERS)
        pairs = strings("kAbbreviations")
        self.assertEqual(dict(zip(pairs[::2], pairs[1::2])), new_subsystem.ABBREVIATIONS)
        self.assertEqual(set(strings("kDirectionSuffixes")),
                         set(new_subsystem.DIRECTION_SUFFIXES))

    # REQ-DEV-01: check_node_name agrees with names.h's CheckNodeName.
    def test_check_node_name_agrees_with_names_h(self):
        n = new_subsystem
        probes = ["wrist", "climber_arm_2", "", "Wrist", "wRist", "1wrist",
                  "_wrist", "wrist-arm", "wrist arm", "wrist__arm", "wrist_",
                  "a" * n.MAX_SEGMENT_BYTES, "a" * (n.MAX_SEGMENT_BYTES + 1),
                  "a" * 17, "wrist_inner", "z9", "a_b_c"]
        probes += list(n.ABBREVIATIONS) + [a + "s" for a in n.ABBREVIATIONS]
        probes += list(n.RESERVED_OWNERS) + [o + "_x" for o in n.RESERVED_OWNERS]
        for suffix in n.DIRECTION_SUFFIXES:
            probes += [suffix, suffix[1:], "wrist" + suffix, "wrist" + suffix + "x"]
        probes += list(n.LAUNCHER_MEMBERS) + list(n.PACKAGE_TARGETS)
        proc = run_cli([os.environ["NODE_NAME_VERDICTS"]],
                       input="\n".join(probes) + "\n")
        self.assertEqual(proc.returncode, 0, proc.stderr)
        verdicts = proc.stdout.splitlines()
        self.assertEqual(len(verdicts), len(probes))
        for name, verdict in zip(probes, verdicts):
            with self.subTest(name=name):
                self.assertEqual(n.check_node_name(name) or "ok", verdict)

    # REQ-DEV-01: the names check_name refuses as launcher members match roster.h.
    def test_launcher_members_are_the_roster_names(self):
        with open(os.path.join("talOS", "introspection", "names.h"), encoding="utf-8") as f:
            names = f.read()
        with open(os.path.join("talOS", "launcher", "roster.h"), encoding="utf-8") as f:
            roster = f.read()
        value = lambda text, c: re.search(rf'\b{c} =\s*"([^"]*)";', text).group(1)
        self.assertEqual(set(new_subsystem.LAUNCHER_MEMBERS), {
            value(names, "kHardwareBridgeNode"),
            value(roster, "kSimGatewayName"),
            value(roster, "kStudioBridgeName"),
        })

    # REQ-DEV-01
    def test_subsystem_file_keys_are_the_keys_of_config_parser_h(self):
        with open(os.path.join("talOS", "configuration", "config_parser.h"),
                  encoding="utf-8") as f:
            header = f.read()
        strings = lambda pat: re.findall(
            r'"([^"]*)"', re.search(pat, header, re.DOTALL).group(1))
        framework = strings(r"\bkFrameworkSubsystemKeys\[\] = \{(.*?)\};")
        pairs = strings(r"\bkSections\[\] = \{(.*?)\};")
        robot = strings(r"\bkRobotConfigSections\[\] = \{(.*?)\};")
        self.assertTrue(framework and pairs and robot)
        self.assertEqual(new_subsystem.SUBSYSTEM_FILE_KEYS,
                         {"subsystem", *framework, *pairs[::2], *robot})

    # REQ-DEV-01
    def test_motor_limit_ceilings_comment_states_the_gateways_ceilings(self):
        with open(os.path.join("talOS", "hardware", "config.h"), encoding="utf-8") as f:
            header = f.read()
        ceiling = lambda name: float(re.search(rf"\b{name} = ([0-9.]+);", header).group(1))
        stated = {k: float(v) for k, v in re.findall(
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
            write_tree(root, _bot_files(
                robot="custom-bot",
                robot_header='[robot]\nname = "custom"\n',
                subsystems=(("shooter",
                             '[subsystem]\nname = "shooter"\n'
                             'node = "//custom-bot/main_processor/shooter:node"\n'
                             "[motors.flywheel]\ncan_id = 1\n"),),
                extra={
                    "custom-bot/main_processor/configuration/BUILD":
                        'exports_files(glob(["subsystems/*.toml"]))\n',
                    "custom-bot/main_processor/practice/BUILD": "",
                    "custom-bot/main_processor/practice/robot.toml":
                        'include = "../configuration/robot.toml"\n'
                        "[robot]\nrequire_target_coverage = true\n",
                    "custom-bot/main_processor/practice/robot_manifest.bzl": "",
                    "custom-bot/main_processor/other/BUILD": "",
                    "custom-bot/main_processor/other/robot.toml":
                        '[subsystems.x]\nnode = "//x:node"\n',
                    "custom-bot/main_processor/other/robot_manifest.bzl": "",
                },
            ))
            writes, can_id = new_subsystem.plan(root, "custom-bot", "wrist", "cpp")
            self.assertEqual(can_id, 2)
            by_rel = _rel_writes(root, writes)
            self.assertIn("custom-bot/main_processor/wrist/BUILD", by_rel)
            build = by_rel["custom-bot/main_processor/wrist/BUILD"]
            self.assertIn('"state": "/wrist/state"', build)
            self.assertNotIn("target", build.split("topics = {")[1].split("}")[0])
            subsystem = by_rel["custom-bot/main_processor/configuration/subsystems/wrist.toml"]
            self.assertEqual(tomllib.loads(subsystem)["targets"],
                             {"teleop": [], "autonomous": [], "test": []})
            self.assertNotIn("arbitrat", subsystem)
            self.assertIn("can_id = 2", subsystem)
            self.assertIn(
                '[[subsystems]]\nname = "wrist"\npath = "subsystems/wrist.toml"\n',
                by_rel["custom-bot/main_processor/configuration/robot.toml"])
            self.assertNotIn("custom-bot/main_processor/BUILD", by_rel)
            self.assertNotIn("custom-bot/main_processor/configuration/BUILD", by_rel)
            manifest = by_rel["custom-bot/main_processor/configuration/robot_manifest.bzl"]
            self.assertIn('    "//custom-bot/main_processor/wrist:node",\n', manifest)
            self.assertIn('    "//custom-bot/main_processor/shooter:node",\n', manifest)
            self.assertIn(
                '    "//custom-bot/main_processor/configuration:subsystems/wrist.toml",\n',
                manifest)
            cfg = os.path.join(root, "custom-bot", "main_processor", "configuration")
            self.assertIn((os.path.join(cfg, "robot_manifest.bzl"), None, manifest), writes)
            practice = "custom-bot/main_processor/practice/robot_manifest.bzl"
            self.assertEqual(
                sorted(p for p in by_rel if p.endswith(".bzl")),
                ["custom-bot/main_processor/configuration/robot_manifest.bzl", practice])
            self.assertIn('    "//custom-bot/main_processor/wrist:node",\n', by_rel[practice])

    # REQ-DEV-01
    def test_each_mechanism_gets_its_own_teleop_button(self):
        with tempfile.TemporaryDirectory() as root:
            sim_rel = "bot/main_processor/configuration/robot_sim.toml"
            write_tree(root, _bot_files(
                subsystems=(("teleop",
                             '[subsystem]\nname = "teleop"\n'
                             'node = "//talOS/teleop:node"\n'),),
                extra={
                    sim_rel: new_subsystem.fill(new_subsystem.SIM_CONFIG_HEADER, CONFIG=sim_rel),
                    "bot/main_processor/configuration/robot_sim_manifest.bzl": "",
                },
            ))

            def scaffold(name, *args):
                status, out = self._run_main(root, [name, "--robot", "bot", *args])
                self.assertEqual(status, 0, out)
                return out

            def button(steps):
                (bound,) = re.findall(r"^ +button = (\d+)$", steps, re.M)
                (mask,) = re.findall(r"\|3:axes=0;buttons=(\d+);", steps)
                self.assertEqual(int(mask), 1 << (int(bound) - 1), steps)
                return int(bound)

            first = scaffold("wrist", "--lang", "py")
            block = first.split("gains zero:\n")[1].split("  Then")[0]
            with open(os.path.join(root, sim_rel), "a", encoding="utf-8") as f:
                f.write(textwrap.dedent(block))
            second = scaffold("arm", "--lang", "cpp", "--type", "position")
            third = scaffold("roller", "--lang", "py")
            buttons = [button(steps) for steps in (first, second, third)]
            self.assertEqual(len(set(buttons)), 3, buttons)

    # REQ-DEV-01
    def test_next_creates_a_missing_simulation_config_that_resolves(self):
        with tempfile.TemporaryDirectory() as root:
            write_tree(root, _bot_files(
                subsystems=(("teleop",
                             '[subsystem]\nname = "teleop"\n'
                             'node = "//talOS/teleop:node"\n'),),
            ))
            status, steps = self._run_main(root, ["wrist", "--robot", "bot", "--lang", "py"])
            self.assertEqual(status, 0, steps)
            (created,) = re.findall(r"To see it move in simulation, create (\S+),", steps)
            self.assertFalse(os.path.exists(os.path.join(root, created)))
            text = steps.split("gains zero:\n")[1].split("\n  and generate its manifest")[0]
            write_tree(root, {created: textwrap.dedent(text) + "\n"})
            (sync,) = re.findall(r"bazel run //tools:sync_manifest -- (\S+)$", steps, re.M)
            self.assertEqual(sync, created)
            new_subsystem.sync_manifest.write(root, sync)
            self.assertEqual(new_subsystem.sync_manifest.check(root, created), "", steps)
            subsystems, _ = new_subsystem.sync_manifest.effective(root, created)
            self.assertLessEqual({"teleop", "wrist"}, set(subsystems))
            self.assertIn(f"--config $PWD/{created} --describe-only", steps)

    # REQ-DEV-01
    def test_talos_names_its_robots_when_none_is_given(self):
        with tempfile.TemporaryDirectory() as root:
            write_tree(root, {
                "my_robot/main_processor/configuration/robot.toml": '[robot]\nname = "my_robot"\n',
                "bench/main_processor/configuration/robot.toml": '[robot]\nname = "bench"\n',
            })
            os.makedirs(os.path.join(root, "examples", "main_processor"))
            before = _snapshot(root)
            status, out = self._run_main(root, ["wrist", "--lang", "py"])
            self.assertEqual(status, 1, out)
            self.assertIn("--robot", out)
            self.assertIn("bench, my_robot", out)
            self.assertEqual(_snapshot(root), before)

    def test_plan_sees_inherited_subsystems_and_can_ids(self):
        files = {
            "bot/main_processor/configuration/BUILD": "",
            "bot/main_processor/configuration/robot.toml": 'include = "base.toml"\n',
            "bot/main_processor/configuration/base.toml":
                '[[subsystems]]\nname = "shooter"\npath = "mech/shooter.toml"\n'
                'defaults = "../../shared/shooter_defaults.toml"\n\n'
                '[[subsystems]]\nname = "feeder"\npath = "mech/feeder.toml"\n',
            "bot/main_processor/configuration/mech/shooter.toml": '[subsystem]\nname = "shooter"\n',
            "bot/main_processor/configuration/mech/feeder.toml":
                '[subsystem]\nname = "feeder"\nnode = "//f:node"\n[motors.feed]\ncan_id = 2\n',
            "bot/shared/BUILD": "",
            "bot/shared/shooter_defaults.toml":
                '[subsystem]\nname = "shooter"\nnode = "//s:node"\n[motors.flywheel]\ncan_id = 1\n',
        }
        with tempfile.TemporaryDirectory() as root:
            write_tree(root, files)
            _, can_id = new_subsystem.plan(root, "bot", "wrist", "py")
            self.assertEqual(can_id, 3)
            for inherited in ("shooter", "feeder"):
                with self.assertRaises(new_subsystem.Refused):
                    new_subsystem.plan(root, "bot", inherited, "py")

    def test_plan_homes_a_position_mechanism_and_confines_its_travel(self):
        shooter = ('[subsystem]\nname = "shooter"\n'
                   "[digital_inputs.beam]\ndio = 0\n"
                   "[encoders.angle]\ndio_a = 1\ndio_b = 3\n")
        for lang in ("cpp", "py"):
            with self.subTest(lang=lang), tempfile.TemporaryDirectory() as root:
                write_tree(root, _bot_files(subsystems=(("shooter", shooter),)))
                writes, _ = new_subsystem.plan(root, "bot", "wrist", lang, kind="position")
                subsystem = tomllib.loads(_rel_writes(root, writes)[
                    "bot/main_processor/configuration/subsystems/wrist.toml"])
                motor = subsystem["motors"]["wrist"]
                params = subsystem["wrist"]
                self.assertEqual(params["homing"], "limit_switch")
                self.assertIn(params["limit_switch"], subsystem["digital_inputs"])
                self.assertEqual(params["min_rot"], 0)
                travel = params["max_rot"] - params["min_rot"]
                self.assertLessEqual(abs(params["homing_v"]), motor["max_voltage"] / 2)
                self.assertEqual(motor["position_frame"], "rezero")
                self.assertIs(motor["soft_limits"], False)
                self.assertGreater(travel, 0)
                self.assertLess(travel, params["tolerance_rot"])
                self.assertLess(params["homing_v"], 0)
                for key in ("homing_timeout_us", "homing_stall_rps",
                            "homing_stall_us", "home_margin_rot"):
                    self.assertGreater(params[key], 0, key)
                self.assertEqual(subsystem["digital_inputs"]["wrist_home"]["dio"], 2)

    # REQ-DEV-01: the home switch's channel skips taken DIO and MXP PWM pins.
    def test_plan_picks_a_dio_channel_config_load_accepts(self):
        def plan_position(devices):
            with tempfile.TemporaryDirectory() as root:
                write_tree(root, _bot_files(
                    subsystems=(("shooter", '[subsystem]\nname = "shooter"\n' + devices),)))
                writes, _ = new_subsystem.plan(root, "bot", "wrist", "py", kind="position")
                subsystem = tomllib.loads(_rel_writes(root, writes)[
                    "bot/main_processor/configuration/subsystems/wrist.toml"])
                return subsystem["digital_inputs"]["wrist_home"]["dio"]

        def taken(last):
            dio = list(range(last + 1))
            text = "".join(f"[digital_inputs.b{pin}]\ndio = {pin}\n" for pin in dio[:7])
            pairs = dio[7:15]
            text += "".join(f"[encoders.e{a}]\ndio_a = {a}\ndio_b = {b}\n"
                            for a, b in zip(pairs[::2], pairs[1::2]))
            return text + "".join(f"[digital_outputs.d{pin}]\ndio = {pin}\n"
                                  for pin in dio[15:])

        self.assertEqual(plan_position(
            taken(17) + "[pwm_outputs.light]\nchannel = 14\n[pwm_outputs.fan]\nchannel = 5\n"), 19)
        self.assertEqual(plan_position(
            taken(8) + "[digital_outputs.d9]\ndio = 9\n[pwm_outputs.light]\nchannel = 10\n"), 11)
        self.assertEqual(new_subsystem.free_dio_channel(set(range(30))), 30)
        self.assertIsNone(new_subsystem.free_dio_channel(set(range(31))))

    def test_position_name_cannot_shadow_a_subsystem_file_key(self):
        for name in ("targets", "motor", "subsystem"):
            for lang in ("cpp", "py"):
                with self.subTest(name=name, lang=lang):
                    self.assertIsNotNone(new_subsystem.check_kind(name, lang, "position"))
        self.assertIsNone(new_subsystem.check_kind("wrist", "py", "position"))
        self.assertIsNone(new_subsystem.check_kind("targets", "py", "velocity"))

    def test_test_robot_has_a_neighbor_even_for_a_subsystem_so_named(self):
        for lang in ("cpp", "py"):
            for kind in ("velocity", "position", "roller"):
                with self.subTest(lang=lang, kind=kind):
                    files = new_subsystem.package_files("neighbor", lang, kind=kind)
                    subsystems = tomllib.loads(files["testdata/robot.toml"])["subsystems"]
                    names = ([entry["name"] for entry in subsystems]
                             if lang == "cpp" else list(subsystems))
                    self.assertEqual(len(set(names)), 2, names)
                    self.assertIn("neighbor", names)

    def test_generated_packages_match_the_built_golden_packages(self):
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
                        on_disk[os.path.relpath(path, golden).replace(os.sep, "/")] = text.read()
            generated = new_subsystem.package_files(name, lang, kind=kind, raw=raw)
            generated["BUILD"] += GOLDEN_FILEGROUP
            with self.subTest(name):
                self.assertEqual(sorted(on_disk), sorted(generated))
                for path, content in generated.items():
                    self.assertEqual(
                        on_disk[path], content,
                        f"{golden}/{path} differs from new_subsystem.package_files("
                        f"{name!r}, {lang!r}, kind={kind!r}, raw={raw!r})")

    # REQ-DEV-01
    def test_raw_position_node_is_the_students_own_code(self):
        for lang in ("cpp", "py"):
            with self.subTest(lang=lang), tempfile.TemporaryDirectory() as root:
                write_tree(root, _bot_files())
                writes, _ = new_subsystem.plan(root, "bot", "arm", lang,
                                               kind="position", raw=True)
                by_rel = _rel_writes(root, writes)
                for path, content in by_rel.items():
                    if path.startswith("bot/main_processor/arm/"):
                        for library in ("talOS/mechanisms", "talos.mechanisms",
                                        "PositionMechanism"):
                            self.assertNotIn(library, content, path)
                subsystem = tomllib.loads(by_rel[
                    "bot/main_processor/configuration/subsystems/arm.toml"])
                self.assertNotIn("arm", subsystem)
                self.assertIn("arm_home", subsystem["digital_inputs"])
                self.assertEqual(subsystem["motors"]["arm"]["position_frame"], "rezero")
                defaults = tomllib.loads(new_subsystem.package_files(
                    "arm", lang, standalone=True, kind="position",
                    raw=True)["defaults.toml"])
                self.assertNotIn("arm", defaults)
        for kind in ("velocity", "estimator"):
            with self.subTest(kind=kind), \
                    contextlib.redirect_stderr(io.StringIO()) as err, \
                    self.assertRaises(SystemExit) as exit_:
                new_subsystem.main(["arm", "--lang", "cpp", "--type", kind, "--raw"])
            self.assertEqual(exit_.exception.code, 2)
            self.assertIn("--raw", err.getvalue())

    # REQ-DEV-01
    def test_scaffolds_into_a_robot_repository_that_depends_on_talos(self):
        node = lambda name, label: (
            f'[subsystem]\nname = "{name}"\nnode = "{label}"\nperiod_us = 20000\n')
        robot = lambda entries, coverage=False: (
            '[robot]\nname = "robot_repo"\n'
            + ("require_target_coverage = true\n" if coverage else "")
            + "".join(f'\n[[subsystems]]\nname = "{n}"\npath = "subsystems/{n}.toml"\n'
                      for n in entries))

        fixture = {
            "MODULE.bazel": 'module(name = "robot")\n',
            "BUILD.bazel": 'exports_files(glob(["subsystems/*.toml"]))\n',
            "robot.toml": robot(["teleop", "roller"]),
            "subsystems/teleop.toml": node("teleop", "@talos//talOS/teleop:node"),
            "subsystems/roller.toml": node("roller", "//roller:node") + "[motors.roller_motor]\ncan_id = 1\n",
            "roller/BUILD": "",
        }
        configuration = "main_processor/configuration"
        real = {
            "MODULE.bazel": 'module(name = "robot_2026")\n',
            "BUILD.bazel": "",
            f"{configuration}/BUILD": 'exports_files(glob(["*.toml", "subsystems/*.toml"]))\n',
            f"{configuration}/robot.toml": robot(["teleop", "shooter"], coverage=True),
            f"{configuration}/robot_field.toml": 'include = "robot.toml"\n',
            f"{configuration}/subsystems/teleop.toml": node("teleop", "@talos//talOS/teleop:node"),
            f"{configuration}/subsystems/shooter.toml": node("shooter", "//main_processor/shooter:node"),
            "main_processor/shooter/BUILD": "",
        }
        submodule = {
            "talos/MODULE.bazel": 'module(name = "talos")\n',
            "talos/BUILD": "",
            "talos/robot.toml": 'include = "missing.toml"\n',
            "talos/robot_manifest.bzl": "",
        }
        talos_label = re.compile(r"(?<![@\w])//talOS/")
        for layout, files, packages, configs, scaffolds in (
                ("robot_repo", fixture, "", ["robot.toml"], [("intake", "cpp"), ("arm", "py")]),
                ("2026", real, "main_processor",
                 [f"{configuration}/robot.toml", f"{configuration}/robot_field.toml"],
                 [("climber", "py")])):
            with self.subTest(layout=layout), tempfile.TemporaryDirectory() as root, \
                    mock.patch.object(new_subsystem.sync_manifest,
                                      "current_repository", return_value="talos+"):
                write_tree(root, {**files, **submodule})
                for config in configs:
                    new_subsystem.sync_manifest.write(root, config)
                for name, lang in scaffolds:
                    status, out = self._run_main(root, [name, "--lang", lang])
                    self.assertEqual(status, 0, out)
                    package = posixpath.join(packages, name)
                    self.assertTrue(os.path.isfile(os.path.join(
                        root, package, "node_test.cc" if lang == "cpp" else "node_test.py")), out)
                    sub_rel = posixpath.join(
                        posixpath.dirname(configs[0]), "subsystems", f"{name}.toml")
                    written = {}
                    for path in (posixpath.join(package, "BUILD"), sub_rel):
                        with open(os.path.join(root, path), encoding="utf-8") as f:
                            written[path] = f.read()
                    for path, text in written.items():
                        self.assertIsNone(talos_label.search(text), path)
                    self.assertIn('load("@talos//talOS/build:contract.bzl"',
                                  written[posixpath.join(package, "BUILD")])
                    subsystem = tomllib.loads(written[sub_rel])
                    self.assertEqual(subsystem["subsystem"]["node"], f"//{package}:node")
                    if layout == "2026":
                        self.assertEqual(subsystem.get("targets"),
                                         {"teleop": [], "autonomous": [], "test": []})
                    else:
                        self.assertNotIn("targets", subsystem)
                    with open(os.path.join(root, configs[0]), "rb") as f:
                        entries = tomllib.load(f)["subsystems"]
                    self.assertIn({"name": name, "path": f"subsystems/{name}.toml"}, entries)
                    for config in configs:
                        self.assertEqual(new_subsystem.sync_manifest.check(root, config), "", config)
                        manifest = manifest_text(root, config)
                        self.assertEqual(manifest, new_subsystem.sync_manifest.generate(root, config))
                        self.assertIn(f'    "//{package}:node",\n', manifest)
                sim = posixpath.join(posixpath.dirname(configs[0]), "robot_sim.toml")
                self.assertEqual(new_subsystem.sync_manifest.check(root, sim), "", sim)
                with open(os.path.join(root, "talos", "robot_manifest.bzl"), encoding="utf-8") as f:
                    self.assertEqual(f.read(), "")

    # REQ-DEV-01
    def test_robot_repository_paths_stay_in_the_repository(self):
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
        for flag, value in (
                ("--config", "{outside}/robot.toml"),
                ("--config", "../outside/robot.toml"),
                ("--config", "talos/bot/robot.toml"),
                ("--package-dir", "{outside}"),
                ("--package-dir", "../outside"),
                ("--package-dir", "talos/bot")):
            with self.subTest(flag=flag, value=value), tempfile.TemporaryDirectory() as top:
                root = os.path.join(top, "robot")
                outside = os.path.join(top, "outside")
                write_tree(top, {
                    **{f"robot/{p}": t for p, t in files.items()},
                    "outside/robot.toml": ROBOT_WITH_ROLLER,
                    "outside/subsystems/roller.toml": ROLLER,
                    "outside/BUILD": "",
                })
                before = _snapshot(top)
                status, out = self._run_main(
                    root, ["feeder", "--lang", "py", flag, value.format(outside=outside)],
                    repository="talos+")
                self.assertNotEqual(status, 0, out)
                self.assertIn(flag, out)
                self.assertEqual(_snapshot(top), before, out)

    # REQ-DEV-01
    def test_standalone_from_a_robot_repository_builds_against_talos(self):
        for case in ("checkout", "fetched", "cached", "override"):
            with self.subTest(case=case), tempfile.TemporaryDirectory() as top:
                talos = {
                    "checkout": os.path.join(top, "robot", "talos"),
                    "fetched": os.path.join(top, "base", "external", "talos+"),
                    "cached": os.path.join(top, "cache", "repos", "v1", "contents", "ab12", "cd34"),
                    "override": os.path.join(top, "robot", "talos"),
                }[case]
                os.makedirs(os.path.join(top, "base", "execroot"))
                script_root = talos
                if case in ("cached", "override"):
                    script_root = os.path.join(top, "base", "external", "talos+")
                    os.makedirs(talos)
                    os.makedirs(os.path.dirname(script_root))
                    os.symlink(talos, script_root)
                if case == "cached":
                    write_tree(top, {"cache/repos/v1/contents/gc_lock": ""})
                _write_talos_checkout(talos, "talos")
                _write_talos_checkout(os.path.join(top, "robot"), "robot")
                script = os.path.join(script_root, "tools", "new_subsystem.py")
                write_tree(script_root, {"tools/new_subsystem.py": ""})
                target = os.path.join(top, "arm")
                status, out = self._run_main(
                    os.path.join(top, "robot"),
                    ["arm", "--lang", "py", "--standalone", "../arm"],
                    repository="talos+", script_file=script)
                if case in ("fetched", "cached"):
                    self.assertNotEqual(status, 0, out)
                    self.assertFalse(os.path.exists(target), out)
                    continue
                self.assertEqual(status, 0, out)
                with open(os.path.join(target, "MODULE.bazel"), encoding="utf-8") as f:
                    (path,) = re.findall(r'module_name = "talos",\n\s*path = "([^"]*)"', f.read())
                self.assertEqual(os.path.realpath(os.path.join(target, path)),
                                 os.path.realpath(talos))
                with open(os.path.join(target, ".bazelrc"), encoding="utf-8") as f:
                    (imported,) = re.findall(r"^import (\S+)$", f.read(), re.MULTILINE)
                imported = imported.replace("%workspace%", target)
                with open(imported, encoding="utf-8") as f:
                    self.assertEqual(f.read(), "# talos\n", imported)

    # REQ-DEV-02
    def test_standalone_refuses_a_checkout_without_a_bazel_version(self):
        with tempfile.TemporaryDirectory() as top:
            talos = os.path.join(top, "talos")
            _write_talos_checkout(talos, include_version=False)
            with self.assertRaisesRegex(new_subsystem.Refused, r"\.bazelversion"):
                new_subsystem.plan_standalone(os.path.join(top, "arm"), "arm", "py", talos)

    # REQ-DEV-02
    def test_standalone_refuses_symlinks_non_dirs_and_paths_inside_talos(self):
        with tempfile.TemporaryDirectory() as top:
            talos = os.path.join(top, "talos")
            _write_talos_checkout(talos)
            write_tree(top, {"regular_file": "not a dir\n"})
            regular_file = os.path.join(top, "regular_file")
            dangling = os.path.join(top, "dangling")
            os.symlink(os.path.join(top, "missing"), dangling)
            empty_dir = os.path.join(top, "empty_dir")
            os.makedirs(empty_dir)
            dir_link = os.path.join(top, "dir_link")
            os.symlink(empty_dir, dir_link)

            for label, target in (
                ("regular_file", regular_file),
                ("dangling_symlink", dangling),
                ("dir_symlink", dir_link),
                ("dir_symlink_slash", dir_link + os.sep),
                ("talos_root", talos),
                ("inside_talos", os.path.join(talos, "sub", "arm")),
            ):
                with self.subTest(case=label):
                    with self.assertRaises(new_subsystem.Refused):
                        new_subsystem.plan_standalone(target, "arm", "py", talos)

            self.assertTrue(new_subsystem.plan_standalone(empty_dir, "arm", "py", talos))
            self.assertTrue(new_subsystem.plan_standalone(
                os.path.join(dir_link, "arm"), "arm", "py", talos))

    # REQ-DEV-02
    def test_standalone_matches_wrist_repo_and_exports_module_and_defaults(self):
        r = runfiles.Create()
        repo_root = os.path.dirname(r.Rlocation("_main/talos.bazelrc"))
        wrist_dir = os.path.dirname(r.Rlocation("wrist/MODULE.bazel"))
        read_file = lambda path: open(path, encoding="utf-8").read()

        with tempfile.TemporaryDirectory() as tmp:
            target = os.path.join(tmp, "wrist_repo")
            generated = _rel_writes(
                target, new_subsystem.plan_standalone(target, "wrist", "cpp", repo_root))
            talos_rel = os.path.relpath(
                os.path.realpath(repo_root), os.path.realpath(target)).replace(os.sep, "/")

            self.assertEqual(
                sorted(generated),
                sorted(re.findall(r'^        "([^"]+)",$', WRIST_FILEGROUP, re.MULTILINE)))
            for rel_path in sorted(set(generated) - {"MODULE.bazel", ".bazelrc", "BUILD"}):
                with self.subTest(golden=rel_path):
                    self.assertEqual(generated[rel_path],
                                     read_file(os.path.join(wrist_dir, rel_path)))
            self.assertEqual(
                generated["MODULE.bazel"].replace(f'path = "{talos_rel}"', 'path = "../.."'),
                read_file(os.path.join(wrist_dir, "MODULE.bazel")))
            self.assertEqual(
                generated[".bazelrc"].replace(
                    f"import %workspace%/{talos_rel}/talos.bazelrc",
                    "import %workspace%/../../talos.bazelrc"),
                read_file(os.path.join(wrist_dir, ".bazelrc")))
            wrist_build = read_file(os.path.join(wrist_dir, "BUILD"))
            self.assertTrue(wrist_build.endswith(WRIST_FILEGROUP))
            wrist_build_norm = wrist_build[:-len(WRIST_FILEGROUP)].replace(
                "    # Run from the consuming workspace too "
                "(//examples/external_subsystem).\n"
                '    visibility = ["//visibility:public"],\n', "")
            self.assertEqual(generated["BUILD"], wrist_build_norm)

        for lang, node_rule, expected_deps in (
                ("cpp", "talos_cc_node", {"talos", "rules_cc", "googletest"}),
                ("py", "talos_py_node", {"talos", "rules_python"})):
            with self.subTest(lang=lang), tempfile.TemporaryDirectory() as tmp:
                target = os.path.join(tmp, "arm_repo")
                by_rel = _rel_writes(
                    target, new_subsystem.plan_standalone(target, "arm", lang, repo_root))
                defaults = tomllib.loads(by_rel["defaults.toml"])
                self.assertEqual(defaults["subsystem"]["name"], "arm")
                self.assertEqual(defaults["subsystem"]["node"], "@arm//:node")

                mod_tree = ast.parse(by_rel["MODULE.bazel"], filename="MODULE.bazel")
                module_names, dep_names, override_paths = [], set(), {}
                for stmt in mod_tree.body:
                    if not (isinstance(stmt, ast.Expr) and isinstance(stmt.value, ast.Call)
                            and isinstance(stmt.value.func, ast.Name)):
                        continue
                    call = stmt.value
                    kwargs = {kw.arg: kw.value.value for kw in call.keywords
                              if isinstance(kw.value, ast.Constant) and isinstance(kw.value.value, str)}
                    if call.func.id == "module":
                        module_names.append(kwargs.get("name"))
                    elif call.func.id == "bazel_dep":
                        dep_names.add(kwargs.get("name"))
                    elif call.func.id == "local_path_override":
                        override_paths[kwargs.get("module_name")] = kwargs.get("path")
                self.assertEqual(module_names, ["arm"])
                self.assertEqual(dep_names, expected_deps)
                self.assertIn("talos", override_paths)
                self.assertEqual(
                    os.path.realpath(os.path.join(target, override_paths["talos"])),
                    os.path.realpath(repo_root))

                build_tree = ast.parse(by_rel["BUILD"], filename="BUILD")
                exported, node_calls = [], []
                for stmt in build_tree.body:
                    if not (isinstance(stmt, ast.Expr) and isinstance(stmt.value, ast.Call)
                            and isinstance(stmt.value.func, ast.Name)):
                        continue
                    call = stmt.value
                    if call.func.id == "exports_files" and call.args and isinstance(call.args[0], ast.List):
                        exported.extend(e.value for e in call.args[0].elts
                                        if isinstance(e, ast.Constant) and isinstance(e.value, str))
                    elif call.func.id == node_rule:
                        node_calls.append(call)
                self.assertIn("defaults.toml", exported)
                self.assertEqual(len(node_calls), 1)
                node_kwargs = {kw.arg: kw.value for kw in node_calls[0].keywords}
                self.assertEqual(node_kwargs["name"].value, "node")
                if "visibility" in node_kwargs:
                    vis = [e.value for e in node_kwargs["visibility"].elts
                           if isinstance(e, ast.Constant)]
                    self.assertIn("//visibility:public", vis)
                    self.assertNotIn("//visibility:private", vis)

    # REQ-DEV-01
    def test_talos_checkout_flag_is_held_to_the_checkout_check(self):
        cases = {".": False, "missing": False,
                 "../base/external/talos+": False, "talos": True,
                 "../base/external/linked+": True}
        for flag, accepted in cases.items():
            with self.subTest(flag=flag), tempfile.TemporaryDirectory() as top:
                robot = os.path.join(top, "robot")
                os.makedirs(os.path.join(top, "base", "execroot"))
                for directory, name in (
                        (os.path.join(robot, "talos"), "talos"),
                        (os.path.join(top, "base", "external", "talos+"), "talos"),
                        (robot, "robot")):
                    _write_talos_checkout(directory, name)
                os.symlink(os.path.join(robot, "talos"),
                           os.path.join(top, "base", "external", "linked+"))
                script = os.path.join(robot, "talos", "tools", "new_subsystem.py")
                write_tree(os.path.join(robot, "talos"), {"tools/new_subsystem.py": ""})
                target = os.path.join(top, "arm")
                status, out = self._run_main(
                    robot, ["arm", "--lang", "py", "--standalone", "../arm",
                            "--talos-checkout", flag],
                    repository="talos+", script_file=script)
                if accepted:
                    self.assertEqual(status, 0, out)
                    continue
                self.assertEqual(status, 1, out)
                self.assertIn(f"--talos-checkout {flag}", out)
                self.assertFalse(os.path.exists(target), out)

    # REQ-DEV-01
    def test_robot_repository_simulation_steps_run_the_simulation_config(self):
        files = {
            "MODULE.bazel": 'module(name = "robot")\n',
            "cfg/practice.toml": ROBOT_WITH_ROLLER,
            "cfg/subsystems/roller.toml": ROLLER,
            "cfg/BUILD": ('load("@talos//talOS/build:contract.bzl", "talos_bundle")\n'
                          'load(":practice_manifest.bzl", "NODES")\n\n'
                          'exports_files(["practice.toml"])\n'),
            "roller/BUILD": "",
        }
        talos_sim = lambda name, config: (
            f'talos_sim(\n    name = "{name}",\n    config = {config},\n)\n')
        builds = {
            "practice": (talos_sim("sim", '"//cfg:practice.toml"'), False),
            "sim": (talos_sim("sim", '"//cfg:robot_sim.toml"'), True),
            "unread sim": (talos_sim("sim", "SIM_CONFIG")
                           + talos_sim("sim_alone", '"//cfg:robot_sim.toml"'), False),
        }
        for case, (build_text, runs_sim) in builds.items():
            with self.subTest(case=case), tempfile.TemporaryDirectory() as root, \
                    mock.patch.object(new_subsystem.sync_manifest,
                                      "current_repository", return_value="talos+"):
                write_tree(root, {**files, "BUILD.bazel": build_text})
                status, steps = self._run_main(
                    root, ["feeder", "--lang", "py", "--config", "cfg/practice.toml"])
                self.assertEqual(status, 0, steps)
                self.assertEqual(new_subsystem.sync_manifest.check(
                    root, "cfg/robot_sim.toml"), "", steps)
                with open(os.path.join(root, "cfg", "BUILD"), encoding="utf-8") as f:
                    build = f.read()
                self.assertEqual(
                    re.findall(r"^load\((.*)\)$", build, re.M),
                    ['"@talos//talOS/build:contract.bzl", "talos_bundle", "talos_graph_test"',
                     '"@talos//tools:sync_manifest.bzl", "manifest_sync_test"',
                     '":practice_manifest.bzl", "NODES"',
                     '":robot_sim_manifest.bzl", SIM_CONFIG_FILES = '
                     '"CONFIG_FILES", SIM_NODES = "NODES"'])
                for rule, name in (("manifest_sync_test", "sim_manifest_sync_test"),
                                   ("talos_graph_test", "sim_graph_test")):
                    self.assertRegex(
                        build, rf'\n{rule}\(\n    name = "{name}",\n'
                        r'    config = "robot_sim\.toml",\n')
                block = steps.split("gains zero:\n")[1].split("\n  Then")[0]
                sim_path = os.path.join(root, "cfg", "robot_sim.toml")
                with open(sim_path, "a", encoding="utf-8") as f:
                    f.write(textwrap.dedent(block))
                with open(sim_path, encoding="utf-8") as f:
                    sim_text = f.read()
                self.assertEqual(
                    set(re.findall(r"(\S+) never reads", sim_text)),
                    {"practice.toml"}, sim_text)
                subsystems, _ = new_subsystem.sync_manifest.effective(root, "cfg/robot_sim.toml")
                self.assertIn("feeder", subsystems)
                (run,) = [line.strip() for line in steps.splitlines()
                          if line.strip().startswith("bazel run") and "--duration-s" in line]
                if runs_sim:
                    self.assertTrue(run.startswith("bazel run //:sim --"), steps)
                else:
                    self.assertIn("--config $PWD/cfg/robot_sim.toml --sim", run)

    # REQ-DEV-01, REQ-DEV-23
    def test_standalone_scaffold_retargets_sim_and_is_idempotent(self):
        build_before = (
            'load("@talos//talOS/build:contract.bzl", "talos_bundle", '
            '"talos_graph_test", "talos_sim", "talos_sim_test")\n'
            'load("@talos//tools:sync_manifest.bzl", "manifest_sync_test")\n'
            'load(":robot_manifest.bzl", "CONFIG_FILES", "NODES")\n\n'
            'SIMULATOR = "@talos//talOS/simulation:sim_gateway"\n'
            'STUDIO_BRIDGE = "@talos//studio/bridge:studio_bridge"\n\n'
            'manifest_sync_test(\n    name = "manifest_sync_test",\n'
            '    config = "robot.toml",\n    config_files = CONFIG_FILES,\n'
            '    manifest = "robot_manifest.bzl",\n)\n\n'
            'talos_graph_test(\n    name = "graph_test",\n'
            '    config = "robot.toml",\n    data = CONFIG_FILES,\n'
            '    nodes = NODES,\n)\n\n'
            'talos_bundle(\n    name = "robot_bundle",\n'
            '    config = "robot.toml",\n    config_files = CONFIG_FILES,\n'
            '    nodes = ["@talos//talOS/bridge:hardware_node"] + NODES,\n)\n\n'
            'talos_sim(\n    name = "sim",\n    config = "robot.toml",\n'
            '    data = CONFIG_FILES + [\n        SIMULATOR,\n'
            '        STUDIO_BRIDGE,\n        ":studio_webroot",\n    ],\n'
            '    nodes = NODES,\n)\n\n'
            'talos_sim_test(\n    name = "sim_smoke_test",\n    sim = ":sim",\n)\n'
        )
        with tempfile.TemporaryDirectory() as root, \
                mock.patch.object(new_subsystem.sync_manifest,
                                  "current_repository", return_value="talos+"):
            write_tree(root, {
                "MODULE.bazel": 'module(name = "my_robot")\n',
                "BUILD.bazel": build_before,
                "robot.toml": STANDALONE_ROBOT_TOML,
                "subsystems/teleop.toml": STANDALONE_TELEOP_TOML,
            })
            build_path = os.path.join(root, "BUILD.bazel")

            code, dry_out = self._run_main(root, ["flywheel", "--lang", "py", "--dry-run"])
            self.assertEqual(code, 0, dry_out)
            self.assertIn("bazel run //:sim -- --duration-s", dry_out)
            self.assertNotIn("--start-sim-gateway", dry_out)
            self.assertEqual(open(build_path, encoding="utf-8").read(), build_before)

            code, first_out = self._run_main(root, ["flywheel", "--lang", "py"])
            self.assertEqual(code, 0, first_out)
            self.assertIn("bazel run //:sim -- --duration-s", first_out)
            self.assertNotIn("--start-sim-gateway", first_out)
            build_after_first = open(build_path, encoding="utf-8").read()
            ast.parse(build_after_first)
            self.assertIn(
                'talos_sim(\n    name = "sim",\n    config = "robot_sim.toml",\n'
                '    data = SIM_CONFIG_FILES + [\n        SIMULATOR,\n'
                '        STUDIO_BRIDGE,\n        ":studio_webroot",\n    ],\n'
                '    nodes = SIM_NODES,\n)\n',
                build_after_first)
            self.assertIn(
                'talos_graph_test(\n    name = "graph_test",\n'
                '    config = "robot.toml",\n    data = CONFIG_FILES,\n'
                '    nodes = NODES,\n)\n',
                build_after_first)
            self.assertEqual(new_subsystem.sync_manifest.check(root, "robot_sim.toml"), "")

            code, second_out = self._run_main(root, ["claw", "--lang", "cpp"])
            self.assertEqual(code, 0, second_out)
            self.assertIn("bazel run //:sim -- --duration-s", second_out)
            self.assertNotIn("--start-sim-gateway", second_out)
            self.assertEqual(open(build_path, encoding="utf-8").read(), build_after_first)
            for cfg in ("robot.toml", "robot_sim.toml"):
                self.assertEqual(new_subsystem.sync_manifest.check(root, cfg), "", cfg)
                subsystems, _ = new_subsystem.sync_manifest.effective(root, cfg)
                self.assertIn("flywheel", subsystems)
                self.assertIn("claw", subsystems)

    # REQ-DEV-01, REQ-DEV-23
    def test_retarget_talos_sim_bails_out_on_non_literal_or_custom_layout(self):
        base_loads = (
            'load("@talos//talOS/build:contract.bzl", "talos_sim")\n'
            'load(":robot_manifest.bzl", "CONFIG_FILES", "NODES")\n\n'
            'SIMULATOR = "@talos//talOS/simulation:sim_gateway"\n\n'
        )
        cases = {
            "non-literal config": (
                base_loads + 'SIM_CONFIG = "robot.toml"\n\n',
                'talos_sim(\n    name = "sim",\n    config = SIM_CONFIG,\n'
                '    data = CONFIG_FILES + [SIMULATOR],\n    nodes = NODES,\n)\n',
            ),
            "different config": (
                base_loads,
                'talos_sim(\n    name = "sim",\n    config = "other.toml",\n'
                '    data = CONFIG_FILES + [SIMULATOR],\n    nodes = NODES,\n)\n',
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
                'for target in ["sim"]:\n    talos_sim(\n        name = "sim",\n'
                '        config = "robot.toml",\n        data = CONFIG_FILES,\n'
                '        nodes = NODES,\n    )\n',
            ),
        }
        for case, (prefix, sim_block) in cases.items():
            with self.subTest(case=case), tempfile.TemporaryDirectory() as root:
                write_tree(root, {
                    "MODULE.bazel": 'module(name = "my_robot")\n',
                    "BUILD.bazel": prefix + sim_block,
                    "robot.toml": STANDALONE_ROBOT_TOML,
                    "subsystems/teleop.toml": STANDALONE_TELEOP_TOML,
                })
                code, steps = self._run_main(root, ["intake", "--lang", "py"],
                                             repository="talos+")
                self.assertEqual(code, 0, steps)
                after = open(os.path.join(root, "BUILD.bazel"), encoding="utf-8").read()
                ast.parse(after)
                self.assertIn(sim_block, after)
                self.assertIn('name = "sim_graph_test"', after)
                self.assertIn("--config $PWD/robot_sim.toml --sim", steps)
                self.assertNotIn("bazel run //:sim --", steps)

    # REQ-DEV-01
    def test_node_tests_spawn_no_binary(self):
        for lang in ("cpp", "py"):
            for kind, raw in (("velocity", False), ("position", False),
                              ("position", True), ("roller", False),
                              ("estimator", False)):
                with self.subTest(lang=lang, kind=kind, raw=raw):
                    files = new_subsystem.package_files("arm", lang, kind=kind, raw=raw)
                    rule = files["BUILD"].split('name = "node_test"')[1]
                    self.assertNotIn('":node"', rule)
                    test = files["node_test.cc" if lang == "cpp" else "node_test.py"]
                    self.assertNotIn("--replay", test)

    # REQ-DEV-05
    def test_sim_run_outlasts_its_schedule_however_late_the_gateway_starts(self):
        startup_grace_s = 5
        for run in (new_subsystem.sim_run(3),
                    new_subsystem.launcher_sim_run("@talos", "robot_sim.toml", 3),
                    new_subsystem.dependent_sim_run(3)):
            duration_s = int(re.search(r"--duration-s (\d+)", run).group(1))
            schedule = re.search(
                r"--joystick-schedule (?:--sim-gateway-arg )?'([^']*)'", run).group(1)
            last_s = max(float(event.split(":", 1)[0]) for event in schedule.split("|"))
            self.assertGreater(duration_s, startup_grace_s + last_s, run)

    # REQ-DEV-01
    def test_simulation_test_loads_keep_the_build_parsing(self):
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
             "load('@talos//talOS/build:contract.bzl', 'talos_graph_test')\n\n" + body,
             "load('@talos//talOS/build:contract.bzl', 'talos_graph_test')\n"
             f"{sync}\n{manifest}\n\n" + body),
            ("no final newline", contract, f"{contract}\n{sync}\n{manifest}\n"),
            ("no loads below a header and docstring",
             '# The robot configuration.\n\n"""Its configs."""\n\n' + body,
             '# The robot configuration.\n\n"""Its configs."""\n\n'
             f"{contract}\n{sync}\n{manifest}\n\n" + body),
            ("plain load merged",
             'load("@talos//talOS/build:contract.bzl", "talos_bundle")\n\n' + body,
             'load("@talos//talOS/build:contract.bzl", "talos_bundle", '
             f'"talos_graph_test")\n{sync}\n{manifest}\n\n' + body),
            ("name bound elsewhere",
             'load("//rules:graph.bzl", talos_graph_test = "graph_test")\n\n' + body, None),
        )
        comments = lambda text: [line.split("#", 1)[1] for line in text.splitlines() if "#" in line]

        def bindings(text):
            bound = collections.Counter()
            for call in ast.walk(ast.parse(text)):
                if isinstance(call, ast.Call) and getattr(call.func, "id", None) == "load":
                    bound.update(arg.value for arg in call.args[1:])
                    bound.update(keyword.arg for keyword in call.keywords)
            return bound

        for shape, before, after in rows:
            with self.subTest(shape=shape):
                build = new_subsystem.sim_test_loads(before, "@talos", "robot_sim_manifest.bzl")
                self.assertEqual(build, after)
                if after is None:
                    continue
                bound = bindings(build)
                for name in ("talos_graph_test", "manifest_sync_test",
                             "SIM_CONFIG_FILES", "SIM_NODES"):
                    self.assertEqual(bound[name], 1, name)
                self.assertEqual(comments(build), comments(before))

    def test_plan_wires_an_estimator_without_a_can_id(self):
        with tempfile.TemporaryDirectory() as root:
            write_tree(root, _bot_files(
                robot_header='[robot]\nname = "bot"\nperiod_us = 5000\ncommand_timeout_us = 100000\n',
                subsystems=(("drivetrain",
                             '[subsystem]\nname = "drivetrain"\n\n[motors.drive]\n'
                             'type = "TalonFX"\nbus = "can_s2"\ncan_id = 1\n'),),
            ))
            writes, can_id = new_subsystem.plan(root, "bot", "localizer", "py", kind="estimator")
            self.assertIsNone(can_id)
            by_rel = _rel_writes(root, writes)
            subsystem = by_rel["bot/main_processor/configuration/subsystems/localizer.toml"]
            self.assertIn("cameras = []", subsystem)
            self.assertNotIn("can_id", subsystem)
            self.assertIn('name = "localizer"', by_rel["bot/main_processor/configuration/robot.toml"])

    # REQ-DEV-01
    def test_estimator_wired_into_a_robot_ends_with_its_next_steps(self):
        talos_robot = _bot_files(
            subsystems=(("drivetrain",
                         '[subsystem]\nname = "drivetrain"\n\n[motors.drive]\n'
                         'type = "TalonFX"\nbus = "can_s2"\ncan_id = 1\n'),))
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
                        tempfile.TemporaryDirectory() as root:
                    write_tree(root, files)
                    status, out = self._run_main(
                        root,
                        ["localizer", "--lang", lang, "--type", "estimator", *flags]
                        + (["--dry-run"] if dry_run else []),
                        repository=repository)
                    self.assertEqual(status, 0, out)
                    self.assertIn("\nNext:\n", out)
                    self.assertNotIn("joystick", out)

    # REQ-DEV-01
    def test_talos_module_and_build_templates_support_custom_repo_name(self):
        with mock.patch.object(new_subsystem.sync_manifest,
                               "current_repository", return_value=""):
            self.assertEqual(new_subsystem.talos_module(), "")

        for canonical, apparent in (("talos+", "my_talos"), ("talos~", "my_talos7")):
            with self.subTest(source="repo_mapping", canonical=canonical), \
                    tempfile.TemporaryDirectory() as rf_dir:
                write_tree(rf_dir, {"_repo_mapping": f",{apparent},{canonical}\n"})
                with mock.patch.dict(os.environ, {"RUNFILES_DIR": rf_dir}, clear=False), \
                        mock.patch.object(new_subsystem.sync_manifest,
                                          "current_repository", return_value=canonical):
                    self.assertEqual(new_subsystem.talos_module(""), f"@{apparent}")

        for module_text, expected in (
                ('module(name = "bot")\nbazel_dep(name = "talos", version = "0.1.0", '
                 'repo_name = "custom_talos")\n', "@custom_talos"),
                ('module(name = "bot")\nbazel_dep("talos", repo_name = "pos_talos")\n',
                 "@pos_talos")):
            with self.subTest(expected=expected), tempfile.TemporaryDirectory() as ws:
                write_tree(ws, {"MODULE.bazel": module_text})
                with mock.patch.object(new_subsystem.sync_manifest,
                                       "current_repository", return_value="talos+"), \
                        mock.patch.dict(os.environ, {"BUILD_WORKSPACE_DIRECTORY": ws}):
                    self.assertEqual(new_subsystem.talos_module(), expected)

        self.assertFalse(hasattr(new_subsystem, "TALOS_LABEL"))
        bare_talos = re.compile(r"(?<![@\w])//talOS/")
        for lang in ("cpp", "py"):
            for kind in ("velocity", "position", "roller", "estimator"):
                with self.subTest(lang=lang, kind=kind):
                    build = new_subsystem.package_files(
                        "intake", lang, kind=kind, talos="@my_talos")["BUILD"]
                    self.assertIsNone(bare_talos.search(build), build)
                    self.assertIn('load("@my_talos//talOS/build:contract.bzl"', build)
                    if lang == "cpp":
                        self.assertLess(
                            build.index('"@googletest//:gtest_main"'),
                            build.index('"@my_talos//talOS/devices:testing"'))
                        self.assertLess(
                            build.index('"@my_talos//talOS/node:testing"'),
                            build.index('"@rules_cc//cc/runfiles"'))

    # REQ-DEV-02, REQ-DEV-01
    def test_standalone_python_module_declares_default_python_toolchain(self):
        py_module = new_subsystem.package_files("arm", "py", standalone=True)["MODULE.bazel"]
        ast.parse(py_module)
        self.assertIn(
            'python = use_extension("@rules_python//python/extensions:python.bzl", "python")',
            py_module)
        toolchain = re.search(r"python\.toolchain\(([^)]*)\)", py_module)
        self.assertIsNotNone(toolchain, py_module)
        self.assertRegex(toolchain.group(1), r"is_default\s*=\s*True")
        self.assertRegex(toolchain.group(1), r'python_version\s*=\s*"3\.11"')

        cpp_module = new_subsystem.package_files("arm", "cpp", standalone=True)["MODULE.bazel"]
        ast.parse(cpp_module)
        self.assertNotIn("python.toolchain", cpp_module)

    # REQ-DEV-01
    def test_estimator_avoids_camera_and_chassis_fixture_collisions(self):
        for name in ("front_camera", "back_camera", "side_camera", "chassis"):
            for lang in ("cpp", "py"):
                with self.subTest(name=name, lang=lang):
                    files = new_subsystem.package_files(name, lang, kind="estimator")
                    subsystems = tomllib.loads(files["testdata/robot.toml"])["subsystems"]
                    self.assertIn(name, subsystems)
                    self.assertEqual(len(subsystems), 2, subsystems)
                    cameras = subsystems[name]["cameras"]
                    self.assertEqual(len(set(cameras)), 2, cameras)
                    self.assertNotIn(name, cameras)
                    chassis_names = [k for k in subsystems if k != name]
                    self.assertEqual(len(chassis_names), 1, subsystems)
                    self.assertNotEqual(chassis_names[0], name)

                    test_text = files["node_test.cc" if lang == "cpp" else "node_test.py"]
                    self.assertNotIn(f'Observe("{name}"', test_text)
                    self.assertNotIn(f'self.observe("{name}"', test_text)
                    self.assertNotIn(f"[subsystems.{name}.motors.", test_text)
                    for cam in cameras:
                        self.assertIn(f'"{cam}"', test_text)

    # REQ-DEV-01, REQ-DEV-02: standalone robot repo scaffolding auto-registers
    # new packages in docs/REQUIREMENTS.md's Package scope table in sorted order,
    # skips duplicates when covered by exact or parent entry, and falls back to
    # the manual guidance reminder when no table exists.
    def test_requirements_package_scope_auto_registration(self):
        base_req = (
            "# Requirements\n\n"
            "## Package scope\n\n"
            "| Package | Serves |\n"
            "|---|---|\n"
            "| `arm` | REQ-BOT-01 |\n"
            "| `shooter` | REQ-BOT-02 |\n"
        )
        # (a) Pure helper inserts in sorted order when absent.
        status, updated = new_subsystem.register_package_scope(base_req, "intake")
        self.assertEqual(status, "inserted")
        rows = [ln for ln in updated.splitlines() if ln.startswith("| `")]
        self.assertEqual(
            [ln.split("|")[1].strip() for ln in rows],
            ["`arm`", "`intake`", "`shooter`"],
        )
        self.assertTrue(new_subsystem.package_in_requirements_scope(updated, "intake"))

        # (b) No duplicate when exact package, parent directory, or brace entry matches.
        self.assertEqual(
            new_subsystem.register_package_scope(updated, "intake"),
            ("already_listed", updated),
        )
        parent_req = (
            "# Requirements\n\n"
            "## Package scope\n\n"
            "| Package | Serves |\n"
            "|---|---|\n"
            "| `main_processor` | all robot nodes |\n"
        )
        self.assertEqual(
            new_subsystem.register_package_scope(parent_req, "main_processor/intake"),
            ("already_listed", parent_req),
        )
        brace_req = (
            "# Requirements\n\n"
            "## Package scope\n\n"
            "| Package | Serves |\n"
            "|---|---|\n"
            "| `main_processor/{arm,intake}` | superstructure |\n"
        )
        self.assertEqual(
            new_subsystem.register_package_scope(brace_req, "main_processor/intake"),
            ("already_listed", brace_req),
        )

        # (c) Clean fallback when docs/REQUIREMENTS.md has no Package scope table.
        no_table_req = "# Requirements\n\n## Package scope\n\nNo table yet.\n"
        self.assertEqual(
            new_subsystem.register_package_scope(no_table_req, "intake"),
            ("no_table", no_table_req),
        )
        self.assertFalse(new_subsystem.package_in_requirements_scope(no_table_req, "intake"))

        # End-to-end through new_subsystem.main in a standalone robot repo:
        # Case A: auto-inserts row and omits manual reminder from Next:.
        with tempfile.TemporaryDirectory() as root:
            write_tree(root, {
                "MODULE.bazel": 'module(name = "team_bot")\nbazel_dep(name = "talos", version = "0.1.0")\n',
                "BUILD.bazel": 'exports_files(glob(["subsystems/*.toml"]))\n',
                "robot.toml": STANDALONE_ROBOT_TOML,
                "subsystems/teleop.toml": STANDALONE_TELEOP_TOML,
                "docs/REQUIREMENTS.md": base_req,
            })
            code, out = self._run_main(root, ["intake", "--lang", "cpp"], repository="talos+")
            self.assertEqual(code, 0, out)
            self.assertNotIn("Register `intake`", out)
            self.assertIn("wrote docs/REQUIREMENTS.md", out)
            after = open(os.path.join(root, "docs", "REQUIREMENTS.md"), encoding="utf-8").read()
            rows = [ln.split("|")[1].strip() for ln in after.splitlines() if ln.startswith("| `")]
            self.assertEqual(rows, ["`arm`", "`intake`", "`shooter`"])

        # Case B: parent directory already listed -> untouched & omits manual reminder.
        with tempfile.TemporaryDirectory() as root:
            write_tree(root, {
                "MODULE.bazel": 'module(name = "team_bot")\nbazel_dep(name = "talos", version = "0.1.0")\n',
                "BUILD.bazel": 'exports_files(glob(["subsystems/*.toml"]))\n',
                "robot.toml": STANDALONE_ROBOT_TOML,
                "subsystems/teleop.toml": STANDALONE_TELEOP_TOML,
                "docs/REQUIREMENTS.md": parent_req,
            })
            code, out = self._run_main(
                root, ["intake", "--lang", "cpp", "--package-dir", "main_processor"],
                repository="talos+",
            )
            self.assertEqual(code, 0, out)
            self.assertNotIn("Register `main_processor/intake`", out)
            self.assertNotIn("wrote docs/REQUIREMENTS.md", out)
            self.assertEqual(
                open(os.path.join(root, "docs", "REQUIREMENTS.md"), encoding="utf-8").read(),
                parent_req,
            )

        # Case C: no Package scope table -> untouched & prints fallback manual reminder.
        with tempfile.TemporaryDirectory() as root:
            write_tree(root, {
                "MODULE.bazel": 'module(name = "team_bot")\nbazel_dep(name = "talos", version = "0.1.0")\n',
                "BUILD.bazel": 'exports_files(glob(["subsystems/*.toml"]))\n',
                "robot.toml": STANDALONE_ROBOT_TOML,
                "subsystems/teleop.toml": STANDALONE_TELEOP_TOML,
                "docs/REQUIREMENTS.md": no_table_req,
            })
            code, out = self._run_main(root, ["intake", "--lang", "cpp"], repository="talos+")
            self.assertEqual(code, 0, out)
            self.assertIn("Register `intake`", out)
            self.assertEqual(
                open(os.path.join(root, "docs", "REQUIREMENTS.md"), encoding="utf-8").read(),
                no_table_req,
            )


if __name__ == "__main__":
    unittest.main()
