"""Tests for //tools:new_robot: the generated robot, with a mechanism or
none, passes the launcher's graph lint as generated, the edits its `Next:` output lists make its
mechanism drivable, and a name that cannot be a robot is refused.

With --standalone (RobotRepositoryTest), on a stand-in fixture: the
repository is the fixture as TEMPLATE places it, a directory in talOS or
already used is refused, and a fixture the template does not match refuses
the copy."""

import contextlib
import datetime
import io
import json
import os
import re
import shlex
import subprocess
import sys
import tempfile
import unittest
from unittest import mock

from python.runfiles import runfiles

from tools import check_layers
from tools import check_node_matrix
from tools import lint_test_time
from tools import new_robot
from tools import new_subsystem
from tools import sync_manifest
from tools import trace
from tools.test_support import run_cli, write_tree

CONFIG = "my_robot/main_processor/configuration/robot.toml"
SIM_CONFIG = "my_robot/main_processor/configuration/robot_sim.toml"
SUBSYSTEMS = "my_robot/main_processor/configuration/subsystems"
LAUNCHER_TIMEOUT_S = 60


def workspace(tmp):
    """A workspace in `tmp` that mirrors the runfiles tree, with a bazel-bin
    beside it, the layout the launcher resolves node labels in."""
    r = runfiles.Create()
    launcher = r.Rlocation("_main/talOS/launcher/launcher")
    root = os.environ.get("RUNFILES_DIR")
    if not root or not os.path.isdir(os.path.join(root, "_main")):
        root = os.path.dirname(os.path.dirname(os.path.dirname(
            os.path.abspath(__file__))))
    main = os.path.join(root, "_main")
    work = os.path.join(tmp, "ws")
    bazel_bin = os.path.join(work, "bazel-bin")
    os.makedirs(bazel_bin)
    for entry in os.listdir(main):
        os.symlink(os.path.join(main, entry), os.path.join(work, entry))
        os.symlink(os.path.join(main, entry), os.path.join(bazel_bin, entry))
    env = dict(os.environ, **r.EnvVars())
    env["RUNFILES_DIR"] = root
    env.pop("PYTHONPATH", None)
    env.pop("BUILD_WORKSPACE_DIRECTORY", None)
    return work, launcher, env


def stand_in_binary(work, mechanism, lang):
    """Puts a node binary where `bazel build` of the generated package would."""
    package = os.path.join(work, "bazel-bin", "my_robot", "main_processor", mechanism)
    os.makedirs(package)
    node = os.path.join(package, "node")
    golden = os.path.join(work, "tools", "scaffold_testdata", mechanism)
    if lang == "cpp":
        os.symlink(os.path.join(golden, "node"), node)
        return
    source = os.path.join(work, "my_robot", "main_processor", mechanism, f"{mechanism}.py")
    path = os.pathsep.join([os.path.join(golden, "messages_py_gen")] + sys.path[1:])
    write_tree(package, {
        "node_runner.py": (
            "import sys, talos\n"
            f"node = talos.load({source!r})\n"
            f"sys.exit(talos.run(node.{new_subsystem.pascal(mechanism)}, "
            f"{mechanism!r}, '//my_robot/main_processor/{mechanism}:node'))\n"
        ),
        "node": (
            "#!/bin/sh\n"
            f"PYTHONPATH={shlex.quote(path)} exec {shlex.quote(sys.executable)} "
            f"{shlex.quote(os.path.join(package, 'node_runner.py'))} \"$@\"\n"
        ),
    }, executable=["node"])


def generate(work, mechanism, lang, kind="velocity"):
    writes, can_id = new_robot.plan(work, "my_robot", mechanism, lang, kind)
    write_tree(work, {rel_path(work, p): c for p, _, c in writes})
    if mechanism is not None:
        stand_in_binary(work, mechanism, lang)
    return can_id


def append_simulation_block(work, mechanism, kind,
                            button=new_subsystem.TELEOP_BUTTONS[0]):
    with open(os.path.join(work, SIM_CONFIG), "a", encoding="utf-8") as f:
        f.write(new_subsystem.simulation_block(mechanism, kind, button))


def describe(work, launcher, env, out, config=CONFIG):
    proc = run_cli(
        [launcher, "--config", config, "--describe-only", "--output-dir", out],
        cwd=work, env=env, timeout=LAUNCHER_TIMEOUT_S)
    graph = None
    sessions = os.listdir(out) if os.path.isdir(out) else []
    if proc.returncode == 0 and len(sessions) == 1:
        with open(os.path.join(out, sessions[0], "graph.json"), encoding="utf-8") as f:
            graph = json.load(f)
    return proc.returncode, proc.stdout + proc.stderr, graph


def edit(path, replacements):
    with open(path, encoding="utf-8") as f:
        text = f.read()
    for old, new in replacements:
        if text.count(old) != 1:
            raise AssertionError(f"{path} holds {text.count(old)} copies of {old!r}, not one")
        text = text.replace(old, new)
    with open(path, "w", encoding="utf-8") as f:
        f.write(text)


def _snapshot(directory, base):
    tree = {}
    for current, _, names in os.walk(directory):
        for name in names:
            path = os.path.join(current, name)
            with open(path, "rb") as f:
                tree[rel_path(base, path)] = f.read()
    return tree


class NewRobotTest(unittest.TestCase):
    # REQ-DEV-23
    def test_generated_robot_passes_the_graph_lint(self):
        for mechanism, lang in (("gripper", "cpp"), ("scaffold_py", "py")):
            with self.subTest(lang=lang), tempfile.TemporaryDirectory() as tmp:
                work, launcher, env = workspace(tmp)
                self.assertEqual(generate(work, mechanism, lang), 1)
                self.assertEqual(sync_manifest.check(work, CONFIG), "")
                self.assertEqual(sync_manifest.check(work, SIM_CONFIG), "")
                status, output, graph = describe(work, launcher, env, os.path.join(tmp, "out"))
                self.assertEqual(status, 0, output)
                self.assertNotIn("error:", output)
                self.assertEqual(
                    sorted(n["name"] for n in graph["nodes"]),
                    sorted([mechanism, "hardware_node", "telemetry", "teleop"]))

    # REQ-DEV-23, REQ-RT-06: top-level generated robot root is robot code to lints.
    def test_generated_robot_root_is_robot_code_to_the_lints(self):
        with tempfile.TemporaryDirectory() as tmp:
            work, _, _ = workspace(tmp)
            writes, _ = new_robot.plan(work, "my_robot", "gripper", "cpp")
        generated = {os.path.relpath(path, work): content for path, _, content in writes}
        node_source = "my_robot/main_processor/gripper/gripper.cc"
        self.assertIn(node_source, generated)
        files = sorted(generated) + [
            "bench/main_processor/configuration/robot.toml",
            "talOS/node/BUILD", "talOS/node/node.h", "tools/BUILD"]

        out = io.StringIO()
        self.assertEqual(check_layers.run_layer_mapping_checks(files, out=out), 0, out.getvalue())
        self.assertEqual(
            check_layers.run_source_checks(files, lambda p: generated.get(p, ""),
                                           exempt_cli_files={}, out=out), 0, out.getvalue())
        self.assertEqual(check_layers.robot_roots(files), ("bench", "my_robot"))
        below_robots = [c for c in check_layers.checks([], ("my_robot",)) if c.frm == "talOS/..."]
        self.assertIn("my_robot/...", below_robots[0].to)
        with mock.patch.object(check_layers.Bazel, "query", return_value=[]) as query:
            check_layers.Bazel(("my_robot",)).node_sample_targets()
        self.assertIn("//my_robot/...", query.call_args.args[0])

        planted = dict(generated)
        planted[node_source] += "\nvoid Wait() { std::this_thread::sleep_for(kTick); }\n"
        self.assertIn((node_source, "sleep"),
                      lint_test_time.scan(files, lambda p: planted.get(p, "")))

    # REQ-DEV-23: generated robot node tests are seen by matrix and trace.
    def test_generated_robot_tests_are_seen_by_matrix_and_trace(self):
        planted = "my_robot/main_processor/gripper/gripper_extra_test.cc"
        planted_text = "// REQ-DEV-23\nTEST(GripperExtra, Constructs) {}\n"
        with tempfile.TemporaryDirectory() as tmp:
            work, _, _ = workspace(tmp)
            writes, _ = new_robot.plan(work, "my_robot", "gripper", "cpp")
            tree = os.path.join(tmp, "tree")
            generated = {rel_path(work, p): c for p, _, c in writes}
            write_tree(tree, {**generated, planted: planted_text})
            for root in check_node_matrix.NON_ROBOT_ROOTS:
                os.makedirs(os.path.join(tree, root), exist_ok=True)
            files = sorted(generated) + [planted]
            found = dict(check_node_matrix.targets(tree, [], files))
            planted_path = os.path.join(tree, planted)
            self.assertIn(planted_path, found)
            _, result = check_node_matrix.check(planted_text, "cpp", found[planted_path])
            self.assertIn("missing", {status for status, _ in result.values()})

        generated[planted] = planted_text
        self.assertIn((planted, 1, "REQ-DEV-23", True),
                      trace.find_tags(files, lambda p: generated.get(p, "")))

    # REQ-DEV-23: robot written at workspace root passes requirement trace.
    def test_generated_robot_passes_the_requirement_trace(self):
        fixture = ("# Requirements\n\n## Catalogue\n\n## Package scope\n\n"
                   "| Package | Serves |\n|---|---|\n")
        with tempfile.TemporaryDirectory() as tmp:
            work, _, _ = workspace(tmp)
            docs = os.path.join(work, "docs")
            if os.path.islink(docs):
                os.unlink(docs)
            write_tree(work, {trace.REQUIREMENTS: fixture})
            writes, _ = new_robot.plan(work, "my_robot", "gripper", "cpp")
            generated = {os.path.relpath(path, work): content for path, _, content in writes}
            requirements = generated.get(trace.REQUIREMENTS, fixture)
            ids = sorted({req_id for path, content in generated.items()
                          for line in content.splitlines()
                          if trace.TEST_SOURCE.search(path) and trace.TAG_LINE.match(line)
                          for req_id in trace.REQ_ID.findall(line)})
            self.assertTrue(ids)
            rows = "".join(f"| {req_id} | It. | P1 | ARCH | x | review |\n" for req_id in ids)
            generated[trace.REQUIREMENTS] = requirements.replace(
                "## Catalogue\n", "## Catalogue\n| ID | Requirement | P | "
                "Source | Observable | Cheapest tier |\n|---|---|---|---|---|---|\n" + rows)
            out = io.StringIO()
            failures = trace.check(sorted(generated), lambda p: generated.get(p, ""),
                                   datetime.date(2026, 11, 11), out)
            self.assertEqual(failures, 0, out.getvalue())
            self.assertNotIn("not attached", out.getvalue())
            self.assertEqual(trace.parse_requirements(requirements)[1], ["my_robot"])
            write_tree(work, {trace.REQUIREMENTS: requirements})
            self.assertIsNone(new_robot.scope_entry(os.path.realpath(work), "my_robot"))

    # REQ-DEV-23: --dry-run shows the package-scope row as an edit.
    def test_dry_run_shows_the_scope_row_as_an_edit(self):
        fixture = ("# Requirements\n\n## Package scope\n\n"
                   "| Package | Serves |\n|---|---|\n| `bench` | x |\n")
        row = new_robot.SCOPE_ROW.format(robot="my_robot")
        with tempfile.TemporaryDirectory() as work:
            write_tree(work, {trace.REQUIREMENTS: fixture})
            requirements = os.path.join(work, trace.REQUIREMENTS)

            def run(*argv):
                out = io.StringIO()
                with mock.patch.dict(os.environ, {"BUILD_WORKSPACE_DIRECTORY": work}), \
                        contextlib.redirect_stdout(out):
                    self.assertEqual(new_robot.main(["my_robot", "--no-mechanism", *argv]), 0)
                return out.getvalue()

            dry = run("--dry-run")
            self.assertNotIn(f"=== new file {trace.REQUIREMENTS}", dry)
            self.assertIn(f"+++ b/{trace.REQUIREMENTS}\n", dry)
            self.assertIn("\n+" + row, dry)
            self.assertEqual(sorted(os.listdir(work)), ["docs"])
            self.assertEqual(open(requirements, encoding="utf-8").read(), fixture)
            self.assertIn(f"wrote {trace.REQUIREMENTS}", run().splitlines())
            self.assertEqual(open(requirements, encoding="utf-8").read(), fixture + row)

    # REQ-CONTRACT-35
    def test_robot_with_no_mechanism_passes_the_graph_lint(self):
        with tempfile.TemporaryDirectory() as tmp:
            work, launcher, env = workspace(tmp)
            self.assertIsNone(generate(work, None, None))
            for config in (CONFIG, SIM_CONFIG):
                with self.subTest(config=config):
                    self.assertEqual(sync_manifest.check(work, config), "")
                    status, output, graph = describe(
                        work, launcher, env, os.path.join(tmp, os.path.basename(config)), config)
                    self.assertEqual(status, 0, output)
                    self.assertNotIn("error:", output)
                    self.assertEqual(sorted(n["name"] for n in graph["nodes"]),
                                     ["hardware_node", "telemetry", "teleop"])
                    robot, _ = sync_manifest.effective(work, config)
                    for table in robot.values():
                        self.assertNotIn("motors", table)

    # REQ-CONTRACT-09
    def test_commissioning_needs_only_the_commissioned_flag(self):
        with tempfile.TemporaryDirectory() as tmp:
            work, launcher, env = workspace(tmp)
            generate(work, None, None)
            edit(os.path.join(work, CONFIG), [("commissioned = false", "commissioned = true")])
            status, output, graph = describe(work, launcher, env, os.path.join(tmp, "out"))
            self.assertEqual(status, 0, output)
            self.assertIsNotNone(graph)

    # REQ-SAFE-40
    def test_simulation_config_is_refused_without_sim(self):
        with tempfile.TemporaryDirectory() as tmp:
            work, launcher, env = workspace(tmp)
            generate(work, None, None)
            proc = run_cli(
                [launcher, "--config", SIM_CONFIG, "--duration-s", "1",
                 "--output-dir", os.path.join(tmp, "out")],
                cwd=work, env=env, timeout=LAUNCHER_TIMEOUT_S)
            output = proc.stdout + proc.stderr
            self.assertEqual(proc.returncode, 1, output)
            self.assertIn("sets [robot] simulation_only = true; run it with "
                          "--sim (or --describe-only); nothing was started", output)

    # REQ-DEV-23
    def test_next_steps_block_makes_the_mechanism_drivable_in_simulation(self):
        for mechanism, kind in (("gripper", "velocity"), ("position_cpp", "position")):
            with self.subTest(kind=kind), tempfile.TemporaryDirectory() as tmp:
                work, launcher, env = workspace(tmp)
                generate(work, mechanism, "cpp", kind)
                edit(os.path.join(work, CONFIG),
                     [("commissioned = false\n",
                       "commissioned = false\nrequire_target_coverage = true\n"),
                      ("autonomous = []", 'autonomous = ["auto"]')])
                status, output, _ = describe(work, launcher, env,
                                             os.path.join(tmp, "before"), SIM_CONFIG)
                self.assertNotEqual(status, 0, output)
                self.assertIn("target coverage required for mode 'teleop'", output)

                append_simulation_block(work, mechanism, kind)
                status, output, _ = describe(work, launcher, env,
                                             os.path.join(tmp, "after"), SIM_CONFIG)
                self.assertEqual(status, 0, output)
                self.assertNotIn("error:", output)
                self.assertEqual(sync_manifest.check(work, SIM_CONFIG), "")
                robot, _ = sync_manifest.effective(work, CONFIG)
                self.assertNotIn("teleop", robot[mechanism])
                for motor in robot[mechanism]["motors"].values():
                    self.assertEqual(set(motor["slot0"].values()), {0.0})

                subsystems, _ = sync_manifest.effective(work, SIM_CONFIG)
                table = subsystems[mechanism]
                (binding,) = table["teleop"]["bindings"]
                (motor,) = table["motors"].values()
                if kind == "position":
                    params = table[mechanism]
                    goal = binding["while_held"]["position_rot"]
                    self.assertGreater(goal - params["min_rot"], params["tolerance_rot"])
                    self.assertLessEqual(goal, params["max_rot"])
                else:
                    speed = binding["while_held"]["velocity_rps"]
                    self.assertGreater(speed, 0)
                    self.assertLessEqual(speed, motor["max_velocity_rps"])

    # REQ-DEV-03
    def test_adding_node_in_other_language_wires_by_toml_without_cross_language_edits(self):
        other_lang_exts = {"py": (".cc", ".cpp", ".cxx", ".h", ".hh", ".hpp", ".c"), "cpp": (".py",)}
        directions = (("gripper", "cpp", "scaffold_py", "py"),
                      ("scaffold_py", "py", "gripper", "cpp"))
        for existing, existing_lang, added, added_lang in directions:
            with self.subTest(existing=existing_lang, added=added_lang), \
                    tempfile.TemporaryDirectory() as tmp:
                work, launcher, env = workspace(tmp)
                generate(work, existing, existing_lang)
                existing_button = new_subsystem.TELEOP_BUTTONS[0]
                append_simulation_block(work, existing, "velocity", button=existing_button)
                robot_dir = os.path.join(work, "my_robot")
                before = _snapshot(robot_dir, work)

                added_button = new_subsystem.teleop_button(work, "my_robot")
                self.assertNotEqual(added_button, existing_button)
                writes, can_id = new_subsystem.plan(work, "my_robot", added, added_lang)
                self.assertEqual(can_id, 2)
                write_tree(work, {rel_path(work, p): c for p, _, c in writes})
                stand_in_binary(work, added, added_lang)
                append_simulation_block(work, added, "velocity", button=added_button)

                after = _snapshot(robot_dir, work)
                removed = sorted(set(before) - set(after))
                added_files = sorted(set(after) - set(before))
                modified_files = sorted(p for p in (set(before) & set(after)) if before[p] != after[p])
                self.assertEqual(removed, [])
                existing_prefix = f"my_robot/main_processor/{existing}/"
                added_prefix = f"my_robot/main_processor/{added}/"
                for path in added_files + modified_files:
                    self.assertFalse(path.startswith(existing_prefix),
                                     f"touched existing {existing_lang} package: {path}")
                allowed_modified = {
                    CONFIG, SIM_CONFIG,
                    "my_robot/main_processor/configuration/robot_manifest.bzl",
                    "my_robot/main_processor/configuration/robot_sim_manifest.bzl",
                }
                self.assertTrue(set(modified_files).issubset(allowed_modified),
                                f"unexpected modified files: {modified_files}")
                self.assertEqual(
                    [p for p in added_files if not p.startswith(added_prefix)],
                    [f"{SUBSYSTEMS}/{added}.toml"])
                for path in added_files:
                    if path.startswith(added_prefix):
                        self.assertFalse(path.endswith(other_lang_exts[added_lang]),
                                         f"new {added_lang} package contains other-language file: {path}")

                self.assertEqual(sync_manifest.check(work, CONFIG), "")
                self.assertEqual(sync_manifest.check(work, SIM_CONFIG), "")

                edit(os.path.join(work, CONFIG),
                     [("commissioned = false\n",
                       "commissioned = false\nrequire_target_coverage = true\n")])
                status, output, graph = describe(
                    work, launcher, env, os.path.join(tmp, "out_wired"), SIM_CONFIG)
                self.assertEqual(status, 0, output)
                self.assertNotIn("error:", output)
                nodes = {n["name"]: n for n in graph["nodes"]}
                self.assertEqual(set(nodes), {"hardware_node", "teleop", "telemetry", existing, added})
                for name, node in nodes.items():
                    self.assertTrue(node["described"], name)

                topics = lambda node_name, kind, observer=None: {
                    s["name"] for s in nodes[node_name]["sources"]
                    if s["kind"] == kind and (observer is None or s["observer"] is observer)
                }
                self.assertLessEqual({f"/{existing}/target/teleop", f"/{added}/target/teleop"},
                                     topics("teleop", "SENDER"))
                self.assertIn(f"/{added}/target/teleop", topics(added, "WATCHER"))
                self.assertNotIn(f"/{added}/target/auto", topics(added, "WATCHER"))
                self.assertIn(f"/{added}/state", topics(added, "SENDER"))
                self.assertLessEqual({f"/{existing}/state", f"/{added}/state"},
                                     topics("telemetry", "WATCHER", observer=True))
                self.assertIn(f"/hw/request/{added}", topics(added, "SENDER"))
                self.assertIn(f"/hw/request/{added}", topics("hardware_node", "FETCHER"))

                edit(os.path.join(work, CONFIG), [("require_target_coverage = true\n", "")])
                edit(os.path.join(work, SIM_CONFIG),
                     [(f'[subsystems.{added}.targets]\nteleop = ["teleop"]\nautonomous = []\n',
                       f'[subsystems.{added}.targets]\nteleop = ["teleop"]\nautonomous = ["auto"]\n')])
                status, output, graph_auto = describe(
                    work, launcher, env, os.path.join(tmp, "out_auto"), SIM_CONFIG)
                self.assertEqual(status, 0, output)
                self.assertNotIn("error:", output)
                added_watchers = {
                    s["name"] for n in graph_auto["nodes"] if n["name"] == added
                    for s in n["sources"] if s["kind"] == "WATCHER"
                }
                self.assertLessEqual({f"/{added}/target/teleop", f"/{added}/target/auto"},
                                     added_watchers)

    # REQ-DEV-23
    def test_refuses_a_bad_name_or_an_existing_directory(self):
        with tempfile.TemporaryDirectory() as root:
            for name in ("My_robot", "my-robot", "hw", "robot_", "sys"):
                with self.subTest(name=name), \
                        self.assertRaisesRegex(new_subsystem.Refused, "robot name"):
                    new_robot.plan(root, name, "wrist", "py")
            with self.assertRaisesRegex(new_subsystem.Refused, "node name 'tgt'"):
                new_robot.plan(root, "my_robot", "tgt", "py")
            os.makedirs(os.path.join(root, "taken"))
            with self.assertRaisesRegex(new_subsystem.Refused, "already exists"):
                new_robot.plan(root, "taken", "wrist", "py")
            with self.assertRaisesRegex(new_subsystem.Refused, "outside the workspace"):
                new_robot.plan(root, "my_robot", "wrist", "py", parent="..")
            self.assertEqual(os.listdir(root), ["taken"])

    # REQ-DEV-23, REQ-SAFE-27: --dir outside robot code is refused.
    def test_dir_outside_robot_code_is_refused(self):
        with tempfile.TemporaryDirectory() as root:
            for top in ("bench", "studio", "tools", "talOS", "docs"):
                os.makedirs(os.path.join(root, top))
            os.symlink(os.path.join(root, "tools"), os.path.join(root, "bench", "linked"))
            for parent in ("studio/x", "tools/x", "talOS/x", "third_party",
                           "docs", "controller_processor/x", "robots",
                           "bench/../tools", "bench/linked",
                           os.path.join(root, "bench"), "/tmp"):
                with self.subTest(parent=parent), \
                        self.assertRaisesRegex(new_subsystem.Refused, "bench/, examples/"):
                    new_robot.plan(root, "my_robot", None, None, parent=parent)
            self.assertEqual(sorted(os.listdir(os.path.join(root, "bench"))), ["linked"])

    # REQ-DEV-23, REQ-SAFE-27: --dir under robot code is scanned as robot code.
    def test_dir_under_robot_code_is_scanned_as_robot_code(self):
        with tempfile.TemporaryDirectory() as work:
            for top in ("bench", "examples"):
                os.makedirs(os.path.join(work, top))
            for parent in ("examples", "./bench/rigs"):
                with self.subTest(parent=parent):
                    writes, _ = new_robot.plan(work, "my_robot", None, None, parent=parent)
                    files = sorted(os.path.relpath(path, work) for path, _, _ in writes)
                    top = parent.removeprefix("./").split("/")[0]
                    self.assertIn(
                        f"{parent.removeprefix('./')}/my_robot/main_processor/configuration/robot.toml",
                        files)
                    self.assertIn(top, check_layers.NODE_ROOTS)
                    self.assertTrue(all(check_layers._is_in_scanned_tree(p) for p in files), files)
                    out = io.StringIO()
                    self.assertEqual(
                        check_layers.run_layer_mapping_checks(files + ["talOS/node/BUILD"], out=out),
                        0, out.getvalue())
            write_tree(work, {f"bot/{check_layers.ROBOT_CONFIG}": "[robot]\n"})
            self.assertIsNone(new_robot.check_dir(work, "bot/rigs"))
            self.assertIsNotNone(new_robot.check_dir(work, "robots"))

    # REQ-DEV-23: checkout reached through a symlink uses the given path.
    def test_the_workspace_reached_through_a_symlink(self):
        with tempfile.TemporaryDirectory() as tmp:
            os.makedirs(os.path.join(tmp, "real", "examples"))
            work = os.path.join(tmp, "link")
            os.symlink(os.path.join(tmp, "real"), work)
            writes, _ = new_robot.plan(work, "my_robot", None, None, parent="examples")
            files = [os.path.relpath(path, work) for path, _, _ in writes]
            self.assertIn("examples/my_robot/main_processor/configuration/robot.toml", files)
            out = io.StringIO()
            with mock.patch.dict(os.environ, {"BUILD_WORKSPACE_DIRECTORY": work}), \
                    contextlib.redirect_stdout(out):
                self.assertEqual(
                    new_robot.main(["my_robot", "--no-mechanism", "--dir", "examples"]), 0)
            wrote = [line.removeprefix("wrote ")
                     for line in out.getvalue().splitlines() if line.startswith("wrote ")]
            self.assertEqual(sorted(wrote), sorted(files))


FIXTURE_MODULE = '''module(
    name = "robot",
    version = "0.1.0",
)

bazel_dep(name = "talos", version = "0.1.0")
local_path_override(
    module_name = "talos",
    path = "../..",
)

studio_web(
    name = "studio_web",
    path = "../../bazel-bin/studio/dist",
)
'''

FIXTURE_BAZELRC = '''# talOS's flags.
import %workspace%/../../talos.bazelrc

build:release --workspace_status_command=../../tools/workspace_status.sh
'''

FIXTURE_ROBOT = '''[robot]
name = "robot_repo"
hardware_node = "@talos//talOS/bridge:hardware_node"

[[subsystems]]
name = "teleop"
path = "subsystems/teleop.toml"

[[subsystems]]
name = "telemetry"
path = "subsystems/telemetry.toml"

[[subsystems]]
name = "roller"
path = "subsystems/roller.toml"

[[subsystems]]
name = "gate"
path = "subsystems/gate.toml"
'''

FIXTURE_MANIFEST = '''"""Generated from robot.toml by @talos//tools:sync_manifest. Do not edit.

Regenerate after changing the config:

    bazel run @talos//tools:sync_manifest -- robot.toml
"""

# Every node label robot.toml launches.
NODES = [
    "//gate:node",
    "//roller:node",
    "@talos//talOS/telemetry:node",
    "@talos//talOS/teleop:node",
]

# Every file robot.toml reads besides itself.
CONFIG_FILES = [
    "//:subsystems/gate.toml",
    "//:subsystems/roller.toml",
    "//:subsystems/telemetry.toml",
    "//:subsystems/teleop.toml",
]
'''


def subsystem(name, node):
    return f'[subsystem]\nname = "{name}"\nnode = "{node}"\nperiod_us = 20000\n'


def fake_talos(tmp, tracked=True):
    talos = os.path.join(tmp, "talos")
    fixture = os.path.join(talos, new_robot.FIXTURE)
    files = {
        ".bazelrc": FIXTURE_BAZELRC,
        "MODULE.bazel": FIXTURE_MODULE,
        "robot.toml": FIXTURE_ROBOT,
        "robot_manifest.bzl": FIXTURE_MANIFEST,
        "subsystems/teleop.toml": subsystem("teleop", "@talos//talOS/teleop:node"),
        "subsystems/telemetry.toml": subsystem("telemetry", "@talos//talOS/telemetry:node"),
        "subsystems/roller.toml": subsystem("roller", "//roller:node"),
        "subsystems/gate.toml": subsystem("gate", "//gate:node"),
    }
    for key in new_robot.TEMPLATE:
        path = key + "BUILD.bazel" if key.endswith("/") else key
        files.setdefault(path, f"# {path}\n")
    write_tree(fixture, files)
    if tracked:
        git(talos, "init", "-q")
        git(talos, "add", "-A")
    return talos, fixture


def git(work, *args):
    subprocess.run(["git", "-C", work, *args], check=True, capture_output=True)


class RobotRepositoryTest(unittest.TestCase):
    """--standalone: a robot repository copied from talOS's fixture."""

    # REQ-DEV-23
    def test_repository_is_the_fixture_without_its_mechanisms(self):
        with tempfile.TemporaryDirectory() as tmp:
            talos, fixture = fake_talos(tmp)
            target = os.path.join(tmp, "robots", "my_robot")
            files = {rel_path(target, path): content for path, content in
                     new_robot.plan_repository(talos, target, "my_robot")}
            self.assertEqual(sorted(files), [
                ".bazelignore", ".bazelrc", ".bazelversion",
                ".github/workflows/ci.yaml", ".gitignore", "BUILD.bazel",
                "MODULE.bazel", "README.md", "bundle_install_test.py",
                "deploy.toml", "prepush.sh", "robot", "robot.toml",
                "robot_manifest.bzl", "studio_test.py",
                "subsystems/telemetry.toml", "subsystems/teleop.toml",
                "talos_pin_test.py"])
            for path, action in new_robot.TEMPLATE.items():
                if action == new_robot.COPY:
                    self.assertEqual(
                        files[path], open(os.path.join(fixture, path), encoding="utf-8").read(), path)
            module = files["MODULE.bazel"]
            self.assertIn('name = "my_robot"', module)
            override, pages = re_paths(module)
            self.assertEqual(os.path.normpath(os.path.join(target, override)), talos)
            self.assertEqual(os.path.normpath(os.path.join(target, pages)),
                             os.path.join(talos, "bazel-bin", "studio", "dist"))
            imported, script = re_bazelrc_paths(files[".bazelrc"])
            self.assertEqual(os.path.normpath(imported.replace("%workspace%", target)),
                             os.path.join(talos, "talos.bazelrc"))
            self.assertEqual(os.path.normpath(os.path.join(target, script)),
                             os.path.join(talos, "tools", "workspace_status.sh"))
            self.assertIn('name = "my_robot"', files["robot.toml"])
            for gone in ("roller", "gate"):
                self.assertNotIn(gone, files["robot.toml"])
                self.assertNotIn(gone, files["robot_manifest.bzl"])
            readme = files["README.md"]
            for needle in ("bazel build //studio:web_dist",
                           "bazel test --test_env=TALOS_REQUIRE_STUDIO_PAGES=1 //...",
                           "STUDIO_STAMP.txt"):
                self.assertIn(needle, readme)
            write_tree(target, files)
            nodes, read = sync_manifest.resolve(target, "robot.toml")
            self.assertEqual(nodes, ["@talos//talOS/telemetry:node", "@talos//talOS/teleop:node"])
            self.assertEqual(sorted(read), ["subsystems/telemetry.toml", "subsystems/teleop.toml"])

    # REQ-DEV-23
    def test_refuses_a_directory_in_talos_or_a_used_one(self):
        with tempfile.TemporaryDirectory() as tmp:
            talos, _ = fake_talos(tmp)
            used = os.path.join(tmp, "used")
            write_tree(used, {"notes.txt": "mine\n"})
            for target in (talos, os.path.join(talos, "robots", "my_robot"),
                           used, os.path.join(used, "notes.txt")):
                with self.subTest(target=target), self.assertRaises(new_subsystem.Refused):
                    new_robot.plan_repository(talos, target, "my_robot")
            self.assertFalse(os.path.exists(os.path.join(talos, "robots")))
            self.assertEqual(os.listdir(used), ["notes.txt"])

    # REQ-DEV-23
    def test_refuses_symlink_target_before_write(self):
        with tempfile.TemporaryDirectory() as tmp:
            talos, _ = fake_talos(tmp)
            empty_dir = os.path.join(tmp, "empty_dir")
            os.makedirs(empty_dir)
            link_to_empty = os.path.join(tmp, "link_to_empty")
            os.symlink(empty_dir, link_to_empty)
            dangling = os.path.join(tmp, "dangling")
            os.symlink(os.path.join(tmp, "nowhere"), dangling)
            for label, target in (("dangling", dangling),
                                  ("link_to_empty", link_to_empty),
                                  ("link_to_empty_slash", link_to_empty + os.sep)):
                with self.subTest(case=label), \
                        self.assertRaisesRegex(new_subsystem.Refused, "symbolic link"):
                    new_robot.plan_repository(talos, target, "my_robot")
            with self.assertRaisesRegex(new_subsystem.Refused, "symbolic link"):
                new_robot.write_repository(link_to_empty, [])
            self.assertTrue(os.path.islink(link_to_empty))
            self.assertEqual(os.listdir(empty_dir), [])

    # REQ-DEV-23
    def test_a_fixture_the_template_does_not_match_refuses_the_copy(self):
        add = lambda fixture, path: write_tree(fixture, {path: "# new\n"})
        remove = lambda fixture, path: os.remove(os.path.join(fixture, path))
        edit_module = lambda fixture, path: edit(
            os.path.join(fixture, path),
            [('    path = "../..",\n', '    path = "../../..",\n')])
        cases = (
            ("add", add, "intake/BUILD.bazel"),
            ("add", add, "talos_test.py"),
            ("add", add, "subsystems/intake.toml"),
            ("remove", remove, "studio_test.py"),
            ("edit_module", edit_module, "MODULE.bazel"),
        )
        for label, change, path in cases:
            with self.subTest(change=label, path=path), tempfile.TemporaryDirectory() as tmp:
                talos, fixture = fake_talos(tmp)
                change(fixture, path)
                git(talos, "add", "-A")
                target = os.path.join(tmp, "my_robot")
                with self.assertRaisesRegex(new_subsystem.Refused, re.escape(path)):
                    new_robot.plan_repository(talos, target, "my_robot")
                self.assertFalse(os.path.exists(target))

    # REQ-DEV-23
    def test_an_untracked_file_in_the_fixture_is_not_copied_or_refused(self):
        for tracked in (True, False):
            with self.subTest(tracked=tracked), tempfile.TemporaryDirectory() as tmp:
                talos, fixture = fake_talos(tmp, tracked)
                write_tree(fixture, {".DS_Store": "finder\n", "intake/BUILD.bazel": "#\n"})
                target = os.path.join(tmp, "my_robot")
                paths = [rel_path(target, path) for path, _ in
                         new_robot.plan_repository(talos, target, "my_robot")]
                self.assertNotIn(".DS_Store", paths)
                self.assertNotIn("intake/BUILD.bazel", paths)

    # REQ-DEV-23
    def test_talos_path_is_absolute_only_when_sharing_just_the_root(self):
        self.assertEqual(new_robot.talos_path("/home/a/talos", "/home/a/r"), ("../talos", False))
        self.assertEqual(new_robot.talos_path("/home/a/talos", "/tmp/r"), ("/home/a/talos", True))
        self.assertEqual(
            re_bazelrc_paths(new_robot.substitute(
                ".bazelrc", FIXTURE_BAZELRC, "my_robot", "/home/a/talos")),
            ("/home/a/talos/talos.bazelrc", "/home/a/talos/tools/workspace_status.sh"))

    # REQ-DEV-23
    def test_a_write_that_fails_leaves_nothing_at_the_directory(self):
        with tempfile.TemporaryDirectory() as tmp:
            talos, _ = fake_talos(tmp)
            target = os.path.join(tmp, "robots", "my_robot")
            writes = new_robot.plan_repository(talos, target, "my_robot")
            real_open, opened = open, []

            def failing_open(*args, **kwargs):
                opened.append(args[0])
                if len(opened) == 3:
                    raise OSError(28, "No space left on device")
                return real_open(*args, **kwargs)

            with mock.patch("builtins.open", failing_open), \
                    self.assertRaises(new_subsystem.Refused):
                new_robot.write_repository(target, writes)
            self.assertEqual(len(opened), 3)
            self.assertEqual(os.listdir(os.path.join(tmp, "robots")), [])
            locked = os.path.join(tmp, "locked")
            os.makedirs(locked)
            os.chmod(locked, 0o500)
            try:
                with self.assertRaises(new_subsystem.Refused):
                    new_robot.write_repository(os.path.join(locked, "my_robot"), writes)
            finally:
                os.chmod(locked, 0o700)
            self.assertEqual(os.listdir(locked), [])

    # REQ-DEV-23
    def test_a_directory_reached_through_a_symlink_is_written(self):
        with tempfile.TemporaryDirectory() as tmp:
            talos, _ = fake_talos(tmp)
            os.makedirs(os.path.join(tmp, "real"))
            os.symlink(os.path.join(tmp, "real"), os.path.join(tmp, "link"))
            target = os.path.join(tmp, "link", "my_robot")
            expected = sorted(rel_path(target, path) for path, _ in
                              new_robot.plan_repository(talos, target, "my_robot"))
            with mock.patch.object(new_subsystem, "talos_checkout", return_value=talos), \
                    mock.patch.dict(os.environ, {"BUILD_WORKSPACE_DIRECTORY": talos,
                                                 "BUILD_WORKING_DIRECTORY": tmp}), \
                    mock.patch("sys.stdout"), \
                    mock.patch("sys.stderr", new_callable=io.StringIO) as err:
                code = new_robot.main(["my_robot", "--standalone", os.path.join("link", "my_robot")])
            self.assertEqual(code, 0, f"{target}: {err.getvalue()}")
            written = sorted(rel_path(target, os.path.join(d, n))
                             for d, _, names in os.walk(target) for n in names)
            self.assertEqual(written, expected)
            self.assertEqual(os.listdir(os.path.join(tmp, "real")), ["my_robot"])

    # REQ-DEV-23, REQ-DEV-33: Next: instructs Commissioned-By and standalone CI.
    def test_next_steps_instruct_commissioned_by_trailer_and_standalone_ci(self):
        repo_next = new_robot.repository_next_steps("/tmp/my_robot", "/tmp/talos")
        for steps in (
            new_robot.next_steps("my_robot", None, None, "velocity", None),
            new_robot.next_steps("my_robot", "intake", 1, "velocity", "cpp"),
            repo_next,
        ):
            self.assertIn("Commissioned-By: <name>", steps)
        for needle in (".github/workflows/ci.yaml", "./robot", "deploy.toml"):
            self.assertIn(needle, repo_next)
        for needle in (".github/workflows/ci.yaml", "`robot`", "`deploy.toml`"):
            self.assertIn(needle, new_robot.REPOSITORY_README)

    # REQ-DEV-23, REQ-OPS-56: standalone robot repos ship executable ./robot & deploy.toml.
    def test_write_repository_marks_robot_wrapper_executable(self):
        with tempfile.TemporaryDirectory() as tmp:
            talos, _ = fake_talos(tmp)
            target = os.path.join(tmp, "my_robot")
            new_robot.write_repository(target, new_robot.plan_repository(talos, target, "my_robot"))
            robot_script = os.path.join(target, "robot")
            self.assertTrue(os.path.isfile(robot_script))
            self.assertTrue(os.access(robot_script, os.X_OK), "robot wrapper must be executable")
            self.assertTrue(os.path.isfile(os.path.join(target, "deploy.toml")))


def rel_path(base, path):
    return os.path.relpath(path, base).replace(os.sep, "/")


def re_bazelrc_paths(bazelrc):
    (imported,) = re.findall(r"^import (\S+)$", bazelrc, re.MULTILINE)
    (script,) = re.findall(r"--workspace_status_command=(\S+)$", bazelrc, re.MULTILINE)
    return imported, script


def re_paths(module):
    return re.findall(r'^    path = "([^"]*)",$', module, re.MULTILINE)


if __name__ == "__main__":
    unittest.main()
