"""Unit tests for --type roller, --wire-sim, guidance, and doc links."""

import contextlib
import io
import os
import posixpath
import tempfile
import tomllib
import unittest
from unittest import mock

from tools import new_subsystem


def _write_tree(root, files):
    for rel_path, content in files.items():
        full = os.path.join(root, rel_path)
        os.makedirs(os.path.dirname(full), exist_ok=True)
        with open(full, "w", encoding="utf-8") as f:
            f.write(content)


def _snapshot(directory):
    tree = {}
    for current, _, names in os.walk(directory):
        for name in names:
            path = os.path.join(current, name)
            with open(path, "rb") as f:
                tree[os.path.relpath(path, directory)] = f.read()
    return tree


class RollerAndWireSimTest(unittest.TestCase):
    # REQ-DEV-01, REQ-SAFE-38, REQ-SAFE-46: --type roller picks free CAN id
    # and free DIO, leaves voltages/slot0 all zero, comments the INTAKE teleop
    # binding, writes empty [targets] under require_target_coverage = true,
    # and generates a schema carrying sensor_connected, piece_present, enabled.
    def test_plan_scaffolds_roller_with_safe_zero_defaults_and_free_ids(self):
        for lang in ("cpp", "py"):
            with self.subTest(lang=lang), tempfile.TemporaryDirectory() as root:
                cfg = "bot/main_processor/configuration"
                _write_tree(root, {
                    f"{cfg}/BUILD": "",
                    f"{cfg}/robot.toml": (
                        '[robot]\nname = "bot"\n'
                        'require_target_coverage = true\n\n'
                        '[[subsystems]]\nname = "shooter"\n'
                        'path = "subsystems/shooter.toml"\n'
                    ),
                    f"{cfg}/subsystems/shooter.toml": (
                        '[subsystem]\nname = "shooter"\n'
                        'node = "//bot/main_processor/shooter:node"\n'
                        '[motors.flywheel]\ncan_id = 1\n'
                        '[digital_inputs.beam]\ndio = 0\n'
                    ),
                })
                writes, can_id = new_subsystem.plan(
                    root, "bot", "intake", lang, kind="roller")
                self.assertEqual(can_id, 2)
                by_rel = {
                    os.path.relpath(p, root).replace(os.sep, "/"): c
                    for p, _, c in writes
                }
                sub_text = by_rel[f"{cfg}/subsystems/intake.toml"]
                sub = tomllib.loads(sub_text)
                self.assertEqual(sub["motors"]["intake"]["can_id"], 2)
                self.assertEqual(
                    set(sub["motors"]["intake"]["slot0"].values()), {0.0})
                self.assertEqual(
                    sub["digital_inputs"]["intake_sensor"]["dio"], 1)
                params = sub["intake"]
                self.assertEqual(params["sensor"], "intake_sensor")
                self.assertEqual(params["intake_v"], 0.0)
                self.assertEqual(params["eject_v"], 0.0)
                self.assertEqual(params["feed_v"], 0.0)
                self.assertGreater(params["eject_us"], 0)
                self.assertGreater(params["feed_us"], 0)
                self.assertNotIn("teleop", sub)
                self.assertIn('# while_held = { command = "INTAKE" }',
                              sub_text)
                self.assertEqual(
                    sub["targets"],
                    {"teleop": [], "autonomous": [], "test": []})

                fbs = by_rel["bot/main_processor/intake/intake_message.fbs"]
                for token in (
                    "enum IntakeCommand : ubyte",
                    "IDLE = 0",
                    "INTAKE = 1",
                    "EJECT = 2",
                    "FEED = 3",
                    "struct IntakeTarget",
                    "struct IntakeState",
                    "sensor_connected:bool",
                    "piece_present:bool",
                    "enabled:bool",
                ):
                    self.assertIn(token, fbs)

    # REQ-DEV-01, REQ-DEV-02, REQ-SAFE-38: roller refuses reserved subsystem
    # file keys, refuses --raw, and works with --standalone.
    def test_roller_name_guard_raw_refusal_and_standalone_defaults(self):
        for reserved in ("targets", "motor", "subsystem"):
            for lang in ("cpp", "py"):
                with self.subTest(reserved=reserved, lang=lang):
                    self.assertIsNotNone(
                        new_subsystem.check_kind(reserved, lang, "roller"))
        self.assertIsNone(new_subsystem.check_kind("intake", "cpp", "roller"))

        with contextlib.redirect_stderr(io.StringIO()) as err, \
                self.assertRaises(SystemExit) as exit_:
            new_subsystem.main(["intake", "--lang", "cpp", "--type", "roller",
                                "--raw"])
        self.assertEqual(exit_.exception.code, 2)
        self.assertIn("--raw", err.getvalue())

        files = new_subsystem.package_files(
            "intake", "cpp", standalone=True, kind="roller")
        defaults = tomllib.loads(files["defaults.toml"])
        self.assertEqual(defaults["intake"]["sensor"], "intake_sensor")
        self.assertEqual(defaults["intake"]["intake_v"], 0.0)
        self.assertIn("intake_sensor", defaults["digital_inputs"])
        steps = new_subsystem.standalone_next_steps(
            "/tmp/intake", "intake", kind="roller")
        self.assertIn("intake_v", steps)

    # REQ-DEV-01, REQ-SAFE-38, REQ-SAFE-40: simulation_block for roller sets
    # sim voltages, INTAKE teleop binding, and teleop target lane.
    def test_roller_simulation_block_sets_intake_binding_and_voltages(self):
        block = new_subsystem.simulation_block(
            "intake", "roller", button=5, config="robot.toml")
        parsed = tomllib.loads(block)
        sub = parsed["subsystems"]["intake"]
        self.assertEqual(
            sub["teleop"]["bindings"],
            [{"button": 5, "while_held": {"command": "INTAKE"}}])
        self.assertEqual(sub["targets"], {"teleop": ["teleop"],
                                          "autonomous": []})
        self.assertGreater(sub["intake"]["intake_v"], 0.0)
        self.assertLess(sub["intake"]["eject_v"], 0.0)
        self.assertGreater(sub["intake"]["feed_v"], 0.0)
        self.assertGreater(sub["intake"]["hold_v"], 0.0)

    # REQ-DEV-01, REQ-SAFE-40: --wire-sim appends simulation_block ONLY to the
    # simulation_only = true config (robot_physics_sim.toml or robot_sim.toml),
    # keeps subsystems/<name>.toml completely untuned/commented/empty-targets,
    # keeps robot.toml/robot_field.toml free of sim values, updates manifests,
    # and updates Next: guidance so students are not asked to copy-paste TOML.
    def test_wire_sim_appends_only_to_simulation_only_config(self):
        cfg = "main_processor/configuration"
        for sim_name, kind in (
            ("robot_physics_sim.toml", "roller"),
            ("robot_sim.toml", "position"),
            ("custom_sim.toml", "velocity"),
        ):
            with self.subTest(sim_name=sim_name, kind=kind), \
                    tempfile.TemporaryDirectory() as root, \
                    mock.patch.object(new_subsystem.sync_manifest,
                                      "current_repository",
                                      return_value="talos+"):
                _write_tree(root, {
                    "MODULE.bazel": 'module(name = "demo")\n',
                    "BUILD.bazel": "",
                    "tools/source_lints.sh": "#!/usr/bin/env bash\n",
                    f"{cfg}/BUILD": (
                        'exports_files(glob(["*.toml", "subsystems/*.toml"]))\n'
                    ),
                    f"{cfg}/config_golden_test.cc": "// invariants\n",
                    f"{cfg}/robot.toml": (
                        '[robot]\nname = "demo"\n'
                        'require_target_coverage = true\n\n'
                        '[[subsystems]]\nname = "teleop"\n'
                        'path = "subsystems/teleop.toml"\n'
                    ),
                    f"{cfg}/robot_field.toml": 'include = "robot.toml"\n',
                    f"{cfg}/{sim_name}": (
                        'include = "robot.toml"\n\n'
                        '[robot]\nsimulation_only = true\n'
                    ),
                    f"{cfg}/subsystems/teleop.toml": (
                        '[subsystem]\nname = "teleop"\n'
                        'node = "@talos//talOS/teleop:node"\n'
                        'period_us = 20000\n'
                    ),
                })
                for config in (f"{cfg}/robot.toml", f"{cfg}/robot_field.toml",
                               f"{cfg}/{sim_name}"):
                    new_subsystem.sync_manifest.write(root, config)

                # --dry-run shows the diff and leaves disk completely untouched.
                before = _snapshot(root)
                dry_out = io.StringIO()
                with mock.patch.dict(os.environ,
                                     BUILD_WORKSPACE_DIRECTORY=root), \
                        contextlib.redirect_stdout(dry_out), \
                        contextlib.redirect_stderr(dry_out):
                    code = new_subsystem.main([
                        "intake", "--lang", "cpp", "--type", kind,
                        "--wire-sim", "--dry-run",
                    ])
                self.assertEqual(code, 0, dry_out.getvalue())
                self.assertEqual(_snapshot(root), before)
                self.assertIn(f"b/{cfg}/{sim_name}", dry_out.getvalue())

                # Real run writes package, subsystem, manifests, and sim config.
                out = io.StringIO()
                with mock.patch.dict(os.environ,
                                     BUILD_WORKSPACE_DIRECTORY=root), \
                        contextlib.redirect_stdout(out), \
                        contextlib.redirect_stderr(out):
                    code = new_subsystem.main([
                        "intake", "--lang", "cpp", "--type", kind,
                        "--wire-sim",
                    ])
                steps = out.getvalue()
                self.assertEqual(code, 0, steps)

                # CRITICAL SAFETY INVARIANT: subsystems/intake.toml is 100%
                # uncommissioned (zero gains/voltages, commented binding,
                # empty [targets]); robot.toml and robot_field.toml never
                # include the sim config.
                with open(os.path.join(root, cfg, "subsystems", "intake.toml"),
                          encoding="utf-8") as f:
                    sub_text = f.read()
                self.assertIn("@talos//tools:new_subsystem", sub_text)
                sub = tomllib.loads(sub_text)
                self.assertNotIn("teleop", sub)
                self.assertEqual(
                    sub["targets"],
                    {"teleop": [], "autonomous": [], "test": []})
                for motor in sub["motors"].values():
                    self.assertEqual(set(motor["slot0"].values()), {0.0})
                if kind == "roller":
                    self.assertEqual(sub["intake"]["intake_v"], 0.0)
                    self.assertEqual(sub["intake"]["eject_v"], 0.0)
                    self.assertEqual(sub["intake"]["feed_v"], 0.0)

                for real_cfg in (f"{cfg}/robot.toml", f"{cfg}/robot_field.toml"):
                    eff, _ = new_subsystem.sync_manifest.effective(
                        root, real_cfg)
                    self.assertNotIn("teleop", eff["intake"])
                    self.assertEqual(
                        new_subsystem.sync_manifest.check(root, real_cfg), "")

                sim_eff, _ = new_subsystem.sync_manifest.effective(
                    root, f"{cfg}/{sim_name}")
                self.assertIn("teleop", sim_eff["intake"])
                self.assertEqual(
                    sim_eff["intake"]["targets"]["teleop"], ["teleop"])
                self.assertEqual(
                    new_subsystem.sync_manifest.check(
                        root, f"{cfg}/{sim_name}"), "")

                # Guidance: names updated sim config, omits copy-paste prompt,
                # includes source_lints.sh and Commissioned-By trailer, and
                # avoids claiming config_golden_test.cc pins CAN IDs.
                self.assertIn(
                    f"Simulation wiring was appended to {cfg}/{sim_name} "
                    "(--wire-sim)", steps)
                self.assertNotIn("append these lines to", steps)
                self.assertIn("bash tools/source_lints.sh", steps)
                self.assertIn(
                    'git commit --trailer "Commissioned-By: <name>"', steps)
                self.assertNotIn("pins the hardware config", steps)
                self.assertIn("config_golden_test.cc", steps)

    # REQ-DEV-01, REQ-SAFE-40: in a fresh dependent robot repository with no
    # robot_sim.toml yet, --wire-sim appends simulation_block to the newly
    # created simulation_only = true robot_sim.toml and keeps its manifest synced.
    def test_wire_sim_wires_newly_created_dependent_robot_sim_config(self):
        with tempfile.TemporaryDirectory() as root, \
                mock.patch.object(new_subsystem.sync_manifest,
                                  "current_repository",
                                  return_value="talos+"):
            _write_tree(root, {
                "MODULE.bazel": 'module(name = "fresh")\n',
                "BUILD.bazel": (
                    'load("@talos//talOS/build:contract.bzl", "talos_sim")\n'
                    'load(":robot_manifest.bzl", "CONFIG_FILES", "NODES")\n\n'
                    'talos_sim(\n    name = "sim",\n    config = "robot.toml",\n'
                    '    data = CONFIG_FILES,\n    nodes = NODES,\n)\n'
                ),
                "robot.toml": (
                    '[robot]\nname = "fresh"\n\n[[subsystems]]\n'
                    'name = "teleop"\npath = "subsystems/teleop.toml"\n'
                ),
                "subsystems/teleop.toml": (
                    '[subsystem]\nname = "teleop"\n'
                    'node = "@talos//talOS/teleop:node"\nperiod_us = 20000\n'
                ),
            })
            new_subsystem.sync_manifest.write(root, "robot.toml")
            out = io.StringIO()
            with mock.patch.dict(os.environ, BUILD_WORKSPACE_DIRECTORY=root), \
                    contextlib.redirect_stdout(out), \
                    contextlib.redirect_stderr(out):
                code = new_subsystem.main([
                    "intake", "--lang", "py", "--type", "roller", "--wire-sim",
                ])
            steps = out.getvalue()
            self.assertEqual(code, 0, steps)
            self.assertIn(
                "Simulation wiring was appended to robot_sim.toml (--wire-sim)",
                steps)
            self.assertEqual(
                new_subsystem.sync_manifest.check(root, "robot_sim.toml"), "")
            sim_eff, _ = new_subsystem.sync_manifest.effective(
                root, "robot_sim.toml")
            self.assertEqual(
                sim_eff["intake"]["teleop"]["bindings"][0]["while_held"],
                {"command": "INTAKE"})
            real_eff, _ = new_subsystem.sync_manifest.effective(
                root, "robot.toml")
            self.assertNotIn("teleop", real_eff["intake"])
            self.assertEqual(real_eff["intake"]["intake"]["intake_v"], 0.0)

    # REQ-DEV-01, REQ-SAFE-40: --wire-sim fails closed whenever no valid
    # simulation_only = true config exists, when a candidate lacks
    # simulation_only = true, when a real config includes the sim config, or
    # when combined with --type estimator / --standalone.
    def test_wire_sim_fails_closed_on_missing_or_unsafe_configs(self):
        # CLI refusals for --type estimator and --standalone.
        for argv in (
            ["loc", "--lang", "py", "--type", "estimator", "--wire-sim"],
            ["arm", "--lang", "cpp", "--standalone", "/tmp/arm", "--wire-sim"],
        ):
            with self.subTest(argv=argv), \
                    contextlib.redirect_stderr(io.StringIO()) as err, \
                    self.assertRaises(SystemExit) as exit_:
                new_subsystem.main(argv)
            self.assertEqual(exit_.exception.code, 2)
            self.assertIn("--wire-sim", err.getvalue())

        cfg = "bot/main_processor/configuration"
        base_files = {
            f"{cfg}/BUILD": "",
            f"{cfg}/robot.toml": (
                '[robot]\nname = "bot"\n\n[[subsystems]]\n'
                'name = "teleop"\npath = "subsystems/teleop.toml"\n'
            ),
            f"{cfg}/subsystems/teleop.toml": (
                '[subsystem]\nname = "teleop"\n'
                'node = "//talOS/teleop:node"\n'
            ),
        }
        cases = (
            ("no sim config", {}, "no simulation_only = true config"),
            ("missing simulation_only", {
                f"{cfg}/robot_sim.toml": 'include = "robot.toml"\n[robot]\n',
            }, "simulation_only = true"),
            ("simulation_only false", {
                f"{cfg}/robot_physics_sim.toml": (
                    'include = "robot.toml"\n[robot]\nsimulation_only = false\n'
                ),
            }, "simulation_only = true"),
            ("sim does not include robot.toml", {
                f"{cfg}/robot_sim.toml": (
                    '[robot]\nsimulation_only = true\n'
                    '[subsystems.other]\nnode = "//other:node"\n'
                ),
            }, "does not include"),
            ("field config includes sim config", {
                f"{cfg}/robot_sim.toml": (
                    'include = "robot.toml"\n[robot]\nsimulation_only = true\n'
                ),
                f"{cfg}/robot_field.toml": 'include = "robot_sim.toml"\n',
            }, "without simulation_only = true"),
        )
        for label, extra, needle in cases:
            with self.subTest(case=label), \
                    tempfile.TemporaryDirectory() as root:
                _write_tree(root, {**base_files, **extra})
                before = _snapshot(root)
                out = io.StringIO()
                with mock.patch.dict(os.environ,
                                     BUILD_WORKSPACE_DIRECTORY=root), \
                        contextlib.redirect_stdout(out), \
                        contextlib.redirect_stderr(out):
                    code = new_subsystem.main([
                        "intake", "--lang", "cpp", "--robot", "bot",
                        "--wire-sim",
                    ])
                self.assertEqual(code, 1, out.getvalue())
                self.assertIn(needle, out.getvalue())
                self.assertEqual(_snapshot(root), before)

    # REQ-DEV-01, REQ-DEV-33: Next: prints Commissioned-By trailer even for
    # estimators, prints source_lints.sh only when present, and velocity
    # templates point to VelocityMechanism and BadParameterFailsConstruction.
    def test_guidance_commit_trailer_source_lints_and_no_broken_doc_links(self):
        steps_with = new_subsystem.next_steps(
            "bot", "loc", None, kind="estimator", has_source_lints=True)
        steps_without = new_subsystem.next_steps(
            "bot", "loc", None, kind="estimator", has_source_lints=False)
        for steps in (steps_with, steps_without):
            self.assertIn(
                'git commit --trailer "Commissioned-By: <name>"', steps)
        self.assertIn("bash tools/source_lints.sh", steps_with)
        self.assertNotIn("bash tools/source_lints.sh", steps_without)

        broken = (
            "talOS/mechanisms/README.md",
            "docs/FIRST_MECHANISM.md",
            "docs/TESTING.md",
            "talOS/NAMING.md",
            "talOS/teleop/README.md",
        )
        for lang in ("cpp", "py"):
            vel = new_subsystem.package_files("spin", lang, kind="velocity")
            src = vel["spin.h" if lang == "cpp" else "spin.py"]
            tst = vel["node_test.cc" if lang == "cpp" else "node_test.py"]
            self.assertIn("talOS/mechanisms/velocity_mechanism.h", src)
            expected_hint = ("BadParameterFailsConstruction" if lang == "cpp"
                             else "test_bad_parameter_fails_construction")
            self.assertIn(expected_hint, tst)
            for kind, raw in (
                ("velocity", False),
                ("position", False),
                ("position", True),
                ("roller", False),
                ("estimator", False),
            ):
                pkg = new_subsystem.package_files(
                    "unit", lang, kind=kind, raw=raw)
                for rel_path, text in pkg.items():
                    for link in broken:
                        self.assertNotIn(
                            link, text,
                            f"{kind}/{lang}/{rel_path} has broken doc link "
                            f"{link}")

        # Subsystem header uses @TALOS@//tools:new_subsystem (//tools: inside
        # talOS, @talos//tools: in dependent repos).
        for talos, expected in (("", "//tools:new_subsystem"),
                                ("@talos", "@talos//tools:new_subsystem"),
                                ("@my_talos", "@my_talos//tools:new_subsystem")):
            hdr = new_subsystem.fill(
                new_subsystem.SUBSYSTEM_FILE_HEADER,
                PASCAL="Arm", CONFIG="robot.toml", TALOS=talos)
            self.assertIn(expected, hdr)
            if talos:
                self.assertNotIn("by //tools:new_subsystem", hdr)

    # REQ-DEV-01, REQ-DEV-02: scaffolding into a standalone robot repository
    # that has docs/REQUIREMENTS.md reminds the author to register the new
    # package path in docs/REQUIREMENTS.md so //:trace_test and
    # tools/source_lints.sh stay green.
    def test_guidance_warns_about_docs_requirements_in_standalone_robot_repo(self):
        standalone = new_subsystem.Layout(
            config="robot.toml",
            packages="main_processor",
            talos="@talos",
            configs_root="",
        )
        for kind, can_id in (("velocity", 1), ("estimator", None)):
            with_req = new_subsystem.next_steps(
                standalone, "arm", can_id, kind=kind, has_requirements=True)
            self.assertIn("docs/REQUIREMENTS.md", with_req)
            self.assertIn("main_processor/arm", with_req)
            self.assertIn("//:trace_test", with_req)
            self.assertIn("tools/source_lints.sh", with_req)

            without_req = new_subsystem.next_steps(
                standalone, "arm", can_id, kind=kind, has_requirements=False)
            self.assertNotIn("docs/REQUIREMENTS.md", without_req)

            # In-tree talOS robots already have their root in docs/REQUIREMENTS.md.
            in_tree = new_subsystem.next_steps(
                "bot", "arm", can_id, kind=kind, has_requirements=True)
            self.assertNotIn("docs/REQUIREMENTS.md", in_tree)

        # End-to-end check through new_subsystem.main in a standalone robot repo.
        with tempfile.TemporaryDirectory() as root:
            _write_tree(root, {
                "MODULE.bazel": 'module(name = "team_bot")\nbazel_dep(name = "talos", version = "0.1.0")\n',
                "BUILD.bazel": "",
                "robot.toml": (
                    '[robot]\nname = "team_bot"\n'
                    'hardware_node = "@talos//talOS/bridge:hardware_node"\n\n'
                    '[[subsystems]]\nname = "teleop"\npath = "subsystems/teleop.toml"\n'
                ),
                "subsystems/teleop.toml": (
                    '[subsystem]\nname = "teleop"\n'
                    'node = "@talos//talOS/teleop:node"\nperiod_us = 20000\n'
                ),
                "docs/REQUIREMENTS.md": "# Requirements\n\n## Package scope\n",
            })
            out = io.StringIO()
            with mock.patch.object(new_subsystem, "talos_module", return_value="@talos"), \
                 mock.patch.dict(os.environ, BUILD_WORKSPACE_DIRECTORY=root), \
                 contextlib.redirect_stdout(out), \
                 contextlib.redirect_stderr(out):
                code = new_subsystem.main(["intake", "--lang", "cpp", "--dry-run"])
            self.assertEqual(code, 0, out.getvalue())
            self.assertIn("docs/REQUIREMENTS.md", out.getvalue())
            self.assertIn("Register `intake`", out.getvalue())
            self.assertIn("//:trace_test", out.getvalue())
