"""generate_robot: a bad parameter file is refused naming its key, a name a
hardware config accepts is accepted, the model carries the parameter file's
scripted-shooter values, the output is the same bytes whatever the
interpreter's hash seed, and --check passes on a current model and fails on
an edited parameter."""

import copy
import io
import math
import os
import shutil
import subprocess
import sys
import tempfile
import tomllib
import unittest
import xml.etree.ElementTree as ET
from contextlib import redirect_stderr, redirect_stdout

from talOS.simulation.mujoco.robots import generate_robot

HERE = os.path.dirname(os.path.abspath(__file__))
EXAMPLES = os.path.join(HERE, "examples")


def example(name):
    with open(os.path.join(EXAMPLES, name + ".toml"), "rb") as f:
        return tomllib.load(f)


def _set(path, value):
    def edit(p):
        *parents, last = path
        for k in parents:
            p = p[k]
        p[last] = value
    return edit


def _delete(path):
    def edit(p):
        *parents, last = path
        for k in parents:
            p = p[k]
        del p[last]
    return edit


class RefusalTest(unittest.TestCase):
    # (what, example, edit, the key the refusal names)
    CASES = [
        ("unknown key", "shooter_rig", _set(["flywheel", "colour"], "red"),
         "flywheel.colour"),
        ("missing key", "shooter_rig", _delete(["flywheel", "radius_m"]),
         "flywheel.radius_m"),
        ("not a number", "shooter_rig", _set(["frame", "width_m"], "wide"),
         "frame.width_m"),
        ("bumper above the piece's equator", "shooter_rig",
         _set(["bumpers", "bottom_m"], 0.08), "bumpers.bottom_m"),
        ("nine preloads", "shooter_rig",
         lambda p: p["preload"]["positions_m"].append([0.25, 0.18, 0.32]),
         "preload.positions_m"),
        ("a preload in the hopper floor", "shooter_rig",
         _set(["preload", "positions_m", 1, 2], 0.15),
         "preload.positions_m[1]"),
        ("two preloads overlapping", "shooter_rig",
         _set(["preload", "positions_m", 7], [0.065, -0.06, 0.353]),
         "preload.positions_m[7]"),
        ("no room for the pocket behind the feeder", "shooter_rig",
         _set(["feeder", "x_m"], -0.25), "feeder.x_m"),
        ("an intake wider than the hopper", "swerve_robot",
         _set(["intake", "width_m"], 0.6), "intake.width_m"),
        ("a step without an intake", "shooter_rig",
         _set(["hopper", "step_m"], 0.05), "hopper.step_m"),
        ("a wall too low for the fence", "swerve_robot",
         _set(["hopper", "wall_top_m"], 0.33), "hopper.wall_top_m"),
        ("a floor that falls below the belly pan", "shooter_rig",
         _set(["hopper", "floor_slope_deg"], 30.0), "hopper.floor_slope_deg"),
        ("an exit inside the hood", "shooter_rig",
         _set(["flywheel", "exit_offset_m"], 0.0), "flywheel.exit_offset_m"),
        ("a name with a newline", "shooter_rig",
         _set(["beam_breaks", 0, "name"], "intake\nbeam"),
         "beam_breaks[0].name"),
        ("a preload outside the hopper", "shooter_rig",
         _set(["preload", "positions_m", 0], [2.5, 0.0, 0.3]),
         "preload.positions_m[0]"),
        ("a beam named as a motor", "shooter_rig",
         _set(["beam_breaks", 1, "name"], "flywheel"), "beam_breaks[1].name"),
        ("two modules at one position", "swerve_robot",
         _set(["swerve", "modules", 1, "y_m"], 0.30), "swerve.modules[1]"),
        ("two wheels overlapping", "swerve_robot",
         _set(["swerve", "modules", 1, "y_m"], 0.22), "swerve.modules[1]"),
        ("two swerve modules", "swerve_robot",
         lambda p: p["swerve"]["modules"].__delitem__(slice(2, None)),
         "swerve.modules"),
        ("modules on one line", "swerve_robot",
         lambda p: [m.update(y_m=0.0, x_m=x) for m, x in
                    zip(p["swerve"]["modules"], (0.3, 0.1, -0.1, -0.3))],
         "swerve.modules"),
        ("two modules of one name", "swerve_robot",
         _set(["swerve", "modules", 1, "name"], "front_left"),
         "swerve.modules[1].name"),
        ("a motor no part drives", "shooter_rig",
         _set(["motors", "climber"], {"gear": 1.0,
                                      "rotor_inertia_kg_m2": 1e-4}),
         "motors.climber"),
        ("a part naming an undeclared motor", "shooter_rig",
         _set(["flywheel", "motor"], "shooter"), "flywheel.motor"),
        ("parts heavier than the robot", "swerve_robot",
         _set(["robot", "mass_kg"], 5.0), "robot.mass_kg"),
        ("a welded root with swerve", "swerve_robot",
         _set(["robot", "root"], "welded"), "swerve"),
        ("hood start at exit end", "shooter_rig",
         _set(["flywheel", "hood_start_deg"], 30.0),
         "flywheel.hood_start_deg"),
        ("hood start past exit end", "shooter_rig",
         _set(["flywheel", "hood_start_deg"], 45.0),
         "flywheel.hood_start_deg"),
        ("hopper wall below floor front", "shooter_rig",
         lambda p: p["hopper"].update(
             floor_front_m=0.80, floor_slope_deg=40.0, wall_top_m=0.70),
         "hopper.wall_top_m"),
        ("belly clearance at chassis box top", "shooter_rig",
         _set(["frame", "belly_clearance_m"], 0.30),
         "frame.belly_clearance_m"),
        ("non-finite mass", "shooter_rig",
         _set(["robot", "mass_kg"], math.nan), "robot.mass_kg"),
        ("negative motor gear", "shooter_rig",
         _set(["motors", "flywheel", "gear"], -1.0), "motors.flywheel.gear"),
        ("rotor armature overflow", "shooter_rig",
         _set(["motors", "flywheel", "gear"], 1e200), "motors.flywheel"),
        ("preload underground below hopper floor", "shooter_rig",
         _set(["preload", "positions_m", 0], [0.05, 0.0, -0.5]),
         "preload.positions_m[0]"),
        ("XML non-character in name", "shooter_rig",
         _set(["beam_breaks", 0, "name"], "beam\ufffe"),
         "beam_breaks[0].name"),
        ("hopper too narrow for feeder roller", "shooter_rig",
         lambda p: (
             p["game_piece"].update(radius_m=0.002),
             p["bumpers"].update(bottom_m=0.001),
             p["hopper"].update(width_m=0.01),
             p["feeder"].update(compression_m=0.001),
             p["flywheel"].update(compression_m=0.001),
         ), "hopper.width_m"),
    ]

    # REQ-DEV-41: a parameter file the generator cannot honour is refused,
    # naming the key to fix.
    def test_each_bad_file_is_refused_naming_its_key(self):
        for what, name, edit, key in self.CASES:
            with self.subTest(what):
                params = copy.deepcopy(example(name))
                edit(params)
                with self.assertRaises(generate_robot.ParameterError) as err:
                    generate_robot.generate(params, name + ".toml")
                self.assertEqual(err.exception.key, key, str(err.exception))


class NameTest(unittest.TestCase):

    # REQ-DEV-41: one actuator per named motor: a motor or input name a
    # hardware config accepts (non-empty, at most 63 bytes) names the
    # model's actuator and rangefinder unchanged.
    def test_names_a_config_accepts_name_the_model(self):
        params = copy.deepcopy(example("shooter_rig"))
        params["motors"]["shooter-Left &1"] = params["motors"].pop("flywheel")
        params["flywheel"]["motor"] = "shooter-Left &1"
        params["beam_breaks"][0]["name"] = "intakeBeam"
        model = ET.fromstring(generate_robot.generate(params, "x.toml"))
        self.assertEqual(
            [m.get("name") for m in model.iter("motor")],
            ["shooter-Left &1", "roller"])
        self.assertIn("intakeBeam",
                      [r.get("name") for r in model.iter("rangefinder")])

    def test_source_name_with_comment_metacharacters_emits_valid_xml(self):
        params = copy.deepcopy(example("shooter_rig"))
        text = generate_robot.generate(params, "robot--v2-->evil\n.toml")
        header, body = text.split("\n", 1)
        self.assertTrue(header.startswith("<!-- "))
        self.assertTrue(header.endswith(" -->"))
        self.assertNotIn("--", header[4:-3])
        model = ET.fromstring(text)
        self.assertEqual(model.tag, "mujoco")
        self.assertEqual(ET.fromstring(body).tag, "mujoco")

    def test_tiny_positives_and_huge_beam_direction_stay_positive_finite(self):
        params = copy.deepcopy(example("shooter_rig"))
        params["flywheel"]["efficiency"] = 1e-13
        params["beam_breaks"][0]["direction"] = [1.5e308, 1.5e308, 0.0]
        params["beam_breaks"][0]["cutoff_m"] = 1e-13
        model = ET.fromstring(generate_robot.generate(params, "x.toml"))
        numerics = {n.get("name"): n.get("data")
                    for n in model.iter("numeric")}
        efficiency, _ = map(float, numerics["flywheel_shooter"].split())
        self.assertGreater(efficiency, 0.0)
        ranges = {r.get("name"): float(r.get("cutoff"))
                  for r in model.iter("rangefinder")}
        self.assertGreater(ranges["intake_beam"], 0.0)
        sites = {s.get("name"): s for s in model.iter("site")}
        zaxis = tuple(map(float, sites["intake_beam"].get("zaxis").split()))
        self.assertAlmostEqual(math.hypot(*zaxis), 1.0, places=5)

        tiny_piece = copy.deepcopy(example("shooter_rig"))
        tiny_piece.pop("preload", None)
        tiny_piece["game_piece"]["radius_m"] = 1e-13
        tiny_piece["bumpers"]["bottom_m"] = 0.0
        tiny_piece["feeder"]["compression_m"] = 0.0
        tiny_piece["flywheel"]["compression_m"] = 0.0
        tiny_model = ET.fromstring(generate_robot.generate(tiny_piece, "y.toml"))
        tiny_sites = {s.get("name"): s for s in tiny_model.iter("site")}
        inlet_half = tuple(
            map(float, tiny_sites["flywheel_inlet"].get("size").split())
        )
        self.assertTrue(all(v > 0.0 for v in inlet_half), inlet_half)


class ContractTest(unittest.TestCase):

    # REQ-DEV-41: the scripted-shooter contract carries the parameter file's
    # efficiency and wheel radius, in that order, and its exit's x axis
    # leaves at the parameter file's elevation over the robot's rear. Read
    # from the TOML and the generated XML, not through the generator's code.
    def test_shooter_contract_carries_the_parameters(self):
        for name in ("swerve_robot", "shooter_rig"):
            with self.subTest(name):
                flywheel = example(name)["flywheel"]
                with open(os.path.join(EXAMPLES, name + ".xml"),
                          encoding="utf-8") as f:
                    model = ET.fromstring(f.read().split("\n", 1)[1])
                motor = flywheel["motor"]
                numeric = {n.get("name"): n.get("data")
                           for n in model.iter("numeric")}
                efficiency, radius = map(float,
                                         numeric[motor + "_shooter"].split())
                self.assertAlmostEqual(efficiency, flywheel["efficiency"])
                self.assertAlmostEqual(radius, flywheel["radius_m"])
                sites = {s.get("name"): s for s in model.iter("site")}
                x, _, z = map(float,
                              sites[motor + "_exit"].get("xyaxes").split()[:3])
                self.assertLess(x, 0.0)  # over the rear
                self.assertAlmostEqual(
                    math.degrees(math.atan2(z, -x)),
                    flywheel["exit_elevation_deg"], places=4)
                self.assertEqual(sites[motor + "_inlet"].get("type"), "box")
                geoms = {g.get("name"): g for g in model.iter("geom")}
                self.assertIn("pocket_roof", geoms)

    # REQ-DEV-41: a larger feeder roller whose top exceeds pocket_top stops
    # pocket_roof behind the roller rather than intersecting it.
    def test_pocket_roof_clears_large_feeder_roller(self):
        params = copy.deepcopy(example("shooter_rig"))
        params.pop("preload", None)
        params["feeder"]["x_m"] = -0.08
        params["feeder"]["roller_radius_m"] = 0.05
        model = ET.fromstring(generate_robot.generate(params, "large.toml"))
        geoms = {g.get("name"): g for g in model.iter("geom")}
        roof = geoms["pocket_roof"]
        rx, _, _ = map(float, roof.get("pos").split())
        hx, _, _ = map(float, roof.get("size").split())
        self.assertGreater(hx, 0.0)
        # Rear face of feeder roller is at x_m - roller_radius_m = -0.13.
        self.assertLessEqual(rx + hx, -0.08 - 0.05 + 1e-6)


class OutputTest(unittest.TestCase):

    def run_generator(self, parameters, out, hash_seed):
        env = dict(os.environ, PYTHONHASHSEED=str(hash_seed))
        env.pop("BUILD_WORKSPACE_DIRECTORY", None)
        subprocess.run([sys.executable, os.path.join(HERE, "generate_robot.py"),
                        "--parameters", parameters, "--out", out],
                       env=env, check=True, capture_output=True)
        with open(out, "rb") as f:
            return f.read()

    # REQ-DEV-41
    def test_same_bytes_under_two_hash_seeds(self):
        with tempfile.TemporaryDirectory() as tmp:
            for name in ("swerve_robot", "shooter_rig"):
                parameters = os.path.join(EXAMPLES, name + ".toml")
                first = self.run_generator(
                    parameters, os.path.join(tmp, name + "_1.xml"), 1)
                second = self.run_generator(
                    parameters, os.path.join(tmp, name + "_2.xml"), 2)
                self.assertEqual(first, second, name)

    # REQ-DEV-41: a robot's checked-in model fails its sync test when it no
    # longer matches its parameter file.
    def test_check_fails_on_an_edited_parameter(self):
        with tempfile.TemporaryDirectory() as tmp:
            parameters = os.path.join(tmp, "robot_params.toml")
            model = os.path.join(tmp, "robot.xml")
            # copyfile: the contents without the mode, since a checkout's
            # tracked files are read-only under CI and prepush.
            shutil.copyfile(
                os.path.join(EXAMPLES, "shooter_rig.toml"), parameters)
            args = ["--parameters", parameters, "--out", model]
            quiet = io.StringIO()
            with redirect_stdout(quiet), redirect_stderr(quiet):
                self.assertEqual(generate_robot.main(args), 0)
                self.assertEqual(generate_robot.main(["--check"] + args), 0)
            with open(parameters, encoding="utf-8") as f:
                text = f.read()
            with open(parameters, "w", encoding="utf-8") as f:
                f.write(text.replace("efficiency = 0.5", "efficiency = 0.55"))
            err = io.StringIO()
            with redirect_stdout(quiet), redirect_stderr(err):
                self.assertEqual(generate_robot.main(["--check"] + args), 1)
            self.assertIn("generate_robot -- --parameters", err.getvalue())

    def test_out_in_a_missing_directory_is_one_error_line(self):
        err = io.StringIO()
        with redirect_stderr(err):
            status = generate_robot.main([
                "--parameters", os.path.join(EXAMPLES, "shooter_rig.toml"),
                "--out", os.path.join(tempfile.gettempdir(), "missing_dir",
                                      "robot.xml")])
        self.assertEqual(status, 1)
        self.assertEqual(len(err.getvalue().splitlines()), 1)

    def test_check_reports_non_utf8_model_as_stale(self):
        with tempfile.TemporaryDirectory() as tmp:
            parameters = os.path.join(tmp, "robot_params.toml")
            model = os.path.join(tmp, "robot.xml")
            shutil.copyfile(
                os.path.join(EXAMPLES, "shooter_rig.toml"), parameters)
            with open(model, "wb") as f:
                f.write(b"\xff\xfe\x00not-utf8")
            err = io.StringIO()
            with redirect_stderr(err):
                status = generate_robot.main([
                    "--check", "--parameters", parameters, "--out", model])
            self.assertEqual(status, 1)
            self.assertIn("UTF-8", err.getvalue())
            self.assertIn("generate_robot -- --parameters", err.getvalue())


def _xml_composite_properties(model):
    """Independently computes total mass, chassis-frame composite CG and
    composite yaw I_zz about that CG directly from an MJCF tree."""
    chassis = next(b for b in model.iter("body") if b.get("name") == "chassis")
    bodies = []  # (mass, (x, y, z) in chassis frame, local I_zz)

    def walk(body, parent_pos):
        if body is chassis:
            body_pos = (0.0, 0.0, 0.0)
        else:
            local = tuple(map(float, body.get("pos", "0 0 0").split()))
            body_pos = tuple(parent_pos[i] + local[i] for i in range(3))
        inertial = body.find("inertial")
        if inertial is not None:
            ipos = tuple(map(float, inertial.get("pos", "0 0 0").split()))
            com = tuple(body_pos[i] + ipos[i] for i in range(3))
            mass = float(inertial.get("mass"))
            diag = tuple(map(float, inertial.get("diaginertia").split()))
            bodies.append((mass, com, diag[2]))
        else:
            for geom in body.findall("geom"):
                if geom.get("mass") is None:
                    continue
                gpos = tuple(map(float, geom.get("pos", "0 0 0").split()))
                com = tuple(body_pos[i] + gpos[i] for i in range(3))
                mass = float(geom.get("mass"))
                size = tuple(map(float, geom.get("size").split()))
                if geom.get("type") == "sphere":
                    iz = 0.4 * mass * size[0] ** 2
                elif geom.get("type") == "cylinder":
                    # Cylinder rotated by Rx(pi/2) has axis along chassis y.
                    iz = mass * (size[0] ** 2 / 4.0 + size[1] ** 2 / 3.0)
                else:
                    raise AssertionError(f"unexpected geom type {geom.get('type')}")
                bodies.append((mass, com, iz))
        for child in body.findall("body"):
            walk(child, body_pos)

    walk(chassis, (0.0, 0.0, 0.0))
    total_mass = sum(m for m, _, _ in bodies)
    cg = tuple(sum(m * pos[i] for m, pos, _ in bodies) / total_mass
               for i in range(3))
    total_izz = sum(
        iz + m * ((pos[0] - cg[0]) ** 2 + (pos[1] - cg[1]) ** 2)
        for m, pos, iz in bodies
    )
    return total_mass, cg, total_izz, chassis.find("inertial")


class PhysicsParametersTest(unittest.TestCase):

    # REQ-DEV-53: composite CG and moment_of_inertia_kg_m2 produce an assembled
    # model with the requested total mass, total CG and total yaw I_zz about
    # that CG, and a chassis diaginertia meeting the triangle inequality.
    def test_composite_cg_and_yaw_inertia_match_assembled_model(self):
        cases = [
            (
                "swerve full CG + MOI",
                "swerve_robot",
                {"cg_height_m": 0.25, "cg_offset_x_m": 0.04,
                 "cg_offset_y_m": -0.02, "moment_of_inertia_kg_m2": 6.2},
                60.0, (0.04, -0.02, 0.25), 6.2,
            ),
            (
                "swerve cg_height_m defaults x/y offset to zero",
                "swerve_robot",
                {"cg_height_m": 0.22},
                60.0, (0.0, 0.0, 0.22), None,
            ),
            (
                "swerve moment_of_inertia_kg_m2 alone",
                "swerve_robot",
                {"moment_of_inertia_kg_m2": 5.5},
                60.0, None, 5.5,
            ),
            (
                "welded rig CG + MOI",
                "shooter_rig",
                {"cg_height_m": 0.28, "cg_offset_x_m": -0.03,
                 "moment_of_inertia_kg_m2": 4.5},
                40.0, (-0.03, 0.0, 0.28), 4.5,
            ),
        ]
        for what, name, updates, exp_mass, exp_cg, exp_izz in cases:
            with self.subTest(what):
                params = copy.deepcopy(example(name))
                params["robot"].update(updates)
                model = ET.fromstring(generate_robot.generate(params, name + ".toml"))
                total_mass, cg, total_izz, chassis_inertial = (
                    _xml_composite_properties(model))
                self.assertAlmostEqual(total_mass, exp_mass, places=5)
                if exp_cg is not None:
                    for i in range(3):
                        self.assertAlmostEqual(cg[i], exp_cg[i], places=5)
                else:
                    # Omitting CG keys keeps chassis inertial pos at default.
                    self.assertEqual(chassis_inertial.get("pos"), "0 0 0.1675")
                if exp_izz is not None:
                    self.assertAlmostEqual(total_izz, exp_izz, places=4)
                ix, iy, iz = map(
                    float, chassis_inertial.get("diaginertia").split())
                self.assertGreater(ix, 0.0)
                self.assertGreater(iy, 0.0)
                self.assertGreater(iz, 0.0)
                self.assertGreaterEqual(ix + iy, iz)
                self.assertGreaterEqual(iy + iz, ix)
                self.assertGreaterEqual(iz + ix, iy)

    # REQ-DEV-53: invalid CG/MOI values, non-positive residual chassis inertia,
    # and triangle-inequality violations fail closed with ParameterError
    # (a ValueError) naming the offending key.
    def test_invalid_cg_and_inertia_parameters_are_refused(self):
        def make_narrow_rig_cyclic_violation(p):
            p.pop("preload", None)
            p["frame"]["length_m"] = 1.10
            p["frame"]["width_m"] = 0.50
            p["hopper"]["width_m"] = 0.40
            # Chassis box has I_yy - I_xx > 3.5 kg*m^2; residual I_zz is
            # positive (~0.9) yet I_xx + I_zz < I_yy.
            p["robot"]["moment_of_inertia_kg_m2"] = 1.0

        cases = [
            ("zero cg_height_m", "swerve_robot",
             _set(["robot", "cg_height_m"], 0.0), "robot.cg_height_m"),
            ("negative cg_height_m", "swerve_robot",
             _set(["robot", "cg_height_m"], -0.1), "robot.cg_height_m"),
            ("nan cg_height_m", "swerve_robot",
             _set(["robot", "cg_height_m"], math.nan), "robot.cg_height_m"),
            ("inf cg_offset_x_m", "swerve_robot",
             _set(["robot", "cg_offset_x_m"], math.inf), "robot.cg_offset_x_m"),
            ("bool cg_offset_x_m", "swerve_robot",
             _set(["robot", "cg_offset_x_m"], True), "robot.cg_offset_x_m"),
            ("nan cg_offset_y_m", "swerve_robot",
             _set(["robot", "cg_offset_y_m"], math.nan), "robot.cg_offset_y_m"),
            ("overflow cg_offset_x_m", "swerve_robot",
             _set(["robot", "cg_offset_x_m"], 1e308), "robot.cg_offset_x_m"),
            ("zero moment_of_inertia_kg_m2", "swerve_robot",
             _set(["robot", "moment_of_inertia_kg_m2"], 0.0),
             "robot.moment_of_inertia_kg_m2"),
            ("negative moment_of_inertia_kg_m2", "swerve_robot",
             _set(["robot", "moment_of_inertia_kg_m2"], -2.0),
             "robot.moment_of_inertia_kg_m2"),
            ("non-finite moment_of_inertia_kg_m2", "swerve_robot",
             _set(["robot", "moment_of_inertia_kg_m2"], math.inf),
             "robot.moment_of_inertia_kg_m2"),
            ("negative residual chassis yaw inertia", "swerve_robot",
             _set(["robot", "moment_of_inertia_kg_m2"], 1.5),
             "robot.moment_of_inertia_kg_m2"),
            ("triangle inequality ix + iy < iz", "swerve_robot",
             _set(["robot", "moment_of_inertia_kg_m2"], 12.0),
             "robot.moment_of_inertia_kg_m2"),
            ("cyclic triangle inequality ix + iz < iy", "shooter_rig",
             make_narrow_rig_cyclic_violation,
             "robot.moment_of_inertia_kg_m2"),
        ]
        for what, name, edit, key in cases:
            with self.subTest(what):
                params = copy.deepcopy(example(name))
                edit(params)
                with self.assertRaises(generate_robot.ParameterError) as err:
                    generate_robot.generate(params, name + ".toml")
                self.assertIsInstance(err.exception, ValueError)
                self.assertEqual(err.exception.key, key, str(err.exception))

    # REQ-DEV-53: wheel friction and condim (3, 4, 6) are emitted directly on
    # the priority="1" sphere wheel geoms without altering other geoms.
    def test_wheel_contact_parameters_apply_on_priority_one_sphere_geoms(self):
        cases = [
            (
                "condim 4 with torsional scrub",
                {"friction": 1.25, "torsional_friction": 0.02, "condim": 4},
                "1.25 0.02 0.0001", "4",
            ),
            (
                "condim 6 with zero torsional and custom rolling",
                {"friction": 0.95, "torsional_friction": 0.0,
                 "rolling_friction": 0.002, "condim": 6},
                "0.95 0 0.002", "6",
            ),
        ]
        for what, updates, exp_friction, exp_condim in cases:
            with self.subTest(what):
                params = copy.deepcopy(example("swerve_robot"))
                params["swerve"].update(updates)
                model = ET.fromstring(
                    generate_robot.generate(params, "swerve_robot.toml"))
                geoms = {g.get("name"): g for g in model.iter("geom")
                         if g.get("name")}
                for mod in ("front_left", "front_right",
                            "back_left", "back_right"):
                    wheel = geoms[mod + "_wheel_geom"]
                    self.assertEqual(wheel.get("type"), "sphere")
                    self.assertEqual(wheel.get("priority"), "1")
                    self.assertEqual(wheel.get("friction"), exp_friction)
                    self.assertEqual(wheel.get("condim"), exp_condim)
                    self.assertEqual(wheel.get("solref"), "0.02 1")
                    self.assertEqual(wheel.get("solimp"), "0.9 0.95 0.001")
                self.assertEqual(
                    geoms["bumper_front"].get("friction"), "0.8 0.005 0.0001")
                self.assertEqual(
                    geoms["intake_roller_0_geom"].get("condim"), "3")

    # REQ-DEV-53: invalid wheel contact parameters and non-finite couple_ratio
    # fail closed naming their key.
    def test_invalid_wheel_contact_and_couple_ratio_are_refused(self):
        cases = [
            ("condim 1", _set(["swerve", "condim"], 1), "swerve.condim"),
            ("condim 2", _set(["swerve", "condim"], 2), "swerve.condim"),
            ("condim 5", _set(["swerve", "condim"], 5), "swerve.condim"),
            ("condim float", _set(["swerve", "condim"], 4.0), "swerve.condim"),
            ("condim bool", _set(["swerve", "condim"], True), "swerve.condim"),
            ("condim string", _set(["swerve", "condim"], "4"), "swerve.condim"),
            ("zero friction", _set(["swerve", "friction"], 0.0),
             "swerve.friction"),
            ("negative friction", _set(["swerve", "friction"], -0.5),
             "swerve.friction"),
            ("nan friction", _set(["swerve", "friction"], math.nan),
             "swerve.friction"),
            ("negative torsional_friction",
             _set(["swerve", "torsional_friction"], -0.001),
             "swerve.torsional_friction"),
            ("inf torsional_friction",
             _set(["swerve", "torsional_friction"], math.inf),
             "swerve.torsional_friction"),
            ("negative rolling_friction",
             _set(["swerve", "rolling_friction"], -1e-5),
             "swerve.rolling_friction"),
            ("nan rolling_friction",
             _set(["swerve", "rolling_friction"], math.nan),
             "swerve.rolling_friction"),
            ("nan couple_ratio", _set(["swerve", "couple_ratio"], math.nan),
             "swerve.couple_ratio"),
            ("inf couple_ratio", _set(["swerve", "couple_ratio"], math.inf),
             "swerve.couple_ratio"),
            ("bool couple_ratio", _set(["swerve", "couple_ratio"], False),
             "swerve.couple_ratio"),
            ("couple_ratio above +10",
             _set(["swerve", "couple_ratio"], 10.1), "swerve.couple_ratio"),
            ("couple_ratio below -10",
             _set(["swerve", "couple_ratio"], -10.1), "swerve.couple_ratio"),
        ]
        for what, edit, key in cases:
            with self.subTest(what):
                params = copy.deepcopy(example("swerve_robot"))
                edit(params)
                with self.assertRaises(generate_robot.ParameterError) as err:
                    generate_robot.generate(params, "swerve_robot.toml")
                self.assertIsInstance(err.exception, ValueError)
                self.assertEqual(err.exception.key, key, str(err.exception))

    # REQ-DEV-53: couple_ratio == 0 keeps joint-backed XML byte-identical,
    # while CTRE rotor-space couple_ratio != 0 emits <tendon><fixed> coupling
    # drive (+1) and steer (+couple_ratio / drive_gear) with tendon-backed
    # drive actuators.
    def test_swerve_couple_ratio_emits_tendon_and_preserves_zero_default(self):
        with open(os.path.join(EXAMPLES, "swerve_robot.xml"),
                  encoding="utf-8") as f:
            checked_in = f.read()
        for zero in (0.0, -0.0):
            with self.subTest(couple_ratio=zero):
                params = copy.deepcopy(example("swerve_robot"))
                params["swerve"]["couple_ratio"] = zero
                text = generate_robot.generate(params, "swerve_robot.toml")
                self.assertEqual(text, checked_in)

        # swerve_robot drive gear = 6.75; CTRE MK4i couple_ratio = 3.571 gives
        # steer tendon coefficient +3.571 / 6.75 = +0.529037 (matching
        # frc/kinematics/geometry.h and WheelFromDrive).
        for ratio, exp_steer_coef in (
            (3.571, "0.529037"),
            (-3.571, "-0.529037"),
            (10.0, "1.48148"),
        ):
            with self.subTest(couple_ratio=ratio):
                params = copy.deepcopy(example("swerve_robot"))
                params["swerve"]["couple_ratio"] = ratio
                model = ET.fromstring(
                    generate_robot.generate(params, "swerve_robot.toml"))
                tendons = {
                    f.get("name"): f
                    for f in model.findall("./tendon/fixed")
                }
                motors = {m.get("name"): m for m in model.iter("motor")}
                joints = {j.get("name"): j for j in model.iter("joint")}
                self.assertEqual(len(tendons), 4)
                for mod in ("front_left", "front_right",
                            "back_left", "back_right"):
                    tname = mod + "_drive_coupled"
                    self.assertIn(tname, tendons)
                    fixed = tendons[tname]
                    self.assertEqual(fixed.get("armature"), "0.00455625")
                    wraps = [(j.get("joint"), j.get("coef"))
                             for j in fixed.findall("joint")]
                    self.assertEqual(wraps, [
                        (mod + "_drive_joint", "1"),
                        (mod + "_steer_joint", exp_steer_coef),
                    ])
                    drive_motor = motors[mod + "_drive"]
                    self.assertEqual(drive_motor.get("tendon"), tname)
                    self.assertIsNone(drive_motor.get("joint"))
                    self.assertIsNone(joints[mod + "_drive_joint"].get("armature"))
                    steer_motor = motors[mod + "_steer"]
                    self.assertEqual(
                        steer_motor.get("joint"), mod + "_steer_joint")
                    self.assertEqual(
                        joints[mod + "_steer_joint"].get("armature"), "0.016384")
                for other in ("roller", "feeder", "flywheel"):
                    self.assertIsNotNone(motors[other].get("joint"))
                    self.assertIsNone(motors[other].get("tendon"))

    # REQ-DEV-41, REQ-DEV-53: asset hygiene checks for explicit margin/gap,
    # elliptic-safe condim=3 wheel default, derived steer housing inertia,
    # belted secondary roller regularization, site group 4, scaled chassis
    # ix/iy, visual mass-trap protection, and swept-ROM overlap checks.
    def test_mjcf_hygiene_inertia_scaling_and_swept_rom_checks(self):
        base_params = copy.deepcopy(example("swerve_robot"))
        base_model = ET.fromstring(
            generate_robot.generate(base_params, "swerve_robot.toml"))
        default_geom = base_model.find("./default/geom")
        self.assertEqual(default_geom.get("margin"), "0")
        self.assertEqual(default_geom.get("gap"), "0")
        for site in base_model.iter("site"):
            self.assertEqual(site.get("group"), "4", site.get("name"))

        geoms = {g.get("name"): g for g in base_model.iter("geom")
                 if g.get("name")}
        self.assertEqual(geoms["front_left_wheel_geom"].get("condim"), "3")

        joints = {j.get("name"): j for j in base_model.iter("joint")}
        for belted in ("intake_roller_1_joint", "intake_roller_2_joint"):
            self.assertGreater(float(joints[belted].get("armature")), 0.0)
            self.assertGreater(float(joints[belted].get("damping")), 0.0)
        self.assertIsNone(joints["roller_joint"].get("damping"))

        # Steer module inertia and COM z scale with module_mass_kg and
        # wheel_radius_m rather than using hardcoded constants.
        heavy = copy.deepcopy(example("swerve_robot"))
        heavy["swerve"]["module_mass_kg"] = 3.0
        heavy["swerve"]["wheel_radius_m"] = 0.06
        heavy_model = ET.fromstring(
            generate_robot.generate(heavy, "swerve_robot.toml"))
        fl_base = base_model.find(".//body[@name='front_left_module']/inertial")
        fl_heavy = heavy_model.find(".//body[@name='front_left_module']/inertial")
        self.assertEqual(fl_base.get("pos"), "0 0 0.0508")
        self.assertEqual(fl_heavy.get("pos"), "0 0 0.06")
        base_diag = tuple(map(float, fl_base.get("diaginertia").split()))
        heavy_diag = tuple(map(float, fl_heavy.get("diaginertia").split()))
        self.assertGreater(heavy_diag[2], base_diag[2] * 2.5)

        # Reducing moment_of_inertia_kg_m2 scales chassis ix/iy planar terms
        # instead of leaving roll/pitch inertia frozen at unscaled box values.
        tight_moi = copy.deepcopy(example("swerve_robot"))
        tight_moi["robot"]["moment_of_inertia_kg_m2"] = 5.5
        tight_model = ET.fromstring(
            generate_robot.generate(tight_moi, "swerve_robot.toml"))
        base_ci = tuple(map(
            float,
            base_model.find("./worldbody/body[@name='chassis']/inertial")
            .get("diaginertia").split()))
        tight_ci = tuple(map(
            float,
            tight_model.find("./worldbody/body[@name='chassis']/inertial")
            .get("diaginertia").split()))
        self.assertLess(tight_ci[0], base_ci[0])
        self.assertLess(tight_ci[1], base_ci[1])
        self.assertLess(tight_ci[2], base_ci[2])

        # Visual-only geom helper enforces density="0" mass="0" group="2".
        builder = generate_robot._Builder(
            generate_robot.read_parameters(base_params), "vis.toml")
        builder.chassis = builder.body(builder.world, "chassis", "robot", (0, 0, 0))
        builder.geom(builder.chassis, "logo", "robot", "box", (0, 0, 0.2),
                     (0.05, 0.05, 0.005), contype="0", conaffinity="0")
        vis_geom = builder.chassis.find("./geom[@name='logo']")
        self.assertEqual(vis_geom.get("density"), "0")
        self.assertEqual(vis_geom.get("mass"), "0")
        self.assertEqual(vis_geom.get("group"), "2")

        # Swept climber stroke catches collision with flywheel even when
        # retracted q=0 clears the flywheel cleanly.
        swept_hit = _with_climber(
            x_m=-0.30, y_m=0.0, retracted_z_m=0.22, stroke_m=0.50,
            width_m=0.08, hook_depth_m=0.04, hook_thickness_m=0.02,
            hook_direction="front")
        with self.assertRaises(generate_robot.ParameterError) as err:
            generate_robot.generate(swept_hit, "swept_climber.toml")
        self.assertEqual(err.exception.key, "climber")
        self.assertIn("range of motion", str(err.exception))

        # Off-axis steer_z 360-degree swept check catches rotating collisions.
        from talOS.simulation.mujoco.robots import robot_geometry
        body_a, body_b = object(), object()
        # Steer arm offset by 0.08 m in +X clears a box at y=+0.08 at theta=0,
        # but sweeps through it when steered +90 deg.
        arm = robot_geometry._Solid(
            "steer_fork", "box", (0.08, 0.0, 0.10),
            robot_geometry.IDENTITY, (0.02, 0.02, 0.02))
        neighbor = robot_geometry._Solid(
            "climber_mast", "box", (0.0, 0.08, 0.10),
            robot_geometry.IDENTITY, (0.02, 0.02, 0.05))
        with self.assertRaises(generate_robot.ParameterError) as err:
            robot_geometry.check_moving_overlaps([
                (arm, "swerve.modules[0]", body_a, ("steer_z", (0.0, 0.0))),
                (neighbor, "climber", body_b, None),
            ])
        self.assertEqual(err.exception.key, "climber")


def _with_climber(base_name="swerve_robot", **overrides):
    """Returns a copy of `base_name` with a valid `[climber]` mechanism clear
    of the drivetrain, hopper, flywheel, and preloads."""
    params = copy.deepcopy(example(base_name))
    params["motors"]["climber"] = {
        "gear": 20.0,
        "rotor_inertia_kg_m2": 1.0e-4,
    }
    climber = {
        "motor": "climber",
        "x_m": 0.0,
        "y_m": 0.30,
        "retracted_z_m": 0.45,
        "stroke_m": 0.85,
        "carriage_mass_kg": 2.0,
        "width_m": 0.08,
        "spool_radius_m": 0.025,
    }
    climber.update(overrides)
    params["climber"] = climber
    return params


class ClimberTest(unittest.TestCase):

    # REQ-DEV-41, REQ-DEV-53: omitting [climber] leaves every checked-in
    # example model byte-for-byte identical.
    def test_existing_examples_are_byte_identical_without_climber(self):
        checked = [
            (os.path.join(EXAMPLES, "swerve_robot.toml"),
             os.path.join(EXAMPLES, "swerve_robot.xml")),
            (os.path.join(EXAMPLES, "shooter_rig.toml"),
             os.path.join(EXAMPLES, "shooter_rig.xml")),
            (os.path.join(HERE, "testdata", "mujoco_rig", "robot_params.toml"),
             os.path.join(HERE, "testdata", "mujoco_rig", "robot.xml")),
        ]
        for toml_path, xml_path in checked:
            with self.subTest(os.path.basename(toml_path)):
                with open(xml_path, encoding="utf-8", newline="") as f:
                    expected = f.read()
                self.assertEqual(generate_robot.generate_file(toml_path),
                                 expected)

    # REQ-DEV-41, REQ-DEV-53: valid [climber] emits a limited +Z slide joint
    # with linear reflected rotor armature, winch gear=1/spool_radius_m motor
    # actuator, mast/lip/tip geoms obeying the robot collision contract, and
    # accurate composite CG/MOI accounting.
    def test_valid_climber_emits_slide_joint_hook_and_composite_inertia(self):
        for direction, sign in (("rear", -1.0), ("front", 1.0)):
            with self.subTest(hook_direction=direction):
                params = _with_climber(hook_direction=direction)
                params["robot"].update({
                    "cg_height_m": 0.25,
                    "cg_offset_x_m": 0.02,
                    "cg_offset_y_m": 0.01,
                    "moment_of_inertia_kg_m2": 6.5,
                })
                xml_text = generate_robot.generate(params, "climber.toml")
                self.assertEqual(
                    xml_text, generate_robot.generate(params, "climber.toml"))
                model = ET.fromstring(xml_text)

                default_geom = model.find("./default/geom")
                self.assertEqual(default_geom.get("contype"), "4")
                self.assertEqual(default_geom.get("conaffinity"), "21")

                excludes = {
                    (e.get("body1"), e.get("body2"))
                    for e in model.findall("./contact/exclude")
                }
                self.assertIn(("chassis", "climber_carriage"), excludes)

                chassis = model.find("./worldbody/body[@name='chassis']")
                carriage = chassis.find("./body[@name='climber_carriage']")
                self.assertIsNotNone(carriage)
                self.assertEqual(carriage.get("pos"), "0 0.3 0.45")

                joint = carriage.find("./joint[@name='climber_joint']")
                self.assertIsNotNone(joint)
                self.assertEqual(joint.get("type"), "slide")
                self.assertEqual(joint.get("axis"), "0 0 1")
                self.assertEqual(joint.get("limited"), "true")
                self.assertEqual(joint.get("range"), "0 0.85")
                # (20 / 0.025)^2 * 1e-4 = 64 kg
                self.assertAlmostEqual(
                    float(joint.get("armature")), 64.0, places=6)

                motors = {m.get("name"): m for m in model.iter("motor")}
                climber_motor = motors["climber"]
                self.assertEqual(climber_motor.get("joint"), "climber_joint")
                # 1 / 0.025 = 40 rad/m
                self.assertAlmostEqual(
                    float(climber_motor.get("gear")), 40.0, places=6)

                geoms = {g.get("name"): g for g in carriage.findall("geom")}
                self.assertEqual(
                    set(geoms.keys()),
                    {"climber_mast", "climber_hook_lip", "climber_hook_tip"})
                lip_x = float(geoms["climber_hook_lip"].get("pos").split()[0])
                tip_x = float(geoms["climber_hook_tip"].get("pos").split()[0])
                self.assertAlmostEqual(lip_x, sign * 0.04, places=6)
                self.assertAlmostEqual(tip_x, sign * 0.08, places=6)

                total_mass, cg, total_izz, _ = _xml_composite_properties(model)
                self.assertAlmostEqual(total_mass, 60.0, places=5)
                self.assertAlmostEqual(cg[0], 0.02, places=5)
                self.assertAlmostEqual(cg[1], 0.01, places=5)
                self.assertAlmostEqual(cg[2], 0.25, places=5)
                self.assertAlmostEqual(total_izz, 6.5, places=4)

        # Hook depth <= hook thickness omits the downward tip cleanly.
        shallow = _with_climber(hook_depth_m=0.02, hook_thickness_m=0.025)
        shallow_model = ET.fromstring(
            generate_robot.generate(shallow, "shallow.toml"))
        carriage = shallow_model.find(
            "./worldbody/body[@name='chassis']/body[@name='climber_carriage']")
        geoms = {g.get("name") for g in carriage.findall("geom")}
        self.assertEqual(geoms, {"climber_mast", "climber_hook_lip"})

    # REQ-DEV-41: climber XML output is byte-identical across hash seeds.
    def test_climber_output_is_deterministic_across_hash_seeds(self):
        with tempfile.TemporaryDirectory() as tmp:
            toml_path = os.path.join(tmp, "climber.toml")
            with open(os.path.join(EXAMPLES, "shooter_rig.toml"),
                      encoding="utf-8") as f:
                base_text = f.read()
            with open(toml_path, "w", encoding="utf-8") as f:
                f.write(base_text + """
[motors.climber]
gear = 20.0
rotor_inertia_kg_m2 = 1.0e-4

[climber]
motor = "climber"
x_m = 0.0
y_m = 0.30
retracted_z_m = 0.45
stroke_m = 0.85
carriage_mass_kg = 2.0
width_m = 0.08
spool_radius_m = 0.025
""")
            outputs = []
            for seed in (1, 2):
                out = os.path.join(tmp, f"out_{seed}.xml")
                env = dict(os.environ, PYTHONHASHSEED=str(seed))
                env.pop("BUILD_WORKSPACE_DIRECTORY", None)
                subprocess.run(
                    [sys.executable, os.path.join(HERE, "generate_robot.py"),
                     "--parameters", toml_path, "--out", out],
                    env=env, check=True, capture_output=True)
                with open(out, "rb") as f:
                    outputs.append(f.read())
            self.assertEqual(outputs[0], outputs[1])

    # REQ-DEV-41, REQ-DEV-53: invalid climber parameters, motor ownership
    # conflicts, out-of-frame mounts, and moving-part overlaps fail closed
    # naming the offending key.
    def test_invalid_climber_parameters_and_conflicts_are_refused(self):
        def share_motor(target):
            def edit(p):
                del p["motors"]["climber"]
                p["climber"]["motor"] = target
            return edit

        cases = [
            ("unknown climber key",
             _set(["climber", "colour"], "blue"), "climber.colour"),
            ("missing stroke_m",
             _delete(["climber", "stroke_m"]), "climber.stroke_m"),
            ("missing spool_radius_m",
             _delete(["climber", "spool_radius_m"]), "climber.spool_radius_m"),
            ("undeclared motor",
             _set(["climber", "motor"], "winch"), "climber.motor"),
            ("shares swerve drive motor",
             share_motor("front_left_drive"), "climber.motor"),
            ("shares intake motor",
             share_motor("roller"), "climber.motor"),
            ("shares feeder motor",
             share_motor("feeder"), "climber.motor"),
            ("shares flywheel motor",
             share_motor("flywheel"), "climber.motor"),
            ("x_m outside front of frame",
             _set(["climber", "x_m"], 0.40), "climber.x_m"),
            ("x_m outside rear of frame",
             _set(["climber", "x_m"], -0.40), "climber.x_m"),
            ("y_m outside left of frame",
             _set(["climber", "y_m"], 0.40), "climber.y_m"),
            ("y_m outside right of frame",
             _set(["climber", "y_m"], -0.40), "climber.y_m"),
            ("non-positive retracted_z_m",
             _set(["climber", "retracted_z_m"], 0.0), "climber.retracted_z_m"),
            ("retracted_z_m too close to belly",
             _set(["climber", "retracted_z_m"], 0.06), "climber.retracted_z_m"),
            ("zero stroke_m",
             _set(["climber", "stroke_m"], 0.0), "climber.stroke_m"),
            ("negative stroke_m",
             _set(["climber", "stroke_m"], -0.5), "climber.stroke_m"),
            ("nan stroke_m",
             _set(["climber", "stroke_m"], math.nan), "climber.stroke_m"),
            ("zero carriage_mass_kg",
             _set(["climber", "carriage_mass_kg"], 0.0),
             "climber.carriage_mass_kg"),
            ("zero width_m",
             _set(["climber", "width_m"], 0.0), "climber.width_m"),
            ("zero hook_depth_m",
             _set(["climber", "hook_depth_m"], 0.0), "climber.hook_depth_m"),
            ("zero hook_thickness_m",
             _set(["climber", "hook_thickness_m"], 0.0),
             "climber.hook_thickness_m"),
            ("zero spool_radius_m",
             _set(["climber", "spool_radius_m"], 0.0),
             "climber.spool_radius_m"),
            ("invalid hook_direction",
             _set(["climber", "hook_direction"], "left"),
             "climber.hook_direction"),
            ("non-string hook_direction",
             _set(["climber", "hook_direction"], 1), "climber.hook_direction"),
            ("climber armature overflow",
             _set(["climber", "spool_radius_m"], 1e-200), "motors.climber"),
            ("overlaps flywheel cylinder",
             lambda p: p["climber"].update(x_m=-0.30, y_m=0.0, width_m=0.10),
             "climber"),
            ("overlaps swerve wheel sphere",
             lambda p: p["climber"].update(x_m=-0.30, y_m=0.30, width_m=0.08),
             "climber"),
            ("carriage heavier than remaining robot mass",
             _set(["climber", "carriage_mass_kg"], 60.0), "robot.mass_kg"),
        ]
        for what, edit, key in cases:
            with self.subTest(what):
                params = _with_climber()
                edit(params)
                with self.assertRaises(generate_robot.ParameterError) as err:
                    generate_robot.generate(params, "climber.toml")
                self.assertEqual(err.exception.key, key, str(err.exception))


if __name__ == "__main__":
    unittest.main()
