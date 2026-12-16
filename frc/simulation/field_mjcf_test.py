"""Hermetic unit tests for frc/simulation/field_mjcf.py (REQ-DEV-53)."""

import json
import math
from pathlib import Path
import tempfile
import unittest
import xml.etree.ElementTree as ET

from frc.simulation import field_glb
from frc.simulation import field_mjcf


# REQ-DEV-53
class FieldMjcfMathTest(unittest.TestCase):

    def test_quaternion_and_vector_helpers(self):
        q90 = field_mjcf.qaxis((0.0, 0.0, 1.0), 90.0)
        q180 = field_mjcf.qmul(q90, q90)
        for got, want in zip(q180, field_mjcf.QZ180):
            self.assertAlmostEqual(got, want, places=12)

        self.assertEqual(
            field_mjcf.cross((1.0, 0.0, 0.0), (0.0, 1.0, 0.0)), (0.0, 0.0, 1.0)
        )
        self.assertEqual(
            field_mjcf.add((1.0, 2.0, 3.0), (4.0, -1.0, 0.5)), (5.0, 1.0, 3.5)
        )
        self.assertEqual(
            field_mjcf.sub((5.0, 1.0, 3.5), (4.0, -1.0, 0.5)), (1.0, 2.0, 3.0)
        )
        self.assertEqual(
            field_mjcf.scale((1.0, -2.0, 0.5), 2.0), (2.0, -4.0, 1.0)
        )
        for got, want in zip(field_mjcf.unit((0.0, 3.0, 4.0)), (0.0, 0.6, 0.8)):
            self.assertAlmostEqual(got, want, places=12)
        with self.assertRaises(ValueError):
            field_mjcf.unit((0.0, 0.0, 0.0))
        with self.assertRaises(ValueError):
            field_mjcf.qaxis((0.0, 0.0, 0.0), 45.0)

    def test_box_and_rotate_item_180(self):
        blue_box = field_mjcf.box(
            "blue_wall",
            1.0,
            3.0,
            2.0,
            4.0,
            0.0,
            2.0,
            rgba="0.15 0.3 0.85 1",
            friction=0.4,
        )
        self.assertEqual(blue_box.pos, (2.0, 3.0, 1.0))
        self.assertEqual(blue_box.size, (1.0, 1.0, 1.0))

        red_box = field_mjcf.rotate_item_180(
            blue_box,
            (8.0, 4.0),
            name="red_wall",
            rgba_map={"0.15 0.3 0.85 1": "0.85 0.15 0.12 1"},
        )
        self.assertEqual(red_box.name, "red_wall")
        self.assertEqual(red_box.pos, (14.0, 5.0, 1.0))
        self.assertEqual(red_box.quat, field_mjcf.QZ180)
        self.assertEqual(red_box.rgba, "0.85 0.15 0.12 1")
        self.assertEqual(red_box.friction, 0.4)


# REQ-DEV-53
class FieldMjcfTagsAndXmlTest(unittest.TestCase):

    def test_apriltag_items_sorted_normalized_and_compatible_with_field_glb(self):
        payload = {
            "tags": [
                {
                    "ID": 2,
                    "pose": {
                        "translation": {"x": 5.0, "y": 1.0, "z": 1.5},
                        "rotation": {
                            "quaternion": {"W": 0.0, "X": 0.0, "Y": 0.0, "Z": 2.0}
                        },
                    },
                },
                {
                    "ID": 1,
                    "pose": {
                        "translation": {"x": 1.0, "y": 2.0, "z": 1.0},
                        "rotation": {
                            "quaternion": {"W": 1.0, "X": 0.0, "Y": 0.0, "Z": 0.0}
                        },
                    },
                },
            ]
        }
        with tempfile.TemporaryDirectory() as tmp:
            tag_file = Path(tmp) / "tags.json"
            tag_file.write_text(json.dumps(payload), encoding="utf-8")
            items = field_mjcf.apriltag_items(
                tag_file, panel_size_m=0.25, code_size_m=0.20
            )

        self.assertEqual(
            [item.name for item in items],
            ["tag_01", "tag_01_code", "tag_02", "tag_02_code"],
        )
        # Tag 1 faces +x, tag 2 (rotated 180 about z) faces -x.
        self.assertAlmostEqual(items[1].pos[0], 1.0015, places=6)
        self.assertAlmostEqual(items[3].pos[0], 4.9985, places=6)
        self.assertEqual(items[2].quat, (0.0, 0.0, 0.0, 1.0))

        # Round-trip through XML emission and GLB export; visual AprilTag items
        # explicitly carry density="0" mass="0" (visual mass-trap protection).
        out = ["<worldbody>"]
        for item in items:
            field_mjcf.write_item(out, item)
        out.append("</worldbody>")
        root = ET.fromstring("\n".join(out))
        self.assertEqual(len(list(root)), 4)
        for geom in root:
            self.assertEqual(geom.get("density"), "0")
            self.assertEqual(geom.get("mass"), "0")

        glb_bytes = field_glb.build_field_glb({}, items, scene_name="synthetic")
        self.assertEqual(glb_bytes[:4], b"glTF")

    def test_apriltag_loader_fails_closed_on_bad_inputs(self):
        bad_payloads = [
            "[]",
            json.dumps({"tags": "not_a_list"}),
            '{"tags": [{"ID": 1, "pose": {"translation": {"x": NaN, "y": 0, "z": 0}, "rotation": {"quaternion": {"W": 1, "X": 0, "Y": 0, "Z": 0}}}}]}',
            json.dumps(
                {
                    "tags": [
                        {
                            "ID": -1,
                            "pose": {
                                "translation": {"x": 0, "y": 0, "z": 0},
                                "rotation": {
                                    "quaternion": {"W": 1, "X": 0, "Y": 0, "Z": 0}
                                },
                            },
                        }
                    ]
                }
            ),
            json.dumps(
                {
                    "tags": [
                        {
                            "ID": 1,
                            "pose": {
                                "translation": {"x": 0, "y": 0, "z": 0},
                                "rotation": {
                                    "quaternion": {"W": 0, "X": 0, "Y": 0, "Z": 0}
                                },
                            },
                        }
                    ]
                }
            ),
            json.dumps(
                {
                    "tags": [
                        {
                            "ID": 3,
                            "pose": {
                                "translation": {"x": 0, "y": 0, "z": 0},
                                "rotation": {
                                    "quaternion": {"W": 1, "X": 0, "Y": 0, "Z": 0}
                                },
                            },
                        },
                        {
                            "ID": 3,
                            "pose": {
                                "translation": {"x": 1, "y": 0, "z": 0},
                                "rotation": {
                                    "quaternion": {"W": 1, "X": 0, "Y": 0, "Z": 0}
                                },
                            },
                        },
                    ]
                }
            ),
        ]
        with tempfile.TemporaryDirectory() as tmp:
            for idx, raw in enumerate(bad_payloads):
                path = Path(tmp) / f"bad_{idx}.json"
                path.write_text(raw, encoding="utf-8")
                with self.subTest(idx=idx):
                    with self.assertRaises(ValueError):
                        field_mjcf.load_apriltag_poses(path)

    def test_xml_formatting_and_validation(self):
        self.assertEqual(field_mjcf.fmt((1.0, 1e-16, -2.5)), "1.0 0 -2.5")
        with self.assertRaises(ValueError):
            field_mjcf.fmt((math.nan,))
        self.assertEqual(
            field_mjcf.xml_attr("name", 'a"b<c'), 'name="a&quot;b&lt;c"'
        )
        mesh_lines: list[str] = []
        field_mjcf.write_mesh_assets(
            mesh_lines, {"b": [(0.0, 0.0, 0.0)], "a": [(1.0, 2.0, 3.0)]}
        )
        self.assertEqual(
            mesh_lines,
            [
                '    <mesh name="a" vertex="1.0 2.0 3.0"/>',
                '    <mesh name="b" vertex="0 0 0"/>',
            ],
        )
        bad_item = field_mjcf.Item("body", "bad", "box", (0.0, 0.0, 0.0))
        with self.assertRaises(ValueError):
            field_mjcf.format_item(bad_item)

    # REQ-DEV-53: compiler helper emits explicit angle="radian" autolimits="true",
    # solref enforces timeconst >= 2*dt, field defaults enforce visual zero-mass
    # and condim=6 rolling piece resistance, and game_piece_geom validates inputs.
    def test_compiler_solref_defaults_and_rolling_piece_helpers(self):
        compiler_xml = field_mjcf.format_compiler()
        comp = ET.fromstring(compiler_xml)
        self.assertEqual(comp.tag, "compiler")
        self.assertEqual(comp.get("angle"), "radian")
        self.assertEqual(comp.get("autolimits"), "true")
        with self.assertRaises(ValueError):
            field_mjcf.format_compiler(angle="gradian")

        # solref[0] >= 2 * dt passes; anything below 2 * dt fails closed.
        self.assertEqual(
            field_mjcf.format_solref(0.005, 1.0, timestep_s=0.0025), "0.005 1.0"
        )
        self.assertEqual(
            field_mjcf.format_solref(0.01, 1.0, timestep_s=0.005), "0.01 1.0"
        )
        with self.assertRaises(ValueError):
            field_mjcf.format_solref(0.0049, 1.0, timestep_s=0.0025)
        with self.assertRaises(ValueError):
            field_mjcf.format_solref(0.009, 1.0, timestep_s=0.005)
        with self.assertRaises(ValueError):
            field_mjcf.format_solref(0.02, -0.1, timestep_s=0.0025)
        with self.assertRaises(ValueError):
            field_mjcf.format_solref(0.02, 1.0, timestep_s=0.0)

        # Standard field defaults XML parses cleanly with zero-mass visuals and
        # condim=6 rolling pieces.
        defaults_root = ET.fromstring(
            "\n".join(field_mjcf.format_field_defaults(timestep_s=0.0025))
        )
        by_class = {
            child.get("class"): child.find("geom")
            for child in defaults_root.findall("default")
        }
        self.assertEqual(by_class["structure"].get("margin"), "0")
        self.assertEqual(by_class["structure"].get("gap"), "0")
        self.assertEqual(by_class["visual"].get("contype"), "0")
        self.assertEqual(by_class["visual"].get("conaffinity"), "0")
        self.assertEqual(by_class["visual"].get("density"), "0")
        self.assertEqual(by_class["visual"].get("mass"), "0")
        self.assertEqual(by_class["visual"].get("group"), "4")
        self.assertEqual(by_class["piece"].get("condim"), "6")
        piece_fric = tuple(
            map(float, by_class["piece"].get("friction").split())
        )
        self.assertGreater(piece_fric[2], 0.0)  # non-zero rolling friction

        with self.assertRaises(ValueError):
            field_mjcf.format_field_defaults(
                timestep_s=0.005, structure_solref_s=0.008
            )
        with self.assertRaises(ValueError):
            field_mjcf.format_field_defaults(visual_group=6)

        # Spherical and cylindrical rolling game pieces emit condim=6, rolling
        # friction, margin=0, gap=0, and validated solref.
        ball = field_mjcf.game_piece_geom(
            "ball_geom", "sphere", (0.075,), mass_kg=0.215
        )
        ball_el = ET.fromstring(field_mjcf.format_item(ball))
        self.assertEqual(ball_el.get("condim"), "6")
        self.assertEqual(ball_el.get("margin"), "0")
        self.assertEqual(ball_el.get("gap"), "0")
        self.assertEqual(ball_el.get("mass"), "0.215")
        self.assertEqual(ball_el.get("solref"), "0.02 1.0")
        self.assertEqual(ball_el.get("friction"), "0.7 0.005 0.01")

        cyl = field_mjcf.game_piece_geom(
            "tube_geom", "cylinder", (0.05, 0.15), mass_kg=0.35
        )
        cyl_el = ET.fromstring(field_mjcf.format_item(cyl))
        self.assertEqual(cyl_el.get("type"), "cylinder")
        self.assertEqual(cyl_el.get("condim"), "6")

        with self.assertRaises(ValueError):
            field_mjcf.game_piece_geom(
                "bad_ball", "sphere", (0.075,), mass_kg=0.0
            )
        with self.assertRaises(ValueError):
            field_mjcf.game_piece_geom(
                "bad_solref",
                "sphere",
                (0.075,),
                mass_kg=0.2,
                solref_timeconst_s=0.002,
                timestep_s=0.0025,
            )
        with self.assertRaises(ValueError):
            field_mjcf.game_piece_geom(
                "bad_kind", "box", (0.1, 0.1, 0.1), mass_kg=0.2
            )

        # Standalone non-visual-class item with contype=0 conaffinity=0 still
        # gets visual mass-trap protection.
        banner = field_mjcf.Item(
            "geom",
            "banner",
            "box",
            (1.0, 2.0, 0.5),
            size=(0.1, 0.2, 0.3),
            cls=None,
            extra='contype="0" conaffinity="0"',
        )
        banner_el = ET.fromstring(field_mjcf.format_item(banner))
        self.assertEqual(banner_el.get("density"), "0")
        self.assertEqual(banner_el.get("mass"), "0")


if __name__ == "__main__":
    unittest.main()
