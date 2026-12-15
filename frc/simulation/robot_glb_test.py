"""Hermetic unit tests for frc/simulation/robot_glb.py (REQ-DEV-42, REQ-DEV-56).

Verifies deterministic byte-identical GLB generation from robot MJCF XML,
glTF 2.0 binary layout and 4-byte alignment with zero external URIs,
closed outward-wound box/cylinder/sphere/capsule/mesh primitives, nested body
rigid-transform composition (quat, xyaxes, zaxis, euler, axisangle, fromto),
freejoint chassis-origin centering, plane/site filtering, deterministic sRGB
part coloring with translucent BLEND materials, Z-up -> Y-up root framing,
CLI invocation, and fail-closed rejection of malformed MJCF inputs.
"""

import json
import math
from pathlib import Path
import struct
import tempfile
import unittest

from frc.simulation import field_glb
from frc.simulation import robot_glb

_GLB_HEADER_BYTES = 12
_GLB_CHUNK_HEADER_BYTES = 8
_GLB_MIN_BYTES = _GLB_HEADER_BYTES + 2 * _GLB_CHUNK_HEADER_BYTES
_GLB_ALIGNMENT_BYTES = 4
_GLB_VERSION = 2
_GLTF_COMPONENT_USHORT = 5123
_GLTF_COMPONENT_FLOAT = 5126
_FLOAT_BYTES = 4
_USHORT_BYTES = 2
_VEC3_WIDTH = 3
_POSE_TOL = 1e-5
_EDGE_QUANT_PER_M = 1e5

# Inline swerve robot MJCF representative of generated swerve models (chassis
# with freejoint, rails, bumpers, 4 swerve modules + sphere wheels, intake ramp
# and xyaxes rollers, flywheel, curved hood, hopper, climber capsule, and
# non-visual sites + floor plane). Kept inline so frc/simulation/BUILD has zero
# dependency on //talOS/simulation/mujoco/...
_SWERVE_ROBOT_MJCF = """\
<mujoco model="swerve_robot">
  <compiler angle="radian" autolimits="true" />
  <default>
    <geom contype="4" conaffinity="21" condim="3" />
    <default class="accent">
      <geom rgba="0.9 0.2 0.1 1" />
    </default>
  </default>
  <asset>
    <mesh name="wedge" vertex="0 0 0  0.2 0 0  0.2 0 0.1  0 0.2 0  0.2 0.2 0  0.2 0.2 0.1" />
  </asset>
  <worldbody>
    <geom name="carpet_floor" type="plane" pos="0 0 0" size="8 4 0.1" />
    <body name="chassis" pos="1.5 -0.75 0.002">
      <freejoint name="chassis_joint" align="false" />
      <geom name="rail_front" type="box" pos="0.33655 0 0.0604" size="0.0127 0.34925 0.0254" />
      <geom name="belly" type="box" pos="0 0 0.038" size="0.34925 0.34925 0.003" />
      <geom name="bumper_front" type="box" pos="0.39175 0 0.127" size="0.0425 0.43425 0.0635" />
      <body name="front_left_module" pos="0.3 0.3 0.0508">
        <joint name="front_left_steer_joint" type="hinge" axis="0 0 1" />
        <body name="front_left_wheel" pos="0 0 0">
          <joint name="front_left_drive_joint" type="hinge" axis="0 1 0" />
          <geom name="front_left_wheel_geom" type="sphere" size="0.0508" />
        </body>
      </body>
      <body name="front_right_module" pos="0.3 -0.3 0.0508">
        <body name="front_right_wheel" pos="0 0 0">
          <geom name="front_right_wheel_geom" type="sphere" size="0.0508" />
        </body>
      </body>
      <geom name="intake_ramp" type="box" pos="0.54 0 0.11" size="0.15 0.28 0.005"
            xyaxes="0.707107 0 -0.707107 0 1 0" />
      <body name="intake_roller_0" pos="0.705 0 0.174">
        <joint name="roller_joint" type="hinge" axis="0 1 0" />
        <geom name="intake_roller_0_geom" type="cylinder" size="0.0254 0.28"
              xyaxes="1 0 0 0 0 1" />
      </body>
      <body name="shooter_flywheel" pos="-0.336 0 0.43">
        <joint name="flywheel_joint" type="hinge" axis="0 -1 0" />
        <geom name="shooter_flywheel_geom" type="cylinder" size="0.0508 0.06"
              xyaxes="1 0 0 0 0 1" />
      </body>
      <geom name="hood_0" type="box" pos="-0.158 0 0.376" size="0.01 0.1 0.005"
            xyaxes="0.290285 0 0.95694 0 1 0" />
      <geom name="hopper_side_left" type="box" pos="0 0.285 0.29" size="0.34 0.005 0.22" />
      <body name="climber_stage" pos="-0.2 0.25 0.3">
        <geom name="climber_rod" type="capsule" fromto="0 0 0  0 0 0.4" size="0.015" />
      </body>
      <geom name="deflector_wedge" type="mesh" mesh="wedge" pos="0.1 0 0.15" class="accent" />
      <site name="flywheel_exit" pos="-0.32 0 0.61" size="0.02" rgba="0 1 0 1" />
      <site name="preload_0" type="sphere" pos="0 0 0.18" size="0.075" rgba="1 1 0 0.3" />
    </body>
  </worldbody>
</mujoco>
"""


def _reject_non_finite_json(token):
    raise AssertionError(f"non-finite JSON constant in GLB: {token!r}")


def _parse_glb(data):
    """Unpacks and validates GLB framing, returning (json_dict, bin_bytes)."""
    if len(data) < _GLB_MIN_BYTES:
        raise AssertionError(f"GLB shorter than header + chunk headers: {len(data)}")
    magic, version, total = struct.unpack_from("<4sII", data, 0)
    if magic != b"glTF" or version != _GLB_VERSION or total != len(data):
        raise AssertionError(
            f"bad GLB header: magic={magic!r} version={version} total={total} len={len(data)}"
        )
    json_len, json_type = struct.unpack_from("<I4s", data, _GLB_HEADER_BYTES)
    json_start = _GLB_HEADER_BYTES + _GLB_CHUNK_HEADER_BYTES
    json_end = json_start + json_len
    if json_type != b"JSON" or json_len % _GLB_ALIGNMENT_BYTES != 0:
        raise AssertionError(f"bad JSON chunk: type={json_type!r} len={json_len}")
    if json_end + _GLB_CHUNK_HEADER_BYTES > len(data):
        raise AssertionError("JSON chunk extends past GLB end")
    bin_len, bin_type = struct.unpack_from("<I4s", data, json_end)
    bin_start = json_end + _GLB_CHUNK_HEADER_BYTES
    if (
        bin_type != b"BIN\0"
        or bin_len % _GLB_ALIGNMENT_BYTES != 0
        or bin_start + bin_len != len(data)
    ):
        raise AssertionError(f"bad BIN chunk: type={bin_type!r} len={bin_len}")
    doc = json.loads(
        data[json_start:json_end].decode("utf-8"),
        parse_constant=_reject_non_finite_json,
    )
    return doc, data[bin_start:bin_start + bin_len]


def _read_vec3_accessor(doc, bin_data, accessor_index):
    acc = doc["accessors"][accessor_index]
    view = doc["bufferViews"][acc["bufferView"]]
    if acc["componentType"] != _GLTF_COMPONENT_FLOAT or acc["type"] != "VEC3":
        raise AssertionError(f"expected float VEC3 accessor, got {acc}")
    offset = view.get("byteOffset", 0) + acc.get("byteOffset", 0)
    count = acc["count"]
    byte_len = count * _VEC3_WIDTH * _FLOAT_BYTES
    if acc.get("byteOffset", 0) + byte_len > view["byteLength"]:
        raise AssertionError("accessor overflows bufferView")
    flat = struct.unpack_from(f"<{count * _VEC3_WIDTH}f", bin_data, offset)
    return [flat[i:i + _VEC3_WIDTH] for i in range(0, len(flat), _VEC3_WIDTH)]


def _read_index_accessor(doc, bin_data, accessor_index):
    acc = doc["accessors"][accessor_index]
    view = doc["bufferViews"][acc["bufferView"]]
    if acc["componentType"] != _GLTF_COMPONENT_USHORT or acc["type"] != "SCALAR":
        raise AssertionError(f"expected UNSIGNED_SHORT SCALAR accessor, got {acc}")
    offset = view.get("byteOffset", 0) + acc.get("byteOffset", 0)
    count = acc["count"]
    byte_len = count * _USHORT_BYTES
    if acc.get("byteOffset", 0) + byte_len > view["byteLength"]:
        raise AssertionError("index accessor overflows bufferView")
    return list(struct.unpack_from(f"<{count}H", bin_data, offset))


def _quat_to_mat3_xyzw(q):
    x, y, z, w = q
    return (
        (1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)),
        (2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)),
        (2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)),
    )


def _mat3_vec(mat, vec):
    return tuple(sum(row[j] * vec[j] for j in range(_VEC3_WIDTH)) for row in mat)


def _mat3_mul(a, b):
    return tuple(
        tuple(sum(a[i][k] * b[k][j] for k in range(_VEC3_WIDTH)) for j in range(_VEC3_WIDTH))
        for i in range(_VEC3_WIDTH)
    )


# REQ-DEV-42, REQ-DEV-56
class RobotGlbTest(unittest.TestCase):

    def test_deterministic_valid_glb_and_cli(self):
        first = robot_glb.build_robot_glb_from_xml(_SWERVE_ROBOT_MJCF)
        second = robot_glb.build_robot_glb_from_xml(_SWERVE_ROBOT_MJCF)
        self.assertEqual(first, second)
        self.assertEqual(len(first) % _GLB_ALIGNMENT_BYTES, 0)

        doc, bin_data = _parse_glb(first)
        self.assertEqual(doc["asset"]["version"], "2.0")
        self.assertEqual(doc["asset"]["generator"], "robot_glb.py")
        self.assertEqual(doc["scenes"][0]["name"], "robot")
        self.assertEqual(len(doc["buffers"]), 1)
        self.assertNotIn("uri", doc["buffers"][0])
        self.assertNotIn("images", doc)
        self.assertLessEqual(doc["buffers"][0]["byteLength"], len(bin_data))

        # Root node is "robot" with -90 deg about +X; Studio's +90 deg about
        # +X recovers robot chassis (x, y, z) 1:1.
        root = doc["nodes"][0]
        self.assertEqual(root["name"], "robot")
        self.assertEqual(root["rotation"], list(field_glb.GLTF_ROOT_ROTATION))
        root_mat = _quat_to_mat3_xyzw(root["rotation"])
        studio_viewer_mat = ((1.0, 0.0, 0.0), (0.0, 0.0, -1.0), (0.0, 1.0, 0.0))
        combined = _mat3_mul(studio_viewer_mat, root_mat)
        for i in range(_VEC3_WIDTH):
            for j in range(_VEC3_WIDTH):
                self.assertAlmostEqual(
                    combined[i][j], 1.0 if i == j else 0.0, delta=_POSE_TOL
                )

        # CLI --xml / --out produces byte-identical GLB.
        with tempfile.TemporaryDirectory() as tmp:
            xml_path = Path(tmp) / "robot.xml"
            out_path = Path(tmp) / "out" / "robot.glb"
            xml_path.write_text(_SWERVE_ROBOT_MJCF, encoding="utf-8")
            rc = robot_glb.main(["--xml", str(xml_path), "--out", str(out_path)])
            self.assertEqual(rc, 0)
            self.assertEqual(out_path.read_bytes(), first)

    def test_swerve_robot_nodes_poses_filtering_and_materials(self):
        raw = robot_glb.build_robot_glb_from_xml(_SWERVE_ROBOT_MJCF)
        doc, _ = _parse_glb(raw)
        nodes_by_name = {n["name"]: n for n in doc["nodes"][1:]}

        # Planes and sites must be skipped.
        self.assertNotIn("carpet_floor", nodes_by_name)
        self.assertNotIn("flywheel_exit", nodes_by_name)
        self.assertNotIn("preload_0", nodes_by_name)

        # Freejoint chassis spawn pos (1.5, -0.75, 0.002) is stripped so nodes
        # sit directly in the robot's own chassis frame.
        fl_wheel = nodes_by_name["front_left_wheel_geom"]
        self.assertEqual(fl_wheel["translation"], [0.3, 0.3, 0.0508])
        self.assertEqual(fl_wheel["scale"], [0.0508, 0.0508, 0.0508])

        fr_wheel = nodes_by_name["front_right_wheel_geom"]
        self.assertEqual(fr_wheel["translation"], [0.3, -0.3, 0.0508])

        # Flywheel cylinder uses xyaxes="1 0 0 0 0 1" -> local Z maps to -Y.
        flywheel = nodes_by_name["shooter_flywheel_geom"]
        self.assertEqual(flywheel["translation"], [-0.336, 0.0, 0.43])
        self.assertEqual(flywheel["scale"], [0.0508, 0.0508, 0.06])
        fw_z = _mat3_vec(_quat_to_mat3_xyzw(flywheel["rotation"]), (0.0, 0.0, 1.0))
        for actual, expected in zip(fw_z, (0.0, -1.0, 0.0)):
            self.assertAlmostEqual(actual, expected, delta=_POSE_TOL)

        # Climber rod capsule uses fromto="0 0 0  0 0 0.4" inside climber_stage
        # at (-0.2, 0.25, 0.3) -> midpoint at (-0.2, 0.25, 0.5).
        climber = nodes_by_name["climber_rod"]
        for actual, expected in zip(climber["translation"], (-0.2, 0.25, 0.5)):
            self.assertAlmostEqual(actual, expected, delta=_POSE_TOL)
        self.assertEqual(climber["scale"], [0.015, 0.015, 0.015])

        def material_of(name):
            mesh_idx = nodes_by_name[name]["mesh"]
            mat_idx = doc["meshes"][mesh_idx]["primitives"][0]["material"]
            return doc["materials"][mat_idx]

        # Hopper side gets translucent polycarbonate BLEND material.
        hopper_mat = material_of("hopper_side_left")
        self.assertEqual(hopper_mat["alphaMode"], "BLEND")
        self.assertLess(
            hopper_mat["pbrMetallicRoughness"]["baseColorFactor"][3], 1.0
        )

        # Explicit <default class="accent"> rgba is honored on deflector_wedge.
        wedge_mat = material_of("deflector_wedge")
        self.assertNotIn("alphaMode", wedge_mat)
        expected_r = ((0.9 + 0.055) / 1.055) ** 2.4
        self.assertAlmostEqual(
            wedge_mat["pbrMetallicRoughness"]["baseColorFactor"][0],
            expected_r,
            places=6,
        )

        # Distinct default colors for bumpers vs wheels vs rollers vs rails.
        bumper_color = material_of("bumper_front")["pbrMetallicRoughness"]["baseColorFactor"]
        wheel_color = material_of("front_left_wheel_geom")["pbrMetallicRoughness"]["baseColorFactor"]
        roller_color = material_of("intake_roller_0_geom")["pbrMetallicRoughness"]["baseColorFactor"]
        rail_color = material_of("rail_front")["pbrMetallicRoughness"]["baseColorFactor"]
        self.assertEqual(
            len({tuple(bumper_color), tuple(wheel_color), tuple(roller_color), tuple(rail_color)}),
            4,
        )

    def test_all_primitives_are_closed_and_outward_wound(self):
        raw = robot_glb.build_robot_glb_from_xml(_SWERVE_ROBOT_MJCF)
        doc, bin_data = _parse_glb(raw)
        shape_names = {m["name"] for m in doc["meshes"]}
        self.assertIn("box", shape_names)
        self.assertIn("cylinder", shape_names)
        self.assertIn("sphere", shape_names)
        self.assertIn("mesh:wedge", shape_names)
        self.assertTrue(any(name.startswith("capsule:") for name in shape_names))

        for mesh in doc["meshes"]:
            prim = mesh["primitives"][0]
            positions = _read_vec3_accessor(doc, bin_data, prim["attributes"]["POSITION"])
            normals = _read_vec3_accessor(doc, bin_data, prim["attributes"]["NORMAL"])
            indices = _read_index_accessor(doc, bin_data, prim["indices"])
            self.assertEqual(len(positions), len(normals))
            self.assertEqual(len(indices) % 3, 0)

            def key(idx):
                p = positions[idx]
                return (
                    round(p[0] * _EDGE_QUANT_PER_M),
                    round(p[1] * _EDGE_QUANT_PER_M),
                    round(p[2] * _EDGE_QUANT_PER_M),
                )

            directed = {}
            signed_volume = 0.0
            for t in range(0, len(indices), 3):
                i0, i1, i2 = indices[t], indices[t + 1], indices[t + 2]
                a, b, c = positions[i0], positions[i1], positions[i2]
                e1 = (b[0] - a[0], b[1] - a[1], b[2] - a[2])
                e2 = (c[0] - a[0], c[1] - a[1], c[2] - a[2])
                face = (
                    e1[1] * e2[2] - e1[2] * e2[1],
                    e1[2] * e2[0] - e1[0] * e2[2],
                    e1[0] * e2[1] - e1[1] * e2[0],
                )
                signed_volume += (
                    a[0] * (b[1] * c[2] - b[2] * c[1])
                    + a[1] * (b[2] * c[0] - b[0] * c[2])
                    + a[2] * (b[0] * c[1] - b[1] * c[0])
                ) / 6.0
                tri = (i0, i1, i2)
                for k in range(3):
                    n = normals[tri[k]]
                    self.assertAlmostEqual(
                        math.sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]),
                        1.0,
                        delta=_POSE_TOL,
                    )
                    self.assertGreater(
                        face[0] * n[0] + face[1] * n[1] + face[2] * n[2],
                        0.0,
                        f"{mesh['name']} triangle {t // 3} faces inward",
                    )
                    edge = (key(tri[k]), key(tri[(k + 1) % 3]))
                    directed[edge] = directed.get(edge, 0) + 1
            self.assertGreater(signed_volume, 0.0, f"{mesh['name']} wound inward")
            for edge, count in directed.items():
                self.assertEqual(count, 1, f"{mesh['name']} duplicate directed edge")
                self.assertEqual(
                    directed.get((edge[1], edge[0]), 0),
                    1,
                    f"{mesh['name']} open boundary edge",
                )

    def test_nested_body_transform_composition_all_orientations(self):
        # Default compiler angle is degrees; test euler, quat, zaxis, axisangle,
        # and fromto composition across nested bodies.
        xml = """\
<mujoco model="nested_arm">
  <worldbody>
    <body name="base" pos="1 0 0" euler="0 0 90">
      <body name="shoulder" pos="0.5 0 0.2" quat="0.70710678 0 0.70710678 0">
        <geom name="link_box" type="box" pos="0 0 0.3" size="0.05 0.05 0.15" />
      </body>
      <body name="post" pos="0 0.4 0">
        <geom name="tilted_cyl" type="cylinder" pos="0 0 0" size="0.02 0.1"
              zaxis="0 0 -1" />
        <geom name="angled_cap" type="capsule" fromto="0 0 0  0.2 0 0" size="0.01" />
        <geom name="spin_box" type="box" pos="0 0 0.5" size="0.05 0.05 0.05"
              axisangle="0 0 1 90" />
      </body>
    </body>
  </worldbody>
</mujoco>
"""
        raw = robot_glb.build_robot_glb_from_xml(xml)
        doc, _ = _parse_glb(raw)
        nodes = {n["name"]: n for n in doc["nodes"][1:]}

        # base rotates +90 deg about Z: local (0.5, 0, 0.2) -> world (1, 0.5, 0.2).
        # shoulder rotates +90 deg about its local Y: local (0, 0, 0.3) ->
        # shoulder parent (+0.3, 0, 0) -> base world (0, +0.3, 0) ->
        # total world pos = (1.0, 0.8, 0.2).
        for actual, expected in zip(nodes["link_box"]["translation"], (1.0, 0.8, 0.2)):
            self.assertAlmostEqual(actual, expected, delta=_POSE_TOL)

        # post at base-local (0, 0.4, 0) -> world (0.6, 0, 0).
        # tilted_cyl has zaxis="0 0 -1" -> local Z maps to (0, 0, -1).
        cyl = nodes["tilted_cyl"]
        for actual, expected in zip(cyl["translation"], (0.6, 0.0, 0.0)):
            self.assertAlmostEqual(actual, expected, delta=_POSE_TOL)
        cyl_z = _mat3_vec(_quat_to_mat3_xyzw(cyl["rotation"]), (0.0, 0.0, 1.0))
        for actual, expected in zip(cyl_z, (0.0, 0.0, -1.0)):
            self.assertAlmostEqual(actual, expected, delta=_POSE_TOL)

        # angled_cap fromto (0,0,0)->(0.2,0,0) in post frame -> midpoint (0.1,0,0)
        # in base frame -> world (0.6, 0.1, 0); local +Z aligns with world +Y.
        cap = nodes["angled_cap"]
        for actual, expected in zip(cap["translation"], (0.6, 0.1, 0.0)):
            self.assertAlmostEqual(actual, expected, delta=_POSE_TOL)
        cap_z = _mat3_vec(_quat_to_mat3_xyzw(cap["rotation"]), (0.0, 0.0, 1.0))
        for actual, expected in zip(cap_z, (0.0, 1.0, 0.0)):
            self.assertAlmostEqual(actual, expected, delta=_POSE_TOL)

        # spin_box: base +90 deg Z + axisangle +90 deg Z = 180 deg Z -> local +X -> -X.
        spin = nodes["spin_box"]
        spin_x = _mat3_vec(_quat_to_mat3_xyzw(spin["rotation"]), (1.0, 0.0, 0.0))
        for actual, expected in zip(spin_x, (-1.0, 0.0, 0.0)):
            self.assertAlmostEqual(actual, expected, delta=_POSE_TOL)

    def test_rejects_malformed_mjcf_inputs(self):
        cases = [
            ("not_xml", "<mujoco><unclosed"),
            ("wrong_root", "<robot><worldbody/></robot>"),
            ("bad_angle", '<mujoco><compiler angle="gradian"/><worldbody/></mujoco>'),
            ("bad_eulerseq", '<mujoco><compiler eulerseq="xyq"/><worldbody/></mujoco>'),
            (
                "multiple_orientations",
                '<mujoco><worldbody><body pos="0 0 0" quat="1 0 0 0" euler="0 0 0">'
                '<geom type="box" size="0.1 0.1 0.1"/></body></worldbody></mujoco>',
            ),
            (
                "zero_quat",
                '<mujoco><worldbody><geom type="box" quat="0 0 0 0" size="0.1 0.1 0.1"/>'
                "</worldbody></mujoco>",
            ),
            (
                "nan_pos",
                '<mujoco><worldbody><geom type="box" pos="nan 0 0" size="0.1 0.1 0.1"/>'
                "</worldbody></mujoco>",
            ),
            (
                "non_positive_size",
                '<mujoco><worldbody><geom type="sphere" size="0"/>'
                "</worldbody></mujoco>",
            ),
            (
                "zero_length_fromto",
                '<mujoco><worldbody><geom type="capsule" fromto="1 2 3  1 2 3" size="0.05"/>'
                "</worldbody></mujoco>",
            ),
            (
                "fromto_with_pos",
                '<mujoco><worldbody><geom type="capsule" pos="0 0 0" '
                'fromto="0 0 0  0 0 1" size="0.05"/></worldbody></mujoco>',
            ),
            (
                "unknown_mesh",
                '<mujoco><worldbody><geom type="mesh" mesh="missing"/></worldbody></mujoco>',
            ),
            (
                "unsupported_kind",
                '<mujoco><worldbody><geom type="hfield" size="1 1 1"/></worldbody></mujoco>',
            ),
        ]
        for label, xml in cases:
            with self.subTest(case=label):
                with self.assertRaises(ValueError):
                    robot_glb.build_robot_glb_from_xml(xml)

    def test_articulated_hierarchy_extras_and_rest_pose_equivalence(self):
        # Robot with:
        # - top-level sliding deployer (position_m + range)
        #   carrying a nested spinning roller (velocity_rps, negative scale)
        # - rotated body with non-zero hinge pivot (position_rad + degree range)
        # - position_rot hinge joint
        # - unrelated <custom><text> entry that must be ignored
        body_xml = """\
  <worldbody>
    <body name="chassis" pos="2.0 -1.0 0.005">
      <freejoint name="chassis_free" />
      <geom name="base_frame" type="box" pos="0 0 0.05" size="0.3 0.3 0.02" />
      <body name="deployer" pos="0.35 0 0.12">
        <joint name="deploy_slide" type="slide" axis="1 0 0" range="0 0.25" />
        <geom name="deployer_arm" type="box" pos="0.1 0 0" size="0.1 0.2 0.015" />
        <body name="roller_mount" pos="0.22 0 0.08">
          <joint name="roller_spin" type="hinge" axis="0 1 0" />
          <geom name="roller_cyl" type="cylinder" size="0.025 0.2"
                xyaxes="1 0 0 0 0 1" />
        </body>
      </body>
      <body name="angled_pivot" pos="-0.20 0 0.40" euler="0 0 90">
        <joint name="pivot_hinge" type="hinge" pos="0.05 0 -0.02"
               axis="0 1 0" range="0 45" />
        <geom name="pivot_plate" type="box" pos="0.15 0 0.06" size="0.05 0.1 0.01" />
      </body>
      <body name="spinner" pos="-0.3 0 0.3">
        <joint name="spinner_rot" type="hinge" axis="0 -1 0" />
        <geom name="spinner_wheel" type="cylinder" size="0.05 0.04" />
      </body>
    </body>
  </worldbody>
"""
        custom_xml = """\
  <custom>
    <text name="other_meta" data="ignored payload" />
    <text name="viz_joint:deploy_slide" data="mech/deploy_m position_m" />
    <text name="viz_joint:roller_spin" data="mech/roller_rps velocity_rps -1.0" />
    <text name="viz_joint:pivot_hinge" data="mech/pivot_rad position_rad 1.5" />
    <text name="viz_joint:spinner_rot" data="mech/spinner_rot position_rot" />
  </custom>
"""
        flat_xml = f'<mujoco model="mech_robot">\n{body_xml}</mujoco>'
        art_xml = f'<mujoco model="mech_robot">\n{custom_xml}{body_xml}</mujoco>'

        flat_doc, _ = _parse_glb(robot_glb.build_robot_glb_from_xml(flat_xml))
        art_bytes = robot_glb.build_robot_glb_from_xml(art_xml)
        self.assertEqual(art_bytes, robot_glb.build_robot_glb_from_xml(art_xml))
        art_doc, _ = _parse_glb(art_bytes)

        # Flat export has zero extras and every geom directly under root.
        for node in flat_doc["nodes"]:
            self.assertNotIn("extras", node)

        nodes = art_doc["nodes"]
        by_name = {n["name"]: (idx, n) for idx, n in enumerate(nodes)}
        root_children = set(nodes[0]["children"])

        # Static base geom and top-level bound joints are direct children of root.
        self.assertIn(by_name["base_frame"][0], root_children)
        self.assertIn(by_name["deploy_slide"][0], root_children)
        self.assertIn(by_name["pivot_hinge"][0], root_children)
        self.assertIn(by_name["spinner_rot"][0], root_children)

        # Nested roller_spin joint and deployer_arm geom are children of deploy_slide.
        deploy_idx, deploy_node = by_name["deploy_slide"]
        roller_idx, roller_node = by_name["roller_spin"]
        self.assertNotIn(roller_idx, root_children)
        self.assertIn(by_name["deployer_arm"][0], deploy_node["children"])
        self.assertIn(roller_idx, deploy_node["children"])
        self.assertIn(by_name["roller_cyl"][0], roller_node["children"])

        # Verify extras.talos_joint schema on each bound joint node.
        deploy_meta = deploy_node["extras"]["talos_joint"]
        self.assertEqual(
            deploy_meta,
            {
                "name": "deploy_slide",
                "type": "slide",
                "axis": [1.0, 0.0, 0.0],
                "channel": "mech/deploy_m",
                "mode": "position_m",
                "scale": 1.0,
                "range": [0.0, 0.25],
            },
        )
        self.assertEqual(deploy_node["translation"], [0.35, 0.0, 0.12])
        self.assertEqual(deploy_node["rotation"], [0.0, 0.0, 0.0, 1.0])

        roller_meta = roller_node["extras"]["talos_joint"]
        self.assertEqual(
            roller_meta,
            {
                "name": "roller_spin",
                "type": "hinge",
                "axis": [0.0, 1.0, 0.0],
                "channel": "mech/roller_rps",
                "mode": "velocity_rps",
                "scale": -1.0,
            },
        )
        self.assertNotIn("range", roller_meta)
        self.assertEqual(roller_node["translation"], [0.22, 0.0, 0.08])

        # angled_pivot has euler="0 0 90" (deg): body +X -> chassis +Y,
        # body +Y -> chassis -X. Hinge pivot (0.05, 0, -0.02) in body frame ->
        # (-0.20, 0.05, 0.38) in chassis frame, axis (0, 1, 0) -> (-1, 0, 0),
        # and degree range [0, 45] converts to radians [0, pi/4].
        _, pivot_node = by_name["pivot_hinge"]
        pivot_meta = pivot_node["extras"]["talos_joint"]
        self.assertEqual(pivot_meta["type"], "hinge")
        self.assertEqual(pivot_meta["mode"], "position_rad")
        self.assertEqual(pivot_meta["scale"], 1.5)
        for actual, expected in zip(pivot_node["translation"], (-0.20, 0.05, 0.38)):
            self.assertAlmostEqual(actual, expected, delta=_POSE_TOL)
        for actual, expected in zip(pivot_meta["axis"], (-1.0, 0.0, 0.0)):
            self.assertAlmostEqual(actual, expected, delta=_POSE_TOL)
        self.assertAlmostEqual(pivot_meta["range"][0], 0.0, delta=_POSE_TOL)
        self.assertAlmostEqual(pivot_meta["range"][1], math.pi / 4.0, delta=_POSE_TOL)

        # spinner_rot uses position_rot without range.
        _, spinner_node = by_name["spinner_rot"]
        self.assertEqual(spinner_node["extras"]["talos_joint"]["mode"], "position_rot")
        self.assertNotIn("range", spinner_node["extras"]["talos_joint"])

        # Compose rest-pose chassis-frame transforms down the articulated tree
        # and assert exact equivalence with the flat export for every mesh geom.
        def resolve_world_meshes(doc):
            out = {}
            doc_nodes = doc["nodes"]

            def walk(idx, parent_pos, parent_mat):
                node = doc_nodes[idx]
                t = node.get("translation", [0.0, 0.0, 0.0])
                r = node.get("rotation", [0.0, 0.0, 0.0, 1.0])
                step_pos = _mat3_vec(parent_mat, t)
                pos = (
                    parent_pos[0] + step_pos[0],
                    parent_pos[1] + step_pos[1],
                    parent_pos[2] + step_pos[2],
                )
                mat = _mat3_mul(parent_mat, _quat_to_mat3_xyzw(r))
                if "mesh" in node:
                    out[node["name"]] = (pos, mat)
                for child_idx in node.get("children", []):
                    walk(child_idx, pos, mat)

            identity = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
            for child_idx in doc_nodes[0].get("children", []):
                walk(child_idx, (0.0, 0.0, 0.0), identity)
            return out

        flat_meshes = resolve_world_meshes(flat_doc)
        art_meshes = resolve_world_meshes(art_doc)
        self.assertEqual(set(art_meshes.keys()), set(flat_meshes.keys()))
        for name, (flat_pos, flat_mat) in flat_meshes.items():
            art_pos, art_mat = art_meshes[name]
            for a, b in zip(art_pos, flat_pos):
                self.assertAlmostEqual(a, b, delta=_POSE_TOL, msg=f"{name} pos")
            for i in range(_VEC3_WIDTH):
                for j in range(_VEC3_WIDTH):
                    self.assertAlmostEqual(
                        art_mat[i][j], flat_mat[i][j], delta=_POSE_TOL, msg=f"{name} rot"
                    )

    def test_rejects_invalid_viz_joint_declarations(self):
        base_body = """\
  <worldbody>
    <body name="chassis" pos="0 0 0">
      <freejoint name="chassis_free" />
      <body name="slide_b" pos="0.1 0 0">
        <joint name="s_joint" type="slide" axis="1 0 0" range="0 0.2" />
        <geom name="s_box" type="box" size="0.05 0.05 0.05" />
      </body>
      <body name="hinge_b" pos="0 0 0.2">
        <joint name="h_joint" type="hinge" axis="0 1 0" />
        <geom name="h_box" type="box" size="0.05 0.05 0.05" />
      </body>
      <body name="ball_b" pos="0 0 0.3">
        <joint name="b_joint" type="ball" />
        <geom name="b_box" type="box" size="0.05 0.05 0.05" />
      </body>
    </body>
  </worldbody>
"""
        cases = [
            ("empty_joint_name", '<text name="viz_joint:" data="ch position_m" />'),
            (
                "duplicate_binding",
                '<text name="viz_joint:s_joint" data="a position_m" />'
                '<text name="viz_joint:s_joint" data="b position_m" />',
            ),
            ("too_few_tokens", '<text name="viz_joint:s_joint" data="ch" />'),
            ("too_many_tokens", '<text name="viz_joint:s_joint" data="ch position_m 1 2" />'),
            ("bad_mode", '<text name="viz_joint:s_joint" data="ch position_deg" />'),
            ("nan_scale", '<text name="viz_joint:s_joint" data="ch position_m nan" />'),
            ("inf_scale", '<text name="viz_joint:s_joint" data="ch position_m inf" />'),
            ("non_numeric_scale", '<text name="viz_joint:s_joint" data="ch position_m fast" />'),
            ("unknown_joint", '<text name="viz_joint:missing" data="ch position_m" />'),
            ("slide_with_hinge_mode", '<text name="viz_joint:s_joint" data="ch velocity_rps" />'),
            ("hinge_with_slide_mode", '<text name="viz_joint:h_joint" data="ch position_m" />'),
            ("ball_joint_unsupported", '<text name="viz_joint:b_joint" data="ch position_rad" />'),
        ]
        for label, custom_inner in cases:
            xml = f"<mujoco><custom>{custom_inner}</custom>{base_body}</mujoco>"
            with self.subTest(case=label):
                with self.assertRaises(ValueError):
                    robot_glb.build_robot_glb_from_xml(xml)

        # Inverted joint range on a bound joint fails closed.
        inverted_range_xml = """\
<mujoco>
  <custom><text name="viz_joint:bad_slide" data="ch position_m" /></custom>
  <worldbody>
    <body name="b" pos="0 0 0">
      <joint name="bad_slide" type="slide" axis="1 0 0" range="0.5 0.1" />
      <geom name="g" type="box" size="0.1 0.1 0.1" />
    </body>
  </worldbody>
</mujoco>
"""
        with self.assertRaises(ValueError):
            robot_glb.build_robot_glb_from_xml(inverted_range_xml)


if __name__ == "__main__":
    unittest.main()
