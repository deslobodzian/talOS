"""Hermetic unit tests for talOS/simulation/mujoco/field_glb.py (REQ-DEV-53).

Verifies deterministic byte-identical GLB generation, glTF 2.0 binary layout
and 4-byte chunk/view alignment, box/cylinder/convex-hull closed outward-wound
geometry, plane/site filtering, sRGB-to-linear RGBA and BLEND vs opaque
materials, Z-up -> Y-up root frame conversion, and fail-closed rejection of
invalid/non-finite/zero quaternions, >65534-vertex meshes, and bad inputs.
"""

import json
import math
import struct
import unittest
from unittest import mock

from talOS.simulation.mujoco import field_glb

_IDENTITY_QUAT = (1.0, 0.0, 0.0, 0.0)
_GLB_HEADER_BYTES = 12
_GLB_CHUNK_HEADER_BYTES = 8
_GLB_MIN_BYTES = _GLB_HEADER_BYTES + 2 * _GLB_CHUNK_HEADER_BYTES
_GLB_ALIGNMENT_BYTES = 4
_GLB_VERSION = 2
_GLTF_COMPONENT_USHORT = 5123
_GLTF_COMPONENT_FLOAT = 5126
_MAX_VALID_USHORT_VERTICES = 65534
_OVERFLOW_USHORT_VERTICES = 65535
_FLOAT_BYTES = 4
_USHORT_BYTES = 2
_VEC3_WIDTH = 3
_POSE_TOL = 1e-6
_EDGE_QUANT_PER_M = 1e6


class _Geom:
    """Minimal duck-typed object matching FieldGeom without inheriting from it."""

    def __init__(self, tag, name, kind, pos, quat=_IDENTITY_QUAT, size=(),
                 mesh=None, rgba="0.5 0.5 0.5 1"):
        self.tag = tag
        self.name = name
        self.kind = kind
        self.pos = tuple(pos)
        self.quat = tuple(quat)
        self.size = tuple(size)
        self.mesh = mesh
        self.rgba = rgba


def _reject_non_finite_json(token):
    raise AssertionError(f"non-finite JSON constant in GLB: {token!r}")


def _parse_glb(data):
    """Unpacks and validates GLB container framing, returning (json_dict, bin)."""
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
    if (bin_type != b"BIN\0" or bin_len % _GLB_ALIGNMENT_BYTES != 0
            or bin_start + bin_len != len(data)):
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


def _wedge_vertices():
    """Triangular prism (ramp) plus one interior point the hull must discard."""
    return [
        (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (1.0, 0.0, 0.5),
        (0.0, 2.0, 0.0), (1.0, 2.0, 0.0), (1.0, 2.0, 0.5),
        (0.7, 1.0, 0.1),  # strictly interior
    ]


def _sample_scene():
    meshes = {
        "ramp": _wedge_vertices(),
        "unused_hull": [
            (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0),
        ],
    }
    items = [
        _Geom("geom", "floor_plane", "plane", (4.0, 2.0, 0.0), size=(8.0, 4.0, 0.1),
              rgba="0.42 0.42 0.42 1"),
        _Geom("site", "centre_marker", "sphere", (4.0, 2.0, 0.0), size=(0.05,)),
        _Geom("geom", "wall_box", "box", (1.5, -0.0, 0.5), size=(0.2, 1.0, 0.5),
              rgba="0.15 0.3 0.85 1"),
        _Geom("geom", "post_cyl", "cylinder", (2.0, 1.0, 0.4),
              quat=(0.0, 0.0, 0.0, 2.0), size=(0.05, 0.4),
              rgba="0.75 0.78 0.8 0.35"),
        _Geom("geom", "ramp_mesh", "mesh", (3.0, 0.5, 0.0), mesh="ramp",
              rgba="0.02 0.5 1.0 1"),
        _Geom("geom", "wall_box_copy", "box", (5.0, 1.0, 0.5), size=(0.1, 0.5, 0.5),
              rgba="0.15 0.3 0.85 1"),
    ]
    return meshes, items


# REQ-DEV-53
class FieldGlbTest(unittest.TestCase):

    def test_deterministic_and_mesh_order_independent(self):
        meshes, items = _sample_scene()
        first = field_glb.build_field_glb(meshes, items)
        second = field_glb.build_field_glb(meshes, items)
        self.assertEqual(first, second)

        reordered_meshes = dict(reversed(list(meshes.items())))
        self.assertEqual(first, field_glb.build_field_glb(reordered_meshes, iter(items)))

        doc, _ = _parse_glb(first)
        self.assertEqual(doc["asset"]["version"], "2.0")
        self.assertEqual(doc["asset"]["generator"], "field_glb.py")
        self.assertEqual(doc["scenes"][0]["name"], "field")

        custom = field_glb.build_field_glb(
            meshes, items, scene_name="arena_v1", generator="custom_gen.py"
        )
        custom_doc, _ = _parse_glb(custom)
        self.assertEqual(custom_doc["scenes"][0]["name"], "arena_v1")
        self.assertEqual(custom_doc["asset"]["generator"], "custom_gen.py")

    def test_glb_container_alignment_bounds_and_self_contained(self):
        meshes, items = _sample_scene()
        raw = field_glb.build_field_glb(meshes, items)
        self.assertEqual(len(raw) % _GLB_ALIGNMENT_BYTES, 0)
        doc, bin_data = _parse_glb(raw)

        self.assertEqual(len(doc["buffers"]), 1)
        self.assertNotIn("uri", doc["buffers"][0])
        self.assertNotIn("images", doc)
        self.assertLessEqual(doc["buffers"][0]["byteLength"], len(bin_data))

        # Unreferenced mesh asset must not produce accessors or bufferViews.
        # Shapes packed: box, cylinder, mesh:ramp -> 3 shapes x 3 views/accessors.
        self.assertEqual(len(doc["bufferViews"]), 9)
        self.assertEqual(len(doc["accessors"]), 9)
        for view in doc["bufferViews"]:
            self.assertEqual(view["buffer"], 0)
            self.assertEqual(view["byteOffset"] % _GLB_ALIGNMENT_BYTES, 0)
            self.assertLessEqual(view["byteOffset"] + view["byteLength"], len(bin_data))

        for mesh in doc["meshes"]:
            for prim in mesh["primitives"]:
                pos_idx = prim["attributes"]["POSITION"]
                acc = doc["accessors"][pos_idx]
                positions = _read_vec3_accessor(doc, bin_data, pos_idx)
                self.assertEqual(len(positions), acc["count"])
                for p in positions:
                    for axis in range(_VEC3_WIDTH):
                        self.assertTrue(math.isfinite(p[axis]))
                        self.assertGreaterEqual(p[axis], acc["min"][axis])
                        self.assertLessEqual(p[axis], acc["max"][axis])
                indices = _read_index_accessor(doc, bin_data, prim["indices"])
                idx_acc = doc["accessors"][prim["indices"]]
                self.assertEqual(min(indices), idx_acc["min"][0])
                self.assertEqual(max(indices), idx_acc["max"][0])
                self.assertLess(max(indices), acc["count"])

    def test_primitives_are_closed_and_outward_wound(self):
        meshes, items = _sample_scene()
        doc, bin_data = _parse_glb(field_glb.build_field_glb(meshes, items))
        exported_shapes = {m["name"] for m in doc["meshes"]}
        self.assertEqual(exported_shapes, {"box", "cylinder", "mesh:ramp"})

        for mesh in doc["meshes"]:
            prim = mesh["primitives"][0]
            positions = _read_vec3_accessor(doc, bin_data, prim["attributes"]["POSITION"])
            normals = _read_vec3_accessor(doc, bin_data, prim["attributes"]["NORMAL"])
            indices = _read_index_accessor(doc, bin_data, prim["indices"])
            self.assertEqual(len(positions), len(normals))
            self.assertEqual(len(indices) % 3, 0)

            def key(i):
                p = positions[i]
                return (round(p[0] * _EDGE_QUANT_PER_M),
                        round(p[1] * _EDGE_QUANT_PER_M),
                        round(p[2] * _EDGE_QUANT_PER_M))

            directed = {}
            signed_volume = 0.0
            for t in range(0, len(indices), 3):
                i0, i1, i2 = indices[t], indices[t + 1], indices[t + 2]
                a, b, c = positions[i0], positions[i1], positions[i2]
                e1 = (b[0] - a[0], b[1] - a[1], b[2] - a[2])
                e2 = (c[0] - a[0], c[1] - a[1], c[2] - a[2])
                face = (e1[1] * e2[2] - e1[2] * e2[1],
                        e1[2] * e2[0] - e1[0] * e2[2],
                        e1[0] * e2[1] - e1[1] * e2[0])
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
                        1.0, delta=_POSE_TOL,
                    )
                    self.assertGreater(
                        face[0] * n[0] + face[1] * n[1] + face[2] * n[2], 0.0,
                        f"{mesh['name']} triangle {t // 3} faces away from normals",
                    )
                    edge = (key(tri[k]), key(tri[(k + 1) % 3]))
                    directed[edge] = directed.get(edge, 0) + 1
            self.assertGreater(signed_volume, 0.0, f"{mesh['name']} wound inward")
            for edge, count in directed.items():
                self.assertEqual(count, 1, f"{mesh['name']} duplicate directed edge")
                self.assertEqual(directed.get((edge[1], edge[0]), 0), 1,
                                 f"{mesh['name']} open boundary edge")

        # Cylinder has 32 radial segments and lies within radius 1 of local z.
        cyl_mesh = next(m for m in doc["meshes"] if m["name"] == "cylinder")
        cyl_pos = _read_vec3_accessor(
            doc, bin_data, cyl_mesh["primitives"][0]["attributes"]["POSITION"]
        )
        # 2 * 32 side verts + 2 * (1 centre + 32 ring) cap verts = 130 verts.
        self.assertEqual(len(cyl_pos), 4 * field_glb.CYLINDER_SEGMENTS + 2)
        for x, y, z in cyl_pos:
            self.assertLessEqual(math.hypot(x, y), 1.0 + _POSE_TOL)
            self.assertLessEqual(abs(z), 1.0 + _POSE_TOL)

        # Ramp convex hull encloses the 6 outer corners and drops the interior point.
        ramp_mesh = next(m for m in doc["meshes"] if m["name"] == "mesh:ramp")
        ramp_pos = _read_vec3_accessor(
            doc, bin_data, ramp_mesh["primitives"][0]["attributes"]["POSITION"]
        )
        unique_corners = {(round(p[0], 5), round(p[1], 5), round(p[2], 5)) for p in ramp_pos}
        self.assertEqual(len(unique_corners), 6)
        self.assertNotIn((0.7, 1.0, 0.1), unique_corners)

    def test_plane_and_site_filtering_and_empty_scene(self):
        meshes, items = _sample_scene()
        doc, _ = _parse_glb(field_glb.build_field_glb(meshes, items))
        node_names = [n["name"] for n in doc["nodes"]]
        self.assertEqual(
            node_names,
            ["field", "wall_box", "post_cyl", "ramp_mesh", "wall_box_copy"],
        )
        self.assertEqual(doc["nodes"][0]["children"], [1, 2, 3, 4])

        empty_items = [
            _Geom("geom", "floor", "plane", (0.0, 0.0, 0.0), size=(5.0, 5.0, 0.1)),
            _Geom("site", "origin", "sphere", (0.0, 0.0, 0.0), size=(0.05,)),
        ]
        empty_doc, _ = _parse_glb(field_glb.build_field_glb({}, empty_items))
        self.assertEqual(len(empty_doc["nodes"]), 1)
        self.assertEqual(empty_doc["nodes"][0]["name"], "field")
        self.assertNotIn("children", empty_doc["nodes"][0])

    def test_materials_srgb_linearization_alpha_blend_and_dedup(self):
        meshes, items = _sample_scene()
        doc, _ = _parse_glb(field_glb.build_field_glb(meshes, items))
        nodes_by_name = {n["name"]: n for n in doc["nodes"][1:]}

        # Two box geoms with identical rgba share the same glTF mesh and material.
        self.assertEqual(nodes_by_name["wall_box"]["mesh"],
                         nodes_by_name["wall_box_copy"]["mesh"])
        self.assertEqual(len(doc["materials"]), 3)

        def mat_for(name):
            mesh_idx = nodes_by_name[name]["mesh"]
            mat_idx = doc["meshes"][mesh_idx]["primitives"][0]["material"]
            return doc["materials"][mat_idx]

        # Opaque material omits alphaMode and applies gamma-segment linearization.
        opaque = mat_for("wall_box")
        self.assertNotIn("alphaMode", opaque)
        self.assertFalse(opaque.get("doubleSided", False))
        pbr = opaque["pbrMetallicRoughness"]
        self.assertEqual(pbr["metallicFactor"], 0.0)
        self.assertEqual(pbr["roughnessFactor"], 0.9)
        expected_blue = [((c + 0.055) / 1.055) ** 2.4 for c in (0.15, 0.3, 0.85)] + [1.0]
        for actual, expected in zip(pbr["baseColorFactor"], expected_blue):
            self.assertAlmostEqual(actual, expected, places=12)

        # Translucent material sets alphaMode == "BLEND" with alpha unchanged.
        translucent = mat_for("post_cyl")
        self.assertEqual(translucent["alphaMode"], "BLEND")
        self.assertAlmostEqual(
            translucent["pbrMetallicRoughness"]["baseColorFactor"][3], 0.35, places=12
        )

        # Low sRGB channel (<= 0.04045) uses linear slope / 12.92; 1.0 stays 1.0.
        ramp_color = mat_for("ramp_mesh")["pbrMetallicRoughness"]["baseColorFactor"]
        self.assertAlmostEqual(ramp_color[0], 0.02 / 12.92, places=12)
        self.assertAlmostEqual(ramp_color[1], ((0.5 + 0.055) / 1.055) ** 2.4, places=12)
        self.assertAlmostEqual(ramp_color[2], 1.0, places=12)
        self.assertEqual(ramp_color[3], 1.0)

    def test_root_z_up_to_y_up_rotation_and_pose_normalization(self):
        meshes, items = _sample_scene()
        doc, _ = _parse_glb(field_glb.build_field_glb(meshes, items))
        root = doc["nodes"][0]
        self.assertEqual(root["rotation"], list(field_glb.GLTF_ROOT_ROTATION))

        # Root rotation (-90 deg about +x) maps field (x, y, z) -> glTF (x, z, -y).
        root_mat = _quat_to_mat3_xyzw(root["rotation"])
        mapped = _mat3_vec(root_mat, (1.0, 2.0, 3.0))
        for actual, expected in zip(mapped, (1.0, 3.0, -2.0)):
            self.assertAlmostEqual(actual, expected, delta=_POSE_TOL)

        # Viewer inverse (+90 deg about +x) recovers the exact field-frame pose.
        viewer_mat = ((1.0, 0.0, 0.0), (0.0, 0.0, -1.0), (0.0, 1.0, 0.0))
        combined = _mat3_mul(viewer_mat, root_mat)
        for i in range(_VEC3_WIDTH):
            for j in range(_VEC3_WIDTH):
                self.assertAlmostEqual(combined[i][j], 1.0 if i == j else 0.0,
                                       delta=_POSE_TOL)

        # post_cyl passed non-unit quat (w=0, x=0, y=0, z=2) -> glTF [0, 0, 1, 0].
        nodes_by_name = {n["name"]: n for n in doc["nodes"][1:]}
        post = nodes_by_name["post_cyl"]
        self.assertEqual(post["rotation"], [0.0, 0.0, 1.0, 0.0])
        self.assertEqual(post["scale"], [0.05, 0.05, 0.4])
        # Signed zero -0.0 in wall_box pos must canonicalize to +0.0.
        wall = nodes_by_name["wall_box"]
        self.assertEqual(wall["translation"], [1.5, 0.0, 0.5])
        self.assertFalse(math.copysign(1.0, wall["translation"][1]) < 0.0)
        self.assertEqual(nodes_by_name["ramp_mesh"]["scale"], [1.0, 1.0, 1.0])

    def test_rejects_invalid_non_finite_and_zero_quaternions(self):
        bad_quats = [
            (0.0, 0.0, 0.0, 0.0),
            (1e-13, 0.0, 0.0, 0.0),
            (math.nan, 0.0, 0.0, 0.0),
            (1.0, math.inf, 0.0, 0.0),
            (1.0, 0.0, -math.inf, 0.0),
            (1e200, 0.0, 0.0, 0.0),
            (1.0, 0.0, 0.0),
            (True, 0.0, 0.0, 0.0),
        ]
        for quat in bad_quats:
            with self.subTest(quat=quat):
                geom = _Geom("geom", "bad_q", "box", (0.0, 0.0, 0.0),
                             quat=quat, size=(0.5, 0.5, 0.5))
                with self.assertRaises(ValueError):
                    field_glb.build_field_glb({}, [geom])

    def test_rejects_meshes_exceeding_ushort_vertex_limit(self):
        mesh_geom = _Geom("geom", "dense_mesh", "mesh", (0.0, 0.0, 0.0),
                          mesh="dense")
        meshes = {"dense": _wedge_vertices()}

        # Boundary: 65535 vertices (0xFFFF reserved in UNSIGNED_SHORT) is refused.
        too_many_pos = [(0.0, 0.0, 0.0)] * _OVERFLOW_USHORT_VERTICES
        too_many_nrm = [(0.0, 0.0, 1.0)] * _OVERFLOW_USHORT_VERTICES
        with mock.patch.object(
            field_glb, "_hull", return_value=(too_many_pos, too_many_nrm, [0, 1, 2])
        ):
            with self.assertRaisesRegex(ValueError, "UNSIGNED_SHORT"):
                field_glb.build_field_glb(meshes, [mesh_geom])

        # Boundary: 65534 vertices is accepted cleanly.
        max_pos = [(0.0, 0.0, 0.0)] * _MAX_VALID_USHORT_VERTICES
        max_nrm = [(0.0, 0.0, 1.0)] * _MAX_VALID_USHORT_VERTICES
        with mock.patch.object(
            field_glb, "_hull",
            return_value=(max_pos, max_nrm, [0, 1, _MAX_VALID_USHORT_VERTICES - 1]),
        ):
            doc, _ = _parse_glb(field_glb.build_field_glb(meshes, [mesh_geom]))
            dense_mesh = next(m for m in doc["meshes"] if m["name"] == "mesh:dense")
            pos_acc = doc["accessors"][dense_mesh["primitives"][0]["attributes"]["POSITION"]]
            self.assertEqual(pos_acc["count"], _MAX_VALID_USHORT_VERTICES)

    def test_rejects_malformed_geoms_meshes_and_materials(self):
        cases = [
            ("unsupported_kind", {},
             [_Geom("geom", "ball", "sphere", (0.0, 0.0, 0.0), size=(0.1,))]),
            ("unknown_mesh", {},
             [_Geom("geom", "missing", "mesh", (0.0, 0.0, 0.0), mesh="absent")]),
            ("degenerate_hull",
             {"flat": [(0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0)]},
             [_Geom("geom", "flat_g", "mesh", (0.0, 0.0, 0.0), mesh="flat")]),
            ("coplanar_4pt_hull",
             {"quad": [(0.0, 0.0, 0.0), (1.0, 0.0, 0.0),
                       (1.0, 1.0, 0.0), (0.0, 1.0, 0.0)]},
             [_Geom("geom", "quad_g", "mesh", (0.0, 0.0, 0.0), mesh="quad")]),
            ("non_finite_mesh_vertex",
             {"nan_m": [(math.nan, 0.0, 0.0), (1.0, 0.0, 0.0),
                        (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)]},
             [_Geom("geom", "nan_g", "mesh", (0.0, 0.0, 0.0), mesh="nan_m")]),
            ("non_finite_pos", {},
             [_Geom("geom", "p", "box", (math.inf, 0.0, 0.0), size=(0.5, 0.5, 0.5))]),
            ("non_positive_box_size", {},
             [_Geom("geom", "b", "box", (0.0, 0.0, 0.0), size=(0.5, 0.0, 0.5))]),
            ("non_positive_cylinder_size", {},
             [_Geom("geom", "c", "cylinder", (0.0, 0.0, 0.0), size=(-0.1, 0.5))]),
            ("missing_rgba", {},
             [_Geom("geom", "r", "box", (0.0, 0.0, 0.0), size=(0.5, 0.5, 0.5), rgba=None)]),
            ("out_of_range_rgba", {},
             [_Geom("geom", "r", "box", (0.0, 0.0, 0.0), size=(0.5, 0.5, 0.5),
                    rgba="-0.1 0.5 0.5 1")]),
            ("non_finite_rgba", {},
             [_Geom("geom", "r", "box", (0.0, 0.0, 0.0), size=(0.5, 0.5, 0.5),
                    rgba="nan 0.5 0.5 1")]),
        ]
        for label, meshes, items in cases:
            with self.subTest(case=label):
                with self.assertRaises(ValueError):
                    field_glb.build_field_glb(meshes, items)


if __name__ == "__main__":
    unittest.main()
