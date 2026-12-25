"""Deterministic MJCF-items to glTF 2.0 binary (GLB) exporter (REQ-DEV-53).

Exports static field geometry (boxes, cylinders, convex-hull meshes) as a
self-contained glTF 2.0 binary with no external URIs, images, or MuJoCo runtime
dependency (stdlib-only Python 3.9+).

Frame: input items live in a Z-up field frame (+x toward the Blue wall, +y
across, +z up, metres). glTF 2.0 is Y-up, so the root node ("field") carries GLTF_ROOT_ROTATION
(-90 deg about +x), mapping field (x, y, z) -> glTF (x, z, -y). A Z-up viewer
rotates the loaded scene back by +90 deg about +x.
"""

from collections.abc import Iterable, Mapping, Sequence
import json
import math
import struct
from typing import Optional, Protocol

# -90 deg about +x in glTF (x, y, z, w) order: Z-up field -> glTF Y-up.
GLTF_ROOT_ROTATION = (-math.sqrt(1 / 2), 0.0, 0.0, math.sqrt(1 / 2))
CYLINDER_SEGMENTS = 32

# Geometric tolerances, IEC 61966-2-1 sRGB transfer, and matte PBR defaults.
_HULL_PLANE_EPS_M = 1e-9
_HULL_FACE_VERTEX_EPS_M = 1e-7
_HULL_NORMAL_DEDUP_DOT_MIN = 1.0 - _HULL_PLANE_EPS_M
_HULL_AXIS_ALIGNMENT_LIMIT = 0.9
_CONVEX_TURN_EPS_M2 = 1e-12
_QUAT_MIN_NORM = 1e-12
_SRGB_LINEAR_THRESHOLD = 0.04045
_SRGB_LINEAR_SLOPE = 12.92
_SRGB_GAMMA_OFFSET = 0.055
_SRGB_GAMMA_SCALE = 1.055
_SRGB_GAMMA_EXPONENT = 2.4
_DEFAULT_METALLIC_FACTOR = 0.0
_DEFAULT_ROUGHNESS_FACTOR = 0.9

# glTF 2.0 container, bufferView target, and accessor constants (§3.6, §4.4).
_GLB_MAGIC = b"glTF"
_GLB_VERSION = 2
_GLB_HEADER_BYTES = 12
_GLB_CHUNK_HEADER_BYTES = 8
_GLB_ALIGNMENT_BYTES = 4
_GLB_CHUNK_JSON = b"JSON"
_GLB_CHUNK_BIN = b"BIN\0"
_GLTF_ASSET_VERSION = "2.0"
_GLTF_TARGET_ARRAY_BUFFER = 34962
_GLTF_TARGET_ELEMENT_ARRAY_BUFFER = 34963
_GLTF_COMPONENT_UNSIGNED_SHORT = 5123
_GLTF_COMPONENT_FLOAT = 5126
_GLTF_MAX_USHORT_VERTICES = 65535  # 0xFFFF reserved in UNSIGNED_SHORT indices.
_VEC3_COMPONENTS = 3
_QUAT_COMPONENTS = 4
_RGBA_COMPONENTS = 4
_CYLINDER_MIN_SIZE_COMPONENTS = 2
_MIN_POLYGON_VERTICES = 3
_MESH_KEY_PREFIX = "mesh:"
_SUPPORTED_GEOM_KINDS = frozenset({"box", "cylinder", "mesh"})

_Vec3 = tuple[float, float, float]
_Geometry = tuple[list[_Vec3], list[_Vec3], list[int]]


class FieldGeom(Protocol):
    """Duck-typed protocol for static MJCF items accepted by build_field_glb.

    Callers may pass any object providing these attributes. Non-"geom" tags
    (e.g. "site") and "plane" geoms are skipped; supported kinds are "box",
    "cylinder", and "mesh".
    """

    tag: str  # "geom" to export; other tags (e.g. "site") are skipped
    kind: str  # "box", "cylinder", "mesh", or "plane"
    name: str  # glTF node name
    pos: Sequence[float]  # (x, y, z) metres in the Z-up field frame
    quat: Sequence[float]  # (w, x, y, z) MuJoCo scalar-first quaternion
    size: Sequence[float]  # half-extents: (hx,hy,hz) box; (r,hl,...) cylinder
    rgba: Optional[str]  # space-separated sRGB "r g b a" in [0, 1]
    mesh: Optional[str]  # key in `meshes` when kind == "mesh", else None


def _cross(a: _Vec3, b: _Vec3) -> _Vec3:
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0])


def _dot(a: _Vec3, b: _Vec3) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _scale(a: _Vec3, factor: float) -> _Vec3:
    return (a[0] * factor, a[1] * factor, a[2] * factor)


def _finite_number(value: object, label: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{label} is not a number: {value!r}")
    out = float(value)
    if not math.isfinite(out):
        raise ValueError(f"{label} is not finite: {value!r}")
    return out


def _canonical_zero(value: float) -> float:
    return 0.0 if value == 0.0 else value


def _from_polygons(faces: Sequence[tuple[Sequence[_Vec3], _Vec3]]) -> _Geometry:
    """Flat-shaded triangles from convex polygons wound CCW seen from outside."""
    positions: list[_Vec3] = []
    normals: list[_Vec3] = []
    indices: list[int] = []
    for corners, normal in faces:
        first = len(positions)
        positions += corners
        normals += [normal] * len(corners)
        for k in range(1, len(corners) - 1):
            indices += [first, first + k, first + k + 1]
    return positions, normals, indices


def _unit_box() -> _Geometry:
    """Box from -1 to 1 on each axis, flat faces with outward normals."""
    faces: list[tuple[list[_Vec3], _Vec3]] = []
    for axis in range(_VEC3_COMPONENTS):
        u, v = (axis + 1) % _VEC3_COMPONENTS, (axis + 2) % _VEC3_COMPONENTS
        for sign in (-1.0, 1.0):
            corners: list[_Vec3] = []
            for a, b in ((-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)):
                p = [0.0, 0.0, 0.0]
                p[axis], p[u], p[v] = sign, a, b
                corners.append((p[0], p[1], p[2]))
            if sign < 0:
                corners.reverse()
            faces.append((corners, (sign if axis == 0 else 0.0,
                                    sign if axis == 1 else 0.0,
                                    sign if axis == 2 else 0.0)))
    return _from_polygons(faces)


def _unit_cylinder() -> _Geometry:
    """Radius 1, from z = -1 to 1 (MuJoCo's cylinder axis is its local z)."""
    n = CYLINDER_SEGMENTS
    ring = [(math.cos(2 * math.pi * k / n), math.sin(2 * math.pi * k / n))
            for k in range(n)]
    positions, normals, indices = [], [], []
    for x, y in ring:  # side wall, smooth radial normals
        positions += [(x, y, -1.0), (x, y, 1.0)]
        normals += [(x, y, 0.0), (x, y, 0.0)]
    for k in range(n):
        a, b = 2 * k, 2 * ((k + 1) % n)
        indices += [a, b, a + 1, b, b + 1, a + 1]
    for z in (-1.0, 1.0):  # flat end caps
        centre = len(positions)
        positions += [(0.0, 0.0, z), *((x, y, z) for x, y in ring)]
        normals += [(0.0, 0.0, z)] * (n + 1)
        for k in range(n):
            a, b = centre + 1 + k, centre + 1 + (k + 1) % n
            indices += [centre, a, b] if z > 0 else [centre, b, a]
    return positions, normals, indices


def _convex_ring(points: Sequence[tuple[float, float]]) -> list[tuple[float, float]]:
    """Andrew's monotone chain: CCW convex polygon without collinear points."""
    def turn(o: tuple[float, float], a: tuple[float, float],
             b: tuple[float, float]) -> float:
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower, upper = [], []
    for p in points:
        while len(lower) >= 2 and turn(lower[-2], lower[-1], p) <= _CONVEX_TURN_EPS_M2:
            lower.pop()
        lower.append(p)
    for p in reversed(points):
        while len(upper) >= 2 and turn(upper[-2], upper[-1], p) <= _CONVEX_TURN_EPS_M2:
            upper.pop()
        upper.append(p)
    return lower[:-1] + upper[:-1]


def _hull(points: Sequence[Sequence[float]]) -> _Geometry:
    """Outward-wound convex hull of a small vertex set (O(n^4) brute force)."""
    verts: list[_Vec3] = []
    for idx, raw in enumerate(points):
        if len(raw) != _VEC3_COMPONENTS:
            raise ValueError(f"mesh vertex {idx} must have {_VEC3_COMPONENTS} coordinates")
        verts.append((_finite_number(raw[0], f"mesh vertex {idx}[0]"),
                      _finite_number(raw[1], f"mesh vertex {idx}[1]"),
                      _finite_number(raw[2], f"mesh vertex {idx}[2]")))
    planes: list[tuple[_Vec3, float]] = []
    for i, vi in enumerate(verts):
        for j in range(i + 1, len(verts)):
            e1 = (verts[j][0] - vi[0], verts[j][1] - vi[1], verts[j][2] - vi[2])
            for k in range(j + 1, len(verts)):
                e2 = (verts[k][0] - vi[0], verts[k][1] - vi[1], verts[k][2] - vi[2])
                n = _cross(e1, e2)
                length = math.sqrt(_dot(n, n))
                if length < _HULL_PLANE_EPS_M:
                    continue
                n = _scale(n, 1 / length)
                d = _dot(n, vi)
                side = [_dot(n, p) - d for p in verts]
                lo, hi = min(side), max(side)
                if hi <= _HULL_PLANE_EPS_M and lo < -_HULL_PLANE_EPS_M:
                    pass
                elif lo >= -_HULL_PLANE_EPS_M and hi > _HULL_PLANE_EPS_M:
                    n, d = _scale(n, -1), -d
                else:
                    continue
                if not any(_dot(n, m) > _HULL_NORMAL_DEDUP_DOT_MIN
                           and abs(d - e) < _HULL_PLANE_EPS_M for m, e in planes):
                    planes.append((n, d))
    faces: list[tuple[list[_Vec3], _Vec3]] = []
    for n, d in planes:
        on = [p for p in verts if abs(_dot(n, p) - d) < _HULL_FACE_VERTEX_EPS_M]
        # Right-handed basis (u, v, n) in the face's plane.
        helper = (1.0, 0.0, 0.0) if abs(n[0]) < _HULL_AXIS_ALIGNMENT_LIMIT else (0.0, 1.0, 0.0)
        raw_u = _cross(helper, n)
        u = _scale(raw_u, 1 / math.sqrt(_dot(raw_u, raw_u)))
        v = _cross(n, u)
        flat = sorted({(_dot(p, u), _dot(p, v)): p for p in on}.items())
        polygon = _convex_ring([f for f, _ in flat])
        if len(polygon) >= _MIN_POLYGON_VERTICES:
            lookup = dict(flat)
            faces.append(([lookup[f] for f in polygon], n))
    return _from_polygons(faces)


def _srgb_to_linear(channel: float) -> float:
    if channel <= _SRGB_LINEAR_THRESHOLD:
        return channel / _SRGB_LINEAR_SLOPE
    return ((channel + _SRGB_GAMMA_OFFSET) / _SRGB_GAMMA_SCALE) ** _SRGB_GAMMA_EXPONENT


def _linear_rgba(text: Optional[str], geom_name: str) -> list[float]:
    """Converts MJCF sRGB 'r g b a' to glTF linear baseColorFactor (alpha unchanged)."""
    if not isinstance(text, str):
        raise ValueError(f"geom {geom_name!r} has missing or non-string rgba")
    parts = text.split()
    if len(parts) != _RGBA_COMPONENTS:
        raise ValueError(f"geom {geom_name!r} rgba must have {_RGBA_COMPONENTS} values: {text!r}")
    channels = [_finite_number(float(c), f"geom {geom_name!r} rgba") for c in parts]
    if any(c < 0.0 or c > 1.0 for c in channels):
        raise ValueError(f"geom {geom_name!r} rgba component out of [0, 1]: {text!r}")
    r, g, b, a = channels
    return [_srgb_to_linear(r), _srgb_to_linear(g), _srgb_to_linear(b), a]


def _node_transform(item: FieldGeom) -> tuple[list[float], list[float], list[float]]:
    """Validates pose/size and returns glTF (translation, rotation_xyzw, scale)."""
    if len(item.pos) != _VEC3_COMPONENTS:
        raise ValueError(f"geom {item.name!r} pos must have {_VEC3_COMPONENTS} components")
    pos = [_canonical_zero(_finite_number(c, f"geom {item.name!r} pos")) for c in item.pos]
    if len(item.quat) != _QUAT_COMPONENTS or not all(
            not isinstance(c, bool) and isinstance(c, (int, float)) and math.isfinite(float(c))
            for c in item.quat):
        raise ValueError(f"geom {item.name!r} has invalid quaternion")
    w, x, y, z = (float(c) for c in item.quat)
    norm = math.sqrt(w * w + x * x + y * y + z * z)
    if not (norm > _QUAT_MIN_NORM) or not math.isfinite(norm):
        raise ValueError(f"geom {item.name!r} has invalid quaternion")
    rot = [_canonical_zero(c / norm) for c in (x, y, z, w)]
    if item.kind == "box":
        if len(item.size) != _VEC3_COMPONENTS:
            raise ValueError(f"box geom {item.name!r} size must have {_VEC3_COMPONENTS} components")
        raw_size = [_finite_number(c, f"geom {item.name!r} size") for c in item.size]
    elif item.kind == "cylinder":
        if len(item.size) < _CYLINDER_MIN_SIZE_COMPONENTS:
            raise ValueError(f"cylinder geom {item.name!r} size needs radius and half-length")
        r = _finite_number(item.size[0], f"geom {item.name!r} radius")
        hl = _finite_number(item.size[1], f"geom {item.name!r} half-length")
        raw_size = [r, r, hl]
    else:
        return pos, rot, [1.0, 1.0, 1.0]
    if any(dim <= 0.0 for dim in raw_size):
        raise ValueError(f"geom {item.name!r} size must be positive, got {item.size!r}")
    return pos, rot, [_canonical_zero(dim) for dim in raw_size]


def _pack_shape_accessors(key: str, geometry: _Geometry, binary: bytearray,
                          views: list[dict], accessors: list[dict]) -> tuple[int, int, int]:
    """Packs POSITION, NORMAL, and UNSIGNED_SHORT indices into GLB views/accessors."""
    positions, normals, indices = geometry
    if len(positions) != len(normals) or not positions or not indices:
        raise ValueError(f"glTF mesh {key!r} has invalid or empty geometry")
    if len(positions) >= _GLTF_MAX_USHORT_VERTICES:
        raise ValueError(
            f"glTF mesh {key!r} has {len(positions)} vertices (exceeds UNSIGNED_SHORT limit)")
    min_index, max_index = min(indices), max(indices)
    if min_index < 0 or max_index >= len(positions):
        raise ValueError(f"glTF mesh {key!r} index out of range [0, {len(positions) - 1}]")

    def view(data: bytes, target: int) -> int:
        binary.extend(b"\0" * (-len(binary) % _GLB_ALIGNMENT_BYTES))
        views.append({"buffer": 0, "byteOffset": len(binary),
                      "byteLength": len(data), "target": target})
        binary.extend(data)
        return len(views) - 1

    flat = [c for p in positions for c in p]
    pos_view = view(struct.pack(f"<{len(flat)}f", *flat), _GLTF_TARGET_ARRAY_BUFFER)
    lows = [min(p[i] for p in positions) for i in range(_VEC3_COMPONENTS)]
    highs = [max(p[i] for p in positions) for i in range(_VEC3_COMPONENTS)]
    # Store bounds as the packed float32 values so reader checks are exact.
    lows = [_canonical_zero(v) for v in struct.unpack("<3f", struct.pack("<3f", *lows))]
    highs = [_canonical_zero(v) for v in struct.unpack("<3f", struct.pack("<3f", *highs))]
    pos_acc = len(accessors)
    accessors.append({"bufferView": pos_view, "componentType": _GLTF_COMPONENT_FLOAT,
                      "count": len(positions), "type": "VEC3", "min": lows, "max": highs})
    flat = [c for n in normals for c in n]
    normal_view = view(struct.pack(f"<{len(flat)}f", *flat), _GLTF_TARGET_ARRAY_BUFFER)
    accessors.append({"bufferView": normal_view, "componentType": _GLTF_COMPONENT_FLOAT,
                      "count": len(normals), "type": "VEC3"})
    index_view = view(struct.pack(f"<{len(indices)}H", *indices),
                      _GLTF_TARGET_ELEMENT_ARRAY_BUFFER)
    accessors.append({"bufferView": index_view, "componentType": _GLTF_COMPONENT_UNSIGNED_SHORT,
                      "count": len(indices), "type": "SCALAR",
                      "min": [min_index], "max": [max_index]})
    return (pos_acc, pos_acc + 1, pos_acc + 2)


def build_field_glb(meshes: Mapping[str, Sequence[Sequence[float]]],
                    items: Iterable[FieldGeom], *, scene_name: str = "field",
                    generator: str = "field_glb.py") -> bytes:
    """Exports static field items and vertex-only meshes as a deterministic GLB.

    Skips non-"geom" items (e.g. "site") and "plane" geoms (viewers draw their
    own floor). Places exported geoms under root node "field" rotated by
    GLTF_ROOT_ROTATION (-90 deg about +x). Raises ValueError on invalid inputs.
    """
    if not isinstance(scene_name, str) or not isinstance(generator, str):
        raise ValueError("scene_name and generator must be strings")
    geoms = [item for item in items if item.tag == "geom" and item.kind != "plane"]
    referenced: set[str] = set()
    for item in geoms:
        if item.kind not in _SUPPORTED_GEOM_KINDS:
            raise ValueError(f"geom {item.name!r} has unsupported kind {item.kind!r}")
        if item.kind == "mesh":
            if not item.mesh or item.mesh not in meshes:
                raise ValueError(f"geom {item.name!r} references unknown mesh {item.mesh!r}")
            referenced.add(item.mesh)

    shapes: dict[str, _Geometry] = {"box": _unit_box(), "cylinder": _unit_cylinder()}
    for name in sorted(meshes):
        if name in referenced:
            shapes[_MESH_KEY_PREFIX + name] = _hull(meshes[name])

    binary = bytearray()
    views, accessors, gltf_meshes, materials = [], [], [], []
    material_of: dict[str, int] = {}
    coloured: dict[tuple[str, int], int] = {}
    mesh_of = {k: _pack_shape_accessors(k, g, binary, views, accessors)
               for k, g in shapes.items()}

    root: dict = {"name": "field", "rotation": list(GLTF_ROOT_ROTATION)}
    if geoms:
        root["children"] = list(range(1, len(geoms) + 1))
    nodes: list[dict] = [root]

    for item in geoms:
        if item.rgba not in material_of:
            colour = _linear_rgba(item.rgba, item.name)
            material: dict = {"pbrMetallicRoughness": {
                "baseColorFactor": colour, "metallicFactor": _DEFAULT_METALLIC_FACTOR,
                "roughnessFactor": _DEFAULT_ROUGHNESS_FACTOR}}
            if colour[-1] < 1.0:
                material["alphaMode"] = "BLEND"
            materials.append(material)
            material_of[item.rgba] = len(materials) - 1
        key = _MESH_KEY_PREFIX + item.mesh if item.kind == "mesh" else item.kind
        pair = (key, material_of[item.rgba])
        if pair not in coloured:
            position, normal, index = mesh_of[key]
            gltf_meshes.append({"name": key, "primitives": [{
                "attributes": {"POSITION": position, "NORMAL": normal},
                "indices": index, "material": pair[1]}]})
            coloured[pair] = len(gltf_meshes) - 1
        pos, rot, scale_v = _node_transform(item)
        nodes.append({"name": item.name, "mesh": coloured[pair],
                      "translation": pos, "rotation": rot, "scale": scale_v})

    binary.extend(b"\0" * (-len(binary) % _GLB_ALIGNMENT_BYTES))
    gltf = {
        "asset": {"version": _GLTF_ASSET_VERSION, "generator": generator},
        "scene": 0, "scenes": [{"name": scene_name, "nodes": [0]}],
        "nodes": nodes, "meshes": gltf_meshes, "materials": materials,
        "accessors": accessors, "bufferViews": views,
        "buffers": [{"byteLength": len(binary)}],
    }
    text = json.dumps(gltf, separators=(",", ":"), sort_keys=True,
                      allow_nan=False).encode("utf-8")
    text += b" " * (-len(text) % _GLB_ALIGNMENT_BYTES)
    total = _GLB_HEADER_BYTES + 2 * _GLB_CHUNK_HEADER_BYTES + len(text) + len(binary)
    return (struct.pack("<4sII", _GLB_MAGIC, _GLB_VERSION, total)
            + struct.pack("<I4s", len(text), _GLB_CHUNK_JSON) + text
            + struct.pack("<I4s", len(binary), _GLB_CHUNK_BIN) + bytes(binary))
