"""Deterministic robot MJCF XML to glTF 2.0 binary (GLB) exporter.

Converts any MuJoCo robot MJCF file into a self-contained glTF 2.0 binary
(`.glb`) with zero external URIs, images, or MuJoCo runtime dependency
(stdlib-only Python 3.9+; REQ-DEV-42, REQ-DEV-56).

Reuses geometry packing, sRGB-to-linear material conversion, and Z-up -> Y-up
root framing from `frc.simulation.field_glb`.

Frame: robot geometry is composed in the Z-up robot chassis frame (+x forward,
+y left, +z up, metres). When a top-level `<body>` directly under `<worldbody>`
carries a `<freejoint>` (or `<joint type="free">`), its frame is treated as the
robot chassis origin `(0, 0, 0)` so world spawn offsets are not baked into the
robot mesh. The glTF root node ("robot") carries `field_glb.GLTF_ROOT_ROTATION`
(-90 deg about +x), mapping chassis (x, y, z) -> glTF (x, z, -y) so Studio's
+90 deg about +x viewer rotation recovers robot coordinates 1:1.
"""

from __future__ import annotations

import argparse
from collections.abc import Iterable, Mapping, Sequence
from dataclasses import dataclass
import json
import math
from pathlib import Path
import struct
import sys
import xml.etree.ElementTree as ET

from frc.simulation import field_glb

# Primitive tessellation densities (kept compact so meshes stay far below the
# glTF UNSIGNED_SHORT 65535-vertex limit).
SPHERE_LAT_SEGMENTS = 16
SPHERE_LON_SEGMENTS = 24
CAPSULE_HEMI_LAT_SEGMENTS = 8
CAPSULE_LON_SEGMENTS = 24

_VEC3_COMPONENTS = 3
_QUAT_COMPONENTS = 4
_AXISANGLE_COMPONENTS = 4
_XYAXES_COMPONENTS = 6
_FROMTO_COMPONENTS = 6
_CYLINDER_MIN_SIZE_COMPONENTS = 2
_CAPSULE_MIN_SIZE_COMPONENTS = 2
_QUAT_MIN_NORM = 1e-12
_AXIS_MIN_NORM = 1e-12
_FROMTO_MIN_LEN_M = 1e-9
_CAPSULE_ASPECT_DECIMALS = 6
_CAPSULE_KEY_PREFIX = "capsule:"
_MESH_KEY_PREFIX = "mesh:"
_IDENTITY_POS = (0.0, 0.0, 0.0)
_IDENTITY_QUAT = (1.0, 0.0, 0.0, 0.0)
_ANTIPARALLEL_Z_DOT_MAX = -1.0 + 1e-9
_ANTIPARALLEL_Z_QUAT = (0.0, 1.0, 0.0, 0.0)

_DEFAULT_METALLIC_FACTOR = 0.0
_DEFAULT_ROUGHNESS_FACTOR = 0.85

# glTF 2.0 binary framing constants (matching field_glb.py).
_GLB_MAGIC = b"glTF"
_GLB_VERSION = 2
_GLB_HEADER_BYTES = 12
_GLB_CHUNK_HEADER_BYTES = 8
_GLB_ALIGNMENT_BYTES = 4
_GLB_CHUNK_JSON = b"JSON"
_GLB_CHUNK_BIN = b"BIN\0"
_GLTF_ASSET_VERSION = "2.0"

_SUPPORTED_GEOM_KINDS = frozenset({"box", "cylinder", "sphere", "capsule", "mesh"})
_ORIENTATION_ATTRS = ("quat", "xyaxes", "zaxis", "axisangle", "euler")
_EULER_AXES = frozenset("xyzXYZ")

# Deterministic sRGB ("r g b a") fallback colors for robot MJCF geoms that omit
# `rgba`, ordered by specificity.
_DEFAULT_PART_PALETTE: tuple[tuple[tuple[str, ...], str], ...] = (
    (("bumper",), "0.20 0.28 0.42 1"),
    (("wheel", "tire", "tread"), "0.12 0.13 0.15 1"),
    (("roller", "feeder"), "0.92 0.45 0.10 1"),
    (("intake",), "0.22 0.58 0.32 1"),
    (("flywheel",), "0.68 0.72 0.76 1"),
    (("hood", "shooter", "turret"), "0.36 0.40 0.46 1"),
    (("hopper", "pocket", "gate", "fence", "polycarb"), "0.72 0.78 0.84 0.45"),
    (("climber", "hook", "elevator", "arm", "wrist"), "0.15 0.65 0.68 1"),
    (("rail", "belly", "frame", "chassis", "gusset", "plate"), "0.26 0.29 0.33 1"),
)
_FALLBACK_PART_RGBA = "0.48 0.52 0.58 1"

_Vec3 = tuple[float, float, float]
_Quat = tuple[float, float, float, float]
_Geometry = tuple[list[_Vec3], list[_Vec3], list[int]]


@dataclass(frozen=True)
class RobotGeom:
    """One robot visual primitive resolved into the Z-up robot chassis frame."""

    name: str
    kind: str  # "box", "cylinder", "sphere", "capsule", or "mesh"
    pos: _Vec3  # (x, y, z) metres in the Z-up chassis frame
    quat: _Quat  # (w, x, y, z) scalar-first unit quaternion
    size: tuple[float, ...]  # half-extents / radii matching MJCF conventions
    rgba: str  # space-separated sRGB "r g b a" in [0, 1]
    mesh: str | None = None


def _dot(a: _Vec3, b: _Vec3) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _cross(a: _Vec3, b: _Vec3) -> _Vec3:
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def _norm3(v: _Vec3) -> float:
    return math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])


def _unit3(v: _Vec3, label: str) -> _Vec3:
    length = _norm3(v)
    if not math.isfinite(length) or length <= _AXIS_MIN_NORM:
        raise ValueError(f"{label} must have finite non-zero length: {v!r}")
    return (v[0] / length, v[1] / length, v[2] / length)


def _canonical_quat(q: _Quat, label: str) -> _Quat:
    w, x, y, z = (field_glb._finite_number(c, label) for c in q)
    norm = math.sqrt(w * w + x * x + y * y + z * z)
    if not math.isfinite(norm) or norm <= _QUAT_MIN_NORM:
        raise ValueError(f"{label} has zero or non-finite norm: {q!r}")
    w, x, y, z = w / norm, x / norm, y / norm, z / norm
    # Canonical hemisphere sign so equivalent q and -q serialize identically.
    for comp in (w, x, y, z):
        if comp != 0.0:
            if comp < 0.0:
                w, x, y, z = -w, -x, -y, -z
            break
    return (
        field_glb._canonical_zero(w),
        field_glb._canonical_zero(x),
        field_glb._canonical_zero(y),
        field_glb._canonical_zero(z),
    )


def _quat_mul(a: _Quat, b: _Quat) -> _Quat:
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    )


def _quat_rotate_vec(q: _Quat, v: _Vec3) -> _Vec3:
    w, qx, qy, qz = q
    qv = (qx, qy, qz)
    t = _cross(qv, v)
    t2 = (2.0 * t[0], 2.0 * t[1], 2.0 * t[2])
    c = _cross(qv, t2)
    return (
        v[0] + w * t2[0] + c[0],
        v[1] + w * t2[1] + c[1],
        v[2] + w * t2[2] + c[2],
    )


def _compose_pose(
    parent_pos: _Vec3,
    parent_quat: _Quat,
    local_pos: _Vec3,
    local_quat: _Quat,
    label: str,
) -> tuple[_Vec3, _Quat]:
    rotated = _quat_rotate_vec(parent_quat, local_pos)
    pos = (
        field_glb._canonical_zero(parent_pos[0] + rotated[0]),
        field_glb._canonical_zero(parent_pos[1] + rotated[1]),
        field_glb._canonical_zero(parent_pos[2] + rotated[2]),
    )
    quat = _canonical_quat(_quat_mul(parent_quat, local_quat), label)
    return pos, quat


def _mat3_to_quat(c0: _Vec3, c1: _Vec3, c2: _Vec3, label: str) -> _Quat:
    """Converts orthonormal columns [c0 | c1 | c2] to scalar-first quaternion."""
    r00, r10, r20 = c0
    r01, r11, r21 = c1
    r02, r12, r22 = c2
    trace = r00 + r11 + r22
    if trace > 0.0:
        s = 2.0 * math.sqrt(trace + 1.0)
        raw = (0.25 * s, (r21 - r12) / s, (r02 - r20) / s, (r10 - r01) / s)
    elif r00 > r11 and r00 > r22:
        s = 2.0 * math.sqrt(1.0 + r00 - r11 - r22)
        raw = ((r21 - r12) / s, 0.25 * s, (r01 + r10) / s, (r02 + r20) / s)
    elif r11 > r22:
        s = 2.0 * math.sqrt(1.0 + r11 - r00 - r22)
        raw = ((r02 - r20) / s, (r01 + r10) / s, 0.25 * s, (r12 + r21) / s)
    else:
        s = 2.0 * math.sqrt(1.0 + r22 - r00 - r11)
        raw = ((r10 - r01) / s, (r02 + r20) / s, (r12 + r21) / s, 0.25 * s)
    return _canonical_quat(raw, label)


def _quat_from_xyaxes(values: Sequence[float], label: str) -> _Quat:
    x = _unit3((values[0], values[1], values[2]), f"{label} xyaxes x")
    raw_y = (values[3], values[4], values[5])
    proj = _dot(raw_y, x)
    orth_y = (
        raw_y[0] - proj * x[0],
        raw_y[1] - proj * x[1],
        raw_y[2] - proj * x[2],
    )
    y = _unit3(orth_y, f"{label} xyaxes y")
    z = _unit3(_cross(x, y), f"{label} xyaxes z")
    return _mat3_to_quat(x, y, z, f"{label} xyaxes")


def _quat_from_zaxis(values: Sequence[float], label: str) -> _Quat:
    z = _unit3((values[0], values[1], values[2]), f"{label} zaxis")
    if z[2] <= _ANTIPARALLEL_Z_DOT_MAX:
        return _ANTIPARALLEL_Z_QUAT
    return _canonical_quat((1.0 + z[2], -z[1], z[0], 0.0), f"{label} zaxis")


def _quat_from_axisangle(
    values: Sequence[float], angle_scale_rad: float, label: str
) -> _Quat:
    axis = _unit3((values[0], values[1], values[2]), f"{label} axisangle")
    half_rad = 0.5 * values[3] * angle_scale_rad
    s = math.sin(half_rad)
    return _canonical_quat(
        (math.cos(half_rad), axis[0] * s, axis[1] * s, axis[2] * s),
        f"{label} axisangle",
    )


def _axis_quat(axis_char: str, angle_rad: float) -> _Quat:
    half = 0.5 * angle_rad
    c, s = math.cos(half), math.sin(half)
    lower = axis_char.lower()
    if lower == "x":
        return (c, s, 0.0, 0.0)
    if lower == "y":
        return (c, 0.0, s, 0.0)
    return (c, 0.0, 0.0, s)


def _quat_from_euler(
    values: Sequence[float],
    angle_scale_rad: float,
    eulerseq: str,
    label: str,
) -> _Quat:
    q = _IDENTITY_QUAT
    for axis_char, angle in zip(eulerseq, values):
        step = _axis_quat(axis_char, angle * angle_scale_rad)
        # Lowercase: intrinsic (rotating body-fixed) axes; uppercase: extrinsic.
        q = _quat_mul(q, step) if axis_char.islower() else _quat_mul(step, q)
    return _canonical_quat(q, f"{label} euler")


def _parse_floats(
    text: str, expected_count: int | None, label: str
) -> tuple[float, ...]:
    parts = text.split()
    if expected_count is not None and len(parts) != expected_count:
        raise ValueError(
            f"{label} expected {expected_count} numbers, got {len(parts)}: {text!r}"
        )
    if not parts:
        raise ValueError(f"{label} must not be empty")
    values: list[float] = []
    for raw in parts:
        try:
            num = float(raw)
        except ValueError as exc:
            raise ValueError(f"{label} has non-numeric token {raw!r}") from exc
        if not math.isfinite(num):
            raise ValueError(f"{label} has non-finite value {raw!r}")
        values.append(num)
    return tuple(values)


def _parse_orientation(
    attrs: Mapping[str, str],
    angle_scale_rad: float,
    eulerseq: str,
    label: str,
) -> _Quat:
    present = [key for key in _ORIENTATION_ATTRS if key in attrs]
    if len(present) > 1:
        raise ValueError(
            f"{label} specifies multiple orientation attributes: {present!r}"
        )
    if not present:
        return _IDENTITY_QUAT
    key = present[0]
    raw = attrs[key]
    if key == "quat":
        vals = _parse_floats(raw, _QUAT_COMPONENTS, f"{label} quat")
        return _canonical_quat(vals, f"{label} quat")
    if key == "xyaxes":
        vals = _parse_floats(raw, _XYAXES_COMPONENTS, f"{label} xyaxes")
        return _quat_from_xyaxes(vals, label)
    if key == "zaxis":
        vals = _parse_floats(raw, _VEC3_COMPONENTS, f"{label} zaxis")
        return _quat_from_zaxis(vals, label)
    if key == "axisangle":
        vals = _parse_floats(raw, _AXISANGLE_COMPONENTS, f"{label} axisangle")
        return _quat_from_axisangle(vals, angle_scale_rad, label)
    vals = _parse_floats(raw, _VEC3_COMPONENTS, f"{label} euler")
    return _quat_from_euler(vals, angle_scale_rad, eulerseq, label)


def _default_rgba_for_geom(geom_name: str, body_name: str) -> str:
    combined = f"{geom_name} {body_name}".lower()
    for tokens, rgba in _DEFAULT_PART_PALETTE:
        if any(token in combined for token in tokens):
            return rgba
    return _FALLBACK_PART_RGBA


def _parse_defaults(root: ET.Element) -> dict[str, dict[str, str]]:
    """Collects inherited `<default>` `<geom>` attributes keyed by class name."""
    geom_defaults: dict[str, dict[str, str]] = {"": {}}

    def walk(elem: ET.Element, parent_attrs: dict[str, str]) -> None:
        merged = dict(parent_attrs)
        for child in elem:
            if child.tag == "geom":
                merged.update(child.attrib)
        class_name = elem.get("class", "")
        geom_defaults[class_name] = merged
        for child in elem:
            if child.tag == "default":
                walk(child, merged)

    for default_elem in root.findall("default"):
        walk(default_elem, geom_defaults[""])
    return geom_defaults


def _parse_mesh_assets(root: ET.Element) -> dict[str, list[_Vec3]]:
    """Collects inline vertex-list `<asset><mesh name="..." vertex="..."/>`."""
    meshes: dict[str, list[_Vec3]] = {}
    for asset in root.findall("asset"):
        for mesh_elem in asset.findall("mesh"):
            name = mesh_elem.get("name")
            vertex_text = mesh_elem.get("vertex")
            if not name or not vertex_text:
                continue
            flat = _parse_floats(vertex_text, None, f"mesh {name!r} vertex")
            if len(flat) % _VEC3_COMPONENTS != 0:
                raise ValueError(
                    f"mesh {name!r} vertex count must be a multiple of 3"
                )
            meshes[name] = [
                (flat[i], flat[i + 1], flat[i + 2])
                for i in range(0, len(flat), _VEC3_COMPONENTS)
            ]
    return meshes


def _has_free_joint(body_elem: ET.Element) -> bool:
    for child in body_elem:
        if child.tag == "freejoint":
            return True
        if child.tag == "joint" and child.get("type") == "free":
            return True
    return False


def _parse_geom_element(
    geom_elem: ET.Element,
    body_name: str,
    body_pos: _Vec3,
    body_quat: _Quat,
    inherited_class: str,
    geom_defaults: Mapping[str, Mapping[str, str]],
    angle_scale_rad: float,
    eulerseq: str,
    geom_index: int,
) -> RobotGeom | None:
    cls_name = geom_elem.get("class") or inherited_class
    attrs: dict[str, str] = dict(geom_defaults.get("", {}))
    if cls_name and cls_name in geom_defaults:
        attrs.update(geom_defaults[cls_name])
    attrs.update(geom_elem.attrib)

    mesh_name = attrs.get("mesh")
    kind = attrs.get("type")
    if not kind:
        kind = "mesh" if mesh_name else "sphere"
    if kind == "plane":
        return None
    if kind not in _SUPPORTED_GEOM_KINDS:
        raise ValueError(
            f"geom {attrs.get('name', geom_index)!r} has unsupported kind {kind!r}"
        )

    fallback_name = (
        f"{body_name}_geom_{geom_index}" if body_name else f"geom_{geom_index}"
    )
    name = attrs.get("name") or fallback_name
    label = f"geom {name!r}"

    if "fromto" in attrs:
        if "pos" in geom_elem.attrib or any(
            k in geom_elem.attrib for k in _ORIENTATION_ATTRS
        ):
            raise ValueError(
                f"{label} cannot combine fromto with pos or orientation attributes"
            )
        ft = _parse_floats(attrs["fromto"], _FROMTO_COMPONENTS, f"{label} fromto")
        p1, p2 = (ft[0], ft[1], ft[2]), (ft[3], ft[4], ft[5])
        diff = (p2[0] - p1[0], p2[1] - p1[1], p2[2] - p1[2])
        length = _norm3(diff)
        if not math.isfinite(length) or length <= _FROMTO_MIN_LEN_M:
            raise ValueError(f"{label} fromto endpoints coincide: {ft!r}")
        local_pos: _Vec3 = (
            0.5 * (p1[0] + p2[0]),
            0.5 * (p1[1] + p2[1]),
            0.5 * (p1[2] + p2[2]),
        )
        local_quat = _quat_from_zaxis(diff, label)
        half_len = 0.5 * length
        raw_size = _parse_floats(attrs.get("size", ""), None, f"{label} size")
        if kind in ("cylinder", "capsule"):
            size: tuple[float, ...] = (raw_size[0], half_len)
        elif kind == "box":
            hx = raw_size[0]
            hy = raw_size[1] if len(raw_size) >= 2 else hx
            size = (hx, hy, half_len)
        else:
            raise ValueError(f"{label} kind {kind!r} does not support fromto")
    else:
        local_pos = (
            _parse_floats(attrs["pos"], _VEC3_COMPONENTS, f"{label} pos")
            if "pos" in attrs
            else _IDENTITY_POS
        )
        local_quat = _parse_orientation(attrs, angle_scale_rad, eulerseq, label)
        if kind == "mesh":
            size = ()
        else:
            if "size" not in attrs:
                raise ValueError(f"{label} ({kind}) is missing required 'size'")
            size = _parse_floats(attrs["size"], None, f"{label} size")

    if kind == "box" and len(size) != _VEC3_COMPONENTS:
        raise ValueError(f"box {label} size must have 3 values, got {size!r}")
    if kind == "cylinder" and len(size) < _CYLINDER_MIN_SIZE_COMPONENTS:
        raise ValueError(f"cylinder {label} size needs radius and half-length")
    if kind == "capsule" and len(size) < _CAPSULE_MIN_SIZE_COMPONENTS:
        raise ValueError(f"capsule {label} size needs radius and half-length")
    if kind == "sphere" and not size:
        raise ValueError(f"sphere {label} size needs radius")
    if kind != "mesh" and any(dim <= 0.0 for dim in size):
        raise ValueError(f"{label} size must be positive, got {size!r}")

    world_pos, world_quat = _compose_pose(
        body_pos, body_quat, local_pos, local_quat, label
    )
    rgba = attrs.get("rgba") or _default_rgba_for_geom(name, body_name)
    return RobotGeom(
        name=name,
        kind=kind,
        pos=world_pos,
        quat=world_quat,
        size=size,
        rgba=rgba,
        mesh=mesh_name if kind == "mesh" else None,
    )


def parse_robot_mjcf(
    xml_text: str,
) -> tuple[dict[str, list[_Vec3]], list[RobotGeom]]:
    """Parses a robot MJCF XML string into vertex meshes and chassis-frame geoms."""
    try:
        root = ET.fromstring(xml_text)
    except ET.ParseError as exc:
        raise ValueError(f"invalid MJCF XML: {exc}") from exc
    if root.tag != "mujoco":
        raise ValueError(f"expected <mujoco> root element, got <{root.tag}>")

    compiler = root.find("compiler")
    angle_mode = compiler.get("angle", "degree") if compiler is not None else "degree"
    if angle_mode == "radian":
        angle_scale_rad = 1.0
    elif angle_mode == "degree":
        angle_scale_rad = math.pi / 180.0
    else:
        raise ValueError(f"unsupported <compiler angle={angle_mode!r}>")

    eulerseq = compiler.get("eulerseq", "xyz") if compiler is not None else "xyz"
    if len(eulerseq) != _VEC3_COMPONENTS or any(c not in _EULER_AXES for c in eulerseq):
        raise ValueError(f"unsupported <compiler eulerseq={eulerseq!r}>")

    meshes = _parse_mesh_assets(root)
    geom_defaults = _parse_defaults(root)
    worldbody = root.find("worldbody")
    if worldbody is None:
        return meshes, []

    geoms: list[RobotGeom] = []

    def walk_body(
        elem: ET.Element,
        parent_pos: _Vec3,
        parent_quat: _Quat,
        inherited_class: str,
        *,
        is_worldbody: bool = False,
    ) -> None:
        geom_counter = 0
        body_name = "" if is_worldbody else elem.get("name", "")
        active_class = elem.get("childclass") or inherited_class

        if is_worldbody:
            cur_pos, cur_quat = parent_pos, parent_quat
        elif parent_pos == _IDENTITY_POS and parent_quat == _IDENTITY_QUAT and _has_free_joint(elem):
            # A top-level freejoint body is the mobile robot chassis root; keep
            # the GLB centered in the chassis's own frame rather than baking
            # its initial world spawn offset into every mesh node.
            cur_pos, cur_quat = _IDENTITY_POS, _IDENTITY_QUAT
        else:
            label = f"body {body_name or '<unnamed>'!r}"
            local_pos = (
                _parse_floats(elem.attrib["pos"], _VEC3_COMPONENTS, f"{label} pos")
                if "pos" in elem.attrib
                else _IDENTITY_POS
            )
            local_quat = _parse_orientation(
                elem.attrib, angle_scale_rad, eulerseq, label
            )
            cur_pos, cur_quat = _compose_pose(
                parent_pos, parent_quat, local_pos, local_quat, label
            )

        for child in elem:
            if child.tag == "geom":
                parsed = _parse_geom_element(
                    child,
                    body_name,
                    cur_pos,
                    cur_quat,
                    active_class,
                    geom_defaults,
                    angle_scale_rad,
                    eulerseq,
                    geom_counter,
                )
                geom_counter += 1
                if parsed is not None:
                    geoms.append(parsed)
            elif child.tag == "body":
                walk_body(child, cur_pos, cur_quat, active_class)

    walk_body(worldbody, _IDENTITY_POS, _IDENTITY_QUAT, "", is_worldbody=True)
    return meshes, geoms


def _unit_sphere(
    lat_segments: int = SPHERE_LAT_SEGMENTS,
    lon_segments: int = SPHERE_LON_SEGMENTS,
) -> _Geometry:
    """Closed, outward-wound UV sphere of radius 1 with smooth unit normals."""
    positions: list[_Vec3] = [(0.0, 0.0, -1.0)]
    normals: list[_Vec3] = [(0.0, 0.0, -1.0)]
    ring_starts: list[int] = []

    for lat in range(1, lat_segments):
        phi = -0.5 * math.pi + math.pi * lat / lat_segments
        z = math.sin(phi)
        rho = math.cos(phi)
        ring_starts.append(len(positions))
        for lon in range(lon_segments):
            theta = 2.0 * math.pi * lon / lon_segments
            v = (rho * math.cos(theta), rho * math.sin(theta), z)
            positions.append(v)
            normals.append(v)

    north_idx = len(positions)
    positions.append((0.0, 0.0, 1.0))
    normals.append((0.0, 0.0, 1.0))

    indices: list[int] = []
    first_ring = ring_starts[0]
    for lon in range(lon_segments):
        nxt = (lon + 1) % lon_segments
        indices.extend((0, first_ring + nxt, first_ring + lon))

    for r in range(len(ring_starts) - 1):
        lo = ring_starts[r]
        hi = ring_starts[r + 1]
        for lon in range(lon_segments):
            nxt = (lon + 1) % lon_segments
            v00, v01 = lo + lon, lo + nxt
            v10, v11 = hi + lon, hi + nxt
            indices.extend((v00, v01, v11, v00, v11, v10))

    last_ring = ring_starts[-1]
    for lon in range(lon_segments):
        nxt = (lon + 1) % lon_segments
        indices.extend((north_idx, last_ring + lon, last_ring + nxt))

    return positions, normals, indices


def _unit_capsule(
    half_length_over_radius: float,
    hemi_lat_segments: int = CAPSULE_HEMI_LAT_SEGMENTS,
    lon_segments: int = CAPSULE_LON_SEGMENTS,
) -> _Geometry:
    """Closed, outward-wound capsule of radius 1 and cylinder half-length `h`."""
    h = half_length_over_radius
    positions: list[_Vec3] = [(0.0, 0.0, -h - 1.0)]
    normals: list[_Vec3] = [(0.0, 0.0, -1.0)]
    ring_starts: list[int] = []

    # South hemisphere: latitude from (-pi/2, 0] inclusive of the equator.
    for lat in range(1, hemi_lat_segments + 1):
        phi = -0.5 * math.pi + (0.5 * math.pi) * lat / hemi_lat_segments
        nz = math.sin(phi)
        rho = math.cos(phi)
        ring_starts.append(len(positions))
        for lon in range(lon_segments):
            theta = 2.0 * math.pi * lon / lon_segments
            nx, ny = rho * math.cos(theta), rho * math.sin(theta)
            positions.append((nx, ny, -h + nz))
            normals.append((nx, ny, nz))

    # North hemisphere: latitude from [0, +pi/2) inclusive of the equator.
    for lat in range(hemi_lat_segments):
        phi = (0.5 * math.pi) * lat / hemi_lat_segments
        nz = math.sin(phi)
        rho = math.cos(phi)
        ring_starts.append(len(positions))
        for lon in range(lon_segments):
            theta = 2.0 * math.pi * lon / lon_segments
            nx, ny = rho * math.cos(theta), rho * math.sin(theta)
            positions.append((nx, ny, h + nz))
            normals.append((nx, ny, nz))

    north_idx = len(positions)
    positions.append((0.0, 0.0, h + 1.0))
    normals.append((0.0, 0.0, 1.0))

    indices: list[int] = []
    first_ring = ring_starts[0]
    for lon in range(lon_segments):
        nxt = (lon + 1) % lon_segments
        indices.extend((0, first_ring + nxt, first_ring + lon))

    for r in range(len(ring_starts) - 1):
        lo = ring_starts[r]
        hi = ring_starts[r + 1]
        for lon in range(lon_segments):
            nxt = (lon + 1) % lon_segments
            v00, v01 = lo + lon, lo + nxt
            v10, v11 = hi + lon, hi + nxt
            indices.extend((v00, v01, v11, v00, v11, v10))

    last_ring = ring_starts[-1]
    for lon in range(lon_segments):
        nxt = (lon + 1) % lon_segments
        indices.extend((north_idx, last_ring + lon, last_ring + nxt))

    return positions, normals, indices


def _geom_shape_and_scale(geom: RobotGeom) -> tuple[str, list[float]]:
    if geom.kind == "box":
        return "box", [field_glb._canonical_zero(c) for c in geom.size[:3]]
    if geom.kind == "cylinder":
        r, hl = geom.size[0], geom.size[1]
        return "cylinder", [
            field_glb._canonical_zero(r),
            field_glb._canonical_zero(r),
            field_glb._canonical_zero(hl),
        ]
    if geom.kind == "sphere":
        r = field_glb._canonical_zero(geom.size[0])
        return "sphere", [r, r, r]
    if geom.kind == "capsule":
        r, hl = geom.size[0], geom.size[1]
        aspect = round(hl / r, _CAPSULE_ASPECT_DECIMALS)
        rc = field_glb._canonical_zero(r)
        if aspect <= 0.0:
            return "sphere", [rc, rc, rc]
        return f"{_CAPSULE_KEY_PREFIX}{aspect:.{_CAPSULE_ASPECT_DECIMALS}f}", [
            rc,
            rc,
            rc,
        ]
    if geom.kind == "mesh":
        if not geom.mesh:
            raise ValueError(f"mesh geom {geom.name!r} has no mesh reference")
        return _MESH_KEY_PREFIX + geom.mesh, [1.0, 1.0, 1.0]
    raise ValueError(f"geom {geom.name!r} has unsupported kind {geom.kind!r}")


def build_robot_glb(
    meshes: Mapping[str, Sequence[Sequence[float]]],
    geoms: Iterable[RobotGeom],
    *,
    scene_name: str = "robot",
    generator: str = "robot_glb.py",
) -> bytes:
    """Packs chassis-frame robot primitives into a deterministic glTF 2.0 GLB."""
    if not isinstance(scene_name, str) or not isinstance(generator, str):
        raise ValueError("scene_name and generator must be strings")
    geom_list = list(geoms)

    # Determine which shapes are referenced so unused meshes/primitives stay out.
    geom_keys_and_scales: list[tuple[str, list[float]]] = []
    referenced_keys: set[str] = set()
    for geom in geom_list:
        key, scale_v = _geom_shape_and_scale(geom)
        if geom.kind == "mesh" and (not geom.mesh or geom.mesh not in meshes):
            raise ValueError(
                f"geom {geom.name!r} references unknown mesh {geom.mesh!r}"
            )
        geom_keys_and_scales.append((key, scale_v))
        referenced_keys.add(key)

    shapes: dict[str, _Geometry] = {}
    for key in sorted(referenced_keys):
        if key == "box":
            shapes[key] = field_glb._unit_box()
        elif key == "cylinder":
            shapes[key] = field_glb._unit_cylinder()
        elif key == "sphere":
            shapes[key] = _unit_sphere()
        elif key.startswith(_CAPSULE_KEY_PREFIX):
            aspect = float(key[len(_CAPSULE_KEY_PREFIX):])
            shapes[key] = _unit_capsule(aspect)
        elif key.startswith(_MESH_KEY_PREFIX):
            mesh_name = key[len(_MESH_KEY_PREFIX):]
            shapes[key] = field_glb._hull(meshes[mesh_name])

    binary = bytearray()
    views: list[dict] = []
    accessors: list[dict] = []
    gltf_meshes: list[dict] = []
    materials: list[dict] = []
    material_of: dict[str, int] = {}
    coloured: dict[tuple[str, int], int] = {}
    mesh_of = {
        k: field_glb._pack_shape_accessors(k, g, binary, views, accessors)
        for k, g in shapes.items()
    }

    root_node: dict = {
        "name": "robot",
        "rotation": list(field_glb.GLTF_ROOT_ROTATION),
    }
    if geom_list:
        root_node["children"] = list(range(1, len(geom_list) + 1))
    nodes: list[dict] = [root_node]

    for geom, (key, scale_v) in zip(geom_list, geom_keys_and_scales):
        if geom.rgba not in material_of:
            colour = field_glb._linear_rgba(geom.rgba, geom.name)
            material: dict = {
                "pbrMetallicRoughness": {
                    "baseColorFactor": colour,
                    "metallicFactor": _DEFAULT_METALLIC_FACTOR,
                    "roughnessFactor": _DEFAULT_ROUGHNESS_FACTOR,
                }
            }
            if colour[-1] < 1.0:
                material["alphaMode"] = "BLEND"
            materials.append(material)
            material_of[geom.rgba] = len(materials) - 1

        pair = (key, material_of[geom.rgba])
        if pair not in coloured:
            position, normal, index = mesh_of[key]
            gltf_meshes.append(
                {
                    "name": key,
                    "primitives": [
                        {
                            "attributes": {"POSITION": position, "NORMAL": normal},
                            "indices": index,
                            "material": pair[1],
                        }
                    ],
                }
            )
            coloured[pair] = len(gltf_meshes) - 1

        w, x, y, z = _canonical_quat(geom.quat, f"geom {geom.name!r} quat")
        pos = [
            field_glb._canonical_zero(
                field_glb._finite_number(c, f"geom {geom.name!r} pos")
            )
            for c in geom.pos
        ]
        rot_xyzw = [x, y, z, w]
        nodes.append(
            {
                "name": geom.name,
                "mesh": coloured[pair],
                "translation": pos,
                "rotation": rot_xyzw,
                "scale": scale_v,
            }
        )

    binary.extend(b"\0" * (-len(binary) % _GLB_ALIGNMENT_BYTES))
    gltf = {
        "asset": {"version": _GLTF_ASSET_VERSION, "generator": generator},
        "scene": 0,
        "scenes": [{"name": scene_name, "nodes": [0]}],
        "nodes": nodes,
        "meshes": gltf_meshes,
        "materials": materials,
        "accessors": accessors,
        "bufferViews": views,
        "buffers": [{"byteLength": len(binary)}],
    }
    text = json.dumps(
        gltf, separators=(",", ":"), sort_keys=True, allow_nan=False
    ).encode("utf-8")
    text += b" " * (-len(text) % _GLB_ALIGNMENT_BYTES)
    total = (
        _GLB_HEADER_BYTES
        + 2 * _GLB_CHUNK_HEADER_BYTES
        + len(text)
        + len(binary)
    )
    return (
        struct.pack("<4sII", _GLB_MAGIC, _GLB_VERSION, total)
        + struct.pack("<I4s", len(text), _GLB_CHUNK_JSON)
        + text
        + struct.pack("<I4s", len(binary), _GLB_CHUNK_BIN)
        + bytes(binary)
    )


def build_robot_glb_from_xml(
    xml_text: str,
    *,
    scene_name: str = "robot",
    generator: str = "robot_glb.py",
) -> bytes:
    """Converts a robot MJCF XML string directly to glTF 2.0 binary bytes."""
    meshes, geoms = parse_robot_mjcf(xml_text)
    return build_robot_glb(
        meshes, geoms, scene_name=scene_name, generator=generator
    )


def build_robot_glb_from_file(
    xml_path: Path | str,
    *,
    scene_name: str = "robot",
    generator: str = "robot_glb.py",
) -> bytes:
    """Reads a robot MJCF XML file and returns glTF 2.0 binary bytes."""
    xml_text = Path(xml_path).read_text(encoding="utf-8")
    return build_robot_glb_from_xml(
        xml_text, scene_name=scene_name, generator=generator
    )


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Convert a MuJoCo robot MJCF XML into a self-contained glTF 2.0 GLB."
    )
    parser.add_argument(
        "--xml", required=True, type=Path, help="Input robot MJCF XML file."
    )
    parser.add_argument(
        "--out", required=True, type=Path, help="Output .glb file path."
    )
    parser.add_argument(
        "--scene-name",
        default="robot",
        help="glTF scene name (default: robot).",
    )
    args = parser.parse_args(argv)
    glb_bytes = build_robot_glb_from_file(args.xml, scene_name=args.scene_name)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_bytes(glb_bytes)
    return 0


if __name__ == "__main__":
    sys.exit(main())
