"""3D rigid-transform math and primitive tessellation for robot_glb (REQ-DEV-42, REQ-DEV-56).

Pure Python stdlib helpers shared by `frc.simulation.robot_glb` for scalar-first
unit quaternions `(w, x, y, z)`, MJCF orientation conversions, and outward-wound
unit sphere / capsule geometry.
"""

from __future__ import annotations

from collections.abc import Mapping, Sequence
import math

from frc.simulation import field_glb

# Primitive tessellation densities (kept compact so meshes stay far below the
# glTF UNSIGNED_SHORT 65535-vertex limit).
SPHERE_LAT_SEGMENTS = 16
SPHERE_LON_SEGMENTS = 24
CAPSULE_HEMI_LAT_SEGMENTS = 8
CAPSULE_LON_SEGMENTS = 24

VEC3_COMPONENTS = 3
QUAT_COMPONENTS = 4
AXISANGLE_COMPONENTS = 4
XYAXES_COMPONENTS = 6
QUAT_MIN_NORM = 1e-12
AXIS_MIN_NORM = 1e-12
IDENTITY_POS = (0.0, 0.0, 0.0)
IDENTITY_QUAT = (1.0, 0.0, 0.0, 0.0)
_ANTIPARALLEL_Z_DOT_MAX = -1.0 + 1e-9
_ANTIPARALLEL_Z_QUAT = (0.0, 1.0, 0.0, 0.0)
ORIENTATION_ATTRS = ("quat", "xyaxes", "zaxis", "axisangle", "euler")

Vec3 = tuple[float, float, float]
Quat = tuple[float, float, float, float]
Geometry = tuple[list[Vec3], list[Vec3], list[int]]


def dot(a: Vec3, b: Vec3) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def cross(a: Vec3, b: Vec3) -> Vec3:
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def norm3(v: Vec3) -> float:
    return math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])


def unit3(v: Vec3, label: str) -> Vec3:
    length = norm3(v)
    if not math.isfinite(length) or length <= AXIS_MIN_NORM:
        raise ValueError(f"{label} must have finite non-zero length: {v!r}")
    return (v[0] / length, v[1] / length, v[2] / length)


def canonical_quat(q: Quat, label: str) -> Quat:
    w, x, y, z = (field_glb._finite_number(c, label) for c in q)
    norm = math.sqrt(w * w + x * x + y * y + z * z)
    if not math.isfinite(norm) or norm <= QUAT_MIN_NORM:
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


def quat_mul(a: Quat, b: Quat) -> Quat:
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    )


def quat_rotate_vec(q: Quat, v: Vec3) -> Vec3:
    w, qx, qy, qz = q
    qv = (qx, qy, qz)
    t = cross(qv, v)
    t2 = (2.0 * t[0], 2.0 * t[1], 2.0 * t[2])
    c = cross(qv, t2)
    return (
        v[0] + w * t2[0] + c[0],
        v[1] + w * t2[1] + c[1],
        v[2] + w * t2[2] + c[2],
    )


def compose_pose(
    parent_pos: Vec3,
    parent_quat: Quat,
    local_pos: Vec3,
    local_quat: Quat,
    label: str,
) -> tuple[Vec3, Quat]:
    rotated = quat_rotate_vec(parent_quat, local_pos)
    pos = (
        field_glb._canonical_zero(parent_pos[0] + rotated[0]),
        field_glb._canonical_zero(parent_pos[1] + rotated[1]),
        field_glb._canonical_zero(parent_pos[2] + rotated[2]),
    )
    quat = canonical_quat(quat_mul(parent_quat, local_quat), label)
    return pos, quat


def mat3_to_quat(c0: Vec3, c1: Vec3, c2: Vec3, label: str) -> Quat:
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
    return canonical_quat(raw, label)


def quat_from_xyaxes(values: Sequence[float], label: str) -> Quat:
    x = unit3((values[0], values[1], values[2]), f"{label} xyaxes x")
    raw_y = (values[3], values[4], values[5])
    proj = dot(raw_y, x)
    orth_y = (
        raw_y[0] - proj * x[0],
        raw_y[1] - proj * x[1],
        raw_y[2] - proj * x[2],
    )
    y = unit3(orth_y, f"{label} xyaxes y")
    z = unit3(cross(x, y), f"{label} xyaxes z")
    return mat3_to_quat(x, y, z, f"{label} xyaxes")


def quat_from_zaxis(values: Sequence[float], label: str) -> Quat:
    z = unit3((values[0], values[1], values[2]), f"{label} zaxis")
    if z[2] <= _ANTIPARALLEL_Z_DOT_MAX:
        return _ANTIPARALLEL_Z_QUAT
    return canonical_quat((1.0 + z[2], -z[1], z[0], 0.0), f"{label} zaxis")


def quat_from_axisangle(
    values: Sequence[float], angle_scale_rad: float, label: str
) -> Quat:
    axis = unit3((values[0], values[1], values[2]), f"{label} axisangle")
    half_rad = 0.5 * values[3] * angle_scale_rad
    s = math.sin(half_rad)
    return canonical_quat(
        (math.cos(half_rad), axis[0] * s, axis[1] * s, axis[2] * s),
        f"{label} axisangle",
    )


def _axis_quat(axis_char: str, angle_rad: float) -> Quat:
    half = 0.5 * angle_rad
    c, s = math.cos(half), math.sin(half)
    lower = axis_char.lower()
    if lower == "x":
        return (c, s, 0.0, 0.0)
    if lower == "y":
        return (c, 0.0, s, 0.0)
    return (c, 0.0, 0.0, s)


def quat_from_euler(
    values: Sequence[float],
    angle_scale_rad: float,
    eulerseq: str,
    label: str,
) -> Quat:
    q = IDENTITY_QUAT
    for axis_char, angle in zip(eulerseq, values):
        step = _axis_quat(axis_char, angle * angle_scale_rad)
        # Lowercase: intrinsic (rotating body-fixed) axes; uppercase: extrinsic.
        q = quat_mul(q, step) if axis_char.islower() else quat_mul(step, q)
    return canonical_quat(q, f"{label} euler")


def parse_floats(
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


def parse_orientation(
    attrs: Mapping[str, str],
    angle_scale_rad: float,
    eulerseq: str,
    label: str,
) -> Quat:
    present = [key for key in ORIENTATION_ATTRS if key in attrs]
    if len(present) > 1:
        raise ValueError(
            f"{label} specifies multiple orientation attributes: {present!r}"
        )
    if not present:
        return IDENTITY_QUAT
    key = present[0]
    raw = attrs[key]
    if key == "quat":
        vals = parse_floats(raw, QUAT_COMPONENTS, f"{label} quat")
        return canonical_quat(vals, f"{label} quat")
    if key == "xyaxes":
        vals = parse_floats(raw, XYAXES_COMPONENTS, f"{label} xyaxes")
        return quat_from_xyaxes(vals, label)
    if key == "zaxis":
        vals = parse_floats(raw, VEC3_COMPONENTS, f"{label} zaxis")
        return quat_from_zaxis(vals, label)
    if key == "axisangle":
        vals = parse_floats(raw, AXISANGLE_COMPONENTS, f"{label} axisangle")
        return quat_from_axisangle(vals, angle_scale_rad, label)
    vals = parse_floats(raw, VEC3_COMPONENTS, f"{label} euler")
    return quat_from_euler(vals, angle_scale_rad, eulerseq, label)


def unit_sphere(
    lat_segments: int = SPHERE_LAT_SEGMENTS,
    lon_segments: int = SPHERE_LON_SEGMENTS,
) -> Geometry:
    """Closed, outward-wound UV sphere of radius 1 with smooth unit normals."""
    positions: list[Vec3] = [(0.0, 0.0, -1.0)]
    normals: list[Vec3] = [(0.0, 0.0, -1.0)]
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


def unit_capsule(
    half_length_over_radius: float,
    hemi_lat_segments: int = CAPSULE_HEMI_LAT_SEGMENTS,
    lon_segments: int = CAPSULE_LON_SEGMENTS,
) -> Geometry:
    """Closed, outward-wound capsule of radius 1 and cylinder half-length `h`."""
    h = half_length_over_radius
    positions: list[Vec3] = [(0.0, 0.0, -h - 1.0)]
    normals: list[Vec3] = [(0.0, 0.0, -1.0)]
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
