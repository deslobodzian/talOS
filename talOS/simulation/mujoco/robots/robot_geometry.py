"""3D geometry, deterministic formatting, and swept-ROM overlap checks.

Pure Python standard library helpers factored from `robot_builder.py` for
MuJoCo robot model generation (REQ-DEV-41, REQ-DEV-53).
"""

import math

if __package__:
    from .robot_params import ParameterError
else:
    from robot_params import ParameterError

TOLERANCE_M = 1e-6
ZERO_SNAP_THRESHOLD = 1e-12

IDENTITY = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))


def rx(angle_rad):
    """3x3 rotation matrix about +X by `angle_rad`."""
    c, s = math.cos(angle_rad), math.sin(angle_rad)
    return ((1.0, 0.0, 0.0), (0.0, c, -s), (0.0, s, c))


def ry(angle_rad):
    """3x3 rotation matrix about +Y by `angle_rad`."""
    c, s = math.cos(angle_rad), math.sin(angle_rad)
    return ((c, 0.0, s), (0.0, 1.0, 0.0), (-s, 0.0, c))


def matmul(a, b):
    """3x3 matrix product."""
    return tuple(
        tuple(sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3))
        for i in range(3)
    )


class _Solid:
    """A collision geom in the root body's frame at the reference pose."""

    def __init__(self, name, kind, centre, rotation, size):
        self.name = name
        self.kind = kind
        self.centre = centre
        self.rotation = rotation
        self.size = size

    def distance(self, point):
        """Signed distance from `point` to the surface; negative inside."""
        d = [point[i] - self.centre[i] for i in range(3)]
        r = self.rotation
        q = [sum(r[k][i] * d[k] for k in range(3)) for i in range(3)]
        if self.kind == "sphere":
            return math.hypot(*q) - self.size[0]
        if self.kind == "box":
            gaps = [abs(q[i]) - self.size[i] for i in range(3)]
        else:  # cylinder (or z_cylinder) along its local z
            gaps = [
                math.hypot(q[0], q[1]) - self.size[0],
                abs(q[2]) - self.size[1],
            ]
        outside = math.sqrt(sum(max(g, 0.0) ** 2 for g in gaps))
        return outside + min(max(gaps), 0.0)


def fmt_num(x, key="model"):
    if not math.isfinite(x):
        raise ParameterError(key, "produces a non-finite number")
    if abs(x) < ZERO_SNAP_THRESHOLD:
        x = 0.0
    return "%.6g" % x


def fmt_pos_num(x, key):
    """Formats a strictly positive finite value without snapping tiny
    positives (< 1e-12) to zero."""
    if not (math.isfinite(x) and x > 0.0):
        raise ParameterError(key, "produces a non-positive or non-finite value")
    return "%.6g" % x


def fmt_nonneg_num(x, key):
    """Formats a non-negative finite value without snapping tiny positives
    (< 1e-12) to zero, and formats -0.0 as 0."""
    if not (math.isfinite(x) and x >= 0.0):
        raise ParameterError(key, "produces a negative or non-finite value")
    if x == 0.0:
        return "0"
    return "%.6g" % x


def fmt_nonzero_num(x, key):
    """Formats a non-zero finite value without snapping tiny values to zero."""
    if not (math.isfinite(x) and x != 0.0):
        raise ParameterError(key, "produces a zero or non-finite value")
    return "%.6g" % x


def fmt_nums(*values, key="model"):
    return " ".join(fmt_num(v, key) for v in values)


def satisfies_triangle_inequality(ix, iy, iz):
    """Rigid-body principal inertia triangle inequalities."""
    return ix + iy >= iz and iy + iz >= ix and iz + ix >= iy


def rotor_armature(motor_p, key):
    """Reflected rotational rotor inertia: G^2 * J_r."""
    try:
        armature = motor_p["gear"] ** 2 * motor_p["rotor_inertia_kg_m2"]
    except OverflowError as err:
        raise ParameterError(key, "rotor armature overflows") from err
    if not (math.isfinite(armature) and armature > 0.0):
        raise ParameterError(key, "rotor armature is not positive and finite")
    return armature


def slide_armature(motor_p, spool_radius_m, key):
    """Reflected rotor inertia in linear joint space: (G / r_spool)^2 * J_r."""
    try:
        ratio = motor_p["gear"] / spool_radius_m
        armature = ratio ** 2 * motor_p["rotor_inertia_kg_m2"]
    except OverflowError as err:
        raise ParameterError(key, "climber rotor armature overflows") from err
    if not (math.isfinite(armature) and armature > 0.0):
        raise ParameterError(
            key, "climber rotor armature is not positive and finite"
        )
    return armature


def axis_sign(centre, contact, travel):
    """+1 or -1: the sign of a rotation about +y that moves a roller's
    surface at `contact` along `travel` (x-z pairs)."""
    rx_m, rz_m = contact[0] - centre[0], contact[1] - centre[1]
    # omega = (0, s, 0); v = omega x r = (s*rz, 0, -s*rx).
    return 1 if rz_m * travel[0] - rx_m * travel[1] > 0 else -1


def swept_solid(solid, motion):
    """Returns the exact swept envelope `_Solid` across a joint's motion ROM.

    Supported `motion` descriptors:
    - `None`: shape is invariant across its joint ROM (e.g. centered roller).
    - `("slide", axis, stroke_m)`: linear sweep along a principal axis over
      `[0, stroke_m]`.
    - `("steer_z", (pivot_x_m, pivot_y_m))`: 360-degree sweep about the
      vertical axis through `(pivot_x_m, pivot_y_m)`.
    """
    if motion is None:
        return solid
    kind = motion[0]
    if kind == "slide":
        _, axis, stroke_m = motion
        half_stroke_m = 0.5 * stroke_m
        centre = tuple(
            solid.centre[k] + axis[k] * half_stroke_m for k in range(3)
        )
        if solid.kind == "box":
            size = tuple(
                solid.size[k] + abs(axis[k]) * half_stroke_m for k in range(3)
            )
            return _Solid(solid.name, "box", centre, solid.rotation, size)
        if solid.kind == "sphere" and axis == (0, 0, 1):
            return _Solid(
                solid.name,
                "z_cylinder",
                centre,
                IDENTITY,
                (solid.size[0], solid.size[0] + half_stroke_m),
            )
        return solid
    if kind == "steer_z":
        _, (pivot_x_m, pivot_y_m) = motion
        dx_m = solid.centre[0] - pivot_x_m
        dy_m = solid.centre[1] - pivot_y_m
        radial_offset_m = math.hypot(dx_m, dy_m)
        if solid.kind == "sphere" and radial_offset_m <= TOLERANCE_M:
            # A sphere centered on the Z steer axis is invariant under 360 deg.
            return solid
        if solid.kind == "sphere":
            swept_radius_m = radial_offset_m + solid.size[0]
            half_z_m = solid.size[0]
        elif solid.kind == "box":
            swept_radius_m = radial_offset_m + math.hypot(
                solid.size[0], solid.size[1]
            )
            half_z_m = solid.size[2]
        else:
            swept_radius_m = radial_offset_m + max(solid.size[0], solid.size[1])
            half_z_m = max(solid.size[0], solid.size[1])
        return _Solid(
            solid.name,
            "z_cylinder",
            (pivot_x_m, pivot_y_m, solid.centre[2]),
            IDENTITY,
            (swept_radius_m, half_z_m),
        )
    raise ValueError(f"unsupported motion descriptor: {motion!r}")


def _box_vs_cyl_gap(box, cyl, *, axis_idx):
    """Exact signed gap between an axis-aligned box and a cylinder aligned
    with coordinate axis `axis_idx` (1 for Y-cylinder, 2 for Z-cylinder)."""
    other_axes = [k for k in range(3) if k != axis_idx]
    apart_axis = (
        abs(box.centre[axis_idx] - cyl.centre[axis_idx])
        - box.size[axis_idx]
        - cyl.size[1]
    )
    d0 = abs(cyl.centre[other_axes[0]] - box.centre[other_axes[0]]) - (
        box.size[other_axes[0]]
    )
    d1 = abs(cyl.centre[other_axes[1]] - box.centre[other_axes[1]]) - (
        box.size[other_axes[1]]
    )
    radial_gap = (
        math.hypot(max(d0, 0.0), max(d1, 0.0))
        if d0 > 0.0 or d1 > 0.0
        else max(d0, d1)
    ) - cyl.size[0]
    return max(apart_axis, radial_gap)


def _parallel_cyl_gap(a, b, *, axis_idx):
    """Exact signed gap between two parallel cylinders along `axis_idx`."""
    other_axes = [k for k in range(3) if k != axis_idx]
    apart_axis = abs(a.centre[axis_idx] - b.centre[axis_idx]) - (
        a.size[1] + b.size[1]
    )
    radial = (
        math.hypot(
            a.centre[other_axes[0]] - b.centre[other_axes[0]],
            a.centre[other_axes[1]] - b.centre[other_axes[1]],
        )
        - a.size[0]
        - b.size[0]
    )
    return max(radial, apart_axis)


def _perp_yz_cyl_gap(y_cyl, z_cyl):
    """Signed separation between a Y-axis cylinder and a Z-axis cylinder."""
    clamped_y = max(
        y_cyl.centre[1] - y_cyl.size[1],
        min(z_cyl.centre[1], y_cyl.centre[1] + y_cyl.size[1]),
    )
    clamped_z = max(
        z_cyl.centre[2] - z_cyl.size[1],
        min(y_cyl.centre[2], z_cyl.centre[2] + z_cyl.size[1]),
    )
    p_y = (y_cyl.centre[0], clamped_y, y_cyl.centre[2])
    p_z = (z_cyl.centre[0], z_cyl.centre[1], clamped_z)
    return math.dist(p_y, p_z) - y_cyl.size[0] - z_cyl.size[0]


def solid_gap(a, b):
    """Signed clearance between two moving-part collision/swept solids."""
    if b.kind == "sphere":
        return a.distance(b.centre) - b.size[0]
    if a.kind == "sphere":
        return b.distance(a.centre) - a.size[0]
    if a.kind == "box" and b.kind == "box":
        return max(
            abs(a.centre[k] - b.centre[k]) - a.size[k] - b.size[k]
            for k in range(3)
        )
    if a.kind == "box" or b.kind == "box":
        box, cyl = (a, b) if a.kind == "box" else (b, a)
        axis_idx = 2 if cyl.kind == "z_cylinder" else 1
        return _box_vs_cyl_gap(box, cyl, axis_idx=axis_idx)
    if a.kind == "z_cylinder" and b.kind == "z_cylinder":
        return _parallel_cyl_gap(a, b, axis_idx=2)
    if a.kind == "z_cylinder" or b.kind == "z_cylinder":
        y_cyl, z_cyl = (a, b) if b.kind == "z_cylinder" else (b, a)
        return _perp_yz_cyl_gap(y_cyl, z_cyl)
    return _parallel_cyl_gap(a, b, axis_idx=1)


def check_moving_overlaps(moving):
    """Refuses overlapping moving parts across their full joint range of motion.

    Each entry in `moving` is `(solid, part_key, body, motion)`. Pairs on the
    same body are skipped; every distinct-body pair is tested using each
    solid's swept envelope across its joint ROM (360-degree steer rotation,
    full climber slide stroke).
    """
    swept = [
        (swept_solid(solid, motion), part, body)
        for solid, part, body, motion in moving
    ]
    for i, (b, part_b, body_b) in enumerate(swept):
        for a, part_a, body_a in swept[:i]:
            if body_a is body_b:
                continue
            if solid_gap(a, b) < -TOLERANCE_M:
                raise ParameterError(
                    part_b,
                    f"geom '{b.name}' overlaps '{a.name}' of {part_a} "
                    "within its range of motion",
                )
