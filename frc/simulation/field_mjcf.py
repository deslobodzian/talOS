"""Game-agnostic MJCF math, static item, AprilTag panel, and XML builders.

Pure Python standard library with zero MuJoCo runtime dependency. Pairs with
`frc.simulation.field_glb` so field generators build one static item list and
emit both MuJoCo MJCF XML and a glTF 2.0 binary (GLB) from the same geometry.
REQ-DEV-53.
"""

from collections.abc import Iterable, Mapping, Sequence
import json
import math
from pathlib import Path
from typing import Any
from xml.sax.saxutils import escape as _xml_escape

# Scalar-first MuJoCo quaternions: (w, x, y, z).
IDENTITY: tuple[float, float, float, float] = (1.0, 0.0, 0.0, 0.0)
QZ180: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 1.0)

_QUAT_MIN_NORM = 1e-12
_ZERO_EPS = 1e-15
_TAG_PANEL_HALF_THICKNESS_M = 0.001
_TAG_CODE_HALF_THICKNESS_M = 0.0005
_TAG_CODE_OFFSET_M = 0.0015
_TAG_PANEL_RGBA = "1 1 1 1"
_TAG_CODE_RGBA = "0.05 0.05 0.05 1"
_DEFAULT_TORSIONAL_FRICTION = 0.005
_DEFAULT_ROLLING_FRICTION = 0.0001

Vec3 = tuple[float, float, float]
Quat = tuple[float, float, float, float]


def qmul(a: Sequence[float], b: Sequence[float]) -> Quat:
    """Multiply two scalar-first quaternions (w, x, y, z)."""
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    )


def qaxis(axis: Sequence[float], degrees: float) -> Quat:
    """Quaternion (w, x, y, z) rotating by `degrees` about `axis`."""
    half_rad = math.radians(degrees) / 2.0
    norm = math.sqrt(sum(c * c for c in axis))
    if not math.isfinite(norm) or norm <= _QUAT_MIN_NORM:
        raise ValueError(f"rotation axis must have non-zero finite norm: {axis!r}")
    s = math.sin(half_rad) / norm
    return (math.cos(half_rad), axis[0] * s, axis[1] * s, axis[2] * s)


def cross(a: Sequence[float], b: Sequence[float]) -> Vec3:
    """3D cross product."""
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def sub(a: Sequence[float], b: Sequence[float]) -> Vec3:
    """3D vector difference `a - b`."""
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def add(a: Sequence[float], b: Sequence[float]) -> Vec3:
    """3D vector sum `a + b`."""
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def scale(a: Sequence[float], factor: float) -> Vec3:
    """Scale a 3D vector by `factor`."""
    return (a[0] * factor, a[1] * factor, a[2] * factor)


def unit(a: Sequence[float]) -> Vec3:
    """Normalize a 3D vector, rejecting zero or non-finite inputs."""
    norm = math.sqrt(sum(c * c for c in a))
    if not math.isfinite(norm) or norm <= _QUAT_MIN_NORM:
        raise ValueError(f"cannot normalize zero or non-finite vector: {a!r}")
    return scale(a, 1.0 / norm)


class Item:
    """A static MJCF geom or site at a pose in the Z-up field frame.

    Satisfies `frc.simulation.field_glb.FieldGeom`.
    """

    def __init__(
        self,
        tag: str,
        name: str,
        kind: str,
        pos: Sequence[float],
        quat: Sequence[float] = IDENTITY,
        size: Sequence[float] = (),
        mesh: str | None = None,
        cls: str | None = "structure",
        rgba: str | None = None,
        friction: float | None = None,
        extra: str = "",
    ) -> None:
        self.extra = extra  # further MJCF attributes, written as given
        self.tag = tag  # "geom" or "site"
        self.name = name
        self.kind = kind
        self.pos = tuple(pos)
        self.quat = tuple(quat)
        self.size = tuple(size)
        self.mesh = mesh
        self.cls = cls
        self.rgba = rgba
        self.friction = friction


def box(
    name: str,
    x0: float,
    x1: float,
    y0: float,
    y1: float,
    z0: float,
    z1: float,
    **kw: Any,
) -> Item:
    """An axis-aligned box geom from its `[min, max]` bounds."""
    return Item(
        "geom",
        name,
        "box",
        ((x0 + x1) / 2.0, (y0 + y1) / 2.0, (z0 + z1) / 2.0),
        size=((x1 - x0) / 2.0, (y1 - y0) / 2.0, (z1 - z0) / 2.0),
        **kw,
    )


def rotate_point_180(
    point: Sequence[float], centre: Sequence[float]
) -> Vec3:
    """Rotate a 3D point 180 degrees about vertical axis through `centre`."""
    return (
        2.0 * centre[0] - point[0],
        2.0 * centre[1] - point[1],
        point[2],
    )


def rotate_item_180(
    item: Item,
    centre: Sequence[float],
    *,
    name: str | None = None,
    rgba_map: Mapping[str, str] | None = None,
) -> Item:
    """Rotate a static `Item` 180 degrees about `centre` (rotational symmetry)."""
    rgba = item.rgba
    if rgba_map is not None and rgba in rgba_map:
        rgba = rgba_map[rgba]
    return Item(
        item.tag,
        item.name if name is None else name,
        item.kind,
        rotate_point_180(item.pos, centre),
        qmul(QZ180, item.quat),
        item.size,
        item.mesh,
        item.cls,
        rgba,
        item.friction,
        extra=item.extra,
    )


def _reject_json_constant(token: str) -> None:
    raise ValueError(f"non-finite JSON constant in tag file: {token!r}")


def _finite_float(value: Any, label: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{label} is not a number: {value!r}")
    out = float(value)
    if not math.isfinite(out):
        raise ValueError(f"{label} is not finite: {value!r}")
    return out


def load_apriltag_poses(path: Path | str) -> list[tuple[int, Vec3, Quat]]:
    """Load and validate WPILib AprilTag poses sorted by tag ID.

    Accepts either `"field-tags"` or `"tags"` as the JSON array key. Rejects
    non-finite constants, non-integer/negative/duplicate IDs, and zero-norm
    quaternions.
    """
    with Path(path).open(encoding="utf-8") as handle:
        data = json.load(handle, parse_constant=_reject_json_constant)
    if not isinstance(data, dict):
        raise ValueError("tag file root must be a JSON object")
    raw_tags = data.get("field-tags")
    if raw_tags is None:
        raw_tags = data.get("tags", [])
    if not isinstance(raw_tags, list):
        raise ValueError("tag list must be a JSON array")

    parsed: list[tuple[int, Vec3, Quat]] = []
    seen_ids: set[int] = set()
    for tag in raw_tags:
        tag_id = tag["ID"]
        if isinstance(tag_id, bool) or not isinstance(tag_id, int) or tag_id < 0:
            raise ValueError(f"tag ID must be a non-negative integer: {tag_id!r}")
        if tag_id in seen_ids:
            raise ValueError(f"duplicate tag ID: {tag_id}")
        seen_ids.add(tag_id)
        translation = tag["pose"]["translation"]
        rotation = tag["pose"]["rotation"]["quaternion"]
        pos = (
            _finite_float(translation["x"], f"tag {tag_id} translation.x"),
            _finite_float(translation["y"], f"tag {tag_id} translation.y"),
            _finite_float(translation["z"], f"tag {tag_id} translation.z"),
        )
        raw_q = (
            _finite_float(rotation["W"], f"tag {tag_id} quaternion.W"),
            _finite_float(rotation["X"], f"tag {tag_id} quaternion.X"),
            _finite_float(rotation["Y"], f"tag {tag_id} quaternion.Y"),
            _finite_float(rotation["Z"], f"tag {tag_id} quaternion.Z"),
        )
        norm = math.sqrt(sum(c * c for c in raw_q))
        if not (norm > _QUAT_MIN_NORM) or not math.isfinite(norm):
            raise ValueError(f"tag {tag_id} has zero-norm quaternion")
        quat: Quat = (
            0.0 if raw_q[0] == 0.0 else raw_q[0] / norm,
            0.0 if raw_q[1] == 0.0 else raw_q[1] / norm,
            0.0 if raw_q[2] == 0.0 else raw_q[2] / norm,
            0.0 if raw_q[3] == 0.0 else raw_q[3] / norm,
        )
        parsed.append((tag_id, pos, quat))
    parsed.sort(key=lambda entry: entry[0])
    return parsed


def apriltag_items(
    path: Path | str,
    *,
    panel_size_m: float,
    code_size_m: float,
    cls: str = "visual",
) -> list[Item]:
    """Build visual MJCF panel + dark-code box items from a WPILib tag file."""
    panel_size = _finite_float(panel_size_m, "panel_size_m")
    code_size = _finite_float(code_size_m, "code_size_m")
    if panel_size <= 0.0 or code_size <= 0.0:
        raise ValueError("panel_size_m and code_size_m must be positive")
    panel_half = panel_size / 2.0
    code_half = code_size / 2.0
    items: list[Item] = []
    for tag_id, pos, quat in load_apriltag_poses(path):
        name = f"tag_{tag_id:02d}"
        # Local +x unit vector rotated by scalar-first quaternion (w, x, y, z).
        normal = (
            1.0 - 2.0 * (quat[2] ** 2 + quat[3] ** 2),
            2.0 * (quat[1] * quat[2] + quat[0] * quat[3]),
            2.0 * (quat[1] * quat[3] - quat[0] * quat[2]),
        )
        items.append(
            Item(
                "geom",
                name,
                "box",
                pos,
                quat,
                (_TAG_PANEL_HALF_THICKNESS_M, panel_half, panel_half),
                cls=cls,
                rgba=_TAG_PANEL_RGBA,
            )
        )
        items.append(
            Item(
                "geom",
                f"{name}_code",
                "box",
                add(pos, scale(normal, _TAG_CODE_OFFSET_M)),
                quat,
                (_TAG_CODE_HALF_THICKNESS_M, code_half, code_half),
                cls=cls,
                rgba=_TAG_CODE_RGBA,
            )
        )
    return items


def xml_attr(name: str, value: Any) -> str:
    """Format an XML attribute with escaped value."""
    escaped = _xml_escape(str(value), {'"': "&quot;"})
    return f'{name}="{escaped}"'


def fmt(values: Iterable[float]) -> str:
    """Exact round-trip decimal formatting for MJCF numeric attribute lists."""
    out: list[str] = []
    for value in values:
        f = float(value)
        if not math.isfinite(f):
            raise ValueError(f"non-finite value in MJCF output: {value!r}")
        out.append(repr(f) if abs(f) > _ZERO_EPS else "0")
    return " ".join(out)


def format_item(item: Item, *, indent: str = "    ") -> str:
    """Format a static `Item` as a single MJCF `<geom .../>` or `<site .../>`."""
    if item.tag not in ("geom", "site"):
        raise ValueError(f"unsupported MJCF item tag: {item.tag!r}")
    attrs = [
        xml_attr("name", item.name),
        xml_attr("type", item.kind),
        xml_attr("pos", fmt(item.pos)),
    ]
    if item.quat != IDENTITY:
        attrs.append(xml_attr("quat", fmt(item.quat)))
    if item.mesh:
        attrs.append(xml_attr("mesh", item.mesh))
    else:
        attrs.append(xml_attr("size", fmt(item.size)))
    if item.cls:
        attrs.append(xml_attr("class", item.cls))
    if item.extra:
        attrs.append(item.extra)
    if item.rgba:
        attrs.append(xml_attr("rgba", item.rgba))
    if item.friction is not None:
        attrs.append(
            xml_attr(
                "friction",
                f"{item.friction} {_DEFAULT_TORSIONAL_FRICTION} "
                f"{_DEFAULT_ROLLING_FRICTION}",
            )
        )
    return f"{indent}<{item.tag} {' '.join(attrs)}/>"


def write_item(out: list[str], item: Item) -> None:
    """Append a formatted MJCF `<geom/>` or `<site/>` line to `out`."""
    out.append(format_item(item))


def write_mesh_assets(
    out: list[str],
    meshes: Mapping[str, Sequence[Sequence[float]]],
    *,
    indent: str = "    ",
) -> None:
    """Append sorted MJCF `<mesh name="..." vertex="..."/>` asset lines."""
    for name, verts in sorted(meshes.items()):
        flat = [coord for vertex in verts for coord in vertex]
        out.append(
            f"{indent}<mesh {xml_attr('name', name)} "
            f"{xml_attr('vertex', fmt(flat))}/>"
        )
