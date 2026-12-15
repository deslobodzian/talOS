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

Articulation: optional `<custom><text name="viz_joint:<joint_name>"
data="<channel> <mode> [scale]"/>` declarations promote matching `slide` or
`hinge` joints into nested glTF child nodes (preserving parent-child body
hierarchy and exact rest-pose transform equivalence) carrying
`extras.talos_joint` metadata for live animation in Studio's 3D viewport.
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
from frc.simulation import robot_glb_geom as _geom

SPHERE_LAT_SEGMENTS = _geom.SPHERE_LAT_SEGMENTS
SPHERE_LON_SEGMENTS = _geom.SPHERE_LON_SEGMENTS
CAPSULE_HEMI_LAT_SEGMENTS = _geom.CAPSULE_HEMI_LAT_SEGMENTS
CAPSULE_LON_SEGMENTS = _geom.CAPSULE_LON_SEGMENTS

_VEC3_COMPONENTS = _geom.VEC3_COMPONENTS
_FROMTO_COMPONENTS = 6
_RANGE_COMPONENTS = 2
_CYLINDER_MIN_SIZE_COMPONENTS = 2
_CAPSULE_MIN_SIZE_COMPONENTS = 2
_FROMTO_MIN_LEN_M = 1e-9
_CAPSULE_ASPECT_DECIMALS = 6
_CAPSULE_KEY_PREFIX = "capsule:"
_MESH_KEY_PREFIX = "mesh:"
_IDENTITY_POS = _geom.IDENTITY_POS
_IDENTITY_QUAT = _geom.IDENTITY_QUAT
_DEFAULT_JOINT_AXIS = (0.0, 0.0, 1.0)
_GLTF_IDENTITY_ROTATION = (0.0, 0.0, 0.0, 1.0)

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
_EULER_AXES = frozenset("xyzXYZ")
_VIZ_JOINT_PREFIX = "viz_joint:"
_VIZ_JOINT_MIN_TOKENS = 2
_VIZ_JOINT_MAX_TOKENS = 3
_DEFAULT_VIZ_JOINT_SCALE = 1.0
_SUPPORTED_JOINT_TYPES = frozenset({"slide", "hinge"})
_SLIDE_VIZ_MODES = frozenset({"position_m"})
_HINGE_VIZ_MODES = frozenset({"position_rad", "position_rot", "velocity_rps"})
_SUPPORTED_VIZ_MODES = _SLIDE_VIZ_MODES | _HINGE_VIZ_MODES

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

_Vec3 = _geom.Vec3
_Quat = _geom.Quat
_Geometry = _geom.Geometry


@dataclass(frozen=True)
class RobotGeom:
    """One robot visual primitive resolved into its parent glTF node frame."""

    name: str
    kind: str  # "box", "cylinder", "sphere", "capsule", or "mesh"
    pos: _Vec3  # (x, y, z) metres in the parent node's Z-up frame
    quat: _Quat  # (w, x, y, z) scalar-first unit quaternion
    size: tuple[float, ...]  # half-extents / radii matching MJCF conventions
    rgba: str  # space-separated sRGB "r g b a" in [0, 1]
    mesh: str | None = None


@dataclass(frozen=True)
class _VizJointBinding:
    joint_name: str
    channel: str
    mode: str
    scale: float


@dataclass(frozen=True)
class JointSpec:
    """Articulated joint metadata exported in glTF node `extras.talos_joint`."""

    name: str
    kind: str  # "slide" or "hinge"
    axis: _Vec3  # unit axis in parent node's Z-up frame
    channel: str
    mode: str  # "position_m", "position_rad", "position_rot", or "velocity_rps"
    scale: float = _DEFAULT_VIZ_JOINT_SCALE
    range_limits: tuple[float, float] | None = None


@dataclass(frozen=True)
class RobotJointNode:
    """Nested articulated glTF node positioned at a bound joint's pivot."""

    pos: _Vec3  # joint pivot (x, y, z) metres in parent node's Z-up frame
    joint: JointSpec
    geoms: tuple[RobotGeom, ...] = ()
    children: tuple[RobotJointNode, ...] = ()


@dataclass(frozen=True)
class RobotScene:
    """Parsed robot MJCF scene: vertex meshes, root geoms, and joint tree."""

    meshes: dict[str, list[_Vec3]]
    geoms: list[RobotGeom]
    joints: list[RobotJointNode]


def _default_rgba_for_geom(geom_name: str, body_name: str) -> str:
    combined = f"{geom_name} {body_name}".lower()
    for tokens, rgba in _DEFAULT_PART_PALETTE:
        if any(token in combined for token in tokens):
            return rgba
    return _FALLBACK_PART_RGBA


def _parse_defaults(
    root: ET.Element,
) -> tuple[dict[str, dict[str, str]], dict[str, dict[str, str]]]:
    """Collects inherited `<default>` `<geom>` and `<joint>` attributes."""
    geom_defaults: dict[str, dict[str, str]] = {"": {}}
    joint_defaults: dict[str, dict[str, str]] = {"": {}}

    def walk(
        elem: ET.Element,
        parent_geom: dict[str, str],
        parent_joint: dict[str, str],
    ) -> None:
        merged_geom = dict(parent_geom)
        merged_joint = dict(parent_joint)
        for child in elem:
            if child.tag == "geom":
                merged_geom.update(child.attrib)
            elif child.tag == "joint":
                merged_joint.update(child.attrib)
        class_name = elem.get("class", "")
        geom_defaults[class_name] = merged_geom
        joint_defaults[class_name] = merged_joint
        for child in elem:
            if child.tag == "default":
                walk(child, merged_geom, merged_joint)

    for default_elem in root.findall("default"):
        walk(default_elem, geom_defaults[""], joint_defaults[""])
    return geom_defaults, joint_defaults


def _parse_mesh_assets(root: ET.Element) -> dict[str, list[_Vec3]]:
    """Collects inline vertex-list `<asset><mesh name="..." vertex="..."/>`."""
    meshes: dict[str, list[_Vec3]] = {}
    for asset in root.findall("asset"):
        for mesh_elem in asset.findall("mesh"):
            name = mesh_elem.get("name")
            vertex_text = mesh_elem.get("vertex")
            if not name or not vertex_text:
                continue
            flat = _geom.parse_floats(vertex_text, None, f"mesh {name!r} vertex")
            if len(flat) % _VEC3_COMPONENTS != 0:
                raise ValueError(
                    f"mesh {name!r} vertex count must be a multiple of 3"
                )
            meshes[name] = [
                (flat[i], flat[i + 1], flat[i + 2])
                for i in range(0, len(flat), _VEC3_COMPONENTS)
            ]
    return meshes


def _parse_viz_joints(root: ET.Element) -> dict[str, _VizJointBinding]:
    """Parses `<custom><text name="viz_joint:<joint>" data="<ch> <mode> [scale]"/>`."""
    bindings: dict[str, _VizJointBinding] = {}
    for custom_elem in root.findall("custom"):
        for text_elem in custom_elem.findall("text"):
            raw_name = text_elem.get("name", "")
            if not raw_name.startswith(_VIZ_JOINT_PREFIX):
                continue
            joint_name = raw_name[len(_VIZ_JOINT_PREFIX):]
            if not joint_name:
                raise ValueError(
                    "viz_joint declaration is missing joint name after 'viz_joint:'"
                )
            if joint_name in bindings:
                raise ValueError(
                    f"duplicate viz_joint declaration for joint {joint_name!r}"
                )
            raw_data = text_elem.get("data", "")
            tokens = raw_data.split()
            if not (_VIZ_JOINT_MIN_TOKENS <= len(tokens) <= _VIZ_JOINT_MAX_TOKENS):
                raise ValueError(
                    f"viz_joint:{joint_name} data must be '<channel> <mode> [scale]', "
                    f"got {raw_data!r}"
                )
            channel, mode = tokens[0], tokens[1]
            if mode not in _SUPPORTED_VIZ_MODES:
                raise ValueError(
                    f"viz_joint:{joint_name} has unsupported mode {mode!r}"
                )
            if len(tokens) == _VIZ_JOINT_MAX_TOKENS:
                scale = _geom.parse_floats(
                    tokens[2], 1, f"viz_joint:{joint_name} scale"
                )[0]
            else:
                scale = _DEFAULT_VIZ_JOINT_SCALE
            bindings[joint_name] = _VizJointBinding(
                joint_name=joint_name,
                channel=channel,
                mode=mode,
                scale=field_glb._canonical_zero(scale),
            )
    return bindings


def _has_free_joint(body_elem: ET.Element) -> bool:
    for child in body_elem:
        if child.tag == "freejoint":
            return True
        if child.tag == "joint" and child.get("type") == "free":
            return True
    return False


def _parse_bound_joint(
    joint_elem: ET.Element,
    binding: _VizJointBinding,
    body_pos: _Vec3,
    body_quat: _Quat,
    inherited_class: str,
    joint_defaults: Mapping[str, Mapping[str, str]],
    angle_scale_rad: float,
) -> tuple[_Vec3, JointSpec, _Vec3]:
    """Resolves a bound MJCF `<joint>` into parent-frame pivot, spec, and new body offset."""
    cls_name = joint_elem.get("class") or inherited_class
    attrs: dict[str, str] = dict(joint_defaults.get("", {}))
    if cls_name and cls_name in joint_defaults:
        attrs.update(joint_defaults[cls_name])
    attrs.update(joint_elem.attrib)

    label = f"joint {binding.joint_name!r}"
    kind = attrs.get("type", "hinge")
    if kind not in _SUPPORTED_JOINT_TYPES:
        raise ValueError(
            f"viz_joint:{binding.joint_name} binds unsupported joint type {kind!r}"
        )
    if kind == "slide" and binding.mode not in _SLIDE_VIZ_MODES:
        raise ValueError(
            f"viz_joint:{binding.joint_name} slide joint cannot use mode {binding.mode!r}"
        )
    if kind == "hinge" and binding.mode not in _HINGE_VIZ_MODES:
        raise ValueError(
            f"viz_joint:{binding.joint_name} hinge joint cannot use mode {binding.mode!r}"
        )

    local_pos = (
        _geom.parse_floats(attrs["pos"], _VEC3_COMPONENTS, f"{label} pos")
        if "pos" in attrs
        else _IDENTITY_POS
    )
    local_axis = _geom.unit3(
        _geom.parse_floats(attrs["axis"], _VEC3_COMPONENTS, f"{label} axis")
        if "axis" in attrs
        else _DEFAULT_JOINT_AXIS,
        f"{label} axis",
    )

    range_limits: tuple[float, float] | None = None
    if "range" in attrs and attrs.get("limited", "").lower() != "false":
        raw_range = _geom.parse_floats(
            attrs["range"], _RANGE_COMPONENTS, f"{label} range"
        )
        r_min, r_max = raw_range[0], raw_range[1]
        if r_min > r_max:
            raise ValueError(
                f"{label} range min ({r_min}) exceeds max ({r_max})"
            )
        if kind == "hinge":
            r_min *= angle_scale_rad
            r_max *= angle_scale_rad
        range_limits = (
            field_glb._canonical_zero(r_min),
            field_glb._canonical_zero(r_max),
        )

    # Joint node sits at the pivot in the parent node's frame with identity rest
    # orientation; rotating the joint's local axis into the parent frame keeps
    # both linear slide (`restPos + axis * d`) and hinge rotation
    # (`restQuat * quat(axis, angle)`) exact even on rotated bodies.
    pivot_offset = _geom.quat_rotate_vec(body_quat, local_pos)
    joint_pos: _Vec3 = (
        field_glb._canonical_zero(body_pos[0] + pivot_offset[0]),
        field_glb._canonical_zero(body_pos[1] + pivot_offset[1]),
        field_glb._canonical_zero(body_pos[2] + pivot_offset[2]),
    )
    axis_in_parent = _geom.unit3(
        _geom.quat_rotate_vec(body_quat, local_axis), f"{label} axis"
    )
    joint_axis: _Vec3 = (
        field_glb._canonical_zero(axis_in_parent[0]),
        field_glb._canonical_zero(axis_in_parent[1]),
        field_glb._canonical_zero(axis_in_parent[2]),
    )
    body_offset_in_joint: _Vec3 = (
        field_glb._canonical_zero(-pivot_offset[0]),
        field_glb._canonical_zero(-pivot_offset[1]),
        field_glb._canonical_zero(-pivot_offset[2]),
    )
    spec = JointSpec(
        name=binding.joint_name,
        kind=kind,
        axis=joint_axis,
        channel=binding.channel,
        mode=binding.mode,
        scale=binding.scale,
        range_limits=range_limits,
    )
    return joint_pos, spec, body_offset_in_joint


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
            k in geom_elem.attrib for k in _geom.ORIENTATION_ATTRS
        ):
            raise ValueError(
                f"{label} cannot combine fromto with pos or orientation attributes"
            )
        ft = _geom.parse_floats(attrs["fromto"], _FROMTO_COMPONENTS, f"{label} fromto")
        p1, p2 = (ft[0], ft[1], ft[2]), (ft[3], ft[4], ft[5])
        diff = (p2[0] - p1[0], p2[1] - p1[1], p2[2] - p1[2])
        length = _geom.norm3(diff)
        if not math.isfinite(length) or length <= _FROMTO_MIN_LEN_M:
            raise ValueError(f"{label} fromto endpoints coincide: {ft!r}")
        local_pos: _Vec3 = (
            0.5 * (p1[0] + p2[0]),
            0.5 * (p1[1] + p2[1]),
            0.5 * (p1[2] + p2[2]),
        )
        local_quat = _geom.quat_from_zaxis(diff, label)
        half_len = 0.5 * length
        raw_size = _geom.parse_floats(attrs.get("size", ""), None, f"{label} size")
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
            _geom.parse_floats(attrs["pos"], _VEC3_COMPONENTS, f"{label} pos")
            if "pos" in attrs
            else _IDENTITY_POS
        )
        local_quat = _geom.parse_orientation(attrs, angle_scale_rad, eulerseq, label)
        if kind == "mesh":
            size = ()
        else:
            if "size" not in attrs:
                raise ValueError(f"{label} ({kind}) is missing required 'size'")
            size = _geom.parse_floats(attrs["size"], None, f"{label} size")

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

    node_pos, node_quat = _geom.compose_pose(
        body_pos, body_quat, local_pos, local_quat, label
    )
    rgba = attrs.get("rgba") or _default_rgba_for_geom(name, body_name)
    return RobotGeom(
        name=name,
        kind=kind,
        pos=node_pos,
        quat=node_quat,
        size=size,
        rgba=rgba,
        mesh=mesh_name if kind == "mesh" else None,
    )


def parse_robot_mjcf_scene(xml_text: str) -> RobotScene:
    """Parses a robot MJCF XML string into meshes, root geoms, and bound joint tree."""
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
    geom_defaults, joint_defaults = _parse_defaults(root)
    viz_joints = _parse_viz_joints(root)

    worldbody = root.find("worldbody")
    if worldbody is None:
        if viz_joints:
            raise ValueError(
                f"viz_joint references unknown joint(s): {sorted(viz_joints)!r}"
            )
        return RobotScene(meshes=meshes, geoms=[], joints=[])

    root_geoms: list[RobotGeom] = []
    root_joints: list[RobotJointNode] = []
    bound_seen: set[str] = set()

    def walk_body(
        elem: ET.Element,
        parent_pos: _Vec3,
        parent_quat: _Quat,
        inherited_class: str,
        target_geoms: list[RobotGeom],
        target_joints: list[RobotJointNode],
        *,
        is_worldbody: bool = False,
        at_worldbody_root: bool = False,
    ) -> None:
        geom_counter = 0
        body_name = "" if is_worldbody else elem.get("name", "")
        active_class = elem.get("childclass") or inherited_class

        if is_worldbody:
            cur_pos, cur_quat = parent_pos, parent_quat
        elif at_worldbody_root and _has_free_joint(elem):
            # A top-level freejoint body is the mobile robot chassis root; keep
            # the GLB centered in the chassis's own frame rather than baking
            # its initial world spawn offset into every mesh node.
            cur_pos, cur_quat = _IDENTITY_POS, _IDENTITY_QUAT
        else:
            label = f"body {body_name or '<unnamed>'!r}"
            local_pos = (
                _geom.parse_floats(elem.attrib["pos"], _VEC3_COMPONENTS, f"{label} pos")
                if "pos" in elem.attrib
                else _IDENTITY_POS
            )
            local_quat = _geom.parse_orientation(
                elem.attrib, angle_scale_rad, eulerseq, label
            )
            cur_pos, cur_quat = _geom.compose_pose(
                parent_pos, parent_quat, local_pos, local_quat, label
            )

        # Promote any bound slide/hinge joints on this body into chained child
        # glTF nodes so body geoms and descendant bodies move with the joint.
        joint_frames: list[tuple[_Vec3, JointSpec]] = []
        if not is_worldbody and viz_joints:
            for child in elem:
                if child.tag != "joint":
                    continue
                j_name = child.get("name", "")
                if j_name not in viz_joints:
                    continue
                if j_name in bound_seen:
                    raise ValueError(f"duplicate bound joint {j_name!r} in MJCF")
                bound_seen.add(j_name)
                j_pos, j_spec, cur_pos = _parse_bound_joint(
                    child,
                    viz_joints[j_name],
                    cur_pos,
                    cur_quat,
                    active_class,
                    joint_defaults,
                    angle_scale_rad,
                )
                joint_frames.append((j_pos, j_spec))

        body_geoms = [] if joint_frames else target_geoms
        body_joints = [] if joint_frames else target_joints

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
                    body_geoms.append(parsed)
            elif child.tag == "body":
                walk_body(
                    child,
                    cur_pos,
                    cur_quat,
                    active_class,
                    body_geoms,
                    body_joints,
                    at_worldbody_root=is_worldbody,
                )

        if joint_frames:
            # Wrap from innermost joint outward so multi-joint bodies compose in
            # XML declaration order.
            geoms_tuple = tuple(body_geoms)
            children_tuple = tuple(body_joints)
            node: RobotJointNode | None = None
            for idx in range(len(joint_frames) - 1, -1, -1):
                j_pos, j_spec = joint_frames[idx]
                if node is None:
                    node = RobotJointNode(
                        pos=j_pos,
                        joint=j_spec,
                        geoms=geoms_tuple,
                        children=children_tuple,
                    )
                else:
                    node = RobotJointNode(pos=j_pos, joint=j_spec, children=(node,))
            assert node is not None
            target_joints.append(node)

    walk_body(
        worldbody,
        _IDENTITY_POS,
        _IDENTITY_QUAT,
        "",
        root_geoms,
        root_joints,
        is_worldbody=True,
    )

    missing = sorted(set(viz_joints) - bound_seen)
    if missing:
        raise ValueError(f"viz_joint references unknown joint(s): {missing!r}")

    return RobotScene(meshes=meshes, geoms=root_geoms, joints=root_joints)


def parse_robot_mjcf(
    xml_text: str,
) -> tuple[dict[str, list[_Vec3]], list[RobotGeom]]:
    """Parses a robot MJCF XML string into vertex meshes and root-frame geoms."""
    scene = parse_robot_mjcf_scene(xml_text)
    return scene.meshes, scene.geoms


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


def _iter_all_geoms(
    root_geoms: Sequence[RobotGeom],
    joints: Sequence[RobotJointNode],
) -> Iterable[RobotGeom]:
    yield from root_geoms
    for joint_node in joints:
        yield from _iter_all_geoms(joint_node.geoms, joint_node.children)


def build_robot_glb(
    meshes: Mapping[str, Sequence[Sequence[float]]],
    geoms: Iterable[RobotGeom],
    *,
    joints: Iterable[RobotJointNode] = (),
    scene_name: str = "robot",
    generator: str = "robot_glb.py",
) -> bytes:
    """Packs chassis-frame robot primitives (and optional joint tree) into a GLB."""
    if not isinstance(scene_name, str) or not isinstance(generator, str):
        raise ValueError("scene_name and generator must be strings")
    geom_list = list(geoms)
    joint_list = list(joints)

    # Determine which shapes are referenced so unused meshes/primitives stay out.
    geom_shape_info: dict[int, tuple[str, list[float]]] = {}
    referenced_keys: set[str] = set()
    for geom in _iter_all_geoms(geom_list, joint_list):
        key, scale_v = _geom_shape_and_scale(geom)
        if geom.kind == "mesh" and (not geom.mesh or geom.mesh not in meshes):
            raise ValueError(
                f"geom {geom.name!r} references unknown mesh {geom.mesh!r}"
            )
        geom_shape_info[id(geom)] = (key, scale_v)
        referenced_keys.add(key)

    shapes: dict[str, _Geometry] = {}
    for key in sorted(referenced_keys):
        if key == "box":
            shapes[key] = field_glb._unit_box()
        elif key == "cylinder":
            shapes[key] = field_glb._unit_cylinder()
        elif key == "sphere":
            shapes[key] = _geom.unit_sphere()
        elif key.startswith(_CAPSULE_KEY_PREFIX):
            aspect = float(key[len(_CAPSULE_KEY_PREFIX):])
            shapes[key] = _geom.unit_capsule(aspect)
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
    nodes: list[dict] = [root_node]

    def emit_geom(geom: RobotGeom) -> int:
        key, scale_v = geom_shape_info[id(geom)]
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

        w, x, y, z = _geom.canonical_quat(geom.quat, f"geom {geom.name!r} quat")
        pos = [
            field_glb._canonical_zero(
                field_glb._finite_number(c, f"geom {geom.name!r} pos")
            )
            for c in geom.pos
        ]
        node_idx = len(nodes)
        nodes.append(
            {
                "name": geom.name,
                "mesh": coloured[pair],
                "translation": pos,
                "rotation": [x, y, z, w],
                "scale": scale_v,
            }
        )
        return node_idx

    def emit_joint(joint_node: RobotJointNode) -> int:
        spec = joint_node.joint
        j_label = f"joint {spec.name!r}"
        axis = _geom.unit3(
            (
                field_glb._finite_number(spec.axis[0], f"{j_label} axis"),
                field_glb._finite_number(spec.axis[1], f"{j_label} axis"),
                field_glb._finite_number(spec.axis[2], f"{j_label} axis"),
            ),
            f"{j_label} axis",
        )
        talos_joint: dict = {
            "name": spec.name,
            "type": spec.kind,
            "axis": [field_glb._canonical_zero(c) for c in axis],
            "channel": spec.channel,
            "mode": spec.mode,
            "scale": field_glb._canonical_zero(
                field_glb._finite_number(spec.scale, f"{j_label} scale")
            ),
        }
        if spec.range_limits is not None:
            talos_joint["range"] = [
                field_glb._canonical_zero(
                    field_glb._finite_number(c, f"{j_label} range")
                )
                for c in spec.range_limits
            ]
        pos = [
            field_glb._canonical_zero(
                field_glb._finite_number(c, f"{j_label} pos")
            )
            for c in joint_node.pos
        ]
        node_idx = len(nodes)
        node: dict = {
            "name": spec.name,
            "translation": pos,
            "rotation": list(_GLTF_IDENTITY_ROTATION),
            "extras": {"talos_joint": talos_joint},
        }
        nodes.append(node)
        children: list[int] = [emit_geom(g) for g in joint_node.geoms]
        children.extend(emit_joint(c) for c in joint_node.children)
        if children:
            node["children"] = children
        return node_idx

    root_children: list[int] = [emit_geom(g) for g in geom_list]
    root_children.extend(emit_joint(j) for j in joint_list)
    if root_children:
        root_node["children"] = root_children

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
    scene = parse_robot_mjcf_scene(xml_text)
    return build_robot_glb(
        scene.meshes,
        scene.geoms,
        joints=scene.joints,
        scene_name=scene_name,
        generator=generator,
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
