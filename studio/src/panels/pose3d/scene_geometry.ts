// Static 3D field scene geometry and camera preset math for Pose3dPanel
// (REQ-DEV-56). Converts MuJoCo Z-up geoms (box, cylinder, sphere, capsule)
// and wxyz quaternions into Three.js meshes cleanly disposable via
// disposeFieldModel().

import * as THREE from 'three';

import type {Pose} from '../../core';
import type {
  QuatWxyz,
  SimSceneField,
  SimSceneGeom,
  Vec3
} from '../../data/sim_scene';

export type CameraPreset = 'iso'|'top'|'chase';

// What the viewport shows: the robot on the field, or the robot alone.
export type ViewportView = 'field'|'robot';
export type RobotCameraPreset = 'iso'|'side'|'front';

// Converts a MuJoCo `[w, x, y, z]` quaternion into a normalized Three.js
// Quaternion (`(x, y, z, w)` constructor order).
export function quatFromWxyz(q: QuatWxyz): THREE.Quaternion {
  const quat = new THREE.Quaternion(q[1], q[2], q[3], q[0]);
  return quat.normalize();
}

// Builds one MuJoCo primitive's BufferGeometry in its Z-up local frame:
//   - box:      size_m = [hx, hy, hz] (half-extents)
//   - cylinder: size_m = [radius, half_len, 0], local axis +Z
//   - capsule:  size_m = [radius, half_len, 0], local axis +Z
//   - sphere:   size_m = [radius, 0, 0]
export function buildGeomGeometry(geom: SimSceneGeom): THREE.BufferGeometry {
  const [s0, s1, s2] = geom.size_m;
  switch (geom.kind) {
    case 'box':
      return new THREE.BoxGeometry(s0 * 2, s1 * 2, s2 * 2);
    case 'cylinder': {
      const geo = new THREE.CylinderGeometry(s0, s0, s1 * 2, 20);
      // Three.js cylinders align with +Y; MuJoCo aligns them with +Z.
      geo.rotateX(Math.PI / 2);
      return geo;
    }
    case 'capsule': {
      const geo = new THREE.CapsuleGeometry(s0, s1 * 2, 8, 16);
      // Three.js capsules align with +Y; MuJoCo aligns them with +Z.
      geo.rotateX(Math.PI / 2);
      return geo;
    }
    case 'sphere':
      return new THREE.SphereGeometry(s0, 18, 12);
  }
}

export const HOLLOW_TUBE_OUTER_RADIUS = 1.0;
// Schedule 40 4.0" ID / 4.5" OD hollow pipe bore ratio.
export const HOLLOW_TUBE_INNER_RADIUS = 0.888;
export const HOLLOW_TUBE_HALF_HEIGHT = 0.5;
export const HOLLOW_TUBE_RADIAL_SEGMENTS = 24;

// Builds a unit open-ended hollow pipe LatheGeometry aligned along +Y
// (matching CylinderGeometry): outer radius 1.0, inner bore radius 0.888,
// height 1.0 from y = -0.5 to +0.5, 24 radial segments. Corner vertices are
// duplicated so outer wall, inner bore, and annular top/bottom end rings keep
// crisp normals without blending across the 90-degree rims (REQ-DEV-43).
export function buildHollowTubeGeometry(): THREE.LatheGeometry {
  const profile = [
    // Outer cylindrical wall (bottom -> top, outward +r normal)
    new THREE.Vector2(HOLLOW_TUBE_OUTER_RADIUS, -HOLLOW_TUBE_HALF_HEIGHT),
    new THREE.Vector2(HOLLOW_TUBE_OUTER_RADIUS, HOLLOW_TUBE_HALF_HEIGHT),
    // Top annular end ring (outer -> inner, upward +Y normal)
    new THREE.Vector2(HOLLOW_TUBE_OUTER_RADIUS, HOLLOW_TUBE_HALF_HEIGHT),
    new THREE.Vector2(HOLLOW_TUBE_INNER_RADIUS, HOLLOW_TUBE_HALF_HEIGHT),
    // Inner bore wall (top -> bottom, inward -r normal)
    new THREE.Vector2(HOLLOW_TUBE_INNER_RADIUS, HOLLOW_TUBE_HALF_HEIGHT),
    new THREE.Vector2(HOLLOW_TUBE_INNER_RADIUS, -HOLLOW_TUBE_HALF_HEIGHT),
    // Bottom annular end ring (inner -> outer, downward -Y normal)
    new THREE.Vector2(HOLLOW_TUBE_INNER_RADIUS, -HOLLOW_TUBE_HALF_HEIGHT),
    new THREE.Vector2(HOLLOW_TUBE_OUTER_RADIUS, -HOLLOW_TUBE_HALF_HEIGHT)
  ];
  const geometry = new THREE.LatheGeometry(profile, HOLLOW_TUBE_RADIAL_SEGMENTS);
  // Three.js LatheGeometry leaves the last profile vertex normal unnormalized.
  geometry.normalizeNormals();
  return geometry;
}

// Builds a disposable Three.js Group containing all static field obstacles/walls
// from `/sim/scene.json`. Dispose the returned group with `disposeFieldModel`.
export function buildFieldSceneGroup(field: SimSceneField): THREE.Group {
  const root = new THREE.Group();
  root.name = 'sim-field-scene';
  for (const geom of field.geoms) {
    const geometry = buildGeomGeometry(geom);
    const [r, g, b, a] = geom.rgba;
    const material = new THREE.MeshStandardMaterial({
      color: new THREE.Color(r, g, b),
      roughness: 0.72,
      metalness: 0.12,
      transparent: a < 0.999,
      opacity: a
    });
    const mesh = new THREE.Mesh(geometry, material);
    mesh.name = geom.name;
    mesh.position.set(geom.pos_m[0], geom.pos_m[1], geom.pos_m[2]);
    mesh.quaternion.copy(quatFromWxyz(geom.quat_wxyz));
    if (geom.kind === 'box') {
      const edges = new THREE.EdgesGeometry(geometry);
      const edgeMat = new THREE.LineBasicMaterial({
        color: '#8aa4b8',
        transparent: true,
        opacity: Math.min(0.45, a * 0.5)
      });
      const outline = new THREE.LineSegments(edges, edgeMat);
      outline.name = `${geom.name}:edges`;
      mesh.add(outline);
    }
    root.add(mesh);
  }
  return root;
}

export type CameraViewTarget = {
  position: Vec3;
  target: Vec3;
};

const CHASE_BACK_DIST_M = 2.35;
const CHASE_HEIGHT_M = 1.55;
const CHASE_LOOK_AHEAD_M = 0.85;
const CHASE_LOOK_Z_M = 0.22;

// Writes Chase camera desired position and look-at target directly into
// caller-owned scratch vectors with zero per-frame allocations.
export function writeChaseCameraTarget(
    pose: Pose,
    outPos: THREE.Vector3,
    outTarget: THREE.Vector3): void {
  const cos = Math.cos(pose.yaw);
  const sin = Math.sin(pose.yaw);
  outPos.set(
      pose.x - cos * CHASE_BACK_DIST_M,
      pose.y - sin * CHASE_BACK_DIST_M,
      pose.z + CHASE_HEIGHT_M);
  outTarget.set(
      pose.x + cos * CHASE_LOOK_AHEAD_M,
      pose.y + sin * CHASE_LOOK_AHEAD_M,
      pose.z + CHASE_LOOK_Z_M);
}

// Computes camera position and look-at target for each camera preset in Z-up
// field coordinates.
export function cameraPresetView(
    preset: CameraPreset,
    centre: [number, number],
    fieldSpanM: number,
    robotPose: Pose|null): CameraViewTarget {
  const span = Math.max(6, fieldSpanM);
  if (preset === 'chase' && robotPose) {
    const cos = Math.cos(robotPose.yaw);
    const sin = Math.sin(robotPose.yaw);
    return {
      position: [
        robotPose.x - cos * CHASE_BACK_DIST_M,
        robotPose.y - sin * CHASE_BACK_DIST_M,
        robotPose.z + CHASE_HEIGHT_M
      ],
      target: [
        robotPose.x + cos * CHASE_LOOK_AHEAD_M,
        robotPose.y + sin * CHASE_LOOK_AHEAD_M,
        robotPose.z + CHASE_LOOK_Z_M
      ]
    };
  }
  if (preset === 'top') {
    // Slight -Y offset avoids OrbitControls polar singularity at exact zenith.
    return {
      position: [centre[0], centre[1] - 0.15, span * 0.92],
      target: [centre[0], centre[1], 0]
    };
  }
  // Default 'iso': three-quarter perspective framing the field cleanly (~70% fill).
  return {
    position: [
      centre[0] + span * 0.22,
      centre[1] - span * 0.68,
      span * 0.52
    ],
    target: [centre[0], centre[1], 0]
  };
}

// Robot view: the robot stands at the origin facing +X on a small floor grid.
export const ROBOT_VIEW_GRID_M = 3;
export const ROBOT_VIEW_GRID_CELL_M = 0.25;
// Half the height of an FRC robot with its mechanisms up, so both the stowed
// and the extended robot stay in frame without moving the camera.
const ROBOT_VIEW_TARGET_Z_M = 1.05;
const ROBOT_VIEW_DISTANCE_M = 3.2;
const ROBOT_VIEW_ISO_DIRECTION: Vec3 = [0.68, -0.66, 0.32];

// Camera for the robot view. `side` looks at the robot's right side (from -Y),
// so +X, the robot's front, points right on screen; `front` looks at its face.
export function robotCameraView(preset: RobotCameraPreset): CameraViewTarget {
  const target: Vec3 = [0, 0, ROBOT_VIEW_TARGET_Z_M];
  const direction: Vec3 = preset === 'side' ? [0, -1, 0] :
      preset === 'front' ? [1, 0, 0] :
      ROBOT_VIEW_ISO_DIRECTION;
  return {
    position: [
      direction[0] * ROBOT_VIEW_DISTANCE_M,
      direction[1] * ROBOT_VIEW_DISTANCE_M,
      ROBOT_VIEW_TARGET_Z_M + direction[2] * ROBOT_VIEW_DISTANCE_M
    ],
    target
  };
}
