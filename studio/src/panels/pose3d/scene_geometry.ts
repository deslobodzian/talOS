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

// Computes camera position and look-at target for each camera preset in Z-up
// field coordinates.
export function cameraPresetView(
    preset: CameraPreset,
    centre: [number, number],
    fieldSpanM: number,
    robotPose: Pose|null): CameraViewTarget {
  const span = Math.max(6, fieldSpanM);
  if (preset === 'chase' && robotPose) {
    const backDist = 2.35;
    const height = 1.55;
    const lookAhead = 0.85;
    const cos = Math.cos(robotPose.yaw);
    const sin = Math.sin(robotPose.yaw);
    return {
      position: [
        robotPose.x - cos * backDist,
        robotPose.y - sin * backDist,
        robotPose.z + height
      ],
      target: [
        robotPose.x + cos * lookAhead,
        robotPose.y + sin * lookAhead,
        robotPose.z + 0.22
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
