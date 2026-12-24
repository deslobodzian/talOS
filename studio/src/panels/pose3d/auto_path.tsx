// Lightweight 3D autonomous trajectory line, waypoint markers, and start-pose
// tolerance ring for Pose3dPanel (REQ-DEV-42, REQ-DEV-56).
//
// `buildAutoPath3dGroup` is pure Three.js with zero React/DOM/WebGL imports so
// unit tests can verify geometry, alliance-flipped coordinates, and cleanup
// deterministically under Node.js.

import {useEffect, useState} from 'react';
import {useThree} from '@react-three/fiber';
import * as THREE from 'three';

import type {AutoTrajectoryPoint, AutoWaypoint} from '../../data/auto_overlay';
import type {StartPose} from '../../data/disabled_writes';
import {disposeFieldModel} from './field_model';

const PATH_Z_M = 0.035;
const RING_Z_M = 0.025;
const WAYPOINT_Z_M = 0.05;
const RING_SEGMENTS = 48;
const START_ARROW_LEN_M = 0.55;
const WAYPOINT_RADIUS_M = 0.07;

const COLOR_PATH = 0xb59bff;
const COLOR_EVENT = 0xffbd69;
const COLOR_START_OK = 0x7ad493;
const COLOR_START_WARN = 0xffbd69;
const COLOR_START_NEUTRAL = 0xb59bff;

export interface AutoPath3dInput {
  trajectory: readonly AutoTrajectoryPoint[];
  waypoints: readonly AutoWaypoint[];
  startPose: StartPose|null;
  toleranceM: number;
  startStatus: 'ok'|'warn'|'neutral';
}

export function buildAutoPath3dGroup(input: AutoPath3dInput): THREE.Group {
  const group = new THREE.Group();
  group.name = 'auto-path-overlay';

  // 1. Planned trajectory polyline slightly above the field slab.
  if (input.trajectory.length >= 2) {
    const pts: THREE.Vector3[] = [];
    for (const p of input.trajectory) {
      if (Number.isFinite(p.x_m) && Number.isFinite(p.y_m)) {
        pts.push(new THREE.Vector3(p.x_m, p.y_m, PATH_Z_M));
      }
    }
    if (pts.length >= 2) {
      const geo = new THREE.BufferGeometry().setFromPoints(pts);
      const mat = new THREE.LineBasicMaterial({color: COLOR_PATH});
      const line = new THREE.Line(geo, mat);
      line.name = 'auto-trajectory-line';
      group.add(line);
    }
  }

  // 2. Start-pose tolerance ring + heading indicator.
  if (input.startPose &&
      Number.isFinite(input.startPose.x_m) &&
      Number.isFinite(input.startPose.y_m) &&
      Number.isFinite(input.startPose.yaw_rad)) {
    const startColor =
        input.startStatus === 'ok' ? COLOR_START_OK :
        input.startStatus === 'warn' ? COLOR_START_WARN :
        COLOR_START_NEUTRAL;

    const tol = Number.isFinite(input.toleranceM) && input.toleranceM > 0 ?
        input.toleranceM : 0.5;
    const ringPts: THREE.Vector3[] = [];
    for (let i = 0; i <= RING_SEGMENTS; i++) {
      const a = (i / RING_SEGMENTS) * Math.PI * 2;
      ringPts.push(new THREE.Vector3(
          input.startPose.x_m + Math.cos(a) * tol,
          input.startPose.y_m + Math.sin(a) * tol,
          RING_Z_M));
    }
    const ringGeo = new THREE.BufferGeometry().setFromPoints(ringPts);
    const ringMat = new THREE.LineBasicMaterial({color: startColor});
    const ring = new THREE.Line(ringGeo, ringMat);
    ring.name = 'auto-start-tolerance-ring';
    group.add(ring);

    const headPts = [
      new THREE.Vector3(input.startPose.x_m, input.startPose.y_m, PATH_Z_M),
      new THREE.Vector3(
          input.startPose.x_m + Math.cos(input.startPose.yaw_rad) * START_ARROW_LEN_M,
          input.startPose.y_m + Math.sin(input.startPose.yaw_rad) * START_ARROW_LEN_M,
          PATH_Z_M)
    ];
    const headGeo = new THREE.BufferGeometry().setFromPoints(headPts);
    const headMat = new THREE.LineBasicMaterial({color: startColor});
    const head = new THREE.Line(headGeo, headMat);
    head.name = 'auto-start-heading';
    group.add(head);
  }

  // 3. Waypoint and event markers along the planned path.
  for (let i = 0; i < input.waypoints.length; i++) {
    const wp = input.waypoints[i];
    if (wp.kind === 'start' && input.startPose) continue;
    if (!Number.isFinite(wp.x_m) || !Number.isFinite(wp.y_m)) continue;
    const markerGeo = new THREE.SphereGeometry(WAYPOINT_RADIUS_M, 12, 8);
    const markerMat = new THREE.MeshBasicMaterial({
      color: wp.kind === 'event' ? COLOR_EVENT : COLOR_PATH
    });
    const mesh = new THREE.Mesh(markerGeo, markerMat);
    mesh.name = `auto-wp-${i}`;
    mesh.position.set(wp.x_m, wp.y_m, WAYPOINT_Z_M);
    group.add(mesh);
  }

  return group;
}

export function AutoPath3dMesh(props: AutoPath3dInput) {
  const {invalidate} = useThree();
  const [group, setGroup] = useState<THREE.Group|null>(null);

  useEffect(() => {
    if (props.trajectory.length < 2 && props.waypoints.length === 0 && !props.startPose) {
      setGroup(null);
      invalidate();
      return;
    }
    const built = buildAutoPath3dGroup({
      trajectory: props.trajectory,
      waypoints: props.waypoints,
      startPose: props.startPose,
      toleranceM: props.toleranceM,
      startStatus: props.startStatus
    });
    setGroup(built);
    invalidate();
    return () => {
      disposeFieldModel(built);
    };
  }, [props.trajectory, props.waypoints, props.startPose, props.toleranceM,
      props.startStatus, invalidate]);

  return group ? <primitive object={group}/> : null;
}
