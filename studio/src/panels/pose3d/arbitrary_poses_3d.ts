// Imperative Three.js object pool for arbitrary 2D & 3D telemetry pose overlays
// in Studio's 3D Viewport (REQ-DEV-56).
//
// Pure Three.js with zero React imports so Node.js unit tests run cleanly
// without WebGL or DOM. Shared unit geometries allocate once on pool creation;
// per-overlay materials and pre-allocated trail buffers mutate in place with
// zero per-frame allocations and dispose cleanly on removal or unmount.
//
// Coordinate frame convention (matching talOS and Pose3d viewport):
// right-handed Z-up (+X forward, +Y left, +Z up) with intrinsic Z-Y'-X'' Euler
// angles (`THREE.Euler(roll, pitch, yaw, 'ZYX')`).

import * as THREE from 'three';

import type {Pose, Snapshot} from '../../core';
import {
  composePose3d,
  discoverArbitraryPoses,
  readArbitraryPose,
  readArbitraryPoseTrail,
  type DiscoveredPose,
  type PoseOverlayConfig,
  type PoseOverlayFrame,
  type PoseOverlayStyle
} from '../../data/arbitrary_poses';
import type {SimSceneRobot} from '../../data/sim_scene';
import type {DataSource} from '../../data/source';
import type {ChannelInfo, Series} from '../../data/types';
import {DEFAULT_ROBOT_GEOM} from './swerve_robot';

// Trailing history window and fixed vertex capacity for 3D field-frame trails.
export const ARBITRARY_POSE_TRAIL_SECONDS = 5;
export const ARBITRARY_POSE_TRAIL_MAX_POINTS = 512;

// Slight Z lift for flat rings and 2D trails so they do not Z-fight the floor.
export const FLAT_OVERLAY_Z_LIFT_M = 0.01;

// Opacity multiplier applied when an overlay's `valid` channel reads `0`.
export const INVALID_OPACITY_SCALE = 0.28;

const AXES_LENGTH_M = 0.42;
const AXES_SHAFT_RADIUS_M = 0.012;
const AXES_TIP_RADIUS_M = 0.028;
const AXES_TIP_LENGTH_M = 0.08;
const AXES_SHAFT_LENGTH_M = AXES_LENGTH_M - AXES_TIP_LENGTH_M;
const AXES_ORIGIN_RADIUS_M = 0.04;
const AXES_COLLAR_INNER_RADIUS_M = 0.056;
const AXES_COLLAR_OUTER_RADIUS_M = 0.084;
const AXES_COLOR_X = '#ff5a67';
const AXES_COLOR_Y = '#46e28a';
const AXES_COLOR_Z = '#52a4ff';
const AXES_SOLID_OPACITY = 1;
const AXES_COLLAR_OPACITY = 0.88;

const GHOST_FILL_OPACITY = 0.16;
const GHOST_WIRE_OPACITY = 0.88;
const GHOST_CHEVRON_OPACITY = 0.92;
const GHOST_CHEVRON_HEIGHT_OFFSET_M = 0.035;
const GHOST_CHEVRON_LENGTH_RATIO = 0.34;
const GHOST_CHEVRON_RADIUS_RATIO = 0.15;
const GHOST_CHEVRON_X_RATIO = 0.22;

const MARKER_RING_INNER_RADIUS_M = 0.13;
const MARKER_RING_OUTER_RADIUS_M = 0.18;
const MARKER_SPHERE_RADIUS_M = 0.05;
const MARKER_STEM_RADIUS_M = 0.01;
const MARKER_STEM_HEIGHT_M = 0.22;
const MARKER_POINTER_RADIUS_M = 0.032;
const MARKER_POINTER_LENGTH_M = 0.10;
const MARKER_RING_OPACITY = 0.88;
const MARKER_SPHERE_OPACITY = 0.95;
const MARKER_SPHERE_EMISSIVE_INTENSITY = 0.55;
const MARKER_POINTER_OPACITY = 0.92;

const TRAIL_OPACITY = 0.82;
const ROBOT_VIEW_ORIGIN_POSE: Pose = {x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0};

type TintedMaterial = THREE.MeshBasicMaterial|THREE.MeshStandardMaterial|THREE.LineBasicMaterial;

type OwnedMaterialSlot = {
  material: TintedMaterial;
  baseOpacity: number;
  tinted: boolean;
  emissive?: boolean;
};

type GhostRefs = {
  body: THREE.Mesh;
  wire: THREE.LineSegments;
  chevron: THREE.Mesh;
};

type TrailEntry = {
  line: THREE.Line;
  geometry: THREE.BufferGeometry;
  posAttr: THREE.Float32BufferAttribute;
  material: THREE.LineBasicMaterial;
  pointCount: number;
  visible: boolean;
  color: string;
};

type OverlayEntry = {
  id: string;
  style: PoseOverlayStyle;
  color: string;
  frame: PoseOverlayFrame;
  poseGroup: THREE.Group;
  materials: OwnedMaterialSlot[];
  ghostRefs: GhostRefs|null;
  trail: TrailEntry|null;
  visible: boolean;
  dimmed: boolean;
  x: number;
  y: number;
  z: number;
  roll: number;
  pitch: number;
  yaw: number;
  hasLocalPose: boolean;
  localPose: Pose;
  robotGeomKey: string;
};

export type ArbitraryPosesUpdateInput = {
  overlays: readonly PoseOverlayConfig[];
  discovered: ReadonlyMap<string, DiscoveredPose>|readonly DiscoveredPose[];
  snapshot: Snapshot|null|undefined;
  chassisPose: Pose|null|undefined;
  robotOnly: boolean;
  robotGeom?: SimSceneRobot;
  trailSeries?: Series|null;
};

function robotGeomSignature(robot: SimSceneRobot): string {
  return `${robot.bumper_m[0]}:${robot.bumper_m[1]}:${robot.bumper_m[2]}:${robot.bumper_z_m}`;
}

function isFiniteResolved(
    x: number, y: number, z: number,
    roll: number, pitch: number, yaw: number): boolean {
  return Number.isFinite(x) && Number.isFinite(y) && Number.isFinite(z) &&
      Number.isFinite(roll) && Number.isFinite(pitch) && Number.isFinite(yaw);
}

// Deterministic revision key for `Pose3dConfig.poses` used by
// `structuralSceneRevision` so any overlay edit triggers a demand redraw.
export function serializePoseOverlaysKey(poses: readonly PoseOverlayConfig[]): string {
  if (poses.length === 0) return '';
  return poses.map(p =>
      `${p.id}:${p.color}:${p.style}:${p.frame}:${p.trail ? 1 : 0}:${p.visible ? 1 : 0}`
  ).join(',');
}

// Collects the unique telemetry channels needed to fetch field-frame 3D trails
// for all visible overlays with `trail: true`. Returns empty in Robot view.
export function collectTrailChannels(
    overlays: readonly PoseOverlayConfig[],
    discovered: ReadonlyMap<string, DiscoveredPose>,
    robotOnly: boolean): string[] {
  if (robotOnly || overlays.length === 0) return [];
  const seen = new Set<string>();
  const out: string[] = [];
  const push = (ch: string|null) => {
    if (ch && !seen.has(ch)) {
      seen.add(ch);
      out.push(ch);
    }
  };
  for (const overlay of overlays) {
    if (!overlay.visible || !overlay.trail || overlay.frame !== 'field') continue;
    const pose = discovered.get(overlay.id);
    if (!pose) continue;
    push(pose.x);
    push(pose.y);
    push(pose.z);
    push(pose.valid);
  }
  return out;
}

export class ArbitraryPosesPool {
  readonly group: THREE.Group;

  private readonly axisShaftGeo: THREE.CylinderGeometry;
  private readonly axisTipGeo: THREE.ConeGeometry;
  private readonly axesOriginGeo: THREE.SphereGeometry;
  private readonly axesCollarGeo: THREE.RingGeometry;
  private readonly unitBoxGeo: THREE.BoxGeometry;
  private readonly unitBoxEdgeGeo: THREE.EdgesGeometry;
  private readonly unitChevronGeo: THREE.ConeGeometry;
  private readonly markerRingGeo: THREE.RingGeometry;
  private readonly markerSphereGeo: THREE.SphereGeometry;
  private readonly markerStemGeo: THREE.CylinderGeometry;
  private readonly markerPointerGeo: THREE.ConeGeometry;

  private readonly entries = new Map<string, OverlayEntry>();
  private readonly _activeIds = new Set<string>();
  private readonly _discoveredMap = new Map<string, DiscoveredPose>();

  private robotGeom: SimSceneRobot;
  private robotGeomKey: string;
  private lastDictionary: readonly ChannelInfo[]|null = null;
  private cachedDiscovered = new Map<string, DiscoveredPose>();
  private disposed = false;

  constructor(robotGeom: SimSceneRobot = DEFAULT_ROBOT_GEOM) {
    this.group = new THREE.Group();
    this.group.name = 'arbitrary-poses';
    this.robotGeom = robotGeom;
    this.robotGeomKey = robotGeomSignature(robotGeom);

    this.axisShaftGeo = new THREE.CylinderGeometry(
        AXES_SHAFT_RADIUS_M, AXES_SHAFT_RADIUS_M, AXES_SHAFT_LENGTH_M, 10);
    this.axisTipGeo = new THREE.ConeGeometry(AXES_TIP_RADIUS_M, AXES_TIP_LENGTH_M, 12);
    this.axesOriginGeo = new THREE.SphereGeometry(AXES_ORIGIN_RADIUS_M, 14, 10);
    this.axesCollarGeo = new THREE.RingGeometry(
        AXES_COLLAR_INNER_RADIUS_M, AXES_COLLAR_OUTER_RADIUS_M, 24);

    this.unitBoxGeo = new THREE.BoxGeometry(1, 1, 1);
    this.unitBoxEdgeGeo = new THREE.EdgesGeometry(this.unitBoxGeo);
    this.unitChevronGeo = new THREE.ConeGeometry(1, 1, 4);
    this.unitChevronGeo.rotateZ(-Math.PI / 2);

    this.markerRingGeo = new THREE.RingGeometry(
        MARKER_RING_INNER_RADIUS_M, MARKER_RING_OUTER_RADIUS_M, 32);
    this.markerSphereGeo = new THREE.SphereGeometry(MARKER_SPHERE_RADIUS_M, 16, 12);
    this.markerStemGeo = new THREE.CylinderGeometry(
        MARKER_STEM_RADIUS_M, MARKER_STEM_RADIUS_M, MARKER_STEM_HEIGHT_M, 10);
    this.markerStemGeo.rotateX(Math.PI / 2);
    this.markerPointerGeo = new THREE.ConeGeometry(
        MARKER_POINTER_RADIUS_M, MARKER_POINTER_LENGTH_M, 12);
    this.markerPointerGeo.rotateZ(-Math.PI / 2);
  }

  // Updates chassis dimensions used by `'ghost'` style overlays in place.
  setRobotGeometry(robotGeom: SimSceneRobot): boolean {
    if (this.disposed) return false;
    const nextKey = robotGeomSignature(robotGeom);
    if (nextKey === this.robotGeomKey) return false;
    this.robotGeom = robotGeom;
    this.robotGeomKey = nextKey;
    let dirty = false;
    for (const entry of this.entries.values()) {
      if (entry.ghostRefs) {
        this.applyGhostGeometry(entry.ghostRefs, robotGeom);
        entry.robotGeomKey = nextKey;
        dirty = true;
      }
    }
    return dirty;
  }

  // Resolves and caches discovered poses by telemetry dictionary reference so
  // high-rate telemetry ticks do not rescan the dictionary.
  resolveDictionary(dictionary: readonly ChannelInfo[]): ReadonlyMap<string, DiscoveredPose> {
    if (dictionary !== this.lastDictionary) {
      this.cachedDiscovered.clear();
      for (const pose of discoverArbitraryPoses(dictionary)) {
        this.cachedDiscovered.set(pose.id, pose);
      }
      this.lastDictionary = dictionary;
    }
    return this.cachedDiscovered;
  }

  private applyGhostGeometry(refs: GhostRefs, robot: SimSceneRobot): void {
    const [bx, by, bz] = robot.bumper_m;
    refs.body.scale.set(bx, by, bz);
    refs.body.position.set(0, 0, robot.bumper_z_m);
    refs.wire.scale.set(bx, by, bz);
    refs.wire.position.set(0, 0, robot.bumper_z_m);
    const chevronLen = bx * GHOST_CHEVRON_LENGTH_RATIO;
    const chevronRad = by * GHOST_CHEVRON_RADIUS_RATIO;
    refs.chevron.scale.set(chevronLen, chevronRad, chevronRad);
    refs.chevron.position.set(
        bx * GHOST_CHEVRON_X_RATIO,
        0,
        robot.bumper_z_m + bz * 0.5 + GHOST_CHEVRON_HEIGHT_OFFSET_M);
  }

  private buildPoseVisual(
      id: string,
      style: PoseOverlayStyle,
      color: string): {
    poseGroup: THREE.Group;
    materials: OwnedMaterialSlot[];
    ghostRefs: GhostRefs|null;
  } {
    const poseGroup = new THREE.Group();
    poseGroup.name = `arbitrary-pose-${id}`;
    poseGroup.visible = false;
    poseGroup.userData = {overlayId: id, style};
    const materials: OwnedMaterialSlot[] = [];

    if (style === 'axes') {
      const makeAxis = (
          name: string,
          axisColor: string,
          shaftPos: [number, number, number],
          tipPos: [number, number, number],
          rot: [number, number, number]) => {
        const mat = new THREE.MeshStandardMaterial({
          color: axisColor,
          roughness: 0.35,
          metalness: 0.1,
          transparent: true,
          opacity: AXES_SOLID_OPACITY
        });
        materials.push({material: mat, baseOpacity: AXES_SOLID_OPACITY, tinted: false});
        const shaft = new THREE.Mesh(this.axisShaftGeo, mat);
        shaft.name = `${name}-shaft`;
        shaft.position.set(shaftPos[0], shaftPos[1], shaftPos[2]);
        shaft.rotation.set(rot[0], rot[1], rot[2]);
        const tip = new THREE.Mesh(this.axisTipGeo, mat);
        tip.name = `${name}-tip`;
        tip.position.set(tipPos[0], tipPos[1], tipPos[2]);
        tip.rotation.set(rot[0], rot[1], rot[2]);
        poseGroup.add(shaft, tip);
      };

      const shaftMid = AXES_SHAFT_LENGTH_M / 2;
      const tipMid = AXES_SHAFT_LENGTH_M + AXES_TIP_LENGTH_M / 2;
      makeAxis('axis-x', AXES_COLOR_X, [shaftMid, 0, 0], [tipMid, 0, 0], [0, 0, -Math.PI / 2]);
      makeAxis('axis-y', AXES_COLOR_Y, [0, shaftMid, 0], [0, tipMid, 0], [0, 0, 0]);
      makeAxis('axis-z', AXES_COLOR_Z, [0, 0, shaftMid], [0, 0, tipMid], [Math.PI / 2, 0, 0]);

      const originMat = new THREE.MeshStandardMaterial({
        color,
        roughness: 0.3,
        metalness: 0.15,
        transparent: true,
        opacity: AXES_SOLID_OPACITY
      });
      materials.push({material: originMat, baseOpacity: AXES_SOLID_OPACITY, tinted: true});
      const originSphere = new THREE.Mesh(this.axesOriginGeo, originMat);
      originSphere.name = 'axes-origin';
      poseGroup.add(originSphere);

      const collarMat = new THREE.MeshBasicMaterial({
        color,
        side: THREE.DoubleSide,
        transparent: true,
        opacity: AXES_COLLAR_OPACITY,
        depthWrite: false
      });
      materials.push({material: collarMat, baseOpacity: AXES_COLLAR_OPACITY, tinted: true});
      const collar = new THREE.Mesh(this.axesCollarGeo, collarMat);
      collar.name = 'axes-collar';
      collar.position.set(0, 0, FLAT_OVERLAY_Z_LIFT_M);
      poseGroup.add(collar);

      return {poseGroup, materials, ghostRefs: null};
    }

    if (style === 'ghost') {
      const fillMat = new THREE.MeshBasicMaterial({
        color,
        transparent: true,
        opacity: GHOST_FILL_OPACITY,
        depthWrite: false
      });
      const wireMat = new THREE.LineBasicMaterial({
        color,
        transparent: true,
        opacity: GHOST_WIRE_OPACITY
      });
      const chevronMat = new THREE.MeshStandardMaterial({
        color,
        roughness: 0.35,
        metalness: 0.15,
        transparent: true,
        opacity: GHOST_CHEVRON_OPACITY
      });
      materials.push(
          {material: fillMat, baseOpacity: GHOST_FILL_OPACITY, tinted: true},
          {material: wireMat, baseOpacity: GHOST_WIRE_OPACITY, tinted: true},
          {material: chevronMat, baseOpacity: GHOST_CHEVRON_OPACITY, tinted: true});

      const body = new THREE.Mesh(this.unitBoxGeo, fillMat);
      body.name = 'ghost-body';
      const wire = new THREE.LineSegments(this.unitBoxEdgeGeo, wireMat);
      wire.name = 'ghost-wire';
      const chevron = new THREE.Mesh(this.unitChevronGeo, chevronMat);
      chevron.name = 'ghost-chevron';
      const ghostRefs: GhostRefs = {body, wire, chevron};
      this.applyGhostGeometry(ghostRefs, this.robotGeom);
      poseGroup.add(body, wire, chevron);
      return {poseGroup, materials, ghostRefs};
    }

    // `'marker'` style: horizontal target ring, glowing center sphere, vertical
    // beacon stem, and forward +X heading pointer.
    const ringMat = new THREE.MeshBasicMaterial({
      color,
      side: THREE.DoubleSide,
      transparent: true,
      opacity: MARKER_RING_OPACITY,
      depthWrite: false
    });
    const sphereMat = new THREE.MeshStandardMaterial({
      color,
      emissive: color,
      emissiveIntensity: MARKER_SPHERE_EMISSIVE_INTENSITY,
      roughness: 0.25,
      metalness: 0.1,
      transparent: true,
      opacity: MARKER_SPHERE_OPACITY
    });
    const pointerMat = new THREE.MeshStandardMaterial({
      color,
      roughness: 0.35,
      metalness: 0.1,
      transparent: true,
      opacity: MARKER_POINTER_OPACITY
    });
    materials.push(
        {material: ringMat, baseOpacity: MARKER_RING_OPACITY, tinted: true},
        {material: sphereMat, baseOpacity: MARKER_SPHERE_OPACITY, tinted: true, emissive: true},
        {material: pointerMat, baseOpacity: MARKER_POINTER_OPACITY, tinted: true});

    const ring = new THREE.Mesh(this.markerRingGeo, ringMat);
    ring.name = 'marker-ring';
    ring.position.set(0, 0, FLAT_OVERLAY_Z_LIFT_M);

    const sphere = new THREE.Mesh(this.markerSphereGeo, sphereMat);
    sphere.name = 'marker-sphere';

    const stem = new THREE.Mesh(this.markerStemGeo, pointerMat);
    stem.name = 'marker-stem';
    stem.position.set(0, 0, MARKER_STEM_HEIGHT_M / 2);

    const pointer = new THREE.Mesh(this.markerPointerGeo, pointerMat);
    pointer.name = 'marker-pointer';
    pointer.position.set(
        MARKER_RING_OUTER_RADIUS_M + MARKER_POINTER_LENGTH_M / 2,
        0,
        FLAT_OVERLAY_Z_LIFT_M);

    poseGroup.add(ring, sphere, stem, pointer);
    return {poseGroup, materials, ghostRefs: null};
  }

  private createTrailEntry(id: string, color: string): TrailEntry {
    const positions = new Float32Array(ARBITRARY_POSE_TRAIL_MAX_POINTS * 3);
    const posAttr = new THREE.Float32BufferAttribute(positions, 3);
    posAttr.setUsage(THREE.DynamicDrawUsage);
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute('position', posAttr);
    geometry.setDrawRange(0, 0);
    const material = new THREE.LineBasicMaterial({
      color,
      transparent: true,
      opacity: TRAIL_OPACITY
    });
    const line = new THREE.Line(geometry, material);
    line.name = `arbitrary-pose-trail-${id}`;
    line.frustumCulled = false;
    line.visible = false;
    this.group.add(line);
    return {line, geometry, posAttr, material, pointCount: 0, visible: false, color};
  }

  private disposeTrailEntry(trail: TrailEntry): void {
    this.group.remove(trail.line);
    trail.geometry.dispose();
    trail.material.dispose();
  }

  private disposePoseMaterials(entry: OverlayEntry): void {
    for (const slot of entry.materials) {
      slot.material.dispose();
    }
    entry.materials.length = 0;
  }

  private removeEntry(id: string): boolean {
    const entry = this.entries.get(id);
    if (!entry) return false;
    this.group.remove(entry.poseGroup);
    this.disposePoseMaterials(entry);
    if (entry.trail) {
      this.disposeTrailEntry(entry.trail);
      entry.trail = null;
    }
    this.entries.delete(id);
    return true;
  }

  private applyEntryColor(entry: OverlayEntry, color: string): boolean {
    if (entry.color === color) return false;
    for (const slot of entry.materials) {
      if (!slot.tinted) continue;
      slot.material.color.set(color);
      if (slot.emissive && slot.material instanceof THREE.MeshStandardMaterial) {
        slot.material.emissive.set(color);
      }
    }
    if (entry.trail && entry.trail.color !== color) {
      entry.trail.material.color.set(color);
      entry.trail.color = color;
    }
    entry.color = color;
    return true;
  }

  private applyEntryDimmed(entry: OverlayEntry, dimmed: boolean): boolean {
    if (entry.dimmed === dimmed) return false;
    const scale = dimmed ? INVALID_OPACITY_SCALE : 1;
    for (const slot of entry.materials) {
      slot.material.opacity = slot.baseOpacity * scale;
    }
    entry.dimmed = dimmed;
    return true;
  }

  private applyEntryTransform(
      entry: OverlayEntry,
      x: number, y: number, z: number,
      roll: number, pitch: number, yaw: number): boolean {
    let dirty = false;
    if (entry.x !== x || entry.y !== y || entry.z !== z) {
      entry.poseGroup.position.set(x, y, z);
      entry.x = x;
      entry.y = y;
      entry.z = z;
      dirty = true;
    }
    if (entry.roll !== roll || entry.pitch !== pitch || entry.yaw !== yaw) {
      entry.poseGroup.rotation.set(roll, pitch, yaw, 'ZYX');
      entry.roll = roll;
      entry.pitch = pitch;
      entry.yaw = yaw;
      dirty = true;
    }
    return dirty;
  }

  private updateTrail(
      entry: OverlayEntry,
      overlay: PoseOverlayConfig,
      discovered: DiscoveredPose|undefined,
      trailSeries: Series|null|undefined,
      robotOnly: boolean): boolean {
    let dirty = false;
    if (!overlay.trail) {
      if (entry.trail) {
        this.disposeTrailEntry(entry.trail);
        entry.trail = null;
        dirty = true;
      }
      return dirty;
    }

    if (!entry.trail) {
      entry.trail = this.createTrailEntry(overlay.id, overlay.color);
      dirty = true;
    } else if (entry.trail.color !== overlay.color) {
      entry.trail.material.color.set(overlay.color);
      entry.trail.color = overlay.color;
      dirty = true;
    }

    const trail = entry.trail;
    if (!overlay.visible || overlay.frame !== 'field' || robotOnly || !discovered || !trailSeries) {
      if (trail.visible) {
        trail.line.visible = false;
        trail.visible = false;
        trail.geometry.setDrawRange(0, 0);
        trail.pointCount = 0;
        dirty = true;
      }
      return dirty;
    }

    const points = readArbitraryPoseTrail(trailSeries, discovered);
    if (points.length < 2) {
      if (trail.visible || trail.pointCount !== 0) {
        trail.line.visible = false;
        trail.visible = false;
        trail.geometry.setDrawRange(0, 0);
        trail.pointCount = 0;
        dirty = true;
      }
      return dirty;
    }

    const count = Math.min(points.length, ARBITRARY_POSE_TRAIL_MAX_POINTS);
    const zLift = discovered.z === null ? FLAT_OVERLAY_Z_LIFT_M : 0;
    const arr = trail.posAttr.array as Float32Array;
    const lastSrc = points.length - 1;
    const lastDst = count - 1;
    let bufChanged = trail.pointCount !== count;

    for (let i = 0; i < count; i++) {
      const srcIdx = points.length <= ARBITRARY_POSE_TRAIL_MAX_POINTS ?
          i :
          Math.round((i * lastSrc) / lastDst);
      const pt = points[srcIdx];
      const px = Math.fround(pt.x);
      const py = Math.fround(pt.y);
      const pz = Math.fround(pt.z + zLift);
      const off = i * 3;
      if (arr[off] !== px || arr[off + 1] !== py || arr[off + 2] !== pz) {
        arr[off] = px;
        arr[off + 1] = py;
        arr[off + 2] = pz;
        bufChanged = true;
      }
    }

    if (bufChanged) {
      trail.posAttr.needsUpdate = true;
      trail.geometry.setDrawRange(0, count);
      trail.pointCount = count;
      dirty = true;
    }
    if (!trail.visible) {
      trail.line.visible = true;
      trail.visible = true;
      dirty = true;
    }
    return dirty;
  }

  hasActiveRobotFrameOverlays(): boolean {
    for (const entry of this.entries.values()) {
      if (entry.visible && entry.frame === 'robot' && entry.hasLocalPose) {
        return true;
      }
    }
    return false;
  }

  // Re-composes active robot-frame overlays against a smoothly interpolated
  // chassis pose during `useFrame` with zero heap allocations.
  updateRobotFrameChassis(chassisPose: Pose|null): boolean {
    if (this.disposed || !chassisPose) return false;
    let dirty = false;
    for (const entry of this.entries.values()) {
      if (!entry.visible || entry.frame !== 'robot' || !entry.hasLocalPose) continue;
      const composed = composePose3d(chassisPose, entry.localPose);
      if (!composed) {
        entry.poseGroup.visible = false;
        entry.visible = false;
        dirty = true;
        continue;
      }
      if (this.applyEntryTransform(
              entry,
              composed.x, composed.y, composed.z,
              composed.roll, composed.pitch, composed.yaw)) {
        dirty = true;
      }
    }
    return dirty;
  }

  update(input: ArbitraryPosesUpdateInput): boolean {
    if (this.disposed) return false;
    let dirty = false;

    if (input.robotGeom && this.setRobotGeometry(input.robotGeom)) {
      dirty = true;
    }

    let discoveredMap: ReadonlyMap<string, DiscoveredPose>;
    if (input.discovered instanceof Map) {
      discoveredMap = input.discovered;
    } else {
      this._discoveredMap.clear();
      for (const pose of input.discovered as readonly DiscoveredPose[]) {
        this._discoveredMap.set(pose.id, pose);
      }
      discoveredMap = this._discoveredMap;
    }

    const activeIds = this._activeIds;
    activeIds.clear();

    for (const overlay of input.overlays) {
      activeIds.add(overlay.id);
      let entry = this.entries.get(overlay.id);

      if (!entry) {
        const built = this.buildPoseVisual(overlay.id, overlay.style, overlay.color);
        this.group.add(built.poseGroup);
        entry = {
          id: overlay.id,
          style: overlay.style,
          color: overlay.color,
          frame: overlay.frame,
          poseGroup: built.poseGroup,
          materials: built.materials,
          ghostRefs: built.ghostRefs,
          trail: null,
          visible: false,
          dimmed: false,
          x: NaN,
          y: NaN,
          z: NaN,
          roll: NaN,
          pitch: NaN,
          yaw: NaN,
          hasLocalPose: false,
          localPose: {x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0},
          robotGeomKey: this.robotGeomKey
        };
        this.entries.set(overlay.id, entry);
        dirty = true;
      } else if (entry.style !== overlay.style) {
        this.group.remove(entry.poseGroup);
        this.disposePoseMaterials(entry);
        const built = this.buildPoseVisual(overlay.id, overlay.style, overlay.color);
        this.group.add(built.poseGroup);
        entry.style = overlay.style;
        entry.color = overlay.color;
        entry.poseGroup = built.poseGroup;
        entry.materials = built.materials;
        entry.ghostRefs = built.ghostRefs;
        entry.visible = false;
        entry.dimmed = false;
        entry.x = NaN;
        entry.y = NaN;
        entry.z = NaN;
        entry.roll = NaN;
        entry.pitch = NaN;
        entry.yaw = NaN;
        entry.robotGeomKey = this.robotGeomKey;
        dirty = true;
      } else if (this.applyEntryColor(entry, overlay.color)) {
        dirty = true;
      }

      entry.frame = overlay.frame;

      const discovered = discoveredMap.get(overlay.id);
      const hiddenByMode = !overlay.visible || (input.robotOnly && overlay.frame !== 'robot');
      const effectiveChassis = input.robotOnly ?
          ROBOT_VIEW_ORIGIN_POSE :
          (input.chassisPose ?? null);
      const resolved = !hiddenByMode && discovered ?
          readArbitraryPose(input.snapshot, discovered, overlay.frame, effectiveChassis) :
          null;

      if (!resolved || !isFiniteResolved(
              resolved.x, resolved.y, resolved.z,
              resolved.roll, resolved.pitch, resolved.yaw)) {
        if (entry.visible) {
          entry.poseGroup.visible = false;
          entry.visible = false;
          dirty = true;
        }
        entry.hasLocalPose = false;
      } else {
        if (!entry.visible) {
          entry.poseGroup.visible = true;
          entry.visible = true;
          dirty = true;
        }
        if (this.applyEntryTransform(
                entry,
                resolved.x, resolved.y, resolved.z,
                resolved.roll, resolved.pitch, resolved.yaw)) {
          dirty = true;
        }
        if (this.applyEntryDimmed(entry, resolved.hasValidChannel && !resolved.valid)) {
          dirty = true;
        }
        if (overlay.frame === 'robot' && !input.robotOnly && discovered) {
          const local = readArbitraryPose(input.snapshot, discovered, 'field', null);
          if (local) {
            entry.localPose.x = local.x;
            entry.localPose.y = local.y;
            entry.localPose.z = local.z;
            entry.localPose.roll = local.roll;
            entry.localPose.pitch = local.pitch;
            entry.localPose.yaw = local.yaw;
            entry.hasLocalPose = true;
          } else {
            entry.hasLocalPose = false;
          }
        } else {
          entry.hasLocalPose = false;
        }
      }

      if (this.updateTrail(entry, overlay, discovered, input.trailSeries, input.robotOnly)) {
        dirty = true;
      }
    }

    for (const id of this.entries.keys()) {
      if (!activeIds.has(id) && this.removeEntry(id)) {
        dirty = true;
      }
    }

    return dirty;
  }

  dispose(): void {
    if (this.disposed) return;
    this.disposed = true;
    for (const id of Array.from(this.entries.keys())) {
      this.removeEntry(id);
    }
    this.axisShaftGeo.dispose();
    this.axisTipGeo.dispose();
    this.axesOriginGeo.dispose();
    this.axesCollarGeo.dispose();
    this.unitBoxGeo.dispose();
    this.unitBoxEdgeGeo.dispose();
    this.unitChevronGeo.dispose();
    this.markerRingGeo.dispose();
    this.markerSphereGeo.dispose();
    this.markerStemGeo.dispose();
    this.markerPointerGeo.dispose();
    this.cachedDiscovered.clear();
    this.lastDictionary = null;
  }
}

// Convenience bridge for `Pose3dSceneController`: resolves the telemetry
// dictionary (cached on the pool), fetches one batched trail series when any
// field-frame overlay enables trails, and updates the pool in place.
export function syncArbitraryPosesFromStudio(
    pool: ArbitraryPosesPool,
    source: DataSource,
    overlays: readonly PoseOverlayConfig[],
    dictionary: readonly ChannelInfo[],
    snapshot: Snapshot|null|undefined,
    chassisPose: Pose|null|undefined,
    robotOnly: boolean): boolean {
  const discovered = pool.resolveDictionary(dictionary);
  const trailChannels = collectTrailChannels(overlays, discovered, robotOnly);
  const trailSeries = trailChannels.length > 0 ?
      source.series(
          trailChannels,
          {seconds: ARBITRARY_POSE_TRAIL_SECONDS},
          source.playback.cursor_ns ?? snapshot?.timestamp_ns ?? null,
          ARBITRARY_POSE_TRAIL_MAX_POINTS) :
      null;
  return pool.update({
    overlays,
    discovered,
    snapshot,
    chassisPose,
    robotOnly,
    trailSeries
  });
}
