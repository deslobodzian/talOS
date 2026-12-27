// Articulated 6-DoF swerve robot geometry, wheel spin kinematics, normal-force
// load bar math, and 2D estimate/truth ghost builders (REQ-DEV-56).

import * as THREE from 'three';

import {
  normalForceHeightM,
  wheelSlipColor,
  type GhostKind,
  type SimSceneModule,
  type SimSceneRobot,
  type WheelContactSample,
  type WheelContactsState
} from '../../data/sim_scene';

// Hold-last-value grace window before snapping swerve modules to neutral on
// transient absent `/sim/state/wheels` telemetry during live streaming.
export const SWERVE_ABSENT_GRACE_SEC = 0.25;

// Fallback swerve geometry when `/sim/scene.json` is absent or omits `robot`.
export const DEFAULT_ROBOT_GEOM: SimSceneRobot = {
  frame_m: [0.6858, 0.6858, 0.12],
  bumper_m: [0.85, 0.85, 0.14],
  bumper_z_m: 0.10,
  wheel_radius_m: 0.0508,
  wheel_width_m: 0.038,
  modules: [
    {name: 'fl', pos_m: [0.273, 0.273, 0.0508]},
    {name: 'fr', pos_m: [0.273, -0.273, 0.0508]},
    {name: 'bl', pos_m: [-0.273, 0.273, 0.0508]},
    {name: 'br', pos_m: [-0.273, -0.273, 0.0508]}
  ]
};

// Resolves module mount locations in chassis-local coordinates: uses the scene
// definition when present, falling back to DEFAULT_ROBOT_GEOM's 4 corners when
// `/sim/state/wheels` is active without a robot scene definition.
export function resolveRobotGeometry(robot: SimSceneRobot|null): SimSceneRobot {
  if (!robot) return DEFAULT_ROBOT_GEOM;
  return {
    ...robot,
    modules: robot.modules.length > 0 ? robot.modules : DEFAULT_ROBOT_GEOM.modules
  };
}

// Integrates each wheel's visual roll angle (radians about local +Y) across a
// telemetry timestamp step `dtSec`. Clamped so timeline seeks/jumps do not spin
// uncontrollably; returns a new array of the same length as `wheels`.
export function advanceWheelSpins(
    previous: readonly number[],
    wheels: readonly WheelContactSample[],
    dtSec: number): number[] {
  const clampedDt = Number.isFinite(dtSec) ? Math.max(-0.25, Math.min(0.25, dtSec)) : 0;
  const twoPi = Math.PI * 2;
  return wheels.map((w, i) => {
    const base = previous[i] ?? 0;
    const speed = Number.isFinite(w.wheel_speed_rps) ? w.wheel_speed_rps : 0;
    const next = base + speed * twoPi * clampedDt;
    return ((next % twoPi) + twoPi) % twoPi;
  });
}

// Color for a module's vertical normal-force bar: faint coral when lifted
// (< 5 N), teal-cyan under normal contact, amber under heavy load transfer.
export function normalForceBarColor(forceN: number): string {
  if (!Number.isFinite(forceN) || forceN < 5) return '#ff778b';
  if (forceN > 240) return '#f2b84b';
  return '#48e1cf';
}

type RobotBodyMaterials = {
  bumperMat: THREE.MeshStandardMaterial;
  bumperEdgeMat: THREE.LineBasicMaterial;
  frameMat: THREE.MeshStandardMaterial;
  markerMat: THREE.MeshStandardMaterial;
};

// Updates procedural chassis body material colors/opacities in place when
// staleness toggles, avoiding full geometry/material disposal and rebuilds.
export function updateRobotBodyStale(root: THREE.Group, stale: boolean): boolean {
  const mats = root.userData.bodyMats as RobotBodyMaterials|undefined;
  if (!mats || root.userData.stale === stale) return false;
  mats.bumperMat.color.set(stale ? '#5d7485' : '#1f5a6d');
  mats.bumperMat.opacity = stale ? 0.30 : 0.78;
  mats.bumperEdgeMat.color.set(stale ? '#8497aa' : '#48e1cf');
  mats.bumperEdgeMat.opacity = stale ? 0.42 : 0.90;
  mats.frameMat.color.set(stale ? '#6b7f8f' : '#26394a');
  mats.frameMat.opacity = stale ? 0.32 : 0.82;
  mats.markerMat.color.set(stale ? '#8fa3b5' : '#48e1cf');
  mats.markerMat.opacity = stale ? 0.45 : 1;
  root.userData.stale = stale;
  return true;
}

// Builds the static structural body of the robot (open-corner perimeter bumper
// rails, elevated semi-translucent frame deck, and forward +X heading chevron)
// in chassis-local coordinates where z = 0 sits at the carpet plane. Leaving
// the bumper interior open keeps all 4 articulated swerve wheel pods, steer
// angles, spinning spokes, and slip colors clearly visible from Iso/Top/Chase.
// Dispose with `disposeFieldModel`.
export function buildRobotBodyGroup(robot: SimSceneRobot, stale: boolean): THREE.Group {
  const root = new THREE.Group();
  root.name = 'robot-body';
  const transparent = true;

  // Perimeter bumper rails (4 outer sides with open center so wheels are visible).
  const [bx, by, bz] = robot.bumper_m;
  const railThick = Math.max(0.045, Math.min(0.08, Math.min(bx, by) * 0.09));
  const bumperMat = new THREE.MeshStandardMaterial({
    color: stale ? '#5d7485' : '#1f5a6d',
    roughness: 0.6,
    metalness: 0.15,
    transparent,
    opacity: stale ? 0.30 : 0.78
  });
  const bumperEdgeMat = new THREE.LineBasicMaterial({
    color: stale ? '#8497aa' : '#48e1cf',
    transparent: true,
    opacity: stale ? 0.42 : 0.90
  });
  const fbGeo = new THREE.BoxGeometry(railThick, by, bz);
  const lrGeo = new THREE.BoxGeometry(Math.max(0.05, bx - railThick * 2), railThick, bz);
  const fbEdges = new THREE.EdgesGeometry(fbGeo);
  const lrEdges = new THREE.EdgesGeometry(lrGeo);

  const railSpecs: Array<{name: string; geo: THREE.BoxGeometry; edges: THREE.EdgesGeometry; pos: [number, number, number]}> = [
    {name: 'bumper-front', geo: fbGeo, edges: fbEdges, pos: [(bx - railThick) * 0.5, 0, robot.bumper_z_m]},
    {name: 'bumper-back', geo: fbGeo, edges: fbEdges, pos: [-(bx - railThick) * 0.5, 0, robot.bumper_z_m]},
    {name: 'bumper-left', geo: lrGeo, edges: lrEdges, pos: [0, (by - railThick) * 0.5, robot.bumper_z_m]},
    {name: 'bumper-right', geo: lrGeo, edges: lrEdges, pos: [0, -(by - railThick) * 0.5, robot.bumper_z_m]}
  ];
  for (const spec of railSpecs) {
    const rail = new THREE.Mesh(spec.geo, bumperMat);
    rail.name = spec.name;
    rail.position.set(spec.pos[0], spec.pos[1], spec.pos[2]);
    rail.add(new THREE.LineSegments(spec.edges, bumperEdgeMat));
    root.add(rail);
  }

  // Elevated translucent center deck plate recessed inside the swerve modules so
  // all 4 wheel pods remain directly observable from overhead and 3/4 angles.
  const [fx, fy, fz] = robot.frame_m;
  const deckX = Math.max(0.18, fx * 0.54);
  const deckY = Math.max(0.18, fy * 0.54);
  const deckZ = Math.max(0.03, Math.min(fz, 0.06));
  const frameZ = Math.max(robot.bumper_z_m + bz * 0.35, robot.wheel_radius_m * 2 + deckZ * 0.5 + 0.01);
  const frameGeo = new THREE.BoxGeometry(deckX, deckY, deckZ);
  const frameMat = new THREE.MeshStandardMaterial({
    color: stale ? '#6b7f8f' : '#26394a',
    roughness: 0.5,
    metalness: 0.35,
    transparent,
    opacity: stale ? 0.32 : 0.82
  });
  const frame = new THREE.Mesh(frameGeo, frameMat);
  frame.name = 'frame';
  frame.position.set(0, 0, frameZ);
  root.add(frame);

  // Forward (+X) heading marker on top of the deck so robot orientation is
  // legible in a single glance from any orbit angle.
  const markerLen = Math.max(0.14, deckX * 0.55);
  const markerGeo = new THREE.ConeGeometry(Math.max(0.055, deckY * 0.22), markerLen, 4);
  markerGeo.rotateZ(-Math.PI / 2);  // point cone tip toward +X
  const markerMat = new THREE.MeshStandardMaterial({
    color: stale ? '#8fa3b5' : '#48e1cf',
    roughness: 0.35,
    metalness: 0.1,
    transparent,
    opacity: stale ? 0.45 : 1
  });
  const marker = new THREE.Mesh(markerGeo, markerMat);
  marker.name = 'heading-marker';
  marker.position.set(deckX * 0.25, 0, frameZ + deckZ * 0.5 + 0.04);
  root.add(marker);

  root.userData.bodyMats = {bumperMat, bumperEdgeMat, frameMat, markerMat} satisfies RobotBodyMaterials;
  root.userData.stale = stale;
  return root;
}

type PoseGhostMaterials = {
  fillMat: THREE.MeshBasicMaterial;
  wireMat: THREE.LineBasicMaterial;
  arrowMat: THREE.LineBasicMaterial;
};

// Updates ghost wireframe color/name in place when switching between estimate
// and truth without disposing and recreating geometry.
export function updatePoseGhostKind(root: THREE.Group, kind: GhostKind): boolean {
  const mats = root.userData.ghostMats as PoseGhostMaterials|undefined;
  if (!mats || root.userData.kind === kind) return false;
  const color = kind === 'estimate' ? '#7aa2ff' : '#ffbd69';
  root.name = `pose-ghost-${kind}`;
  mats.fillMat.color.set(color);
  mats.wireMat.color.set(color);
  mats.arrowMat.color.set(color);
  root.userData.kind = kind;
  return true;
}

// Builds a translucent wireframe ghost for comparing 2D estimated pose against
// 6-DoF truth (or vice versa). Dispose with `disposeFieldModel`.
export function buildPoseGhostGroup(robot: SimSceneRobot, kind: GhostKind): THREE.Group {
  const root = new THREE.Group();
  root.name = `pose-ghost-${kind}`;
  const color = kind === 'estimate' ? '#7aa2ff' : '#ffbd69';
  const [bx, by, bz] = robot.bumper_m;

  const boxGeo = new THREE.BoxGeometry(bx, by, bz);
  const fillMat = new THREE.MeshBasicMaterial({
    color,
    transparent: true,
    opacity: 0.14,
    depthWrite: false
  });
  const fill = new THREE.Mesh(boxGeo, fillMat);
  fill.position.set(0, 0, robot.bumper_z_m);
  root.add(fill);

  const wireGeo = new THREE.EdgesGeometry(boxGeo);
  const wireMat = new THREE.LineBasicMaterial({
    color,
    transparent: true,
    opacity: 0.85
  });
  const wire = new THREE.LineSegments(wireGeo, wireMat);
  wire.position.set(0, 0, robot.bumper_z_m);
  root.add(wire);

  // Heading line along +X from center past the front bumper edge.
  const arrowPoints = new Float32Array([
    0, 0, robot.bumper_z_m + bz * 0.5 + 0.02,
    bx * 0.65, 0, robot.bumper_z_m + bz * 0.5 + 0.02,
    bx * 0.65, 0, robot.bumper_z_m + bz * 0.5 + 0.02,
    bx * 0.48, by * 0.16, robot.bumper_z_m + bz * 0.5 + 0.02,
    bx * 0.65, 0, robot.bumper_z_m + bz * 0.5 + 0.02,
    bx * 0.48, -by * 0.16, robot.bumper_z_m + bz * 0.5 + 0.02
  ]);
  const arrowGeo = new THREE.BufferGeometry();
  arrowGeo.setAttribute('position', new THREE.BufferAttribute(arrowPoints, 3));
  const arrowMat = new THREE.LineBasicMaterial({color, transparent: true, opacity: 0.9});
  root.add(new THREE.LineSegments(arrowGeo, arrowMat));

  root.userData.ghostMats = {fillMat, wireMat, arrowMat} satisfies PoseGhostMaterials;
  root.userData.kind = kind;
  return root;
}

export type ModuleMountInfo = SimSceneModule&{
  wheel_radius_m: number;
  wheel_width_m: number;
};

type SwerveModuleHandles = {
  steerPivot: THREE.Group;
  wheelSpinGroup: THREE.Group;
  tireMat: THREE.MeshStandardMaterial;
  spokeMat: THREE.MeshStandardMaterial;
  forceBar: THREE.Mesh;
  forceMat: THREE.MeshStandardMaterial;
  barBaseZ: number;
};

export type SwerveModulesBuildOptions = {
  // When false (a loaded robot GLB renders its own articulated swerve wheels),
  // hide the procedural tire/spoke/hub meshes to prevent double-rendering and
  // Z-fighting while keeping optional vertical normal-force bars intact.
  showWheelMeshes?: boolean;
};

// Allocates the articulated swerve module pods (steer pivot + rolling wheel
// cylinder + high-contrast spoke + upright normal-force load bar) ONCE per
// robot geometry; call `updateSwerveModulesGroup` on telemetry updates for
// zero per-frame allocation, and dispose via `disposeFieldModel`.
export function buildSwerveModulesGroup(
    robot: SimSceneRobot,
    options?: SwerveModulesBuildOptions): THREE.Group {
  const root = new THREE.Group();
  root.name = 'swerve-modules';
  const showWheelMeshes = options?.showWheelMeshes ?? true;

  const r = robot.wheel_radius_m;
  const w = robot.wheel_width_m;
  const bumperTopZ = robot.bumper_z_m + robot.bumper_m[2] * 0.5;
  const barBaseZ = Math.max(bumperTopZ + 0.03, r * 2 + 0.04);

  // Shared geometries disposed once via disposeFieldModel's deduplicating set.
  const tireGeo = new THREE.CylinderGeometry(r, r, w, 20);
  const spokeGeo = new THREE.BoxGeometry(r * 1.72, w + 0.008, Math.max(0.012, r * 0.24));
  const hubGeo = new THREE.CylinderGeometry(r * 0.35, r * 0.35, 0.025, 12);
  hubGeo.rotateX(Math.PI / 2);  // align steer post with +Z
  const forceGeo = new THREE.BoxGeometry(0.032, 0.032, 1.0);

  const handles: SwerveModuleHandles[] = [];
  for (let i = 0; i < robot.modules.length; i++) {
    const mod = robot.modules[i];
    const moduleRoot = new THREE.Group();
    moduleRoot.name = `module-${mod.name}`;
    moduleRoot.position.set(mod.pos_m[0], mod.pos_m[1], mod.pos_m[2]);

    // Steer pivot rotates around local +Z by steer_rad (CCW+).
    const steerPivot = new THREE.Group();
    steerPivot.name = `steer-${mod.name}`;
    steerPivot.visible = showWheelMeshes;

    const hubMat = new THREE.MeshStandardMaterial({
      color: '#93aec2',
      roughness: 0.45,
      metalness: 0.4,
      transparent: true,
      opacity: 0.95
    });
    const hubMesh = new THREE.Mesh(hubGeo, hubMat);
    hubMesh.position.set(0, 0, r + 0.012);
    steerPivot.add(hubMesh);

    // Wheel rolls around local +Y (positive wheel_speed_rps rolls forward +X).
    const wheelSpinGroup = new THREE.Group();
    wheelSpinGroup.name = `wheel-${mod.name}`;
    const tireMat = new THREE.MeshStandardMaterial({
      color: wheelSlipColor('neutral'),
      roughness: 0.7,
      metalness: 0.15,
      transparent: true,
      opacity: 0.98
    });
    const spokeMat = new THREE.MeshStandardMaterial({
      color: '#d9e3ee',
      roughness: 0.4,
      metalness: 0.2,
      transparent: true,
      opacity: 0.95
    });
    wheelSpinGroup.add(new THREE.Mesh(tireGeo, tireMat));
    wheelSpinGroup.add(new THREE.Mesh(spokeGeo, spokeMat));
    steerPivot.add(wheelSpinGroup);
    moduleRoot.add(steerPivot);

    // Upright normal-force vertical load bar above the module (in chassis frame).
    const forceMat = new THREE.MeshStandardMaterial({
      color: '#48e1cf',
      roughness: 0.35,
      metalness: 0.1,
      transparent: true,
      opacity: 0.88
    });
    const forceBar = new THREE.Mesh(forceGeo, forceMat);
    forceBar.name = `force-${mod.name}`;
    forceBar.visible = false;
    moduleRoot.add(forceBar);

    root.add(moduleRoot);
    handles.push({
      steerPivot,
      wheelSpinGroup,
      tireMat,
      spokeMat,
      forceBar,
      forceMat,
      barBaseZ: barBaseZ - mod.pos_m[2]
    });
  }
  root.userData.handles = handles;
  root.userData.showWheelMeshes = showWheelMeshes;
  root.userData.hasValidWheels = false;
  root.userData.absentSinceSec = null;
  return root;
}

// Toggles procedural swerve tire/spoke/hub visibility in place (leaving
// normal-force load bars unaffected) without rebuilding module geometry.
export function setSwerveWheelMeshesVisible(
    root: THREE.Group,
    visible: boolean): boolean {
  const handles = root.userData.handles as SwerveModuleHandles[]|undefined;
  if (!handles) return false;
  let changed = false;
  for (let i = 0; i < handles.length; i++) {
    if (handles[i].steerPivot.visible !== visible) {
      handles[i].steerPivot.visible = visible;
      changed = true;
    }
  }
  root.userData.showWheelMeshes = visible;
  return changed;
}

// Updates steer angles, rolling wheel spin, slip color cues, and normal-force
// bars in place with zero allocations. When `steersOverride` is provided (live
// smooth interpolation), steer pivots keep their interpolated angles while slip
// colors and normal-force bars update immediately. When `nowSec` is supplied,
// transient absent ticks hold last values for `absentGraceSec` (250 ms) before
// snapping back to neutral.
export function updateSwerveModulesGroup(
    root: THREE.Group,
    wheels: WheelContactsState,
    spins: ArrayLike<number>,
    stale: boolean,
    showForces: boolean,
    steersOverride?: ArrayLike<number>,
    nowSec?: number,
    absentGraceSec = SWERVE_ABSENT_GRACE_SEC): void {
  const handles = root.userData.handles as SwerveModuleHandles[]|undefined;
  if (!handles) return;
  if (wheels.available) {
    root.userData.hasValidWheels = true;
    root.userData.absentSinceSec = null;
  } else if (root.userData.hasValidWheels === true &&
      nowSec !== undefined && Number.isFinite(nowSec) && absentGraceSec > 0) {
    if (root.userData.absentSinceSec === null || root.userData.absentSinceSec === undefined) {
      root.userData.absentSinceSec = nowSec;
    }
    if (nowSec - (root.userData.absentSinceSec as number) < absentGraceSec) {
      return;
    }
    root.userData.hasValidWheels = false;
    root.userData.absentSinceSec = null;
  } else {
    root.userData.hasValidWheels = false;
    root.userData.absentSinceSec = null;
  }
  const opacity = stale ? 0.35 : 0.96;
  for (let i = 0; i < handles.length; i++) {
    const h = handles[i];
    const sample = wheels.available ? wheels.wheels[i] : undefined;
    if (sample) {
      h.steerPivot.rotation.z =
          steersOverride && i < steersOverride.length ? steersOverride[i] : sample.steer_rad;
      h.wheelSpinGroup.rotation.y = i < spins.length ? spins[i] : 0;
      h.tireMat.color.set(wheelSlipColor(showForces ? sample.severity : 'neutral'));
      h.tireMat.opacity = opacity;
      h.spokeMat.opacity = opacity;
      const barH = showForces ? normalForceHeightM(sample.normal_force_n) : 0;
      if (showForces && barH > 0) {
        h.forceBar.visible = true;
        h.forceBar.scale.set(1, 1, barH);
        h.forceBar.position.set(0, 0, h.barBaseZ + barH * 0.5);
        h.forceMat.color.set(normalForceBarColor(sample.normal_force_n));
        h.forceMat.opacity = stale ? 0.3 : 0.88;
      } else if (showForces && sample.normal_force_n < 5) {
        // Show a flat coral marker when a wheel lifts off the carpet.
        h.forceBar.visible = true;
        h.forceBar.scale.set(1.2, 1.2, 0.018);
        h.forceBar.position.set(0, 0, h.barBaseZ + 0.009);
        h.forceMat.color.set('#ff778b');
        h.forceMat.opacity = stale ? 0.3 : 0.92;
      } else {
        h.forceBar.visible = false;
      }
    } else {
      h.steerPivot.rotation.z = 0;
      h.wheelSpinGroup.rotation.y = 0;
      h.tireMat.color.set(wheelSlipColor('neutral'));
      h.tireMat.opacity = stale ? 0.35 : 0.72;
      h.spokeMat.opacity = stale ? 0.35 : 0.72;
      h.forceBar.visible = false;
    }
  }
}

// Fast zero-allocation per-frame update of only steer and wheel-spin angles
// during live smooth 60/120+ FPS interpolation.
export function updateSwerveModuleAngles(
    root: THREE.Group,
    steers: ArrayLike<number>,
    spins: ArrayLike<number>,
    count: number): void {
  const handles = root.userData.handles as SwerveModuleHandles[]|undefined;
  if (!handles) return;
  const n = Math.min(handles.length, count);
  for (let i = 0; i < n; i++) {
    const h = handles[i];
    h.steerPivot.rotation.z = steers[i];
    h.wheelSpinGroup.rotation.y = spins[i];
  }
}
