// Imperative 3D scene controller, uncapped rAF invalidator, smooth Chase
// camera rig, and Pose3d config parsing for Pose3dPanel (REQ-DEV-42,
// REQ-DEV-43, REQ-DEV-51, REQ-DEV-56).

import {type MutableRefObject, useCallback, useEffect, useRef} from 'react';
import {useFrame, useThree} from '@react-three/fiber';
import * as THREE from 'three';
import {OrbitControls} from 'three/examples/jsm/controls/OrbitControls.js';

import type {Pose, Snapshot} from '../../core';
import {parsePoseOverlays, type PoseOverlayConfig} from '../../data/arbitrary_poses';
import {readingClock, sampleStale} from '../../data/freshness';
import type {PiecesSnapshot} from '../../data/pieces';
import {
  readVisionVisibility, readWheelContacts, resolveViewportPoses, ViewportPoseStabilizer,
  type GhostKind, type SimSceneState, type VisionVisibilityState
} from '../../data/sim_scene';
import {useStudio, type Studio} from '../../data/studio';
import type {ChannelInfo} from '../../data/types';
import {readEgoPose3d, readWorldState} from '../../data/world_state';
import {
  serializePoseOverlaysKey, syncArbitraryPosesFromStudio, type ArbitraryPosesPool
} from './arbitrary_poses_3d';
import {Ghost2DInterpolator, Pose6DInterpolator, SwerveSmoothState} from './live_interpolator';
import {PiecesInterpolator, type PiecesMeshTargets} from './pieces_interpolator';
import {setRobotMechanismTargets, stepRobotMechanisms, type MechanismRig} from './robot_mechanisms';
import {
  cameraPresetView, robotCameraView, writeChaseCameraTarget,
  type CameraPreset, type RobotCameraPreset, type ViewportView
} from './scene_geometry';
import {updateCamerasVisibility, updateTagsVisibility} from './vision_overlay';
import type {WorldObjectsPool} from './world_objects';

export type Pose3dLayers = {
  scene: boolean;
  wheels: boolean;
  ghost: boolean;
  vision: boolean;
  world: boolean;
  worldMeta: boolean;
  mechanisms: boolean;
  autoPath: boolean;
};

export type Pose3dConfig = {
  view: ViewportView;
  camera: CameraPreset;
  robotCamera: RobotCameraPreset;
  layers: Pose3dLayers;
  poses: PoseOverlayConfig[];
};

export const defaultPose3dConfig: Pose3dConfig = {
  view: 'field',
  camera: 'iso',
  robotCamera: 'iso',
  // Camera cones, tag quads and object labels start off: they are for
  // checking vision, and drawn over the field they hide the robot.
  layers: {
    scene: true,
    wheels: true,
    ghost: true,
    vision: false,
    world: true,
    worldMeta: false,
    mechanisms: true,
    autoPath: true
  },
  poses: []
};

const asBool = (v: unknown, fallback: boolean) =>
    typeof v === 'boolean' ? v : fallback;

// Uncapped native requestAnimationFrame cadence (0 ms artificial sleep) so
// WebGL renders at full monitor refresh (60/120+ FPS) while still coalescing
// multiple telemetry pushes arriving within the same rAF frame.
export const SCENE_REDRAW_INTERVAL_MS = 0;

// Critically-damped exponential smoothing rates (1/s) for the Chase camera:
// camera boom tracks crisply behind the chassis while the look-ahead target
// leads slightly faster so the robot stays framed during sharp turns.
export const CHASE_POS_SMOOTHING = 22;
export const CHASE_TARGET_SMOOTHING = 26;
const CHASE_CONVERGE_EPSILON_SQ = 1e-6;
const CHASE_MAX_DT_S = 0.05;

const FIELD_MIN_ORBIT_M = 1;
const ROBOT_MIN_ORBIT_M = 0.4;
const ROBOT_VIEW_POSE: Pose = {x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0};

export function parsePose3dConfig(raw: unknown): Pose3dConfig {
  const obj = raw && typeof raw === 'object' && !Array.isArray(raw) ?
      raw as Record<string, unknown> :
      {};
  const layersRaw = obj.layers && typeof obj.layers === 'object' &&
          !Array.isArray(obj.layers) ?
      obj.layers as Record<string, unknown> :
      {};
  const camera: CameraPreset =
      obj.camera === 'iso' || obj.camera === 'top' || obj.camera === 'chase' ?
      obj.camera :
      defaultPose3dConfig.camera;
  const robotCamera: RobotCameraPreset =
      obj.robotCamera === 'side' || obj.robotCamera === 'front' ?
      obj.robotCamera :
      defaultPose3dConfig.robotCamera;
  return {
    view: obj.view === 'robot' ? 'robot' : defaultPose3dConfig.view,
    camera,
    robotCamera,
    layers: {
      scene: asBool(layersRaw.scene, defaultPose3dConfig.layers.scene),
      wheels: asBool(layersRaw.wheels, defaultPose3dConfig.layers.wheels),
      ghost: asBool(layersRaw.ghost, defaultPose3dConfig.layers.ghost),
      vision: asBool(layersRaw.vision, defaultPose3dConfig.layers.vision),
      world: asBool(layersRaw.world, defaultPose3dConfig.layers.world),
      worldMeta: asBool(layersRaw.worldMeta, defaultPose3dConfig.layers.worldMeta),
      mechanisms: asBool(layersRaw.mechanisms, defaultPose3dConfig.layers.mechanisms),
      autoPath: asBool(layersRaw.autoPath, defaultPose3dConfig.layers.autoPath)
    },
    poses: parsePoseOverlays(obj.poses)
  };
}

export type CoalescedInvalidator = {
  request(): void;
  requestImmediate(): void;
  dispose(): void;
};

export type StructuralSceneInput = {
  view?: ViewportView;
  layers: Pose3dLayers;
  simSceneStatus: SimSceneState['status'];
  hasSimScene: boolean;
  fieldGlbRevision: number|null;
  robotGlbRevision: number|null;
  robotVisible: boolean;
  robotStale: boolean;
  ghostKind: GhostKind|null;
  hasSlab: boolean;
  slabLengthM?: number;
  slabWidthM?: number;
  gridM: number;
  centreX: number;
  centreY: number;
  autoPathKey?: string;
  poses?: readonly PoseOverlayConfig[];
};

// Produces a compact revision key covering only structural scene visibility
// and asset state (layer toggles, GLB mount/clear, simScene status, slab/grid,
// robot/ghost presence) — excluding high-rate telemetry snapshot values.
export function structuralSceneRevision(input: StructuralSceneInput): string {
  return [
    input.view ?? 'field',
    input.layers.scene ? 1 : 0,
    input.layers.wheels ? 1 : 0,
    input.layers.ghost ? 1 : 0,
    input.layers.vision ? 1 : 0,
    input.layers.world ? 1 : 0,
    input.layers.worldMeta ? 1 : 0,
    input.layers.mechanisms ? 1 : 0,
    input.layers.autoPath ? 1 : 0,
    input.simSceneStatus,
    input.hasSimScene ? 1 : 0,
    input.fieldGlbRevision === null ? 'no-field-glb' : `field-glb:${input.fieldGlbRevision}`,
    input.robotGlbRevision === null ? 'no-robot-glb' : `robot-glb:${input.robotGlbRevision}`,
    input.robotVisible ? 1 : 0,
    input.robotStale ? 1 : 0,
    input.ghostKind ?? 'no-ghost',
    input.hasSlab ? `${input.slabLengthM ?? 0}:${input.slabWidthM ?? 0}` : 'no-slab',
    input.gridM,
    input.centreX,
    input.centreY,
    input.autoPathKey ?? '',
    serializePoseOverlaysKey(input.poses ?? [])
  ].join('|');
}

export function syncStructuralRedraw(
    previousRevision: string|null,
    nextRevision: string,
    invalidator: Pick<CoalescedInvalidator, 'requestImmediate'>): {
  revision: string;
  changed: boolean;
} {
  if (previousRevision === nextRevision) {
    return {revision: nextRevision, changed: false};
  }
  invalidator.requestImmediate();
  return {revision: nextRevision, changed: true};
}

// Coalesces high-frequency scene mutations into `invalidate()` calls.
// With the default `minIntervalMs = 0`, `request()` forwards directly to R3F's
// `invalidate()` without an extra `requestAnimationFrame` hop (which would
// otherwise halve a 60 Hz monitor to 30 Hz because R3F schedules its own rAF
// inside `invalidate()`). An explicit positive `minIntervalMs` preserves
// trailing-edge rAF pacing.
export type InvalidatorTimerHandle = ReturnType<typeof setTimeout>;
export type InvalidatorTimers = {
  schedule: (fn: () => void, delayMs: number) => InvalidatorTimerHandle;
  cancel: (handle: InvalidatorTimerHandle) => void;
};

const DEFAULT_INVALIDATOR_TIMERS: InvalidatorTimers = {
  schedule: (fn, delayMs) => setTimeout(fn, delayMs),
  cancel: handle => clearTimeout(handle)
};

export function createCoalescedInvalidator(
    invalidate: () => void,
    minIntervalMs = SCENE_REDRAW_INTERVAL_MS,
    now: () => number = () =>
        typeof performance !== 'undefined' ? performance.now() : Date.now(),
    timers: InvalidatorTimers = DEFAULT_INVALIDATOR_TIMERS): CoalescedInvalidator {
  let lastMs = -Infinity;
  let pending = false;
  let disposed = false;
  let timerId: InvalidatorTimerHandle|null = null;
  let rafId: number|null = null;

  const cancelScheduled = () => {
    if (timerId !== null) {
      timers.cancel(timerId);
      timerId = null;
    }
    if (rafId !== null && typeof cancelAnimationFrame === 'function') {
      cancelAnimationFrame(rafId);
      rafId = null;
    }
  };

  const fire = () => {
    if (disposed) return;
    pending = false;
    lastMs = now();
    invalidate();
  };

  const scheduleRaf = () => {
    if (disposed) return;
    if (typeof requestAnimationFrame === 'function') {
      rafId = requestAnimationFrame(() => {
        rafId = null;
        fire();
      });
    } else {
      timerId = timers.schedule(() => {
        timerId = null;
        fire();
      }, 0);
    }
  };

  return {
    request() {
      if (disposed) return;
      if (minIntervalMs <= 0) {
        // R3F's invalidate() is already idempotent within a frame and schedules
        // a single native rAF render pass; avoid an intermediate rAF hop.
        lastMs = now();
        invalidate();
        return;
      }
      if (pending) return;
      pending = true;
      const elapsed = now() - lastMs;
      if (elapsed >= minIntervalMs) {
        scheduleRaf();
      } else {
        timerId = timers.schedule(() => {
          timerId = null;
          scheduleRaf();
        }, Math.max(0, minIntervalMs - elapsed));
      }
    },
    requestImmediate() {
      if (disposed) return;
      cancelScheduled();
      pending = false;
      lastMs = now();
      invalidate();
    },
    dispose() {
      if (disposed) return;
      disposed = true;
      pending = false;
      cancelScheduled();
    }
  };
}

export function readChassisFromStudio(studio: Studio): {pose: Pose; stale: boolean}|null {
  const source = studio.source;
  const reading = source.chassis();
  return reading && {
    pose: reading.pose,
    stale: sampleStale(reading.sample_ns, readingClock(source.playback))
  };
}

// Whether the whole telemetry snapshot is old (or missing), whatever the pose
// says: the robot view needs no pose, but must not pass off old joints as live.
export function isSnapshotStaleInStudio(studio: Studio): boolean {
  const source = studio.source;
  return sampleStale(
      source.snapshotAtCursor()?.timestamp_ns ?? null, readingClock(source.playback));
}

export function isChannelStaleInStudio(studio: Studio, name: string): boolean {
  const source = studio.source;
  return sampleStale(
      source.channelSample(name)?.timestamp_ns ?? null,
      readingClock(source.playback));
}

function visionSignature(v: VisionVisibilityState): string {
  if (!v.available) return 'off';
  let cams = '';
  for (let i = 0; i < v.cameras.length; i++) {
    cams += `${v.cameras[i].camera_id}:${v.cameras[i].visible_tag_mask.toString(16)},`;
  }
  return `${v.camera_count}:${v.tag_count}:${v.any_visible_mask.toString(16)}:${cams}`;
}

// Advances Chase camera position and look-at target in place via frame-rate
// independent exponential smoothing (`1 - exp(-k * dt)`). Returns true while
// still converging so the demand-mode render loop stays alive, and snaps to
// the exact target returning false once within 1 mm.
export function stepChaseCamera(
    currentPos: THREE.Vector3,
    currentTarget: THREE.Vector3,
    desiredPos: THREE.Vector3,
    desiredTarget: THREE.Vector3,
    dtSec: number): boolean {
  if (currentPos.distanceToSquared(desiredPos) <= CHASE_CONVERGE_EPSILON_SQ &&
      currentTarget.distanceToSquared(desiredTarget) <= CHASE_CONVERGE_EPSILON_SQ) {
    currentPos.copy(desiredPos);
    currentTarget.copy(desiredTarget);
    return false;
  }
  const dt = Number.isFinite(dtSec) && dtSec > 0 ?
      Math.min(dtSec, CHASE_MAX_DT_S) :
      0;
  if (dt === 0) return true;

  const alphaPos = 1 - Math.exp(-CHASE_POS_SMOOTHING * dt);
  const alphaTarget = 1 - Math.exp(-CHASE_TARGET_SMOOTHING * dt);
  currentPos.lerp(desiredPos, alphaPos);
  currentTarget.lerp(desiredTarget, alphaTarget);

  if (currentPos.distanceToSquared(desiredPos) <= CHASE_CONVERGE_EPSILON_SQ &&
      currentTarget.distanceToSquared(desiredTarget) <= CHASE_CONVERGE_EPSILON_SQ) {
    currentPos.copy(desiredPos);
    currentTarget.copy(desiredTarget);
    return false;
  }
  return true;
}

export type CameraRigHandle = {
  chaseUpdate(pose: Pose|null, snap?: boolean): void;
};

// Key governing when CameraRig snaps back to a preset. In robot-only view
// (`robotPreset !== null`), field metadata changes (`centre`, `fieldSpanM`)
// must not reset the user's orbit around the robot.
export function cameraRigSnapKey(
    preset: CameraPreset,
    robotPreset: RobotCameraPreset|null,
    presetVersion: number,
    centre: [number, number],
    fieldSpanM: number): string {
  return robotPreset !== null ?
      `robot:${robotPreset}:${presetVersion}` :
      `field:${preset}:${presetVersion}:${centre[0]}:${centre[1]}:${fieldSpanM}`;
}

// Orbit navigation with camera preset switching (`Iso`, `Top`, `Chase`).
// `Chase` snaps immediately on mount/preset switch and smoothly converges via
// exponential damping inside R3F `useFrame` during live driving.
export function CameraRig({
  preset: fieldPreset,
  robotPreset = null,
  presetVersion,
  centre,
  fieldSpanM,
  getRobotPose,
  rigRef
}: {
  preset: CameraPreset;
  // Set in the robot view, where it replaces the field preset.
  robotPreset?: RobotCameraPreset|null;
  presetVersion: number;
  centre: [number, number];
  fieldSpanM: number;
  getRobotPose: () => Pose|null;
  rigRef: MutableRefObject<CameraRigHandle|null>;
}) {
  const preset: CameraPreset = robotPreset ? 'iso' : fieldPreset;
  const {camera, gl, invalidate} = useThree();
  const controlsRef = useRef<OrbitControls|null>(null);
  const suppressChangeRef = useRef(false);
  const presetRef = useRef(preset);
  const centreRef = useRef(centre);
  const fieldSpanRef = useRef(fieldSpanM);
  const getRobotPoseRef = useRef(getRobotPose);
  const chaseTargetPosRef = useRef(new THREE.Vector3());
  const chaseTargetLookRef = useRef(new THREE.Vector3());
  const chaseHasTargetRef = useRef(false);
  const chaseActiveRef = useRef(false);
  presetRef.current = preset;
  centreRef.current = centre;
  fieldSpanRef.current = fieldSpanM;
  getRobotPoseRef.current = getRobotPose;

  useEffect(() => {
    const controls = new OrbitControls(camera, gl.domElement);
    controls.maxPolarAngle = Math.PI / 2 - 0.01;
    controls.minDistance = FIELD_MIN_ORBIT_M;
    controls.maxDistance = 48;
    const redraw = () => {
      if (!suppressChangeRef.current) invalidate();
    };
    controls.addEventListener('change', redraw);
    controlsRef.current = controls;
    rigRef.current = {
      chaseUpdate(pose: Pose|null, snap = false) {
        if (presetRef.current !== 'chase' || !pose) return;
        writeChaseCameraTarget(
            pose, chaseTargetPosRef.current, chaseTargetLookRef.current);
        if (!chaseHasTargetRef.current || snap) {
          // First robot pose after mounting Chase without telemetry, or
          // deterministic snap in paused/replay mode.
          camera.position.copy(chaseTargetPosRef.current);
          controls.target.copy(chaseTargetLookRef.current);
          suppressChangeRef.current = true;
          controls.update();
          suppressChangeRef.current = false;
          chaseHasTargetRef.current = true;
          chaseActiveRef.current = false;
          return;
        }
        chaseActiveRef.current = true;
      }
    };
    return () => {
      rigRef.current = null;
      controlsRef.current = null;
      controls.removeEventListener('change', redraw);
      controls.dispose();
    };
  }, [camera, gl, invalidate, rigRef]);

  // Snap to selected preset on mount, preset click, or (in field view) field-centre change.
  const snapKey = cameraRigSnapKey(preset, robotPreset, presetVersion, centre, fieldSpanM);
  useEffect(() => {
    const controls = controlsRef.current;
    if (!controls) return;
    const robotPose = getRobotPoseRef.current();
    const view = robotPreset ?
        robotCameraView(robotPreset) :
        cameraPresetView(preset, centreRef.current, fieldSpanRef.current, robotPose);
    controls.minDistance = robotPreset ? ROBOT_MIN_ORBIT_M : FIELD_MIN_ORBIT_M;
    camera.position.set(view.position[0], view.position[1], view.position[2]);
    controls.target.set(view.target[0], view.target[1], view.target[2]);
    if (preset === 'chase' && robotPose) {
      chaseTargetPosRef.current.set(
          view.position[0], view.position[1], view.position[2]);
      chaseTargetLookRef.current.set(
          view.target[0], view.target[1], view.target[2]);
      chaseHasTargetRef.current = true;
    } else {
      chaseHasTargetRef.current = false;
    }
    chaseActiveRef.current = false;
    suppressChangeRef.current = true;
    controls.update();
    suppressChangeRef.current = false;
    invalidate();
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [snapKey, camera, invalidate]);

  useFrame((_state, delta) => {
    if (presetRef.current !== 'chase' || !chaseActiveRef.current ||
        !chaseHasTargetRef.current) {
      return;
    }
    const controls = controlsRef.current;
    if (!controls) return;
    const stillMoving = stepChaseCamera(
        camera.position,
        controls.target,
        chaseTargetPosRef.current,
        chaseTargetLookRef.current,
        delta);
    suppressChangeRef.current = true;
    controls.update();
    suppressChangeRef.current = false;
    chaseActiveRef.current = stillMoving;
    if (stillMoving) invalidate();
  });

  return null;
}

// Imperative bridge between the Studio telemetry store and Three.js scene
// objects. Updates robot pose, joint articulation, swerve modules, vision
// overlays, world objects, and game pieces directly in place with zero React
// reconciliation on telemetry ticks, coalescing `invalidate()` onto native rAF.
export function Pose3dSceneController({
  layers,
  poses: poseOverlays,
  robotOnly = false,
  structuralRevision,
  dictionary,
  poseTopic,
  mechanismRig,
  robotGroupRef,
  ghostGroupRef,
  swerveGroupRef,
  cameraFrustumsRef,
  aprilTagsRef,
  worldPoolRef,
  arbitraryPosesPoolRef,
  piecesMeshRef,
  cameraRigRef,
  syncTrigger,
  onRobotStateChange,
  onGhostKindChange
}: {
  layers: Pose3dLayers;
  poses: readonly PoseOverlayConfig[];
  robotOnly?: boolean;
  structuralRevision: string;
  dictionary: readonly ChannelInfo[];
  poseTopic: string|undefined;
  mechanismRig: MechanismRig|null;
  robotGroupRef: MutableRefObject<THREE.Group|null>;
  ghostGroupRef: MutableRefObject<THREE.Group|null>;
  swerveGroupRef: MutableRefObject<THREE.Group|null>;
  cameraFrustumsRef: MutableRefObject<THREE.Group|null>;
  aprilTagsRef: MutableRefObject<THREE.Group|null>;
  worldPoolRef: MutableRefObject<WorldObjectsPool|null>;
  arbitraryPosesPoolRef: MutableRefObject<ArbitraryPosesPool|null>;
  piecesMeshRef: MutableRefObject<PiecesMeshTargets|null>;
  cameraRigRef: MutableRefObject<CameraRigHandle|null>;
  syncTrigger: number;
  onRobotStateChange: (visible: boolean, stale: boolean) => void;
  onGhostKindChange: (kind: GhostKind|null) => void;
}) {
  const studio = useStudio();
  const {invalidate} = useThree();
  const invalidatorRef = useRef<CoalescedInvalidator|null>(null);

  const robotInterpRef = useRef<Pose6DInterpolator|null>(null);
  const ghostInterpRef = useRef<Ghost2DInterpolator|null>(null);
  const swerveSmoothRef = useRef<SwerveSmoothState|null>(null);
  const piecesInterpRef = useRef<PiecesInterpolator|null>(null);
  const poseStabilizerRef = useRef<ViewportPoseStabilizer|null>(null);
  const renderedPoseRef = useRef<Pose>({x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0});
  const layersRef = useRef(layers);
  layersRef.current = layers;
  const robotOnlyRef = useRef(robotOnly);
  robotOnlyRef.current = robotOnly;
  const mechanismRigRef = useRef(mechanismRig);
  mechanismRigRef.current = mechanismRig;

  const robotInterp = robotInterpRef.current ?? (robotInterpRef.current = new Pose6DInterpolator());
  const ghostInterp = ghostInterpRef.current ?? (ghostInterpRef.current = new Ghost2DInterpolator());
  const swerveSmooth = swerveSmoothRef.current ?? (swerveSmoothRef.current = new SwerveSmoothState());
  const piecesInterp = piecesInterpRef.current ?? (piecesInterpRef.current = new PiecesInterpolator());
  const poseStabilizer = poseStabilizerRef.current ??
      (poseStabilizerRef.current = new ViewportPoseStabilizer());

  const cacheRef = useRef({
    lastStructuralRevision: null as string|null,
    lastSnapshot: null as Snapshot|null,
    lastDictionary: null as readonly ChannelInfo[]|null,
    lastPoseTopic: undefined as string|undefined,
    lastSimChassisStale: false,
    lastEgoPoseStale: false,
    lastWorldChannelStale: false,
    lastLiveSmooth: false,
    lastRobotOnly: false,
    lastRobotGroup: null as THREE.Group|null,
    lastGhostGroup: null as THREE.Group|null,
    lastSnapshotWheelsTs: null as string|null,
    lastWheelsAvailable: false,
    lastWheelsGroup: null as THREE.Group|null,
    lastWheelsStale: false,
    lastWheelsSmooth: false,
    lastWheelsShowForces: true,
    lastMechChannels: null as Readonly<Record<string, number>>|null,
    lastMechTs: null as string|null,
    lastMechEnabled: true,
    lastMechRig: null as MechanismRig|null,
    lastMechSmooth: false,
    lastVisionSig: '',
    lastCamGroup: null as THREE.Group|null,
    lastTagGroup: null as THREE.Group|null,
    lastPieces: null as PiecesSnapshot|null,
    lastPiecesMesh: null as PiecesMeshTargets|null,
    robotVisible: false,
    robotStale: false,
    robotPoseKey: '',
    ghostVisible: false,
    ghostKind: null as GhostKind|null,
    ghostPoseKey: '',
    worldState: readWorldState(null, []),
    wheels: readWheelContacts(null),
    vision: readVisionVisibility(null)
  });

  const callbacksRef = useRef({onRobotStateChange, onGhostKindChange});
  callbacksRef.current = {onRobotStateChange, onGhostKindChange};

  useEffect(() => {
    const inv = createCoalescedInvalidator(invalidate);
    invalidatorRef.current = inv;
    return () => {
      invalidatorRef.current = null;
      inv.dispose();
    };
  }, [invalidate]);

  const applyUpdate = useCallback((immediate: boolean) => {
    const cache = cacheRef.current;
    const nowSec = (typeof performance !== 'undefined' ? performance.now() : Date.now()) / 1000;
    const isLiveSmooth = studio.playback.mode === 'LIVE_STREAMING' && !studio.recorded;
    const smoothTransitionedOff = cache.lastLiveSmooth && !isLiveSmooth;
    const snapshot = studio.source.snapshotAtCursor();
    const snapshotStale = isSnapshotStaleInStudio(studio);
    const reading = readChassisFromStudio(studio);
    const simChassisStale = isChannelStaleInStudio(studio, 'sim/state/chassis/x_m');
    const egoPose = readEgoPose3d(snapshot, dictionary, poseTopic);
    const egoPoseStale = isChannelStaleInStudio(
        studio, egoPose ? `${egoPose.owner}/state/x_m` : 'ego_pose3d/state/x_m');

    const snapshotChanged = snapshot !== cache.lastSnapshot ||
        dictionary !== cache.lastDictionary ||
        poseTopic !== cache.lastPoseTopic;
    if (snapshotChanged) {
      cache.worldState = readWorldState(snapshot, dictionary);
      cache.wheels = readWheelContacts(snapshot);
      cache.vision = readVisionVisibility(snapshot);
    }

    const worldChannelStale = isChannelStaleInStudio(
        studio,
        cache.worldState.owner ?
            `${cache.worldState.owner}/state/object_count` :
            'world/state/object_count');

    const rawPoses = resolveViewportPoses(
        reading, snapshot, dictionary, poseTopic, simChassisStale, egoPoseStale);
    const poses = poseStabilizer.stabilize(rawPoses, nowSec, isLiveSmooth);
    const validReading = robotOnly ?
        {pose: ROBOT_VIEW_POSE, stale: snapshotStale} :
        poses.primary;
    if (cache.lastRobotOnly !== robotOnly) {
      // Jump between the field pose and the origin; do not glide across.
      robotInterp.reset();
      cache.lastRobotOnly = robotOnly;
    }

    cache.lastSnapshot = snapshot;
    cache.lastDictionary = dictionary;
    cache.lastPoseTopic = poseTopic;
    cache.lastSimChassisStale = simChassisStale;
    cache.lastEgoPoseStale = egoPoseStale;
    cache.lastWorldChannelStale = worldChannelStale;

    let dirty = false;
    let structuralChanged = false;
    if (invalidatorRef.current) {
      const res = syncStructuralRedraw(
          cache.lastStructuralRevision, structuralRevision, invalidatorRef.current);
      cache.lastStructuralRevision = res.revision;
      structuralChanged = res.changed;
    } else if (structuralRevision !== cache.lastStructuralRevision) {
      cache.lastStructuralRevision = structuralRevision;
      structuralChanged = true;
    }

    // 1. Primary 6-DoF chassis pose.
    const nextRobotVisible = validReading !== null;
    const nextRobotStale = validReading?.stale === true;
    const nextRobotKey = validReading ?
        `${validReading.pose.x}:${validReading.pose.y}:${validReading.pose.z}:` +
            `${validReading.pose.roll}:${validReading.pose.pitch}:${validReading.pose.yaw}` :
        'none';
    const robotGroup = robotGroupRef.current;
    if (robotGroup && robotGroup.visible !== nextRobotVisible) {
      robotGroup.visible = nextRobotVisible;
      dirty = true;
    }
    if (!validReading) {
      robotInterp.reset();
    } else {
      const poseChanged = cache.robotPoseKey !== nextRobotKey ||
          smoothTransitionedOff ||
          (!isLiveSmooth && robotInterp.isActive());
      if (poseChanged) {
        const animating = robotInterp.setTarget(
            validReading.pose, nowSec, isLiveSmooth, robotGroup, renderedPoseRef.current);
        if (!animating) {
          cameraRigRef.current?.chaseUpdate(renderedPoseRef.current, !isLiveSmooth);
        }
        dirty = true;
      } else if (robotGroup && robotGroup !== cache.lastRobotGroup) {
        robotInterp.flush(robotGroup, renderedPoseRef.current);
        dirty = true;
      }
    }
    cache.lastRobotGroup = robotGroup;
    if (cache.robotVisible !== nextRobotVisible || cache.robotStale !== nextRobotStale) {
      cache.robotVisible = nextRobotVisible;
      cache.robotStale = nextRobotStale;
      callbacksRef.current.onRobotStateChange(nextRobotVisible, nextRobotStale);
      dirty = true;
    }
    cache.robotPoseKey = nextRobotKey;

    // 2. Pose comparison ghost (field view only; unmounted in robotOnly mode).
    const ghostGroup = ghostGroupRef.current;
    if (robotOnly && !ghostGroup) {
      if (ghostInterp.isActive()) ghostInterp.reset();
      cache.lastGhostGroup = null;
      cache.ghostVisible = false;
      cache.ghostPoseKey = '';
    } else {
      const nextGhostVisible = layers.ghost && poses.ghost !== null;
      const nextGhostKind = poses.ghost?.kind ?? null;
      const nextGhostKey = poses.ghost ?
          `${poses.ghost.pose.x}:${poses.ghost.pose.y}:${poses.ghost.pose.yaw}:${poses.ghost.kind}` :
          'none';
      if (ghostGroup && ghostGroup.visible !== nextGhostVisible) {
        ghostGroup.visible = nextGhostVisible;
        dirty = true;
      }
      if (!nextGhostVisible || !poses.ghost) {
        ghostInterp.reset();
      } else {
        const ghostChanged = cache.ghostPoseKey !== nextGhostKey ||
            smoothTransitionedOff ||
            (!isLiveSmooth && ghostInterp.isActive());
        if (ghostChanged) {
          ghostInterp.setTarget(poses.ghost.pose, nowSec, isLiveSmooth, ghostGroup);
          dirty = true;
        } else if (ghostGroup && ghostGroup !== cache.lastGhostGroup) {
          ghostInterp.flush(ghostGroup);
          dirty = true;
        }
      }
      cache.lastGhostGroup = ghostGroup;
      if (cache.ghostKind !== nextGhostKind) {
        cache.ghostKind = nextGhostKind;
        callbacksRef.current.onGhostKindChange(nextGhostKind);
        dirty = true;
      }
      cache.ghostVisible = nextGhostVisible;
      cache.ghostPoseKey = nextGhostKey;
    }

    // 3. Robot GLB mechanism articulation.
    const channels = snapshot?.channels ?? null;
    const timestampNs = snapshot?.timestamp_ns ?? null;
    const mechSmooth = isLiveSmooth && !snapshotStale;
    if (mechanismRig &&
        (mechanismRig !== cache.lastMechRig ||
         channels !== cache.lastMechChannels ||
         timestampNs !== cache.lastMechTs ||
         layers.mechanisms !== cache.lastMechEnabled ||
         mechSmooth !== cache.lastMechSmooth)) {
      setRobotMechanismTargets(
          mechanismRig, channels, timestampNs, layers.mechanisms, nowSec, mechSmooth);
      cache.lastMechRig = mechanismRig;
      cache.lastMechChannels = channels;
      cache.lastMechTs = timestampNs;
      cache.lastMechEnabled = layers.mechanisms;
      cache.lastMechSmooth = mechSmooth;
      dirty = true;
    }

    // 4. Swerve modules steer/spin/load. In robotOnly mode, update procedural
    //    wheels whenever mounted even if Field view's `layers.wheels` toggle
    //    is off, and suppress load bars / slip color cues (`showForces = !robotOnly`).
    const swerveGroup = swerveGroupRef.current;
    const showForces = !robotOnly;
    if ((robotOnly || layers.wheels) && swerveGroup) {
      const swerveSmoothActive = isLiveSmooth && !nextRobotStale;
      const wheelChanged = swerveGroup !== cache.lastWheelsGroup ||
          snapshotChanged ||
          timestampNs !== cache.lastSnapshotWheelsTs ||
          nextRobotStale !== cache.lastWheelsStale ||
          cache.wheels.available !== cache.lastWheelsAvailable ||
          swerveSmoothActive !== cache.lastWheelsSmooth ||
          showForces !== cache.lastWheelsShowForces;
      if (wheelChanged) {
        swerveSmooth.applyTelemetry(
            swerveGroup, cache.wheels, timestampNs, nextRobotStale,
            nowSec, swerveSmoothActive, undefined, showForces);
        cache.lastWheelsGroup = swerveGroup;
        cache.lastSnapshotWheelsTs = timestampNs;
        cache.lastWheelsStale = nextRobotStale;
        cache.lastWheelsAvailable = cache.wheels.available;
        cache.lastWheelsSmooth = swerveSmoothActive;
        cache.lastWheelsShowForces = showForces;
        dirty = true;
      }
    } else if (swerveSmooth.isActive()) {
      swerveSmooth.stopLive();
    }

    // 5. Vision frustums and AprilTags.
    if (layers.vision) {
      const sig = visionSignature(cache.vision);
      const camGroup = cameraFrustumsRef.current;
      const tagGroup = aprilTagsRef.current;
      if (camGroup && (sig !== cache.lastVisionSig || camGroup !== cache.lastCamGroup)) {
        updateCamerasVisibility(camGroup, cache.vision);
        cache.lastCamGroup = camGroup;
        dirty = true;
      }
      if (tagGroup && (sig !== cache.lastVisionSig || tagGroup !== cache.lastTagGroup)) {
        updateTagsVisibility(tagGroup, cache.vision);
        cache.lastTagGroup = tagGroup;
        dirty = true;
      }
      cache.lastVisionSig = sig;
    }

    // 6. Tracked `/world/state` object pool.
    const pieces = studio.recorded ? null : studio.pieces;
    const simPiecesActive = Boolean(pieces && pieces.count > 0);
    const worldPool = worldPoolRef.current;
    if (layers.world && worldPool) {
      if (smoothTransitionedOff) worldPool.resetGrace();
      const worldIsStale = cache.worldState.available &&
          (!cache.worldState.valid || worldChannelStale);
      if (worldPool.update(cache.worldState, {
            showMeta: layers.worldMeta,
            stale: worldIsStale,
            simPiecesActive,
            pieces,
            nowMs: isLiveSmooth ? nowSec * 1000 : undefined
          })) {
        dirty = true;
      }
    }

    // 7. MuJoCo game pieces instanced mesh.
    const piecesMesh = piecesMeshRef.current;
    if (piecesMesh &&
        (pieces !== cache.lastPieces ||
         piecesMesh !== cache.lastPiecesMesh ||
         smoothTransitionedOff ||
         (!isLiveSmooth && piecesInterp.isActive()))) {
      if (piecesMesh !== cache.lastPiecesMesh && pieces === cache.lastPieces && pieces !== null) {
        piecesInterp.flush(piecesMesh);
      } else {
        piecesInterp.setTarget(pieces, nowSec, isLiveSmooth, piecesMesh);
      }
      cache.lastPieces = pieces;
      cache.lastPiecesMesh = piecesMesh;
      dirty = true;
    }

    // 8. Arbitrary 2D & 3D telemetry pose overlays (Field & Robot views).
    const arbitraryPosesPool = arbitraryPosesPoolRef.current;
    if (arbitraryPosesPool) {
      const chassisPose = robotOnly ? ROBOT_VIEW_POSE : (validReading ? renderedPoseRef.current : null);
      if (syncArbitraryPosesFromStudio(
              arbitraryPosesPool, studio.source, poseOverlays, dictionary, snapshot, chassisPose, robotOnly)) {
        dirty = true;
      }
    }

    cache.lastLiveSmooth = isLiveSmooth;

    if (dirty && !structuralChanged) {
      if (immediate) invalidatorRef.current?.requestImmediate();
      else invalidatorRef.current?.request();
    }
  }, [
    studio, robotOnly, poseOverlays,
    layers.ghost, layers.mechanisms, layers.wheels, layers.vision, layers.world, layers.worldMeta,
    structuralRevision, dictionary, poseTopic, mechanismRig,
    robotGroupRef, ghostGroupRef, swerveGroupRef, cameraFrustumsRef, aprilTagsRef,
    worldPoolRef, arbitraryPosesPoolRef, piecesMeshRef, cameraRigRef,
    robotInterp, ghostInterp, swerveSmooth, piecesInterp, poseStabilizer
  ]);

  useEffect(() => {
    applyUpdate(true);
  }, [applyUpdate, syncTrigger]);

  useEffect(() => {
    return studio.subscribe(() => {
      applyUpdate(false);
    });
  }, [studio, applyUpdate]);

  // Zero-allocation 60/120+ FPS live interpolation step. Runs only while
  // active targets or spinners are moving; stops calling `invalidate()` once
  // everything converges so the demand-mode canvas sleeps at 0% GPU.
  useFrame((_state, delta) => {
    let needsMoreFrames = false;

    const robotGroup = robotGroupRef.current;
    if (robotGroup && robotGroup.visible) {
      const wasActive = robotInterp.isActive();
      if (robotInterp.step(delta, robotGroup, renderedPoseRef.current)) {
        needsMoreFrames = true;
      }
      if (wasActive) {
        cameraRigRef.current?.chaseUpdate(renderedPoseRef.current);
        if (!robotOnlyRef.current && arbitraryPosesPoolRef.current?.hasActiveRobotFrameOverlays()) {
          arbitraryPosesPoolRef.current.updateRobotFrameChassis(renderedPoseRef.current);
        }
      }
    }

    const ghostGroup = ghostGroupRef.current;
    if (ghostGroup && ghostGroup.visible) {
      if (ghostInterp.step(delta, ghostGroup)) {
        needsMoreFrames = true;
      }
    }

    const swerveGroup = swerveGroupRef.current;
    if ((robotOnlyRef.current || layersRef.current.wheels) && swerveGroup) {
      if (swerveSmooth.step(delta, swerveGroup)) {
        needsMoreFrames = true;
      }
    }

    const rig = mechanismRigRef.current;
    if (rig && layersRef.current.mechanisms) {
      if (stepRobotMechanisms(rig, delta)) {
        needsMoreFrames = true;
      }
    }

    const piecesMesh = piecesMeshRef.current;
    if (piecesMesh) {
      if (piecesInterp.step(delta, piecesMesh)) {
        needsMoreFrames = true;
      }
    }

    if (needsMoreFrames) invalidate();
  });

  return null;
}
