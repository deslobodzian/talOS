// The 3D spatial viewport (REQ-DEV-42, REQ-DEV-43, REQ-DEV-51, REQ-DEV-56):
// renders the 6-DoF chassis pose, articulated swerve modules with normal-force
// load bars and wheel slip cues (`/sim/state/wheels`), optional 2D pose
// comparison ghost, auto-loaded static field geometry (`GET /sim/scene.json`
// live or `GET /review/<id>/sim/scene.json` recorded), toggleable camera FOV
// frustums and AprilTag visibility quads (`/sim/state/vision`), user-loaded
// GLB field model, and MuJoCo game pieces.
//
// SSR-safe: under react-dom/server the WebGL Canvas is replaced by an explicit
// status placeholder while the toolbar and tabular HUD render normally.

import {
  memo,
  type MutableRefObject,
  useCallback,
  useEffect,
  useMemo,
  useRef,
  useState,
  useSyncExternalStore
} from 'react';
import {Canvas, useThree} from '@react-three/fiber';
import * as THREE from 'three';
import {OrbitControls} from 'three/examples/jsm/controls/OrbitControls.js';

import type {Pose, Snapshot} from '../../core';
import {readingClock, sampleStale} from '../../data/freshness';
import {
  useActions,
  useBridgeHttpUrl,
  useDictionary,
  useManifest,
  useRecorded,
  useSimScene
} from '../../data/hooks';
import {pieceMatrices, type PiecesSnapshot} from '../../data/pieces';
import {
  countVisibleTags,
  readVisionVisibility,
  readWheelContacts,
  resolveViewportPoses,
  type GhostKind,
  type SimSceneState,
  type VisionVisibilityState
} from '../../data/sim_scene';
import {useStudio, type Studio} from '../../data/studio';
import type {ChannelInfo, StudioActions} from '../../data/types';
import {readEgoPose3d, readWorldState} from '../../data/world_state';
import type {PanelDefinition, PanelProps} from '../types';
import {
  autoLoadBridgeFieldGlb,
  fetchFieldGlbSource,
  loadFieldModel,
  shouldRenderSimFieldScene
} from './field_model';
import {floorOf} from './floor';
import {
  bindRobotMechanisms,
  countActiveMechanisms,
  formatMechanismTooltip,
  updateRobotMechanisms,
  type MechanismRig
} from './robot_mechanisms';
import {
  autoLoadBridgeRobotGlb,
  fetchRobotGlbSource,
  loadRobotModel,
  shouldRenderProceduralRobotBody
} from './robot_model';
import {cameraPresetView, type CameraPreset} from './scene_geometry';
import {
  AprilTagsMesh,
  CameraFrustumsMesh,
  GamePiecesMesh,
  PoseGhostMesh,
  RobotBodyMesh,
  RobotGlbMesh,
  SimFieldSceneMesh,
  SwerveModulesMesh,
  WorldObjectsMesh
} from './scene_meshes';
import {
  advanceWheelSpins,
  resolveRobotGeometry,
  updateSwerveModulesGroup
} from './swerve_robot';
import {useGlbModel, type GlbModelOrigin} from './use_glb_model';
import {updateCamerasVisibility, updateTagsVisibility} from './vision_overlay';
import type {WorldObjectsPool} from './world_objects';
import './pose3d.css';

export type Pose3dLayers = {
  scene: boolean;
  wheels: boolean;
  ghost: boolean;
  vision: boolean;
  world: boolean;
  worldMeta: boolean;
  mechanisms: boolean;
};

export type Pose3dConfig = {
  camera: CameraPreset;
  layers: Pose3dLayers;
};

const defaultConfig: Pose3dConfig = {
  camera: 'iso',
  layers: {
    scene: true,
    wheels: true,
    ghost: true,
    vision: true,
    world: true,
    worldMeta: true,
    mechanisms: true
  }
};

const CAMERA_PRESETS: readonly CameraPreset[] = ['iso', 'top', 'chase'];
const asBool = (v: unknown, fallback: boolean) =>
    typeof v === 'boolean' ? v : fallback;

// Cap WebGL render and HUD reconciliation cadence (~30 Hz) so 50+ Hz telemetry
// streams coalesce cleanly onto rAF without starving the browser main thread.
const SCENE_REDRAW_INTERVAL_MS = 33;
const HUD_UPDATE_INTERVAL_MS = 33;
const CANVAS_DPR_RANGE: [number, number] = [1, 1.5];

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
      defaultConfig.camera;
  return {
    camera,
    layers: {
      scene: asBool(layersRaw.scene, defaultConfig.layers.scene),
      wheels: asBool(layersRaw.wheels, defaultConfig.layers.wheels),
      ghost: asBool(layersRaw.ghost, defaultConfig.layers.ghost),
      vision: asBool(layersRaw.vision, defaultConfig.layers.vision),
      world: asBool(layersRaw.world, defaultConfig.layers.world),
      worldMeta: asBool(layersRaw.worldMeta, defaultConfig.layers.worldMeta),
      mechanisms: asBool(layersRaw.mechanisms, defaultConfig.layers.mechanisms)
    }
  };
}

const initialViewportCamera = {
  position: [13, -12, 12] as [number, number, number],
  up: [0, 0, 1] as [number, number, number],
  fov: 48
};

const RAD_TO_DEG = 180 / Math.PI;

function fmtMeters(value: number): string {
  return value.toFixed(2);
}

function fmtSignedMeters(value: number): string {
  return (value >= 0 ? '+' : '') + value.toFixed(2);
}

function fmtDeg(rad: number): string {
  const deg = rad * RAD_TO_DEG;
  return (deg >= 0 ? '+' : '') + deg.toFixed(1);
}

export type CoalescedInvalidator = {
  request(): void;
  requestImmediate(): void;
  dispose(): void;
};

export type StructuralSceneInput = {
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
};

// Produces a compact revision key covering only structural scene visibility
// and asset state (layer toggles, GLB mount/clear, simScene status, slab/grid,
// robot/ghost presence) — excluding high-rate telemetry snapshot values.
export function structuralSceneRevision(input: StructuralSceneInput): string {
  return [
    input.layers.scene ? 1 : 0,
    input.layers.wheels ? 1 : 0,
    input.layers.ghost ? 1 : 0,
    input.layers.vision ? 1 : 0,
    input.layers.world ? 1 : 0,
    input.layers.worldMeta ? 1 : 0,
    input.layers.mechanisms ? 1 : 0,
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
    input.centreY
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

// Coalesces high-frequency scene mutations into rAF-aligned `invalidate()`
// calls bounded by `minIntervalMs` (default ~30 Hz), preserving a trailing
// redraw so the final state never gets dropped.
export function createCoalescedInvalidator(
    invalidate: () => void,
    minIntervalMs = SCENE_REDRAW_INTERVAL_MS,
    now: () => number = () =>
        typeof performance !== 'undefined' ? performance.now() : Date.now()): CoalescedInvalidator {
  let lastMs = -Infinity;
  let pending = false;
  let disposed = false;
  let timerId: ReturnType<typeof setTimeout>|null = null;
  let rafId: number|null = null;

  const cancelScheduled = () => {
    if (timerId !== null) {
      clearTimeout(timerId);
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
      timerId = setTimeout(() => {
        timerId = null;
        fire();
      }, 0);
    }
  };

  return {
    request() {
      if (disposed || pending) return;
      pending = true;
      const elapsed = now() - lastMs;
      if (elapsed >= minIntervalMs) {
        scheduleRaf();
      } else {
        timerId = setTimeout(() => {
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

function readChassisFromStudio(studio: Studio): {pose: Pose; stale: boolean}|null {
  const source = studio.source;
  const reading = source.chassis();
  return reading && {
    pose: reading.pose,
    stale: sampleStale(reading.sample_ns, readingClock(source.playback))
  };
}

function isChannelStaleInStudio(studio: Studio, name: string): boolean {
  const source = studio.source;
  return sampleStale(
      source.channelSample(name, source.playback.cursor_ns)?.timestamp_ns ?? null,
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

type CameraRigHandle = {
  chaseUpdate(pose: Pose|null): void;
};

// Orbit navigation with camera preset switching (`Iso`, `Top`, `Chase`).
function CameraRig({
  preset,
  presetVersion,
  centre,
  fieldSpanM,
  getRobotPose,
  rigRef
}: {
  preset: CameraPreset;
  presetVersion: number;
  centre: [number, number];
  fieldSpanM: number;
  getRobotPose: () => Pose|null;
  rigRef: MutableRefObject<CameraRigHandle|null>;
}) {
  const {camera, gl, invalidate} = useThree();
  const controlsRef = useRef<OrbitControls|null>(null);
  const suppressChangeRef = useRef(false);
  const presetRef = useRef(preset);
  const centreRef = useRef(centre);
  const fieldSpanRef = useRef(fieldSpanM);
  const getRobotPoseRef = useRef(getRobotPose);
  presetRef.current = preset;
  centreRef.current = centre;
  fieldSpanRef.current = fieldSpanM;
  getRobotPoseRef.current = getRobotPose;

  useEffect(() => {
    const controls = new OrbitControls(camera, gl.domElement);
    controls.maxPolarAngle = Math.PI / 2 - 0.01;
    controls.minDistance = 1;
    controls.maxDistance = 48;
    const redraw = () => {
      if (!suppressChangeRef.current) invalidate();
    };
    controls.addEventListener('change', redraw);
    controlsRef.current = controls;
    rigRef.current = {
      chaseUpdate(pose: Pose|null) {
        if (presetRef.current !== 'chase' || !pose) return;
        const view = cameraPresetView(
            'chase', centreRef.current, fieldSpanRef.current, pose);
        camera.position.set(view.position[0], view.position[1], view.position[2]);
        controls.target.set(view.target[0], view.target[1], view.target[2]);
        suppressChangeRef.current = true;
        controls.update();
        suppressChangeRef.current = false;
      }
    };
    return () => {
      rigRef.current = null;
      controlsRef.current = null;
      controls.removeEventListener('change', redraw);
      controls.dispose();
    };
  }, [camera, gl, invalidate, rigRef]);

  // Snap to selected preset on mount, preset click, or field-centre change.
  useEffect(() => {
    const controls = controlsRef.current;
    if (!controls) return;
    const view = cameraPresetView(
        preset, centre, fieldSpanM, getRobotPoseRef.current());
    camera.position.set(view.position[0], view.position[1], view.position[2]);
    controls.target.set(view.target[0], view.target[1], view.target[2]);
    suppressChangeRef.current = true;
    controls.update();
    suppressChangeRef.current = false;
    invalidate();
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [preset, presetVersion, centre[0], centre[1], fieldSpanM, camera, invalidate]);

  return null;
}

// Imperative bridge between the Studio telemetry store and Three.js scene
// objects. Updates robot pose, joint articulation, swerve modules, vision
// overlays, world objects, and game pieces directly in place with zero React
// reconciliation on telemetry ticks, and coalesces `invalidate()` at ~30 Hz.
function Pose3dSceneController({
  layers,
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
  piecesMeshRef,
  cameraRigRef,
  syncTrigger,
  onRobotStateChange,
  onGhostKindChange
}: {
  layers: Pose3dLayers;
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
  piecesMeshRef: MutableRefObject<THREE.InstancedMesh|null>;
  cameraRigRef: MutableRefObject<CameraRigHandle|null>;
  syncTrigger: number;
  onRobotStateChange: (visible: boolean, stale: boolean) => void;
  onGhostKindChange: (kind: GhostKind|null) => void;
}) {
  const studio = useStudio();
  const {invalidate} = useThree();
  const invalidatorRef = useRef<CoalescedInvalidator|null>(null);

  const spinStateRef = useRef<{lastTs: bigint|null; spins: number[]}>({
    lastTs: null,
    spins: []
  });
  const cacheRef = useRef({
    lastStructuralRevision: null as string|null,
    lastSnapshot: null as Snapshot|null,
    lastDictionary: null as readonly ChannelInfo[]|null,
    lastPoseTopic: undefined as string|undefined,
    lastSimChassisStale: false,
    lastEgoPoseStale: false,
    lastWorldChannelStale: false,
    lastSnapshotWheelsTs: null as string|null,
    lastWheelsAvailable: false,
    lastWheelsGroup: null as THREE.Group|null,
    lastWheelsStale: false,
    lastMechChannels: null as Readonly<Record<string, number>>|null,
    lastMechTs: null as string|null,
    lastMechEnabled: true,
    lastMechRig: null as MechanismRig|null,
    lastVisionSig: '',
    lastCamGroup: null as THREE.Group|null,
    lastTagGroup: null as THREE.Group|null,
    lastPieces: null as PiecesSnapshot|null,
    lastPiecesMesh: null as THREE.InstancedMesh|null,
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
    const snapshot = studio.source.snapshotAtCursor();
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

    const poses = resolveViewportPoses(
        reading, snapshot, dictionary, poseTopic, simChassisStale, egoPoseStale);
    const validReading = poses.primary;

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
    if (robotGroup) {
      if (robotGroup.visible !== nextRobotVisible) {
        robotGroup.visible = nextRobotVisible;
        dirty = true;
      }
      if (validReading && cache.robotPoseKey !== nextRobotKey) {
        robotGroup.position.set(
            validReading.pose.x, validReading.pose.y, validReading.pose.z);
        robotGroup.rotation.set(
            validReading.pose.roll, validReading.pose.pitch,
            validReading.pose.yaw, 'ZYX');
        cameraRigRef.current?.chaseUpdate(validReading.pose);
        dirty = true;
      }
    }
    if (cache.robotVisible !== nextRobotVisible || cache.robotStale !== nextRobotStale) {
      cache.robotVisible = nextRobotVisible;
      cache.robotStale = nextRobotStale;
      callbacksRef.current.onRobotStateChange(nextRobotVisible, nextRobotStale);
      dirty = true;
    }
    cache.robotPoseKey = nextRobotKey;

    // 2. Pose comparison ghost.
    const nextGhostVisible = layers.ghost && poses.ghost !== null;
    const nextGhostKind = poses.ghost?.kind ?? null;
    const nextGhostKey = poses.ghost ?
        `${poses.ghost.pose.x}:${poses.ghost.pose.y}:${poses.ghost.pose.yaw}:${poses.ghost.kind}` :
        'none';
    const ghostGroup = ghostGroupRef.current;
    if (ghostGroup) {
      if (ghostGroup.visible !== nextGhostVisible) {
        ghostGroup.visible = nextGhostVisible;
        dirty = true;
      }
      if (poses.ghost && cache.ghostPoseKey !== nextGhostKey) {
        ghostGroup.position.set(poses.ghost.pose.x, poses.ghost.pose.y, 0.002);
        ghostGroup.rotation.set(0, 0, poses.ghost.pose.yaw, 'ZYX');
        dirty = true;
      }
    }
    if (cache.ghostKind !== nextGhostKind) {
      cache.ghostKind = nextGhostKind;
      callbacksRef.current.onGhostKindChange(nextGhostKind);
      dirty = true;
    }
    cache.ghostVisible = nextGhostVisible;
    cache.ghostPoseKey = nextGhostKey;

    // 3. Robot GLB mechanism articulation.
    const channels = snapshot?.channels ?? null;
    const timestampNs = snapshot?.timestamp_ns ?? null;
    if (mechanismRig &&
        (mechanismRig !== cache.lastMechRig ||
         channels !== cache.lastMechChannels ||
         timestampNs !== cache.lastMechTs ||
         layers.mechanisms !== cache.lastMechEnabled)) {
      updateRobotMechanisms(mechanismRig, channels, timestampNs, layers.mechanisms);
      cache.lastMechRig = mechanismRig;
      cache.lastMechChannels = channels;
      cache.lastMechTs = timestampNs;
      cache.lastMechEnabled = layers.mechanisms;
      dirty = true;
    }

    // 4. Swerve modules steer/spin/load.
    const swerveGroup = swerveGroupRef.current;
    if (layers.wheels && swerveGroup) {
      const wheelChanged = swerveGroup !== cache.lastWheelsGroup ||
          snapshotChanged ||
          timestampNs !== cache.lastSnapshotWheelsTs ||
          nextRobotStale !== cache.lastWheelsStale ||
          cache.wheels.available !== cache.lastWheelsAvailable;
      if (wheelChanged) {
        let dtSec = 0;
        if (timestampNs !== null && timestampNs !== cache.lastSnapshotWheelsTs) {
          try {
            const nextTs = BigInt(timestampNs);
            if (spinStateRef.current.lastTs !== null) {
              dtSec = Number(nextTs - spinStateRef.current.lastTs) / 1e9;
            }
            spinStateRef.current.lastTs = nextTs;
          } catch {
            dtSec = 0;
          }
        }
        if (cache.wheels.available && timestampNs !== cache.lastSnapshotWheelsTs) {
          spinStateRef.current.spins = advanceWheelSpins(
              spinStateRef.current.spins, cache.wheels.wheels, dtSec);
        }
        updateSwerveModulesGroup(
            swerveGroup, cache.wheels, spinStateRef.current.spins,
            nextRobotStale, cache.wheels.available);
        cache.lastWheelsGroup = swerveGroup;
        cache.lastSnapshotWheelsTs = timestampNs;
        cache.lastWheelsStale = nextRobotStale;
        cache.lastWheelsAvailable = cache.wheels.available;
        dirty = true;
      }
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
    const worldPool = worldPoolRef.current;
    if (layers.world && worldPool) {
      const worldIsStale = cache.worldState.available &&
          (!cache.worldState.valid || worldChannelStale);
      if (worldPool.update(cache.worldState, {
            showMeta: layers.worldMeta,
            stale: worldIsStale
          })) {
        dirty = true;
      }
    }

    // 7. MuJoCo game pieces instanced mesh.
    const pieces = studio.recorded ? null : studio.pieces;
    const piecesMesh = piecesMeshRef.current;
    if (piecesMesh &&
        (pieces !== cache.lastPieces || piecesMesh !== cache.lastPiecesMesh)) {
      piecesMesh.count = pieces ?
          pieceMatrices(pieces, piecesMesh.instanceMatrix.array as Float32Array) :
          0;
      piecesMesh.instanceMatrix.needsUpdate = true;
      cache.lastPieces = pieces;
      cache.lastPiecesMesh = piecesMesh;
      dirty = true;
    }

    if (dirty && !structuralChanged) {
      if (immediate) invalidatorRef.current?.requestImmediate();
      else invalidatorRef.current?.request();
    }
  }, [
    studio,
    layers.ghost,
    layers.mechanisms,
    layers.wheels,
    layers.vision,
    layers.world,
    layers.worldMeta,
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
    piecesMeshRef,
    cameraRigRef
  ]);

  useEffect(() => {
    applyUpdate(true);
  }, [applyUpdate, syncTrigger]);

  useEffect(() => {
    return studio.subscribe(() => {
      applyUpdate(false);
    });
  }, [studio, applyUpdate]);

  return null;
}

function sceneStatusSummary(simScene: SimSceneState, connection: string): {
  label: string;
  tone: 'ok'|'warn'|'error'|'muted';
  canRetry: boolean;
} {
  if (simScene.status === 'ready' && simScene.scene) {
    const s = simScene.scene;
    return {
      label: `Scene ${s.field.geoms.length}g · ${s.cameras.length}c · ${s.tags.length}t`,
      tone: 'ok',
      canRetry: false
    };
  }
  if (simScene.status === 'loading') {
    return {label: 'Loading sim scene…', tone: 'muted', canRetry: false};
  }
  if (simScene.status === 'too_large') {
    return {
      label: simScene.error || 'Sim scene > 256 KiB (413)',
      tone: 'error',
      canRetry: true
    };
  }
  if (simScene.status === 'error') {
    return {
      label: simScene.error || 'Sim scene error',
      tone: 'error',
      canRetry: true
    };
  }
  if (simScene.status === 'absent') {
    return {
      label: 'No sim scene (404)',
      tone: 'warn',
      canRetry: connection === 'live' || connection === 'replay'
    };
  }
  if (connection === 'idle') {
    return {label: 'Disconnected · no scene', tone: 'muted', canRetry: false};
  }
  if (connection === 'connecting') {
    return {label: 'Connecting…', tone: 'muted', canRetry: false};
  }
  if (connection === 'error') {
    return {label: 'Link error · no scene', tone: 'error', canRetry: false};
  }
  return {label: 'No sim scene', tone: 'muted', canRetry: false};
}

type HudViewState = {
  poseAvailable: boolean;
  xyzText: string;
  rpyText: string;
  isStale: boolean;
  deltaText: string|null;
  deltaHigh: boolean;
  slipText: string|null;
  slipTone: 'normal'|'warn'|'error';
  minLoadText: string|null;
  wheelLifted: boolean;
  tagsText: string|null;
  worldAvailable: boolean;
  worldCount: number;
  worldIsStale: boolean;
  mechTotal: number;
  mechActive: number;
  mechEnabled: boolean;
  mechanismTooltip: string;
};

function readHudViewState(
    studio: Studio,
    simScene: SimSceneState,
    dictionary: readonly ChannelInfo[],
    poseTopic: string|undefined,
    mechanismRig: MechanismRig|null,
    mechanismsEnabled: boolean): HudViewState {
  const snapshot = studio.source.snapshotAtCursor();
  const reading = readChassisFromStudio(studio);
  const simChassisStale = isChannelStaleInStudio(studio, 'sim/state/chassis/x_m');
  const egoPose = readEgoPose3d(snapshot, dictionary, poseTopic);
  const egoPoseStale = isChannelStaleInStudio(
      studio, egoPose ? `${egoPose.owner}/state/x_m` : 'ego_pose3d/state/x_m');
  const poses = resolveViewportPoses(
      reading, snapshot, dictionary, poseTopic, simChassisStale, egoPoseStale);
  const validReading = poses.primary;
  const isStale = validReading?.stale === true;

  const worldState = readWorldState(snapshot, dictionary);
  const worldChannelStale = isChannelStaleInStudio(
      studio,
      worldState.owner ? `${worldState.owner}/state/object_count` : 'world/state/object_count');
  const worldIsStale = worldState.available && (!worldState.valid || worldChannelStale);

  const wheels = readWheelContacts(snapshot);
  const vision = readVisionVisibility(snapshot);
  const visibleTags = simScene.scene ? countVisibleTags(vision, simScene.scene.tags) : 0;

  let maxWheelSlip = 0;
  let minWheelLoadN: number|null = null;
  if (wheels.available && wheels.wheels.length > 0) {
    let minLoad = Infinity;
    for (const w of wheels.wheels) {
      maxWheelSlip = Math.max(maxWheelSlip, Math.abs(w.slip_mps));
      minLoad = Math.min(minLoad, w.normal_force_n);
    }
    if (Number.isFinite(minLoad)) minWheelLoadN = minLoad;
  }

  const deltaHigh = !isStale && poses.delta !== null &&
      (poses.delta.position_m >= 0.25 || Math.abs(poses.delta.heading_deg) >= 5);
  const slipWarn = !isStale && wheels.available && maxWheelSlip >= 0.25;
  const slipSevere = !isStale && wheels.available && maxWheelSlip >= 0.75;
  const wheelLifted = !isStale && minWheelLoadN !== null && minWheelLoadN < 5;

  const mechanismSummary = countActiveMechanisms(mechanismRig, snapshot?.channels ?? null);
  const mechanismTooltip = formatMechanismTooltip(
      mechanismRig, snapshot?.channels ?? null, mechanismsEnabled);

  return {
    poseAvailable: validReading !== null,
    xyzText: validReading ?
        `${fmtMeters(validReading.pose.x)}, ${fmtMeters(validReading.pose.y)}, ${fmtSignedMeters(validReading.pose.z)} m` :
        '',
    rpyText: validReading ?
        `${fmtDeg(validReading.pose.roll)}° / ${fmtDeg(validReading.pose.pitch)}° / ${fmtDeg(validReading.pose.yaw)}°` :
        '',
    isStale,
    deltaText: poses.delta ?
        `${fmtMeters(poses.delta.position_m)} m · ${poses.delta.heading_deg >= 0 ? '+' : ''}${poses.delta.heading_deg.toFixed(1)}°` :
        null,
    deltaHigh,
    slipText: wheels.available ? `${maxWheelSlip.toFixed(2)} m/s` : null,
    slipTone: slipSevere ? 'error' : slipWarn ? 'warn' : 'normal',
    minLoadText: minWheelLoadN !== null ? `${Math.round(minWheelLoadN)} N` : null,
    wheelLifted,
    tagsText: simScene.scene && simScene.scene.tags.length > 0 ?
        (vision.available ?
            `${visibleTags}/${simScene.scene.tags.length}` :
            `—/${simScene.scene.tags.length}`) :
        null,
    worldAvailable: worldState.available,
    worldCount: worldState.objects.length,
    worldIsStale,
    mechTotal: mechanismSummary.total,
    mechActive: mechanismSummary.active,
    mechEnabled: mechanismsEnabled,
    mechanismTooltip
  };
}

function hudViewEqual(a: HudViewState, b: HudViewState): boolean {
  return a.poseAvailable === b.poseAvailable &&
      a.xyzText === b.xyzText &&
      a.rpyText === b.rpyText &&
      a.isStale === b.isStale &&
      a.deltaText === b.deltaText &&
      a.deltaHigh === b.deltaHigh &&
      a.slipText === b.slipText &&
      a.slipTone === b.slipTone &&
      a.minLoadText === b.minLoadText &&
      a.wheelLifted === b.wheelLifted &&
      a.tagsText === b.tagsText &&
      a.worldAvailable === b.worldAvailable &&
      a.worldCount === b.worldCount &&
      a.worldIsStale === b.worldIsStale &&
      a.mechTotal === b.mechTotal &&
      a.mechActive === b.mechActive &&
      a.mechEnabled === b.mechEnabled &&
      a.mechanismTooltip === b.mechanismTooltip;
}

const Pose3dHud = memo(function Pose3dHud({
  simScene,
  dictionary,
  poseTopic,
  mechanismRig,
  mechanismsEnabled,
  connection,
  reloadSimScene
}: {
  simScene: SimSceneState;
  dictionary: readonly ChannelInfo[];
  poseTopic: string|undefined;
  mechanismRig: MechanismRig|null;
  mechanismsEnabled: boolean;
  connection: string;
  reloadSimScene: StudioActions['reloadSimScene'];
}) {
  const studio = useStudio();
  const isBrowser = typeof window !== 'undefined';
  const [hudState, setHudState] = useState<HudViewState>(() =>
      readHudViewState(
          studio, simScene, dictionary, poseTopic, mechanismRig, mechanismsEnabled));

  useEffect(() => {
    if (!isBrowser) return;
    let lastUpdateMs = 0;
    let timerId: ReturnType<typeof setTimeout>|null = null;

    const refresh = () => {
      lastUpdateMs = performance.now();
      const next = readHudViewState(
          studio, simScene, dictionary, poseTopic, mechanismRig, mechanismsEnabled);
      setHudState(prev => hudViewEqual(prev, next) ? prev : next);
    };

    refresh();

    const unsub = studio.subscribe(() => {
      const elapsed = performance.now() - lastUpdateMs;
      if (elapsed >= HUD_UPDATE_INTERVAL_MS) {
        if (timerId !== null) {
          clearTimeout(timerId);
          timerId = null;
        }
        refresh();
      } else if (timerId === null) {
        timerId = setTimeout(() => {
          timerId = null;
          refresh();
        }, Math.max(0, HUD_UPDATE_INTERVAL_MS - elapsed));
      }
    });

    return () => {
      unsub();
      if (timerId !== null) clearTimeout(timerId);
    };
  }, [isBrowser, studio, simScene, dictionary, poseTopic, mechanismRig, mechanismsEnabled]);

  const hud = isBrowser ?
      hudState :
      readHudViewState(
          studio, simScene, dictionary, poseTopic, mechanismRig, mechanismsEnabled);
  const sceneSummary = sceneStatusSummary(simScene, connection);

  return <div className="pose3d-hud" aria-label="3D viewport telemetry readout">
    <div className="pose3d-metrics">
      {hud.poseAvailable ? <>
        <span className={`pose3d-reading${hud.isStale ? ' stale' : ''}`}>
          <span className="pose3d-label">XYZ</span>
          <span className="pose3d-val">{hud.xyzText}</span>
        </span>
        <span className={`pose3d-reading${hud.isStale ? ' stale' : ''}`}>
          <span className="pose3d-label">RPY</span>
          <span className="pose3d-val">{hud.rpyText}</span>
        </span>
      </> : <span className="pose3d-status warn" role="status">Pose unavailable</span>}

      {hud.isStale &&
          <span className="pose3d-status text-warn" role="status">Pose STALE</span>}

      {hud.deltaText !== null && <span
          className={`pose3d-reading${hud.isStale ? ' stale' : hud.deltaHigh ? ' warn' : ''}`}>
        <span className="pose3d-label">ΔEst</span>
        <span className="pose3d-val">{hud.deltaText}</span>
      </span>}

      {hud.slipText !== null && <span
          className={`pose3d-reading${hud.isStale ? ' stale' :
              hud.slipTone === 'error' ? ' error' :
              hud.slipTone === 'warn' ? ' warn' : ''}`}>
        <span className="pose3d-label">Slip</span>
        <span className="pose3d-val">{hud.slipText}</span>
      </span>}

      {hud.minLoadText !== null && <span
          className={`pose3d-reading${hud.isStale ? ' stale' : hud.wheelLifted ? ' error' : ''}`}>
        <span className="pose3d-label">Min Load</span>
        <span className="pose3d-val">{hud.minLoadText}</span>
      </span>}

      {hud.tagsText !== null && <span
          className={`pose3d-reading${hud.isStale ? ' stale' : ''}`}>
        <span className="pose3d-label">Tags</span>
        <span className="pose3d-val">{hud.tagsText}</span>
      </span>}

      {hud.worldAvailable && <span
          className={`pill pose3d-world-pill${hud.worldIsStale ? ' stale' : ''}`}
          data-tone={hud.worldIsStale ? 'warn' : 'good'}
          role="status">
        World: {hud.worldCount} tracked{hud.worldIsStale ? ' · stale' : ''}
      </span>}

      {hud.mechTotal > 0 && <span
          className={`pose3d-reading${hud.isStale ? ' stale' : ''}`}
          title={hud.mechanismTooltip}>
        <span className="pose3d-label">Mech</span>
        <span className="pose3d-val">
          {hud.mechEnabled ?
              `${hud.mechActive}/${hud.mechTotal}` :
              `OFF (${hud.mechTotal})`}
        </span>
      </span>}
    </div>

    <div className="pose3d-meta">
      <span className="pose3d-frame-tag">Z UP · M</span>
      <span
          className={`pose3d-status ${sceneSummary.tone}`}
          role={sceneSummary.tone === 'error' ? 'alert' : 'status'}>
        {sceneSummary.label}
      </span>
      {sceneSummary.canRetry && reloadSimScene && <button
          type="button"
          className="pose3d-retry-btn"
          onClick={() => reloadSimScene()}>
        Retry scene
      </button>}
    </div>
  </div>;
});

type GlbControlSlice = {
  model: THREE.Group|null;
  origin: GlbModelOrigin;
  bridgeUrl: string|null;
  clear: () => void;
  reloadBridge: () => Promise<void>;
  loadFile: (file: File) => Promise<void>;
};

const Pose3dToolbar = memo(function Pose3dToolbar({
  config,
  isBrowser,
  fieldGlb,
  robotGlb,
  onSetCameraPreset,
  onToggleLayer
}: {
  config: Pose3dConfig;
  isBrowser: boolean;
  fieldGlb: GlbControlSlice;
  robotGlb: GlbControlSlice;
  onSetCameraPreset: (camera: CameraPreset) => void;
  onToggleLayer: (key: keyof Pose3dLayers) => void;
}) {
  return <div className="panel-topbar pose3d-toolbar" role="toolbar" aria-label="3D viewport controls">
    <div className="pose3d-group pose3d-segmented" role="group" aria-label="Camera preset">
      {CAMERA_PRESETS.map(preset => (
        <button
            key={preset}
            type="button"
            className={`pose3d-btn${config.camera === preset ? ' active' : ''}`}
            aria-pressed={config.camera === preset}
            onClick={() => onSetCameraPreset(preset)}>
          {preset === 'iso' ? 'Iso' : preset === 'top' ? 'Top' : 'Chase'}
        </button>
      ))}
    </div>

    <span className="pose3d-divider" aria-hidden="true"/>

    <div className="pose3d-group" role="group" aria-label="Viewport layers">
      <button
          type="button"
          className={`pose3d-btn pose3d-toggle${config.layers.scene ? ' active' : ''}`}
          aria-pressed={config.layers.scene}
          onClick={() => onToggleLayer('scene')}>
        <span className="pose3d-indicator" aria-hidden="true"/>
        Field Scene
      </button>
      <button
          type="button"
          className={`pose3d-btn pose3d-toggle${config.layers.wheels ? ' active' : ''}`}
          aria-pressed={config.layers.wheels}
          onClick={() => onToggleLayer('wheels')}>
        <span className="pose3d-indicator" aria-hidden="true"/>
        Wheels
      </button>
      <button
          type="button"
          className={`pose3d-btn pose3d-toggle${config.layers.ghost ? ' active' : ''}`}
          aria-pressed={config.layers.ghost}
          onClick={() => onToggleLayer('ghost')}>
        <span className="pose3d-indicator" aria-hidden="true"/>
        Est. Ghost
      </button>
      <button
          type="button"
          className={`pose3d-btn pose3d-toggle${config.layers.vision ? ' active' : ''}`}
          aria-pressed={config.layers.vision}
          onClick={() => onToggleLayer('vision')}>
        <span className="pose3d-indicator" aria-hidden="true"/>
        FOV &amp; Tags
      </button>
      <button
          type="button"
          className={`pose3d-btn pose3d-toggle${config.layers.world ? ' active' : ''}`}
          aria-pressed={config.layers.world}
          onClick={() => onToggleLayer('world')}>
        <span className="pose3d-indicator" aria-hidden="true"/>
        World
      </button>
      <button
          type="button"
          className={`pose3d-btn pose3d-toggle${config.layers.worldMeta ? ' active' : ''}`}
          aria-pressed={config.layers.worldMeta}
          onClick={() => onToggleLayer('worldMeta')}>
        <span className="pose3d-indicator" aria-hidden="true"/>
        IDs &amp; Vel
      </button>
      <button
          type="button"
          className={`pose3d-btn pose3d-toggle${config.layers.mechanisms ? ' active' : ''}`}
          aria-pressed={config.layers.mechanisms}
          onClick={() => onToggleLayer('mechanisms')}>
        <span className="pose3d-indicator" aria-hidden="true"/>
        Mechanisms
      </button>
    </div>

    {isBrowser && <div className="pose3d-group pose3d-glb-group">
      <div className="pose3d-group" role="group" aria-label="Field 3D model">
        {fieldGlb.model && <span
            className="pill"
            data-tone="good"
            title={fieldGlb.origin === 'bridge' ?
                'Auto-loaded bridge field model' :
                'Local field GLB loaded'}>
          Field GLB
        </span>}
        {fieldGlb.model && <button
            type="button"
            className="pose3d-btn"
            onClick={fieldGlb.clear}>
          Clear field
        </button>}
        {fieldGlb.bridgeUrl && (!fieldGlb.model || fieldGlb.origin === 'file') && <button
            type="button"
            className="pose3d-btn"
            onClick={() => { void fieldGlb.reloadBridge(); }}>
          Reload field
        </button>}
        <label className="pose3d-btn pose3d-file-btn">
          Load field GLB
          <input
              className="pose3d-sr-only"
              aria-label="Load self-contained field model in meters, glTF Y-up"
              type="file"
              accept=".glb"
              onChange={(e) => {
                const f = e.currentTarget.files?.[0];
                e.currentTarget.value = '';
                if (f) void fieldGlb.loadFile(f);
              }}/>
        </label>
      </div>

      <span className="pose3d-divider" aria-hidden="true"/>

      <div className="pose3d-group" role="group" aria-label="Robot 3D model">
        {robotGlb.model && <span
            className="pill"
            data-tone="good"
            title={robotGlb.origin === 'bridge' ?
                'Auto-loaded bridge robot model' :
                'Local robot GLB loaded'}>
          Robot GLB
        </span>}
        {robotGlb.model && <button
            type="button"
            className="pose3d-btn"
            onClick={robotGlb.clear}>
          Clear robot
        </button>}
        {robotGlb.bridgeUrl && (!robotGlb.model || robotGlb.origin === 'file') && <button
            type="button"
            className="pose3d-btn"
            onClick={() => { void robotGlb.reloadBridge(); }}>
          Reload robot
        </button>}
        <label className="pose3d-btn pose3d-file-btn">
          Load robot GLB
          <input
              className="pose3d-sr-only"
              aria-label="Load self-contained robot model in meters, glTF Y-up"
              type="file"
              accept=".glb"
              onChange={(e) => {
                const f = e.currentTarget.files?.[0];
                e.currentTarget.value = '';
                if (f) void robotGlb.loadFile(f);
              }}/>
        </label>
      </div>
    </div>}
  </div>;
});

function Pose3dPanel({config: rawConfig, setConfig}: PanelProps<Pose3dConfig>) {
  const config = useMemo(() => parsePose3dConfig(rawConfig), [rawConfig]);
  const studio = useStudio();
  const dictionary = useDictionary();
  const recorded = useRecorded();
  const actions = useActions();
  const bridgeHttpUrl = useBridgeHttpUrl();
  const {manifest} = useManifest();
  const simScene = useSimScene();
  const connection = useSyncExternalStore(
      studio.subscribe,
      () => studio.source.playback.connection,
      () => studio.source.playback.connection);

  // REQ-DEV-51: floor slab comes strictly from [field] in robot.toml; with no
  // [field], show only the metric grid and origin axes (plus any scene geoms).
  const {slab, grid_m: gridM, centre} = floorOf(manifest?.field ?? null);
  const robotGeom = useMemo(
      () => resolveRobotGeometry(simScene.scene?.robot ?? null),
      [simScene.scene?.robot]);

  const [presetVersion, setPresetVersion] = useState(0);
  const [robotState, setRobotState] = useState<{visible: boolean; stale: boolean}>({
    visible: false,
    stale: false
  });
  const [ghostKind, setGhostKind] = useState<GhostKind|null>(null);
  const [syncTrigger, setSyncTrigger] = useState(0);
  const isBrowser = typeof window !== 'undefined';

  const robotGroupRef = useRef<THREE.Group|null>(null);
  const ghostGroupRef = useRef<THREE.Group|null>(null);
  const swerveGroupRef = useRef<THREE.Group|null>(null);
  const cameraFrustumsRef = useRef<THREE.Group|null>(null);
  const aprilTagsRef = useRef<THREE.Group|null>(null);
  const worldPoolRef = useRef<WorldObjectsPool|null>(null);
  const piecesMeshRef = useRef<THREE.InstancedMesh|null>(null);
  const cameraRigRef = useRef<CameraRigHandle|null>(null);

  // Auto-load bridge-configured field and robot `.glb` models once per live
  // bridge URL when advertised by `/api/capabilities` (REQ-DEV-42, REQ-DEV-56).
  const fieldGlb = useGlbModel({
    isBrowser,
    bridgeHttpUrl,
    parse: loadFieldModel,
    autoLoad: autoLoadBridgeFieldGlb,
    fetchSource: fetchFieldGlbSource,
    errorMessage: 'Could not load model'
  });
  const robotGlb = useGlbModel({
    isBrowser,
    bridgeHttpUrl,
    parse: loadRobotModel,
    autoLoad: autoLoadBridgeRobotGlb,
    fetchSource: fetchRobotGlbSource,
    errorMessage: 'Could not load robot model'
  });
  const mechanismRig = useMemo(
      () => robotGlb.model ? bindRobotMechanisms(robotGlb.model) : null,
      [robotGlb.model]);
  const glbError = [fieldGlb.error, robotGlb.error].filter(Boolean).join(' · ');

  const setCameraPreset = useCallback((camera: CameraPreset) => {
    setConfig({...config, camera});
    setPresetVersion(v => v + 1);
  }, [config, setConfig]);

  const toggleLayer = useCallback((key: keyof Pose3dLayers) => {
    setConfig({
      ...config,
      layers: {...config.layers, [key]: !config.layers[key]}
    });
  }, [config, setConfig]);

  const bumpSync = useCallback(() => {
    setSyncTrigger(v => v + 1);
  }, []);

  const handleRobotStateChange = useCallback((visible: boolean, stale: boolean) => {
    setRobotState(prev =>
        prev.visible === visible && prev.stale === stale ? prev : {visible, stale});
  }, []);

  const handleGhostKindChange = useCallback((kind: GhostKind|null) => {
    setGhostKind(prev => prev === kind ? prev : kind);
  }, []);

  const getRobotPose = useCallback(() => {
    const snapshot = studio.source.snapshotAtCursor();
    const reading = readChassisFromStudio(studio);
    const simChassisStale = isChannelStaleInStudio(studio, 'sim/state/chassis/x_m');
    const egoPose = readEgoPose3d(snapshot, dictionary, recorded?.bounds.pose_topic);
    const egoPoseStale = isChannelStaleInStudio(
        studio, egoPose ? `${egoPose.owner}/state/x_m` : 'ego_pose3d/state/x_m');
    return resolveViewportPoses(
        reading, snapshot, dictionary, recorded?.bounds.pose_topic,
        simChassisStale, egoPoseStale).primary?.pose ?? null;
  }, [studio, dictionary, recorded?.bounds.pose_topic]);

  const fieldGlbSlice = useMemo<GlbControlSlice>(() => ({
    model: fieldGlb.model,
    origin: fieldGlb.origin,
    bridgeUrl: fieldGlb.bridgeUrl,
    clear: fieldGlb.clear,
    reloadBridge: fieldGlb.reloadBridge,
    loadFile: fieldGlb.loadFile
  }), [fieldGlb.model, fieldGlb.origin, fieldGlb.bridgeUrl, fieldGlb.clear,
       fieldGlb.reloadBridge, fieldGlb.loadFile]);

  const robotGlbSlice = useMemo<GlbControlSlice>(() => ({
    model: robotGlb.model,
    origin: robotGlb.origin,
    bridgeUrl: robotGlb.bridgeUrl,
    clear: robotGlb.clear,
    reloadBridge: robotGlb.reloadBridge,
    loadFile: robotGlb.loadFile
  }), [robotGlb.model, robotGlb.origin, robotGlb.bridgeUrl, robotGlb.clear,
       robotGlb.reloadBridge, robotGlb.loadFile]);

  const poseTopic = recorded?.bounds.pose_topic;

  const structuralRevision = useMemo(() => structuralSceneRevision({
    layers: config.layers,
    simSceneStatus: simScene.status,
    hasSimScene: Boolean(simScene.scene),
    fieldGlbRevision: fieldGlb.model ? fieldGlb.revision : null,
    robotGlbRevision: robotGlb.model ? robotGlb.revision : null,
    robotVisible: robotState.visible,
    robotStale: robotState.stale,
    ghostKind,
    hasSlab: Boolean(slab),
    slabLengthM: slab?.length_m,
    slabWidthM: slab?.width_m,
    gridM,
    centreX: centre[0],
    centreY: centre[1]
  }), [
    config.layers,
    simScene.status,
    simScene.scene,
    fieldGlb.model,
    fieldGlb.revision,
    robotGlb.model,
    robotGlb.revision,
    robotState.visible,
    robotState.stale,
    ghostKind,
    slab,
    gridM,
    centre
  ]);

  return <section className="pose3d-root" aria-label="3D spatial viewport">
    <Pose3dToolbar
        config={config}
        isBrowser={isBrowser}
        fieldGlb={fieldGlbSlice}
        robotGlb={robotGlbSlice}
        onSetCameraPreset={setCameraPreset}
        onToggleLayer={toggleLayer}/>

    <div className="spatial">
      {isBrowser ?
           <Canvas
               camera={initialViewportCamera}
               dpr={CANVAS_DPR_RANGE}
               frameloop="demand">
             <CameraRig
                 preset={config.camera}
                 presetVersion={presetVersion}
                 centre={centre}
                 fieldSpanM={gridM}
                 getRobotPose={getRobotPose}
                 rigRef={cameraRigRef}/>
             <ambientLight intensity={1.35}/>
             <directionalLight position={[6, -4, 14]} intensity={1.85}/>
             <directionalLight position={[-6, 10, 8]} intensity={0.65}/>
             {slab && <mesh position={[centre[0], centre[1], -0.04]}>
               <boxGeometry args={[slab.length_m, slab.width_m, 0.08]}/>
               <meshStandardMaterial color="#152634" roughness={0.9}/>
             </mesh>}
             <gridHelper args={[gridM, gridM, '#466173', '#233644']}
                         rotation={[Math.PI / 2, 0, 0]}
                         position={[centre[0], centre[1], 0.001]}/>
             {!slab && <axesHelper args={[1]}/>}
             {shouldRenderSimFieldScene(
                  config.layers.scene, Boolean(simScene.scene), Boolean(fieldGlb.model)) &&
                 simScene.scene &&
                 <SimFieldSceneMesh field={simScene.scene.field}/>}
             {config.layers.vision && simScene.scene &&
                 <AprilTagsMesh
                     tags={simScene.scene.tags}
                     groupRef={aprilTagsRef}
                     onGroupChange={bumpSync}
                     managed/>}
             {fieldGlb.model && <primitive object={fieldGlb.model}/>}
             <GamePiecesMesh meshRef={piecesMeshRef} onMeshChange={bumpSync}/>
             {config.layers.world &&
                 <WorldObjectsMesh
                     showMeta={config.layers.worldMeta}
                     poolRef={worldPoolRef}
                     onPoolChange={bumpSync}
                     managed/>}
             <group ref={ghostGroupRef} visible={false}>
               {config.layers.ghost && ghostKind &&
                   <PoseGhostMesh robot={robotGeom} kind={ghostKind}/>}
             </group>
             <group ref={robotGroupRef} visible={robotState.visible}>
               {robotGlb.model && mechanismRig && <RobotGlbMesh
                   model={robotGlb.model}
                   rig={mechanismRig}
                   enabled={config.layers.mechanisms}
                   managed/>}
               {shouldRenderProceduralRobotBody(Boolean(robotGlb.model)) &&
                   <RobotBodyMesh robot={robotGeom} stale={robotState.stale}/>}
               {config.layers.wheels && <SwerveModulesMesh
                   robot={robotGeom}
                   groupRef={swerveGroupRef}
                   onGroupChange={bumpSync}
                   managed/>}
               {config.layers.vision && simScene.scene &&
                   <CameraFrustumsMesh
                       cameras={simScene.scene.cameras}
                       groupRef={cameraFrustumsRef}
                       onGroupChange={bumpSync}
                       managed/>}
             </group>
             <Pose3dSceneController
                 layers={config.layers}
                 structuralRevision={structuralRevision}
                 dictionary={dictionary}
                 poseTopic={poseTopic}
                 mechanismRig={mechanismRig}
                 robotGroupRef={robotGroupRef}
                 ghostGroupRef={ghostGroupRef}
                 swerveGroupRef={swerveGroupRef}
                 cameraFrustumsRef={cameraFrustumsRef}
                 aprilTagsRef={aprilTagsRef}
                 worldPoolRef={worldPoolRef}
                 piecesMeshRef={piecesMeshRef}
                 cameraRigRef={cameraRigRef}
                 syncTrigger={syncTrigger}
                 onRobotStateChange={handleRobotStateChange}
                 onGhostKindChange={handleGhostKindChange}/>
           </Canvas> :
           <div className="panel-empty spatial-ssr" role="status">
             3D viewport needs a browser.
           </div>}
    </div>

    <Pose3dHud
        simScene={simScene}
        dictionary={dictionary}
        poseTopic={poseTopic}
        mechanismRig={mechanismRig}
        mechanismsEnabled={config.layers.mechanisms}
        connection={connection}
        reloadSimScene={actions.reloadSimScene}/>

    {glbError && <div className="panel-banner" data-tone="error" role="alert">{glbError}</div>}
  </section>;
}

export const pose3dPanel: PanelDefinition<Pose3dConfig> = {
  id: 'pose3d',
  title: '3D Viewport',
  category: 'Spatial',
  description: '6-DoF chassis pose, articulated swerve modules, field scene geometry, camera FOV frustums, AprilTag visibility, and tracked 3D world objects.',
  defaultConfig,
  parseConfig: parsePose3dConfig,
  component: Pose3dPanel,
  recorded: true
};
