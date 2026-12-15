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

import {useEffect, useMemo, useRef, useState} from 'react';
import {Canvas, useThree} from '@react-three/fiber';
import * as THREE from 'three';
import {OrbitControls} from 'three/examples/jsm/controls/OrbitControls.js';

import type {Pose} from '../../core';
import {
  useActions,
  useBridgeHttpUrl,
  useChannelStale,
  useChassis,
  useDictionary,
  useManifest,
  usePieces,
  usePlayback,
  useRecorded,
  useSimScene,
  useSnapshot
} from '../../data/hooks';
import {MAX_PIECES, pieceMatrices} from '../../data/pieces';
import {
  countVisibleTags,
  readVisionVisibility,
  readWheelContacts,
  resolveViewportPoses,
  type GhostKind,
  type SimSceneCamera,
  type SimSceneField,
  type SimSceneRobot,
  type SimSceneState,
  type SimSceneTag,
  type VisionVisibilityState,
  type WheelContactsState
} from '../../data/sim_scene';
import {
  readEgoPose3d,
  readWorldState,
  type WorldStateView
} from '../../data/world_state';
import type {PanelDefinition, PanelProps} from '../types';
import {
  autoLoadBridgeFieldGlb,
  disposeFieldModel,
  fetchFieldGlbSource,
  loadFieldModel,
  shouldRenderSimFieldScene
} from './field_model';
import {floorOf} from './floor';
import {
  autoLoadBridgeRobotGlb,
  fetchRobotGlbSource,
  loadRobotModel,
  shouldRenderProceduralRobotBody
} from './robot_model';
import {
  buildFieldSceneGroup,
  cameraPresetView,
  type CameraPreset
} from './scene_geometry';
import {
  advanceWheelSpins,
  buildPoseGhostGroup,
  buildRobotBodyGroup,
  buildSwerveModulesGroup,
  resolveRobotGeometry,
  updateSwerveModulesGroup
} from './swerve_robot';
import {useGlbModel} from './use_glb_model';
import {
  buildCamerasGroup,
  buildTagsGroup,
  updateCamerasVisibility,
  updateTagsVisibility
} from './vision_overlay';
import {
  buildWorldObjectsGroup,
  disposeObject3D,
  TrackBadgePool
} from './world_objects';
import './pose3d.css';

export type Pose3dLayers = {
  scene: boolean;
  wheels: boolean;
  ghost: boolean;
  vision: boolean;
  world: boolean;
  worldMeta: boolean;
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
    worldMeta: true
  }
};

const CAMERA_PRESETS: readonly CameraPreset[] = ['iso', 'top', 'chase'];
const asBool = (v: unknown, fallback: boolean) =>
    typeof v === 'boolean' ? v : fallback;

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
      worldMeta: asBool(layersRaw.worldMeta, defaultConfig.layers.worldMeta)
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

// Orbit navigation with camera preset switching (`Iso`, `Top`, `Chase`).
function CameraRig({
  preset,
  presetVersion,
  centre,
  fieldSpanM,
  robotPose
}: {
  preset: CameraPreset;
  presetVersion: number;
  centre: [number, number];
  fieldSpanM: number;
  robotPose: Pose|null;
}) {
  const {camera, gl, invalidate} = useThree();
  const controlsRef = useRef<OrbitControls|null>(null);

  useEffect(() => {
    const controls = new OrbitControls(camera, gl.domElement);
    controls.maxPolarAngle = Math.PI / 2 - 0.01;
    controls.minDistance = 1;
    controls.maxDistance = 48;
    const redraw = () => invalidate();
    controls.addEventListener('change', redraw);
    controlsRef.current = controls;
    return () => {
      controlsRef.current = null;
      controls.removeEventListener('change', redraw);
      controls.dispose();
    };
  }, [camera, gl, invalidate]);

  // Snap to selected preset on mount, preset click, or field-centre change.
  useEffect(() => {
    const controls = controlsRef.current;
    if (!controls) return;
    const view = cameraPresetView(preset, centre, fieldSpanM, robotPose);
    camera.position.set(view.position[0], view.position[1], view.position[2]);
    controls.target.set(view.target[0], view.target[1], view.target[2]);
    controls.update();
    invalidate();
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [preset, presetVersion, centre[0], centre[1], fieldSpanM, camera, invalidate]);

  // Follow the chassis continuously when `chase` preset is active.
  useEffect(() => {
    if (preset !== 'chase' || !robotPose) return;
    const controls = controlsRef.current;
    if (!controls) return;
    const view = cameraPresetView('chase', centre, fieldSpanM, robotPose);
    camera.position.set(view.position[0], view.position[1], view.position[2]);
    controls.target.set(view.target[0], view.target[1], view.target[2]);
    controls.update();
    invalidate();
  }, [
    preset,
    robotPose?.x,
    robotPose?.y,
    robotPose?.z,
    robotPose?.yaw,
    centre,
    fieldSpanM,
    camera,
    invalidate
  ]);

  return null;
}

// Forces a demand-mode redraw whenever reactive scene props change.
function DemandRedraw({revision}: {revision: string}) {
  const {invalidate} = useThree();
  useEffect(() => {
    invalidate();
  }, [revision, invalidate]);
  return null;
}

// Static MuJoCo field obstacles/walls from `/sim/scene.json`, built once per
// scene document and disposed cleanly on swap or unmount.
function SimFieldSceneMesh({field}: {field: SimSceneField}) {
  const {invalidate} = useThree();
  const [group, setGroup] = useState<THREE.Group|null>(null);

  useEffect(() => {
    const built = buildFieldSceneGroup(field);
    setGroup(built);
    invalidate();
    return () => {
      disposeFieldModel(built);
    };
  }, [field, invalidate]);

  return group ? <primitive object={group}/> : null;
}

// Robot structural chassis body (frame + bumper + heading chevron), disposed
// cleanly on geometry or staleness change.
function RobotBodyMesh({robot, stale}: {robot: SimSceneRobot; stale: boolean}) {
  const {invalidate} = useThree();
  const [group, setGroup] = useState<THREE.Group|null>(null);

  useEffect(() => {
    const built = buildRobotBodyGroup(robot, stale);
    setGroup(built);
    invalidate();
    return () => {
      disposeFieldModel(built);
    };
  }, [robot, stale, invalidate]);

  return group ? <primitive object={group}/> : null;
}

// Articulated swerve modules (steer pivot + rolling wheel + slip color +
// upright normal-force load bar). Geometries allocate once per robot config;
// per-frame updates mutate transforms/materials in place.
function SwerveModulesMesh({
  robot,
  wheels,
  timestampNs,
  stale,
  showForces
}: {
  robot: SimSceneRobot;
  wheels: WheelContactsState;
  timestampNs: string|null;
  stale: boolean;
  showForces: boolean;
}) {
  const {invalidate} = useThree();
  const [group, setGroup] = useState<THREE.Group|null>(null);
  const spinStateRef = useRef<{lastTs: bigint|null; spins: number[]}>({
    lastTs: null,
    spins: []
  });

  useEffect(() => {
    const built = buildSwerveModulesGroup(robot);
    setGroup(built);
    invalidate();
    return () => {
      disposeFieldModel(built);
    };
  }, [robot, invalidate]);

  useEffect(() => {
    if (!group) return;
    let dtSec = 0;
    if (timestampNs !== null) {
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
    const nextSpins = wheels.available ?
        advanceWheelSpins(spinStateRef.current.spins, wheels.wheels, dtSec) :
        spinStateRef.current.spins;
    spinStateRef.current.spins = nextSpins;
    updateSwerveModulesGroup(group, wheels, nextSpins, stale, showForces);
    invalidate();
  }, [group, wheels, timestampNs, stale, showForces, invalidate]);

  return group ? <primitive object={group}/> : null;
}

// Translucent 2D pose comparison ghost (estimate vs truth).
function PoseGhostMesh({robot, kind}: {robot: SimSceneRobot; kind: GhostKind}) {
  const {invalidate} = useThree();
  const [group, setGroup] = useState<THREE.Group|null>(null);

  useEffect(() => {
    const built = buildPoseGhostGroup(robot, kind);
    setGroup(built);
    invalidate();
    return () => {
      disposeFieldModel(built);
    };
  }, [robot, kind, invalidate]);

  return group ? <primitive object={group}/> : null;
}

// Robot-mounted camera FOV frustum wireframes (chassis-local).
function CameraFrustumsMesh({
  cameras,
  vision
}: {
  cameras: readonly SimSceneCamera[];
  vision: VisionVisibilityState;
}) {
  const {invalidate} = useThree();
  const [group, setGroup] = useState<THREE.Group|null>(null);

  useEffect(() => {
    if (cameras.length === 0) {
      setGroup(null);
      return;
    }
    const built = buildCamerasGroup(cameras, vision);
    setGroup(built);
    invalidate();
    return () => {
      disposeFieldModel(built);
    };
    // Rebuild geometry only when the static camera list changes.
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [cameras, invalidate]);

  useEffect(() => {
    if (!group) return;
    updateCamerasVisibility(group, vision);
    invalidate();
  }, [group, vision, invalidate]);

  return group ? <primitive object={group}/> : null;
}

// Field-frame AprilTag quads colored by live/recorded visibility bitmasks.
function AprilTagsMesh({
  tags,
  vision
}: {
  tags: readonly SimSceneTag[];
  vision: VisionVisibilityState;
}) {
  const {invalidate} = useThree();
  const [group, setGroup] = useState<THREE.Group|null>(null);

  useEffect(() => {
    if (tags.length === 0) {
      setGroup(null);
      return;
    }
    const built = buildTagsGroup(tags, vision);
    setGroup(built);
    invalidate();
    return () => {
      disposeFieldModel(built);
    };
    // Rebuild geometry only when the static tag list changes.
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [tags, invalidate]);

  useEffect(() => {
    if (!group) return;
    updateTagsVisibility(group, vision);
    invalidate();
  }, [group, vision, invalidate]);

  return group ? <primitive object={group}/> : null;
}

// Tracked 3D `/world/state` objects, velocities, and Canvas2D Track ID badges.
function WorldObjectsMesh({
  world,
  showMeta,
  stale
}: {
  world: WorldStateView;
  showMeta: boolean;
  stale: boolean;
}) {
  const {invalidate} = useThree();
  const [group, setGroup] = useState<THREE.Group|null>(null);
  const poolRef = useRef<TrackBadgePool|null>(null);

  useEffect(() => {
    const pool = new TrackBadgePool();
    poolRef.current = pool;
    return () => {
      poolRef.current = null;
      pool.dispose();
    };
  }, []);

  useEffect(() => {
    const built = buildWorldObjectsGroup(world, {
      showMeta,
      stale,
      badgePool: poolRef.current ?? undefined
    });
    setGroup(built);
    invalidate();
    return () => {
      disposeObject3D(built);
    };
  }, [world, showMeta, stale, invalidate]);

  return group ? <primitive object={group}/> : null;
}

// The game pieces in play, one instanced unit sphere scaled by their radius.
function GamePieces() {
  const pieces = usePieces();
  const {invalidate} = useThree();
  const [mesh, setMesh] = useState<THREE.InstancedMesh|null>(null);
  useEffect(() => {
    const instanced = new THREE.InstancedMesh(
        new THREE.SphereGeometry(1, 16, 12),
        new THREE.MeshStandardMaterial({color: '#f2c94c'}), MAX_PIECES);
    instanced.count = 0;
    instanced.frustumCulled = false;
    setMesh(instanced);
    return () => {
      instanced.geometry.dispose();
      (instanced.material as THREE.Material).dispose();
      instanced.dispose();
    };
  }, []);
  useEffect(() => {
    if (!mesh) return;
    mesh.count = pieces ? pieceMatrices(pieces, mesh.instanceMatrix.array as Float32Array) : 0;
    mesh.instanceMatrix.needsUpdate = true;
    invalidate();
  }, [pieces, mesh, invalidate]);
  return mesh ? <primitive object={mesh}/> : null;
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

function Pose3dPanel({config: rawConfig, setConfig}: PanelProps<Pose3dConfig>) {
  const config = useMemo(() => parsePose3dConfig(rawConfig), [rawConfig]);
  const reading = useChassis();
  const snapshot = useSnapshot();
  const dictionary = useDictionary();
  const playback = usePlayback();
  const recorded = useRecorded();
  const actions = useActions();
  const bridgeHttpUrl = useBridgeHttpUrl();
  const {manifest} = useManifest();
  const simScene = useSimScene();
  const simChassisStale = useChannelStale('sim/state/chassis/x_m');
  const worldState = useMemo(
      () => readWorldState(snapshot, dictionary),
      [snapshot, dictionary]);
  const egoPose = useMemo(
      () => readEgoPose3d(snapshot, dictionary, recorded?.bounds.pose_topic),
      [snapshot, dictionary, recorded?.bounds.pose_topic]);
  const worldChannelStale = useChannelStale(
      worldState.owner ? `${worldState.owner}/state/object_count` : 'world/state/object_count');
  const egoPoseStale = useChannelStale(
      egoPose ? `${egoPose.owner}/state/x_m` : 'ego_pose3d/state/x_m');
  const worldIsStale = worldState.available && (!worldState.valid || worldChannelStale);

  // REQ-DEV-51: floor slab comes strictly from [field] in robot.toml; with no
  // [field], show only the metric grid and origin axes (plus any scene geoms).
  const {slab, grid_m: gridM, centre} = floorOf(manifest?.field ?? null);
  const robotGeom = useMemo(
      () => resolveRobotGeometry(simScene.scene?.robot ?? null),
      [simScene.scene?.robot]);

  const poses = useMemo(
      () => resolveViewportPoses(
          reading, snapshot, dictionary, recorded?.bounds.pose_topic,
          simChassisStale, egoPoseStale),
      [reading, snapshot, dictionary, recorded?.bounds.pose_topic,
       simChassisStale, egoPoseStale]);
  const validReading = poses.primary;

  const wheels = useMemo(() => readWheelContacts(snapshot), [snapshot]);
  const vision = useMemo(() => readVisionVisibility(snapshot), [snapshot]);

  const visibleTags = useMemo(
      () => simScene.scene ? countVisibleTags(vision, simScene.scene.tags) : 0,
      [vision, simScene.scene]);

  const maxWheelSlip = useMemo(() => {
    if (!wheels.available || wheels.wheels.length === 0) return 0;
    let peak = 0;
    for (const w of wheels.wheels) peak = Math.max(peak, Math.abs(w.slip_mps));
    return peak;
  }, [wheels]);

  const minWheelLoadN = useMemo(() => {
    if (!wheels.available || wheels.wheels.length === 0) return null;
    let minLoad = Infinity;
    for (const w of wheels.wheels) minLoad = Math.min(minLoad, w.normal_force_n);
    return Number.isFinite(minLoad) ? minLoad : null;
  }, [wheels]);

  const [presetVersion, setPresetVersion] = useState(0);
  const isBrowser = typeof window !== 'undefined';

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
  const glbError = [fieldGlb.error, robotGlb.error].filter(Boolean).join(' · ');

  const setCameraPreset = (camera: CameraPreset) => {
    setConfig({...config, camera});
    setPresetVersion(v => v + 1);
  };

  const toggleLayer = (key: keyof Pose3dLayers) => {
    setConfig({
      ...config,
      layers: {...config.layers, [key]: !config.layers[key]}
    });
  };

  const sceneSummary = sceneStatusSummary(simScene, playback.connection);
  const isStale = validReading?.stale === true;
  const deltaHigh = !isStale && poses.delta !== null &&
      (poses.delta.position_m >= 0.25 || Math.abs(poses.delta.heading_deg) >= 5);
  const slipWarn = !isStale && wheels.available && maxWheelSlip >= 0.25;
  const slipSevere = !isStale && wheels.available && maxWheelSlip >= 0.75;
  const wheelLifted = !isStale && minWheelLoadN !== null && minWheelLoadN < 5;

  const worldRevision = worldState.available ?
      `${worldState.owner}:${worldState.valid}:${worldState.pose_valid}:${worldState.sample_time_ns}:${worldChannelStale}:` +
          worldState.objects.map(o =>
              `${o.track_id}:${o.object_class}:${o.tracking_state}:${o.x_m}:${o.y_m}:${o.z_m}:` +
              `${o.vx_mps}:${o.vy_mps}:${o.vz_mps}:${o.yaw_rad}:${o.radius_m}`).join(',') :
      'no-world';
  const egoRevision = egoPose ?
      `${egoPose.owner}:${egoPose.x_m}:${egoPose.y_m}:${egoPose.z_m}:` +
          `${egoPose.roll_rad}:${egoPose.pitch_rad}:${egoPose.yaw_rad}:` +
          `${egoPose.attitude_valid}:${egoPose.altitude_valid}:${egoPoseStale}` :
      'no-ego-pose3d';

  const redrawRevision = [
    validReading ?
        `${validReading.pose.x}:${validReading.pose.y}:${validReading.pose.z}:` +
            `${validReading.pose.roll}:${validReading.pose.pitch}:${validReading.pose.yaw}:${validReading.stale}` :
        'none',
    poses.ghost ?
        `${poses.ghost.pose.x}:${poses.ghost.pose.y}:${poses.ghost.pose.yaw}:${poses.ghost.kind}` :
        'noghost',
    config.layers.scene,
    config.layers.wheels,
    config.layers.ghost,
    config.layers.vision,
    config.layers.world,
    config.layers.worldMeta,
    worldRevision,
    egoRevision,
    simScene.status,
    fieldGlb.model ? `field-glb:${fieldGlb.revision}` : 'no-field-glb',
    robotGlb.model ? `robot-glb:${robotGlb.revision}` : 'no-robot-glb'
  ].join('|');

  return <section className="pose3d-root" aria-label="3D spatial viewport">
    <div className="panel-topbar pose3d-toolbar" role="toolbar" aria-label="3D viewport controls">
      <div className="pose3d-group pose3d-segmented" role="group" aria-label="Camera preset">
        {CAMERA_PRESETS.map(preset => (
          <button
              key={preset}
              type="button"
              className={`pose3d-btn${config.camera === preset ? ' active' : ''}`}
              aria-pressed={config.camera === preset}
              onClick={() => setCameraPreset(preset)}>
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
            onClick={() => toggleLayer('scene')}>
          <span className="pose3d-indicator" aria-hidden="true"/>
          Field Scene
        </button>
        <button
            type="button"
            className={`pose3d-btn pose3d-toggle${config.layers.wheels ? ' active' : ''}`}
            aria-pressed={config.layers.wheels}
            onClick={() => toggleLayer('wheels')}>
          <span className="pose3d-indicator" aria-hidden="true"/>
          Wheels
        </button>
        <button
            type="button"
            className={`pose3d-btn pose3d-toggle${config.layers.ghost ? ' active' : ''}`}
            aria-pressed={config.layers.ghost}
            onClick={() => toggleLayer('ghost')}>
          <span className="pose3d-indicator" aria-hidden="true"/>
          Est. Ghost
        </button>
        <button
            type="button"
            className={`pose3d-btn pose3d-toggle${config.layers.vision ? ' active' : ''}`}
            aria-pressed={config.layers.vision}
            onClick={() => toggleLayer('vision')}>
          <span className="pose3d-indicator" aria-hidden="true"/>
          FOV &amp; Tags
        </button>
        <button
            type="button"
            className={`pose3d-btn pose3d-toggle${config.layers.world ? ' active' : ''}`}
            aria-pressed={config.layers.world}
            onClick={() => toggleLayer('world')}>
          <span className="pose3d-indicator" aria-hidden="true"/>
          World
        </button>
        <button
            type="button"
            className={`pose3d-btn pose3d-toggle${config.layers.worldMeta ? ' active' : ''}`}
            aria-pressed={config.layers.worldMeta}
            onClick={() => toggleLayer('worldMeta')}>
          <span className="pose3d-indicator" aria-hidden="true"/>
          IDs &amp; Vel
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
    </div>

    <div className="spatial">
      {isBrowser ?
           <Canvas camera={initialViewportCamera} frameloop="demand">
             <CameraRig
                 preset={config.camera}
                 presetVersion={presetVersion}
                 centre={centre}
                 fieldSpanM={gridM}
                 robotPose={validReading?.pose ?? null}/>
             <DemandRedraw revision={redrawRevision}/>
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
                 <AprilTagsMesh tags={simScene.scene.tags} vision={vision}/>}
             {fieldGlb.model && <primitive object={fieldGlb.model}/>}
             <GamePieces/>
             {config.layers.world && worldState.available &&
                 <WorldObjectsMesh
                     world={worldState}
                     showMeta={config.layers.worldMeta}
                     stale={worldIsStale}/>}
             {config.layers.ghost && poses.ghost && <group
                 position={[poses.ghost.pose.x, poses.ghost.pose.y, 0.002]}
                 rotation={[0, 0, poses.ghost.pose.yaw, 'ZYX']}>
               <PoseGhostMesh robot={robotGeom} kind={poses.ghost.kind}/>
             </group>}
             {validReading && <group
                 position={[validReading.pose.x, validReading.pose.y, validReading.pose.z]}
                 rotation={[validReading.pose.roll, validReading.pose.pitch,
                            validReading.pose.yaw, 'ZYX']}>
               {robotGlb.model && <primitive object={robotGlb.model}/>}
               {shouldRenderProceduralRobotBody(Boolean(robotGlb.model)) &&
                   <RobotBodyMesh robot={robotGeom} stale={validReading.stale}/>}
               {config.layers.wheels && <SwerveModulesMesh
                   robot={robotGeom}
                   wheels={wheels}
                   timestampNs={snapshot?.timestamp_ns ?? null}
                   stale={validReading.stale}
                   showForces={wheels.available}/>}
               {config.layers.vision && simScene.scene &&
                   <CameraFrustumsMesh
                       cameras={simScene.scene.cameras}
                       vision={vision}/>}
             </group>}
           </Canvas> :
           <div className="panel-empty spatial-ssr" role="status">
             3D viewport needs a browser.
           </div>}
    </div>

    <div className="pose3d-hud" aria-label="3D viewport telemetry readout">
      <div className="pose3d-metrics">
        {validReading ? <>
          <span className={`pose3d-reading${validReading.stale ? ' stale' : ''}`}>
            <span className="pose3d-label">XYZ</span>
            <span className="pose3d-val">
              {fmtMeters(validReading.pose.x)}, {fmtMeters(validReading.pose.y)}, {fmtSignedMeters(validReading.pose.z)} m
            </span>
          </span>
          <span className={`pose3d-reading${validReading.stale ? ' stale' : ''}`}>
            <span className="pose3d-label">RPY</span>
            <span className="pose3d-val">
              {fmtDeg(validReading.pose.roll)}° / {fmtDeg(validReading.pose.pitch)}° / {fmtDeg(validReading.pose.yaw)}°
            </span>
          </span>
        </> : <span className="pose3d-status warn" role="status">Pose unavailable</span>}

        {validReading?.stale &&
            <span className="pose3d-status text-warn" role="status">Pose STALE</span>}

        {poses.delta && <span
            className={`pose3d-reading${isStale ? ' stale' : deltaHigh ? ' warn' : ''}`}>
          <span className="pose3d-label">ΔEst</span>
          <span className="pose3d-val">
            {fmtMeters(poses.delta.position_m)} m · {poses.delta.heading_deg >= 0 ? '+' : ''}{poses.delta.heading_deg.toFixed(1)}°
          </span>
        </span>}

        {wheels.available && <span
            className={`pose3d-reading${isStale ? ' stale' : slipSevere ? ' error' : slipWarn ? ' warn' : ''}`}>
          <span className="pose3d-label">Slip</span>
          <span className="pose3d-val">{maxWheelSlip.toFixed(2)} m/s</span>
        </span>}

        {minWheelLoadN !== null && <span
            className={`pose3d-reading${isStale ? ' stale' : wheelLifted ? ' error' : ''}`}>
          <span className="pose3d-label">Min Load</span>
          <span className="pose3d-val">{Math.round(minWheelLoadN)} N</span>
        </span>}

        {simScene.scene && simScene.scene.tags.length > 0 && <span
            className={`pose3d-reading${isStale ? ' stale' : ''}`}>
          <span className="pose3d-label">Tags</span>
          <span className="pose3d-val">
            {vision.available ?
                `${visibleTags}/${simScene.scene.tags.length}` :
                `—/${simScene.scene.tags.length}`}
          </span>
        </span>}

        {worldState.available && <span
            className={`pill pose3d-world-pill${worldIsStale ? ' stale' : ''}`}
            data-tone={worldIsStale ? 'warn' : 'good'}
            role="status">
          World: {worldState.objects.length} tracked{worldIsStale ? ' · stale' : ''}
        </span>}
      </div>

      <div className="pose3d-meta">
        <span className="pose3d-frame-tag">Z UP · M</span>
        <span
            className={`pose3d-status ${sceneSummary.tone}`}
            role={sceneSummary.tone === 'error' ? 'alert' : 'status'}>
          {sceneSummary.label}
        </span>
        {sceneSummary.canRetry && actions.reloadSimScene && <button
            type="button"
            className="pose3d-retry-btn"
            onClick={() => actions.reloadSimScene?.()}>
          Retry scene
        </button>}
      </div>
    </div>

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
