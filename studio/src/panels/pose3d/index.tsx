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
//
// The robot view shows the robot alone, pinned at the origin, so a mechanism
// sequence can be watched without a field, a pose or the robot driving off.

import {
  memo,
  useCallback,
  useMemo,
  useRef,
  useState,
  useSyncExternalStore
} from 'react';
import {Canvas} from '@react-three/fiber';
import type * as THREE from 'three';

import {
  createPoseOverlay,
  discoverArbitraryPoses,
  MAX_POSE_OVERLAYS,
  type DiscoveredPose,
  type PoseOverlayConfig
} from '../../data/arbitrary_poses';
import {
  activeRoutineFromOverlay,
  computeStartPoseDelta,
  flipPoseForAlliance,
  flipTrajectoryForAlliance,
  flipWaypointsForAlliance,
  isRedAlliance,
  resolveAutoField,
  useAutoOverlay,
} from '../../data/auto_overlay';
import {
  useActions,
  useBridgeHttpUrl,
  useDictionary,
  useManifest,
  useRecorded,
  useSimScene
} from '../../data/hooks';
import {resolveViewportPoses, type GhostKind} from '../../data/sim_scene';
import {useStudio} from '../../data/studio';
import {readEgoPose3d} from '../../data/world_state';
import type {PanelDefinition, PanelProps} from '../types';
import type {ArbitraryPosesPool} from './arbitrary_poses_3d';
import {AutoPath3dMesh} from './auto_path';
import {
  autoLoadBridgeFieldGlb,
  fetchFieldGlbSource,
  loadFieldModel,
  shouldRenderSimFieldScene
} from './field_model';
import {
  FLOOR_SLAB_CENTER_Z_M,
  FLOOR_SLAB_HEIGHT_M,
  floorOf
} from './floor';
import {Pose3dHud} from './hud';
import {
  bindRobotMechanisms,
  hasArticulatedWheelBindings
} from './robot_mechanisms';
import {
  autoLoadBridgeRobotGlb,
  fetchRobotGlbSource,
  loadRobotModel,
  shouldRenderProceduralRobotBody,
  shouldRenderProceduralSwerveWheels
} from './robot_model';
import {
  CameraRig,
  type CameraRigHandle,
  defaultPose3dConfig,
  isChannelStaleInStudio,
  parsePose3dConfig,
  type Pose3dConfig,
  type Pose3dLayers,
  Pose3dSceneController,
  readChassisFromStudio,
  structuralSceneRevision
} from './scene_controller';
import type {PiecesMeshTargets} from './pieces_interpolator';
import {
  type CameraPreset,
  type RobotCameraPreset,
  ROBOT_VIEW_GRID_CELL_M,
  ROBOT_VIEW_GRID_M,
  type ViewportView
} from './scene_geometry';
import {
  AprilTagsMesh,
  ArbitraryPosesMesh,
  CameraFrustumsMesh,
  GamePiecesMesh,
  PoseGhostMesh,
  RobotBodyMesh,
  RobotGlbMesh,
  SimFieldSceneMesh,
  SwerveModulesMesh,
  WorldObjectsMesh
} from './scene_meshes';
import {resolveRobotGeometry} from './swerve_robot';
import {type GlbControlSlice, Pose3dToolbar} from './toolbar';
import {useGlbModel} from './use_glb_model';
import type {WorldObjectsPool} from './world_objects';
import './pose3d.css';

export {
  CHASE_POS_SMOOTHING,
  CHASE_TARGET_SMOOTHING,
  type CoalescedInvalidator,
  createCoalescedInvalidator,
  parsePose3dConfig,
  type Pose3dConfig,
  type Pose3dLayers,
  SCENE_REDRAW_INTERVAL_MS,
  stepChaseCamera,
  type StructuralSceneInput,
  structuralSceneRevision,
  syncStructuralRedraw
} from './scene_controller';

const CANVAS_DPR_RANGE: [number, number] = [1, 1.5];

// Preserve the WebGL drawing buffer so any container resize (`gl.setSize`)
// keeps the last rendered frame visible instead of flashing blank mid-stream.
export const CANVAS_GL_OPTIONS = {
  antialias: true,
  preserveDrawingBuffer: true
} as const;

const initialViewportCamera = {
  position: [13, -12, 12] as [number, number, number],
  up: [0, 0, 1] as [number, number, number],
  fov: 48
};

const Pose3dPanel = memo(function Pose3dPanel({config: rawConfig, setConfig}: PanelProps<Pose3dConfig>) {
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
  const allianceRed = useSyncExternalStore(
      studio.subscribe,
      () => {
        const snap = studio.source.snapshotAtCursor();
        const ch = 'hw/state/driver_station/alliance';
        const val = snap?.channels[ch];
        const labels = snap?.labels[ch];
        if (val !== undefined && labels && Number.isInteger(val) &&
            val >= 0 && val < labels.length) {
          return isRedAlliance(labels[val]);
        }
        return false;
      },
      () => false);

  const {snapshot: autoOverlay} = useAutoOverlay(recorded ? null : bridgeHttpUrl);
  const autoRoutine = useMemo(
      () => activeRoutineFromOverlay(autoOverlay), [autoOverlay]);
  const autoField = useMemo(
      () => resolveAutoField(autoOverlay.data?.field ?? null, manifest?.field ?? null),
      [autoOverlay.data?.field, manifest?.field]);
  const autoStartPose = useMemo(
      () => autoRoutine?.start_pose ?
          flipPoseForAlliance(autoRoutine.start_pose, allianceRed, autoField) :
          null,
      [autoRoutine, allianceRed, autoField]);
  const autoTrajectory = useMemo(
      () => autoRoutine ?
          flipTrajectoryForAlliance(autoRoutine.trajectory, allianceRed, autoField) :
          [],
      [autoRoutine, allianceRed, autoField]);
  const autoWaypoints = useMemo(
      () => autoRoutine ?
          flipWaypointsForAlliance(autoRoutine.waypoints, allianceRed, autoField) :
          [],
      [autoRoutine, allianceRed, autoField]);
  const autoStartStatus = useSyncExternalStore<'ok'|'warn'|'neutral'>(
      studio.subscribe,
      () => {
        if (!autoRoutine || !autoStartPose) return 'neutral';
        const reading = studio.source.chassis();
        if (!reading) return 'neutral';
        const delta = computeStartPoseDelta(
            reading.pose,
            autoStartPose,
            autoRoutine.start_pose_tolerance_m,
            autoRoutine.start_heading_tolerance_rad);
        return delta ? (delta.ok ? 'ok' : 'warn') : 'neutral';
      },
      () => 'neutral');
  const autoPathKey = autoRoutine ?
      `${autoRoutine.index}:${allianceRed ? 'R' : 'B'}:${autoTrajectory.length}:${autoWaypoints.length}:${autoStartStatus}` :
      'none';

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
  const arbitraryPosesPoolRef = useRef<ArbitraryPosesPool|null>(null);
  const piecesMeshRef = useRef<PiecesMeshTargets|null>(null);
  const cameraRigRef = useRef<CameraRigHandle|null>(null);

  const discoveredPoses = useMemo(
      () => discoverArbitraryPoses(dictionary), [dictionary]);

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
  const showProceduralWheels = shouldRenderProceduralSwerveWheels(
      Boolean(robotGlb.model), hasArticulatedWheelBindings(mechanismRig));
  const glbError = [fieldGlb.error, robotGlb.error].filter(Boolean).join(' · ');

  const robotOnly = config.view === 'robot';

  // Bumping the version re-applies a preset that is already selected, so a
  // click always returns the camera to it after dragging.
  const setView = useCallback((view: ViewportView) => {
    setConfig({...config, view});
    setPresetVersion(v => v + 1);
  }, [config, setConfig]);
  const setCameraPreset = useCallback((camera: CameraPreset) => {
    setConfig({...config, camera});
    setPresetVersion(v => v + 1);
  }, [config, setConfig]);
  const setRobotCamera = useCallback((robotCamera: RobotCameraPreset) => {
    setConfig({...config, robotCamera});
    setPresetVersion(v => v + 1);
  }, [config, setConfig]);

  const toggleLayer = useCallback((key: keyof Pose3dLayers) => {
    setConfig({
      ...config,
      layers: {...config.layers, [key]: !config.layers[key]}
    });
  }, [config, setConfig]);

  const addPose = useCallback((pose: DiscoveredPose) => {
    if (config.poses.length >= MAX_POSE_OVERLAYS ||
        config.poses.some(p => p.id === pose.id)) {
      return;
    }
    setConfig({
      ...config,
      poses: [...config.poses, createPoseOverlay(pose, config.poses)]
    });
  }, [config, setConfig]);

  const updatePose = useCallback((id: string, patch: Partial<Omit<PoseOverlayConfig, 'id'>>) => {
    setConfig({
      ...config,
      poses: config.poses.map(p => p.id === id ? {...p, ...patch} : p)
    });
  }, [config, setConfig]);

  const removePose = useCallback((id: string) => {
    setConfig({
      ...config,
      poses: config.poses.filter(p => p.id !== id)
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
    view: config.view,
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
    centreY: centre[1],
    autoPathKey,
    poses: config.poses
  }), [
    config.view,
    config.layers,
    config.poses,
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
    centre,
    autoPathKey
  ]);

  return <section className="pose3d-root" aria-label="3D spatial viewport">
    <div className="spatial">
      {isBrowser ?
           <Canvas
               camera={initialViewportCamera}
               dpr={CANVAS_DPR_RANGE}
               gl={CANVAS_GL_OPTIONS}
               frameloop="demand">
             <ambientLight intensity={1.35}/>
             <directionalLight position={[6, -4, 14]} intensity={1.85}/>
             <directionalLight position={[-6, 10, 8]} intensity={0.65}/>
             {robotOnly ?
               <gridHelper args={[ROBOT_VIEW_GRID_M, ROBOT_VIEW_GRID_M / ROBOT_VIEW_GRID_CELL_M,
                                  '#4d5053', '#2a2c2f']}
                           rotation={[Math.PI / 2, 0, 0]}/> :
               <>
               {slab && <mesh position={[centre[0], centre[1], FLOOR_SLAB_CENTER_Z_M]}>
                 <boxGeometry args={[slab.length_m, slab.width_m, FLOOR_SLAB_HEIGHT_M]}/>
                 <meshStandardMaterial color="#152634" roughness={0.9}/>
               </mesh>}
               <gridHelper args={[gridM, gridM, '#4d5053', '#2a2c2f']}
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
               {config.layers.autoPath && autoRoutine && (
                 <AutoPath3dMesh
                     trajectory={autoTrajectory}
                     waypoints={autoWaypoints}
                     startPose={autoStartPose}
                     toleranceM={autoRoutine.start_pose_tolerance_m}
                     startStatus={autoStartStatus}/>
               )}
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
               </>}
             <group ref={robotGroupRef} visible={robotState.visible}>
               {robotGlb.model && mechanismRig && <RobotGlbMesh
                   model={robotGlb.model}
                   rig={mechanismRig}
                   enabled={config.layers.mechanisms}
                   managed/>}
               {shouldRenderProceduralRobotBody(Boolean(robotGlb.model)) &&
                   <RobotBodyMesh robot={robotGeom} stale={robotState.stale}/>}
               {/* The load bars and slip cues mean nothing with the robot held in place. */}
               {(robotOnly ? showProceduralWheels : config.layers.wheels) && <SwerveModulesMesh
                   robot={robotGeom}
                   showWheelMeshes={showProceduralWheels}
                   groupRef={swerveGroupRef}
                   onGroupChange={bumpSync}
                   managed/>}
               {!robotOnly && config.layers.vision && simScene.scene &&
                   <CameraFrustumsMesh
                       cameras={simScene.scene.cameras}
                       groupRef={cameraFrustumsRef}
                       onGroupChange={bumpSync}
                       managed/>}
             </group>
             {config.poses.length > 0 && <ArbitraryPosesMesh
                 robotGeom={robotGeom}
                 poolRef={arbitraryPosesPoolRef}
                 onPoolChange={bumpSync}/>}
             <Pose3dSceneController
                 layers={config.layers}
                 poses={config.poses}
                 robotOnly={robotOnly}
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
                 arbitraryPosesPoolRef={arbitraryPosesPoolRef}
                 piecesMeshRef={piecesMeshRef}
                 cameraRigRef={cameraRigRef}
                 syncTrigger={syncTrigger}
                 onRobotStateChange={handleRobotStateChange}
                 onGhostKindChange={handleGhostKindChange}/>
             <CameraRig
                 preset={config.camera}
                 robotPreset={robotOnly ? config.robotCamera : null}
                 presetVersion={presetVersion}
                 centre={centre}
                 fieldSpanM={gridM}
                 getRobotPose={getRobotPose}
                 rigRef={cameraRigRef}/>
           </Canvas> :
           <div className="panel-empty spatial-ssr" role="status">
             3D viewport needs a browser.
           </div>}
      <Pose3dToolbar
          config={config}
          isBrowser={isBrowser}
          fieldGlb={fieldGlbSlice}
          robotGlb={robotGlbSlice}
          discoveredPoses={discoveredPoses}
          onSetView={setView}
          onSetCamera={setCameraPreset}
          onSetRobotCamera={setRobotCamera}
          onToggleLayer={toggleLayer}
          onAddPose={addPose}
          onUpdatePose={updatePose}
          onRemovePose={removePose}/>
    </div>

    <Pose3dHud
        robotOnly={robotOnly}
        robotModelMissing={isBrowser && !robotGlb.model}
        simScene={simScene}
        dictionary={dictionary}
        poseTopic={poseTopic}
        mechanismRig={mechanismRig}
        mechanismsEnabled={config.layers.mechanisms}
        connection={connection}
        reloadSimScene={actions.reloadSimScene}/>

    {glbError && <div className="panel-banner" data-tone="error" role="alert">{glbError}</div>}
  </section>;
});

export const pose3dPanel: PanelDefinition<Pose3dConfig> = {
  id: 'pose3d',
  title: '3D Viewport',
  category: 'Spatial',
  description: 'The robot on the field, or alone to watch its mechanisms: 6-DoF chassis pose, articulated swerve modules, field scene geometry, camera FOV frustums, AprilTag visibility, and tracked 3D world objects.',
  defaultConfig: defaultPose3dConfig,
  parseConfig: parsePose3dConfig,
  component: Pose3dPanel,
  recorded: true
};
