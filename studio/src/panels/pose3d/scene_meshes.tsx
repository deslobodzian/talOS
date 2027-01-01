// React Three Fiber scene sub-meshes for the 3D spatial viewport.

import {type MutableRefObject, useEffect, useRef, useState} from 'react';
import {useThree} from '@react-three/fiber';
import * as THREE from 'three';

import {usePieces} from '../../data/hooks';
import {MAX_PIECES} from '../../data/pieces';
import {PiecesInterpolator, type PiecesMeshTargets} from './pieces_interpolator';
import type {
  GhostKind,
  SimSceneCamera,
  SimSceneField,
  SimSceneRobot,
  SimSceneTag,
  VisionVisibilityState,
  WheelContactsState
} from '../../data/sim_scene';
import type {WorldStateView} from '../../data/world_state';
import {disposeFieldModel} from './field_model';
import {
  resetRobotMechanisms,
  updateRobotMechanisms,
  type MechanismRig
} from './robot_mechanisms';
import {buildFieldSceneGroup, buildHollowTubeGeometry} from './scene_geometry';
import {
  advanceWheelSpins,
  buildPoseGhostGroup,
  buildRobotBodyGroup,
  buildSwerveModulesGroup,
  setSwerveWheelMeshesVisible,
  updatePoseGhostKind,
  updateRobotBodyStale,
  updateSwerveModulesGroup
} from './swerve_robot';
import {
  buildCamerasGroup,
  buildTagsGroup,
  updateCamerasVisibility,
  updateTagsVisibility
} from './vision_overlay';
import {ArbitraryPosesPool} from './arbitrary_poses_3d';
import {WorldObjectsPool} from './world_objects';

const EMPTY_VISION: VisionVisibilityState = {
  available: false,
  camera_count: 0,
  tag_count: 0,
  cameras: [],
  any_visible_mask: 0n
};

// Forces a demand-mode redraw whenever reactive scene props change.
export function DemandRedraw({revision}: {revision: string}) {
  const {invalidate} = useThree();
  useEffect(() => {
    invalidate();
  }, [revision, invalidate]);
  return null;
}

// Static MuJoCo field obstacles/walls from `/sim/scene.json`, built once per
// scene document and disposed cleanly on swap or unmount.
export function SimFieldSceneMesh({field}: {field: SimSceneField}) {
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

// Renders a loaded robot GLB model and updates its bound mechanism joints in
// place whenever telemetry channels or the mechanisms layer toggle changes.
export function RobotGlbMesh({
  model,
  rig,
  channels = null,
  timestampNs = null,
  enabled,
  managed = false
}: {
  model: THREE.Group;
  rig: MechanismRig;
  channels?: Readonly<Record<string, number>>|null;
  timestampNs?: string|null;
  enabled: boolean;
  managed?: boolean;
}) {
  const {invalidate} = useThree();
  useEffect(() => {
    if (managed) {
      if (!enabled) {
        resetRobotMechanisms(rig);
        invalidate();
      }
      return;
    }
    updateRobotMechanisms(rig, channels, timestampNs, enabled);
    invalidate();
  }, [rig, channels, timestampNs, enabled, managed, invalidate]);
  useEffect(() => () => {
    resetRobotMechanisms(rig);
  }, [rig]);
  return <primitive object={model}/>;
}

// Robot structural chassis body (frame + bumper + heading chevron): geometry
// allocates once per robot config; staleness updates materials in place.
export function RobotBodyMesh({robot, stale}: {robot: SimSceneRobot; stale: boolean}) {
  const {invalidate} = useThree();
  const [group, setGroup] = useState<THREE.Group|null>(null);
  const staleRef = useRef(stale);
  staleRef.current = stale;

  useEffect(() => {
    const built = buildRobotBodyGroup(robot, staleRef.current);
    setGroup(built);
    invalidate();
    return () => {
      disposeFieldModel(built);
    };
  }, [robot, invalidate]);

  useEffect(() => {
    if (group && updateRobotBodyStale(group, stale)) {
      invalidate();
    }
  }, [group, stale, invalidate]);

  return group ? <primitive object={group}/> : null;
}

// Articulated swerve modules (steer pivot + rolling wheel + slip color +
// upright normal-force load bar). Geometries allocate once per robot config;
// per-frame updates mutate transforms/materials in place.
export function SwerveModulesMesh({
  robot,
  wheels,
  timestampNs = null,
  stale = false,
  showForces = false,
  showWheelMeshes = true,
  groupRef,
  onGroupChange,
  managed = false
}: {
  robot: SimSceneRobot;
  wheels?: WheelContactsState;
  timestampNs?: string|null;
  stale?: boolean;
  showForces?: boolean;
  showWheelMeshes?: boolean;
  groupRef?: MutableRefObject<THREE.Group|null>;
  onGroupChange?: () => void;
  managed?: boolean;
}) {
  const {invalidate} = useThree();
  const [group, setGroup] = useState<THREE.Group|null>(null);
  const spinStateRef = useRef<{lastTs: bigint|null; spins: number[]}>({
    lastTs: null,
    spins: []
  });
  const onGroupChangeRef = useRef(onGroupChange);
  onGroupChangeRef.current = onGroupChange;
  const showWheelMeshesRef = useRef(showWheelMeshes);
  showWheelMeshesRef.current = showWheelMeshes;

  useEffect(() => {
    const built = buildSwerveModulesGroup(robot, {showWheelMeshes: showWheelMeshesRef.current});
    setGroup(built);
    if (groupRef) groupRef.current = built;
    onGroupChangeRef.current?.();
    if (!managed) invalidate();
    return () => {
      if (groupRef && groupRef.current === built) groupRef.current = null;
      disposeFieldModel(built);
    };
  }, [robot, groupRef, managed, invalidate]);

  useEffect(() => {
    if (group && setSwerveWheelMeshesVisible(group, showWheelMeshes)) {
      invalidate();
    }
  }, [group, showWheelMeshes, invalidate]);

  useEffect(() => {
    if (managed || !group || !wheels) return;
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
  }, [managed, group, wheels, timestampNs, stale, showForces, invalidate]);

  return group ? <primitive object={group}/> : null;
}

// Translucent 2D pose comparison ghost (estimate vs truth): geometry allocates
// once per robot config; kind switches update wireframe colors in place.
export function PoseGhostMesh({robot, kind}: {robot: SimSceneRobot; kind: GhostKind}) {
  const {invalidate} = useThree();
  const [group, setGroup] = useState<THREE.Group|null>(null);
  const kindRef = useRef(kind);
  kindRef.current = kind;

  useEffect(() => {
    const built = buildPoseGhostGroup(robot, kindRef.current);
    setGroup(built);
    invalidate();
    return () => {
      disposeFieldModel(built);
    };
  }, [robot, invalidate]);

  useEffect(() => {
    if (group && updatePoseGhostKind(group, kind)) {
      invalidate();
    }
  }, [group, kind, invalidate]);

  return group ? <primitive object={group}/> : null;
}

// Robot-mounted camera FOV frustum wireframes (chassis-local).
export function CameraFrustumsMesh({
  cameras,
  vision,
  groupRef,
  onGroupChange,
  managed = false
}: {
  cameras: readonly SimSceneCamera[];
  vision?: VisionVisibilityState;
  groupRef?: MutableRefObject<THREE.Group|null>;
  onGroupChange?: () => void;
  managed?: boolean;
}) {
  const {invalidate} = useThree();
  const [group, setGroup] = useState<THREE.Group|null>(null);
  const onGroupChangeRef = useRef(onGroupChange);
  onGroupChangeRef.current = onGroupChange;

  useEffect(() => {
    if (cameras.length === 0) {
      setGroup(null);
      if (groupRef) groupRef.current = null;
      return;
    }
    const built = buildCamerasGroup(cameras, vision ?? EMPTY_VISION);
    setGroup(built);
    if (groupRef) groupRef.current = built;
    onGroupChangeRef.current?.();
    if (!managed) invalidate();
    return () => {
      if (groupRef && groupRef.current === built) groupRef.current = null;
      disposeFieldModel(built);
    };
    // Rebuild geometry only when the static camera list changes.
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [cameras, groupRef, managed, invalidate]);

  useEffect(() => {
    if (managed || !group || !vision) return;
    updateCamerasVisibility(group, vision);
    invalidate();
  }, [managed, group, vision, invalidate]);

  return group ? <primitive object={group}/> : null;
}

// Field-frame AprilTag quads colored by live/recorded visibility bitmasks.
export function AprilTagsMesh({
  tags,
  vision,
  groupRef,
  onGroupChange,
  managed = false
}: {
  tags: readonly SimSceneTag[];
  vision?: VisionVisibilityState;
  groupRef?: MutableRefObject<THREE.Group|null>;
  onGroupChange?: () => void;
  managed?: boolean;
}) {
  const {invalidate} = useThree();
  const [group, setGroup] = useState<THREE.Group|null>(null);
  const onGroupChangeRef = useRef(onGroupChange);
  onGroupChangeRef.current = onGroupChange;

  useEffect(() => {
    if (tags.length === 0) {
      setGroup(null);
      if (groupRef) groupRef.current = null;
      return;
    }
    const built = buildTagsGroup(tags, vision ?? EMPTY_VISION);
    setGroup(built);
    if (groupRef) groupRef.current = built;
    onGroupChangeRef.current?.();
    if (!managed) invalidate();
    return () => {
      if (groupRef && groupRef.current === built) groupRef.current = null;
      disposeFieldModel(built);
    };
    // Rebuild geometry only when the static tag list changes.
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [tags, groupRef, managed, invalidate]);

  useEffect(() => {
    if (managed || !group || !vision) return;
    updateTagsVisibility(group, vision);
    invalidate();
  }, [managed, group, vision, invalidate]);

  return group ? <primitive object={group}/> : null;
}

// Tracked 3D `/world/state` objects, velocities, and Canvas2D Track ID badges
// backed by a persistent `WorldObjectsPool` so steady ticks mutate transforms
// and visibility in place with zero geometry/material/CanvasTexture teardown.
export function WorldObjectsMesh({
  world,
  showMeta,
  stale = false,
  simPiecesActive = false,
  poolRef,
  onPoolChange,
  managed = false
}: {
  world?: WorldStateView;
  showMeta: boolean;
  stale?: boolean;
  simPiecesActive?: boolean;
  poolRef?: MutableRefObject<WorldObjectsPool|null>;
  onPoolChange?: () => void;
  managed?: boolean;
}) {
  const {invalidate} = useThree();
  const [group, setGroup] = useState<THREE.Group|null>(null);
  const ownedPoolRef = useRef<WorldObjectsPool|null>(null);
  const onPoolChangeRef = useRef(onPoolChange);
  onPoolChangeRef.current = onPoolChange;

  useEffect(() => {
    const pool = new WorldObjectsPool();
    ownedPoolRef.current = pool;
    if (poolRef) poolRef.current = pool;
    setGroup(pool.group);
    onPoolChangeRef.current?.();
    return () => {
      ownedPoolRef.current = null;
      if (poolRef && poolRef.current === pool) poolRef.current = null;
      pool.dispose();
    };
  }, [poolRef]);

  useEffect(() => {
    if (managed || !world || !ownedPoolRef.current) return;
    if (ownedPoolRef.current.update(world, {showMeta, stale, simPiecesActive})) {
      invalidate();
    }
  }, [managed, world, showMeta, stale, simPiecesActive, invalidate]);

  return group ? <primitive object={group}/> : null;
}

// Arbitrary 2D & 3D telemetry pose overlays backed by a persistent
// `ArbitraryPosesPool` so steady ticks mutate transforms, visibility, opacity,
// and pre-allocated trail buffers in place with zero per-frame allocations.
export function ArbitraryPosesMesh({
  robotGeom,
  poolRef,
  onPoolChange
}: {
  robotGeom: SimSceneRobot;
  poolRef?: MutableRefObject<ArbitraryPosesPool|null>;
  onPoolChange?: () => void;
}) {
  const {invalidate} = useThree();
  const [group, setGroup] = useState<THREE.Group|null>(null);
  const ownedPoolRef = useRef<ArbitraryPosesPool|null>(null);
  const robotGeomRef = useRef(robotGeom);
  robotGeomRef.current = robotGeom;
  const onPoolChangeRef = useRef(onPoolChange);
  onPoolChangeRef.current = onPoolChange;

  useEffect(() => {
    const pool = new ArbitraryPosesPool(robotGeomRef.current);
    ownedPoolRef.current = pool;
    if (poolRef) poolRef.current = pool;
    setGroup(pool.group);
    onPoolChangeRef.current?.();
    return () => {
      ownedPoolRef.current = null;
      if (poolRef && poolRef.current === pool) poolRef.current = null;
      pool.dispose();
    };
  }, [poolRef]);

  useEffect(() => {
    if (ownedPoolRef.current?.setRobotGeometry(robotGeom)) {
      invalidate();
    }
  }, [robotGeom, invalidate]);

  return group ? <primitive object={group}/> : null;
}

// Enough that a ball's outline is round with the camera close to the robot.
const PIECE_RADIAL_SEGMENTS = 48;

// Persistent instanced meshes (spheres + solid cylinders + hollow tubes) for
// MuJoCo game pieces, allocated once and updated in place without subscribing
// to React state when `meshRef` is driven by an imperative scene controller.
export function GamePiecesMesh({
  meshRef,
  onMeshChange
}: {
  meshRef?: MutableRefObject<PiecesMeshTargets|null>;
  onMeshChange?: () => void;
}) {
  const [group, setGroup] = useState<THREE.Group|null>(null);
  const onMeshChangeRef = useRef(onMeshChange);
  onMeshChangeRef.current = onMeshChange;

  useEffect(() => {
    const makeInstanced = (geometry: THREE.BufferGeometry, name: string) => {
      const material = new THREE.MeshStandardMaterial({color: '#ffffff'});
      const instanced = new THREE.InstancedMesh(geometry, material, MAX_PIECES);
      instanced.name = name;
      instanced.count = 0;
      instanced.frustumCulled = false;
      instanced.instanceColor =
          new THREE.InstancedBufferAttribute(new Float32Array(MAX_PIECES * 3).fill(1), 3);
      return instanced;
    };
    const spheres = makeInstanced(
        new THREE.SphereGeometry(1, PIECE_RADIAL_SEGMENTS, PIECE_RADIAL_SEGMENTS / 2),
        'game-pieces-spheres');
    const cylinders = makeInstanced(
        new THREE.CylinderGeometry(1, 1, 1, PIECE_RADIAL_SEGMENTS), 'game-pieces-cylinders');
    const tubes = makeInstanced(buildHollowTubeGeometry(), 'game-pieces-tubes');
    const root = new THREE.Group();
    root.name = 'game-pieces';
    root.add(spheres, cylinders, tubes);
    const targets: PiecesMeshTargets = {spheres, cylinders, tubes};
    setGroup(root);
    if (meshRef) meshRef.current = targets;
    onMeshChangeRef.current?.();
    return () => {
      if (meshRef && meshRef.current === targets) meshRef.current = null;
      spheres.geometry.dispose();
      (spheres.material as THREE.Material).dispose();
      spheres.dispose();
      cylinders.geometry.dispose();
      (cylinders.material as THREE.Material).dispose();
      cylinders.dispose();
      tubes.geometry.dispose();
      (tubes.material as THREE.Material).dispose();
      tubes.dispose();
    };
  }, [meshRef]);

  return group ? <primitive object={group}/> : null;
}

// The game pieces in play, instanced spheres, cylinders, and hollow tubes.
export function GamePieces() {
  const pieces = usePieces();
  const {invalidate} = useThree();
  const meshRef = useRef<PiecesMeshTargets|null>(null);
  const interpRef = useRef<PiecesInterpolator|null>(null);
  const interp = interpRef.current ?? (interpRef.current = new PiecesInterpolator());

  useEffect(() => {
    const targets = meshRef.current;
    if (!targets) return;
    interp.setTarget(pieces, 0, false, targets);
    invalidate();
  }, [pieces, interp, invalidate]);

  return <GamePiecesMesh meshRef={meshRef}/>;
}
