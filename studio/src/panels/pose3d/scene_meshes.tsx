// React Three Fiber scene sub-meshes for the 3D spatial viewport.

import {useEffect, useRef, useState} from 'react';
import {useThree} from '@react-three/fiber';
import * as THREE from 'three';

import {usePieces} from '../../data/hooks';
import {MAX_PIECES, pieceMatrices} from '../../data/pieces';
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
import {buildFieldSceneGroup} from './scene_geometry';
import {
  advanceWheelSpins,
  buildPoseGhostGroup,
  buildRobotBodyGroup,
  buildSwerveModulesGroup,
  updateSwerveModulesGroup
} from './swerve_robot';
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
  channels,
  timestampNs,
  enabled
}: {
  model: THREE.Group;
  rig: MechanismRig;
  channels: Readonly<Record<string, number>>|null;
  timestampNs: string|null;
  enabled: boolean;
}) {
  const {invalidate} = useThree();
  useEffect(() => {
    updateRobotMechanisms(rig, channels, timestampNs, enabled);
    invalidate();
  }, [rig, channels, timestampNs, enabled, invalidate]);
  useEffect(() => () => {
    resetRobotMechanisms(rig);
  }, [rig]);
  return <primitive object={model}/>;
}

// Robot structural chassis body (frame + bumper + heading chevron), disposed
// cleanly on geometry or staleness change.
export function RobotBodyMesh({robot, stale}: {robot: SimSceneRobot; stale: boolean}) {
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
export function SwerveModulesMesh({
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
export function PoseGhostMesh({robot, kind}: {robot: SimSceneRobot; kind: GhostKind}) {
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
export function CameraFrustumsMesh({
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
export function AprilTagsMesh({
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
export function WorldObjectsMesh({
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
export function GamePieces() {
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
