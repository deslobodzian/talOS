// Persistent Three.js object pool for `/world/state` tracked objects in Z-up
// field coordinates (+X toward the Blue wall, +Y left, +Z up). Re-exports the disposable
// builders and badge pool from `./world_object_builders` for callers/tests.

import * as THREE from 'three';

import {
  DEFAULT_OBJECTIVE_RADIUS_M,
  DEFAULT_PIECE_RADIUS_M,
  DEFAULT_ROBOT_RADIUS_M,
  MAX_WORLD_OBJECTS,
  WORLD_OBJECT_CLASS,
  WORLD_TRACKING_STATE,
  type WorldObjectEntry,
  type WorldStateView
} from '../../data/world_state';
import type {PiecesSnapshot} from '../../data/pieces';
import {
  BADGE_SCALE_X_M,
  BADGE_SCALE_Y_M,
  BADGE_Z_OFFSET_M,
  CHEVRON_HEIGHT_OFFSET_M,
  CHEVRON_LENGTH_RATIO,
  CHEVRON_RADIUS_RATIO,
  effectiveRadius,
  MAX_VELOCITY_ARROW_M,
  MIN_VELOCITY_SPEED_MPS,
  OBJECTIVE_CORE_OPACITY,
  OBJECTIVE_STALE_OPACITY,
  PIECE_HALO_CONFIRMED_OPACITY,
  PIECE_HALO_EMISSIVE,
  PIECE_HALO_RADIUS_SCALE,
  PIECE_HALO_STALE_OPACITY,
  PIECE_HALO_TENTATIVE_OPACITY,
  PIECE_STALE_OPACITY,
  PIECE_TENTATIVE_OPACITY,
  ROBOT_BUMPER_OPACITY_CONFIRMED,
  ROBOT_BUMPER_OPACITY_TENTATIVE,
  ROBOT_EXTENT_SCALE,
  ROBOT_HEIGHT_M,
  ROBOT_MIN_SIDE_M,
  ROBOT_STALE_OPACITY,
  TrackBadgePool,
  UP_VECTOR,
  VELOCITY_CONE_HEIGHT_M,
  VELOCITY_CONE_RADIUS_M,
  VELOCITY_LOOKAHEAD_S,
  WORLD_COLORS
} from './world_object_builders';
import {trackedPieceClass, TrackedPieceShapes} from './world_piece_shapes';

export {
  buildWorldObjectsGroup,
  createTrackIdTexture,
  disposeObject3D,
  MAX_VELOCITY_ARROW_M,
  MIN_VELOCITY_SPEED_MPS,
  PIECE_HALO_CONFIRMED_OPACITY,
  PIECE_HALO_RADIUS_SCALE,
  PIECE_HALO_STALE_OPACITY,
  PIECE_HALO_TENTATIVE_OPACITY,
  TrackBadgePool,
  VELOCITY_LOOKAHEAD_S,
  WORLD_COLORS,
  type WorldObjectsOptions
} from './world_object_builders';

// Hysteresis window preventing Confirmed <-> Coasted opacity strobing across
// brief missed vision frames, plus hold-last-value grace preventing pool and
// Canvas2D badge teardown on a transient absent `/world/state` tick.
export const WORLD_COAST_HYSTERESIS_MS = 250;
export const WORLD_ABSENT_GRACE_MS = 250;

type RobotMaterialSet = {
  body: THREE.MeshStandardMaterial;
  edge: THREE.LineBasicMaterial;
  chevron: THREE.MeshStandardMaterial;
};

type ObjectiveMaterialSet = {
  core: THREE.MeshStandardMaterial;
  wire: THREE.LineBasicMaterial;
};

type VelocityMaterialSet = {
  line: THREE.LineBasicMaterial;
  tip: THREE.MeshStandardMaterial;
};

type RobotPoolEntry = {
  group: THREE.Group;
  body: THREE.Mesh;
  edges: THREE.LineSegments;
  chevron: THREE.Mesh;
  objectClass: number;
  x: number;
  y: number;
  z: number;
  yaw: number;
  side: number;
  matKey: string;
};

type ObjectivePoolEntry = {
  group: THREE.Group;
  core: THREE.Mesh;
  wire: THREE.LineSegments;
  x: number;
  y: number;
  z: number;
  radius: number;
  matKey: string;
};

type VelocityPoolEntry = {
  group: THREE.Group;
  line: THREE.LineSegments;
  lineGeo: THREE.BufferGeometry;
  posAttr: THREE.Float32BufferAttribute;
  tip: THREE.Mesh;
  visible: boolean;
  sx: number;
  sy: number;
  sz: number;
  ex: number;
  ey: number;
  ez: number;
  ux: number;
  uy: number;
  uz: number;
  stale: boolean;
};

type BadgePoolEntry = {
  sprite: THREE.Sprite;
  material: THREE.SpriteMaterial;
  visible: boolean;
  x: number;
  y: number;
  z: number;
  opacity: number;
};

const EMPTY_ID_SET: ReadonlySet<number> = new Set();

// Persistent Three.js object pool for `/world/state`: maintains shared unit
// geometries, cached materials, persistent `InstancedMesh` buffers, and a
// `TrackBadgePool` across telemetry ticks. Steady ticks mutate transforms and
// visibility in place with zero geometry/material/CanvasTexture allocations.
export class WorldObjectsPool {
  readonly group: THREE.Group;
  readonly badgePool: TrackBadgePool;
  private readonly ownsBadgePool: boolean;

  private readonly unitSphereGeo: THREE.SphereGeometry;
  private readonly unitBoxGeo: THREE.BoxGeometry;
  private readonly unitBoxEdgeGeo: THREE.EdgesGeometry;
  private readonly unitChevronGeo: THREE.ConeGeometry;
  private readonly unitOctaGeo: THREE.OctahedronGeometry;
  private readonly unitOctaEdgeGeo: THREE.EdgesGeometry;
  private readonly velocityConeGeo: THREE.ConeGeometry;

  private readonly confirmedPieceMat: THREE.MeshStandardMaterial;
  private readonly tentativePieceMat: THREE.MeshStandardMaterial;
  private readonly confirmedPiecesMesh: THREE.InstancedMesh;
  private readonly tentativePiecesMesh: THREE.InstancedMesh;

  // The pieces whose type the simulator lists; the meshes above draw the rest.
  private readonly confirmedShapes = new TrackedPieceShapes('world-typed-pieces-confirmed');
  private readonly tentativeShapes = new TrackedPieceShapes('world-typed-pieces-tentative');

  private readonly robotMaterials = new Map<string, RobotMaterialSet>();
  private readonly objectiveMaterials = new Map<string, ObjectiveMaterialSet>();
  private readonly velocityMaterials = new Map<boolean, VelocityMaterialSet>();

  private readonly robots = new Map<number, RobotPoolEntry>();
  private readonly objectives = new Map<number, ObjectivePoolEntry>();
  private readonly velocities = new Map<number, VelocityPoolEntry>();
  private readonly badges = new Map<number, BadgePoolEntry>();

  private readonly _activeIds = new Set<number>();
  private readonly _confirmedPieces: WorldObjectEntry[] = [];
  private readonly _tentativePieces: WorldObjectEntry[] = [];
  private readonly _confirmedTyped: WorldObjectEntry[] = [];
  private readonly _tentativeTyped: WorldObjectEntry[] = [];
  private readonly _dirVec = new THREE.Vector3();
  private readonly trackConfirmState =
      new Map<number, {confirmed: boolean; coastedSinceMs: number|null}>();
  private absentSinceMs: number|null = null;
  private hasActiveWorld = false;

  private disposed = false;

  constructor(badgePool?: TrackBadgePool) {
    this.group = new THREE.Group();
    this.group.name = 'world-objects';
    this.group.visible = false;
    this.ownsBadgePool = !badgePool;
    this.badgePool = badgePool ?? new TrackBadgePool();

    this.unitSphereGeo = new THREE.SphereGeometry(1, 16, 12);
    this.unitBoxGeo = new THREE.BoxGeometry(1, 1, 1);
    this.unitBoxEdgeGeo = new THREE.EdgesGeometry(this.unitBoxGeo);
    this.unitChevronGeo = new THREE.ConeGeometry(1, 1, 4);
    this.unitChevronGeo.rotateZ(-Math.PI / 2);
    this.unitOctaGeo = new THREE.OctahedronGeometry(1, 0);
    this.unitOctaEdgeGeo = new THREE.EdgesGeometry(this.unitOctaGeo);
    this.velocityConeGeo = new THREE.ConeGeometry(
        VELOCITY_CONE_RADIUS_M, VELOCITY_CONE_HEIGHT_M, 8);

    this.confirmedPieceMat = new THREE.MeshStandardMaterial({
      color: WORLD_COLORS.pieceConfirmed,
      roughness: 0.45,
      metalness: 0.1,
      transparent: false,
      opacity: 1
    });
    this.confirmedPiecesMesh = new THREE.InstancedMesh(
        this.unitSphereGeo, this.confirmedPieceMat, MAX_WORLD_OBJECTS);
    this.confirmedPiecesMesh.name = 'world-game-pieces-confirmed';
    this.confirmedPiecesMesh.frustumCulled = false;
    this.confirmedPiecesMesh.count = 0;
    this.confirmedPiecesMesh.visible = false;
    this.group.add(this.confirmedPiecesMesh);

    this.tentativePieceMat = new THREE.MeshStandardMaterial({
      color: WORLD_COLORS.pieceTentative,
      roughness: 0.45,
      metalness: 0.1,
      transparent: true,
      depthWrite: false,
      opacity: PIECE_TENTATIVE_OPACITY
    });
    this.tentativePiecesMesh = new THREE.InstancedMesh(
        this.unitSphereGeo, this.tentativePieceMat, MAX_WORLD_OBJECTS);
    this.tentativePiecesMesh.name = 'world-game-pieces-tentative';
    this.tentativePiecesMesh.frustumCulled = false;
    this.tentativePiecesMesh.count = 0;
    this.tentativePiecesMesh.visible = false;
    this.group.add(this.tentativePiecesMesh);
    this.group.add(this.confirmedShapes.group, this.tentativeShapes.group);
  }

  private getRobotMaterials(
      colorHex: string,
      confirmed: boolean,
      stale: boolean): {key: string; mats: RobotMaterialSet} {
    const key = `${colorHex}:${confirmed ? 1 : 0}:${stale ? 1 : 0}`;
    let mats = this.robotMaterials.get(key);
    if (!mats) {
      const opacity = stale ? ROBOT_STALE_OPACITY :
          confirmed ? ROBOT_BUMPER_OPACITY_CONFIRMED : ROBOT_BUMPER_OPACITY_TENTATIVE;
      mats = {
        body: new THREE.MeshStandardMaterial({
          color: colorHex,
          roughness: 0.5,
          metalness: 0.2,
          transparent: true,
          opacity: opacity * 0.45
        }),
        edge: new THREE.LineBasicMaterial({
          color: colorHex,
          transparent: true,
          opacity
        }),
        chevron: new THREE.MeshStandardMaterial({
          color: colorHex,
          roughness: 0.35,
          metalness: 0.15,
          transparent: true,
          opacity
        })
      };
      this.robotMaterials.set(key, mats);
    }
    return {key, mats};
  }

  private getObjectiveMaterials(
      confirmed: boolean,
      stale: boolean): {key: string; mats: ObjectiveMaterialSet} {
    const key = `${confirmed ? 1 : 0}:${stale ? 1 : 0}`;
    let mats = this.objectiveMaterials.get(key);
    if (!mats) {
      mats = {
        core: new THREE.MeshStandardMaterial({
          color: WORLD_COLORS.objective,
          roughness: 0.35,
          metalness: 0.25,
          transparent: true,
          opacity: stale ? OBJECTIVE_STALE_OPACITY :
              confirmed ? OBJECTIVE_CORE_OPACITY : OBJECTIVE_STALE_OPACITY
        }),
        wire: new THREE.LineBasicMaterial({
          color: WORLD_COLORS.objectiveWire,
          transparent: true,
          opacity: stale ? 0.35 : confirmed ? 0.95 : 0.55
        })
      };
      this.objectiveMaterials.set(key, mats);
    }
    return {key, mats};
  }

  private getVelocityMaterials(stale: boolean): VelocityMaterialSet {
    let mats = this.velocityMaterials.get(stale);
    if (!mats) {
      const opacity = stale ? 0.35 : 0.92;
      mats = {
        line: new THREE.LineBasicMaterial({
          color: WORLD_COLORS.velocity,
          transparent: true,
          opacity
        }),
        tip: new THREE.MeshStandardMaterial({
          color: WORLD_COLORS.velocity,
          roughness: 0.4,
          metalness: 0.1,
          transparent: true,
          opacity
        })
      };
      this.velocityMaterials.set(stale, mats);
    }
    return mats;
  }

  private updatePiecesMesh(
      mesh: THREE.InstancedMesh,
      mat: THREE.MeshStandardMaterial,
      items: readonly WorldObjectEntry[],
      transparent: boolean,
      depthWrite: boolean,
      opacity: number,
      radiusScale: number,
      emissiveHex = '#000000',
      emissiveIntensity = 0): boolean {
    let dirty = false;
    const count = Math.min(MAX_WORLD_OBJECTS, items.length);
    const shouldBeVisible = count > 0;
    if (mesh.visible !== shouldBeVisible) {
      mesh.visible = shouldBeVisible;
      dirty = true;
    }
    if (mesh.count !== count) {
      mesh.count = count;
      dirty = true;
    }
    if (mat.transparent !== transparent || mat.depthWrite !== depthWrite) {
      mat.transparent = transparent;
      mat.depthWrite = depthWrite;
      mat.needsUpdate = true;
      dirty = true;
    }
    if (mat.opacity !== opacity) {
      mat.opacity = opacity;
      dirty = true;
    }
    if (mat.emissiveIntensity !== emissiveIntensity ||
        ('#' + mat.emissive.getHexString()) !== emissiveHex) {
      mat.emissive.set(emissiveHex);
      mat.emissiveIntensity = emissiveIntensity;
      dirty = true;
    }
    if (count === 0) return dirty;

    const arr = mesh.instanceMatrix.array as Float32Array;
    let matrixChanged = false;
    for (let i = 0; i < count; i++) {
      const obj = items[i];
      const r = Math.fround(effectiveRadius(obj, DEFAULT_PIECE_RADIUS_M) * radiusScale);
      const px = Math.fround(obj.x_m);
      const py = Math.fround(obj.y_m);
      const pz = Math.fround(obj.z_m);
      const m = 16 * i;
      if (arr[m] !== r || arr[m + 5] !== r || arr[m + 10] !== r ||
          arr[m + 12] !== px || arr[m + 13] !== py ||
          arr[m + 14] !== pz || arr[m + 15] !== 1 ||
          arr[m + 1] !== 0 || arr[m + 2] !== 0 || arr[m + 3] !== 0 ||
          arr[m + 4] !== 0 || arr[m + 6] !== 0 || arr[m + 7] !== 0 ||
          arr[m + 8] !== 0 || arr[m + 9] !== 0 || arr[m + 11] !== 0) {
        arr.fill(0, m, m + 16);
        arr[m] = r;
        arr[m + 5] = r;
        arr[m + 10] = r;
        arr[m + 12] = px;
        arr[m + 13] = py;
        arr[m + 14] = pz;
        arr[m + 15] = 1;
        matrixChanged = true;
      }
    }
    if (matrixChanged) {
      mesh.instanceMatrix.needsUpdate = true;
      dirty = true;
    }
    return dirty;
  }

  private resolveConfirmed(
      obj: WorldObjectEntry,
      nowMs: number|undefined,
      coastHysteresisMs: number): boolean {
    if (obj.tracking_state === WORLD_TRACKING_STATE.Confirmed) {
      this.trackConfirmState.set(obj.track_id, {confirmed: true, coastedSinceMs: null});
      return true;
    }
    if (obj.tracking_state === WORLD_TRACKING_STATE.Coasted) {
      const prev = this.trackConfirmState.get(obj.track_id);
      if (prev && prev.confirmed && coastHysteresisMs > 0 &&
          nowMs !== undefined && Number.isFinite(nowMs)) {
        if (prev.coastedSinceMs === null) prev.coastedSinceMs = nowMs;
        if (nowMs - prev.coastedSinceMs < coastHysteresisMs) return true;
        prev.confirmed = false;
      }
      return false;
    }
    this.trackConfirmState.set(obj.track_id, {confirmed: false, coastedSinceMs: null});
    return false;
  }

  private updateRobotEntry(
      obj: WorldObjectEntry,
      colorHex: string,
      confirmed: boolean,
      stale: boolean): boolean {
    const {key: matKey, mats} = this.getRobotMaterials(colorHex, confirmed, stale);
    const radius = effectiveRadius(obj, DEFAULT_ROBOT_RADIUS_M);
    const side = Math.max(ROBOT_MIN_SIDE_M, radius * ROBOT_EXTENT_SCALE);

    let entry = this.robots.get(obj.track_id);
    let dirty = false;
    if (!entry) {
      const group = new THREE.Group();
      group.name = `world-robot-${obj.track_id}`;
      const body = new THREE.Mesh(this.unitBoxGeo, mats.body);
      const edges = new THREE.LineSegments(this.unitBoxEdgeGeo, mats.edge);
      const chevron = new THREE.Mesh(this.unitChevronGeo, mats.chevron);
      chevron.name = `world-robot-chevron-${obj.track_id}`;
      group.add(body, edges, chevron);
      this.group.add(group);
      entry = {
        group,
        body,
        edges,
        chevron,
        objectClass: obj.object_class,
        x: NaN,
        y: NaN,
        z: NaN,
        yaw: NaN,
        side: NaN,
        matKey
      };
      this.robots.set(obj.track_id, entry);
      dirty = true;
    }

    if (entry.matKey !== matKey) {
      entry.body.material = mats.body;
      entry.edges.material = mats.edge;
      entry.chevron.material = mats.chevron;
      entry.matKey = matKey;
      dirty = true;
    }
    if (entry.x !== obj.x_m || entry.y !== obj.y_m || entry.z !== obj.z_m) {
      entry.group.position.set(obj.x_m, obj.y_m, obj.z_m);
      entry.x = obj.x_m;
      entry.y = obj.y_m;
      entry.z = obj.z_m;
      dirty = true;
    }
    if (entry.yaw !== obj.yaw_rad) {
      entry.group.rotation.set(0, 0, obj.yaw_rad, 'ZYX');
      entry.yaw = obj.yaw_rad;
      dirty = true;
    }
    if (entry.side !== side) {
      entry.body.scale.set(side, side, ROBOT_HEIGHT_M);
      entry.edges.scale.set(side, side, ROBOT_HEIGHT_M);
      const chevronLen = side * CHEVRON_LENGTH_RATIO;
      const chevronRad = side * CHEVRON_RADIUS_RATIO;
      entry.chevron.scale.set(chevronLen, chevronRad, chevronRad);
      entry.chevron.position.set(
          side * 0.2, 0, ROBOT_HEIGHT_M * 0.5 + CHEVRON_HEIGHT_OFFSET_M);
      entry.side = side;
      dirty = true;
    }
    entry.objectClass = obj.object_class;
    return dirty;
  }

  private updateObjectiveEntry(
      obj: WorldObjectEntry,
      confirmed: boolean,
      stale: boolean): boolean {
    const {key: matKey, mats} = this.getObjectiveMaterials(confirmed, stale);
    const radius = effectiveRadius(obj, DEFAULT_OBJECTIVE_RADIUS_M);

    let entry = this.objectives.get(obj.track_id);
    let dirty = false;
    if (!entry) {
      const group = new THREE.Group();
      group.name = `world-objective-${obj.track_id}`;
      const core = new THREE.Mesh(this.unitOctaGeo, mats.core);
      const wire = new THREE.LineSegments(this.unitOctaEdgeGeo, mats.wire);
      group.add(core, wire);
      this.group.add(group);
      entry = {
        group,
        core,
        wire,
        x: NaN,
        y: NaN,
        z: NaN,
        radius: NaN,
        matKey
      };
      this.objectives.set(obj.track_id, entry);
      dirty = true;
    }

    if (entry.matKey !== matKey) {
      entry.core.material = mats.core;
      entry.wire.material = mats.wire;
      entry.matKey = matKey;
      dirty = true;
    }
    if (entry.x !== obj.x_m || entry.y !== obj.y_m || entry.z !== obj.z_m) {
      entry.group.position.set(obj.x_m, obj.y_m, obj.z_m);
      entry.x = obj.x_m;
      entry.y = obj.y_m;
      entry.z = obj.z_m;
      dirty = true;
    }
    if (entry.radius !== radius) {
      entry.core.scale.setScalar(radius);
      entry.wire.scale.setScalar(radius);
      entry.radius = radius;
      dirty = true;
    }
    return dirty;
  }

  private updateVelocityEntry(
      obj: WorldObjectEntry,
      showMeta: boolean,
      stale: boolean): boolean {
    const speed = showMeta ? Math.hypot(obj.vx_mps, obj.vy_mps, obj.vz_mps) : 0;
    const active = showMeta && Number.isFinite(speed) && speed > MIN_VELOCITY_SPEED_MPS;
    let entry = this.velocities.get(obj.track_id);

    if (!active) {
      if (!entry || !entry.visible) return false;
      entry.group.visible = false;
      entry.visible = false;
      return true;
    }

    const len = Math.min(MAX_VELOCITY_ARROW_M, speed * VELOCITY_LOOKAHEAD_S);
    const ux = obj.vx_mps / speed;
    const uy = obj.vy_mps / speed;
    const uz = obj.vz_mps / speed;
    const ex = obj.x_m + ux * len;
    const ey = obj.y_m + uy * len;
    const ez = obj.z_m + uz * len;
    const mats = this.getVelocityMaterials(stale);

    let dirty = false;
    if (!entry) {
      const group = new THREE.Group();
      group.name = `world-velocity-${obj.track_id}`;
      const lineGeo = new THREE.BufferGeometry();
      const posAttr = new THREE.Float32BufferAttribute(new Float32Array(6), 3);
      lineGeo.setAttribute('position', posAttr);
      const line = new THREE.LineSegments(lineGeo, mats.line);
      line.frustumCulled = false;
      const tip = new THREE.Mesh(this.velocityConeGeo, mats.tip);
      group.add(line, tip);
      this.group.add(group);
      entry = {
        group,
        line,
        lineGeo,
        posAttr,
        tip,
        visible: true,
        sx: NaN,
        sy: NaN,
        sz: NaN,
        ex: NaN,
        ey: NaN,
        ez: NaN,
        ux: NaN,
        uy: NaN,
        uz: NaN,
        stale
      };
      this.velocities.set(obj.track_id, entry);
      dirty = true;
    }

    if (!entry.visible) {
      entry.group.visible = true;
      entry.visible = true;
      dirty = true;
    }
    if (entry.stale !== stale) {
      entry.line.material = mats.line;
      entry.tip.material = mats.tip;
      entry.stale = stale;
      dirty = true;
    }
    if (entry.sx !== obj.x_m || entry.sy !== obj.y_m || entry.sz !== obj.z_m ||
        entry.ex !== ex || entry.ey !== ey || entry.ez !== ez) {
      const arr = entry.posAttr.array as Float32Array;
      arr[0] = obj.x_m;
      arr[1] = obj.y_m;
      arr[2] = obj.z_m;
      arr[3] = ex;
      arr[4] = ey;
      arr[5] = ez;
      entry.posAttr.needsUpdate = true;
      entry.tip.position.set(ex, ey, ez);
      entry.sx = obj.x_m;
      entry.sy = obj.y_m;
      entry.sz = obj.z_m;
      entry.ex = ex;
      entry.ey = ey;
      entry.ez = ez;
      dirty = true;
    }
    if (entry.ux !== ux || entry.uy !== uy || entry.uz !== uz) {
      this._dirVec.set(ux, uy, uz);
      entry.tip.quaternion.setFromUnitVectors(UP_VECTOR, this._dirVec);
      entry.ux = ux;
      entry.uy = uy;
      entry.uz = uz;
      dirty = true;
    }
    return dirty;
  }

  private updateBadgeEntry(
      obj: WorldObjectEntry,
      showMeta: boolean,
      stale: boolean): boolean {
    let entry = this.badges.get(obj.track_id);
    if (!showMeta) {
      if (!entry || !entry.visible) return false;
      entry.sprite.visible = false;
      entry.visible = false;
      return true;
    }

    const opacity = stale ? 0.45 : 0.95;
    const r = effectiveRadius(
        obj,
        obj.object_class === WORLD_OBJECT_CLASS.GamePiece ?
            DEFAULT_PIECE_RADIUS_M :
            obj.object_class === WORLD_OBJECT_CLASS.FieldObjective ?
                DEFAULT_OBJECTIVE_RADIUS_M :
                DEFAULT_ROBOT_RADIUS_M);
    const bz = obj.z_m + r + BADGE_Z_OFFSET_M;

    let dirty = false;
    if (!entry) {
      const texture = this.badgePool.acquire(obj.track_id);
      const material = new THREE.SpriteMaterial({
        map: texture,
        transparent: true,
        opacity,
        depthTest: false
      });
      const sprite = new THREE.Sprite(material);
      sprite.name = `track-id-${obj.track_id}`;
      sprite.userData = {trackId: obj.track_id, label: `#${obj.track_id}`};
      sprite.scale.set(BADGE_SCALE_X_M, BADGE_SCALE_Y_M, 1);
      this.group.add(sprite);
      entry = {
        sprite,
        material,
        visible: true,
        x: NaN,
        y: NaN,
        z: NaN,
        opacity
      };
      this.badges.set(obj.track_id, entry);
      dirty = true;
    }

    if (!entry.visible) {
      entry.sprite.visible = true;
      entry.visible = true;
      dirty = true;
    }
    if (entry.opacity !== opacity) {
      entry.material.opacity = opacity;
      entry.opacity = opacity;
      dirty = true;
    }
    if (entry.x !== obj.x_m || entry.y !== obj.y_m || entry.z !== bz) {
      entry.sprite.position.set(obj.x_m, obj.y_m, bz);
      entry.x = obj.x_m;
      entry.y = obj.y_m;
      entry.z = bz;
      dirty = true;
    }
    return dirty;
  }

  private removeRobot(id: number): boolean {
    const entry = this.robots.get(id);
    if (!entry) return false;
    this.group.remove(entry.group);
    this.robots.delete(id);
    return true;
  }

  private removeObjective(id: number): boolean {
    const entry = this.objectives.get(id);
    if (!entry) return false;
    this.group.remove(entry.group);
    this.objectives.delete(id);
    return true;
  }

  private removeVelocity(id: number): boolean {
    const entry = this.velocities.get(id);
    if (!entry) return false;
    this.group.remove(entry.group);
    entry.lineGeo.dispose();
    this.velocities.delete(id);
    return true;
  }

  private removeBadge(id: number): boolean {
    const entry = this.badges.get(id);
    if (!entry) return false;
    this.group.remove(entry.sprite);
    entry.material.map = null;
    entry.material.dispose();
    this.badges.delete(id);
    return true;
  }

  private pruneRetired(activeIds: ReadonlySet<number>): boolean {
    let dirty = false;
    for (const id of this.robots.keys()) {
      if (!activeIds.has(id) && this.removeRobot(id)) dirty = true;
    }
    for (const id of this.objectives.keys()) {
      if (!activeIds.has(id) && this.removeObjective(id)) dirty = true;
    }
    for (const id of this.velocities.keys()) {
      if (!activeIds.has(id) && this.removeVelocity(id)) dirty = true;
    }
    for (const id of this.badges.keys()) {
      if (!activeIds.has(id) && this.removeBadge(id)) dirty = true;
    }
    for (const id of this.trackConfirmState.keys()) {
      if (!activeIds.has(id)) this.trackConfirmState.delete(id);
    }
    this.badgePool.prune(activeIds);
    return dirty;
  }

  resetGrace(): void {
    this.absentSinceMs = null;
    this.trackConfirmState.clear();
  }

  update(
      world: WorldStateView,
      options: {
        showMeta: boolean;
        stale?: boolean;
        simPiecesActive?: boolean;
        // The simulated pieces, whose types give tracked pieces their looks.
        pieces?: PiecesSnapshot|null;
        nowMs?: number;
        coastHysteresisMs?: number;
        absentGraceMs?: number;
      }): boolean {
    if (this.disposed) return false;
    let dirty = false;
    const nowMs = options.nowMs;
    const hasLiveClock = nowMs !== undefined && Number.isFinite(nowMs);
    const coastHysteresisMs = options.coastHysteresisMs ??
        (hasLiveClock ? WORLD_COAST_HYSTERESIS_MS : 0);
    const absentGraceMs = options.absentGraceMs ??
        (hasLiveClock ? WORLD_ABSENT_GRACE_MS : 0);

    const transientAbsent = !world.available || (!world.valid && world.objects.length === 0);
    if (transientAbsent && this.hasActiveWorld && hasLiveClock && absentGraceMs > 0) {
      if (this.absentSinceMs === null) this.absentSinceMs = nowMs;
      if (nowMs - this.absentSinceMs < absentGraceMs) {
        return false;
      }
    }

    if (!world.available || world.objects.length === 0) {
      this.hasActiveWorld = false;
      this.absentSinceMs = null;
      if (this.group.visible) {
        this.group.visible = false;
        dirty = true;
      }
      if (this.updatePiecesMesh(
              this.confirmedPiecesMesh, this.confirmedPieceMat, [], false, true, 1, 1)) {
        dirty = true;
      }
      if (this.updatePiecesMesh(
              this.tentativePiecesMesh, this.tentativePieceMat, [], true, false,
              PIECE_TENTATIVE_OPACITY, 1)) {
        dirty = true;
      }
      if (this.confirmedShapes.clear()) dirty = true;
      if (this.tentativeShapes.clear()) dirty = true;
      if (this.pruneRetired(EMPTY_ID_SET)) dirty = true;
      return dirty;
    }

    this.hasActiveWorld = true;
    this.absentSinceMs = null;
    if (!this.group.visible) {
      this.group.visible = true;
      dirty = true;
    }

    const stale = options.stale === true || !world.valid;
    const halo = options.simPiecesActive === true;
    const radiusScale = halo ? PIECE_HALO_RADIUS_SCALE : 1;
    this._activeIds.clear();
    this._confirmedPieces.length = 0;
    this._tentativePieces.length = 0;
    this._confirmedTyped.length = 0;
    this._tentativeTyped.length = 0;

    for (const obj of world.objects) {
      this._activeIds.add(obj.track_id);
      const confirmed = this.resolveConfirmed(obj, nowMs, coastHysteresisMs);
      if (obj.object_class === WORLD_OBJECT_CLASS.GamePiece) {
        if (this.removeRobot(obj.track_id)) dirty = true;
        if (this.removeObjective(obj.track_id)) dirty = true;
        const typed = halo && trackedPieceClass(obj, options.pieces) !== null;
        if (confirmed) (typed ? this._confirmedTyped : this._confirmedPieces).push(obj);
        else (typed ? this._tentativeTyped : this._tentativePieces).push(obj);
      } else if (obj.object_class === WORLD_OBJECT_CLASS.RobotBlue) {
        if (this.removeObjective(obj.track_id)) dirty = true;
        if (this.updateRobotEntry(obj, WORLD_COLORS.robotBlue, confirmed, stale)) dirty = true;
      } else if (obj.object_class === WORLD_OBJECT_CLASS.RobotRed) {
        if (this.removeObjective(obj.track_id)) dirty = true;
        if (this.updateRobotEntry(obj, WORLD_COLORS.robotRed, confirmed, stale)) dirty = true;
      } else if (obj.object_class === WORLD_OBJECT_CLASS.FieldObjective) {
        if (this.removeRobot(obj.track_id)) dirty = true;
        if (this.updateObjectiveEntry(obj, confirmed, stale)) dirty = true;
      } else {
        if (this.removeRobot(obj.track_id)) dirty = true;
        if (this.removeObjective(obj.track_id)) dirty = true;
      }

      if (this.updateVelocityEntry(obj, options.showMeta, stale)) dirty = true;
      if (this.updateBadgeEntry(obj, options.showMeta, stale)) dirty = true;
    }

    if (this.updatePiecesMesh(
            this.confirmedPiecesMesh, this.confirmedPieceMat,
            this._confirmedPieces,
            halo || stale,
            !halo && !stale,
            halo ? (stale ? PIECE_HALO_STALE_OPACITY : PIECE_HALO_CONFIRMED_OPACITY) :
                   (stale ? PIECE_STALE_OPACITY : 1),
            radiusScale,
            halo && !stale ? PIECE_HALO_EMISSIVE : '#000000',
            halo && !stale ? 0.35 : 0)) {
      dirty = true;
    }
    if (this.updatePiecesMesh(
            this.tentativePiecesMesh, this.tentativePieceMat,
            this._tentativePieces,
            true,
            false,
            halo ? (stale ? PIECE_HALO_STALE_OPACITY : PIECE_HALO_TENTATIVE_OPACITY) :
                   (stale ? PIECE_STALE_OPACITY : PIECE_TENTATIVE_OPACITY),
            radiusScale)) {
      dirty = true;
    }
    if (this.confirmedShapes.update(
            this._confirmedTyped, options.pieces,
            stale ? PIECE_HALO_STALE_OPACITY : PIECE_HALO_CONFIRMED_OPACITY, radiusScale)) {
      dirty = true;
    }
    if (this.tentativeShapes.update(
            this._tentativeTyped, options.pieces,
            stale ? PIECE_HALO_STALE_OPACITY : PIECE_HALO_TENTATIVE_OPACITY, radiusScale)) {
      dirty = true;
    }

    if (this.pruneRetired(this._activeIds)) dirty = true;
    return dirty;
  }

  get activeEntryCount(): number {
    return this.robots.size + this.objectives.size + this.velocities.size + this.badges.size;
  }

  dispose(): void {
    if (this.disposed) return;
    this.disposed = true;
    this.pruneRetired(EMPTY_ID_SET);
    this.group.remove(this.confirmedPiecesMesh);
    this.group.remove(this.tentativePiecesMesh);
    this.group.remove(this.confirmedShapes.group);
    this.group.remove(this.tentativeShapes.group);
    this.confirmedPiecesMesh.dispose();
    this.tentativePiecesMesh.dispose();
    this.confirmedShapes.dispose();
    this.tentativeShapes.dispose();
    this.confirmedPieceMat.dispose();
    this.tentativePieceMat.dispose();

    for (const mats of this.robotMaterials.values()) {
      mats.body.dispose();
      mats.edge.dispose();
      mats.chevron.dispose();
    }
    this.robotMaterials.clear();

    for (const mats of this.objectiveMaterials.values()) {
      mats.core.dispose();
      mats.wire.dispose();
    }
    this.objectiveMaterials.clear();

    for (const mats of this.velocityMaterials.values()) {
      mats.line.dispose();
      mats.tip.dispose();
    }
    this.velocityMaterials.clear();

    this.unitSphereGeo.dispose();
    this.unitBoxGeo.dispose();
    this.unitBoxEdgeGeo.dispose();
    this.unitChevronGeo.dispose();
    this.unitOctaGeo.dispose();
    this.unitOctaEdgeGeo.dispose();
    this.velocityConeGeo.dispose();

    if (this.ownsBadgePool) {
      this.badgePool.dispose();
    }
  }
}
