// Three.js renderer and resource management for `/world/state` tracked objects
// in Z-up field coordinates (+X downfield, +Y left, +Z up).
//
// Zero CDN / zero external font dependencies: Track ID badges are rendered
// locally via Canvas2D onto `THREE.CanvasTexture` sprites (with a 1x1
// DataTexture fallback when Canvas2D is unavailable under Node SSR tests).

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
import {disposeGlbModel} from './glb_model';

export const WORLD_COLORS = {
  pieceConfirmed: '#f59e0b',
  pieceTentative: '#d97706',
  robotBlue: '#3b82f6',
  robotRed: '#ef4444',
  objective: '#10b981',
  objectiveWire: '#34d399',
  velocity: '#38bdf8'
} as const;

export const MIN_VELOCITY_SPEED_MPS = 0.05;
export const VELOCITY_LOOKAHEAD_S = 0.5;
export const MAX_VELOCITY_ARROW_M = 2.0;

const ROBOT_HEIGHT_M = 0.18;
const ROBOT_EXTENT_SCALE = 1.8;
const ROBOT_MIN_SIDE_M = 0.3;
const ROBOT_BUMPER_OPACITY_CONFIRMED = 0.72;
const ROBOT_BUMPER_OPACITY_TENTATIVE = 0.36;
const ROBOT_STALE_OPACITY = 0.28;
const PIECE_TENTATIVE_OPACITY = 0.55;
const PIECE_STALE_OPACITY = 0.32;
const OBJECTIVE_CORE_OPACITY = 0.45;
const OBJECTIVE_STALE_OPACITY = 0.25;
const CHEVRON_RADIUS_RATIO = 0.22;
const CHEVRON_LENGTH_RATIO = 0.48;
const CHEVRON_HEIGHT_OFFSET_M = 0.04;
const VELOCITY_CONE_RADIUS_M = 0.035;
const VELOCITY_CONE_HEIGHT_M = 0.11;
const BADGE_WIDTH_PX = 128;
const BADGE_HEIGHT_PX = 48;
const BADGE_CORNER_RADIUS_PX = 12;
const BADGE_SCALE_X_M = 0.52;
const BADGE_SCALE_Y_M = 0.195;
const BADGE_Z_OFFSET_M = 0.34;
const UP_VECTOR = new THREE.Vector3(0, 1, 0);

export type WorldObjectsOptions = {
  showMeta: boolean;
  stale?: boolean;
  badgePool?: TrackBadgePool;
};

// Disposes every geometry, material, non-pooled texture, and InstancedMesh
// reachable from `root`, each unique resource once.
export function disposeObject3D(root: THREE.Object3D): void {
  root.traverse(object => {
    if (object instanceof THREE.Sprite) {
      const mat = object.material;
      if (mat instanceof THREE.SpriteMaterial &&
          mat.map &&
          mat.map.userData?.pooledBadge === true) {
        // Leave pool-owned textures intact until `TrackBadgePool` retires them.
        mat.map = null;
      }
    }
  });
  disposeGlbModel(root);
}

// Generates a crisp local Canvas2D `THREE.Texture` badge (`#12`, `#15`, ...)
// with zero external fonts or network requests. Falls back to a 1x1 DataTexture
// in headless Node environments without Canvas2D.
export function createTrackIdTexture(
    trackId: number,
    label = `#${trackId}`,
    strokeColor = '#48e1cf'): THREE.Texture {
  if (typeof document !== 'undefined') {
    const canvas = document.createElement('canvas');
    canvas.width = BADGE_WIDTH_PX;
    canvas.height = BADGE_HEIGHT_PX;
    const ctx = canvas.getContext('2d');
    if (ctx) {
      ctx.clearRect(0, 0, canvas.width, canvas.height);
      ctx.fillStyle = 'rgba(11, 19, 30, 0.88)';
      ctx.strokeStyle = strokeColor;
      ctx.lineWidth = 3;
      const r = BADGE_CORNER_RADIUS_PX;
      const w = canvas.width - 4;
      const h = canvas.height - 4;
      ctx.beginPath();
      ctx.moveTo(2 + r, 2);
      ctx.lineTo(2 + w - r, 2);
      ctx.quadraticCurveTo(2 + w, 2, 2 + w, 2 + r);
      ctx.lineTo(2 + w, 2 + h - r);
      ctx.quadraticCurveTo(2 + w, 2 + h, 2 + w - r, 2 + h);
      ctx.lineTo(2 + r, 2 + h);
      ctx.quadraticCurveTo(2, 2 + h, 2, 2 + h - r);
      ctx.lineTo(2, 2 + r);
      ctx.quadraticCurveTo(2, 2, 2 + r, 2);
      ctx.closePath();
      ctx.fill();
      ctx.stroke();

      ctx.fillStyle = '#e6f1f8';
      ctx.font = '700 24px ui-monospace, SFMono-Regular, Menlo, monospace';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText(label, canvas.width / 2, canvas.height / 2 + 1);

      const texture = new THREE.CanvasTexture(canvas);
      texture.colorSpace = THREE.SRGBColorSpace;
      texture.needsUpdate = true;
      return texture;
    }
  }
  const fallback = new THREE.DataTexture(new Uint8Array([255, 255, 255, 255]), 1, 1);
  fallback.needsUpdate = true;
  return fallback;
}

// Pools `THREE.Texture` track badges by `track_id` across frames so live
// playback and `.tlog` scrubbing do not reallocate Canvas2D textures for steady
// tracks, recreating only when label/color changes and immediately disposing
// retired textures.
export class TrackBadgePool {
  private readonly textures = new Map<number, {texture: THREE.Texture; key: string}>();

  acquire(
      trackId: number,
      label = `#${trackId}`,
      strokeColor = '#48e1cf'): THREE.Texture {
    const key = `${label}\u0000${strokeColor}`;
    const existing = this.textures.get(trackId);
    if (existing) {
      if (existing.key === key) return existing.texture;
      existing.texture.dispose();
    }
    const tex = createTrackIdTexture(trackId, label, strokeColor);
    tex.userData.pooledBadge = true;
    this.textures.set(trackId, {texture: tex, key});
    return tex;
  }

  prune(activeTrackIds: ReadonlySet<number>): void {
    for (const [id, entry] of this.textures) {
      if (!activeTrackIds.has(id)) {
        entry.texture.dispose();
        this.textures.delete(id);
      }
    }
  }

  get size(): number {
    return this.textures.size;
  }

  dispose(): void {
    for (const entry of this.textures.values()) {
      entry.texture.dispose();
    }
    this.textures.clear();
  }
}

function isConfirmed(obj: WorldObjectEntry): boolean {
  return obj.tracking_state === WORLD_TRACKING_STATE.Confirmed;
}

function effectiveRadius(obj: WorldObjectEntry, fallback: number): number {
  return Number.isFinite(obj.radius_m) && obj.radius_m > 0 ? obj.radius_m : fallback;
}

function buildRobotGroup(
    obj: WorldObjectEntry,
    colorHex: string,
    stale: boolean): THREE.Group {
  const group = new THREE.Group();
  group.name = `world-robot-${obj.track_id}`;
  group.position.set(obj.x_m, obj.y_m, obj.z_m);
  group.rotation.set(0, 0, obj.yaw_rad, 'ZYX');

  const radius = effectiveRadius(obj, DEFAULT_ROBOT_RADIUS_M);
  const side = Math.max(ROBOT_MIN_SIDE_M, radius * ROBOT_EXTENT_SCALE);
  const confirmed = isConfirmed(obj);
  const opacity = stale ? ROBOT_STALE_OPACITY :
      confirmed ? ROBOT_BUMPER_OPACITY_CONFIRMED : ROBOT_BUMPER_OPACITY_TENTATIVE;

  const bodyGeo = new THREE.BoxGeometry(side, side, ROBOT_HEIGHT_M);
  const bodyMat = new THREE.MeshStandardMaterial({
    color: colorHex,
    roughness: 0.5,
    metalness: 0.2,
    transparent: true,
    opacity: opacity * 0.45
  });
  group.add(new THREE.Mesh(bodyGeo, bodyMat));

  const edgeGeo = new THREE.EdgesGeometry(bodyGeo);
  const edgeMat = new THREE.LineBasicMaterial({
    color: colorHex,
    transparent: true,
    opacity
  });
  group.add(new THREE.LineSegments(edgeGeo, edgeMat));

  // Heading chevron pointing along local +X (rotated by `yaw_rad` in field frame).
  const chevronLen = side * CHEVRON_LENGTH_RATIO;
  const chevronGeo = new THREE.ConeGeometry(side * CHEVRON_RADIUS_RATIO, chevronLen, 4);
  chevronGeo.rotateZ(-Math.PI / 2);
  const chevronMat = new THREE.MeshStandardMaterial({
    color: colorHex,
    roughness: 0.35,
    metalness: 0.15,
    transparent: true,
    opacity
  });
  const chevron = new THREE.Mesh(chevronGeo, chevronMat);
  chevron.name = `world-robot-chevron-${obj.track_id}`;
  chevron.position.set(side * 0.2, 0, ROBOT_HEIGHT_M * 0.5 + CHEVRON_HEIGHT_OFFSET_M);
  group.add(chevron);

  return group;
}

function buildObjectiveGroup(obj: WorldObjectEntry, stale: boolean): THREE.Group {
  const group = new THREE.Group();
  group.name = `world-objective-${obj.track_id}`;
  group.position.set(obj.x_m, obj.y_m, obj.z_m);

  const radius = effectiveRadius(obj, DEFAULT_OBJECTIVE_RADIUS_M);
  const confirmed = isConfirmed(obj);
  const coreGeo = new THREE.OctahedronGeometry(radius, 0);
  const coreMat = new THREE.MeshStandardMaterial({
    color: WORLD_COLORS.objective,
    roughness: 0.35,
    metalness: 0.25,
    transparent: true,
    opacity: stale ? OBJECTIVE_STALE_OPACITY :
        confirmed ? OBJECTIVE_CORE_OPACITY : OBJECTIVE_STALE_OPACITY
  });
  group.add(new THREE.Mesh(coreGeo, coreMat));

  const wireGeo = new THREE.EdgesGeometry(coreGeo);
  const wireMat = new THREE.LineBasicMaterial({
    color: WORLD_COLORS.objectiveWire,
    transparent: true,
    opacity: stale ? 0.35 : confirmed ? 0.95 : 0.55
  });
  group.add(new THREE.LineSegments(wireGeo, wireMat));

  return group;
}

function buildVelocityArrow(
    obj: WorldObjectEntry,
    stale: boolean,
    coneGeo: THREE.BufferGeometry): THREE.Group|null {
  const speed = Math.hypot(obj.vx_mps, obj.vy_mps, obj.vz_mps);
  if (!Number.isFinite(speed) || speed <= MIN_VELOCITY_SPEED_MPS) return null;

  const len = Math.min(MAX_VELOCITY_ARROW_M, speed * VELOCITY_LOOKAHEAD_S);
  const ux = obj.vx_mps / speed;
  const uy = obj.vy_mps / speed;
  const uz = obj.vz_mps / speed;
  const ex = obj.x_m + ux * len;
  const ey = obj.y_m + uy * len;
  const ez = obj.z_m + uz * len;

  const arrow = new THREE.Group();
  arrow.name = `world-velocity-${obj.track_id}`;

  const lineGeo = new THREE.BufferGeometry();
  lineGeo.setAttribute(
      'position',
      new THREE.Float32BufferAttribute([obj.x_m, obj.y_m, obj.z_m, ex, ey, ez], 3));
  const mat = new THREE.LineBasicMaterial({
    color: WORLD_COLORS.velocity,
    transparent: true,
    opacity: stale ? 0.35 : 0.92
  });
  arrow.add(new THREE.LineSegments(lineGeo, mat));

  const tipMat = new THREE.MeshStandardMaterial({
    color: WORLD_COLORS.velocity,
    roughness: 0.4,
    metalness: 0.1,
    transparent: true,
    opacity: stale ? 0.35 : 0.92
  });
  const tip = new THREE.Mesh(coneGeo, tipMat);
  tip.position.set(ex, ey, ez);
  tip.quaternion.setFromUnitVectors(UP_VECTOR, new THREE.Vector3(ux, uy, uz));
  arrow.add(tip);

  return arrow;
}

function buildTrackBadge(
    obj: WorldObjectEntry,
    stale: boolean,
    pool?: TrackBadgePool): THREE.Sprite {
  const texture = pool ? pool.acquire(obj.track_id) : createTrackIdTexture(obj.track_id);
  const material = new THREE.SpriteMaterial({
    map: texture,
    transparent: true,
    opacity: stale ? 0.45 : 0.95,
    depthTest: false
  });
  const sprite = new THREE.Sprite(material);
  sprite.name = `track-id-${obj.track_id}`;
  sprite.userData = {trackId: obj.track_id, label: `#${obj.track_id}`};
  const r = effectiveRadius(
      obj,
      obj.object_class === WORLD_OBJECT_CLASS.GamePiece ?
          DEFAULT_PIECE_RADIUS_M :
          obj.object_class === WORLD_OBJECT_CLASS.FieldObjective ?
              DEFAULT_OBJECTIVE_RADIUS_M :
              DEFAULT_ROBOT_RADIUS_M);
  sprite.position.set(obj.x_m, obj.y_m, obj.z_m + r + BADGE_Z_OFFSET_M);
  sprite.scale.set(BADGE_SCALE_X_M, BADGE_SCALE_Y_M, 1);
  return sprite;
}

// Builds a disposable Three.js Group rendering all `/world/state` objects,
// velocity vectors, and Track ID badges. Dispose with `disposeObject3D`.
export function buildWorldObjectsGroup(
    world: WorldStateView,
    options: WorldObjectsOptions): THREE.Group {
  const root = new THREE.Group();
  root.name = 'world-objects';
  if (!world.available || world.objects.length === 0) {
    if (options.badgePool) options.badgePool.prune(new Set());
    return root;
  }

  const stale = options.stale === true || !world.valid;
  const activeIds = new Set<number>();
  const confirmedPieces: WorldObjectEntry[] = [];
  const tentativePieces: WorldObjectEntry[] = [];

  for (const obj of world.objects) {
    activeIds.add(obj.track_id);
    if (obj.object_class === WORLD_OBJECT_CLASS.GamePiece) {
      if (isConfirmed(obj)) confirmedPieces.push(obj);
      else tentativePieces.push(obj);
    } else if (obj.object_class === WORLD_OBJECT_CLASS.RobotBlue) {
      root.add(buildRobotGroup(obj, WORLD_COLORS.robotBlue, stale));
    } else if (obj.object_class === WORLD_OBJECT_CLASS.RobotRed) {
      root.add(buildRobotGroup(obj, WORLD_COLORS.robotRed, stale));
    } else if (obj.object_class === WORLD_OBJECT_CLASS.FieldObjective) {
      root.add(buildObjectiveGroup(obj, stale));
    }
  }

  if (options.badgePool) {
    options.badgePool.prune(activeIds);
  }

  if (confirmedPieces.length > 0 || tentativePieces.length > 0) {
    const sphereGeo = new THREE.SphereGeometry(1, 16, 12);
    const dummy = new THREE.Matrix4();
    const pos = new THREE.Vector3();
    const quat = new THREE.Quaternion();
    const scale = new THREE.Vector3();

    const addPieceMesh = (
        name: string,
        items: readonly WorldObjectEntry[],
        color: string,
        transparent: boolean,
        opacity: number) => {
      if (items.length === 0) return;
      const mat = new THREE.MeshStandardMaterial({
        color,
        roughness: 0.45,
        metalness: 0.1,
        transparent,
        opacity
      });
      const mesh = new THREE.InstancedMesh(
          sphereGeo, mat, Math.min(MAX_WORLD_OBJECTS, items.length));
      mesh.name = name;
      mesh.frustumCulled = false;
      for (let i = 0; i < items.length && i < MAX_WORLD_OBJECTS; i++) {
        const obj = items[i];
        const r = effectiveRadius(obj, DEFAULT_PIECE_RADIUS_M);
        pos.set(obj.x_m, obj.y_m, obj.z_m);
        scale.set(r, r, r);
        dummy.compose(pos, quat, scale);
        mesh.setMatrixAt(i, dummy);
      }
      mesh.count = Math.min(MAX_WORLD_OBJECTS, items.length);
      mesh.instanceMatrix.needsUpdate = true;
      root.add(mesh);
    };

    addPieceMesh(
        'world-game-pieces-confirmed',
        confirmedPieces,
        WORLD_COLORS.pieceConfirmed,
        stale,
        stale ? PIECE_STALE_OPACITY : 1);
    addPieceMesh(
        'world-game-pieces-tentative',
        tentativePieces,
        WORLD_COLORS.pieceTentative,
        true,
        stale ? PIECE_STALE_OPACITY : PIECE_TENTATIVE_OPACITY);
  }

  if (options.showMeta) {
    const coneGeo = new THREE.ConeGeometry(VELOCITY_CONE_RADIUS_M, VELOCITY_CONE_HEIGHT_M, 8);
    let anyVelocity = false;
    for (const obj of world.objects) {
      const arrow = buildVelocityArrow(obj, stale, coneGeo);
      if (arrow) {
        anyVelocity = true;
        root.add(arrow);
      }
      root.add(buildTrackBadge(obj, stale, options.badgePool));
    }
    if (!anyVelocity) {
      coneGeo.dispose();
    }
  }

  return root;
}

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
  private readonly _dirVec = new THREE.Vector3();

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
      opacity: PIECE_TENTATIVE_OPACITY
    });
    this.tentativePiecesMesh = new THREE.InstancedMesh(
        this.unitSphereGeo, this.tentativePieceMat, MAX_WORLD_OBJECTS);
    this.tentativePiecesMesh.name = 'world-game-pieces-tentative';
    this.tentativePiecesMesh.frustumCulled = false;
    this.tentativePiecesMesh.count = 0;
    this.tentativePiecesMesh.visible = false;
    this.group.add(this.tentativePiecesMesh);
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
      opacity: number): boolean {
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
    if (mat.transparent !== transparent) {
      mat.transparent = transparent;
      mat.needsUpdate = true;
      dirty = true;
    }
    if (mat.opacity !== opacity) {
      mat.opacity = opacity;
      dirty = true;
    }
    if (count === 0) return dirty;

    const arr = mesh.instanceMatrix.array as Float32Array;
    let matrixChanged = false;
    for (let i = 0; i < count; i++) {
      const obj = items[i];
      const r = Math.fround(effectiveRadius(obj, DEFAULT_PIECE_RADIUS_M));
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

  private updateRobotEntry(
      obj: WorldObjectEntry,
      colorHex: string,
      stale: boolean): boolean {
    const confirmed = isConfirmed(obj);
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

  private updateObjectiveEntry(obj: WorldObjectEntry, stale: boolean): boolean {
    const confirmed = isConfirmed(obj);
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
    this.badgePool.prune(activeIds);
    return dirty;
  }

  update(
      world: WorldStateView,
      options: {showMeta: boolean; stale?: boolean}): boolean {
    if (this.disposed) return false;
    let dirty = false;

    if (!world.available || world.objects.length === 0) {
      if (this.group.visible) {
        this.group.visible = false;
        dirty = true;
      }
      if (this.updatePiecesMesh(
              this.confirmedPiecesMesh, this.confirmedPieceMat, [], false, 1)) {
        dirty = true;
      }
      if (this.updatePiecesMesh(
              this.tentativePiecesMesh, this.tentativePieceMat, [], true,
              PIECE_TENTATIVE_OPACITY)) {
        dirty = true;
      }
      if (this.pruneRetired(EMPTY_ID_SET)) dirty = true;
      return dirty;
    }

    if (!this.group.visible) {
      this.group.visible = true;
      dirty = true;
    }

    const stale = options.stale === true || !world.valid;
    this._activeIds.clear();
    this._confirmedPieces.length = 0;
    this._tentativePieces.length = 0;

    for (const obj of world.objects) {
      this._activeIds.add(obj.track_id);
      if (obj.object_class === WORLD_OBJECT_CLASS.GamePiece) {
        if (this.removeRobot(obj.track_id)) dirty = true;
        if (this.removeObjective(obj.track_id)) dirty = true;
        if (isConfirmed(obj)) this._confirmedPieces.push(obj);
        else this._tentativePieces.push(obj);
      } else if (obj.object_class === WORLD_OBJECT_CLASS.RobotBlue) {
        if (this.removeObjective(obj.track_id)) dirty = true;
        if (this.updateRobotEntry(obj, WORLD_COLORS.robotBlue, stale)) dirty = true;
      } else if (obj.object_class === WORLD_OBJECT_CLASS.RobotRed) {
        if (this.removeObjective(obj.track_id)) dirty = true;
        if (this.updateRobotEntry(obj, WORLD_COLORS.robotRed, stale)) dirty = true;
      } else if (obj.object_class === WORLD_OBJECT_CLASS.FieldObjective) {
        if (this.removeRobot(obj.track_id)) dirty = true;
        if (this.updateObjectiveEntry(obj, stale)) dirty = true;
      } else {
        if (this.removeRobot(obj.track_id)) dirty = true;
        if (this.removeObjective(obj.track_id)) dirty = true;
      }

      if (this.updateVelocityEntry(obj, options.showMeta, stale)) dirty = true;
      if (this.updateBadgeEntry(obj, options.showMeta, stale)) dirty = true;
    }

    if (this.updatePiecesMesh(
            this.confirmedPiecesMesh, this.confirmedPieceMat,
            this._confirmedPieces, stale, stale ? PIECE_STALE_OPACITY : 1)) {
      dirty = true;
    }
    if (this.updatePiecesMesh(
            this.tentativePiecesMesh, this.tentativePieceMat,
            this._tentativePieces, true,
            stale ? PIECE_STALE_OPACITY : PIECE_TENTATIVE_OPACITY)) {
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
    this.confirmedPiecesMesh.dispose();
    this.tentativePiecesMesh.dispose();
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
