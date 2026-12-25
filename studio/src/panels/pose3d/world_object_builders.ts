// Disposable Three.js builders, Canvas2D Track ID badge pooling, and shared
// visual constants for `/world/state` tracked objects in Z-up field
// coordinates (+X toward the Blue wall, +Y left, +Z up).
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

export const ROBOT_HEIGHT_M = 0.18;
export const ROBOT_EXTENT_SCALE = 1.8;
export const ROBOT_MIN_SIDE_M = 0.3;
export const ROBOT_BUMPER_OPACITY_CONFIRMED = 0.72;
export const ROBOT_BUMPER_OPACITY_TENTATIVE = 0.36;
export const ROBOT_STALE_OPACITY = 0.28;
export const PIECE_TENTATIVE_OPACITY = 0.55;
export const PIECE_STALE_OPACITY = 0.32;
// Translucent tracking halo rendered around live MuJoCo sim-truth game-piece spheres
// (`r * 1.12`, `depthWrite: false`) to eliminate concentric Z-fighting.
export const PIECE_HALO_RADIUS_SCALE = 1.12;
export const PIECE_HALO_CONFIRMED_OPACITY = 0.36;
export const PIECE_HALO_TENTATIVE_OPACITY = 0.22;
export const PIECE_HALO_STALE_OPACITY = 0.16;
export const PIECE_HALO_EMISSIVE = '#b45309';
export const OBJECTIVE_CORE_OPACITY = 0.45;
export const OBJECTIVE_STALE_OPACITY = 0.25;
export const CHEVRON_RADIUS_RATIO = 0.22;
export const CHEVRON_LENGTH_RATIO = 0.48;
export const CHEVRON_HEIGHT_OFFSET_M = 0.04;
export const VELOCITY_CONE_RADIUS_M = 0.035;
export const VELOCITY_CONE_HEIGHT_M = 0.11;
const BADGE_WIDTH_PX = 128;
const BADGE_HEIGHT_PX = 48;
const BADGE_CORNER_RADIUS_PX = 12;
export const BADGE_SCALE_X_M = 0.52;
export const BADGE_SCALE_Y_M = 0.195;
export const BADGE_Z_OFFSET_M = 0.34;
export const UP_VECTOR = new THREE.Vector3(0, 1, 0);

export type WorldObjectsOptions = {
  showMeta: boolean;
  stale?: boolean;
  badgePool?: TrackBadgePool;
  // When true (live MuJoCo GamePiecesMesh active), render tracked game pieces
  // as a translucent outer tracking halo (radius * 1.12, depthWrite: false) so
  // they never Z-fight with the solid sim-truth spheres.
  simPiecesActive?: boolean;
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

export function isConfirmed(obj: WorldObjectEntry): boolean {
  return obj.tracking_state === WORLD_TRACKING_STATE.Confirmed;
}

export function effectiveRadius(obj: WorldObjectEntry, fallback: number): number {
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

    const halo = options.simPiecesActive === true;
    const radiusScale = halo ? PIECE_HALO_RADIUS_SCALE : 1;

    const addPieceMesh = (
        name: string,
        items: readonly WorldObjectEntry[],
        color: string,
        transparent: boolean,
        depthWrite: boolean,
        opacity: number,
        emissive = '#000000',
        emissiveIntensity = 0) => {
      if (items.length === 0) return;
      const mat = new THREE.MeshStandardMaterial({
        color,
        emissive,
        emissiveIntensity,
        roughness: 0.45,
        metalness: 0.1,
        transparent,
        depthWrite,
        opacity
      });
      const mesh = new THREE.InstancedMesh(
          sphereGeo, mat, Math.min(MAX_WORLD_OBJECTS, items.length));
      mesh.name = name;
      mesh.frustumCulled = false;
      for (let i = 0; i < items.length && i < MAX_WORLD_OBJECTS; i++) {
        const obj = items[i];
        const r = effectiveRadius(obj, DEFAULT_PIECE_RADIUS_M) * radiusScale;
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
        halo || stale,
        !halo && !stale,
        halo ? (stale ? PIECE_HALO_STALE_OPACITY : PIECE_HALO_CONFIRMED_OPACITY) :
               (stale ? PIECE_STALE_OPACITY : 1),
        halo && !stale ? PIECE_HALO_EMISSIVE : '#000000',
        halo && !stale ? 0.35 : 0);
    addPieceMesh(
        'world-game-pieces-tentative',
        tentativePieces,
        WORLD_COLORS.pieceTentative,
        true,
        false,
        halo ? (stale ? PIECE_HALO_STALE_OPACITY : PIECE_HALO_TENTATIVE_OPACITY) :
               (stale ? PIECE_STALE_OPACITY : PIECE_TENTATIVE_OPACITY));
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
