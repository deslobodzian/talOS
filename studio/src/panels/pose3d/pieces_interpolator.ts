// Zero-allocation instanced-mesh interpolator for up to MAX_PIECES (640)
// MuJoCo game pieces (spheres, oriented cylinders, and hollow tubes with
// per-class RGBA color). Snaps respawns, teleports (> 1.5 m), count/class
// changes, and non-live modes immediately; smoothly glides moving/rotating
// pieces in live streaming and stops cleanly at alpha = 1
// (REQ-DEV-43, REQ-DEV-56).

import * as THREE from 'three';

import {
  DEFAULT_PIECE_RGBA,
  MAX_PIECES,
  type PieceClassInfo,
  PieceShape,
  type PiecesSnapshot
} from '../../data/pieces';
import {
  AdaptiveCadence,
  CADENCE_DEFAULT_INTERVAL_S,
  LIVE_MAX_FRAME_DT_S,
  PIECE_SNAP_DIST_M
} from './live_interpolator';

const PIECE_SNAP_DIST_SQ = PIECE_SNAP_DIST_M * PIECE_SNAP_DIST_M;
const PIECE_MOVE_EPSILON_SQ = 1e-10;
const QUAT_DOT_EPSILON = 1e-12;

export type PiecesMeshTargets = {
  spheres: THREE.InstancedMesh|null;
  cylinders: THREE.InstancedMesh|null;
  tubes: THREE.InstancedMesh|null;
};

type PiecesMeshInput = THREE.InstancedMesh|PiecesMeshTargets|null|undefined;

const CYLINDER_X_ROT = new THREE.Quaternion().setFromAxisAngle(
    new THREE.Vector3(1, 0, 0), Math.PI / 2);

function isPiecesMeshTargets(input: PiecesMeshInput): input is PiecesMeshTargets {
  return Boolean(input && 'spheres' in input);
}

function defaultClassForRadius(radiusM: number): PieceClassInfo {
  return {
    shape: PieceShape.Sphere,
    radius_m: radiusM,
    half_length_m: 0,
    rgba: DEFAULT_PIECE_RGBA
  };
}

function pieceClassesEqual(a: readonly PieceClassInfo[], b: readonly PieceClassInfo[]): boolean {
  if (a.length !== b.length) return false;
  for (let i = 0; i < a.length; i++) {
    if (a[i].shape !== b[i].shape ||
        a[i].radius_m !== b[i].radius_m ||
        a[i].half_length_m !== b[i].half_length_m ||
        a[i].rgba !== b[i].rgba) {
      return false;
    }
  }
  return true;
}

export class PiecesInterpolator {
  private readonly startXYZ = new Float32Array(MAX_PIECES * 3);
  private readonly targetXYZ = new Float32Array(MAX_PIECES * 3);
  private readonly currentXYZ = new Float32Array(MAX_PIECES * 3);
  private readonly startQuat = new Float32Array(MAX_PIECES * 4);
  private readonly targetQuat = new Float32Array(MAX_PIECES * 4);
  private readonly currentQuat = new Float32Array(MAX_PIECES * 4);
  private readonly classIds = new Uint8Array(MAX_PIECES);
  private readonly inPlay = new Uint8Array(MAX_PIECES);
  private readonly moving = new Uint8Array(MAX_PIECES);
  private readonly cadence = new AdaptiveCadence();

  private readonly scratchPos = new THREE.Vector3();
  private readonly scratchQuat = new THREE.Quaternion();
  private readonly scratchScale = new THREE.Vector3();
  private readonly scratchMat = new THREE.Matrix4();
  private readonly scratchColor = new THREE.Color();

  private classes: PieceClassInfo[] = [];
  private count = 0;
  private radiusM = 0;
  private initialized = false;
  private active = false;
  private elapsedSec = 0;
  private durationSec = CADENCE_DEFAULT_INTERVAL_S;

  constructor() {
    this.resetQuats();
  }

  private resetQuats(): void {
    this.startQuat.fill(0);
    this.targetQuat.fill(0);
    this.currentQuat.fill(0);
    for (let i = 0; i < MAX_PIECES; i++) {
      this.startQuat[4 * i] = 1;
      this.targetQuat[4 * i] = 1;
      this.currentQuat[4 * i] = 1;
    }
  }

  reset(): void {
    this.count = 0;
    this.radiusM = 0;
    this.classes = [];
    this.initialized = false;
    this.active = false;
    this.elapsedSec = 0;
    this.durationSec = CADENCE_DEFAULT_INTERVAL_S;
    this.inPlay.fill(0);
    this.classIds.fill(0);
    this.moving.fill(0);
    this.resetQuats();
    this.cadence.reset();
  }

  isActive(): boolean {
    return this.active;
  }

  private writePools(
      spheres: THREE.InstancedMesh|null,
      cylinders: THREE.InstancedMesh|null,
      tubes: THREE.InstancedMesh|null): void {
    const rFallback = this.radiusM;
    if (!Number.isFinite(rFallback) || rFallback < 0) {
      if (spheres) {
        spheres.count = 0;
        spheres.instanceMatrix.needsUpdate = true;
      }
      if (cylinders) {
        cylinders.count = 0;
        cylinders.instanceMatrix.needsUpdate = true;
      }
      if (tubes) {
        tubes.count = 0;
        tubes.instanceMatrix.needsUpdate = true;
      }
      return;
    }
    const sphereOut = spheres ? spheres.instanceMatrix.array as Float32Array : null;
    const sphereCap = sphereOut ? Math.floor(sphereOut.length / 16) : 0;
    const cylOut = cylinders ? cylinders.instanceMatrix.array as Float32Array : null;
    const cylCap = cylOut ? Math.floor(cylOut.length / 16) : 0;
    const tubeOut = tubes ? tubes.instanceMatrix.array as Float32Array : null;
    const tubeCap = tubeOut ? Math.floor(tubeOut.length / 16) : 0;
    let sphereN = 0;
    let cylN = 0;
    let tubeN = 0;

    for (let i = 0; i < this.count; i++) {
      if (!this.inPlay[i]) continue;
      const b = 3 * i;
      const x = this.currentXYZ[b];
      const y = this.currentXYZ[b + 1];
      const z = this.currentXYZ[b + 2];
      if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) continue;

      const cid = this.classIds[i];
      const cls = cid < this.classes.length ? this.classes[cid] : null;
      const shape = cls ? cls.shape : PieceShape.Sphere;
      const radius = cls ? cls.radius_m : rFallback;
      const halfLength = cls ? cls.half_length_m : 0;
      const rgba = cls ? cls.rgba : DEFAULT_PIECE_RGBA;
      if (!Number.isFinite(radius) || radius < 0 || !Number.isFinite(halfLength) || halfLength < 0) {
        continue;
      }

      const q = 4 * i;
      const qw = this.currentQuat[q];
      const qx = this.currentQuat[q + 1];
      const qy = this.currentQuat[q + 2];
      const qz = this.currentQuat[q + 3];
      if (!Number.isFinite(qw) || !Number.isFinite(qx) || !Number.isFinite(qy) || !Number.isFinite(qz)) {
        continue;
      }

      const cr = ((rgba >>> 24) & 0xff) / 255;
      const cg = ((rgba >>> 16) & 0xff) / 255;
      const cb = ((rgba >>> 8) & 0xff) / 255;
      this.scratchColor.setRGB(cr, cg, cb, THREE.SRGBColorSpace);

      if (shape === PieceShape.Tube) {
        if (!tubes || !tubeOut || tubeN >= tubeCap) continue;
        this.scratchPos.set(x, y, z);
        this.scratchQuat.set(qx, qy, qz, qw);
        this.scratchQuat.multiply(CYLINDER_X_ROT);
        this.scratchScale.set(radius, 2 * halfLength, radius);
        this.scratchMat.compose(this.scratchPos, this.scratchQuat, this.scratchScale);
        this.scratchMat.toArray(tubeOut, 16 * tubeN);
        tubes.setColorAt(tubeN, this.scratchColor);
        tubeN++;
      } else if (shape === PieceShape.Cylinder) {
        if (!cylinders || !cylOut || cylN >= cylCap) continue;
        this.scratchPos.set(x, y, z);
        this.scratchQuat.set(qx, qy, qz, qw);
        this.scratchQuat.multiply(CYLINDER_X_ROT);
        this.scratchScale.set(radius, 2 * halfLength, radius);
        this.scratchMat.compose(this.scratchPos, this.scratchQuat, this.scratchScale);
        this.scratchMat.toArray(cylOut, 16 * cylN);
        cylinders.setColorAt(cylN, this.scratchColor);
        cylN++;
      } else {
        if (!spheres || !sphereOut || sphereN >= sphereCap) continue;
        const m = 16 * sphereN;
        sphereOut.fill(0, m, m + 16);
        sphereOut[m] = radius;
        sphereOut[m + 5] = radius;
        sphereOut[m + 10] = radius;
        sphereOut[m + 12] = x;
        sphereOut[m + 13] = y;
        sphereOut[m + 14] = z;
        sphereOut[m + 15] = 1;
        spheres.setColorAt(sphereN, this.scratchColor);
        sphereN++;
      }
    }

    if (spheres) {
      spheres.count = sphereN;
      spheres.instanceMatrix.needsUpdate = true;
      if (spheres.instanceColor) spheres.instanceColor.needsUpdate = true;
    }
    if (cylinders) {
      cylinders.count = cylN;
      cylinders.instanceMatrix.needsUpdate = true;
      if (cylinders.instanceColor) cylinders.instanceColor.needsUpdate = true;
    }
    if (tubes) {
      tubes.count = tubeN;
      tubes.instanceMatrix.needsUpdate = true;
      if (tubes.instanceColor) tubes.instanceColor.needsUpdate = true;
    }
  }

  flush(mesh: PiecesMeshInput): void {
    if (!mesh) return;
    const spheres = isPiecesMeshTargets(mesh) ? mesh.spheres : mesh;
    const cylinders = isPiecesMeshTargets(mesh) ? mesh.cylinders : null;
    const tubes = isPiecesMeshTargets(mesh) ? mesh.tubes : null;
    if (!this.initialized) {
      if (spheres) {
        spheres.count = 0;
        spheres.instanceMatrix.needsUpdate = true;
      }
      if (cylinders) {
        cylinders.count = 0;
        cylinders.instanceMatrix.needsUpdate = true;
      }
      if (tubes) {
        tubes.count = 0;
        tubes.instanceMatrix.needsUpdate = true;
      }
      return;
    }
    this.writePools(spheres, cylinders, tubes);
  }

  setTarget(
      snapshot: PiecesSnapshot|null,
      nowSec: number,
      smooth: boolean,
      mesh?: PiecesMeshInput): boolean {
    if (!snapshot) {
      this.reset();
      this.flush(mesh);
      return false;
    }

    const rawRadius = snapshot.radius_m;
    const validRadius = Number.isFinite(rawRadius) && rawRadius >= 0;
    const r = validRadius ? (rawRadius === 0 ? 0 : rawRadius) : -1;
    const rawCount = Number.isInteger(snapshot.count) && snapshot.count > 0 ?
        snapshot.count :
        0;
    const count = validRadius ?
        Math.min(
            rawCount, MAX_PIECES, snapshot.in_play.length,
            Math.floor(snapshot.positions.length / 3)) :
        0;
    const nextClasses = snapshot.classes && snapshot.classes.length > 0 ?
        snapshot.classes :
        [defaultClassForRadius(r >= 0 ? r : 0)];
    const hasQuats = Boolean(snapshot.quats && snapshot.quats.length >= 4 * count);
    const hasClassIds = Boolean(snapshot.class_ids && snapshot.class_ids.length >= count);

    const snapAll = !smooth || !this.initialized || count !== this.count ||
        r !== this.radiusM || !pieceClassesEqual(nextClasses, this.classes);
    if (snapAll) {
      for (let i = 0; i < count; i++) {
        this.inPlay[i] = snapshot.in_play[i] ? 1 : 0;
        this.classIds[i] = hasClassIds ? snapshot.class_ids![i] : 0;
        this.moving[i] = 0;
        const b = 3 * i;
        const x = snapshot.positions[b];
        const y = snapshot.positions[b + 1];
        const z = snapshot.positions[b + 2];
        this.startXYZ[b] = this.targetXYZ[b] = this.currentXYZ[b] = x;
        this.startXYZ[b + 1] = this.targetXYZ[b + 1] = this.currentXYZ[b + 1] = y;
        this.startXYZ[b + 2] = this.targetXYZ[b + 2] = this.currentXYZ[b + 2] = z;

        const q = 4 * i;
        let qw = 1, qx = 0, qy = 0, qz = 0;
        if (hasQuats) {
          const rw = snapshot.quats![q];
          const rx = snapshot.quats![q + 1];
          const ry = snapshot.quats![q + 2];
          const rz = snapshot.quats![q + 3];
          const norm = Math.hypot(rw, rx, ry, rz);
          if (Number.isFinite(norm) && norm > 1e-6) {
            const inv = 1 / norm;
            qw = rw * inv;
            qx = rx * inv;
            qy = ry * inv;
            qz = rz * inv;
          }
        }
        this.startQuat[q] = this.targetQuat[q] = this.currentQuat[q] = qw;
        this.startQuat[q + 1] = this.targetQuat[q + 1] = this.currentQuat[q + 1] = qx;
        this.startQuat[q + 2] = this.targetQuat[q + 2] = this.currentQuat[q + 2] = qy;
        this.startQuat[q + 3] = this.targetQuat[q + 3] = this.currentQuat[q + 3] = qz;
      }
      this.classes = nextClasses.map(c => ({...c}));
      this.count = count;
      this.radiusM = r;
      this.initialized = true;
      this.active = false;
      this.elapsedSec = 0;
      if (!smooth) this.cadence.reset();
      else this.cadence.recordArrival(nowSec);
      this.flush(mesh);
      return false;
    }

    const duration = this.cadence.recordArrival(nowSec);
    let anyMoving = false;
    let needsImmediateFlush = false;

    for (let i = 0; i < count; i++) {
      const wasInPlay = this.inPlay[i] !== 0;
      const nowInPlay = snapshot.in_play[i] !== 0;
      const prevClassId = this.classIds[i];
      const nextClassId = hasClassIds ? snapshot.class_ids![i] : 0;
      this.inPlay[i] = nowInPlay ? 1 : 0;
      this.classIds[i] = nextClassId;
      const b = 3 * i;
      const nx = snapshot.positions[b];
      const ny = snapshot.positions[b + 1];
      const nz = snapshot.positions[b + 2];

      const q = 4 * i;
      let nw = 1, nqx = 0, nqy = 0, nqz = 0;
      if (hasQuats) {
        const rw = snapshot.quats![q];
        const rx = snapshot.quats![q + 1];
        const ry = snapshot.quats![q + 2];
        const rz = snapshot.quats![q + 3];
        const norm = Math.hypot(rw, rx, ry, rz);
        if (Number.isFinite(norm) && norm > 1e-6) {
          const inv = 1 / norm;
          nw = rw * inv;
          nqx = rx * inv;
          nqy = ry * inv;
          nqz = rz * inv;
        }
      }

      if (!nowInPlay) {
        this.startXYZ[b] = this.targetXYZ[b] = this.currentXYZ[b] = nx;
        this.startXYZ[b + 1] = this.targetXYZ[b + 1] = this.currentXYZ[b + 1] = ny;
        this.startXYZ[b + 2] = this.targetXYZ[b + 2] = this.currentXYZ[b + 2] = nz;
        this.startQuat[q] = this.targetQuat[q] = this.currentQuat[q] = nw;
        this.startQuat[q + 1] = this.targetQuat[q + 1] = this.currentQuat[q + 1] = nqx;
        this.startQuat[q + 2] = this.targetQuat[q + 2] = this.currentQuat[q + 2] = nqy;
        this.startQuat[q + 3] = this.targetQuat[q + 3] = this.currentQuat[q + 3] = nqz;
        this.moving[i] = 0;
        if (wasInPlay) needsImmediateFlush = true;
        continue;
      }

      const cx = this.currentXYZ[b];
      const cy = this.currentXYZ[b + 1];
      const cz = this.currentXYZ[b + 2];
      const dx = nx - cx;
      const dy = ny - cy;
      const dz = nz - cz;
      const distSq = dx * dx + dy * dy + dz * dz;

      const cw = this.currentQuat[q];
      const cqx = this.currentQuat[q + 1];
      const cqy = this.currentQuat[q + 2];
      const cqz = this.currentQuat[q + 3];
      let dot = cw * nw + cqx * nqx + cqy * nqy + cqz * nqz;
      if (dot < 0) {
        nw = -nw;
        nqx = -nqx;
        nqy = -nqy;
        nqz = -nqz;
        dot = -dot;
      }

      if (!wasInPlay || prevClassId !== nextClassId || !Number.isFinite(distSq) ||
          distSq > PIECE_SNAP_DIST_SQ) {
        this.startXYZ[b] = this.targetXYZ[b] = this.currentXYZ[b] = nx;
        this.startXYZ[b + 1] = this.targetXYZ[b + 1] = this.currentXYZ[b + 1] = ny;
        this.startXYZ[b + 2] = this.targetXYZ[b + 2] = this.currentXYZ[b + 2] = nz;
        this.startQuat[q] = this.targetQuat[q] = this.currentQuat[q] = nw;
        this.startQuat[q + 1] = this.targetQuat[q + 1] = this.currentQuat[q + 1] = nqx;
        this.startQuat[q + 2] = this.targetQuat[q + 2] = this.currentQuat[q + 2] = nqy;
        this.startQuat[q + 3] = this.targetQuat[q + 3] = this.currentQuat[q + 3] = nqz;
        this.moving[i] = 0;
        needsImmediateFlush = true;
      } else if (distSq <= PIECE_MOVE_EPSILON_SQ && 1 - dot <= QUAT_DOT_EPSILON) {
        this.startXYZ[b] = this.targetXYZ[b] = this.currentXYZ[b] = nx;
        this.startXYZ[b + 1] = this.targetXYZ[b + 1] = this.currentXYZ[b + 1] = ny;
        this.startXYZ[b + 2] = this.targetXYZ[b + 2] = this.currentXYZ[b + 2] = nz;
        this.startQuat[q] = this.targetQuat[q] = this.currentQuat[q] = nw;
        this.startQuat[q + 1] = this.targetQuat[q + 1] = this.currentQuat[q + 1] = nqx;
        this.startQuat[q + 2] = this.targetQuat[q + 2] = this.currentQuat[q + 2] = nqy;
        this.startQuat[q + 3] = this.targetQuat[q + 3] = this.currentQuat[q + 3] = nqz;
        this.moving[i] = 0;
      } else {
        this.startXYZ[b] = cx;
        this.startXYZ[b + 1] = cy;
        this.startXYZ[b + 2] = cz;
        this.targetXYZ[b] = nx;
        this.targetXYZ[b + 1] = ny;
        this.targetXYZ[b + 2] = nz;
        this.startQuat[q] = cw;
        this.startQuat[q + 1] = cqx;
        this.startQuat[q + 2] = cqy;
        this.startQuat[q + 3] = cqz;
        this.targetQuat[q] = nw;
        this.targetQuat[q + 1] = nqx;
        this.targetQuat[q + 2] = nqy;
        this.targetQuat[q + 3] = nqz;
        this.moving[i] = 1;
        anyMoving = true;
      }
    }

    this.elapsedSec = 0;
    this.durationSec = duration;
    this.active = anyMoving;
    if (mesh && (needsImmediateFlush || !anyMoving)) {
      this.flush(mesh);
    }
    return this.active;
  }

  step(dtSec: number, mesh?: PiecesMeshInput): boolean {
    if (!this.active) return false;
    const dt = Number.isFinite(dtSec) && dtSec > 0 ?
        Math.min(dtSec, LIVE_MAX_FRAME_DT_S) :
        0;
    this.elapsedSec += dt;
    const alpha = this.durationSec > 0 ? Math.min(1, this.elapsedSec / this.durationSec) : 1;

    if (alpha >= 1) {
      for (let i = 0; i < this.count; i++) {
        if (!this.moving[i]) continue;
        const b = 3 * i;
        this.currentXYZ[b] = this.targetXYZ[b];
        this.currentXYZ[b + 1] = this.targetXYZ[b + 1];
        this.currentXYZ[b + 2] = this.targetXYZ[b + 2];
        const q = 4 * i;
        this.currentQuat[q] = this.targetQuat[q];
        this.currentQuat[q + 1] = this.targetQuat[q + 1];
        this.currentQuat[q + 2] = this.targetQuat[q + 2];
        this.currentQuat[q + 3] = this.targetQuat[q + 3];
        this.moving[i] = 0;
      }
      this.active = false;
    } else {
      for (let i = 0; i < this.count; i++) {
        if (!this.moving[i]) continue;
        const b = 3 * i;
        this.currentXYZ[b] = this.startXYZ[b] + (this.targetXYZ[b] - this.startXYZ[b]) * alpha;
        this.currentXYZ[b + 1] =
            this.startXYZ[b + 1] + (this.targetXYZ[b + 1] - this.startXYZ[b + 1]) * alpha;
        this.currentXYZ[b + 2] =
            this.startXYZ[b + 2] + (this.targetXYZ[b + 2] - this.startXYZ[b + 2]) * alpha;
        const q = 4 * i;
        const w = this.startQuat[q] + (this.targetQuat[q] - this.startQuat[q]) * alpha;
        const qx = this.startQuat[q + 1] + (this.targetQuat[q + 1] - this.startQuat[q + 1]) * alpha;
        const qy = this.startQuat[q + 2] + (this.targetQuat[q + 2] - this.startQuat[q + 2]) * alpha;
        const qz = this.startQuat[q + 3] + (this.targetQuat[q + 3] - this.startQuat[q + 3]) * alpha;
        const norm = Math.hypot(w, qx, qy, qz);
        if (norm > 1e-6) {
          const inv = 1 / norm;
          this.currentQuat[q] = w * inv;
          this.currentQuat[q + 1] = qx * inv;
          this.currentQuat[q + 2] = qy * inv;
          this.currentQuat[q + 3] = qz * inv;
        }
      }
    }

    if (mesh) this.flush(mesh);
    return this.active;
  }
}
