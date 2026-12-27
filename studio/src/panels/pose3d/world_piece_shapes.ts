// Tracked game pieces in the simulator, each drawn as a translucent halo in the
// shape, size and color of its own type: `/sim/state/pieces` lists the types,
// and a track names one by `class_id`, counted from 1 (0 is "type unknown").

import * as THREE from 'three';

import {type PieceClassInfo, PieceShape, type PiecesSnapshot} from '../../data/pieces';
import {MAX_WORLD_OBJECTS, type WorldObjectEntry} from '../../data/world_state';
import {buildHollowTubeGeometry} from './scene_geometry';

const RADIAL_SEGMENTS = 24;
// A track has no orientation of its own, so its halo takes that of the nearest
// real piece of its type within this distance, else it lies on its side.
const ORIENTATION_MATCH_M = 0.5;
const MATRIX_FLOATS = 16;
const COLOR_FLOATS = 3;
// Three's cylinders stand along +Y; a piece's axis is its local +Z.
const AXIS_Y_TO_Z =
    new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), Math.PI / 2);
const LYING = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), Math.PI / 2);

// The type of a tracked piece, or null where the simulator does not list it.
export function trackedPieceClass(
    obj: WorldObjectEntry,
    pieces: PiecesSnapshot|null|undefined): PieceClassInfo|null {
  const info = pieces?.classes?.[obj.class_id - 1];
  return info && Number.isFinite(info.radius_m) && info.radius_m > 0 &&
          Number.isFinite(info.half_length_m) && info.half_length_m >= 0 ?
      info :
      null;
}

function nearestOrientation(
    obj: WorldObjectEntry,
    pieces: PiecesSnapshot,
    out: THREE.Quaternion): void {
  let best = ORIENTATION_MATCH_M;
  out.copy(LYING);
  if (!pieces.quats || !pieces.class_ids) return;
  for (let i = 0; i < pieces.count; i++) {
    if (!pieces.in_play[i] || pieces.class_ids[i] !== obj.class_id - 1) continue;
    const distance = Math.hypot(
        pieces.positions[3 * i] - obj.x_m, pieces.positions[3 * i + 1] - obj.y_m,
        pieces.positions[3 * i + 2] - obj.z_m);
    if (!(distance < best)) continue;
    best = distance;
    const q = 4 * i;
    out.set(pieces.quats[q + 1], pieces.quats[q + 2], pieces.quats[q + 3], pieces.quats[q]);
  }
}

// Instanced meshes of one tracking state (confirmed or tentative), one per
// shape, allocated once and updated in place.
export class TrackedPieceShapes {
  readonly group = new THREE.Group();
  private readonly material = new THREE.MeshStandardMaterial(
      {color: '#ffffff', roughness: 0.45, metalness: 0.1, transparent: true, depthWrite: false});
  private readonly meshes: Record<PieceShape, THREE.InstancedMesh>;
  private readonly position = new THREE.Vector3();
  private readonly orientation = new THREE.Quaternion();
  private readonly scale = new THREE.Vector3();
  private readonly matrix = new THREE.Matrix4();
  private readonly color = new THREE.Color();
  private readonly matrixValues = new Float32Array(MATRIX_FLOATS);
  private readonly colorValues = new Float32Array(COLOR_FLOATS);

  constructor(name: string) {
    this.group.name = name;
    const make = (geometry: THREE.BufferGeometry, shape: string) => {
      const mesh = new THREE.InstancedMesh(geometry, this.material, MAX_WORLD_OBJECTS);
      mesh.name = `${name}-${shape}`;
      mesh.count = 0;
      mesh.visible = false;
      mesh.frustumCulled = false;
      mesh.instanceColor = new THREE.InstancedBufferAttribute(
          new Float32Array(MAX_WORLD_OBJECTS * COLOR_FLOATS), COLOR_FLOATS);
      this.group.add(mesh);
      return mesh;
    };
    this.meshes = {
      [PieceShape.Sphere]:
          make(new THREE.SphereGeometry(1, RADIAL_SEGMENTS, RADIAL_SEGMENTS / 2), 'spheres'),
      [PieceShape.Cylinder]:
          make(new THREE.CylinderGeometry(1, 1, 1, RADIAL_SEGMENTS), 'cylinders'),
      [PieceShape.Tube]: make(buildHollowTubeGeometry(), 'tubes')
    };
  }

  // Draws `items`, whose types `pieces` all lists. True when anything changed.
  update(
      items: readonly WorldObjectEntry[],
      pieces: PiecesSnapshot|null|undefined,
      opacity: number,
      radiusScale: number): boolean {
    let dirty = this.material.opacity !== opacity;
    this.material.opacity = opacity;
    const counts: Record<PieceShape, number> = {0: 0, 1: 0, 2: 0};
    for (const obj of items) {
      const info = trackedPieceClass(obj, pieces);
      if (!info || !pieces || counts[info.shape] >= MAX_WORLD_OBJECTS) continue;
      const radius = info.radius_m * radiusScale;
      this.position.set(obj.x_m, obj.y_m, obj.z_m);
      if (info.shape === PieceShape.Sphere) {
        this.orientation.identity();
        this.scale.setScalar(radius);
      } else {
        nearestOrientation(obj, pieces, this.orientation);
        this.orientation.multiply(AXIS_Y_TO_Z);
        // As far past the ends as past the sides.
        const length = 2 * (info.half_length_m + radius - info.radius_m);
        this.scale.set(radius, length, radius);
      }
      this.matrix.compose(this.position, this.orientation, this.scale)
          .toArray(this.matrixValues);
      this.color.setRGB(
          ((info.rgba >>> 24) & 0xff) / 255, ((info.rgba >>> 16) & 0xff) / 255,
          ((info.rgba >>> 8) & 0xff) / 255, THREE.SRGBColorSpace);
      this.color.toArray(this.colorValues);
      const mesh = this.meshes[info.shape];
      const at = counts[info.shape]++;
      if (this.write(mesh.instanceMatrix, at, this.matrixValues)) dirty = true;
      if (this.write(mesh.instanceColor!, at, this.colorValues)) dirty = true;
    }
    for (const shape of Object.values(PieceShape)) {
      const mesh = this.meshes[shape];
      if (mesh.count === counts[shape]) continue;
      mesh.count = counts[shape];
      mesh.visible = mesh.count > 0;
      dirty = true;
    }
    return dirty;
  }

  clear(): boolean {
    let dirty = false;
    for (const shape of Object.values(PieceShape)) {
      const mesh = this.meshes[shape];
      if (mesh.count === 0 && !mesh.visible) continue;
      mesh.count = 0;
      mesh.visible = false;
      dirty = true;
    }
    return dirty;
  }

  private write(
      attribute: THREE.InstancedBufferAttribute, at: number, values: Float32Array): boolean {
    const offset = at * values.length;
    if (values.every((value, i) => attribute.array[offset + i] === value)) return false;
    attribute.array.set(values, offset);
    attribute.needsUpdate = true;
    return true;
  }

  dispose(): void {
    for (const mesh of Object.values(this.meshes)) {
      mesh.geometry.dispose();
      mesh.dispose();
    }
    this.material.dispose();
  }
}
