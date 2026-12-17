// The game pieces the MuJoCo gateway simulates, for the 3D viewport
// (REQ-DEV-43). The bridge sends a programmer client binary `PCS1` (uniform
// spheres) or `PCS2` (heterogeneous/oriented shapes with class table) messages
// (studio/bridge/pieces.h): a keyframe of every piece, then only the pieces
// whose position, orientation, class, or in-play flag changed. The worker
// decodes them here (PiecesDecoder), keeps what each message changed
// (PiecesHistory) and posts the pieces as of the time the playhead shows: the
// latest while live, else those of the last message at or before the shown
// frame's time.
//
// Positions and orientations are in the field frame the field model uses in
// the viewport (field_model.ts): x along the field from the blue wall, y away
// from the scoring table, z up, metres. The viewport's scene is that frame, so
// a piece is drawn where the gateway's MuJoCo world has it.

export const MAX_PIECES = 640;
export const MAX_PIECE_CLASSES = 8;
export const DEFAULT_PIECE_RGBA = 0xf2c94cff;

export const PieceShape = {
  Sphere: 0,
  Cylinder: 1,
  Tube: 2
} as const;
export type PieceShape = (typeof PieceShape)[keyof typeof PieceShape];

function isValidShape(raw: number): raw is PieceShape {
  return raw === PieceShape.Sphere || raw === PieceShape.Cylinder || raw === PieceShape.Tube;
}

export type PieceClassInfo = {
  shape: PieceShape;
  radius_m: number;
  half_length_m: number;
  rgba: number;
};

const MAGIC_V1 = [0x50, 0x43, 0x53, 0x31];  // "PCS1"
const MAGIC_V2 = [0x50, 0x43, 0x53, 0x32];  // "PCS2"
const HEADER_BYTES = 24;
const CLASS_BYTES = 16;
const RECORD_V1_BYTES = 16;
const RECORD_V2_BYTES = 24;
const KEYFRAME = 1;
const IN_PLAY = 1;

function defaultSphereClass(radius_m: number): PieceClassInfo {
  return {shape: PieceShape.Sphere, radius_m, half_length_m: 0, rgba: DEFAULT_PIECE_RGBA};
}

function classesEqual(a: readonly PieceClassInfo[], b: readonly PieceClassInfo[]): boolean {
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

export type PiecesSnapshot = {
  count: number;
  radius_m: number;
  sample_time_ns: string;
  // x, y, z per piece, metres, `count` pieces.
  positions: Float32Array;
  // 1 while a piece is in play, per piece.
  in_play: Uint8Array;
  // Visual classes (`1` yellow sphere for PCS1; `1..8` for PCS2).
  classes?: readonly PieceClassInfo[];
  // Per-piece index into `classes` (`count` entries).
  class_ids?: Uint8Array;
  // Per-piece normalized unit quaternion (w, x, y, z), `4 * count` floats.
  quats?: Float32Array;
};

// Whether a binary bridge message is a pieces message (a telemetry page
// starts with its little-endian length, never these four bytes).
export function isPiecesMessage(bytes: Uint8Array): boolean {
  if (bytes.length < 4) return false;
  return MAGIC_V1.every((b, i) => bytes[i] === b) ||
      MAGIC_V2.every((b, i) => bytes[i] === b);
}

export class PiecesDecoder {
  private readonly positions = new Float32Array(3 * MAX_PIECES);
  private readonly inPlay = new Uint8Array(MAX_PIECES);
  private readonly classIds = new Uint8Array(MAX_PIECES);
  private readonly quats = new Float32Array(4 * MAX_PIECES);
  private readonly seen = new Uint8Array(MAX_PIECES);
  private classes: PieceClassInfo[] = [];
  private count = 0;
  private radius = 0;
  private sampleTimeNs = 0n;
  private v2 = false;
  private keyed = false;

  constructor() {
    this.resetQuats();
  }

  private resetQuats() {
    this.quats.fill(0);
    for (let i = 0; i < MAX_PIECES; i++) this.quats[4 * i] = 1;
  }

  // Forget the view: the next message must be a keyframe (a new socket).
  reset() {
    this.positions.fill(0);
    this.inPlay.fill(0);
    this.classIds.fill(0);
    this.resetQuats();
    this.classes = [];
    this.count = 0;
    this.radius = 0;
    this.sampleTimeNs = 0n;
    this.v2 = false;
    this.keyed = false;
  }

  // Applies one message. False for a delta before any keyframe or against a
  // different count/radius/format (the bridge starts every client with a
  // keyframe and re-keyframes on changes, so it is dropped); throws for bytes
  // that are not a whole, well-formed message, leaving the view as it was.
  apply(bytes: Uint8Array): boolean {
    if (!isPiecesMessage(bytes) || bytes.length < HEADER_BYTES)
      throw Error('Not a pieces message');
    const isV2 = bytes[3] === 0x32;
    const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
    const keyframe = (view.getUint8(4) & KEYFRAME) !== 0;
    const classesCount = view.getUint8(5);
    const records = view.getUint16(6, true);
    const count = view.getUint32(8, true);
    const rawRadius = view.getFloat32(12, true);
    if (count > MAX_PIECES || !Number.isFinite(rawRadius) || rawRadius < 0 ||
        records > count)
      throw Error('Malformed pieces message');

    let classTableBytes = 0;
    const recordBytes = isV2 ? RECORD_V2_BYTES : RECORD_V1_BYTES;
    if (isV2) {
      if (classesCount < 1 || classesCount > MAX_PIECE_CLASSES)
        throw Error('Malformed pieces message');
      classTableBytes = keyframe ? classesCount * CLASS_BYTES : 0;
    }
    if (bytes.length !== HEADER_BYTES + classTableBytes + records * recordBytes)
      throw Error('Malformed pieces message');

    const radius = rawRadius === 0 ? 0 : rawRadius;
    const parsedClasses: PieceClassInfo[] = [];
    if (isV2 && keyframe) {
      for (let c = 0; c < classesCount; c++) {
        const at = HEADER_BYTES + c * CLASS_BYTES;
        const shapeRaw = view.getUint8(at);
        if (!isValidShape(shapeRaw))
          throw Error('Malformed pieces class shape');
        const cr = view.getFloat32(at + 4, true);
        const ch = view.getFloat32(at + 8, true);
        if (!Number.isFinite(cr) || cr < 0 || !Number.isFinite(ch) || ch < 0)
          throw Error('Malformed pieces class size');
        const rgba = view.getUint32(at + 12, true);
        parsedClasses.push({
          shape: shapeRaw,
          radius_m: cr === 0 ? 0 : cr,
          half_length_m: ch === 0 ? 0 : ch,
          rgba
        });
      }
    }

    const recordsOffset = HEADER_BYTES + classTableBytes;
    this.seen.fill(0, 0, count);
    for (let r = 0; r < records; r++) {
      const at = recordsOffset + r * recordBytes;
      const i = view.getUint16(at, true);
      if (i >= count)
        throw Error('Pieces message names a piece past its count');
      if (this.seen[i] !== 0)
        throw Error('Duplicate piece index in pieces message');
      if (isV2 && view.getUint8(at + 3) >= classesCount)
        throw Error('Pieces message names invalid class');
      this.seen[i] = 1;
    }
    if (!keyframe &&
        (!this.keyed || this.v2 !== isV2 || count !== this.count ||
         radius !== this.radius || (isV2 && classesCount !== this.classes.length)))
      return false;
    if (keyframe) {
      this.positions.fill(0);
      this.inPlay.fill(0);
      this.classIds.fill(0);
      this.resetQuats();
      this.classes = isV2 ? parsedClasses : [defaultSphereClass(radius)];
    }
    for (let r = 0; r < records; r++) {
      const at = recordsOffset + r * recordBytes;
      const i = view.getUint16(at, true);
      this.inPlay[i] = (view.getUint8(at + 2) & IN_PLAY) !== 0 ? 1 : 0;
      for (let axis = 0; axis < 3; axis++)
        this.positions[3 * i + axis] = view.getInt32(at + 4 + 4 * axis, true) / 1000;
      if (isV2) {
        this.classIds[i] = view.getUint8(at + 3);
        const qw = view.getInt16(at + 16, true);
        const qx = view.getInt16(at + 18, true);
        const qy = view.getInt16(at + 20, true);
        const qz = view.getInt16(at + 22, true);
        const norm = Math.hypot(qw, qx, qy, qz);
        const q = 4 * i;
        if (norm < 1e-6) {
          this.quats[q] = 1;
          this.quats[q + 1] = 0;
          this.quats[q + 2] = 0;
          this.quats[q + 3] = 0;
        } else {
          const inv = 1 / norm;
          this.quats[q] = qw * inv;
          this.quats[q + 1] = qx * inv;
          this.quats[q + 2] = qy * inv;
          this.quats[q + 3] = qz * inv;
        }
      }
    }
    this.count = count;
    this.radius = radius;
    this.sampleTimeNs = view.getBigUint64(16, true);
    this.v2 = isV2;
    this.keyed = true;
    return true;
  }

  // The view as of the last message, copied (it is posted to the page).
  snapshot(): PiecesSnapshot|null {
    if (!this.keyed) return null;
    return {
      count: this.count,
      radius_m: this.radius,
      sample_time_ns: this.sampleTimeNs.toString(),
      positions: this.positions.slice(0, 3 * this.count),
      in_play: this.inPlay.slice(0, this.count),
      classes: this.classes.map(c => ({...c})),
      class_ids: this.classIds.slice(0, this.count),
      quats: this.quats.slice(0, 4 * this.count)
    };
  }
}

// A delta is stored for at most this many records in a row; the next is a
// keyframe. So `at` replays at most KEYFRAME_EVERY - 1 deltas (each of at
// most MAX_PIECES pieces) onto one keyframe.
export const KEYFRAME_EVERY = 64;
// The history's bound, an estimate of its bytes, not a measure of the
// heap it takes (a small delta's typed arrays cost about twice the
// estimate's overhead): past it the oldest records go first, as `trim`
// drops them. Each record is estimated at RECORD_OVERHEAD_BYTES, plus 30 B
// per piece of a keyframe (xyz + quat + class_id + in_play) or 32 B per piece
// a delta names (with its index).
export const MAX_HISTORY_BYTES = 16 * 1024 * 1024;
const RECORD_OVERHEAD_BYTES = 256;
const KEYFRAME_PIECE_BYTES = 30;
const DELTA_PIECE_BYTES = 32;
const keyframeBytes = (count: number) =>
    RECORD_OVERHEAD_BYTES + KEYFRAME_PIECE_BYTES * count;

type PiecesRecord = {
  time_ns: bigint;
  count: number;
  radius_m: number;
  classes: PieceClassInfo[];
  // Null for a keyframe: `positions`, `in_play`, `class_ids`, and `quats`
  // then hold every piece. Otherwise the pieces this record changed, and
  // their new values.
  indices: Uint16Array|null;
  positions: Float32Array;
  in_play: Uint8Array;
  class_ids: Uint8Array;
  quats: Float32Array;
  bytes: number;
};

// The pieces of the running session over time, so the viewport can show
// them at a playhead other than the latest (REQ-DEV-43). `record` is given
// the decoder's view after each message it applied, and stores only the
// pieces that changed since the previous record, with a keyframe of every
// piece at least every KEYFRAME_EVERY records (and whenever the count,
// radius, or classes change, or a delta would be no smaller): memory grows
// with what moved/rotated, not with every piece per message.
//
// Times are the messages' sample_time_ns, the gateway's node clock: the
// main processor's monotonic clock a telemetry frame's timestamp_ns is also
// read from (the telemetry node's Node::now()), so `at` takes the time of
// the frame the playhead shows.
export class PiecesHistory {
  private records: PiecesRecord[] = [];
  private bytes = 0;
  // The view as of the newest record, to find what the next one changed.
  private readonly positions = new Float32Array(3 * MAX_PIECES);
  private readonly inPlay = new Uint8Array(MAX_PIECES);
  private readonly classIds = new Uint8Array(MAX_PIECES);
  private readonly quats = new Float32Array(4 * MAX_PIECES);
  private readonly changed = new Uint16Array(MAX_PIECES);
  private classes: PieceClassInfo[] = [];
  private count = 0;
  private radius = 0;
  // Deltas stored since the newest keyframe.
  private deltas = 0;

  constructor() {
    this.quats.fill(0);
    for (let i = 0; i < MAX_PIECES; i++) this.quats[4 * i] = 1;
  }

  reset() {
    this.records = [];
    this.bytes = 0;
    this.deltas = 0;
    this.classes = [];
  }

  // Records the view `state` (a decoder's, after it applied a message) as of
  // `time_ns`. A time older than the newest record's is another run of the
  // gateway (its clock went back): what was held is forgotten first.
  record(state: PiecesSnapshot, time_ns: bigint) {
    const newest = this.records.at(-1);
    if (newest && time_ns < newest.time_ns) this.reset();
    const count = state.count;
    const stateClasses = state.classes && state.classes.length > 0 ?
        state.classes.map(c => ({...c})) :
        [defaultSphereClass(state.radius_m)];
    const stateClassIds = state.class_ids ?? new Uint8Array(count);
    let stateQuats = state.quats;
    if (!stateQuats) {
      stateQuats = new Float32Array(4 * count);
      for (let i = 0; i < count; i++) stateQuats[4 * i] = 1;
    }

    let keyframe = this.records.length === 0 || count !== this.count ||
        state.radius_m !== this.radius || !classesEqual(stateClasses, this.classes) ||
        this.deltas >= KEYFRAME_EVERY - 1;
    let changed = 0;
    if (!keyframe) {
      for (let i = 0; i < count; i++) {
        if (state.in_play[i] !== this.inPlay[i] ||
            stateClassIds[i] !== this.classIds[i] ||
            state.positions[3 * i] !== this.positions[3 * i] ||
            state.positions[3 * i + 1] !== this.positions[3 * i + 1] ||
            state.positions[3 * i + 2] !== this.positions[3 * i + 2] ||
            stateQuats[4 * i] !== this.quats[4 * i] ||
            stateQuats[4 * i + 1] !== this.quats[4 * i + 1] ||
            stateQuats[4 * i + 2] !== this.quats[4 * i + 2] ||
            stateQuats[4 * i + 3] !== this.quats[4 * i + 3])
          this.changed[changed++] = i;
      }
      keyframe = changed > 0 &&
          changed * DELTA_PIECE_BYTES >= count * KEYFRAME_PIECE_BYTES;
    }
    let record: PiecesRecord;
    if (keyframe) {
      record = {
        time_ns, count, radius_m: state.radius_m, classes: stateClasses,
        indices: null,
        positions: state.positions.slice(0, 3 * count),
        in_play: state.in_play.slice(0, count),
        class_ids: stateClassIds.slice(0, count),
        quats: stateQuats.slice(0, 4 * count),
        bytes: keyframeBytes(count)
      };
      this.deltas = 0;
    } else {
      const indices = this.changed.slice(0, changed);
      const positions = new Float32Array(3 * changed);
      const inPlay = new Uint8Array(changed);
      const classIds = new Uint8Array(changed);
      const quats = new Float32Array(4 * changed);
      indices.forEach((piece, j) => {
        positions.set(state.positions.subarray(3 * piece, 3 * piece + 3), 3 * j);
        inPlay[j] = state.in_play[piece];
        classIds[j] = stateClassIds[piece];
        quats.set(stateQuats!.subarray(4 * piece, 4 * piece + 4), 4 * j);
      });
      record = {
        time_ns, count, radius_m: state.radius_m, classes: stateClasses,
        indices, positions, in_play: inPlay, class_ids: classIds, quats,
        bytes: RECORD_OVERHEAD_BYTES + DELTA_PIECE_BYTES * changed
      };
      this.deltas++;
    }
    this.positions.set(state.positions.subarray(0, 3 * count));
    this.inPlay.set(state.in_play.subarray(0, count));
    this.classIds.set(stateClassIds.subarray(0, count));
    this.quats.set(stateQuats.subarray(0, 4 * count));
    this.classes = stateClasses;
    this.count = count;
    this.radius = state.radius_m;
    this.records.push(record);
    this.bytes += record.bytes;
    if (this.bytes > MAX_HISTORY_BYTES) this.dropOldest();
  }

  // The pieces as of the last record at or before `t_ns`: what a fresh
  // PiecesDecoder would hold after applying exactly the messages recorded up
  // to then. Null before the first record held.
  at(t_ns: bigint): PiecesSnapshot|null {
    const i = this.indexAt(t_ns);
    return i < 0 ? null : this.materialize(i);
  }

  // The record `at(t_ns)` answers from, as an opaque identity: the same for
  // two times with the same answer, so a caller can skip re-sending it. Null
  // where `at` is.
  recordAt(t_ns: bigint): object|null {
    return this.records[this.indexAt(t_ns)] ?? null;
  }

  // The newest record's identity: the latest view answers from it.
  newest(): object|null {
    return this.records.at(-1) ?? null;
  }

  // Forgets the records before the last one at or before `start_ns` (the
  // retained history's start) and makes that one a keyframe. `at` then
  // answers as before for every time from that record's on, so for
  // `start_ns` and later, and null before it.
  trim(start_ns: bigint) {
    const i = this.indexAt(start_ns);
    if (i > 0) this.dropBefore(i);
  }

  private indexAt(t_ns: bigint): number {
    let lo = 0, hi = this.records.length;
    while (lo < hi) {
      const mid = (lo + hi) >>> 1;
      if (this.records[mid].time_ns <= t_ns)
        lo = mid + 1;
      else
        hi = mid;
    }
    return lo - 1;
  }

  // Past MAX_HISTORY_BYTES: drops the fewest oldest records that bring what
  // is left, its first record made a keyframe, within it (always keeping
  // the newest).
  private dropOldest() {
    let k = 0, kept = this.bytes;
    const fits = () => {
      const head = this.records[k];
      return kept - head.bytes +
          (head.indices === null ? head.bytes : keyframeBytes(head.count)) <=
          MAX_HISTORY_BYTES;
    };
    while (k < this.records.length - 1 && !fits())
      kept -= this.records[k++].bytes;
    this.dropBefore(k);
  }

  // The records before index `k` go; record `k` becomes a keyframe of its
  // view, in place, so its identity (recordAt) is unchanged.
  private dropBefore(k: number) {
    if (k <= 0) return;
    const head = this.records[k];
    if (head.indices !== null) {
      const view = this.materialize(k);
      this.bytes -= head.bytes;
      head.indices = null;
      head.positions = view.positions;
      head.in_play = view.in_play;
      head.class_ids = view.class_ids!;
      head.quats = view.quats!;
      head.bytes = keyframeBytes(head.count);
      this.bytes += head.bytes;
    }
    for (let r = 0; r < k; r++) this.bytes -= this.records[r].bytes;
    this.records.splice(0, k);
    let since = 0;
    for (let r = this.records.length - 1; this.records[r].indices !== null; r--)
      since++;
    this.deltas = since;
  }

  // Record `i`'s view: its keyframe, then every delta after it up to `i`.
  private materialize(i: number): PiecesSnapshot {
    let k = i;
    while (this.records[k].indices !== null) k--;
    const key = this.records[k];
    const positions = key.positions.slice();
    const inPlay = key.in_play.slice();
    const classIds = key.class_ids.slice();
    const quats = key.quats.slice();
    for (let r = k + 1; r <= i; r++) {
      const delta = this.records[r];
      delta.indices!.forEach((piece, j) => {
        positions.set(delta.positions.subarray(3 * j, 3 * j + 3), 3 * piece);
        inPlay[piece] = delta.in_play[j];
        classIds[piece] = delta.class_ids[j];
        quats.set(delta.quats.subarray(4 * j, 4 * j + 4), 4 * piece);
      });
    }
    const record = this.records[i];
    return {
      count: record.count,
      radius_m: record.radius_m,
      sample_time_ns: record.time_ns.toString(),
      positions,
      in_play: inPlay,
      classes: record.classes.map(c => ({...c})),
      class_ids: classIds,
      quats
    };
  }
}

// Writes the instance transform of each piece in play into `out` (16 floats
// each, column-major as THREE.Matrix4.elements: a uniform scale of the
// radius, for a unit sphere, then the piece's position), in piece order,
// and returns how many it wrote. `out` holds at least 16 * MAX_PIECES
// floats and is reused: nothing is allocated. Non-finite coordinates,
// invalid radii, and counts past the snapshot or output bounds are skipped.
export function pieceMatrices(snapshot: PiecesSnapshot, out: Float32Array): number {
  const rawRadius = snapshot.radius_m;
  if (!Number.isFinite(rawRadius) || rawRadius < 0) return 0;
  const r = rawRadius === 0 ? 0 : rawRadius;
  const rawCount = Number.isInteger(snapshot.count) && snapshot.count > 0 ?
      snapshot.count : 0;
  const count = Math.min(
      rawCount, MAX_PIECES, snapshot.in_play.length,
      Math.floor(snapshot.positions.length / 3));
  const capacity = Math.floor(out.length / 16);
  let n = 0;
  for (let i = 0; i < count && n < capacity; i++) {
    if (!snapshot.in_play[i]) continue;
    const x = snapshot.positions[3 * i];
    const y = snapshot.positions[3 * i + 1];
    const z = snapshot.positions[3 * i + 2];
    if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z))
      continue;
    const m = 16 * n++;
    out.fill(0, m, m + 16);
    out[m] = r;
    out[m + 5] = r;
    out[m + 10] = r;
    out[m + 12] = x;
    out[m + 13] = y;
    out[m + 14] = z;
    out[m + 15] = 1;
  }
  return n;
}
