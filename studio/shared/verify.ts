// Allocation-free FlatBuffer schema verifier for TLM3 frames.
//
// JS generated accessors do not verify untrusted offsets; every frame slice is
// verified here before any DataView or ByteBuffer reads occur. All offsets
// inside a frame are relative to `base`.

export const MAX_FRAME_BYTES = 16384;
// The dictionary limits of talOS/telemetry/wire.h (docs/DATA_FLOW.md): the
// producer never emits past them and Studio decodes up to exactly them, so no
// dictionary the producer emits blanks the stream.
export const MAX_DICTIONARY_STRING_BYTES = 256;
export const MAX_ENUM_LABELS = 1024;
// Maximum channels and multi-page dictionary count, matching kMaxChannels
// (2048) in talOS/telemetry/wire.h (REQ-CONTRACT-28).
export const MAX_CHANNELS = 2048;
export const MAX_DICTIONARY_PAGES = 2048;

const MIN_FRAME_BYTES = 16;
const SIZE_PREFIX_BYTES = 4;
const ROOT_REF_OFFSET_BYTES = 4;
const MAGIC_T = 0x54;
const MAGIC_L = 0x4c;
const MAGIC_M = 0x4d;
const MAGIC_3 = 0x33;

const ROOT_FIELD_WIDTHS = [8, 8, 8, 4, 48, 2, 2, 4, 1, 4, 4, 4, 4, 4];
const ENTRY_FIELD_WIDTHS = [4, 4, 4, 1, 1];
const scratchEntryFields = new Int32Array(ENTRY_FIELD_WIDTHS.length);

function verifyTableAt(view: DataView, base: number, len: number, p: number,
                       widths: readonly number[], out: Int32Array): void {
  if (p < 0 || p + 4 > len) throw Error('Truncated FlatBuffer');
  const vt = p - view.getInt32(base + p, true);
  if (vt < 0 || vt + 4 > len) throw Error('Truncated FlatBuffer');
  const n = view.getUint16(base + vt, true);
  const size = view.getUint16(base + vt + 2, true);
  if (n < 4 || (n & 1) !== 0 || size < 4) throw Error('Invalid table');
  if (vt + n > len || p + size > len) throw Error('Truncated FlatBuffer');
  for (let i = 0; i < widths.length; i++) {
    if (4 + i * 2 >= n) {
      out[i] = 0;
      continue;
    }
    const o = view.getUint16(base + vt + 4 + i * 2, true);
    if (o === 0) {
      out[i] = 0;
      continue;
    }
    const w = widths[i];
    if (o < 4 || o + w > size) throw Error('Invalid field');
    const abs = p + o;
    if (abs + w > len) throw Error('Truncated FlatBuffer');
    out[i] = abs;
  }
}

function verifyRefAt(view: DataView, base: number, len: number, p: number): number {
  if (p < 0 || p + 4 > len) throw Error('Truncated FlatBuffer');
  const n = view.getUint32(base + p, true);
  if (n < 4) throw Error('Invalid offset');
  const q = p + n;
  if (q + 4 > len) throw Error('Truncated FlatBuffer');
  return q;
}

function verifyVectorAt(view: DataView, base: number, len: number, p: number,
                        width: number): void {
  if (p === 0) return;
  const q = verifyRefAt(view, base, len, p);
  const count = view.getUint32(base + q, true);
  if (q + 4 + count * width > len) throw Error('Truncated FlatBuffer');
}

// Verifies one size-prefixed TLM3 frame at `bytes[base .. base + len)` and
// writes its verified root field offsets (relative to `base`, or 0 if absent)
// into `fieldsOut` (length >= 14).
export function verifyFrameAt(bytes: Uint8Array, view: DataView, base: number,
                              len: number, fieldsOut: Int32Array): void {
  if (len < MIN_FRAME_BYTES || len > MAX_FRAME_BYTES ||
      view.getUint32(base, true) !== len - SIZE_PREFIX_BYTES)
    throw Error('Invalid size prefix');
  if (bytes[base + 8] !== MAGIC_T || bytes[base + 9] !== MAGIC_L ||
      bytes[base + 10] !== MAGIC_M || bytes[base + 11] !== MAGIC_3)
    throw Error('Invalid identifier');
  const root = verifyRefAt(view, base, len, ROOT_REF_OFFSET_BYTES);
  verifyTableAt(view, base, len, root, ROOT_FIELD_WIDTHS, fieldsOut);
  verifyVectorAt(view, base, len, fieldsOut[9], 4);
  verifyVectorAt(view, base, len, fieldsOut[10], 8);
  verifyVectorAt(view, base, len, fieldsOut[11], 4);
  if (fieldsOut[13] !== 0) {
    // The producer writes every dictionary string once, so their text fits in
    // the frame; offsets shared to multiply it past that (a decode bomb) are
    // refused. Value and entry counts need no cap: each one takes frame bytes.
    let text = len;
    const verifyString = (p: number) => {
      if (p === 0) throw Error('Missing name');
      const q = verifyRefAt(view, base, len, p);
      const n = view.getUint32(base + q, true);
      if (n > MAX_DICTIONARY_STRING_BYTES) throw Error('Name too long');
      if (q + 4 + n + 1 > len) throw Error('Truncated FlatBuffer');
      if (bytes[base + q + 4 + n] !== 0) throw Error('Invalid string');
      text -= n + 1;
      if (text < 0) throw Error('Dictionary text exceeds its frame');
    };
    const q = verifyRefAt(view, base, len, fieldsOut[13]);
    const n = view.getUint32(base + q, true);
    if (q + 4 + n * 4 > len) throw Error('Truncated FlatBuffer');
    for (let i = 0; i < n; i++) {
      const entry = verifyRefAt(view, base, len, q + 4 + i * 4);
      verifyTableAt(view, base, len, entry, ENTRY_FIELD_WIDTHS, scratchEntryFields);
      verifyString(scratchEntryFields[0]);
      if (scratchEntryFields[1] !== 0) verifyString(scratchEntryFields[1]);
      if (scratchEntryFields[2] !== 0) {
        const lq = verifyRefAt(view, base, len, scratchEntryFields[2]);
        const ln = view.getUint32(base + lq, true);
        if (ln > MAX_ENUM_LABELS) throw Error('Too many labels');
        if (lq + 4 + ln * 4 > len) throw Error('Truncated FlatBuffer');
        for (let j = 0; j < ln; j++) verifyString(lq + 4 + j * 4);
      }
    }
  } else if (fieldsOut[4] === 0) {
    throw Error('Missing chassis');
  }
}
