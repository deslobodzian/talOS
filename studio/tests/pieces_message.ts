// A bridge pieces message (studio/bridge/README.md "Game pieces"), written
// from the layout the README states, for the tests that read one.
export type PieceRecord = {
  index: number; in_play: boolean; x_mm: number; y_mm: number; z_mm: number;
};

export function piecesMessage(keyframe: boolean, count: number, radius_m: number,
                              time_ns: bigint, records: PieceRecord[]): Uint8Array {
  const bytes = new Uint8Array(24 + 16 * records.length);
  const view = new DataView(bytes.buffer);
  bytes.set([0x50, 0x43, 0x53, 0x31]);
  view.setUint8(4, keyframe ? 1 : 0);
  view.setUint16(6, records.length, true);
  view.setUint32(8, count, true);
  view.setFloat32(12, radius_m, true);
  view.setBigUint64(16, time_ns, true);
  records.forEach((r, i) => {
    const at = 24 + 16 * i;
    view.setUint16(at, r.index, true);
    view.setUint8(at + 2, r.in_play ? 1 : 0);
    view.setInt32(at + 4, r.x_mm, true);
    view.setInt32(at + 8, r.y_mm, true);
    view.setInt32(at + 12, r.z_mm, true);
  });
  return bytes;
}

export type PieceClassInput = {
  shape: number;
  radius_m: number;
  half_length_m: number;
  rgba: number;
};

export type PieceV2Record = {
  index: number;
  in_play: boolean;
  class_id: number;
  x_mm: number;
  y_mm: number;
  z_mm: number;
  qw?: number;
  qx?: number;
  qy?: number;
  qz?: number;
};

export function piecesV2Message(
    keyframe: boolean,
    count: number,
    fallback_radius_m: number,
    time_ns: bigint,
    classes: readonly PieceClassInput[],
    records: readonly PieceV2Record[],
    classesCountOverride?: number): Uint8Array {
  const classesCount = classesCountOverride ?? classes.length;
  const classTableBytes = keyframe ? 16 * classes.length : 0;
  const bytes = new Uint8Array(24 + classTableBytes + 24 * records.length);
  const view = new DataView(bytes.buffer);
  bytes.set([0x50, 0x43, 0x53, 0x32]);
  view.setUint8(4, keyframe ? 1 : 0);
  view.setUint8(5, classesCount);
  view.setUint16(6, records.length, true);
  view.setUint32(8, count, true);
  view.setFloat32(12, fallback_radius_m, true);
  view.setBigUint64(16, time_ns, true);
  let at = 24;
  if (keyframe) {
    for (const c of classes) {
      view.setUint8(at, c.shape);
      view.setFloat32(at + 4, c.radius_m, true);
      view.setFloat32(at + 8, c.half_length_m, true);
      view.setUint32(at + 12, c.rgba >>> 0, true);
      at += 16;
    }
  }
  for (const r of records) {
    view.setUint16(at, r.index, true);
    view.setUint8(at + 2, r.in_play ? 1 : 0);
    view.setUint8(at + 3, r.class_id);
    view.setInt32(at + 4, r.x_mm, true);
    view.setInt32(at + 8, r.y_mm, true);
    view.setInt32(at + 12, r.z_mm, true);
    view.setInt16(at + 16, r.qw ?? 32767, true);
    view.setInt16(at + 18, r.qx ?? 0, true);
    view.setInt16(at + 20, r.qy ?? 0, true);
    view.setInt16(at + 22, r.qz ?? 0, true);
    at += 24;
  }
  return bytes;
}
