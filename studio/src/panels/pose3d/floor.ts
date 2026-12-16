// The 3D viewport's floor, from the session's [field] (REQ-DEV-51): numbers
// only, so a test checks it without WebGL. With a field, a slab of its size
// centred on the field's middle, a metre grid over it as wide as its longer
// side, and the orbit about that middle. With none, no slab: only a metre
// grid NO_FIELD_GRID_M on a side about the origin, which the orbit turns
// about, and the axes there, nothing that reads as a field's edge.

import type {FieldSize} from '../../data/manifest';

// Without a field, the grid drawn around the origin: this many metres on a
// side, one line a metre.
export const NO_FIELD_GRID_M = 20;

// Drop the floor slab's top face 2 mm below z = 0 so it never Z-fights with
// coplanar field GLB carpet faces at z = 0.000.
export const FLOOR_SLAB_HEIGHT_M = 0.08;
export const FLOOR_SLAB_TOP_OFFSET_M = -0.002;
export const FLOOR_SLAB_CENTER_Z_M =
    FLOOR_SLAB_TOP_OFFSET_M - FLOOR_SLAB_HEIGHT_M / 2;

export type Floor = {
  // The field's slab, x by y metres, centred at `centre`; null with no field.
  slab: {length_m: number; width_m: number}|null;
  // The square metre grid's side, metres, centred at `centre`.
  grid_m: number;
  // The grid's and slab's centre and the orbit's target, field frame metres.
  centre: [number, number];
};

export function floorOf(field: FieldSize|null): Floor {
  if (!field) return {slab: null, grid_m: NO_FIELD_GRID_M, centre: [0, 0]};
  return {
    slab: {length_m: field.length_m, width_m: field.width_m},
    grid_m: Math.ceil(Math.max(field.length_m, field.width_m)),
    centre: [field.length_m / 2, field.width_m / 2]
  };
}
