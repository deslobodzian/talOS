// Pure field geometry and viewport math for the field panel. No React, no DOM:
// every function here maps numbers to numbers so it can be unit-tested without
// a browser. The SVG user space has the field origin at bottom-left, +X
// pointing right and +Y pointing up; SVG y grows downward, so `toPy` flips.
//
// The field's size is the robot config's [field] (REQ-DEV-51), carried in
// the session manifest; there is no default, since any default would be some
// game's field. With a field, the flip puts its far edge (y = width_m) at
// SVG y 0, so the field fills [0, length] x [0, width] in user units. With
// none, the flip is about y = 0 and the view fits the data shown.

import type {FieldSize} from '../../data/manifest';

export type {FieldSize};

export const PX_PER_M = 50;

// Padding around the field (or the data) for the axis arrows and labels.
export const FIELD_MARGIN_PX = 25;

// The smallest span, metres, of a view fitted to data: one pose, or none, is
// shown in a box this wide rather than a degenerate one.
export const MIN_DATA_SPAN_M = 4;

export type PointM = {x: number; y: number};

// A rectangle in SVG user space, as a viewBox wants it.
export type Viewport = {x: number; y: number; width: number; height: number};

// The field's extent in SVG user units, or null with no field.
export function fieldPx(field: FieldSize|null): {width: number; height: number}|null {
  return field ? {width: field.length_m * PX_PER_M, height: field.width_m * PX_PER_M} :
                 null;
}

export const toPx = (x: number) => x * PX_PER_M;
export const toPy = (y: number, field: FieldSize|null) =>
    (field ? field.width_m * PX_PER_M : 0) - y * PX_PER_M;

export const clamp = (v: number, lo: number, hi: number) =>
    Math.min(hi, Math.max(lo, v));

// One-sigma uncertainty ellipse radii from the x/y standard deviations
// (metres). Non-finite or negative stds collapse to a zero radius (a dot)
// rather than poisoning the SVG. `sigma` scales to a wider confidence band.
export function uncertaintyEllipse(xStd: number, yStd: number, sigma = 1):
    {rx: number; ry: number} {
  const s = Math.max(0, Number.isFinite(sigma) ? sigma : 1);
  const r = (std: number) => Math.max(0, Number.isFinite(std) ? std : 0);
  return {rx: r(xStd) * s, ry: r(yStd) * s};
}

// Fade factor for an observation sampled at `sampleTimeNs` relative to
// `nowNs` (both uint64 nanosecond counts, carried as numbers or decimal
// strings): 1 while fresh, 0 once the sample is `maxAgeNs` old. A sample in
// the future by clock skew reads as fresh (age clamps to 0) rather than
// over-faded.
export function stalenessFade(sampleTimeNs: number|string,
                              nowNs: number|string, maxAgeNs = 1e9): number {
  const age = Number(nowNs) - Number(sampleTimeNs);
  if (age <= 0) return 1;
  if (age >= maxAgeNs) return 0;
  return 1 - age / maxAgeNs;
}

// The whole view: with a field, the field plus margin for the axis labels;
// with none, the box around `data` (the poses and trails shown), at least
// MIN_DATA_SPAN_M on a side, plus the same margin. With no data either it is
// that square with the origin at its lower-left corner.
export function wholeFieldViewport(field: FieldSize|null,
                                   data: readonly PointM[] = []): Viewport {
  const size = fieldPx(field);
  if (size) {
    return {
      x: -FIELD_MARGIN_PX,
      y: -FIELD_MARGIN_PX,
      width: size.width + 2 * FIELD_MARGIN_PX,
      height: size.height + 2 * FIELD_MARGIN_PX
    };
  }
  let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
  for (const p of data) {
    if (!Number.isFinite(p.x) || !Number.isFinite(p.y)) continue;
    minX = Math.min(minX, p.x);
    maxX = Math.max(maxX, p.x);
    minY = Math.min(minY, p.y);
    maxY = Math.max(maxY, p.y);
  }
  if (!Number.isFinite(minX)) {
    minX = 0, maxX = MIN_DATA_SPAN_M, minY = 0, maxY = MIN_DATA_SPAN_M;
  }
  const grow = (lo: number, hi: number): [number, number] => {
    const pad = Math.max(0, MIN_DATA_SPAN_M - (hi - lo)) / 2;
    return [lo - pad, hi + pad];
  };
  [minX, maxX] = grow(minX, maxX);
  [minY, maxY] = grow(minY, maxY);
  return {
    x: toPx(minX) - FIELD_MARGIN_PX,
    y: toPy(maxY, null) - FIELD_MARGIN_PX,
    width: (maxX - minX) * PX_PER_M + 2 * FIELD_MARGIN_PX,
    height: (maxY - minY) * PX_PER_M + 2 * FIELD_MARGIN_PX
  };
}

// Follow mode: a square `windowMeters` viewport centred on the robot, clamped
// so the window never leaves the field; in an axis where the field is
// narrower than the window, centred on the field's middle instead. With no
// field, never clamped.
export function followViewport(robot: PointM, field: FieldSize|null,
                               windowMeters = 4): Viewport {
  const half = (windowMeters * PX_PER_M) / 2;
  const size = fieldPx(field);
  let cx = toPx(robot.x), cy = toPy(robot.y, field);
  if (size) {
    const fit = (c: number, extent: number) =>
        extent < 2 * half ? extent / 2 : clamp(c, half, extent - half);
    cx = fit(cx, size.width);
    cy = fit(cy, size.height);
  }
  return {x: cx - half, y: cy - half, width: half * 2, height: half * 2};
}

// Zoom `viewport` by `factor` while keeping the SVG user-space point
// (anchorX, anchorY) fixed on screen. A non-positive factor is a no-op.
export function zoomViewport(vp: Viewport, factor: number,
                             anchorX: number, anchorY: number): Viewport {
  if (!Number.isFinite(factor) || factor <= 0) return vp;
  const w = vp.width * factor;
  const h = vp.height * factor;
  return {
    x: anchorX - (anchorX - vp.x) * (w / vp.width),
    y: anchorY - (anchorY - vp.y) * (h / vp.height),
    width: w,
    height: h
  };
}
