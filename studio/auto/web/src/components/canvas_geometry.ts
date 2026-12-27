// Pure, DOM-free geometric builders for variable-width corridors, swept
// rectangular bumper envelopes, field keep-out polygons, and field-anchored
// spatial gates (REQ-DEV-51, REQ-DEV-57).

import {
  clamp,
  computeFootprintCorners2D,
  transformGateForAlliance,
} from '../field_math';
import type {
  Alliance,
  AllianceFlip,
  EvaluatedSample,
  FieldKeepout,
  Pose2D,
  RolloutSample,
  SpatialGate,
  SpatialPathSpec,
  SpatialZone,
  WallClearanceEvaluation,
} from '../types';

export interface Point2D {
  x_m: number;
  y_m: number;
}

export interface CorridorWidthsM {
  left_m: number;
  right_m: number;
}

export interface CorridorRibbon {
  left: Point2D[];
  right: Point2D[];
}

export type BumperClearanceStatus = 'clear' | 'below_margin' | 'collided';

export interface SweptBumperFrame {
  sampleIndex: number;
  pose: Pose2D;
  corners: [Point2D, Point2D, Point2D, Point2D];
  status: BumperClearanceStatus;
}

export interface SweptBumperSegment {
  sampleIndex: number;
  hull: Point2D[];
  status: BumperClearanceStatus;
}

export interface SweptBumperEnvelope {
  frames: SweptBumperFrame[];
  segments: SweptBumperSegment[];
}

export interface TrackPoseLike {
  x_m: number;
  y_m: number;
  heading_rad: number;
  clearance_m?: number;
  collided?: boolean;
  below_margin?: boolean;
}

export interface GateLaneGeometry {
  entry: Point2D;
  exit: Point2D;
  center: Point2D;
  length_m: number;
  dir_x: number;
  dir_y: number;
  left_norm_x: number;
  left_norm_y: number;
  corridor_left_m: number;
  corridor_right_m: number;
  entry_left: Point2D;
  exit_left: Point2D;
  exit_right: Point2D;
  entry_right: Point2D;
  allowed_headings_rad: number[];
}

const DEFAULT_MAX_SWEPT_FRAMES = 96;
const MIN_TANGENT_NORM_M = 1e-6;
const MIN_CORRIDOR_M = 0.01;
const MIN_GATE_NORM_M = 1e-6;
const WAYPOINT_BLEND_WINDOW_M = 0.75;
const MIN_CURVATURE_CLAMP_RADPM = 1e-4;
const INNER_CORRIDOR_RADIUS_RATIO = 0.92;

function statusSeverity(status: BumperClearanceStatus): number {
  if (status === 'collided') return 2;
  if (status === 'below_margin') return 1;
  return 0;
}

function worstStatus(
  a: BumperClearanceStatus,
  b: BumperClearanceStatus,
): BumperClearanceStatus {
  return statusSeverity(a) >= statusSeverity(b) ? a : b;
}

// Converts a field-frame `FieldKeepout` (oriented box or polygon) into an
// ordered 2D polygon in field-frame metres.
export function keepoutToPolygonPoints(keepout: FieldKeepout): Point2D[] {
  if (keepout.kind === 'box') {
    if (
      !Number.isFinite(keepout.x_m) ||
      !Number.isFinite(keepout.y_m) ||
      !Number.isFinite(keepout.yaw_rad) ||
      !Number.isFinite(keepout.length_m) ||
      !Number.isFinite(keepout.width_m) ||
      keepout.length_m <= 0 ||
      keepout.width_m <= 0
    ) {
      return [];
    }
    const corners = computeFootprintCorners2D(
      {x_m: keepout.x_m, y_m: keepout.y_m, yaw_rad: keepout.yaw_rad},
      keepout.length_m,
      keepout.width_m,
    );
    return [...corners];
  }
  return keepout.vertices
    .filter(([x, y]) => Number.isFinite(x) && Number.isFinite(y))
    .map(([x_m, y_m]) => ({x_m, y_m}));
}

export function polygonCentroid(pts: readonly Point2D[]): Point2D {
  if (pts.length === 0) return {x_m: 0, y_m: 0};
  let sx = 0;
  let sy = 0;
  for (const p of pts) {
    sx += p.x_m;
    sy += p.y_m;
  }
  return {x_m: sx / pts.length, y_m: sy / pts.length};
}

// Resolves per-sample left/right corridor widths (m). Uses authoritative
// backend `corridor_left_m` / `corridor_right_m` when present, falling back to
// waypoint `corridor_m` interpolation narrowed by any active `spec.zones`.
export function resolveSampleCorridorWidths(
  spec: SpatialPathSpec,
  samples: readonly EvaluatedSample[],
): CorridorWidthsM[] {
  const defaultC =
    Number.isFinite(spec.default_corridor_m) && spec.default_corridor_m > 0
      ? spec.default_corridor_m
      : 0.4;
  if (samples.length === 0) return [];

  // Approximate waypoint arc-lengths for fallback when backend omits per-sample widths.
  const needsFallback = samples.some(
    s =>
      !(
        typeof s.corridor_left_m === 'number' &&
        Number.isFinite(s.corridor_left_m) &&
        s.corridor_left_m > 0 &&
        typeof s.corridor_right_m === 'number' &&
        Number.isFinite(s.corridor_right_m) &&
        s.corridor_right_m > 0
      ),
  );
  const wpArcLengths: number[] = [];
  if (needsFallback && spec.waypoints.length > 0) {
    let accS = 0;
    wpArcLengths.push(0);
    for (let i = 1; i < spec.waypoints.length; i++) {
      accS += Math.hypot(
        spec.waypoints[i].x_m - spec.waypoints[i - 1].x_m,
        spec.waypoints[i].y_m - spec.waypoints[i - 1].y_m,
      );
      wpArcLengths.push(accS);
    }
    const totalSampleS = samples[samples.length - 1].s_m;
    if (accS > MIN_TANGENT_NORM_M && totalSampleS > MIN_TANGENT_NORM_M) {
      const scale = totalSampleS / accS;
      for (let i = 0; i < wpArcLengths.length; i++) {
        wpArcLengths[i] *= scale;
      }
    }
  }

  return samples.map(s => {
    if (
      typeof s.corridor_left_m === 'number' &&
      Number.isFinite(s.corridor_left_m) &&
      s.corridor_left_m > 0 &&
      typeof s.corridor_right_m === 'number' &&
      Number.isFinite(s.corridor_right_m) &&
      s.corridor_right_m > 0
    ) {
      return {
        left_m: Math.max(MIN_CORRIDOR_M, s.corridor_left_m),
        right_m: Math.max(MIN_CORRIDOR_M, s.corridor_right_m),
      };
    }

    let c = defaultC;
    if (wpArcLengths.length >= 2) {
      // Linearly interpolate between enclosing waypoint corridors.
      let seg = 0;
      for (let i = 0; i < wpArcLengths.length - 1; i++) {
        if (s.s_m >= wpArcLengths[i]) seg = i;
      }
      const s0 = wpArcLengths[seg];
      const s1 = wpArcLengths[seg + 1];
      const c0 = spec.waypoints[seg]?.corridor_m ?? defaultC;
      const c1 = spec.waypoints[seg + 1]?.corridor_m ?? defaultC;
      const span = Math.max(MIN_TANGENT_NORM_M, s1 - s0);
      const t = clamp((s.s_m - s0) / span, 0, 1);
      c = c0 + (c1 - c0) * t;
      // Also honor narrow waypoint corridors tightly near each waypoint.
      for (let i = 0; i < spec.waypoints.length; i++) {
        const wpc = spec.waypoints[i].corridor_m;
        if (wpc !== undefined && Math.abs(s.s_m - wpArcLengths[i]) <= WAYPOINT_BLEND_WINDOW_M) {
          const blend = Math.abs(s.s_m - wpArcLengths[i]) / WAYPOINT_BLEND_WINDOW_M;
          c = Math.min(c, wpc + (c - wpc) * blend);
        }
      }
    }

    for (const z of spec.zones) {
      if (
        z.corridor_m !== undefined &&
        Number.isFinite(z.corridor_m) &&
        z.corridor_m > 0 &&
        s.s_m >= z.s_start_m &&
        s.s_m <= z.s_end_m
      ) {
        c = Math.min(c, z.corridor_m);
      }
    }
    const clampedC = Math.max(MIN_CORRIDOR_M, c);
    return {left_m: clampedC, right_m: clampedC};
  });
}

function sampleLeftNormal(
  samples: readonly {x_m: number; y_m: number; heading_rad: number}[],
  idx: number,
): {nx: number; ny: number} {
  const prev = samples[Math.max(0, idx - 1)];
  const next = samples[Math.min(samples.length - 1, idx + 1)];
  const dx = next.x_m - prev.x_m;
  const dy = next.y_m - prev.y_m;
  const len = Math.hypot(dx, dy);
  if (len > MIN_TANGENT_NORM_M) {
    return {nx: -dy / len, ny: dx / len};
  }
  const h = samples[idx].heading_rad;
  return {nx: -Math.sin(h), ny: Math.cos(h)};
}

function miterBackwardFolds(
  side: Point2D[],
  samples: readonly EvaluatedSample[],
): void {
  for (let i = 1; i < side.length; i++) {
    const segDx = samples[i].x_m - samples[i - 1].x_m;
    const segDy = samples[i].y_m - samples[i - 1].y_m;
    const edgeDx = side[i].x_m - side[i - 1].x_m;
    const edgeDy = side[i].y_m - side[i - 1].y_m;
    if (edgeDx * segDx + edgeDy * segDy < 0) {
      const midX = 0.5 * (side[i - 1].x_m + side[i].x_m);
      const midY = 0.5 * (side[i - 1].y_m + side[i].y_m);
      side[i - 1] = {x_m: midX, y_m: midY};
      side[i] = {x_m: midX, y_m: midY};
    }
  }
}

// Builds left and right boundary polylines for the true variable-width corridor,
// clamping inner offsets on high-curvature turns to prevent bow-tie cusps.
export function computeCorridorRibbonPolygon(
  spec: SpatialPathSpec,
  samples: readonly EvaluatedSample[],
): CorridorRibbon {
  if (samples.length < 2) return {left: [], right: []};
  const widths = resolveSampleCorridorWidths(spec, samples);
  const left: Point2D[] = [];
  const right: Point2D[] = [];
  for (let i = 0; i < samples.length; i++) {
    const s = samples[i];
    const {nx, ny} = sampleLeftNormal(samples, i);
    const w = widths[i];
    let effLeft = w.left_m;
    let effRight = w.right_m;
    if (Number.isFinite(s.curvature_radpm)) {
      if (s.curvature_radpm > MIN_CURVATURE_CLAMP_RADPM) {
        effLeft = Math.min(
          effLeft,
          Math.max(
            MIN_CORRIDOR_M,
            INNER_CORRIDOR_RADIUS_RATIO / s.curvature_radpm,
          ),
        );
      } else if (s.curvature_radpm < -MIN_CURVATURE_CLAMP_RADPM) {
        effRight = Math.min(
          effRight,
          Math.max(
            MIN_CORRIDOR_M,
            INNER_CORRIDOR_RADIUS_RATIO / -s.curvature_radpm,
          ),
        );
      }
    }
    left.push({x_m: s.x_m + nx * effLeft, y_m: s.y_m + ny * effLeft});
    right.push({x_m: s.x_m - nx * effRight, y_m: s.y_m - ny * effRight});
  }
  miterBackwardFolds(left, samples);
  miterBackwardFolds(right, samples);
  return {left, right};
}

function interpolateRibbonEdgeAtS(
  edge: readonly Point2D[],
  samples: readonly EvaluatedSample[],
  targetS: number,
): Point2D {
  const n = Math.min(edge.length, samples.length);
  if (targetS <= samples[0].s_m) return edge[0];
  if (targetS >= samples[n - 1].s_m) return edge[n - 1];
  let lo = 0;
  let hi = n - 1;
  while (hi - lo > 1) {
    const mid = (lo + hi) >> 1;
    if (samples[mid].s_m <= targetS) lo = mid;
    else hi = mid;
  }
  const span = samples[hi].s_m - samples[lo].s_m;
  const alpha =
    span > MIN_TANGENT_NORM_M
      ? clamp((targetS - samples[lo].s_m) / span, 0, 1)
      : 0;
  return {
    x_m: edge[lo].x_m + (edge[hi].x_m - edge[lo].x_m) * alpha,
    y_m: edge[lo].y_m + (edge[hi].y_m - edge[lo].y_m) * alpha,
  };
}

// Slices an already-computed `CorridorRibbon` between exact arc-length bounds
// `[sStartM, sEndM]`, interpolating boundary points so narrow zones align flush
// with their start/end handles without recomputing the full corridor per zone.
export function sliceCorridorRibbon(
  ribbon: CorridorRibbon,
  samples: readonly EvaluatedSample[],
  sStartM: number,
  sEndM: number,
): CorridorRibbon {
  const n = Math.min(ribbon.left.length, ribbon.right.length, samples.length);
  if (n < 2 || !Number.isFinite(sStartM) || !Number.isFinite(sEndM)) {
    return {left: [], right: []};
  }
  const minS = samples[0].s_m;
  const maxS = samples[n - 1].s_m;
  const loS = clamp(Math.min(sStartM, sEndM), minS, maxS);
  const hiS = clamp(Math.max(sStartM, sEndM), minS, maxS);
  if (hiS - loS <= MIN_TANGENT_NORM_M) return {left: [], right: []};

  const left: Point2D[] = [interpolateRibbonEdgeAtS(ribbon.left, samples, loS)];
  const right: Point2D[] = [
    interpolateRibbonEdgeAtS(ribbon.right, samples, loS),
  ];
  for (let i = 0; i < n; i++) {
    const sM = samples[i].s_m;
    if (sM > loS + MIN_TANGENT_NORM_M && sM < hiS - MIN_TANGENT_NORM_M) {
      left.push(ribbon.left[i]);
      right.push(ribbon.right[i]);
    }
  }
  left.push(interpolateRibbonEdgeAtS(ribbon.left, samples, hiS));
  right.push(interpolateRibbonEdgeAtS(ribbon.right, samples, hiS));
  return {left, right};
}

export function computeZoneRibbonSlice(
  spec: SpatialPathSpec,
  samples: readonly EvaluatedSample[],
  zone: SpatialZone,
): CorridorRibbon {
  if (samples.length < 2) return {left: [], right: []};
  const full = computeCorridorRibbonPolygon(spec, samples);
  return sliceCorridorRibbon(full, samples, zone.s_start_m, zone.s_end_m);
}

// Andrew's monotone chain 2D convex hull (CCW order) for <= 8 corner points.
export function convexHull2D(points: readonly Point2D[]): Point2D[] {
  if (points.length <= 2) return points.slice();
  const sorted = points
    .slice()
    .sort((a, b) => a.x_m - b.x_m || a.y_m - b.y_m);
  const cross = (o: Point2D, a: Point2D, b: Point2D) =>
    (a.x_m - o.x_m) * (b.y_m - o.y_m) - (a.y_m - o.y_m) * (b.x_m - o.x_m);

  const lower: Point2D[] = [];
  for (const p of sorted) {
    while (
      lower.length >= 2 &&
      cross(lower[lower.length - 2], lower[lower.length - 1], p) <= 0
    ) {
      lower.pop();
    }
    lower.push(p);
  }
  const upper: Point2D[] = [];
  for (let i = sorted.length - 1; i >= 0; i--) {
    const p = sorted[i];
    while (
      upper.length >= 2 &&
      cross(upper[upper.length - 2], upper[upper.length - 1], p) <= 0
    ) {
      upper.pop();
    }
    upper.push(p);
  }
  lower.pop();
  upper.pop();
  return lower.concat(upper);
}

export function classifyTrackSampleStatus(
  sampleIndex: number,
  sample: TrackPoseLike,
  wallClearance?: WallClearanceEvaluation | null,
): BumperClearanceStatus {
  if (sample.collided === true) return 'collided';
  if (
    typeof sample.clearance_m === 'number' &&
    Number.isFinite(sample.clearance_m) &&
    sample.clearance_m < 0
  ) {
    return 'collided';
  }
  if (sample.below_margin === true) return 'below_margin';
  if (wallClearance) {
    if (
      wallClearance.collided &&
      wallClearance.worst_sample_index === sampleIndex
    ) {
      return 'collided';
    }
    for (const span of wallClearance.low_clearance_spans) {
      if (sampleIndex >= span.start_index && sampleIndex <= span.end_index) {
        return span.collided ? 'collided' : 'below_margin';
      }
    }
    if (
      wallClearance.below_margin &&
      wallClearance.worst_sample_index === sampleIndex
    ) {
      return 'below_margin';
    }
  }
  return 'clear';
}

// Computes swept rectangular bumper hull segments along either an MPCC rollout
// track or an evaluated ideal centerline. Preserves endpoints, every collided
// or low-clearance sample, and `wallClearance.worst_sample_index` even when
// subsampling dense tracks.
export function computeSweptBumperEnvelope(
  track: readonly (TrackPoseLike | RolloutSample | EvaluatedSample)[],
  footprintLengthM: number,
  footprintWidthM: number,
  wallClearance?: WallClearanceEvaluation | null,
  maxFrames = DEFAULT_MAX_SWEPT_FRAMES,
): SweptBumperEnvelope {
  if (track.length === 0) return {frames: [], segments: []};
  const n = track.length;
  const stride = Math.max(1, Math.ceil(n / Math.max(8, maxFrames)));
  const selected = new Set<number>();

  for (let i = 0; i < n; i++) {
    const status = classifyTrackSampleStatus(i, track[i], wallClearance);
    if (
      i === 0 ||
      i === n - 1 ||
      i % stride === 0 ||
      status !== 'clear' ||
      wallClearance?.worst_sample_index === i
    ) {
      selected.add(i);
    }
  }
  const indices = Array.from(selected).sort((a, b) => a - b);
  const frames: SweptBumperFrame[] = indices.map(idx => {
    const s = track[idx];
    const pose: Pose2D = {x_m: s.x_m, y_m: s.y_m, yaw_rad: s.heading_rad};
    const corners = computeFootprintCorners2D(
      pose,
      footprintLengthM,
      footprintWidthM,
    );
    const status = classifyTrackSampleStatus(idx, s, wallClearance);
    return {sampleIndex: idx, pose, corners, status};
  });

  const segments: SweptBumperSegment[] = [];
  for (let i = 0; i < frames.length - 1; i++) {
    const a = frames[i];
    const b = frames[i + 1];
    const hull = convexHull2D([...a.corners, ...b.corners]);
    segments.push({
      sampleIndex: a.sampleIndex,
      hull,
      status: worstStatus(a.status, b.status),
    });
  }
  return {frames, segments};
}

// Hulls are grown/shrunk by this much when clipping one outline against
// another, so edges shared by neighbours are drawn once, not zero or two times.
const OUTLINE_CLIP_EPS_M = 1e-4;

export interface EnvelopeOutlineEdge {
  a: Point2D;
  b: Point2D;
  status: BumperClearanceStatus;
}

// Parameter interval of segment a->b inside a CCW convex polygon offset
// outward by `growM` (negative shrinks it), or null when it misses.
function segmentInsideConvexHull(
  a: Point2D,
  b: Point2D,
  hull: readonly Point2D[],
  growM: number,
): [number, number] | null {
  let t0 = 0;
  let t1 = 1;
  for (let i = 0; i < hull.length; i++) {
    const p = hull[i];
    const q = hull[(i + 1) % hull.length];
    const ex = q.x_m - p.x_m;
    const ey = q.y_m - p.y_m;
    const len = Math.hypot(ex, ey);
    if (len < MIN_TANGENT_NORM_M) continue;
    // Signed distance to the edge line, positive on the inner (left) side.
    const da =
      (ex * (a.y_m - p.y_m) - ey * (a.x_m - p.x_m)) / len + growM;
    const db =
      (ex * (b.y_m - p.y_m) - ey * (b.x_m - p.x_m)) / len + growM;
    if (da < 0 && db < 0) return null;
    if (da < 0) t0 = Math.max(t0, da / (da - db));
    else if (db < 0) t1 = Math.min(t1, da / (da - db));
    if (t0 >= t1) return null;
  }
  return [t0, t1];
}

// Outer boundary of the union of swept hulls: every hull edge minus the parts
// covered by other hulls. Drawing hull edges directly shows each intermediate
// robot pose and buries the path under a grid.
export function computeEnvelopeOutline(
  segments: readonly SweptBumperSegment[],
): EnvelopeOutlineEdge[] {
  const boxes = segments.map(({hull}) => ({
    minX: Math.min(...hull.map(p => p.x_m)),
    maxX: Math.max(...hull.map(p => p.x_m)),
    minY: Math.min(...hull.map(p => p.y_m)),
    maxY: Math.max(...hull.map(p => p.y_m)),
  }));
  const edges: EnvelopeOutlineEdge[] = [];
  segments.forEach(({hull, status}, i) => {
    if (hull.length < 3) return;
    const neighbours: number[] = [];
    for (let j = 0; j < segments.length; j++) {
      if (
        j !== i &&
        segments[j].hull.length >= 3 &&
        boxes[j].minX <= boxes[i].maxX &&
        boxes[j].maxX >= boxes[i].minX &&
        boxes[j].minY <= boxes[i].maxY &&
        boxes[j].maxY >= boxes[i].minY
      ) {
        neighbours.push(j);
      }
    }
    for (let k = 0; k < hull.length; k++) {
      const a = hull[k];
      const b = hull[(k + 1) % hull.length];
      let visible: [number, number][] = [[0, 1]];
      for (const j of neighbours) {
        // Higher severity always wins on coincident/overlapping boundary edges
        // (collided > below_margin > clear); equal severity tie-breaks on index.
        const sevI = statusSeverity(status);
        const sevJ = statusSeverity(segments[j].status);
        const jWins = sevJ > sevI || (sevJ === sevI && j < i);
        const covered = segmentInsideConvexHull(
          a,
          b,
          segments[j].hull,
          jWins ? OUTLINE_CLIP_EPS_M : -OUTLINE_CLIP_EPS_M,
        );
        if (!covered) continue;
        visible = visible.flatMap(([lo, hi]) => {
          const parts: [number, number][] = [
            [lo, Math.min(hi, covered[0])],
            [Math.max(lo, covered[1]), hi],
          ];
          return parts.filter(([x, y]) => y > x);
        });
        if (visible.length === 0) break;
      }
      const lerp = (t: number): Point2D => ({
        x_m: a.x_m + (b.x_m - a.x_m) * t,
        y_m: a.y_m + (b.y_m - a.y_m) * t,
      });
      for (const [lo, hi] of visible) {
        edges.push({a: lerp(lo), b: lerp(hi), status});
      }
    }
  });
  return edges;
}

export function computeGateLaneGeometry(
  gate: SpatialGate,
  alliance: Alliance,
  flip: AllianceFlip = 'rotate',
): GateLaneGeometry | null {
  const transformed = transformGateForAlliance(gate, alliance, flip);
  const dx = transformed.exit.x_m - transformed.entry.x_m;
  const dy = transformed.exit.y_m - transformed.entry.y_m;
  const lengthM = Math.hypot(dx, dy);
  if (lengthM < MIN_GATE_NORM_M) return null;
  const dirX = dx / lengthM;
  const dirY = dy / lengthM;
  const leftNormX = -dirY;
  const leftNormY = dirX;
  const cL = Math.max(MIN_CORRIDOR_M, transformed.corridor_left_m);
  const cR = Math.max(MIN_CORRIDOR_M, transformed.corridor_right_m);

  return {
    entry: transformed.entry,
    exit: transformed.exit,
    center: {
      x_m: 0.5 * (transformed.entry.x_m + transformed.exit.x_m),
      y_m: 0.5 * (transformed.entry.y_m + transformed.exit.y_m),
    },
    length_m: lengthM,
    dir_x: dirX,
    dir_y: dirY,
    left_norm_x: leftNormX,
    left_norm_y: leftNormY,
    corridor_left_m: cL,
    corridor_right_m: cR,
    entry_left: {
      x_m: transformed.entry.x_m + leftNormX * cL,
      y_m: transformed.entry.y_m + leftNormY * cL,
    },
    exit_left: {
      x_m: transformed.exit.x_m + leftNormX * cL,
      y_m: transformed.exit.y_m + leftNormY * cL,
    },
    exit_right: {
      x_m: transformed.exit.x_m - leftNormX * cR,
      y_m: transformed.exit.y_m - leftNormY * cR,
    },
    entry_right: {
      x_m: transformed.entry.x_m - leftNormX * cR,
      y_m: transformed.entry.y_m - leftNormY * cR,
    },
    allowed_headings_rad: transformed.allowed_headings_rad,
  };
}

// Tests whether `pt` lies inside a convex quad (order-independent winding).
export function pointInConvexQuad(
  pt: Point2D,
  quad: readonly [Point2D, Point2D, Point2D, Point2D],
): boolean {
  let pos = 0;
  let neg = 0;
  for (let i = 0; i < 4; i++) {
    const a = quad[i];
    const b = quad[(i + 1) % 4];
    const cross =
      (b.x_m - a.x_m) * (pt.y_m - a.y_m) - (b.y_m - a.y_m) * (pt.x_m - a.x_m);
    if (cross > 0) pos++;
    else if (cross < 0) neg++;
  }
  return pos === 0 || neg === 0;
}
