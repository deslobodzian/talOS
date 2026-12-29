// The field's own structures seen from above, from the simulation scene
// (REQ-DEV-56): each solid's outline on the floor. Nothing here knows a game;
// a robot with no scene gets no shapes and the panel draws only its outline.

import type {QuatWxyz, SimSceneField, SimSceneGeom, Vec3} from '../../data/sim_scene';
import type {PointM} from './geometry';

export type FieldShape = {name: string; points: PointM[]; fill: string; stroke: string};

// A solid covering this much of the field is its floor, not something on it.
const FLOOR_AREA_FRACTION = 0.25;
const ROUND_SEGMENTS = 12;
// How far an outline is lifted toward white, so dark solids show on dark.
const STROKE_LIFT = 0.35;
const MAX_CHANNEL = 255;

function rotate([w, x, y, z]: QuatWxyz, [px, py, pz]: Vec3): PointM {
  const n = w * w + x * x + y * y + z * z || 1;
  return {
    x: ((w * w + x * x - y * y - z * z) * px + 2 * (x * y - w * z) * py +
        2 * (x * z + w * y) * pz) / n,
    y: (2 * (x * y + w * z) * px + (w * w - x * x + y * y - z * z) * py +
        2 * (y * z - w * x) * pz) / n
  };
}

// Points whose floor outline is the solid's. Sizes are the scene's: a box's
// half-extents, or a radius and half-length along the local z axis.
function surfacePoints({kind, size_m: [a, b, c]}: SimSceneGeom): Vec3[] {
  if (kind === 'box')
    return [-1, 1].flatMap(i => [-1, 1].flatMap(j => [-1, 1].map((k): Vec3 => [i * a, j * b, k * c])));
  const halfLength = kind === 'sphere' ? 0 : b;
  // A capsule's round ends reach one radius past its half-length.
  const reach = kind === 'capsule' ? halfLength + a : halfLength;
  return Array.from({length: ROUND_SEGMENTS}, (_, i) => 2 * Math.PI * i / ROUND_SEGMENTS)
      .flatMap(t => [-reach, reach].map((z): Vec3 => [a * Math.cos(t), a * Math.sin(t), z]));
}

// Convex hull, counter-clockwise (Andrew's monotone chain).
export function convexHull(points: readonly PointM[]): PointM[] {
  const sorted = [...points].sort((p, q) => p.x - q.x || p.y - q.y);
  const half = (input: readonly PointM[]) => {
    const out: PointM[] = [];
    for (const p of input) {
      while (out.length > 1) {
        const a = out[out.length - 2], b = out[out.length - 1];
        if ((b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x) > 0) break;
        out.pop();
      }
      out.push(p);
    }
    return out.slice(0, -1);
  };
  return [...half(sorted), ...half(sorted.reverse())];
}

const area = (points: readonly PointM[]) => Math.abs(points.reduce((sum, p, i) => {
  const q = points[(i + 1) % points.length];
  return sum + p.x * q.y - q.x * p.y;
}, 0)) / 2;

const css = (rgb: readonly number[]) =>
    `rgb(${rgb.map(v => Math.round(Math.min(1, Math.max(0, v)) * MAX_CHANNEL)).join(' ')})`;

// Lowest first, so what stands taller is drawn over what it stands on.
export function fieldShapes(field: SimSceneField|null|undefined): FieldShape[] {
  if (!field) return [];
  const floorArea = FLOOR_AREA_FRACTION * field.length_m * field.width_m;
  return [...field.geoms]
      .sort((a, b) => a.pos_m[2] - b.pos_m[2])
      .map(geom => {
        const rgb = geom.rgba.slice(0, 3);
        return {
          name: geom.name,
          points: convexHull(surfacePoints(geom).map(p => {
            const r = rotate(geom.quat_wxyz, p);
            return {x: r.x + geom.pos_m[0], y: r.y + geom.pos_m[1]};
          })),
          fill: css(rgb),
          stroke: css(rgb.map(v => v + (1 - v) * STROKE_LIFT))
        };
      })
      .filter(shape => area(shape.points) < floorArea);
}
