// Groups an autonomous routine's waypoints into the places it stops at. Steps
// share places (raise, settle and score all happen at one Reef branch), so a
// name per step piles up unreadably: each place gets one marker and the
// numbers of its steps, the same numbers the Auto panel lists by name.

import type {AutoWaypoint} from '../../data/auto_overlay';

// Two waypoints closer than this are one place: about half a robot.
export const STOP_RADIUS_M = 0.45;

export type RouteStop = {
  x_m: number;
  y_m: number;
  kind: AutoWaypoint['kind'];
  steps: string;   // "1–4, 7", counted from 1; empty when only the start pose
  names: string[]; // "1 reef_a_approach", in step order
};

// Whole numbers in ascending order as ranges: [1, 2, 3, 6] is "1–3, 6".
export function stepRanges(steps: readonly number[]): string {
  const runs: [number, number][] = [];
  for (const step of steps) {
    const last = runs.at(-1);
    if (last && step === last[1] + 1) last[1] = step;
    else runs.push([step, step]);
  }
  return runs.map(([first, last]) => first === last ? `${first}` : `${first}–${last}`)
      .join(', ');
}

// What a place is drawn as when its waypoints differ: the start and the end of
// the routine outrank a stop to act, which outranks a point driven through.
const KIND_RANK: Record<AutoWaypoint['kind'], number> =
    {start: 0, goal: 1, event: 2, waypoint: 3};

export function routeStops(waypoints: readonly AutoWaypoint[]): RouteStop[] {
  const places: AutoWaypoint[][] = [];
  for (const wp of waypoints) {
    if (!Number.isFinite(wp.x_m) || !Number.isFinite(wp.y_m)) continue;
    const place = places.find(
        ([anchor]) => Math.hypot(anchor.x_m - wp.x_m, anchor.y_m - wp.y_m) < STOP_RADIUS_M);
    if (place) place.push(wp);
    else places.push([wp]);
  }
  return places.map(place => {
    const stepped = place.filter(wp => wp.step_index >= 0)
        .sort((a, b) => a.step_index - b.step_index);
    return {
      x_m: place[0].x_m,
      y_m: place[0].y_m,
      kind: place.reduce((kind, wp) => KIND_RANK[wp.kind] < KIND_RANK[kind] ? wp.kind : kind,
                         place[0].kind),
      steps: stepRanges([...new Set(stepped.map(wp => wp.step_index + 1))]),
      names: stepped.map(wp => `${wp.step_index + 1} ${wp.label}`.trim())
    };
  });
}

// Drawn sizes, in the field drawing's own pixels, for keeping names apart. The
// character width is a generous average for the 13 px label, so names that
// nearly touch count as touching.
const LABEL_CHAR_PX = 7.5;
const LABEL_LINE_PX = 14;
const LABEL_ABOVE_PX = -11;
const LABEL_BELOW_PX = 20;
const START_LABEL_ABOVE_PX = -26; // clears the drawn robot at the start pose

export type StopLabel = {text: string; x: number; y: number};

// Where each stop's name goes: above its marker, or below, or further out in
// line steps, whichever is first clear of the names already placed. `stops`
// carry their marker's pixel position.
export function placeStopLabels(
    stops: readonly (Pick<RouteStop, 'kind'|'steps'>&{x: number; y: number})[]): StopLabel[] {
  const placed: StopLabel[] = [];
  const clear = (label: StopLabel) => placed.every(other =>
      Math.abs(other.y - label.y) >= LABEL_LINE_PX ||
      Math.abs(other.x - label.x) >=
          (other.text.length + label.text.length) * LABEL_CHAR_PX / 2);
  for (const {kind, steps, x, y} of stops) {
    const text = [kind === 'start' ? 'Start' : '', steps].filter(Boolean).join(' · ');
    const above = kind === 'start' ? START_LABEL_ABOVE_PX : LABEL_ABOVE_PX;
    // Each placed name can block at most one line on a side, so this many
    // lines always holds a free one.
    const offsets = Array.from({length: placed.length + 1}, (_, line) =>
        [above - line * LABEL_LINE_PX, LABEL_BELOW_PX + line * LABEL_LINE_PX]).flat();
    const candidates = offsets.map(dy => ({text, x, y: y + dy}));
    placed.push(candidates.find(clear) ?? candidates[candidates.length - 1]);
  }
  return placed;
}
