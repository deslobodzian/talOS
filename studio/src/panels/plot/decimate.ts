// Thins a long live series to what the plot can show. Only the visible range
// is thinned, so zooming in brings the detail back until every sample is
// drawn, and the buckets sit on a fixed grid in time, so data already on
// screen keeps its shape while new samples arrive.

export type XRange = {min: number; max: number};

// A bucket width that is a power of two: it holds still while the visible span
// grows, and doubles rather than sliding.
export function bucketWidthS(spanS: number, buckets: number): number {
  return 2 ** Math.ceil(Math.log2(spanS / buckets));
}

// The first index whose time is at least `t`.
function lowerBound(times: Float64Array, t: number): number {
  let lo = 0, hi = times.length;
  while (lo < hi) {
    const mid = (lo + hi) >>> 1;
    if (times[mid] < t) lo = mid + 1;
    else hi = mid;
  }
  return lo;
}

// The sample indices to draw, ascending, or null to draw every sample. `view`
// is the zoomed range; absent, the whole series is visible. Each bucket keeps
// every column's lowest and highest sample and its first gap. The series' ends
// are always kept, so its extent is unchanged, and so is one sample either side
// of the view, so lines run off its edges.
export function visibleIndices(times: Float64Array, cols: Float64Array[],
                               maxPoints: number, view?: XRange): number[]|null {
  const n = times.length;
  if (n <= maxPoints * 2) return null;
  const from = view ? Math.max(0, lowerBound(times, view.min) - 1) : 0;
  const to = view ? Math.min(n, lowerBound(times, view.max) + 2) : n;
  const out: number[] = [];
  const add = (i: number) => { if (i > (out.at(-1) ?? -1)) out.push(i); };
  add(0);
  if (to - from <= maxPoints * 2) {
    for (let i = from; i < to; i++) add(i);
    add(n - 1);
    return out;
  }
  const spanS = view ? view.max - view.min : times[n - 1] - times[0];
  // Two or more samples a bucket for each column, about one pixel apart.
  const width = bucketWidthS(spanS, Math.max(1, maxPoints / cols.length));
  let start = from;
  while (start < to) {
    const bucket = Math.floor(times[start] / width);
    let end = start + 1;
    while (end < to && Math.floor(times[end] / width) === bucket) end++;
    const kept: number[] = [];
    for (const col of cols) {
      let minI = -1, maxI = -1, gapI = -1;
      for (let i = start; i < end; i++) {
        const v = col[i];
        if (!Number.isFinite(v)) {
          if (gapI < 0) gapI = i;
          continue;
        }
        if (minI < 0 || v < col[minI]) minI = i;
        if (maxI < 0 || v > col[maxI]) maxI = i;
      }
      kept.push(minI, maxI, gapI);
    }
    kept.filter(i => i >= 0).sort((a, b) => a - b).forEach(add);
    start = end;
  }
  add(n - 1);
  return out;
}
