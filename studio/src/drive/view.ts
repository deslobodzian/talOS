// The driver dashboard as HTML text: a pure function of the layout, the feed
// model and the time, so a test renders a full layout with no DOM and the
// page (main.ts) only swaps the text in. Every state that matters is told by
// a word as well as a colour (STALE, ERROR, LOW, DOWN, ...), and every
// string from the feed is escaped.

import {channelDisplay, type Snapshot} from '../core';
import {alertLevelName, type ActiveAlert, type LatchedAlert} from '../data/alerts';
import {type PointM, PX_PER_M, wholeFieldViewport} from '../panels/field/geometry';
import {type AutoSelectorViewState, isInteractiveAutoState, renderAutoSelectorControls} from './auto_selector';
import {type DriveModel, type DriveSummary, type Link, STALE_MS, STATE_AGE_CHANNEL, type SummaryNode} from './feed';
import type {Cell, CheckItem, Layout, Widget} from './layout';

export function esc(text: string): string {
  return text.replace(/[&<>"']/g, c => `&#${c.charCodeAt(0)};`);
}

const ABSENT = '<span class="absent">no data</span>';

// A channel's reading in the newest tick: absent (never received, or its
// topic not published) is never shown as a number.
// `text` is the enum label when the channel has one for the value, else the
// exact value; `exact` whether an integer is past what a double holds.
type Reading = {value: number; text: string; unit: string; labelled: boolean;
                exact: boolean}|null;
function read(s: Snapshot|null, name: string|undefined): Reading {
  if (!s || !name) return null;
  const value = s.channels[name];
  if (value === undefined) return null;
  const labels = s.labels[name];
  const labelled = !!labels && Number.isInteger(value) && value >= 0 &&
      value < labels.length;
  return {value, text: channelDisplay(s, name), unit: s.units[name] ?? '',
          labelled, exact: !Number.isSafeInteger(value) && s.exact?.[name] !== undefined};
}
const on = (r: Reading) => r !== null && Number.isFinite(r.value) && r.value !== 0;

// A number at `precision` places with its unit; a non-finite reading renders
// fail-closed as '—' (never literal "NaN"/"Infinity"), and a label or huge
// integer reading renders as its own text.
function fixed(r: Reading, precision: number): string {
  if (!r) return ABSENT;
  if (!Number.isFinite(r.value)) return '<span class="absent">—</span>';
  // toFixed keeps the sign of a value that rounds to zero ("-0.00").
  const text = !r.labelled && !r.exact ? r.value.toFixed(precision).replace(/^-(0(?:\.0*)?)$/, '$1') : r.text;
  return esc(text) + (r.unit ? ` <span class="unit">${esc(r.unit)}</span>` : '');
}

const leaf = (name: string) => name.slice(name.lastIndexOf('/') + 1).replace(/_/g, ' ');

const HEADING: Record<string, string> = {
  match: 'Match', power: 'Battery', routine: 'Auto routine', alerts: 'Alerts',
  subsystems: 'Subsystems', field: 'Field', checks: 'Checks', graph: 'Graph'
};

function heading(w: Widget): string {
  if (w.title) return w.title;
  if (w.kind === 'number' || w.kind === 'boolean' || w.kind === 'text')
    return w.label || leaf(w.channels.channel ?? '');
  return HEADING[w.kind] ?? w.kind;
}

// The widgets whose body is a list that scrolls when it cannot fit: their
// heading carries an empty `.out-of-view` the page fills after each paint
// (main.ts, outOfView below) with how many rows are out of view.
const LISTS = new Set(['subsystems', 'checks', 'alerts']);

function shell(w: Widget, stale: boolean, body: string, extra = '',
               extraClass = ''): string {
  const {column, row, width, height} = w.at;
  return `<section class="w w-${esc(w.kind)}${extraClass ? ` ${extraClass}` : ''}${stale ? ' stale' : ''}" ` +
      `style="grid-column:${column + 1} / span ${width};grid-row:${row + 1} / span ${height}">` +
      `<header><h2>${esc(heading(w))}</h2>${extra}` +
      (LISTS.has(w.kind) ? '<span class="out-of-view"></span>' : '') +
      (stale ? '<span class="tag tag-stale">STALE</span>' : '') +
      `</header><div class="body">${body}</div></section>`;
}

const tag = (word: string, kind: string) =>
    `<span class="tag tag-${kind}">${esc(word)}</span>`;

function matchWidget(s: Snapshot|null, c: Readonly<Record<string, string>>): string {
  const r = (role: string) => read(s, c[role]);
  const enabled = r('enabled');
  let mode: string, kind = 'neutral';
  if (enabled === null) {
    mode = 'NO DATA';
  } else if (on(r('estop'))) {
    mode = 'E-STOP';
    kind = 'bad';
  } else if (r('connected') !== null && !on(r('connected'))) {
    mode = 'NO DRIVER STATION';
    kind = 'bad';
  } else if (!on(enabled)) {
    mode = 'DISABLED';
  } else {
    mode = on(r('autonomous')) ? 'AUTO' : on(r('test')) ? 'TEST' :
        on(r('teleop')) ? 'TELEOP' : 'ENABLED';
    kind = 'good';
  }
  const time = r('match_time_s');
  const clock = time === null || !Number.isFinite(time.value) || time.value < 0 ?
      '—' :
      `${Math.floor(time.value / 60)}:${String(Math.floor(time.value % 60)).padStart(2, '0')}`;
  const alliance = r('alliance'), station = r('station');
  const side = alliance === null ? '' :
      esc(alliance.text.toUpperCase()) + (on(station) ? ' ' + esc(station!.text) : '');
  const number = r('match_number'), type = r('match_type');
  const match = on(number) ?
      `${type ? esc(type.text) + ' ' : ''}${esc(number!.text)}` : 'no match';
  return `<div class="big mode mode-${kind}">${esc(mode)}</div>` +
      `<div class="row"><span class="big clock">${clock}</span>` +
      `<span class="alliance alliance-${esc(alliance?.text.toLowerCase() ?? 'none')}">${side}</span></div>` +
      `<div class="row small">${match}${on(r('fms_attached')) ? ' · FMS' : ''}</div>`;
}

function powerWidget(s: Snapshot|null, w: Widget&{kind: 'power'}): string {
  const volts = read(s, w.channels.battery_v);
  const valid = read(s, w.channels.health_valid);
  if (volts === null || (valid !== null && !on(valid)))
    return `<div class="big">${volts === null ? ABSENT : '<span class="absent">no reading</span>'}</div>`;
  const brownout = on(read(s, w.channels.brownout));
  if (!Number.isFinite(volts.value)) {
    return `<div class="big bad">${fixed(volts, 2)}</div>` +
        `<div class="row">${tag('INVALID', 'bad')}${brownout ? tag('BROWNOUT', 'bad') : ''}</div>`;
  }
  const low = volts.value < w.warn_below_v;
  return `<div class="big${low ? ' bad' : ''}">${fixed(volts, 2)}</div>` +
      `<div class="row">${low ? tag('LOW', 'bad') : ''}${brownout ? tag('BROWNOUT', 'bad') : ''}</div>`;
}

// The routine's name from the dictionary's labels for its index (REQ-OPS-38),
// its number when the index is out of range. When opt-in disabled writes are
// enabled (`autoState` interactive), renders touch-friendly selector controls
// below the active readout; when read-only, markup is byte-for-byte unchanged.
function routineWidget(s: Snapshot|null, c: Readonly<Record<string, string>>,
                       autoState: AutoSelectorViewState|null = null,
                       now = 0, startPoseMismatch = false): string {
  const index = read(s, c.channel);
  const interactive = isInteractiveAutoState(autoState);
  let name = index === null ? ABSENT :
      !Number.isFinite(index.value) ? '<span class="absent">—</span>' :
      index.labelled        ? esc(index.text) :
                              `routine #${esc(index.text)}`;
  if (interactive && index === null && autoState?.response?.active_fresh) {
    const activeIdx = autoState.response.active_index;
    const match = autoState.response.routines.find(r => r.index === activeIdx);
    name = match ? esc(match.name) : `routine #${activeIdx}`;
  }
  const phase = c.phase ? read(s, c.phase) : null;
  const phaseLabel = phase === null ? ABSENT :
      Number.isFinite(phase.value) ? esc(phase.text) : '<span class="absent">—</span>';
  // The robot refuses to run a routine from the wrong place and stays IDLE, so
  // the reason belongs beside the phase.
  const refusal = startPoseMismatch ?
      `<div class="row small auto-refusal">${tag('WRONG START POSE', 'bad')} will not run</div>` : '';
  if (!interactive) {
    return `<div class="big routine">${name}</div>` +
        (c.phase ? `<div class="row small">phase ${phaseLabel}</div>` : '') + refusal;
  }
  const phaseText = phase !== null ? phaseLabel :
      (autoState?.response?.phase ? esc(autoState.response.phase) : ABSENT);
  const snapshotIndex = index !== null && Number.isInteger(index.value) ? index.value : null;
  return `<div class="big routine">${name}</div>` +
      (c.phase ? `<div class="row small auto-phase">phase ${phaseText}</div>` : '') + refusal +
      renderAutoSelectorControls(autoState, snapshotIndex, now);
}

function alertItem(a: ActiveAlert, meta: string): string {
  const level = alertLevelName(a.level);
  return `<li class="alert alert-${level}"><span class="level">${level.toUpperCase()}</span> ` +
      `<span class="name" title="${esc(a.channel)}">${a.owner ? `<b>${esc(a.owner)}</b> ` : ''}` +
      `${esc(a.text)}</span>${meta ? ` <span class="meta">${meta}</span>` : ''}</li>`;
}

function alertsWidget(model: DriveModel): string {
  const active = model.alerts.active();
  const latch = model.alerts.latch();
  const span = latch.matchStart_ns === null ? 'since connect' :
      latch.matchKey === null ? 'this match' :
                                `match ${latch.matchKey.slice(latch.matchKey.indexOf(':') + 1)}`;
  const latched = (a: LatchedAlert) =>
      alertItem(a, `×${a.count}${a.active ? ' · active' : ''}`);
  return `<h3>Active</h3>` +
      (active.length ? `<ul class="alerts">${active.map(a => alertItem(a, '')).join('')}</ul>` :
                       '<p class="none">none</p>') +
      `<h3>Raised ${esc(span)}</h3>` +
      (latch.alerts.length ? `<ul class="alerts latched">${latch.alerts.map(latched).join('')}</ul>` :
                             '<p class="none">none</p>');
}

// The rows that matter come first, so a list that overflows its cell (the
// body then scrolls) hides the least: a node down or quarantined (critical
// ones first), a node whose devices flush is holding outputs with no live
// target (REQ-SAFE-41), a named node the summary lacks, one driving from a
// target lane, a critical one, then the rest; summary order within each.
function nodeRank(n: SummaryNode|string, summary: DriveSummary): number {
  if (typeof n === 'string') return 3;
  const failed = (summary.registry && !n.alive) || (summary.supervised && n.quarantined);
  if (failed) return n.critical ? 0 : 1;
  if (summary.registry && n.outputs_held) return 2;
  if (summary.registry && n.drives !== null) return 4;
  return n.critical ? 5 : 6;
}

// A subsystems row's state words (the row width model sizes for the widest).
export const NODE_STATE = {failing: 'FAILING', down: 'DOWN', held: 'HELD', up: 'UP', unknown: 'unknown'} as const;

function subsystemsWidget(model: DriveModel, w: Widget&{kind: 'subsystems'}): string {
  const summary = model.summary;
  if (!summary) return `<p class="none">${ABSENT}</p>`;
  // A filter shows every node it names: one the summary does not list (cut
  // off by `omitted`, or not in the session) is unknown.
  const named: (SummaryNode|string)[] = w.nodes.length ?
      w.nodes.map(name => summary.nodes.find(n => n.name === name) ?? name) :
      summary.nodes;
  const nodes = named.map((n, i) => ({n, i, rank: nodeRank(n, summary)}))
                    .sort((a, b) => a.rank - b.rank || a.i - b.i)
                    .map(e => e.n);
  const rows = nodes.map(n => {
    if (typeof n === 'string')
      return `<li><span class="name" title="${esc(n)}">${esc(n)}</span>${tag(NODE_STATE.unknown, 'neutral')}` +
          '<span class="meta">not in the summary</span></li>';
    // One state word, the most severe: a quarantined node is not running
    // (the launcher paused its restarts), so FAILING says all DOWN would; an
    // alive node whose flush is holding outputs with no live target shows HELD.
    const state = summary.supervised && n.quarantined ? tag(NODE_STATE.failing, 'bad') :
        !summary.registry ? tag(NODE_STATE.unknown, 'neutral') :
        !n.alive          ? tag(NODE_STATE.down, n.critical ? 'bad' : 'warn') :
        n.outputs_held    ? tag(NODE_STATE.held, 'warn') :
                            tag(NODE_STATE.up, 'good');
    const held = !(summary.supervised && n.quarantined) && summary.registry &&
        n.alive && n.outputs_held ? 'outputs held: no live target' : '';
    const restarts = summary.supervised && n.restarts > 0 ? `restarts ${n.restarts}` : '';
    const drives = summary.registry && n.drives !== null ? `drives ${n.drives}` : '';
    // The name's tooltip repeats what a narrow row may cut off.
    // One note for all, so a narrow row loses one gap to it.
    const note = [held, restarts, drives].filter(Boolean).join(' · ');
    const title = [n.name, note].filter(Boolean).join(' · ');
    return `<li><span class="name" title="${esc(title)}">${esc(n.name)}</span>${state}` +
        (note ? `<span class="meta">${esc(note)}</span>` : '') + '</li>';
  });
  if (summary.omitted > 0 && !w.nodes.length)
    rows.push(`<li class="more">+${summary.omitted} more</li>`);
  return `<ul class="nodes">${rows.join('')}</ul>`;
}

// The grid's spacing, metres, for a view `span` metres across: the finest of
// 1, 2, 5, 10, 20, 50, ... m that draws at most 40 lines each way.
function gridStep(span: number): number {
  if (!Number.isFinite(span)) return 1;
  for (let decade = 1;; decade *= 10)
    for (const step of [1, 2, 5].map(m => m * decade))
      if (span / step <= 40) return step;
}

// The robot on the field, in WPILib field coordinates on an SVG whose y
// points down. With the session's field (robot.toml's [field], REQ-DEV-51)
// the view is that field, its outline the carpet, and the flip puts y =
// width_m at the top; with none there is no outline, only a metric grid and
// the origin's axes, the flip is about y = 0, and the view fits the robot
// and its trail (the Field panel's whole view, in metres).
function fieldWidget(model: DriveModel, w: Widget&{kind: 'field'}): string {
  const field = model.field;
  const shown: PointM[] = [];
  const s = model.latest;
  const x = read(s, w.channels.x), y = read(s, w.channels.y), yaw = read(s, w.channels.yaw);
  const valid = w.channels.valid ? read(s, w.channels.valid) : null;
  const localized = w.channels.localized ? read(s, w.channels.localized) : null;
  const notes: string[] = [];
  if (w.channels.valid && !on(valid)) notes.push(tag('POSE NOT VALID', 'bad'));
  if (w.channels.localized && !on(localized)) notes.push(tag('NOT LOCALIZED', 'warn'));
  let robot = '', trail = '';
  const have = x && y && yaw && [x.value, y.value, yaw.value].every(Number.isFinite);
  if (have) {
    const deg = -yaw!.value * 180 / Math.PI;
    robot = `<g transform="translate(${x!.value.toFixed(3)} ${(0 - y!.value).toFixed(3)}) rotate(${deg.toFixed(1)})">` +
        '<rect class="robot" x="-0.45" y="-0.45" width="0.9" height="0.9"/>' +
        '<path class="heading" d="M0 0 L0.6 0"/></g>';
    shown.push({x: x!.value, y: y!.value});
    const xs = model.history(w.channels.x), ys = model.history(w.channels.y);
    const newest = xs.length && ys.length ?
        Math.min(xs[xs.length - 1].t_s, ys[ys.length - 1].t_s) : 0;
    const points: string[] = [];
    for (let ix = 0, iy = 0; ix < xs.length && iy < ys.length;) {
      if (xs[ix].t_s < ys[iy].t_s) {
        ix++;
        continue;
      }
      if (ys[iy].t_s < xs[ix].t_s) {
        iy++;
        continue;
      }
      const xp = xs[ix++], yp = ys[iy++];
      if (newest - xp.t_s > w.trail_s) continue;
      if (!Number.isFinite(xp.v) || !Number.isFinite(yp.v)) continue;
      points.push(`${xp.v.toFixed(2)},${(0 - yp.v).toFixed(2)}`);
      shown.push({x: xp.v, y: yp.v});
    }
    if (points.length > 1) trail = `<polyline class="trail" points="${points.join(' ')}"/>`;
  } else {
    notes.push(tag('NO POSE', 'neutral'));
  }
  let view: string, floor: string;
  if (field) {
    const {length_m: length, width_m: width} = field;
    const left = -length / 2, top = -width / 2;
    view = `${left} ${top} ${length} ${width}`;
    floor = `<rect class="carpet" x="${left}" y="${top}" width="${length}" height="${width}"/>` +
        `<line class="mid" x1="0" y1="${top}" x2="0" y2="${width / 2}"/>`;
  } else {
    const px = wholeFieldViewport(null, shown);
    const [vx, vy, vw, vh] = [px.x, px.y, px.width, px.height].map(v => v / PX_PER_M);
    const n = (v: number) => +v.toFixed(3);
    view = [vx, vy, vw, vh].map(n).join(' ');
    const step = gridStep(Math.max(vw, vh));
    const lines: string[] = [];
    for (let gx = Math.ceil(vx / step) * step; gx <= vx + vw; gx += step)
      lines.push(`M${n(gx)} ${n(vy)}V${n(vy + vh)}`);
    for (let gy = Math.ceil(vy / step) * step; gy <= vy + vh; gy += step)
      lines.push(`M${n(vx)} ${n(gy)}H${n(vx + vw)}`);
    floor = `<path class="grid" d="${lines.join('')}"/>` +
        '<path class="axis" d="M0 0 H1 M0 0 V-1"/>';
  }
  return `<svg class="field" viewBox="${view}" preserveAspectRatio="xMidYMid meet" role="img" aria-label="robot on the field">` +
      `${floor}${trail}${robot}</svg>` +
      (notes.length ? `<div class="row">${notes.join('')}</div>` : '');
}

function numberWidget(s: Snapshot|null, w: Widget&{kind: 'number'}): string {
  const r = read(s, w.channels.channel);
  if (r !== null && !Number.isFinite(r.value)) {
    return `<div class="big bad">${fixed(r, w.precision)}</div>` + tag('INVALID', 'bad');
  }
  const low = r !== null && w.warn_below !== null && r.value < w.warn_below;
  const high = r !== null && w.warn_above !== null && r.value > w.warn_above;
  return `<div class="big${low || high ? ' bad' : ''}">${fixed(r, w.precision)}</div>` +
      (low ? tag('LOW', 'bad') : '') + (high ? tag('HIGH', 'bad') : '');
}

function booleanWidget(s: Snapshot|null, w: Widget&{kind: 'boolean'}): string {
  const r = read(s, w.channels.channel);
  if (r === null) return `<div class="big">${ABSENT}</div>`;
  if (!Number.isFinite(r.value)) return '<div class="big"><span class="absent">—</span></div>';
  const value = on(r);
  return `<div class="big flag ${value === w.good ? 'good' : 'bad'}">${value ? 'YES' : 'NO'}</div>`;
}

function textWidget(s: Snapshot|null, w: Widget&{kind: 'text'}): string {
  const r = read(s, w.channels.channel);
  if (r === null) return `<div class="big">${ABSENT}</div>`;
  if (!Number.isFinite(r.value)) return '<div class="big"><span class="absent">—</span></div>';
  return `<div class="big">${esc(r.text)}</div>`;
}

const DASHES = ['', '6 3', '2 3', '8 3 2 3'];

// The least an automatic axis spans, in the channel's unit, so sensor noise on
// a still robot does not fill the plot.
const MIN_AUTO_SPAN = 0.1;

function graphWidget(model: DriveModel, w: Widget&{kind: 'graph'}): string {
  const s = model.latest;
  const traces = w.series.map(name => model.history(name));
  const newest = Math.max(-Infinity, ...traces.map(t => t.length ? t[t.length - 1].t_s : -Infinity));
  let lo = w.min ?? Infinity, hi = w.max ?? -Infinity;
  if (w.min === null || w.max === null) {
    for (const t of traces)
      for (const p of t)
        if (Number.isFinite(p.v) && newest - p.t_s <= w.window_s) {
          if (w.min === null) lo = Math.min(lo, p.v);
          if (w.max === null) hi = Math.max(hi, p.v);
        }
  }
  if (!Number.isFinite(lo) || !Number.isFinite(hi)) lo = 0, hi = 1;
  if (w.min === null && w.max === null && hi - lo < MIN_AUTO_SPAN) {
    const middle = lo * 0.5 + hi * 0.5;
    lo = middle - MIN_AUTO_SPAN / 2;
    hi = middle + MIN_AUTO_SPAN / 2;
  }
  if (hi <= lo) {
    const pad = Math.max(1, Math.abs(lo) * 1e-6);
    const nextHi = lo + pad;
    if (Number.isFinite(nextHi) && nextHi > lo) hi = nextHi;
  }
  const span = hi - lo;
  const halfSpan = hi * 0.5 - lo * 0.5;
  const normY = (v: number): number => {
    const clamped = Math.min(hi, Math.max(lo, v));
    if (!(span > 0)) return 0.5;
    if (Number.isFinite(span)) return (clamped - lo) / span;
    if (!(halfSpan > 0) || !Number.isFinite(halfSpan)) return 0.5;
    return (clamped * 0.5 - lo * 0.5) / halfSpan;
  };
  const H = 40, W = 100;
  const lines = traces.map((t, i) => {
    const segments: string[][] = [[]];
    for (const p of t) {
      if (!Number.isFinite(p.t_s) || newest - p.t_s > w.window_s) continue;
      if (!Number.isFinite(p.v)) {
        segments.push([]);
        continue;
      }
      const px = W - (newest - p.t_s) / w.window_s * W;
      const py = H - normY(p.v) * H;
      segments[segments.length - 1].push(`${px.toFixed(2)},${py.toFixed(2)}`);
    }
    return segments.filter(seg => seg.length > 1).map(seg =>
        `<polyline class="series series-${i}" stroke-dasharray="${DASHES[i % DASHES.length]}" points="${seg.join(' ')}"/>`).join('');
  });
  const legend = w.series.map((name, i) => {
    const r = read(s, name);
    return `<li class="series-${i}"><svg class="key" viewBox="0 0 20 4"><line x1="0" y1="2" x2="20" y2="2" stroke-dasharray="${DASHES[i % DASHES.length]}"/></svg>` +
        `${esc(leaf(name))} <b>${fixed(r, 1)}</b></li>`;
  });
  const axisNum = (v: number) => {
    const str = v.toPrecision(4);
    const num = +str;
    return Number.isFinite(num) ? String(num) : str;
  };
  return `<svg class="graph" viewBox="0 0 ${W} ${H}" preserveAspectRatio="none" role="img" aria-label="${esc(heading(w))} over ${w.window_s} s">${lines.join('')}</svg>` +
      `<div class="axis small"><span>${esc(axisNum(hi))}</span><span>${esc(axisNum(lo))}</span><span>last ${w.window_s} s</span></div>` +
      `<ul class="legend">${legend.join('')}</ul>`;
}

// A check passes while its channel meets every condition it sets: `equals` a
// bool (a Bool channel), a number, or a string (an enum channel's label).
export function checkPasses(s: Snapshot|null, item: CheckItem): boolean|null {
  const r = read(s, item.channel);
  if (r === null) return null;
  if (!Number.isFinite(r.value)) return false;
  if (item.equals !== null) {
    if (typeof item.equals === 'boolean' && on(r) !== item.equals) return false;
    if (typeof item.equals === 'number' && r.value !== item.equals) return false;
    if (typeof item.equals === 'string' && r.text !== item.equals) return false;
  }
  if (item.at_least !== null && !(r.value >= item.at_least)) return false;
  if (item.at_most !== null && !(r.value <= item.at_most)) return false;
  return true;
}

function checksWidget(s: Snapshot|null, w: Widget&{kind: 'checks'}): string {
  const rows = w.items.map(item => {
    const pass = checkPasses(s, item);
    const verdict = pass === null ? tag('NO DATA', 'neutral') :
        pass ? tag('OK', 'good') : tag('FAIL', 'bad');
    return `<li>${verdict}<span class="name" title="${esc(item.label)}">${esc(item.label)}</span></li>`;
  });
  return `<ul class="checks">${rows.join('')}</ul>`;
}

// One widget's markup: a <section> in its cell of the grid.
export function renderWidget(w: Widget, model: DriveModel, now: number,
                             autoState: AutoSelectorViewState|null = null): string {
  const s = model.latest;
  const stale = !model.fresh(now);
  switch (w.kind) {
    case 'match': return shell(w, stale, matchWidget(s, w.channels));
    case 'power': return shell(w, stale, powerWidget(s, w));
    case 'routine': {
      const interactive = isInteractiveAutoState(autoState);
      return shell(w, stale, routineWidget(s, w.channels, autoState, now,
          model.alerts.active().some(a => a.channel.endsWith('/status/alert_warning_start_pose_mismatch'))), '',
                   interactive ? 'has-selector' : '');
    }
    case 'alerts': return shell(w, stale, alertsWidget(model));
    case 'subsystems': {
      const summary = model.summary;
      const extra = summary && summary.session ?
          `<span class="meta">session ${esc(summary.session)}</span>` : '';
      return shell(w, !model.summaryFresh(now), subsystemsWidget(model, w), extra);
    }
    case 'field': return shell(w, stale, fieldWidget(model, w));
    case 'number': return shell(w, stale, numberWidget(s, w));
    case 'boolean': return shell(w, stale, booleanWidget(s, w));
    case 'text': return shell(w, stale, textWidget(s, w));
    case 'graph': return shell(w, stale, graphWidget(model, w));
    case 'checks': return shell(w, stale, checksWidget(s, w));
    case 'unsupported':
      return shell({...w, title: w.title || 'Unsupported widget'}, false,
                   `<p class="unsupported">Unsupported widget "${esc(w.name)}": ${esc(w.reason)}</p>`);
  }
}

const LINK_WORD: Record<Link, string> = {
  ok: 'OK', connecting: 'CONNECTING', bridge: 'BRIDGE LINK',
  telemetry: 'TELEMETRY', hardware: 'HARDWARE BRIDGE',
  protocol: 'PROTOCOL MISMATCH', roborio: 'ROBORIO LINK',
  replaced: 'REPLACED', refused: 'LAUNCH REFUSED'
};

const plural = (n: number, word: string) => `${n} ${word}${n === 1 ? '' : 's'}`;

// `skipped`: the layout's widgets with no cell this page can read.
export function renderStatus(model: DriveModel, now: number, skipped = 0): string {
  const status = model.status(now);
  const c = model.counters;
  const malformed = c.malformed_binary + c.malformed_text;
  let stateAge = '';
  if ((status.link === 'ok' || status.link === 'roborio') && model.latest) {
    const ageUs = model.latest.channels[STATE_AGE_CHANNEL];
    if (ageUs !== undefined && Number.isFinite(ageUs) && ageUs >= 0) {
      stateAge = status.link === 'roborio' && ageUs === 0 ?
          ' <span class="meta">no state received</span>' :
          ` <span class="meta">state age ${Math.round(ageUs / 1000)} ms</span>`;
    }
  }
  const summaryText = status.link === 'refused' ?
      status.text.replace(/\s+/g, ' ').trim() : status.text;
  const titleAttr = status.link === 'refused' ? ` title="${esc(status.text)}"` : '';
  const linkClass = status.link === 'protocol' ?
      'link-protocol link-error' : `link-${status.link}`;
  return `<div class="status ${linkClass}" role="status"${titleAttr}>` +
      `<b>${LINK_WORD[status.link]}</b> ${esc(summaryText)}` +
      (status.link === 'replaced' ?
           ' <button type="button" data-action="reconnect">Reconnect</button>' : '') +
      stateAge +
      (malformed ? ` <span class="meta">${plural(malformed, 'malformed message')} counted</span>` : '') +
      (skipped > 0 ?
           ` <span class="meta bad">${plural(skipped, 'layout widget')} not drawn: no cell this page can read</span>` :
           '') +
      '</div>';
}

function renderRefusalBanner(reason: string): string {
  return '<section class="w refusal-banner" role="alert" style="grid-column:1 / -1;grid-row:1 / -1">' +
      '<header><h2>LAUNCH REFUSED</h2></header>' +
      '<div class="body">' +
      '<div class="big bad">LAUNCH REFUSED</div>' +
      `<pre class="refusal-reason">${esc(reason)}</pre>` +
      '<p class="small refusal-hint">The robot did not start because the launcher refused this configuration or bundle. ' +
      'Fix the error above, install a passing bundle, and restart the robot service (see Pre-match checklist).</p>' +
      '</div></section>';
}

// Each grid cell's markup, in order, for Painter (main.ts) and renderWidgets.
// When the layout has no widgets (the minimal layout served in refusal mode),
// draws a full-grid LAUNCH REFUSED banner while refused.
export function renderGridWidgets(layout: Layout, model: DriveModel, now: number,
                                  autoState: AutoSelectorViewState|null = null): string[] {
  if (layout.widgets.length > 0)
    return layout.widgets.map(w => renderWidget(w, model, now, autoState));
  const status = model.status(now);
  if (status.link === 'refused') return [renderRefusalBanner(status.text)];
  return ['<section class="w" style="grid-column:1 / -1;grid-row:1 / -1">' +
      '<header><h2>Robot status</h2></header>' +
      `<div class="body"><p class="none">${esc(status.text)}</p></div></section>`];
}

// The widgets, for the grid element (gridStyle sizes it).
export function renderWidgets(layout: Layout, model: DriveModel, now: number,
                              autoState: AutoSelectorViewState|null = null): string {
  return renderGridWidgets(layout, model, now, autoState).join('');
}

export function gridStyle(layout: Layout): string {
  return `grid-template-columns:repeat(${layout.columns},minmax(0,1fr));` +
      `grid-template-rows:repeat(${layout.rows},minmax(0,1fr))`;
}

// What the page draws into: main.ts implements it on the DOM, a test with
// plain objects. `E` is one widget's element.
export interface Surface<E> {
  status(html: string): void;
  // A dedicated DRAWING ERROR row beneath the top status bar (empty when
  // clear), so a widget drawing fault never hides the link status line.
  drawError(html: string): void;
  create(html: string): E;
  // Optional in-place patch hook (e.g. interactive Auto Selector) so widgets
  // with focused inputs update without destroying DOM nodes on 100 ms paints.
  patch?(previous: E, nextHtml: string): boolean;
  // Puts `next` at `index` of the grid, in place of `previous` if any.
  put(index: number, next: E, previous: E|undefined): void;
  // Removes a trailing or replaced layout's element from the grid.
  remove?(index: number, previous: E): void;
  // Sizes the element's list body, if any, to the whole rows its cell
  // leaves it (on the grid, so laid out).
  fit(element: E): void;
  // The scroll offset of the element's list body (0 without one, and 0 off
  // the grid, where an element has no layout box), and setting it, clamped
  // to what the body can scroll as it is now sized.
  scrollTop(element: E): number;
  setScrollTop(element: E, top: number): void;
  errored(on: boolean): void;
}

function drawErrorHtml(error: unknown): string {
  return '<div class="status link-error" role="alert"><b>DRAWING ERROR</b> ' +
      `The dashboard is not updating; reload the page (${esc(String(error))})</div>`;
}

function layoutErrorHtml(message: string): string {
  return '<div class="status link-error" role="alert"><b>LAYOUT ERROR</b> ' +
      `${esc(message)}</div>`;
}

// Paints frames widget by widget. The page redraws every RENDER_MS, and with
// a live producer some widget (a graph, the battery, the match clock)
// changes nearly every frame: a widget whose markup did not change keeps
// its element, so a list's scroll position and a row's tooltip survive. A
// widget whose markup changed is replaced, and the new element takes the old
// one's list scroll position: read before the old element leaves the grid
// (off it, it reads 0) and set once the new body is sized to whole rows (set
// before, it is clamped to a taller body's range, so a list scrolled to its
// bottom would lose part of a row). A widget drawing error keeps the top
// status line visible and live, shows a DRAWING ERROR row telling the
// operator to reload, and marks the grid until a good draw; a layout reload
// error similarly keeps the top status line live, shows LAYOUT ERROR, and
// freezes/marks the last grid until a reload succeeds; if drawing the status
// line itself throws, the status slot carries DRAWING ERROR instead.
export class Painter<E> {
  private status = '';
  private drawError = '';
  private markup: string[] = [];
  private elements: E[] = [];

  constructor(private readonly surface: Surface<E>) {}

  // Removes every painted widget element so a reloaded layout mounts fresh
  // without carrying scroll offsets across unrelated cells. Keeps the status
  // line and error banner untouched.
  clearWidgets() {
    for (let i = this.elements.length - 1; i >= 0; i--) {
      this.surface.remove?.(i, this.elements[i]);
    }
    this.elements.length = 0;
    this.markup.length = 0;
  }

  paint(drawStatus: () => string, drawWidgets: () => string[],
        layoutError: string|null = null) {
    let nextStatus: string;
    try {
      nextStatus = drawStatus();
    } catch (error) {
      // Forget the status shown, so the first good draw repaints it.
      this.status = '';
      if (this.drawError !== '') this.surface.drawError(this.drawError = '');
      this.surface.status(drawErrorHtml(error));
      this.surface.errored(true);
      return;
    }
    if (nextStatus !== this.status) this.surface.status(this.status = nextStatus);

    if (layoutError) {
      const html = layoutErrorHtml(layoutError);
      if (html !== this.drawError) this.surface.drawError(this.drawError = html);
      this.surface.errored(true);
      return;
    }

    try {
      const nextWidgets = drawWidgets();
      nextWidgets.forEach((html, i) => {
        if (html === this.markup[i]) return;
        const previous = this.elements[i];
        if (previous !== undefined && this.surface.patch?.(previous, html)) {
          this.markup[i] = html;
          return;
        }
        const top = previous === undefined ? 0 : this.surface.scrollTop(previous);
        const element = this.surface.create(html);
        this.surface.put(i, element, previous);
        this.elements[i] = element;
        this.markup[i] = html;
        this.surface.fit(element);
        if (top > 0) this.surface.setScrollTop(element, top);
      });
      if (nextWidgets.length < this.elements.length) {
        for (let i = this.elements.length - 1; i >= nextWidgets.length; i--) {
          this.surface.remove?.(i, this.elements[i]);
        }
        this.elements.length = nextWidgets.length;
        this.markup.length = nextWidgets.length;
      }
    } catch (error) {
      const html = drawErrorHtml(error);
      if (html !== this.drawError) this.surface.drawError(this.drawError = html);
      this.surface.errored(true);
      return;
    }
    if (this.drawError !== '') this.surface.drawError(this.drawError = '');
    this.surface.errored(false);
  }
}

// The page's clocks and timers; a test passes fakes.
export interface Timers {
  now(): number;   // monotonic ms (performance.now)
  wall(): number;  // wall-clock ms (Date.now)
  setTimeout(fn: () => void, ms: number): number;
  clearTimeout(handle: number): void;
}

// How late after a freshness deadline the deadline's draw is asked for:
// `fresh` holds through the deadline itself, so the draw comes 1 ms after.
export const STALE_DRAW_LAG_MS = 1;

// When the page draws. Besides the periodic render (RENDER_MS), the page's
// return to view and a user action, each draw arms a timer for the model's
// next freshness deadline (a value going stale STALE_MS after its last new
// tick, or the link going silent), so stale is drawn STALE_DRAW_LAG_MS after
// the deadline (plus the browser's timer lateness), not up to RENDER_MS
// later. A periodic draw follows every new tick within RENDER_MS, before its
// deadline, and re-arms the timer for it.
//
// performance.now() may not advance while the laptop sleeps, so a value
// last updated before the sleep would read current after it: when the wall
// clock moved more than STALE_MS further than the monotonic one between two
// draws, the model reads stale until a new tick (DriveModel.suspend).
export class DrawSchedule {
  private armed: {at: number; handle: number}|null = null;
  private last: {now: number; wall: number}|null = null;

  constructor(private readonly model: DriveModel, private readonly draw: (now: number) => void,
              private readonly timers: Timers) {}

  frame() {
    const now = this.timers.now(), wall = this.timers.wall();
    if (this.last && (wall - this.last.wall) - (now - this.last.now) > STALE_MS) this.model.suspend();
    this.last = {now, wall};
    this.draw(now);
    const at = this.model.nextChangeAt(now);
    if (this.armed?.at === at) return;
    if (this.armed) this.timers.clearTimeout(this.armed.handle);
    this.armed = null;
    if (at === null) return;
    const handle = this.timers.setTimeout(() => {
      this.armed = null;
      this.frame();
    }, at - now + STALE_DRAW_LAG_MS);
    this.armed = {at, handle};
  }
}

// How many rows of a list are out of view: `rowTops` are its rows' offsets
// from the top of the list's scroll area (rows of one line share an offset
// in a list of several columns), each `rowHeight` tall, of which the area
// shows `visibleHeight` from `scrollTop`. A row cut by an edge counts as out
// of view. The page measures the offsets after each paint (main.ts); this is
// the arithmetic.
export function outOfView(rowTops: readonly number[], rowHeight: number, visibleHeight: number,
                          scrollTop: number): {above: number; below: number} {
  let above = 0, below = 0;
  for (const top of rowTops) {
    if (top + rowHeight > scrollTop + visibleHeight + 0.5) below++;
    else if (top < scrollTop - 0.5) above++;
  }
  return {above, below};
}

// The heading's words for it: "N above", "+N below", or both.
export function outOfViewText(n: {above: number; below: number}): string {
  const words: string[] = [];
  if (n.above > 0) words.push(`${n.above} above`);
  if (n.below > 0) words.push(`+${n.below} below`);
  return words.join(' · ');
}

// The page's box sizes in px, written onto the page as custom properties
// (pageStyle) that drive.css reads with var() and states nowhere else, so
// listRowsFit below computes with the numbers the browser lays out with.
export const METRICS = {
  page_pad: 6,        // around the page
  gap: 6,             // between the top bar and the grid, and between cells
  top: 40,            // the title and status bar
  cell_border: 1,
  cell_pad_y: 4,
  cell_pad_x: 8,
  header: 22,         // a widget's heading line
  row: 22,            // one list row (subsystems, checks, alerts)
  row_font: 14,
  tag_font: 12,
  min_font: 12,       // no text is smaller
  list_gap: 8,        // between list columns
  node_column: 140,   // the narrowest subsystems column: two fit the competition layout's cell at 1280 px
  check_column: 220,  // the narrowest checks column: a verdict and a label
  item_gap: 4,        // between a row's name, state word and notes
  tag_pad_x: 5,       // a state word's padding left and right
  tag_border: 1.5,    // and its border
  name_min: 64        // a row's name never narrower: 8 characters at GLYPH_PX.name; its word never shrinks
} as const;

// Glyph widths in px, a model the stylesheet cannot state: an average
// character of a row's name (14 px, semibold, lowercase and `_`) and of a
// state word (12 px, bold, upper case). Measured system-ui faces are
// narrower (FAILING, 7 characters, is narrower than its modelled width),
// so the model errs towards a narrower name.
export const GLYPH_PX = {name: 8, tag: 8} as const;

export function pageStyle(): string {
  return Object.entries(METRICS)
      .map(([name, n]) => `--drive-${name.replace(/_/g, '-')}:${n}px`)
      .join(';');
}

// The columns of a list in the body of a widget at `at` of `layout`'s grid
// on a `page` of that many px: as many of at least `column` px as fit its
// width (CSS grid `repeat(auto-fill, minmax(column, 1fr))`), each `width`
// px, and the rows one column shows. Computed from METRICS and the
// stylesheet's box model, not measured.
export function listColumns(layout: {columns: number; rows: number}, at: Cell,
                            page: {width: number; height: number}, column: number):
    {columns: number; width: number; rows: number} {
  const m = METRICS;
  const gridW = page.width - 2 * m.page_pad;
  const gridH = page.height - 2 * m.page_pad - m.top - m.gap;
  const trackW = (gridW - (layout.columns - 1) * m.gap) / layout.columns;
  const trackH = (gridH - (layout.rows - 1) * m.gap) / layout.rows;
  const cellW = at.width * trackW + (at.width - 1) * m.gap;
  const cellH = at.height * trackH + (at.height - 1) * m.gap;
  const bodyW = cellW - 2 * m.cell_border - 2 * m.cell_pad_x;
  const bodyH = cellH - 2 * m.cell_border - 2 * m.cell_pad_y - m.header;
  const columns = Math.max(1, Math.floor((bodyW + m.list_gap) / (column + m.list_gap)));
  return {columns, width: (bodyW - (columns - 1) * m.list_gap) / columns,
          rows: Math.floor(bodyH / m.row)};
}

// How many list rows fit, without scrolling, in that body.
export function listRowsFit(layout: {columns: number; rows: number}, at: Cell,
                            page: {width: number; height: number}, column: number): number {
  const fit = listColumns(layout, at, page, column);
  return fit.rows * fit.columns;
}

// How many characters of a row's name show beside `word` and `notes` notes
// (a subsystems row has at most one, held, restarts and drives: shrunk to nothing
// first, still a gap) in a list
// column `width` px wide, by the GLYPH_PX model: what the row leaves after
// its gaps and the word's box, less one character for the ellipsis of a cut
// name.
export function nameCharsShown(width: number, word: string, notes: number): number {
  const m = METRICS;
  const tagW = word.length * GLYPH_PX.tag + 2 * m.tag_pad_x + 2 * m.tag_border;
  return Math.floor((width - (1 + notes) * m.item_gap - tagW) / GLYPH_PX.name) - 1;
}

// The page body: the top bar with its status slot, and the grid, holding
// `status` and `grid`. The page writes it empty and paints both apart
// (Painter), so a button in the status line survives grid updates.
export function renderShell(layout: Layout, status = '', grid = ''): string {
  return `<div class="page" style="${pageStyle()}">` +
      `<header class="top"><h1>${esc(layout.title)}</h1>` +
      `<div class="status-slot">${status}</div></header>` +
      '<div class="draw-error"></div>' +
      `<main class="grid" style="${gridStyle(layout)}">${grid}</main>` +
      '</div>';
}

// Updates an existing `.w-field` widget element in place so 10 Hz telemetry
// paints mutate the `<svg class="field">` viewBox, trail points, robot
// transform, and status notes without destroying and reparsing the SVG DOM.
// Returns true when patched in place, or false to fall back to replacement.
export function patchFieldElement(previous: Element, nextHtml: string): boolean {
  if (!previous.classList.contains('w-field')) return false;
  const doc = previous.ownerDocument;
  if (!doc) return false;
  const template = doc.createElement('template');
  template.innerHTML = nextHtml;
  const next = template.content.firstElementChild;
  if (!next || !next.classList.contains('w-field')) return false;

  const prevSvg = previous.querySelector('svg.field');
  const nextSvg = next.querySelector('svg.field');
  if (!prevSvg || !nextSvg) return false;

  const syncAttr = (el: Element, name: string, value: string|null) => {
    if (value === null) {
      if (el.getAttribute(name) !== null) el.removeAttribute(name);
    } else if (el.getAttribute(name) !== value) {
      el.setAttribute(name, value);
    }
  };
  const directChild = (parent: Element, predicate: (el: Element) => boolean): Element|null => {
    for (let i = 0; i < parent.children.length; i++) {
      const child = parent.children[i];
      if (predicate(child)) return child;
    }
    return null;
  };

  if (previous.className !== next.className) previous.className = next.className;
  syncAttr(previous, 'style', next.getAttribute('style'));

  // Sync header title and STALE tag without recreating <header>.
  const prevHeader = directChild(previous, el => el.tagName.toLowerCase() === 'header');
  const nextHeader = directChild(next, el => el.tagName.toLowerCase() === 'header');
  if (prevHeader && nextHeader) {
    const prevH2 = prevHeader.querySelector('h2');
    const nextH2 = nextHeader.querySelector('h2');
    if (prevH2 && nextH2 && prevH2.textContent !== nextH2.textContent) {
      prevH2.textContent = nextH2.textContent;
    }
    const prevStale = prevHeader.querySelector('.tag-stale');
    const nextStale = nextHeader.querySelector('.tag-stale');
    if (nextStale && !prevStale) prevHeader.appendChild(nextStale.cloneNode(true));
    else if (!nextStale && prevStale) prevStale.remove();
  }

  // Sync SVG viewBox and floor primitives (carpet+mid or grid+axis) in place.
  syncAttr(prevSvg, 'viewBox', nextSvg.getAttribute('viewBox'));
  const prevCarpet = prevSvg.querySelector('.carpet');
  const nextCarpet = nextSvg.querySelector('.carpet');
  if (Boolean(prevCarpet) !== Boolean(nextCarpet)) {
    for (const sel of ['.carpet', '.mid', '.grid', '.axis']) {
      prevSvg.querySelector(sel)?.remove();
    }
    const anchor = prevSvg.querySelector('polyline.trail') ?? prevSvg.querySelector('g');
    for (const sel of ['.carpet', '.mid', '.grid', '.axis']) {
      const el = nextSvg.querySelector(sel);
      if (el) prevSvg.insertBefore(el.cloneNode(true), anchor);
    }
  } else if (prevCarpet && nextCarpet) {
    syncAttr(prevCarpet, 'width', nextCarpet.getAttribute('width'));
    syncAttr(prevCarpet, 'height', nextCarpet.getAttribute('height'));
    const prevMid = prevSvg.querySelector('.mid');
    const nextMid = nextSvg.querySelector('.mid');
    if (prevMid && nextMid) {
      for (const attr of ['x1', 'y1', 'x2', 'y2']) {
        syncAttr(prevMid, attr, nextMid.getAttribute(attr));
      }
    }
  } else {
    const prevGrid = prevSvg.querySelector('.grid');
    const nextGrid = nextSvg.querySelector('.grid');
    if (prevGrid && nextGrid) syncAttr(prevGrid, 'd', nextGrid.getAttribute('d'));
  }

  // Sync trail polyline in place.
  const prevTrail = prevSvg.querySelector('polyline.trail');
  const nextTrail = nextSvg.querySelector('polyline.trail');
  const prevRobot = prevSvg.querySelector('g');
  if (prevTrail && nextTrail) {
    syncAttr(prevTrail, 'points', nextTrail.getAttribute('points'));
  } else if (!prevTrail && nextTrail) {
    prevSvg.insertBefore(nextTrail.cloneNode(true), prevRobot);
  } else if (prevTrail && !nextTrail) {
    prevTrail.remove();
  }

  // Sync robot <g> transform attribute in place without recreating the SVG group.
  const nextRobot = nextSvg.querySelector('g');
  if (prevRobot && nextRobot) {
    syncAttr(prevRobot, 'transform', nextRobot.getAttribute('transform'));
  } else if (!prevRobot && nextRobot) {
    prevSvg.appendChild(nextRobot.cloneNode(true));
  } else if (prevRobot && !nextRobot) {
    prevRobot.remove();
  }

  // Sync optional status notes row below the SVG.
  const prevBody = directChild(previous, el => el.classList.contains('body'));
  const nextBody = directChild(next, el => el.classList.contains('body'));
  if (prevBody && nextBody) {
    const prevRow = directChild(prevBody, el => el.classList.contains('row'));
    const nextRow = directChild(nextBody, el => el.classList.contains('row'));
    if (prevRow && nextRow) {
      if (prevRow.innerHTML !== nextRow.innerHTML) prevRow.innerHTML = nextRow.innerHTML;
    } else if (!prevRow && nextRow) {
      prevBody.appendChild(nextRow.cloneNode(true));
    } else if (prevRow && !nextRow) {
      prevRow.remove();
    }
  }

  return true;
}

// The whole page as one frame draws it.
export function renderDashboard(layout: Layout, model: DriveModel, now: number,
                                autoState: AutoSelectorViewState|null = null): string {
  return renderShell(layout, renderStatus(model, now, layout.skipped),
                     renderWidgets(layout, model, now, autoState));
}
