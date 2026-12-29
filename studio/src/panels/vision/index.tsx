// The vision panel: optional node-level Vision Server summary for consolidated
// multi-camera nodes (`/vision/status`), one row per discovered camera (health
// & freshness, pose, tag count, frame rate, latency, recent observation
// validity, dropped-frame delta, std devs and disagreement with the estimator),
// and an estimator summary with a per-camera x/y observation-error chart
// against the estimator (or sim ground truth when present). Everything is
// discovered by channel shape, supporting both consolidated multi-camera
// (`<owner>/state/<cam>/*` + `<owner>/status/*`) and legacy per-camera
// (`<owner>/state/*` + `<owner>/status/*`) layouts.

import {useMemo, useState} from 'react';
import type {ReactNode} from 'react';

import {
  channelFreshness,
  useDictionary,
  usePlayback,
  useSeries,
  useSnapshot,
  useSource,
  useSourceVersion,
  type ChannelFreshnessState
} from '../../data/hooks';
import {discoverEstimators} from '../../data/discovery';
import type {DataSource} from '../../data/source';
import type {Series} from '../../data/types';
import {formatFreshnessAge, FreshnessNotice} from '../../ui/FreshnessNotice';
import {integer} from '../../ui/formatters';
import {Badge, EmptyState} from '../../ui/primitives';
import {Sparkline} from '../../ui/Sparkline';
import {TimeSeriesChart, type ChartLine} from '../../ui/TimeSeriesChart';
import type {PanelDefinition} from '../types';
import {
  acceptancePct,
  counterDelta,
  discoverVisionTopology,
  fpsFromPeriod,
  fpsSeries,
  latestValidPose,
  observationErrors,
  observedFps,
  validObservationRate,
  type Planar,
  type VisionCamera,
  type VisionNodeStatus
} from './logic';
import './vision.css';

export type VisionConfig = Record<string, never>;

const defaultConfig: VisionConfig = {};
const parseConfig = (_raw: unknown): VisionConfig => ({});

const palette =
    ['#8cb8f5', '#ffbd69', '#b59bff', '#c6e06a', '#48e1cf', '#ffd97a'];

// Join a topic prefix (`vision/state/front_left` or `pose_estimator/state`)
// with a field leaf (`pose/x_m`).
const joinChannel = (prefix: string, leaf: string) => `${prefix}/${leaf}`;

// Map one series column through a transform, preserving NaN (no reading).
function mapSeries(values: ArrayLike<number>, fn: (v: number) => number):
    Float64Array {
  const out = new Float64Array(values.length);
  for (let i = 0; i < values.length; i++) {
    const v = values[i];
    if (!Number.isFinite(v)) {
      out[i] = NaN;
      continue;
    }
    const mapped = fn(v);
    out[i] = Number.isFinite(mapped) ? mapped : NaN;
  }
  return out;
}

const col = (name: string) => (s: Series): Float64Array =>
    s.values[name] ?? new Float64Array(0);

type StreamFreshness = {
  state: ChannelFreshnessState;
  age_ns: bigint|null;
};

// Summarize freshness across a set of channels that belong to one logical
// stream (camera state or node status). Distinguishes:
//   - absent:  none of the candidate channels are in the dictionary
//   - waiting: declared in the dictionary, never received at/before cursor
//   - stale:   at least one received channel is expired (retaining max age)
//   - current: at least one channel is current and none are stale
function summarizeFreshness(
    source: DataSource,
    present: ReadonlySet<string>,
    candidates: readonly string[]): StreamFreshness {
  const declared = candidates.filter(name => present.has(name));
  if (!declared.length) return {state: 'absent', age_ns: null};

  let anyCurrent = false;
  let anyStale = false;
  let maxStaleAge: bigint|null = null;
  let hasUnknownStaleAge = false;

  for (const name of declared) {
    const f = channelFreshness(source, name);
    if (f.state === 'stale') {
      anyStale = true;
      if (f.age_ns === null) {
        hasUnknownStaleAge = true;
      } else if (maxStaleAge === null || f.age_ns > maxStaleAge) {
        maxStaleAge = f.age_ns;
      }
    } else if (f.state === 'current') {
      anyCurrent = true;
    }
  }
  if (anyStale) {
    return {state: 'stale', age_ns: hasUnknownStaleAge && maxStaleAge === null ? null : maxStaleAge};
  }
  if (anyCurrent) return {state: 'current', age_ns: 0n};
  return {state: 'waiting', age_ns: null};
}

type CameraRow = {
  id: string;
  name: string;
  statePrefix: string;
  statusScope: VisionCamera['statusScope'];
  freshness: StreamFreshness;
  healthy: boolean|null;
  valid: boolean|null;
  pose: {x: number; y: number; yawDeg: number|null}|null;
  fps: number|null;
  fpsEstimated: boolean;
  latencyMs: number|null;
  visibleTags: number|null;
  validRate: number|null;
  droppedDelta: number|null;
  stdX: number|null;
  stdY: number|null;
  stdYawDeg: number|null;
  disagreement: number|null;
};

type NodeStatusSummary = {
  owner: string;
  statusPrefix: string;
  cameraCount: number;
  freshness: StreamFreshness;
  healthy: boolean|null;
  fps: number|null;
  latencyMs: number|null;
  visibleTags: number|null;
  processed: number|null;
  droppedDelta: number|null;
  alerts: string[];
};

// Format a measured value with its unit suffix; null is an explicit "no
// reading" (table cells wrap it in a muted dash via Cell, so a bare '—' here
// only reaches the std-dev and estimator blocks).
function fmt(value: number|null, places: number, suffix = ''): string {
  if (value === null || !Number.isFinite(value)) return '—';
  return `${value.toFixed(places)}${suffix}`;
}

// A value cell: absent readings are an explicit muted dash, never a guess.
function Cell({value, children}: {value: unknown; children: ReactNode}) {
  return value == null || (typeof value === 'number' && !Number.isFinite(value)) ?
      <span className="text-muted">—</span> :
      <>{children}</>;
}

function HealthBadge(
    {freshness, healthy, silent = false}:
        {freshness: StreamFreshness; healthy: boolean|null; silent?: boolean}) {
  if (silent) return <Badge tone="unhealthy">NO DATA</Badge>;
  if (freshness.state === 'waiting') {
    return <Badge>WAITING</Badge>;
  }
  if (freshness.state === 'stale') {
    return <span className="vision-stale-badge"
                 title={`Stale · ${formatFreshnessAge(freshness.age_ns)}`}>
      <Badge tone="unhealthy">STALE</Badge>
      <span className="vision-stale-age">{formatFreshnessAge(freshness.age_ns)}</span>
    </span>;
  }
  if (healthy === null) return <Badge>unknown</Badge>;
  return healthy ?
      <Badge tone="healthy">HEALTHY</Badge> :
      <Badge tone="unhealthy">UNHEALTHY</Badge>;
}

function VisionPanel() {
  const source = useSource();
  const playback = usePlayback();
  const version = useSourceVersion();
  const dictionary = useDictionary();
  const snapshot = useSnapshot();
  const present = useMemo(() => new Set(dictionary.map(c => c.name)), [dictionary]);
  const topology = useMemo(() => discoverVisionTopology(dictionary), [dictionary]);
  const cameras = topology.cameras;
  const visionNodes = topology.nodes;
  const estimators = useMemo(() => discoverEstimators(dictionary), [dictionary]);
  const estimator = estimators[0] ?? null;

  // Collect the windowed channels once, then read them out of a few series
  // rather than one hook per camera per window. Every channel is filtered
  // against the dictionary so recorded playback never requests an absent
  // channel (studio_review returns 404 on unknown channel names).
  const wants = useMemo(() => {
    const sample: string[] = [], valid: string[] = [], dropped: string[] = [];
    const detail: string[] = [];
    const seen = {
      sample: new Set<string>(),
      valid: new Set<string>(),
      dropped: new Set<string>(),
      detail: new Set<string>()
    };
    const add = (bucket: keyof typeof seen, list: string[], name: string) => {
      if (present.has(name) && !seen[bucket].has(name)) {
        seen[bucket].add(name);
        list.push(name);
      }
    };
    for (const c of cameras) {
      add('sample', sample, joinChannel(c.statePrefix, 'sample_time_ns'));
      add('valid', valid, joinChannel(c.statePrefix, 'valid'));
      for (const suffix of ['pose/x_m', 'pose/y_m', 'valid', 'tag_count']) {
        add('detail', detail, joinChannel(c.statePrefix, suffix));
      }
      if (c.statusPrefix && c.statusScope === 'camera') {
        add('dropped', dropped, joinChannel(c.statusPrefix, 'frames_dropped_count'));
        for (const suffix of [
          'frame_period_us', 'last_latency_us', 'visible_tag_count'
        ]) {
          add('detail', detail, joinChannel(c.statusPrefix, suffix));
        }
      }
    }
    for (const n of visionNodes) {
      add('dropped', dropped, joinChannel(n.statusPrefix, 'frames_dropped_count'));
    }
    return {sample, valid, dropped, detail};
  }, [cameras, visionNodes, present]);

  const rate5Channels = useMemo(
      () => [...wants.sample, ...wants.valid], [wants]);
  const rate5 = useSeries(rate5Channels, {seconds: 5});
  const drop10 = useSeries(wants.dropped, {seconds: 10});
  const detail30 = useSeries(wants.detail, {seconds: 30});

  // The chart reference is the estimator pose, or sim ground truth when it is
  // present (the disagreement column always compares against the estimator).
  const simPresent =
      Number.isFinite(snapshot?.channels['sim/state/pose/x_m']) &&
      Number.isFinite(snapshot?.channels['sim/state/pose/y_m']);
  const refState = simPresent ? 'sim/state' : estimator?.state ?? null;
  const refX = refState ? `${refState}/pose/x_m` : null;
  const refY = refState ? `${refState}/pose/y_m` : null;
  const refChannels = useMemo(
      () => (refX && refY ? [refX, refY].filter(name => present.has(name)) : []),
      [refX, refY, present]);
  const ref30 = useSeries(refChannels, {seconds: 30});

  const estChannels = useMemo(
      () => (estimator ? [
        `${estimator.state}/observation_accepted_count`,
        `${estimator.state}/observation_rejected_count`
      ].filter(name => present.has(name)) : []),
      [estimator, present]);
  const est10 = useSeries(estChannels, {seconds: 10});

  const ch = snapshot?.channels ?? {};

  const [open, setOpen] = useState<string|null>(null);

  const readNum = (name: string): number|null => {
    const v = ch[name];
    return v === undefined || !Number.isFinite(v) ? null : v;
  };
  const readBool = (name: string): boolean|null => {
    const v = ch[name];
    return v === undefined || !Number.isFinite(v) ? null : v !== 0;
  };

  // Aggregate node-level VisionStatus summaries (consolidated multi-camera nodes).
  const nodeSummaries: NodeStatusSummary[] = useMemo(() => {
    return visionNodes.map((n: VisionNodeStatus) => {
      const status = (leaf: string) => joinChannel(n.statusPrefix, leaf);
      const freshness = summarizeFreshness(source, present, [
        status('healthy'), status('frames_processed_count'), status('frame_period_us')
      ]);
      const periodUs = readNum(status('frame_period_us'));
      const latencyUs = readNum(status('last_latency_us'));
      const alerts: string[] = [];
      if (readBool(status('alert_warning_stale_timestamps')) === true) {
        alerts.push('stale timestamps');
      }
      if (readBool(status('alert_error_empty_device')) === true) {
        alerts.push('empty camera device');
      }
      if (readBool(status('alert_error_worker_stalled')) === true) {
        alerts.push('worker stalled');
      }
      return {
        owner: n.owner,
        statusPrefix: n.statusPrefix,
        cameraCount: n.cameraCount,
        freshness,
        healthy: readBool(status('healthy')),
        fps: fpsFromPeriod(periodUs),
        latencyMs: latencyUs === null ? null : latencyUs / 1000,
        visibleTags: readNum(status('visible_tag_count')),
        processed: readNum(status('frames_processed_count')),
        droppedDelta: counterDelta(col(status('frames_dropped_count'))(drop10)),
        alerts
      };
    });
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [visionNodes, source, present, ch, drop10, version, playback.cursor_ns, playback.clock_ns]);

  const rows: CameraRow[] = useMemo(() => {
    return cameras.map(c => {
      const state = (leaf: string) => joinChannel(c.statePrefix, leaf);
      const perCamStatus = (leaf: string) =>
          c.statusPrefix && c.statusScope === 'camera' ?
              joinChannel(c.statusPrefix, leaf) : null;
      const anyStatus = (leaf: string) =>
          c.statusPrefix ? joinChannel(c.statusPrefix, leaf) : null;

      const stateFreshness = summarizeFreshness(source, present, [
        state('sample_time_ns'), state('pose/x_m'), state('valid'), state('tag_count')
      ]);
      const statusFreshness = c.statusPrefix ?
          summarizeFreshness(source, present, [
            joinChannel(c.statusPrefix, 'healthy'),
            joinChannel(c.statusPrefix, 'frame_period_us')
          ]) :
          {state: 'absent' as const, age_ns: null};

      // A camera is stale if either its own state stream or its status stream
      // is stale. A per-camera status topic (`statusScope === 'camera'`) with
      // fresh samples is current even before the first pose observation arrives,
      // while a consolidated camera (`statusScope === 'node'`) still requires
      // its own state stream before claiming healthy.
      const freshness: StreamFreshness =
          stateFreshness.state === 'stale' ? stateFreshness :
          statusFreshness.state === 'stale' ? statusFreshness :
          stateFreshness.state === 'current' ? stateFreshness :
          c.statusScope === 'camera' && statusFreshness.state === 'current' ? statusFreshness :
          stateFreshness;

      const periodCh = perCamStatus('frame_period_us');
      const latencyCh = perCamStatus('last_latency_us');
      const statusTagsCh = perCamStatus('visible_tag_count');
      const droppedCh = perCamStatus('frames_dropped_count');
      const healthyCh = anyStatus('healthy');

      const periodUs = periodCh ? readNum(periodCh) : null;
      const latencyUs = latencyCh ? readNum(latencyCh) : null;
      const yawStdRad = readNum(state('yaw_std_rad'));
      const healthy = healthyCh ? readBool(healthyCh) : null;
      const valid = readBool(state('valid'));

      const sampleCol = col(state('sample_time_ns'))(rate5);
      const rate = validObservationRate(sampleCol, col(state('valid'))(rate5));
      const periodFps = fpsFromPeriod(periodUs);
      const estFps = periodFps === null ? observedFps(sampleCol) : null;
      const fps = periodFps ?? estFps;
      const dropped = droppedCh ? counterDelta(col(droppedCh)(drop10)) : null;

      // Per-camera tags: prefer per-camera status/visible_tag_count when present,
      // otherwise read per-camera PoseObservation state/tag_count.
      const visibleTags =
          (statusTagsCh && present.has(statusTagsCh) ? readNum(statusTagsCh) : null) ??
          readNum(state('tag_count'));

      // Only show pose when the observation is explicitly valid (valid === 1);
      // invalid PoseObservations carry zeroed pose fields.
      const poseX = readNum(state('pose/x_m'));
      const poseY = readNum(state('pose/y_m'));
      const poseYawRad = readNum(state('pose/yaw_rad'));
      const pose = valid === true && poseX !== null && poseY !== null ?
          {
            x: poseX,
            y: poseY,
            yawDeg: poseYawRad === null ? null : poseYawRad * 180 / Math.PI
          } :
          null;

      // Disagreement: the camera's latest valid pose, if it is still current,
      // vs the estimator pose at the cursor.
      let disagreement: number|null = null;
      const estX = estimator ? readNum(`${estimator.state}/pose/x_m`) : null;
      const estY = estimator ? readNum(`${estimator.state}/pose/y_m`) : null;
      if (estX !== null && estY !== null) {
        const cam: Planar|null = latestValidPose(
            detail30.times,
            col(state('pose/x_m'))(detail30),
            col(state('pose/y_m'))(detail30),
            col(state('valid'))(detail30));
        if (cam) {
          const d = Math.hypot(cam.x - estX, cam.y - estY);
          if (Number.isFinite(d)) disagreement = d;
        }
      }

      const rawStdX = readNum(state('x_std_m'));
      const rawStdY = readNum(state('y_std_m'));
      const rawStdYawDeg = yawStdRad === null ? null : yawStdRad * 180 / Math.PI;
      const zeroedInvalidStd =
          valid === false &&
          (rawStdX === null || rawStdX === 0) &&
          (rawStdY === null || rawStdY === 0) &&
          (rawStdYawDeg === null || rawStdYawDeg === 0);

      return {
        id: c.id,
        name: c.name,
        statePrefix: c.statePrefix,
        statusScope: c.statusScope,
        freshness,
        healthy,
        valid,
        pose,
        fps,
        fpsEstimated: periodFps === null && estFps !== null,
        latencyMs: latencyUs === null ? null : latencyUs / 1000,
        visibleTags,
        validRate: rate,
        droppedDelta: dropped,
        stdX: zeroedInvalidStd ? null : rawStdX,
        stdY: zeroedInvalidStd ? null : rawStdY,
        stdYawDeg: zeroedInvalidStd ? null : rawStdYawDeg,
        disagreement
      };
    });
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [cameras, source, present, ch, estimator, rate5, drop10, detail30, version, playback.cursor_ns, playback.clock_ns]);

  // Estimator summary: accepted/rejected deltas over the last 10 s.
  const estAccepted = estimator ?
      counterDelta(col(`${estimator.state}/observation_accepted_count`)(est10)) :
      null;
  const estRejected = estimator ?
      counterDelta(col(`${estimator.state}/observation_rejected_count`)(est10)) :
      null;
  const estPct = acceptancePct(estAccepted, estRejected);
  const estValid = estimator ? readBool(`${estimator.state}/valid`) : null;
  const estFreshness = estimator ?
      summarizeFreshness(source, present, [
        `${estimator.state}/valid`, `${estimator.state}/pose/x_m`
      ]) :
      {state: 'absent' as const, age_ns: null};

  // Chart lines: per camera, x/y observation error against the reference
  // (x solid, y dashed), sharing each camera's observation times.
  const chartLines = useMemo(() => {
    if (!refX || !refY) return [];
    const rX = col(refX)(ref30);
    const rY = col(refY)(ref30);
    const out: ChartLine[] = [];
    cameras.forEach((c, i) => {
      const d = detail30;
      const color = palette[i % palette.length];
      const points = observationErrors(
          d.times,
          col(joinChannel(c.statePrefix, 'pose/x_m'))(d),
          col(joinChannel(c.statePrefix, 'pose/y_m'))(d),
          col(joinChannel(c.statePrefix, 'valid'))(d),
          rX, rY, ref30.times);
      const times: number[] = [], xs: number[] = [], ys: number[] = [];
      for (const p of points) {
        times.push(p.t);
        xs.push(p.x);
        ys.push(p.y);
      }
      out.push({name: c.name, color, dash: false, times, values: xs});
      out.push({name: c.name, color, dash: true, times, values: ys});
    });
    return out;
  }, [cameras, refX, refY, ref30, detail30]);

  // Detail sparklines for the open camera (per-camera fps/latency when
  // available, plus tags and valid observation history).
  const openCamera = open ? cameras.find(c => c.id === open) : undefined;
  const openSpark = useMemo(() => {
    if (!openCamera) return null;
    const d = detail30;
    const hasPerCamStatus =
        openCamera.statusPrefix !== null && openCamera.statusScope === 'camera';
    const period = hasPerCamStatus ?
        col(joinChannel(openCamera.statusPrefix!, 'frame_period_us'))(d) :
        new Float64Array(0);
    const latency = hasPerCamStatus ?
        col(joinChannel(openCamera.statusPrefix!, 'last_latency_us'))(d) :
        new Float64Array(0);
    const statusTagsName = hasPerCamStatus ?
        joinChannel(openCamera.statusPrefix!, 'visible_tag_count') : null;
    const tags = statusTagsName && present.has(statusTagsName) ?
        col(statusTagsName)(d) :
        col(joinChannel(openCamera.statePrefix, 'tag_count'))(d);
    const valid = col(joinChannel(openCamera.statePrefix, 'valid'))(d);
    return {
      hasPerCamStatus,
      fps: fpsSeries(period),
      latencyMs: mapSeries(latency, v => v / 1000),
      tags,
      valid
    };
  }, [openCamera, detail30, present]);

  const stdOf = (row: CameraRow): ReactNode => {
    if (row.stdX === null && row.stdY === null && row.stdYawDeg === null)
      return <span className="text-muted">—</span>;
    return <>{fmt(row.stdX, 3)} / {fmt(row.stdY, 3)} m · {fmt(row.stdYawDeg, 1, '°')}</>;
  };

  const estStateBadge = (): ReactNode => {
    if (estFreshness.state === 'waiting') return <Badge>WAITING</Badge>;
    if (estFreshness.state === 'stale') {
      return <span className="vision-stale-badge"
                   title={`Stale · ${formatFreshnessAge(estFreshness.age_ns)}`}>
        <Badge tone="unhealthy">STALE</Badge>
        <span className="vision-stale-age">{formatFreshnessAge(estFreshness.age_ns)}</span>
      </span>;
    }
    if (estValid === null) return <Badge>unknown</Badge>;
    return estValid ?
        <Badge tone="healthy">VALID</Badge> :
        <Badge tone="unhealthy">INVALID</Badge>;
  };

  const showPerCamStatusCols = useMemo(
      () => cameras.some(c => c.statusScope === 'camera'),
      [cameras]);
  const columnCount = showPerCamStatusCols ? 10 : 8;
  // A camera that never reported while others do is a fault, not a wait.
  const someReport = rows.some(r => r.freshness.state === 'current');
  const silent = rows.filter(r => someReport && r.freshness.state === 'waiting');

  return <div className="vision">
    {nodeSummaries.map(node =>
      <section className="panel-card vision-node-card" key={node.owner}>
        <div className="panel-heading">
          <h2>Vision server</h2>
          <span>{node.statusPrefix.toUpperCase()} · {node.cameraCount} {node.cameraCount === 1 ? 'CAMERA' : 'CAMERAS'}</span>
        </div>
        <FreshnessNotice prefix={`${node.statusPrefix}/`}/>
        <dl className="vision-node-stats">
          <div>
            <dt>Health</dt>
            <dd><HealthBadge freshness={node.freshness} healthy={node.healthy}/></dd>
          </div>
          <div>
            <dt>FPS</dt>
            <dd><Cell value={node.fps}>{fmt(node.fps, 1, ' Hz')}</Cell></dd>
          </div>
          <div>
            <dt>Max latency</dt>
            <dd><Cell value={node.latencyMs}>{fmt(node.latencyMs, 1, ' ms')}</Cell></dd>
          </div>
          <div>
            <dt>Visible tags</dt>
            <dd><Cell value={node.visibleTags}>{node.visibleTags === null ? null : integer(node.visibleTags)}</Cell></dd>
          </div>
          <div>
            <dt>Dropped (10 s)</dt>
            <dd className={node.droppedDelta !== null && node.droppedDelta > 0 ? 'text-warn' : undefined}>
              <Cell value={node.droppedDelta}>{node.droppedDelta === null ? null : integer(node.droppedDelta)}</Cell>
            </dd>
          </div>
          {node.processed !== null &&
            <div>
              <dt>Processed</dt>
              <dd>{integer(node.processed)}</dd>
            </div>}
        </dl>
        {node.alerts.length > 0 &&
          <div className="vision-node-alerts text-warn" role="status">
            Active alerts: {node.alerts.join(' · ')}
          </div>}
      </section>)}

    <section className="panel-card">
      <div className="panel-heading">
        <h2>Cameras</h2>
        <span>{cameras.length ? `${cameras.length} CAMERAS` : 'NONE'}</span>
      </div>
      {cameras.length ?
           <div className="table-scroll">
             <table className="grid vision-grid">
               <thead>
                 <tr>
                   <th>Camera</th>
                   <th>Health</th>
                   <th className="right">Pose (m)</th>
                   <th className="right">FPS</th>
                   {showPerCamStatusCols && <th className="right">Latency (ms)</th>}
                   <th className="right">Tags</th>
                   <th className="right">Valid (5 s)</th>
                   {showPerCamStatusCols && <th className="right">Dropped (10 s)</th>}
                   <th className="right">Std dev</th>
                   <th className="right">Disagreement (m)</th>
                 </tr>
               </thead>
               <tbody>
                 {rows.map(row => <VisionRow key={row.id} row={row}
                                             open={open === row.id}
                                             onToggle={() => setOpen(
                                                 open === row.id ? null :
                                                                   row.id)}
                                             health={<HealthBadge freshness={row.freshness} healthy={row.healthy}
                                                                   silent={silent.includes(row)}/>}
                                             std={stdOf(row)}
                                             showPerCamStatusCols={showPerCamStatusCols}
                                             columnCount={columnCount}
                                             spark={open === row.id ? openSpark : null}/>)}
               </tbody>
             </table>
             {silent.length > 0 &&
               <p className="vision-node-alerts text-warn" role="status">
                 {silent.map(r => r.name).join(', ')} {silent.length === 1 ? 'has' : 'have'} sent
                 nothing since Studio connected. The vision server's own page shows why.
               </p>}
           </div> :
           <EmptyState>
             No cameras discovered. Connect to a robot that publishes pose
             observations, or start a session with cameras in its telemetry.
           </EmptyState>}
    </section>

    <section className="panel-card">
      <div className="panel-heading">
        <h2>Estimator</h2>
        <span>{estimator ? estimator.name.toUpperCase() : 'NONE'}</span>
      </div>
      {estimator ?
           <div className="estimator">
             <dl className="stat-list">
               <div>
                 <dt>State</dt>
                 <dd>{estStateBadge()}</dd>
               </div>
               <div>
                 <dt>Accepted (10 s)</dt>
                 <dd>{estAccepted === null ? '—' : integer(estAccepted)}</dd>
               </div>
               <div>
                 <dt>Rejected (10 s)</dt>
                 <dd>{estRejected === null ? '—' : integer(estRejected)}</dd>
               </div>
               <div>
                 <dt>Acceptance</dt>
                 <dd className={estPct !== null && estPct < 0.5 ? 'text-warn' : undefined}>
                   {fmt(estPct === null ? null : estPct * 100, 0, '%')}
                 </dd>
               </div>
             </dl>
             <div className="vision-chart">
               <div className="vision-chart-heading">
                 <span>Camera error, x and y</span>
                 <span className="text-muted">
                   {simPresent ? 'vs sim truth' : 'vs estimator pose'}
                 </span>
               </div>
               <TimeSeriesChart lines={chartLines} width={800} height={120}
                                legendNote="solid = x · dashed = y"
                                scale={v => `${v.toFixed(2)} m`}
                                empty={<EmptyState>
                                  No accepted observations in the last 30 s.
                                </EmptyState>}/>
             </div>
           </div> :
           <EmptyState>
             No estimator discovered. Connect to a robot that publishes
             pose-estimator state to see observation agreement.
           </EmptyState>}
    </section>
  </div>;
}

// One camera row plus, when open, an inline detail row of sparklines.
function VisionRow(
    {row, open, onToggle, health, std, showPerCamStatusCols, columnCount, spark}: {
      row: CameraRow;
      open: boolean;
      onToggle: () => void;
      health: ReactNode;
      std: ReactNode;
      showPerCamStatusCols: boolean;
      columnCount: number;
      spark: {
        hasPerCamStatus: boolean;
        fps: Float64Array;
        latencyMs: Float64Array;
        tags: Float64Array;
        valid: Float64Array;
      }|null;
    }) {
  const poseText = row.pose ?
      `${row.pose.x.toFixed(2)}, ${row.pose.y.toFixed(2)}` : null;
  const poseTitle = row.pose ?
      `x=${row.pose.x.toFixed(3)} m, y=${row.pose.y.toFixed(3)} m` +
          (row.pose.yawDeg === null ? '' : `, yaw=${row.pose.yawDeg.toFixed(1)}°`) :
      undefined;
  return <>
    <tr className={'clickable' + (open ? ' open' : '')} onClick={onToggle}>
      <td>
        <span className="vision-cam-name">{row.name}</span>
      </td>
      <td>{health}</td>
      <td className="right" title={poseTitle}>
        <Cell value={poseText}>{poseText}</Cell>
      </td>
      <td className="right" title={row.fpsEstimated ? 'Observed from sample_time_ns transitions' : undefined}>
        <Cell value={row.fps}>{fmt(row.fps, 1)}</Cell>
      </td>
      {showPerCamStatusCols &&
        <td className="right"><Cell value={row.latencyMs}>{fmt(row.latencyMs, 1)}</Cell></td>}
      <td className="right"><Cell value={row.visibleTags}>{row.visibleTags === null ? null : integer(row.visibleTags)}</Cell></td>
      <td className="right"><Cell value={row.validRate}>{fmt(row.validRate === null ? null : row.validRate * 100, 0, '%')}</Cell></td>
      {showPerCamStatusCols &&
        <td className="right"><Cell value={row.droppedDelta}>{row.droppedDelta === null ? null : integer(row.droppedDelta)}</Cell></td>}
      <td className="right">{std}</td>
      <td className="right"><Cell value={row.disagreement}>{fmt(row.disagreement, 3)}</Cell></td>
    </tr>
    {open && spark &&
     <tr className="detail">
       <td colSpan={columnCount}>
         <div className="vision-detail-meta">
           <code>/{row.statePrefix}</code>
           {row.pose &&
             <span>
               pose {row.pose.x.toFixed(3)}, {row.pose.y.toFixed(3)} m
               {row.pose.yawDeg !== null ? ` · yaw ${row.pose.yawDeg.toFixed(1)}°` : ''}
             </span>}
         </div>
         <div className="spark-row">
           {spark.hasPerCamStatus && <>
             <span className="spark">
               <b>fps</b>
               <Sparkline values={spark.fps}/>
             </span>
             <span className="spark">
               <b>latency (ms)</b>
               <Sparkline values={spark.latencyMs} stroke="#ffbd69"/>
             </span>
           </>}
           <span className="spark">
             <b>visible tags</b>
             <Sparkline values={spark.tags} stroke="#b59bff"/>
           </span>
           <span className="spark">
             <b>valid (0/1)</b>
             <Sparkline values={spark.valid}/>
           </span>
         </div>
       </td>
     </tr>}
  </>;
}

export const visionPanel: PanelDefinition<VisionConfig> = {
  id: 'vision',
  title: 'Vision',
  category: 'Robot',
  description: 'Camera health, frame stats and estimator agreement.',
  defaultConfig,
  parseConfig,
  component: VisionPanel,
  recorded: true
};
