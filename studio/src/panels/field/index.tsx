// The field panel: an SVG top-down view of the field with the chassis
// (estimate) pose, a trail of recent estimated poses, and -- when sim truth is
// present -- a ghost of the ground-truth pose and the estimate error readout.
// Layered on top: per-camera latest valid observations with their uncertainty
// ellipses, and the estimator's velocity vector. Everything optional is a
// layer with a persisted toggle; the view follows the robot or shows the whole
// view, with wheel/drag pan-zoom and a reset button. A pose whose frame is no
// longer current (telemetry stopped) stays on screen dimmed and marked STALE,
// without its velocity arrow.
//
// Data is read only through the hooks: the estimate pose/velocity come from the
// pose estimator (discovered by shape), the truth from `sim/state/pose/*`, and
// cameras from `discoverCameras`. Nothing here names a robot or a game.
//
// The field's outline is the session manifest's `field` (robot.toml's
// [field], REQ-DEV-51), live and from a recording; with none the panel draws
// no outline, only the metric grid and the origin's axes, and its whole view
// fits the poses and trails shown.

import {useEffect, useId, useMemo, useRef, useState} from 'react';
import type {ChangeEvent, PointerEvent as RPointerEvent} from 'react';

import {type Pose, simTruthPose} from '../../core';
import {
  discoverArbitraryPoses,
  parsePoseOverlays,
  type PoseOverlayConfig,
} from '../../data/arbitrary_poses';
import {
  activeRoutineFromOverlay,
  type AutoTrajectoryPoint,
  computeStartPoseDelta,
  flipPoseForAlliance,
  flipTrajectoryForAlliance,
  flipWaypointsForAlliance,
  isRedAlliance,
  resolveAutoField,
  type RobotFootprint,
  useAutoOverlay,
} from '../../data/auto_overlay';
import {discoverCameras, discoverEstimate} from '../../data/discovery';
import {
  useActions,
  useBridgeHttpUrl,
  useChannelStale,
  useChannelValue,
  useChassis,
  useDictionary,
  useManifest,
  usePlayback,
  useRecorded,
  useRobotStatus,
  useSimScene,
  useSnapshot,
  useSource,
  useSourceVersion
} from '../../data/hooks';
import {number} from '../../ui/formatters';
import {FreshnessNotice} from '../../ui/FreshnessNotice';
import {usePopover} from '../../ui/usePopover';
import type {PanelDefinition, PanelProps} from '../types';
import {
  PX_PER_M,
  clamp,
  fieldPx,
  followViewport,
  stalenessFade,
  toPx,
  toPy,
  uncertaintyEllipse,
  wholeFieldViewport,
  zoomViewport,
  type PointM,
  type Viewport
} from './geometry';
import {
  collectPoseTrailChannels,
  FieldPoseLegendItems,
  FieldPoseMenuSection,
  FieldPoseSvgLayer,
  poseOverlayPoints,
  resolvePoseOverlays,
} from './pose_overlays';
import {placeStopLabels, routeStops} from './route_stops';
import {fieldShapes} from './shapes';
import './field.css';

export type FieldLayers = {
  field: boolean;
  trail: boolean;
  truth: boolean;
  cameras: boolean;
  velocity: boolean;
  autoPath: boolean;
};
export type FieldConfig = {
  layers: FieldLayers;
  trailSeconds: number;
  follow: boolean;
  poses: PoseOverlayConfig[];
};

const EMPTY_POSE_OVERLAYS: readonly PoseOverlayConfig[] = [];

const defaultConfig: FieldConfig = {
  layers: {field: true, trail: true, truth: true, cameras: true, velocity: true, autoPath: true},
  trailSeconds: 5,
  follow: false,
  poses: []
};

const LAYERS: readonly (readonly [keyof FieldLayers, string])[] = [
  ['field', 'Field structures'],
  ['autoPath', 'Auto path'],
  ['trail', 'Trail'],
  ['truth', 'Sim truth'],
  ['cameras', 'Cameras'],
  ['velocity', 'Velocity']
];

const asBool = (v: unknown, d: boolean) => (typeof v === 'boolean' ? v : d);
const asNumber = (v: unknown, d: number) =>
    typeof v === 'number' && Number.isFinite(v) ? v : d;

function parseConfig(raw: unknown): FieldConfig {
  const obj = raw && typeof raw === 'object' && !Array.isArray(raw) ?
      raw as Record<string, unknown> :
      {};
  const layersRaw = obj.layers && typeof obj.layers === 'object' &&
          !Array.isArray(obj.layers) ?
      obj.layers as Record<string, unknown> :
      {};
  return {
    layers: {
      field: asBool(layersRaw.field, defaultConfig.layers.field),
      trail: asBool(layersRaw.trail, defaultConfig.layers.trail),
      truth: asBool(layersRaw.truth, defaultConfig.layers.truth),
      cameras: asBool(layersRaw.cameras, defaultConfig.layers.cameras),
      velocity: asBool(layersRaw.velocity, defaultConfig.layers.velocity),
      autoPath: asBool(layersRaw.autoPath, defaultConfig.layers.autoPath)
    },
    trailSeconds: Math.min(3600, Math.max(0.5, asNumber(obj.trailSeconds, defaultConfig.trailSeconds))),
    follow: asBool(obj.follow, defaultConfig.follow),
    poses: parsePoseOverlays(obj.poses)
  };
}

const colors = {
  estimate: '#48e1cf',
  truth: '#ffbd69',
  velocity: '#ffbd69',
  autoPath: '#b59bff',
  autoEvent: '#ffbd69',
  autoStartOk: '#7ad493',
  autoStartWarn: '#ffbd69',
  autoStartBad: '#ff778b'
};

const AUTO_CHEVRON_SPACING_M = 1.2;
const AUTO_CHEVRON_MAX_COUNT = 18;
const AUTO_CHEVRON_MIN_SEG_M = 1e-4;
const AUTO_CHEVRON_EDGE_MARGIN_M = 0.35;

// Fallback SVG robot dimensions when GET /api/auto omits robot_footprint:
// 40 px along local +X (front-to-back length) x 34 px along local +Y (width).
const DEFAULT_ROBOT_LENGTH_PX = 40;
const DEFAULT_ROBOT_WIDTH_PX = 34;
const ROBOT_ARROW_EXT_PX = 10;
const ROBOT_ARROW_BARB_LEN_PX = 8;
const ROBOT_ARROW_BARB_HALF_WIDTH_PX = 5;
const GHOST_ARROW_BARB_LEN_PX = 7;
const GHOST_ARROW_BARB_HALF_WIDTH_PX = 4.5;

export function robotFootprintPx(
    footprint: RobotFootprint|null|undefined): {
  lengthPx: number;
  widthPx: number;
  arrowTipPx: number;
} {
  const valid = Boolean(
      footprint &&
      Number.isFinite(footprint.length_m) && footprint.length_m > 0 &&
      Number.isFinite(footprint.width_m) && footprint.width_m > 0);
  const lengthPx = valid ? footprint!.length_m * PX_PER_M : DEFAULT_ROBOT_LENGTH_PX;
  const widthPx = valid ? footprint!.width_m * PX_PER_M : DEFAULT_ROBOT_WIDTH_PX;
  return {
    lengthPx,
    widthPx,
    arrowTipPx: lengthPx * 0.5 + ROBOT_ARROW_EXT_PX
  };
}

type PathChevron = {x: number; y: number; angleRad: number};

export function samplePathChevrons(
    points: readonly AutoTrajectoryPoint[],
    spacingM = AUTO_CHEVRON_SPACING_M): PathChevron[] {
  if (points.length < 2 || !Number.isFinite(spacingM) || spacingM <= 0) return [];
  let totalLen = 0;
  for (let i = 1; i < points.length; i++) {
    totalLen += Math.hypot(
        points[i].x_m - points[i - 1].x_m,
        points[i].y_m - points[i - 1].y_m);
  }
  if (totalLen < AUTO_CHEVRON_EDGE_MARGIN_M * 2) return [];
  const stepM = Math.max(spacingM, totalLen / (AUTO_CHEVRON_MAX_COUNT + 1));
  const out: PathChevron[] = [];
  let nextTarget = Math.max(AUTO_CHEVRON_EDGE_MARGIN_M, stepM * 0.5);
  let accum = 0;
  for (let i = 1; i < points.length && out.length < AUTO_CHEVRON_MAX_COUNT; i++) {
    const a = points[i - 1];
    const b = points[i];
    const dx = b.x_m - a.x_m;
    const dy = b.y_m - a.y_m;
    const segLen = Math.hypot(dx, dy);
    if (segLen < AUTO_CHEVRON_MIN_SEG_M) continue;
    const angleRad = Math.atan2(dy, dx);
    while (nextTarget <= accum + segLen &&
           nextTarget <= totalLen - AUTO_CHEVRON_EDGE_MARGIN_M &&
           out.length < AUTO_CHEVRON_MAX_COUNT) {
      const frac = (nextTarget - accum) / segLen;
      out.push({
        x: a.x_m + dx * frac,
        y: a.y_m + dy * frac,
        angleRad
      });
      nextTarget += stepM;
    }
    accum += segLen;
  }
  return out;
}

// PoseEstimate publishes velocity.{vx_mps, vy_mps} in robot-body frame
// (+x forward, +y left); rotate by chassis yaw (CCW from field +X) into
// WPILib NWU field frame before plotting on the field canvas.
export function bodyVelocityToField(
    vxMps: number, vyMps: number, yawRad: number): PointM|null {
  if (!Number.isFinite(vxMps) || !Number.isFinite(vyMps) || !Number.isFinite(yawRad)) {
    return null;
  }
  const cosYaw = Math.cos(yawRad);
  const sinYaw = Math.sin(yawRad);
  return {
    x: cosYaw * vxMps - sinYaw * vyMps,
    y: sinYaw * vxMps + cosYaw * vyMps
  };
}

// Distinct hues for up to eight cameras, assigned by discovery order (which is
// alphabetical, so the mapping is stable across renders).
const cameraPalette =
    ['#7aa2ff', '#a78bfa', '#4ade80', '#f472b6', '#fbbf24', '#22d3ee', '#fb7185', '#a3e635'];

// Zoom limits as a fraction of the whole view's width.
const MIN_ZOOM = 0.06;
const MAX_ZOOM = 2.5;

type TrailPoint = PointM & {tNs: string};
type CameraObs = {
  name: string; color: string; x: number; y: number; yaw: number|null;
  ellipse: {rx: number; ry: number}|null; alpha: number;
};

// The current viewBox in SVG user units. It is `manualView` when the user has
// panned/zoomed, else the follow window (4 m around the robot) or whole field.
function FieldPanel({config, setConfig}: PanelProps<FieldConfig>) {
  const snapshot = useSnapshot();
  const dictionary = useDictionary();
  const playback = usePlayback();
  const source = useSource();
  const sourceVersion = useSourceVersion();
  const actions = useActions();
  const recorded = useRecorded();
  const bridgeHttpUrl = useBridgeHttpUrl();
  const robotStatus = useRobotStatus();
  const {manifest} = useManifest();
  const {snapshot: autoOverlay} = useAutoOverlay(recorded ? null : bridgeHttpUrl);
  const field = manifest?.field ?? null;
  const {scene} = useSimScene();
  const shapes = useMemo(() => fieldShapes(scene?.field), [scene]);
  const menuId = useId();
  const menu = usePopover();
  const fieldSize = fieldPx(field);
  // In LIVE_STREAMING, store.cursor (reflected by snapshot.timestamp_ns)
  // advances at telemetry rate ahead of the 30 Hz playback.cursor_ns.
  // Align pose, trails, and camera observations to the same cursor so the
  // robot marker never detaches ahead of its trail or snaps back at 30 Hz.
  const cursorNs = useMemo(() => {
    if (playback.mode === 'LIVE_STREAMING' && snapshot) {
      if (!playback.cursor_ns) return snapshot.timestamp_ns;
      try {
        return BigInt(snapshot.timestamp_ns) >= BigInt(playback.cursor_ns) ?
            snapshot.timestamp_ns :
            playback.cursor_ns;
      } catch {
        return snapshot.timestamp_ns;
      }
    }
    return playback.cursor_ns;
  }, [playback.mode, playback.cursor_ns, snapshot]);

  const present = useMemo(() => new Set(dictionary.map(c => c.name)), [dictionary]);
  const poseTopic = recorded?.bounds.pose_topic;
  const estimate = useMemo(
      () => discoverEstimate(dictionary, poseTopic), [dictionary, poseTopic]);
  const cameras = useMemo(() => discoverCameras(dictionary), [dictionary]);
  const overlays = config.poses ?? EMPTY_POSE_OVERLAYS;
  const discoveredPoses = useMemo(
      () => discoverArbitraryPoses(dictionary), [dictionary]);
  const discoveredPoseMap = useMemo(
      () => new Map(discoveredPoses.map(pose => [pose.id, pose])),
      [discoveredPoses]);
  const poseTrailChannels = useMemo(
      () => collectPoseTrailChannels(overlays, discoveredPoseMap, present),
      [overlays, discoveredPoseMap, present]);
  const poseTrailSeries = useMemo(
      () => poseTrailChannels.length > 0 ?
          source.series(poseTrailChannels, {seconds: config.trailSeconds}, cursorNs) :
          null,
      [source, sourceVersion, poseTrailChannels, config.trailSeconds, cursorNs]);

  const trailChannels = useMemo(
      () => estimate ?
          [estimate.x, estimate.y, estimate.yaw].filter(name => present.has(name)) :
          [],
      [estimate, present]);
  const trailSeries = useMemo(
      () => source.series(trailChannels, {seconds: config.trailSeconds}, cursorNs),
      [source, sourceVersion, trailChannels, config.trailSeconds, cursorNs]);

  const truthChannels = useMemo(
      () => ['sim/state/pose/x_m', 'sim/state/pose/y_m', 'sim/state/pose/yaw_rad']
          .filter(name => present.has(name)),
      [present]);
  const truthSeries = useMemo(
      () => source.series(truthChannels, {seconds: config.trailSeconds}, cursorNs),
      [source, sourceVersion, truthChannels, config.trailSeconds, cursorNs]);

  const cameraChannels = useMemo(
      () => cameras.flatMap(cam => [
        `${cam.name}/state/pose/x_m`, `${cam.name}/state/pose/y_m`,
        `${cam.name}/state/pose/yaw_rad`, `${cam.name}/state/x_std_m`,
        `${cam.name}/state/y_std_m`, `${cam.name}/state/valid`,
        `${cam.name}/state/sample_time_ns`
      ]).filter(name => present.has(name)),
      [cameras, present]);
  const cameraWindow = Math.max(2, config.trailSeconds);
  const cameraSeries = useMemo(
      () => source.series(cameraChannels, {seconds: cameraWindow}, cursorNs),
      [source, sourceVersion, cameraChannels, cameraWindow, cursorNs]);

  const velocityVx = useChannelValue(estimate?.vx ?? '');
  const velocityVy = useChannelValue(estimate?.vy ?? '');

  // The estimate pose, and whether it is current by the reading clock.
  const reading = useChassis();
  const truth = simTruthPose(snapshot);
  // The packet's own pose is only filled when robot.toml names a pose topic.
  // Without one, draw the estimate Studio found itself, and only while its
  // owner calls it valid and, where it says so, localized on the field.
  const estimateX = useChannelValue(estimate?.x ?? '');
  const estimateY = useChannelValue(estimate?.y ?? '');
  const estimateYaw = useChannelValue(estimate?.yaw ?? '');
  const estimateValid = useChannelValue(estimate?.valid ?? '');
  const estimateLocalized = useChannelValue(
      estimate ? estimate.valid.replace(/valid$/, 'localized') : '');
  const estimateStale = useChannelStale(estimate?.x ?? '');
  const found = !reading && estimateValid === 1 && estimateLocalized !== 0 &&
      Number.isFinite(estimateX) && Number.isFinite(estimateY) && Number.isFinite(estimateYaw) ?
      {x: estimateX!, y: estimateY!, yaw: estimateYaw!} : null;
  const chassis = reading?.pose ?? found;
  const stale = reading?.stale ?? (found !== null && estimateStale);
  const robotM = chassis ? {x: chassis.x, y: chassis.y} : null;
  const chassisPose = useMemo<Pose|null>(
      () => chassis && Number.isFinite(chassis.x) &&
              Number.isFinite(chassis.y) && Number.isFinite(chassis.yaw) ?
          {x: chassis.x, y: chassis.y, z: 0, roll: 0, pitch: 0, yaw: chassis.yaw} :
          null,
      [chassis]);
  const renderedPoses = useMemo(
      () => resolvePoseOverlays(
          overlays, discoveredPoseMap, snapshot, chassisPose, poseTrailSeries),
      [overlays, discoveredPoseMap, snapshot, chassisPose, poseTrailSeries]);
  const estimateOwner = estimate ? estimate.x.slice(0, estimate.x.indexOf('/') + 1) : '';

  const trailPoints = useMemo<TrailPoint[]>(() => {
    if (!estimate) return [];
    const xs = trailSeries.values[estimate.x];
    const ys = trailSeries.values[estimate.y];
    if (!xs || !ys) return [];
    const t0 = BigInt(trailSeries.t0_ns);
    const out: TrailPoint[] = [];
    for (let i = 0; i < xs.length; i++) {
      if (Number.isFinite(xs[i]) && Number.isFinite(ys[i])) {
        out.push({
          x: xs[i], y: ys[i],
          tNs: (t0 + BigInt(Math.round(trailSeries.times[i] * 1e9))).toString()
        });
      }
    }
    return out;
  }, [trailSeries, estimate]);

  const truthTrail = useMemo<PointM[]>(() => {
    const xs = truthSeries.values['sim/state/pose/x_m'];
    const ys = truthSeries.values['sim/state/pose/y_m'];
    if (!xs || !ys) return [];
    const out: PointM[] = [];
    for (let i = 0; i < xs.length; i++)
      if (Number.isFinite(xs[i]) && Number.isFinite(ys[i]))
        out.push({x: xs[i], y: ys[i]});
    return out;
  }, [truthSeries]);

  const cameraObs = useMemo<CameraObs[]>(() => {
    if (!cameras.length || !cursorNs) return [];
    const out: CameraObs[] = [];
    cameras.forEach((cam, i) => {
      // A per-camera series-column lookup, not a name formatter: it returns
      // the column for a camera's state leaf (kept distinct from channelLeaf).
      const column = (name: string) => cameraSeries.values[`${cam.name}/state/${name}`];
      const px = column('pose/x_m'), py = column('pose/y_m'), yaw = column('pose/yaw_rad');
      const xs = column('x_std_m'), ys = column('y_std_m');
      const valid = column('valid'), sampleNs = column('sample_time_ns');
      if (!px || !py || !valid) return;
      // Latest valid observation; older ones are at least as stale.
      for (let j = Math.min(px.length, py.length, valid.length) - 1; j >= 0; j--) {
        if (valid[j] !== 1) continue;
        if (!Number.isFinite(px[j]) || !Number.isFinite(py[j])) continue;
        const nowNs = Number(cursorNs);
        const t = sampleNs && Number.isFinite(sampleNs[j]) ? sampleNs[j] : nowNs;
        const alpha = stalenessFade(t, cursorNs);
        if (alpha <= 0) break;
        const ellipse = Number.isFinite(xs?.[j]) && Number.isFinite(ys?.[j]) ?
            uncertaintyEllipse(xs[j], ys[j]) : null;
        out.push({
          name: cam.name, color: cameraPalette[i % cameraPalette.length],
          x: px[j], y: py[j], yaw: Number.isFinite(yaw?.[j]) ? yaw[j] : null,
          ellipse, alpha
        });
        break;
      }
    });
    return out;
  }, [cameras, cameraSeries, cursorNs]);

  const velocity =
      estimate?.vx && estimate.vy && chassis &&
              velocityVx !== undefined && velocityVy !== undefined ?
          bodyVelocityToField(velocityVx, velocityVy, chassis.yaw) :
          null;

  const positionError = useChannelValue('derived/pose_error_m');
  const headingError = useChannelValue('derived/heading_error_deg');

  const mismatchAlertChannel = useMemo(
      () => dictionary.find(
          c => /^[^/]+\/status\/alert_warning_start_pose_mismatch$/.test(c.name))?.name ?? '',
      [dictionary]);
  const mismatchAlertRaw = useChannelValue(mismatchAlertChannel);
  const mismatchAlertActive = mismatchAlertRaw !== undefined &&
      Number.isFinite(mismatchAlertRaw) && mismatchAlertRaw !== 0;

  const autoRoutine = useMemo(
      () => activeRoutineFromOverlay(autoOverlay), [autoOverlay]);
  const allianceRed = isRedAlliance(robotStatus.ds.alliance);
  const autoField = useMemo(
      () => resolveAutoField(autoOverlay.data?.field ?? null, field),
      [autoOverlay.data?.field, field]);

  const autoStartPose = useMemo(
      () => autoRoutine?.start_pose ?
          flipPoseForAlliance(autoRoutine.start_pose, allianceRed, autoField) :
          null,
      [autoRoutine, allianceRed, autoField]);

  const autoTrajectory = useMemo(
      () => autoRoutine ?
          flipTrajectoryForAlliance(autoRoutine.trajectory, allianceRed, autoField) :
          [],
      [autoRoutine, allianceRed, autoField]);

  const autoWaypoints = useMemo(
      () => autoRoutine ?
          flipWaypointsForAlliance(autoRoutine.waypoints, allianceRed, autoField) :
          [],
      [autoRoutine, allianceRed, autoField]);
  const autoStops = useMemo(() => routeStops(autoWaypoints), [autoWaypoints]);
  const autoStopLabels = useMemo(
      () => placeStopLabels(
          autoStops.map(stop => ({...stop, x: toPx(stop.x_m), y: toPy(stop.y_m)}))),
      [autoStops]);

  const autoChevrons = useMemo(
      () => samplePathChevrons(autoTrajectory), [autoTrajectory]);

  const autoStartDelta = useMemo(() => {
    if (!autoRoutine || !autoStartPose) return null;
    return computeStartPoseDelta(
        chassis,
        autoStartPose,
        autoRoutine.start_pose_tolerance_m,
        autoRoutine.start_heading_tolerance_rad);
  }, [chassis, autoRoutine, autoStartPose]);

  const hasAutoOverlay = Boolean(
      autoRoutine &&
      (autoTrajectory.length > 1 || autoWaypoints.length > 0 || autoStartPose !== null));

  const autoStartColor = mismatchAlertActive ?
      colors.autoStartBad :
      autoStartDelta === null ?
      colors.autoPath :
      autoStartDelta.ok ?
      colors.autoStartOk :
      colors.autoStartWarn;

  // --- view transform (pan/zoom) -------------------------------------------

  const [manualView, setManualView] = useState<Viewport|null>(null);
  const svgRef = useRef<SVGSVGElement>(null);
  const dragRef = useRef<{px: number; py: number}|null>(null);
  // What the whole view fits when there is no field: the poses and trails
  // drawn with the layers as set.
  const shown: PointM[] = [
    ...(robotM ? [robotM] : []),
    ...(config.layers.trail ? trailPoints : []),
    ...(config.layers.truth && truth ? [truth, ...truthTrail] : []),
    ...(config.layers.cameras ? cameraObs : []),
    ...(config.layers.autoPath && hasAutoOverlay ? [
      ...(autoStartPose ? [{x: autoStartPose.x_m, y: autoStartPose.y_m}] : []),
      ...autoTrajectory.map(p => ({x: p.x_m, y: p.y_m})),
      ...autoWaypoints.map(w => ({x: w.x_m, y: w.y_m}))
    ] : []),
    ...poseOverlayPoints(renderedPoses)
  ];
  const wholeView = wholeFieldViewport(field, shown);
  const followRef = useRef({follow: config.follow, robot: robotM, field, whole: wholeView});
  followRef.current = {follow: config.follow, robot: robotM, field, whole: wholeView};

  const defaultView = () =>
      config.follow && robotM ? followViewport(robotM, field) : wholeView;
  const viewBox = manualView ?? defaultView();

  // The wheel handler must call preventDefault to stop the page from scrolling,
  // so it attaches natively (React registers wheel as passive). It reads the
  // current follow/robot from a ref so the once-attached listener never closes
  // over a stale render.
  useEffect(() => {
    const el = svgRef.current;
    if (!el) return;
    const onWheel = (e: WheelEvent) => {
      e.preventDefault();
      const pt = clientToUser(el, e.clientX, e.clientY);
      const factor = Math.exp(-e.deltaY * 0.0015);
      setManualView(prev => {
        const {follow, robot, field, whole} = followRef.current;
        const base = prev ??
            (follow && robot ? followViewport(robot, field) : whole);
        const scale = base.width / whole.width;
        const next = clamp(scale * factor, MIN_ZOOM, MAX_ZOOM);
        return zoomViewport(base, next / scale, pt.x, pt.y);
      });
    };
    el.addEventListener('wheel', onWheel, {passive: false});
    return () => el.removeEventListener('wheel', onWheel);
  }, []);

  const onPointerDown = (e: RPointerEvent<SVGSVGElement>) => {
    if (e.button !== 0) return;
    e.currentTarget.setPointerCapture(e.pointerId);
    const pt = clientToUser(e.currentTarget, e.clientX, e.clientY);
    dragRef.current = {px: pt.x, py: pt.y};
  };
  const onPointerMove = (e: RPointerEvent<SVGSVGElement>) => {
    const d = dragRef.current;
    if (!d) return;
    const pt = clientToUser(e.currentTarget, e.clientX, e.clientY);
    setManualView(v => {
      const base = v ?? defaultView();
      return {
        x: base.x + (d.px - pt.x), y: base.y + (d.py - pt.y),
        width: base.width, height: base.height
      };
    });
  };
  const endDrag = () => {
    dragRef.current = null;
  };

  const seek = (tNs: string) => actions.seek(tNs);
  const setLayer = (key: keyof FieldLayers) =>
      (e: ChangeEvent<HTMLInputElement>) =>
          setConfig({...config, layers: {...config.layers, [key]: e.target.checked}});
  const setFollow = (e: ChangeEvent<HTMLInputElement>) => {
    if (e.target.checked) setManualView(null);
    setConfig({...config, follow: e.target.checked});
  };
  const setTrailSeconds = (e: ChangeEvent<HTMLInputElement>) => {
    const v = Number(e.target.value);
    if (Number.isFinite(v))
      setConfig({...config, trailSeconds: Math.min(3600, Math.max(0.5, v))});
  };
  const setPoses = (poses: PoseOverlayConfig[]) => setConfig({...config, poses});

  const point = (p: PointM) => `${toPx(p.x)},${toPy(p.y)}`;

  // Local SVG +X aligns with robot forward (length_m) and local +Y aligns with
  // robot left/right (width_m); falls back to 40 x 34 px when absent.
  const {
    lengthPx: robotLenPx,
    widthPx: robotWidPx,
    arrowTipPx: robotArrowTipPx
  } = robotFootprintPx(autoOverlay.data?.robot_footprint);
  const robotHalfLenPx = robotLenPx * 0.5;
  const robotHalfWidPx = robotWidPx * 0.5;
  const robotArrowBarbBasePx = robotArrowTipPx - ROBOT_ARROW_BARB_LEN_PX;
  const ghostArrowBarbBasePx = robotArrowTipPx - GHOST_ARROW_BARB_LEN_PX;

  const robot = (p: PointM, color: string, name: string, yaw = 0,
                 ghost = false, dim = false) => (
      <g key={name} opacity={ghost ? .55 : dim ? .35 : 1}
         strokeDasharray={ghost ? '5 4' : undefined}
         transform={`translate(${toPx(p.x)} ${toPy(p.y)}) rotate(${
             -yaw * 180 / Math.PI})`}>
        <rect x={-robotHalfLenPx} y={-robotHalfWidPx}
              width={robotLenPx} height={robotWidPx} rx="3"
              fill={ghost ? 'none' : color + '22'} stroke={color} strokeWidth="2"/>
        <path d={`M 0 0 H ${robotArrowTipPx} M ${robotArrowBarbBasePx} ${-ROBOT_ARROW_BARB_HALF_WIDTH_PX} L ${robotArrowTipPx} 0 L ${robotArrowBarbBasePx} ${ROBOT_ARROW_BARB_HALF_WIDTH_PX}`}
              fill="none" stroke={color} strokeWidth="2"/>
      </g>);

  const viewBoxStr = `${viewBox.x} ${viewBox.y} ${viewBox.width} ${viewBox.height}`;

  return <>
    <div className="field-controls" ref={menu.rootRef} onKeyDown={menu.onKeyDown}>
      <button ref={menu.buttonRef} type="button" aria-expanded={menu.open}
              aria-controls={menuId} onClick={menu.toggle}>
        Show…
      </button>
      <label>
        <input type="checkbox" checked={config.follow} onChange={setFollow}/>
        Follow robot
      </label>
      <button type="button" onClick={() => setManualView(null)}>Reset view</button>
      <div id={menuId} className="field-menu" role="group" aria-label="Field layers"
           hidden={!menu.open}>
        {LAYERS.map(([key, label]) => (
          <label key={key}>
            <input type="checkbox" checked={config.layers[key]} onChange={setLayer(key)}/>
            {label}
          </label>
        ))}
        <label className="field-trail-seconds">
          Trail length
          <input type="number" min="0.5" max="3600" step="0.5" value={config.trailSeconds}
                 onChange={setTrailSeconds}/>
          s
        </label>
        <FieldPoseMenuSection
            overlays={overlays}
            discoveredPoses={discoveredPoses}
            discoveredById={discoveredPoseMap}
            snapshot={snapshot}
            chassisPose={chassisPose}
            onChange={setPoses}/>
      </div>
    </div>
    <div className="legend field-legend">
      {chassis && <span><i style={{background: colors.estimate}}/>Estimate</span>}
      {config.layers.trail && trailPoints.length > 1 && <span><i style={{
        width: 10, height: 2, borderRadius: 0, background: colors.estimate,
        opacity: .6
      }}/>Trail</span>}
      {config.layers.truth && truth && <span><i style={{
        width: 12, height: 8, borderRadius: 0,
        border: `1px dashed ${colors.truth}`, opacity: .6
      }}/>Sim truth</span>}
      {config.layers.velocity && velocity && <span><i style={{
        width: 10, height: 2, borderRadius: 0, background: colors.velocity
      }}/>Velocity</span>}
      {config.layers.autoPath && hasAutoOverlay && autoRoutine && <>
        <span><i style={{
          width: 12, height: 2, borderRadius: 0, background: colors.autoPath
        }}/>Auto: {autoRoutine.name}</span>
        {autoStartPose && <span><i style={{
          width: 8, height: 8, borderRadius: '50%',
          border: `1.5px dashed ${autoStartColor}`, background: 'transparent'
        }}/>Start tol</span>}
      </>}
      {config.layers.cameras && cameraObs.map(obs => (
        <span key={obs.name}><i style={{background: obs.color}}/>{obs.name}</span>
      ))}
      <FieldPoseLegendItems rendered={renderedPoses}/>
    </div>
    <div className="field-stage">
      {(estimateOwner || (snapshot && !chassis)) &&
       <div className="field-notice-overlay">
         {estimateOwner && <FreshnessNotice prefix={estimateOwner}/>}
         {snapshot && !chassis &&
          <div className="empty-state" role="status">
            Awaiting pose — mechanism data only. The field view waits for a valid pose.
          </div>}
       </div>}
      <svg ref={svgRef} className="field" viewBox={viewBoxStr}
           onPointerDown={onPointerDown} onPointerMove={onPointerMove}
           onPointerUp={endDrag} onPointerLeave={endDrag}
           aria-label="Field, origin at the centre, X right toward the blue wall and Y up">
      <defs>
        <pattern id="grid" width="50" height="50" patternUnits="userSpaceOnUse">
          <path d="M 50 0 H 0 V 50" fill="none" stroke="#2a2c2f"
                strokeWidth=".6"/>
        </pattern>
        <marker id="velocity-arrow" viewBox="0 0 10 10" refX="9" refY="5"
                markerWidth="6" markerHeight="6" orient="auto-start-reverse">
          <path d="M 0 0 L 10 5 L 0 10 z" fill={colors.velocity}/>
        </marker>
      </defs>
      {fieldSize ? <>
        <rect className="field-outline" x={-fieldSize.width / 2}
              y={-fieldSize.height / 2} width={fieldSize.width}
              height={fieldSize.height} rx="4" fill="#151617" stroke="#6b6e71"/>
        <rect className="field-grid" x={-fieldSize.width / 2}
              y={-fieldSize.height / 2} width={fieldSize.width}
              height={fieldSize.height} fill="url(#grid)"/>
        <path d={`M 0 ${-fieldSize.height / 2} V ${fieldSize.height / 2}`}
              stroke="#7c8998" strokeDasharray="5 9"/>
      </> :
       <rect className="field-grid" x={viewBox.x} y={viewBox.y}
             width={viewBox.width} height={viewBox.height} fill="url(#grid)"/>}
      {config.layers.field && shapes.length > 0 &&
       <g className="field-structures" aria-hidden="true">
         {shapes.map(shape => (
           <polygon key={shape.name} points={shape.points.map(point).join(' ')}
                    fill={shape.fill} stroke={shape.stroke}/>
         ))}
       </g>}
      {config.layers.autoPath && hasAutoOverlay && autoRoutine && (
        <g className="field-auto-overlay" aria-label={`Planned trajectory for ${autoRoutine.name}`}>
          {autoTrajectory.length > 1 && (
            <polyline
                className="field-auto-path"
                points={autoTrajectory.map(p => `${toPx(p.x_m)},${toPy(p.y_m)}`).join(' ')}
                fill="none"
                stroke={colors.autoPath}
                strokeWidth="2.5"
                strokeOpacity="0.82"
                strokeLinecap="round"
                strokeLinejoin="round"/>
          )}
          {autoChevrons.map((ch, idx) => (
            <path
                key={`chev-${idx}`}
                className="field-auto-chevron"
                d="M -4.5 -3 L 3 0 L -4.5 3"
                fill="none"
                stroke={colors.autoPath}
                strokeWidth="1.8"
                strokeLinecap="round"
                strokeLinejoin="round"
                strokeOpacity="0.85"
                transform={`translate(${toPx(ch.x)} ${toPy(ch.y)}) rotate(${-ch.angleRad * 180 / Math.PI})`}/>
          ))}
          {autoStartPose && (
            <g className="field-auto-start"
               data-start-ok={autoStartDelta ? String(autoStartDelta.ok && !mismatchAlertActive) : 'unknown'}>
              <circle
                  className="field-auto-tolerance-ring"
                  cx={toPx(autoStartPose.x_m)}
                  cy={toPy(autoStartPose.y_m)}
                  r={autoRoutine.start_pose_tolerance_m * PX_PER_M}
                  fill={autoStartColor + '18'}
                  stroke={autoStartColor}
                  strokeWidth="1.5"
                  strokeDasharray="5 4"/>
              <g className="field-auto-start-ghost"
                 opacity="0.72"
                 strokeDasharray="4 3"
                 transform={`translate(${toPx(autoStartPose.x_m)} ${toPy(autoStartPose.y_m)}) rotate(${
                     -autoStartPose.yaw_rad * 180 / Math.PI})`}>
                <rect x={-robotHalfLenPx} y={-robotHalfWidPx}
                      width={robotLenPx} height={robotWidPx} rx="3"
                      fill={autoStartColor + '16'} stroke={autoStartColor} strokeWidth="1.8"/>
                <path d={`M 0 0 H ${robotArrowTipPx} M ${ghostArrowBarbBasePx} ${-GHOST_ARROW_BARB_HALF_WIDTH_PX} L ${robotArrowTipPx} 0 L ${ghostArrowBarbBasePx} ${GHOST_ARROW_BARB_HALF_WIDTH_PX}`}
                      fill="none" stroke={autoStartColor} strokeWidth="1.8"/>
              </g>
            </g>
          )}
          {autoStops.map((stop, i) => {
            const wx = toPx(stop.x_m);
            const wy = toPy(stop.y_m);
            const isStart = stop.kind === 'start';
            const fill = isStart ? autoStartColor :
                stop.kind === 'event' ? colors.autoEvent : colors.autoPath;
            const label = autoStopLabels[i];
            return (
              <g key={`stop-${stop.x_m}-${stop.y_m}`}
                 className={`field-auto-wp kind-${stop.kind}`}>
                <title>{[isStart ? 'Start' : '', ...stop.names].filter(Boolean).join('\n')}</title>
                {(!isStart || !autoStartPose) &&
                  <circle cx={wx} cy={wy} r="5" fill={fill} stroke="#111213" strokeWidth="1.5"/>}
                <text className="field-auto-label" x={label.x} y={label.y}
                      textAnchor="middle">
                  {label.text}
                </text>
              </g>
            );
          })}
        </g>
      )}
      {config.layers.truth && truth && <>
        <polyline points={truthTrail.map(point).join(' ')} fill="none"
                  stroke={colors.truth} strokeOpacity=".35" strokeWidth="2"
                  strokeDasharray="5 4"/>
        {robot(truth, colors.truth, 'sim-truth', truth.yaw, true)}
      </>}
      {config.layers.trail && trailPoints.length > 1 && <>
        <polyline points={trailPoints.map(point).join(' ')} fill="none"
                  stroke={colors.estimate} strokeOpacity=".55" strokeWidth="2"/>
        {trailPoints.map(p => (
          <circle key={p.tNs} cx={toPx(p.x)} cy={toPy(p.y)} r="6" fill="transparent"
                  className="field-seek" onPointerDown={e => e.stopPropagation()}
                  onClick={() => seek(p.tNs)} role="button" tabIndex={-1}
                  aria-label={`Seek to ${p.tNs}`}/>
        ))}
      </>}
      {config.layers.cameras && cameraObs.map(obs => {
        const cx = toPx(obs.x), cy = toPy(obs.y);
        return (
          <g key={obs.name} opacity={obs.alpha}>
            {obs.ellipse && <ellipse cx={cx} cy={cy}
                     rx={obs.ellipse.rx * PX_PER_M} ry={obs.ellipse.ry * PX_PER_M}
                     fill={obs.color + '1c'} stroke={obs.color} strokeWidth="1"
                     strokeOpacity=".55"/>}
            {obs.yaw !== null && <path
                  d={`M ${cx} ${cy} L ${cx + Math.cos(obs.yaw) * 11} ${cy - Math.sin(obs.yaw) * 11}`}
                  stroke={obs.color} strokeWidth="1.5"/>}
            <circle cx={cx} cy={cy} r="4" fill={obs.color} stroke="#151617"
                    strokeWidth="1"/>
          </g>
        );
      })}
      {chassis && robot(chassis, colors.estimate, 'chassis', chassis.yaw, false, stale)}
      {config.layers.velocity && chassis && !stale && velocity &&
       <line x1={toPx(chassis.x)} y1={toPy(chassis.y)}
             x2={toPx(chassis.x + velocity.x)}
             y2={toPy(chassis.y + velocity.y)} stroke={colors.velocity}
             strokeWidth="2" markerEnd="url(#velocity-arrow)"/>}
      <FieldPoseSvgLayer
          rendered={renderedPoses}
          footprint={{
            lengthPx: robotLenPx,
            widthPx: robotWidPx,
            arrowTipPx: robotArrowTipPx
          }}/>
      <g className="field-axes" transform={`translate(${toPx(0)} ${toPy(0)})`}>
        <path d="M 5 -5 H 60 M 5 -5 V -60" stroke="#d8e7ef" fill="none"/>
        <text x="66" y="-2" fill="#c2d1df" fontSize="11">+X</text>
        <text x="1" y="-68" fill="#c2d1df" fontSize="11">+Y</text>
      </g>
      </svg>
    </div>
    <div className="panel-footer field-footer">
      CENTER ORIGIN · +X TO BLUE
      {positionError !== undefined && headingError !== undefined && <span>
        Position error {number(positionError)} m · Heading error {
            number(headingError, 1)}°
      </span>}
      <span className={stale ? 'text-warn' : undefined}>{
          chassis ? `X ${number(chassis.x, 3)} m   Y ${
                  number(chassis.y, 3)} m   θ ${
                  number(chassis.yaw * 180 / Math.PI, 1)}°` :
              snapshot ? 'Awaiting pose' :
                         'Awaiting telemetry'}{stale && <em> · STALE</em>}</span>
    </div>
  </>;
}

// Convert a client (screen) point into SVG user coordinates. Browser-only: it
// is only reached from wheel/pointer handlers, never during server render.
function clientToUser(svg: SVGSVGElement, clientX: number, clientY: number):
    {x: number; y: number} {
  const pt = svg.createSVGPoint();
  pt.x = clientX;
  pt.y = clientY;
  const ctm = svg.getScreenCTM();
  if (!ctm) return {x: clientX, y: clientY};
  const inverse = ctm.inverse();
  const out = pt.matrixTransform(inverse);
  return {x: out.x, y: out.y};
}

export const fieldPanel: PanelDefinition<FieldConfig> = {
  id: 'field',
  title: 'Field',
  category: 'Spatial',
  description: 'Top-down field view: estimate, truth, cameras and velocity.',
  defaultConfig,
  parseConfig,
  component: FieldPanel,
  recorded: true
};
