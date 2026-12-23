// The swerve panel: the chassis seen from above, turned as the Field
// panel draws it (zero is to the right) inside a heading ring: to the pose
// estimate's heading, or to the gyro's yaw when there is no usable estimate. Each wheel is turned to its azimuth,
// an arc measuring it from robot forward, with its speed as an arrow; the
// chassis motion and turning they add up to are at the centre. Speeds of a
// drivetrain's modules are the measured rate of wheel travel; the drivetrain
// publishes no per-module setpoint, so none is drawn for them.

import {useMemo, useState, type ReactNode} from 'react';

import {channelFreshness, useThrottledLiveTick} from '../../data/hooks';
import {discoverEstimators} from '../../data/discovery';
import type {DataSource} from '../../data/source';
import {
  byCorner,
  CORNERS,
  discoverSwerve,
  recentRate,
  wrappedDegrees,
  type Corner,
  type CornerMap,
  type SwerveChassis,
  type SwerveDrive,
  type SwerveModule
} from '../../data/swerve';
import type {ChannelInfo, Series} from '../../data/types';
import {usePanelNavigation} from '../../layout/navigation';
import {ChannelReading, FreshnessNotice} from '../../ui/FreshnessNotice';
import {number} from '../../ui/formatters';
import {EmptyState} from '../../ui/primitives';
import type {PanelDefinition, PanelProps} from '../types';
import './swerve.css';

export type SwerveConfig = {corners: CornerMap; fullScaleMps: number};

const DEFAULT_FULL_SCALE_MPS = 5;
const FULL_SCALES_MPS = [1, 2, 3, 5, 7];
// A lone module reports rotor speed until its reduction is configured; a
// Kraken's free speed is about this.
const FULL_SCALE_RPS = 100;
const LIVE_UPDATE_INTERVAL_MS = 50;
const SPEED_WINDOW_S = 0.15;
const SPEED_POINTS = 64;  // a recording is decimated to at most this many

const defaultConfig: SwerveConfig = {corners: {}, fullScaleMps: DEFAULT_FULL_SCALE_MPS};

function parseConfig(raw: unknown): SwerveConfig {
  const obj = raw && typeof raw === 'object' && !Array.isArray(raw) ?
      raw as Record<string, unknown> : {};
  const corners: CornerMap = {};
  if (obj.corners && typeof obj.corners === 'object' && !Array.isArray(obj.corners))
    for (const [channel, corner] of Object.entries(obj.corners))
      if (CORNERS.includes(corner as Corner)) corners[channel] = corner as Corner;
  const scale = obj.fullScaleMps;
  return {
    corners,
    fullScaleMps: typeof scale === 'number' && FULL_SCALES_MPS.includes(scale) ?
        scale : DEFAULT_FULL_SCALE_MPS
  };
}

// The drawing is seen from above in its own units, robot forward up before the
// yaw turns it. Angles are CCW from forward and SVG turns clockwise, so every
// rotation is negated.
const VIEW = '-178 -178 356 356';
const LONE_VIEW = '-110 -110 220 220';
const FRAME_HALF = 112;
const WHEEL_AT = 82;
const WHEEL_SPOTS = [[-1, -1], [1, -1], [-1, 1], [1, 1]].map(([x, y]) =>
    [x * WHEEL_AT, y * WHEEL_AT] as const);  // in CORNERS order
const WHEEL_WIDTH = 24, WHEEL_LENGTH = 58;
const ARROW_LENGTH = 44;
const ARROW_HEAD = 13;
const RING_RADIUS = 100;
const HEADING_RADIUS = 164;  // clears the frame's corners at any yaw
const HEADING_TICKS_DEG = [0, 90, 180, 270];
const AZIMUTH_RADIUS = 42;   // clears the wheel's corners at any azimuth
const FIELD_ZERO_DEG = 90;   // the Field's zero heading, clockwise from up
const TURN_RADIUS = 58;
const TURN_FULL_SCALE_RAD_S = 2 * Math.PI;  // drawn as TURN_FULL_SWEEP_DEG
const TURN_FULL_SWEEP_DEG = 300;
const MIN_TURN_DEG = 3;  // shorter than this is not turning
const CORNER_TAGS = ['FL', 'FR', 'BL', 'BR'];  // in CORNERS order
const MIN_ARROW = 3;  // shorter than this is standing still

// `from` starts the arrow clear of what it belongs to, so a slow wheel's still shows.
function Arrow({deg, fraction, from, className}: {
  deg: number; fraction: number; from: number; className: string;
}) {
  const length = Math.min(1, Math.abs(fraction)) * ARROW_LENGTH;
  if (!(length >= MIN_ARROW)) return null;
  const head = Math.min(ARROW_HEAD, length);
  return <g className={className} transform={`rotate(${-(fraction < 0 ? deg + 180 : deg)})`}>
    <line y1={-from} y2={head - length - from}/>
    <path d={`M${-head * 0.6},${head - length - from}L0,${-length - from}L${head * 0.6},${
        head - length - from}Z`}/>
  </g>;
}

// The arc from forward (up) to `deg` CCW, about the origin.
function arcPath(radius: number, deg: number): string {
  const rad = deg * Math.PI / 180;
  return `M0,${-radius}A${radius},${radius} 0 ${Math.abs(deg) > 180 ? 1 : 0} ${
      deg > 0 ? 0 : 1} ${-radius * Math.sin(rad)},${-radius * Math.cos(rad)}`;
}

// How fast the robot is turning, and which way: longer is faster.
function TurnArrow({omega}: {omega: number}) {
  const fraction = Math.max(-1, Math.min(1, omega / TURN_FULL_SCALE_RAD_S));
  const sweep = fraction * TURN_FULL_SWEEP_DEG;
  if (!(Math.abs(sweep) >= MIN_TURN_DEG)) return null;
  const side = Math.sign(sweep);
  return <g className="swerve-turn">
    <path className="line" d={arcPath(TURN_RADIUS, sweep)}/>
    <path className="head" transform={`rotate(${-sweep}) translate(0 ${-TURN_RADIUS})`}
          d={`M0,-8L${-side * ARROW_HEAD},0L0,8Z`}/>
  </g>;
}

// A reading that rounds to zero has no direction, so it carries no sign.
const reading = (value: number, digits: number) =>
    number(value, digits).replace(/^-(?=[0.]*$)/, '');
const degrees = (deg: number|null) => deg === null ? '—' : `${reading(deg, 1)}°`;

type Reader = {
  value: (channel: string|undefined) => number|undefined;
  stale: (channel: string) => boolean;
};

function readerOf(source: DataSource): Reader {
  return {
    value: channel => {
      if (channel === undefined) return undefined;
      const v = source.channelSample(channel, source.playback.cursor_ns)?.value;
      return v !== undefined && Number.isFinite(v) ? v : undefined;
    },
    stale: channel => channelFreshness(source, channel).state === 'stale'
  };
}

type ModuleReading = {
  module: SwerveModule;
  deg: number|null;
  stale: boolean;
  speed: number|null;
  unit: string;
  fraction: number;  // of a full-length arrow
  askedDeg: number|null;
  askedSpeed: number|null;
  headingError: number|null;
  lost: string[];
};

function readModule(module: SwerveModule, read: Reader, series: Series,
                    info: ReadonlyMap<string, ChannelInfo>, fullScaleMps: number): ModuleReading {
  const deg = wrappedDegrees(read.value(module.angle), module.angleUnit);
  const stale = read.stale(module.angle);
  const speed = module.distance !== undefined ?
      (stale ? null : recentRate(series, module.distance)) :
      read.value(module.velocity) ?? null;
  // The setpoints are zero, not absent, while the module is not driving.
  const mode = read.value(module.mode);
  const driving = module.mode === undefined ||
      (mode !== undefined && info.get(module.mode)?.labels[mode]?.toUpperCase() === 'DRIVE');
  const askedDeg = driving ? wrappedDegrees(read.value(module.commandedAngle), 'rot') : null;
  return {
    module, deg, stale, speed,
    unit: module.distance !== undefined ? 'm/s' : 'rps',
    fraction: (speed ?? 0) / (module.distance !== undefined ? fullScaleMps : FULL_SCALE_RPS),
    askedDeg,
    askedSpeed: driving ? read.value(module.commandedVelocity) ?? null : null,
    headingError: askedDeg === null || deg === null ? null :
        wrappedDegrees((askedDeg - deg) / 360, 'rot'),
    lost: module.connected.filter(c => read.value(c) === 0)
  };
}

// `tag` names the wheel in the drawing; `turned` is the drawing's own rotation,
// undone so the tag stays upright.
function Wheel({at: [x, y], r, tag, turned = 0}: {
  at: readonly [number, number]; r: ModuleReading; tag?: string; turned?: number;
}) {
  return <g className={r.stale ? 'swerve-spot stale' : 'swerve-spot'} role="img"
            transform={`translate(${x} ${y})`}
            aria-label={`${r.module.label}: ${degrees(r.deg)}, ${
                r.speed === null ? 'speed unknown' : `${reading(r.speed, 2)} ${r.unit}`}`}>
    {r.askedDeg !== null && <line className="swerve-asked" y2={-RING_RADIUS}
                                  transform={`rotate(${-r.askedDeg})`}/>}
    {r.deg === null ? <circle className="swerve-unknown" r={WHEEL_WIDTH / 2}/> : <>
      <path className="swerve-zero" d={`M0,0V${-AZIMUTH_RADIUS - 6}`}/>
      <path className="swerve-azimuth" d={`${arcPath(AZIMUTH_RADIUS, r.deg)}L0,0Z`}/>
      <rect className="swerve-wheel" x={-WHEEL_WIDTH / 2} y={-WHEEL_LENGTH / 2}
            width={WHEEL_WIDTH} height={WHEEL_LENGTH} rx={6}
            transform={`rotate(${-r.deg})`}/>
      <path className="swerve-wheel-front" transform={`rotate(${-r.deg})`}
            d={`M${-WHEEL_WIDTH / 2 + 5},${-WHEEL_LENGTH / 2 + 5}H${WHEEL_WIDTH / 2 - 5}`}/>
    </>}
    {r.deg !== null && r.speed !== null &&
        <Arrow className="swerve-velocity" deg={r.deg} fraction={r.fraction}
               from={AZIMUTH_RADIUS + 5}/>}
    {tag && <text className="swerve-tag" dy="0.35em" transform={`rotate(${-turned})`}>{tag}</text>}
  </g>;
}

function Readout({r, title, children}: {
  r: ModuleReading; title: string; children?: ReactNode;
}) {
  const navigation = usePanelNavigation();
  const plotted = navigation.plottedChannels.has(r.module.angle);
  return <section className="swerve-readout" aria-label={title}>
    <h4>{title}</h4>
    <p className="swerve-speed">
      {r.speed === null ? '—' : reading(r.speed, 2)}<small> {r.unit}</small>
    </p>
    <p className="swerve-heading">
      <span><small>azimuth </small>
        <ChannelReading channel={r.module.angle}>{degrees(r.deg)}</ChannelReading></span>
      <button type="button" disabled={plotted}
              aria-label={plotted ? `${r.module.label} angle is in plot` :
                                    `Plot ${r.module.label} angle`}
              onClick={() => navigation.plotChannel(r.module.angle)}>
        {plotted ? 'In plot' : 'Plot'}
      </button>
    </p>
    {children}
  </section>;
}

function CornerPicker({module, config, setConfig}: {
  module: SwerveModule; config: SwerveConfig; setConfig: (config: SwerveConfig) => void;
}) {
  const setCorner = (next: string) => {
    // A corner holds one module: taking it frees whichever module had it.
    const corners = Object.fromEntries(Object.entries(config.corners).filter(
        ([channel, at]) => channel !== module.angle && at !== next));
    if (CORNERS.includes(next as Corner)) corners[module.angle] = next as Corner;
    setConfig({...config, corners});
  };
  return <label>
    {module.label}
    <select value={config.corners[module.angle] ?? ''} aria-label={`Corner of ${module.label}`}
            onChange={e => setCorner(e.target.value)}>
      <option value="">Not set</option>
      {CORNERS.map(name => <option key={name} value={name}>{name}</option>)}
    </select>
  </label>;
}

function LoneModule({r}: {r: ModuleReading}) {
  const {module} = r;
  return <div className="swerve-lone">
    <svg className="swerve-figure" viewBox={LONE_VIEW} role="group" aria-label="Seen from above">
      <circle className="swerve-frame" r={RING_RADIUS}/>
      <Wheel at={[0, 0]} r={r}/>
    </svg>
    <Readout r={r} title={module.label}>
      <dl>
        {module.commandedAngle && <div><dt>Asked heading</dt>
          <dd>{r.askedDeg === null ? 'not driving' : degrees(r.askedDeg)}</dd></div>}
        {module.commandedAngle && <div><dt>Heading error</dt>
          <dd>{degrees(r.headingError)}</dd></div>}
        {module.commandedVelocity && <div><dt>Asked speed</dt>
          <dd>{r.askedSpeed === null ? '—' : `${reading(r.askedSpeed, 2)} rps`}</dd></div>}
        {r.lost.map(channel => <div key={channel} className="text-warn">
          <dt>{channel.split('/').at(-1)}</dt><dd>no</dd>
        </div>)}
      </dl>
    </Readout>
  </div>;
}

type Heading = {deg: number; stale: boolean; estimated: boolean};

// Which way the robot faces: on the field if an estimate is valid (and, where
// it says so, localized), else by the gyro if its owner vouches for the yaw.
// A gyro's zero is wherever it was last reset, so the two can differ.
function robotHeading(estimates: readonly string[], chassis: SwerveChassis|null,
                      read: Reader): Heading|null {
  for (const state of estimates) {
    const channel = `${state}/pose/yaw_rad`;
    const deg = wrappedDegrees(read.value(channel), 'rad');
    if (deg !== null && read.value(`${state}/valid`) === 1 &&
        read.value(`${state}/localized`) !== 0)
      return {deg, stale: read.stale(channel), estimated: true};
  }
  if (!chassis?.yaw || read.value(chassis.yawValid) === 0) return null;
  const deg = wrappedDegrees(read.value(chassis.yaw), 'rad');
  return deg === null ? null : {deg, stale: read.stale(chassis.yaw), estimated: false};
}

function ChassisStrip({chassis, read, heading}: {
  chassis: SwerveChassis; read: Reader; heading: Heading|null;
}) {
  const yawInvalid = read.value(chassis.yawValid) === 0;
  const shown = (channel: string, unit: string) => {
    const value = read.value(channel);
    return <ChannelReading channel={channel}>
      {value === undefined ? '—' : reading(value, 2)}<small> {unit}</small>
    </ChannelReading>;
  };
  return <dl className="swerve-chassis" aria-label="Chassis motion, robot-relative">
    <div><dt>Forward</dt><dd>{shown(chassis.vx, 'm/s')}</dd></div>
    <div><dt>Left</dt><dd>{shown(chassis.vy, 'm/s')}</dd></div>
    <div><dt>Turning</dt><dd>{shown(chassis.omega, 'rad/s')}</dd></div>
    {heading?.estimated && <div className={heading.stale ? 'text-warn' : undefined}>
      <dt>Field heading{heading.stale && ' · STALE'}</dt>
      <dd>{degrees(heading.deg)}</dd>
    </div>}
    {chassis.yaw && <div className={yawInvalid ? 'text-warn' : undefined}>
      <dt>Gyro yaw{yawInvalid && ' · not valid'}</dt>
      <dd>{degrees(wrappedDegrees(read.value(chassis.yaw), 'rad'))}</dd>
    </div>}
  </dl>;
}

function DriveView({drive, estimates, read, series, info, config, setConfig}: {
  drive: SwerveDrive;
  estimates: readonly string[];  // the estimators' state topics
  read: Reader;
  series: Series;
  info: ReadonlyMap<string, ChannelInfo>;
  config: SwerveConfig;
  setConfig: (config: SwerveConfig) => void;
}) {
  const [placing, setPlacing] = useState(false);
  const isChassis = drive.modules.length === CORNERS.length;
  const placed = byCorner(drive.modules, config.corners);
  const readings = (placed ?? drive.modules).map(
      m => readModule(m, read, series, info, config.fullScaleMps));
  const {chassis} = drive;
  const vx = read.value(chassis?.vx), vy = read.value(chassis?.vy);
  const speed = vx === undefined || vy === undefined ? null : Math.hypot(vx, vy);
  const omega = read.value(chassis?.omega);
  // With no heading to trust, the robot is drawn unturned and the ring makes
  // no claim.
  const heading = robotHeading(estimates, chassis, read);
  const yaw = heading?.deg ?? null;
  const turned = yaw === null ? 0 : FIELD_ZERO_DEG - yaw;
  const upsideDown = Math.cos(turned * Math.PI / 180) < 0;
  return <div className="swerve-drive">
    <div className="swerve-drive-head">
      <h3>{drive.owner}</h3>
      {isChassis && !placed && <span>Shown in config order, not by position</span>}
      <div>
        {drive.modules.some(m => m.distance) && <label>
          Longest arrow
          <select aria-label="Speed of a full-length arrow" value={config.fullScaleMps}
                  onChange={e => setConfig({...config, fullScaleMps: Number(e.target.value)})}>
            {FULL_SCALES_MPS.map(v => <option key={v} value={v}>{v} m/s</option>)}
          </select>
        </label>}
        {isChassis && <button type="button" aria-expanded={placing}
                              onClick={() => setPlacing(!placing)}>
          {placing ? 'Done' : 'Set corners'}
        </button>}
      </div>
    </div>
    {isChassis && placing && <div className="swerve-corners">
      {drive.modules.map(module =>
        <CornerPicker key={module.angle} module={module} config={config} setConfig={setConfig}/>)}
    </div>}
    {/* Only a reading of false is a fault; no reading is unknown. */}
    {chassis && read.value(chassis.modulesValid) === 0 &&
        <p className="swerve-invalid" role="status">
          The drivetrain reports its module readings as not valid: a device is missing or
          late. Do not trust these numbers for odometry.
        </p>}
    {isChassis ? <div className="swerve-plan">
      <svg className="swerve-figure" viewBox={VIEW} role="group" aria-label="Seen from above">
        {yaw !== null && <g role="img" aria-label={`Robot heading ${degrees(yaw)}`}
                            className={heading!.stale ? 'stale' : undefined}>
          <circle className="swerve-heading-ring" r={HEADING_RADIUS}/>
          {HEADING_TICKS_DEG.map(deg =>
            <path key={deg} className="swerve-heading-ring" transform={`rotate(${deg})`}
                  d={`M0,${-HEADING_RADIUS - 5}v10`}/>)}
          <path className="swerve-heading-arc" transform={`rotate(${FIELD_ZERO_DEG})`} d={arcPath(HEADING_RADIUS, yaw)}/>
          <path className="swerve-heading-mark" transform={`rotate(${turned})`}
                d={`M-9,${-HEADING_RADIUS + 11}L0,${-HEADING_RADIUS - 6}L9,${-HEADING_RADIUS + 11}Z`}/>
        </g>}
        <g className="swerve-robot" transform={`rotate(${turned})`}>
        <rect className={placed ? 'swerve-frame' : 'swerve-frame unplaced'} x={-FRAME_HALF}
              y={-FRAME_HALF} width={2 * FRAME_HALF} height={2 * FRAME_HALF} rx={20}/>
        {placed && <path className="swerve-front" d={`M-34,${-FRAME_HALF}H34`}/>}
        {placed && <text dy="0.35em" transform={`translate(0 ${-FRAME_HALF + 18}) rotate(${upsideDown ? 180 : 0})`}>FRONT</text>}
        {chassis && <g role="img" className={read.stale(chassis.vx) ? 'stale' : undefined}
                       aria-label={speed === null ? 'Chassis motion unknown' :
                                                    `Chassis moving at ${reading(speed, 2)} m/s`}>
          <circle className="swerve-centre" r={4}/>
          {speed !== null &&
              <Arrow className="swerve-velocity chassis" from={0}
                     deg={Math.atan2(vy!, vx!) * 180 / Math.PI}
                     fraction={speed / config.fullScaleMps}/>}
          {omega !== undefined && <TurnArrow omega={omega}/>}
        </g>}
        {readings.map((r, i) => <Wheel key={r.module.angle} at={WHEEL_SPOTS[i]} r={r} turned={turned}
                                       tag={placed ? CORNER_TAGS[i] : String(r.module.index)}/>)}
        </g>
      </svg>
      {readings.map((r, i) =>
        <Readout key={r.module.angle} r={r} title={placed ? CORNERS[i] : r.module.label}/>)}
    </div> : readings.map(r => <LoneModule key={r.module.angle} r={r}/>)}
    {chassis && <ChassisStrip chassis={chassis} read={read} heading={heading}/>}
  </div>;
}

function SwervePanel({config, setConfig}: PanelProps<SwerveConfig>) {
  const {source, version, playback, dictionary} =
      useThrottledLiveTick(LIVE_UPDATE_INTERVAL_MS);
  const drives = useMemo(() => discoverSwerve(dictionary), [dictionary]);
  const estimates = useMemo(
      () => discoverEstimators(dictionary).map(e => e.state), [dictionary]);
  const info = useMemo(() => new Map(dictionary.map(c => [c.name, c])), [dictionary]);
  const distances = useMemo(
      () => drives.flatMap(d => d.modules.flatMap(m => m.distance ?? [])), [drives]);
  const series = useMemo(
      () => source.series(distances, {seconds: SPEED_WINDOW_S}, playback.cursor_ns, SPEED_POINTS),
      // eslint-disable-next-line react-hooks/exhaustive-deps
      [source, version, distances, playback.cursor_ns]);
  const read = readerOf(source);

  if (!drives.length)
    return <EmptyState>
      {dictionary.length ?
          'No swerve drive in this data. This panel looks for a node publishing module0/angle_rad and module0/distance_m, or one steer_position_rot with drive_velocity_rps.' :
          'No telemetry yet. Connect to a robot bridge, or start demo data.'}
    </EmptyState>;

  return <div className="swerve">
    <FreshnessNotice/>
    {drives.map(drive =>
      <DriveView key={drive.owner} drive={drive} estimates={estimates} read={read} series={series} info={info}
                 config={config} setConfig={setConfig}/>)}
  </div>;
}

export const swervePanel: PanelDefinition<SwerveConfig> = {
  id: 'swerve',
  title: 'Swerve',
  category: 'Robot',
  description: 'Every swerve module\'s heading and speed, and the chassis motion.',
  defaultConfig,
  parseConfig,
  component: SwervePanel,
  recorded: true
};
