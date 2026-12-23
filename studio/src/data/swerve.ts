// Finds swerve drives by the shape of their channels, never by a robot's name,
// and holds the angle and speed arithmetic the Swerve panel draws from.
//
// Two shapes are published:
//   - a drivetrain: `<owner>/state/module<i>/{angle_rad,distance_m}`, in the
//     order of the robot's own config, beside the chassis velocity;
//   - one module on its own (the bench): `<owner>/state/steer_position_rot`
//     and `drive_velocity_rps`, with the setpoints it is chasing.
//
// Neither says which corner a module is on, and the order differs between
// robots, so nothing here guesses one.

import type {ChannelInfo, Series} from './types';

export type SwerveModule = {
  index: number;
  label: string;
  angle: string;             // channel
  angleUnit: 'rad'|'rot';
  distance?: string;         // m along the wheel; its rate is the speed
  velocity?: string;         // rps, when the module reports a speed itself
  commandedAngle?: string;   // rot
  commandedVelocity?: string;
  mode?: string;             // the setpoints mean something only in DRIVE
  connected: string[];
};

export type SwerveChassis = {
  vx: string; vy: string; omega: string;
  yaw?: string; modulesValid?: string; yawValid?: string;
};

export type SwerveDrive = {
  owner: string;
  modules: SwerveModule[];
  chassis: SwerveChassis|null;
};

const MODULE_ANGLE = /^([^/]+)\/state\/module(\d+)\/angle_rad$/;
const LONE_STEER = /^([^/]+)\/state\/steer_position_rot$/;

export function discoverSwerve(dictionary: readonly ChannelInfo[]): SwerveDrive[] {
  const names = new Set(dictionary.map(c => c.name));
  const optional = (name: string) => names.has(name) ? name : undefined;
  const drives = new Map<string, SwerveDrive>();
  for (const name of names) {
    const inDrivetrain = MODULE_ANGLE.exec(name);
    if (inDrivetrain) {
      const [, owner, digits] = inDrivetrain;
      const base = `${owner}/state/`;
      const distance = `${base}module${digits}/distance_m`;
      if (!names.has(distance)) continue;
      let drive = drives.get(owner);
      if (!drive) {
        const vx = `${base}vx_mps`, vy = `${base}vy_mps`, omega = `${base}omega_radps`;
        drive = {
          owner, modules: [],
          chassis: names.has(vx) && names.has(vy) && names.has(omega) ? {
            vx, vy, omega,
            yaw: optional(`${base}yaw_rad`),
            modulesValid: optional(`${base}modules_valid`),
            yawValid: optional(`${base}yaw_valid`)
          } : null
        };
        drives.set(owner, drive);
      }
      drive.modules.push({
        index: Number(digits), label: `Module ${digits}`,
        angle: name, angleUnit: 'rad', distance, connected: []
      });
      continue;
    }
    const lone = LONE_STEER.exec(name);
    if (!lone) continue;
    const owner = lone[1], base = `${owner}/state/`;
    const velocity = `${base}drive_velocity_rps`;
    if (!names.has(velocity)) continue;
    drives.set(owner, {
      owner, chassis: null,
      modules: [{
        index: 0, label: owner, angle: name, angleUnit: 'rot', velocity,
        commandedAngle: optional(`${base}commanded_steer_position_rot`),
        commandedVelocity: optional(`${base}commanded_drive_velocity_rps`),
        mode: optional(`${base}mode`),
        connected: ['drive', 'steer', 'encoder']
            .map(device => `${base}${device}_connected`).filter(c => names.has(c))
      }]
    });
  }
  for (const drive of drives.values()) drive.modules.sort((a, b) => a.index - b.index);
  return [...drives.values()].sort((a, b) => a.owner < b.owner ? -1 : 1);
}

const DEG_PER_ROT = 360;

// An angle in degrees in [-180, 180): a steer axis counts turns without bound.
// Null when there is no finite reading.
export function wrappedDegrees(value: number|undefined, unit: 'rad'|'rot'): number|null {
  if (value === undefined || !Number.isFinite(value)) return null;
  const rot = unit === 'rot' ? value : value / (2 * Math.PI);
  const wrapped = (rot - Math.floor(rot + 0.5)) * DEG_PER_ROT;
  return Number.isFinite(wrapped) ? wrapped : null;
}

// Shorter than this, sample-time jitter dominates the slope.
const MIN_RATE_SPAN_S = 0.04;

// The mean rate of change over the last unbroken run of a series. Null when
// the run is too short: a gap (a restart, a dropout) is not motion.
export function recentRate(series: Series, channel: string): number|null {
  const values = series.values[channel];
  if (!values || values.length === 0) return null;
  const last = values.length - 1;
  let first = last;
  if (!Number.isFinite(values[last])) return null;
  while (first > 0 && Number.isFinite(values[first - 1])) first--;
  const span = series.times[last] - series.times[first];
  if (!(span >= MIN_RATE_SPAN_S)) return null;
  const rate = (values[last] - values[first]) / span;
  return Number.isFinite(rate) ? rate : null;
}

export const CORNERS = ['Front left', 'Front right', 'Back left', 'Back right'] as const;
export type Corner = typeof CORNERS[number];
export type CornerMap = Record<string, Corner>;  // by the module's angle channel

// The modules in chassis order when every corner is assigned exactly once,
// else null: a half-assigned layout would draw some modules in wrong places.
export function byCorner(modules: readonly SwerveModule[],
                         corners: CornerMap): SwerveModule[]|null {
  if (modules.length !== CORNERS.length) return null;
  const placed = CORNERS.map(corner => modules.filter(m => corners[m.angle] === corner));
  return placed.every(at => at.length === 1) ? placed.map(at => at[0]) : null;
}
