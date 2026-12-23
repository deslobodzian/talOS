import {AlertLevel, ChannelKind, type ChannelSpec, concatPages, encodeDictionaryPages, encodeValuePages, type PageHeader, rawFromDouble} from './encode';
import {
  type DeclaredGraph,
  type DeclaredNode,
  type SourceKind,
  SYSTEM_GRAPH_VERSION,
  type SystemGraph,
  type SystemNode,
  type SystemSource,
  type SystemTopic,
} from './system';

// One stream for the whole demo run; a bridge restart would pick a new one,
// which is how the viewer knows to throw the old timeline away.
export const DEMO_STREAM_ID = 42n;
export const DEMO_DICTIONARY_ID = 1;

const DEMO_CHANNELS: ChannelSpec[] = [
  {name: 'velocity', unit: 'm/s'},
  {name: 'heading', unit: 'rad'},
  {name: 'voltage', unit: 'V'},
  {name: 'setpoint', unit: 'm/s'},
  {name: 'error', unit: 'm/s'},
  {name: 'vx', unit: 'm/s'},
  {name: 'vy', unit: 'm/s'},
  {name: 'mode', unit: '', labels: ['disabled', 'teleop', 'auto'],
   kind: ChannelKind.UInt},
  {name: 'sim/state/pose/x_m', unit: 'm'},
  {name: 'sim/state/pose/y_m', unit: 'm'},
  {name: 'sim/state/pose/yaw_rad', unit: 'rad'},
  // A Driver Station cycling through numbered qualification matches
  // (demoMatch), and one alert of each level, so the alert views show an
  // active list, a latch and its reset at the next match without a robot.
  {name: 'hw/state/driver_station/enabled', unit: '', kind: ChannelKind.Bool},
  {name: 'hw/state/driver_station/autonomous', unit: '', kind: ChannelKind.Bool},
  {name: 'hw/state/driver_station/teleop', unit: '', kind: ChannelKind.Bool},
  {name: 'hw/state/driver_station/match_number', unit: '', kind: ChannelKind.UInt},
  {name: 'hw/state/driver_station/match_type', unit: '', kind: ChannelKind.UInt,
   labels: ['none', 'practice', 'qualification', 'elimination']},
  {name: 'hw/state/driver_station/station', unit: '', kind: ChannelKind.UInt},
  {name: 'hw/status/alert_error_link_lost', unit: '', kind: ChannelKind.Bool,
   alert: AlertLevel.Error},
  {name: 'drivetrain/status/alert_warning_module_offset', unit: '',
   kind: ChannelKind.Bool, alert: AlertLevel.Warning},
  {name: 'autonomous/status/alert_info_routine_not_selected', unit: '',
   kind: ChannelKind.Bool, alert: AlertLevel.Info},
  // The Routine card: the selected routine by name (the labels telemetry
  // attaches from the autonomous node's `routines`) and its phase.
  {name: 'autonomous/state/routine_index', unit: '', kind: ChannelKind.UInt,
   labels: ['none', 'two_piece', 'four_piece_amp']},
  {name: 'autonomous/state/phase', unit: '', kind: ChannelKind.UInt,
   labels: ['idle', 'running', 'done']},
  // Power and link health, so the status strip and the Hardware panel have
  // something to show without a robot.
  {name: 'hw/status/battery_v', unit: 'V'},
  {name: 'hw/status/state_age_us', unit: 'us'},
  {name: 'hw/state/driver_station/match_time_s', unit: 's'},
  {name: 'hw/status/brownout', unit: '', kind: ChannelKind.Bool},
  {name: 'hw/status/health_valid', unit: '', kind: ChannelKind.Bool},
  {name: 'hw/status/configured', unit: '', kind: ChannelKind.Bool},
  {name: 'hw/status/motor_fault_mask', unit: '', kind: ChannelKind.UInt},
  {name: 'hw/status/timed_out_mask', unit: '', kind: ChannelKind.UInt},
  {name: 'hw/state/driver_station/alliance', unit: '', kind: ChannelKind.UInt,
   labels: ['none', 'red', 'blue']},
  // A four-module drivetrain following the demo's path, for the Swerve panel.
  {name: 'drivetrain/state/modules_valid', unit: '', kind: ChannelKind.Bool},
  {name: 'drivetrain/state/yaw_valid', unit: '', kind: ChannelKind.Bool},
  {name: 'drivetrain/state/vx_mps', unit: 'm/s'},
  {name: 'drivetrain/state/vy_mps', unit: 'm/s'},
  {name: 'drivetrain/state/omega_radps', unit: 'rad/s'},
  {name: 'drivetrain/state/yaw_rad', unit: 'rad'},
  ...[0, 1, 2, 3].flatMap((i): ChannelSpec[] => [
    {name: `drivetrain/state/module${i}/distance_m`, unit: 'm'},
    {name: `drivetrain/state/module${i}/angle_rad`, unit: 'rad'}
  ]),
  // An arm chasing a target, a pose estimator and two cameras, so Mechanisms
  // and Vision have something to show without a robot.
  {name: 'arm/state/enabled', unit: '', kind: ChannelKind.Bool},
  {name: 'arm/state/position_rot', unit: 'rot'},
  {name: 'arm/state/target_position_rot', unit: 'rot'},
  {name: 'arm/state/stator_current_a', unit: 'A'},
  {name: 'arm/state/at_target', unit: '', kind: ChannelKind.Bool},
  {name: 'pose_estimator/state/pose/x_m', unit: 'm'},
  {name: 'pose_estimator/state/pose/y_m', unit: 'm'},
  {name: 'pose_estimator/state/pose/yaw_rad', unit: 'rad'},
  {name: 'pose_estimator/state/valid', unit: '', kind: ChannelKind.Bool},
  {name: 'pose_estimator/state/observation_accepted_count', unit: '',
   kind: ChannelKind.UInt},
  {name: 'pose_estimator/state/observation_rejected_count', unit: '',
   kind: ChannelKind.UInt},
  ...['front_camera', 'back_camera'].flatMap((camera): ChannelSpec[] => [
    {name: `${camera}/state/sample_time_ns`, unit: 'ns', kind: ChannelKind.UInt},
    {name: `${camera}/state/valid`, unit: '', kind: ChannelKind.Bool},
    {name: `${camera}/state/tag_count`, unit: '', kind: ChannelKind.UInt},
    {name: `${camera}/state/pose/x_m`, unit: 'm'},
    {name: `${camera}/state/pose/y_m`, unit: 'm'},
    {name: `${camera}/state/pose/yaw_rad`, unit: 'rad'},
    {name: `${camera}/state/x_std_m`, unit: 'm'},
    {name: `${camera}/state/y_std_m`, unit: 'm'},
    {name: `${camera}/state/yaw_std_rad`, unit: 'rad'},
    {name: `${camera}/status/healthy`, unit: '', kind: ChannelKind.Bool},
    {name: `${camera}/status/frame_period_us`, unit: 'us'},
    {name: `${camera}/status/last_latency_us`, unit: 'us'},
    {name: `${camera}/status/frames_dropped_count`, unit: '', kind: ChannelKind.UInt}
  ]),
];

// One demo match every 60 s at 50 Hz: 5 s disabled, 15 s autonomous, 1 s
// disabled, 35 s teleop, 4 s disabled. The info alert holds before
// autonomous, the warning is raised twice (autonomous and teleop) and the
// error once for 200 ms in teleop. The routine alternates between the two
// named ones and runs for the first 10 s of autonomous.
const DEMO_MATCH_FRAMES = 3000n;
function demoMatch(sequence: bigint): bigint[] {
  const match = sequence / DEMO_MATCH_FRAMES;
  const i = Number(sequence % DEMO_MATCH_FRAMES);
  const auto = i >= 250 && i < 1000, teleop = i >= 1050 && i < 2800;
  const flag = (on: boolean) => on ? 1n : 0n;
  return [
    flag(auto || teleop), flag(auto), flag(teleop),
    1n + match % 99n, 2n, 1n,
    flag(i >= 1500 && i < 1510),
    flag((i >= 400 && i < 450) || (i >= 1800 && i < 1850)),
    flag(i < 250),
    1n + match % 2n,
    i < 250 ? 0n : i < 750 ? 1n : 2n
  ];
}

// The first of the power and link channels in DEMO_CHANNELS.
const DEMO_HARDWARE_FIRST_CHANNEL = 22;
const DEMO_DRIVETRAIN_FIRST_CHANNEL = 31;
const DEMO_ARM_FIRST_CHANNEL = 45;
export const DEMO_CHANNEL_COUNT = DEMO_CHANNELS.length;

const DEMO_TICK_S = 0.02;
const DEMO_TICK_NS = 20000000n;
const DEMO_BATTERY_REST_V = 12.6;
const DEMO_BATTERY_DRIVING_SAG_V = 0.9;
const DEMO_BATTERY_RIPPLE_V = 0.25;
const DEMO_LINK_AGE_US = 2400;
const DEMO_LINK_AGE_RIPPLE_US = 600;
const DEMO_AUTO_START_TICK = 250;
const DEMO_AUTO_END_TICK = 1000;
const DEMO_TELEOP_START_TICK = 1050;
const DEMO_TELEOP_END_TICK = 2800;

// The battery sags while the robot is enabled and never browns out; the link
// stays healthy. Match time counts down each period, as a Driver Station's does.
function demoHardware(sequence: bigint): bigint[] {
  const i = Number(sequence % DEMO_MATCH_FRAMES);
  const auto = i >= DEMO_AUTO_START_TICK && i < DEMO_AUTO_END_TICK;
  const teleop = i >= DEMO_TELEOP_START_TICK && i < DEMO_TELEOP_END_TICK;
  const enabled = auto || teleop;
  const wave = Math.sin(i * DEMO_TICK_S);
  const periodEnd = auto ? DEMO_AUTO_END_TICK : DEMO_TELEOP_END_TICK;
  return [
    rawFromDouble(DEMO_BATTERY_REST_V -
        (enabled ? DEMO_BATTERY_DRIVING_SAG_V + DEMO_BATTERY_RIPPLE_V * wave : 0)),
    rawFromDouble(DEMO_LINK_AGE_US + DEMO_LINK_AGE_RIPPLE_US * wave),
    rawFromDouble(enabled ? (periodEnd - i) * DEMO_TICK_S : 0),
    0n, 1n, 1n, 0n, 0n, 2n
  ];
}

// The demo drives an ellipse, one lap per turn of the phase, yawing with it.
const DEMO_LAP_RADPS = 0.35;
const DEMO_PATH_X_M = 5, DEMO_PATH_Y_M = 2.5;
const DEMO_MODULES_M = [[0.3, 0.3], [0.3, -0.3], [-0.3, 0.3], [-0.3, -0.3]];

// Robot-relative chassis velocity at a phase of the lap.
function demoChassis(phase: number): [number, number] {
  const fx = -DEMO_PATH_X_M * DEMO_LAP_RADPS * Math.sin(phase);
  const fy = DEMO_PATH_Y_M * DEMO_LAP_RADPS * Math.cos(phase);
  const yaw = phase + Math.PI / 2;
  return [fx * Math.cos(yaw) + fy * Math.sin(yaw), -fx * Math.sin(yaw) + fy * Math.cos(yaw)];
}
function demoModuleVelocity(module: number, phase: number): [number, number] {
  const [vx, vy] = demoChassis(phase);
  const [x, y] = DEMO_MODULES_M[module];
  return [vx - DEMO_LAP_RADPS * y, vy + DEMO_LAP_RADPS * x];
}

// Wheel travel since phase 0. A tick is built from its sequence alone, so the
// integral over one lap is tabulated and whole laps are added.
const DEMO_LAP_STEPS = 720;
const DEMO_STEP_RAD = 2 * Math.PI / DEMO_LAP_STEPS;
const demoTravel = DEMO_MODULES_M.map((_, module) => {
  const table = [0];
  for (let i = 0; i < DEMO_LAP_STEPS; i++)
    table.push(table[i] + DEMO_STEP_RAD / DEMO_LAP_RADPS *
        Math.hypot(...demoModuleVelocity(module, (i + 0.5) * DEMO_STEP_RAD)));
  return table;
});
function demoDistance(module: number, phase: number): number {
  const table = demoTravel[module];
  const steps = phase / DEMO_STEP_RAD, laps = Math.floor(steps / DEMO_LAP_STEPS);
  const at = steps - laps * DEMO_LAP_STEPS;
  const i = Math.min(DEMO_LAP_STEPS - 1, Math.floor(at));
  return laps * table[DEMO_LAP_STEPS] + table[i] + (at - i) * (table[i + 1] - table[i]);
}

function demoDrivetrain(phase: number): bigint[] {
  const [vx, vy] = demoChassis(phase);
  return [
    1n, 1n,
    ...[vx, vy, DEMO_LAP_RADPS, phase + Math.PI / 2,
        ...DEMO_MODULES_M.flatMap((_, module) => {
          const [mx, my] = demoModuleVelocity(module, phase);
          return [demoDistance(module, phase), Math.atan2(my, mx)];
        })].map(rawFromDouble)
  ];
}

// The arm steps between two setpoints and closes the gap exponentially.
const DEMO_ARM_STEP_TICKS = 200;
const DEMO_ARM_LOW_ROT = 0.05, DEMO_ARM_HIGH_ROT = 0.3;
const DEMO_ARM_TIME_CONSTANT_S = 0.5;
const DEMO_ARM_AT_TARGET_ROT = 0.01;
const DEMO_ARM_HOLD_A = 6, DEMO_ARM_A_PER_ROT = 180;
function demoArm(sequence: bigint): bigint[] {
  const step = Number(sequence / BigInt(DEMO_ARM_STEP_TICKS) % 2n);
  const target = step ? DEMO_ARM_HIGH_ROT : DEMO_ARM_LOW_ROT;
  const from = step ? DEMO_ARM_LOW_ROT : DEMO_ARM_HIGH_ROT;
  const since_s = Number(sequence % BigInt(DEMO_ARM_STEP_TICKS)) * DEMO_TICK_S;
  const gap = (from - target) * Math.exp(-since_s / DEMO_ARM_TIME_CONSTANT_S);
  return [
    1n, rawFromDouble(target + gap), rawFromDouble(target),
    rawFromDouble(DEMO_ARM_HOLD_A + DEMO_ARM_A_PER_ROT * Math.abs(gap)),
    Math.abs(gap) < DEMO_ARM_AT_TARGET_ROT ? 1n : 0n
  ];
}

// Each camera takes a picture every second tick; the back one sees no tag for
// part of every lap, which is normal and not a fault.
const DEMO_CAMERA_TICKS = 2n;
const DEMO_CAMERAS = [
  {offset_m: 0.03, latency_us: 21000, std_m: 0.02, blindFromRad: null},
  {offset_m: -0.05, latency_us: 26000, std_m: 0.04, blindFromRad: 4.2}
];
const DEMO_CAMERA_LATENCY_RIPPLE_US = 2500;
const DEMO_YAW_STD_RAD = 0.02;
const DEMO_REJECTED_EVERY = 100n;
function demoVision(sequence: bigint, timestampNs: bigint, phase: number,
                    pose: [number, number, number]): bigint[] {
  const frames = sequence / DEMO_CAMERA_TICKS;
  const sampleNs = timestampNs - sequence % DEMO_CAMERA_TICKS * DEMO_TICK_NS;
  return [
    ...pose.map(rawFromDouble), 1n,
    frames, frames / DEMO_REJECTED_EVERY,
    ...DEMO_CAMERAS.flatMap(camera => {
      const sees = camera.blindFromRad === null ||
          phase % (2 * Math.PI) < camera.blindFromRad;
      const wobble = Math.sin(Number(frames % 1000n) * 0.7) * camera.std_m;
      return [
        sampleNs, sees ? 1n : 0n, sees ? 2n : 0n,
        ...(sees ? [pose[0] + camera.offset_m + wobble, pose[1] - camera.offset_m, pose[2],
                    camera.std_m, camera.std_m, DEMO_YAW_STD_RAD] :
                   [0, 0, 0, 0, 0, 0]).map(rawFromDouble),
        1n, rawFromDouble(Number(DEMO_CAMERA_TICKS * DEMO_TICK_NS) / 1000),
        rawFromDouble(camera.latency_us + DEMO_CAMERA_LATENCY_RIPPLE_US * Math.sin(phase * 5)),
        0n
      ];
    })
  ];
}

// One demo tick as the bridge would send it to a client that has just
// joined: the dictionary pages (on the first tick of each hundred) followed
// by a keyframe of every channel, back to back in one buffer.
export function demoPacket(sequence: bigint): Uint8Array {
  const t = Number(sequence % 100000n) * .02;
  const phase = t * DEMO_LAP_RADPS;
  const x = 8 + DEMO_PATH_X_M * Math.cos(phase), y = 4 + DEMO_PATH_Y_M * Math.sin(phase),
        yaw = phase + Math.PI / 2;
  const header: PageHeader = {
    streamId: DEMO_STREAM_ID,
    sequenceId: sequence,
    timestampNs: 1000000000n + sequence * 20000000n,
    dictionaryId: DEMO_DICTIONARY_ID,
    channelCount: DEMO_CHANNELS.length
  };
  const doubles = [
    1.75, yaw, 12.4 - .8 * Math.sin(t * .7), 2, .2 * Math.sin(t * 2),
    -1.75 * Math.sin(t * .35), .875 * Math.cos(t * .35)
  ];
  const samples: [number, bigint][] = [
    ...doubles.map((value, i): [number, bigint] => [i, rawFromDouble(value)]),
    [7, sequence / 50n % 3n],
    // The estimate has a small translation/heading bias relative to truth.
    // The shared decoder turns this into the derived/ pose-error series,
    // exactly as it does for live telemetry and imported recordings.
    ...[x - .12 - .03 * Math.sin(t * .2), y + .08, yaw - .025].map(
        (value, i): [number, bigint] => [8 + i, rawFromDouble(value)]),
    ...demoMatch(sequence).map((raw, i): [number, bigint] => [11 + i, raw]),
    ...demoHardware(sequence).map(
        (raw, i): [number, bigint] => [DEMO_HARDWARE_FIRST_CHANNEL + i, raw]),
    ...demoDrivetrain(phase).map(
        (raw, i): [number, bigint] => [DEMO_DRIVETRAIN_FIRST_CHANNEL + i, raw]),
    ...[...demoArm(sequence),
        ...demoVision(sequence, header.timestampNs, phase, [x, y, yaw])].map(
        (raw, i): [number, bigint] => [DEMO_ARM_FIRST_CHANNEL + i, raw])
  ];
  const pages = sequence % 100n === 0n ?
      encodeDictionaryPages(header, DEMO_CHANNELS) : [];
  pages.push(...encodeValuePages(
      header, {x, y, z: .15, roll: 0, pitch: 0, yaw}, true, samples));
  return concatPages(pages);
}

// --- system graph ----------------------------------------------------------
//
// A stand-in for what the bridge reads out of the live node registry, so every
// system view is explorable with no robot attached. The node and topic set is
// modelled on a competition robot's real graph (its robot.toml and node
// headers), because a demo that shows a system nobody runs teaches the wrong
// thing.

type DemoSource = {
  kind: SourceKind;
  name: string;
  bytes: number;

  // Events per second while the owning node is healthy. Zero means the source
  // is registered but nothing ever arrives on it, which is a state worth being
  // able to see rather than one to hide.
  hz: number;

  // Only the one topic the demo deliberately loses on; see DEMO_NODES.
  dropsPerSecond?: number;

  // What this end says about its far end. `external` means the peer is outside
  // talOS; `optional` means it is allowed not to exist yet. Both are carried
  // through to the graph the viewer parses, so the demo can show a half-wired
  // topic that is not a fault next to one that is.
  external?: boolean;
  optional?: boolean;
  observer?: boolean;
};

type DemoNode = {
  name: string;
  target: string;
  pid: number;
  periodUs: number;

  // How long this node runs before it stops, in seconds. Undefined means it
  // never stops. A node that has stopped keeps its slot and its counters
  // frozen where they were, exactly as the registry leaves it -- so its rates
  // fall to zero and its heartbeat ages, rather than a dead node appearing to
  // still publish.
  stopsAfterSeconds?: number;

  // True for a node the launcher probed with `--describe` and that never
  // claimed a registry slot: it is in the declared graph and absent from the
  // live one, which is what a crash at startup or a missing binary looks like
  // from the outside. Its sources still describe what it would have held, so
  // the topics its peers wait on are the real ones.
  neverStarts?: boolean;

  // The Targets this node holds (talOS/devices/target.h): each one's policy
  // sources, and which demo node publishes each lane. A Target is driven by
  // the first source whose publisher is still running, the way it picks the
  // first live lane -- so the drivetrain is driven by teleop until
  // driver stops, and by nobody after.
  targets?: {sources: string[]; publishers: Record<string, string>}[];
  sources: DemoSource[];
};

// introspect::kLivenessTimeout. Liveness is derived here the same way
// RegistryReader derives it, so the demo cannot disagree with a live robot.
const LIVENESS_SECONDS = 5;

const runtimeOf = (node: DemoNode, elapsed: number) =>
    node.stopsAfterSeconds === undefined ?
    elapsed :
    Math.min(elapsed, node.stopsAfterSeconds);

// hardware::Packet is one fixed slot regardless of payload; the rest are the
// flatbuffer structs the nodes exchange.
const HW_PACKET = 4104;
const STUDIO_SLOT = 16384;

// The demo carries a fault of every kind the viewer can name, on purpose.
// Every health state has to be reachable without breaking a robot to see it,
// and each of these is a shape that actually occurs:
//
//   orphaned     /shooter/state and /hw/request/shooter -- the shooter node was
//                declared and never claimed a registry slot, so telemetry
//                waits on a topic nothing publishes and so does the hardware
//                node.
//                From inside either one this is indistinguishable from a quiet
//                topic, which is exactly why it belongs in a system view. The
//                declared graph is the other half of the answer: it names the
//                node that was supposed to be here, which is the difference
//                between a crash at startup and a topic nobody ever wrote.
//   unread       /shooter/target/teleop -- teleop publishes it and
//                the node that would read it is the one that never started. Also
//                /talos/telemetry, whose reader is the Studio bridge: it holds
//                an RTMS reader slot but claims no registry slot, so from the
//                registry's side the feed has no subscriber.
//   bridged      /hw/command -- its consumer is the RoboRIO across the UDP
//                link, so a shared-memory subscriber will never exist. The
//                hardware node declares that end external, and the viewer says
//                so rather than counting it as unread.
//   unconnected  /drivetrain/target/auto -- a lane the drivetrain declares
//                optional. Autonomous is not written, so a missing peer is the
//                design rather than a fault. (/shooter/target/auto is declared
//                the same way, but its only reader is the shooter.)
//   lossy        /hw/state -- a 200 Hz consumer occasionally lapped by a 200 Hz
//                producer.
//   idle         every topic, in the first moments of a session: both ends
//                wired and nothing published yet. The demo starts there rather
//                than mid-flight, so this is what the first frame shows.
//   stale        driver -- it stops two seconds in, then holds its
//                registry slot with frozen counters. Watch it: it stays "alive"
//                until its heartbeat passes the five-second timeout, then goes
//                stale while its publish rates fall to zero. The drivetrain it
//                drove goes from "driven by teleop" to "none" when it stops.
const DEMO_NODES: DemoNode[] = [
  {
    name: 'hardware_node',
    target: '//talOS/bridge:hardware_node',
    pid: 4131,
    // Drives its own loop, woken by input and its duties, rather than an
    // event loop, so unlike every other node it declares no timer source.
    periodUs: 1000,
    // Same order as the node's own manifest: state, command, driver station,
    // then one request topic per subsystem.
    sources: [
      {kind: 'SENDER', name: '/hw/state', bytes: HW_PACKET, hz: 200},
      {
        kind: 'SENDER',
        name: '/hw/command',
        bytes: HW_PACKET,
        hz: 200,
        external: true
      },
      {
        kind: 'SENDER',
        name: '/hw/state/driver_station',
        bytes: HW_PACKET,
        hz: 50
      },
      {kind: 'FETCHER', name: '/hw/request/drivetrain', bytes: HW_PACKET, hz: 200},
      // The shooter never started, so nothing arrives on its request topic.
      {kind: 'FETCHER', name: '/hw/request/shooter', bytes: HW_PACKET, hz: 0}
    ]
  },
  {
    name: 'drivetrain',
    target: '//robot/drivetrain:node',
    pid: 4132,
    periodUs: 5000,
    targets: [{
      sources: ['teleop', 'auto'],
      publishers: {teleop: 'driver'}
    }],
    sources: [
      {kind: 'TIMER', name: 'drivetrain', bytes: 0, hz: 200},
      // Two lost messages a second out of 200: enough that the lossy state is
      // visible within the first second of the demo rather than four seconds
      // in, and a rate a loaded 200 Hz consumer really does lap at.
      {
        kind: 'WATCHER',
        name: '/hw/state',
        bytes: HW_PACKET,
        hz: 200,
        dropsPerSecond: 2
      },
      {kind: 'WATCHER', name: '/hw/state/driver_station', bytes: HW_PACKET, hz: 50},
      // Every lane a Target reads is optional: no source is required to exist.
      {
        kind: 'FETCHER',
        name: '/drivetrain/target/teleop',
        bytes: 40,
        hz: 50,
        optional: true
      },
      // No autonomous publisher exists yet, and the drivetrain says so on the
      // lane it reads: the auto topic has a reader, no writer, and no fault.
      {
        kind: 'FETCHER',
        name: '/drivetrain/target/auto',
        bytes: 40,
        hz: 0,
        optional: true
      },
      {kind: 'SENDER', name: '/hw/request/drivetrain', bytes: HW_PACKET, hz: 200},
      {kind: 'SENDER', name: '/drivetrain/state', bytes: 48, hz: 200}
    ]
  },
  {
    name: 'pose_estimator',
    target: '//robot/pose_estimator:node',
    pid: 4133,
    periodUs: 20000,
    sources: [
      {kind: 'TIMER', name: 'pose_estimator', bytes: 0, hz: 50},
      {kind: 'WATCHER', name: '/drivetrain/state', bytes: 48, hz: 50},
      {kind: 'SENDER', name: '/pose_estimator/state', bytes: 72, hz: 50}
    ]
  },
  {
    name: 'shooter',
    target: '//robot/shooter:node',
    pid: 4134,
    periodUs: 5000,
    // Declared by the launcher, never in the registry. This is the case the
    // live graph alone cannot name: absent because it died on the way up, not
    // absent because nobody asked for it.
    neverStarts: true,
    sources: [
      {kind: 'TIMER', name: 'shooter', bytes: 0, hz: 200},
      {kind: 'WATCHER', name: '/hw/state', bytes: HW_PACKET, hz: 200},
      {kind: 'WATCHER', name: '/hw/state/driver_station', bytes: HW_PACKET, hz: 50},
      {
        kind: 'FETCHER',
        name: '/shooter/target/teleop',
        bytes: 24,
        hz: 50,
        optional: true
      },
      {
        kind: 'FETCHER',
        name: '/shooter/target/auto',
        bytes: 24,
        hz: 0,
        optional: true
      },
      {kind: 'SENDER', name: '/hw/request/shooter', bytes: HW_PACKET, hz: 200},
      {kind: 'SENDER', name: '/shooter/state', bytes: 24, hz: 200}
    ]
  },
  {
    name: 'driver',
    target: '//robot/driver:node',
    pid: 4137,
    periodUs: 20000,
    stopsAfterSeconds: 2,
    sources: [
      {kind: 'TIMER', name: 'driver', bytes: 0, hz: 50},
      {kind: 'WATCHER', name: '/hw/state/driver_station', bytes: HW_PACKET, hz: 50},
      {kind: 'FETCHER', name: '/drivetrain/state', bytes: 48, hz: 50},
      {kind: 'SENDER', name: '/drivetrain/target/teleop', bytes: 40, hz: 50}
    ]
  },
  {
    name: 'telemetry',
    target: '//talOS/telemetry:node',
    pid: 4138,
    periodUs: 10000,
    sources: [
      {kind: 'TIMER', name: 'telemetry', bytes: 0, hz: 100},
      {kind: 'WATCHER', name: '/pose_estimator/state', bytes: 72, hz: 50, observer: true},
      {kind: 'WATCHER', name: '/drivetrain/state', bytes: 48, hz: 200, observer: true},
      // Waiting on the node that never started.
      {kind: 'WATCHER', name: '/shooter/state', bytes: 24, hz: 0, observer: true},
      {kind: 'WATCHER', name: '/hw/state/driver_station', bytes: HW_PACKET, hz: 50, observer: true},
      {kind: 'SENDER', name: '/talos/telemetry', bytes: STUDIO_SLOT, hz: 100}
    ]
  },
  {
    name: 'teleop',
    target: '//talOS/teleop:node',
    pid: 4139,
    periodUs: 20000,
    sources: [
      {kind: 'TIMER', name: 'teleop', bytes: 0, hz: 50},
      {kind: 'WATCHER', name: '/hw/state/driver_station', bytes: HW_PACKET, hz: 50},
      {kind: 'SENDER', name: '/shooter/target/teleop', bytes: 24, hz: 50}
    ]
  }
];

// Fixed origin, so two runs of the demo produce identical documents.
const DEMO_START_WALL_NS = 1735689600000000000n;
const DEMO_SESSION = '7351220489113141';

function demoSource(node: DemoNode, source: DemoSource, id: number,
                    elapsed: number): SystemSource {
  const live = runtimeOf(node, elapsed);
  const events = Math.floor(live * source.hz);

  // Only a dispatch measures latency: the loop records it in invoke(), which
  // runs for timers and watchers. A sender or a fetcher never sets it, so
  // reporting a number here would be inventing one.
  const dispatched = source.kind === 'TIMER' || source.kind === 'WATCHER';

  return {
    id,
    kind: source.kind,
    name: source.name,
    message_bytes: source.bytes,
    alignment: 8,
    period_ns: source.kind === 'TIMER' ? String(node.periodUs * 1000) : '0',
    events: String(events),
    dropped: String(Math.floor(live * (source.dropsPerSecond ?? 0))),
    // A sender reports the sequence it last wrote, a subscriber the cursor it
    // last read; both track this source's own event count.
    sequence: String(events),
    last_monotonic_ns: String(Math.round(live * 1e9)),
    last_latency_ns: String(dispatched ? 40000 + (id % 5) * 3000 : 0),
    max_latency_ns: String(dispatched ? 900000 + (id % 7) * 50000 : 0),
    external: source.external === true,
    optional: source.optional === true,
    observer: source.observer === true
  };
}

function demoNode(node: DemoNode, slot: number, elapsed: number,
                  wallNs: bigint): SystemNode {
  const sources =
      node.sources.map((source, i) => demoSource(node, source, i, elapsed));
  const live = runtimeOf(node, elapsed);

  // Only timers and watchers reach invoke(), so only they advance the loop's
  // dispatch index.
  const dispatches = sources.reduce(
      (total, source) =>
          source.kind === 'TIMER' || source.kind === 'WATCHER' ?
          total + BigInt(source.events) :
          total,
      0n);

  return {
    name: node.name,
    target: node.target,
    slot,
    pid: String(node.pid),
    session_id: DEMO_SESSION,
    generation: '1',
    start_wall_ns: String(DEMO_START_WALL_NS),
    // It last checked in when it last ran.
    heartbeat_wall_ns:
        String(DEMO_START_WALL_NS + BigInt(Math.round(live * 1e9))),
    dispatch_count: String(dispatches),
    declared_sources: sources.length,
    alive: elapsed - live < LIVENESS_SECONDS,
    // A healthy demo loses no wake and skips no request.
    delivery: {
      wake_failures: '0',
      stalled_arms: '0',
      wake_fallbacks: '0',
      requests_skipped: '0'
    },
    // Nothing here is driving real hardware, and saying so is better than
    // letting the demo pass for a robot.
    simulation: true,
    replay: false,
    sources,
    // As of the node's own last tick, so a stopped node's row stays frozen. A
    // lane is live while its publisher has started and not yet stopped.
    selections: (node.targets ?? []).map(target => ({
      sources: target.sources,
      selected: target.sources.find(source => {
        const publisher =
            DEMO_NODES.find(n => n.name === target.publishers[source]);
        return publisher !== undefined && !publisher.neverStarts &&
            (publisher.stopsAfterSeconds === undefined ||
             live < publisher.stopsAfterSeconds);
      }) ?? null
    }))
  };
}

// Both ends of every topic, gathered across nodes. Deliberately the same
// derivation as TopicsOf() in studio/bridge/system.h -- timers excluded,
// counters summed, rows sorted by name -- so the demo and a live bridge hand
// the viewer the same shape.
function deriveTopics(nodes: SystemNode[]): SystemTopic[] {
  const rows = new Map<string, SystemTopic>();

  for (const node of nodes) {
    for (const source of node.sources) {
      // A timer has a name but nothing on the other end.
      if (source.kind === 'TIMER') continue;

      let row = rows.get(source.name);
      if (!row) {
        row = {
          name: source.name,
          message_bytes: 0,
          publishers: [],
          subscribers: [],
          observers: [],
          published: '0',
          received: '0',
          dropped: '0'
        };
        rows.set(source.name, row);
      }

      row.message_bytes = Math.max(row.message_bytes, source.message_bytes);
      row.dropped = String(BigInt(row.dropped) + BigInt(source.dropped));
      if (source.kind === 'SENDER') {
        row.publishers.push(node.name);
        row.published = String(BigInt(row.published) + BigInt(source.events));
      } else if (source.observer) {
        row.observers.push(node.name);
        row.received = String(BigInt(row.received) + BigInt(source.events));
      } else {
        row.subscribers.push(node.name);
        row.received = String(BigInt(row.received) + BigInt(source.events));
      }
    }
  }

  return [...rows.values()].sort(
      (a, b) => a.name < b.name ? -1 : a.name > b.name ? 1 : 0);
}

// `sequence` is the demo frame counter, which advances at 50 Hz alongside
// demoPacket(), so counters here move at the rates the real nodes run at.
export function demoSystemGraph(sequence: bigint = 0n): string {
  const elapsed = Number(sequence % 100000n) * .02;
  const wallNs = DEMO_START_WALL_NS + BigInt(Math.round(elapsed * 1e9));
  // A node that never started holds no slot, so it is not in this document at
  // all -- the registry has nothing to say about it. Only the declared graph
  // does, which is the whole point of having one.
  const nodes = DEMO_NODES.filter(node => !node.neverStarts)
                    .map((node, i) => demoNode(node, i, elapsed, wallNs));

  const graph: SystemGraph&{kind: string} = {
    kind: 'talos.system_graph',
    // The demo reaches the views through the same SystemGraphStream as a
    // bridge's graph, which refuses any version but the page's.
    version: SYSTEM_GRAPH_VERSION,
    wall_ns: String(wallNs),
    registry: {
      available: true,
      node_capacity: 32,
      source_capacity: 64,
      liveness_timeout_ns: '5000000000'
    },
    bridge: {
      topic: '/talos/telemetry',
      clients: 1,
      frames_forwarded: String(Math.floor(elapsed * 100)),
      invalid: '0',
      ws_drops: '0'
    },
    nodes,
    topics: deriveTopics(nodes)
  };
  return JSON.stringify(graph);
}

// --- declared graph ---------------------------------------------------------
//
// What the launcher would have written after probing each of these binaries
// with `--describe`, before it spawned any of them. Built from the same table
// as the live graph, so the two cannot disagree about what a node declares --
// only about which of them started, which is the difference worth showing.

// The launcher's lint, in the launcher's own wording (naming::CheckGraph).
//
// One warning, and no errors, because a graph with an error is one the launcher
// refuses to launch: a demo whose declared graph would have stopped the robot
// from starting would be showing an impossible session. The telemetry feed's
// reader is the Studio bridge, which holds an RTMS reader slot and claims no
// registry slot, so nothing the linter can see subscribes to it.
const DEMO_DIAGNOSTICS = [{
  severity: 'warning' as const,
  subject: '/talos/telemetry',
  message: 'is published but nothing subscribes to it'
}];

// A demo topic's schema: named after the topic, hashed (FNV-1a 64, as the
// schema hash is) from that name, so every end of one topic agrees.
function demoSchema(topic: string): {schema: string; schema_hash: string} {
  const schema = 'demo' + topic.replace(/\//g, '.');
  let hash = 0xcbf29ce484222645n;
  for (const c of schema) {
    hash ^= BigInt(c.charCodeAt(0));
    hash = (hash * 0x100000001b3n) & 0xffffffffffffffffn;
  }
  return {schema, schema_hash: '0x' + hash.toString(16).padStart(16, '0')};
}

// Every end the node's constructor registered, timers included: `--describe`
// prints the manifest, and the manifest is where a timer lives too.
const declaredNode = (node: DemoNode): DeclaredNode => ({
  name: node.name,
  target: node.target,
  sources: node.sources.map(source => ({
                             kind: source.kind,
                             name: source.name,
                             message_bytes: source.bytes,
                             external: source.external === true,
                             optional: source.optional === true,
                             observer: source.observer === true,
                             ...(source.kind === 'TIMER'
                                     ? {schema: null, schema_hash: null}
                                     : demoSchema(source.name))
                           }))
});

export function demoDeclaredGraph(): string {
  const graph: Omit<DeclaredGraph, 'version'>&
      {kind: string; describe_version: number} = {
    kind: 'talos.declared_graph',
    describe_version: 1,
    nodes: DEMO_NODES.map(declaredNode),
    diagnostics: DEMO_DIAGNOSTICS
  };
  return JSON.stringify(graph);
}
