// Unit, geometry, schema, hit-test, mock-Canvas-2D draw, and SSR tests for
// MPCC rollout preview, variable-width corridors, swept rectangular bumper
// envelopes, field keep-outs, and field-anchored spatial gates
// (REQ-DEV-51, REQ-DEV-57).

import assert from 'node:assert/strict';
import {test} from 'node:test';
import React from 'react';
import {renderToStaticMarkup} from 'react-dom/server';

import {HttpAutoClient, type FetchLike} from '../web/src/api_client';
import {
  applyGateBodyDrag,
  applyGateEndpointDrag,
  applyZoneHandleDrag,
  buildPlacedGate,
  buildPlacedZone,
  computeWheelZoomView,
} from '../web/src/components/canvas_drag';
import {
  drawAprilTags,
  drawFieldBackground,
  drawLabel,
  reservePathSpace,
  type CanvasPalette,
} from '../web/src/components/canvas_field';
import {drawFieldScene} from '../web/src/components/canvas_draw';
import {
  computeCorridorRibbonPolygon,
  computeEnvelopeOutline,
  computeGateLaneGeometry,
  computeSweptBumperEnvelope,
  keepoutToPolygonPoints,
  sliceCorridorRibbon,
} from '../web/src/components/canvas_geometry';
import {
  hitTestFieldCanvas,
  TANGENT_HANDLE_MIN_LEN_PX,
  WAYPOINT_HEADING_SELECTED_LEN_PX,
} from '../web/src/components/canvas_hit';
import {
  drawFieldKeepouts,
  drawRolloutTrack,
  drawSpatialGates,
} from '../web/src/components/canvas_overlays';
import {drawLiveTelemetryOverlay} from '../web/src/components/canvas_robot';
import {FieldCanvas} from '../web/src/components/FieldCanvas';
import {RightInspector} from '../web/src/components/RightInspector';
import {
  computeArcTickStepM,
  computeFiniteVoltageRangeV,
} from '../web/src/components/TractionStrip';
import {WarningsPanel} from '../web/src/components/WarningsPanel';
import {
  computeFieldProjection,
  DEFAULT_ROBOT_FOOTPRINT,
  fieldToCanvas,
  reversePathSpec,
  transformGateForAlliance,
} from '../web/src/field_math';
import {
  canonicalizePathSpec,
  parsePathJson,
  PathSchemaError,
} from '../web/src/path_schema';
import {PitTelemetryClient} from '../web/src/telemetry_client';
import type {
  EvaluatedSample,
  FieldKeepout,
  SpatialGate,
  SpatialPathSpec,
  TelemetryConnectionState,
  WallClearanceEvaluation,
} from '../web/src/types';
import {
  createMockPathEvaluation,
  createMockProject,
  createMockRollout,
  MOCK_FIELD,
  MOCK_FIELD_KEEPOUTS,
} from './mock_auto_client';

const noop = () => {};

const OFFLINE_TELEMETRY: TelemetryConnectionState = {
  status: 'offline',
  target: '',
  age_ms: null,
  latest_pose: null,
  error: null,
  mode: 'live',
};

const TEST_PALETTE: CanvasPalette = {
  bg: '#eef1f5',
  field: '#f9fafb',
  grid: '#d6dde6',
  gridMajor: '#b8c3d1',
  snapDot: '#9aa6b5',
  border: '#68778a',
  axisLabel: '#344050',
  corridor: 'rgba(20, 86, 184, 0.14)',
  corridorStroke: 'rgba(20, 86, 184, 0.4)',
  path: '#1456b8',
  pathClamped: '#8a4b00',
  routineGhost: '#68778a',
  discontinuity: '#c47400',
  startPose: '#0f6e3d',
  apriltag: '#505e70',
  waypoint: '#ffffff',
  waypointStroke: '#1456b8',
  waypointSelected: '#131820',
  stopFill: '#8a4b00',
  handle: '#505e70',
  obstacleFill: 'rgba(179, 30, 36, 0.14)',
  obstacleStroke: '#b31e24',
  obstacleClear: '#505e70',
  event: '#0f6e3d',
  ghostFill: 'rgba(20, 86, 184, 0.18)',
  ghostStroke: '#131820',
  liveTrail: '#0f6e3d',
  livePose: '#0f6e3d',
  liveStale: '#8a4b00',
  gripCalm: '#9aa6b5',
  gripWarn: '#c47400',
  gripOver: '#c2252b',
  allianceBlue: '#1456b8',
  allianceRed: '#b32420',
  keepoutFill: 'rgba(52, 64, 80, 0.14)',
  keepoutStroke: '#475569',
  keepoutHatch: 'rgba(52, 64, 80, 0.24)',
  rolloutTrack: '#0b5ed7',
  rolloutWarn: '#c47400',
  rolloutError: '#c2252b',
  envelopeFill: 'rgba(20, 86, 184, 0.08)',
  envelopeStroke: 'rgba(52, 64, 80, 0.28)',
  envelopeWarnFill: 'rgba(196, 116, 0, 0.22)',
  envelopeWarnStroke: '#c47400',
  envelopeErrorFill: 'rgba(194, 37, 43, 0.26)',
  envelopeErrorStroke: '#c2252b',
  gateFill: 'rgba(92, 51, 153, 0.12)',
  gateWall: '#5c3399',
  gateSelected: '#131820',
  gateHeading: '#0f6e3d',
  zoneFill: 'rgba(196, 116, 0, 0.12)',
  zoneHandle: '#8a4b00',
  fontLabel: 'sans-serif',
};

function makeRecordingCanvasContext() {
  const dashHistory: number[][] = [];
  const strokeStyles: string[] = [];
  const fillStyles: string[] = [];
  const texts: string[] = [];
  let clipCount = 0;

  let currentStroke = '';
  let currentFill = '';
  const ctx = {
    get strokeStyle() {
      return currentStroke;
    },
    set strokeStyle(v: string) {
      currentStroke = v;
    },
    get fillStyle() {
      return currentFill;
    },
    set fillStyle(v: string) {
      currentFill = v;
    },
    lineWidth: 1,
    lineCap: 'butt',
    lineJoin: 'miter',
    globalAlpha: 1,
    font: '',
    textAlign: 'left',
    textBaseline: 'alphabetic',
    save: noop,
    restore: noop,
    scale: noop,
    translate: noop,
    rotate: noop,
    beginPath: noop,
    closePath: noop,
    moveTo: noop,
    lineTo: noop,
    arc: noop,
    rect: noop,
    quadraticCurveTo: noop,
    fillRect: () => {
      fillStyles.push(currentFill);
    },
    strokeRect: () => {
      strokeStyles.push(currentStroke);
    },
    fill: () => {
      fillStyles.push(currentFill);
    },
    stroke: () => {
      strokeStyles.push(currentStroke);
    },
    clip: () => {
      clipCount += 1;
    },
    setLineDash: (seg: number[]) => {
      dashHistory.push(seg.slice());
    },
    measureText: (t: string) => ({width: t.length * 6}),
    fillText: (t: string) => {
      texts.push(t);
    },
    strokeText: noop,
    drawImage: noop,
  };

  return {
    ctx: ctx as unknown as CanvasRenderingContext2D,
    dashHistory,
    strokeStyles,
    fillStyles,
    texts,
    getClipCount: () => clipCount,
  };
}

// REQ-DEV-51, REQ-DEV-57
test('path_schema round-trips SpatialGate losslessly while keeping legacy paths without gates byte-identical', () => {
  const project = createMockProject();
  const legacySpec = structuredClone(project.paths[0].spec);
  assert.equal(legacySpec.gates, undefined);
  const legacyJson = canonicalizePathSpec(legacySpec);
  assert.equal(legacyJson.includes('"gates"'), false);
  const reparsedLegacy = parsePathJson(legacyJson);
  assert.equal(reparsedLegacy.gates, undefined);
  assert.equal(canonicalizePathSpec(reparsedLegacy), legacyJson);

  const gate: SpatialGate = {
    name: 'alley_gate',
    entry_x_m: 4.0,
    entry_y_m: 1.8,
    exit_x_m: 5.5,
    exit_y_m: 1.8,
    corridor_left_m: 0.14,
    corridor_right_m: 0.32,
    allowed_headings_rad: [0, Math.PI],
    heading_tolerance_rad: 0.1,
    max_linear_mps: 2.1,
    pre_entry_align_m: 0.75,
  };
  const gatedSpec: SpatialPathSpec = {...legacySpec, gates: [gate]};
  const gatedJson = canonicalizePathSpec(gatedSpec);
  assert.ok(gatedJson.includes('"gates": ['));
  assert.ok(gatedJson.includes('"corridor_left_m": 0.14'));
  assert.ok(gatedJson.includes('"corridor_right_m": 0.32'));
  assert.ok(gatedJson.includes('"allowed_headings_rad": [0, 3.141593]'));
  assert.ok(gatedJson.includes('"max_linear_mps": 2.1'));
  assert.ok(gatedJson.includes('"pre_entry_align_m": 0.75'));

  const reparsed = parsePathJson(gatedJson);
  assert.equal(reparsed.gates?.length, 1);
  assert.equal(reparsed.gates?.[0].name, 'alley_gate');
  assert.equal(reparsed.gates?.[0].corridor_left_m, 0.14);
  assert.equal(reparsed.gates?.[0].corridor_right_m, 0.32);
  assert.equal(reparsed.gates?.[0].max_linear_mps, 2.1);
  assert.equal(reparsed.gates?.[0].pre_entry_align_m, 0.75);
  assert.equal(canonicalizePathSpec(reparsed), gatedJson);

  // Reversing a path preserves field-anchored gates untouched.
  const reversed = reversePathSpec(gatedSpec, 8.0);
  assert.deepEqual(reversed.gates, [gate]);

  // Fail closed on degenerate / invalid gates.
  assert.throws(
    () =>
      parsePathJson(
        JSON.stringify({
          ...legacySpec,
          gates: [{...gate, allowed_headings_rad: []}],
        }),
      ),
    PathSchemaError,
  );
  assert.throws(
    () =>
      parsePathJson(
        JSON.stringify({
          ...legacySpec,
          gates: [{...gate, exit_x_m: gate.entry_x_m, exit_y_m: gate.entry_y_m}],
        }),
      ),
    PathSchemaError,
  );
  assert.throws(
    () =>
      parsePathJson(
        JSON.stringify({
          ...legacySpec,
          gates: [{...gate, corridor_left_m: 0}],
        }),
      ),
    PathSchemaError,
  );
});

// REQ-DEV-51, REQ-DEV-57
test('HttpAutoClient.rollout posts full RolloutRequest to /api/rollout and forwards clearance_margin_m on /api/evaluate', async () => {
  const seen: Array<{url: string; body: Record<string, unknown>}> = [];
  const fakeFetch: FetchLike = async (url, init) => {
    const body = JSON.parse(String(init?.body ?? '{}')) as Record<
      string,
      unknown
    >;
    seen.push({url, body});
    return {
      ok: true,
      status: 200,
      headers: {get: () => 'application/json'},
      json: async () => ({ok: true}),
      text: async () => '{"ok":true}',
    };
  };
  const client = new HttpAutoClient('http://127.0.0.1:5806', fakeFetch);
  const spec = createMockProject().paths[0].spec;

  await client.evaluate({
    spec,
    alliance: 'blue',
    flip: 'rotate',
    clearance_margin_m: 0.08,
  });
  await client.rollout({
    spec,
    alliance: 'red',
    flip: 'mirror',
    clearance_margin_m: 0.06,
    delay_s: 0.02,
    velocity_lag_s: 0.045,
  });

  assert.equal(seen[0].url, 'http://127.0.0.1:5806/api/evaluate');
  assert.equal(seen[0].body.clearance_margin_m, 0.08);
  assert.equal(seen[1].url, 'http://127.0.0.1:5806/api/rollout');
  assert.equal(seen[1].body.alliance, 'red');
  assert.equal(seen[1].body.flip, 'mirror');
  assert.equal(seen[1].body.clearance_margin_m, 0.06);
  assert.equal(seen[1].body.delay_s, 0.02);
  assert.equal(seen[1].body.velocity_lag_s, 0.045);
});

// REQ-DEV-51, REQ-DEV-57
test('variable corridor ribbon respects asymmetric per-sample walls and falls back to waypoint/zone corridors', () => {
  const baseSpec: SpatialPathSpec = {
    version: 2,
    name: 'corridor_test',
    sample_spacing_m: 0.1,
    default_corridor_m: 0.6,
    default_max_speed_mps: 3.0,
    default_max_accel_mps2: 3.0,
    waypoints: [
      {x_m: 1.0, y_m: 4.0, heading_rad: 0},
      {x_m: 5.0, y_m: 4.0, heading_rad: 0},
    ],
    zones: [{name: 'tight_slot', s_start_m: 1.5, s_end_m: 2.5, corridor_m: 0.15}],
    obstacles: [],
    events: [],
  };
  const mkSample = (
    s_m: number,
    x_m: number,
    cL?: number,
    cR?: number,
  ): EvaluatedSample => ({
    s_m,
    t_s: s_m * 0.5,
    x_m,
    y_m: 4.0,
    heading_rad: 0,
    curvature_radpm: 0,
    speed_mps: 2.0,
    speed_limit_mps: 3.0,
    accel_mps2: 0,
    omega_radps: 0,
    wheel_grip: [0.3, 0.3, 0.3, 0.3],
    voltage_v: 12.0,
    ...(cL !== undefined ? {corridor_left_m: cL} : {}),
    ...(cR !== undefined ? {corridor_right_m: cR} : {}),
  });

  // 1. Authoritative asymmetric per-sample corridor widths (+Y is left when driving +X).
  const asymSamples = [
    mkSample(0, 1.0, 0.12, 0.48),
    mkSample(2, 3.0, 0.12, 0.48),
    mkSample(4, 5.0, 0.5, 0.2),
  ];
  const asymRibbon = computeCorridorRibbonPolygon(baseSpec, asymSamples);
  assert.equal(asymRibbon.left.length, 3);
  assert.ok(Math.abs(asymRibbon.left[1].y_m - 4.12) < 1e-6);
  assert.ok(Math.abs(asymRibbon.right[1].y_m - 3.52) < 1e-6);
  assert.ok(Math.abs(asymRibbon.left[2].y_m - 4.5) < 1e-6);
  assert.ok(Math.abs(asymRibbon.right[2].y_m - 3.8) < 1e-6);

  // 2. Fallback when backend omits per-sample fields: narrows inside tight_slot zone.
  const fallbackSamples = [
    mkSample(0, 1.0),
    mkSample(2.0, 3.0),
    mkSample(4.0, 5.0),
  ];
  const fbRibbon = computeCorridorRibbonPolygon(baseSpec, fallbackSamples);
  assert.ok(Math.abs(fbRibbon.left[0].y_m - 4.6) < 1e-6);
  assert.ok(Math.abs(fbRibbon.left[1].y_m - 4.15) < 1e-6);
  assert.ok(Math.abs(fbRibbon.right[1].y_m - 3.85) < 1e-6);
});

// REQ-DEV-57
test('swept bumper envelope preserves collided/low-clearance samples and keepout polygons convert cleanly', () => {
  const track = Array.from({length: 60}, (_, i) => ({
    x_m: 1.0 + i * 0.1,
    y_m: 4.0,
    heading_rad: i === 25 ? Math.PI / 4 : 0,
    clearance_m: i === 25 ? -0.04 : i === 26 ? 0.02 : 0.4,
    collided: i === 25,
    below_margin: i === 25 || i === 26,
  }));
  const wc: WallClearanceEvaluation = {
    min_clearance_m: -0.04,
    collided: true,
    below_margin: true,
    margin_m: 0.05,
    structure_name: 'north_barrier',
    worst_sample_index: 25,
    worst_pose: {x_m: 3.5, y_m: 4.0, yaw_rad: Math.PI / 4},
    low_clearance_spans: [
      {
        start_index: 25,
        end_index: 26,
        min_clearance_m: -0.04,
        collided: true,
        worst_sample_index: 25,
        structure_name: 'north_barrier',
      },
    ],
  };

  // Even with aggressive maxFrames = 10, collided sample 25 and low-margin 26 are never dropped.
  const env = computeSweptBumperEnvelope(track, 0.88, 0.72, wc, 10);
  const frameIndices = env.frames.map(f => f.sampleIndex);
  assert.ok(frameIndices.includes(0));
  assert.ok(frameIndices.includes(59));
  assert.ok(frameIndices.includes(25));
  assert.ok(frameIndices.includes(26));
  assert.ok(env.segments.some(seg => seg.status === 'collided'));
  assert.ok(env.segments.some(seg => seg.status === 'below_margin'));

  // Box and polygon keep-outs map accurately to 2D vertices.
  const boxKo: FieldKeepout = MOCK_FIELD_KEEPOUTS[0];
  const polyKo: FieldKeepout = MOCK_FIELD_KEEPOUTS[1];
  assert.equal(keepoutToPolygonPoints(boxKo).length, 4);
  assert.equal(keepoutToPolygonPoints(polyKo).length, 4);
});

// REQ-DEV-51, REQ-DEV-57
test('gate alliance mirror transform, canvas hit-testing, and gate/zone drag helpers behave accurately', () => {
  const project = createMockProject();
  const baseSpec = structuredClone(project.paths[0].spec);
  const placed = buildPlacedGate(baseSpec, {x_m: 5.0, y_m: 3.0}, MOCK_FIELD);
  const asymmetricGate: SpatialGate = {
    ...placed.gate,
    corridor_left_m: 0.15,
    corridor_right_m: 0.35,
  };
  const specWithGate: SpatialPathSpec = {...baseSpec, gates: [asymmetricGate]};
  const evaluation = createMockPathEvaluation(specWithGate);

  // Under Red + Mirror, gate left/right corridors swap to match SpatialPath::flipped().
  const mirrored = transformGateForAlliance(
    asymmetricGate,
    'red',
    'mirror',
  );
  assert.equal(mirrored.corridor_left_m, 0.35);
  assert.equal(mirrored.corridor_right_m, 0.15);

  // Hit-testing finds gate entry, gate exit, gate body, and zone start/end handles.
  const proj = computeFieldProjection(800, 440, MOCK_FIELD);
  const gateGeom = computeGateLaneGeometry(
    asymmetricGate,
    'blue',
    'rotate',
  )!;
  const entryPx = fieldToCanvas(gateGeom.entry.x_m, gateGeom.entry.y_m, proj);
  const hitEntry = hitTestFieldCanvas({
    px: entryPx.x,
    py: entryPx.y,
    displayPt: gateGeom.entry,
    proj,
    spec: specWithGate,
    evaluation,
    alliance: 'blue',
    flip: 'rotate',
    selection: {kind: 'gate', index: 0},
    isViewerMode: false,
  });
  assert.deepEqual(hitEntry, {kind: 'gate_entry', index: 0});

  const centerPx = fieldToCanvas(
    gateGeom.center.x_m,
    gateGeom.center.y_m,
    proj,
  );
  const hitBody = hitTestFieldCanvas({
    px: centerPx.x,
    py: centerPx.y,
    displayPt: gateGeom.center,
    proj,
    spec: specWithGate,
    evaluation,
    alliance: 'blue',
    flip: 'rotate',
    selection: null,
    isViewerMode: false,
  });
  assert.deepEqual(hitBody, {kind: 'gate_body', index: 0});

  // Endpoint drag updates entry and refuses collapsing entry onto exit.
  const movedEntry = applyGateEndpointDrag(
    specWithGate,
    0,
    'gate_entry',
    {x_m: 3.5, y_m: 3.0},
  );
  assert.equal(movedEntry.gates?.[0].entry_x_m, 3.5);
  const collapsed = applyGateEndpointDrag(
    specWithGate,
    0,
    'gate_entry',
    {x_m: asymmetricGate.exit_x_m, y_m: asymmetricGate.exit_y_m},
  );
  assert.equal(collapsed, specWithGate);

  // Body drag translates both endpoints equally.
  const translated = applyGateBodyDrag(
    specWithGate,
    0,
    {
      startBlueX: 5.0,
      startBlueY: 3.0,
      origEntryX: asymmetricGate.entry_x_m,
      origEntryY: asymmetricGate.entry_y_m,
      origExitX: asymmetricGate.exit_x_m,
      origExitY: asymmetricGate.exit_y_m,
    },
    {x_m: 6.0, y_m: 3.5},
    MOCK_FIELD,
  );
  assert.ok(
    Math.abs(
      (translated.gates?.[0].entry_x_m ?? 0) - (asymmetricGate.entry_x_m + 1.0),
    ) < 1e-6,
  );
  assert.ok(
    Math.abs(
      (translated.gates?.[0].exit_y_m ?? 0) - (asymmetricGate.exit_y_m + 0.5),
    ) < 1e-6,
  );

  // Zone placement and start/end handle dragging keep s_start_m < s_end_m.
  const {nextSpec: zonedSpec, index: zIdx} = buildPlacedZone(
    specWithGate,
    {x_m: 4.0, y_m: 4.8},
    evaluation,
  );
  const draggedZone = applyZoneHandleDrag(zonedSpec, zIdx, 'zone_start', 999);
  assert.ok(
    draggedZone.zones[zIdx].s_start_m < draggedZone.zones[zIdx].s_end_m,
  );
});

// REQ-DEV-51, REQ-DEV-57
test('drawFieldScene renders dashed ideal centerline, solid rollout, red bumper collision, keep-outs, and gates cleanly', () => {
  const project = createMockProject();
  // Route path straight across north_barrier (x=0, y=3.35) to trigger wall collision.
  const collidingSpec: SpatialPathSpec = {
    ...structuredClone(project.paths[0].spec),
    waypoints: [
      {x_m: -1.75, y_m: 3.35, heading_rad: 0, stop: true},
      {x_m: 1.75, y_m: 3.35, heading_rad: 0, stop: true},
    ],
    gates: [
      {
        name: 'north_gate',
        entry_x_m: -1.25,
        entry_y_m: 3.35,
        exit_x_m: 0.75,
        exit_y_m: 3.35,
        corridor_left_m: 0.15,
        corridor_right_m: 0.3,
        allowed_headings_rad: [0, Math.PI],
        heading_tolerance_rad: 0.08,
      },
    ],
  };
  const evaluation = createMockPathEvaluation(collidingSpec);
  const rollout = createMockRollout({
    spec: collidingSpec,
    alliance: 'blue',
    flip: 'rotate',
    clearance_margin_m: 0.05,
    delay_s: 0.0,
    velocity_lag_s: 0.03,
  });
  assert.equal(rollout.wall_clearance?.collided, true);

  const rec = makeRecordingCanvasContext();
  const telemetryClient = new PitTelemetryClient();
  const proj = computeFieldProjection(900, 480, MOCK_FIELD);
  drawFieldScene({
    ctx: rec.ctx,
    width: 900,
    height: 480,
    proj,
    pal: TEST_PALETTE,
    field: MOCK_FIELD,
    spec: collidingSpec,
    evaluation,
    rollout,
    routineEval: null,
    robotFootprint: DEFAULT_ROBOT_FOOTPRINT,
    apriltags: [],
    fieldKeepouts: MOCK_FIELD_KEEPOUTS,
    showAprilTags: false,
    showRollout: true,
    showSweptEnvelope: true,
    showKeepouts: true,
    gridSnapM: 0,
    alliance: 'blue',
    flip: 'rotate',
    selection: {kind: 'gate', index: 0},
    scrubS: 0,
    showLiveTrail: false,
    telemetry: OFFLINE_TELEMETRY,
    trail: telemetryClient.trail,
  });
  telemetryClient.dispose();

  // Dashed centerline ([7, 5]) AND solid rollout ([]) were both issued.
  assert.ok(
    rec.dashHistory.some(d => d.length === 2 && d[0] === 7 && d[1] === 5),
  );
  assert.ok(rec.dashHistory.some(d => d.length === 0));
  // Architectural keep-out hatching clipped inside each keep-out polygon.
  assert.ok(rec.getClipCount() >= MOCK_FIELD_KEEPOUTS.length);
  // Red collision outline + penetration callout + keep-out name + gate name rendered.
  assert.ok(rec.strokeStyles.includes(TEST_PALETTE.envelopeErrorStroke));
  assert.ok(rec.texts.some(t => /^Hits by \d+\.\d cm$/.test(t)));
  assert.ok(rec.texts.includes('North barrier'));
  assert.ok(rec.texts.some(t => t.includes('north_gate')));
});

// REQ-DEV-51: the field frame has Blue at +X, drawn on the right for either
// alliance; the season images show Blue on the left, so they are drawn turned
// half way round the field centre.
test('the field background puts Blue at +X and turns the season image to match', () => {
  const [width, height, marginM] = [900, 480, 0.5];
  const proj = computeFieldProjection(width, height, MOCK_FIELD);
  // The background takes no alliance, so a Red path is drawn on the same field.
  const calls: {name: string; args: number[]; fillStyle: unknown}[] = [];
  const ctx = new Proxy(makeRecordingCanvasContext().ctx, {
    get(target, key) {
      const value = Reflect.get(target, key) as unknown;
      if (typeof value !== 'function' && key !== 'drawImage') return value;
      return (...args: unknown[]) => {
        calls.push({
          name: String(key),
          args: args.filter((a): a is number => typeof a === 'number'),
          fillStyle: target.fillStyle,
        });
        if (typeof value !== 'function') return undefined;
        return (value as (...a: unknown[]) => unknown).apply(target, args);
      };
    },
    set: (target, key, value) => Reflect.set(target, key, value),
  });
  drawFieldBackground({
    ctx,
    width,
    height,
    proj,
    pal: TEST_PALETTE,
    field: MOCK_FIELD,
    gridSnapM: 0,
    fieldImage: {complete: true, naturalWidth: 1} as HTMLImageElement,
    fieldImageMarginM: marginM,
    theme: 'dark',
  });

  const image = calls.findIndex(c => c.name === 'drawImage');
  assert.ok(image >= 2);
  assert.deepEqual(calls[image - 2].args, [width / 2, height / 2]);
  assert.equal(calls[image - 1].name, 'rotate');
  assert.equal(calls[image - 1].args[0], Math.PI);
  const w = (MOCK_FIELD.length_m + 2 * marginM) * proj.scale;
  const h = (MOCK_FIELD.width_m + 2 * marginM) * proj.scale;
  assert.deepEqual(calls[image].args, [-w / 2, -h / 2, w, h]);

  const wallX = (color: string) =>
    calls.find(c => c.name === 'fillRect' && c.fillStyle === color)!.args[0];
  assert.ok(wallX(TEST_PALETTE.allianceBlue) > width / 2);
  assert.ok(wallX(TEST_PALETTE.allianceRed) < width / 2);
});

// REQ-DEV-57
test('drawFieldScene strokes the planned centerline in runs longer than its dash pattern', () => {
  const project = createMockProject();
  const spec = project.paths[0].spec;
  const evaluation = createMockPathEvaluation(spec);
  const rollout = createMockRollout({
    spec,
    alliance: 'blue',
    flip: 'rotate',
    clearance_margin_m: 0.05,
    delay_s: 0,
    velocity_lag_s: 0.03,
  });
  const rec = makeRecordingCanvasContext();
  let dash: number[] = [];
  let points = 0;
  const dashedStrokePoints: number[] = [];
  const ctx = new Proxy(rec.ctx, {
    get(target, key) {
      const value = Reflect.get(target, key) as unknown;
      if (typeof value !== 'function') return value;
      return (...args: unknown[]) => {
        if (key === 'setLineDash') dash = args[0] as number[];
        if (key === 'restore') dash = [];
        if (key === 'beginPath') points = 0;
        if (key === 'moveTo' || key === 'lineTo') points++;
        if (key === 'stroke' && dash[0] === 7 && dash[1] === 5) {
          dashedStrokePoints.push(points);
        }
        return (value as (...a: unknown[]) => unknown).apply(target, args);
      };
    },
    set: (target, key, value) => Reflect.set(target, key, value),
  });
  const telemetryClient = new PitTelemetryClient();
  drawFieldScene({
    ctx,
    width: 900,
    height: 480,
    proj: computeFieldProjection(900, 480, MOCK_FIELD),
    pal: TEST_PALETTE,
    field: MOCK_FIELD,
    spec,
    evaluation,
    rollout,
    routineEval: null,
    robotFootprint: DEFAULT_ROBOT_FOOTPRINT,
    apriltags: [],
    showAprilTags: false,
    gridSnapM: 0,
    alliance: 'blue',
    flip: 'rotate',
    selection: null,
    scrubS: 0,
    showLiveTrail: false,
    telemetry: OFFLINE_TELEMETRY,
    trail: telemetryClient.trail,
  });
  telemetryClient.dispose();
  // Runs share their joint sample; one stroke per sample pair would draw solid.
  assert.ok(dashedStrokePoints.length > 0);
  assert.ok(
    dashedStrokePoints.length < evaluation.samples.length / 4,
    `${dashedStrokePoints.length} strokes for ${evaluation.samples.length} samples`,
  );
  assert.equal(
    dashedStrokePoints.reduce((n, p) => n + p - 1, 0),
    evaluation.samples.length - 1,
  );
});

// REQ-DEV-57
test('computeEnvelopeOutline keeps only the outer boundary of the swept bumpers', () => {
  const LENGTH_M = 0.8;
  const WIDTH_M = 0.6;
  const TRAVEL_M = 2;
  const pose = (x_m: number, y_m = 0) => ({x_m, y_m, heading_rad: 0});
  const perimeter = (track: ReturnType<typeof pose>[]) =>
    computeEnvelopeOutline(
      computeSweptBumperEnvelope(track, LENGTH_M, WIDTH_M).segments,
    ).reduce((sum, {a, b}) => sum + Math.hypot(b.x_m - a.x_m, b.y_m - a.y_m), 0);

  // A straight drive sweeps one rectangle, however many poses sample it.
  const straight = Array.from({length: 21}, (_, i) => pose((TRAVEL_M * i) / 20));
  const expected = 2 * (LENGTH_M + TRAVEL_M + WIDTH_M);
  assert.ok(Math.abs(perimeter(straight) - expected) < 0.01, `${perimeter(straight)}`);

  // Driving back over the same ground, or pausing, adds no outline.
  const outAndBack = [...straight, ...straight.slice().reverse()];
  assert.ok(Math.abs(perimeter(outAndBack) - expected) < 0.01, `${perimeter(outAndBack)}`);
  const paused = [...straight, pose(TRAVEL_M), pose(TRAVEL_M)];
  assert.ok(Math.abs(perimeter(paused) - expected) < 0.01, `${perimeter(paused)}`);
});

// REQ-DEV-51, REQ-DEV-57
test('SSR renders FieldCanvas rollout legend, Gate/Zone tools, GateInspector, and wall/rollout WarningsPanel', () => {
  const project = createMockProject();
  const spec: SpatialPathSpec = {
    ...structuredClone(project.paths[0].spec),
    gates: [
      {
        name: 'corridor_gate',
        entry_x_m: 3.0,
        entry_y_m: 4.1,
        exit_x_m: 4.6,
        exit_y_m: 4.1,
        corridor_left_m: 0.16,
        corridor_right_m: 0.28,
        allowed_headings_rad: [0, Math.PI],
        heading_tolerance_rad: 0.08,
      },
    ],
  };
  const evaluation = createMockPathEvaluation(spec);
  const rollout = createMockRollout({
    spec,
    alliance: 'blue',
    flip: 'rotate',
    clearance_margin_m: 0.05,
    delay_s: 0.01,
    velocity_lag_s: 0.03,
  });
  const telemetryClient = new PitTelemetryClient();
  const canvasHtml = renderToStaticMarkup(
    React.createElement(FieldCanvas, {
      field: MOCK_FIELD,
      spec,
      evaluation,
      rollout,
      routineEval: null,
      robotFootprint: DEFAULT_ROBOT_FOOTPRINT,
      apriltags: [],
      fieldKeepouts: MOCK_FIELD_KEEPOUTS,
      alliance: 'blue',
      flip: 'rotate',
      theme: 'light',
      tool: 'select',
      selection: null,
      scrubS: 0,
      isPlaying: false,
      playbackSpeed: 1,
      gridSnapM: 0,
      angleSnap: false,
      showAprilTags: false,
      canUndo: false,
      canRedo: false,
      isViewerMode: false,
      showLiveTrail: false,
      telemetry: OFFLINE_TELEMETRY,
      telemetryClient,
      defaultActionName: 'intake_on',
      onToolChange: noop,
      onSelect: noop,
      onScrubSChange: noop,
      onTogglePlay: noop,
      onPlaybackSpeedChange: noop,
      onGridSnapChange: noop,
      onToggleAngleSnap: noop,
      onToggleAprilTags: noop,
      onReversePath: noop,
      onUndo: noop,
      onRedo: noop,
      onMutateSpec: noop,
      onRequestStampPose: noop,
    }),
  );
  telemetryClient.dispose();

  assert.ok(canvasHtml.includes('data-testid="add-gate-tool"'), canvasHtml);
  assert.ok(canvasHtml.includes('data-testid="add-zone-tool"'), canvasHtml);
  assert.ok(canvasHtml.includes('data-testid="field-rollout-legend"'), canvasHtml);
  assert.match(canvasHtml, /Planned \d+\.\d\ds/);
  assert.match(canvasHtml, /Predicted \d+\.\d\ds/);

  const gateInspectorHtml = renderToStaticMarkup(
    React.createElement(RightInspector, {
      spec,
      evaluation,
      rollout,
      routine: project.routines[0],
      routineValidation: null,
      routineEval: null,
      paths: project.paths,
      poses: project.poses,
      actions: project.actions,
      subsystems: project.subsystems,
      baseDynamics: project.dynamics,
      dynamicsOverride: {},
      alliance: 'blue',
      selection: {kind: 'gate', index: 0},
      isViewerMode: false,
      onMutateSpec: noop,
      onDynamicsOverrideChange: noop,
      onInsertWaypointAfter: noop,
      onUpdateStep: noop,
      onRequestDeleteSelection: noop,
    }),
  );
  assert.ok(gateInspectorHtml.includes('Spatial Gate'), gateInspectorHtml);
  assert.ok(gateInspectorHtml.includes('data-testid="gate-inspector"'), gateInspectorHtml);
  assert.ok(gateInspectorHtml.includes('corridor_gate'), gateInspectorHtml);

  const warningsHtml = renderToStaticMarkup(
    React.createElement(WarningsPanel, {
      loadWarnings: [],
      evaluation: {
        ...evaluation,
        warnings: [
          {
            kind: 'wall_collision',
            s_m: 2.1,
            clearance_m: -0.08,
            structure_name: 'north_barrier',
            message: 'Wall collision with north_barrier (-8.0 cm)',
          },
          {
            kind: 'wall_low_clearance',
            s_m: 3.4,
            clearance_m: 0.02,
            structure_name: 'south_divider',
            message: 'Low clearance to south_divider (2.0 cm)',
          },
        ],
      },
      rollout: {
        ...rollout,
        finished: false,
        any_fallback: true,
        warnings: [
          {
            kind: 'rollout_did_not_finish',
            s_m: 6.2,
            message: 'MPCC rollout did not reach final waypoint within tick budget',
          },
          {
            kind: 'rollout_used_fallback',
            s_m: 4.1,
            message: 'MPCC controller fell back to pursuit on 3 ticks',
          },
        ],
      },
      routineEval: null,
      onScrubToS: noop,
      onSelectStep: noop,
    }),
  );
  assert.ok(warningsHtml.includes('data-tone="error"'), warningsHtml);
  assert.ok(warningsHtml.includes('Wall collision with north_barrier'), warningsHtml);
  assert.ok(warningsHtml.includes('Low clearance to south_divider'), warningsHtml);
  assert.ok(warningsHtml.includes('4 notices'), warningsHtml);
});

// REQ-DEV-51: C4 — physical AprilTags and live telemetry stay in native
// physical field coordinates on Red alliance; replay mode flips Blue waypoints.
test('AprilTags and live telemetry do not flip on Red alliance, while replay telemetry flips', () => {
  const proj = computeFieldProjection(900, 480, MOCK_FIELD);
  const recordTranslates = (fn: (ctx: CanvasRenderingContext2D) => void) => {
    const translates: Array<[number, number]> = [];
    const ctx = new Proxy(makeRecordingCanvasContext().ctx, {
      get(target, key) {
        const value = Reflect.get(target, key) as unknown;
        if (typeof value !== 'function') return value;
        return (...args: unknown[]) => {
          if (key === 'translate') translates.push([Number(args[0]), Number(args[1])]);
          return (value as (...a: unknown[]) => unknown).apply(target, args);
        };
      },
      set: (target, key, value) => Reflect.set(target, key, value),
    });
    fn(ctx);
    return translates;
  };

  const tagExpected = fieldToCanvas(4.0, 1.0, proj);
  const tagTranslates = recordTranslates(ctx =>
    drawAprilTags({
      ctx,
      proj,
      pal: TEST_PALETTE,
      apriltags: [
        {id: 7, x_m: 4.0, y_m: 1.0, z_m: 1.2, yaw_rad: 0.25},
        {id: 99, x_m: Number.NaN, y_m: 0, z_m: 1, yaw_rad: 0},
      ],
      placedLabels: [],
    }),
  );
  assert.equal(tagTranslates.length, 1);
  assert.ok(Math.abs(tagTranslates[0][0] - tagExpected.x) < 1e-6);
  assert.ok(Math.abs(tagTranslates[0][1] - tagExpected.y) < 1e-6);

  const liveClient = new PitTelemetryClient();
  liveClient.trail.push(-4.0, -1.0, 0.5, 100);
  const liveState: TelemetryConnectionState = {
    status: 'connected',
    target: 'ws://127.0.0.1:5800/telemetry',
    age_ms: 10,
    latest_pose: {
      x_m: -4.0,
      y_m: -1.0,
      yaw_rad: 0.5,
      pose_std_m: 0.02,
      valid: true,
      received_at_ms: 100,
      source: 'test_live',
    },
    error: null,
    mode: 'live',
  };
  const drawTel = (state: TelemetryConnectionState) =>
    recordTranslates(ctx =>
      drawLiveTelemetryOverlay({
        ctx,
        proj,
        pal: TEST_PALETTE,
        fp: DEFAULT_ROBOT_FOOTPRINT,
        halfLenM: 0.44,
        halfWidM: 0.44,
        alliance: 'red',
        flip: 'rotate',
        showLiveTrail: true,
        telemetry: state,
        trail: liveClient.trail,
      }),
    );
  const liveExp = fieldToCanvas(-4.0, -1.0, proj);
  const liveT = drawTel(liveState);
  assert.equal(liveT.length, 1);
  assert.ok(Math.abs(liveT[0][0] - liveExp.x) < 1e-6 && Math.abs(liveT[0][1] - liveExp.y) < 1e-6);

  const replayExp = fieldToCanvas(4.0, 1.0, proj);
  const replayT = drawTel({...liveState, mode: 'replay'});
  assert.equal(replayT.length, 1);
  assert.ok(Math.abs(replayT[0][0] - replayExp.x) < 1e-6 && Math.abs(replayT[0][1] - replayExp.y) < 1e-6);

  assert.equal(drawTel({...liveState, latest_pose: {...liveState.latest_pose!, x_m: Number.NaN}}).length, 0);
  liveClient.dispose();
});

// REQ-DEV-51: H1, H3, H5 — wheel zoom anchoring, hit-test paint order/handles,
// and rigid gate body wall-drag.
test('wheel zoom anchors around cursor, hit-testing respects paint order, and gate body drags rigidly', () => {
  const initialView = {zoom: 1, panX: 120, panY: -40};
  // Horizontal swipe (deltaY === 0) must be a no-op.
  assert.equal(computeWheelZoomView(initialView, 0, 0, 300, 200, 900, 480, MOCK_FIELD), initialView);
  // Zooming in keeps the field point under cursor (300, 200) fixed on screen.
  const zoomed = computeWheelZoomView(initialView, -80, 0, 300, 200, 900, 480, MOCK_FIELD);
  assert.ok(zoomed.zoom > 1);
  const pBefore = computeFieldProjection(900, 480, MOCK_FIELD, initialView.zoom, initialView.panX, initialView.panY);
  const pAfter = computeFieldProjection(900, 480, MOCK_FIELD, zoomed.zoom, zoomed.panX, zoomed.panY);
  const fxBefore = (300 - pBefore.originX) / pBefore.scale;
  const fxAfter = (300 - pAfter.originX) / pAfter.scale;
  assert.ok(Math.abs(fxBefore - fxAfter) < 1e-3, `cursor drift: ${fxBefore} vs ${fxAfter}`);

  const spec: SpatialPathSpec = {
    version: 2,
    name: 'hit_order_test',
    sample_spacing_m: 0.25,
    default_corridor_m: 0.4,
    default_max_speed_mps: 3.0,
    default_max_accel_mps2: 3.0,
    waypoints: [
      {x_m: -2.0, y_m: 0.0, heading_rad: 0},
      {x_m: 2.0, y_m: 0.0, heading_rad: 0},
      {x_m: -2.0, y_m: 0.0, heading_rad: Math.PI / 2},
    ],
    zones: [{name: 'start_zone', s_start_m: 0, s_end_m: 1.5, max_speed_mps: 1.5}],
    obstacles: [],
    events: [],
    gates: [
      {
        name: 'gate_at_w2',
        entry_x_m: 2.0,
        entry_y_m: 0.0,
        exit_x_m: 3.5,
        exit_y_m: 0.0,
        corridor_left_m: 0.25,
        corridor_right_m: 0.25,
        allowed_headings_rad: [0],
      },
    ],
  };
  const evaluation = createMockPathEvaluation(spec);
  const proj = computeFieldProjection(900, 480, MOCK_FIELD);
  const w1Px = fieldToCanvas(-2.0, 0.0, proj);
  const w2Px = fieldToCanvas(2.0, 0.0, proj);
  const hit = (px: number, py: number, displayPt: {x_m: number; y_m: number}, selection: Parameters<typeof hitTestFieldCanvas>[0]['selection']) =>
    hitTestFieldCanvas({px, py, displayPt, proj, spec, evaluation, alliance: 'blue', flip: 'rotate', selection, isViewerMode: false});

  // Unselected zone S at s=0 never shadows W1/W3; topmost W3 wins.
  assert.deepEqual(hit(w1Px.x, w1Px.y, {x_m: -2, y_m: 0}, null), {kind: 'waypoint', index: 2});
  // Selected zone 0 prioritizes its S handle.
  assert.deepEqual(hit(w1Px.x, w1Px.y, {x_m: -2, y_m: 0}, {kind: 'zone', index: 0}), {kind: 'zone_start', index: 0});
  // Unselected gate at W2 never shadows W2.
  assert.deepEqual(hit(w2Px.x, w2Px.y, {x_m: 2, y_m: 0}, null), {kind: 'waypoint', index: 1});
  // Heading tip is separated from tangent handle and wins when clicked.
  assert.deepEqual(hit(w1Px.x + WAYPOINT_HEADING_SELECTED_LEN_PX, w1Px.y, {x_m: -1.5, y_m: 0}, {kind: 'waypoint', index: 0}), {kind: 'heading', index: 0});
  assert.equal(hit(w1Px.x + TANGENT_HANDLE_MIN_LEN_PX + 10, w1Px.y, {x_m: -0.9, y_m: 0}, {kind: 'waypoint', index: 0}).kind, 'tangent');

  // Rigid gate body drag against -X/+Y walls preserves exact length and angle.
  const diagGate: SpatialGate = {
    name: 'diag_gate',
    entry_x_m: -6.0,
    entry_y_m: 2.0,
    exit_x_m: -7.2,
    exit_y_m: 2.9,
    corridor_left_m: 0.2,
    corridor_right_m: 0.2,
    allowed_headings_rad: [0],
  };
  const origLen = Math.hypot(diagGate.exit_x_m - diagGate.entry_x_m, diagGate.exit_y_m - diagGate.entry_y_m);
  const origAngle = Math.atan2(diagGate.exit_y_m - diagGate.entry_y_m, diagGate.exit_x_m - diagGate.entry_x_m);
  const specWithGate: SpatialPathSpec = {...spec, gates: [diagGate]};
  const dragged = applyGateBodyDrag(
    specWithGate,
    0,
    {startBlueX: -6.6, startBlueY: 2.45, origEntryX: diagGate.entry_x_m, origEntryY: diagGate.entry_y_m, origExitX: diagGate.exit_x_m, origExitY: diagGate.exit_y_m},
    {x_m: -12.0, y_m: 8.0},
    MOCK_FIELD,
  );
  const g = dragged.gates![0];
  assert.ok(Math.abs(Math.hypot(g.exit_x_m - g.entry_x_m, g.exit_y_m - g.entry_y_m) - origLen) < 1e-3);
  assert.ok(Math.abs(Math.atan2(g.exit_y_m - g.entry_y_m, g.exit_x_m - g.entry_x_m) - origAngle) < 1e-3);
  const noOp = applyGateBodyDrag(
    dragged,
    0,
    {startBlueX: g.entry_x_m, startBlueY: g.entry_y_m, origEntryX: g.entry_x_m, origEntryY: g.entry_y_m, origExitX: g.exit_x_m, origExitY: g.exit_y_m},
    {x_m: g.entry_x_m - 3.0, y_m: g.entry_y_m + 3.0},
    MOCK_FIELD,
  );
  assert.equal(noOp, dragged);
});

// REQ-DEV-51, REQ-DEV-57: H6, H7, M2, M6 — custom upload orientation/aspect,
// keepout finiteness & viewport-clamped hatch, multi-keepout highlights,
// envelope severity tie-break, gate heading wrap, corridor slicing/mitering,
// rollout batching, and TractionStrip ticks/voltage.
test('field background aspect, keepout finiteness/clamping, envelope severity, gate wrap, and TractionStrip ticks', () => {
  const [width, height] = [900, 480];
  const proj = computeFieldProjection(width, height, MOCK_FIELD);
  const recordBg = (overrides: Partial<Parameters<typeof drawFieldBackground>[0]>) => {
    const calls: Array<{name: string; args: number[]}> = [];
    const ctx = new Proxy(makeRecordingCanvasContext().ctx, {
      get(target, key) {
        const value = Reflect.get(target, key) as unknown;
        if (typeof value !== 'function') return value;
        return (...args: unknown[]) => {
          calls.push({name: String(key), args: args.filter((a): a is number => typeof a === 'number')});
          return (value as (...a: unknown[]) => unknown).apply(target, args);
        };
      },
      set: (target, key, value) => Reflect.set(target, key, value),
    });
    drawFieldBackground({
      ctx, width, height, proj, pal: TEST_PALETTE, field: MOCK_FIELD,
      gridSnapM: 0, fieldImage: null,
      fieldImageMarginM: 0, theme: 'light', ...overrides,
    });
    return calls;
  };
  const customCalls = recordBg({
    fieldImage: {complete: true, naturalWidth: 1000, naturalHeight: 1000} as HTMLImageElement,
    fieldImageIsCustom: true,
  });
  const customDraw = customCalls.find(c => c.name === 'drawImage')!;
  assert.equal(customCalls.some(c => c.name === 'rotate'), false);
  assert.ok(Math.abs(customDraw.args[2] - customDraw.args[3]) < 1e-6);

  const presetCalls = recordBg({
    fieldImage: {complete: true, naturalWidth: 2000, naturalHeight: 1000} as HTMLImageElement,
    fieldImageIsCustom: false,
    fieldImageDimensionsM: {length_m: 17.55, width_m: 8.05},
  });
  const presetDraw = presetCalls.find(c => c.name === 'drawImage')!;
  assert.ok(Math.abs(presetDraw.args[2] - 17.55 * proj.scale) < 1e-6);
  assert.ok(Math.abs(presetDraw.args[3] - 8.05 * proj.scale) < 1e-6);

  // H7: non-finite/non-positive box keepouts fail closed & huge hatch is viewport-clamped.
  assert.deepEqual(keepoutToPolygonPoints({name: 'nan', kind: 'box', x_m: Number.NaN, y_m: 0, length_m: 1, width_m: 1, yaw_rad: 0}), []);
  assert.deepEqual(keepoutToPolygonPoints({name: 'zero', kind: 'box', x_m: 0, y_m: 0, length_m: 0, width_m: 1, yaw_rad: 0}), []);
  let moveCount = 0;
  const rec = makeRecordingCanvasContext();
  const countingCtx = new Proxy(rec.ctx, {
    get(target, key) {
      const value = Reflect.get(target, key) as unknown;
      if (typeof value !== 'function') return value;
      return (...args: unknown[]) => {
        if (key === 'moveTo') moveCount++;
        return (value as (...a: unknown[]) => unknown).apply(target, args);
      };
    },
    set: (target, key, value) => Reflect.set(target, key, value),
  });
  const wc: WallClearanceEvaluation = {
    min_clearance_m: -0.05, collided: true, below_margin: true, margin_m: 0.05,
    structure_name: 'primary_wall', worst_sample_index: 1,
    worst_pose: {x_m: 0, y_m: 0, yaw_rad: 0},
    low_clearance_spans: [
      {start_index: 1, end_index: 2, min_clearance_m: -0.05, collided: true, worst_sample_index: 1, structure_name: 'primary_wall'},
      {start_index: 5, end_index: 6, min_clearance_m: 0.01, collided: false, worst_sample_index: 5, structure_name: 'secondary_post'},
    ],
  };
  drawFieldKeepouts({
    ctx: countingCtx, proj, pal: TEST_PALETTE,
    keepouts: [
      {name: 'primary_wall', kind: 'box', x_m: 0, y_m: 0, length_m: 20000, width_m: 20000, yaw_rad: 0},
      {name: 'secondary_post', kind: 'box', x_m: 2, y_m: 1, length_m: 0.6, width_m: 0.6, yaw_rad: 0},
    ],
    wallClearance: wc, viewportWidth: 800, viewportHeight: 400, placedLabels: [],
  });
  assert.ok(moveCount < 400, `hatch not viewport-clamped: ${moveCount}`);
  assert.ok(rec.texts.includes('Primary wall') && rec.texts.includes('Secondary post'));

  // M6: envelope severity tie-break keeps collided outer boundary over earlier clear hull.
  const clearSeg = computeSweptBumperEnvelope([{x_m: 0, y_m: 0, heading_rad: 0}, {x_m: 1, y_m: 0, heading_rad: 0}], 0.8, 0.6).segments[0];
  const outline = computeEnvelopeOutline([clearSeg, {...clearSeg, sampleIndex: 1, status: 'collided'}]);
  assert.ok(outline.length > 0 && outline.every(e => e.status === 'collided'));

  // M6: gate wraps 2*pi traversal heading to (0°), never (360°).
  const gateRec = makeRecordingCanvasContext();
  drawSpatialGates({
    ctx: gateRec.ctx, proj, pal: TEST_PALETTE,
    spec: {
      ...createMockProject().paths[0].spec,
      gates: [{name: 'wrap_gate', entry_x_m: 0, entry_y_m: 0, exit_x_m: 1.5, exit_y_m: 0, corridor_left_m: 0.2, corridor_right_m: 0.2, allowed_headings_rad: [0]}],
    },
    gateTraversals: [{gate_index: 0, name: 'wrap_gate', s_enter_m: 0, s_exit_m: 1.5, forward: true, selected_heading_rad: 2 * Math.PI}],
    alliance: 'red', flip: 'rotate', selection: null, placedLabels: [],
  });
  assert.ok(gateRec.texts.some(t => t.includes('(0°)')));
  assert.equal(gateRec.texts.some(t => t.includes('360°')), false);

  // M6: corridor slice interpolation, tight-curvature inner clamp, & batched rollout strokes.
  const straightSpec: SpatialPathSpec = {
    version: 2, name: 'slice_test', sample_spacing_m: 0.5, default_corridor_m: 0.5,
    default_max_speed_mps: 3, default_max_accel_mps2: 3,
    waypoints: [{x_m: 0, y_m: 0, heading_rad: 0}, {x_m: 4, y_m: 0, heading_rad: 0}],
    zones: [], obstacles: [], events: [],
  };
  const sparseSamples: EvaluatedSample[] = [0, 2, 4].map(x => ({
    s_m: x, t_s: x * 0.5, x_m: x, y_m: 0, heading_rad: 0, curvature_radpm: 0,
    speed_mps: 2, speed_limit_mps: 3, accel_mps2: 0, omega_radps: 0,
    wheel_grip: [0.3, 0.3, 0.3, 0.3], voltage_v: 12,
  }));
  const narrowSlice = sliceCorridorRibbon(computeCorridorRibbonPolygon(straightSpec, sparseSamples), sparseSamples, 0.5, 1.5);
  assert.equal(narrowSlice.left.length, 2);
  assert.ok(Math.abs(narrowSlice.left[0].x_m - 0.5) < 1e-6 && Math.abs(narrowSlice.left[1].x_m - 1.5) < 1e-6);

  const curvedRibbon = computeCorridorRibbonPolygon(straightSpec, sparseSamples.map((s, idx) => ({...s, curvature_radpm: idx === 1 ? 5.0 : 0})));
  assert.ok(curvedRibbon.left[1].y_m < 0.2 && Math.abs(curvedRibbon.right[1].y_m - -0.5) < 1e-6);

  const rollout = createMockRollout({spec: straightSpec, alliance: 'blue', flip: 'rotate', clearance_margin_m: 0.05, delay_s: 0, velocity_lag_s: 0.03});
  const rolloutRec = makeRecordingCanvasContext();
  drawRolloutTrack({ctx: rolloutRec.ctx, proj, pal: TEST_PALETTE, rollout, isEvalStale: false});
  assert.ok(rolloutRec.strokeStyles.length < rollout.samples.length / 2);

  // M2: dynamic arc tick spacing and voltage Y-axis expansion.
  assert.ok(computeArcTickStepM(24, 240) >= 5);
  assert.ok(computeArcTickStepM(0.6, 360) <= 0.25);
  assert.deepEqual(computeFiniteVoltageRangeV([{voltage_v: 12.1}, {voltage_v: Number.NaN}]), {minV: 8, maxV: 13});
  assert.deepEqual(computeFiniteVoltageRangeV([{voltage_v: 13.6}, {voltage_v: 7.4}]), {minV: 7, maxV: 14});
});

// REQ-DEV-14
test('a label moves off the path it would have covered', () => {
  const labelY = (path: {x: number; y: number}[]) => {
    let y = NaN;
    const ctx = new Proxy(makeRecordingCanvasContext().ctx, {
      get: (target, key) =>
        key === 'fillText'
          ? (_text: string, _x: number, atY: number) => {
              y = atY;
            }
          : Reflect.get(target, key),
      set: (target, key, value) => Reflect.set(target, key, value),
    });
    const placed: Parameters<typeof reservePathSpace>[1] = [];
    reservePathSpace(path, placed);
    drawLabel(ctx, TEST_PALETTE, 'W1', 100, 100, '#fff', 'center', placed);
    return y;
  };
  assert.equal(labelY([]), 100);
  const line = Array.from({length: 21}, (_, i) => ({x: i * 10, y: 100}));
  assert.ok(Math.abs(labelY(line) - 100) >= 18);
});

// REQ-DEV-14
test('the field names only the point that is selected', () => {
  const project = createMockProject();
  const spec = project.paths[0].spec;
  const textsWith = (selection: Parameters<typeof drawFieldScene>[0]['selection']) => {
    const rec = makeRecordingCanvasContext();
    const telemetryClient = new PitTelemetryClient();
    drawFieldScene({
      ctx: rec.ctx, width: 900, height: 480,
      proj: computeFieldProjection(900, 480, MOCK_FIELD),
      pal: TEST_PALETTE, field: MOCK_FIELD, spec,
      evaluation: createMockPathEvaluation(spec), rollout: null,
      routineEval: null, robotFootprint: DEFAULT_ROBOT_FOOTPRINT,
      apriltags: [], fieldKeepouts: [], showAprilTags: false,
      showRollout: false, showSweptEnvelope: false, showKeepouts: false,
      gridSnapM: 0, alliance: 'blue', flip: 'rotate', selection, scrubS: 0,
      showLiveTrail: false, telemetry: OFFLINE_TELEMETRY,
      trail: telemetryClient.trail,
    });
    telemetryClient.dispose();
    return rec.texts;
  };
  const isWaypointName = (t: string) => /^W\d/.test(t);
  assert.deepEqual(textsWith(null).filter(isWaypointName), []);
  assert.ok(!textsWith(null).includes(spec.events[0].name));
  assert.equal(
    textsWith({kind: 'waypoint', index: 1}).filter(isWaypointName).length,
    1,
  );
  assert.ok(textsWith({kind: 'event', index: 0}).includes(spec.events[0].name));
});
