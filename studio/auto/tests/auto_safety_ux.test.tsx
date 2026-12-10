// Unit & SSR tests for Studio Auto Builder disk-conflict protection,
// POST /api/reload client support, and dynamic autonomous_period_s budget.

import assert from 'node:assert/strict';
import {test} from 'node:test';
import React from 'react';
import {renderToStaticMarkup} from 'react-dom/server';

import {HttpAutoClient, type FetchLike} from '../web/src/api_client';
import {DiskConflictBanner} from '../web/src/components/ConflictBanner';
import {
  cycleTimeTone,
  HeaderBar,
  type HeaderBarProps,
} from '../web/src/components/HeaderBar';
import {evaluateRoutineOffline} from '../web/src/demo_routine_eval';
import {
  createDemoProject,
  DEMO_DYNAMICS,
  DEMO_FIELD,
  evaluatePathOffline,
} from '../web/src/demo_solver';
import {resolveAutonomousPeriodS} from '../web/src/path_helpers';
import type {TelemetryConnectionState} from '../web/src/types';

const noop = () => {};

const OFFLINE_TELEMETRY: TelemetryConnectionState = {
  status: 'offline',
  target: '',
  age_ms: null,
  latest_pose: null,
  error: null,
  mode: 'live',
};

const makeHeaderProps = (
  overrides: Partial<HeaderBarProps> = {},
): HeaderBarProps => ({
  routineName: 'center_two_cycle',
  pathName: 'center_cycle',
  filePath: 'trajectories/center_cycle.path.json',
  mode: 'workspace',
  hasProject: true,
  hasBackendError: false,
  isDirty: false,
  isSaving: false,
  cycleDurationS: 5.0,
  telemetry: OFFLINE_TELEMETRY,
  robotManifest: null,
  localConfigSha256: '',
  alliance: 'blue',
  theme: 'light',
  onSave: noop,
  onReload: noop,
  onAllianceChange: noop,
  onThemeToggle: noop,
  onOpenPitDialog: noop,
  ...overrides,
});

// REQ-DEV-14
test('HeaderBar displays configured 20.00 s budget and falls back to 15.00 s when omitted', () => {
  assert.equal(resolveAutonomousPeriodS(20), 20);
  assert.equal(resolveAutonomousPeriodS(undefined), 15);
  assert.equal(resolveAutonomousPeriodS(0), 15);
  assert.equal(resolveAutonomousPeriodS(-10), 15);
  assert.equal(resolveAutonomousPeriodS(Number.NaN), 15);
  assert.equal(resolveAutonomousPeriodS(121), 15);

  // Cycle time warning/error thresholds follow the configured budget.
  assert.equal(cycleTimeTone(18.0, 20.0), 'normal');
  assert.equal(cycleTimeTone(19.6, 20.0), 'warn');
  assert.equal(cycleTimeTone(20.1, 20.0), 'error');
  assert.equal(cycleTimeTone(16.0), 'error');
  assert.equal(cycleTimeTone(14.7), 'warn');

  const html20 = renderToStaticMarkup(
    React.createElement(
      HeaderBar,
      makeHeaderProps({autonomousPeriodS: 20, routineDurationS: 18.25}),
    ),
  );
  assert.ok(html20.includes('of 20.00 s'), html20);
  assert.ok(html20.includes('data-tone="normal"'), html20);
  assert.ok(html20.includes('data-testid="reload-button"'), html20);

  const htmlDefault = renderToStaticMarkup(
    React.createElement(
      HeaderBar,
      makeHeaderProps({autonomousPeriodS: undefined, routineDurationS: 16.0}),
    ),
  );
  assert.ok(htmlDefault.includes('of 15.00 s'), htmlDefault);
  assert.ok(htmlDefault.includes('data-tone="error"'), htmlDefault);

  // Demo mode hides the workspace disk Reload button.
  const htmlDemo = renderToStaticMarkup(
    React.createElement(HeaderBar, makeHeaderProps({mode: 'demo'})),
  );
  assert.ok(!htmlDemo.includes('data-testid="reload-button"'));
});

// REQ-DEV-14
test('offline path and routine evaluators honor 20 s budget and fall back to 15 s', () => {
  const proj20 = {...createDemoProject(), autonomous_period_s: 20.0};
  const projDefault = {...createDemoProject(), autonomous_period_s: undefined};

  const r18On20 = evaluateRoutineOffline(
    proj20,
    {steps: ['wait 18.0']},
    evaluatePathOffline,
  );
  assert.equal(r18On20.ok, true);
  if (r18On20.ok) {
    assert.ok(!r18On20.warnings.some(w => w.kind === 'cycle_over_budget'));
  }

  const r21On20 = evaluateRoutineOffline(
    proj20,
    {steps: ['wait 21.0']},
    evaluatePathOffline,
  );
  assert.equal(r21On20.ok, true);
  if (r21On20.ok) {
    const warn = r21On20.warnings.find(w => w.kind === 'cycle_over_budget');
    assert.ok(warn);
    assert.ok(warn.message.includes('20.00 s'), warn.message);
  }

  const r18OnDefault = evaluateRoutineOffline(
    projDefault,
    {steps: ['wait 18.0']},
    evaluatePathOffline,
  );
  assert.equal(r18OnDefault.ok, true);
  if (r18OnDefault.ok) {
    const warn = r18OnDefault.warnings.find(w => w.kind === 'cycle_over_budget');
    assert.ok(warn);
    assert.ok(warn.message.includes('15.00 s'), warn.message);
  }

  const slowSpec = {
    ...proj20.paths[0].spec,
    waypoints: [
      {x_m: 1.5, y_m: 2.0, heading_rad: 0, stop: true, stop_dwell_s: 16.5},
      {x_m: 3.5, y_m: 2.0, heading_rad: 0, stop: true, stop_dwell_s: 0},
    ],
    zones: [],
    obstacles: [],
    events: [],
  };
  const pDefault = evaluatePathOffline(
    slowSpec,
    'blue',
    DEMO_FIELD,
    DEMO_DYNAMICS,
  );
  assert.equal(pDefault.ok, true);
  if (pDefault.ok) {
    const warn = pDefault.warnings.find(w => w.kind === 'cycle_over_budget');
    assert.ok(warn);
    assert.ok(warn.message.includes('15.00 s'), warn.message);
  }

  const p20 = evaluatePathOffline(
    slowSpec,
    'blue',
    DEMO_FIELD,
    DEMO_DYNAMICS,
    undefined,
    'rotate',
    20.0,
  );
  assert.equal(p20.ok, true);
  if (p20.ok) {
    assert.ok(!p20.warnings.some(w => w.kind === 'cycle_over_budget'));
  }
});

// REQ-SAFE-35, REQ-DEV-14
test('HttpAutoClient parses 409 disk_conflict, forwards force:true, and posts /api/reload', async () => {
  const seen: {url: string; method?: string; body?: string; contentType?: string}[] = [];
  const fakeFetch: FetchLike = async (url, init) => {
    const headers = (init?.headers ?? {}) as Record<string, string>;
    seen.push({
      url,
      method: init?.method,
      body: typeof init?.body === 'string' ? init.body : undefined,
      contentType: headers['Content-Type'],
    });
    if (url.endsWith('/api/reload')) {
      const proj = {...createDemoProject(), ok: true, autonomous_period_s: 20.0};
      return {
        ok: true,
        status: 200,
        headers: {get: () => 'application/json; charset=utf-8'},
        json: async () => proj,
        text: async () => JSON.stringify(proj),
      };
    }
    const parsed = init?.body ? JSON.parse(String(init.body)) : {};
    if (parsed.force === true) {
      const okPayload = {
        ok: true,
        file_path: 'trajectories/center_cycle.path.json',
        canonical_json: '{}',
        sha256: 'bbbbbbbb',
        config_sha256: 'cccccccc',
      };
      return {
        ok: true,
        status: 200,
        headers: {get: () => 'application/json; charset=utf-8'},
        json: async () => okPayload,
        text: async () => JSON.stringify(okPayload),
      };
    }
    const conflictPayload = {
      ok: false,
      code: 'disk_conflict',
      error: 'trajectories/center_cycle.path.json changed on disk since it was loaded',
      path: 'trajectories/center_cycle.path.json',
      expected_sha256: '11111111aaaa',
      actual_sha256: '22222222bbbb',
    };
    return {
      ok: false,
      status: 409,
      headers: {get: () => 'application/json; charset=utf-8'},
      json: async () => conflictPayload,
      text: async () => JSON.stringify(conflictPayload),
    };
  };

  const client = new HttpAutoClient('http://127.0.0.1:5806', fakeFetch);
  const spec = createDemoProject().paths[0].spec;

  const conflictRes = await client.savePath({
    file_path: 'trajectories/center_cycle.path.json',
    spec,
  });
  assert.equal(conflictRes.ok, false);
  if (!conflictRes.ok) {
    assert.equal(conflictRes.code, 'disk_conflict');
    assert.equal(conflictRes.path, 'trajectories/center_cycle.path.json');
    assert.equal(conflictRes.expected_sha256, '11111111aaaa');
    assert.equal(conflictRes.actual_sha256, '22222222bbbb');
  }

  const forcedRes = await client.savePath({
    file_path: 'trajectories/center_cycle.path.json',
    spec,
    force: true,
  });
  assert.equal(forcedRes.ok, true);
  assert.equal(JSON.parse(seen[1].body ?? '{}').force, true);

  const reloadRes = await client.reload();
  assert.equal(reloadRes.ok, true);
  if (reloadRes.ok) {
    assert.equal(reloadRes.autonomous_period_s, 20.0);
  }
  assert.equal(seen[2].method, 'POST');
  assert.equal(seen[2].contentType, 'application/json');

  // DiskConflictBanner renders explicit Reload from disk and Overwrite disk actions.
  const bannerHtml = renderToStaticMarkup(
    React.createElement(DiskConflictBanner, {
      conflict: {
        kind: 'path',
        path: 'trajectories/center_cycle.path.json',
        error: 'changed on disk since it was loaded',
        expected_sha256: '11111111aaaa',
        actual_sha256: '22222222bbbb',
      },
      isBusy: false,
      onReloadFromDisk: noop,
      onOverwriteDisk: noop,
    }),
  );
  assert.ok(bannerHtml.includes('data-testid="disk-conflict-banner"'), bannerHtml);
  assert.ok(bannerHtml.includes('Reload from disk'), bannerHtml);
  assert.ok(bannerHtml.includes('Overwrite disk'), bannerHtml);
  assert.ok(bannerHtml.includes('trajectories/center_cycle.path.json'), bannerHtml);
  assert.ok(bannerHtml.includes('22222222'), bannerHtml);
  assert.ok(bannerHtml.includes('11111111'), bannerHtml);
});
