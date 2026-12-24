// Interactive /drive Auto Selector tests:
// read-only zero-control preservation, disabled-gate transitions, requested vs
// actual reconciliation, Seed Pose gating, error handling, and Painter
// diff-stability across 100 ms telemetry paints.

import assert from 'node:assert/strict';
import {test} from 'node:test';

import type {AutoStateResponse, DisabledGate} from '../src/data/disabled_writes';
import {
  AUTO_PENDING_MISMATCH_MS,
  AutoSelectorController,
  type AutoSelectorViewState,
  initialAutoSelectorState,
  parseAutoStateResponse,
  reconcileAutoSelection,
  renderAutoSelectorControls,
} from '../src/drive/auto_selector';
import {DriveModel, type DriveSocket} from '../src/drive/feed';
import {type Layout, parseLayout} from '../src/drive/layout';
import {Painter, renderGridWidgets, renderWidget, type Surface} from '../src/drive/view';

function gate(overrides: Partial<DisabledGate> = {}): DisabledGate {
  return {
    allowed: true,
    reason: 'Robot disabled; writes permitted',
    ds_connected: true,
    ds_enabled: false,
    hw_enabled: false,
    hw_fresh: true,
    ds_fresh: true,
    ...overrides
  };
}

function autoPayload(overrides: Partial<AutoStateResponse> = {}): AutoStateResponse {
  return {
    writes_enabled: true,
    disabled_gate: gate(),
    routines: [
      {index: 0, name: 'do_nothing', start_pose: null},
      {index: 1, name: 'four_piece_center', start_pose: {x_m: 1.5, y_m: 5.55, yaw_rad: Math.PI / 2}},
      {index: 2, name: 'amp_side <test>', start_pose: {x_m: 0.75, y_m: 6.7, yaw_rad: 0}}
    ],
    default_index: 0,
    active_index: 1,
    active_fresh: true,
    requested_index: null,
    last_request_id: 0,
    phase: 'IDLE',
    ...overrides
  };
}

function routineLayout(): Layout {
  return parseLayout({
    title: 'Drive',
    columns: 4,
    rows: 2,
    update_hz: 20,
    alerts: false,
    channels: ['autonomous/state/routine_index', 'autonomous/state/phase'],
    widgets: [{
      kind: 'routine',
      at: [0, 0, 2, 2],
      title: 'Auto routine',
      channels: {
        channel: 'autonomous/state/routine_index',
        phase: 'autonomous/state/phase'
      }
    }]
  });
}

function fakeDriveModel(): DriveModel {
  const socket: DriveSocket = {
    binaryType: '',
    onopen: null,
    onmessage: null,
    onclose: null,
    onerror: null,
    close() {}
  };
  const layout = routineLayout();
  const model = new DriveModel('ws://127.0.0.1:5800/drive', () => socket, [], layout);
  model.latest = {
    stream_id: 's1',
    sequence_id: '10',
    timestamp_ns: '1000000000',
    dictionary_id: 1,
    chassis: {x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0},
    channels: {
      'autonomous/state/routine_index': 1,
      'autonomous/state/phase': 0
    },
    units: {
      'autonomous/state/routine_index': '',
      'autonomous/state/phase': ''
    },
    labels: {
      'autonomous/state/routine_index': ['do_nothing', 'four_piece_center', 'amp_side <test>'],
      'autonomous/state/phase': ['IDLE', 'RUNNING']
    }
  };
  return model;
}

function jsonResponse(body: unknown, status = 200): Response {
  return new Response(JSON.stringify(body), {
    status,
    headers: {'Content-Type': 'application/json'}
  });
}

// REQ-SAFE-35: read-only mode and unavailable /api/auto render zero write
// controls and preserve byte-for-byte existing routine widget markup.
test('read-only /drive renders zero interactive controls and identical HTML (REQ-SAFE-35)', async () => {
  const layout = routineLayout();
  const widget = layout.widgets[0];
  const model = fakeDriveModel();
  const baseline = renderWidget(widget, model, 100);

  // Case 1: /api/auto returns 404.
  const ctrl404 = new AutoSelectorController(
      async () => new Response('', {status: 404}), () => 100, () => {});
  await ctrl404.refresh();
  assert.equal(ctrl404.shouldPoll, false);
  assert.equal(renderWidget(widget, model, 100, ctrl404.snapshot), baseline);

  // Case 2: /api/auto returns writes_enabled = false.
  const ctrlReadOnly = new AutoSelectorController(
      async () => jsonResponse(autoPayload({writes_enabled: false})), () => 100, () => {});
  await ctrlReadOnly.refresh();
  assert.equal(ctrlReadOnly.shouldPoll, false);
  const html = renderWidget(widget, model, 100, ctrlReadOnly.snapshot);
  assert.equal(html, baseline);
  assert.doesNotMatch(html, /<select|<button|data-auto-action|has-selector/);
});

// REQ-SAFE-49: interactive mode shows READY — DISABLED, Prev/select/Next,
// escapes routine names, and only renders Seed Pose when start_pose !== null.
test('interactive /drive selector renders controls and gates Seed Pose on start_pose (REQ-SAFE-49)', async () => {
  const layout = routineLayout();
  const widget = layout.widgets[0];
  const model = fakeDriveModel();

  // Selected routine 1 has start_pose -> Seed Pose rendered with pose coordinates.
  const ctrl = new AutoSelectorController(
      async () => jsonResponse(autoPayload({active_index: 1, requested_index: 1})),
      () => 100, () => {});
  await ctrl.refresh();
  const htmlWithPose = renderWidget(widget, model, 100, ctrl.snapshot);
  assert.match(htmlWithPose, /has-selector/);
  assert.match(htmlWithPose, /READY — DISABLED/);
  assert.match(htmlWithPose, /Synced/);
  assert.match(htmlWithPose, /data-auto-action="prev"/);
  assert.match(htmlWithPose, /data-auto-action="select"/);
  assert.match(htmlWithPose, /data-auto-action="next"/);
  assert.match(htmlWithPose, /data-auto-action="seed"/);
  assert.match(htmlWithPose, /1\.50 m, 5\.55 m, 90°/);
  assert.match(htmlWithPose, /amp_side &#60;test&#62;/);
  assert.doesNotMatch(htmlWithPose, /<test>/);

  // Selected routine 0 has start_pose === null -> Seed Pose button omitted completely.
  const ctrlNoPose = new AutoSelectorController(
      async () => jsonResponse(autoPayload({active_index: 0, requested_index: 0})),
      () => 100, () => {});
  await ctrlNoPose.refresh();
  const htmlNoPose = renderWidget(widget, model, 100, ctrlNoPose.snapshot);
  assert.doesNotMatch(htmlNoPose, /data-auto-action="seed"|Seed Pose/);
});

// REQ-SAFE-49: Disabled-Gate states (LOCKED — ENABLED, STALE, OFFLINE) disable
// all interactive controls and refuse client-side mutations.
test('disabled-gate LOCKED — ENABLED, STALE, and OFFLINE disable controls (REQ-SAFE-49)', async () => {
  let payload = autoPayload({
    disabled_gate: gate({allowed: false, ds_enabled: true, hw_enabled: true, reason: 'Robot enabled'})
  });
  let failNetwork = false;
  let postCount = 0;
  const ctrl = new AutoSelectorController(
      async (url, init) => {
        if (init?.method === 'POST') postCount++;
        if (failNetwork) throw new TypeError('connection refused');
        assert.equal(url, '/api/auto');
        return jsonResponse(payload);
      },
      () => 200, () => {});

  await ctrl.refresh();
  const enabledHtml = renderAutoSelectorControls(ctrl.snapshot, 1, 200);
  assert.match(enabledHtml, /LOCKED — ENABLED/);
  assert.match(enabledHtml, /data-auto-action="select"[^>]*disabled/);
  assert.match(enabledHtml, /data-auto-action="seed"[^>]*disabled/);
  assert.equal(await ctrl.select(2), false);
  assert.equal(postCount, 0);

  payload = autoPayload({
    disabled_gate: gate({allowed: false, hw_fresh: false, reason: 'Hardware state stale'})
  });
  await ctrl.refresh();
  const staleHtml = renderAutoSelectorControls(ctrl.snapshot, 1, 200);
  assert.match(staleHtml, />STALE</);
  assert.match(staleHtml, /data-auto-action="select"[^>]*disabled/);

  failNetwork = true;
  await ctrl.refresh();
  const offlineHtml = renderAutoSelectorControls(ctrl.snapshot, 1, 200);
  assert.match(offlineHtml, />OFFLINE</);
  assert.match(offlineHtml, /data-auto-action="select"[^>]*disabled/);
});

// REQ-SAFE-49: after a run is disabled partway the robot drops selections until
// its phase is IDLE again, so the selector must not pretend to accept one.
test('a run the robot still holds locks the selector until IDLE', async () => {
  let payload = autoPayload({phase: 'DRIVE'});
  let postCount = 0;
  const ctrl = new AutoSelectorController(
      async (_url, init) => {
        if (init?.method === 'POST') postCount++;
        return jsonResponse(payload);
      },
      () => 200, () => {});
  await ctrl.refresh();
  const html = renderAutoSelectorControls(ctrl.snapshot, 1, 200);
  assert.match(html, /LOCKED — LAST RUN/);
  assert.match(html, /data-auto-action="select"[^>]*disabled/);
  assert.match(html, /data-auto-action="seed"[^>]*disabled/);
  assert.equal(await ctrl.select(2), false);
  assert.equal(postCount, 0);

  payload = autoPayload({phase: 'IDLE'});
  await ctrl.refresh();
  assert.match(renderAutoSelectorControls(ctrl.snapshot, 1, 200), /READY — DISABLED/);
  // An old phase from a robot that went quiet is not evidence of a held run.
  payload = autoPayload({phase: 'DRIVE', active_fresh: false});
  await ctrl.refresh();
  assert.match(renderAutoSelectorControls(ctrl.snapshot, 1, 200), /READY — DISABLED/);
});

// REQ-SAFE-49: select/step/seed POSTs update Pending #N -> Synced or Mismatch,
// and 409/405 responses surface errors and update gate/mode cleanly.
test('AutoSelectorController handles select, step, seed, Pending/Synced/Mismatch, and 409/405 (REQ-SAFE-49)', async () => {
  let now = 1000;
  let current = autoPayload({active_index: 0, requested_index: null});
  const posts: Array<{routine_index: number; seed_pose?: boolean}> = [];
  let nextPostResponse: (() => Response)|null = null;

  const ctrl = new AutoSelectorController(
      async (url, init) => {
        if (url === '/api/auto/select' && init?.method === 'POST') {
          posts.push(JSON.parse(String(init.body)));
          if (nextPostResponse) {
            const resp = nextPostResponse();
            nextPostResponse = null;
            return resp;
          }
          const body = posts[posts.length - 1];
          current = {
            ...current,
            requested_index: body.routine_index,
            last_request_id: posts.length
          };
          return jsonResponse({
            ok: true,
            requested_index: body.routine_index,
            request_id: posts.length,
            seed_pose: Boolean(body.seed_pose),
            disabled_gate: current.disabled_gate
          });
        }
        return jsonResponse(current);
      },
      () => now, () => {});

  await ctrl.refresh();
  assert.equal(reconcileAutoSelection(ctrl.snapshot, 0, now).label, 'Synced');

  // Step forward from 0 -> 1: while active_index is still 0, badge reads Pending #1.
  assert.equal(await ctrl.step(1), true);
  assert.deepEqual(posts[0], {routine_index: 1, seed_pose: false});
  assert.equal(reconcileAutoSelection(ctrl.snapshot, 0, now + 200).label, 'Pending #1');

  // If active_index does not catch up past AUTO_PENDING_MISMATCH_MS, badge escalates to Mismatch.
  const mismatch = reconcileAutoSelection(
      ctrl.snapshot, 0, now + AUTO_PENDING_MISMATCH_MS + 10);
  assert.equal(mismatch.kind, 'mismatch');
  assert.equal(mismatch.label, 'Mismatch');
  assert.match(mismatch.detail, /four_piece_center/);

  // Once robot reports active_index === 1, badge reconciles to Synced.
  current = {...current, active_index: 1};
  await ctrl.refresh();
  assert.equal(reconcileAutoSelection(ctrl.snapshot, 1, now + 2000).label, 'Synced');

  // Seed Pose sends seed_pose: true for routine 1 (which has start_pose).
  assert.equal(await ctrl.seedCurrentPose(), true);
  assert.deepEqual(posts[1], {routine_index: 1, seed_pose: true});
  assert.match(ctrl.snapshot.feedbackNote, /Seeded pose/);

  // 409 Conflict updates disabled_gate immediately and records inline error.
  nextPostResponse = () => jsonResponse({
    ok: false,
    error: 'Robot enabled; cannot change routine',
    disabled_gate: gate({allowed: false, ds_enabled: true, hw_enabled: true, reason: 'Enabled'})
  }, 409);
  assert.equal(await ctrl.select(2), false);
  assert.match(ctrl.snapshot.feedbackError, /Robot enabled/);
  assert.equal(ctrl.snapshot.response?.disabled_gate.ds_enabled, true);

  // Re-enable gate, then simulate 405 read-only -> drops interactive controls.
  current = autoPayload({active_index: 1});
  await ctrl.refresh();
  nextPostResponse = () => jsonResponse({ok: false, error: 'Read-only mode'}, 405);
  assert.equal(await ctrl.select(2), false);
  assert.equal(ctrl.snapshot.writesEnabled, false);
  assert.equal(ctrl.snapshot.available, false);
  assert.equal(ctrl.shouldPoll, false);
});

// REQ-SAFE-49: Painter diff-stability — 100 ms telemetry paints MUST NOT
// recreate the routine widget while idle, and in-place patching avoids element
// replacement when selector state updates.
test('Painter keeps interactive routine widget diff-stable across 100 ms frames (REQ-SAFE-49)', async () => {
  const layout = routineLayout();
  const model = fakeDriveModel();
  let state: AutoSelectorViewState = {
    ...initialAutoSelectorState(),
    available: true,
    writesEnabled: true,
    response: autoPayload({active_index: 1, requested_index: 1}),
    selectedIndex: 1
  };

  let creates = 0;
  let puts = 0;
  let patches = 0;
  const surface: Surface<{html: string}> = {
    status() {},
    drawError() {},
    create(html) {
      creates++;
      return {html};
    },
    patch(prev, nextHtml) {
      patches++;
      prev.html = nextHtml;
      return true;
    },
    put() {
      puts++;
    },
    fit() {},
    scrollTop: () => 0,
    setScrollTop() {},
    errored() {}
  };

  const painter = new Painter(surface);
  // 10 consecutive 100 ms frames with identical state -> 1 create, 0 re-creates, 0 patches.
  for (let i = 0; i < 10; i++) {
    painter.paint(
        () => 'ok',
        () => renderGridWidgets(layout, model, 1000 + i * 100, state));
  }
  assert.equal(creates, 1);
  assert.equal(puts, 1);
  assert.equal(patches, 0);

  // When gate transitions to LOCKED — ENABLED, Painter uses in-place patch
  // instead of destroying and recreating the widget element.
  state = {
    ...state,
    response: autoPayload({
      active_index: 1,
      requested_index: 1,
      disabled_gate: gate({allowed: false, ds_enabled: true, hw_enabled: true})
    })
  };
  painter.paint(
      () => 'ok',
      () => renderGridWidgets(layout, model, 2100, state));
  assert.equal(creates, 1);
  assert.equal(puts, 1);
  assert.equal(patches, 1);
});

test('parseAutoStateResponse rejects malformed payloads and non-finite poses', () => {
  assert.equal(parseAutoStateResponse(null), null);
  assert.equal(parseAutoStateResponse({}), null);
  assert.equal(parseAutoStateResponse(autoPayload({
    routines: [{index: 0, name: 'bad', start_pose: {x_m: Number.NaN, y_m: 0, yaw_rad: 0}}]
  })), null);
  assert.ok(parseAutoStateResponse(autoPayload()) !== null);
});
