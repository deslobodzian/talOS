// Unit & SSR tests for Studio Auto Builder disk-conflict protection,
// POST /api/reload client support, and dynamic autonomous_period_s budget.

import assert from 'node:assert/strict';
import {test} from 'node:test';
import React from 'react';
import {renderToStaticMarkup} from 'react-dom/server';

import {HttpAutoClient, type FetchLike} from '../web/src/api_client';
import {resolveStampedPosesForAlliance} from '../web/src/App';
import {AutoBannerStack} from '../web/src/components/AutoBannerStack';
import {
  DiskConflictBanner,
  OfflineBackendNotice,
} from '../web/src/components/ConflictBanner';
import {
  PitOverlayDialog,
  RedStampDialog,
  SaveRoutineDialog,
  ShortcutsHelpDialog,
} from '../web/src/components/Dialogs';
import {ErrorBoundary} from '../web/src/components/ErrorBoundary';
import {FieldToolbar} from '../web/src/components/FieldToolbar';
import {
  cycleTimeTone,
  HeaderBar,
  type HeaderBarProps,
} from '../web/src/components/HeaderBar';
import {LeftRail} from '../web/src/components/LeftRail';
import {WarningsPanel} from '../web/src/components/WarningsPanel';
import {reversePathSpec, transformPoseForAlliance} from '../web/src/field_math';
import {resolveAutonomousPeriodS} from '../web/src/path_helpers';
import type {TelemetryConnectionState} from '../web/src/types';
import {collectReferencedPathNames} from '../web/src/useAutoEvaluators';
import {TOOL_HOTKEYS} from '../web/src/useAutoKeyboardShortcuts';
import {
  applyPathDelete,
  applyPathMutation,
  applyPathRedo,
  applyPathUndo,
  migratePathHistoryOnRename,
  remapSelectionForReverse,
  sanitizeSelectionForSpec,
  type PathHistoryState,
} from '../web/src/usePathController';
import {remapSelectionIndexOnReorder} from '../web/src/useRoutineController';
import {createMockPathEvaluation, createMockProject} from './mock_auto_client';

import './auto_rollout_gates_unit';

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
      const proj = {...createMockProject(), ok: true, autonomous_period_s: 20.0};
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
  const spec = createMockProject().paths[0].spec;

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

// REQ-DEV-13, REQ-SAFE-35 — C3 & M4: per-file_path undo/redo isolation, delete
// cleanup, switch preservation, and rename history migration.
test('path history isolates undo/redo per file_path, clears on delete, and migrates on rename', () => {
  const project = createMockProject();
  assert.ok(project.paths.length >= 2);
  const fp0 = project.paths[0].file_path;
  const fp1 = project.paths[1].file_path;
  const origSpeed0 = project.paths[0].spec.default_max_speed_mps;
  const origSpeed1 = project.paths[1].spec.default_max_speed_mps;

  const s0: PathHistoryState = {
    paths: project.paths,
    historyByFilePath: {},
    undoStack: [],
    redoStack: [],
  };
  // Edit Path 0, then edit Path 1 -> both preserve independent undo stacks.
  const s1 = applyPathMutation(s0, 0, p => ({...p, default_max_speed_mps: 2.1}));
  const s2 = applyPathMutation(s1, 1, p => ({...p, default_max_speed_mps: 1.4}));
  assert.equal(s2.historyByFilePath?.[fp0]?.undoStack.length, 1);
  assert.equal(s2.historyByFilePath?.[fp1]?.undoStack.length, 1);

  // Deleting Path 1 removes its history so Undo on Path 0 cannot pop Path 1's spec.
  const afterDel = applyPathDelete(s2, 1);
  assert.equal(afterDel.paths.length, 1);
  assert.equal(afterDel.historyByFilePath?.[fp1], undefined);
  assert.equal(afterDel.historyByFilePath?.[fp0]?.undoStack.length, 1);
  const undone0 = applyPathUndo(afterDel, 0);
  assert.equal(undone0.paths[0].name, project.paths[0].name);
  assert.equal(undone0.paths[0].spec.default_max_speed_mps, origSpeed0);
  assert.notEqual(undone0.paths[0].spec.default_max_speed_mps, origSpeed1);

  // Redo restores Path 0's edit, and rename migrates stacks with updated spec.name.
  const redone0 = applyPathRedo(undone0, 0);
  assert.equal(redone0.paths[0].spec.default_max_speed_mps, 2.1);
  const migrated = migratePathHistoryOnRename(
    undone0.historyByFilePath,
    fp0,
    'trajectories/renamed_center.path.json',
    'renamed_center',
  );
  assert.equal(migrated[fp0], undefined);
  assert.equal(
    migrated['trajectories/renamed_center.path.json']?.redoStack[0]?.name,
    'renamed_center',
  );
});

// REQ-SAFE-35 — C4: Red-alliance live telemetry stamps physical Red pose into
// inverse Blue storage frame, while offline replay keeps Blue-origin pose.
test('resolveStampedPosesForAlliance distinguishes live physical frame from replay Blue frame on Red alliance', () => {
  const physicalRedPose = {x_m: -4.2, y_m: 1.5, yaw_rad: 0.4};
  const liveRotate = resolveStampedPosesForAlliance(
    physicalRedPose,
    'red',
    'rotate',
    'live',
  );
  assert.deepEqual(liveRotate.redPose, physicalRedPose);
  assert.deepEqual(
    liveRotate.bluePose,
    transformPoseForAlliance(physicalRedPose, 'red', 'rotate'),
  );

  const liveMirror = resolveStampedPosesForAlliance(
    physicalRedPose,
    'red',
    'mirror',
    'live',
  );
  assert.deepEqual(liveMirror.redPose, physicalRedPose);
  assert.deepEqual(
    liveMirror.bluePose,
    transformPoseForAlliance(physicalRedPose, 'red', 'mirror'),
  );

  const replayBluePose = {x_m: 3.0, y_m: -1.0, yaw_rad: -0.25};
  const replayRed = resolveStampedPosesForAlliance(
    replayBluePose,
    'red',
    'rotate',
    'replay',
  );
  assert.deepEqual(replayRed.bluePose, replayBluePose);
  assert.deepEqual(
    replayRed.redPose,
    transformPoseForAlliance(replayBluePose, 'red', 'rotate'),
  );
});

// REQ-DEV-13, REQ-DEV-15 — H8 & M1: selection validation on undo/reverse and
// step index remapping on drag reorder.
test('selection sanitization on undo/reverse and routine step reorder remapping stay valid', () => {
  const spec = structuredClone(createMockProject().paths[0].spec);
  const wpCount = spec.waypoints.length;
  assert.equal(
    sanitizeSelectionForSpec({kind: 'waypoint', index: wpCount}, spec),
    null,
  );
  assert.deepEqual(
    sanitizeSelectionForSpec({kind: 'waypoint', index: wpCount - 1}, spec),
    {kind: 'waypoint', index: wpCount - 1},
  );
  assert.deepEqual(sanitizeSelectionForSpec({kind: 'step', index: 4}, spec), {
    kind: 'step',
    index: 4,
  });

  const reversed = reversePathSpec(spec, 6.0);
  assert.deepEqual(
    remapSelectionForReverse({kind: 'waypoint', index: 0}, spec, reversed),
    {kind: 'waypoint', index: wpCount - 1},
  );

  // Dragging Step 0 past selected Step 2 shifts selection 2 -> 1.
  assert.equal(remapSelectionIndexOnReorder(2, 0, 2), 1);
  // Dragging Step 2 before selected Step 0 shifts selection 0 -> 1.
  assert.equal(remapSelectionIndexOnReorder(0, 2, 0), 1);
  // Dragging selected step follows it to destination.
  assert.equal(remapSelectionIndexOnReorder(1, 1, 3), 3);
  // Unrelated drag leaves selection unchanged.
  assert.equal(remapSelectionIndexOnReorder(0, 2, 3), 0);
});

// REQ-DEV-14, REQ-DEV-15 — H13: only paths referenced by active routine steps
// are included in path_overrides.
test('collectReferencedPathNames extracts only routine-referenced motion paths', () => {
  const referenced = collectReferencedPathNames([
    'mpcc center_cycle',
    'wait 0.4',
    'parallel follow side_sprint split 0 & do intake_on timeout 1.0',
    'deadline mpcc score_path & start shoot_piece',
    'drive_to start_center',
  ]);
  assert.deepEqual(
    Array.from(referenced).sort(),
    ['center_cycle', 'score_path', 'side_sprint'],
  );
  assert.equal(referenced.has('unrelated_broken_path'), false);
});

// REQ-DEV-14, REQ-SAFE-35 — C7, C8, H11, H13, H16, L2: ARIA tabs, light-dismiss
// & focus dialogs, action vs save banners, Label-in-Name, and non-color-only cues.
test('LeftRail, Dialogs, HeaderBar, FieldToolbar, WarningsPanel, ErrorBoundary, and AutoBannerStack meet a11y & safety UX invariants', () => {
  const project = createMockProject();
  const spec = project.paths[0].spec;
  const evaluation = createMockPathEvaluation(spec);

  // C7: LeftRail WAI-ARIA Tabs (div tablist, id, aria-controls, roving tabIndex, labelledby).
  const railHtml = renderToStaticMarkup(
    React.createElement(LeftRail, {
      activeTab: 'paths',
      routines: project.routines,
      activeRoutineIndex: 0,
      isRoutineDirty: false,
      isDemo: false,
      isViewerMode: true,
      routineValidation: null,
      routineEval: null,
      paths: project.paths,
      activePathIndex: 0,
      dirtyPathIndices: new Set<number>(),
      isActivePathUnsaved: true,
      zones: spec.zones,
      poses: project.poses,
      actions: project.actions,
      actionCatalog: [],
      subsystems: project.subsystems,
      autonomousTomlPath: project.autonomous_toml_path,
      selection: null,
      importError: null,
      onTabChange: noop,
      onSelectRoutine: noop,
      onCreateRoutine: noop,
      onDuplicateRoutine: noop,
      onRenameRoutine: noop,
      onDeleteRoutine: noop,
      onSaveRoutine: noop,
      onUpdateStartPose: noop,
      onMatchFirstPathStart: noop,
      onSelectStep: noop,
      onReorderStep: noop,
      onAddStep: noop,
      onRequestDeleteStep: noop,
      onSelectPath: noop,
      onCreatePath: noop,
      onDuplicatePath: noop,
      onRenamePath: noop,
      onDeletePath: noop,
      onImportPathText: noop,
      onImportChoreoText: noop,
      onExportActivePath: noop,
      onSelectZone: noop,
      onAddZone: noop,
      onAppendPoseWaypoint: noop,
      onAddActionToRoutine: noop,
      onPlaceActionOnPath: noop,
    }),
  );
  assert.ok(railHtml.includes('<div class="tab-bar" role="tablist"'), railHtml);
  assert.ok(!railHtml.includes('<nav class="tab-bar" role="tablist"'), railHtml);
  assert.ok(railHtml.includes('id="tab-paths"'), railHtml);
  assert.ok(railHtml.includes('aria-controls="rail-tabpanel"'), railHtml);
  assert.ok(
    railHtml.includes('id="rail-tabpanel" role="tabpanel" aria-labelledby="tab-paths"'),
    railHtml,
  );
  assert.ok(railHtml.includes('tabIndex="0"') || railHtml.includes('tabindex="0"'));
  assert.ok(railHtml.includes('tabIndex="-1"') || railHtml.includes('tabindex="-1"'));

  // C8 & H13: SaveRoutineDialog disables write while validating or invalid, shows empty diff, lightDismiss.
  const saveValidatingHtml = renderToStaticMarkup(
    React.createElement(SaveRoutineDialog, {
      open: true,
      routineName: 'center_auto',
      autonomousTomlPath: 'subsystems/autonomous.toml',
      unifiedDiff: '',
      warnings: [],
      isValidating: true,
      validationOk: true,
      isSaving: false,
      onConfirm: noop,
      onCancel: noop,
    }),
  );
  assert.ok(saveValidatingHtml.includes('closedby="any"'), saveValidatingHtml);
  assert.ok(saveValidatingHtml.includes('Validating…'), saveValidatingHtml);
  assert.ok(saveValidatingHtml.includes('data-autofocus="true"'), saveValidatingHtml);

  const saveEmptyDiffHtml = renderToStaticMarkup(
    React.createElement(SaveRoutineDialog, {
      open: true,
      routineName: 'center_auto',
      autonomousTomlPath: 'subsystems/autonomous.toml',
      unifiedDiff: '   ',
      warnings: [],
      isValidating: false,
      validationOk: true,
      isSaving: false,
      onConfirm: noop,
      onCancel: noop,
    }),
  );
  assert.ok(saveEmptyDiffHtml.includes('data-testid="save-routine-empty-diff"'));

  // C8: RedStampDialog uses h3 (no skipped h4 under h2).
  const redStampHtml = renderToStaticMarkup(
    React.createElement(RedStampDialog, {
      open: true,
      redPose: {x_m: -2, y_m: 1, yaw_rad: 0},
      bluePose: {x_m: 2, y_m: -1, yaw_rad: Math.PI},
      poseStdM: 0.01,
      source: '10.0.0.2:5800',
      onConfirm: noop,
      onCancel: noop,
    }),
  );
  assert.ok(redStampHtml.includes('<h3>Red field pose (live)</h3>'), redStampHtml);
  assert.ok(!redStampHtml.includes('<h4>'), redStampHtml);

  // C8 & M5: PitOverlayDialog keeps Connect telemetry accessible in error/stale states & focuses input.
  for (const status of ['error', 'connecting', 'stale'] as const) {
    const pitHtml = renderToStaticMarkup(
      React.createElement(PitOverlayDialog, {
        open: true,
        telemetry: {...OFFLINE_TELEMETRY, status, target: '10.0.0.2:5800'},
        showLiveTrail: true,
        manifestResult: null,
        localConfigSha256: '',
        manifestLoading: false,
        onConnect: noop,
        onDisconnect: noop,
        onStartReplay: noop,
        onCheckManifest: noop,
        onToggleTrail: noop,
        onClose: noop,
      }),
    );
    assert.ok(pitHtml.includes('closedby="any"'), pitHtml);
    assert.ok(pitHtml.includes('data-testid="pit-connect-button"'), pitHtml);
    assert.ok(pitHtml.includes('data-testid="pit-disconnect-button"'), pitHtml);
    assert.ok(pitHtml.includes('for="pit-live-trail-checkbox"'), pitHtml);
  }

  // L2: ShortcutsHelpDialog & tool hotkeys.
  const helpHtml = renderToStaticMarkup(
    React.createElement(ShortcutsHelpDialog, {open: true, onClose: noop}),
  );
  assert.ok(helpHtml.includes('data-testid="shortcuts-help-dialog"'), helpHtml);
  assert.equal(TOOL_HOTKEYS['1'], 'select');
  assert.equal(TOOL_HOTKEYS['7'], 'add_event');

  // H11: AutoBannerStack separates actionError from Save failed prefix and shows routineEvalError.
  const bannersHtml = renderToStaticMarkup(
    React.createElement(AutoBannerStack, {
      project: null,
      backendError: null,
      diskConflict: null,
      saveError: null,
      actionError: 'Reload failed: invalid robot.toml',
      evalError: null,
      routineEvalError: 'Unknown path missing_path',
      isViewerMode: false,
      isConflictBusy: false,
      evaluation: null,
      routineEval: null,
      onRetryBackend: noop,
      onReloadFromDisk: noop,
      onOverwriteConflict: noop,
      onDismissSaveError: noop,
      onDismissActionError: noop,
      onScrubToS: noop,
      onSelectStep: noop,
    }),
  );
  assert.ok(bannersHtml.includes('data-testid="action-error-banner"'), bannersHtml);
  assert.ok(bannersHtml.includes('Reload failed: invalid robot.toml'), bannersHtml);
  assert.ok(!bannersHtml.includes('Save failed (changes remain Unsaved)'), bannersHtml);
  assert.ok(bannersHtml.includes('data-testid="routine-eval-error-banner"'), bannersHtml);

  // H16: HeaderBar Label-in-Name & Over budget indicator.
  const overBudgetHeader = renderToStaticMarkup(
    React.createElement(
      HeaderBar,
      makeHeaderProps({autonomousPeriodS: 15, routineDurationS: 16.25}),
    ),
  );
  assert.ok(overBudgetHeader.includes('aria-label="Save path to disk"'), overBudgetHeader);
  assert.ok(overBudgetHeader.includes('aria-label="Reload workspace from disk"'), overBudgetHeader);
  assert.ok(overBudgetHeader.includes('data-testid="cycle-time-over-budget"'), overBudgetHeader);
  assert.ok(overBudgetHeader.includes('Over budget'), overBudgetHeader);

  // H16: FieldToolbar Label-in-Name, active snap SR text, explicit checkbox htmlFor/id.
  const toolbarHtml = renderToStaticMarkup(
    React.createElement(FieldToolbar, {
      tool: 'select',
      isPlaying: false,
      playbackSpeed: 1,
      scrubS: 0,
      totalLengthM: 5,
      gridSnapM: 0.25,
      angleSnap: true,
      showAprilTags: true,
      showRollout: true,
      showSweptEnvelope: true,
      showKeepouts: true,
      hasKeepouts: true,
      apriltags: [{id: 1, x_m: 0, y_m: 0, z_m: 1, yaw_rad: 0}],
      fieldBgSelectValue: '2026',
      fieldBgCustomLabel: null,
      canUndo: false,
      canRedo: false,
      isViewerMode: false,
      onToolChange: noop,
      onScrubSChange: noop,
      onTogglePlay: noop,
      onPlaybackSpeedChange: noop,
      onGridSnapChange: noop,
      onToggleAngleSnap: noop,
      onToggleAprilTags: noop,
      onToggleRollout: noop,
      onToggleSweptEnvelope: noop,
      onToggleKeepouts: noop,
      onSelectFrcOption: noop,
      onCustomFieldFile: noop,
      onReversePath: noop,
      onUndo: noop,
      onRedo: noop,
      onFitView: noop,
    }),
  );
  assert.ok(toolbarHtml.includes('aria-label="15° Angle snap"'), toolbarHtml);
  assert.ok(toolbarHtml.includes('aria-label="AprilTags (1) overlay"'), toolbarHtml);
  assert.ok(toolbarHtml.includes('aria-label="Field &amp; Snap (snap active)"'), toolbarHtml);
  assert.ok(toolbarHtml.includes('for="layer-rollout-checkbox"'), toolbarHtml);
  assert.ok(toolbarHtml.includes('for="layer-envelope-checkbox"'), toolbarHtml);
  assert.ok(toolbarHtml.includes('for="layer-keepouts-checkbox"'), toolbarHtml);

  // H16: WarningsPanel explicit Error:/Warn: prefix & aria-expanded.
  const warningsHtml = renderToStaticMarkup(
    React.createElement(WarningsPanel, {
      loadWarnings: ['First warning', 'Second warning'],
      evaluation: {
        ...evaluation,
        warnings: [{kind: 'wall_collision', s_m: 1.0, message: 'Wall hit'}],
      },
      routineEval: null,
      onScrubToS: noop,
      onSelectStep: noop,
    }),
  );
  assert.ok(warningsHtml.includes('Warn: Workspace:'), warningsHtml);
  assert.ok(warningsHtml.includes('aria-expanded="false"'), warningsHtml);

  // H16: ConflictBanner & ErrorBoundary scrollable <pre tabIndex=0>.
  const offlineHtml = renderToStaticMarkup(
    React.createElement(OfflineBackendNotice, {
      isStaticPreview: true,
      error: '404',
      onRetry: noop,
    }),
  );
  assert.ok(offlineHtml.includes('tabindex="0"') || offlineHtml.includes('tabIndex="0"'), offlineHtml);

  const eb = new ErrorBoundary({children: null});
  eb.state = {error: new Error('boom')};
  const ebHtml = renderToStaticMarkup(eb.render() as React.ReactElement);
  assert.ok(ebHtml.includes('tabindex="0"') || ebHtml.includes('tabIndex="0"'), ebHtml);
  assert.ok(ebHtml.includes('<svg'), ebHtml);
});
