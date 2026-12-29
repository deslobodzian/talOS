// Interactive real-DOM component tests for Studio Auto Builder UI components
// (`HeaderBar`, `DiskConflictBanner`, `PathsTab`, `RoutineTab`, `StepInspector`,
// and `AutoDialogs`) using the offline zero-dependency DOM shim (REQ-OPS-51).

import assert from 'node:assert/strict';
import {test} from 'node:test';
import '../../tests/dom_shim_preload';
import React, {act} from 'react';
import {createRoot} from 'react-dom/client';

import {
  changeControlValue,
  installDomShim,
  ShimEvent,
  ShimKeyboardEvent,
  ShimMouseEvent,
  type ShimHTMLElement,
} from '../../tests/dom_shim';
import {buildActionCatalog} from '../web/src/action_catalog';
import {ActionsTab} from '../web/src/components/ActionsTab';
import {AutoDialogs} from '../web/src/components/AutoDialogs';
import {DiskConflictBanner} from '../web/src/components/ConflictBanner';
import {ErrorBoundary} from '../web/src/components/ErrorBoundary';
import {
  ModalDialog,
  NumberField,
  parseFiniteInput,
} from '../web/src/components/FormFields';
import {HeaderBar} from '../web/src/components/HeaderBar';
import {PathSettingsInspector} from '../web/src/components/PathSettingsInspector';
import {PathsTab} from '../web/src/components/PathsTab';
import {RightInspector} from '../web/src/components/RightInspector';
import {RoutineTab} from '../web/src/components/RoutineTab';
import {
  parseStepDraft,
  StepInspector,
} from '../web/src/components/StepInspector';
import {TomlTab} from '../web/src/components/TomlTab';
import {WarningsPanel} from '../web/src/components/WarningsPanel';
import {
  computeFiniteVMax,
  TractionStrip,
} from '../web/src/components/TractionStrip';
import {
  extractMotionPathName,
  firstPathIndexOf,
  formatHumanStep,
  getVerbMetadata,
  isUntimedStep,
} from '../web/src/step_labels';
import {
  evaluateStampEligibility,
  PitTelemetryClient,
  type WebSocketLike,
} from '../web/src/telemetry_client';
import type {
  EvaluateRequest,
  EvaluatedSample,
  RobotFootprint,
  RobotFootprintOverride,
  RoutineEvaluateRequest,
  TelemetryConnectionState,
} from '../web/src/types';
import {useAutoEvaluators} from '../web/src/useAutoEvaluators';
import {useAutoKeyboardShortcuts} from '../web/src/useAutoKeyboardShortcuts';
import {
  collectUnsavedWorkspaceSummary,
  formatUnsavedDiscardWarning,
} from '../web/src/useAutoProjectLifecycle';
import {
  applyPathMutation,
  applyPathRedo,
  applyPathUndo,
  usePathController,
} from '../web/src/usePathController';
import {
  createMockPathEvaluation,
  createMockProject,
  MockAutoClient,
} from './mock_auto_client';

import './auto_rollout_gates_dom';

const noop = () => {};

const OFFLINE_TELEMETRY: TelemetryConnectionState = {
  status: 'offline',
  target: '',
  age_ms: null,
  latest_pose: null,
  error: null,
  mode: 'live',
};

function mountTest(renderFn: () => React.ReactNode) {
  const dom = installDomShim();
  const container = dom.document.createElement('div');
  dom.document.body.appendChild(container);
  const root = createRoot(container as unknown as Element);
  act(() => {
    root.render(renderFn());
  });
  return {
    dom,
    container,
    rerender: (nextFn: () => React.ReactNode) => {
      act(() => {
        root.render(nextFn());
      });
    },
    unmount: () => {
      act(() => {
        root.unmount();
      });
      dom.cleanup();
    },
  };
}

test('HeaderBar invokes save, reload, alliance, theme, and pit callbacks interactively', () => {
  const calls: string[] = [];
  const mounted = mountTest(() => (
    <HeaderBar
      routineName="center_two_cycle"
      pathName="center_cycle"
      filePath="trajectories/center_cycle.path.json"
      mode="workspace"
      hasProject={true}
      hasBackendError={false}
      isDirty={true}
      isRoutineDirty={false}
      isSaving={false}
      cycleDurationS={5.25}
      routineDurationS={14.5}
      autonomousPeriodS={15}
      telemetry={OFFLINE_TELEMETRY}
      robotManifest={{
        ok: true,
        target: '127.0.0.1:5800',
        config_sha256: 'abcdef1234567890',
        config_status: 'matches',
        fetched_at_ms: 1000,
      }}
      localConfigSha256="abcdef1234567890"
      alliance="blue"
      flip="rotate"
      theme="light"
      onSave={() => calls.push('save')}
      onReload={() => calls.push('reload')}
      onAllianceChange={a => calls.push(`alliance:${a}`)}
      onFlipChange={f => calls.push(`flip:${f}`)}
      onThemeToggle={() => calls.push('theme')}
      onOpenPitDialog={() => calls.push('pit')}
    />
  ));

  try {
    const {container} = mounted;
    assert.match(container.textContent, /Unsaved/);
    assert.match(container.textContent, /14\.50/);

    const saveBtn = container.querySelector('[data-testid="save-button"]') as ShimHTMLElement;
    const reloadBtn = container.querySelector('[data-testid="reload-button"]') as ShimHTMLElement;
    assert.ok(saveBtn && reloadBtn);

    act(() => {
      saveBtn.click();
      reloadBtn.click();
    });

    const redBtn = container.querySelector('[data-alliance="red"]') as ShimHTMLElement;
    const flipSelect = container.querySelector('[data-testid="flip-symmetry-select"]') as ShimHTMLElement;
    const themeBtn = container.querySelector('[data-testid="theme-toggle"]') as ShimHTMLElement;
    const pitBtn = container.querySelector('[data-testid="pit-overlay-button"]') as ShimHTMLElement;
    assert.ok(redBtn && flipSelect && themeBtn && pitBtn);

    act(() => {
      redBtn.click();
      changeControlValue(flipSelect, 'mirror');
      themeBtn.click();
      pitBtn.click();
    });

    assert.deepEqual(calls, [
      'save',
      'reload',
      'alliance:red',
      'flip:mirror',
      'theme',
      'pit',
    ]);
  } finally {
    mounted.unmount();
  }
});

test('DiskConflictBanner triggers Reload from disk and Overwrite disk and disables while busy', () => {
  const calls: string[] = [];
  const conflict = {
    kind: 'path' as const,
    path: 'trajectories/center_cycle.path.json',
    error: 'changed on disk',
    expected_sha256: '11111111aaaa',
    actual_sha256: '22222222bbbb',
  };
  const mounted = mountTest(() => (
    <DiskConflictBanner
      conflict={conflict}
      isBusy={false}
      onReloadFromDisk={() => calls.push('reload')}
      onOverwriteDisk={() => calls.push('overwrite')}
    />
  ));

  try {
    const reloadBtn = mounted.container.querySelector('[data-testid="conflict-reload-button"]') as ShimHTMLElement;
    const overwriteBtn = mounted.container.querySelector('[data-testid="conflict-overwrite-button"]') as ShimHTMLElement;
    assert.ok(reloadBtn && overwriteBtn);

    act(() => {
      reloadBtn.click();
      overwriteBtn.click();
    });
    assert.deepEqual(calls, ['reload', 'overwrite']);

    mounted.rerender(() => (
      <DiskConflictBanner
        conflict={conflict}
        isBusy={true}
        onReloadFromDisk={() => calls.push('reload')}
        onOverwriteDisk={() => calls.push('overwrite')}
      />
    ));
    const busyReload = mounted.container.querySelector('[data-testid="conflict-reload-button"]') as ShimHTMLElement;
    assert.equal(busyReload.disabled, true);
  } finally {
    mounted.unmount();
  }
});

test('PathsTab handles CRUD buttons, path selection, and demo mode disabling', () => {
  const project = createMockProject();
  const events: string[] = [];
  const mounted = mountTest(() => (
    <PathsTab
      paths={project.paths}
      activePathIndex={0}
      dirtyPathIndices={new Set([0])}
      isDemo={false}
      zones={project.paths[0].spec.zones ?? []}
      poses={project.poses}
      selection={null}
      importError={null}
      onSelectPath={i => events.push(`select:${i}`)}
      onCreatePath={() => events.push('new')}
      onDuplicatePath={() => events.push('dup')}
      onRenamePath={() => events.push('rename')}
      onDeletePath={() => events.push('delete')}
      onImportPathText={noop}
      onImportChoreoText={noop}
      onExportActivePath={() => events.push('export')}
      onSelectZone={noop}
      onAddZone={() => events.push('addZone')}
      onAppendPoseWaypoint={noop}
    />
  ));

  try {
    const {container} = mounted;
    act(() => {
      (container.querySelector('[data-testid="new-path-button"]') as ShimHTMLElement).click();
      (container.querySelector('[data-testid="duplicate-path-button"]') as ShimHTMLElement).click();
      (container.querySelector('[data-testid="rename-path-button"]') as ShimHTMLElement).click();
      (container.querySelector('[data-testid="export-json-button"]') as ShimHTMLElement).click();
    });
    assert.deepEqual(events, ['new', 'dup', 'rename', 'export']);

    const pathButtons = container.querySelector('[data-testid="path-list"]')!.querySelectorAll('button');
    if (pathButtons.length > 1) {
      act(() => {
        (pathButtons[1] as ShimHTMLElement).click();
      });
      assert.ok(events.includes('select:1'));
    }

    mounted.rerender(() => (
      <PathsTab
        paths={project.paths}
        activePathIndex={0}
        dirtyPathIndices={new Set()}
        isDemo={true}
        zones={[]}
        poses={project.poses}
        selection={null}
        importError="bad json"
        onSelectPath={noop}
        onCreatePath={noop}
        onDuplicatePath={noop}
        onRenamePath={noop}
        onDeletePath={noop}
        onImportPathText={noop}
        onImportChoreoText={noop}
        onExportActivePath={noop}
        onSelectZone={noop}
        onAddZone={noop}
        onAppendPoseWaypoint={noop}
      />
    ));
    assert.equal(
      (container.querySelector('[data-testid="rename-path-button"]') as ShimHTMLElement).disabled,
      true,
    );
    assert.equal(
      (container.querySelector('[data-testid="delete-path-button"]') as ShimHTMLElement).disabled,
      true,
    );
    assert.match(container.querySelector('[data-testid="import-error"]')!.textContent, /bad json/);
  } finally {
    mounted.unmount();
  }
});

test('RoutineTab and StepInspector support interactive step selection, addition, and editing', () => {
  const project = createMockProject();
  const addedSteps: string[] = [];
  const updatedSteps: {index: number; step: string}[] = [];

  const mounted = mountTest(() => (
    <div>
      <RoutineTab
        routines={project.routines}
        activeRoutineIndex={0}
        isRoutineDirty={false}
        isDemo={false}
        routineValidation={null}
        routineEval={null}
        paths={project.paths}
        activePathIndex={0}
        poses={project.poses}
        actions={project.actions}
        subsystems={project.subsystems}
        selection={{kind: 'step', index: 0}}
        onSelectRoutine={noop}
        onCreateRoutine={noop}
        onDuplicateRoutine={noop}
        onRenameRoutine={noop}
        onDeleteRoutine={noop}
        onSaveRoutine={noop}
        onUpdateStartPose={noop}
        onMatchFirstPathStart={noop}
        onSelectStep={noop}
        onReorderStep={noop}
        onAddStep={step => addedSteps.push(step)}
        onRequestDeleteStep={noop}
      />
      <StepInspector
        stepIndex={0}
        rawStep="wait 0.25"
        routineValidation={null}
        routineEval={null}
        paths={project.paths}
        poses={project.poses}
        actions={project.actions}
        subsystems={project.subsystems}
        onUpdateStep={(index, step) => updatedSteps.push({index, step})}
      />
    </div>
  ));

  try {
    const {container} = mounted;
    const appendForm = container.querySelector('[data-testid="append-step-button"]')?.closest('form') as ShimHTMLElement;
    assert.ok(appendForm);
    act(() => {
      appendForm.dispatchEvent(new ShimEvent('submit', {bubbles: true, cancelable: true}));
    });
    assert.equal(addedSteps.length, 1);
    assert.match(addedSteps[0], /^mpcc /);

    const targetInput = container.querySelector('#step-target') as ShimHTMLElement;
    assert.ok(targetInput);
    act(() => {
      changeControlValue(targetInput, '1.5');
    });
    assert.deepEqual(updatedSteps, [{index: 0, step: 'wait 1.5'}]);
  } finally {
    mounted.unmount();
  }
});

test('AutoDialogs opens native ConfirmDialog and PromptDialog, submits value, and invokes callbacks', () => {
  const project = createMockProject();
  const confirmed: string[] = [];
  const submitted: string[] = [];
  let confirmClosed = false;
  let promptClosed = false;

  const mounted = mountTest(() => (
    <AutoDialogs
      confirmState={{
        title: 'Delete path?',
        message: 'Remove path from disk.',
        confirmLabel: 'Delete',
        onConfirm: () => confirmed.push('deleted'),
      }}
      promptState={{
        title: 'Rename routine',
        label: 'Routine name',
        initialValue: 'old_auto',
        confirmLabel: 'Rename',
        onSubmit: value => submitted.push(value),
      }}
      pendingRedStamp={null}
      flip="rotate"
      saveRoutineDialogOpen={false}
      activeRoutine={project.routines[0]}
      autonomousTomlPath="autonomous.toml"
      routineValidation={null}
      isSavingRoutine={false}
      pitDialogOpen={false}
      telemetry={OFFLINE_TELEMETRY}
      showLiveTrail={false}
      manifestResult={null}
      localConfigSha256=""
      manifestLoading={false}
      activeWaypoints={[]}
      onCloseConfirm={() => { confirmClosed = true; }}
      onClosePrompt={() => { promptClosed = true; }}
      onConfirmSaveRoutine={noop}
      onCancelSaveRoutine={noop}
      onConfirmRedStamp={noop}
      onCancelRedStamp={noop}
      onConnectTelemetry={noop}
      onDisconnectTelemetry={noop}
      onStartReplay={noop}
      onCheckManifest={noop}
      onToggleTrail={noop}
      onClosePitDialog={noop}
    />
  ));

  try {
    const {container} = mounted;
    const promptDialog = container.querySelector('[data-testid="prompt-dialog"]') as ShimHTMLElement;
    assert.ok(promptDialog);
    assert.equal(promptDialog.open, true);

    const promptInput = container.querySelector('[data-testid="prompt-dialog-input"]') as ShimHTMLElement;
    const promptForm = promptDialog.querySelector('form') as ShimHTMLElement;
    assert.ok(promptInput && promptForm);

    act(() => {
      changeControlValue(promptInput, 'new_auto');
    });
    act(() => {
      promptForm.dispatchEvent(new ShimEvent('submit', {bubbles: true, cancelable: true}));
    });
    assert.equal(promptClosed, true);
    assert.deepEqual(submitted, ['new_auto']);

    const confirmBtn = container.querySelector('[data-testid="confirm-dialog-accept"]') as ShimHTMLElement;
    const cancelBtn = container.querySelector('[data-testid="confirm-dialog-cancel"]') as ShimHTMLElement;
    assert.ok(confirmBtn && cancelBtn);
    assert.equal(cancelBtn.getAttribute('data-autofocus'), 'true');
    assert.equal(promptInput.getAttribute('data-autofocus'), 'true');
    act(() => {
      confirmBtn.click();
    });
    assert.equal(confirmClosed, true);
    assert.deepEqual(confirmed, ['deleted']);
  } finally {
    mounted.unmount();
  }
});

// REQ-DEV-15: plain-English step labels, scannable step cards, StepInspector raw disclosure,
// friendlier ActionsTab & SHA-free PathsTab list rows.
test('plain-English step labels, raw TOML disclosure, Robot actions search, and SHA-free path list render cleanly', () => {
  assert.equal(getVerbMetadata('mpcc').title, 'Drive path (MPCC)');
  assert.equal(getVerbMetadata('deadline').title, 'Until main finishes (deadline)');
  assert.equal(getVerbMetadata('race').title, 'First to finish (race)');

  const mpccSummary = formatHumanStep('mpcc center_cycle');
  assert.equal(mpccSummary.badge, 'Drive');
  assert.equal(mpccSummary.category, 'motion');
  assert.equal(mpccSummary.summary, 'center_cycle');
  assert.equal(mpccSummary.motionPathName, 'center_cycle');

  const compoundSummary = formatHumanStep(
    'parallel mpcc center_cycle & start intake_on',
  );
  assert.equal(compoundSummary.badge, 'Parallel');
  assert.equal(compoundSummary.summary, 'Drive center_cycle + Start intake_on');
  assert.equal(
    extractMotionPathName('deadline follow side_sprint split 1 & do launch_piece'),
    'side_sprint',
  );
  assert.equal(formatHumanStep('not_a_real_verb').category, 'invalid');

  const project = createMockProject();
  const catalog = buildActionCatalog(
    project.actions,
    project.paths,
    project.routines,
    project.subsystems,
  );
  const mounted = mountTest(() => (
    <div>
      <RoutineTab
        routines={project.routines}
        activeRoutineIndex={0}
        isRoutineDirty={false}
        isDemo={false}
        routineValidation={null}
        routineEval={null}
        paths={project.paths}
        activePathIndex={0}
        poses={project.poses}
        actions={project.actions}
        subsystems={project.subsystems}
        selection={{kind: 'step', index: 0}}
        onSelectRoutine={noop}
        onCreateRoutine={noop}
        onDuplicateRoutine={noop}
        onRenameRoutine={noop}
        onDeleteRoutine={noop}
        onSaveRoutine={noop}
        onUpdateStartPose={noop}
        onMatchFirstPathStart={noop}
        onSelectStep={noop}
        onReorderStep={noop}
        onAddStep={noop}
        onRequestDeleteStep={noop}
      />
      <StepInspector
        stepIndex={0}
        rawStep="mpcc center_cycle"
        routineValidation={null}
        routineEval={null}
        paths={project.paths}
        poses={project.poses}
        actions={project.actions}
        subsystems={project.subsystems}
        onUpdateStep={noop}
      />
      <PathsTab
        paths={project.paths}
        activePathIndex={0}
        dirtyPathIndices={new Set()}
        isDemo={false}
        zones={[]}
        poses={project.poses}
        selection={null}
        importError={null}
        onSelectPath={noop}
        onCreatePath={noop}
        onDuplicatePath={noop}
        onRenamePath={noop}
        onDeletePath={noop}
        onImportPathText={noop}
        onImportChoreoText={noop}
        onExportActivePath={noop}
        onSelectZone={noop}
        onAddZone={noop}
        onAppendPoseWaypoint={noop}
      />
      <ActionsTab
        catalog={catalog}
        isViewerMode={false}
        onAddActionToRoutine={noop}
        onPlaceActionOnPath={noop}
      />
    </div>
  ));

  try {
    const {container} = mounted;
    // Canonical verb values remain intact while labels are plain English.
    const newVerbSelect = container.querySelector('[data-testid="new-step-verb"]') as ShimHTMLElement;
    const optionTexts = Array.from(newVerbSelect.querySelectorAll('option')).map(
      o => o.textContent,
    );
    assert.ok(optionTexts.includes('Drive path (MPCC)'));
    assert.ok(optionTexts.includes('Until main finishes (deadline)'));

    // StepInspector tucks Raw step expression inside a collapsed native <details>.
    const rawDisclosure = container.querySelector('[data-testid="raw-step-disclosure"]') as ShimHTMLElement;
    assert.ok(rawDisclosure);
    assert.equal(rawDisclosure.hasAttribute('open'), false);
    assert.ok(rawDisclosure.querySelector('#step-raw'));
    const stepVerbSelect = container.querySelector('#step-verb') as ShimHTMLElement;
    assert.equal(stepVerbSelect.getAttribute('aria-describedby'), 'step-verb-hint');

    // PathsTab hides raw 7-char SHA from visible text while keeping it in tooltip.
    const firstPathBtn = container.querySelector('[data-testid="path-list"] button') as ShimHTMLElement;
    const sha7 = project.paths[0].sha256.slice(0, 7);
    assert.ok(!firstPathBtn.textContent.includes(sha7), firstPathBtn.textContent);
    assert.ok((firstPathBtn.getAttribute('title') ?? '').includes(sha7));

    // ActionsTab uses Robot actions heading, <search> landmark, friendly timeout, and <details> snippets.
    assert.ok(container.textContent.includes('Robot actions'));
    assert.ok(!container.textContent.includes('Student actions'));
    assert.ok(container.querySelector('search'));
    assert.ok(!container.textContent.includes('t_def'));
    assert.ok(container.querySelector('.action-snippets-disclosure'));
  } finally {
    mounted.unmount();
  }
});

// REQ-DEV-14: ErrorBoundary catches child render errors and recovers via Reload button.
test('ErrorBoundary renders accessible fallback UI when a child throws and recovers on reload', () => {
  let shouldThrow = true;
  let reloadCalls = 0;
  const FaultyChild: React.FC = () => {
    if (shouldThrow) throw new Error('Simulated renderer fault');
    return <div data-testid="healthy-child">Recovered workspace</div>;
  };

  const origConsoleError = console.error;
  console.error = () => {};
  const mounted = mountTest(() => (
    <ErrorBoundary
      onReload={() => {
        reloadCalls += 1;
        shouldThrow = false;
      }}
    >
      <FaultyChild />
    </ErrorBoundary>
  ));

  try {
    const fallback = mounted.container.querySelector('[data-testid="error-boundary-fallback"]') as ShimHTMLElement;
    assert.ok(fallback);
    assert.equal(fallback.getAttribute('role'), 'alert');
    assert.match(fallback.textContent, /unexpected error/i);
    assert.match(fallback.textContent, /Simulated renderer fault/);

    const reloadBtn = mounted.container.querySelector('[data-testid="error-boundary-reload"]') as ShimHTMLElement;
    assert.ok(reloadBtn);
    act(() => {
      reloadBtn.click();
    });
    assert.equal(reloadCalls, 1);
    assert.ok(mounted.container.querySelector('[data-testid="healthy-child"]'));
  } finally {
    console.error = origConsoleError;
    mounted.unmount();
  }
});

// REQ-SAFE-35: closed or closing Pit WebSocket must NEVER flip back to 'connected' in checkFreshness().
test('PitTelemetryClient.checkFreshness keeps closed and closing sockets stale even with recent pose', () => {
  let fakeNow = 20_000;
  let fakeSocket: (WebSocketLike & {readyState: number}) | null = null;
  const client = new PitTelemetryClient(
    () => {
      fakeSocket = {
        binaryType: 'arraybuffer',
        readyState: 1,
        onopen: null,
        onclose: null,
        onerror: null,
        onmessage: null,
        close() {
          this.readyState = 3;
        },
      };
      return fakeSocket;
    },
    () => fakeNow,
  );

  try {
    client.connect('10.0.0.2:5800');
    fakeSocket!.onopen?.();
    fakeSocket!.onmessage?.({
      data: JSON.stringify({
        x_m: 2.5,
        y_m: 3.5,
        yaw_rad: 0.1,
        valid: true,
        pose_std_m: 0.01,
      }),
    });
    assert.equal(client.getState().status, 'connected');
    assert.equal(evaluateStampEligibility(client.getState(), fakeNow).allowed, true);

    // Case 1: Socket closes while latest pose is only 50 ms old (< 500 ms threshold).
    fakeNow += 50;
    fakeSocket!.readyState = 3;
    fakeSocket!.onclose?.({code: 1006});
    assert.equal(client.getState().status, 'stale');

    // Freshness watchdog fires 150 ms later: MUST remain 'stale', never 'connected'.
    fakeNow += 150;
    client.checkFreshness();
    assert.equal(client.getState().status, 'stale');
    assert.equal(evaluateStampEligibility(client.getState(), fakeNow).allowed, false);

    // Case 2: Reconnect with a fresh socket, then transition readyState to CLOSING (2) before onclose fires.
    client.connect('10.0.0.2:5800');
    fakeSocket!.readyState = 1;
    fakeSocket!.onopen?.();
    fakeSocket!.onmessage?.({
      data: JSON.stringify({x_m: 2.6, y_m: 3.5, yaw_rad: 0.1, valid: true}),
    });
    assert.equal(client.getState().status, 'connected');

    fakeSocket!.readyState = 2; // CLOSING
    fakeNow += 20;
    client.checkFreshness();
    assert.equal(client.getState().status, 'stale');
  } finally {
    client.dispose();
  }
});

// REQ-DEV-13: React.StrictMode double-invocation must never duplicate undo entries.
test('usePathController undo and redo remain single-step under React.StrictMode', () => {
  const project = createMockProject();
  const initialSpeed = project.paths[0].spec.default_max_speed_mps;

  // Verify pure history transitions directly.
  const s0 = {paths: project.paths, undoStack: [], redoStack: []};
  const s1 = applyPathMutation(s0, 0, p => ({...p, default_max_speed_mps: 2.0}));
  const s2 = applyPathMutation(s1, 0, p => ({...p, default_max_speed_mps: 1.5}));
  assert.equal(s2.undoStack.length, 2);
  const u1 = applyPathUndo(s2, 0);
  assert.equal(u1.paths[0].spec.default_max_speed_mps, 2.0);
  const u2 = applyPathUndo(u1, 0);
  assert.equal(u2.paths[0].spec.default_max_speed_mps, initialSpeed);
  const r1 = applyPathRedo(u2, 0);
  assert.equal(r1.paths[0].spec.default_max_speed_mps, 2.0);

  // Mount inside real <React.StrictMode> to catch nested-setState double-push bugs.
  const mockClient = new MockAutoClient(project);
  let api: ReturnType<typeof usePathController> | null = null;
  const Harness: React.FC = () => {
    const mountedRef = React.useRef(true);
    const ctrl = usePathController({
      activeClient: mockClient,
      isDemo: false,
      mountedRef,
      dialogs: {openConfirm: noop, openPrompt: noop},
      onSelect: noop,
      onResetScrub: noop,
      onBackendError: noop,
      onConfigShaUpdate: noop,
      onSaveError: noop,
    });
    api = ctrl;
    return <div data-testid="speed">{ctrl.activeSpec?.default_max_speed_mps ?? 0}</div>;
  };

  const mounted = mountTest(() => (
    <React.StrictMode>
      <Harness />
    </React.StrictMode>
  ));

  try {
    act(() => {
      api!.initFromProject(project);
    });
    act(() => {
      api!.mutateActiveSpec(p => ({...p, default_max_speed_mps: 2.5}));
    });
    act(() => {
      api!.mutateActiveSpec(p => ({...p, default_max_speed_mps: 1.8}));
    });
    assert.equal(api!.activeSpec?.default_max_speed_mps, 1.8);

    // Single undo MUST step directly from 1.8 -> 2.5 (never stay at 1.8).
    act(() => {
      api!.handleUndo();
    });
    assert.equal(api!.activeSpec?.default_max_speed_mps, 2.5);

    // Second undo steps directly from 2.5 -> initialSpeed.
    act(() => {
      api!.handleUndo();
    });
    assert.equal(api!.activeSpec?.default_max_speed_mps, initialSpeed);

    // Single redo steps directly from initialSpeed -> 2.5.
    act(() => {
      api!.handleRedo();
    });
    assert.equal(api!.activeSpec?.default_max_speed_mps, 2.5);
  } finally {
    mounted.unmount();
  }
});

// REQ-DEV-14: global keyboard shortcuts respect open native <dialog>, isComposing, and contentEditable.
test('useAutoKeyboardShortcuts ignores shortcuts while modal <dialog open>, composing, or in contentEditable', () => {
  const fired: string[] = [];
  const Harness: React.FC<{dialogOpen: boolean}> = ({dialogOpen}) => {
    useAutoKeyboardShortcuts({
      onSavePath: () => fired.push('save'),
      onUndo: () => fired.push('undo'),
      onRedo: () => fired.push('redo'),
      onEscape: () => fired.push('escape'),
      onTogglePlay: () => fired.push('play'),
    });
    return (
      <div>
        <div id="editable" contentEditable="true" suppressContentEditableWarning>
          text
        </div>
        <div id="canvas-area" />
        <dialog open={dialogOpen} />
      </div>
    );
  };

  const mounted = mountTest(() => <Harness dialogOpen={true} />);
  try {
    const win = mounted.dom.window;
    // While <dialog open> is visible, ALL shortcuts must be blocked.
    act(() => {
      win.dispatchEvent(new ShimKeyboardEvent('keydown', {key: ' '}));
      win.dispatchEvent(new ShimKeyboardEvent('keydown', {key: 'z', ctrlKey: true}));
      win.dispatchEvent(new ShimKeyboardEvent('keydown', {key: 's', ctrlKey: true}));
      win.dispatchEvent(new ShimKeyboardEvent('keydown', {key: 'Escape'}));
    });
    assert.deepEqual(fired, []);

    // Close dialog and verify IME composition & contentEditable are still guarded.
    mounted.rerender(() => <Harness dialogOpen={false} />);
    const composingEvt = new ShimKeyboardEvent('keydown', {key: ' '});
    (composingEvt as unknown as {isComposing: boolean}).isComposing = true;
    act(() => {
      win.dispatchEvent(composingEvt);
    });
    assert.deepEqual(fired, []);

    const editable = mounted.container.querySelector('#editable') as ShimHTMLElement;
    act(() => {
      editable.dispatchEvent(new ShimKeyboardEvent('keydown', {key: ' '}));
      editable.dispatchEvent(new ShimKeyboardEvent('keydown', {key: 'z', ctrlKey: true}));
    });
    assert.deepEqual(fired, []);

    // Regular key outside dialog and outside editable triggers cleanly.
    const canvasArea = mounted.container.querySelector('#canvas-area') as ShimHTMLElement;
    act(() => {
      canvasArea.dispatchEvent(new ShimKeyboardEvent('keydown', {key: ' '}));
      canvasArea.dispatchEvent(new ShimKeyboardEvent('keydown', {key: 'z', ctrlKey: true}));
    });
    assert.deepEqual(fired, ['play', 'undo']);
  } finally {
    mounted.unmount();
  }
});

// REQ-SAFE-35: reload confirmation catches unsaved edits on non-active routines.
test('collectUnsavedWorkspaceSummary flags dirty non-active routines and names them in warning', () => {
  const project = createMockProject();
  const routines = [
    ...project.routines,
    {name: 'side_auto_wip', steps: ['wait 1.0']},
  ];
  const summary = collectUnsavedWorkspaceSummary(
    project.paths,
    new Set(),
    routines,
    new Set(['side_auto_wip']),
  );
  assert.equal(summary.hasAny, true);
  assert.deepEqual(summary.dirtyPaths, []);
  assert.deepEqual(summary.dirtyRoutines, ['side_auto_wip']);
  assert.match(formatUnsavedDiscardWarning(summary), /side_auto_wip/);
});

// REQ-DEV-13: TractionStrip guards NaN and Infinity samples cleanly without NaN text or plot crash.
test('TractionStrip guards NaN and Infinity values without emitting NaN readouts', () => {
  const project = createMockProject();
  const baseEval = createMockPathEvaluation(project.paths[0].spec);
  const badSample: EvaluatedSample = {
    ...baseEval.samples[0],
    s_m: 1.0,
    speed_mps: Number.NaN,
    speed_limit_mps: Number.POSITIVE_INFINITY,
    accel_mps2: Number.NaN,
    omega_radps: Number.NaN,
    heading_rad: Number.NaN,
    voltage_v: Number.NaN,
    wheel_grip: [Number.NaN, 0.4, Number.POSITIVE_INFINITY, 0.3],
    module_angles_rad: [Number.NaN, 0, 0, 0],
    module_speeds_mps: [Number.NaN, 2.1, Number.NaN, 1.9],
  };
  const vMax = computeFiniteVMax([badSample, ...baseEval.samples]);
  assert.equal(Number.isFinite(vMax), true);
  assert.ok(vMax >= 1.0);

  const mounted = mountTest(() => (
    <TractionStrip
      evaluation={{
        ...baseEval,
        samples: [badSample, ...baseEval.samples.slice(1)],
      }}
      scrubS={Number.NaN}
      scrubT={0}
      theme="light"
      onScrubSChange={noop}
    />
  ));
  try {
    const text = mounted.container.textContent;
    assert.ok(!text.includes('NaN'), `unexpected NaN in TractionStrip: ${text}`);
    assert.ok(!text.includes('Infinity'), `unexpected Infinity in TractionStrip: ${text}`);
    assert.ok(text.includes('—'));
  } finally {
    mounted.unmount();
  }
});

// REQ-DEV-13, REQ-DEV-14: PathSettingsInspector exposes independent Robot Length
// and Robot Width inputs with live readout and Reset to robot config.
test('PathSettingsInspector edits Robot Length and Width independently and resets to config', () => {
  const project = createMockProject();
  const baseFootprint: RobotFootprint = {
    length_m: 0.753,
    width_m: 0.905,
    modules: [
      {name: 'back_left', x_m: -0.3175, y_m: 0.2413},
      {name: 'back_right', x_m: -0.3175, y_m: -0.2413},
      {name: 'front_left', x_m: 0.3175, y_m: 0.2413},
      {name: 'front_right', x_m: 0.3175, y_m: -0.2413},
    ],
  };
  let latestOverride: RobotFootprintOverride = {};

  const Harness: React.FC = () => {
    const [fpOverride, setFpOverride] = React.useState<RobotFootprintOverride>(
      {},
    );
    latestOverride = fpOverride;
    return (
      <PathSettingsInspector
        spec={project.paths[0].spec}
        evaluation={createMockPathEvaluation(project.paths[0].spec)}
        baseDynamics={project.dynamics}
        dynamicsOverride={{}}
        baseRobotFootprint={baseFootprint}
        footprintOverride={fpOverride}
        isViewerMode={false}
        onMutateSpec={noop}
        onDynamicsOverrideChange={noop}
        onFootprintOverrideChange={setFpOverride}
      />
    );
  };

  const mounted = mountTest(() => <Harness />);
  try {
    const {container} = mounted;
    const lenInput = container.querySelector(
      '[data-testid="robot-length-input"]',
    ) as ShimHTMLElement;
    const widInput = container.querySelector(
      '[data-testid="robot-width-input"]',
    ) as ShimHTMLElement;
    const readout = container.querySelector(
      '[data-testid="robot-footprint-readout"]',
    ) as ShimHTMLElement;
    assert.ok(lenInput && widInput && readout);
    assert.equal((lenInput as unknown as {value: string}).value, '0.753');
    assert.equal((widInput as unknown as {value: string}).value, '0.905');
    assert.match(readout.textContent, /0\.75 × 0\.91 m/);
    assert.equal(
      container.querySelector('[data-testid="reset-footprint-button"]'),
      null,
    );

    // Edit length independently -> width stays at robot config.
    act(() => {
      changeControlValue(lenInput, '1.12');
    });
    assert.deepEqual(latestOverride, {length_m: 1.12});
    assert.match(readout.textContent, /1\.12 × 0\.91 m/);
    assert.ok(
      container.querySelector('[data-testid="footprint-override-badge"]'),
    );

    // Edit width independently -> length override is preserved.
    act(() => {
      changeControlValue(widInput, '0.64');
    });
    assert.deepEqual(latestOverride, {length_m: 1.12, width_m: 0.64});
    assert.match(readout.textContent, /1\.12 × 0\.64 m/);

    // Reset clears both overrides and restores configured rectangle.
    const resetBtn = container.querySelector(
      '[data-testid="reset-footprint-button"]',
    ) as ShimHTMLElement;
    assert.ok(resetBtn);
    act(() => {
      resetBtn.click();
    });
    assert.deepEqual(latestOverride, {});
    assert.match(readout.textContent, /0\.75 × 0\.91 m/);
    assert.equal(
      container.querySelector('[data-testid="reset-footprint-button"]'),
      null,
    );
  } finally {
    mounted.unmount();
  }
});

// REQ-DEV-13: useAutoEvaluators forwards robot_footprint overrides to both
// `/api/evaluate` and `/api/routine/evaluate`.
test('useAutoEvaluators forwards robot_footprint length/width overrides to path and routine evaluators', async () => {
  const project = createMockProject();
  const baseClient = new MockAutoClient(project);
  const seenPathReqs: EvaluateRequest[] = [];
  const seenRoutineReqs: RoutineEvaluateRequest[] = [];
  const spyClient = {
    ...baseClient,
    evaluate: async (req: EvaluateRequest) => {
      seenPathReqs.push(req);
      return baseClient.evaluate(req);
    },
    evaluateRoutine: async (req: RoutineEvaluateRequest) => {
      seenRoutineReqs.push(req);
      return baseClient.evaluateRoutine(req);
    },
  };

  const EvalHarness: React.FC<{fpOverride: RobotFootprintOverride}> = ({
    fpOverride,
  }) => {
    useAutoEvaluators({
      activeClient: spyClient,
      activeSpec: project.paths[0].spec,
      activeRoutine: project.routines[0],
      paths: project.paths,
      alliance: 'blue',
      flip: 'rotate',
      dynamicsOverride: {},
      footprintOverride: fpOverride,
      isPlaying: false,
      playbackSpeed: 1,
      onBackendError: noop,
    });
    return <div />;
  };

  const pendingTimers: Array<() => void> = [];
  const origSetTimeout = globalThis.setTimeout;
  const origClearTimeout = globalThis.clearTimeout;
  globalThis.setTimeout = ((cb: () => void) => {
    pendingTimers.push(cb);
    return pendingTimers.length as unknown as ReturnType<typeof setTimeout>;
  }) as typeof setTimeout;
  globalThis.clearTimeout = (() => {}) as typeof clearTimeout;

  const mounted = mountTest(() => (
    <EvalHarness fpOverride={{length_m: 1.15, width_m: 0.68}} />
  ));
  try {
    await act(async () => {
      while (pendingTimers.length > 0) {
        pendingTimers.shift()?.();
      }
      await Promise.resolve();
    });
    assert.ok(seenPathReqs.length >= 1);
    assert.deepEqual(seenPathReqs[seenPathReqs.length - 1].robot_footprint, {
      length_m: 1.15,
      width_m: 0.68,
    });
    assert.ok(seenRoutineReqs.length >= 1);
    assert.deepEqual(
      seenRoutineReqs[seenRoutineReqs.length - 1].robot_footprint,
      {length_m: 1.15, width_m: 0.68},
    );
    // The total is asked for with predicted drive times.
    assert.ok(seenRoutineReqs[0].predict_drives);
  } finally {
    globalThis.setTimeout = origSetTimeout;
    globalThis.clearTimeout = origClearTimeout;
    mounted.unmount();
  }
});

// REQ-DEV-13, REQ-DEV-14: NumberField and parseFiniteInput allow clearing,
// negatives, and decimals without teleporting to 0 or snapping back.
test('NumberField preserves draft while clearing, typing negatives, and decimals without teleporting to 0', () => {
  assert.equal(parseFiniteInput(''), null);
  assert.equal(parseFiniteInput('   '), null);
  assert.equal(parseFiniteInput('-'), null);
  assert.equal(parseFiniteInput('0'), 0);
  assert.equal(parseFiniteInput('-2.5'), -2.5);
  assert.equal(parseFiniteInput('0.18'), 0.18);

  const commits: number[] = [];
  const Harness: React.FC = () => {
    const [x, setX] = React.useState(1.8);
    const [corridor, setCorridor] = React.useState(0.25);
    return (
      <div>
        <NumberField
          id="test-x"
          label="X"
          step="0.05"
          value={x}
          onNumber={v => {
            commits.push(v);
            setX(v);
          }}
        />
        <NumberField
          id="test-corridor"
          label="Corridor"
          step="0.02"
          min="0.02"
          value={corridor}
          onNumber={v => setCorridor(v)}
        />
      </div>
    );
  };

  const mounted = mountTest(() => <Harness />);
  try {
    const xInput = mounted.container.querySelector('#test-x') as ShimHTMLElement;
    const corInput = mounted.container.querySelector('#test-corridor') as ShimHTMLElement;
    assert.ok(xInput && corInput);

    // Clearing a focused NumberField must NOT call onNumber(0) and must keep "".
    act(() => {
      xInput.focus();
      changeControlValue(xInput, '');
    });
    assert.deepEqual(commits, []);
    assert.equal(xInput.value, '');

    // Typing a negative number commits -2.5 cleanly.
    act(() => {
      changeControlValue(xInput, '-2.5');
    });
    assert.deepEqual(commits, [-2.5]);
    assert.equal(xInput.value, '-2.5');

    // Blurring an empty required field reverts cleanly to the last valid value.
    act(() => {
      changeControlValue(xInput, '');
      xInput.blur();
    });
    assert.equal(xInput.value, '-2.5');

    // Positive-min field holds "0" while typing "0.18" instead of snapping back to "0.25".
    act(() => {
      corInput.focus();
      changeControlValue(corInput, '0');
    });
    assert.equal(corInput.value, '0');
    act(() => {
      changeControlValue(corInput, '0.18');
      corInput.blur();
    });
    assert.equal(corInput.value, '0.18');
  } finally {
    mounted.unmount();
  }
});

// REQ-DEV-14: #path-name-input allows clearing and retyping without snapping back,
// and reverts on blur if left empty.
test('PathSettingsInspector #path-name-input supports clearing while focused and reverts on empty blur', () => {
  const project = createMockProject();
  const Harness: React.FC = () => {
    const [spec, setSpec] = React.useState(project.paths[0].spec);
    const [dyn, setDyn] = React.useState<Record<string, number>>({});
    return (
      <PathSettingsInspector
        spec={spec}
        evaluation={createMockPathEvaluation(spec)}
        baseDynamics={project.dynamics}
        dynamicsOverride={dyn}
        isViewerMode={false}
        onMutateSpec={updater => setSpec(prev => updater(prev))}
        onDynamicsOverrideChange={next => setDyn(next as Record<string, number>)}
      />
    );
  };

  const mounted = mountTest(() => <Harness />);
  try {
    const nameInput = mounted.container.querySelector('#path-name-input') as ShimHTMLElement;
    const muInput = mounted.container.querySelector('#dyn-mu') as ShimHTMLElement;
    assert.ok(nameInput && muInput);
    const originalName = nameInput.value;

    // Clear while focused -> stays empty so user can retype from scratch.
    act(() => {
      nameInput.focus();
      changeControlValue(nameInput, '');
    });
    assert.equal(nameInput.value, '');

    // Blurring while blank reverts to previous non-empty name.
    act(() => {
      nameInput.blur();
    });
    assert.equal(nameInput.value, originalName);

    // Clearing then retyping commits the new path name.
    act(() => {
      nameInput.focus();
      changeControlValue(nameInput, '');
      changeControlValue(nameInput, 'fresh_auto_path');
      nameInput.blur();
    });
    assert.equal(nameInput.value, 'fresh_auto_path');

    // Typing "0" then "0.8" into an empty #dyn-mu override input succeeds.
    act(() => {
      muInput.focus();
      changeControlValue(muInput, '0');
    });
    assert.equal(muInput.value, '0');
    act(() => {
      changeControlValue(muInput, '0.8');
      muInput.blur();
    });
    assert.equal(muInput.value, '0.8');
  } finally {
    mounted.unmount();
  }
});

// REQ-DEV-14: ModalDialog syncs native `close` events and supports opt-in backdrop light-dismiss.
test('ModalDialog syncs native close event to React and light-dismisses only on outside pointerdown+pointerup', () => {
  let closeCalls = 0;
  let openState = true;
  const renderDialog = (open: boolean, lightDismiss: boolean) => (
    <ModalDialog
      open={open}
      lightDismiss={lightDismiss}
      titleId="test-modal-title"
      title="Test Modal"
      testId="test-modal"
      onClose={() => {
        closeCalls += 1;
        openState = false;
      }}
      footer={<button type="button">Done</button>}
    >
      <p>Body</p>
    </ModalDialog>
  );

  const mounted = mountTest(() => renderDialog(true, true));
  try {
    const dialog = mounted.container.querySelector('[data-testid="test-modal"]') as ShimHTMLElement;
    assert.ok(dialog);
    assert.equal(dialog.getAttribute('closedby'), 'any');
    dialog.getBoundingClientRect = () =>
      ({
        x: 100,
        y: 100,
        width: 400,
        height: 300,
        top: 100,
        left: 100,
        right: 500,
        bottom: 400,
        toJSON: () => ({}),
      }) as DOMRect;

    // Drag starting inside dialog and releasing outside must NOT dismiss.
    act(() => {
      dialog.dispatchEvent(new ShimMouseEvent('pointerdown', {clientX: 200, clientY: 200, button: 0}));
      dialog.dispatchEvent(new ShimMouseEvent('pointerup', {clientX: 20, clientY: 20, button: 0}));
    });
    assert.equal(closeCalls, 0);

    // Click starting and ending outside rect dismisses lightDismiss dialog.
    act(() => {
      dialog.dispatchEvent(new ShimMouseEvent('pointerdown', {clientX: 20, clientY: 20, button: 0}));
      dialog.dispatchEvent(new ShimMouseEvent('pointerup', {clientX: 20, clientY: 20, button: 0}));
    });
    assert.equal(closeCalls, 1);

    // Native `close` event while open syncs React state.
    openState = true;
    mounted.rerender(() => renderDialog(true, false));
    assert.equal(dialog.getAttribute('closedby'), 'closerequest');
    act(() => {
      dialog.dispatchEvent(new ShimEvent('close'));
    });
    assert.equal(closeCalls, 2);
    assert.equal(openState, false);

    // Non-lightDismiss modal ignores outside backdrop clicks.
    mounted.rerender(() => renderDialog(true, false));
    act(() => {
      dialog.dispatchEvent(new ShimMouseEvent('pointerdown', {clientX: 10, clientY: 10, button: 0}));
      dialog.dispatchEvent(new ShimMouseEvent('pointerup', {clientX: 10, clientY: 10, button: 0}));
    });
    assert.equal(closeCalls, 2);
  } finally {
    mounted.unmount();
  }
});

// REQ-DEV-14: RightInspector guards dangling selections, preserves unrecognized steps,
// and Tabs enforce read-only Viewer mode.
test('RightInspector falls back on dangling selection, StepInspector flags unknown syntax, and Tabs enforce Viewer mode', () => {
  const project = createMockProject();
  const unknownDraft = parseStepDraft('mystery_verb foo');
  assert.equal(unknownDraft.isUnknown, true);
  assert.equal(unknownDraft.rawUnknown, 'mystery_verb foo');

  const mounted = mountTest(() => (
    <div>
      <RightInspector
        spec={project.paths[0].spec}
        evaluation={createMockPathEvaluation(project.paths[0].spec)}
        routine={project.routines[0]}
        routineValidation={null}
        routineEval={null}
        paths={project.paths}
        poses={project.poses}
        actions={project.actions}
        subsystems={project.subsystems}
        baseDynamics={project.dynamics}
        dynamicsOverride={{}}
        alliance="blue"
        selection={{kind: 'waypoint', index: 99}}
        isViewerMode={false}
        onMutateSpec={noop}
        onDynamicsOverrideChange={noop}
        onInsertWaypointAfter={noop}
        onUpdateStep={noop}
        onRequestDeleteSelection={noop}
      />
      <PathsTab
        paths={project.paths}
        activePathIndex={0}
        dirtyPathIndices={new Set()}
        isDemo={false}
        isViewerMode={true}
        zones={[]}
        poses={project.poses}
        selection={null}
        importError={null}
        onSelectPath={noop}
        onCreatePath={noop}
        onDuplicatePath={noop}
        onRenamePath={noop}
        onDeletePath={noop}
        onImportPathText={noop}
        onImportChoreoText={noop}
        onExportActivePath={noop}
        onSelectZone={noop}
        onAddZone={noop}
        onAppendPoseWaypoint={noop}
      />
      <TomlTab
        routineValidation={{
          ok: true,
          errors: [],
          warnings: [],
          toml_snippet: '[subsystem.routine.test]',
          unified_diff: '',
        }}
        autonomousTomlPath="subsystems/autonomous.toml"
        isRoutineDirty={false}
        isDemo={false}
        isViewerMode={true}
        onSaveRoutine={noop}
      />
    </div>
  ));

  try {
    const {container} = mounted;
    // Dangling waypoint index 99 falls back to Path Settings with no Delete button.
    const title = container.querySelector('.inspector-title') as ShimHTMLElement;
    assert.equal(title.textContent, 'Path Settings');
    assert.equal(container.querySelector('[aria-label^="Delete selected"]'), null);

    // Viewer mode disables PathsTab mutations and TomlTab Save routine.
    assert.equal(
      (container.querySelector('[data-testid="new-path-button"]') as ShimHTMLElement).disabled,
      true,
    );
    assert.equal(
      (container.querySelector('[data-testid="duplicate-path-button"]') as ShimHTMLElement).disabled,
      true,
    );
    assert.equal(
      (container.querySelector('[data-testid="toml-tab-save-button"]') as ShimHTMLElement).disabled,
      true,
    );
    // Empty diff renders clean notice instead of blank <pre>.
    assert.match(
      container.querySelector('[data-testid="toml-diff"]')!.textContent,
      /No changes compared to autonomous\.toml/,
    );
  } finally {
    mounted.unmount();
  }
});

// REQ-DEV-14
test('the project opens on the path its default routine drives first', () => {
  const base = createMockProject();
  const second = structuredClone(base.paths[0]);
  second.spec.name = 'second_path';
  const project = {
    ...base,
    default_routine: 'uses_second',
    paths: [base.paths[0], second],
    routines: [
      {...base.routines[0], name: 'none', steps: []},
      {...base.routines[0], name: 'uses_second', steps: ['mpcc second_path']},
    ],
  };
  assert.equal(firstPathIndexOf(project.routines[1].steps, project.paths), 1);
  assert.equal(firstPathIndexOf([], project.paths), -1);

  const mockClient = new MockAutoClient(project);
  let api: ReturnType<typeof usePathController> | null = null;
  const Harness: React.FC = () => {
    const mountedRef = React.useRef(true);
    api = usePathController({
      activeClient: mockClient,
      isDemo: false,
      mountedRef,
      dialogs: {openConfirm: noop, openPrompt: noop},
      onSelect: noop,
      onResetScrub: noop,
      onBackendError: noop,
      onConfigShaUpdate: noop,
      onSaveError: noop,
    });
    return null;
  };
  const mounted = mountTest(() => <Harness />);
  try {
    act(() => {
      api!.initFromProject(project);
    });
    assert.equal(api!.activeSpec?.name, 'second_path');
  } finally {
    mounted.unmount();
  }
});

// REQ-DEV-14
test('a step of unknown length is told apart from an estimated one', () => {
  assert.equal(isUntimedStep({duration_s: 0, estimated: true}), true);
  assert.equal(isUntimedStep({duration_s: 2, estimated: true}), false);
  assert.equal(isUntimedStep({duration_s: 0, estimated: false}), false);
});

// REQ-DEV-14
test('notices leave out normal slowing but keep real faults', () => {
  const project = createMockProject();
  const evaluation = createMockPathEvaluation(project.paths[0].spec);
  const withWarnings = (kinds: string[]) => ({
    ...evaluation,
    warnings: kinds.map(kind => ({
      ...evaluation.warnings[0],
      kind,
      message: `message for ${kind}`,
    })),
  });
  const render = (kinds: string[]) =>
    mountTest(() => (
      <WarningsPanel
        evaluation={withWarnings(kinds) as typeof evaluation}
        routineEval={null}
        loadWarnings={[]}
        onScrubToS={noop}
        onSelectStep={noop}
      />
    ));
  const quiet = render(['speed_clamped']);
  assert.equal(quiet.container.textContent, '');
  quiet.unmount();
  const loud = render(['speed_clamped', 'obstacle_clearance']);
  assert.match(loud.container.textContent ?? '', /message for obstacle_clearance/);
  assert.doesNotMatch(loud.container.textContent ?? '', /speed_clamped/);
  loud.unmount();
});
