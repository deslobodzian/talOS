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
  type ShimHTMLElement,
} from '../../tests/dom_shim';
import {AutoDialogs} from '../web/src/components/AutoDialogs';
import {DiskConflictBanner} from '../web/src/components/ConflictBanner';
import {HeaderBar} from '../web/src/components/HeaderBar';
import {PathsTab} from '../web/src/components/PathsTab';
import {RoutineTab} from '../web/src/components/RoutineTab';
import {StepInspector} from '../web/src/components/StepInspector';
import type {TelemetryConnectionState} from '../web/src/types';
import {createMockProject} from './mock_auto_client';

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
    assert.ok(confirmBtn);
    act(() => {
      confirmBtn.click();
    });
    assert.equal(confirmClosed, true);
    assert.deepEqual(confirmed, ['deleted']);
  } finally {
    mounted.unmount();
  }
});
