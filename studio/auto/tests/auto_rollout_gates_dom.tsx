// Interactive real-DOM component tests for MPCC Rollout preview, editable lag
// assumption badge & clearance margin controls, wall/rollout warnings,
// GateInspector editing, PathsTab gate creation, and usePathController gate
// deletion preserving legacy .path.json (REQ-DEV-51, REQ-DEV-57).

import assert from 'node:assert/strict';
import {test} from 'node:test';
import React, {act} from 'react';
import {createRoot} from 'react-dom/client';

import {
  changeControlValue,
  installDomShim,
  type ShimHTMLElement,
} from '../../tests/dom_shim';
import {PathSettingsInspector} from '../web/src/components/PathSettingsInspector';
import {PathsTab} from '../web/src/components/PathsTab';
import {RightInspector} from '../web/src/components/RightInspector';
import {LAG_ASSUMPTION_LABEL} from '../web/src/components/RolloutSummaryCard';
import {WarningsPanel} from '../web/src/components/WarningsPanel';
import {canonicalizePathSpec} from '../web/src/path_schema';
import type {
  EvaluateRequest,
  RolloutRequest,
  RolloutSettings,
  SpatialPathSpec,
} from '../web/src/types';
import {
  DEFAULT_ROLLOUT_SETTINGS,
  useAutoEvaluators,
} from '../web/src/useAutoEvaluators';
import {usePathController} from '../web/src/usePathController';
import {
  createMockPathEvaluation,
  createMockProject,
  createMockRollout,
  MockAutoClient,
} from './mock_auto_client';

const noop = () => {};

function mountDom(renderFn: () => React.ReactNode) {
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

// REQ-DEV-51, REQ-DEV-57
test('PathSettingsInspector renders MPCC rollout summary, lag assumption badge, and editable lag/delay/clearance controls', () => {
  const project = createMockProject();
  const spec = project.paths[0].spec;
  const evaluation = createMockPathEvaluation(spec);
  const rollout = createMockRollout({
    spec,
    alliance: 'blue',
    flip: 'rotate',
    clearance_margin_m: 0.05,
    delay_s: 0.0,
    velocity_lag_s: 0.03,
  });

  let latestSettings: RolloutSettings = {...DEFAULT_ROLLOUT_SETTINGS};
  const scrubbed: number[] = [];
  const Harness: React.FC = () => {
    const [settings, setSettings] = React.useState<RolloutSettings>(
      DEFAULT_ROLLOUT_SETTINGS,
    );
    latestSettings = settings;
    return (
      <PathSettingsInspector
        spec={spec}
        evaluation={evaluation}
        rollout={rollout}
        rolloutSettings={settings}
        baseDynamics={project.dynamics}
        dynamicsOverride={{}}
        baseRobotFootprint={project.robot_footprint}
        autonomousPeriodS={project.autonomous_period_s}
        isViewerMode={false}
        onMutateSpec={noop}
        onDynamicsOverrideChange={noop}
        onRolloutSettingsChange={setSettings}
        onScrubToS={s => scrubbed.push(s)}
      />
    );
  };

  const mounted = mountDom(() => <Harness />);
  try {
    const {container} = mounted;
    const badge = container.querySelector(
      '[data-testid="lag-assumption-badge"]',
    ) as ShimHTMLElement;
    assert.ok(badge);
    assert.equal(badge.textContent, LAG_ASSUMPTION_LABEL);

    const summaryCard = container.querySelector(
      '[data-testid="rollout-summary-card"]',
    ) as ShimHTMLElement;
    assert.ok(summaryCard);
    assert.match(summaryCard.textContent, /Finished/);
    assert.ok(
      container.querySelector('[data-testid="wall-clearance-readout"]'),
    );

    const showButton = container.querySelector(
      '[data-testid="show-tightest-button"]',
    ) as ShimHTMLElement;
    assert.ok(showButton);
    act(() => {
      showButton.click();
    });
    assert.deepEqual(scrubbed, [
      rollout.samples[rollout.wall_clearance!.worst_sample_index].progress_s_m,
    ]);

    const lagInput = container.querySelector(
      '[data-testid="rollout-plant-lag-input"]',
    ) as ShimHTMLElement;
    const delayInput = container.querySelector(
      '[data-testid="rollout-pure-delay-input"]',
    ) as ShimHTMLElement;
    const marginInput = container.querySelector(
      '[data-testid="clearance-margin-input"]',
    ) as ShimHTMLElement;
    assert.ok(lagInput && delayInput && marginInput);
    assert.equal((lagInput as unknown as {value: string}).value, '30');
    assert.equal((delayInput as unknown as {value: string}).value, '0');
    assert.equal((marginInput as unknown as {value: string}).value, '5');

    act(() => {
      changeControlValue(lagInput, '55');
    });
    assert.equal(latestSettings.velocity_lag_s, 0.055);

    act(() => {
      changeControlValue(delayInput, '20');
    });
    assert.equal(latestSettings.delay_s, 0.02);

    act(() => {
      changeControlValue(marginInput, '8');
    });
    assert.equal(latestSettings.clearance_margin_m, 0.08);
  } finally {
    mounted.unmount();
  }
});

// REQ-DEV-51, REQ-DEV-57
test('useAutoEvaluators schedules /api/evaluate (30 ms) and /api/rollout (180 ms) independently and forwards settings', async () => {
  const project = createMockProject();
  const baseClient = new MockAutoClient(project);
  const evalReqs: EvaluateRequest[] = [];
  const rolloutReqs: RolloutRequest[] = [];
  const spyClient = {
    ...baseClient,
    evaluate: async (req: EvaluateRequest) => {
      evalReqs.push(req);
      return baseClient.evaluate(req);
    },
    rollout: async (req: RolloutRequest) => {
      rolloutReqs.push(req);
      return baseClient.rollout(req);
    },
  };

  let latestRolloutDur = 0;
  const Harness: React.FC<{settings: RolloutSettings}> = ({settings}) => {
    const state = useAutoEvaluators({
      activeClient: spyClient,
      activeSpec: project.paths[0].spec,
      activeRoutine: null,
      paths: project.paths,
      alliance: 'blue',
      flip: 'rotate',
      dynamicsOverride: {},
      rolloutSettings: settings,
      isPlaying: false,
      playbackSpeed: 1,
      onBackendError: noop,
    });
    latestRolloutDur = state.rollout?.duration_s ?? 0;
    return <div />;
  };

  const timers: Array<{delay: number; cb: () => void; cleared: boolean}> = [];
  const origSetTimeout = globalThis.setTimeout;
  const origClearTimeout = globalThis.clearTimeout;
  globalThis.setTimeout = ((cb: () => void, delay?: number) => {
    const entry = {delay: delay ?? 0, cb, cleared: false};
    timers.push(entry);
    return timers.length as unknown as ReturnType<typeof setTimeout>;
  }) as typeof setTimeout;
  globalThis.clearTimeout = ((id: unknown) => {
    const idx = Number(id) - 1;
    if (timers[idx]) timers[idx].cleared = true;
  }) as typeof clearTimeout;

  const mounted = mountDom(() => (
    <Harness
      settings={{
        velocity_lag_s: 0.04,
        delay_s: 0.015,
        clearance_margin_m: 0.07,
      }}
    />
  ));
  try {
    const activeDelays = timers.filter(t => !t.cleared).map(t => t.delay);
    assert.ok(activeDelays.includes(30), `expected 30ms eval debounce: ${activeDelays}`);
    assert.ok(activeDelays.includes(180), `expected 180ms rollout debounce: ${activeDelays}`);

    await act(async () => {
      for (const t of timers) {
        if (!t.cleared) t.cb();
      }
      await Promise.resolve();
      await Promise.resolve();
    });

    assert.equal(evalReqs.length, 1);
    assert.equal(evalReqs[0].clearance_margin_m, 0.07);
    assert.equal(rolloutReqs.length, 1);
    assert.equal(rolloutReqs[0].velocity_lag_s, 0.04);
    assert.equal(rolloutReqs[0].delay_s, 0.015);
    assert.equal(rolloutReqs[0].clearance_margin_m, 0.07);
    assert.ok(latestRolloutDur > 0);
  } finally {
    globalThis.setTimeout = origSetTimeout;
    globalThis.clearTimeout = origClearTimeout;
    mounted.unmount();
  }
});

// REQ-DEV-51, REQ-DEV-57
test('Gate placement, editing via GateInspector, and deleting the last gate preserves legacy .path.json without gates', () => {
  const project = createMockProject();
  const mockClient = new MockAutoClient(project);
  let ctrlApi: ReturnType<typeof usePathController> | null = null;
  let pendingConfirm: (() => void) | null = null;

  const Harness: React.FC = () => {
    const mountedRef = React.useRef(true);
    const [selection, setSelection] = React.useState<
      {kind: 'gate'; index: number} | null
    >(null);
    const ctrl = usePathController({
      activeClient: mockClient,
      isDemo: false,
      mountedRef,
      dialogs: {
        openConfirm: cfg => {
          pendingConfirm = cfg.onConfirm;
        },
        openPrompt: noop,
      },
      onSelect: sel =>
        setSelection(sel?.kind === 'gate' ? sel : null),
      onResetScrub: noop,
      onBackendError: noop,
      onConfigShaUpdate: noop,
      onSaveError: noop,
    });
    ctrlApi = ctrl;
    const spec: SpatialPathSpec | null = ctrl.activeSpec;
    return (
      <div>
        <PathsTab
          paths={ctrl.paths}
          activePathIndex={ctrl.activePathIndex}
          dirtyPathIndices={ctrl.dirtyPathIndices}
          isDemo={false}
          zones={spec?.zones ?? []}
          gates={spec?.gates ?? []}
          poses={project.poses}
          selection={selection}
          importError={null}
          onSelectPath={ctrl.selectPath}
          onCreatePath={ctrl.handleCreatePath}
          onDuplicatePath={ctrl.handleDuplicatePath}
          onRenamePath={ctrl.handleRenamePath}
          onDeletePath={ctrl.handleDeletePath}
          onImportPathText={noop}
          onImportChoreoText={noop}
          onExportActivePath={noop}
          onSelectZone={noop}
          onAddZone={noop}
          onSelectGate={idx => setSelection({kind: 'gate', index: idx})}
          onAddGate={() => ctrl.handleAddGate(project.field)}
          onAppendPoseWaypoint={noop}
        />
        {spec && (
          <RightInspector
            spec={spec}
            evaluation={createMockPathEvaluation(spec)}
            routine={project.routines[0]}
            routineValidation={null}
            routineEval={null}
            paths={ctrl.paths}
            poses={project.poses}
            actions={project.actions}
            subsystems={project.subsystems}
            baseDynamics={project.dynamics}
            dynamicsOverride={{}}
            alliance="blue"
            selection={selection}
            isViewerMode={false}
            onMutateSpec={ctrl.mutateActiveSpec}
            onDynamicsOverrideChange={noop}
            onInsertWaypointAfter={noop}
            onUpdateStep={noop}
            onRequestDeleteSelection={() => {
              if (selection) ctrl.requestDeletePathSelection(selection);
            }}
          />
        )}
      </div>
    );
  };

  const mounted = mountDom(() => <Harness />);
  try {
    act(() => {
      ctrlApi!.initFromProject(project);
    });
    const {container} = mounted;

    // 1. Add a gate from PathsTab.
    const addGateBtn = container.querySelector(
      '[data-testid="add-gate-button"]',
    ) as ShimHTMLElement;
    assert.ok(addGateBtn);
    act(() => {
      addGateBtn.click();
    });
    assert.equal(ctrlApi!.activeSpec?.gates?.length, 1);
    assert.ok(container.querySelector('[data-testid="gate-inspector"]'));

    // 2. Edit gate name, asymmetric left/right corridor widths, and ±90° preset.
    const nameInput = container.querySelector(
      '[data-testid="inspector-gate-name"]',
    ) as ShimHTMLElement;
    const leftInput = container.querySelector(
      '[data-testid="inspector-gate-corridor-left"]',
    ) as ShimHTMLElement;
    const rightInput = container.querySelector(
      '[data-testid="inspector-gate-corridor-right"]',
    ) as ShimHTMLElement;
    const sidewaysBtn = container.querySelector(
      '[data-testid="gate-heading-preset-sideways"]',
    ) as ShimHTMLElement;
    assert.ok(nameInput && leftInput && rightInput && sidewaysBtn);

    act(() => {
      changeControlValue(nameInput, 'narrow_passage');
      changeControlValue(leftInput, '0.14');
      changeControlValue(rightInput, '0.36');
      sidewaysBtn.click();
    });
    const editedGate = ctrlApi!.activeSpec?.gates?.[0];
    assert.equal(editedGate?.name, 'narrow_passage');
    assert.equal(editedGate?.corridor_left_m, 0.14);
    assert.equal(editedGate?.corridor_right_m, 0.36);
    assert.equal(editedGate?.allowed_headings_rad.length, 2);

    // 3. Delete gate via inspector delete button -> confirm -> gates omitted cleanly.
    const delBtn = container.querySelector(
      'button[aria-label="Delete selected gate"]',
    ) as ShimHTMLElement;
    assert.ok(delBtn);
    act(() => {
      delBtn.click();
    });
    assert.ok(pendingConfirm);
    act(() => {
      pendingConfirm!();
    });
    assert.equal(ctrlApi!.activeSpec?.gates, undefined);
    const serialized = canonicalizePathSpec(ctrlApi!.activeSpec!);
    assert.equal(serialized.includes('"gates"'), false);
  } finally {
    mounted.unmount();
  }
});

// REQ-DEV-57
test('WarningsPanel scrubs to exact arc length when a wall collision or rollout warning chip is clicked', () => {
  const project = createMockProject();
  const evaluation = createMockPathEvaluation(project.paths[0].spec);
  const rollout = createMockRollout({
    spec: project.paths[0].spec,
    alliance: 'blue',
    flip: 'rotate',
    clearance_margin_m: 0.05,
    delay_s: 0,
    velocity_lag_s: 0.03,
  });
  const scrubbed: number[] = [];

  const mounted = mountDom(() => (
    <WarningsPanel
      loadWarnings={[]}
      evaluation={{
        ...evaluation,
        warnings: [
          {
            kind: 'wall_collision',
            s_m: 3.25,
            clearance_m: -0.1,
            structure_name: 'north_barrier',
            message: 'Wall collision with north_barrier (-10.0 cm)',
          },
        ],
      }}
      rollout={{
        ...rollout,
        warnings: [
          {
            kind: 'rollout_wall_low_clearance',
            s_m: 4.5,
            clearance_m: 0.02,
            structure_name: 'south_divider',
            message: 'MPCC rollout clearance below margin (2.0 cm)',
          },
        ],
      }}
      routineEval={null}
      onScrubToS={s => scrubbed.push(s)}
      onSelectStep={noop}
    />
  ));
  try {
    const chips = mounted.container.querySelectorAll('button.warning-chip');
    assert.equal(chips.length, 2);
    act(() => {
      (chips[0] as ShimHTMLElement).click();
      (chips[1] as ShimHTMLElement).click();
    });
    assert.deepEqual(scrubbed, [3.25, 4.5]);
  } finally {
    mounted.unmount();
  }
});
