// Unit & SSR tests for Studio Auto Python actions, subsystem requirements UI,
// Python DynamicActionSpec snippet generation, and compound requirement
// conflict validation.

import assert from 'node:assert/strict';
import {test} from 'node:test';
import React from 'react';
import {renderToStaticMarkup} from 'react-dom/server';

import {
  actionKindLabel,
  actionKindTone,
  buildActionCatalog,
  effectiveActionRequirements,
  generatePythonActionSnippet,
} from '../web/src/action_catalog';
import {ActionsTab, filterActionCatalog} from '../web/src/components/ActionsTab';
import {RightInspector} from '../web/src/components/RightInspector';
import {RoutineTab} from '../web/src/components/RoutineTab';
import {StepInspector} from '../web/src/components/StepInspector';
import type {ActionSummary, RoutineValidateResponse} from '../web/src/types';
import {createMockProject} from './mock_auto_client';

const noop = () => {};

// REQ-OPS-51
test('Python ActionKind badges, requirements tags, and kind filtering render cleanly in ActionsTab', () => {
  const project = createMockProject();
  const pyAction: ActionSummary = {
    name: 'py_intake_run',
    kind: 'python',
    subsystem: 'intake',
    source: 'auto',
    summary: 'Python DynamicAction on intake/auto',
    default_timeout_s: 2.5,
    requirements: ['intake', 'superstructure'],
    file_path: 'main_processor/autonomous/intake_actions.py',
    line: 14,
  };
  const actions: ActionSummary[] = [...project.actions, pyAction];
  const routines = [
    ...project.routines,
    {name: 'py_auto', steps: ['do py_intake_run', 'do unbound_scorer']},
  ];
  const catalog = buildActionCatalog(
    actions,
    project.paths,
    routines,
    project.subsystems,
  );

  assert.equal(actionKindLabel('python'), 'Python');
  assert.equal(actionKindTone('python'), 'accent');
  assert.equal(actionKindLabel('cpp'), 'C++');
  assert.equal(actionKindTone('cpp'), 'ok');
  assert.equal(actionKindLabel('toml'), 'TOML');

  const pyEntry = catalog.find(a => a.name === 'py_intake_run');
  assert.ok(pyEntry);
  assert.equal(pyEntry.kind, 'python');
  assert.deepEqual(pyEntry.requirements, ['intake', 'superstructure']);
  assert.equal(pyEntry.routineUsages.length, 1);

  // Explicit empty requirements stay empty; omitted requirements fall back to subsystem.
  assert.deepEqual(
    effectiveActionRequirements({subsystem: 'arm', requirements: []}),
    [],
  );
  assert.deepEqual(effectiveActionRequirements({subsystem: 'arm'}), ['arm']);

  // Filtering isolates Python vs C++ vs TOML entries accurately.
  assert.deepEqual(
    filterActionCatalog(catalog, 'python').map(a => a.name),
    ['py_intake_run'],
  );
  assert.deepEqual(
    filterActionCatalog(catalog, 'cpp').map(a => a.name),
    ['launch_piece'],
  );
  assert.equal(filterActionCatalog(catalog, 'all').length, catalog.length);

  const html = renderToStaticMarkup(
    React.createElement(ActionsTab, {
      catalog,
      isViewerMode: false,
      onAddActionToRoutine: noop,
      onPlaceActionOnPath: noop,
    }),
  );

  // Distinct Python badge with accent tone, filter bar, requirements tags, and Python copy button.
  assert.ok(html.includes('data-testid="action-filter-bar"'), html);
  assert.ok(html.includes('data-testid="action-filter-python"'), html);
  assert.ok(
    html.includes('data-tone="accent" data-testid="action-kind-py_intake_run">Python<'),
    html,
  );
  assert.ok(html.includes('data-testid="action-reqs-py_intake_run"'), html);
  assert.ok(html.includes('>intake<'), html);
  assert.ok(html.includes('>superstructure<'), html);
  assert.ok(
    html.includes('main_processor/autonomous/intake_actions.py:14'),
    html,
  );
  assert.ok(html.includes('data-testid="copy-python-py_intake_run"'), html);
  assert.ok(html.includes('aria-label="Copy Python snippet"'), html);
});

// REQ-OPS-51
test('generatePythonActionSnippet emits valid escaped talos.DynamicActionSpec code', () => {
  const snippet = generatePythonActionSnippet(
    'py_score_high',
    'arm',
    'Raise arm to "L4"\nand release',
    'auto',
  );
  assert.ok(
    snippet.includes('from talos import DynamicActionSpec, DynamicActions'),
    snippet,
  );
  assert.ok(snippet.includes('DynamicActionSpec('), snippet);
  assert.ok(snippet.includes('name="py_score_high"'), snippet);
  assert.ok(snippet.includes('subsystem="arm"'), snippet);
  assert.ok(snippet.includes('source="auto"'), snippet);
  assert.ok(snippet.includes('DynamicActions(node, [spec])'), snippet);

  const escaped = generatePythonActionSnippet('a"b\\c', 'sub"1', 'desc', 'auto');
  assert.ok(escaped.includes('name="a\\"b\\\\c"'), escaped);
  assert.ok(escaped.includes('subsystem="sub\\"1"'), escaped);
});

// REQ-OPS-51
test('RightInspector and StepInspector surface Python badges, requirements tags, and Python snippet option', () => {
  const project = createMockProject();
  const pyAction: ActionSummary = {
    name: 'py_elevator_up',
    kind: 'python',
    subsystem: 'elevator',
    source: 'auto',
    summary: 'Lift elevator to score height',
    requirements: ['elevator', 'superstructure'],
  };
  const actions: ActionSummary[] = [...project.actions, pyAction];
  const spec = structuredClone(project.paths[0].spec);
  spec.events = [
    {name: 'lift_mark', s_m: 1.5, action: 'py_elevator_up'},
    {name: 'missing_mark', s_m: 3.0, action: 'future_py_action'},
  ];

  const boundEventHtml = renderToStaticMarkup(
    React.createElement(RightInspector, {
      spec,
      evaluation: null,
      routine: project.routines[0],
      routineValidation: null,
      routineEval: null,
      paths: project.paths,
      poses: project.poses,
      actions,
      subsystems: project.subsystems,
      baseDynamics: project.dynamics,
      dynamicsOverride: {},
      alliance: 'blue',
      selection: {kind: 'event', index: 0},
      isViewerMode: false,
      onMutateSpec: noop,
      onDynamicsOverrideChange: noop,
      onInsertWaypointAfter: noop,
      onUpdateStep: noop,
      onRequestDeleteSelection: noop,
    }),
  );
  assert.ok(boundEventHtml.includes('data-testid="event-action-info"'), boundEventHtml);
  assert.ok(
    boundEventHtml.includes('data-tone="accent" data-testid="event-action-kind">Python<'),
    boundEventHtml,
  );
  assert.ok(
    boundEventHtml.includes('data-testid="event-action-requirements"'),
    boundEventHtml,
  );
  assert.ok(boundEventHtml.includes('>elevator<'), boundEventHtml);
  assert.ok(boundEventHtml.includes('>superstructure<'), boundEventHtml);

  const unboundEventHtml = renderToStaticMarkup(
    React.createElement(RightInspector, {
      spec,
      evaluation: null,
      routine: project.routines[0],
      routineValidation: null,
      routineEval: null,
      paths: project.paths,
      poses: project.poses,
      actions,
      subsystems: project.subsystems,
      baseDynamics: project.dynamics,
      dynamicsOverride: {},
      alliance: 'blue',
      selection: {kind: 'event', index: 1},
      isViewerMode: false,
      onMutateSpec: noop,
      onDynamicsOverrideChange: noop,
      onInsertWaypointAfter: noop,
      onUpdateStep: noop,
      onRequestDeleteSelection: noop,
    }),
  );
  assert.ok(unboundEventHtml.includes('data-testid="event-copy-python"'), unboundEventHtml);
  assert.ok(unboundEventHtml.includes('Copy Python snippet'), unboundEventHtml);

  const stepHtml = renderToStaticMarkup(
    React.createElement(StepInspector, {
      stepIndex: 0,
      rawStep: 'parallel do py_elevator_up & do launch_piece',
      routineValidation: null,
      routineEval: null,
      paths: project.paths,
      poses: project.poses,
      actions,
      subsystems: project.subsystems,
      onUpdateStep: noop,
    }),
  );
  assert.ok(stepHtml.includes('data-testid="step-action-reqs-py_elevator_up"'), stepHtml);
  assert.ok(stepHtml.includes('>Python<'), stepHtml);
  assert.ok(stepHtml.includes('>superstructure<'), stepHtml);
  assert.ok(stepHtml.includes('data-testid="step-action-reqs-launch_piece"'), stepHtml);
});

// REQ-OPS-51
test('StepInspector and RoutineTab surface server requirement_conflict errors and block TOML save', () => {
  const project = createMockProject();
  const actions: ActionSummary[] = [
    ...project.actions,
    {
      name: 'py_arm_score',
      kind: 'python',
      subsystem: 'arm',
      source: 'auto',
      summary: 'Score with arm',
      requirements: ['arm', 'superstructure'],
    },
    {
      name: 'py_elev_stow',
      kind: 'python',
      subsystem: 'elevator',
      source: 'auto',
      summary: 'Stow elevator',
      requirements: ['elevator', 'superstructure'],
    },
  ];
  const validation: RoutineValidateResponse = {
    ok: false,
    errors: [
      {
        step_index: 0,
        kind: 'requirement_conflict',
        subsystem: 'superstructure',
        actions: ['py_arm_score', 'py_elev_stow'],
        message:
          'parallel step 1: actions "py_arm_score" and "py_elev_stow" conflict on required subsystem "superstructure"',
      },
    ],
    warnings: [],
    toml_snippet: '',
    unified_diff: '',
  };

  const stepHtml = renderToStaticMarkup(
    React.createElement(StepInspector, {
      stepIndex: 0,
      rawStep: 'parallel do py_arm_score & do py_elev_stow',
      routineValidation: validation,
      routineEval: null,
      paths: project.paths,
      poses: project.poses,
      actions,
      subsystems: project.subsystems,
      onUpdateStep: noop,
    }),
  );
  assert.ok(stepHtml.includes('role="alert"'), stepHtml);
  assert.ok(stepHtml.includes('superstructure'), stepHtml);

  const routineHtml = renderToStaticMarkup(
    React.createElement(RoutineTab, {
      routines: [
        {
          name: 'conflict_auto',
          steps: ['parallel do py_arm_score & do py_elev_stow'],
        },
      ],
      activeRoutineIndex: 0,
      isRoutineDirty: true,
      isDemo: false,
      routineValidation: validation,
      routineEval: null,
      paths: project.paths,
      activePathIndex: 0,
      poses: project.poses,
      actions,
      subsystems: project.subsystems,
      selection: {kind: 'step', index: 0},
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
    }),
  );
  assert.ok(routineHtml.includes('1 err'), routineHtml);
  assert.ok(routineHtml.includes('superstructure'), routineHtml);
  assert.ok(
    /disabled=""[^>]*data-testid="save-routine-button"|data-testid="save-routine-button"[^>]*disabled/.test(
      routineHtml,
    ),
    routineHtml,
  );
});
