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
import {StepInspector} from '../web/src/components/StepInspector';
import {createDemoProject, DemoAutoClient} from '../web/src/demo_solver';
import type {ActionSummary} from '../web/src/types';

const noop = () => {};

// REQ-OPS-51
test('Python ActionKind badges, requirements tags, and kind filtering render cleanly in ActionsTab', () => {
  const project = createDemoProject();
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
  const project = createDemoProject();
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
test('DemoAutoClient.validateRoutine detects compound requirement conflicts and passes disjoint branches', async () => {
  const project = createDemoProject();
  project.actions.push(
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
    {
      name: 'py_drive_lock',
      kind: 'python',
      subsystem: 'drivetrain',
      source: 'auto',
      summary: 'Lock wheels',
      requirements: ['drivetrain'],
    },
  );
  const client = new DemoAutoClient(project);

  const conflictRes = await client.validateRoutine({
    name: 'center_two_cycle',
    steps: [
      'parallel do py_arm_score & do py_elev_stow',
      'race do intake_on & do intake_off',
      'deadline mpcc center_cycle & do py_drive_lock',
    ],
  });
  assert.equal(conflictRes.ok, false);
  assert.equal(conflictRes.errors.length, 3);
  assert.equal(conflictRes.errors[0].subsystem, 'superstructure');
  assert.equal(conflictRes.errors[1].subsystem, 'intake');
  assert.equal(conflictRes.errors[2].subsystem, 'drivetrain');

  const disjointRes = await client.validateRoutine({
    name: 'center_two_cycle',
    steps: [
      'parallel mpcc center_cycle & do py_arm_score & do intake_on',
      'deadline do py_elev_stow & do launch_piece',
    ],
  });
  assert.equal(disjointRes.ok, true);
  assert.equal(disjointRes.errors.length, 0);
});
