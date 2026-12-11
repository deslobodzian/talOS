// Student Actions catalog & C++ / Python action snippet builders.
// Merges discovered Python/C++/TOML/manifest actions with any unbound action
// names referenced across spatial path events and routine steps (including
// inside parallel / deadline / race branches).

import {parseRoutineStep} from './routine_grammar';
import type {
  ActionKind,
  ActionSummary,
  ProjectPathEntry,
  RoutineSpec,
} from './types';

export type CatalogActionKind = ActionKind | 'unbound';
export type ActionBadgeTone = 'ok' | 'accent' | 'warn' | 'neutral';

export function actionKindLabel(kind: CatalogActionKind): string {
  if (kind === 'python') return 'Python';
  if (kind === 'cpp') return 'C++';
  if (kind === 'toml') return 'TOML';
  if (kind === 'manifest') return 'Manifest';
  return 'Unbound';
}

export function actionKindTone(kind: CatalogActionKind): ActionBadgeTone {
  if (kind === 'unbound') return 'warn';
  if (kind === 'python') return 'accent';
  if (kind === 'cpp') return 'ok';
  return 'neutral';
}

export interface ActionCatalogEntry {
  name: string;
  kind: CatalogActionKind;
  unbound: boolean;
  subsystem: string;
  source: string;
  summary: string;
  default_timeout_s?: number;
  requirements: string[];
  file_path?: string;
  line?: number;
  pathUsages: string[];
  routineUsages: string[];
}

export function effectiveActionRequirements(act: {
  requirements?: readonly string[];
  subsystem?: string;
}): string[] {
  if (act.requirements !== undefined) {
    return act.requirements.filter(r => r.length > 0);
  }
  return act.subsystem ? [act.subsystem] : [];
}

function collectActionRefsFromStep(
  raw: string,
  subsystems: ReadonlySet<string>,
  out: string[],
): void {
  const parsed = parseRoutineStep(raw);
  if (!parsed) return;
  if (parsed.branches && parsed.branches.length > 0) {
    for (const br of parsed.branches) {
      collectLeafActionRef(br.verb, br.target, br.source, subsystems, out);
    }
    return;
  }
  collectLeafActionRef(parsed.verb, parsed.target, parsed.source, subsystems, out);
}

function collectLeafActionRef(
  verb: string,
  target: string,
  source: string | undefined,
  subsystems: ReadonlySet<string>,
  out: string[],
): void {
  if (!target) return;
  if (verb === 'do' || verb === 'start') {
    out.push(target);
  } else if (verb === 'stop' && source === undefined && !subsystems.has(target)) {
    out.push(target);
  }
}

export function extractActionFromEvent(
  actionText: string,
  subsystems: ReadonlySet<string> | readonly string[] = [],
): string | null {
  const trimmed = actionText.trim();
  if (!trimmed) return null;
  const subSet =
    subsystems instanceof Set ? subsystems : new Set<string>(subsystems);
  const parsed = parseRoutineStep(trimmed);
  if (parsed) {
    if (parsed.verb === 'do' || parsed.verb === 'start') {
      return parsed.target || null;
    }
    if (parsed.verb === 'stop') {
      if (parsed.source !== undefined) return null;
      return subSet.has(parsed.target) ? null : parsed.target || null;
    }
    return null;
  }
  return trimmed;
}

export function buildActionCatalog(
  discovered: readonly ActionSummary[],
  paths: readonly ProjectPathEntry[],
  routines: readonly RoutineSpec[],
  subsystems: readonly string[],
): ActionCatalogEntry[] {
  const subsystemSet = new Set<string>(subsystems);
  for (const a of discovered) {
    if (a.subsystem) subsystemSet.add(a.subsystem);
  }

  const byName = new Map<string, ActionCatalogEntry>();

  for (const act of discovered) {
    byName.set(act.name, {
      name: act.name,
      kind: act.kind ?? 'toml',
      unbound: false,
      subsystem: act.subsystem,
      source: act.source,
      summary: act.summary,
      default_timeout_s: act.default_timeout_s,
      requirements: effectiveActionRequirements(act),
      file_path: act.file_path,
      line: act.line,
      pathUsages: [],
      routineUsages: [],
    });
  }

  const ensureEntry = (name: string): ActionCatalogEntry => {
    let entry = byName.get(name);
    if (!entry) {
      entry = {
        name,
        kind: 'unbound',
        unbound: true,
        subsystem: '',
        source: 'unbound',
        summary:
          'Referenced in a path or routine, not yet registered in C++, Python, or TOML.',
        requirements: [],
        pathUsages: [],
        routineUsages: [],
      };
      byName.set(name, entry);
    }
    return entry;
  };

  for (const p of paths) {
    for (const ev of p.spec.events) {
      const actName = extractActionFromEvent(ev.action, subsystemSet);
      if (!actName) continue;
      const entry = ensureEntry(actName);
      entry.pathUsages.push(p.spec.name);
    }
  }

  for (const r of routines) {
    const refs: string[] = [];
    for (const st of r.steps) {
      collectActionRefsFromStep(st, subsystemSet, refs);
    }
    for (const ref of refs) {
      const entry = ensureEntry(ref);
      entry.routineUsages.push(r.name);
    }
  }

  // Sort: unbound first (needs student attention), then Python, C++, manifest, TOML; alpha within group.
  const rank = (k: CatalogActionKind): number => {
    if (k === 'unbound') return 0;
    if (k === 'python') return 1;
    if (k === 'cpp') return 2;
    if (k === 'manifest') return 3;
    return 4;
  };
  return Array.from(byName.values()).sort(
    (a, b) => rank(a.kind) - rank(b.kind) || a.name.localeCompare(b.name),
  );
}

function escapeCppString(s: string): string {
  return s.replace(/\\/g, '\\\\').replace(/"/g, '\\"');
}

// Generates a zero-allocation `frc::autonomous::ActionRegistry::RegisterFn`
// snippet matching `frc/autonomous/action.h` AND the offline C++ scanner in
// `studio/auto/auto_actions_scan.cc`.
export function generateCppActionSnippet(
  name: string,
  summary = 'Describe what this action does',
  subsystem = 'mechanism',
  defaultTimeoutS = 1.5,
): string {
  const safeName = escapeCppString(name.trim() || 'my_action');
  const safeSummary = escapeCppString(summary.trim() || 'Custom autonomous action');
  const safeSub = escapeCppString(subsystem.trim() || 'mechanism');
  const timeoutLiteral =
    Number.isFinite(defaultTimeoutS) && defaultTimeoutS > 0
      ? defaultTimeoutS.toFixed(1)
      : '1.5';
  return [
    '// Paste into your autonomous node startup (frc/autonomous/action.h):',
    'actions.RegisterFn(',
    `    "${safeName}",`,
    `    "${safeSummary}",`,
    '    [&](const frc::autonomous::ActionContext& /*ctx*/) {',
    '      // Start: command target setpoint',
    '    },',
    '    [&](const frc::autonomous::ActionContext& ctx) {',
    '      // Step: return kRunning until ready, then kSucceeded',
    '      return ctx.elapsed_s() >= 0.25',
    '                 ? frc::autonomous::ActionStatus::kSucceeded',
    '                 : frc::autonomous::ActionStatus::kRunning;',
    '    },',
    '    [&](const frc::autonomous::ActionContext& /*ctx*/) {',
    '      // Cancel: return mechanism to safe idle state',
    '    },',
    `    "${safeSub}", ${timeoutLiteral});`,
  ].join('\n');
}

function escapePythonString(s: string): string {
  return s
    .replace(/\\/g, '\\\\')
    .replace(/"/g, '\\"')
    .replace(/\r/g, '\\r')
    .replace(/\n/g, '\\n');
}

// Generates a `talos.DynamicActionSpec` snippet matching
// `talOS/python/talos/_dynamic_actions.py` AND the offline Python scanner in
// `studio/auto/auto_actions_py_scan.cc`.
export function generatePythonActionSnippet(
  name: string,
  subsystem = 'mechanism',
  summary = 'Custom autonomous action',
  source = 'auto',
): string {
  const safeName = escapePythonString(name.trim() || 'my_action');
  const safeSub = escapePythonString(subsystem.trim() || 'mechanism');
  const safeSource = escapePythonString(source.trim() || 'auto');
  const safeSummary = summary.replace(/[\r\n]+/g, ' ').trim();
  const lines = [
    '# Paste into your Python autonomous node (talos.DynamicActionSpec):',
    'from talos import DynamicActionSpec, DynamicActions',
    '',
  ];
  if (safeSummary) lines.push(`# ${safeSummary}`);
  lines.push(
    'spec = DynamicActionSpec(',
    `    name="${safeName}",`,
    `    subsystem="${safeSub}",`,
    '    target={"setpoint": 1.0},',
    `    source="${safeSource}",`,
    ')',
    'actions = DynamicActions(node, [spec])',
  );
  return lines.join('\n');
}
