// Student Actions catalog & C++ ActionRegistry snippet builder.
// Merges discovered C++/TOML/manifest actions with any unbound action names
// referenced across spatial path events and routine steps (including inside
// parallel / deadline / race branches).

import {parseRoutineStep} from './routine_grammar';
import type {
  ActionKind,
  ActionSummary,
  ProjectPathEntry,
  RoutineSpec,
} from './types';

export type CatalogActionKind = ActionKind | 'unbound';

export interface ActionCatalogEntry {
  name: string;
  kind: CatalogActionKind;
  unbound: boolean;
  subsystem: string;
  source: string;
  summary: string;
  default_timeout_s?: number;
  file_path?: string;
  line?: number;
  pathUsages: string[];
  routineUsages: string[];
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
        summary: 'Referenced in a path or routine, not yet registered in C++ or TOML.',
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

  // Sort: unbound first (needs student attention), then C++, then TOML/manifest, alpha within group.
  const rank = (k: CatalogActionKind): number => {
    if (k === 'unbound') return 0;
    if (k === 'cpp') return 1;
    if (k === 'manifest') return 2;
    return 3;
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
