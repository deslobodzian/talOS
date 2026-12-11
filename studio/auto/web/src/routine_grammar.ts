// `autonomous.toml` routine step grammar validator, formatter, TOML snippet
// generator, and comment-preserving unified diff builder.
//
// Locked 100% with C++ `frc/trajectory/routine_grammar.cc`:
//   mpcc <path>
//   follow <traj> [split <index>]
//   drive_to <pose>
//   wait <seconds>
//   do <action> [timeout <seconds>]
//   start <action>
//   stop <target> | <subsystem>:<source>
//   parallel <b1> & <b2> [& ...]   (2..4 non-compound leaf branches)
//   deadline <leader> & <b2> [& ...]
//   race <b1> & <b2> [& ...]

import type {
  Pose2D,
  RoutineStepError,
  RoutineValidateResponse,
  RoutineValidationWarning,
} from './types';

export const LEAF_ROUTINE_VERBS = [
  'mpcc',
  'follow',
  'drive_to',
  'wait',
  'do',
  'start',
  'stop',
] as const;

export const COMPOUND_ROUTINE_VERBS = [
  'parallel',
  'deadline',
  'race',
] as const;

export const ROUTINE_VERBS = [
  ...LEAF_ROUTINE_VERBS,
  ...COMPOUND_ROUTINE_VERBS,
] as const;

export type LeafRoutineVerb = (typeof LEAF_ROUTINE_VERBS)[number];
export type CompoundRoutineVerb = (typeof COMPOUND_ROUTINE_VERBS)[number];
export type RoutineVerb = (typeof ROUTINE_VERBS)[number];

export interface ParsedRoutineStep {
  verb: RoutineVerb;
  arg: string;
  target: string;
  split_index?: number;
  source?: string;
  wait_s?: number;
  timeout_s?: number;
  branches?: ParsedRoutineStep[];
}

export const MIN_ROUTINE_WAIT_S = 1e-5;
export const MAX_ROUTINE_WAIT_S = 3600;
export const MIN_COMPOUND_BRANCHES = 2;
export const MAX_COMPOUND_BRANCHES = 4;

const IDENT_RE = /^[A-Za-z0-9_][A-Za-z0-9_.-]*$/;
const BARE_ROUTINE_NAME_RE = /^[A-Za-z0-9_][A-Za-z0-9_-]*$/;
const NAMING_SEGMENT_RE = /^[a-z](?:[a-z0-9]|_(?=[a-z0-9]))*$/;
const MAX_NAMING_SEGMENT_LEN = 24;
const STRICT_POS_NUM_RE = /^(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][+-]?\d+)?$/;
const CONTROL_CHAR_RE = /[\x00-\x08\x0a-\x1f\x7f]/;

export function isValidRoutineIdentifier(token: string): boolean {
  return IDENT_RE.test(token);
}

export function isValidBareRoutineKey(token: string): boolean {
  return BARE_ROUTINE_NAME_RE.test(token);
}

export function isValidNamingSegment(token: string): boolean {
  return (
    token.length > 0 &&
    token.length <= MAX_NAMING_SEGMENT_LEN &&
    NAMING_SEGMENT_RE.test(token)
  );
}

export function isCompoundVerb(verb: string): verb is CompoundRoutineVerb {
  return (COMPOUND_ROUTINE_VERBS as readonly string[]).includes(verb);
}

export function isMotionVerb(verb: RoutineVerb): boolean {
  return verb === 'mpcc' || verb === 'follow' || verb === 'drive_to';
}

function parseStrictPositiveSeconds(token: string): number | null {
  if (!STRICT_POS_NUM_RE.test(token)) return null;
  if (token.startsWith('0x') || token.startsWith('0X')) return null;
  const v = Number(token);
  if (!Number.isFinite(v) || v < MIN_ROUTINE_WAIT_S || v > MAX_ROUTINE_WAIT_S) {
    return null;
  }
  return v;
}

interface ParseResult {
  step: ParsedRoutineStep | null;
  error: string;
}

function parseStepWithError(raw: string, allowCompound: boolean): ParseResult {
  if (CONTROL_CHAR_RE.test(raw)) {
    return {
      step: null,
      error: 'Step cannot contain newlines or control characters',
    };
  }
  const trimmed = raw.trim();
  if (!trimmed) return {step: null, error: 'Step cannot be empty'};

  const wsIdx = trimmed.search(/\s/);
  const verb = wsIdx === -1 ? trimmed : trimmed.slice(0, wsIdx);
  const rest = wsIdx === -1 ? '' : trimmed.slice(wsIdx).trim();

  if (isCompoundVerb(verb)) {
    if (!allowCompound) {
      return {step: null, error: `Nested compound step "${verb}" is not allowed`};
    }
    if (!rest) {
      return {
        step: null,
        error: `"${verb}" requires at least ${MIN_COMPOUND_BRANCHES} branches separated by '&'`,
      };
    }
    const rawBranches = rest.split('&');
    if (rawBranches.length < MIN_COMPOUND_BRANCHES) {
      return {
        step: null,
        error: `"${verb}" requires at least ${MIN_COMPOUND_BRANCHES} branches separated by '&'`,
      };
    }
    if (rawBranches.length > MAX_COMPOUND_BRANCHES) {
      return {
        step: null,
        error: `"${verb}" allows at most ${MAX_COMPOUND_BRANCHES} branches`,
      };
    }
    const branches: ParsedRoutineStep[] = [];
    for (let i = 0; i < rawBranches.length; i++) {
      const bText = rawBranches[i].trim();
      if (!bText) {
        return {step: null, error: `"${verb}" has empty branch ${i + 1}`};
      }
      const res = parseStepWithError(bText, false);
      if (!res.step) {
        return {step: null, error: `"${verb}" branch ${i + 1}: ${res.error}`};
      }
      branches.push(res.step);
    }
    return {
      step: {verb, arg: rest, target: '', branches},
      error: '',
    };
  }

  const parts = trimmed.split(/\s+/);
  if (!(LEAF_ROUTINE_VERBS as readonly string[]).includes(verb)) {
    return {
      step: null,
      error: `Unknown verb "${verb}" (allowed: ${ROUTINE_VERBS.join(', ')})`,
    };
  }

  if (verb === 'mpcc' || verb === 'drive_to' || verb === 'start') {
    if (parts.length !== 2) {
      return {step: null, error: `"${verb}" expects exactly 1 argument`};
    }
    if (!isValidRoutineIdentifier(parts[1])) {
      return {step: null, error: `"${verb}" has invalid identifier "${parts[1]}"`};
    }
    return {
      step: {verb, arg: parts[1], target: parts[1]},
      error: '',
    };
  }

  if (verb === 'do') {
    if (parts.length !== 2 && parts.length !== 4) {
      return {
        step: null,
        error: '"do" expects "<action>" or "<action> timeout <seconds>"',
      };
    }
    if (!isValidRoutineIdentifier(parts[1])) {
      return {step: null, error: `"do" has invalid identifier "${parts[1]}"`};
    }
    if (parts.length === 4) {
      if (parts[2] !== 'timeout') {
        return {
          step: null,
          error: `"do" expected keyword "timeout", got "${parts[2]}"`,
        };
      }
      const timeoutS = parseStrictPositiveSeconds(parts[3]);
      if (timeoutS === null) {
        return {
          step: null,
          error: `"do" timeout "${parts[3]}" must be a finite number in [1e-5, 3600] s`,
        };
      }
      return {
        step: {
          verb: 'do',
          arg: rest,
          target: parts[1],
          timeout_s: timeoutS,
        },
        error: '',
      };
    }
    return {
      step: {verb: 'do', arg: parts[1], target: parts[1]},
      error: '',
    };
  }

  if (verb === 'follow') {
    if (parts.length !== 2 && parts.length !== 4) {
      return {
        step: null,
        error: '"follow" expects "<trajectory>" or "<trajectory> split <index>"',
      };
    }
    if (!isValidRoutineIdentifier(parts[1])) {
      return {
        step: null,
        error: `"follow" has invalid trajectory identifier "${parts[1]}"`,
      };
    }
    if (parts.length === 4) {
      if (parts[2] !== 'split' || !/^\d+$/.test(parts[3])) {
        return {
          step: null,
          error: 'Expected "follow <traj> [split <non-negative index>]"',
        };
      }
      return {
        step: {
          verb: 'follow',
          arg: rest,
          target: parts[1],
          split_index: Number(parts[3]),
        },
        error: '',
      };
    }
    return {
      step: {verb: 'follow', arg: parts[1], target: parts[1]},
      error: '',
    };
  }

  if (verb === 'wait') {
    if (parts.length !== 2) {
      return {
        step: null,
        error: '"wait" expects exactly 1 duration argument in seconds',
      };
    }
    const secs = parseStrictPositiveSeconds(parts[1]);
    if (secs === null) {
      return {
        step: null,
        error: `wait duration "${parts[1]}" must be a finite unsigned number in [1e-5, 3600] s`,
      };
    }
    return {
      step: {verb: 'wait', arg: parts[1], target: parts[1], wait_s: secs},
      error: '',
    };
  }

  // stop <target> | <subsystem>:<source>
  if (parts.length !== 2) {
    return {
      step: null,
      error: '"stop" expects "<target>" or "<subsystem>:<source>"',
    };
  }
  const arg = parts[1];
  const colon = arg.indexOf(':');
  if (colon === -1) {
    if (!isValidRoutineIdentifier(arg)) {
      return {step: null, error: `"stop" has invalid target identifier "${arg}"`};
    }
    return {
      step: {verb: 'stop', arg, target: arg},
      error: '',
    };
  }
  const sub = arg.slice(0, colon);
  const src = arg.slice(colon + 1);
  if (src.includes(':')) {
    return {
      step: null,
      error: '"stop" expects at most one ":" in "<subsystem>:<source>"',
    };
  }
  if (!isValidNamingSegment(sub)) {
    return {
      step: null,
      error: `"stop" has invalid subsystem segment "${sub}"`,
    };
  }
  if (!isValidNamingSegment(src)) {
    return {
      step: null,
      error: `"stop" has invalid source segment "${src}"`,
    };
  }
  return {
    step: {verb: 'stop', arg, target: sub, source: src},
    error: '',
  };
}

export function parseRoutineStep(raw: string): ParsedRoutineStep | null {
  return parseStepWithError(raw, true).step;
}

export interface RoutineValidationContext {
  knownPaths: ReadonlySet<string>;
  knownPoses: ReadonlySet<string>;
  knownActions: ReadonlySet<string>;
  knownSubsystems?: ReadonlySet<string>;
  actionRequirements?: ReadonlyMap<string, readonly string[]>;
  allowUnregisteredActions?: boolean;
}

function validateLeafSemantics(
  st: ParsedRoutineStep,
  stepIndex: number,
  ctx: RoutineValidationContext,
  errors: RoutineStepError[],
  warnings: RoutineValidationWarning[],
): void {
  const allowUnreg = Boolean(ctx.allowUnregisteredActions);
  const subsystems = ctx.knownSubsystems ?? new Set<string>();

  if (st.verb === 'mpcc' || st.verb === 'follow') {
    if (ctx.knownPaths.size > 0 && !ctx.knownPaths.has(st.target)) {
      errors.push({
        step_index: stepIndex,
        message: `Unknown path/trajectory "${st.target}"`,
      });
    }
  } else if (st.verb === 'drive_to') {
    if (ctx.knownPoses.size > 0 && !ctx.knownPoses.has(st.target)) {
      errors.push({
        step_index: stepIndex,
        message: `Unknown pose "${st.target}"`,
      });
    }
  } else if (st.verb === 'do' || st.verb === 'start') {
    if (!ctx.knownActions.has(st.target)) {
      if (allowUnreg) {
        warnings.push({
          step_index: stepIndex,
          kind: 'unregistered_action',
          message: `Unregistered action "${st.target}"`,
        });
      } else if (ctx.knownActions.size > 0) {
        errors.push({
          step_index: stepIndex,
          message: `Unknown action "${st.target}"`,
        });
      }
    }
  } else if (st.verb === 'stop') {
    if (st.source !== undefined) {
      if (!subsystems.has(st.target)) {
        if (allowUnreg) {
          warnings.push({
            step_index: stepIndex,
            kind: 'unknown_stop_target',
            message: `Unknown subsystem "${st.target}"`,
          });
        } else if (subsystems.size > 0) {
          errors.push({
            step_index: stepIndex,
            message: `Unknown subsystem "${st.target}"`,
          });
        }
      }
    } else {
      const known =
        ctx.knownActions.has(st.target) || subsystems.has(st.target);
      if (!known) {
        if (allowUnreg) {
          warnings.push({
            step_index: stepIndex,
            kind: 'unregistered_action',
            message: `Unregistered stop target "${st.target}"`,
          });
        } else if (ctx.knownActions.size > 0 || subsystems.size > 0) {
          errors.push({
            step_index: stepIndex,
            message: `Unknown stop target "${st.target}"`,
          });
        }
      }
    }
  }
}

export function validateRoutineStepsWithWarnings(
  steps: readonly string[],
  ctx: RoutineValidationContext,
): {errors: RoutineStepError[]; warnings: RoutineValidationWarning[]} {
  const errors: RoutineStepError[] = [];
  const warnings: RoutineValidationWarning[] = [];

  steps.forEach((raw, index) => {
    const res = parseStepWithError(raw, true);
    if (!res.step) {
      errors.push({step_index: index, message: res.error});
      return;
    }
    const st = res.step;
    if (st.branches && st.branches.length > 0) {
      const motionLabels: string[] = [];
      for (const br of st.branches) {
        if (isMotionVerb(br.verb)) motionLabels.push(`${br.verb} ${br.arg}`);
        validateLeafSemantics(br, index, ctx, errors, warnings);
      }
      if (motionLabels.length > 1) {
        errors.push({
          step_index: index,
          kind: 'requirement_conflict',
          subsystem: 'drivetrain',
          actions: motionLabels,
          message: `${st.verb} step ${index + 1}: Compound step cannot run multiple motion branches simultaneously (conflicting subsystem "drivetrain")`,
        });
      }
      const reqMap = ctx.actionRequirements;
      for (let i = 0; i < st.branches.length; i++) {
        const a = st.branches[i];
        if (a.verb !== 'do' && a.verb !== 'start') continue;
        const reqsA = reqMap?.get(a.target);
        if (motionLabels.length > 0 && reqsA?.includes('drivetrain')) {
          errors.push({
            step_index: index,
            kind: 'requirement_conflict',
            subsystem: 'drivetrain',
            actions: [motionLabels[0], a.target],
            message: `${st.verb} step ${index + 1}: motion branch "${motionLabels[0]}" and action "${a.target}" conflict on required subsystem "drivetrain"`,
          });
        }
        for (let j = i + 1; j < st.branches.length; j++) {
          const b = st.branches[j];
          if (b.verb !== 'do' && b.verb !== 'start') continue;
          if (a.target === b.target) {
            errors.push({
              step_index: index,
              kind: 'duplicate_action',
              actions: [a.target, b.target],
              message: `${st.verb} step ${index + 1}: duplicate action "${a.target}" in ${st.verb} step`,
            });
            continue;
          }
          const reqsB = reqMap?.get(b.target);
          if (!reqsA || !reqsB) continue;
          const shared = reqsA.find(r => reqsB.includes(r));
          if (shared) {
            errors.push({
              step_index: index,
              kind: 'requirement_conflict',
              subsystem: shared,
              actions: [a.target, b.target],
              message: `${st.verb} step ${index + 1}: actions "${a.target}" and "${b.target}" conflict on required subsystem "${shared}"`,
            });
          }
        }
      }
    } else {
      validateLeafSemantics(st, index, ctx, errors, warnings);
    }
  });

  return {errors, warnings};
}

export function validateRoutineSteps(
  steps: readonly string[],
  ctx: RoutineValidationContext,
): RoutineStepError[] {
  return validateRoutineStepsWithWarnings(steps, ctx).errors;
}

function escapeTomlString(s: string): string {
  let out = '';
  for (let i = 0; i < s.length; i++) {
    const ch = s[i];
    const code = s.charCodeAt(i);
    if (ch === '\\') out += '\\\\';
    else if (ch === '"') out += '\\"';
    else if (ch === '\n') out += '\\n';
    else if (ch === '\r') out += '\\r';
    else if (ch === '\t') out += '\\t';
    else if (code < 0x20 || code === 0x7f) {
      out += `\\u${code.toString(16).padStart(4, '0')}`;
    } else {
      out += ch;
    }
  }
  return out;
}

export function formatRoutineTomlSnippet(
  name: string,
  steps: readonly string[],
  startPose?: Pose2D,
): string {
  const lines: string[] = [`[subsystem.routine.${name}]`];
  if (startPose) {
    lines.push(`start_x_m = ${startPose.x_m.toFixed(3)}`);
    lines.push(`start_y_m = ${startPose.y_m.toFixed(3)}`);
    lines.push(`start_yaw_rad = ${startPose.yaw_rad.toFixed(4)}`);
  }
  lines.push('steps = [');
  for (const step of steps) {
    lines.push(`  "${escapeTomlString(step.trim())}",`);
  }
  lines.push(']');
  return lines.join('\n') + '\n';
}

// Splice `[subsystem.routine.<name>]` into existing `autonomous.toml` text while
// preserving every comment and every unrelated section verbatim.
export function patchAutonomousTomlPreservingComments(
  originalToml: string,
  routineName: string,
  snippet: string,
): string {
  const header = `[subsystem.routine.${routineName}]`;
  const origLines = originalToml.replace(/\r\n/g, '\n').split('\n');
  const snippetLines = snippet.replace(/\n$/, '').split('\n');

  const startIdx = origLines.findIndex(line => line.trim() === header);
  if (startIdx === -1) {
    const trimmedEnd = originalToml.trimEnd();
    return (trimmedEnd ? trimmedEnd + '\n\n' : '') + snippet;
  }

  let endIdx = origLines.length;
  for (let i = startIdx + 1; i < origLines.length; i++) {
    const trimmed = origLines[i].trim();
    if (trimmed.startsWith('[') && trimmed.endsWith(']')) {
      endIdx = i;
      break;
    }
  }
  let blockEnd = endIdx;
  while (blockEnd > startIdx + 1) {
    const prev = origLines[blockEnd - 1].trim();
    if (prev === '' || prev.startsWith('#')) {
      blockEnd--;
    } else {
      break;
    }
  }

  const out = [
    ...origLines.slice(0, startIdx),
    ...snippetLines,
    ...origLines.slice(blockEnd),
  ];
  return out.join('\n').replace(/\n*$/, '\n');
}

// Deterministic line-level unified diff (`---`/`+++`/`@@`) with 3 lines of context.
export function buildUnifiedDiff(
  filePath: string,
  beforeText: string,
  afterText: string,
  contextLines = 3,
): string {
  if (beforeText === afterText) {
    return `--- a/${filePath}\n+++ b/${filePath}\n(no changes against disk)\n`;
  }
  const a = beforeText.replace(/\r\n/g, '\n').split('\n');
  const b = afterText.replace(/\r\n/g, '\n').split('\n');
  if (a[a.length - 1] === '') a.pop();
  if (b[b.length - 1] === '') b.pop();

  const m = a.length;
  const n = b.length;
  const dp: number[][] = Array.from({length: m + 1}, () =>
    new Array<number>(n + 1).fill(0),
  );
  for (let i = m - 1; i >= 0; i--) {
    for (let j = n - 1; j >= 0; j--) {
      dp[i][j] =
        a[i] === b[j]
          ? dp[i + 1][j + 1] + 1
          : Math.max(dp[i + 1][j], dp[i][j + 1]);
    }
  }

  type Op = {kind: ' ' | '-' | '+'; line: string; aLine: number; bLine: number};
  const ops: Op[] = [];
  let i = 0;
  let j = 0;
  while (i < m && j < n) {
    if (a[i] === b[j]) {
      ops.push({kind: ' ', line: a[i], aLine: i + 1, bLine: j + 1});
      i++;
      j++;
    } else if (dp[i + 1][j] >= dp[i][j + 1]) {
      ops.push({kind: '-', line: a[i], aLine: i + 1, bLine: j + 1});
      i++;
    } else {
      ops.push({kind: '+', line: b[j], aLine: i + 1, bLine: j + 1});
      j++;
    }
  }
  while (i < m) {
    ops.push({kind: '-', line: a[i], aLine: i + 1, bLine: j + 1});
    i++;
  }
  while (j < n) {
    ops.push({kind: '+', line: b[j], aLine: i + 1, bLine: j + 1});
    j++;
  }

  const changedIndices: number[] = [];
  ops.forEach((op, idx) => {
    if (op.kind !== ' ') changedIndices.push(idx);
  });
  if (changedIndices.length === 0) {
    return `--- a/${filePath}\n+++ b/${filePath}\n(no changes against disk)\n`;
  }

  const ranges: Array<[number, number]> = [];
  for (const idx of changedIndices) {
    const start = Math.max(0, idx - contextLines);
    const end = Math.min(ops.length - 1, idx + contextLines);
    const prev = ranges[ranges.length - 1];
    if (prev && start <= prev[1] + 1) {
      prev[1] = Math.max(prev[1], end);
    } else {
      ranges.push([start, end]);
    }
  }

  const out: string[] = [`--- a/${filePath}`, `+++ b/${filePath}`];
  for (const [start, end] of ranges) {
    const slice = ops.slice(start, end + 1);
    const aStart = slice[0].aLine;
    const bStart = slice[0].bLine;
    const aCount = slice.filter(o => o.kind !== '+').length;
    const bCount = slice.filter(o => o.kind !== '-').length;
    out.push(`@@ -${aStart},${aCount} +${bStart},${bCount} @@`);
    for (const op of slice) {
      out.push(`${op.kind}${op.line}`);
    }
  }
  return out.join('\n') + '\n';
}

export function validateAndDiffRoutine(
  name: string,
  steps: readonly string[],
  startPose: Pose2D | undefined,
  autonomousTomlPath: string,
  autonomousTomlText: string,
  ctx: RoutineValidationContext,
): RoutineValidateResponse {
  const {errors, warnings} = validateRoutineStepsWithWarnings(steps, ctx);
  if (!isValidBareRoutineKey(name)) {
    errors.unshift({
      step_index: -1,
      message: `Routine name "${name}" must be a bare TOML key ([A-Za-z0-9_-]+, starting with letter/digit/underscore, no dots)`,
    });
  }
  const toml_snippet = formatRoutineTomlSnippet(name, steps, startPose);
  const patched = patchAutonomousTomlPreservingComments(
    autonomousTomlText,
    name,
    toml_snippet,
  );
  const unified_diff = buildUnifiedDiff(
    autonomousTomlPath,
    autonomousTomlText,
    patched,
  );
  return {
    ok: errors.length === 0,
    errors,
    warnings,
    toml_snippet,
    unified_diff,
  };
}
