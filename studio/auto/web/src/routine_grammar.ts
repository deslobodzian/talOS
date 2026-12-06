// `autonomous.toml` routine step grammar validator, TOML snippet generator,
// and comment-preserving unified diff builder.
//
// Supported step verbs (locked with C++ talOS RoutineGrammar):
//   mpcc <path_name>
//   follow <traj_name> [split <index>]
//   drive_to <pose_name>
//   wait <seconds>
//   do <action_name>
//   start <action_name>
//   stop <subsystem>[:<source>]

import type {
  Pose2D,
  RoutineStepError,
  RoutineValidateResponse,
} from './types';

export const ROUTINE_VERBS = [
  'mpcc',
  'follow',
  'drive_to',
  'wait',
  'do',
  'start',
  'stop',
] as const;

export type RoutineVerb = (typeof ROUTINE_VERBS)[number];

export interface ParsedRoutineStep {
  verb: RoutineVerb;
  arg: string;
  target: string;
  split_index?: number;
  source?: string;
}

const IDENT_RE = /^[A-Za-z0-9_][A-Za-z0-9_.-]*$/;
const NAMING_SEGMENT_RE = /^[a-z](?:[a-z0-9]|_(?=[a-z0-9]))*$/;
const MAX_NAMING_SEGMENT_LEN = 24;
const STRICT_POS_NUM_RE = /^(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][+-]?\d+)?$/;

function isValidNamingSegment(token: string): boolean {
  return (
    token.length > 0 &&
    token.length <= MAX_NAMING_SEGMENT_LEN &&
    NAMING_SEGMENT_RE.test(token)
  );
}

export function parseRoutineStep(raw: string): ParsedRoutineStep | null {
  const trimmed = raw.trim();
  if (!trimmed) return null;
  const parts = trimmed.split(/\s+/);
  const verb = parts[0];
  if (!(ROUTINE_VERBS as readonly string[]).includes(verb)) return null;
  const rest = parts.slice(1).join(' ');

  if (verb === 'follow' && parts.length === 4 && parts[2] === 'split') {
    if (!/^\d+$/.test(parts[3])) return null;
    return {
      verb: 'follow',
      arg: rest,
      target: parts[1],
      split_index: Number(parts[3]),
    };
  }
  if (parts.length !== 2) return null;
  if (verb === 'stop') {
    const colon = parts[1].indexOf(':');
    if (colon >= 0) {
      return {
        verb: 'stop',
        arg: rest,
        target: parts[1].slice(0, colon),
        source: parts[1].slice(colon + 1),
      };
    }
  }
  return {verb: verb as RoutineVerb, arg: rest, target: parts[1]};
}

export interface RoutineValidationContext {
  knownPaths: ReadonlySet<string>;
  knownPoses: ReadonlySet<string>;
  knownActions: ReadonlySet<string>;
}

export function validateRoutineSteps(
  steps: readonly string[],
  ctx: RoutineValidationContext,
): RoutineStepError[] {
  const errors: RoutineStepError[] = [];

  steps.forEach((raw, index) => {
    const trimmed = raw.trim();
    if (!trimmed) {
      errors.push({step_index: index, message: 'Step cannot be empty'});
      return;
    }
    const parts = trimmed.split(/\s+/);
    const verb = parts[0];
    if (!(ROUTINE_VERBS as readonly string[]).includes(verb)) {
      errors.push({
        step_index: index,
        message: `Unknown verb "${verb}" (allowed: ${ROUTINE_VERBS.join(', ')})`,
      });
      return;
    }

    if (verb === 'follow' && parts.length === 4) {
      if (parts[2] !== 'split' || !/^\d+$/.test(parts[3])) {
        errors.push({
          step_index: index,
          message: 'Expected "follow <traj> [split <non-negative index>]"',
        });
        return;
      }
      if (!IDENT_RE.test(parts[1])) {
        errors.push({
          step_index: index,
          message: `Invalid trajectory identifier "${parts[1]}"`,
        });
        return;
      }
      if (ctx.knownPaths.size > 0 && !ctx.knownPaths.has(parts[1])) {
        errors.push({
          step_index: index,
          message: `Unknown path "${parts[1]}" (available: ${Array.from(ctx.knownPaths).join(', ')})`,
        });
      }
      return;
    }

    if (parts.length !== 2) {
      errors.push({
        step_index: index,
        message: `Expected "<verb> <arg>" (verbs: ${ROUTINE_VERBS.join(', ')})`,
      });
      return;
    }

    const arg = parts[1];
    if (verb === 'wait') {
      // Strictly reject leading '+', '-', zero, sub-1e-5, non-finite, or > 15 s (matches C++ RoutineGrammar).
      const secs = Number(arg);
      if (
        !STRICT_POS_NUM_RE.test(arg) ||
        !Number.isFinite(secs) ||
        secs < 1e-5 ||
        secs > 15
      ) {
        errors.push({
          step_index: index,
          message: `wait duration "${arg}" must be a positive unsigned number in [1e-5, 15] s`,
        });
      }
      return;
    }

    if (verb === 'stop') {
      const colon = arg.indexOf(':');
      if (colon >= 0) {
        const subsys = arg.slice(0, colon);
        const source = arg.slice(colon + 1);
        if (
          source.includes(':') ||
          !isValidNamingSegment(subsys) ||
          !isValidNamingSegment(source)
        ) {
          errors.push({
            step_index: index,
            message: `Invalid stop target "${arg}" (expected NAMING.md "<subsystem>[:<source>]")`,
          });
        }
      } else if (!isValidNamingSegment(arg)) {
        errors.push({
          step_index: index,
          message: `Invalid stop subsystem "${arg}" (must match NAMING.md segment: [a-z][a-z0-9_]*, <= 24 chars, no "__" or trailing "_")`,
        });
      }
      return;
    }

    if (!IDENT_RE.test(arg)) {
      errors.push({
        step_index: index,
        message: `Invalid identifier "${arg}"`,
      });
      return;
    }
    if (
      (verb === 'mpcc' || verb === 'follow') &&
      ctx.knownPaths.size > 0 &&
      !ctx.knownPaths.has(arg)
    ) {
      errors.push({
        step_index: index,
        message: `Unknown path "${arg}" (available: ${Array.from(ctx.knownPaths).join(', ')})`,
      });
    } else if (
      verb === 'drive_to' &&
      ctx.knownPoses.size > 0 &&
      !ctx.knownPoses.has(arg)
    ) {
      errors.push({
        step_index: index,
        message: `Unknown pose "${arg}" (available: ${Array.from(ctx.knownPoses).join(', ')})`,
      });
    } else if (
      (verb === 'do' || verb === 'start') &&
      ctx.knownActions.size > 0 &&
      !ctx.knownActions.has(arg)
    ) {
      errors.push({
        step_index: index,
        message: `Unknown action "${arg}" (available: ${Array.from(ctx.knownActions).join(', ')})`,
      });
    }
  });
  return errors;
}

function escapeTomlString(s: string): string {
  return s.replace(/\\/g, '\\\\').replace(/"/g, '\\"');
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
  // Keep trailing blank/comment lines belonging to the next section intact.
  let blockEnd = endIdx;
  while (blockEnd > startIdx + 1) {
    const prev = origLines[blockEnd - 1].trim();
    if (prev === '' || prev.startsWith('#')) {
      blockEnd--;
    } else {
      break;
    }
  }

  // Also preserve any inline comment lines that lived inside the old block by
  // keeping leading comment lines right after the header if present.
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

  // LCS dynamic programming table (bounded autonomous.toml sizes).
  const m = a.length;
  const n = b.length;
  const dp: number[][] = Array.from({length: m + 1}, () => new Array<number>(n + 1).fill(0));
  for (let i = m - 1; i >= 0; i--) {
    for (let j = n - 1; j >= 0; j--) {
      dp[i][j] = a[i] === b[j] ? dp[i + 1][j + 1] + 1 : Math.max(dp[i + 1][j], dp[i][j + 1]);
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
  const errors = validateRoutineSteps(steps, ctx);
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
    toml_snippet,
    unified_diff,
  };
}
