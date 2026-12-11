// `autonomous.toml` routine step grammar parser and TOML snippet formatter.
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

import type {Pose2D} from './types';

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
const NAMING_SEGMENT_RE = /^[a-z](?:[a-z0-9]|_(?=[a-z0-9]))*$/;
const MAX_NAMING_SEGMENT_LEN = 24;
const STRICT_POS_NUM_RE = /^(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][+-]?\d+)?$/;
const CONTROL_CHAR_RE = /[\x00-\x08\x0a-\x1f\x7f]/;

export function isValidRoutineIdentifier(token: string): boolean {
  return IDENT_RE.test(token);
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
