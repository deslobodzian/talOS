// Plain-English labels, semantic badges, helper descriptions, and human
// step summaries for canonical `autonomous.toml` routine verbs.
//
// Canonical verb tokens (`mpcc`, `follow`, `drive_to`, `wait`, `do`, `start`,
// `stop`, `parallel`, `deadline`, `race`) stay 100% locked with C++
// `frc/trajectory/routine_grammar.cc`; this module only translates them into
// calm, scannable copy for FRC students, drivers, and coaches.

import {
  isCompoundVerb,
  type ParsedRoutineStep,
  parseRoutineStep,
  type RoutineVerb,
} from './routine_grammar';

export type StepVerbCategory =
  | 'motion'
  | 'action'
  | 'timing'
  | 'compound'
  | 'stop'
  | 'invalid';

export interface StepVerbMetadata {
  verb: RoutineVerb;
  title: string;
  badge: string;
  category: StepVerbCategory;
  hint: string;
  targetLabel: string;
  targetHint: string;
}

export const STEP_VERB_METADATA: Readonly<Record<RoutineVerb, StepVerbMetadata>> =
  {
    mpcc: {
      verb: 'mpcc',
      title: 'Drive path (MPCC)',
      badge: 'Drive',
      category: 'motion',
      hint: 'Drives a spatial .path.json route with live MPCC tracking and obstacle avoidance.',
      targetLabel: 'Path to drive',
      targetHint: 'Choose a spatial path from trajectories/.',
    },
    follow: {
      verb: 'follow',
      title: 'Follow Choreo path',
      badge: 'Follow',
      category: 'motion',
      hint: 'Follows a pre-generated Choreo trajectory (optionally a single split).',
      targetLabel: 'Trajectory name',
      targetHint: 'Name of the Choreo trajectory to follow.',
    },
    drive_to: {
      verb: 'drive_to',
      title: 'Drive to pose',
      badge: 'Pose',
      category: 'motion',
      hint: 'Drives directly to a named field pose defined in autonomous.toml.',
      targetLabel: 'Named pose',
      targetHint: 'Pick a named pose from autonomous.toml.',
    },
    wait: {
      verb: 'wait',
      title: 'Wait',
      badge: 'Wait',
      category: 'timing',
      hint: 'Pauses the routine for a fixed number of seconds before continuing.',
      targetLabel: 'Wait duration',
      targetHint: 'Seconds to pause (between 0.01 and 3600 s).',
    },
    do: {
      verb: 'do',
      title: 'Run action',
      badge: 'Action',
      category: 'action',
      hint: 'Runs a robot action and waits until it finishes (or hits its timeout).',
      targetLabel: 'Action to run',
      targetHint: 'Pick a registered Python, C++, or TOML robot action.',
    },
    start: {
      verb: 'start',
      title: 'Run in background',
      badge: 'Start',
      category: 'action',
      hint: 'Starts an action without waiting so the next step begins immediately.',
      targetLabel: 'Background action',
      targetHint: 'Action to launch while later steps run.',
    },
    stop: {
      verb: 'stop',
      title: 'Stop subsystem',
      badge: 'Stop',
      category: 'stop',
      hint: 'Stops a running action or returns a subsystem to its safe idle state.',
      targetLabel: 'Action or subsystem',
      targetHint: 'Action name, subsystem name, or subsystem:source (e.g. intake or drivetrain:auto).',
    },
    parallel: {
      verb: 'parallel',
      title: 'Do together (parallel)',
      badge: 'Parallel',
      category: 'compound',
      hint: 'Runs all branches at the same time and waits for every branch to finish.',
      targetLabel: 'Branches',
      targetHint: 'Add 2–4 steps that execute simultaneously.',
    },
    deadline: {
      verb: 'deadline',
      title: 'Until main finishes (deadline)',
      badge: 'Deadline',
      category: 'compound',
      hint: 'Runs all branches together and stops the others as soon as Branch 1 finishes.',
      targetLabel: 'Branches',
      targetHint: 'Branch 1 is the main timer; other branches stop when Branch 1 finishes.',
    },
    race: {
      verb: 'race',
      title: 'First to finish (race)',
      badge: 'Race',
      category: 'compound',
      hint: 'Runs all branches together and moves on as soon as any branch finishes first.',
      targetLabel: 'Branches',
      targetHint: 'All remaining branches cancel when the fastest branch finishes.',
    },
  };

export function getVerbMetadata(verb: RoutineVerb): StepVerbMetadata {
  return STEP_VERB_METADATA[verb];
}

export interface HumanStepSummary {
  badge: string;
  category: StepVerbCategory;
  summary: string;
  raw: string;
  motionPathName?: string;
}

function formatLeafClause(parsed: ParsedRoutineStep): string {
  switch (parsed.verb) {
    case 'mpcc':
      return `Drive ${parsed.target}`;
    case 'follow':
      return parsed.split_index !== undefined
        ? `Follow ${parsed.target} (split ${parsed.split_index})`
        : `Follow ${parsed.target}`;
    case 'drive_to':
      return `Drive to ${parsed.target}`;
    case 'wait':
      return `Wait ${parsed.arg} s`;
    case 'do':
      return parsed.timeout_s !== undefined
        ? `Run ${parsed.target} (${parsed.timeout_s} s max)`
        : `Run ${parsed.target}`;
    case 'start':
      return `Start ${parsed.target}`;
    case 'stop':
      return `Stop ${parsed.arg}`;
    default:
      return parsed.arg || parsed.verb;
  }
}

export function extractMotionPathName(rawStep: string): string | null {
  const parsed = parseRoutineStep(rawStep);
  if (!parsed) return null;
  if (parsed.verb === 'mpcc' || parsed.verb === 'follow') {
    return parsed.target || null;
  }
  if (parsed.branches) {
    const motionBranch = parsed.branches.find(
      b => b.verb === 'mpcc' || b.verb === 'follow',
    );
    return motionBranch?.target || null;
  }
  return null;
}

// A step the evaluator could put no time on: an action that runs until it is
// done and declares no timeout.
export function isUntimedStep(timing: {
  duration_s: number;
  estimated: boolean;
}): boolean {
  return timing.estimated && timing.duration_s <= 0;
}

// The path a routine drives first, or -1 when it drives none of `paths`.
export function firstPathIndexOf(
  steps: readonly string[],
  paths: ReadonlyArray<{spec: {name: string}}>,
): number {
  for (const step of steps) {
    const name = extractMotionPathName(step);
    const idx = name ? paths.findIndex(p => p.spec.name === name) : -1;
    if (idx >= 0) return idx;
  }
  return -1;
}

export function formatHumanStep(rawStep: string): HumanStepSummary {
  const trimmed = rawStep.trim();
  const parsed = parseRoutineStep(trimmed);
  if (!parsed) {
    return {
      badge: 'Custom',
      category: 'invalid',
      summary: trimmed || '(empty step)',
      raw: rawStep,
    };
  }

  const meta = STEP_VERB_METADATA[parsed.verb];
  if (isCompoundVerb(parsed.verb) && parsed.branches) {
    const joiner = parsed.verb === 'race' ? ' vs ' : ' + ';
    const summary = parsed.branches.map(formatLeafClause).join(joiner);
    const motionPathName = extractMotionPathName(trimmed) ?? undefined;
    return {
      badge: meta.badge,
      category: meta.category,
      summary,
      raw: rawStep,
      motionPathName,
    };
  }

  let summary = parsed.target || parsed.arg;
  if (parsed.verb === 'follow' && parsed.split_index !== undefined) {
    summary = `${parsed.target} (split ${parsed.split_index})`;
  } else if (parsed.verb === 'wait') {
    summary = `${parsed.arg} s`;
  } else if (parsed.verb === 'do' && parsed.timeout_s !== undefined) {
    summary = `${parsed.target} (max ${parsed.timeout_s} s)`;
  } else if (parsed.verb === 'stop') {
    summary = parsed.arg;
  }

  const motionPathName =
    parsed.verb === 'mpcc' || parsed.verb === 'follow'
      ? parsed.target
      : undefined;

  return {
    badge: meta.badge,
    category: meta.category,
    summary,
    raw: rawStep,
    motionPathName,
  };
}
