// Offline Choreo `.traj` converter and full multi-step routine evaluator for
// `DemoAutoClient`, matching the response contracts of
// `POST /api/path/import-choreo` and `POST /api/routine/evaluate`.

import {
  clamp,
  lerpAngleRad,
  transformPoseForAlliance,
} from './field_math';
import {resolveAutonomousPeriodS} from './path_helpers';
import {canonicalizePathSpec, sha256Hex} from './path_schema';
import {
  isMotionVerb,
  isValidRoutineIdentifier,
  parseRoutineStep,
  type ParsedRoutineStep,
} from './routine_grammar';
import type {
  Alliance,
  AllianceFlip,
  DynamicsSummary,
  EvaluateResponse,
  EvaluatedSample,
  FieldDimensions,
  ImportChoreoRequest,
  ImportChoreoResponse,
  Pose2D,
  ProjectResponse,
  RoutineDiscontinuity,
  RoutineEvaluateRequest,
  RoutineEvaluateResponse,
  RoutineEvalWarning,
  RoutineSegment,
  RoutineStepBranchTiming,
  RoutineStepTiming,
  SpatialEventMarker,
  SpatialPathSpec,
  SpatialWaypoint,
} from './types';

const CHOREO_MIN_VERSION = 1;
const CHOREO_MAX_VERSION = 3;
const DEFAULT_CHOREO_SPACING_M = 1.0;
const DEFAULT_CHOREO_CORRIDOR_M = 0.25;
const STOP_SPEED_THRESHOLD_MPS = 0.08;
const POSE_DISCONTINUITY_THRESHOLD_M = 0.25;
const STRAIGHT_LINE_MAX_SPEED_MPS = 3.2;
const STRAIGHT_LINE_ACCEL_MPS2 = 3.0;

interface ChoreoSample {
  t: number;
  x: number;
  y: number;
  heading: number;
  vx: number;
  vy: number;
}

export function importChoreoOffline(
  req: ImportChoreoRequest,
): ImportChoreoResponse {
  let doc: Record<string, unknown>;
  try {
    const raw =
      typeof req.choreo_json === 'string'
        ? (JSON.parse(req.choreo_json) as unknown)
        : req.choreo_json;
    if (!raw || typeof raw !== 'object' || Array.isArray(raw)) {
      return {ok: false, error: 'Choreo .traj payload must be a JSON object.'};
    }
    doc = raw as Record<string, unknown>;
  } catch (err) {
    return {
      ok: false,
      error: `Invalid Choreo JSON: ${err instanceof Error ? err.message : String(err)}`,
    };
  }

  const version = doc.version;
  if (
    typeof version !== 'number' ||
    !Number.isInteger(version) ||
    version < CHOREO_MIN_VERSION ||
    version > CHOREO_MAX_VERSION
  ) {
    return {
      ok: false,
      error: `Unsupported Choreo trajectory version ${String(version)} (supported: ${CHOREO_MIN_VERSION}..${CHOREO_MAX_VERSION}).`,
    };
  }

  const traj = doc.trajectory as Record<string, unknown> | undefined;
  if (!traj || typeof traj !== 'object' || !Array.isArray(traj.samples)) {
    return {ok: false, error: 'Choreo .traj missing trajectory.samples array.'};
  }
  if (traj.samples.length < 2) {
    return {
      ok: false,
      error: 'Choreo trajectory.samples must contain at least 2 samples.',
    };
  }

  const samples: ChoreoSample[] = [];
  for (let i = 0; i < traj.samples.length; i++) {
    const s = traj.samples[i] as Record<string, unknown>;
    if (
      !s ||
      typeof s !== 'object' ||
      typeof s.t !== 'number' ||
      typeof s.x !== 'number' ||
      typeof s.y !== 'number' ||
      typeof s.heading !== 'number' ||
      !Number.isFinite(s.t) ||
      !Number.isFinite(s.x) ||
      !Number.isFinite(s.y) ||
      !Number.isFinite(s.heading)
    ) {
      return {
        ok: false,
        error: `Choreo trajectory.samples[${i}] has missing or non-finite fields.`,
      };
    }
    samples.push({
      t: s.t,
      x: s.x,
      y: s.y,
      heading: s.heading,
      vx: typeof s.vx === 'number' && Number.isFinite(s.vx) ? s.vx : 0,
      vy: typeof s.vy === 'number' && Number.isFinite(s.vy) ? s.vy : 0,
    });
  }

  const rawSplits = Array.isArray(traj.splits) ? traj.splits : [];
  const splitSet = new Set<number>();
  for (const sp of rawSplits) {
    if (typeof sp === 'number' && Number.isInteger(sp) && sp >= 0 && sp < samples.length) {
      splitSet.add(sp);
    }
  }

  const spacingM =
    typeof req.max_waypoint_spacing_m === 'number' &&
    Number.isFinite(req.max_waypoint_spacing_m) &&
    req.max_waypoint_spacing_m > 0
      ? req.max_waypoint_spacing_m
      : DEFAULT_CHOREO_SPACING_M;
  const corridorM =
    typeof req.corridor_m === 'number' &&
    Number.isFinite(req.corridor_m) &&
    req.corridor_m > 0
      ? req.corridor_m
      : DEFAULT_CHOREO_CORRIDOR_M;

  // Compute cumulative arc length and peak speed.
  const cumS: number[] = [0];
  let maxSpeedMps = 1.0;
  for (let i = 1; i < samples.length; i++) {
    const ds = Math.hypot(
      samples[i].x - samples[i - 1].x,
      samples[i].y - samples[i - 1].y,
    );
    cumS.push(cumS[i - 1] + ds);
    const spd = Math.hypot(samples[i].vx, samples[i].vy);
    if (spd > maxSpeedMps) maxSpeedMps = spd;
  }
  const totalLenM = cumS[cumS.length - 1];
  if (totalLenM <= 1e-4) {
    return {ok: false, error: 'Choreo trajectory has zero arc length.'};
  }

  const keptIndices: number[] = [0];
  let lastKeptS = 0;
  for (let i = 1; i < samples.length - 1; i++) {
    const isSplit = splitSet.has(i);
    const spd = Math.hypot(samples[i].vx, samples[i].vy);
    const isStop = spd <= STOP_SPEED_THRESHOLD_MPS;
    if (isSplit || isStop || cumS[i] - lastKeptS >= spacingM) {
      if (cumS[i] - cumS[keptIndices[keptIndices.length - 1]] > 0.05) {
        keptIndices.push(i);
        lastKeptS = cumS[i];
      }
    }
  }
  if (keptIndices[keptIndices.length - 1] !== samples.length - 1) {
    keptIndices.push(samples.length - 1);
  }

  const waypoints: SpatialWaypoint[] = keptIndices.map((idx, pos) => {
    const s = samples[idx];
    const isEnd = pos === 0 || pos === keptIndices.length - 1;
    const spd = Math.hypot(s.vx, s.vy);
    const wp: SpatialWaypoint = {
      x_m: Number(s.x.toFixed(4)),
      y_m: Number(s.y.toFixed(4)),
      heading_rad: Number(s.heading.toFixed(5)),
    };
    if (isEnd || splitSet.has(idx) || spd <= STOP_SPEED_THRESHOLD_MPS) {
      wp.stop = true;
    }
    return wp;
  });

  const events: SpatialEventMarker[] = [];
  if (Array.isArray(doc.events)) {
    for (const rawEv of doc.events) {
      if (!rawEv || typeof rawEv !== 'object') continue;
      const evObj = rawEv as Record<string, unknown>;
      const evName = typeof evObj.name === 'string' ? evObj.name.trim() : '';
      const from = evObj.from as Record<string, unknown> | undefined;
      if (!evName || !from || typeof from.targetTimestamp !== 'number') continue;
      const offsetObj = from.offset as Record<string, unknown> | undefined;
      const offsetVal =
        offsetObj && typeof offsetObj.val === 'number' && Number.isFinite(offsetObj.val)
          ? offsetObj.val
          : 0;
      const tEv = from.targetTimestamp + offsetVal;
      if (!Number.isFinite(tEv) || tEv < 0) continue;

      let sAtT = 0;
      for (let i = 1; i < samples.length; i++) {
        if (samples[i].t >= tEv) {
          const span = Math.max(1e-9, samples[i].t - samples[i - 1].t);
          const alpha = clamp((tEv - samples[i - 1].t) / span, 0, 1);
          sAtT = cumS[i - 1] + (cumS[i] - cumS[i - 1]) * alpha;
          break;
        }
        sAtT = cumS[i];
      }
      const action = isValidRoutineIdentifier(evName) ? evName : 'action';
      events.push({
        name: evName,
        s_m: Number(clamp(sAtT, 0, totalLenM).toFixed(3)),
        action,
      });
    }
  }

  const rawName =
    req.name?.trim() ||
    (typeof doc.name === 'string' && doc.name.trim() ? doc.name.trim() : '') ||
    'imported_choreo';

  const spec: SpatialPathSpec = {
    version: 1,
    name: rawName,
    sample_spacing_m: 0.1,
    default_corridor_m: corridorM,
    default_max_speed_mps: Number(clamp(maxSpeedMps, 1.5, 6.0).toFixed(2)),
    default_max_accel_mps2: 3.5,
    waypoints,
    zones: [],
    obstacles: [],
    events,
  };

  const canonical_json = canonicalizePathSpec(spec);
  return {
    ok: true,
    spec,
    canonical_json,
    sha256: sha256Hex(canonical_json),
    source_duration_s: Number(
      (samples[samples.length - 1].t - samples[0].t).toFixed(3),
    ),
    split_count: Math.max(1, splitSet.size),
    event_count: events.length,
  };
}

interface LeafOutcome {
  duration_s: number;
  estimated: boolean;
  is_motion: boolean;
  end_pose?: Pose2D;
}

export type PathEvaluatorFn = (
  spec: SpatialPathSpec,
  alliance: Alliance,
  field: FieldDimensions,
  dynamics: DynamicsSummary,
  dynamicsOverride?: Partial<DynamicsSummary>,
  flip?: AllianceFlip,
) => EvaluateResponse;

export function evaluateRoutineOffline(
  project: ProjectResponse,
  req: RoutineEvaluateRequest,
  evalPath: PathEvaluatorFn,
): RoutineEvaluateResponse {
  const alliance: Alliance = req.alliance ?? 'blue';
  const flip: AllianceFlip = req.flip ?? 'rotate';
  const pathOverrides = req.path_overrides ?? {};

  const step_timings: RoutineStepTiming[] = [];
  const segments: RoutineSegment[] = [];
  const discontinuities: RoutineDiscontinuity[] = [];
  const warnings: RoutineEvalWarning[] = [];

  let currentPose: Pose2D | undefined = req.start_pose
    ? transformPoseForAlliance(req.start_pose, alliance, project.field, flip)
    : undefined;

  const findSpec = (name: string): SpatialPathSpec | null => {
    if (pathOverrides[name]) return pathOverrides[name];
    const hit = project.paths.find(p => p.spec.name === name || p.name === name);
    return hit ? hit.spec : null;
  };

  const checkDiscontinuity = (
    stepIndex: number,
    pathName: string,
    priorPose: Pose2D | undefined,
    startPose: Pose2D,
  ) => {
    if (!priorPose) return;
    const gapM = Math.hypot(
      startPose.x_m - priorPose.x_m,
      startPose.y_m - priorPose.y_m,
    );
    if (gapM > POSE_DISCONTINUITY_THRESHOLD_M) {
      discontinuities.push({
        step_index: stepIndex,
        path_name: pathName,
        gap_m: Number(gapM.toFixed(3)),
        from_pose: priorPose,
        to_pose: startPose,
        message: `Step ${stepIndex + 1} (${pathName}) starts ${gapM.toFixed(2)} m from prior end pose`,
      });
    }
  };

  const evalLeaf = (
    st: ParsedRoutineStep,
    stepIndex: number,
    tStartS: number,
    priorPose: Pose2D | undefined,
  ): LeafOutcome => {
    const isMotion = isMotionVerb(st.verb);
    if (st.verb === 'mpcc' || st.verb === 'follow') {
      const spec = findSpec(st.target);
      if (!spec) {
        warnings.push({
          step_index: stepIndex,
          kind: 'missing_path',
          message: `Path/trajectory "${st.target}" not found`,
        });
        return {duration_s: 0, estimated: true, is_motion: true};
      }
      const res = evalPath(
        spec,
        alliance,
        project.field,
        project.dynamics,
        req.dynamics_override,
        flip,
      );
      if (!res.ok || res.samples.length === 0) {
        warnings.push({
          step_index: stepIndex,
          kind: 'path_eval_error',
          message: !res.ok ? res.error : `Path "${st.target}" produced no samples`,
        });
        return {duration_s: 0, estimated: true, is_motion: true};
      }
      const first = res.samples[0];
      const last = res.samples[res.samples.length - 1];
      checkDiscontinuity(stepIndex, st.target, priorPose, {
        x_m: first.x_m,
        y_m: first.y_m,
        yaw_rad: first.heading_rad,
      });
      for (const w of res.warnings) {
        if (w.kind === 'cycle_over_budget') continue;
        warnings.push({...w, step_index: stepIndex});
      }
      segments.push({
        step_index: stepIndex,
        kind: st.verb,
        target: st.target,
        t_start_s: Number(tStartS.toFixed(3)),
        t_end_s: Number((tStartS + res.duration_s).toFixed(3)),
        duration_s: res.duration_s,
        total_length_m: res.total_length_m,
        samples: res.samples.map(s => ({...s, routine_t_s: tStartS + s.t_s})),
        markers: res.markers.map(m => ({...m, routine_t_s: tStartS + m.t_s})),
      });
      return {
        duration_s: res.duration_s,
        estimated: false,
        is_motion: true,
        end_pose: {x_m: last.x_m, y_m: last.y_m, yaw_rad: last.heading_rad},
      };
    }

    if (st.verb === 'drive_to') {
      const pose = project.poses.find(p => p.name === st.target);
      if (!pose) {
        warnings.push({
          step_index: stepIndex,
          kind: 'missing_pose',
          message: `Named pose "${st.target}" not found`,
        });
        return {duration_s: 0, estimated: true, is_motion: true};
      }
      const dest = transformPoseForAlliance(pose, alliance, project.field, flip);
      const origin = priorPose ?? dest;
      if (!priorPose) {
        warnings.push({
          step_index: stepIndex,
          kind: 'no_prior_pose',
          message: `No start_pose or prior motion before drive_to "${st.target}"`,
        });
      }
      const dist = Math.hypot(dest.x_m - origin.x_m, dest.y_m - origin.y_m);
      const tAccel = STRAIGHT_LINE_MAX_SPEED_MPS / STRAIGHT_LINE_ACCEL_MPS2;
      const dAccel = 0.5 * STRAIGHT_LINE_ACCEL_MPS2 * tAccel * tAccel;
      const durS =
        dist <= 1e-4
          ? 0
          : dist < 2 * dAccel
            ? 2 * Math.sqrt(dist / STRAIGHT_LINE_ACCEL_MPS2)
            : 2 * tAccel + (dist - 2 * dAccel) / STRAIGHT_LINE_MAX_SPEED_MPS;
      const stepsN = Math.max(2, Math.min(40, Math.ceil(dist / 0.15)));
      const segSamples: EvaluatedSample[] = [];
      for (let k = 0; k <= stepsN; k++) {
        const u = k / stepsN;
        segSamples.push({
          s_m: dist * u,
          t_s: durS * u,
          routine_t_s: tStartS + durS * u,
          x_m: origin.x_m + (dest.x_m - origin.x_m) * u,
          y_m: origin.y_m + (dest.y_m - origin.y_m) * u,
          heading_rad: lerpAngleRad(origin.yaw_rad, dest.yaw_rad, u),
          curvature_radpm: 0,
          speed_mps: u === 0 || u === 1 ? 0 : dist / Math.max(0.1, durS),
          speed_limit_mps: STRAIGHT_LINE_MAX_SPEED_MPS,
          accel_mps2: 0,
          omega_radps: 0,
          wheel_grip: [0, 0, 0, 0],
          voltage_v: project.dynamics.nominal_voltage_v,
        });
      }
      segments.push({
        step_index: stepIndex,
        kind: 'drive_to',
        target: st.target,
        t_start_s: Number(tStartS.toFixed(3)),
        t_end_s: Number((tStartS + durS).toFixed(3)),
        duration_s: Number(durS.toFixed(3)),
        total_length_m: Number(dist.toFixed(3)),
        samples: segSamples,
        markers: [],
      });
      return {
        duration_s: Number(durS.toFixed(3)),
        estimated: false,
        is_motion: true,
        end_pose: dest,
      };
    }

    if (st.verb === 'wait') {
      return {
        duration_s: st.wait_s ?? 0,
        estimated: false,
        is_motion: false,
      };
    }

    if (st.verb === 'do') {
      const act = project.actions.find(a => a.name === st.target);
      let estS = st.timeout_s && st.timeout_s > 0 ? st.timeout_s : 0;
      if (!act) {
        warnings.push({
          step_index: stepIndex,
          kind: 'unregistered_action',
          message: `Action "${st.target}" is not registered`,
        });
      } else if (estS <= 0 && act.default_timeout_s && act.default_timeout_s > 0) {
        estS = act.default_timeout_s;
      }
      return {
        duration_s: estS,
        estimated: estS <= 0,
        is_motion: false,
      };
    }

    return {duration_s: 0, estimated: false, is_motion: isMotion};
  };

  let tCursorS = 0;
  for (let i = 0; i < req.steps.length; i++) {
    const parsed = parseRoutineStep(req.steps[i]);
    if (!parsed) {
      return {
        ok: false,
        step_index: i,
        error: `step ${i}: invalid routine step "${req.steps[i]}"`,
      };
    }
    if (parsed.branches && parsed.branches.length > 0) {
      let motionCount = 0;
      let nextPose: Pose2D | undefined;
      const branches: RoutineStepBranchTiming[] = [];
      const outcomes: LeafOutcome[] = [];
      for (const br of parsed.branches) {
        const out = evalLeaf(br, i, tCursorS, currentPose);
        if (out.is_motion) motionCount++;
        if (out.end_pose) nextPose = out.end_pose;
        branches.push({
          kind: br.verb,
          target: br.target,
          t_start_s: Number(tCursorS.toFixed(3)),
          t_end_s: Number((tCursorS + out.duration_s).toFixed(3)),
          duration_s: Number(out.duration_s.toFixed(3)),
          estimated: out.estimated,
        });
        outcomes.push(out);
      }
      if (motionCount > 1) {
        warnings.push({
          step_index: i,
          kind: 'multiple_motion_branches',
          message: 'Compound step has multiple simultaneous motion branches',
        });
      }
      let stepDurS = 0;
      let stepEst = false;
      if (parsed.verb === 'parallel') {
        for (const o of outcomes) {
          stepDurS = Math.max(stepDurS, o.duration_s);
          stepEst = stepEst || o.estimated;
        }
      } else if (parsed.verb === 'deadline') {
        stepDurS = outcomes[0]?.duration_s ?? 0;
        stepEst = outcomes[0]?.estimated ?? false;
      } else {
        stepDurS = outcomes[0]?.duration_s ?? 0;
        stepEst = outcomes[0]?.estimated ?? false;
        for (let bi = 1; bi < outcomes.length; bi++) {
          if (outcomes[bi].duration_s < stepDurS) {
            stepDurS = outcomes[bi].duration_s;
            stepEst = outcomes[bi].estimated;
          }
        }
      }
      if (nextPose) currentPose = nextPose;
      step_timings.push({
        step_index: i,
        text: req.steps[i],
        kind: parsed.verb,
        target: '',
        t_start_s: Number(tCursorS.toFixed(3)),
        t_end_s: Number((tCursorS + stepDurS).toFixed(3)),
        duration_s: Number(stepDurS.toFixed(3)),
        estimated: stepEst,
        branches,
      });
      tCursorS += stepDurS;
    } else {
      const outcome = evalLeaf(parsed, i, tCursorS, currentPose);
      if (outcome.end_pose) currentPose = outcome.end_pose;
      step_timings.push({
        step_index: i,
        text: req.steps[i],
        kind: parsed.verb,
        target: parsed.target,
        t_start_s: Number(tCursorS.toFixed(3)),
        t_end_s: Number((tCursorS + outcome.duration_s).toFixed(3)),
        duration_s: Number(outcome.duration_s.toFixed(3)),
        estimated: outcome.estimated,
      });
      tCursorS += outcome.duration_s;
    }
  }

  const budgetS = resolveAutonomousPeriodS(project.autonomous_period_s);
  if (tCursorS > budgetS) {
    warnings.push({
      step_index: -1,
      kind: 'cycle_over_budget',
      message: `Routine duration ${tCursorS.toFixed(2)} s exceeds ${budgetS.toFixed(2)} s autonomous period`,
    });
  }

  return {
    ok: true,
    name: req.name ?? '',
    alliance,
    flip,
    total_duration_s: Number(tCursorS.toFixed(3)),
    step_timings,
    segments,
    discontinuities,
    warnings,
  };
}
