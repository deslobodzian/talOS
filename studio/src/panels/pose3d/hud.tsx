// Telemetry readout for Pose3dPanel: one line with the pose and anything that
// needs attention, and a popover holding every other reading.
// DOM HUD updates are throttled (~20 Hz) so React reconciliation never
// competes with uncapped 60/120+ FPS WebGL rendering.

import {memo, useEffect, useId, useRef, useState} from 'react';

import {
  countVisibleTags,
  readVisionVisibility,
  readWheelContacts,
  resolveViewportPoses,
  ViewportPoseStabilizer,
  type SimSceneState
} from '../../data/sim_scene';
import {useStudio, type Studio} from '../../data/studio';
import type {ChannelInfo, StudioActions} from '../../data/types';
import {readEgoPose3d, readWorldState} from '../../data/world_state';
import {usePopover} from '../../ui/usePopover';
import {
  countActiveMechanisms,
  formatMechanismTooltip,
  type MechanismReading,
  mechanismReadings,
  type MechanismRig
} from './robot_mechanisms';
import {
  isChannelStaleInStudio,
  isSnapshotStaleInStudio,
  readChassisFromStudio
} from './scene_controller';
import {ROBOT_VIEW_GRID_CELL_M} from './scene_geometry';

const HUD_UPDATE_INTERVAL_MS = 50;
const RAD_TO_DEG = 180 / Math.PI;

export function fmtMeters(value: number): string {
  return Number.isFinite(value) ? value.toFixed(2) : '—';
}

export function fmtSignedMeters(value: number): string {
  return Number.isFinite(value) ? (value >= 0 ? '+' : '') + value.toFixed(2) : '—';
}

export function fmtDeg(rad: number): string {
  const deg = rad * RAD_TO_DEG;
  return Number.isFinite(deg) ? (deg >= 0 ? '+' : '') + deg.toFixed(1) : '—';
}

function fmtSignedDeg(deg: number): string {
  return Number.isFinite(deg) ? `${deg >= 0 ? '+' : ''}${deg.toFixed(1)}°` : '—';
}

function sceneStatusSummary(simScene: SimSceneState, connection: string): {
  label: string;
  tone: 'ok'|'warn'|'error'|'muted';
  canRetry: boolean;
} {
  if (simScene.status === 'ready' && simScene.scene) {
    const s = simScene.scene;
    return {
      label: `Scene ${s.field.geoms.length}g · ${s.cameras.length}c · ${s.tags.length}t`,
      tone: 'ok',
      canRetry: false
    };
  }
  if (simScene.status === 'loading') {
    return {label: 'Loading sim scene…', tone: 'muted', canRetry: false};
  }
  if (simScene.status === 'too_large') {
    return {
      label: simScene.error || 'Sim scene > 256 KiB (413)',
      tone: 'error',
      canRetry: true
    };
  }
  if (simScene.status === 'error') {
    return {
      label: simScene.error || 'Sim scene error',
      tone: 'error',
      canRetry: true
    };
  }
  if (simScene.status === 'absent') {
    return {
      label: 'No sim scene (404)',
      tone: 'warn',
      canRetry: connection === 'live' || connection === 'replay'
    };
  }
  if (connection === 'idle') {
    return {label: 'Disconnected · no scene', tone: 'muted', canRetry: false};
  }
  if (connection === 'connecting') {
    return {label: 'Connecting…', tone: 'muted', canRetry: false};
  }
  if (connection === 'error') {
    return {label: 'Link error · no scene', tone: 'error', canRetry: false};
  }
  return {label: 'No sim scene', tone: 'muted', canRetry: false};
}

type HudViewState = {
  dataStale: boolean;
  poseAvailable: boolean;
  xyzText: string;
  rpyText: string;
  isStale: boolean;
  deltaText: string|null;
  deltaHigh: boolean;
  slipText: string|null;
  slipTone: 'normal'|'warn'|'error';
  minLoadText: string|null;
  wheelLifted: boolean;
  tagsText: string|null;
  worldAvailable: boolean;
  worldCount: number;
  worldIsStale: boolean;
  mechTotal: number;
  mechActive: number;
  mechEnabled: boolean;
  mechanismTooltip: string;
  joints: MechanismReading[];
};

function readHudViewState(
    studio: Studio,
    simScene: SimSceneState,
    dictionary: readonly ChannelInfo[],
    poseTopic: string|undefined,
    mechanismRig: MechanismRig|null,
    mechanismsEnabled: boolean,
    stabilizer?: ViewportPoseStabilizer|null,
    nowSec?: number): HudViewState {
  const snapshot = studio.source.snapshotAtCursor();
  const reading = readChassisFromStudio(studio);
  const simChassisStale = isChannelStaleInStudio(studio, 'sim/state/chassis/x_m');
  const egoPose = readEgoPose3d(snapshot, dictionary, poseTopic);
  const egoPoseStale = isChannelStaleInStudio(
      studio, egoPose ? `${egoPose.owner}/state/x_m` : 'ego_pose3d/state/x_m');
  const rawPoses = resolveViewportPoses(
      reading, snapshot, dictionary, poseTopic, simChassisStale, egoPoseStale);
  const isLiveSmooth = studio.playback.mode === 'LIVE_STREAMING' && !studio.recorded;
  const poses = stabilizer && nowSec !== undefined ?
      stabilizer.stabilize(rawPoses, nowSec, isLiveSmooth) :
      rawPoses;
  const validReading = poses.primary;
  const isStale = validReading?.stale === true;

  const worldState = readWorldState(snapshot, dictionary);
  const worldChannelStale = isChannelStaleInStudio(
      studio,
      worldState.owner ? `${worldState.owner}/state/object_count` : 'world/state/object_count');
  const worldIsStale = worldState.available && (!worldState.valid || worldChannelStale);

  const wheels = readWheelContacts(snapshot);
  const vision = readVisionVisibility(snapshot);
  const visibleTags = simScene.scene ? countVisibleTags(vision, simScene.scene.tags) : 0;

  let maxWheelSlip = 0;
  let slipFinite = true;
  let minWheelLoadN: number|null = null;
  let loadFinite = true;
  if (wheels.available && wheels.wheels.length > 0) {
    let minLoad = Infinity;
    for (const w of wheels.wheels) {
      if (!Number.isFinite(w.slip_mps)) {
        slipFinite = false;
      } else {
        maxWheelSlip = Math.max(maxWheelSlip, Math.abs(w.slip_mps));
      }
      if (!Number.isFinite(w.normal_force_n)) {
        loadFinite = false;
      } else {
        minLoad = Math.min(minLoad, w.normal_force_n);
      }
    }
    if (loadFinite && Number.isFinite(minLoad)) minWheelLoadN = minLoad;
  }

  const deltaHigh = !isStale && poses.delta !== null &&
      (poses.delta.position_m >= 0.25 || Math.abs(poses.delta.heading_deg) >= 5);
  const slipWarn = !isStale && wheels.available && slipFinite && maxWheelSlip >= 0.25;
  const slipSevere = !isStale && wheels.available && (!slipFinite || maxWheelSlip >= 0.75);
  const wheelLifted = !isStale && ((minWheelLoadN !== null && minWheelLoadN < 5) ||
      (wheels.available && !loadFinite));

  const mechanismSummary = countActiveMechanisms(mechanismRig, snapshot?.channels ?? null);
  const mechanismTooltip = formatMechanismTooltip(
      mechanismRig, snapshot?.channels ?? null, mechanismsEnabled);

  return {
    dataStale: isSnapshotStaleInStudio(studio),
    poseAvailable: validReading !== null,
    xyzText: validReading ?
        `${fmtMeters(validReading.pose.x)}, ${fmtMeters(validReading.pose.y)}, ${fmtSignedMeters(validReading.pose.z)} m` :
        '',
    rpyText: validReading ?
        `${fmtDeg(validReading.pose.roll)}° / ${fmtDeg(validReading.pose.pitch)}° / ${fmtDeg(validReading.pose.yaw)}°` :
        '',
    isStale,
    deltaText: poses.delta ?
        `${fmtMeters(poses.delta.position_m)} m · ${fmtSignedDeg(poses.delta.heading_deg)}` :
        null,
    deltaHigh,
    slipText: wheels.available ?
        (slipFinite ? `${maxWheelSlip.toFixed(2)} m/s` : '—') :
        null,
    slipTone: slipSevere ? 'error' : slipWarn ? 'warn' : 'normal',
    minLoadText: minWheelLoadN !== null ?
        `${Math.round(minWheelLoadN)} N` :
        (wheels.available && !loadFinite ? '—' : null),
    wheelLifted,
    tagsText: simScene.scene && simScene.scene.tags.length > 0 ?
        (vision.available ?
            `${visibleTags}/${simScene.scene.tags.length}` :
            `—/${simScene.scene.tags.length}`) :
        null,
    worldAvailable: worldState.available,
    worldCount: worldState.objects.length,
    worldIsStale,
    mechTotal: mechanismSummary.total,
    mechActive: mechanismSummary.active,
    mechEnabled: mechanismsEnabled,
    mechanismTooltip,
    joints: mechanismReadings(mechanismRig, snapshot?.channels ?? null)
  };
}

function hudViewEqual(a: HudViewState, b: HudViewState): boolean {
  return a.dataStale === b.dataStale &&
      a.poseAvailable === b.poseAvailable &&
      a.xyzText === b.xyzText &&
      a.rpyText === b.rpyText &&
      a.isStale === b.isStale &&
      a.deltaText === b.deltaText &&
      a.deltaHigh === b.deltaHigh &&
      a.slipText === b.slipText &&
      a.slipTone === b.slipTone &&
      a.minLoadText === b.minLoadText &&
      a.wheelLifted === b.wheelLifted &&
      a.tagsText === b.tagsText &&
      a.worldAvailable === b.worldAvailable &&
      a.worldCount === b.worldCount &&
      a.worldIsStale === b.worldIsStale &&
      a.mechTotal === b.mechTotal &&
      a.mechActive === b.mechActive &&
      a.mechEnabled === b.mechEnabled &&
      a.mechanismTooltip === b.mechanismTooltip &&
      a.joints.length === b.joints.length &&
      a.joints.every((j, i) => j.value === b.joints[i].value && j.channel === b.joints[i].channel);
}

export const Pose3dHud = memo(function Pose3dHud({
  robotOnly,
  robotModelMissing,
  simScene,
  dictionary,
  poseTopic,
  mechanismRig,
  mechanismsEnabled,
  connection,
  reloadSimScene
}: {
  robotOnly: boolean;
  robotModelMissing: boolean;
  simScene: SimSceneState;
  dictionary: readonly ChannelInfo[];
  poseTopic: string|undefined;
  mechanismRig: MechanismRig|null;
  mechanismsEnabled: boolean;
  connection: string;
  reloadSimScene: StudioActions['reloadSimScene'];
}) {
  const studio = useStudio();
  const isBrowser = typeof window !== 'undefined';
  const stabilizerRef = useRef<ViewportPoseStabilizer|null>(null);
  const stabilizer = stabilizerRef.current ??
      (stabilizerRef.current = new ViewportPoseStabilizer());
  const [hudState, setHudState] = useState<HudViewState>(() =>
      readHudViewState(
          studio, simScene, dictionary, poseTopic, mechanismRig, mechanismsEnabled));

  useEffect(() => {
    if (!isBrowser) return;
    let lastUpdateMs = 0;
    let timerId: ReturnType<typeof setTimeout>|null = null;

    const refresh = () => {
      const nowMs = performance.now();
      lastUpdateMs = nowMs;
      const next = readHudViewState(
          studio, simScene, dictionary, poseTopic, mechanismRig, mechanismsEnabled,
          stabilizer, nowMs / 1000);
      setHudState(prev => hudViewEqual(prev, next) ? prev : next);
    };

    refresh();

    const unsub = studio.subscribe(() => {
      const elapsed = performance.now() - lastUpdateMs;
      if (elapsed >= HUD_UPDATE_INTERVAL_MS) {
        if (timerId !== null) {
          clearTimeout(timerId);
          timerId = null;
        }
        refresh();
      } else if (timerId === null) {
        timerId = setTimeout(() => {
          timerId = null;
          refresh();
        }, Math.max(0, HUD_UPDATE_INTERVAL_MS - elapsed));
      }
    });

    return () => {
      unsub();
      if (timerId !== null) clearTimeout(timerId);
    };
  }, [isBrowser, studio, simScene, dictionary, poseTopic, mechanismRig, mechanismsEnabled, stabilizer]);

  const hud = isBrowser ?
      hudState :
      readHudViewState(
          studio, simScene, dictionary, poseTopic, mechanismRig, mechanismsEnabled);
  const sceneSummary = sceneStatusSummary(simScene, connection);
  const detailsId = useId();
  const details = usePopover();
  // Only what is wrong earns a place on the bar beside the pose.
  const sceneNeedsAttention = sceneSummary.tone === 'error' || sceneSummary.tone === 'warn';
  const staleClass = hud.isStale ? ' stale' : '';
  const slipClass = hud.slipTone === 'normal' ? '' : ` ${hud.slipTone}`;

  return <div className="pose3d-hud" aria-label="3D viewport telemetry readout">
    {robotOnly && hud.joints.length > 0 && <dl
        className={`pose3d-joint-list${hud.dataStale ? ' stale' : ''}`}
        aria-label="Mechanism measurements">
      {hud.joints.map(j => <div key={j.channel} className="pose3d-reading" title={j.channel}>
        <dt>{j.label}</dt>
        <dd>{j.value}</dd>
      </div>)}
    </dl>}
    <div className="pose3d-metrics">
      {robotOnly ? <>
        <span className="pose3d-status">
          Held in place · {ROBOT_VIEW_GRID_CELL_M} m grid
        </span>
        {hud.dataStale &&
            <span className="pose3d-status warn" role="status">Robot data STALE</span>}
        {robotModelMissing && <span className="pose3d-status warn" role="status">
          No 3D model: mechanisms not shown
        </span>}
        {hud.mechTotal > 0 && (!hud.mechEnabled || hud.mechActive < hud.mechTotal) &&
            <span className="pose3d-status warn" role="status">
              {hud.mechEnabled ?
                  `${hud.mechActive} of ${hud.mechTotal} joints reporting` :
                  'Mechanisms hidden: resting pose shown'}
            </span>}
      </> : <>
        {hud.poseAvailable ?
            <span className={`pose3d-reading${staleClass}`}>
              <span className="pose3d-label">XYZ</span>
              <span className="pose3d-val pose3d-val-xyz">{hud.xyzText}</span>
            </span> :
            <span className="pose3d-status warn" role="status">Pose unavailable</span>}
        {hud.isStale &&
            <span className="pose3d-status warn" role="status">Pose STALE</span>}
        {hud.deltaHigh && <span className="pose3d-reading warn">
          <span className="pose3d-label">Estimate off</span>
          <span className="pose3d-val">{hud.deltaText}</span>
        </span>}
        {!hud.isStale && hud.slipTone !== 'normal' && <span className={`pose3d-reading${slipClass}`}>
          <span className="pose3d-label">Slip</span>
          <span className="pose3d-val">{hud.slipText}</span>
        </span>}
        {hud.wheelLifted &&
            <span className="pose3d-status error" role="status">Wheel lifted</span>}
        {sceneNeedsAttention && <span
            className={`pose3d-status ${sceneSummary.tone}`}
            role={sceneSummary.tone === 'error' ? 'alert' : 'status'}>{sceneSummary.label}</span>}
        {sceneSummary.canRetry && reloadSimScene && <button
            type="button"
            className="pose3d-btn"
            onClick={() => reloadSimScene()}>
          Retry scene
        </button>}
      </>}
    </div>

    <div className="pose3d-menu-anchor" ref={details.rootRef} onKeyDown={details.onKeyDown}>
      <button
          ref={details.buttonRef}
          type="button"
          className={`pose3d-btn${details.open ? ' active' : ''}`}
          aria-expanded={details.open}
          aria-controls={detailsId}
          onClick={details.toggle}>
        Readings
      </button>
      <dl id={detailsId} className="pose3d-popover pose3d-readings" hidden={!details.open}>
        <div className={`pose3d-reading${staleClass}`}>
          <dt className="pose3d-label">Position</dt>
          <dd className="pose3d-val">{hud.poseAvailable ? hud.xyzText : '—'}</dd>
        </div>
        <div className={`pose3d-reading${staleClass}`}>
          <dt className="pose3d-label">Roll / pitch / yaw</dt>
          <dd className="pose3d-val">{hud.poseAvailable ? hud.rpyText : '—'}</dd>
        </div>
        {hud.deltaText !== null && <div className={`pose3d-reading${hud.deltaHigh ? ' warn' : staleClass}`}>
          <dt className="pose3d-label">Estimate error</dt>
          <dd className="pose3d-val">{hud.deltaText}</dd>
        </div>}
        {hud.slipText !== null && <div className={`pose3d-reading${hud.isStale ? ' stale' : slipClass}`}>
          <dt className="pose3d-label">Wheel slip</dt>
          <dd className="pose3d-val">{hud.slipText}</dd>
        </div>}
        {hud.minLoadText !== null && <div className={`pose3d-reading${hud.wheelLifted ? ' error' : staleClass}`}>
          <dt className="pose3d-label">Lightest wheel</dt>
          <dd className="pose3d-val">{hud.minLoadText}</dd>
        </div>}
        {hud.tagsText !== null && <div className={`pose3d-reading${staleClass}`}>
          <dt className="pose3d-label">Tags in view</dt>
          <dd className="pose3d-val">{hud.tagsText}</dd>
        </div>}
        {hud.worldAvailable && <div className="pose3d-reading">
          <dt className="pose3d-label">Objects</dt>
          <dd className="pose3d-val"><span
              className="pill"
              data-tone={hud.worldIsStale ? 'warn' : 'good'}
              role="status">
            World: {hud.worldCount} tracked{hud.worldIsStale ? ' · stale' : ''}
          </span></dd>
        </div>}
        <div className="pose3d-reading">
          <dt className="pose3d-label">Scene</dt>
          <dd className="pose3d-val">{sceneSummary.label}</dd>
        </div>
        {hud.mechTotal > 0 && <div
            className={`pose3d-reading${hud.dataStale ? ' stale' : ''}`}
            title={hud.mechanismTooltip}>
          <dt className="pose3d-label">Joints reporting</dt>
          <dd className="pose3d-val">
            {hud.mechEnabled ? `${hud.mechActive} of ${hud.mechTotal}` : 'hidden'}
          </dd>
        </div>}
      </dl>
    </div>
  </div>;
});
