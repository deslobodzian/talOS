// Telemetry HUD readout bar and viewport controls toolbar for Pose3dPanel.
// DOM HUD updates are throttled (~20 Hz) so React reconciliation never
// competes with uncapped 60/120+ FPS WebGL rendering.

import {memo, useEffect, useRef, useState} from 'react';
import type * as THREE from 'three';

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
import {
  countActiveMechanisms,
  formatMechanismTooltip,
  type MechanismRig
} from './robot_mechanisms';
import {
  isChannelStaleInStudio,
  readChassisFromStudio,
  type Pose3dConfig,
  type Pose3dLayers
} from './scene_controller';
import type {CameraPreset} from './scene_geometry';
import type {GlbModelOrigin} from './use_glb_model';

const CAMERA_PRESETS: readonly CameraPreset[] = ['iso', 'top', 'chase'];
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
    mechanismTooltip
  };
}

function hudViewEqual(a: HudViewState, b: HudViewState): boolean {
  return a.poseAvailable === b.poseAvailable &&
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
      a.mechanismTooltip === b.mechanismTooltip;
}

export const Pose3dHud = memo(function Pose3dHud({
  simScene,
  dictionary,
  poseTopic,
  mechanismRig,
  mechanismsEnabled,
  connection,
  reloadSimScene
}: {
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

  return <div className="pose3d-hud" aria-label="3D viewport telemetry readout">
    <div className="pose3d-metrics">
      {hud.poseAvailable ? <>
        <span className={`pose3d-reading${hud.isStale ? ' stale' : ''}`}>
          <span className="pose3d-label">XYZ</span>
          <span className="pose3d-val pose3d-val-xyz">{hud.xyzText}</span>
        </span>
        <span className={`pose3d-reading${hud.isStale ? ' stale' : ''}`}>
          <span className="pose3d-label">RPY</span>
          <span className="pose3d-val pose3d-val-rpy">{hud.rpyText}</span>
        </span>
      </> : <span className="pose3d-status warn" role="status">Pose unavailable</span>}

      {hud.isStale &&
          <span className="pose3d-status text-warn" role="status">Pose STALE</span>}

      {hud.deltaText !== null && <span
          className={`pose3d-reading${hud.isStale ? ' stale' : hud.deltaHigh ? ' warn' : ''}`}>
        <span className="pose3d-label">ΔEst</span>
        <span className="pose3d-val pose3d-val-delta">{hud.deltaText}</span>
      </span>}

      {hud.slipText !== null && <span
          className={`pose3d-reading${hud.isStale ? ' stale' :
              hud.slipTone === 'error' ? ' error' :
              hud.slipTone === 'warn' ? ' warn' : ''}`}>
        <span className="pose3d-label">Slip</span>
        <span className="pose3d-val pose3d-val-slip">{hud.slipText}</span>
      </span>}

      {hud.minLoadText !== null && <span
          className={`pose3d-reading${hud.isStale ? ' stale' : hud.wheelLifted ? ' error' : ''}`}>
        <span className="pose3d-label">Min Load</span>
        <span className="pose3d-val pose3d-val-load">{hud.minLoadText}</span>
      </span>}

      {hud.tagsText !== null && <span
          className={`pose3d-reading${hud.isStale ? ' stale' : ''}`}>
        <span className="pose3d-label">Tags</span>
        <span className="pose3d-val pose3d-val-tags">{hud.tagsText}</span>
      </span>}

      {hud.worldAvailable && <span
          className={`pill pose3d-world-pill${hud.worldIsStale ? ' stale' : ''}`}
          data-tone={hud.worldIsStale ? 'warn' : 'good'}
          role="status">
        World: {hud.worldCount} tracked{hud.worldIsStale ? ' · stale' : ''}
      </span>}

      {hud.mechTotal > 0 && <span
          className={`pose3d-reading${hud.isStale ? ' stale' : ''}`}
          title={hud.mechanismTooltip}>
        <span className="pose3d-label">Mech</span>
        <span className="pose3d-val pose3d-val-mech">
          {hud.mechEnabled ?
              `${hud.mechActive}/${hud.mechTotal}` :
              `OFF (${hud.mechTotal})`}
        </span>
      </span>}
    </div>

    <div className="pose3d-meta">
      <span className="pose3d-frame-tag">Z UP · M</span>
      <span
          className={`pose3d-status ${sceneSummary.tone}`}
          role={sceneSummary.tone === 'error' ? 'alert' : 'status'}>
        {sceneSummary.label}
      </span>
      {sceneSummary.canRetry && reloadSimScene && <button
          type="button"
          className="pose3d-retry-btn"
          onClick={() => reloadSimScene()}>
        Retry scene
      </button>}
    </div>
  </div>;
});

export type GlbControlSlice = {
  model: THREE.Group|null;
  origin: GlbModelOrigin;
  bridgeUrl: string|null;
  clear: () => void;
  reloadBridge: () => Promise<void>;
  loadFile: (file: File) => Promise<void>;
};

export const Pose3dToolbar = memo(function Pose3dToolbar({
  config,
  isBrowser,
  fieldGlb,
  robotGlb,
  onSetCameraPreset,
  onToggleLayer
}: {
  config: Pose3dConfig;
  isBrowser: boolean;
  fieldGlb: GlbControlSlice;
  robotGlb: GlbControlSlice;
  onSetCameraPreset: (camera: CameraPreset) => void;
  onToggleLayer: (key: keyof Pose3dLayers) => void;
}) {
  return <div className="panel-topbar pose3d-toolbar" role="toolbar" aria-label="3D viewport controls">
    <div className="pose3d-group pose3d-segmented" role="group" aria-label="Camera preset">
      {CAMERA_PRESETS.map(preset => (
        <button
            key={preset}
            type="button"
            className={`pose3d-btn${config.camera === preset ? ' active' : ''}`}
            aria-pressed={config.camera === preset}
            onClick={() => onSetCameraPreset(preset)}>
          {preset === 'iso' ? 'Iso' : preset === 'top' ? 'Top' : 'Chase'}
        </button>
      ))}
    </div>

    <span className="pose3d-divider" aria-hidden="true"/>

    <div className="pose3d-group" role="group" aria-label="Viewport layers">
      <button
          type="button"
          className={`pose3d-btn pose3d-toggle${config.layers.scene ? ' active' : ''}`}
          aria-pressed={config.layers.scene}
          onClick={() => onToggleLayer('scene')}>
        <span className="pose3d-indicator" aria-hidden="true"/>
        Field Scene
      </button>
      <button
          type="button"
          className={`pose3d-btn pose3d-toggle${config.layers.wheels ? ' active' : ''}`}
          aria-pressed={config.layers.wheels}
          onClick={() => onToggleLayer('wheels')}>
        <span className="pose3d-indicator" aria-hidden="true"/>
        Wheels
      </button>
      <button
          type="button"
          className={`pose3d-btn pose3d-toggle${config.layers.ghost ? ' active' : ''}`}
          aria-pressed={config.layers.ghost}
          onClick={() => onToggleLayer('ghost')}>
        <span className="pose3d-indicator" aria-hidden="true"/>
        Est. Ghost
      </button>
      <button
          type="button"
          className={`pose3d-btn pose3d-toggle${config.layers.vision ? ' active' : ''}`}
          aria-pressed={config.layers.vision}
          onClick={() => onToggleLayer('vision')}>
        <span className="pose3d-indicator" aria-hidden="true"/>
        FOV &amp; Tags
      </button>
      <button
          type="button"
          className={`pose3d-btn pose3d-toggle${config.layers.world ? ' active' : ''}`}
          aria-pressed={config.layers.world}
          onClick={() => onToggleLayer('world')}>
        <span className="pose3d-indicator" aria-hidden="true"/>
        World
      </button>
      <button
          type="button"
          className={`pose3d-btn pose3d-toggle${config.layers.worldMeta ? ' active' : ''}`}
          aria-pressed={config.layers.worldMeta}
          onClick={() => onToggleLayer('worldMeta')}>
        <span className="pose3d-indicator" aria-hidden="true"/>
        IDs &amp; Vel
      </button>
      <button
          type="button"
          className={`pose3d-btn pose3d-toggle${config.layers.mechanisms ? ' active' : ''}`}
          aria-pressed={config.layers.mechanisms}
          onClick={() => onToggleLayer('mechanisms')}>
        <span className="pose3d-indicator" aria-hidden="true"/>
        Mechanisms
      </button>
      <button
          type="button"
          className={`pose3d-btn pose3d-toggle${config.layers.autoPath ? ' active' : ''}`}
          aria-pressed={config.layers.autoPath}
          onClick={() => onToggleLayer('autoPath')}>
        <span className="pose3d-indicator" aria-hidden="true"/>
        Auto Path
      </button>
    </div>

    {isBrowser && <div className="pose3d-group pose3d-glb-group">
      <div className="pose3d-group" role="group" aria-label="Field 3D model">
        {fieldGlb.model && <span
            className="pill"
            data-tone="good"
            title={fieldGlb.origin === 'bridge' ?
                'Auto-loaded bridge field model' :
                'Local field GLB loaded'}>
          Field GLB
        </span>}
        {fieldGlb.model && <button
            type="button"
            className="pose3d-btn"
            onClick={fieldGlb.clear}>
          Clear field
        </button>}
        {fieldGlb.bridgeUrl && (!fieldGlb.model || fieldGlb.origin === 'file') && <button
            type="button"
            className="pose3d-btn"
            onClick={() => { void fieldGlb.reloadBridge(); }}>
          Reload field
        </button>}
        <label className="pose3d-btn pose3d-file-btn">
          Load field GLB
          <input
              className="pose3d-sr-only"
              aria-label="Load self-contained field model in meters, glTF Y-up"
              type="file"
              accept=".glb"
              onChange={(e) => {
                const f = e.currentTarget.files?.[0];
                e.currentTarget.value = '';
                if (f) void fieldGlb.loadFile(f);
              }}/>
        </label>
      </div>

      <span className="pose3d-divider" aria-hidden="true"/>

      <div className="pose3d-group" role="group" aria-label="Robot 3D model">
        {robotGlb.model && <span
            className="pill"
            data-tone="good"
            title={robotGlb.origin === 'bridge' ?
                'Auto-loaded bridge robot model' :
                'Local robot GLB loaded'}>
          Robot GLB
        </span>}
        {robotGlb.model && <button
            type="button"
            className="pose3d-btn"
            onClick={robotGlb.clear}>
          Clear robot
        </button>}
        {robotGlb.bridgeUrl && (!robotGlb.model || robotGlb.origin === 'file') && <button
            type="button"
            className="pose3d-btn"
            onClick={() => { void robotGlb.reloadBridge(); }}>
          Reload robot
        </button>}
        <label className="pose3d-btn pose3d-file-btn">
          Load robot GLB
          <input
              className="pose3d-sr-only"
              aria-label="Load self-contained robot model in meters, glTF Y-up"
              type="file"
              accept=".glb"
              onChange={(e) => {
                const f = e.currentTarget.files?.[0];
                e.currentTarget.value = '';
                if (f) void robotGlb.loadFile(f);
              }}/>
        </label>
      </div>
    </div>}
  </div>;
});
