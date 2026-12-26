// Studio Auto panel: live routine selection, simulation start-pose staging
// (with auto-stage on routine change), live start-pose verification readout,
// and execution steps/events timeline (REQ-DEV-05, REQ-SAFE-35, REQ-SAFE-49).

import {useMemo} from 'react';

import {channelDisplay} from '../../core';
import {
  activeRoutineFromOverlay,
  computeStartPoseDelta,
  flipPoseForAlliance,
  isRedAlliance,
  resolveAutoField,
  useAutoOverlay,
} from '../../data/auto_overlay';
import {discoverEstimate} from '../../data/discovery';
import {
  autoRunHoldsSelection,
  type DisabledGate,
} from '../../data/disabled_writes';
import {
  useBridgeHttpUrl,
  useChannelValue,
  useChassis,
  useDictionary,
  useManifest,
  useRecorded,
  useRobotStatus,
  useSeries,
  useSnapshot,
} from '../../data/hooks';
import type {DriverStationMode} from '../../data/types';
import {phaseFromSeries} from '../robot';
import type {PanelDefinition, PanelProps} from '../types';
import {computeAutoRunElapsedS, discoverAutoTelemetry} from './model';
import {AutoPanelView, compactStepLabel, type AutoViewProps} from './view';
import './auto.css';

export {AutoPanelView, compactStepLabel};
export type {AutoViewProps};

export type AutoConfig = {
  autoStage: boolean;
};

const defaultConfig: AutoConfig = {
  autoStage: true
};

function parseConfig(raw: unknown): AutoConfig {
  const obj = raw && typeof raw === 'object' && !Array.isArray(raw) ?
      raw as Record<string, unknown> : {};
  return {
    autoStage: typeof obj.autoStage === 'boolean' ? obj.autoStage : defaultConfig.autoStage
  };
}

// In --sim, staging via POST /api/sim/reset_pose increments sim_match_number,
// which resets HOLD/ABORTED/paused runs back to IDLE; therefore sim staging
// only requires the robot to be disabled and not E-stopped (REQ-DEV-05,
// REQ-SAFE-49).
export function canStageSimNow(
    dsMode: DriverStationMode|null,
    dsEnabled: boolean|null,
    gate: DisabledGate|null|undefined): boolean {
  return dsMode !== 'estop' &&
      dsEnabled !== true &&
      !gate?.ds_enabled &&
      !gate?.hw_enabled;
}

function AutoPanel({config, setConfig}: PanelProps<AutoConfig>) {
  const bridgeHttpUrl = useBridgeHttpUrl();
  const recorded = useRecorded();
  const snapshot = useSnapshot();
  const dictionary = useDictionary();
  const robotStatus = useRobotStatus();
  const {manifest} = useManifest();
  const reading = useChassis();

  const {snapshot: overlay, actions: overlayActions} = useAutoOverlay(
      recorded ? null : bridgeHttpUrl);

  // Discover autonomous telemetry channels by shape.
  const autoChannels = useMemo(
      () => discoverAutoTelemetry(dictionary), [dictionary]);

  const phaseSeries = useSeries(
      autoChannels.phaseChannel ? [autoChannels.phaseChannel.name] : [], 'all');

  const phaseInfo = useMemo(
      () => autoChannels.phaseChannel ?
          phaseFromSeries(
              phaseSeries,
              autoChannels.phaseChannel.name,
              autoChannels.phaseChannel.labels) :
          {current: null, previous: null, seconds: null},
      [phaseSeries, autoChannels.phaseChannel]);

  const elapsedRunS = useMemo(
      () => autoChannels.phaseChannel ?
          computeAutoRunElapsedS(
              phaseSeries,
              autoChannels.phaseChannel.name,
              autoChannels.phaseChannel.labels) :
          null,
      [phaseSeries, autoChannels.phaseChannel]);

  const telemetryRoutineIndexRaw = useChannelValue(autoChannels.routineChannel?.name ?? '');
  const telemetryRoutineIndex =
      telemetryRoutineIndexRaw !== undefined && Number.isInteger(telemetryRoutineIndexRaw) ?
      telemetryRoutineIndexRaw : null;
  const telemetryRoutineName = autoChannels.routineChannel && snapshot ?
      channelDisplay(snapshot, autoChannels.routineChannel.name) : '';

  const mismatchVal = useChannelValue(autoChannels.mismatchAlertChannel?.name ?? '');
  const mismatchAlertActive = mismatchVal !== undefined && Number.isFinite(mismatchVal) &&
      mismatchVal !== 0;

  const stepIdxVal = useChannelValue(autoChannels.stepIndexChannel?.name ?? '');
  const telemetryStepIndex =
      stepIdxVal !== undefined && Number.isInteger(stepIdxVal) && stepIdxVal >= 0 ?
      stepIdxVal : null;

  // Match FieldPanel's pose lookup so start-pose deltas agree with the 2D field.
  const poseTopic = recorded?.bounds.pose_topic;
  const estimate = useMemo(
      () => discoverEstimate(dictionary, poseTopic), [dictionary, poseTopic]);
  const estimateX = useChannelValue(estimate?.x ?? '');
  const estimateY = useChannelValue(estimate?.y ?? '');
  const estimateYaw = useChannelValue(estimate?.yaw ?? '');
  const estimateValid = useChannelValue(estimate?.valid ?? '');
  const estimateLocalized = useChannelValue(
      estimate ? estimate.valid.replace(/valid$/, 'localized') : '');
  const foundPose = !reading && estimateValid === 1 && estimateLocalized !== 0 &&
      Number.isFinite(estimateX) && Number.isFinite(estimateY) && Number.isFinite(estimateYaw) ?
      {x: estimateX!, y: estimateY!, yaw: estimateYaw!} : null;
  const robotPose = reading?.pose ?? foundPose;

  const selectedRoutine = useMemo(
      () => activeRoutineFromOverlay(overlay, telemetryRoutineIndex),
      [overlay, telemetryRoutineIndex]);

  const alliance = robotStatus.ds.alliance;
  const allianceRed = isRedAlliance(alliance);
  const effectiveField = useMemo(
      () => resolveAutoField(overlay.data?.field ?? null, manifest?.field ?? null),
      [overlay.data?.field, manifest?.field]);

  const effectiveStartPose = useMemo(
      () => selectedRoutine?.start_pose ?
          flipPoseForAlliance(selectedRoutine.start_pose, allianceRed, effectiveField) :
          null,
      [selectedRoutine, allianceRed, effectiveField]);

  const startPoseDelta = useMemo(() => {
    if (!selectedRoutine || !effectiveStartPose) return null;
    return computeStartPoseDelta(
        robotPose,
        effectiveStartPose,
        selectedRoutine.start_pose_tolerance_m,
        selectedRoutine.start_heading_tolerance_rad);
  }, [robotPose, effectiveStartPose, selectedRoutine]);

  // Prefer live telemetry phase when present; fall back to /api/auto phase.
  const phase = phaseInfo.current ?? overlay.data?.phase ?? null;

  const canStageNow = canStageSimNow(
      robotStatus.ds.mode,
      robotStatus.ds.enabled,
      overlay.data?.disabled_gate);

  const handleSelectRoutine = (routineIndex: number) => {
    void overlayActions.selectAndMaybeStage(routineIndex, {
      autoStage: config.autoStage,
      canStageNow,
      alliance,
      fallbackField: manifest?.field ?? null
    });
  };

  const handleStepRoutine = (delta: -1|1) => {
    const routines = overlay.data?.routines ?? [];
    if (routines.length <= 1) return;
    const heldAutoStage = autoRunHoldsSelection(overlay.data) &&
        overlay.resetPoseAvailable && config.autoStage && canStageNow;
    const candidates = heldAutoStage ?
        routines.filter(r => r.start_pose !== null) : routines;
    if (candidates.length === 0) return;
    const pos = selectedRoutine ?
        candidates.findIndex(r => r.index === selectedRoutine.index) : -1;
    const nextIdx = pos < 0 ?
        (delta > 0 ? 0 : candidates.length - 1) :
        (pos + delta + candidates.length) % candidates.length;
    handleSelectRoutine(candidates[nextIdx].index);
  };

  const handleStageAtStartPose = () => {
    if (!selectedRoutine) return;
    void overlayActions.stageAtStartPose(
        selectedRoutine, alliance, manifest?.field ?? null, /*disableFirst=*/!canStageNow);
  };

  const handleSeedPoseOnly = () => {
    if (!selectedRoutine) return;
    void overlayActions.selectRoutine(selectedRoutine.index, true);
  };

  return (
    <AutoPanelView
        bridgeHttpUrl={bridgeHttpUrl}
        recorded={recorded !== null}
        loading={overlay.loading}
        offline={overlay.offline}
        data={overlay.data}
        selectedRoutine={selectedRoutine}
        telemetryRoutineName={telemetryRoutineName}
        phase={phase}
        phaseDurationS={phaseInfo.seconds}
        elapsedRunS={elapsedRunS}
        telemetryStepIndex={telemetryStepIndex}
        dsMode={robotStatus.ds.mode}
        dsEnabled={robotStatus.ds.enabled}
        alliance={alliance}
        allianceRed={allianceRed}
        effectiveField={effectiveField}
        effectiveStartPose={effectiveStartPose}
        robotPose={robotPose}
        startPoseDelta={startPoseDelta}
        mismatchAlertActive={mismatchAlertActive}
        resetPoseAvailable={overlay.resetPoseAvailable}
        autoStage={config.autoStage}
        busy={overlay.busy}
        stagingBusy={overlay.stagingBusy}
        feedbackError={overlay.feedbackError}
        feedbackNote={overlay.feedbackNote}
        onSelectRoutine={handleSelectRoutine}
        onStepRoutine={handleStepRoutine}
        onStageAtStartPose={handleStageAtStartPose}
        onSeedPoseOnly={handleSeedPoseOnly}
        onToggleAutoStage={checked => setConfig({...config, autoStage: checked})}
        onRefresh={() => { void overlayActions.refresh(); }}/>
  );
}

export const autoPanel: PanelDefinition<AutoConfig> = {
  id: 'auto',
  title: 'Auto',
  category: 'Robot',
  description:
      'Autonomous routine selector, sim start-pose staging, alignment readout, and step timeline.',
  defaultConfig,
  parseConfig,
  component: AutoPanel,
  recorded: true
};
