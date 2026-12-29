// Main three-column workspace shell: LeftRail (routine/paths/actions/TOML),
// central FieldCanvas + TractionStrip stage, and RightInspector.

import React, {useState} from 'react';
import type {ActionCatalogEntry} from '../action_catalog';
import {
  DEFAULT_ROBOT_FOOTPRINT,
  resolveEffectiveRobotFootprint,
  reversePathSpec,
} from '../field_math';
import {
  insertWaypointAfter,
  resolveHardwareMaxModuleSpeedMps,
} from '../path_helpers';
import {extractMotionPathName, firstPathIndexOf} from '../step_labels';
import type {PitTelemetryClient} from '../telemetry_client';
import type {
  Alliance,
  AllianceFlip,
  DynamicsOverride,
  EvaluateSuccessResponse,
  GridSnapM,
  LeftRailTab,
  PlaybackSpeed,
  ProjectResponse,
  RobotFootprintOverride,
  RolloutSettings,
  RolloutSuccessResponse,
  RoutineEvaluateSuccessResponse,
  RoutineValidateResponse,
  Selection,
  SpatialPathSpec,
  TelemetryConnectionState,
  ThemeMode,
  ToolMode,
} from '../types';
import {
  remapSelectionForReverse,
  type usePathController,
} from '../usePathController';
import type {useRoutineController} from '../useRoutineController';
import {FieldCanvas} from './FieldCanvas';
import {IconChevronDown} from './Icons';
import {LeftRail} from './LeftRail';
import {RightInspector} from './RightInspector';
import {TractionStrip} from './TractionStrip';

const DEFAULT_ZONE_FALLBACK_LENGTH_M = 6;

export interface AutoWorkspaceProps {
  project: ProjectResponse;
  activeSpec: SpatialPathSpec;
  pathCtrl: ReturnType<typeof usePathController>;
  routineCtrl: ReturnType<typeof useRoutineController>;
  actionCatalog: readonly ActionCatalogEntry[];
  evaluation: EvaluateSuccessResponse | null;
  rollout: RolloutSuccessResponse | null;
  rolloutLoading: boolean;
  rolloutError: string | null;
  rolloutSettings: RolloutSettings;
  routineValidation: RoutineValidateResponse | null;
  routineEval: RoutineEvaluateSuccessResponse | null;
  leftTab: LeftRailTab;
  alliance: Alliance;
  flip: AllianceFlip;
  theme: ThemeMode;
  tool: ToolMode;
  selection: Selection;
  scrubS: number;
  scrubT: number;
  isPlaying: boolean;
  playbackSpeed: PlaybackSpeed;
  gridSnapM: GridSnapM;
  angleSnap: boolean;
  showAprilTags: boolean;
  showRollout: boolean;
  showSweptEnvelope: boolean;
  showKeepouts: boolean;
  dynamicsOverride: DynamicsOverride;
  footprintOverride: RobotFootprintOverride;
  isDemo: boolean;
  isViewerMode: boolean;
  isEvalStale: boolean;
  showLiveTrail: boolean;
  telemetry: TelemetryConnectionState;
  telemetryClient: PitTelemetryClient;
  onLeftTabChange: (tab: LeftRailTab) => void;
  onToolChange: (tool: ToolMode) => void;
  onSelect: (sel: Selection) => void;
  onScrubSChange: (sM: number) => void;
  onTogglePlay: () => void;
  onPlaybackSpeedChange: (speed: PlaybackSpeed) => void;
  onGridSnapChange: (snapM: GridSnapM) => void;
  onToggleAngleSnap: () => void;
  onToggleAprilTags: () => void;
  onToggleRollout: () => void;
  onToggleSweptEnvelope: () => void;
  onToggleKeepouts: () => void;
  onDynamicsOverrideChange: (next: DynamicsOverride) => void;
  onFootprintOverrideChange: (next: RobotFootprintOverride) => void;
  onRolloutSettingsChange: (next: RolloutSettings) => void;
  onRequestStampPose: () => void;
}

export const AutoWorkspace: React.FC<AutoWorkspaceProps> = ({
  project,
  activeSpec,
  pathCtrl,
  routineCtrl,
  actionCatalog,
  evaluation,
  rollout,
  rolloutLoading,
  rolloutError,
  rolloutSettings,
  routineValidation,
  routineEval,
  leftTab,
  alliance,
  flip,
  theme,
  tool,
  selection,
  scrubS,
  scrubT,
  isPlaying,
  playbackSpeed,
  gridSnapM,
  angleSnap,
  showAprilTags,
  showRollout,
  showSweptEnvelope,
  showKeepouts,
  dynamicsOverride,
  footprintOverride,
  isDemo,
  isViewerMode,
  isEvalStale,
  showLiveTrail,
  telemetry,
  telemetryClient,
  onLeftTabChange,
  onToolChange,
  onSelect,
  onScrubSChange,
  onTogglePlay,
  onPlaybackSpeedChange,
  onGridSnapChange,
  onToggleAngleSnap,
  onToggleAprilTags,
  onToggleRollout,
  onToggleSweptEnvelope,
  onToggleKeepouts,
  onDynamicsOverrideChange,
  onFootprintOverrideChange,
  onRolloutSettingsChange,
  onRequestStampPose,
}) => {
  const [graphOpen, setGraphOpen] = useState(false);
  const baseRobotFootprint = project.robot_footprint ?? DEFAULT_ROBOT_FOOTPRINT;
  const effectiveRobotFootprint = resolveEffectiveRobotFootprint(
    baseRobotFootprint,
    footprintOverride,
  );
  return (
  <div className="workspace">
    <LeftRail
      activeTab={leftTab}
      routines={routineCtrl.routines}
      activeRoutineIndex={routineCtrl.activeRoutineIndex}
      isRoutineDirty={routineCtrl.isRoutineDirty}
      isDemo={isDemo}
      isViewerMode={isViewerMode}
      routineValidation={routineValidation}
      routineEval={routineEval}
      paths={pathCtrl.paths}
      activePathIndex={pathCtrl.activePathIndex}
      dirtyPathIndices={pathCtrl.dirtyPathIndices}
      isActivePathUnsaved={pathCtrl.isActivePathUnsaved}
      zones={activeSpec.zones}
      gates={activeSpec.gates ?? []}
      poses={project.poses}
      actions={project.actions}
      actionCatalog={actionCatalog}
      subsystems={project.subsystems ?? []}
      autonomousTomlPath={project.autonomous_toml_path}
      selection={selection}
      importError={pathCtrl.importError}
      onTabChange={onLeftTabChange}
      onSelectRoutine={idx => {
        routineCtrl.setActiveRoutineIndex(idx);
        // Show a path the routine drives, unless one is already open.
        const steps = routineCtrl.routines[idx]?.steps ?? [];
        const openName = activeSpec.name;
        const firstIdx = firstPathIndexOf(steps, pathCtrl.paths);
        if (
          firstIdx >= 0 &&
          !steps.some(step => extractMotionPathName(step) === openName)
        ) {
          pathCtrl.selectPath(firstIdx);
        }
        onSelect(null);
      }}
      onCreateRoutine={() => {
        if (!isViewerMode) routineCtrl.handleCreateRoutine();
      }}
      onDuplicateRoutine={() => {
        if (!isViewerMode) routineCtrl.handleDuplicateRoutine();
      }}
      onRenameRoutine={() => {
        if (!isViewerMode) routineCtrl.handleRenameRoutine();
      }}
      onDeleteRoutine={() => {
        if (!isViewerMode) routineCtrl.handleDeleteRoutine();
      }}
      onSaveRoutine={() => {
        if (!isViewerMode) routineCtrl.setSaveDialogOpen(true);
      }}
      onUpdateStartPose={pose => {
        if (!isViewerMode) routineCtrl.handleUpdateStartPose(pose);
      }}
      onMatchFirstPathStart={() => {
        if (!isViewerMode) routineCtrl.handleMatchFirstPathStart();
      }}
      onSelectStep={idx => {
        const rawStep = routineCtrl.activeRoutine?.steps[idx];
        if (rawStep) {
          const pathName = extractMotionPathName(rawStep);
          if (pathName) {
            const matchedIdx = pathCtrl.paths.findIndex(
              p => p.spec.name === pathName,
            );
            if (matchedIdx >= 0 && matchedIdx !== pathCtrl.activePathIndex) {
              pathCtrl.selectPath(matchedIdx, {preserveSelection: true});
            }
          }
        }
        onSelect({kind: 'step', index: idx});
      }}
      onReorderStep={(fromIdx, toIdx) => {
        if (!isViewerMode) routineCtrl.handleReorderStep(fromIdx, toIdx);
      }}
      onAddStep={step => {
        if (!isViewerMode) routineCtrl.handleAddStep(step);
      }}
      onRequestDeleteStep={idx => {
        if (!isViewerMode) routineCtrl.requestDeleteStep(idx);
      }}
      onSelectPath={pathCtrl.selectPath}
      onCreatePath={() => {
        if (!isViewerMode) pathCtrl.handleCreatePath();
      }}
      onDuplicatePath={() => {
        if (!isViewerMode) pathCtrl.handleDuplicatePath();
      }}
      onRenamePath={() => {
        if (!isViewerMode) pathCtrl.handleRenamePath();
      }}
      onDeletePath={() => {
        if (!isViewerMode) pathCtrl.handleDeletePath();
      }}
      onImportPathText={(text, fname) => {
        if (!isViewerMode) pathCtrl.handleImportPathText(text, fname);
      }}
      onImportChoreoText={(text, fname) => {
        if (!isViewerMode) void pathCtrl.handleImportChoreoText(text, fname);
      }}
      onExportActivePath={pathCtrl.handleExportActivePath}
      onSelectZone={idx => onSelect({kind: 'zone', index: idx})}
      onAddZone={() => {
        if (!isViewerMode) {
          pathCtrl.handleAddZone(
            evaluation?.total_length_m ?? DEFAULT_ZONE_FALLBACK_LENGTH_M,
          );
        }
      }}
      onSelectGate={idx => onSelect({kind: 'gate', index: idx})}
      onAddGate={() => {
        if (!isViewerMode) pathCtrl.handleAddGate(project.field);
      }}
      onAppendPoseWaypoint={pose => {
        if (!isViewerMode) pathCtrl.handleAppendPoseWaypoint(pose);
      }}
      onAddActionToRoutine={actionName => {
        if (isViewerMode) return;
        routineCtrl.handleAddStep(`do ${actionName}`);
        onLeftTabChange('routine');
      }}
      onPlaceActionOnPath={actionName => {
        if (!isViewerMode) pathCtrl.handlePlaceActionOnPath(actionName, scrubS);
      }}
    />

    <main className="stage-main">
      <FieldCanvas
        field={project.field}
        spec={activeSpec}
        evaluation={evaluation}
        rollout={rollout}
        rolloutLoading={rolloutLoading}
        routineEval={routineEval}
        routineStartPose={routineCtrl.activeRoutine?.start_pose}
        robotFootprint={effectiveRobotFootprint}
        apriltags={project.apriltags ?? []}
        fieldKeepouts={project.field_keepouts ?? []}
        alliance={alliance}
        flip={flip}
        theme={theme}
        tool={tool}
        selection={selection}
        scrubS={scrubS}
        isPlaying={isPlaying}
        playbackSpeed={playbackSpeed}
        gridSnapM={gridSnapM}
        angleSnap={angleSnap}
        showAprilTags={showAprilTags}
        showRollout={showRollout}
        showSweptEnvelope={showSweptEnvelope}
        showKeepouts={showKeepouts}
        canUndo={pathCtrl.canUndo}
        canRedo={pathCtrl.canRedo}
        isViewerMode={isViewerMode}
        isEvalStale={isEvalStale}
        showLiveTrail={showLiveTrail}
        telemetry={telemetry}
        telemetryClient={telemetryClient}
        defaultActionName={project.actions[0]?.name ?? 'intake_on'}
        onToolChange={onToolChange}
        onSelect={onSelect}
        onScrubSChange={onScrubSChange}
        onTogglePlay={onTogglePlay}
        onPlaybackSpeedChange={onPlaybackSpeedChange}
        onGridSnapChange={onGridSnapChange}
        onToggleAngleSnap={onToggleAngleSnap}
        onToggleAprilTags={onToggleAprilTags}
        onToggleRollout={onToggleRollout}
        onToggleSweptEnvelope={onToggleSweptEnvelope}
        onToggleKeepouts={onToggleKeepouts}
        onReversePath={() => {
          if (isViewerMode) return;
          const len = evaluation?.total_length_m ?? 0;
          const reversed = reversePathSpec(activeSpec, len);
          pathCtrl.mutateActiveSpec(prev => reversePathSpec(prev, len));
          onSelect(remapSelectionForReverse(selection, activeSpec, reversed));
        }}
        onUndo={pathCtrl.handleUndo}
        onRedo={pathCtrl.handleRedo}
        onMutateSpec={pathCtrl.mutateActiveSpec}
        onRequestStampPose={onRequestStampPose}
      />

      <details
        className="strip-drawer"
        open={graphOpen}
        onToggle={e => setGraphOpen(e.currentTarget.open)}
        data-testid="graph-drawer"
      >
        <summary>
          <span className="dyn-chevron" aria-hidden="true">
            <IconChevronDown size={14} />
          </span>
          <span>Speed and grip</span>
        </summary>
        {graphOpen && (
          <TractionStrip
            evaluation={evaluation}
            events={activeSpec.events}
            hardwareCapMps={
              resolveHardwareMaxModuleSpeedMps(
                project.dynamics,
                dynamicsOverride,
                evaluation,
              ).effectiveCapMps
            }
            isStale={isEvalStale}
            scrubS={scrubS}
            scrubT={scrubT}
            theme={theme}
            onScrubSChange={onScrubSChange}
            onSelectEvent={idx => onSelect({kind: 'event', index: idx})}
          />
        )}
      </details>
    </main>

    <RightInspector
      spec={activeSpec}
      evaluation={evaluation}
      rollout={rollout}
      rolloutLoading={rolloutLoading}
      rolloutError={rolloutError}
      rolloutSettings={rolloutSettings}
      routine={routineCtrl.activeRoutine}
      routineValidation={routineValidation}
      routineEval={routineEval}
      paths={pathCtrl.paths}
      poses={project.poses}
      actions={project.actions}
      subsystems={project.subsystems ?? []}
      baseDynamics={project.dynamics}
      dynamicsOverride={dynamicsOverride}
      baseRobotFootprint={baseRobotFootprint}
      footprintOverride={footprintOverride}
      alliance={alliance}
      selection={selection}
      isViewerMode={isViewerMode}
      onSelect={onSelect}
      onMutateSpec={pathCtrl.mutateActiveSpec}
      onDynamicsOverrideChange={onDynamicsOverrideChange}
      onFootprintOverrideChange={onFootprintOverrideChange}
      onRolloutSettingsChange={onRolloutSettingsChange}
      onScrubToS={onScrubSChange}
      onInsertWaypointAfter={idx => {
        const {nextSpec, insertedIndex} = insertWaypointAfter(activeSpec, idx);
        pathCtrl.mutateActiveSpec(() => nextSpec);
        onSelect({kind: 'waypoint', index: insertedIndex});
      }}
      onUpdateStep={routineCtrl.handleUpdateStep}
      onRequestDeleteSelection={() => {
        if (!selection) return;
        if (selection.kind === 'step') {
          routineCtrl.requestDeleteStep(selection.index);
        } else {
          pathCtrl.requestDeletePathSelection(selection);
        }
      }}
    />
  </div>
  );
};
