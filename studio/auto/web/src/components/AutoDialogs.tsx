// Modal dialog cluster mounted by `App.tsx`: generic confirm/prompt modals,
// routine TOML diff-preview save dialog, Red-alliance pose-stamp confirmation,
// and Pit Telemetry & Robot Manifest overlay dialog.

import React from 'react';
import type {
  AllianceFlip,
  Pose2D,
  RobotManifestResponse,
  RoutineSpec,
  RoutineValidateResponse,
  TelemetryConnectionState,
  SpatialWaypoint,
} from '../types';
import {
  ConfirmDialog,
  PitOverlayDialog,
  PromptDialog,
  RedStampDialog,
  SaveRoutineDialog,
  ShortcutsHelpDialog,
} from './Dialogs';

export interface ConfirmDialogState {
  title: string;
  message: string;
  confirmLabel: string;
  onConfirm: () => void;
}

export interface PromptDialogState {
  title: string;
  label: string;
  initialValue: string;
  confirmLabel: string;
  hint?: string;
  onSubmit: (value: string) => void;
}

export interface PendingRedStampState {
  redPose: Pose2D;
  bluePose: Pose2D;
  poseStdM: number;
  source: string;
}

export interface AutoDialogsProps {
  confirmState: ConfirmDialogState | null;
  promptState: PromptDialogState | null;
  pendingRedStamp: PendingRedStampState | null;
  flip: AllianceFlip;
  saveRoutineDialogOpen: boolean;
  activeRoutine: RoutineSpec | null;
  autonomousTomlPath: string;
  routineValidation: RoutineValidateResponse | null;
  isValidatingRoutine?: boolean;
  isSavingRoutine: boolean;
  pitDialogOpen: boolean;
  shortcutsHelpOpen?: boolean;
  telemetry: TelemetryConnectionState;
  showLiveTrail: boolean;
  manifestResult: RobotManifestResponse | null;
  localConfigSha256: string;
  manifestLoading: boolean;
  activeWaypoints: readonly SpatialWaypoint[];
  onCloseConfirm: () => void;
  onClosePrompt: () => void;
  onConfirmSaveRoutine: () => void;
  onCancelSaveRoutine: () => void;
  onConfirmRedStamp: (stamp: PendingRedStampState) => void;
  onCancelRedStamp: () => void;
  onConnectTelemetry: (target: string) => void;
  onDisconnectTelemetry: () => void;
  onStartReplay: (waypoints: readonly SpatialWaypoint[]) => void;
  onCheckManifest: (target: string) => void;
  onToggleTrail: (show: boolean) => void;
  onClosePitDialog: () => void;
  onCloseShortcutsHelp?: () => void;
}

export const AutoDialogs: React.FC<AutoDialogsProps> = ({
  confirmState,
  promptState,
  pendingRedStamp,
  flip,
  saveRoutineDialogOpen,
  activeRoutine,
  autonomousTomlPath,
  routineValidation,
  isValidatingRoutine = false,
  isSavingRoutine,
  pitDialogOpen,
  shortcutsHelpOpen = false,
  telemetry,
  showLiveTrail,
  manifestResult,
  localConfigSha256,
  manifestLoading,
  activeWaypoints,
  onCloseConfirm,
  onClosePrompt,
  onConfirmSaveRoutine,
  onCancelSaveRoutine,
  onConfirmRedStamp,
  onCancelRedStamp,
  onConnectTelemetry,
  onDisconnectTelemetry,
  onStartReplay,
  onCheckManifest,
  onToggleTrail,
  onClosePitDialog,
  onCloseShortcutsHelp,
}) => (
  <>
    <ConfirmDialog
      open={confirmState !== null}
      title={confirmState?.title ?? ''}
      message={confirmState?.message ?? ''}
      confirmLabel={confirmState?.confirmLabel ?? 'Confirm'}
      onConfirm={() => {
        const fn = confirmState?.onConfirm;
        onCloseConfirm();
        fn?.();
      }}
      onCancel={onCloseConfirm}
    />

    <PromptDialog
      open={promptState !== null}
      title={promptState?.title ?? ''}
      label={promptState?.label ?? ''}
      initialValue={promptState?.initialValue ?? ''}
      confirmLabel={promptState?.confirmLabel ?? 'Confirm'}
      hint={promptState?.hint}
      onSubmit={val => {
        const fn = promptState?.onSubmit;
        onClosePrompt();
        fn?.(val);
      }}
      onCancel={onClosePrompt}
    />

    <SaveRoutineDialog
      open={saveRoutineDialogOpen && activeRoutine !== null}
      routineName={activeRoutine?.name ?? ''}
      autonomousTomlPath={autonomousTomlPath}
      unifiedDiff={routineValidation?.unified_diff ?? ''}
      warnings={routineValidation?.warnings ?? []}
      errors={routineValidation?.errors ?? []}
      isValidating={isValidatingRoutine}
      validationOk={routineValidation?.ok === true}
      isSaving={isSavingRoutine}
      onConfirm={onConfirmSaveRoutine}
      onCancel={onCancelSaveRoutine}
    />

    <RedStampDialog
      open={pendingRedStamp !== null}
      redPose={pendingRedStamp?.redPose ?? null}
      bluePose={pendingRedStamp?.bluePose ?? null}
      flip={flip}
      poseStdM={pendingRedStamp?.poseStdM ?? 0}
      source={pendingRedStamp?.source ?? ''}
      onConfirm={() => {
        if (pendingRedStamp) {
          onConfirmRedStamp(pendingRedStamp);
        }
        onCancelRedStamp();
      }}
      onCancel={onCancelRedStamp}
    />

    <PitOverlayDialog
      open={pitDialogOpen}
      telemetry={telemetry}
      showLiveTrail={showLiveTrail}
      manifestResult={manifestResult}
      localConfigSha256={localConfigSha256}
      manifestLoading={manifestLoading}
      onConnect={onConnectTelemetry}
      onDisconnect={onDisconnectTelemetry}
      onStartReplay={() => onStartReplay(activeWaypoints)}
      onCheckManifest={onCheckManifest}
      onToggleTrail={onToggleTrail}
      onClose={onClosePitDialog}
    />

    {onCloseShortcutsHelp && (
      <ShortcutsHelpDialog
        open={shortcutsHelpOpen}
        onClose={onCloseShortcutsHelp}
      />
    )}
  </>
);
