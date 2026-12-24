// Left Rail container delegating to four focused tabs:
//   Routine | Paths | Actions | TOML

import React from 'react';
import type {ActionCatalogEntry} from '../action_catalog';
import type {
  ActionSummary,
  LeftRailTab,
  NamedPose,
  Pose2D,
  ProjectPathEntry,
  RoutineEvaluateSuccessResponse,
  RoutineSpec,
  RoutineValidateResponse,
  Selection,
  SpatialGate,
  SpatialZone,
} from '../types';
import {ActionsTab} from './ActionsTab';
import {PathsTab} from './PathsTab';
import {RoutineTab} from './RoutineTab';
import {TomlTab} from './TomlTab';

export interface LeftRailProps {
  activeTab: LeftRailTab;
  routines: RoutineSpec[];
  activeRoutineIndex: number;
  isRoutineDirty: boolean;
  isDemo: boolean;
  isViewerMode: boolean;
  routineValidation: RoutineValidateResponse | null;
  routineEval: RoutineEvaluateSuccessResponse | null;
  paths: ProjectPathEntry[];
  activePathIndex: number;
  dirtyPathIndices: ReadonlySet<number>;
  zones: SpatialZone[];
  gates?: SpatialGate[];
  poses: NamedPose[];
  actions: ActionSummary[];
  actionCatalog: readonly ActionCatalogEntry[];
  subsystems: string[];
  autonomousTomlPath: string;
  selection: Selection;
  importError: string | null;
  onTabChange: (tab: LeftRailTab) => void;
  onSelectRoutine: (index: number) => void;
  onCreateRoutine: () => void;
  onDuplicateRoutine: () => void;
  onRenameRoutine: () => void;
  onDeleteRoutine: () => void;
  onSaveRoutine: () => void;
  onUpdateStartPose: (pose: Pose2D | undefined) => void;
  onMatchFirstPathStart: () => void;
  onSelectStep: (index: number) => void;
  onReorderStep: (fromIndex: number, toIndex: number) => void;
  onAddStep: (step: string) => void;
  onRequestDeleteStep: (index: number) => void;
  onSelectPath: (index: number) => void;
  onCreatePath: () => void;
  onDuplicatePath: () => void;
  onRenamePath: () => void;
  onDeletePath: () => void;
  onImportPathText: (text: string, fileName: string) => void;
  onImportChoreoText: (text: string, fileName: string) => void;
  onExportActivePath: () => void;
  onSelectZone: (index: number) => void;
  onAddZone: () => void;
  onSelectGate?: (index: number) => void;
  onAddGate?: () => void;
  onAppendPoseWaypoint: (pose: NamedPose) => void;
  onAddActionToRoutine: (actionName: string) => void;
  onPlaceActionOnPath: (actionName: string) => void;
}

export const LeftRail: React.FC<LeftRailProps> = props => {
  const {activeTab, actionCatalog, onTabChange} = props;
  const unboundCount = actionCatalog.filter(a => a.unbound).length;

  return (
    <aside
      className="left-rail"
      aria-label="Routine, paths, actions, and TOML diff"
    >
      <nav className="tab-bar" role="tablist" aria-label="Workspace sections">
        <button
          type="button"
          role="tab"
          className="tab-btn"
          aria-selected={activeTab === 'routine'}
          onClick={() => onTabChange('routine')}
          data-testid="tab-routine"
        >
          Routine
        </button>
        <button
          type="button"
          role="tab"
          className="tab-btn"
          aria-selected={activeTab === 'paths'}
          onClick={() => onTabChange('paths')}
          data-testid="tab-paths"
        >
          Paths
        </button>
        <button
          type="button"
          role="tab"
          className="tab-btn"
          aria-selected={activeTab === 'actions'}
          onClick={() => onTabChange('actions')}
          data-testid="tab-actions"
        >
          Actions{unboundCount > 0 ? ` (${unboundCount})` : ''}
        </button>
        <button
          type="button"
          role="tab"
          className="tab-btn"
          aria-selected={activeTab === 'diff'}
          onClick={() => onTabChange('diff')}
          data-testid="tab-diff"
        >
          TOML
        </button>
      </nav>

      <div className="rail-body" role="tabpanel">
        {activeTab === 'routine' && (
          <RoutineTab
            routines={props.routines}
            activeRoutineIndex={props.activeRoutineIndex}
            isRoutineDirty={props.isRoutineDirty}
            isDemo={props.isDemo}
            routineValidation={props.routineValidation}
            routineEval={props.routineEval}
            paths={props.paths}
            activePathIndex={props.activePathIndex}
            poses={props.poses}
            actions={props.actions}
            subsystems={props.subsystems}
            selection={props.selection}
            onSelectRoutine={props.onSelectRoutine}
            onCreateRoutine={props.onCreateRoutine}
            onDuplicateRoutine={props.onDuplicateRoutine}
            onRenameRoutine={props.onRenameRoutine}
            onDeleteRoutine={props.onDeleteRoutine}
            onSaveRoutine={props.onSaveRoutine}
            onUpdateStartPose={props.onUpdateStartPose}
            onMatchFirstPathStart={props.onMatchFirstPathStart}
            onSelectStep={props.onSelectStep}
            onReorderStep={props.onReorderStep}
            onAddStep={props.onAddStep}
            onRequestDeleteStep={props.onRequestDeleteStep}
          />
        )}

        {activeTab === 'paths' && (
          <PathsTab
            paths={props.paths}
            activePathIndex={props.activePathIndex}
            dirtyPathIndices={props.dirtyPathIndices}
            isDemo={props.isDemo}
            zones={props.zones}
            gates={props.gates}
            poses={props.poses}
            selection={props.selection}
            importError={props.importError}
            onSelectPath={props.onSelectPath}
            onCreatePath={props.onCreatePath}
            onDuplicatePath={props.onDuplicatePath}
            onRenamePath={props.onRenamePath}
            onDeletePath={props.onDeletePath}
            onImportPathText={props.onImportPathText}
            onImportChoreoText={props.onImportChoreoText}
            onExportActivePath={props.onExportActivePath}
            onSelectZone={props.onSelectZone}
            onAddZone={props.onAddZone}
            onSelectGate={props.onSelectGate}
            onAddGate={props.onAddGate}
            onAppendPoseWaypoint={props.onAppendPoseWaypoint}
          />
        )}

        {activeTab === 'actions' && (
          <ActionsTab
            catalog={props.actionCatalog}
            isViewerMode={props.isViewerMode}
            onAddActionToRoutine={props.onAddActionToRoutine}
            onPlaceActionOnPath={props.onPlaceActionOnPath}
          />
        )}

        {activeTab === 'diff' && (
          <TomlTab
            routineValidation={props.routineValidation}
            autonomousTomlPath={props.autonomousTomlPath}
            isRoutineDirty={props.isRoutineDirty}
            isDemo={props.isDemo}
            onSaveRoutine={props.onSaveRoutine}
          />
        )}
      </div>
    </aside>
  );
};
