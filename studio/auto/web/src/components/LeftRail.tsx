// Left Rail container delegating to four focused tabs:
//   Routine | Paths | Actions | TOML

import React, {useRef} from 'react';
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
  isActivePathUnsaved?: boolean;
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

const TAB_ORDER: readonly LeftRailTab[] = ['routine', 'paths', 'actions', 'diff'];

export const LeftRail: React.FC<LeftRailProps> = props => {
  const {activeTab, actionCatalog, onTabChange} = props;
  const unboundCount = actionCatalog.filter(a => a.unbound).length;
  const tabRefs = useRef<Partial<Record<LeftRailTab, HTMLButtonElement | null>>>(
    {},
  );

  const handleTabKeyDown = (
    e: React.KeyboardEvent<HTMLButtonElement>,
    currentTab: LeftRailTab,
  ) => {
    const idx = TAB_ORDER.indexOf(currentTab);
    if (idx < 0) return;
    let nextTab: LeftRailTab | null = null;
    if (e.key === 'ArrowRight') {
      nextTab = TAB_ORDER[(idx + 1) % TAB_ORDER.length];
    } else if (e.key === 'ArrowLeft') {
      nextTab = TAB_ORDER[(idx - 1 + TAB_ORDER.length) % TAB_ORDER.length];
    } else if (e.key === 'Home') {
      nextTab = TAB_ORDER[0];
    } else if (e.key === 'End') {
      nextTab = TAB_ORDER[TAB_ORDER.length - 1];
    }
    if (!nextTab) return;
    e.preventDefault();
    onTabChange(nextTab);
    tabRefs.current[nextTab]?.focus();
  };

  const tabSpecs: ReadonlyArray<{id: LeftRailTab; label: string}> = [
    {id: 'routine', label: 'Routine'},
    {id: 'paths', label: 'Paths'},
    {
      id: 'actions',
      label: 'Actions',
    },
    {id: 'diff', label: 'TOML'},
  ];

  return (
    <aside
      className="left-rail"
      aria-label="Routine, paths, actions, and TOML diff"
    >
      <div className="tab-bar" role="tablist" aria-label="Workspace sections">
        {tabSpecs.map(({id, label}) => {
          const selected = activeTab === id;
          return (
            <button
              key={id}
              ref={el => {
                tabRefs.current[id] = el;
              }}
              id={`tab-${id}`}
              type="button"
              role="tab"
              className="tab-btn"
              aria-selected={selected}
              aria-controls="rail-tabpanel"
              tabIndex={selected ? 0 : -1}
              onClick={() => onTabChange(id)}
              onKeyDown={e => handleTabKeyDown(e, id)}
              data-testid={`tab-${id}`}
            >
              {label}
              {id === 'actions' && unboundCount > 0 && (
                <span
                  className="tab-alert"
                  title={`${unboundCount} not registered on the robot`}
                >
                  {unboundCount}
                </span>
              )}
            </button>
          );
        })}
      </div>

      <div
        className="rail-body"
        id="rail-tabpanel"
        role="tabpanel"
        aria-labelledby={`tab-${activeTab}`}
      >
        {activeTab === 'routine' && (
          <RoutineTab
            routines={props.routines}
            activeRoutineIndex={props.activeRoutineIndex}
            isRoutineDirty={props.isRoutineDirty}
            isDemo={props.isDemo}
            isViewerMode={props.isViewerMode}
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
            isViewerMode={props.isViewerMode}
            isActivePathUnsaved={props.isActivePathUnsaved}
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
            isViewerMode={props.isViewerMode}
            onSaveRoutine={props.onSaveRoutine}
          />
        )}
      </div>
    </aside>
  );
};
