// The 3D viewport's controls: what to show, where to look from, and one menu
// for everything set once and left alone (layers, 3D models). They float over
// a corner of the canvas so the scene keeps the panel's full height.

import {memo, useId, useMemo} from 'react';
import type * as THREE from 'three';

import {
  MAX_POSE_OVERLAYS,
  type DiscoveredPose,
  type PoseOverlayConfig,
  type PoseOverlayFrame,
  type PoseOverlayStyle
} from '../../data/arbitrary_poses';
import {usePopover} from '../../ui/usePopover';
import type {Pose3dConfig, Pose3dLayers} from './scene_controller';
import type {CameraPreset, RobotCameraPreset, ViewportView} from './scene_geometry';
import type {GlbModelOrigin} from './use_glb_model';

export type GlbControlSlice = {
  model: THREE.Group|null;
  origin: GlbModelOrigin;
  bridgeUrl: string|null;
  clear: () => void;
  reloadBridge: () => Promise<void>;
  loadFile: (file: File) => Promise<void>;
};

type Option<T extends string> = {id: T; label: string; title: string};

const VIEWS: readonly Option<ViewportView>[] = [
  {id: 'field', label: 'Field', title: 'The robot on the field'},
  {id: 'robot', label: 'Robot', title: 'The robot alone, held in place, with its mechanisms live'}
];
const FIELD_CAMERAS: readonly Option<CameraPreset>[] = [
  {id: 'iso', label: 'Iso', title: 'Look across the whole field'},
  {id: 'top', label: 'Top', title: 'Look straight down on the field'},
  {id: 'chase', label: 'Chase', title: 'Follow behind the robot'}
];
const ROBOT_CAMERAS: readonly Option<RobotCameraPreset>[] = [
  {id: 'iso', label: 'Iso', title: 'Front corner of the robot'},
  {id: 'side', label: 'Side', title: 'Right side; the robot\'s front points right'},
  {id: 'front', label: 'Front', title: 'Face the front of the robot'}
];

const LAYERS: readonly {key: keyof Pose3dLayers; label: string; inRobotView: boolean}[] = [
  {key: 'scene', label: 'Field Scene', inRobotView: false},
  {key: 'world', label: 'World', inRobotView: false},
  {key: 'worldMeta', label: 'IDs & Vel', inRobotView: false},
  {key: 'autoPath', label: 'Auto Path', inRobotView: false},
  {key: 'ghost', label: 'Est. Ghost', inRobotView: false},
  {key: 'vision', label: 'FOV & Tags', inRobotView: false},
  {key: 'wheels', label: 'Wheels', inRobotView: false},
  {key: 'mechanisms', label: 'Mechanisms', inRobotView: true}
];

function Segmented<T extends string>({label, options, value, onSelect}: {
  label: string;
  options: readonly Option<T>[];
  value: T;
  onSelect: (id: T) => void;
}) {
  return <div className="pose3d-segmented" role="group" aria-label={label}>
    {options.map(o => <button
        key={o.id}
        type="button"
        className={`pose3d-btn${value === o.id ? ' active' : ''}`}
        aria-pressed={value === o.id}
        title={o.title}
        onClick={() => onSelect(o.id)}>
      {o.label}
    </button>)}
  </div>;
}

function ModelRow({name, slice}: {name: 'field'|'robot'; slice: GlbControlSlice}) {
  const title = name === 'field' ? 'Field' : 'Robot';
  const source = !slice.model ? 'none' : slice.origin === 'bridge' ? 'from bridge' : 'from file';
  return <div className="pose3d-model-row" role="group" aria-label={`${title} 3D model`}>
    <span className="pose3d-model-name">
      {title} model <span className="pose3d-model-source">{source}</span>
    </span>
    {slice.model && <button type="button" className="pose3d-btn" onClick={slice.clear}>
      Clear
    </button>}
    {slice.bridgeUrl && (!slice.model || slice.origin === 'file') && <button
        type="button"
        className="pose3d-btn"
        onClick={() => { void slice.reloadBridge(); }}>
      Reload
    </button>}
    <label className="pose3d-btn pose3d-file-btn">
      Load…
      <input
          className="pose3d-sr-only"
          aria-label={`Load self-contained ${name} model in meters, glTF Y-up`}
          type="file"
          accept=".glb"
          onChange={e => {
            const f = e.currentTarget.files?.[0];
            e.currentTarget.value = '';
            if (f) void slice.loadFile(f);
          }}/>
    </label>
  </div>;
}

export const Pose3dToolbar = memo(function Pose3dToolbar({
  config,
  isBrowser,
  fieldGlb,
  robotGlb,
  discoveredPoses = [],
  onSetView,
  onSetCamera,
  onSetRobotCamera,
  onToggleLayer,
  onAddPose,
  onUpdatePose,
  onRemovePose
}: {
  config: Pose3dConfig;
  isBrowser: boolean;
  fieldGlb: GlbControlSlice;
  robotGlb: GlbControlSlice;
  discoveredPoses?: readonly DiscoveredPose[];
  onSetView: (view: ViewportView) => void;
  onSetCamera: (camera: CameraPreset) => void;
  onSetRobotCamera: (camera: RobotCameraPreset) => void;
  onToggleLayer: (key: keyof Pose3dLayers) => void;
  onAddPose?: (pose: DiscoveredPose) => void;
  onUpdatePose?: (id: string, patch: Partial<Omit<PoseOverlayConfig, 'id'>>) => void;
  onRemovePose?: (id: string) => void;
}) {
  const menuId = useId();
  const menu = usePopover();
  const robotOnly = config.view === 'robot';
  const discoveredById = useMemo(() => {
    const map = new Map<string, DiscoveredPose>();
    for (const p of discoveredPoses) map.set(p.id, p);
    return map;
  }, [discoveredPoses]);
  const availablePoses = useMemo(() => {
    const existingIds = new Set(config.poses.map(p => p.id));
    return discoveredPoses.filter(p => !existingIds.has(p.id));
  }, [discoveredPoses, config.poses]);
  return <div className="pose3d-toolbar" role="toolbar" aria-label="3D viewport controls">
    <Segmented label="View" options={VIEWS} value={config.view} onSelect={onSetView}/>
    {robotOnly ?
        <Segmented label="Camera" options={ROBOT_CAMERAS}
                   value={config.robotCamera} onSelect={onSetRobotCamera}/> :
        <Segmented label="Camera" options={FIELD_CAMERAS}
                   value={config.camera} onSelect={onSetCamera}/>}
    <div className="pose3d-menu-anchor" ref={menu.rootRef} onKeyDown={menu.onKeyDown}>
      <button
          ref={menu.buttonRef}
          type="button"
          className={`pose3d-btn${menu.open ? ' active' : ''}`}
          aria-expanded={menu.open}
          aria-controls={menuId}
          onClick={menu.toggle}>
        Show…
      </button>
      <div id={menuId} className="pose3d-popover pose3d-options" hidden={!menu.open}>
        <div className="pose3d-layer-grid" role="group" aria-label="Viewport layers">
          {LAYERS.filter(l => !robotOnly || l.inRobotView).map(l => <button
              key={l.key}
              type="button"
              className={`pose3d-btn pose3d-toggle${config.layers[l.key] ? ' active' : ''}`}
              aria-pressed={config.layers[l.key]}
              onClick={() => onToggleLayer(l.key)}>
            <span className="pose3d-indicator" aria-hidden="true"/>{l.label}</button>)}
        </div>
        <div className="pose3d-poses" role="group" aria-label="Pose overlays">
          <div className="pose3d-poses-header">
            <span className="pose3d-section-title">Poses</span>
            <select
                className="pose3d-select pose3d-pose-add"
                aria-label="Add pose overlay"
                value=""
                disabled={availablePoses.length === 0 || config.poses.length >= MAX_POSE_OVERLAYS}
                onChange={e => {
                  const id = e.currentTarget.value;
                  const found = availablePoses.find(p => p.id === id);
                  if (found && onAddPose) onAddPose(found);
                }}>
              <option value="">
                {config.poses.length >= MAX_POSE_OVERLAYS ? 'Pose limit reached' : 'Add pose…'}
              </option>
              {availablePoses.map(p => <option key={p.id} value={p.id}>
                {p.label} ({p.kind === 'pose3d' ? '3D' : '2D'})
              </option>)}
            </select>
          </div>
          {config.poses.length > 0 && <div className="pose3d-pose-list">
            {config.poses.map(overlay => {
              const meta = discoveredById.get(overlay.id);
              const label = meta ? meta.label : overlay.id;
              const kindTag = meta ? (meta.kind === 'pose3d' ? '3D' : '2D') : null;
              return <div key={overlay.id} className="pose3d-pose-row">
                <div className="pose3d-pose-row-head">
                  <input
                      type="checkbox"
                      className="pose3d-checkbox"
                      checked={overlay.visible}
                      aria-label={`Show ${label}`}
                      onChange={e => onUpdatePose?.(overlay.id, {visible: e.currentTarget.checked})}/>
                  <input
                      type="color"
                      className="pose3d-color"
                      value={overlay.color}
                      aria-label={`Color for ${label}`}
                      onChange={e => onUpdatePose?.(overlay.id, {color: e.currentTarget.value})}/>
                  <span className="pose3d-pose-label" title={label}>
                    {label}{kindTag && <span className="pose3d-pose-kind"> ({kindTag})</span>}
                  </span>
                  <button
                      type="button"
                      className="pose3d-btn pose3d-pose-remove"
                      aria-label={`Remove ${label}`}
                      title={`Remove ${label}`}
                      onClick={() => onRemovePose?.(overlay.id)}>
                    ×
                  </button>
                </div>
                <div className="pose3d-pose-row-controls">
                  <select
                      className="pose3d-select"
                      aria-label={`Style for ${label}`}
                      value={overlay.style}
                      onChange={e => onUpdatePose?.(
                          overlay.id, {style: e.currentTarget.value as PoseOverlayStyle})}>
                    <option value="axes">Axes</option>
                    <option value="ghost">Ghost</option>
                    <option value="marker">Marker</option>
                  </select>
                  <select
                      className="pose3d-select"
                      aria-label={`Frame for ${label}`}
                      value={overlay.frame}
                      onChange={e => onUpdatePose?.(
                          overlay.id, {frame: e.currentTarget.value as PoseOverlayFrame})}>
                    <option value="field">Field</option>
                    <option value="robot">Robot</option>
                  </select>
                  <label
                      className={`pose3d-pose-trail${overlay.frame !== 'field' ? ' disabled' : ''}`}
                      title={overlay.frame === 'field' ?
                          'Show 3D field-frame trail' :
                          'Trail available in Field frame'}>
                    <input
                        type="checkbox"
                        className="pose3d-checkbox"
                        checked={overlay.trail}
                        disabled={overlay.frame !== 'field'}
                        aria-label={`Trail for ${label}`}
                        onChange={e => onUpdatePose?.(overlay.id, {trail: e.currentTarget.checked})}/>
                    Trail
                  </label>
                </div>
              </div>;
            })}
          </div>}
        </div>
        {isBrowser && <div className="pose3d-models">
          {!robotOnly && <ModelRow name="field" slice={fieldGlb}/>}
          <ModelRow name="robot" slice={robotGlb}/>
        </div>}
      </div>
    </div>
  </div>;
});
