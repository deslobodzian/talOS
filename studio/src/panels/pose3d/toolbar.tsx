// The 3D viewport's controls: what to show, where to look from, and one menu
// for everything set once and left alone (layers, 3D models). They float over
// a corner of the canvas so the scene keeps the panel's full height.

import {memo, useCallback, useEffect, useId, useRef, useState} from 'react';
import type * as THREE from 'three';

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

// Open/close state for a button and its popover: a click outside or Escape
// closes it, and Escape returns focus to the button.
export function usePopover() {
  const [open, setOpen] = useState(false);
  const rootRef = useRef<HTMLDivElement|null>(null);
  const buttonRef = useRef<HTMLButtonElement|null>(null);
  useEffect(() => {
    if (!open) return;
    const onPointerDown = (e: PointerEvent) => {
      if (e.target instanceof Node && rootRef.current?.contains(e.target)) return;
      setOpen(false);
    };
    // Capture: OrbitControls and the Sim DS both stop events on the way up.
    window.addEventListener('pointerdown', onPointerDown, true);
    return () => window.removeEventListener('pointerdown', onPointerDown, true);
  }, [open]);
  const onKeyDown = useCallback((e: React.KeyboardEvent) => {
    if (e.key !== 'Escape' || !open) return;
    e.stopPropagation();
    setOpen(false);
    buttonRef.current?.focus();
  }, [open]);
  const toggle = useCallback(() => setOpen(v => !v), []);
  return {open, toggle, rootRef, buttonRef, onKeyDown};
}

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
  onSetView,
  onSetCamera,
  onSetRobotCamera,
  onToggleLayer
}: {
  config: Pose3dConfig;
  isBrowser: boolean;
  fieldGlb: GlbControlSlice;
  robotGlb: GlbControlSlice;
  onSetView: (view: ViewportView) => void;
  onSetCamera: (camera: CameraPreset) => void;
  onSetRobotCamera: (camera: RobotCameraPreset) => void;
  onToggleLayer: (key: keyof Pose3dLayers) => void;
}) {
  const menuId = useId();
  const menu = usePopover();
  const robotOnly = config.view === 'robot';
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
        {isBrowser && <div className="pose3d-models">
          {!robotOnly && <ModelRow name="field" slice={fieldGlb}/>}
          <ModelRow name="robot" slice={robotGlb}/>
        </div>}
      </div>
    </div>
  </div>;
});
