// Arbitrary 2D & 3D pose overlays for the 2D Field panel: pure resolution/trail
// helpers, the `Show…` popover controls, legend swatches, and SVG rendering in
// `axes`, `ghost`, and `marker` styles.

import type {ChangeEvent, CSSProperties} from 'react';

import type {Pose, Snapshot} from '../../core';
import {
  type ArbitraryPoseTrailPoint,
  createPoseOverlay,
  type DiscoveredPose,
  MAX_POSE_OVERLAYS,
  type PoseOverlayConfig,
  type PoseOverlayFrame,
  type PoseOverlayStyle,
  readArbitraryPose,
  readArbitraryPoseTrail,
  type ResolvedArbitraryPose,
} from '../../data/arbitrary_poses';
import type {Series} from '../../data/types';
import {number} from '../../ui/formatters';
import {type PointM, toPx, toPy} from './geometry';

const RAD_TO_DEG = 180 / Math.PI;
const HEX_COLOR_RE = /^#[0-9a-fA-F]{6}$/;

// SVG glyph dimensions (SVG user units = pixels at 50 px/m).
const POSE_AXES_X_LEN_PX = 24;
const POSE_AXES_Y_LEN_PX = 16;
const POSE_AXES_ARROW_LEN_PX = 6;
const POSE_AXES_ARROW_HALF_WIDTH_PX = 3.5;
const POSE_AXES_ORIGIN_RADIUS_PX = 3.5;

const POSE_MARKER_RING_RADIUS_PX = 9;
const POSE_MARKER_CROSSHAIR_INNER_PX = 5;
const POSE_MARKER_CROSSHAIR_OUTER_PX = 13;
const POSE_MARKER_HEADING_TIP_PX = 17;
const POSE_MARKER_DOT_RADIUS_PX = 2.8;

const POSE_GHOST_ARROW_BARB_LEN_PX = 7;
const POSE_GHOST_ARROW_BARB_HALF_WIDTH_PX = 4.5;

const POSE_GHOST_OPACITY = 0.65;
const POSE_GHOST_INVALID_OPACITY = 0.28;
const POSE_INVALID_OPACITY = 0.35;
const POSE_TRAIL_OPACITY = 0.65;
const POSE_LABEL_GAP_PX = 6;

const STYLE_OPTIONS: readonly (readonly [PoseOverlayStyle, string])[] = [
  ['axes', 'Axes'],
  ['ghost', 'Ghost'],
  ['marker', 'Marker']
];

const FRAME_OPTIONS: readonly (readonly [PoseOverlayFrame, string])[] = [
  ['field', 'Field'],
  ['robot', 'Robot']
];

export type RobotFootprintPx = {
  lengthPx: number;
  widthPx: number;
  arrowTipPx: number;
};

export type RenderedPoseOverlay = {
  overlay: PoseOverlayConfig;
  discovered: DiscoveredPose;
  resolved: ResolvedArbitraryPose;
  trail: readonly ArbitraryPoseTrailPoint[];
  hasElevation: boolean;
  dimmed: boolean;
};

function isPoseOverlayStyle(v: string): v is PoseOverlayStyle {
  return v === 'axes' || v === 'ghost' || v === 'marker';
}

function isPoseOverlayFrame(v: string): v is PoseOverlayFrame {
  return v === 'field' || v === 'robot';
}

function formatElevation(zM: number): string {
  return `z=${number(zM, 2)} m`;
}

// Collects the deduplicated channel names needed to draw field-frame trails for
// visible configured arbitrary pose overlays, filtered to channels present in
// the telemetry dictionary (recorded sessions reject unknown channel requests).
export function collectPoseTrailChannels(
    overlays: readonly PoseOverlayConfig[],
    discoveredById: ReadonlyMap<string, DiscoveredPose>,
    present: ReadonlySet<string>): string[] {
  const seen = new Set<string>();
  const out: string[] = [];
  const add = (name: string|null) => {
    if (!name || seen.has(name) || !present.has(name)) return;
    seen.add(name);
    out.push(name);
  };
  for (const overlay of overlays) {
    if (!overlay.visible || !overlay.trail || overlay.frame !== 'field') continue;
    const discovered = discoveredById.get(overlay.id);
    if (!discovered) continue;
    add(discovered.x);
    add(discovered.y);
    add(discovered.z);
    add(discovered.valid);
  }
  return out;
}

// Resolves all visible configured pose overlays against the current snapshot,
// chassis pose, and trail series. Fail-closed on non-finite coordinates.
export function resolvePoseOverlays(
    overlays: readonly PoseOverlayConfig[],
    discoveredById: ReadonlyMap<string, DiscoveredPose>,
    snapshot: Snapshot|null,
    chassisPose: Pose|null,
    trailSeries: Series|null): RenderedPoseOverlay[] {
  const out: RenderedPoseOverlay[] = [];
  for (const overlay of overlays) {
    if (!overlay.visible) continue;
    const discovered = discoveredById.get(overlay.id);
    if (!discovered) continue;
    const resolved = readArbitraryPose(snapshot, discovered, overlay.frame, chassisPose);
    if (!resolved) continue;
    if (!Number.isFinite(resolved.x) || !Number.isFinite(resolved.y) ||
        !Number.isFinite(resolved.z) || !Number.isFinite(resolved.yaw)) {
      continue;
    }
    const trail = overlay.trail && overlay.frame === 'field' && trailSeries ?
        readArbitraryPoseTrail(trailSeries, discovered)
            .filter(pt => Number.isFinite(pt.x) && Number.isFinite(pt.y)) :
        [];
    const hasElevation = resolved.kind === 'pose3d' || resolved.z !== 0;
    const dimmed = resolved.hasValidChannel && !resolved.valid;
    out.push({overlay, discovered, resolved, trail, hasElevation, dimmed});
  }
  return out;
}

// Extracts all finite 2D field points belonging to active arbitrary pose
// overlays and their trails so `wholeFieldViewport` fits them without `[field]`.
export function poseOverlayPoints(
    rendered: readonly RenderedPoseOverlay[]): PointM[] {
  const pts: PointM[] = [];
  for (const item of rendered) {
    if (Number.isFinite(item.resolved.x) && Number.isFinite(item.resolved.y)) {
      pts.push({x: item.resolved.x, y: item.resolved.y});
    }
    for (const pt of item.trail) {
      if (Number.isFinite(pt.x) && Number.isFinite(pt.y)) {
        pts.push({x: pt.x, y: pt.y});
      }
    }
  }
  return pts;
}

function legendSwatchStyle(overlay: PoseOverlayConfig): CSSProperties {
  if (overlay.style === 'ghost') {
    return {
      width: 11,
      height: 8,
      borderRadius: 1,
      border: `1.5px dashed ${overlay.color}`,
      background: 'transparent'
    };
  }
  if (overlay.style === 'marker') {
    return {
      width: 8,
      height: 8,
      borderRadius: '50%',
      border: `1.5px solid ${overlay.color}`,
      background: 'transparent'
    };
  }
  return {background: overlay.color};
}

export function FieldPoseLegendItems(
    {rendered}: {rendered: readonly RenderedPoseOverlay[]}) {
  if (rendered.length === 0) return null;
  return <>
    {rendered.map(({overlay, resolved, hasElevation, dimmed}) => (
      <span key={`pose-${overlay.id}`}
            className={dimmed ? 'field-legend-pose invalid' : 'field-legend-pose'}
            data-pose-id={overlay.id}>
        <i style={legendSwatchStyle(overlay)}/>
        {resolved.label}
        {hasElevation && <em className="field-legend-z">{formatElevation(resolved.z)}</em>}
      </span>
    ))}
  </>;
}

type FieldPoseMenuSectionProps = {
  overlays: readonly PoseOverlayConfig[];
  discoveredPoses: readonly DiscoveredPose[];
  discoveredById: ReadonlyMap<string, DiscoveredPose>;
  snapshot: Snapshot|null;
  chassisPose: Pose|null;
  onChange: (next: PoseOverlayConfig[]) => void;
};

export function FieldPoseMenuSection({
  overlays,
  discoveredPoses,
  discoveredById,
  snapshot,
  chassisPose,
  onChange
}: FieldPoseMenuSectionProps) {
  const configuredIds = new Set(overlays.map(item => item.id));
  const availablePoses = discoveredPoses.filter(pose => !configuredIds.has(pose.id));
  const atLimit = overlays.length >= MAX_POSE_OVERLAYS;

  const onAddPose = (e: ChangeEvent<HTMLSelectElement>) => {
    const id = e.target.value;
    if (!id || atLimit || configuredIds.has(id)) return;
    const pose = discoveredById.get(id);
    if (!pose) return;
    onChange([...overlays, createPoseOverlay(pose, overlays)]);
  };

  const updateOverlay = (id: string, patch: Partial<PoseOverlayConfig>) => {
    onChange(overlays.map(item => (item.id === id ? {...item, ...patch} : item)));
  };

  const onRemove = (id: string) => {
    onChange(overlays.filter(item => item.id !== id));
  };

  const hintText = atLimit ?
      `Maximum ${MAX_POSE_OVERLAYS} pose overlays reached.` :
      discoveredPoses.length === 0 ?
      'No pose channels discovered.' :
      availablePoses.length === 0 ?
      'All discovered poses added.' :
      null;

  return (
    <div className="field-poses-section">
      <div className="field-poses-header">
        <span className="field-poses-title">Poses</span>
        {overlays.length > 0 &&
          <span className="field-poses-count">{overlays.length}</span>}
      </div>
      {availablePoses.length > 0 && !atLimit ? (
        <select className="field-pose-picker"
                aria-label="Add pose overlay"
                value=""
                onChange={onAddPose}>
          <option value="">Add pose…</option>
          {availablePoses.map(pose => (
            <option key={pose.id} value={pose.id}>
              {pose.label} ({pose.kind === 'pose3d' ? '3D' : '2D'})
            </option>
          ))}
        </select>
      ) : (
        <div className="field-poses-hint">{hintText}</div>
      )}
      {overlays.length > 0 && (
        <div className="field-pose-list">
          {overlays.map(overlay => {
            const discovered = discoveredById.get(overlay.id) ?? null;
            const probe = discovered ?
                readArbitraryPose(snapshot, discovered, overlay.frame, chassisPose) :
                null;
            const isMissing = discovered === null;
            const isInvalid = Boolean(probe && probe.hasValidChannel && !probe.valid);
            const needsChassis = !isMissing && overlay.frame === 'robot' && !chassisPose;
            const trailDisabled = overlay.frame === 'robot';

            return (
              <div key={overlay.id}
                   className="field-pose-row"
                   data-pose-id={overlay.id}>
                <div className="field-pose-row-top">
                  <input type="checkbox"
                         checked={overlay.visible}
                         aria-label={`Show ${overlay.id}`}
                         onChange={e => updateOverlay(overlay.id, {visible: e.target.checked})}/>
                  <input type="color"
                         className="field-pose-color"
                         value={overlay.color}
                         aria-label={`Color for ${overlay.id}`}
                         onChange={e => {
                           if (HEX_COLOR_RE.test(e.target.value)) {
                             updateOverlay(overlay.id, {color: e.target.value});
                           }
                         }}/>
                  <span className="field-pose-label-text" title={overlay.id}>
                    {discovered ? discovered.label : overlay.id}
                  </span>
                  {isMissing ? (
                    <span className="field-pose-badge missing"
                          title="Channels for this pose are not in the current dictionary">
                      missing
                    </span>
                  ) : (
                    <>
                      <span className="field-pose-badge kind">
                        {discovered.kind === 'pose3d' ? '3D' : '2D'}
                      </span>
                      {isInvalid && (
                        <span className="field-pose-badge invalid"
                              title="Pose valid channel is 0">
                          invalid
                        </span>
                      )}
                      {needsChassis && (
                        <span className="field-pose-badge missing"
                              title="Robot-relative poses require a valid chassis pose">
                          no chassis
                        </span>
                      )}
                    </>
                  )}
                  <button type="button"
                          className="field-pose-remove"
                          aria-label={`Remove ${overlay.id}`}
                          title={`Remove ${overlay.id}`}
                          onClick={() => onRemove(overlay.id)}>
                    ×
                  </button>
                </div>
                <div className="field-pose-row-controls">
                  <select className="field-pose-select"
                          aria-label={`Style for ${overlay.id}`}
                          value={overlay.style}
                          onChange={e => {
                            if (isPoseOverlayStyle(e.target.value)) {
                              updateOverlay(overlay.id, {style: e.target.value});
                            }
                          }}>
                    {STYLE_OPTIONS.map(([val, text]) => (
                      <option key={val} value={val}>{text}</option>
                    ))}
                  </select>
                  <select className="field-pose-select"
                          aria-label={`Frame for ${overlay.id}`}
                          value={overlay.frame}
                          onChange={e => {
                            if (isPoseOverlayFrame(e.target.value)) {
                              updateOverlay(overlay.id, {frame: e.target.value});
                            }
                          }}>
                    {FRAME_OPTIONS.map(([val, text]) => (
                      <option key={val} value={val}>{text}</option>
                    ))}
                  </select>
                  <label className={trailDisabled ? 'field-pose-trail disabled' : 'field-pose-trail'}
                         title={trailDisabled ?
                             'Field-frame trails only (disabled for robot-relative poses)' :
                             'Draw recent field-frame trail'}>
                    <input type="checkbox"
                           checked={overlay.trail}
                           disabled={trailDisabled}
                           aria-label={`Trail for ${overlay.id}`}
                           onChange={e => updateOverlay(overlay.id, {trail: e.target.checked})}/>
                    Trail
                  </label>
                </div>
              </div>
            );
          })}
        </div>
      )}
    </div>
  );
}

type FieldPoseSvgLayerProps = {
  rendered: readonly RenderedPoseOverlay[];
  footprint: RobotFootprintPx;
};

export function FieldPoseSvgLayer({rendered, footprint}: FieldPoseSvgLayerProps) {
  if (rendered.length === 0) return null;
  const halfLenPx = footprint.lengthPx * 0.5;
  const halfWidPx = footprint.widthPx * 0.5;
  const ghostBarbBasePx = footprint.arrowTipPx - POSE_GHOST_ARROW_BARB_LEN_PX;

  return (
    <g className="field-pose-overlays">
      {rendered.map(({overlay, trail}) => {
        if (trail.length < 2) return null;
        const pts: string[] = [];
        for (const p of trail) {
          const px = toPx(p.x);
          const py = toPy(p.y);
          if (Number.isFinite(px) && Number.isFinite(py)) {
            pts.push(`${px},${py}`);
          }
        }
        if (pts.length < 2) return null;
        return (
          <polyline key={`pose-trail-${overlay.id}`}
                    className="field-pose-trail-line"
                    data-pose-id={overlay.id}
                    points={pts.join(' ')}
                    fill="none"
                    stroke={overlay.color}
                    strokeOpacity={POSE_TRAIL_OPACITY}
                    strokeWidth="2"
                    strokeLinecap="round"
                    strokeLinejoin="round"/>
        );
      })}
      {rendered.map(({overlay, resolved, hasElevation, dimmed}) => {
        const cx = toPx(resolved.x);
        const cy = toPy(resolved.y);
        const rotDeg = -resolved.yaw * RAD_TO_DEG;
        if (!Number.isFinite(cx) || !Number.isFinite(cy) || !Number.isFinite(rotDeg)) {
          return null;
        }
        const opacity = overlay.style === 'ghost' ?
            (dimmed ? POSE_GHOST_INVALID_OPACITY : POSE_GHOST_OPACITY) :
            (dimmed ? POSE_INVALID_OPACITY : 1);
        const labelOffsetPx = overlay.style === 'ghost' ?
            Math.max(halfLenPx, halfWidPx) + POSE_LABEL_GAP_PX :
            overlay.style === 'axes' ?
            POSE_AXES_Y_LEN_PX + POSE_LABEL_GAP_PX :
            POSE_MARKER_CROSSHAIR_OUTER_PX + POSE_LABEL_GAP_PX;
        const zText = hasElevation ? formatElevation(resolved.z) : null;
        const titleParts = [
          resolved.label,
          `(${number(resolved.x, 2)}, ${number(resolved.y, 2)}) m`,
          ...(zText ? [zText] : []),
          `θ=${number(resolved.yaw * RAD_TO_DEG, 1)}°`,
          ...(overlay.frame === 'robot' ? ['robot frame'] : []),
          ...(dimmed ? ['invalid'] : [])
        ];

        return (
          <g key={`pose-glyph-${overlay.id}`}
             className="field-pose-overlay"
             data-pose-id={overlay.id}
             data-pose-style={overlay.style}
             data-pose-frame={overlay.frame}
             data-pose-kind={resolved.kind}
             data-pose-valid={String(resolved.valid)}
             opacity={opacity}>
            <title>{titleParts.join(' · ')}</title>
            {overlay.style === 'ghost' && (
              <g className="field-pose-glyph field-pose-ghost"
                 strokeDasharray="5 4"
                 transform={`translate(${cx} ${cy}) rotate(${rotDeg})`}>
                <rect x={-halfLenPx} y={-halfWidPx}
                      width={footprint.lengthPx} height={footprint.widthPx} rx="3"
                      fill={overlay.color + '18'} stroke={overlay.color} strokeWidth="2"/>
                <path d={`M 0 0 H ${footprint.arrowTipPx} M ${ghostBarbBasePx} ${-POSE_GHOST_ARROW_BARB_HALF_WIDTH_PX} L ${footprint.arrowTipPx} 0 L ${ghostBarbBasePx} ${POSE_GHOST_ARROW_BARB_HALF_WIDTH_PX}`}
                      fill="none" stroke={overlay.color} strokeWidth="2"/>
              </g>
            )}
            {overlay.style === 'axes' && (
              <g className="field-pose-glyph field-pose-axes"
                 transform={`translate(${cx} ${cy}) rotate(${rotDeg})`}>
                <path className="field-pose-axis-y"
                      d={`M 0 0 V ${-POSE_AXES_Y_LEN_PX}`}
                      fill="none" stroke={overlay.color} strokeOpacity="0.68"
                      strokeWidth="1.6" strokeLinecap="round"/>
                <path className="field-pose-axis-x"
                      d={`M 0 0 H ${POSE_AXES_X_LEN_PX} M ${POSE_AXES_X_LEN_PX - POSE_AXES_ARROW_LEN_PX} ${-POSE_AXES_ARROW_HALF_WIDTH_PX} L ${POSE_AXES_X_LEN_PX} 0 L ${POSE_AXES_X_LEN_PX - POSE_AXES_ARROW_LEN_PX} ${POSE_AXES_ARROW_HALF_WIDTH_PX}`}
                      fill="none" stroke={overlay.color} strokeWidth="2.2"
                      strokeLinecap="round" strokeLinejoin="round"/>
                <circle cx="0" cy="0" r={POSE_AXES_ORIGIN_RADIUS_PX}
                        fill={overlay.color} stroke="#151617" strokeWidth="1.2"/>
              </g>
            )}
            {overlay.style === 'marker' && (
              <g className="field-pose-glyph field-pose-marker"
                 transform={`translate(${cx} ${cy}) rotate(${rotDeg})`}>
                <circle cx="0" cy="0" r={POSE_MARKER_RING_RADIUS_PX}
                        fill={overlay.color + '18'} stroke={overlay.color} strokeWidth="1.6"/>
                <path className="field-pose-crosshair"
                      d={`M ${-POSE_MARKER_CROSSHAIR_OUTER_PX} 0 H ${-POSE_MARKER_CROSSHAIR_INNER_PX} M 0 ${-POSE_MARKER_CROSSHAIR_OUTER_PX} V ${-POSE_MARKER_CROSSHAIR_INNER_PX} M 0 ${POSE_MARKER_CROSSHAIR_INNER_PX} V ${POSE_MARKER_CROSSHAIR_OUTER_PX}`}
                      fill="none" stroke={overlay.color} strokeWidth="1.5" strokeLinecap="round"/>
                <path className="field-pose-heading"
                      d={`M ${POSE_MARKER_CROSSHAIR_INNER_PX} 0 H ${POSE_MARKER_HEADING_TIP_PX}`}
                      fill="none" stroke={overlay.color} strokeWidth="2.2" strokeLinecap="round"/>
                <circle cx="0" cy="0" r={POSE_MARKER_DOT_RADIUS_PX}
                        fill={overlay.color} stroke="#151617" strokeWidth="1"/>
              </g>
            )}
            <text className="field-pose-label"
                  x={cx}
                  y={cy - labelOffsetPx}
                  textAnchor="middle">
              {resolved.label}
              {zText && <tspan className="field-pose-z"> {zText}</tspan>}
            </text>
          </g>
        );
      })}
    </g>
  );
}
