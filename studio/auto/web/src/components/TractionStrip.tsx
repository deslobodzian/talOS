// THE ONE distinctive domain element:
// Shared-width, high-DPI arc-length `s (m)` Speed, Battery Voltage & 4-Wheel
// Grip Feasibility Strip positioned directly beneath the FieldCanvas.
//   - Row 1: Speed (m/s) vs. dynamic speed limit (dashed) + bus voltage (V)
//   - Rows 2-5: FL, FR, RL, RR per-wheel grip utilization
//       < 85%: calm neutral grey | 85-100%: amber | > 100%: red
//   - Bottom axis: Spatial action trigger ticks along `s`
//   - Bi-directional hover, drag, and keyboard scrubbing synced to real-time `scrubT`

import React, {useCallback, useEffect, useMemo, useRef, useState} from 'react';
import {
  clamp,
  RAD_TO_DEG,
  sampleAtArcLength,
  sampleAtTime,
} from '../field_math';
import {resolveEventMarkers} from '../path_helpers';
import type {
  EvaluateSuccessResponse,
  SpatialEventMarker,
  ThemeMode,
} from '../types';

export interface TractionStripProps {
  evaluation: EvaluateSuccessResponse | null;
  events?: readonly SpatialEventMarker[];
  hardwareCapMps?: number;
  isStale?: boolean;
  scrubS: number;
  scrubT: number;
  theme: ThemeMode;
  onScrubSChange: (s_m: number) => void;
  onSelectEvent?: (index: number) => void;
}

const LEFT_GUTTER_PX = 48;
const RIGHT_GUTTER_PX = 40;
const STRIP_HEIGHT_PX = 128;
const SPEED_TOP_PX = 8;
const SPEED_HEIGHT_PX = 40;
const GRIP_TOP_PX = 55;
const GRIP_ROW_HEIGHT_PX = 9;
const GRIP_ROW_GAP_PX = 4;
const AXIS_Y_PX = GRIP_TOP_PX + 4 * GRIP_ROW_HEIGHT_PX + 3 * GRIP_ROW_GAP_PX + 6;
const WHEEL_LABELS = ['FL', 'FR', 'RL', 'RR'] as const;
const DEFAULT_VOLT_MIN_V = 8.0;
const DEFAULT_VOLT_MAX_V = 13.0;
const VOLT_AXIS_STEP_V = 1.0;
const TARGET_TICK_SPACING_PX = 60;
const MIN_ENDPOINT_TICK_GAP_PX = 28;
const NICE_TICK_STEPS_M = [0.1, 0.2, 0.25, 0.5, 1, 2, 5, 10, 20, 50] as const;
const EVENT_DIAMOND_HIT_X_PX = 8;
const EVENT_DIAMOND_HIT_Y_PX = 14;
const MIN_PLOT_WIDTH_PX = 40;

export function finiteOrNull(value: number | undefined | null): number | null {
  return typeof value === 'number' && Number.isFinite(value) ? value : null;
}

export function formatFiniteMetric(
  value: number | undefined | null,
  decimals: number,
): string {
  const n = finiteOrNull(value);
  return n === null ? '—' : n.toFixed(decimals);
}

export function finiteMax(values: readonly number[] | undefined): number | null {
  if (!values) return null;
  let best = Number.NEGATIVE_INFINITY;
  for (const v of values) {
    if (Number.isFinite(v) && v > best) best = v;
  }
  return Number.isFinite(best) ? best : null;
}

export function computeFiniteVMax(
  samples: readonly {speed_mps: number; speed_limit_mps: number}[],
): number {
  let vMax = 1.0;
  for (const s of samples) {
    if (Number.isFinite(s.speed_mps) && s.speed_mps > vMax) {
      vMax = s.speed_mps;
    }
    if (Number.isFinite(s.speed_limit_mps) && s.speed_limit_mps > vMax) {
      vMax = s.speed_limit_mps;
    }
  }
  return Math.ceil(vMax * 2) / 2;
}

export function computeFiniteVoltageRangeV(
  samples: readonly {voltage_v: number}[],
): {minV: number; maxV: number} {
  let minV = DEFAULT_VOLT_MIN_V;
  let maxV = DEFAULT_VOLT_MAX_V;
  for (const s of samples) {
    if (!Number.isFinite(s.voltage_v)) continue;
    if (s.voltage_v > maxV) maxV = Math.ceil(s.voltage_v);
    if (s.voltage_v < minV) minV = Math.floor(s.voltage_v);
  }
  if (maxV <= minV) maxV = minV + VOLT_AXIS_STEP_V;
  return {minV, maxV};
}

export function computeArcTickStepM(totalLenM: number, plotWPx: number): number {
  if (!Number.isFinite(totalLenM) || totalLenM <= 0) return 1;
  const maxTicks = Math.max(1, Math.floor(plotWPx / TARGET_TICK_SPACING_PX));
  const rawStepM = totalLenM / maxTicks;
  for (const cand of NICE_TICK_STEPS_M) {
    if (cand >= rawStepM - 1e-9) return cand;
  }
  return Math.ceil(rawStepM / 50) * 50;
}

function formatArcTickLabel(sM: number, tickStepM: number): string {
  if (tickStepM >= 1 && Math.abs(sM - Math.round(sM)) < 1e-6) {
    return `${Math.round(sM)}m`;
  }
  return `${Number(sM.toFixed(2))}m`;
}

export const TractionStrip: React.FC<TractionStripProps> = ({
  evaluation,
  events,
  hardwareCapMps,
  isStale = false,
  scrubS,
  scrubT,
  theme,
  onScrubSChange,
  onSelectEvent,
}) => {
  const wrapRef = useRef<HTMLDivElement | null>(null);
  const canvasRef = useRef<HTMLCanvasElement | null>(null);
  const draggingRef = useRef(false);
  const [width, setWidth] = useState(760);
  const [dpr, setDpr] = useState(() =>
    typeof window !== 'undefined' ? window.devicePixelRatio || 1 : 1,
  );

  useEffect(() => {
    const el = wrapRef.current;
    if (!el || typeof ResizeObserver === 'undefined') return;
    const ro = new ResizeObserver(entries => {
      const rawW = Math.floor(entries[0]?.contentRect.width ?? 0);
      if (rawW <= 0) return;
      setWidth(prev => (prev === rawW ? prev : rawW));
    });
    ro.observe(el);
    return () => ro.disconnect();
  }, []);

  // Re-render crisply when moving the window between Retina and 1x displays.
  useEffect(() => {
    if (
      typeof window === 'undefined' ||
      typeof window.matchMedia !== 'function'
    ) {
      return;
    }
    let mql: MediaQueryList | null = null;
    const onDprChange = () => {
      listen();
    };
    const listen = () => {
      const nextDpr = window.devicePixelRatio || 1;
      setDpr(prev => (prev === nextDpr ? prev : nextDpr));
      mql = window.matchMedia(`(resolution: ${nextDpr}dppx)`);
      if (typeof mql.addEventListener === 'function') {
        mql.addEventListener('change', onDprChange, {once: true});
      }
    };
    listen();
    return () => {
      if (mql && typeof mql.removeEventListener === 'function') {
        mql.removeEventListener('change', onDprChange);
      }
    };
  }, []);

  const rawLen = finiteOrNull(evaluation?.total_length_m);
  const totalLen = rawLen !== null && rawLen > 0 ? rawLen : 0;
  const safeScrubS = finiteOrNull(scrubS) ?? 0;
  const safeScrubT = finiteOrNull(scrubT) ?? 0;
  const samples = evaluation?.samples ?? [];
  const activeSample =
    sampleAtTime(samples, safeScrubT) ?? sampleAtArcLength(samples, safeScrubS);
  const resolvedMarkers = useMemo(
    () =>
      events
        ? resolveEventMarkers(events, evaluation)
        : (evaluation?.markers ?? []).map((m, i) => ({
            specIndex: i,
            name: m.name,
            action: m.action,
            s_m: m.s_m,
            t_s: m.t_s,
            x_m: m.x_m,
            y_m: m.y_m,
          })),
    [evaluation, events],
  );

  const sToX = useCallback(
    (s_m: number, w: number) => {
      const plotW = Math.max(
        MIN_PLOT_WIDTH_PX,
        w - LEFT_GUTTER_PX - RIGHT_GUTTER_PX,
      );
      const frac = totalLen > 1e-6 ? clamp(s_m / totalLen, 0, 1) : 0;
      return LEFT_GUTTER_PX + frac * plotW;
    },
    [totalLen],
  );

  const xToS = useCallback(
    (px: number, w: number) => {
      const plotW = Math.max(
        MIN_PLOT_WIDTH_PX,
        w - LEFT_GUTTER_PX - RIGHT_GUTTER_PX,
      );
      const frac = clamp((px - LEFT_GUTTER_PX) / plotW, 0, 1);
      return frac * totalLen;
    },
    [totalLen],
  );

  const draw = useCallback(() => {
    const canvas = canvasRef.current;
    if (!canvas) return;
    const ctx = canvas.getContext('2d');
    if (!ctx) return;

    const activeDpr =
      typeof window !== 'undefined' ? window.devicePixelRatio || dpr : dpr;
    const targetW = Math.round(width * activeDpr);
    const targetH = Math.round(STRIP_HEIGHT_PX * activeDpr);
    if (canvas.width !== targetW || canvas.height !== targetH) {
      canvas.width = targetW;
      canvas.height = targetH;
    }

    ctx.save();
    ctx.scale(activeDpr, activeDpr);

    const style = getComputedStyle(document.documentElement);
    const g = (name: string) => style.getPropertyValue(name).trim();

    const bg = g('--surface');
    const border = g('--border');
    const textMuted = g('--text-muted');
    const textMain = g('--text');
    const speedActual = g('--strip-speed-actual');
    const speedLimit = g('--strip-speed-limit');
    const voltageColor = g('--strip-voltage');
    const gripCalm = g('--strip-grip-calm');
    const gripWarn = g('--strip-grip-warn');
    const gripOver = g('--strip-grip-over');
    const gripTrack = g('--strip-grip-track');
    const eventColor = g('--canvas-event');
    const scrubColor = g('--strip-scrub');
    const fontMono = g('--font-mono');

    ctx.fillStyle = bg;
    ctx.fillRect(0, 0, width, STRIP_HEIGHT_PX);

    const plotW = Math.max(
      MIN_PLOT_WIDTH_PX,
      width - LEFT_GUTTER_PX - RIGHT_GUTTER_PX,
    );
    const speedTop = SPEED_TOP_PX;
    const speedHeight = SPEED_HEIGHT_PX;
    const speedBottom = speedTop + speedHeight;
    const gripTop = GRIP_TOP_PX;
    const rowH = GRIP_ROW_HEIGHT_PX;
    const rowGap = GRIP_ROW_GAP_PX;
    const axisY = AXIS_Y_PX;

    if (samples.length < 2 || totalLen <= 1e-6) {
      ctx.font = `12px ${fontMono}`;
      ctx.fillStyle = textMuted;
      ctx.fillText('No evaluated samples', LEFT_GUTTER_PX, speedTop + 28);
      ctx.restore();
      return;
    }

    // 1. Speed vs Dynamic Limit + Bus Voltage (Row 1)
    const vMax = computeFiniteVMax(samples);
    const {minV: voltMinV, maxV: voltMaxV} = computeFiniteVoltageRangeV(samples);

    ctx.strokeStyle = border;
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(LEFT_GUTTER_PX, speedTop);
    ctx.lineTo(LEFT_GUTTER_PX + plotW, speedTop);
    ctx.moveTo(LEFT_GUTTER_PX, speedBottom);
    ctx.lineTo(LEFT_GUTTER_PX + plotW, speedBottom);
    ctx.stroke();

    ctx.font = `10px ${fontMono}`;
    ctx.fillStyle = textMuted;
    ctx.textAlign = 'right';
    ctx.fillText(`${vMax.toFixed(1)}`, LEFT_GUTTER_PX - 6, speedTop + 9);
    ctx.fillText('m/s', LEFT_GUTTER_PX - 6, speedTop + 23);
    ctx.fillText('0.0', LEFT_GUTTER_PX - 6, speedBottom);

    // Right-hand voltage axis labels (expanded dynamically above 13 V if needed)
    ctx.fillStyle = voltageColor;
    ctx.textAlign = 'left';
    ctx.fillText(
      `${voltMaxV.toFixed(0)}V`,
      LEFT_GUTTER_PX + plotW + 5,
      speedTop + 9,
    );
    ctx.fillText(
      `${voltMinV.toFixed(0)}V`,
      LEFT_GUTTER_PX + plotW + 5,
      speedBottom,
    );

    // Battery voltage curve (skip non-finite points cleanly without blanking plot)
    ctx.save();
    ctx.strokeStyle = voltageColor;
    ctx.lineWidth = 1.35;
    ctx.beginPath();
    let started = false;
    samples.forEach(s => {
      if (!Number.isFinite(s.s_m) || !Number.isFinite(s.voltage_v)) {
        started = false;
        return;
      }
      const x = sToX(s.s_m, width);
      const frac = clamp(
        (s.voltage_v - voltMinV) / (voltMaxV - voltMinV),
        0,
        1,
      );
      const y = speedBottom - frac * speedHeight;
      if (!started) {
        ctx.moveTo(x, y);
        started = true;
      } else {
        ctx.lineTo(x, y);
      }
    });
    ctx.stroke();
    ctx.restore();

    // Dynamic speed limit curve (dashed)
    ctx.save();
    ctx.strokeStyle = speedLimit;
    ctx.lineWidth = 1.25;
    ctx.setLineDash([4, 3]);
    ctx.beginPath();
    started = false;
    samples.forEach(s => {
      if (!Number.isFinite(s.s_m) || !Number.isFinite(s.speed_limit_mps)) {
        started = false;
        return;
      }
      const x = sToX(s.s_m, width);
      const y =
        speedBottom - (clamp(s.speed_limit_mps, 0, vMax) / vMax) * speedHeight;
      if (!started) {
        ctx.moveTo(x, y);
        started = true;
      } else {
        ctx.lineTo(x, y);
      }
    });
    ctx.stroke();
    ctx.restore();

    // Actual speed curve
    ctx.strokeStyle = speedActual;
    ctx.lineWidth = 2;
    ctx.beginPath();
    started = false;
    samples.forEach(s => {
      if (!Number.isFinite(s.s_m) || !Number.isFinite(s.speed_mps)) {
        started = false;
        return;
      }
      const x = sToX(s.s_m, width);
      const y =
        speedBottom - (clamp(s.speed_mps, 0, vMax) / vMax) * speedHeight;
      if (!started) {
        ctx.moveTo(x, y);
        started = true;
      } else {
        ctx.lineTo(x, y);
      }
    });
    ctx.stroke();

    // 2. Four per-wheel grip rows: FL, FR, RL, RR
    for (let w = 0; w < 4; w++) {
      const ry = gripTop + w * (rowH + rowGap);
      ctx.fillStyle = gripTrack;
      ctx.fillRect(LEFT_GUTTER_PX, ry, plotW, rowH);

      ctx.font = `10px ${fontMono}`;
      ctx.fillStyle = textMuted;
      ctx.textAlign = 'right';
      ctx.fillText(WHEEL_LABELS[w], LEFT_GUTTER_PX - 6, ry + rowH - 1);

      for (let i = 0; i < samples.length - 1; i++) {
        const s0 = samples[i];
        const s1 = samples[i + 1];
        if (!Number.isFinite(s0.s_m) || !Number.isFinite(s1.s_m)) continue;
        const g0 = finiteOrNull(s0.wheel_grip?.[w]);
        const g1 = finiteOrNull(s1.wheel_grip?.[w]);
        if (g0 === null && g1 === null) continue;
        const x0 = sToX(s0.s_m, width);
        const x1 = sToX(s1.s_m, width);
        const segW = Math.max(1, x1 - x0 + 0.5);
        const grip = Math.max(g0 ?? 0, g1 ?? 0);
        if (grip < 0.05) continue;
        ctx.fillStyle =
          grip > 1.0 ? gripOver : grip >= 0.85 ? gripWarn : gripCalm;
        const barH = Math.max(3, Math.round(clamp(grip, 0.15, 1.0) * rowH));
        ctx.fillRect(x0, ry + (rowH - barH), segW, barH);
      }
    }

    // 3. Arc-length axis + dynamically spaced ticks + action trigger diamonds
    ctx.strokeStyle = border;
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(LEFT_GUTTER_PX, axisY);
    ctx.lineTo(LEFT_GUTTER_PX + plotW, axisY);
    ctx.stroke();

    const tickStep = computeArcTickStepM(totalLen, plotW);
    ctx.font = `10px ${fontMono}`;
    ctx.fillStyle = textMuted;
    ctx.textAlign = 'center';
    let lastTickX = -Infinity;
    const tickCount = Math.floor(totalLen / tickStep + 1e-6);
    for (let k = 0; k <= tickCount; k++) {
      const s = k * tickStep;
      const x = sToX(s, width);
      ctx.beginPath();
      ctx.moveTo(x, axisY);
      ctx.lineTo(x, axisY + 3);
      ctx.stroke();
      ctx.fillText(formatArcTickLabel(s, tickStep), x, axisY + 15);
      lastTickX = x;
    }
    const endX = sToX(totalLen, width);
    if (endX - lastTickX >= MIN_ENDPOINT_TICK_GAP_PX) {
      ctx.beginPath();
      ctx.moveTo(endX, axisY);
      ctx.lineTo(endX, axisY + 3);
      ctx.stroke();
      ctx.fillText(formatArcTickLabel(totalLen, tickStep), endX, axisY + 15);
    }

    resolvedMarkers.forEach(m => {
      const x = sToX(m.s_m, width);
      ctx.strokeStyle = eventColor;
      ctx.fillStyle = eventColor;
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      ctx.moveTo(x, speedTop);
      ctx.lineTo(x, axisY);
      ctx.stroke();
      ctx.beginPath();
      ctx.moveTo(x, axisY - 4);
      ctx.lineTo(x + 4, axisY);
      ctx.lineTo(x, axisY + 4);
      ctx.lineTo(x - 4, axisY);
      ctx.closePath();
      ctx.fill();
    });

    // 4. Active scrub cursor
    const scrubX = sToX(safeScrubS, width);
    ctx.strokeStyle = scrubColor;
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.moveTo(scrubX, speedTop - 4);
    ctx.lineTo(scrubX, axisY + 4);
    ctx.stroke();
    ctx.fillStyle = textMain;
    ctx.beginPath();
    ctx.moveTo(scrubX - 4, speedTop - 4);
    ctx.lineTo(scrubX + 4, speedTop - 4);
    ctx.lineTo(scrubX, speedTop + 2);
    ctx.closePath();
    ctx.fill();

    ctx.restore();
  }, [dpr, resolvedMarkers, safeScrubS, samples, sToX, theme, totalLen, width]);

  useEffect(() => {
    const id = requestAnimationFrame(draw);
    return () => cancelAnimationFrame(id);
  }, [draw]);

  const scrubFromClientX = (clientX: number, target: HTMLCanvasElement) => {
    const rect = target.getBoundingClientRect();
    const effectiveWidth = rect.width > 0 ? rect.width : width;
    onScrubSChange(xToS(clientX - rect.left, effectiveWidth));
  };

  const handlePointerDown = (e: React.PointerEvent<HTMLCanvasElement>) => {
    if (e.button !== 0) return;
    draggingRef.current = true;
    e.currentTarget.setPointerCapture(e.pointerId);
    const rect = e.currentTarget.getBoundingClientRect();
    const effectiveWidth = rect.width > 0 ? rect.width : width;
    const px = e.clientX - rect.left;
    const py = e.clientY - rect.top;
    onScrubSChange(xToS(px, effectiveWidth));

    if (
      onSelectEvent &&
      resolvedMarkers.length > 0 &&
      Math.abs(py - AXIS_Y_PX) <= EVENT_DIAMOND_HIT_Y_PX
    ) {
      for (const m of resolvedMarkers) {
        const mx = sToX(m.s_m, effectiveWidth);
        if (Math.abs(px - mx) <= EVENT_DIAMOND_HIT_X_PX) {
          onSelectEvent(m.specIndex);
          break;
        }
      }
    }
  };

  const handlePointerMove = (e: React.PointerEvent<HTMLCanvasElement>) => {
    if (!draggingRef.current) return;
    if (e.pointerType === 'mouse' && e.buttons === 0) {
      draggingRef.current = false;
      return;
    }
    scrubFromClientX(e.clientX, e.currentTarget);
  };

  const handleKeyDown = (e: React.KeyboardEvent<HTMLCanvasElement>) => {
    if (totalLen <= 0) return;
    const step = e.shiftKey ? 0.5 : 0.1;
    if (e.key === 'ArrowRight') {
      e.preventDefault();
      onScrubSChange(clamp(safeScrubS + step, 0, totalLen));
    } else if (e.key === 'ArrowLeft') {
      e.preventDefault();
      onScrubSChange(clamp(safeScrubS - step, 0, totalLen));
    } else if (e.key === 'Home') {
      e.preventDefault();
      onScrubSChange(0);
    } else if (e.key === 'End') {
      e.preventDefault();
      onScrubSChange(totalLen);
    }
  };

  const peakGripRaw = activeSample ? finiteMax(activeSample.wheel_grip) : null;
  const peakGripPct = peakGripRaw !== null ? Math.round(peakGripRaw * 100) : null;
  const gripTone =
    peakGripPct !== null && peakGripPct > 100
      ? 'error'
      : peakGripPct !== null && peakGripPct >= 85
        ? 'warn'
        : 'neutral';
  const samplePeakWheelMps =
    finiteMax(activeSample?.module_speeds_mps) ??
    finiteOrNull(evaluation?.peak_module_speed_mps);
  const hwCapMps =
    evaluation?.hardware_max_module_speed_mps !== undefined &&
    Number.isFinite(evaluation.hardware_max_module_speed_mps) &&
    evaluation.hardware_max_module_speed_mps > 0
      ? evaluation.hardware_max_module_speed_mps
      : hardwareCapMps !== undefined &&
          Number.isFinite(hardwareCapMps) &&
          hardwareCapMps > 0
        ? hardwareCapMps
        : null;
  const wheelNearCap =
    samplePeakWheelMps !== null &&
    hwCapMps !== null &&
    samplePeakWheelMps >= hwCapMps - 0.05;

  return (
    <section
      className="traction-strip"
      data-stale={isStale || undefined}
      aria-label="Speed, voltage, and four-wheel grip feasibility strip"
      data-testid="traction-strip"
    >
      <div className="strip-header">
        <div className="strip-row strip-row-primary">
          <div className="strip-title-group">
            <span className="section-title">Speed &amp; Grip</span>
            {isStale && (
              <span
                className="status-tag strip-tag"
                data-tone="warn"
                data-testid="strip-stale-badge"
              >
                Stale
              </span>
            )}
          </div>
          <div className="strip-readouts" data-testid="strip-readouts">
            <span title="Elapsed path time at scrub cursor">
              t = {formatFiniteMetric(safeScrubT, 2)} s
            </span>
            <span title="Arc length along path at scrub cursor">
              s = {formatFiniteMetric(safeScrubS, 2)} m
            </span>
            {activeSample && (
              <>
                <span title="Actual speed vs dynamic speed limit">
                  v = {formatFiniteMetric(activeSample.speed_mps, 2)} /{' '}
                  {formatFiniteMetric(activeSample.speed_limit_mps, 2)} m/s
                </span>
                <span title="Longitudinal acceleration">
                  a = {formatFiniteMetric(activeSample.accel_mps2, 2)} m/s²
                </span>
                <span title="Robot angular velocity">
                  ω = {formatFiniteMetric(activeSample.omega_radps, 2)} rad/s
                </span>
                <span title="Robot heading angle">
                  hdg ={' '}
                  {finiteOrNull(activeSample.heading_rad) !== null
                    ? `${(activeSample.heading_rad * RAD_TO_DEG).toFixed(1)}°`
                    : '—'}
                </span>
              </>
            )}
          </div>
        </div>

        {activeSample && (
          <div className="strip-row strip-row-secondary">
            <div className="strip-secondary-metrics mono">
              <span
                className="status-tag strip-tag"
                data-tone={gripTone}
                title="Peak wheel grip at scrubbed point (FL/FR/RL/RR)"
              >
                Grip {peakGripPct !== null ? `${peakGripPct}%` : '—'} (
                {activeSample.wheel_grip
                  .map(g =>
                    Number.isFinite(g) ? `${Math.round(g * 100)}` : '—',
                  )
                  .join('/')}
                %)
              </span>
              {activeSample.module_angles_rad && (
                <span
                  title="Robot-frame swerve module steering angles (FL / FR / RL / RR)"
                  data-testid="strip-module-angles"
                >
                  steer{' '}
                  {activeSample.module_angles_rad
                    .map(a =>
                      Number.isFinite(a)
                        ? `${Math.round(a * RAD_TO_DEG)}°`
                        : '—',
                    )
                    .join('/')}
                </span>
              )}
              {samplePeakWheelMps !== null && (
                <span
                  className={wheelNearCap ? 'strip-metric-warn' : undefined}
                  title="Peak swerve module wheel speed vs. robot hardware ceiling"
                  data-testid="strip-peak-wheel"
                >
                  peak wheel {samplePeakWheelMps.toFixed(2)}
                  {hwCapMps !== null ? ` / ${hwCapMps.toFixed(2)}` : ''} m/s
                </span>
              )}
            </div>
            <span
              className="strip-voltage-readout mono"
              title="Predicted sagged battery bus voltage"
            >
              {formatFiniteMetric(activeSample.voltage_v, 1)} V
            </span>
          </div>
        )}
      </div>

      <div className="strip-canvas-wrap" ref={wrapRef}>
        <canvas
          ref={canvasRef}
          className="strip-canvas"
          tabIndex={0}
          role="slider"
          aria-label="Scrub path arc length in meters"
          aria-valuemin={0}
          aria-valuemax={Number(totalLen.toFixed(2))}
          aria-valuenow={Number(safeScrubS.toFixed(2))}
          onPointerDown={handlePointerDown}
          onPointerMove={handlePointerMove}
          onPointerUp={() => {
            draggingRef.current = false;
          }}
          onPointerCancel={() => {
            draggingRef.current = false;
          }}
          onLostPointerCapture={() => {
            draggingRef.current = false;
          }}
          onKeyDown={handleKeyDown}
          data-testid="traction-strip-canvas"
        />
      </div>
    </section>
  );
};
