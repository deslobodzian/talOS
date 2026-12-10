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
const STRIP_HEIGHT_PX = 124;
const WHEEL_LABELS = ['FL', 'FR', 'RL', 'RR'] as const;
const VOLT_MIN_V = 8.0;
const VOLT_MAX_V = 13.0;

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

  useEffect(() => {
    const el = wrapRef.current;
    if (!el || typeof ResizeObserver === 'undefined') return;
    const ro = new ResizeObserver(entries => {
      const w = Math.max(240, Math.floor(entries[0]?.contentRect.width ?? 760));
      setWidth(prev => (prev === w ? prev : w));
    });
    ro.observe(el);
    return () => ro.disconnect();
  }, []);

  const totalLen = evaluation?.total_length_m ?? 0;
  const samples = evaluation?.samples ?? [];
  const activeSample =
    sampleAtTime(samples, scrubT) ?? sampleAtArcLength(samples, scrubS);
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
      const plotW = Math.max(40, w - LEFT_GUTTER_PX - RIGHT_GUTTER_PX);
      const frac = totalLen > 1e-6 ? clamp(s_m / totalLen, 0, 1) : 0;
      return LEFT_GUTTER_PX + frac * plotW;
    },
    [totalLen],
  );

  const xToS = useCallback(
    (px: number, w: number) => {
      const plotW = Math.max(40, w - LEFT_GUTTER_PX - RIGHT_GUTTER_PX);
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

    const dpr = window.devicePixelRatio || 1;
    const targetW = Math.round(width * dpr);
    const targetH = Math.round(STRIP_HEIGHT_PX * dpr);
    if (canvas.width !== targetW || canvas.height !== targetH) {
      canvas.width = targetW;
      canvas.height = targetH;
    }

    ctx.save();
    ctx.scale(dpr, dpr);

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

    const plotW = Math.max(40, width - LEFT_GUTTER_PX - RIGHT_GUTTER_PX);
    const speedTop = 8;
    const speedHeight = 42;
    const speedBottom = speedTop + speedHeight;
    const gripTop = 56;
    const rowH = 9;
    const rowGap = 2.5;
    const axisY = gripTop + 4 * (rowH + rowGap) + 3;

    if (samples.length < 2 || totalLen <= 1e-6) {
      ctx.font = `12px ${fontMono}`;
      ctx.fillStyle = textMuted;
      ctx.fillText('No evaluated samples', LEFT_GUTTER_PX, speedTop + 28);
      ctx.restore();
      return;
    }

    // 1. Speed vs Dynamic Limit + Bus Voltage (Row 1)
    let vMax = 1.0;
    for (const s of samples) {
      vMax = Math.max(vMax, s.speed_mps, s.speed_limit_mps);
    }
    vMax = Math.ceil(vMax * 2) / 2;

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

    // Right-hand voltage axis labels
    ctx.fillStyle = voltageColor;
    ctx.textAlign = 'left';
    ctx.fillText(
      `${VOLT_MAX_V.toFixed(0)}V`,
      LEFT_GUTTER_PX + plotW + 5,
      speedTop + 9,
    );
    ctx.fillText(
      `${VOLT_MIN_V.toFixed(0)}V`,
      LEFT_GUTTER_PX + plotW + 5,
      speedBottom,
    );

    // Battery voltage curve
    ctx.save();
    ctx.strokeStyle = voltageColor;
    ctx.lineWidth = 1.35;
    ctx.beginPath();
    samples.forEach((s, i) => {
      const x = sToX(s.s_m, width);
      const frac = clamp(
        (s.voltage_v - VOLT_MIN_V) / (VOLT_MAX_V - VOLT_MIN_V),
        0,
        1,
      );
      const y = speedBottom - frac * speedHeight;
      if (i === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    });
    ctx.stroke();
    ctx.restore();

    // Dynamic speed limit curve (dashed)
    ctx.save();
    ctx.strokeStyle = speedLimit;
    ctx.lineWidth = 1.25;
    ctx.setLineDash([4, 3]);
    ctx.beginPath();
    samples.forEach((s, i) => {
      const x = sToX(s.s_m, width);
      const y =
        speedBottom - (clamp(s.speed_limit_mps, 0, vMax) / vMax) * speedHeight;
      if (i === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    });
    ctx.stroke();
    ctx.restore();

    // Actual speed curve
    ctx.strokeStyle = speedActual;
    ctx.lineWidth = 2;
    ctx.beginPath();
    samples.forEach((s, i) => {
      const x = sToX(s.s_m, width);
      const y =
        speedBottom - (clamp(s.speed_mps, 0, vMax) / vMax) * speedHeight;
      if (i === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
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
        const x0 = sToX(s0.s_m, width);
        const x1 = sToX(s1.s_m, width);
        const segW = Math.max(1, x1 - x0 + 0.5);
        const grip = Math.max(s0.wheel_grip[w], s1.wheel_grip[w]);
        if (grip < 0.05) continue;
        ctx.fillStyle =
          grip > 1.0 ? gripOver : grip >= 0.85 ? gripWarn : gripCalm;
        const barH = Math.max(3, Math.round(clamp(grip, 0.15, 1.0) * rowH));
        ctx.fillRect(x0, ry + (rowH - barH), segW, barH);
      }
    }

    // 3. Arc-length axis + action trigger ticks
    ctx.strokeStyle = border;
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(LEFT_GUTTER_PX, axisY);
    ctx.lineTo(LEFT_GUTTER_PX + plotW, axisY);
    ctx.stroke();

    const tickStep = totalLen > 12 ? 2 : 1;
    ctx.font = `10px ${fontMono}`;
    ctx.fillStyle = textMuted;
    ctx.textAlign = 'center';
    for (let s = 0; s <= totalLen + 1e-6; s += tickStep) {
      const x = sToX(s, width);
      ctx.beginPath();
      ctx.moveTo(x, axisY);
      ctx.lineTo(x, axisY + 3);
      ctx.stroke();
      ctx.fillText(`${s.toFixed(0)}m`, x, axisY + 13);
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
      ctx.moveTo(x, axisY - 5);
      ctx.lineTo(x + 4, axisY);
      ctx.lineTo(x, axisY + 5);
      ctx.lineTo(x - 4, axisY);
      ctx.closePath();
      ctx.fill();
    });

    // 4. Active scrub cursor
    const scrubX = sToX(scrubS, width);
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
  }, [resolvedMarkers, samples, scrubS, sToX, theme, totalLen, width]);

  useEffect(() => {
    const id = requestAnimationFrame(draw);
    return () => cancelAnimationFrame(id);
  }, [draw]);

  const scrubFromClientX = (clientX: number, target: HTMLCanvasElement) => {
    const rect = target.getBoundingClientRect();
    onScrubSChange(xToS(clientX - rect.left, width));
  };

  const handlePointerDown = (e: React.PointerEvent<HTMLCanvasElement>) => {
    draggingRef.current = true;
    e.currentTarget.setPointerCapture(e.pointerId);
    const rect = e.currentTarget.getBoundingClientRect();
    const px = e.clientX - rect.left;
    onScrubSChange(xToS(px, width));

    if (onSelectEvent && resolvedMarkers.length > 0) {
      for (const m of resolvedMarkers) {
        const mx = sToX(m.s_m, width);
        if (Math.abs(px - mx) <= 8) {
          onSelectEvent(m.specIndex);
          break;
        }
      }
    }
  };

  const handlePointerMove = (e: React.PointerEvent<HTMLCanvasElement>) => {
    if (draggingRef.current || e.buttons === 1) {
      scrubFromClientX(e.clientX, e.currentTarget);
    }
  };

  const handleKeyDown = (e: React.KeyboardEvent<HTMLCanvasElement>) => {
    if (totalLen <= 0) return;
    const step = e.shiftKey ? 0.5 : 0.1;
    if (e.key === 'ArrowRight') {
      e.preventDefault();
      onScrubSChange(clamp(scrubS + step, 0, totalLen));
    } else if (e.key === 'ArrowLeft') {
      e.preventDefault();
      onScrubSChange(clamp(scrubS - step, 0, totalLen));
    } else if (e.key === 'Home') {
      e.preventDefault();
      onScrubSChange(0);
    } else if (e.key === 'End') {
      e.preventDefault();
      onScrubSChange(totalLen);
    }
  };

  const peakGripPct = activeSample
    ? Math.round(Math.max(...activeSample.wheel_grip) * 100)
    : 0;
  const gripTone =
    peakGripPct > 100 ? 'error' : peakGripPct >= 85 ? 'warn' : 'neutral';
  const samplePeakWheelMps = activeSample?.module_speeds_mps
    ? Math.max(...activeSample.module_speeds_mps)
    : evaluation?.peak_module_speed_mps ?? null;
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
            <span>t = {scrubT.toFixed(2)} s</span>
            <span>s = {scrubS.toFixed(2)} m</span>
            {activeSample && (
              <>
                <span>
                  v = {activeSample.speed_mps.toFixed(2)} /{' '}
                  {activeSample.speed_limit_mps.toFixed(2)} m/s
                </span>
                <span>a = {activeSample.accel_mps2.toFixed(2)} m/s²</span>
                <span>ω = {activeSample.omega_radps.toFixed(2)} rad/s</span>
                <span>
                  hdg = {(activeSample.heading_rad * RAD_TO_DEG).toFixed(1)}°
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
                Grip {peakGripPct}% (
                {activeSample.wheel_grip
                  .map(g => `${Math.round(g * 100)}`)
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
                    .map(a => `${Math.round(a * RAD_TO_DEG)}°`)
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
              {activeSample.voltage_v.toFixed(1)} V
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
          aria-valuenow={Number(scrubS.toFixed(2))}
          onPointerDown={handlePointerDown}
          onPointerMove={handlePointerMove}
          onPointerUp={() => {
            draggingRef.current = false;
          }}
          onPointerCancel={() => {
            draggingRef.current = false;
          }}
          onKeyDown={handleKeyDown}
          data-testid="traction-strip-canvas"
        />
      </div>
    </section>
  );
};
