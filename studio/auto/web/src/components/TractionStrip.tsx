// THE ONE distinctive domain element:
// Shared-width, high-DPI arc-length `s (m)` Speed & 4-Wheel Grip Feasibility
// Strip positioned directly beneath the FieldCanvas.
//   - Row 1: Speed (m/s) vs. dynamic speed limit curve
//   - Rows 2-5: FL, FR, RL, RR per-wheel grip utilization
//       < 85%: calm neutral grey
//       85-100%: amber
//       > 100%: red
//   - Bottom axis: Spatial action trigger ticks along `s`
//   - Bi-directional hover, drag, and keyboard scrubbing synced to the ghost

import React, {useCallback, useEffect, useRef, useState} from 'react';
import {clamp, sampleAtArcLength} from '../field_math';
import type {EvaluateSuccessResponse, ThemeMode} from '../types';

export interface TractionStripProps {
  evaluation: EvaluateSuccessResponse | null;
  scrubS: number;
  theme: ThemeMode;
  onScrubChange: (s_m: number) => void;
  onSelectEvent?: (index: number) => void;
}

const LEFT_GUTTER = 48;
const RIGHT_GUTTER = 16;
const WHEEL_LABELS = ['FL', 'FR', 'RL', 'RR'] as const;

export const TractionStrip: React.FC<TractionStripProps> = ({
  evaluation,
  scrubS,
  theme,
  onScrubChange,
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
  const activeSample = sampleAtArcLength(samples, scrubS);

  const sToX = useCallback(
    (s_m: number, w: number) => {
      const plotW = Math.max(40, w - LEFT_GUTTER - RIGHT_GUTTER);
      const frac = totalLen > 1e-6 ? clamp(s_m / totalLen, 0, 1) : 0;
      return LEFT_GUTTER + frac * plotW;
    },
    [totalLen],
  );

  const xToS = useCallback(
    (px: number, w: number) => {
      const plotW = Math.max(40, w - LEFT_GUTTER - RIGHT_GUTTER);
      const frac = clamp((px - LEFT_GUTTER) / plotW, 0, 1);
      return frac * totalLen;
    },
    [totalLen],
  );

  const draw = useCallback(() => {
    const canvas = canvasRef.current;
    if (!canvas) return;
    const ctx = canvas.getContext('2d');
    if (!ctx) return;

    const height = 148;
    const dpr = window.devicePixelRatio || 1;
    const targetW = Math.round(width * dpr);
    const targetH = Math.round(height * dpr);
    if (canvas.width !== targetW || canvas.height !== targetH) {
      canvas.width = targetW;
      canvas.height = targetH;
    }

    ctx.save();
    ctx.scale(dpr, dpr);

    const style = getComputedStyle(document.documentElement);
    const g = (name: string, fallback: string) =>
      style.getPropertyValue(name).trim() || fallback;

    const bg = g('--surface', '#ffffff');
    const border = g('--border', '#c5ced9');
    const textMuted = g('--text-muted', '#505e70');
    const textMain = g('--text', '#131820');
    const speedActual = g('--strip-speed-actual', '#1456b8');
    const speedLimit = g('--strip-speed-limit', '#68778a');
    const gripCalm = g('--strip-grip-calm', '#9aa6b5');
    const gripWarn = g('--strip-grip-warn', '#c47400');
    const gripOver = g('--strip-grip-over', '#c2252b');
    const gripTrack = g('--strip-grip-track', '#e6ebf1');
    const eventColor = g('--canvas-event', '#0f6e3d');
    const scrubColor = g('--strip-scrub', '#131820');
    const fontMono = g('--font-mono', 'ui-monospace, monospace');

    ctx.fillStyle = bg;
    ctx.fillRect(0, 0, width, height);

    const plotW = Math.max(40, width - LEFT_GUTTER - RIGHT_GUTTER);
    const speedTop = 10;
    const speedHeight = 48;
    const speedBottom = speedTop + speedHeight;
    const gripTop = 66;
    const rowH = 11;
    const rowGap = 3;
    const axisY = gripTop + 4 * (rowH + rowGap) + 4;

    if (samples.length < 2 || totalLen <= 1e-6) {
      ctx.font = `12px ${fontMono}`;
      ctx.fillStyle = textMuted;
      ctx.fillText('No evaluated samples', LEFT_GUTTER, speedTop + 28);
      ctx.restore();
      return;
    }

    // 1. Speed vs Dynamic Limit plot (Row 1)
    let vMax = 1.0;
    for (const s of samples) {
      vMax = Math.max(vMax, s.speed_mps, s.speed_limit_mps);
    }
    vMax = Math.ceil(vMax * 2) / 2;

    ctx.strokeStyle = border;
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(LEFT_GUTTER, speedTop);
    ctx.lineTo(LEFT_GUTTER + plotW, speedTop);
    ctx.moveTo(LEFT_GUTTER, speedBottom);
    ctx.lineTo(LEFT_GUTTER + plotW, speedBottom);
    ctx.stroke();

    ctx.font = `10px ${fontMono}`;
    ctx.fillStyle = textMuted;
    ctx.textAlign = 'right';
    ctx.fillText(`${vMax.toFixed(1)}`, LEFT_GUTTER - 6, speedTop + 9);
    ctx.fillText('m/s', LEFT_GUTTER - 6, speedTop + 26);
    ctx.fillText('0.0', LEFT_GUTTER - 6, speedBottom);

    // Dynamic speed limit curve (dashed)
    ctx.save();
    ctx.strokeStyle = speedLimit;
    ctx.lineWidth = 1.25;
    ctx.setLineDash([4, 3]);
    ctx.beginPath();
    samples.forEach((s, i) => {
      const x = sToX(s.s_m, width);
      const y = speedBottom - (clamp(s.speed_limit_mps, 0, vMax) / vMax) * speedHeight;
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
      const y = speedBottom - (clamp(s.speed_mps, 0, vMax) / vMax) * speedHeight;
      if (i === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    });
    ctx.stroke();

    // 2. Four per-wheel grip rows: FL, FR, RL, RR
    for (let w = 0; w < 4; w++) {
      const ry = gripTop + w * (rowH + rowGap);
      ctx.fillStyle = gripTrack;
      ctx.fillRect(LEFT_GUTTER, ry, plotW, rowH);

      ctx.font = `10px ${fontMono}`;
      ctx.fillStyle = textMuted;
      ctx.textAlign = 'right';
      ctx.fillText(WHEEL_LABELS[w], LEFT_GUTTER - 6, ry + rowH - 2);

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
    ctx.moveTo(LEFT_GUTTER, axisY);
    ctx.lineTo(LEFT_GUTTER + plotW, axisY);
    ctx.stroke();

    const tickStep = totalLen > 12 ? 2 : 1;
    ctx.font = `10px ${fontMono}`;
    ctx.fillStyle = textMuted;
    ctx.textAlign = 'center';
    for (let s = 0; s <= totalLen + 1e-6; s += tickStep) {
      const x = sToX(s, width);
      ctx.beginPath();
      ctx.moveTo(x, axisY);
      ctx.lineTo(x, axisY + 4);
      ctx.stroke();
      ctx.fillText(`${s.toFixed(0)}m`, x, axisY + 15);
    }

    // Action trigger markers along `s`
    const markers = evaluation?.markers ?? [];
    markers.forEach(m => {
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
  }, [evaluation?.markers, samples, scrubS, sToX, theme, totalLen, width]);

  useEffect(() => {
    const id = requestAnimationFrame(draw);
    return () => cancelAnimationFrame(id);
  }, [draw]);

  const scrubFromClientX = (clientX: number, target: HTMLCanvasElement) => {
    const rect = target.getBoundingClientRect();
    const px = clientX - rect.left;
    onScrubChange(xToS(px, width));
  };

  const handlePointerDown = (e: React.PointerEvent<HTMLCanvasElement>) => {
    draggingRef.current = true;
    e.currentTarget.setPointerCapture(e.pointerId);
    const rect = e.currentTarget.getBoundingClientRect();
    const px = e.clientX - rect.left;
    const s = xToS(px, width);
    onScrubChange(s);

    // Clicking directly on an event tick selects that event in the inspector.
    if (onSelectEvent && evaluation?.markers) {
      for (let i = 0; i < evaluation.markers.length; i++) {
        const mx = sToX(evaluation.markers[i].s_m, width);
        if (Math.abs(px - mx) <= 8) {
          onSelectEvent(i);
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

  const handlePointerUp = () => {
    draggingRef.current = false;
  };

  const handleKeyDown = (e: React.KeyboardEvent<HTMLCanvasElement>) => {
    if (totalLen <= 0) return;
    const step = e.shiftKey ? 0.5 : 0.1;
    if (e.key === 'ArrowRight') {
      e.preventDefault();
      onScrubChange(clamp(scrubS + step, 0, totalLen));
    } else if (e.key === 'ArrowLeft') {
      e.preventDefault();
      onScrubChange(clamp(scrubS - step, 0, totalLen));
    } else if (e.key === 'Home') {
      e.preventDefault();
      onScrubChange(0);
    } else if (e.key === 'End') {
      e.preventDefault();
      onScrubChange(totalLen);
    }
  };

  const peakGripPct = activeSample
    ? Math.round(Math.max(...activeSample.wheel_grip) * 100)
    : 0;
  const gripTone =
    peakGripPct > 100 ? 'error' : peakGripPct >= 85 ? 'warn' : 'neutral';

  return (
    <section
      className="traction-strip"
      aria-label="Speed and four-wheel grip feasibility strip"
      data-testid="traction-strip"
    >
      <div className="strip-header">
        <span className="section-title">Speed &amp; Wheel Grip vs. s (m)</span>
        <div className="strip-readouts" data-testid="strip-readouts">
          <span>s = {scrubS.toFixed(2)} m</span>
          {activeSample && (
            <>
              <span>
                v = {activeSample.speed_mps.toFixed(2)} /{' '}
                {activeSample.speed_limit_mps.toFixed(2)} m/s
              </span>
              <span
                className="status-tag"
                data-tone={gripTone}
                title="Peak wheel grip at scrubbed arc length"
              >
                Grip {peakGripPct}% (
                {activeSample.wheel_grip
                  .map(g => `${Math.round(g * 100)}`)
                  .join('/')}
                %)
              </span>
              <span>{activeSample.voltage_v.toFixed(1)} V</span>
            </>
          )}
        </div>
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
          onPointerUp={handlePointerUp}
          onPointerCancel={handlePointerUp}
          onKeyDown={handleKeyDown}
          data-testid="traction-strip-canvas"
        />
      </div>
    </section>
  );
};
