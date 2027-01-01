// The footer timeline: playback controls, a scrub track that draws Driver
// Station mode bands and severity-colored event ticks, human-readable elapsed
// time and 20 ms default stepping, expandable exact-nanosecond seek/step
// controls, and separated log import/export + stream diagnostics.
//
// Tickets #1 & #9 (REQ-OPS-23, REQ-SAFE-35). All transport goes through
// useActions() and shared source/connection state from useSourceState().

import {useEffect, useRef, useState} from 'react';

import {
  useActions,
  useEvents,
  useModeBands,
  usePlayback,
  useSourceState,
  type SourceState
} from '../data/hooks';
import type {Bounds, Mode} from '../data/types';
import {integer, timestamp} from '../ui/formatters';
import './timeline.css';

export const DEFAULT_STEP_NS = '20000000';

export const STEP_PRESETS: readonly {ns: string; label: string}[] = [
  {ns: '1000000', label: '1 ms'},
  {ns: '5000000', label: '5 ms'},
  {ns: '10000000', label: '10 ms'},
  {ns: '20000000', label: '20 ms'},
  {ns: '50000000', label: '50 ms'},
  {ns: '100000000', label: '100 ms'},
  {ns: '500000000', label: '500 ms'},
  {ns: '1000000000', label: '1 s'}
];

export type SeekBasis = 'elapsed' | 'source';

export type SeekValidation =
  | {ok: true; target_ns: string}
  | {ok: false; error: string};

export type TransportShortcutActions = {
  setMode(mode: Mode): void;
  live(): void;
  step(dt_ns: string): void;
  seek(timestamp_ns: string): void;
};

const UINT64_MAX = 18446744073709551615n;

export function isValidStepNs(value: string): boolean {
  return /^[1-9]\d{0,17}$/.test(value);
}

// Human-readable elapsed time or duration using pure BigInt arithmetic:
// `m:ss.mmm` below one hour, `h:mm:ss.mmm` at or above one hour.
export function formatElapsedTime(ns: bigint): string {
  const sign = ns < 0n ? '-' : '';
  const abs = ns < 0n ? -ns : ns;
  const totalMs = abs / 1_000_000n;
  const ms = totalMs % 1000n;
  const totalSeconds = totalMs / 1000n;
  const seconds = totalSeconds % 60n;
  const totalMinutes = totalSeconds / 60n;
  const minutes = totalMinutes % 60n;
  const hours = totalMinutes / 60n;
  const msStr = String(ms).padStart(3, '0');
  const secStr = String(seconds).padStart(2, '0');
  if (hours > 0n) {
    return `${sign}${hours}:${String(minutes).padStart(2, '0')}:${secStr}.${msStr}`;
  }
  return `${sign}${minutes}:${secStr}.${msStr}`;
}

function formatScaledUnit(ns: bigint, divisor: bigint, unit: string): string {
  if (ns % divisor === 0n) return `${ns / divisor} ${unit}`;
  const scaled = Number(ns) / Number(divisor);
  return `${scaled.toFixed(3).replace(/\.?0+$/, '')} ${unit}`;
}

export function formatStepLabel(stepNs: string): string {
  if (!isValidStepNs(stepNs)) return 'Invalid step';
  const preset = STEP_PRESETS.find(p => p.ns === stepNs);
  if (preset) return preset.label;
  const ns = BigInt(stepNs);
  if (ns < 1_000n) return `${integer(stepNs)} ns`;
  if (ns < 1_000_000n) return formatScaledUnit(ns, 1_000n, 'µs');
  if (ns < 1_000_000_000n) return formatScaledUnit(ns, 1_000_000n, 'ms');
  return formatScaledUnit(ns, 1_000_000_000n, 's');
}

function parseFractionToNs(frac: string | undefined, digitsForUnit: number): bigint | null {
  if (!frac) return 0n;
  if (frac.length > digitsForUnit || !/^\d+$/.test(frac)) return null;
  return BigInt(frac.padEnd(digitsForUnit, '0'));
}

// Parses human-readable elapsed time into exact non-negative nanoseconds:
//   - `250 ms` or `12.5 ms`
//   - `2.5` or `2.5 s`
//   - `m:ss` or `m:ss.mmm` (up to 9 fractional digits)
//   - `h:mm:ss` or `h:mm:ss.mmm` (up to 9 fractional digits)
export function parseElapsedToNs(raw: string): bigint | null {
  const text = raw.trim();
  if (!text || text.startsWith('-')) return null;

  const msMatch = /^(\d+)(?:\.(\d+))?\s*ms$/i.exec(text);
  if (msMatch) {
    const fracNs = parseFractionToNs(msMatch[2], 6);
    if (fracNs === null) return null;
    return BigInt(msMatch[1]) * 1_000_000n + fracNs;
  }

  const secMatch = /^(\d+)(?:\.(\d+))?\s*s?$/i.exec(text);
  if (secMatch) {
    const fracNs = parseFractionToNs(secMatch[2], 9);
    if (fracNs === null) return null;
    return BigInt(secMatch[1]) * 1_000_000_000n + fracNs;
  }

  const mmssMatch = /^(\d+):([0-5]\d)(?:\.(\d+))?$/.exec(text);
  if (mmssMatch) {
    const fracNs = parseFractionToNs(mmssMatch[3], 9);
    if (fracNs === null) return null;
    const totalSec = BigInt(mmssMatch[1]) * 60n + BigInt(mmssMatch[2]);
    return totalSec * 1_000_000_000n + fracNs;
  }

  const hhmmssMatch = /^(\d+):([0-5]\d):([0-5]\d)(?:\.(\d+))?$/.exec(text);
  if (hhmmssMatch) {
    const fracNs = parseFractionToNs(hhmmssMatch[4], 9);
    if (fracNs === null) return null;
    const totalSec = BigInt(hhmmssMatch[1]) * 3600n +
        BigInt(hhmmssMatch[2]) * 60n + BigInt(hhmmssMatch[3]);
    return totalSec * 1_000_000_000n + fracNs;
  }

  return null;
}

// Validates a seek entry against the active bounds without moving the cursor
// when invalid or out of range.
export function validateSeekInput(
    raw: string, basis: SeekBasis, bounds: Bounds | null): SeekValidation {
  if (!bounds) {
    return {ok: false, error: 'No telemetry loaded to seek.'};
  }
  const start = BigInt(bounds.start);
  const end = BigInt(bounds.end);
  const duration = end >= start ? end - start : 0n;

  if (basis === 'elapsed') {
    const offset = parseElapsedToNs(raw);
    if (offset === null) {
      return {
        ok: false,
        error: 'Enter elapsed time as mm:ss.mmm, seconds, or ms (e.g. 0:02.500, 2.5, or 250 ms).'
      };
    }
    if (offset < 0n || offset > duration) {
      return {
        ok: false,
        error: `Out of range: enter an elapsed time between 0:00.000 and ${formatElapsedTime(duration)}.`
      };
    }
    return {ok: true, target_ns: (start + offset).toString()};
  }

  const trimmed = raw.trim();
  const validSourceDigits = /^\d{1,20}$/.test(trimmed) ||
      /^\d{1,3}(,\d{3})+$/.test(trimmed);
  if (!validSourceDigits) {
    return {ok: false, error: 'Enter an integer source timestamp in nanoseconds.'};
  }
  const normalized = trimmed.replaceAll(',', '');
  let value: bigint;
  try {
    value = BigInt(normalized);
  } catch {
    return {ok: false, error: 'Enter an integer source timestamp in nanoseconds.'};
  }
  if (value > UINT64_MAX) {
    return {ok: false, error: 'Timestamp exceeds 64-bit unsigned nanosecond range.'};
  }
  if (value < start || value > end) {
    return {
      ok: false,
      error: `Out of range: enter a source timestamp between ${integer(bounds.start)} and ${integer(bounds.end)} ns.`
    };
  }
  return {ok: true, target_ns: value.toString()};
}

// Guarded transport keyboard dispatcher (Ticket #1). Never mutates unavailable
// transport state when disconnected, empty, simulated, lost, or replaying.
export function dispatchTransportShortcut(
    key: string,
    source: SourceState,
    bounds: Bounds | null,
    stepNs: string,
    actions: TransportShortcutActions,
    repeat = false): boolean {
  if (key === ' ') {
    if (!source.canPlayPause || !bounds) return false;
    if (!repeat) actions.setMode(source.isPlaying ? 'PAUSED' : 'REPLAY_PLAYING');
    return true;
  }
  if (key === 'ArrowLeft' || key === 'ArrowRight') {
    if (!source.canStep || !bounds || !isValidStepNs(stepNs)) return false;
    actions.step(key === 'ArrowLeft' ? '-' + stepNs : stepNs);
    return true;
  }
  if (key === 'Home' || key === 'End') {
    if (!source.canSeek || !bounds) return false;
    actions.seek(key === 'Home' ? bounds.start : bounds.end);
    return true;
  }
  if (key.toLowerCase() === 'l') {
    if (!source.canGoLive || !source.hasData) return false;
    if (!repeat && !source.isLiveActive) actions.live();
    return true;
  }
  return false;
}

function emptyTrackLabel(source: SourceState): string {
  if (source.kind === 'connecting') return 'Connecting to telemetry bridge…';
  if (source.kind === 'error') return source.detail || 'Connection failed';
  if (source.kind === 'live') return 'Connected — waiting for first frame…';
  if (source.kind === 'demo') return 'Starting simulated demo…';
  return 'No telemetry loaded';
}

function playbackStateDetail(source: SourceState, mode: Mode, connection: string): string {
  if (source.kind === 'disconnected') return '';
  if (source.kind === 'connecting') return '';
  if (source.kind === 'error') return source.detail && source.detail !== source.sourceLabel ? source.detail : '';
  if (source.kind === 'lost') {
    const base = mode === 'REPLAY_PLAYING' ? 'Replaying' : 'Paused';
    return connection === 'connecting' ? `${base} · retrying` : base;
  }
  if (source.kind === 'demo') {
    if (!source.hasData) return 'Starting';
    if (mode === 'LIVE_STREAMING') return 'Streaming';
    return mode === 'REPLAY_PLAYING' ? 'Replaying' : 'Paused';
  }
  if (source.kind === 'replay') {
    if (!source.hasData) return 'Empty';
    return mode === 'REPLAY_PLAYING' ? 'Replaying' : 'Paused';
  }
  if (!source.hasData) return 'Waiting for data';
  if (mode === 'LIVE_STREAMING') return 'Streaming';
  return mode === 'REPLAY_PLAYING' ? 'Replaying' : 'Paused';
}

// How close the pointer must be to an event tick to name it, as a share of
// the track's width.
const HOVER_EVENT_SHARE = 0.008;

type ScrubHover = {frac: number; time: string; event: string|null};

function ScrubTrack({onHover}: {onHover?: (hover: ScrubHover|null) => void}) {
  const playback = usePlayback();
  const source = useSourceState();
  const actions = useActions();
  const bands = useModeBands();
  const events = useEvents();
  const svgRef = useRef<SVGSVGElement>(null);
  const dragging = useRef(false);
  const pendingSeek = useRef<{frame: number; target: string}|null>(null);
  useEffect(() => () => {
    if (pendingSeek.current) cancelAnimationFrame(pendingSeek.current.frame);
  }, []);

  const bounds = playback.bounds;
  if (!bounds) return <div className="scrub-empty">{emptyTrackLabel(source)}</div>;

  const start = BigInt(bounds.start), end = BigInt(bounds.end);
  const rawSpan = end - start;
  const span = Number(rawSpan) || 1;
  const x = (t: string) => Number(BigInt(t) - start) / span * 1000;

  const pointerFrac = (e: React.MouseEvent): number|null => {
    const rect = svgRef.current?.getBoundingClientRect();
    if (!rect || !(rect.width > 0)) return null;
    return Math.max(0, Math.min(1, (e.clientX - rect.left) / rect.width));
  };
  const timeAt = (frac: number) => start + BigInt(Math.round(Number(rawSpan) * frac));

  // A drag ends in a click at the release point, so the click is also what
  // lands the final position exactly.
  const onTrackClick = (e: React.MouseEvent) => {
    const frac = pointerFrac(e);
    if (frac === null) return;
    if (pendingSeek.current) {
      cancelAnimationFrame(pendingSeek.current.frame);
      pendingSeek.current = null;
    }
    actions.seek(timeAt(frac).toString());
  };

  const onTrackMove = (e: React.PointerEvent<SVGSVGElement>) => {
    const frac = pointerFrac(e);
    if (frac === null) return;
    let event: string|null = null;
    let nearest = HOVER_EVENT_SHARE;
    for (const candidate of events) {
      const distance = Math.abs(Number(BigInt(candidate.t_ns) - start) / span - frac);
      if (distance <= nearest) {
        nearest = distance;
        event = candidate.title;
      }
    }
    const at = timeAt(frac);
    onHover?.({frac, time: formatElapsedTime(at - start), event});
    if (!dragging.current) return;
    // One seek per frame: a pointer reports faster than the panels can draw.
    if (pendingSeek.current) {
      pendingSeek.current.target = at.toString();
      return;
    }
    const pending = {target: at.toString(), frame: 0};
    pending.frame = requestAnimationFrame(() => {
      pendingSeek.current = null;
      actions.seek(pending.target);
    });
    pendingSeek.current = pending;
  };
  const endDrag = () => { dragging.current = false; };

  const onTrackKey = (e: React.KeyboardEvent<SVGSVGElement>) => {
    if (e.key === 'Home' || e.key === 'End') {
      e.preventDefault();
      e.stopPropagation();
      actions.seek(e.key === 'Home' ? bounds.start : bounds.end);
      return;
    }
    if (e.key !== 'ArrowLeft' && e.key !== 'ArrowRight' &&
        e.key !== 'PageUp' && e.key !== 'PageDown') {
      return;
    }
    e.preventDefault();
    e.stopPropagation();
    const divisor = (e.key === 'PageUp' || e.key === 'PageDown') ? 10n : 100n;
    const step = rawSpan / divisor || 1n;
    const cursor = playback.cursor_ns == null ? start : BigInt(playback.cursor_ns);
    const dir = (e.key === 'ArrowLeft' || e.key === 'PageDown') ? -1n : 1n;
    const next = cursor + dir * step;
    actions.seek((next < start ? start : next > end ? end : next).toString());
  };

  const cursorBig = playback.cursor_ns == null ? start : BigInt(playback.cursor_ns);
  const rawCursorX = playback.cursor_ns ? x(playback.cursor_ns) : 0;
  const cursorX = Math.max(0, Math.min(1000, Number.isFinite(rawCursorX) ? rawCursorX : 0));
  const valueText = `${formatElapsedTime(cursorBig - start)} of ${formatElapsedTime(rawSpan)}`;

  return <svg ref={svgRef} className="scrub" viewBox="0 0 1000 32"
              preserveAspectRatio="none" role="slider" tabIndex={0}
              aria-label="Replay timeline" aria-valuemin={0} aria-valuemax={1000}
              aria-valuenow={Math.round(cursorX)} aria-valuetext={valueText}
              onPointerDown={e => {
                if (e.button !== 0) return;
                dragging.current = true;
                e.currentTarget.setPointerCapture?.(e.pointerId);
              }}
              onPointerMove={onTrackMove} onPointerUp={endDrag}
              onPointerCancel={endDrag} onLostPointerCapture={endDrag}
              onPointerLeave={() => onHover?.(null)}
              onClick={onTrackClick} onKeyDown={onTrackKey}>
    {bands.map((band, i) => <rect key={i} x={x(band.start_ns)} y={7}
        width={Math.max(1, x(band.end_ns) - x(band.start_ns))} height={12}
        className={'band ' + band.mode}/>)}
    {events.map(event => <line key={event.id} x1={x(event.t_ns)} y1={2}
        x2={x(event.t_ns)} y2={19} className={'tick ' + event.severity}>
      <title>{event.title}</title>
    </line>)}
    <line x1={cursorX} y1={0} x2={cursorX} y2={32} className="scrub-cursor"/>
  </svg>;
}

// Human-readable step size selector shared by Timeline and RecordedTransport.
// Defaults to `20 ms` (`20000000` ns) and reflects any custom exact ns value.
export function StepPresetSelect({stepNs, onStepNs, disabled = false}: {
  stepNs: string;
  onStepNs: (value: string) => void;
  disabled?: boolean;
}) {
  const valid = isValidStepNs(stepNs);
  const isPreset = STEP_PRESETS.some(p => p.ns === stepNs);
  const value = !valid ? '__invalid__' : stepNs;

  return <select className="step-preset" aria-label="Step size"
                 disabled={disabled} value={value}
                 onChange={e => {
                   if (e.target.value !== '__invalid__') onStepNs(e.target.value);
                 }}>
    {STEP_PRESETS.map(p =>
      <option key={p.ns} value={p.ns}>{p.label}</option>)}
    {valid && !isPreset &&
      <option value={stepNs}>Custom ({formatStepLabel(stepNs)})</option>}
    {!valid && <option value="__invalid__">Invalid step</option>}
  </select>;
}

// Exact nanosecond step entry under expandable Advanced controls. Keeps exact
// integer stepping and reports inline feedback on invalid input.
export function StepInput({stepNs, onStepNs, disabled = false}: {
  stepNs: string;
  onStepNs: (value: string) => void;
  disabled?: boolean;
}) {
  const valid = isValidStepNs(stepNs);
  return <>
    <label className="timeline-step-row">
      <span>Exact step (ns)</span>
      <input aria-label="Frame step duration in nanoseconds"
             aria-invalid={!valid ? 'true' : undefined}
             inputMode="numeric"
             disabled={disabled}
             value={stepNs}
             onChange={e => onStepNs(e.target.value)}/>
      <span className="timeline-step-preview">
        {valid ? `= ${formatStepLabel(stepNs)}` : 'Invalid'}
      </span>
    </label>
    {!valid && <p className="timeline-field-error" role="alert">
      Enter a positive integer in nanoseconds (e.g. 20000000 for 20 ms).
    </p>}
  </>;
}

// Expandable precision controls shared by Timeline and RecordedTransport:
// elapsed vs exact source timestamp seeking with inline validation (never
// moving the cursor on bad/out-of-range input), exact nanosecond step entry,
// and copyable 19-digit uint64 source timestamps.
export function PrecisionDrawer({
  id,
  bounds,
  cursorNs,
  canSeek,
  canStep,
  stepNs,
  onStepNs,
  onSeek,
  onClose,
  initialBasis = 'elapsed'
}: {
  id: string;
  bounds: Bounds | null;
  cursorNs: string | null;
  canSeek: boolean;
  canStep: boolean;
  stepNs: string;
  onStepNs: (value: string) => void;
  onSeek: (timestamp_ns: string) => void;
  onClose?: () => void;
  initialBasis?: SeekBasis;
}) {
  const [basis, setBasis] = useState<SeekBasis>(initialBasis);
  const [seekText, setSeekText] = useState('');
  const [seekError, setSeekError] = useState('');

  const duration = bounds ? BigInt(bounds.end) - BigInt(bounds.start) : null;
  const hint = basis === 'elapsed' ?
      (duration !== null ?
        `Seeks by elapsed time since session start (0:00.000 – ${formatElapsedTime(duration)}).` :
        'Seeks by elapsed time since session start once telemetry is loaded.') :
      (bounds ?
        `Seeks by exact source timestamp in nanoseconds (${integer(bounds.start)} – ${integer(bounds.end)} ns).` :
        'Seeks by exact source timestamp in nanoseconds once telemetry is loaded.');

  const submitSeek = () => {
    const result = validateSeekInput(seekText, basis, bounds);
    if (!result.ok) {
      setSeekError(result.error);
      return;
    }
    setSeekError('');
    onSeek(result.target_ns);
  };

  return <div id={id} className="timeline-drawer" role="region"
              aria-label="Exact time, seek, and step controls"
              onKeyDown={e => {
                if (e.key === 'Escape' && onClose) {
                  e.preventDefault();
                  e.stopPropagation();
                  onClose();
                }
              }}>
    <section className="timeline-drawer-card">
      <div className="timeline-drawer-head">
        <h3 className="timeline-drawer-title">Seek</h3>
        <div className="timeline-basis-group" role="group" aria-label="Seek time basis">
          <button type="button" aria-pressed={basis === 'elapsed'}
                  onClick={() => { setBasis('elapsed'); setSeekError(''); }}>
            Elapsed
          </button>
          <button type="button" aria-pressed={basis === 'source'}
                  onClick={() => { setBasis('source'); setSeekError(''); }}>
            Source (ns)
          </button>
        </div>
      </div>
      <p className="timeline-hint">{hint}</p>
      <form className="timeline-seek-form" onSubmit={e => {
        e.preventDefault();
        submitSeek();
      }}>
        <input aria-label={basis === 'elapsed' ?
                   'Seek elapsed time since session start' :
                   'Exact replay timestamp in nanoseconds'}
               aria-invalid={seekError ? 'true' : undefined}
               placeholder={basis === 'elapsed' ? '0:02.500 or 2.5' : 'Source timestamp (ns)'}
               inputMode={basis === 'source' ? 'numeric' : 'text'}
               disabled={!canSeek}
               value={seekText}
               onChange={e => {
                 setSeekText(e.target.value);
                 if (seekError) setSeekError('');
               }}/>
        <button type="submit" disabled={!canSeek}>Seek</button>
      </form>
      {seekError && <p className="timeline-field-error" role="alert">{seekError}</p>}
    </section>

    <section className="timeline-drawer-card">
      <div className="timeline-drawer-head">
        <h3 className="timeline-drawer-title">Exact step &amp; source timestamps</h3>
      </div>
      <StepInput stepNs={stepNs} onStepNs={onStepNs} disabled={!canStep}/>
      <dl className="timeline-source-times">
        <dt>Cursor</dt>
        <dd>{timestamp(cursorNs)}</dd>
        <dt>Start</dt>
        <dd>{timestamp(bounds?.start ?? null)}</dd>
        <dt>End</dt>
        <dd>{timestamp(bounds?.end ?? null)}</dd>
      </dl>
    </section>
  </div>;
}

export function Timeline({stepNs, onStepNs, transportError, onTransportError}: {
  stepNs: string;
  onStepNs: (value: string) => void;
  transportError: string;
  onTransportError: (value: string) => void;
}) {
  const playback = usePlayback();
  const source = useSourceState();
  const actions = useActions();
  const [drawer, setDrawer] = useState<'none' | 'precision' | 'tools'>('none');
  const precisionBtnRef = useRef<HTMLButtonElement>(null);
  const toolsBtnRef = useRef<HTMLButtonElement>(null);
  const [hover, setHover] = useState<ScrubHover|null>(null);
  const advancedOpen = drawer === 'precision';
  const toolsOpen = drawer === 'tools';

  const closePrecision = () => {
    setDrawer('none');
    precisionBtnRef.current?.focus();
  };
  const closeTools = () => {
    setDrawer('none');
    toolsBtnRef.current?.focus();
  };

  const stepOk = isValidStepNs(stepNs);
  const stepText = formatStepLabel(stepNs);
  const bounds = playback.bounds;
  const startNs = bounds ? BigInt(bounds.start) : null;
  const endNs = bounds ? BigInt(bounds.end) : null;
  const cursorNs = playback.cursor_ns !== null ? BigInt(playback.cursor_ns) : startNs;
  const elapsedNs = startNs !== null && cursorNs !== null ? cursorNs - startNs : null;
  const durationNs = startNs !== null && endNs !== null ? endNs - startNs : null;

  const statusDetail = playbackStateDetail(source, playback.mode, playback.connection);
  const diagTotal = playback.stats.skipped + playback.stats.late + playback.stats.invalid;

  return <footer className="timeline">
    <div className="playback" role="group" aria-label="Playback controls">
      <button type="button" aria-label="Step backward"
              title={stepOk ? `Step backward (${stepText})` : 'Invalid step size'}
              disabled={!source.canStep || !stepOk}
              onClick={() => actions.step('-' + stepNs)}>▏◀</button>
      <button type="button" className="play"
              aria-label={source.isPlaying ? 'Pause' : 'Play'}
              disabled={!source.canPlayPause}
              onClick={() => actions.setMode(source.isPlaying ? 'PAUSED' : 'REPLAY_PLAYING')}>
        {source.isPlaying ? 'Ⅱ' : '▶'}
      </button>
      <button type="button" aria-label="Step forward"
              title={stepOk ? `Step forward (${stepText})` : 'Invalid step size'}
              disabled={!source.canStep || !stepOk}
              onClick={() => actions.step(stepNs)}>▶▕</button>
      <StepPresetSelect stepNs={stepNs} onStepNs={onStepNs} disabled={!source.canStep}/>
      {source.isSimulated ?
        <button type="button" className="follow-demo"
                aria-label="Follow newest simulated demo data"
                disabled={!source.canFollowDemo}
                onClick={actions.live}>Follow demo</button> :
        <button type="button"
                className={source.isLiveActive ? 'live selected' : 'live'}
                aria-pressed={source.isLiveActive}
                disabled={!source.canGoLive || !source.hasData}
                onClick={actions.live}>
          <span className="live-dot" aria-hidden="true">●</span> LIVE
        </button>}
    </div>

    <div className="scrub-wrap">
      <div className="scrub-labels">
        <span className="scrub-status-group">
          <span className="timeline-source-badge" data-tone={source.tone}>
            {source.sourceLabel}
          </span>
          {statusDetail && <span className="scrub-playback-state" title={source.detail}>
            {statusDetail}
          </span>}
        </span>
        <code className="scrub-readout" title={timestamp(playback.cursor_ns)}>
          {elapsedNs !== null && durationNs !== null ?
            `${formatElapsedTime(elapsedNs)} / ${formatElapsedTime(durationNs)}` :
            '— / —'}
        </code>
      </div>
      <ScrubTrack onHover={setHover}/>
      <div className="scrub-bounds">
        <span>{durationNs !== null ? formatElapsedTime(0n) : '—'}</span>
        <span>{durationNs !== null ? formatElapsedTime(durationNs) : '—'}</span>
      </div>
      {hover && bounds && <div className="scrub-hover" aria-hidden="true"
                               style={{left: `${hover.frac * 100}%`}}>
        {hover.time}{hover.event && <span> · {hover.event}</span>}
      </div>}
    </div>

    <div className="timeline-utilities" role="group" aria-label="Timeline tools">
      <button ref={precisionBtnRef} type="button" className="timeline-toggle"
              aria-expanded={advancedOpen}
              aria-controls="timeline-precision-drawer"
              onClick={() => setDrawer(d => d === 'precision' ? 'none' : 'precision')}>
        Exact time {advancedOpen ? '▴' : '▾'}
      </button>
      <button ref={toolsBtnRef} type="button" className="timeline-toggle"
              aria-expanded={toolsOpen}
              aria-controls="timeline-log-drawer"
              onClick={() => setDrawer(d => d === 'tools' ? 'none' : 'tools')}>
        Log &amp; stats
        {diagTotal > 0 && <span className="diag-alert-badge" title="Stream diagnostics warnings">
          {diagTotal}
        </span>}
        {' '}{toolsOpen ? '▴' : '▾'}
      </button>
    </div>

    {advancedOpen && <PrecisionDrawer
        id="timeline-precision-drawer"
        bounds={bounds}
        cursorNs={playback.cursor_ns}
        canSeek={source.canSeek}
        canStep={source.canStep}
        stepNs={stepNs}
        onStepNs={onStepNs}
        onClose={closePrecision}
        onSeek={targetNs => {
          actions.seek(targetNs);
          onTransportError('');
        }}/>}

    {toolsOpen && <div id="timeline-log-drawer" className="timeline-drawer"
                       role="region" aria-label="Log files and stream diagnostics"
                       onKeyDown={e => {
                         if (e.key === 'Escape') {
                           e.preventDefault();
                           e.stopPropagation();
                           closeTools();
                         }
                       }}>
      <section className="timeline-drawer-card">
        <div className="timeline-drawer-head">
          <h3 className="timeline-drawer-title">Telemetry log (.tlog)</h3>
        </div>
        <p className="timeline-hint">
          Import a local telemetry log for offline replay, or export the retained session buffer.
        </p>
        <div className="timeline-log-actions">
          <label className="file button">
            Import log
            <input aria-label="Import telemetry log" type="file" accept=".tlog"
                   onChange={async e => {
                     const f = e.target.files?.[0];
                     e.target.value = '';
                     if (!f) return;
                     try {
                       await actions.importLog(f);
                       onTransportError('');
                     } catch (err) {
                       onTransportError(
                           err instanceof Error ? err.message : 'Could not import telemetry log');
                     }
                   }}/>
          </label>
          <button type="button" disabled={!source.canExport}
                  onClick={actions.exportLog}>Export log ↗</button>
        </div>
      </section>

      <section className="timeline-drawer-card">
        <div className="timeline-drawer-head">
          <h3 className="timeline-drawer-title">Stream diagnostics</h3>
        </div>
        <div className="timeline-stats-grid">
          <div className="timeline-stat" data-warn={playback.stats.skipped > 0 ? 'true' : undefined}>
            <small>Skipped</small>
            <b>{playback.stats.skipped}</b>
          </div>
          <div className="timeline-stat" data-warn={playback.stats.late > 0 ? 'true' : undefined}>
            <small>Late</small>
            <b>{playback.stats.late}</b>
          </div>
          <div className="timeline-stat" data-warn={playback.stats.invalid > 0 ? 'true' : undefined}>
            <small>Invalid</small>
            <b>{playback.stats.invalid}</b>
          </div>
        </div>
      </section>
    </div>}

    {transportError && <div className="alert-error" role="alert">{transportError}</div>}
  </footer>;
}
