// The footer while a recorded session is open, in place of the live Timeline:
// step (20 ms default), play/pause at 1x/2x/4x, a scrub slider over the
// session, human-readable elapsed time and duration plus wall time, timeline
// lanes for Driver Station modes, alerts, node restarts/unclean exits and log
// gaps (REQ-OPS-41, REQ-OPS-51), expandable exact-time seek/step controls,
// the review error if any, and Close.

import {useRef, useState, useSyncExternalStore} from 'react';

import {usePlayback, useSourceState} from '../data/hooks';
import {
  alertMarks,
  gapBands,
  PLAY_RATES,
  recordedModeLanes,
  restartMarks,
  type PlayRate,
  type RecordedSource
} from '../data/recorded';
import {wallTimeNs} from '../data/review';
import {timestamp, wallDateTime} from '../ui/formatters';
import {
  formatElapsedTime,
  formatStepLabel,
  isValidStepNs,
  PrecisionDrawer,
  StepPresetSelect
} from './Timeline';

export function RecordedTransport({source, stepNs, onStepNs, onClose}: {
  source: RecordedSource;
  stepNs: string;
  onStepNs: (value: string) => void;
  onClose: () => void;
}) {
  const playback = usePlayback();
  const sourceState = useSourceState();
  const rate = useSyncExternalStore(source.subscribe, () => source.rate, () => source.rate);
  const error = useSyncExternalStore(source.subscribe, () => source.error, () => source.error);
  const [advancedOpen, setAdvancedOpen] = useState(false);
  const precisionBtnRef = useRef<HTMLButtonElement>(null);
  const closePrecision = () => {
    setAdvancedOpen(false);
    precisionBtnRef.current?.focus();
  };

  const start = BigInt(source.bounds.start_ns), end = BigInt(source.bounds.end_ns);
  const duration = end >= start ? end - start : 0n;
  const cursor = playback.cursor_ns === null ? start : BigInt(playback.cursor_ns);
  const elapsed = cursor >= start ? cursor - start : 0n;
  const stepOk = isValidStepNs(stepNs);
  const stepText = formatStepLabel(stepNs);
  const playing = playback.mode === 'REPLAY_PLAYING';
  const spanMs = Number(duration / 1000000n);
  const maxMs = Math.max(1, Number.isFinite(spanMs) ? spanMs : 1);
  const rawPosMs = Number(elapsed / 1000000n);
  const posMs = Number.isFinite(rawPosMs) ? Math.max(0, Math.min(maxMs, rawPosMs)) : 0;
  const modes = recordedModeLanes(source.bounds, source.timeline);
  const alerts = alertMarks(source.bounds, source.timeline);
  const restarts = restartMarks(source.bounds, source.timeline);
  const gaps = gapBands(source.bounds);

  const badgeTone = error ? 'error' : sourceState.tone === 'idle' ? 'recorded' : sourceState.tone;
  const statusDetail = error ? 'Review error' :
      playing ? `${source.id} · Replaying (${rate}x)` : `${source.id} · Paused`;
  const gapSummary = gaps.length > 0 ?
      `${gaps.length} log ${gaps.length === 1 ? 'gap' : 'gaps'}` : '';
  const bounds = {start: source.bounds.start_ns, end: source.bounds.end_ns};

  return <footer className="timeline recorded">
    <div className="playback" role="group" aria-label="Recorded playback controls">
      <button type="button" aria-label="Step backward"
              title={stepOk ? `Step backward (${stepText})` : 'Invalid step size'}
              disabled={!stepOk}
              onClick={() => source.step('-' + stepNs)}>▏◀</button>
      <button type="button" className="play"
              aria-label={playing ? 'Pause' : 'Play'}
              onClick={() => playing ? source.pause() : source.play()}>
        {playing ? 'Ⅱ' : '▶'}
      </button>
      <button type="button" aria-label="Step forward"
              title={stepOk ? `Step forward (${stepText})` : 'Invalid step size'}
              disabled={!stepOk}
              onClick={() => source.step(stepNs)}>▶▕</button>
      <StepPresetSelect stepNs={stepNs} onStepNs={onStepNs}/>
      <select className="rate-select" aria-label="Playback rate" value={rate}
              onChange={e => {
                const next = Number(e.target.value);
                if ((PLAY_RATES as readonly number[]).includes(next))
                  source.setRate(next as PlayRate);
              }}>
        {PLAY_RATES.map(r => <option key={r} value={r}>{r}x</option>)}
      </select>
    </div>

    <div className="scrub-wrap">
      <div className="scrub-labels">
        <span className="scrub-status-group">
          <span className="timeline-source-badge" data-tone={badgeTone}>Recorded</span>
          <span className="scrub-playback-state" title={playback.status}>
            {statusDetail}
          </span>
        </span>
        <code className="scrub-readout" title={timestamp(playback.cursor_ns)}>
          {formatElapsedTime(elapsed)} / {formatElapsedTime(duration)}
          <span className="scrub-wall-time">
            · {wallDateTime(wallTimeNs(source.bounds, cursor.toString()))}
          </span>
        </code>
      </div>
      <div className="scrub-lanes" aria-label="Recorded session timeline lanes">
        <div className="scrub-lane scrub-lane-modes">
          {source.timeline.hardware_not_decoded ?
            <span className="scrub-mode undecoded"
                  title="Hardware packets not decoded: Driver Station mode lane unavailable"
                  aria-label="Hardware packets not decoded: Driver Station mode lane unavailable"/> :
            modes.map((band, i) =>
              <span key={i} className={'scrub-mode ' + band.mode}
                    title={band.title} aria-label={band.title}
                    style={{left: `${band.left * 100}%`, width: `${band.width * 100}%`}}/>)}
        </div>
        <div className="scrub-lane scrub-lane-marks">
          {alerts.map((mark, i) =>
            <span key={`a-${i}`} className={'scrub-alert ' + mark.level}
                  title={mark.title} aria-label={mark.title}
                  style={{left: `${mark.left * 100}%`, width: `${mark.width * 100}%`}}/>)}
          {restarts.map((mark, i) =>
            <span key={`r-${i}`} className={'scrub-restart ' + mark.kind}
                  title={mark.title} aria-label={mark.title}
                  style={{left: `${mark.left * 100}%`}}/>)}
        </div>
      </div>
      <div className="scrub-track">
        <input type="range" className="scrub-range" aria-label="Recorded session time"
               aria-valuetext={`${formatElapsedTime(elapsed)} of ${formatElapsedTime(duration)}`}
               min={0} max={maxMs} step={1}
               disabled={duration === 0n}
               value={posMs}
               onChange={e => {
                 const ms = Number(e.target.value);
                 if (!Number.isFinite(ms)) return;
                 source.seek((start + BigInt(Math.round(ms)) * 1000000n).toString());
               }}/>
        {gaps.map((band, i) =>
          <span key={i} className="scrub-gap" title={band.title} aria-label={band.title}
                style={{left: `${band.left * 100}%`, width: `${band.width * 100}%`}}/>)}
      </div>
      <div className="scrub-bounds">
        <span>{formatElapsedTime(0n)}</span>
        {gapSummary && <span className="scrub-bounds-mid">{gapSummary}</span>}
        <span>{formatElapsedTime(duration)}</span>
      </div>
    </div>

    <div className="timeline-utilities" role="group" aria-label="Recorded session tools">
      <button ref={precisionBtnRef} type="button" className="timeline-toggle"
              aria-expanded={advancedOpen}
              aria-controls="recorded-precision-drawer"
              onClick={() => setAdvancedOpen(open => !open)}>
        Exact time {advancedOpen ? '▴' : '▾'}
      </button>
      <button type="button" onClick={onClose}>Close recording</button>
    </div>

    {advancedOpen && <PrecisionDrawer
        id="recorded-precision-drawer"
        bounds={bounds}
        cursorNs={playback.cursor_ns}
        canSeek={true}
        canStep={true}
        stepNs={stepNs}
        onStepNs={onStepNs}
        onClose={closePrecision}
        onSeek={targetNs => source.seek(targetNs)}/>}

    {error && <div className="alert-error" role="alert">
      {error} <button type="button" onClick={() => source.retry()}>Retry</button>
    </div>}
  </footer>;
}
