// Pure presentational view for the simulation-only Virtual Driver Station
// (`Sim DS`) panel (REQ-DEV-05, REQ-SAFE-35). Decoupled from fetch/timers/DOM
// globals so unit tests render every operational state deterministically.

import {useId} from 'react';

import {
  describeRequestedVsActual,
  type GamepadAxisProfile,
  SIM_DS_DISPLAY_AXIS_COUNT,
  SIM_DS_DISPLAY_BUTTON_COUNT,
  SIM_DS_HOLD_BUTTON_COUNT,
  type SimDsAlliance,
  type SimDsMode,
  type SimDsStation,
} from '../../data/sim_ds';
import type {DriverStationMode} from '../../data/types';

export interface SimDsActualSummary {
  mode: DriverStationMode|null;
  enabled: boolean|null;
  alliance: string|null;
}

export interface SimDsViewProps {
  bridgeHttpUrl: string|null;
  loading: boolean;
  offline: boolean;
  simulation: boolean;
  simDsEnabled: boolean;
  portReady: boolean;
  controlling: boolean;
  mode: SimDsMode;
  enabled: boolean;
  estop: boolean;
  alliance: SimDsAlliance;
  station: SimDsStation;
  keyboardEnabled: boolean;
  gamepadName: string|null;
  axisProfile: GamepadAxisProfile;
  overrideJoysticks: boolean;
  axes: readonly number[];
  buttonsMask: number;
  virtualButtonsMask: number;
  lastSequence: number;
  error: string;
  actual: SimDsActualSummary;
  onSelectMode: (mode: SimDsMode) => void;
  onToggleEnable: () => void;
  onEStop: () => void;
  onClearEStop: () => void;
  onRelease: () => void;
  onSelectAlliance: (alliance: SimDsAlliance) => void;
  onSelectStation: (station: SimDsStation) => void;
  onToggleKeyboard: () => void;
  onSelectAxisProfile: (profile: GamepadAxisProfile) => void;
  onVirtualButtonChange: (index: number, pressed: boolean) => void;
}

const MODES: ReadonlyArray<{id: SimDsMode; label: string}> = [
  {id: 'disabled', label: 'Disabled'},
  {id: 'teleop', label: 'Teleop'},
  {id: 'autonomous', label: 'Auto'},
  {id: 'test', label: 'Test'},
];

const STATIONS: readonly SimDsStation[] = [1, 2, 3];

const AXIS_LABELS_SIM: readonly string[] = [
  '0 LX', '1 LY', '2 Turn', '3 RY', '4 LT', '5 RT',
];
const AXIS_LABELS_XBOX: readonly string[] = [
  '0 LX', '1 LY', '2 LT', '3 RT', '4 Turn', '5 RY',
];

function formatAxis(value: number): string {
  const safe = Number.isFinite(value) ? Math.max(-1, Math.min(1, value)) : 0;
  const clean = Math.abs(safe) < 0.005 ? 0 : safe;
  return (clean >= 0 ? '+' : '') + clean.toFixed(2);
}

function statePill(props: SimDsViewProps): {
  label: string;
  tone: 'good'|'warn'|'bad'|'neutral';
} {
  if (!props.bridgeHttpUrl) return {label: 'DISCONNECTED', tone: 'neutral'};
  if (props.offline) return {label: 'OFFLINE', tone: 'bad'};
  if (props.loading) return {label: 'CONNECTING…', tone: 'neutral'};
  if (!props.simDsEnabled) {
    return {
      label: props.simulation ? 'SIM DS OFF' : 'UNAVAILABLE (REAL ROBOT)',
      tone: 'neutral'
    };
  }
  if (props.estop) return {label: 'E-STOP LATCHED', tone: 'bad'};
  if (!props.portReady) return {label: 'PORT NOT READY', tone: 'warn'};
  if (!props.controlling) return {label: 'OBSERVING SCHEDULE', tone: 'neutral'};
  return {label: 'VIRTUAL DS ACTIVE', tone: 'good'};
}

export function SimDsPanelView(props: SimDsViewProps) {
  const profileId = useId();
  const pill = statePill(props);
  const sync = describeRequestedVsActual(
      props.simDsEnabled && props.controlling,
      {
        mode: props.mode,
        enabled: props.enabled,
        estop: props.estop,
        alliance: props.alliance,
        station: props.station
      },
      props.actual);

  const axisLabels = props.axisProfile === 'xbox_axis4' ?
      AXIS_LABELS_XBOX :
      AXIS_LABELS_SIM;
  const displayAxes = Array.from(
      {length: SIM_DS_DISPLAY_AXIS_COUNT}, (_, i) => props.axes[i] ?? 0);
  const enableDisabled = props.mode === 'disabled' || props.estop;

  return (
    <section className="simds-root" aria-label="Simulation Virtual Driver Station"
             data-keyboard-capture={props.keyboardEnabled}>
      <div className="panel-topbar simds-topbar">
        <div className="simds-badges">
          <span className="pill" data-tone="info">SIM ONLY</span>
          <span className="pill" data-tone={pill.tone} role="status">
            {pill.label}
          </span>
        </div>
      </div>

      <div className="simds-sync-bar" aria-label="Requested versus actual Driver Station state">
        <div className="simds-sync-cell">
          <span className="simds-sync-label">Requested</span>
          <span className={`simds-sync-value ${sync.tone}`}>{sync.requestedLabel}</span>
        </div>
        <div className="simds-sync-cell">
          <span className="simds-sync-label">Actual (Telemetry)</span>
          <span className={`simds-sync-value ${sync.mismatch ? 'warn' : ''}`}>
            {sync.actualLabel}
          </span>
        </div>
      </div>

      {props.simDsEnabled && !props.portReady && !props.offline && (
        <div className="panel-banner" data-tone="warn" role="status">
          Waiting for sim_gateway virtual DS UDP port…
        </div>
      )}

      {props.error && (
        <div className="panel-banner" data-tone="error" role="alert">
          {props.error}
        </div>
      )}

      {!props.bridgeHttpUrl ? (
        <div className="simds-readonly" role="status">
          <h3>Connect to a live simulation bridge</h3>
          <p>
            Virtual Driver Station controls are available only when Studio is
            connected to a live <code>studio_bridge --sim</code> session.
          </p>
        </div>
      ) : !props.simDsEnabled ? (
        <div className="simds-readonly" role="status">
          <h3>
            {props.simulation ?
                'Virtual Driver Station not configured' :
                'Unavailable on real robot (REQ-SAFE-35)'}
          </h3>
          <p>
            {props.simulation ?
                'Start studio_bridge with --sim and --sim-ds-port or --sim-ds-port-file to enable interactive simulation driving.' :
                'This bridge is running in real-robot mode. Virtual Driver Station controls are permanently locked out and zero UDP sockets are open.'}
          </p>
        </div>
      ) : (
        <div className="simds-body">
          <div className="simds-section">
            <div className="simds-section-header">
              <h3 className="simds-section-title">Mode &amp; Safety</h3>
            </div>

            <div className="simds-segmented" role="group" aria-label="Driver Station mode">
              {MODES.map(m => (
                <button
                    key={m.id}
                    type="button"
                    className={`simds-seg-btn${props.mode === m.id ? ' active' : ''}`}
                    aria-pressed={props.mode === m.id}
                    onClick={() => props.onSelectMode(m.id)}>
                  {m.label}
                </button>
              ))}
            </div>

            <div className="simds-primary-actions">
              <button
                  type="button"
                  className={`simds-btn simds-btn-enable${props.enabled ? ' enabled' : ''}`}
                  disabled={enableDisabled}
                  aria-pressed={props.enabled}
                  onClick={props.onToggleEnable}>
                {props.enabled ? 'Disable' : 'Enable'}
              </button>
              <button
                  type="button"
                  className="simds-btn simds-btn-estop"
                  onClick={props.onEStop}>
                E-STOP
              </button>
            </div>

            <div className="simds-secondary-actions">
              {props.estop && !props.enabled && (
                <button
                    type="button"
                    className="simds-btn"
                    onClick={props.onClearEStop}>
                  Clear E-Stop
                </button>
              )}
              <button
                  type="button"
                  className="simds-btn"
                  disabled={!props.controlling}
                  onClick={props.onRelease}>
                Release to Schedule
              </button>
            </div>
          </div>

          <div className="simds-section">
            <div className="simds-alliance-row">
              <div className="simds-field-group">
                <span className="simds-field-label">Alliance</span>
                <div className="simds-segmented" role="group" aria-label="Alliance">
                  <button
                      type="button"
                      className={`simds-seg-btn${props.alliance === 'blue' ? ' active-blue' : ''}`}
                      aria-pressed={props.alliance === 'blue'}
                      onClick={() => props.onSelectAlliance('blue')}>
                    Blue
                  </button>
                  <button
                      type="button"
                      className={`simds-seg-btn${props.alliance === 'red' ? ' active-red' : ''}`}
                      aria-pressed={props.alliance === 'red'}
                      onClick={() => props.onSelectAlliance('red')}>
                    Red
                  </button>
                </div>
              </div>

              <div className="simds-field-group">
                <span className="simds-field-label">Station</span>
                <div className="simds-segmented" role="group" aria-label="Driver Station">
                  {STATIONS.map(st => (
                    <button
                        key={st}
                        type="button"
                        className={`simds-seg-btn${props.station === st ? ' active' : ''}`}
                        aria-pressed={props.station === st}
                        onClick={() => props.onSelectStation(st)}>
                      {st}
                    </button>
                  ))}
                </div>
              </div>
            </div>
          </div>

          <div className="simds-section">
            <div className="simds-drive-header">
              <h3 className="simds-section-title">Drive Input</h3>
              <button
                  type="button"
                  className={`simds-btn simds-btn-kbd${props.keyboardEnabled ? ' active' : ''}`}
                  aria-pressed={props.keyboardEnabled}
                  onClick={props.onToggleKeyboard}>
                {props.keyboardEnabled ? 'Keyboard Drive: ON' : 'Keyboard Drive: OFF'}
              </button>
            </div>

            <div className="simds-legend" aria-label="Keyboard driving shortcuts">
              <span><kbd>W</kbd><kbd>A</kbd><kbd>S</kbd><kbd>D</kbd> drive</span>
              <span><kbd>Q</kbd>/<kbd>E</kbd> turn</span>
              <span><kbd>Shift</kbd> slow</span>
              <span><kbd>1</kbd>–<kbd>8</kbd> buttons</span>
              <span><kbd>Space</kbd> stop</span>
            </div>

            <div className="simds-gamepad-row">
              <div className="simds-gamepad-status">
                <span className="simds-field-label">Browser Gamepad</span>
                <span
                    className={`simds-gamepad-name${props.gamepadName ? '' : ' empty'}`}
                    title={props.gamepadName ?? undefined}>
                  {props.gamepadName ??
                      'Connect USB/Bluetooth controller & press any button'}
                </span>
              </div>
              <div className="simds-profile-wrap">
                <label htmlFor={profileId}>Layout</label>
                <select
                    id={profileId}
                    value={props.axisProfile}
                    onChange={e => props.onSelectAxisProfile(
                        e.currentTarget.value as GamepadAxisProfile)}>
                  <option value="sim_axis2">Axis 2 (Sim / PS)</option>
                  <option value="xbox_axis4">Axis 4 (Xbox)</option>
                </select>
              </div>
            </div>

            <div className="simds-axes-grid" aria-label="Live joystick axes">
              {displayAxes.map((val, idx) => {
                const safe = Number.isFinite(val) ? Math.max(-1, Math.min(1, val)) : 0;
                const pct = Math.abs(safe) * 50;
                const leftPct = safe >= 0 ? 50 : 50 - pct;
                return (
                  <div key={idx} className="simds-axis-row">
                    <span className="simds-axis-label">{axisLabels[idx]}</span>
                    <div className="simds-axis-track" aria-hidden="true">
                      <span className="simds-axis-center"/>
                      {pct > 0.25 && (
                        <span
                            className={`simds-axis-fill${safe < 0 ? ' neg' : ''}`}
                            style={{left: `${leftPct}%`, width: `${pct}%`}}/>
                      )}
                    </div>
                    <span className="simds-axis-val">{formatAxis(safe)}</span>
                  </div>
                );
              })}
            </div>

            <div className="simds-field-group">
              <span className="simds-field-label">Buttons 1–8</span>
              <div className="simds-btn-indicators" aria-label="Button indicators">
                {Array.from({length: SIM_DS_DISPLAY_BUTTON_COUNT}, (_, idx) => {
                  const active = ((props.buttonsMask >>> idx) & 1) !== 0;
                  return (
                    <span
                        key={idx}
                        className={`simds-dot${active ? ' pressed' : ''}`}
                        aria-label={`Button ${idx + 1} ${active ? 'pressed' : 'released'}`}>
                      {idx + 1}
                    </span>
                  );
                })}
              </div>
            </div>

            <div className="simds-field-group">
              <span className="simds-field-label">Virtual Hold Pads</span>
              <div className="simds-hold-pads" role="group" aria-label="Virtual button hold pads">
                {Array.from({length: SIM_DS_HOLD_BUTTON_COUNT}, (_, idx) => {
                  const held = ((props.virtualButtonsMask >>> idx) & 1) !== 0;
                  return (
                    <button
                        key={idx}
                        type="button"
                        className={`simds-hold-pad${held ? ' held' : ''}`}
                        aria-pressed={held}
                        aria-label={`Hold button ${idx + 1}`}
                        onPointerDown={() => props.onVirtualButtonChange(idx, true)}
                        onPointerUp={() => props.onVirtualButtonChange(idx, false)}
                        onPointerLeave={() => props.onVirtualButtonChange(idx, false)}
                        onPointerCancel={() => props.onVirtualButtonChange(idx, false)}
                        onKeyDown={e => {
                          if (e.key === 'Enter') props.onVirtualButtonChange(idx, true);
                        }}
                        onKeyUp={e => {
                          if (e.key === 'Enter') props.onVirtualButtonChange(idx, false);
                        }}>
                      B{idx + 1}
                    </button>
                  );
                })}
              </div>
            </div>
          </div>
        </div>
      )}

      <div className="simds-footer">
        <span>
          {props.simDsEnabled && props.controlling ?
              `Heartbeat 60 Hz${props.overrideJoysticks ? ' · Sticks Live' : ''}` :
              'Idle'}
        </span>
        <span>Seq #{props.lastSequence}</span>
      </div>
    </section>
  );
}
