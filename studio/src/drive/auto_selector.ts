// Interactive /drive Auto Selector state, REST polling, diff-stable markup,
// and focus-preserving in-place DOM patching (REQ-SAFE-35, REQ-SAFE-49).
//
// When writes_enabled is false or /api/auto is unavailable, renders empty
// markup so the read-only /drive routine widget stays byte-for-byte identical.

import {
  type AutoRoutineInfo,
  type AutoSelectSuccess,
  type AutoStateResponse,
  classifyDisabledGate,
  type DisabledGate,
  type GatePresentation,
  isRecord,
  parseDisabledGate,
  type StartPose,
  type WriteErrorResponse,
} from '../data/disabled_writes';

// Poll interval >= 500 ms so it stays well clear of probe.js's <= 350 ms
// freshness-deadline timer tracking and keeps radio/pit traffic light.
export const AUTO_POLL_INTERVAL_MS = 500;
export const AUTO_PENDING_MISMATCH_MS = 1500;

const RAD_TO_DEG = 180 / Math.PI;

export type AutoFetchFn = (url: string, init?: RequestInit) => Promise<Response>;

export interface AutoSelectorViewState {
  available: boolean;
  writesEnabled: boolean;
  offline: boolean;
  response: AutoStateResponse|null;
  selectedIndex: number|null;
  busy: boolean;
  pendingRequestId: number|null;
  pendingSinceMs: number|null;
  feedbackError: string;
  feedbackNote: string;
}

export interface AutoReconciliation {
  kind: 'synced'|'pending'|'mismatch'|'unknown';
  label: string;
  tone: 'good'|'warn'|'bad'|'neutral';
  detail: string;
}

function esc(text: string): string {
  return text.replace(/[&<>"']/g, c => `&#${c.charCodeAt(0)};`);
}

function parseStartPose(raw: unknown): StartPose|null {
  if (raw === null || raw === undefined) return null;
  if (!isRecord(raw)) return null;
  if (typeof raw.x_m !== 'number' || typeof raw.y_m !== 'number' ||
      typeof raw.yaw_rad !== 'number') {
    return null;
  }
  if (!Number.isFinite(raw.x_m) || !Number.isFinite(raw.y_m) ||
      !Number.isFinite(raw.yaw_rad)) {
    return null;
  }
  return {x_m: raw.x_m, y_m: raw.y_m, yaw_rad: raw.yaw_rad};
}

function parseRoutine(raw: unknown): AutoRoutineInfo|null {
  if (!isRecord(raw)) return null;
  if (typeof raw.index !== 'number' || !Number.isInteger(raw.index) ||
      typeof raw.name !== 'string') {
    return null;
  }
  if (raw.start_pose !== null && raw.start_pose !== undefined) {
    const pose = parseStartPose(raw.start_pose);
    if (!pose) return null;
    return {index: raw.index, name: raw.name, start_pose: pose};
  }
  return {index: raw.index, name: raw.name, start_pose: null};
}

export function parseAutoStateResponse(raw: unknown): AutoStateResponse|null {
  if (!isRecord(raw)) return null;
  if (typeof raw.writes_enabled !== 'boolean') return null;
  const gate = parseDisabledGate(raw.disabled_gate);
  if (!gate) return null;
  if (!Array.isArray(raw.routines)) return null;
  const routines: AutoRoutineInfo[] = [];
  for (const item of raw.routines) {
    const parsed = parseRoutine(item);
    if (!parsed) return null;
    routines.push(parsed);
  }
  if (typeof raw.default_index !== 'number' || !Number.isInteger(raw.default_index) ||
      typeof raw.active_index !== 'number' || !Number.isInteger(raw.active_index) ||
      typeof raw.active_fresh !== 'boolean' ||
      typeof raw.last_request_id !== 'number' || !Number.isInteger(raw.last_request_id) ||
      typeof raw.phase !== 'string') {
    return null;
  }
  const requested = raw.requested_index;
  if (requested !== null && (typeof requested !== 'number' || !Number.isInteger(requested))) {
    return null;
  }
  return {
    writes_enabled: raw.writes_enabled,
    disabled_gate: gate,
    routines,
    default_index: raw.default_index,
    active_index: raw.active_index,
    active_fresh: raw.active_fresh,
    requested_index: requested,
    last_request_id: raw.last_request_id,
    phase: raw.phase
  };
}

function parseAutoSelectSuccess(raw: unknown): AutoSelectSuccess|null {
  if (!isRecord(raw) || raw.ok !== true) return null;
  const gate = parseDisabledGate(raw.disabled_gate);
  if (!gate) return null;
  if (typeof raw.requested_index !== 'number' || !Number.isInteger(raw.requested_index) ||
      typeof raw.request_id !== 'number' || !Number.isInteger(raw.request_id) ||
      typeof raw.seed_pose !== 'boolean') {
    return null;
  }
  return {
    ok: true,
    requested_index: raw.requested_index,
    request_id: raw.request_id,
    seed_pose: raw.seed_pose,
    disabled_gate: gate
  };
}

function parseWriteError(raw: unknown): WriteErrorResponse|null {
  if (!isRecord(raw) || typeof raw.error !== 'string') return null;
  const gate = raw.disabled_gate !== undefined ? parseDisabledGate(raw.disabled_gate) : null;
  return {ok: false, error: raw.error, disabled_gate: gate ?? undefined};
}

export function initialAutoSelectorState(): AutoSelectorViewState {
  return {
    available: false,
    writesEnabled: false,
    offline: false,
    response: null,
    selectedIndex: null,
    busy: false,
    pendingRequestId: null,
    pendingSinceMs: null,
    feedbackError: '',
    feedbackNote: ''
  };
}

export function isInteractiveAutoState(state: AutoSelectorViewState|null|undefined): boolean {
  return Boolean(state && state.available && state.writesEnabled && state.response !== null);
}

export function selectedAutoRoutine(state: AutoSelectorViewState): AutoRoutineInfo|null {
  const response = state.response;
  if (!response || response.routines.length === 0) return null;
  const target = state.selectedIndex ?? response.requested_index ??
      (response.active_fresh ? response.active_index : response.default_index);
  return response.routines.find(r => r.index === target) ?? response.routines[0] ?? null;
}

export function autoGatePresentation(state: AutoSelectorViewState): GatePresentation {
  return classifyDisabledGate(state.response?.disabled_gate ?? null, {
    writesEnabled: state.writesEnabled,
    offline: state.offline
  });
}

// Reconciles requested vs actual autonomous routine index into one explicit
// operational badge (`Synced` vs `Pending #N` vs `Mismatch`).
export function reconcileAutoSelection(
    state: AutoSelectorViewState,
    snapshotRoutineIndex: number|null,
    nowMs: number): AutoReconciliation {
  const response = state.response;
  if (!response) {
    return {
      kind: 'unknown',
      label: 'No feedback',
      tone: 'neutral',
      detail: 'No auto selector state received'
    };
  }
  const nameOf = (index: number): string =>
      response.routines.find(r => r.index === index)?.name ?? `#${index}`;
  const actualIndex = response.active_fresh ? response.active_index : snapshotRoutineIndex;
  const reqIndex = response.requested_index;

  if (state.busy) {
    return {
      kind: 'pending',
      label: response.last_request_id > 0 ? `Pending #${response.last_request_id + 1}` : 'Pending',
      tone: 'warn',
      detail: 'Sending auto routine selection'
    };
  }
  if (reqIndex === null) {
    if (actualIndex !== null) {
      return {
        kind: 'synced',
        label: 'Synced',
        tone: 'good',
        detail: `Active: ${nameOf(actualIndex)}`
      };
    }
    return {
      kind: 'unknown',
      label: 'No feedback',
      tone: 'neutral',
      detail: 'Waiting for autonomous node state'
    };
  }
  if (actualIndex !== null && actualIndex === reqIndex) {
    return {
      kind: 'synced',
      label: 'Synced',
      tone: 'good',
      detail: response.last_request_id > 0 ?
          `Confirmed #${response.last_request_id}: ${nameOf(actualIndex)}` :
          `Confirmed: ${nameOf(actualIndex)}`
    };
  }
  const isFreshPending = state.pendingRequestId !== null &&
      state.pendingRequestId === response.last_request_id &&
      state.pendingSinceMs !== null &&
      (nowMs - state.pendingSinceMs) < AUTO_PENDING_MISMATCH_MS;
  if (isFreshPending || (actualIndex === null && response.last_request_id > 0)) {
    return {
      kind: 'pending',
      label: `Pending #${response.last_request_id}`,
      tone: 'warn',
      detail: `Requested ${nameOf(reqIndex)}, waiting for robot confirmation`
    };
  }
  return {
    kind: 'mismatch',
    label: 'Mismatch',
    tone: 'bad',
    detail: `Requested ${nameOf(reqIndex)}, actual ${actualIndex !== null ? nameOf(actualIndex) : 'unknown'}`
  };
}

export function formatStartPose(pose: StartPose): string {
  const yawDeg = pose.yaw_rad * RAD_TO_DEG;
  return `(${pose.x_m.toFixed(2)} m, ${pose.y_m.toFixed(2)} m, ${yawDeg.toFixed(0)}°)`;
}

// Renders the interactive auto selector block embedded inside `.w-routine`.
// Returns '' when read-only or unavailable so existing /drive rendering is
// 100% preserved.
export function renderAutoSelectorControls(
    state: AutoSelectorViewState|null|undefined,
    snapshotRoutineIndex: number|null,
    nowMs: number): string {
  if (!state || !isInteractiveAutoState(state) || !state.response) return '';
  const response = state.response;
  const gate = autoGatePresentation(state);
  const sync = reconcileAutoSelection(state, snapshotRoutineIndex, nowMs);
  const selected = selectedAutoRoutine(state);
  const disabledAttr = !gate.canWrite || state.busy ? ' disabled' : '';
  const stepDisabledAttr = !gate.canWrite || state.busy || response.routines.length <= 1 ?
      ' disabled' : '';

  const gateDetail = gate.kind !== 'ready' && gate.detail ?
      ` <span class="auto-gate-detail">${esc(gate.detail)}</span>` : '';

  const statusRow =
      `<div class="auto-status-row" aria-live="polite">` +
      `<span class="tag tag-${gate.tone} auto-gate-tag" title="${esc(gate.detail)}">${esc(gate.label)}</span>` +
      `<span class="tag tag-${sync.tone} auto-sync-tag" title="${esc(sync.detail)}">${esc(sync.label)}</span>` +
      gateDetail +
      `</div>`;

  let controls = '';
  if (response.routines.length === 0) {
    controls = '<div class="auto-empty">No autonomous routines configured</div>';
  } else {
    const options = response.routines.map(r => {
      const isSelected = selected !== null && r.index === selected.index;
      return `<option value="${r.index}"${isSelected ? ' selected' : ''}>${esc(r.name)}</option>`;
    }).join('');
    controls =
        `<div class="auto-controls">` +
        `<button type="button" class="auto-btn auto-prev" data-auto-action="prev" ` +
        `aria-label="Previous auto routine"${stepDisabledAttr}>Prev</button>` +
        `<select class="auto-select" data-auto-action="select" ` +
        `aria-label="Autonomous routine"${disabledAttr}>${options}</select>` +
        `<button type="button" class="auto-btn auto-next" data-auto-action="next" ` +
        `aria-label="Next auto routine"${stepDisabledAttr}>Next</button>` +
        `</div>`;
  }

  let seedSlot = '<div class="auto-seed-slot"></div>';
  if (selected && selected.start_pose !== null) {
    seedSlot =
        `<div class="auto-seed-slot">` +
        `<button type="button" class="auto-btn auto-seed" data-auto-action="seed"${disabledAttr}>` +
        `Seed Pose</button>` +
        `<span class="auto-pose-hint">${esc(formatStartPose(selected.start_pose))}</span>` +
        `</div>`;
  }

  const feedbackClass = state.feedbackError ? 'auto-feedback auto-feedback-error' :
      state.feedbackNote ? 'auto-feedback auto-feedback-note' : 'auto-feedback';
  const feedbackText = state.feedbackError || state.feedbackNote;
  const feedback =
      `<div class="${feedbackClass}" role="status" aria-live="polite">${esc(feedbackText)}</div>`;

  return `<div class="auto-selector" data-auto-selector="interactive">` +
      statusRow + controls + seedSlot + feedback +
      `</div>`;
}

// Updates an existing interactive `.w-routine` element in-place so 100 ms
// telemetry paints never destroy `<select>` dropdowns or steal keyboard focus.
// Returns true when patched in place, or false when the caller should fall back
// to full element replacement (e.g. non-routine widget or read-only switch).
export function patchRoutineElement(previous: Element, nextHtml: string): boolean {
  if (!previous.classList.contains('w-routine') ||
      !previous.querySelector('[data-auto-selector="interactive"]')) {
    return false;
  }
  const doc = previous.ownerDocument;
  if (!doc) return false;
  const template = doc.createElement('template');
  template.innerHTML = nextHtml;
  const next = template.content.firstElementChild;
  if (!next || !next.classList.contains('w-routine') ||
      !next.querySelector('[data-auto-selector="interactive"]')) {
    return false;
  }

  if (previous.className !== next.className) previous.className = next.className;

  // Sync header STALE tag without replacing <h2>.
  const prevHeader = previous.querySelector(':scope > header');
  const nextHeader = next.querySelector(':scope > header');
  if (prevHeader && nextHeader) {
    const prevStale = prevHeader.querySelector('.tag-stale');
    const nextStale = nextHeader.querySelector('.tag-stale');
    if (nextStale && !prevStale) prevHeader.appendChild(nextStale.cloneNode(true));
    else if (!nextStale && prevStale) prevStale.remove();
  }

  const syncInner = (selector: string) => {
    const prevEl = previous.querySelector(selector);
    const nextEl = next.querySelector(selector);
    if (!prevEl || !nextEl) return false;
    if (prevEl.className !== nextEl.className) prevEl.className = nextEl.className;
    if (prevEl.innerHTML !== nextEl.innerHTML) prevEl.innerHTML = nextEl.innerHTML;
    return true;
  };

  if (!syncInner('.big.routine')) return false;
  // Phase line is optional depending on widget config.
  const prevPhase = previous.querySelector('.auto-phase');
  const nextPhase = next.querySelector('.auto-phase');
  if (Boolean(prevPhase) !== Boolean(nextPhase)) return false;
  if (prevPhase && nextPhase && prevPhase.innerHTML !== nextPhase.innerHTML) {
    prevPhase.innerHTML = nextPhase.innerHTML;
  }
  if (!syncInner('.auto-status-row')) return false;
  if (!syncInner('.auto-feedback')) return false;

  // Sync Prev / Next / Select without recreating nodes.
  const prevSelect = previous.querySelector<HTMLSelectElement>('select.auto-select');
  const nextSelect = next.querySelector<HTMLSelectElement>('select.auto-select');
  if (Boolean(prevSelect) !== Boolean(nextSelect)) return false;
  if (prevSelect && nextSelect) {
    const prevOpts = [...prevSelect.options].map(o => `${o.value}\u0000${o.text}`).join('\u0001');
    const nextOpts = [...nextSelect.options].map(o => `${o.value}\u0000${o.text}`).join('\u0001');
    if (prevOpts !== nextOpts) {
      prevSelect.innerHTML = nextSelect.innerHTML;
    }
    prevSelect.disabled = nextSelect.disabled;
    const desired = nextSelect.querySelector('option[selected]')?.getAttribute('value') ??
        nextSelect.value;
    if (doc.activeElement !== prevSelect && prevSelect.value !== desired) {
      prevSelect.value = desired;
    }
    for (const cls of ['.auto-prev', '.auto-next']) {
      const prevBtn = previous.querySelector<HTMLButtonElement>(cls);
      const nextBtn = next.querySelector<HTMLButtonElement>(cls);
      if (prevBtn && nextBtn) prevBtn.disabled = nextBtn.disabled;
    }
  } else if (!syncInner('.auto-empty')) {
    return false;
  }

  // Sync Seed Pose slot while preserving the button element when already present.
  const prevSeedSlot = previous.querySelector('.auto-seed-slot');
  const nextSeedSlot = next.querySelector('.auto-seed-slot');
  if (!prevSeedSlot || !nextSeedSlot) return false;
  const prevSeedBtn = prevSeedSlot.querySelector<HTMLButtonElement>('.auto-seed');
  const nextSeedBtn = nextSeedSlot.querySelector<HTMLButtonElement>('.auto-seed');
  if (prevSeedBtn && nextSeedBtn) {
    prevSeedBtn.disabled = nextSeedBtn.disabled;
    const prevHint = prevSeedSlot.querySelector('.auto-pose-hint');
    const nextHint = nextSeedSlot.querySelector('.auto-pose-hint');
    if (prevHint && nextHint && prevHint.textContent !== nextHint.textContent) {
      prevHint.textContent = nextHint.textContent;
    }
  } else if (prevSeedSlot.innerHTML !== nextSeedSlot.innerHTML) {
    prevSeedSlot.innerHTML = nextSeedSlot.innerHTML;
  }

  return true;
}

// Stateful REST controller for /drive's auto selector. No internal timers or
// DOM references: `main.ts` schedules polling and dispatches click/change
// events, while unit tests drive it deterministically with fake fetch & clock.
export class AutoSelectorController {
  private state: AutoSelectorViewState = initialAutoSelectorState();
  private pollEnabled = true;
  private pollSeq = 0;
  private inFlightPoll = false;

  constructor(
      private readonly fetchFn: AutoFetchFn,
      private readonly now: () => number,
      private readonly onChange: () => void,
      private readonly baseUrl = '') {}

  get snapshot(): AutoSelectorViewState {
    return this.state;
  }

  get shouldPoll(): boolean {
    return this.pollEnabled;
  }

  // Periodic background poll: skips if a poll is already in flight so slow
  // links never stack overlapping GET /api/auto requests.
  pollTick() {
    if (!this.pollEnabled || this.inFlightPoll) return;
    void this.refresh();
  }

  // Re-probes /api/auto after a WebSocket reconnect or session change so a
  // restarted bridge that flipped --allow-disabled-writes is discovered.
  resetForReconnect() {
    this.pollEnabled = true;
    void this.refresh();
  }

  async refresh(): Promise<void> {
    this.inFlightPoll = true;
    const seq = ++this.pollSeq;
    try {
      const response = await this.fetchFn(`${this.baseUrl}/api/auto`, {cache: 'no-store'});
      if (seq !== this.pollSeq) return;
      if (!response.ok) {
        if (this.state.writesEnabled) {
          this.setState({...this.state, offline: true});
        } else {
          // 404 or disabled endpoint on initial probe: stay strictly read-only
          // and stop polling until reconnect.
          this.pollEnabled = false;
          this.setState({...initialAutoSelectorState()});
        }
        return;
      }
      const raw: unknown = await response.json();
      if (seq !== this.pollSeq) return;
      const parsed = parseAutoStateResponse(raw);
      if (!parsed) {
        if (this.state.writesEnabled) {
          this.setState({
            ...this.state,
            offline: true,
            feedbackError: 'Malformed /api/auto payload'
          });
        }
        return;
      }
      if (!parsed.writes_enabled) {
        this.pollEnabled = false;
        this.setState({
          ...initialAutoSelectorState(),
          response: parsed
        });
        return;
      }
      const synced = parsed.active_fresh && parsed.requested_index !== null &&
          parsed.active_index === parsed.requested_index;
      const nextSelected = this.state.busy ? this.state.selectedIndex :
          (parsed.requested_index ??
           (parsed.active_fresh ? parsed.active_index : parsed.default_index));
      this.setState({
        ...this.state,
        available: true,
        writesEnabled: true,
        offline: false,
        response: parsed,
        selectedIndex: nextSelected,
        pendingRequestId: synced ? null : this.state.pendingRequestId,
        pendingSinceMs: synced ? null : this.state.pendingSinceMs
      });
    } catch {
      if (seq !== this.pollSeq) return;
      if (this.state.writesEnabled) {
        this.setState({...this.state, offline: true});
      }
    } finally {
      if (seq === this.pollSeq) this.inFlightPoll = false;
    }
  }

  async select(routineIndex: number, seedPose = false): Promise<boolean> {
    const response = this.state.response;
    if (!this.state.writesEnabled || !response) return false;
    const gate = autoGatePresentation(this.state);
    if (!gate.canWrite) {
      this.setState({
        ...this.state,
        feedbackError: gate.detail || gate.label,
        feedbackNote: ''
      });
      return false;
    }
    if (this.state.busy) return false;
    const target = response.routines.find(r => r.index === routineIndex);
    if (!target) {
      this.setState({
        ...this.state,
        feedbackError: `Unknown routine index ${routineIndex}`,
        feedbackNote: ''
      });
      return false;
    }
    if (seedPose && target.start_pose === null) {
      this.setState({
        ...this.state,
        feedbackError: `${target.name} has no start pose to seed`,
        feedbackNote: ''
      });
      return false;
    }

    this.setState({
      ...this.state,
      selectedIndex: routineIndex,
      busy: true,
      feedbackError: '',
      feedbackNote: ''
    });

    try {
      const http = await this.fetchFn(`${this.baseUrl}/api/auto/select`, {
        method: 'POST',
        headers: {'Content-Type': 'application/json'},
        body: JSON.stringify({routine_index: routineIndex, seed_pose: seedPose})
      });
      let body: unknown = null;
      try {
        body = await http.json();
      } catch {
        body = null;
      }

      if (http.ok) {
        const ok = parseAutoSelectSuccess(body);
        if (!ok) {
          this.setState({
            ...this.state,
            busy: false,
            feedbackError: 'Unexpected /api/auto/select response'
          });
          return false;
        }
        const current = this.state.response ?? response;
        this.setState({
          ...this.state,
          offline: false,
          busy: false,
          selectedIndex: ok.requested_index,
          pendingRequestId: ok.request_id,
          pendingSinceMs: this.now(),
          feedbackError: '',
          feedbackNote: ok.seed_pose ? `Seeded pose for ${target.name} (#${ok.request_id})` : '',
          response: {
            ...current,
            disabled_gate: ok.disabled_gate,
            requested_index: ok.requested_index,
            last_request_id: ok.request_id
          }
        });
        void this.refresh();
        return true;
      }

      const err = parseWriteError(body);
      const nextGate: DisabledGate|undefined = err?.disabled_gate;
      if (http.status === 405) {
        this.pollEnabled = false;
        this.setState({
          ...initialAutoSelectorState(),
          feedbackError: err?.error ?? 'Auto selection is read-only'
        });
        return false;
      }
      const current = this.state.response ?? response;
      this.setState({
        ...this.state,
        busy: false,
        feedbackError: err?.error ?? `Selection refused (HTTP ${http.status})`,
        feedbackNote: '',
        response: nextGate ? {...current, disabled_gate: nextGate} : current
      });
      return false;
    } catch {
      this.setState({
        ...this.state,
        offline: true,
        busy: false,
        feedbackError: 'Cannot reach bridge to select routine',
        feedbackNote: ''
      });
      return false;
    }
  }

  async step(delta: -1|1): Promise<boolean> {
    const routines = this.state.response?.routines ?? [];
    if (routines.length <= 1) return false;
    const current = selectedAutoRoutine(this.state);
    const pos = current ? routines.findIndex(r => r.index === current.index) : 0;
    const nextIdx = (pos + delta + routines.length) % routines.length;
    return this.select(routines[nextIdx].index, false);
  }

  async seedCurrentPose(): Promise<boolean> {
    const current = selectedAutoRoutine(this.state);
    if (!current || current.start_pose === null) return false;
    return this.select(current.index, true);
  }

  private setState(next: AutoSelectorViewState) {
    this.state = next;
    this.onChange();
  }
}
