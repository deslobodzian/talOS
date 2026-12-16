// The driver dashboard page (drive.html, served at /drive): loads the layout
// from /drive/layout.json and the session's field from /manifest.json,
// holds one /drive feed socket through DriveModel
// and redraws every RENDER_MS and at each freshness deadline (DrawSchedule).
// Everything it loads comes from the bridge that served it; it keeps nothing
// in browser storage.

import './drive.css';

import {AUTO_POLL_INTERVAL_MS, AutoSelectorController, patchRoutineElement, selectedAutoRoutine} from './auto_selector';
import {DriveModel, type DriveSocket, RECONNECT_MS, RENDER_MS} from './feed';
import {type Layout, parseLayout, trackedChannels} from './layout';
import {fetchAndParseLayout, LayoutReloader, loadField} from './reload';
import {DrawSchedule, esc, gridStyle, METRICS, outOfView, outOfViewText, Painter, patchFieldElement, renderGridWidgets, renderShell, renderStatus, type Surface} from './view';

const root = document.getElementById('drive')!;
const now = () => performance.now();

async function loadLayout(): Promise<Layout> {
  for (;;) {
    try {
      const response = await fetch('/drive/layout.json', {cache: 'no-store'});
      if (response.ok) return parseLayout(await response.json());
      root.innerHTML = `<p class="loading">No dashboard layout from the bridge (HTTP ${response.status}); ` +
          'set [studio] dashboard in robot.toml. Retrying.</p>';
    } catch (error) {
      root.innerHTML = `<p class="loading">Cannot load the dashboard layout: ${esc(String(error))}. Retrying.</p>`;
    }
    await new Promise(resolve => setTimeout(resolve, RECONNECT_MS));
  }
}

async function run() {
  let layout = await loadLayout();
  document.title = `${layout.title} · talOS`;
  const scheme = location.protocol === 'https:' ? 'wss:' : 'ws:';
  const model = new DriveModel(`${scheme}//${location.host}/drive`,
                               // A WebSocket's handlers take an Event the model does not read.
                               url => new WebSocket(url) as unknown as DriveSocket,
                               trackedChannels(layout), layout);
  model.clock = now;
  root.innerHTML = renderShell(layout);
  const titleEl = root.querySelector<HTMLElement>('.top h1')!;
  const status = root.querySelector('.status-slot')!;
  const drawError = root.querySelector('.draw-error')!;
  const grid = root.querySelector<HTMLElement>('.grid')!;
  const body = (e: Element) => e.querySelector<HTMLElement>('.body');
  // Each list widget's body shows whole rows only: its height snapped to a
  // multiple of the row height, from the space its cell leaves it.
  const fit = (list: Element) => {
    const b = body(list);
    if (!b || !list.querySelector('.out-of-view')) return;
    const room = list.clientHeight - 2 * METRICS.cell_pad_y - METRICS.header;
    const height = `${Math.max(1, Math.floor(room / METRICS.row)) * METRICS.row}px`;
    if (b.style.height !== height) {
      b.style.flex = 'none';
      b.style.height = height;
    }
  };
  const surface: Surface<Element> = {
    status: html => {
      status.innerHTML = html;
    },
    drawError: html => {
      drawError.innerHTML = html;
    },
    create: html => {
      const template = document.createElement('template');
      template.innerHTML = html;
      return template.content.firstElementChild!;
    },
    patch: (previous, nextHtml) =>
        patchRoutineElement(previous, nextHtml) || patchFieldElement(previous, nextHtml),
    put: (_index, next, previous) => {
      if (previous) grid.replaceChild(next, previous);
      else grid.appendChild(next);
    },
    remove: (_index, previous) => {
      previous.remove();
    },
    fit,
    scrollTop: e => body(e)?.scrollTop ?? 0,
    // The browser clamps it to what the body, as now sized, can scroll.
    setScrollTop: (e, top) => {
      const b = body(e);
      if (b) b.scrollTop = top;
    },
    errored: on => {
      grid.classList.toggle('errored', on);
    }
  };
  // Each list widget's heading says how many rows are out of view, measured
  // here where the rows are laid out (outOfView does the counting), after
  // each paint, scroll and resize (which also refits the body).
  const countOutOfView = () => {
    for (const list of grid.querySelectorAll<HTMLElement>('.w')) {
      const badge = list.querySelector('.out-of-view'), b = body(list);
      if (!badge || !b) continue;
      fit(list);
      let text = '';
      if (b.scrollHeight > b.clientHeight) {
        const origin = b.getBoundingClientRect().top - b.scrollTop;
        const tops = [...b.querySelectorAll('li')].map(li => li.getBoundingClientRect().top - origin);
        text = outOfViewText(outOfView(tops, METRICS.row, b.clientHeight, b.scrollTop));
      }
      if (badge.textContent !== text) badge.textContent = text;
    }
  };
  grid.addEventListener('scroll', countOutOfView, {capture: true, passive: true});
  window.addEventListener('resize', countOutOfView);
  // A drawing fault must not stop the page or leave the grid looking
  // current: Painter keeps the status line visible, shows DRAWING ERROR, and
  // marks the grid until a good draw. A failed /drive/layout.json reload
  // similarly keeps the status line live, shows LAYOUT ERROR, and marks the
  // grid until a reload succeeds.
  const hasRoutineWidget = (l: Layout) => l.widgets.some(w => w.kind === 'routine');
  let schedule: DrawSchedule;
  const autoSelector = new AutoSelectorController(
      (url, init) => fetch(url, init), now, () => schedule.frame());
  const painter = new Painter(surface);
  const reloader = new LayoutReloader(
      layout,
      signal => fetchAndParseLayout(
          (url, init) => fetch(url, init), '/drive/layout.json', signal),
      {
        setTimeout: (fn, ms) => window.setTimeout(fn, ms),
        clearTimeout: handle => window.clearTimeout(handle)
      },
      {
        isConnected: () => model.connection === 'open',
        onLayout: (next, changed) => {
          if (changed) {
            layout = next;
            model.setLayout(trackedChannels(next), next);
            document.title = `${next.title} · talOS`;
            titleEl.textContent = next.title;
            grid.setAttribute('style', gridStyle(next));
            painter.clearWidgets();
            if (hasRoutineWidget(next)) autoSelector.resetForReconnect();
          }
          schedule.frame();
        },
        onError: () => {
          schedule.frame();
        }
      });
  // A reconnect or a new session may be another config's: its field is
  // read again with its layout.
  model.onLayoutCheck = reason => {
    reloader.trigger(reason);
    if (reason !== 'dictionary') {
      void loadField(model).then(() => schedule.frame());
      if (hasRoutineWidget(layout)) autoSelector.resetForReconnect();
    }
  };
  model.onDisconnect = () => reloader.cancelPending();

  schedule = new DrawSchedule(model, t => {
    painter.paint(
        () => {
          model.tick(t);
          return renderStatus(model, t, layout.skipped);
        },
        () => renderGridWidgets(layout, model, t, autoSelector.snapshot),
        reloader.error);
    countOutOfView();
  }, {
    now,
    wall: () => Date.now(),
    setTimeout: (fn, ms) => window.setTimeout(fn, ms),
    clearTimeout: handle => window.clearTimeout(handle)
  });
  root.addEventListener('click', event => {
    if (!(event.target instanceof Element)) return;
    if (event.target.closest('[data-action="reconnect"]')) {
      model.reconnect(now());
      schedule.frame();
      return;
    }
    const autoBtn = event.target.closest<HTMLElement>('[data-auto-action]');
    const action = autoBtn?.getAttribute('data-auto-action');
    if (action === 'prev') void autoSelector.step(-1);
    else if (action === 'next') void autoSelector.step(1);
    else if (action === 'seed') void autoSelector.seedCurrentPose();
  });
  root.addEventListener('change', event => {
    if (!(event.target instanceof HTMLSelectElement)) return;
    if (event.target.getAttribute('data-auto-action') !== 'select') return;
    const selectEl = event.target;
    const routineIndex = Number.parseInt(selectEl.value, 10);
    if (!Number.isInteger(routineIndex)) return;
    void autoSelector.select(routineIndex, false).then(ok => {
      if (!ok) {
        const current = selectedAutoRoutine(autoSelector.snapshot);
        if (current !== null) selectEl.value = String(current.index);
      }
    });
  });
  // A background tab's timers run at most once a second: on its return the
  // page draws at once rather than show a frame up to 1 s old as current.
  document.addEventListener('visibilitychange', () => {
    schedule.frame();
    if (document.visibilityState === 'visible' && hasRoutineWidget(layout) &&
        autoSelector.shouldPoll) {
      void autoSelector.refresh();
    }
  });
  model.start(now());
  schedule.frame();
  void loadField(model).then(() => schedule.frame());
  if (hasRoutineWidget(layout)) void autoSelector.refresh();
  setInterval(() => schedule.frame(), RENDER_MS);
  setInterval(() => {
    if (hasRoutineWidget(layout) && document.visibilityState !== 'hidden') {
      autoSelector.pollTick();
    }
  }, AUTO_POLL_INTERVAL_MS);
}

void run();
