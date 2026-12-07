# Studio

talOS Studio is a browser telemetry viewer with panel modules and a persistent
workspace.

## Pages and panels

The first-launch pages are defined in [`src/layout/presets.ts`](src/layout/presets.ts):

| Page | Panels |
|---|---|
| Robot | Robot, Field, Events |
| Vision | Vision, Field |
| Mechanisms | Subsystems, Plot |
| Hardware | Hardware link, Events |
| System | System, Session, Health, Timing |
| Signals | Plot, Inspector |

Spatial (Field, 3D Viewport) and Tools (Agent, Frames) are additional presets.
The complete panel list is [`src/panels/registry.ts`](src/panels/registry.ts).

## Frontend structure

- [`src/worker.ts`](src/worker.ts) owns telemetry decoding, the jitter buffer,
  timeline, playback cursor and queries through the [agent RPC surface](agent/README.md).
- [`src/data/store.ts`](src/data/store.ts) holds the columnar render cache.
- [`src/data/studio.ts`](src/data/studio.ts) provides the worker-backed or static
  Studio context; [`src/data/hooks.ts`](src/data/hooks.ts) exposes React bindings.
- Panels read through a [`DataSource`](src/data/source.ts): `LiveSource` (the
  worker and store above) or, while a recording is open,
  [`RecordedSource`](src/data/recorded.ts) over the
  [review API](src/data/review.ts). One source is shown at a time.
- [`src/shell/`](src/shell/) renders the workspace and connection controls.
- [`src/layout/tree.ts`](src/layout/tree.ts) implements workspace operations.
  [`src/layout/workspace.ts`](src/layout/workspace.ts) persists the workspace in
  `localStorage` under `talos-studio-workspace`.

### Freshness

[`src/data/freshness.ts`](src/data/freshness.ts) marks a reading stale at age
>= 1 second, or when its sample timestamp or reading clock is unknown.
The system graph is stale while disconnected or when the bridge has said
nothing about it (a whole graph, an update, or a notice that the radio budget
deferred one) for 1 second. A bridge whose system graph `version` is not the
page's (`SYSTEM_GRAPH_VERSION` in [`src/system.ts`](src/system.ts); a page and
a bridge of different builds) is not stale: the page shows no graph and names
both versions, since it cannot read that bridge's updates.
[`src/data/studio.ts`](src/data/studio.ts) also invalidates the live clock and
system graph when the worker has posted nothing for one second.

Link-age warning thresholds are named in [`src/data/robot.ts`](src/data/robot.ts):
`LINK_AGE_WARN_US` (200 ms) warns on sustained link lag in the status strip and
Robot panel, while `HARDWARE_STATE_AGE_WARN_US` (20 ms) warns on finer per-tick
RoboRIO state lag in the Hardware link panel. When a channel is `STALE`, the
status strip mutes healthy green (`ok`) items such as `Enabled` to the neutral
`stale` tone alongside `· STALE`, while panel stats (`ChannelStat`, e.g. the
Robot panel's `Enabled` reading) switch to `warn`.

### Producer restarts

A new telemetry `stream_id` is a restarted producer. Within one launcher
session the history continues across it, in the worker and in the headless
agent alike ([`src/history.ts`](src/history.ts)): channels are matched by name,
each frame keeps the dictionary it was decoded against, and an export carries
each stream's dictionary. A "Producer restarted" event marks the boundary,
plot lines and Driver Station mode bands break there, and detected events and
the session manifest baseline are kept, so a restart counted in the manifest
is still reported. The session is the one the system graph's live registry
row for the publisher of the bridge's telemetry topic carries
(`telemetrySession` in [`src/system.ts`](src/system.ts)); the manifest cannot
say, because a bridge serves the manifest file it was started with. A graph
naming another session replaces the history, keeping only a stream that
started after the old session was last seen; frames of a stream retired that
way are ignored until another stream appears. A new stream whose timestamps
start behind the history (a simulated or replayed clock) also replaces it.
With no graph naming the session (no registry), a restart always continues it.

### Alerts

An alert channel is one the telemetry dictionary marks with a level
(`ChannelInfo.alert`). The Robot panel's Alerts card lists the alerts active
at the cursor by level, then name, each tagged with its level as a word and a
glyph, and below them every alert raised since the current match began, with
when it was first raised and how many times. A channel with no reading is
neither active nor clear. The telemetry worker feeds every ordered frame to
`AlertTracker` ahead of `WorkerUpdateStream` and posts the resulting latch to
the store, so it spans more than the retained history, survives UI stalls that
drop buffered frames, and holds as of the newest frame; a new connection, demo
or import clears it. When a match begins, and what the model
guarantees for a short activation, is in
[`src/data/alerts.ts`](src/data/alerts.ts). The demo cycles through numbered
matches with one alert of each level.

### Field outline

The Field panel, the 3D Viewport's floor and the driver dashboard's `field`
widget draw the field at the size `robot.toml`'s `[field]` gives (`length_m`
along x, `width_m` along y, origin at the corner; REQ-DEV-51), which reaches
them as the session manifest's
[`field`](../talOS/launcher/README.md#session-manifest), live from the bridge's
`/manifest.json` and from a recording's manifest. With no `[field]` (or no
manifest) none of them draws an outline: the Field panel and the dashboard
widget draw a metre grid and the origin's axes, their whole view fitted to the
poses and trails shown with a 0.5 m margin, at least 4 m on a side, and the 3D
Viewport a 20 m metre grid around the origin with its axes and no floor slab.
Studio holds no field size of its own.

### System view

The System panel's node cards
([`src/panels/system/NodeCard.tsx`](src/panels/system/NodeCard.tsx)) show
each node's liveness, cadence and dispatch count, a badge per nonzero
delivery counter, and who drives its subsystem: each Target's selected
source, `none` when its last `get()` returned null. While a live node's
`update()` sets outputs with no live target, so the devices flush sends them
neutral (the registry row's `outputs_held`;
"Why an output stays neutral" in the guide's
[Targets](../docs/NODE_DEVELOPMENT_GUIDE.md#targets)),
the card reads `driven by none · outputs held: no live target`, for a node
without Targets too, with what to do beneath; an idle node that sets nothing
reads only `none`. The node's wiring view shows the same line.

## Driver dashboard

The page the drive team watches during a match: `drive.html`, served by the
bridge at `/drive` (REQ-OPS-34). It draws the layout `[studio] dashboard` names
(`/drive/layout.json`, widget kinds in the
[telemetry README](../talOS/telemetry/README.md#dashboard-layout)) from the
`/drive` feed ([bridge README](bridge/README.md#driver-dashboard-feed)). It is
plain TypeScript with no React, a second entry of the same Vite build
([`vite.config.mjs`](vite.config.mjs)), so it loads about 63 kB
(`assets/drive-*.js`, `assets/drive-*.css` and the chunk it shares with
Studio, `assets/geometry-*.js`: field geometry, the telemetry decoder and the
alert model) and makes no request beyond
the bridge. Light and dark follow the browser's colour scheme.

- [`src/drive/feed.ts`](src/drive/feed.ts) (`DriveModel`) holds the one socket,
  decodes the feed with Studio's `TelemetryDecoder`, latches alerts with
  `AlertTracker`, and names the failed link. It has no timers or DOM: the page
  calls `tick(now)` every 100 ms.
- [`src/drive/view.ts`](src/drive/view.ts) renders each widget as HTML text,
  and its `Painter` replaces only a widget whose text changed;
  [`src/drive/reload.ts`](src/drive/reload.ts) (`LayoutReloader`) re-fetches
  `/drive/layout.json` on reconnect and mid-connection session/dictionary
  changes, and its `loadField` reads the session's field from the bridge's
  `/manifest.json` for the `field` widget (see [Field outline](#field-outline)),
  where only the latest request may set it;
  [`src/drive/main.ts`](src/drive/main.ts) loads the layout, gives the painter
  the page's elements and calls `loadField` at load and again on each
  reconnect and new session.

What it shows (REQ-OPS-36, REQ-OPS-37, REQ-OPS-38):

- Every value is current only while a new telemetry tick (a `sequence_id`
  that advanced) arrived on the current connection within 300 ms; otherwise
  its widget is dimmed, struck through and tagged STALE. The page draws at
  that deadline itself (a timer re-armed at every draw, 1 ms after it, plus
  the browser's timer lateness), not only every 100 ms. Against REQ-OPS-36's
  500 ms from the producer's last tick: the bridge delivers that tick up to
  its 100 ms heartbeat late, then 300 ms, plus the network's delay. The page
  also draws at once when its tab returns to view (a background tab's timers
  run at most once a second), and when the wall clock moved more than 300 ms
  further than the page's monotonic clock between two draws (a laptop that
  slept) it shows every value stale, status TELEMETRY `the page missed
  time`, until a new tick. A channel never received reads "no data", never
  zero.
- The first tick a connection brings never counts: it is the bridge's
  connect-time keyframe, which repeats the newest tick the bridge holds,
  however old. So a reload or a reconnect shows the keyframe's values tagged
  STALE, with the status line on CONNECTING (`Connected, waiting for a new
  tick`), until the next update of a newer tick makes them current. From a
  live producer that update follows the keyframe within one update interval
  when a value changed, else with the bridge's 100 ms heartbeat (which
  restamps the newest tick): within 100 ms on the competition layout fixture
  (`tests/drive_layout_competition.json`, `update_hz`
  20). With none 300 ms after the keyframe the status line reads TELEMETRY.
- One status line names the failed link, upstream first: the dashboard to
  bridge link (no socket, or nothing heard for 500 ms), a refused launch
  (LAUNCH REFUSED, with the launcher's reason, over the whole grid: the
  bridge's `talos.drive.summary` carries `launch_refused` in its
  [refusal mode](bridge/README.md#driver-dashboard-feed)), telemetry (messages
  but no new tick; or none 1.5 s after connecting, the time a refilling bucket
  may take to send the dictionary, which until then reads as connecting), then
  the hardware bridge (HARDWARE BRIDGE: no `/hw/status` sample, so
  `hardware_node` on the main processor publishes nothing), protocol mismatch
  (PROTOCOL MISMATCH: `hw/status/alert_error_protocol_mismatch`, checked before
  link lost so a partial deploy is named instead of a generic lost link) and
  the RoboRIO link (`hw/status/alert_error_link_lost`). It judges those only
  when the feed carries those channels, which it does whenever the dictionary
  has them (`/drive/layout.json` lists both in `"channels"` whatever the
  widgets); a graph without the hardware bridge has no such channels and
  reports none.
- A widget drawing error keeps the top status line live, keeps the last grid,
  marks every widget stale with a dashed red border, and shows a `DRAWING ERROR`
  row beneath the status line until a draw succeeds (if drawing the status line
  itself throws, `DRAWING ERROR` replaces the status line).
- On every WebSocket reconnect (and on a mid-connection session or telemetry
  dictionary/stream change), `/drive/layout.json` is re-fetched with
  `cache: 'no-store'`. An unchanged layout keeps the existing grid elements and
  list scroll positions; an edited layout updates the title, grid, widgets,
  tracked histories and carried-channel mask in place without losing latched
  alerts or forcing a page reload. If a layout reload fetch or validation
  fails, the page fails closed: it keeps the top status line live, shows a
  `LAYOUT ERROR` row naming the error, marks and freezes the previous grid
  until a reload succeeds, and retries every 1 s (backing off to 5 s after 3
  consecutive failures, and pausing while disconnected or replaced).
- On a close or error it reconnects every 1 s, one socket at a time: each
  attempt starts 1 s after the previous one started, so a connect that has
  not opened by then is abandoned for the next, and a socket silent for 2 s
  counts as an error. After close 4000 it shows that another dashboard
  replaced it and reconnects only when Reconnect is pressed. The drive
  summary from a previous connection reads STALE until the new one sends its
  own.
- Alerts: active ones error first, each with its level as a word, and every
  alert raised this match with its count. The routine widget names the routine
  from the channel's labels, or `routine #N` out of range. Subsystems lists
  the drive summary's nodes, each with one state word, the most severe:
  `FAILING` (quarantined: the launcher paused its restarts, so it is not
  running), `unknown` when the registry could not be read, `DOWN`, `HELD`
  (alive, `outputs_held`: the devices flush is holding outputs with no live
  target), `UP`.
  A widget whose `nodes` names them lists exactly those, one the summary
  does not list reading `unknown`. Failed nodes come first (critical ones
  before others), then one holding outputs (`HELD`), one missing from the
  summary, one driving from a target lane, critical ones, and the rest.
- Lists (subsystems, checks, alerts) never hide a row: rows are 22 px, in as
  many columns as the cell's width holds (subsystems at least 140 px wide,
  checks 220 px), and a list that still overflows scrolls. A list's body is
  snapped to whole rows, so no row shows cut in half. A redraw keeps a list
  where it was scrolled (only a widget whose text changed is replaced, and
  its replacement takes the old scroll position), and the list's heading
  says how many rows are out of view, `3 above` or `+4 below`, measured in
  the page after each draw; a heading's session label ellipsizes and the
  heading itself never shrinks. No text is under 12 px. The box sizes are `METRICS` in
  `view.ts`, written on the page as the `--drive-*` properties `drive.css`
  reads; `listRowsFit` computes from them that the competition layout fixture's subsystems
  cell holds 20 rows at 1366x768 (two columns of 10) and 18 at 1280x720
  (two of 9), and its pre-match cell 12 and 10. The
  [browser check](#driver-dashboard-in-a-browser) sees every subsystem row
  and check of a simulated bench session whole at both sizes, in a
  layout of its own. A row too narrow gives up its note (restarts, drives) first, then
  its name down to 64 px (ellipsized; the tooltip has the whole name and the
  note); its state word never shrinks or ellipsizes, so a column narrower than
  the name's floor, the gaps and the word cuts the word at the row's edge.
  With 8 px per character assumed (`GLYPH_PX`, a model), the competition
  layout's subsystems columns are 154 px (143 px at 1280x720) and the worst row, `FAILING` with a note, still shows 8
  characters of its name (7 at 1280x720), enough to tell
  `front_left_camera` from `front_right_camera`.
- A widget kind it does not draw is an "Unsupported widget" cell, and one
  with no cell the page can read is counted on the status line. A message
  that does not decode is counted on the status line (`N malformed messages
  counted`). A text message is then ignored. A binary message that fails to
  decode before any value page of the connection decoded and within 1.5 s of
  its opening (before the dictionary) waits out that 1.5 s grace; if a valid
  dictionary and value page arrive within the grace the connection recovers,
  otherwise the connection closes and reconnects once the 1.5 s grace passes
  (even if no further binary message arrives). A binary one after that grace
  with no value page decoded closes the connection and reconnects at once: the
  dictionary and a keyframe come within it, so the feed is one the page cannot
  read (a page from another bridge version fails every page, the dictionary
  included) or they were lost. So does a binary one after a value page decoded,
  since the updates carry only changes and a keyframe's first page clears every
  channel, so a lost page would leave a value wrong or absent. That close is
  the feed's fault, not the link's: the status line reads TELEMETRY
  `Telemetry feed could not be decoded: reload the page` until a later
  connection decodes a value page or stays open past 1.5 s without a binary
  message that fails to decode (one that fails within the 1.5 s keeps the line
  until the grace expires and closes the connection), and after 3 such closes
  in a row (each within
  10 s of its connection opening) attempts start 5 s apart instead of 1 s,
  so a feed that never decodes does not spend the slot's byte budget on a
  dictionary every second.

### Driver dashboard in a browser

`//studio:drive_browser_test` (e2e lane) checks the page as a browser lays it
out, which the unit tests' fake surface cannot. Its subject is the bench
robot's physics simulation with the Studio bridge and a dashboard of its own
([`tests/browser/robot.toml`](tests/browser/robot.toml), the bench's graph as
`robot_physics_sim.toml` runs it plus `[studio]`, and
[`tests/browser/dashboard.toml`](tests/browser/dashboard.toml), a 12x8 grid
filled except for its bottom-right 2x2 corner, its comment saying how many
of the session's subsystem rows each viewport fits; the config's
`//studio:browser_graph_test` and `//studio:browser_manifest_sync_test` keep
it launchable). It launches that on ports and a shared-memory namespace of its
own, opens `/drive` in the host's headless Chromium or Chrome and drives it
over the DevTools protocol with no dependency beyond Python
([`tests/browser/`](tests/browser/): `cdp.py` the client, `probe.js` the
checks run in the page, `watch.py` the file-change wait for `studio_bridge`'s
`http_port` in `manifest.json`; `//studio:browser_helpers_test` tests `children.py` and
`watch.py` on their own, in every lane). Once every subsystems row reads UP and the status line
reads OK, it asserts from the live DOM:

- at 1366x768 and 1280x720: the page does not scroll and no element extends
  past the viewport or is cut by an ancestor's overflow; every widget shows a
  value (no `no data`, `NO DATA`, `NO POSE` or `unknown`) and none reads
  STALE (the pre-match checks render whole; whether they pass is the
  simulator's data); every state word, tag and heading is whole, its text no
  wider than its box by even one 1/64 px layout unit; no text is under 12 px;
  the subsystems and checks lists fit without scrolling (that rows whose
  names differ only past the cell's width read differently is
  `tests/drive.test.ts`'s, on the competition layout: the bench has no such rows);
- at 1366x500 (subsystems scroll) and 1366x300 (alerts scroll): every visible
  row is whole and the heading's `N above` / `+N below` equals the rows the
  boxes show, after a scroll by script too; scrolled to the bottom and to the
  middle, the subsystems list keeps its `scrollTop` when SIGKILLing
  `swerve_module` (the launcher restarts it) changes that row; the list's
  heading and words are whole, and at 1280x720 the subsystems session label
  yields (ellipsizes) while the heading and out-of-view count stay whole;
- with the `telemetry` node SIGSTOPped, every widget but subsystems reads
  STALE (dimmed, struck-through, last value kept) past `STALE_MS` (300 ms) and
  within REQ-OPS-36's 500 ms of the producer's last tick at the latest
  (the page's `performance.now()` read just before the stop, plus one 10 ms
  producer period) and the status line reads TELEMETRY; a wall-clock jump past
  `STALE_MS` triggers sleep detection (every widget including subsystems
  stale) until a new tick arrives; returning from a hidden tab repaints
  synchronously inside `visibilitychange`; after SIGCONT the page is current
  again;
- live HTTP checks on `/drive`, `/`, hashed assets, `/drive/layout.json`, and
  `/drive/summary.json` confirm the served status codes, bodies, and
  `Cache-Control` headers.

Every wait is on an event (a file change, a DOM mutation, an animation
frame), bounded only against a hang. Studio uses `--studio-http-port 0` (its
OS-assigned port is read from `manifest.json`), while the launcher refuses
port 0 for the gateway link (`--remote-port`, `--local-port`), so the test
reserves those two ports and releases them before the launch; a member that
then cannot bind an explicit port fails the run at once, naming the port and
the member's log line. Any exit of the test,
SIGTERM from Bazel's timeout included, stops the session and the browser,
which run in sessions of their own. A failed check saves a screenshot and
the failing elements' CSS path, outerHTML and geometry (`<label>.png`,
`<label>.json`), and the session's logs, to the test's undeclared outputs
(`bazel-testlogs/studio/drive_browser_test/test.outputs/`), and prints their
paths; each layout viewport's screenshot (`layout-<size>-seen.png`) is kept
whatever the result.

It needs Chromium or Chrome on the host: `TALOS_BROWSER` (passed with
`--test_env=TALOS_BROWSER=/path`), else `chromium`, `chromium-browser`,
`google-chrome` or `google-chrome-stable` on the test's `PATH`, else macOS's
`/Applications/Google Chrome.app`. Without one it skips: Bazel reports a
skipped `py_test` as passed, so its log's `SKIPPED:` line names what it
looked for, and `--test_env=TALOS_REQUIRE_BROWSER=1` makes that a failure, as CI's Linux job and
`tools/prepush.sh` (where it finds a browser) set it
([TESTING.md §9](../docs/TESTING.md#9-lanes-and-ci)).

```sh
bazel test //studio:drive_browser_test --test_output=errors
```

## Add a panel

1. Write `src/panels/<id>/index.tsx`, exporting a
   [`PanelDefinition`](src/panels/types.ts). Keep persisted configuration as plain
   JSON; `parseConfig` must accept unknown input and return a valid configuration.

   ```tsx
   import {useChannelValue} from '../../data/hooks';
   import type {PanelDefinition} from '../types';

   function VoltagePanel() {
     const volts = useChannelValue('voltage');
     return <div className="voltage-panel">{volts ?? '—'} V</div>;
   }

   export const voltagePanel: PanelDefinition = {
     id: 'voltage',
     title: 'Voltage',
     category: 'Data',
     description: 'The robot bus voltage.',
     defaultConfig: {},
     parseConfig: () => ({}),
     component: VoltagePanel
   };
   ```

2. Add its import and array entry to `src/panels/registry.ts`. Set
   `recorded: true` once the panel renders from a recorded session (below);
   until then it shows that it is not available there.
3. Import panel-specific CSS from the module. Scope selectors under the panel's
   root class to avoid affecting other panels.

### Exports

An exported log is the telemetry format (`TLM3` pages) of the Studio that
wrote it, and only a Studio of the same format version imports it; an older
export is refused by name. A match from before a format change stays
readable through the nodes' event logs (`log_dump`), which are the complete
record, unlike the live view.

## Reviewing a recorded session

Studio opens a session the launcher recorded, through the review server
(`studio_review` in `studio/review`, which reads the session's event logs
directly; no conversion step). One command builds Studio and the server and
serves a log root (`./sim.sh` records into `/tmp/talos_logs`, one directory
per session):

```sh
bazel run -c opt //studio/review:studio_review -- --library /tmp/talos_logs
```

Then open `http://127.0.0.1:5805`. A Studio the review server served opens
straight into its session list (start time, length and class) and offers no
live connection; open a session from it, or later from **Open recording…**
in the header. A Studio served by the live bridge reaches a review server
through **Open recording…** too, with the server's address in the picker
(default `http://127.0.0.1:5805`, remembered in this browser). A Studio
the review server served is its own origin, apart from one the live bridge
served: layouts saved in the live Studio, and the review server address it
remembers, are not there (the browser keeps them per origin).

While a recording is open it replaces the live view on every page, and the
footer becomes its transport: step back and forward by the step size, play
and pause at 1x, 2x or 4x, a slider over the whole session, timeline lanes
for Driver Station modes (or a striped bar when hardware packets were not
decoded), alert intervals, and node restarts/unclean exits from
`timeline.json`, and the playhead as session time (from the session's start)
and wall time. Each stretch where
a process's event log dropped records (a log gap in `bounds.json`'s `gaps`)
is a warning-coloured band over the slider, at least a sliver wide, whose
tooltip names the process, the duration, the records, dispatches and sends
lost, and whether the stop closed it; the status line adds `· N log gaps`
(nothing when there are none). The Session panel lists a run whose manifest
sets `log_gap` with the problem "log gap", beside "recorder failed", and shows
a notice banner with `studio_bridge_left_out` when `--start-studio-bridge` left
the live bridge out for the whole session at start (REQ-OPS-30; also listed
under Attention in the recorded Health panel); its
Delivery column shows the manifest's nonzero delivery counts (wake failures,
stalled arms, wake fallbacks, and the bridge's skipped requests per
subsystem; [the manifest's fields](../talOS/launcher/README.md#session-manifest)),
"none", or "not recorded" for a node whose registry row the launcher never
saw, and any nonzero count is the problem "delivery loss", as
`session_report --strict` fails it.
**Close recording**,
going live (`L`) or connecting returns to live data. A failed request (the
server unreachable, an HTTP error, a malformed answer) pauses playback and is
shown in the footer with **Retry**; panels keep what they last showed.

| Panel | On a recording |
|---|---|
| Plot | Each channel decimated to the plot's pixel width rounded up to 256, 512, 1024, 2048 or 4096 buckets (so a plot wider than 4096 px gets fewer buckets than pixels), so resizing a plot requests again only where it crosses one, and fetched in as many requests as the server's limit on channels × buckets (its `bounds.json`) needs: the line is each bucket's last sample, at that sample's own publication time, and a bucket of more than one sample also draws its min-to-max range. The window ends at the playhead; "All history" is the session from its start to the playhead. |
| Field | The pose estimator's pose at the playhead (no pose while its `valid` is false), the trail and camera observations over the window. |
| 3D Viewport | The 6-DoF chassis pose at the playhead through `useChassis()` (extracting optional `z_m`, `roll_rad`, `pitch_rad` from 6-DoF pose topics like `/sim/state/chassis` with the same staleness and `pose_topic` rules as Field), optional 2D estimated pose ghost with tabular position/heading delta, articulated swerve modules with normal-force load bars and wheel slip color cues from `/sim/state/wheels` (`sim/state/wheels/{wheel_count,steer_rad/0..7,wheel_speed_rps/0..7,normal_force_n/0..7,slip_mps/0..7}`), auto-loaded static field/robot/camera/tag scene geometry from `GET /sim/scene.json` live or `GET /review/<id>/sim/scene.json` on a recording (REQ-DEV-56; explicitly surfaces 404 absent, 413 > 256 KiB, or parse errors rather than hiding them), toggleable camera FOV frustums and AprilTag quads colored by 64-bit `/sim/state/vision` visibility bitmasks (`sim/state/vision/visible_tag_mask/0..7`, bit `tag_id - 1` for tag IDs 1..64), optional local GLB field model, and camera presets (`Iso`, `Top`, `Chase`). Under the MuJoCo gateway live, the game pieces in play draw as one instanced sphere mesh from the bridge's [pieces messages](bridge/README.md#game-pieces) (`src/data/pieces.ts`; REQ-DEV-43), following the live timeline playhead (within `MAX_HISTORY_BYTES` = 16 MiB); pieces are not recorded, so a recorded session shows none. |
| Robot | Every reading at the playhead, stale as live when its sample is a second or more older than the snapshot it came from (the snapshot's own time, as live measures against its frame's: a snapshot still trailing a playing playhead does not age its readings), and the alerts active at the playhead and latched since the match it is in began, by live Studio's match rule over `timeline.json`'s modes (which carry no FMS match number, so a numbered match begins at its enable); the live system graph and node selections are live-only and show as absent. |
| Subsystems | Discovered subsystem state/status channels, sparklines and demand-vs-measured pairs at the playhead; live registry target selections, liveness, loop rate and latency are absent (`—`) rather than showing stale live state. |
| Vision | Discovered camera health, FPS, latency, tag count, valid rate, dropped-frame delta, std devs, disagreement and time-aligned observation x/y error against the estimator or sim truth over decimated recorded series. |
| Events | Chronological events from `timeline.json` and `bounds.json` (`gaps`): Driver Station mode transitions (or a notice when hardware packets were not decoded), alert activations and clears, node restarts and unclean exits from `manifest.json`, and log gaps; clicking an event seeks the recording to its timestamp. |
| Health | Recorded playback status, `bounds.json` log gaps, active and latched alerts at the playhead, node run history and restarts from `timeline.json`, any `manifest.json` `studio_bridge_left_out` notice under Attention, and the session's declared graph (`declared.json`, when present); explicitly notes that live registry liveness is not present in recordings rather than fabricating live rows. |
| Inspector | Every channel's value, unit and sample age at the playhead via `DataSource.channelSample`, with 30 s sparklines fetched only for visible expanded numeric channels (capped to 64 channels per render on large recorded dictionaries). |
| Hardware link | `/hw/status` power, CAN bus utilization (labeled from `declared.json`'s `can_buses`), link age, clock offset, counters and fault/limit bitmasks at the playhead (or the `hardware_not_decoded` notice when hardware packets were not decoded). |
| Session | The recording's `manifest.json` header (including a `studio_bridge_left_out` banner when live Studio was left out at start) and process table (restarts, exit codes/signals/reasons, recorder status, delivery loss, record counts, log paths) merged with `declared.json`; live registry columns (`Alive`, `Loop`, `Latency`) show `—`. |
| Frames | Offline local-disk camera frame browser (works identically with or without a recording open). |
| System, Timing, Agent (live-only) | Live-only (`recorded: false`): System and Timing read the live shared-memory registry, and Agent queries the live telemetry worker/headless agent, none of which are stored in `.tlog` recordings. |

Values carry the channel names live telemetry uses. The chassis pose honors
`[studio] pose_topic` both live and on a recording (read from the session's
config via `bounds.json`), falling back on a recording to the estimator that
the dictionary shows (the one with `<owner>/state/observation_accepted_count`)
when `pose_topic` is unset or its config is unavailable. Recorded plots break
lines only at real `bounds.json` log gaps and `timeline.json` process
restart/exit boundaries, drawing smoothly across normal sparse multi-channel
buckets.

## Run

From `studio/`:

```sh
pnpm install
pnpm dev                          # Vite, bound to 127.0.0.1
pnpm build                        # tsc --noEmit + vite build
pnpm test                         # node:test via tsx (tests/*.test.ts*)
pnpm agent                        # the headless JSON-RPC agent (agent/README.md)
pnpm generate                     # regenerate src/generated after editing talOS/telemetry/telemetry.fbs
```

From the repository root:

```sh
bazel run //studio:dev
bazel build //studio:web_dist
```

### Built pages

The bridge serves the pages from its webroot (`[studio] webroot`):
`bazel-bin/studio/dist`, what `//studio:web_dist` builds, in talOS's own
checkout, and the bundle's copy in a bundle. A repository that depends on
talOS cannot build `//studio:web_dist` (it needs rules_js and pnpm,
development dependencies of talOS); it serves the pages its talOS checkout
built, through [`bridge/webroot.bzl`](bridge/webroot.bzl), as
[examples/robot_repo](../examples/robot_repo/README.md#studio) shows with
the commands a student types. A webroot that does not exist or holds no
`index.html` or `drive.html` is not an error for the bridge: it serves its
feeds, logs each missing page at startup, and answers `/` and `/drive` with
503 naming the folder, the build command and, for a robot, installing a
rebuilt bundle and restarting the service. The build command names a
directory only when the webroot says which: `studio_web` writes
`NOT_BUILT.txt` with the talOS checkout its `path` lies in (and `STALE.txt`
when `STUDIO_STAMP.txt` does not match pinned `@talos`, which `studio_webroot`
fails closed on), `studio_webroot` copies `NOT_BUILT.txt` into the webroot,
and the bridge answers with that line; otherwise it names the checkout
the workspace uses, as MODULE.bazel's `talos` override says. The bridge
serves only files inside its webroot's real tree: a page that links out of
it (as each file does in a sandboxed Bazel test's runfiles; `bazel run`
links the webroot whole, and a bundle holds no links) is answered 503
naming where it links, never read. `talos_bundle` refuses a `studio_webroot` with no `index.html`
or `drive.html`.

See the [bridge README](bridge/README.md) for serving the frontend with a live
feed, the [agent README](agent/README.md) for headless queries, and
[DATA_FLOW](../docs/DATA_FLOW.md#telemetry-studio-and-the-radio-boundary) for the
transport and frame budgets.

## Reviewing a session

`studio_review` serves recorded sessions, read straight from their `.tlog`
event logs with no conversion step:

```sh
bazel run -c opt //studio/review:studio_review -- --library /tmp/talos_logs [--port 5805] [--cache-mb 256] [--webroot DIR]
```

`--library` is a log root as the launcher writes it: one directory per
session holding its `manifest.json` and event logs, rotated segments and
restarts included ([session segments and logs](../talOS/launcher/README.md#session-segments-and-logs)).
Relative paths are taken from where `bazel run` was invoked. The server
listens on 127.0.0.1 only (there is no flag to change that), and refuses a
port another listener holds, exiting with `cannot listen on 127.0.0.1:<port>`
(it never shares a port, as uSockets' `SO_REUSEPORT` default would). It serves the
review API under `/review/`: `sessions.json`, and per session
`channels.json`, `bounds.json`, `timeline.json`, `declared.json`,
`manifest.json`, `sim/scene.json`, `snapshot?t_ns=` and `series?c=a,b&start_ns=&end_ns=&points=N`, whose shapes
are in [`review/review.h`](review/review.h). `timeline.json` summarises
Driver Station mode transitions (empty when `hardware_not_decoded` is true),
alert active intervals across every `ChannelInfo.alert != None` channel, and
`manifest.json`'s `nodes[].runs[]` mapped via `origin_wall_ns` (with
`end_wall_ns == 0` as `null`). `declared.json` serves the session's
`graph.json` verbatim (up to 1 MiB, `kMaxDeclaredBytes`), `manifest.json`
serves the session's `manifest.json` verbatim (up to 4 MiB,
`kMaxManifestBytes`), each returning 404 when absent, and `sim/scene.json`
serves the session's `sim_scene.json` verbatim (`application/json; charset=utf-8`,
`Cache-Control: no-store`, up to 256 KiB, `kMaxSimSceneBytes`; 404 when absent,
empty, or symlinked, 413 when over limit; REQ-DEV-56, REQ-SAFE-35).
Every other path is a file of the built
Studio (`//studio:web_dist`, from the binary's runfiles, or `--webroot`), so a
Studio opened there reads the API from its own origin; a path that leaves
the webroot is refused. A session id is one directory name of the library; a
parent, hidden or symlinked one is refused.

A request whose `Host` is not `127.0.0.1`, `localhost` or `[::1]` with the
server's port (or, on `--port 80`, without one, as a browser sends it) is
refused (403): a web page cannot reach the server by
resolving its own name to this machine. A request from another loopback
origin (`http://127.0.0.1:<port>`, `http://localhost:<port>`,
`http://[::1]:<port>`, such as a Studio the live bridge served) gets that
origin back in `Access-Control-Allow-Origin`; any other origin gets none, so
its page cannot read a session.

The server never writes into the library, which may be a read-only copy.
Listing sessions reads each one's `manifest.json` (up to 4 MiB; a larger
one is listed without its times) and file sizes, never a log: a session's
class (`match`, `other`, `unknown`) is `other` for a simulation or a
session without a manifest, else the launcher's `session_class` file when
that is current, else `unknown` until the launcher's retention classifies
it.

Values are what `log_dump --format jsonl` decodes from the same records,
named as live telemetry names them (`talOS/telemetry:channels`): each
talos_messages struct by field path, a target lane's envelope as
`<lane>/mode_since_us`, `<lane>/active` and `<lane>/message/...`, the Driver
Station packet as its live `hw/state/driver_station/*` channels, and the other
hardware packets (`/hw/state`, `/hw/command`, `/hw/request/<node>`) by
`log_dump`'s own decoder, a device by its logical id
(`hw/request/shooter/motors/1/demand`). A topic is read from its writer's
accepted SEND records (a send the transport refused or failed is logged
too, and reached no reader), else from the MESSAGE records of the reader
whose log path sorts first among those that logged one.
Every time is
nanoseconds on the recording's monotonic clock (the merge's event time), and
every value carries its publication time; `origin_wall_ns + t_ns` is the
wall-clock time. A damaged log is read and warned about as `log_dump` reads
it, and a log holding GAP records is named on stderr as `log_dump` names it, a record claiming more payload than its source declares being damage
([dispatch log](../talOS/events/README.md)); a topic whose recorded schema
the channel model refuses ([telemetry](../talOS/telemetry/README.md#automatic-channels-and-units))
is not reviewed and is named on stderr; a log of another format version, or
a session with no intact record, is refused (422) naming the file, and only
that session's requests fail. A session whose hardware packets `log_dump`
would not decode (its bridge, or without a bridge's its manifest, records
another hardware protocol, or this build's codecs reject one of its
packets:
[which logs a build can read](../talOS/launcher/README.md#which-logs-a-build-can-read))
serves no hardware channel, the Driver Station's included, while its other
topics are served; its `bounds.json` carries `log_dump`'s line, without its
`warning: ` prefix, as `hardware_not_decoded` (null otherwise), and the
server prints it on stderr. It also prints there the line `log_dump` gives
a session whose bridge and launcher recorded different protocols. The Studio page shows that line, as text, after
the session id in its status (the header, where hovering shows it whole, and
the Health panel's Status).

`bounds.json`'s `gaps` lists every GAP record of the session's logs
(version 8; [log format](../talOS/events/README.md)), where a writer dropped
records and capture resumed: its process, `start_ns` (the earliest time a
dropped record named) and `end_ns` (when capture resumed, or when the
writer was stopped for one `closed_at_flush`), and the records, dispatches
and sends it lost, ordered by start, then process; the session's
`start_ns`..`end_ns` covers each gap. A gap holds no value: a series bucket
inside one holds no value of a topic read from that process's logs, and a snapshot at a `t`
inside one gives each topic its latest value published at or before `t`
that a log holds (from before the gap, with that publication time in
`sample_ns`), as for any stretch a topic was not published. A damaged GAP
record is damage like any other, warned about and not listed.

Opening a session streams it once, merged, and keeps per log file one
24-byte checkpoint per second of event time that holds records other than
GAP records (where that
second starts, and which sources recorded a value in it, a SEND or MESSAGE
record), plus each file's observed maximum second-level lead/lag between
checkpoint event time and publication time (`max_lead_s` / `max_lag_s`), and a
lazy out-of-line presence bitset allocated only when a file records source ids
>= 63 (0 bytes for <= 63 sources). A series seeks to the checkpoints it needs
and reads only those seconds widened by `max_lag_s` / `max_lead_s`, so messages
published more than a second before or after receipt are still found. A
snapshot at `t` reads, per log file and per topic source in it, the latest
seconds (up to `floor(t) + max_lead_s`) that hold a value of that source, each
such second once, stopping once no earlier checkpoint can hold a newer
publication (`checkpoint.second < floor(found.publish_ns) - max_lag_s`):
normally one second per source, however long ago the topic was last published.
No log file is read whole.
Series buckets (min, max, last, count) are kept for repeated requests in an
LRU of at most `--cache-mb`. One series request asks for at most 262,144
values (channels × points, `kMaxSeriesValues`; 400 past it) and holds at
most 80 B per value while it is answered (its buckets, each bucket's last
time and the response), so at most 20 MiB (`kMaxSeriesRequestBytes`). At
most 4 sessions are open at once (`kMaxOpenSessions`); opening another
closes the least recently used, whose index is rebuilt when it is opened
again. Each open session's timeline is also bounded by fixed ceilings
(`kMaxTimelineModes = 4096` and `kMaxTimelineAlerts = 4096`, 24 B each =
96 KiB per lane, plus `kMaxTimelineRuns = 4096`), with any overflow reported
in `modes_dropped`, `alerts_dropped` and `runs_dropped` (`runs_dropped` also
sums each node's manifest `runs_dropped`). So the heap is the open sessions'
indexes (24 B per log-file second,
48 B per GAP record, and, for a log with sources from id 63 up, 8 B per
log-file second for each 64 of them and 2 B per such source, at most 32 KiB
of bits per log and 8 MiB per session (`kMaxOverflowBytesPerFile`,
`kMaxSessionOverflowBytes`), plus their channel metadata, at most 8 MiB
(`kMaxSessionChannelBytes`), and bounded timeline), plus that cache, plus one request's ceiling (a
series' 20 MiB; a snapshot's 2 MiB `kMaxSnapshotBytes` and 8,192-channel
`kMaxSnapshotChannels` cap), plus one read window per log being read (REQ-OPS-42).
These hold once a session has opened: while it is indexed, its index
vectors grow by doubling (a log's end time is in no header), so for an
instant one can hold up to three times its final size. On a
generated 197.6 MiB session (8 logs, 2.50 million records; `bazel run -c opt //studio/review:review_bench`,
Linux x86-64, a loaded host) the index pass took 0.52 s and kept 60,096 B
(2,504 log-file seconds), a series of 8 channels over the whole session
0.46 s, and peak resident memory was 5.2 MiB.

The API's shapes are pinned by golden responses for the review tests'
fixture session, [`review/testdata/golden`](review/testdata/golden):
`//studio/review:review_test` requires the server to reproduce them byte for
byte, and `//studio:review_golden_test` decodes them with
`src/data/review.ts`, so a shape change on one side fails the other's test.
For an intended change, regenerate them and change the other side in the
same commit:

```sh
TALOS_UPDATE_GOLDEN=1 bazel run //studio/review:review_test -- \
    --gtest_filter=ReviewTest.ResponsesEqualTheGoldenFiles
```

## Tests

Every `tests/*.test.ts*` file runs under `pnpm test`, and under Bazel through
the `STUDIO_TESTS` table in `BUILD.bazel` (add one line per new test file).
Panels are tested through their pure derivations, plus react-dom/server renders
against `createStaticStudio` only where the rendered output carries a behaviour
(staleness, unknown versus absent readings, parse errors). The data layer
(store, events, discovery, robot status, manifest, hooks), the layout tree,
the command palette and the registry have their own tests. The telemetry
decoder is tested against streams C++ wrote, the encoder's and the telemetry
node's ([golden streams](../talOS/telemetry/README.md#pages)), not only against
Studio's own encoder. The driver
dashboard's layout, scrolling and freshness in a real browser are
[`//studio:drive_browser_test`](#driver-dashboard-in-a-browser)'s.
