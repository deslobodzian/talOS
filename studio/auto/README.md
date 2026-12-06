# talOS Autonomous & Spatial Path Builder (`studio/auto/web/`)

Offline-first web frontend for authoring and inspecting `.path.json` (v1)
spatial paths and `autonomous.toml` routine step lists alongside real-time
cycle-time, dynamic speed limit, and per-wheel grip (`FL/FR/RL/RR`) feasibility.

## Layout & Operational States

- **Header:** displays active routine/path, `Saved`/`Unsaved` state with exact
  disk path (or neutral `Demo (read-only)` / `Demo (unsaved locally)` in demo
  mode), the sole large display reading for cycle time (`XX.XX s of 15.00 s`),
  telemetry link freshness (`Offline`, `Connected to <addr>`, `Stale (<age>
  ms)`), three-state whole-config hash comparison (`Config matches robot`,
  `Config differs from robot`, or `Config hash unknown` when `config_sha256` is
  empty on source/`//:sim` launches or manifest fetch fails), Blue/Red alliance
  perspective, Light (bright gym) and Dark (dim pit) theme toggle, and the Pit
  Overlay dialog.
- **Center stage:** true-scale high-DPI `<canvas>` field editor (Blue-origin
  storage; Red flips rendering and prompts with both Red field and Blue-origin
  poses before live stamping) anchored directly above the shared-width
  arc-length (`s`) Speed & 4-Wheel Grip Feasibility Strip with bi-directional
  scrubbing synced to the robot footprint ghost.
- **Left rail:** **Routine** ordered step list (`mpcc`, `follow`, `drive_to`,
  `wait`, `do`, `start`, `stop` with drag + Up/Down reorder and confirmation on
  delete), **Paths** list (`.path.json` New / Import / Export, zones, and named
  poses), and **TOML Diff** (copyable `[subsystem.routine.<name>]` snippet plus
  comment-preserving unified diff against `autonomous.toml`).
- **Right inspector:** renders only the single selected entity (waypoint, zone,
  obstacle, event marker, or routine step) with explicit units, `Requested vs.
  Actual` clamping notices, and live-stamp provenance. Obstacles and spatial
  corridors are **soft MPCC constraints** (preferred avoidance, not a hard
  clearance guarantee; the autonomous node's `max_path_error_m` enforces the
  hard safety bound).
- **Narrow viewports (`< 768px`):** switches cleanly into read-only Viewer mode
  with geometry dragging disabled and an explicit banner notice.

## Backend API & Offline Demo Fallback

The UI connects to local loopback endpoints served by `//studio/auto:auto_builder`:

- `GET /api/project`
- `POST /api/evaluate`
- `POST /api/path/save`
- `POST /api/routine/validate`
- `GET /api/robot/manifest?target=<host:port>`

When served statically without the C++ backend (non-JSON HTTP 404 on
`/api/project`), the UI boots into `DemoAutoClient` and shows an explicit
`Demo mode — local C++ solver not attached` notice. Any backend failure (5xx or
network error) displays an error banner with automatic reconnect recovery rather
than masking the fault.

Optional read-only pit telemetry connects to `ws://<target>/telemetry` (decoding
talOS `TLM3` FlatBuffers frames via `TelemetryDecoder` as well as JSON replay
frames), keeping the pose trail in a fixed ring buffer outside React state and
disabling `Stamp at robot pose` whenever pose age reaches `>= 500 ms` or
`pose/valid` is false.

## Build, Type-check, and Test

Run from `studio/` (100% offline, zero external CDN requests):

```sh
./node_modules/.bin/tsc --noEmit -p auto/web/tsconfig.json
./node_modules/.bin/vite build --config vite.auto.config.mjs
./node_modules/.bin/tsx --test --import ./tests/css_loader.mjs auto/tests/*.test.ts*
```

Output bundle lands in `studio/auto/dist/` (gitignored).
