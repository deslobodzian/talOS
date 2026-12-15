# Studio cleanup backlog

Reviewed [Telemetry Studio](http://100.105.58.37:5800/) in a clean Chromium profile at 1280×800 and 375×800. Desktop observations cover disconnected startup, Demo data and Open recording. Phone observations cover disconnected startup. Workspace reset was traced in source. No live robot connection, successful recording playback or hardware actions were tested.

Take one ticket at a time. Paths below are relative to `studio/src/`. Preserve existing workspace files and offline operation. Use synthetic data and mocked services for regression tests. Cite the applicable REQ-ID from the repository, demonstrate failure before the fix, then run `pnpm test` and `pnpm build` in `studio/`.

## P1 — Fix misleading state and lost work first

### 1. Make the source unambiguous across the whole screen

Open Studio without connecting. The header says Disconnected while the footer highlights LIVE, offers Pause and reports LIVE STREAMING. Select Demo data and the footer still says LIVE. Events also says FOLLOW LIVE ON.

In `shell/Header.tsx`, `shell/Timeline.tsx`, `shell/Shell.tsx` and `panels/events/`, derive source, connection and playback labels from shared state. Label automatic event scrolling “Follow newest”. Keep Connect available for recovery.

**Done when** startup shows one disconnected state, unavailable transport actions are disabled, demo stays visibly marked as simulated, and pausing, replaying or losing a connection never misrepresents the source. Test keyboard commands too.

### 2. Separate missing telemetry from stale telemetry

On first load seven status fields already say STALE. Demo leaves several missing values marked stale. The Robot panel reports 0 active alerts while saying it has no alert channels.

Review `data/hooks.ts`, `ui/FreshnessNotice.tsx`, `shell/StatusStrip.tsx` and `panels/robot/index.tsx`. Distinguish never received, absent from the channel dictionary, current and expired. Only show a zero alert count when supported by data.

**Done when** a new session shows one waiting message, expired readings retain a visible warning with age, and the warning clears on fresh samples. Test an actual zero, a stopped stream, a restart and switching sources. Preserve fail-closed behavior for unknown data.

### 3. Protect saved layouts from accidental replacement

Source finding in `shell/Shell.tsx` and `shell/Header.tsx`. Reset workspace creates and immediately persists defaults. Import also replaces the workspace. Every page has a close control beside its name.

Add a confirmation naming the affected workspace before reset or valid import replaces custom work. Provide undo for page closure. Validate imports before prompting.

**Done when** cancel, Escape and malformed imports preserve the existing layout across reload. Confirmed reset restores defaults. Undo restores the closed page with panel settings and position.

### 4. Recover from an unreachable recording service

Open recording from the remote Studio page. The picker requests `http://127.0.0.1:5805/review/sessions.json` and showed “Failed to fetch” here. Loopback points to the viewer’s computer. The intended host for this deployment is unverified.

In `data/review.ts` and `shell/ReviewPicker.tsx`, preserve same-origin review mode. Clearly label the review server, explain the local default, support a configured remote URL and remember a successful selection. Include Retry and a visible Close action.

**Done when** users can recover from a failed request without reloading or losing their current source. Test local, remote, unavailable and empty services. Avoid assuming the telemetry host also runs review.

## P2 — Make the workspace usable at real screen sizes

### 5. Give narrow screens a single readable panel

At 375×800 the workspace begins around y=460 and the transport starts around y=560. Robot, Field and Events compete for those 100 pixels. Panel tools overlap the Robot title.

In `style.css`, `shell/WorkspaceArea.tsx`, `shell/PageTabs.tsx` and `shell/Timeline.tsx`, collapse secondary actions, use a single-row page selector and show one selectable panel at a time on narrow screens. Keep source and critical warnings visible.

**Done when** at 375×800 at least half the height is usable panel content, all panels remain reachable and rotating or widening restores the original splits without rewriting saved geometry. Check 320, 768, 1280 and 1440 px widths for clipping.

### 6. Replace the empty dashboard with a clear first step

At 1280×800 startup shows an empty field, repeated no-data cards, event filters and timestamp controls. Connect is in the header, Open recording beside it and Import log at the bottom.

In `shell/Shell.tsx` and `shell/Header.tsx`, group Connect, Demo, Open recording and Import log in one source chooser. Explain the difference between browsing a review server and loading a file. Keep saved layouts accessible.

**Done when** first launch gives a clear way to start each workflow, connection failures retain the entered address and retry action, and a temporary dropout preserves the current workspace with a stale indication.

### 7. Put robot condition ahead of diagnostics

In the desktop demo the left pane shows Driver Station, Routine and only the heading of Power. Link, Pose and Alerts require scrolling. UI update counters occupy the first position in the top strip.

Adjust `panels/robot/robot.css`, `panels/robot/index.tsx` and `shell/StatusStrip.tsx`. Use compact rows for missing or short content. Lead with DS mode, enabled state, battery, link and active faults. Move healthy UI counters to diagnostics and surface degradation when relevant.

**Done when** an injected alert and critical readings are visible without scrolling at 1280×800, including when routine names are long.

### 8. Give event rows priority over filters

In Demo the Events pane spends nearly all available height on the toolbar, severity buttons, eight category buttons and search. The first event is barely visible.

In `panels/events/`, keep search and a filter summary in one row. Put detailed choices in an expandable region with Clear all. Distinguish “No events received” from “No matches”.

**Done when** the default desktop layout fits at least three complete rows with a populated fixture. Active filters remain obvious when collapsed and incoming events respect manual scroll position.

### 9. Make playback understandable without nanosecond arithmetic

The footer asks for a nanosecond timestamp and displays a step of 20000000 even on an empty session. Import, export, playback and diagnostics share the same row.

In `shell/Timeline.tsx` and `shell/RecordedTransport.tsx`, show elapsed time and duration, offer a 20 ms step for that default and keep exact nanosecond entry available under advanced controls. Explain whether seeking uses elapsed or source time.

**Done when** stepping remains exact, invalid and out-of-range input gives inline feedback without moving the cursor, and long timestamps fit at laptop widths.

### 10. Make panel and page controls easier to identify and operate

At desktop width the primary header buttons measure 35 px high and page controls 37 px. Panel split symbols are hard to distinguish. Close icons repeat across every page and pane.

Review `layout/navigation.tsx`, `shell/PageTabs.tsx`, `shell/Header.tsx` and `style.css`. Use recognizable split icons with text alternatives, identify the affected panel in accessible names, and separate destructive actions from navigation. Increase touch targets to 44 px and provide visible keyboard focus.

**Done when** keyboard users can select, split, maximize and restore a panel, dismiss menus and return focus to the trigger. Verify target sizes, contrast and long labels at both reviewed widths.

## Follow-up verification

Before calling the redesign complete, exercise Vision, Mechanisms, Hardware, System and Signals with representative fixtures. Check stale streams, denied permissions, unsupported capabilities, invalid workspace files and successful recording playback. These are coverage gaps, not confirmed defects.
