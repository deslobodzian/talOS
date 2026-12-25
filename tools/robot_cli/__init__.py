"""Modular implementation of tools/robot.py (REQ-OPS-56).

Modules (acyclic bottom-up dependency order):
- config: terminal output helpers, fail-closed input validators, tool-file
  lookup, strict `deploy.toml` parsing/editing, safety-gate verdict handling,
  and local subnet reachability checks.
- discovery: SystemCore and companion auto-discovery candidate ordering and
  bounded-timeout SSH reachability probing.
- transport: SSH ControlMaster session management, OpenSSH fixed-argv quoting,
  stdin-framed `python3 -I` remote-agent execution, and non-sudo interactive
  TTY execution.
- workspace: Bazel sibling-dependency/Studio discovery, git cleanliness check,
  Mach-O/ELF binary architecture checks, SSH config stanza management, and
  workspace rsync.
- provision: `provision` verb (Stage 0 CLT preflight, build-host setup,
  hardening apply, offline `--nofetch` proof, transactional static Ethernet).
- deploy: `deploy` verb (SystemCore cross-compile push + companion push/remote-build).
- deploy_ui: pretty terminal UI cards, spinners, and timers.
- systemcore_health: read-only SystemCore CAN bus, Phoenix Pro, and hardware log health probe & grading.
- systemcore: WPILib SystemCore auto-discovery, ELF check, handover, deploy, and cleanup.
- ops: `status`, `check`, `rollback`, `logs`, `fetch`, `clean`, `sim`, and
  `review` verbs.
- auto: `auto` verb (local `auto_builder` launcher and cross-platform app window).
- diagnose: `diagnose` verb (1-command pit triage over fetched or local sessions).
- controls: `controls` verb (operator controls map by port and collision check).

Zero third-party dependencies (Python 3.9+ stdlib only, optional Bazel runfiles).
"""
