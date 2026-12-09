"""Modular Python 3.9 stdlib remote agent for talOS main processors.

Modules (acyclic bottom-up dependency order):
- common: constants, fail-closed input validators, subprocess/HTTP helpers,
  symlink-safe directory helpers, and standalone-source lookup.
- parsers: pure parsers for macOS/host command outputs (`pmset`,
  `networksetup`, `system_profiler`, `launchctl`, `df`, `sw_vers`).
- host: OS/user/service inspection, privilege-dropped user-op execution under
  `python3 -I`, session snapshots, and `deploy.sh boot-check --json`.
- items: macOS and Linux hardening probe/apply item tables (`probe`, `apply`).
- network_tx: transactional static Ethernet and hostname with root-owned
  0711/0700 tokens/recovery script, `python3 -I` detached commit/rollback,
  and non-root user-cache acks (`apply-network`, `confirm-network`).
- lifecycle: 3-way enabled-robot safety gate, service restart/enable-boot,
  live session verification, clean, install, remote-build, rollback, logs,
  and qualify verbs.
- runtime: verb dispatch table, `_user-op` handlers, `run_stdin_framed`,
  and CLI `main` entrypoint.

Strictly Python 3.9 stdlib syntax (no tomllib, no match, no runtime `X | Y`).
"""
