# talos

FRC robot stack: C++/Python nodes on SystemCore or a companion host over shared-memory topics; direct hardware I/O runs in `talOS/systemcore` (and loopback UDP `talOS/bridge` for `--sim`).

## Commands

```sh
bazel test --config=fast //...
bazel run //talOS/launcher -- --config $PWD/<path/to/robot.toml> --describe-only
bash tools/source_lints.sh
bash tools/format.sh --check
bash tools/prepush.sh
```

- SystemCore (`talOS/systemcore/`): `bazel build --config=release --config=systemcore //talOS/systemcore:hardware_node`
- Studio (`studio/`): `pnpm test`, `pnpm build`

## Hard boundaries

1. Never set `commissioned = true`, change physical CAN IDs, or add `Commissioned-By:`.
2. Never call `AllowUntargetedOutputs` in a robot node without explicit owner approval.
3. Land cross-layer API/device changes atomically across `talOS/node`, `talOS/devices`, `talOS/node_api`, `talOS/python/talos`, and `talOS/systemcore`.
4. Bump `protocol::kProtocolVersion` and update `wire_golden_test` on any hardware wire codec change.
5. Never weaken test assertions or lints to make a check pass; cite `REQ-<ID>` in tests and commits.

## C++ & Style Guidelines

- **Style guides**: Follow the Google Style Guides for C++ (C++23), Python, Shell (`set -euo pipefail`, `BASH_SOURCE[0]`, double-quoted expansions), and TypeScript (`studio/`, zero-CDN/offline-capable).
- **No magic numbers & explicit units**: Avoid unlabeled numeric literals in production code (only universal `0`, `1`, `-1`, or `2` for indexing/halving inline). Name constants with `inline constexpr` (headers) or `constexpr` (`.cc` anonymous namespaces) in `kPascalCase` with explicit unit suffixes (`Ns`, `Us`, `Ms`, `S`, `M`, `Rad`, `Deg`, `Rot`, `V`, `A`, `Mps`, `RadS`, `Bytes`), matching `_ns`/`_us`/`_ms`/`_s`/`_m`/`_rad`/`_deg`/`_rot`/`_v`/`_a`/`_mps`/`_rad_s`/`_bytes` on `snake_case` names, and `UPPER_SNAKE_CASE` with unit suffixes in Python/TS. Use `std::numbers::pi` from `<numbers>` instead of local `kPi` definitions or raw `3.14159...`. Comment physical/protocol derivation, keep shared bounds and wire layouts in a single source of truth, and guard wire struct sizes/offsets with `static_assert`.
- **Ownership, views & nullable parameters**: Pass required non-owning inputs by `const T&` (or by value for small trivially copyable types). Prefer `std::span<const T>` and `std::string_view` over raw `(ptr, len)` pairs. Return/store optional owned values as `std::optional<T>`. Use nullable `const T*` / `T*` for optional non-owning inputs and out-parameters — never `std::optional<T*>` or `std::optional<const T*>`. Prefer `std::unique_ptr<T>`; use `std::shared_ptr<T>` only for genuinely shared cross-thread lifetimes.
- **Fail-closed safety, numeric hygiene & concurrency**: Fix root causes at the authoritative layer instead of patching callers; factor cohesive helpers instead of growing monoliths or duplicating logic across layers. Validate `std::isfinite` on every geometry, pose, sensor, and parsed floating-point value before use; never silently saturate/clamp past safety bounds or default unknown enums. Never hold mutexes across blocking I/O or real-time loop work.
- **Verification & comments**: Keep each change to one logical concern; verify new regression tests fail without the fix and pass with it. Keep tests hermetic (synthetic/loopback fixtures, injectable clocks; no blind sleeps or external network). Write concise "why" comments for coordinate frames, lock ordering, physical assumptions, and wire contracts; omit comments that restate code and keep transient benchmarks out of source/BUILD files.
