# talos

FRC robot framework: C++/Python nodes on a main processor over shared-memory topics, with a thin SystemCore / UDP hardware bridge.

```sh
python3 tools/setup.py
bazel test --config=fast //...
robot sim --headless
```

## Fast Development & Prebuilt Artifacts

- **Shared local Bazel disk cache**: [talos.bazelrc](talos.bazelrc) enables `~/.cache/talos-bazel-disk` (40 GB) automatically across talOS, dependent robot repositories, branches, and worktrees so common `@talos`, MuJoCo, Eigen, and FlatBuffers objects are compiled once per machine.
- **Optimization profiles**:
  - Local tests and `robot sim` compile C++ at `-O1` (with MuJoCo's C stepping engine at `-O2`) so edits rebuild quickly and share one Bazel analysis cache. Pass `robot sim --opt` if you want `-O3` simulation.
  - `robot deploy` and `--config=release` / `--config=systemcore` always compile at full **`-O3`**.
- **Prebuilt Studio Web UI (zero Node/pnpm required for students)**:
  - GitHub Actions ([.github/workflows/publish-studio-web.yml](.github/workflows/publish-studio-web.yml)) builds `//studio:web_dist` on every Studio change on `main` and publishes `studio-web-<sha256>.tar.gz` to the public `studio-web` GitHub Release.
  - `robot sim` and `robot deploy` compute the SHA-256 of Studio's inputs, fetch and verify the matching bundle into `~/.cache/talos-web/studio/<sha256>/`, and `studio_web` picks it up automatically.
  - If you edit Studio locally, `studio_web` prefers a matching local `bazel-bin/studio/dist` first (`bazel build //studio:web_dist`) and falls back to building locally whenever your uncommitted edits don't match a published stamp. Set `TALOS_NO_PREBUILT_WEB=1` to force local web builds unconditionally.

### Developing `talOS` Against a Robot Repository

From any dependent robot repository, point `@talos` at your local `talOS` checkout without editing `MODULE.bazel`:

```sh
bazel test --override_module=talos=/path/to/talOS //...
bazel run  --override_module=talos=/path/to/talOS //:sim -- --start-studio-bridge
```

When developing Studio frontend changes inside a robot repository's `talos/` submodule, rebuild `(cd talos && bazel build //studio:web_dist)` and `studio_web` automatically serves your local build over the prebuilt cache.

## Documentation

- Requirements & backlog: [docs/REQUIREMENTS.md](docs/REQUIREMENTS.md), [TODO.md](TODO.md)
- Formal proofs (Lean 4, outside Bazel): [proofs/README.md](proofs/README.md) — run `bash proofs/check_proofs.sh` when changing safety-kernel codecs, trust gates, arming, RTMS accounting, or autonomous interlocks
- Hardware manuals: [docs/BRINGUP.md](docs/BRINGUP.md), [docs/BENCH.md](docs/BENCH.md), [docs/PRE_MATCH.md](docs/PRE_MATCH.md), [docs/BENCH_RESULTS.md](docs/BENCH_RESULTS.md)
