# talos

FRC robot framework: C++/Python nodes on a main processor over shared-memory topics, with a thin RoboRIO UDP hardware bridge.

```sh
./tools/setup.sh
bazel test --config=fast //...
./sim.sh --sim-gateway --no-studio
```

- Requirements & backlog: [docs/REQUIREMENTS.md](docs/REQUIREMENTS.md), [TODO.md](TODO.md)
- Formal proofs (Lean 4, outside Bazel): [proofs/README.md](proofs/README.md) — run `bash proofs/check_proofs.sh` when changing safety-kernel codecs, trust gates, arming, RTMS accounting, or autonomous interlocks
- Hardware manuals: [docs/BRINGUP.md](docs/BRINGUP.md), [docs/BENCH.md](docs/BENCH.md), [docs/PRE_MATCH.md](docs/PRE_MATCH.md), [docs/BENCH_RESULTS.md](docs/BENCH_RESULTS.md)
