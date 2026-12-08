# talos

FRC robot framework: C++/Python nodes on a main processor over shared-memory topics, with a thin RoboRIO UDP hardware bridge.

```sh
./tools/setup.sh
bazel test --config=fast //...
./sim.sh --sim-gateway --no-studio
```

- Requirements & backlog: [docs/REQUIREMENTS.md](docs/REQUIREMENTS.md), [TODO.md](TODO.md)
- Hardware manuals: [docs/BRINGUP.md](docs/BRINGUP.md), [docs/BENCH.md](docs/BENCH.md), [docs/PRE_MATCH.md](docs/PRE_MATCH.md), [docs/BENCH_RESULTS.md](docs/BENCH_RESULTS.md)
