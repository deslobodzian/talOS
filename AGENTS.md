# talos

FRC robot stack: C++/Python nodes on a main processor over shared-memory topics; RoboRIO is only the hardware I/O bridge over UDP.

## Commands

```sh
bazel test --config=fast //...
bazel run //talOS/launcher -- --config $PWD/<path/to/robot.toml> --describe-only
bash tools/source_lints.sh
bash tools/format.sh --check
bash tools/prepush.sh
```

- RoboRIO (`controller_processor/rio/`): `./gradlew phoenixTest`
- Studio (`studio/`): `pnpm test`, `pnpm build`

## Hard boundaries

1. Never set `commissioned = true`, change physical CAN IDs, or add `Commissioned-By:`.
2. Never call `AllowUntargetedOutputs` in a robot node without explicit owner approval.
3. Land cross-layer API/device changes atomically across `talOS/node`, `talOS/devices`, `talOS/node_api`, `talOS/python/talos`, and `controller_processor/rio`.
4. Bump `protocol::kProtocolVersion` and update `wire_golden_test` on any hardware wire codec change.
5. Never weaken test assertions or lints to make a check pass; cite `REQ-<ID>` in tests and commits.
