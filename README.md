# talOS

talOS runs C++ and Python robot nodes on a main processor, with the RoboRIO as
the hardware layer. See [ARCHITECTURE.md](ARCHITECTURE.md) for processors,
layers, targets and configuration, and [talOS/NAMING.md](talOS/NAMING.md) for names.

API reference: [docs/NODE_DEVELOPMENT_GUIDE.md](docs/NODE_DEVELOPMENT_GUIDE.md).
Terms: [docs/GLOSSARY.md](docs/GLOSSARY.md).

## Start here

**Adding a mechanism (a student).**

1. [Install](docs/INSTALL.md), then [your first mechanism](docs/FIRST_MECHANISM.md): from a talOS clone to a robot repository of your own with a mechanism moving in simulation and in Studio.
2. [Glossary](docs/GLOSSARY.md), when a word is new.
3. [Node anatomy](docs/METHODOLOGY.md#2-anatomy-of-a-node) and [units](docs/METHODOLOGY.md#6-units).
4. [examples/superstructure](examples/superstructure/README.md): two mechanisms and a coordinator (three nodes) that cooperate.
5. [examples/mujoco_rig](examples/mujoco_rig/README.md): a shooter rig whose nodes launch and score game pieces in the test arena under the MuJoCo simulator.
6. [The node test matrix](docs/TESTING.md#7-the-node-test-matrix): the tests your node needs.
7. [Node API reference](docs/NODE_DEVELOPMENT_GUIDE.md).

**Debugging a match (a programmer).**

1. [Architecture](ARCHITECTURE.md): the tick, targets, topics.
2. [Reading a session](talOS/launcher/README.md#filtering-and-exporting-logs): `log_dump`, and [session measurements](talOS/launcher/README.md#session-measurements).
3. [Studio](studio/README.md), the live viewer.
4. [Who drives a subsystem](talOS/introspection/README.md#who-drives-a-subsystem) and [replaying a session into one node](talOS/launcher/README.md#replaying-a-session-into-one-node).
5. [Data flow](docs/DATA_FLOW.md): every link, rate and size.

**Maintaining the platform (a mentor).**

1. [Architecture](ARCHITECTURE.md) and [names](talOS/NAMING.md).
2. [RULES.md](RULES.md) and [the development workflow](docs/DEVELOPMENT.md).
3. [Requirements](docs/REQUIREMENTS.md) and [testing](docs/TESTING.md).
4. [Design notes](docs/DESIGN.md).
5. [Deployment](docs/DEPLOYMENT.md), [bring-up](docs/BRINGUP.md) and [the bench](docs/BENCH.md).
6. [TODO.md](TODO.md): open work.

## Install

Linux, macOS, or Windows inside WSL2: `./tools/setup.sh`. Details, flags and troubleshooting: [docs/INSTALL.md](docs/INSTALL.md).

## Build and test

```sh
bazel build //...
bazel test //...
bazel test //examples/superstructure/...
```

The RoboRIO program (`controller_processor/rio`) builds with
GradleRIO, not Bazel.

How tests are chosen and run: [docs/TESTING.md](docs/TESTING.md). How a
change is made and verified: [docs/DEVELOPMENT.md](docs/DEVELOPMENT.md).

## Run in simulation

```sh
./sim.sh --sim-gateway --no-studio   # the bench robot on the lightweight simulator, no WPILib needed
./sim.sh                             # the bench robot on WPILib's simulation of the RoboRIO + Studio
./sim.sh --help
./sim.sh --config my_robot/main_processor/configuration/robot.toml --sim-gateway --no-studio  # another robot inside talOS
```

A team's robot lives in its own repository and runs there with
`bazel run //:sim` ([docs/FIRST_MECHANISM.md](docs/FIRST_MECHANISM.md)). For
when to use ideal `SimBackend`, `sim_gateway --physics` (headless physics,
`/sim/state` vision truth, fault injection), the MuJoCo gateway (rigid-body
contact and game pieces), or WPILib desktop simulation
(`./sim.sh` with a USB gamepad), see
[which simulator to use for what](talOS/hardware/README.md#which-simulator-to-use-for-what).

Check a robot's graph without starting it:

```sh
bazel run //talOS/launcher -- --config $PWD/bench/main_processor/configuration/robot.toml --describe-only
```

## Debugging

```sh
bazel build -c dbg //path/to:target && lldb bazel-bin/path/to/target
bazel run @hedron_compile_commands//:refresh_all   # compile_commands.json for clangd
```
