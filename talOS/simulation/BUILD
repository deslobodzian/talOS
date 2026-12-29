load("@rules_cc//cc:cc_binary.bzl", "cc_binary")
load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("@rules_python//python:defs.bzl", "py_test")
load("//talOS/build:contract.bzl", "talos_cc_node")

# The lightweight simulator: it stands in for the RoboRIO for any robot
# config, building its devices from the config's hardware (README.md).
cc_binary(
    name = "sim_gateway",
    srcs = ["sim_gateway.cc"],
    visibility = ["//visibility:public"],
    deps = [":gateway_main"],
)

# The simulator's program (flags, --describe, the loop) behind
# RunSimGateway. A program that calls it with an extension can configure the
# physics backend before the first Reconfigure and run after each tick.
cc_library(
    name = "gateway_main",
    srcs = [
        "gateway_cli.cc",
        "gateway_main.cc",
    ],
    hdrs = [
        "gateway_internal.h",
        "gateway_main.h",
    ],
    visibility = ["//talOS/simulation:__subpackages__"],
    deps = [
        ":gamepad",
        ":plant_clock",
        ":ports",
        ":schedules",
        ":virtual_ds",
        "//talOS/configuration",
        "//talOS/driver_station",
        "//talOS/driver_station:sampler",
        "//talOS/driver_station:schedule",
        "//talOS/events:events_core",
        "//talOS/events:events_os",
        "//talOS/hardware:codecs",
        "//talOS/hardware:endpoint",
        "//talOS/hardware:sim_backend",
        "//talOS/hardware:sim_messages",
        "//talOS/hardware:sim_physics",
        "//talOS/introspection:describe",
        "//talOS/introspection:registry",
        "//talOS/ipc",
        "//talOS/memory:residency",
        "//talOS/msgs:geometry",
        "//talOS/process",
    ],
)

# sim_gateway with an extension that stamps the Driver Station packets and
# publishes a topic of its own (gateway_hooks_test).
cc_binary(
    name = "gateway_hooks_fixture",
    testonly = True,
    srcs = ["gateway_hooks_fixture.cc"],
    deps = [
        ":gateway_main",
        "//talOS/events:events_core",
        "//talOS/ipc",
        "//talOS/msgs:geometry",
    ],
)

# The extension hooks (gateway_main.h) as a program uses them: the Driver
# Station stamp, the extension's topics in --describe and the live registry,
# and the refusal of topics a registry row cannot hold. Integration lane:
# fork/exec, loopback UDP and the live registry; one run of about 0.5 s of
# real time.
cc_test(
    name = "gateway_hooks_test",
    size = "small",
    srcs = ["gateway_hooks_test.cc"],
    data = [
        ":gateway_hooks_fixture",
        ":sim_gateway",
    ],
    env = {
        "GATEWAY_HOOKS_FIXTURE": "$(rlocationpath :gateway_hooks_fixture)",
        "SIM_GATEWAY": "$(rlocationpath :sim_gateway)",
    },
    tags = ["integration"],
    deps = [
        "//talOS/driver_station",
        "//talOS/introspection:describe",
        "//talOS/introspection:endpoint_key",
        "//talOS/introspection:names",
        "//talOS/introspection:registry",
        "//talOS/msgs:geometry",
        "//talOS/protocol:frame",
        "@googletest//:gtest_main",
        "@rules_cc//cc/runfiles",
    ],
)

cc_test(
    name = "gateway_main_test",
    size = "small",
    srcs = ["gateway_main_test.cc"],
    deps = [
        ":gateway_main",
        "//talOS/events:events_core",
        "@googletest//:gtest_main",
    ],
)

# The simulator's UDP ports: its flags, else the config's (REQ-DEV-31).
cc_library(
    name = "ports",
    hdrs = ["ports.h"],
    deps = ["//talOS/configuration"],
)

# Zero-dependency native USB gamepad reader (<linux/joystick.h> on Linux;
# safe no-op stub on other platforms; REQ-DEV-05).
cc_library(
    name = "gamepad",
    srcs = select({
        "@platforms//os:linux": ["gamepad_linux.cc"],
        "//conditions:default": ["gamepad_stub.cc"],
    }),
    hdrs = ["gamepad.h"],
    deps = ["//talOS/driver_station"],
)

cc_test(
    name = "gamepad_test",
    size = "small",
    srcs = ["gamepad_test.cc"],
    deps = [
        ":gamepad",
        "//talOS/driver_station",
        "@googletest//:gtest_main",
    ],
)

# Loopback-only (127.0.0.1) Virtual Driver Station UDP receiver with dead-man
# timeout, latched E-Stop, and native-gamepad arbitration (REQ-DEV-05,
# REQ-SAFE-35).
cc_library(
    name = "virtual_ds",
    srcs = ["virtual_ds.cc"],
    hdrs = ["virtual_ds.h"],
    linkopts = select({
        "@platforms//os:windows": ["ws2_32.lib"],
        "//conditions:default": [],
    }),
    deps = [
        "//talOS/driver_station",
        "//talOS/driver_station:virtual_ds_wire",
    ],
)

cc_test(
    name = "virtual_ds_test",
    size = "small",
    srcs = ["virtual_ds_test.cc"],
    deps = [
        ":virtual_ds",
        "//talOS/driver_station",
        "//talOS/driver_station:virtual_ds_wire",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "ports_test",
    srcs = ["ports_test.cc"],
    deps = [
        ":ports",
        "//talOS/configuration",
        "@googletest//:gtest_main",
    ],
)

# The physics backend's clock as both simulators print it (README.md).
cc_library(
    name = "plant_clock",
    hdrs = ["plant_clock.h"],
    visibility = ["//talOS/simulation:__subpackages__"],
)

cc_test(
    name = "plant_clock_test",
    size = "small",
    srcs = ["plant_clock_test.cc"],
    deps = [
        ":plant_clock",
        "//talOS/hardware:sim_physics",
        "@googletest//:gtest_main",
    ],
)

# The simulator's fault schedule: parsed from --fault-schedule, resolved
# against a config's devices and applied to the physics backend. Restricted
# because schedules.h includes hardware/sim_physics.h and depends on
# //talOS/hardware:sim_physics (REQ-SAFE-27).
cc_library(
    name = "schedules",
    hdrs = ["schedules.h"],
    visibility = [
        "//talOS:__subpackages__",
        "//tools:__pkg__",
    ],
    deps = [
        "//talOS/driver_station:schedule",
        "//talOS/hardware:sim_physics",
    ],
)

cc_test(
    name = "schedules_test",
    srcs = ["schedules_test.cc"],
    deps = [
        ":schedules",
        "//talOS/hardware:codecs",
        "@googletest//:gtest_main",
    ],
)

# REQ-DEV-31: the launcher starts the simulator on the config's ports. Over
# 1 s, integration lane: the launcher runs the bridge and the simulator over
# loopback UDP until the bridge accepts a State, then stops the session.
py_test(
    name = "launcher_ports_test",
    size = "small",
    srcs = ["launcher_ports_test.py"],
    data = [
        ":sim_gateway",
        "//talOS/bridge:hardware_node",
        "//talOS/launcher",
        "//talOS/launcher:log_dump",
    ],
    env = {
        "LAUNCHER": "$(rlocationpath //talOS/launcher)",
        "LOG_DUMP": "$(rlocationpath //talOS/launcher:log_dump)",
    },
    tags = ["integration"],
    deps = [
        "//talOS/build:udp_ports",
        "//talOS/memory:shm_name",
        "@rules_python//python/runfiles",
    ],
)

# The simulator alone, as a child process: --describe and its flag checks,
# a run without a config, its Driver Station and State datagrams over
# loopback UDP (REQ-DEV-05, REQ-DEV-10, REQ-CONTRACT-30), and /sim/state
# truth publication under --physics. Over 1 s, integration lane: cases run
# the simulator for 0.3 s to 0.6 s of real time each.
py_test(
    name = "sim_gateway_test",
    size = "small",
    srcs = ["sim_gateway_test.py"],
    data = [":sim_gateway"],
    env = {"SIM_GATEWAY": "$(rlocationpath :sim_gateway)"},
    tags = ["integration"],
    deps = [
        "//talOS/build:udp_ports",
        "//talOS/memory:shm_name",
        "@rules_python//python/runfiles",
    ],
)

# Fail-closed CLI flag parsing for sim_gateway (fast lane: no sockets/waits).
py_test(
    name = "sim_gateway_cli_test",
    size = "small",
    srcs = ["sim_gateway_cli_test.py"],
    data = [":sim_gateway"],
    env = {"SIM_GATEWAY": "$(rlocationpath :sim_gateway)"},
    legacy_create_init = False,
    deps = ["@rules_python//python/runfiles"],
)

# Integration: live loopback Virtual-DS UDP input and atomic port-file
# lifecycle in sim_gateway (REQ-DEV-05, REQ-SAFE-35).
py_test(
    name = "sim_gateway_virtual_ds_test",
    size = "small",
    srcs = ["sim_gateway_virtual_ds_test.py"],
    data = [":sim_gateway"],
    env = {"SIM_GATEWAY": "$(rlocationpath :sim_gateway)"},
    legacy_create_init = False,
    tags = ["integration"],
    deps = [
        "//talOS/build:udp_ports",
        "//talOS/memory:shm_name",
        "@rules_python//python/runfiles",
    ],
)

talos_cc_node(
    name = "bench_motor",
    testonly = True,
    srcs = ["bench_motor_fixture.cc"],
    node_name = "bench_motor",
    deps = [
        "//talOS/devices",
        "//talOS/msgs:control",
    ],
)

# perf (REQ-SAFE-14, REQ-SAFE-22, REQ-OPS-20): replays the physical bench's
# 65 ms CAN/feedback silence (RESET-3) and 410 ms link blackout hole (RT-28)
# through a full launched graph (launcher + hardware_node + sim_gateway
# --physics + teleop + bench_motor). Over 5 s, perf lane: two real-time
# sessions (~1.5 s and ~2.2 s) asserting 50 ms owner-timeout and 100 ms
# command-timeout bounds; tagged `perf` and `exclusive` so it runs locally
# on quiet hardware rather than flaking cloud CI across host pauses.
py_test(
    name = "bench_faults_test",
    size = "small",
    srcs = [
        "bench_faults_test.py",
        "//talOS/build:sim_check.py",
    ],
    data = [
        ":bench_motor",
        ":sim_gateway",
        "//talOS/bridge:hardware_node",
        "//talOS/launcher",
        "//talOS/launcher:log_dump",
        "//talOS/teleop:node",
    ],
    env = {
        "LAUNCHER": "$(rlocationpath //talOS/launcher)",
        "LOG_DUMP": "$(rlocationpath //talOS/launcher:log_dump)",
    },
    legacy_create_init = False,
    main = "bench_faults_test.py",
    # Launches five instrumented processes per session; host-timing sensitive
    # across the 50 ms owner timeout, so it lives in the local `perf` lane
    # (and keeps no_macos_sanitizer for macOS TSan nightly runs; TODO.md CI-13).
    tags = [
        "exclusive",
        "no_macos_sanitizer",
        "perf",
    ],
    deps = [
        "//talOS/memory:shm_name",
        "@rules_python//python/runfiles",
    ],
)
