load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("//talOS/build:contract.bzl", "talos_messages")

# //tools:new_subsystem_test compares the scaffold's ceilings comment with the
# header's kCeiling* constants.
exports_files(
    ["config.h"],
    visibility = ["//tools:__pkg__"],
)

# BridgeStatus (namespace bridge) and its topic (/hw/status): lives in
# //talOS/hardware/status so its generated topics.h does not collide with
# :sim_messages below.
alias(
    name = "bridge_messages",
    actual = "//talOS/hardware/status:messages",
    visibility = ["//visibility:public"],
)

alias(
    name = "bridge_messages_py",
    actual = "//talOS/hardware/status:messages_py",
    visibility = ["//visibility:public"],
)

# The gateway boots a stream has been in, current and recently retired: the
# State ordering gate (via clock_offset) and every Driver Station consumer.
cc_library(
    name = "boot_history",
    hdrs = ["boot_history.h"],
    visibility = ["//talOS:__subpackages__"],
)

# The gateway-to-node clock mapping the bridge publishes on /hw/status, also
# run by talos::testing::SimHardware when it plays the bridge.
cc_library(
    name = "clock_offset",
    srcs = ["clock_offset.cc"],
    hdrs = ["clock_offset.h"],
    visibility = ["//talOS:__subpackages__"],
    deps = [":boot_history"],
)

# The /hw/status CAN bus table, assembled from the one bus slot each State
# reports, also run by talos::testing::SimHardware when it plays the bridge.
cc_library(
    name = "can_buses",
    hdrs = ["can_buses.h"],
    visibility = ["//talOS:__subpackages__"],
    deps = [
        ":bridge_messages",
        ":codecs",
    ],
)

# The request merge rules (owner timeout, admission, merged observation),
# also run by talos::testing::SimHardware when it plays the bridge.
cc_library(
    name = "merge",
    srcs = ["merge.cc"],
    hdrs = ["merge.h"],
    visibility = ["//talOS:__subpackages__"],
    deps = [":config"],
)

# Simulation ground truth (reserved owner `sim`), written only by a simulator,
# never on a robot: the simulated robot's true 2D field pose and field-frame
# velocity as geometry.OdometrySample on /sim/state and 6-DoF pose/twist as
# sim.ChassisPose on /sim/state/chassis (a physics-backed simulator), the match
# a field's game rules referee as sim.MatchState (sim.fbs) on /sim/state/match,
# per-camera tag visibility as sim.VisionVisibility on /sim/state/vision,
# per-wheel contact telemetry as sim.WheelContacts on /sim/state/wheels, and
# where the field's game pieces are as sim.GamePieces on /sim/telemetry/pieces
# (the MuJoCo gateway's, for Studio).
talos_messages(
    name = "sim_messages",
    srcs = ["sim.fbs"],
    include_prefix = "sim",
    topics = {
        "chassis": "/sim/state/chassis",
        "match_state": "/sim/state/match",
        "pieces": "/sim/telemetry/pieces",
        "state": "/sim/state",
        "vision": "/sim/state/vision",
        "wheels": "/sim/state/wheels",
    },
    visibility = ["//visibility:public"],
    deps = ["//talOS/msgs:geometry"],
)

# The rings of the simulation truth topics whose ring is not MAX_SLOTS,
# for their writer and readers alike.
cc_library(
    name = "sim_rings",
    hdrs = ["sim_rings.h"],
    visibility = ["//visibility:public"],
)

# Deterministic FNV-1a 32-bit camera ID contract shared between MuJoCo's
# /sim/state/vision publisher and simulated vision camera nodes (REQ-DEV-54).
cc_library(
    name = "sim_vision_id",
    hdrs = ["sim_vision_id.h"],
    visibility = ["//visibility:public"],
)

# Compile-time checks of sim.fbs's shared-memory layout: building it is the
# check (sim_layout_asserts.cc).
cc_library(
    name = "sim_layout_asserts",
    testonly = True,
    srcs = ["sim_layout_asserts.cc"],
    deps = [
        ":sim_messages",
        "//talOS/node",
    ],
)

cc_library(
    name = "config",
    srcs = ["config.cc"],
    hdrs = [
        "config.h",
        "config_visit.h",
        "fixed_containers.h",
    ],
    visibility = ["//visibility:public"],
    deps = ["//talOS/driver_station"],
)

# Pure wire codecs, packets, gating predicates and state machine (no UDP
# Endpoint or sockets), so log readers and studio/review decode recorded
# hardware packets without linking transport code (REQ-SAFE-35).
cc_library(
    name = "codecs",
    srcs = [
        "config_wire.cc",
        "gateway.cc",
        "gateway_health.cc",
        "gateway_recovery.cc",
        "messages.cc",
        "tuning.cc",
    ],
    hdrs = [
        "config_error.h",
        "config_wire.h",
        # Invalid samples and total feedback loss, shared with
        # testing::SimHardware.
        "feedback.h",
        # Shared gating predicates, for the gateway and for hardware-owning
        # nodes: pure functions over State, so gate_test needs no loop and no
        # transport.
        "gate.h",
        "gateway.h",
        "gateway_health.h",
        "messages.h",
        "packet.h",
        "tuning.h",
    ],
    visibility = [
        "//bench/main_processor/swerve_module:__pkg__",
        "//controller_processor/rio:__pkg__",
        "//studio:__subpackages__",
        "//talOS:__subpackages__",
        "//tools:__pkg__",
    ],
    deps = [
        ":config",
        "//talOS/driver_station:little_endian",
        "//talOS/protocol:frame",
        "//talOS/schema:identity",
    ],
)

# UDP transport Endpoint wrapping Gateway over //talOS/protocol (sockets).
cc_library(
    name = "endpoint",
    srcs = ["endpoint.cc"],
    hdrs = ["endpoint.h"],
    visibility = [
        "//controller_processor/rio:__pkg__",
        "//talOS:__subpackages__",
    ],
    deps = [
        ":codecs",
        "//talOS/protocol",
    ],
)

# Deterministic ideal-actuator fake Backend (header-only, no physics model or
# UDP transport), shared by gateway/bridge/devices tests and RoboRIO sim.
cc_library(
    name = "sim_backend",
    hdrs = ["sim_backend.h"],
    visibility = [
        "//controller_processor/rio:__pkg__",
        "//talOS:__subpackages__",
    ],
    deps = [":codecs"],
)

# Physics-backed simulated Backend (DC motor, swerve chassis, battery,
# sensors, noise, external plant hook); kept out of non-sim builds.
cc_library(
    name = "sim_physics",
    srcs = [
        "sim_physics.cc",
        "sim_physics_battery.cc",
        "sim_physics_dynamics.cc",
        "sim_physics_feedback.cc",
        "sim_physics_plant.cc",
        "sim_physics_step.cc",
    ],
    hdrs = [
        "sim_models.h",
        "sim_noise.h",
        "sim_physics.h",
        "sim_plant.h",
        "sim_world_state.h",
    ],
    visibility = ["//talOS:__subpackages__"],
    deps = [
        ":codecs",
        ":config",
        ":sim_backend",
        "//talOS/dynamics:dc_motor_model",
    ],
)

# Thin compatibility aggregator for external callers; internal targets should
# depend directly on :codecs, :endpoint, :sim_backend, or :sim_physics.
cc_library(
    name = "hardware",
    visibility = [
        "//bench/main_processor/swerve_module:__pkg__",
        "//controller_processor/rio:__pkg__",
        "//studio:__subpackages__",
        "//talOS:__subpackages__",
        "//tools:__pkg__",
    ],
    deps = [
        ":codecs",
        ":config",
        ":endpoint",
        ":sim_backend",
        ":sim_physics",
        "//talOS/protocol",
        "//talOS/schema:identity",
    ],
)

# Testonly access to PhysicsSimBackend for the FRC swerve dynamics parity test.
# Non-testonly targets cannot link it.
cc_library(
    name = "sim_physics_testing",
    testonly = True,
    visibility = ["//frc/simulation:__pkg__"],
    deps = [":sim_physics"],
)

# The swerve configuration, recording backend and command builder the
# gateway tests share.
cc_library(
    name = "gateway_test_support",
    testonly = True,
    hdrs = ["gateway_test_support.h"],
    deps = [":codecs"],
)

# Host-only gtest fixtures and builders shared across the split gateway tests
# (kept separate from gateway_test_support so RoboRIO tests stay gtest-free).
cc_library(
    name = "gateway_test_helpers",
    testonly = True,
    hdrs = ["gateway_test_helpers.h"],
    deps = [
        ":codecs",
        ":gateway_test_support",
        "@googletest//:gtest",
    ],
)

cc_test(
    name = "gateway_test",
    size = "small",
    srcs = ["gateway_test.cc"],
    deps = [
        ":codecs",
        ":gateway_test_helpers",
        ":gateway_test_support",
        ":sim_backend",
        ":sim_physics",
        "//talOS/process:test_support",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "gateway_messages_test",
    size = "small",
    srcs = ["gateway_messages_test.cc"],
    deps = [
        ":codecs",
        ":endpoint",
        ":gateway_test_helpers",
        ":gateway_test_support",
        "//talOS/protocol",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "gateway_config_wire_test",
    size = "small",
    srcs = ["gateway_config_wire_test.cc"],
    deps = [
        ":codecs",
        ":gateway_test_helpers",
        ":gateway_test_support",
        ":sim_backend",
        "//talOS/process:test_support",
        "//talOS/protocol",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "gateway_feedback_test",
    size = "small",
    srcs = ["gateway_feedback_test.cc"],
    deps = [
        ":codecs",
        ":gateway_test_helpers",
        ":gateway_test_support",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "gateway_apply_fault_test",
    size = "small",
    srcs = ["gateway_apply_fault_test.cc"],
    deps = [
        ":codecs",
        ":gateway_test_helpers",
        ":gateway_test_support",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "gateway_reset_restore_test",
    size = "small",
    srcs = ["gateway_reset_restore_test.cc"],
    deps = [
        ":codecs",
        ":gateway_test_helpers",
        ":gateway_test_support",
        ":sim_backend",
        ":sim_physics",
        "@googletest//:gtest_main",
    ],
)

# Loopback UDP companion and rig shared by gateway_endpoint_test's sources.
cc_library(
    name = "gateway_endpoint_test_support",
    testonly = True,
    srcs = ["gateway_endpoint_test_support.cc"],
    hdrs = ["gateway_endpoint_test_support.h"],
    deps = [
        ":codecs",
        ":endpoint",
        ":gateway_test_support",
        "//talOS/protocol",
        "@googletest//:gtest",
    ],
)

# The Endpoint over a loopback UDP socket: its waits poll the socket on the
# real clock, so it runs in the integration lane, apart from gateway_test.
cc_test(
    name = "gateway_endpoint_test",
    size = "small",
    srcs = [
        "gateway_endpoint_commands_test.cc",
        "gateway_endpoint_test.cc",
    ],
    tags = ["integration"],
    deps = [
        ":codecs",
        ":endpoint",
        ":gateway_endpoint_test_support",
        ":gateway_test_support",
        ":sim_backend",
        "//talOS/protocol",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "gateway_scenario_test",
    size = "small",
    srcs = ["gateway_scenario_test.cc"],
    deps = [
        ":codecs",
        ":sim_backend",
        "@googletest//:gtest_main",
    ],
)

# REQ-DEV-47: a follower and the CANcoders it reads in each simulated
# backend, judged against what the RoboRIO reports.
cc_test(
    name = "follower_feedback_test",
    size = "small",
    srcs = ["follower_feedback_test.cc"],
    deps = [
        ":codecs",
        ":sim_backend",
        ":sim_physics",
        "@googletest//:gtest_main",
    ],
)

# Shared fixtures and builders for the split physics simulator tests.
cc_library(
    name = "sim_physics_test_support",
    testonly = True,
    hdrs = ["sim_physics_test_support.h"],
    deps = [
        ":codecs",
        ":config",
        ":sim_physics",
    ],
)

cc_test(
    name = "sim_physics_test",
    size = "small",
    srcs = ["sim_physics_test.cc"],
    deps = [
        ":codecs",
        ":sim_backend",
        ":sim_physics",
        ":sim_physics_test_support",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "sim_physics_believability_test",
    size = "small",
    srcs = ["sim_physics_believability_test.cc"],
    deps = [
        ":codecs",
        ":sim_backend",
        ":sim_physics",
        ":sim_physics_test_support",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "sim_physics_dynamics_test",
    size = "small",
    srcs = ["sim_physics_dynamics_test.cc"],
    deps = [
        ":sim_physics",
        ":sim_physics_test_support",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "sim_physics_plant_test",
    size = "small",
    srcs = ["sim_physics_plant_test.cc"],
    deps = [
        ":sim_physics",
        ":sim_physics_test_support",
        "@googletest//:gtest_main",
    ],
)

# The State and Command bytes of the current hardware protocol: an encoding
# change fails it until kProtocolVersion is bumped (REQ-OPS-51).
cc_test(
    name = "wire_golden_test",
    size = "small",
    srcs = ["wire_golden_test.cc"],
    deps = [
        ":codecs",
        "//talOS/protocol",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "gate_test",
    size = "small",
    srcs = ["gate_test.cc"],
    deps = [
        ":codecs",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "codec_fuzz_test",
    size = "small",
    srcs = ["codec_fuzz_test.cc"],
    deps = [
        ":clock_offset",
        ":codecs",
        "//talOS/protocol:fuzz_corpus",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "config_validate_test",
    size = "small",
    srcs = ["config_validate_test.cc"],
    deps = [
        ":codecs",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "clock_offset_test",
    size = "small",
    srcs = ["clock_offset_test.cc"],
    deps = [
        ":clock_offset",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "can_buses_test",
    size = "small",
    srcs = ["can_buses_test.cc"],
    deps = [
        ":bridge_messages",
        ":can_buses",
        ":codecs",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "merge_test",
    size = "small",
    srcs = ["merge_test.cc"],
    deps = [
        ":merge",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "phoenix6_wave2_test",
    size = "small",
    srcs = ["phoenix6_wave2_test.cc"],
    deps = [
        ":codecs",
        ":sim_backend",
        ":sim_physics",
        "@googletest//:gtest_main",
    ],
)

cc_test(
    name = "tuning_test",
    size = "small",
    srcs = ["tuning_test.cc"],
    deps = [
        ":codecs",
        ":sim_physics",
        "@googletest//:gtest_main",
    ],
)
