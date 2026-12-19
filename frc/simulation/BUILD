load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("@rules_python//python:defs.bzl", "py_binary", "py_library", "py_test")

# 1:1 differential parity between SwerveDynamicModel and PhysicsSimBackend.
cc_test(
    name = "swerve_dynamics_parity_test",
    size = "small",
    srcs = ["swerve_dynamics_parity_test.cc"],
    deps = [
        "//frc/trajectory",
        "//talOS/hardware:sim_physics_testing",
        "@googletest//:gtest_main",
    ],
)

# Game-agnostic, deterministic MJCF-items -> glTF 2.0 binary (GLB) exporter
# (REQ-DEV-53). Pure Python stdlib with zero @mujoco dependency.
py_library(
    name = "field_glb",
    srcs = ["field_glb.py"],
    visibility = ["//visibility:public"],
)

# REQ-DEV-53: deterministic GLB export, header/chunk alignment, box/cylinder/
# convex-hull outward winding, plane filtering, sRGB linearization and BLEND
# materials, Z-up -> Y-up root rotation, and fail-closed validation.
py_test(
    name = "field_glb_test",
    size = "small",
    srcs = ["field_glb_test.py"],
    legacy_create_init = False,
    deps = [":field_glb"],
)

# Deterministic robot MJCF XML -> glTF 2.0 binary (GLB) converter
# (REQ-DEV-42, REQ-DEV-56). Pure Python stdlib with zero @mujoco dependency.
py_library(
    name = "robot_glb_lib",
    srcs = [
        "robot_glb.py",
        "robot_glb_geom.py",
    ],
    visibility = ["//visibility:public"],
    deps = [":field_glb"],
)

py_binary(
    name = "robot_glb",
    srcs = ["robot_glb.py"],
    legacy_create_init = False,
    main = "robot_glb.py",
    visibility = ["//visibility:public"],
    deps = [":robot_glb_lib"],
)

py_test(
    name = "robot_glb_test",
    size = "small",
    srcs = ["robot_glb_test.py"],
    legacy_create_init = False,
    deps = [
        ":field_glb",
        ":robot_glb_lib",
    ],
)

# Game-agnostic MJCF math, static item, AprilTag panel, and XML builders
# pairing with :field_glb (REQ-DEV-53). Pure Python stdlib, zero @mujoco dep.
py_library(
    name = "field_mjcf",
    srcs = ["field_mjcf.py"],
    visibility = ["//visibility:public"],
)

py_test(
    name = "field_mjcf_test",
    size = "small",
    srcs = ["field_mjcf_test.py"],
    legacy_create_init = False,
    deps = [
        ":field_glb",
        ":field_mjcf",
    ],
)

# Deterministic FRC sim2real perturbation tiers and paired CRN exact McNemar
# scorecard (REQ-DEV-53, REQ-SAFE-31). Pure Python stdlib, zero @mujoco dep.
py_library(
    name = "gauntlet",
    srcs = ["gauntlet.py"],
    visibility = ["//visibility:public"],
)

py_test(
    name = "gauntlet_test",
    size = "small",
    srcs = ["gauntlet_test.py"],
    legacy_create_init = False,
    deps = [":gauntlet"],
)

# Generic Python simulation harness utilities (REQ-DEV-05, REQ-RT-07):
# runfile/workspace resolution, bazel-bin staging, macOS realtime checks,
# log_dump JSONL decoding, v7/v8 .tlog walking, POSIX SHM cleanup, dense
# actuation-window assertions, and SimSession lifecycle context manager.
py_library(
    name = "sim_harness",
    srcs = ["sim_harness.py"],
    visibility = ["//visibility:public"],
    deps = [
        "//talOS/build:udp_ports",
        "//talOS/launcher:tlog_read",
        "//talOS/memory:shm_name",
        "@rules_python//python/runfiles",
    ],
)

py_test(
    name = "sim_harness_test",
    size = "small",
    srcs = ["sim_harness_test.py"],
    legacy_create_init = False,
    deps = [
        ":sim_harness",
        "//talOS/launcher:tlog_read",
    ],
)

# Generic pose-estimator accuracy engine, scorer, gate, and CLI (REQ-DEV-05).
py_library(
    name = "accuracy",
    srcs = [
        "accuracy.py",
        "accuracy_scoring.py",
    ],
    visibility = ["//visibility:public"],
    deps = [
        ":sim_harness",
        "//talOS/build:udp_ports",
        "@rules_python//python/runfiles",
    ],
)

py_test(
    name = "accuracy_test",
    size = "small",
    srcs = ["accuracy_test.py"],
    legacy_create_init = False,
    deps = [":accuracy"],
)

# Shared host-stall, freeze-attribution, and process-sampling diagnostics for
# long simulation soaks (talOS/process/host_qualification.h, REQ-DEV-05, REQ-SAFE-31).
py_library(
    name = "soak_diagnostics",
    testonly = True,
    srcs = ["soak_diagnostics.py"],
    visibility = ["//visibility:public"],
    deps = ["//talOS/launcher:host_stalls"],
)

# Generic fault-injection soak harness (REQ-DEV-05, REQ-SAFE-31).
py_library(
    name = "soak_runner",
    testonly = True,
    srcs = ["soak_runner.py"],
    visibility = ["//visibility:public"],
    deps = [
        ":sim_harness",
        ":soak_diagnostics",
        "//talOS/build:udp_ports",
    ],
)

py_test(
    name = "soak_runner_test",
    size = "small",
    srcs = ["soak_runner_test.py"],
    legacy_create_init = False,
    deps = [
        ":soak_diagnostics",
        ":soak_runner",
        "//talOS/launcher:tlog_read",
    ],
)

# Generic recorded FRC match rehearsal runner (REQ-DEV-05, REQ-SAFE-31).
py_library(
    name = "match_rehearsal",
    srcs = ["match_rehearsal.py"],
    visibility = ["//visibility:public"],
    deps = [":sim_harness"],
)

py_test(
    name = "match_rehearsal_test",
    size = "small",
    srcs = ["match_rehearsal_test.py"],
    legacy_create_init = False,
    deps = [
        ":match_rehearsal",
        "//talOS/launcher:tlog_read",
    ],
)
