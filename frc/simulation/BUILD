load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("@rules_python//python:defs.bzl", "py_library", "py_test")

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

# Generic Python simulation harness utilities (REQ-DEV-05, REQ-RT-07):
# runfile/workspace resolution, bazel-bin staging, macOS realtime checks,
# log_dump JSONL decoding, v7/v8 .tlog walking, POSIX SHM cleanup, and dense
# actuation-window assertions.
py_library(
    name = "sim_harness",
    srcs = ["sim_harness.py"],
    visibility = ["//visibility:public"],
    deps = [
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
