load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("//talOS/build:mujoco.bzl", "talos_mujoco_gateway")

# Minimal synthetic test arena (16 x 8 m, 16 free 0.075 m spheres, overhead bar,
# blue target bin) used by talOS MuJoCo framework tests and examples/mujoco_rig.
exports_files(
    ["arena.xml"],
    visibility = ["//visibility:public"],
)

cc_library(
    name = "rules",
    srcs = ["rules.cc"],
    hdrs = ["rules.h"],
    visibility = ["//talOS/simulation/mujoco:__subpackages__"],
    deps = [
        "//talOS/simulation/mujoco:frc_match_rules",
        "//talOS/simulation/mujoco:game",
        "@mujoco",
    ],
)

# component (REQ-DEV-40, REQ-DEV-43): ArenaRules preloads, periods, downward
# blue_goal scoring, parking/return, seeded game message, refusals, and zero
# allocations in ObserveMatch/AfterStep.
cc_test(
    name = "rules_test",
    size = "small",
    srcs = ["rules_test.cc"],
    data = ["arena.xml"],
    env = {"ARENA_XML": "$(rlocationpath arena.xml)"},
    deps = [
        ":rules",
        "//talOS/hardware:sim_messages",
        "//talOS/node:allocation_probe",
        "//talOS/simulation/mujoco:plant_testing",
        "@googletest//:gtest_main",
        "@mujoco",
        "@rules_cc//cc/runfiles",
    ],
)

# Synthetic-arena MuJoCo gateway carrying ArenaRules and arena.xml as its
# default field model.
talos_mujoco_gateway(
    name = "sim_gateway",
    field_model = "arena.xml",
    rules = ":rules",
    visibility = ["//visibility:public"],
)
