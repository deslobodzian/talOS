load("//talOS/build:contract.bzl", "talos_bundle", "talos_graph_test", "talos_sim")

# config_source_test's fixtures (//talOS/build). Every macro target is
# manual: those given a generated config fail analysis by design, and the
# test only analyses the others.
package(default_visibility = ["//talOS/build:__pkg__"])

# A config and a subsystem file a script writes, as a robot's BUILD could
# make them from a committed file of another name.
genrule(
    name = "generated_files",
    testonly = True,
    outs = [
        "generated.toml",
        "generated_subsystem.toml",
    ],
    cmd = "printf '[robot]\\ncommissioned = true\\n' > $(location generated.toml) && " +
          "printf '[subsystem]\\nname = \"arm\"\\n' > $(location generated_subsystem.toml)",
)

# The manifests talos_bundle requires beside its config; analysis never
# reads them.
genrule(
    name = "manifests",
    testonly = True,
    outs = [
        "generated_manifest.bzl",
        "robot_manifest.bzl",
    ],
    cmd = "for f in $(OUTS); do printf 'NODES = []\\nCONFIG_FILES = []\\n' > $$f; done",
)

alias(
    name = "aliased_subsystem",
    testonly = True,
    actual = ":generated_subsystem.toml",
)

filegroup(
    name = "source_files",
    testonly = True,
    srcs = ["subsystem.toml"],
)

# A source file itself, carrying a generated subsystem file in its runfiles.
filegroup(
    name = "carrier",
    testonly = True,
    srcs = ["subsystem.toml"],
    data = [":generated_subsystem.toml"],
)

talos_bundle(
    name = "bundle_generated_config",
    testonly = True,
    config = ":generated.toml",
    nodes = ["//talOS/bridge:hardware_node"],
    tags = ["manual"],
)

talos_bundle(
    name = "bundle_generated_subsystem",
    testonly = True,
    config = "robot.toml",
    config_files = [":generated_subsystem.toml"],
    nodes = ["//talOS/bridge:hardware_node"],
    tags = ["manual"],
)

talos_bundle(
    name = "bundle_sources",
    testonly = True,
    config = "robot.toml",
    config_files = [":source_files"],
    nodes = ["//talOS/bridge:hardware_node"],
    tags = ["manual"],
)

talos_graph_test(
    name = "graph_generated_config",
    config = ":generated.toml",
    nodes = [],
    tags = ["manual"],
)

talos_graph_test(
    name = "graph_sources",
    config = "robot.toml",
    data = ["subsystem.toml"],
    nodes = [],
    tags = ["manual"],
)

talos_sim(
    name = "sim_aliased_subsystem",
    testonly = True,
    config = "robot.toml",
    data = [":aliased_subsystem"],
    nodes = [],
    tags = ["manual"],
)

talos_sim(
    name = "sim_carried_subsystem",
    testonly = True,
    config = "robot.toml",
    data = [":carrier"],
    nodes = [],
    tags = ["manual"],
)

talos_sim(
    name = "sim_sources",
    testonly = True,
    config = "robot.toml",
    data = [
        ":source_files",
        "//talOS/simulation:sim_gateway",
    ],
    nodes = [],
    tags = ["manual"],
)
