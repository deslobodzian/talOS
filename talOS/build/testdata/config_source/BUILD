load("//talOS/build:config_source_test.bzl", "config_source_tree")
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

# Generated directories: one holding a subsystem file a config could name
# (path = "tree_with_config/subsystems/arm.toml"), and one of pages, as
# Studio's built site is in a robot's sim data.
config_source_tree(
    name = "tree_with_config",
    testonly = True,
    files = [
        "index.html",
        "subsystems/arm.toml",
    ],
)

config_source_tree(
    name = "tree_of_pages",
    testonly = True,
    files = [
        "assets/drive.js",
        "drive.html",
        "index.html",
    ],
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

talos_sim(
    name = "sim_tree_with_config",
    testonly = True,
    config = "robot.toml",
    data = [":tree_with_config"],
    nodes = [],
    tags = ["manual"],
)

talos_graph_test(
    name = "graph_tree_with_config",
    config = "robot.toml",
    data = [":tree_with_config"],
    nodes = [],
    tags = ["manual"],
)

talos_sim(
    name = "sim_tree_of_pages",
    testonly = True,
    config = "robot.toml",
    data = [":tree_of_pages"],
    nodes = [],
    tags = ["manual"],
)

# Stand-ins for node binaries (a node entry or the hardware node): the
# check reads any target's runfiles, so a filegroup's data is a node's.
# One carries a generated subsystem file, one a generated directory
# holding one, one a committed subsystem file, and one generated files
# that are not configs, as a node's schema and shared library are.
filegroup(
    name = "node_with_generated_config",
    testonly = True,
    data = [":generated_subsystem.toml"],
)

filegroup(
    name = "node_with_tree_with_config",
    testonly = True,
    data = [":tree_with_config"],
)

filegroup(
    name = "node_with_source_config",
    testonly = True,
    data = ["subsystem.toml"],
)

genrule(
    name = "node_files",
    testonly = True,
    outs = [
        "libnode.so",
        "node.bfbs",
    ],
    cmd = "touch $(OUTS)",
)

filegroup(
    name = "node_with_generated_files",
    testonly = True,
    data = [":node_files"],
)

talos_sim(
    name = "sim_node_generated_config",
    testonly = True,
    config = "robot.toml",
    nodes = [":node_with_generated_config"],
    tags = ["manual"],
)

talos_graph_test(
    name = "graph_node_generated_config",
    config = "robot.toml",
    nodes = [":node_with_generated_config"],
    tags = ["manual"],
)

talos_sim(
    name = "sim_hardware_node_generated_config",
    testonly = True,
    config = "robot.toml",
    hardware_node = ":node_with_generated_config",
    nodes = [],
    tags = ["manual"],
)

talos_graph_test(
    name = "graph_hardware_node_generated_config",
    config = "robot.toml",
    hardware_node = ":node_with_generated_config",
    nodes = [],
    tags = ["manual"],
)

talos_sim(
    name = "sim_node_tree_with_config",
    testonly = True,
    config = "robot.toml",
    nodes = [":node_with_tree_with_config"],
    tags = ["manual"],
)

talos_graph_test(
    name = "graph_node_tree_with_config",
    config = "robot.toml",
    nodes = [":node_with_tree_with_config"],
    tags = ["manual"],
)

talos_sim(
    name = "sim_hardware_node_tree_with_config",
    testonly = True,
    config = "robot.toml",
    hardware_node = ":node_with_tree_with_config",
    nodes = [],
    tags = ["manual"],
)

talos_graph_test(
    name = "graph_hardware_node_tree_with_config",
    config = "robot.toml",
    hardware_node = ":node_with_tree_with_config",
    nodes = [],
    tags = ["manual"],
)

talos_sim(
    name = "sim_node_files",
    testonly = True,
    config = "robot.toml",
    hardware_node = ":node_with_generated_files",
    nodes = [
        ":node_with_generated_files",
        ":node_with_source_config",
    ],
    tags = ["manual"],
)

talos_graph_test(
    name = "graph_node_files",
    config = "robot.toml",
    hardware_node = ":node_with_source_config",
    nodes = [":node_with_generated_files"],
    tags = ["manual"],
)
