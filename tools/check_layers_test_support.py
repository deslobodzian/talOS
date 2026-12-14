"""Shared graph and source fixtures for tools/check_layers* tests."""

import collections
import io

from tools.layers import bazel_checks, cpp_scan, policy

NODE_BUILD = (
    'load("//talOS/build:contract.bzl", "talos_cc_node")\n'
    'talos_cc_node(name = "node", srcs = ["arm.cc"], node_name = "arm")\n'
)

# label -> (generator macro or None, [deps]). Every label is a rule.
# ALLOWLIST is empty and this graph passes with no exceptions.
GRAPH = {
    "//talOS/memory:residency": (None, []),
    "//talOS/memory:shared_memory": (None, ["//talOS/memory:residency"]),
    "//talOS/rtms:process_liveness": (None, []),
    "//talOS/rtms:rtms": (None, ["//talOS/memory:shared_memory",
                                 "//talOS/rtms:process_liveness"]),
    "//talOS/rtms:wake": (None, []),
    "//talOS/ipc:concepts": (None, []),
    "//talOS/ipc:ipc": (None, ["//talOS/ipc:concepts", "//talOS/rtms:rtms"]),
    "//talOS/events:events_os": (None, ["//talOS/rtms:wake"]),
    "//talOS/events:events": (None, ["//talOS/events:events_os",
                                     "//talOS/rtms:rtms"]),
    "//talOS/events:input_replay": (None, ["//talOS/events:events"]),
    "//talOS/hardware:config": (None, []),
    "//talOS/hardware:merge": (None, []),
    "//talOS/protocol:frame": (None, []),
    "//talOS/protocol:protocol": (None, ["//talOS/protocol:frame"]),
    "//talOS/hardware:codecs": (None, ["//talOS/hardware:config",
                                       "//talOS/protocol:frame"]),
    "//talOS/hardware:endpoint": (None, ["//talOS/hardware:codecs",
                                         "//talOS/protocol:protocol"]),
    "//talOS/hardware:sim_backend": (None, ["//talOS/hardware:codecs"]),
    "//talOS/hardware:sim_physics": (None, ["//talOS/hardware:codecs",
                                            "//talOS/hardware:config",
                                            "//talOS/hardware:sim_backend",
                                            "//talOS/dynamics:dc_motor_model"]),
    "//talOS/hardware:hardware": (None, ["//talOS/hardware:codecs",
                                         "//talOS/hardware:config",
                                         "//talOS/hardware:endpoint",
                                         "//talOS/hardware:sim_backend",
                                         "//talOS/hardware:sim_physics",
                                         "//talOS/protocol:protocol"]),
    "//talOS/bridge:messages": (None, []),
    "//talOS/launcher:hardware_record": (None, ["//talOS/bridge:messages",
                                                "//talOS/hardware:codecs",
                                                "//talOS/protocol:frame"]),
    "//talOS/launcher:session_retention": (
        None, ["//talOS/launcher:hardware_record",
               "//talOS/hardware:codecs",
               "//talOS/protocol:frame"]),
    "//studio/bridge:json_format": (None, []),
    "//studio/bridge:system": (None, ["//studio/bridge:json_format",
                                      "//talOS/introspection:registry"]),
    "//studio/review:review": (None, ["//studio/bridge:json_format",
                                      "//talOS/hardware:codecs",
                                      "//talOS/launcher:hardware_record",
                                      "//talOS/launcher:session_retention",
                                      "//talOS/telemetry:channels"]),
    "//studio/review:studio_review": (None, ["//studio/review:review"]),
    "//studio/auto:auto_api": (None, ["//talOS/configuration:configuration"]),
    "//studio/auto:auto_builder": (None, ["//studio/auto:auto_api"]),
    "//talOS/introspection:names": (None, []),
    "//talOS/introspection:registry": (None, ["//talOS/memory:shared_memory",
                                              "//talOS/rtms:process_liveness"]),
    "//talOS/introspection:reporter": (None, ["//talOS/introspection:registry",
                                              "//talOS/memory:residency"]),
    "//talOS/configuration:configuration": (None, ["//talOS/hardware:config",
                                                   "//talOS/introspection:names"]),
    "//talOS/node:loop_port": (None, []),
    "//talOS/node:access_hdr": (None, []),
    "//talOS/node:access": (None, ["//talOS/node:node"]),
    "//talOS/node:node": (None, ["//talOS/events:events",
                                 "//talOS/events:input_replay",
                                 "//talOS/ipc:concepts",
                                 "//talOS/configuration:configuration",
                                 "//talOS/introspection:reporter"]),
    "//talOS/bridge:node_lib": (None, ["//talOS/hardware:merge",
                                       "//talOS/hardware:codecs"]),
    "//talOS/bridge:hardware_node": (None, ["//talOS/bridge:node_lib"]),
    "//talOS/launcher:launcher_lib": (None, ["//talOS/events:events_os",
                                             "//talOS/introspection:registry"]),
    "//talOS/devices:access_hdr": (None, ["//talOS/hardware:codecs"]),
    "//talOS/devices:devices": (None, ["//talOS/node:node",
                                       "//talOS/node:access",
                                       "//talOS/hardware:codecs"]),
    "//talOS/devices:access": (None, ["//talOS/devices:devices",
                                      "//talOS/hardware:codecs"]),
    "//talOS/devices:testing": (None, ["//talOS/devices:devices",
                                       "//talOS/devices:access",
                                       "//talOS/hardware:merge"]),
    "//talOS/telemetry:channels": (None, ["//talOS/hardware:codecs"]),
    "//talOS/telemetry:telemetry": (None, ["//talOS/telemetry:channels",
                                           "//talOS/node:access"]),
    "//talOS/telemetry:node": ("talos_cc_node", ["//talOS/telemetry:telemetry"]),
    "//talOS/teleop:teleop": (None, ["//talOS/devices:devices",
                                     "//talOS/node:access"]),
    "//talOS/teleop:node": ("talos_cc_node", ["//talOS/teleop:teleop"]),
    "//talOS/node_api:node_api": (None, ["//talOS/devices:devices",
                                         "//talOS/node:access"]),
    "//talOS/node_api:libtalos_node.so": (None, ["//talOS/node_api:node_api"]),
    "//talOS/teleop:libteleop.so": ("talos_cc_shared_node",
                                    ["//talOS/teleop:teleop"]),
    "//talOS/python:talos": (None, ["//talOS/node_api:libtalos_node.so",
                                    "//talOS/teleop:libteleop.so"]),
    "//talOS/dynamics:dc_motor_model": (None, []),
    "//talOS/geometry:geometry": (None, []),
    "//frc/trajectory:trajectory": (None, ["//talOS/geometry:geometry",
                                           "//talOS/dynamics:dc_motor_model"]),
    "//talOS/msgs:geometry": (None, []),
    "//talOS/simulation/mujoco:world_rules": (None, []),
    "//talOS/simulation/mujoco:plant": (None, ["//talOS/simulation/mujoco:world_rules",
                                               "//talOS/hardware:codecs",
                                               "//talOS/hardware:sim_physics"]),
    "//talOS/simulation/mujoco:sim_gateway": (
        None, ["//talOS/simulation/mujoco:plant"]),
    "//examples/mujoco_rig/main_processor/feeder:messages": (
        "talos_messages", []),
    "//examples/mujoco_rig/main_processor/feeder:feeder": (
        None, ["//examples/mujoco_rig/main_processor/feeder:messages",
               "//talOS/devices:devices", "//talOS/node:node"]),
    "//examples/mujoco_rig/main_processor/feeder:node": (
        "talos_cc_node",
        ["//examples/mujoco_rig/main_processor/feeder:feeder",
         "//talOS/node:node"]),
    "//examples/mujoco_rig/main_processor/flywheel:messages": (
        "talos_messages", []),
    "//examples/mujoco_rig/main_processor/flywheel:flywheel": (
        None, ["//examples/mujoco_rig/main_processor/flywheel:messages",
               "//talOS/devices:devices", "//talOS/node:node"]),
    "//examples/mujoco_rig/main_processor/flywheel:node": (
        "talos_cc_node",
        ["//examples/mujoco_rig/main_processor/flywheel:flywheel",
         "//talOS/node:node"]),
    "//examples/mujoco_rig:sim": (
        None, ["//examples/mujoco_rig/main_processor/feeder:node",
               "//examples/mujoco_rig/main_processor/flywheel:node",
               "//talOS/simulation/mujoco:sim_gateway"]),
    "//bench/main_processor/swerve_module:messages": ("talos_messages", []),
    "//bench/main_processor/swerve_module:swerve_module": (
        None, ["//bench/main_processor/swerve_module:messages",
               "//talOS/devices:devices", "//talOS/node:node"]),
    "//bench/main_processor/swerve_module:node": (
        "talos_cc_node",
        ["//bench/main_processor/swerve_module:swerve_module",
         "//talOS/node:node"]),
    "//bench/main_processor/swerve_module:send_target": (
        None, ["//bench/main_processor/swerve_module:messages",
               "//talOS/ipc:ipc", "//talOS/hardware:codecs"]),
    "//bench/main_processor/motor:motor": (
        None, ["//bench/main_processor/swerve_module:messages",
               "//talOS/devices:devices", "//talOS/hardware:config"]),
    "//bench/main_processor/motor:node": (
        "talos_cc_node", ["//bench/main_processor/motor:motor",
                          "//talOS/node:node"]),
    "//bench/main_processor/motor:node_test": (
        None, ["//bench/main_processor/motor:motor"]),
    "//bench/main_processor/gyro:gyro": (
        None, ["//bench/main_processor/swerve_module:messages",
               "//talOS/devices:devices"]),
    "//bench/main_processor/gyro:node": (
        "talos_py_node", ["//bench/main_processor/gyro:gyro"]),
    "//bench/main_processor/simulation:closed_loop_test": (
        None, ["//bench/main_processor/gyro:gyro",
               "//bench/main_processor/swerve_module:swerve_module"]),
    "//bench/main_processor/configuration:config_golden_test": (
        None, ["//bench/main_processor/swerve_module:swerve_module"]),
    "//bench/main_processor:bench_bundle": (
        None, ["//bench/main_processor/swerve_module:node"]),
    "//examples/superstructure/cpp:mechanisms": (
        None, ["//talOS/devices:devices", "//talOS/node:node"]),
    "//examples/superstructure/cpp:libmechanisms.so": (
        "talos_cc_shared_node", ["//examples/superstructure/cpp:mechanisms",
                                 "//talOS/node:node"]),
    "//examples/superstructure/py:elevator": (
        "talos_py_node", ["//examples/superstructure/cpp:libmechanisms.so",
                          "//talOS/python:talos"]),
    "//tools/scaffold_testdata/gripper:gripper": (
        None, ["//talOS/devices:devices", "//talOS/node:node"]),
    "//tools/scaffold_testdata/gripper:node": (
        "talos_cc_node", ["//tools/scaffold_testdata/gripper:gripper",
                          "//talOS/node:node"]),
}

# Rule kinds that are NOT cc_library (defaults to cc_library when omitted).
KINDS = {
    "//bench/main_processor/swerve_module:send_target": "cc_binary",
    "//studio/review:studio_review": "cc_binary",
    "//studio/auto:auto_builder": "cc_binary",
    "//bench/main_processor/swerve_module:node": "talos_node",
    "//bench/main_processor/motor:node": "talos_node",
    "//bench/main_processor/motor:node_test": "cc_test",
    "//bench/main_processor/gyro:node": "talos_node",
    "//bench/main_processor/simulation:closed_loop_test": "cc_test",
    "//bench/main_processor/configuration:config_golden_test": "cc_test",
    "//bench/main_processor:bench_bundle": "talos_bundle",
    "//examples/superstructure/cpp:libmechanisms.so": "cc_shared_library",
    "//examples/superstructure/py:elevator": "talos_node",
    "//tools/scaffold_testdata/gripper:node": "talos_node",
    "//talOS/simulation/mujoco:sim_gateway": "cc_binary",
    "//examples/mujoco_rig/main_processor/feeder:node": "talos_node",
    "//examples/mujoco_rig/main_processor/flywheel:node": "talos_node",
    "//examples/mujoco_rig:sim": "talos_sim",
}

# What `attr(testonly, 1, ...)` returns: every test rule and testonly helper.
TESTONLY = frozenset({
    "//bench/main_processor/motor:node_test",
    "//bench/main_processor/simulation:closed_loop_test",
    "//bench/main_processor/configuration:config_golden_test",
})


def package(label):
    return label[2:].split(":")[0]


def matches(label, pattern):
    if pattern.endswith(":*"):
        return package(label) == pattern[:-2]
    if ":" in pattern:
        return label == "//" + pattern
    root = pattern.removesuffix("/...")
    return package(label) == root or package(label).startswith(root + "/")


# Default restricted visibility table matching the real BUILD files,
# and the public node API the visibility controls look for.
VISIBILITY = {
    "//talOS/node:node": ("//visibility:public",),
    "//talOS/node:access": (
        "//talOS/devices:__pkg__", "//talOS/launcher:__pkg__",
        "//talOS/node:__pkg__", "//talOS/node_api:__pkg__",
        "//talOS/telemetry:__pkg__", "//talOS/teleop:__pkg__",
    ),
    "//talOS/node:access_hdr": ("//visibility:private",),
    "//talOS/node:loop_port": ("//visibility:private",),
    "//talOS/devices:access": (
        "//talOS/devices:__pkg__", "//talOS/mechanisms:__pkg__",
        "//talOS/node_api:__pkg__",
    ),
    "//talOS/devices:access_hdr": ("//visibility:private",),
    "//talOS/rtms:rtms": (
        "//studio:__subpackages__", "//talOS:__subpackages__",
        "//tools:__pkg__",
    ),
    "//talOS/rtms:wake": (
        "//studio:__subpackages__", "//talOS:__subpackages__",
        "//tools:__pkg__",
    ),
    "//talOS/rtms:process_liveness": (
        "//studio:__subpackages__", "//talOS:__subpackages__",
        "//tools:__pkg__",
    ),
    "//talOS/memory:shared_memory": (
        "//studio:__subpackages__", "//talOS:__subpackages__",
        "//tools:__pkg__",
    ),
    "//talOS/memory:residency": ("//talOS:__subpackages__",),
    "//talOS/events:events": (
        "//studio:__subpackages__", "//talOS:__subpackages__",
        "//tools:__pkg__",
    ),
    "//talOS/events:events_os": (
        "//studio:__subpackages__", "//talOS:__subpackages__",
        "//tools:__pkg__",
    ),
    "//talOS/events:input_replay": (
        "//studio:__subpackages__", "//talOS:__subpackages__",
        "//tools:__pkg__",
    ),
    "//talOS/telemetry:telemetry": (
        "//studio:__subpackages__", "//talOS:__subpackages__",
        "//tools:__pkg__",
    ),
    "//talOS/telemetry:channels": (
        "//studio:__subpackages__", "//talOS:__subpackages__",
        "//tools:__pkg__",
    ),
    "//talOS/teleop:teleop": ("//talOS:__subpackages__", "//tools:__pkg__"),
    "//talOS/node_api:node_api": ("//talOS:__subpackages__",),
    "//talOS/bridge:node_lib": ("//talOS:__subpackages__", "//tools:__pkg__"),
    "//talOS/introspection:registry": (
        "//studio:__subpackages__", "//talOS:__subpackages__",
        "//tools:__pkg__",
    ),
    "//talOS/introspection:reporter": (
        "//studio:__subpackages__", "//talOS:__subpackages__",
        "//tools:__pkg__",
    ),
    "//talOS/launcher:launcher_lib": (
        "//bench/main_processor:__pkg__", "//studio:__subpackages__",
        "//talOS:__subpackages__", "//tools:__pkg__",
    ),
    "//talOS/hardware:codecs": (
        "//bench/main_processor/swerve_module:__pkg__",
        "//controller_processor/rio:__pkg__",
        "//studio:__subpackages__", "//talOS:__subpackages__",
        "//tools:__pkg__",
    ),
    "//talOS/hardware:endpoint": (
        "//controller_processor/rio:__pkg__",
        "//talOS:__subpackages__",
    ),
    "//talOS/hardware:sim_backend": (
        "//controller_processor/rio:__pkg__",
        "//talOS:__subpackages__",
    ),
    "//talOS/hardware:sim_physics": (
        "//talOS:__subpackages__",
    ),
    "//talOS/hardware:hardware": (
        "//bench/main_processor/swerve_module:__pkg__",
        "//controller_processor/rio:__pkg__",
        "//studio:__subpackages__", "//talOS:__subpackages__",
        "//tools:__pkg__",
    ),
    "//talOS/ipc:ipc": (
        "//bench/main_processor/swerve_module:__pkg__",
        "//studio:__subpackages__", "//talOS:__subpackages__",
        "//tools:__pkg__",
    ),
    "//talOS/simulation/mujoco:world_rules": (
        "//talOS/simulation/mujoco:__subpackages__",
    ),
    "//talOS/simulation/mujoco:plant": (
        "//talOS/simulation/mujoco:__subpackages__",
    ),
}


def visibility_allows(vis_list, target_label, viewer_label):
    viewer_pkg = package(viewer_label)
    target_pkg = package(target_label)
    if viewer_pkg == target_pkg:
        return True
    for entry in vis_list:
        if entry == "//visibility:public":
            return True
        if entry == "//visibility:private":
            continue
        if entry.endswith(":__pkg__"):
            if viewer_pkg == entry[2:-len(":__pkg__")]:
                return True
        elif entry == "//:__subpackages__":
            return True
        elif entry.endswith(":__subpackages__"):
            root = entry[2:-len(":__subpackages__")]
            if viewer_pkg == root or viewer_pkg.startswith(root + "/"):
                return True
    return False


class FakeBazel:
    """Evaluates the checks' sets over GRAPH, as `bazel query` would."""

    def __init__(self, graph, kinds=None, testonly=None, visibility=None):
        self.graph = graph
        self.kinds = kinds if kinds is not None else KINDS
        self.testonly = testonly if testonly is not None else TESTONLY
        self.visibility = visibility if visibility is not None else VISIBILITY

    def members(self, target_set):
        result = set()
        for label, (generator, _) in self.graph.items():
            if not any(matches(label, p) for p in target_set.include):
                continue
            if any(matches(label, p) for p in target_set.exclude):
                continue
            if target_set.only_kinds or target_set.only_generators:
                kind = self.kinds.get(label, "cc_library")
                if (kind not in target_set.only_kinds and
                        generator not in target_set.only_generators):
                    continue
            if generator in target_set.except_generators:
                continue
            if target_set.except_testonly and label in self.testonly:
                continue
            result.add(label)
        return result

    def node_sample_targets(self):
        samples = {}
        for label in sorted(self.graph):
            generator, _ = self.graph[label]
            pkg = package(label)
            if (generator in policy.NODE_GENERATORS and
                    any(matches(label, root + "/...")
                        for root in policy.NODE_ROOTS)):
                samples.setdefault(pkg, label)
        return samples

    def node_packages(self):
        return sorted(self.node_sample_targets().keys())

    def public_targets(self, targets):
        out = []
        for t in targets:
            label = "//" + t
            vis = self.visibility.get(label, ())
            if "//visibility:public" in vis or "//:__subpackages__" in vis:
                out.append(label)
        return sorted(out)

    def mujoco_cc_libraries(self):
        out = []
        for label in sorted(self.graph):
            if (matches(label, "talOS/simulation/mujoco/...") and
                    self.kinds.get(label, "cc_library") in
                    policy.MUJOCO_CONFINED_KINDS):
                out.append(label)
        return out

    def mujoco_external_visibility(self, targets):
        out = []
        for t in targets:
            label = "//" + t
            vis = self.visibility.get(label, ())
            if any(not bazel_checks._is_allowed_mujoco_visibility(entry)
                   for entry in vis):
                out.append(label)
        return sorted(out)

    def visible_to(self, target_label, targets):
        out = []
        for t in targets:
            label = "//" + t
            if visibility_allows(self.visibility.get(label, ()),
                                 label, target_label):
                out.append(label)
        return sorted(out)

    def somepath(self, frm, to):
        targets = self.members(to)
        parent = {label: None for label in sorted(self.members(frm))}
        queue = collections.deque(parent)
        while queue:
            label = queue.popleft()
            if label in targets:
                path = []
                while label is not None:
                    path.append(label)
                    label = parent[label]
                return path[::-1]
            for dep in self.graph[label][1]:
                if dep not in parent:
                    parent[dep] = label
                    queue.append(dep)
        return []

    def direct(self, frm, to):
        sources = self.members(frm)
        deps = {d for s in sources for d in self.graph[s][1]} - sources
        return sorted(deps & self.members(to))


def run(graph, kinds=None, testonly=None, visibility=None):
    out = io.StringIO()
    return (bazel_checks.run(
        FakeBazel(graph, kinds, testonly, visibility), out), out.getvalue())


def with_edge(frm, to, generator=None):
    graph = {label: (gen, list(deps)) for label, (gen, deps) in GRAPH.items()}
    graph.setdefault(to, (generator, []))
    graph.setdefault(frm, (None, []))[1].append(to)
    return graph


def run_sources(file_map, exempt_cli_files=None):
    out = io.StringIO()
    failures = cpp_scan.run_source_checks(
        sorted(file_map.keys()),
        lambda p: file_map[p],
        exempt_cli_files={} if exempt_cli_files is None else exempt_cli_files,
        out=out,
    )
    return failures, out.getvalue()
