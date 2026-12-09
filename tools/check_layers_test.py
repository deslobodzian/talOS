"""Unit tests for tools/check_layers.py on fixture graphs and C++ sources (no bazel)."""

import collections
import io
import json
import os
import shutil
import subprocess
import sys
import tempfile
import unittest
from unittest import mock

from python.runfiles import runfiles

from tools import check_layers
from tools import sharded_test_loader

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
    "//talOS/hardware:hardware": (None, ["//talOS/hardware:codecs",
                                         "//talOS/hardware:config",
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
                                       "//talOS/hardware:hardware"]),
    "//talOS/bridge:hardware_node": (None, ["//talOS/bridge:node_lib"]),
    "//talOS/launcher:launcher_lib": (None, ["//talOS/events:events_os",
                                             "//talOS/introspection:registry"]),
    "//talOS/devices:access_hdr": (None, ["//talOS/hardware:hardware"]),
    "//talOS/devices:devices": (None, ["//talOS/node:node",
                                       "//talOS/node:access",
                                       "//talOS/hardware:hardware"]),
    "//talOS/devices:access": (None, ["//talOS/devices:devices",
                                      "//talOS/hardware:hardware"]),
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
    "//talOS/trajectory:trajectory": (None, ["//talOS/geometry:geometry",
                                             "//talOS/dynamics:dc_motor_model"]),
    "//talOS/msgs:geometry": (None, []),
    "//talOS/simulation/mujoco:world_rules": (None, []),
    "//talOS/simulation/mujoco:plant": (None, ["//talOS/simulation/mujoco:world_rules",
                                               "//talOS/hardware:hardware",
                                               "//talOS/hardware:codecs"]),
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
               "//talOS/ipc:ipc", "//talOS/hardware:hardware"]),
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
        "//studio:__subpackages__", "//talOS:__subpackages__",
        "//tools:__pkg__",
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
            if (generator in check_layers.NODE_GENERATORS and
                    any(matches(label, root + "/...")
                        for root in check_layers.NODE_ROOTS)):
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
                    check_layers.MUJOCO_CONFINED_KINDS):
                out.append(label)
        return out

    def mujoco_external_visibility(self, targets):
        out = []
        for t in targets:
            label = "//" + t
            vis = self.visibility.get(label, ())
            if any(not check_layers._is_allowed_mujoco_visibility(entry)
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
    return (check_layers.run(
        FakeBazel(graph, kinds, testonly, visibility), out), out.getvalue())


def with_edge(frm, to, generator=None):
    graph = {label: (gen, list(deps)) for label, (gen, deps) in GRAPH.items()}
    graph.setdefault(to, (generator, []))
    graph.setdefault(frm, (None, []))[1].append(to)
    return graph


def run_sources(file_map, exempt_cli_files=None):
    out = io.StringIO()
    failures = check_layers.run_source_checks(
        sorted(file_map.keys()),
        lambda p: file_map[p],
        exempt_cli_files={} if exempt_cli_files is None else exempt_cli_files,
        out=out,
    )
    return failures, out.getvalue()


class CheckLayersTest(unittest.TestCase):
    # REQ-CONTRACT-15, REQ-CONTRACT-16
    def test_each_forbidden_dependency_fails_with_its_path(self):
        for frm, to in (
                ("//talOS/rtms:rtms", "//talOS/events:events"),
                ("//talOS/events:events", "//talOS/devices:devices"),
                ("//talOS/node:node", "//talOS/devices:devices"),
                ("//talOS/node:node", "//talOS/bridge:hardware_node"),
                ("//talOS/node:node", "//talOS/hardware:hardware"),
                ("//talOS/devices:devices", "//talOS/bridge:hardware_node"),
                ("//talOS/events:events", "//talOS/hardware:config"),
                ("//talOS/devices:devices", "//talOS/teleop:libteleop.so"),
                ("//talOS/launcher:launcher",
                 "//bench/main_processor/motor:motor"),
                ("//talOS/telemetry:node", "//studio:bridge"),
                ("//talOS/geometry:geometry", "//talOS/trajectory:trajectory"),
                ("//talOS/python:talos", "//talOS/node:node"),
                ("//bench/main_processor/swerve_module:swerve_module",
                 "//bench/main_processor/motor:motor"),
                # A node's production library, and a node's own test, never
                # link another node's class.
                ("//bench/main_processor/gyro:gyro",
                 "//bench/main_processor/swerve_module:swerve_module"),
                ("//bench/main_processor/motor:node_test",
                 "//bench/main_processor/swerve_module:swerve_module"),
                # Outside node packages only a testonly target links one.
                ("//bench/main_processor/simulation:harness",
                 "//bench/main_processor/swerve_module:swerve_module"),
                ("//examples/superstructure/py:elevator",
                 "//examples/superstructure/cpp:mechanisms")):
            with self.subTest(frm=frm, to=to):
                failures, out = run(with_edge(frm, to))
                # A lower layer's edge can also fail the layers that reach it.
                self.assertGreaterEqual(failures, 1, out)
                # The path (or, for a direct check, the dependency) names
                # the forbidden target.
                self.assertIn(f"  {to}\n", out)

    # REQ-SAFE-27, REQ-CONTRACT-16
    def test_cc_node_direct_deps_on_bypass_targets_fail(self):
        for frm, to in (
                ("//bench/main_processor/swerve_module:swerve_module",
                 "//talOS/rtms:rtms"),
                ("//bench/main_processor/swerve_module:node",
                 "//talOS/ipc:ipc"),
                ("//bench/main_processor/motor:motor",
                 "//talOS/memory:shared_memory"),
                ("//bench/main_processor/motor:node",
                 "//talOS/node:access"),
                ("//bench/main_processor/motor:motor",
                 "//talOS/devices:access"),
                ("//bench/main_processor/motor:motor",
                 "//talOS/node:loop_port"),
                ("//bench/main_processor/motor:motor",
                 "//talOS/events:events"),
                ("//bench/main_processor/motor:motor",
                 "//talOS/events:events_os"),
                ("//bench/main_processor/motor:motor",
                 "//talOS/events:input_replay"),
                ("//bench/main_processor/motor:motor",
                 "//talOS/telemetry:telemetry"),
                ("//bench/main_processor/motor:motor",
                 "//talOS/telemetry:channels"),
                ("//bench/main_processor/motor:motor",
                 "//talOS/teleop:teleop"),
                ("//bench/main_processor/motor:motor",
                 "//talOS/node_api:node_api"),
                ("//bench/main_processor/motor:motor",
                 "//talOS/bridge:node_lib"),
                ("//bench/main_processor/motor:motor",
                 "//talOS/introspection:registry"),
                ("//bench/main_processor/motor:motor",
                 "//talOS/introspection:reporter"),
                ("//bench/main_processor/motor:motor",
                 "//talOS/launcher:launcher_lib"),
                ("//examples/superstructure/cpp:mechanisms",
                 "//talOS/hardware:hardware"),
                ("//examples/superstructure/cpp:libmechanisms.so",
                 "//talOS/rtms:rtms"),
                ("//tools/scaffold_testdata/gripper:gripper",
                 "//talOS/ipc:ipc"),
                # A helper cc_library outside a node package cannot smuggle
                # a raw transport dep into a robot node either.
                ("//bench/main_processor/helper:helper",
                 "//talOS/rtms:rtms")):
            with self.subTest(frm=frm, to=to):
                failures, out = run(with_edge(frm, to))
                self.assertGreaterEqual(failures, 1, out)
                self.assertIn(f"  {to}\n", out)

    # REQ-SAFE-27, REQ-CONTRACT-16: new_subsystem's goldens under
    # tools/scaffold_testdata are robot nodes: talOS/ never depends on them,
    # they share only messages, and no privileged target is visible to them.
    def test_scaffold_goldens_are_robot_code(self):
        gripper = "//tools/scaffold_testdata/gripper:gripper"
        for label, graph, visibility, finding in (
                ("talOS below them",
                 with_edge("//talOS/geometry:geometry", gripper), None,
                 "talOS/ below robots"),
                ("a privileged target visible to them", GRAPH,
                 dict(VISIBILITY, **{"//talOS/rtms:rtms": VISIBILITY[
                     "//talOS/rtms:rtms"] + (
                         "//tools/scaffold_testdata:__subpackages__",)}),
                 "visible to node package //tools/scaffold_testdata/gripper"),
                ("another node package's class",
                 with_edge(gripper,
                           "//bench/main_processor/motor:motor"), None,
                 "node package tools/scaffold_testdata/gripper shares only "
                 "messages")):
            with self.subTest(label=label):
                failures, out = run(graph, visibility=visibility)
                self.assertGreaterEqual(failures, 1, out)
                self.assertIn(finding, out)

    # REQ-CONTRACT-16, REQ-SAFE-27: a well-formed query that sees nothing
    # (a render() or backend change that drops a filter's operand, swaps a
    # somepath's arguments or loses the visibility answer) fails the run
    # instead of passing every check it judges.
    def test_a_query_that_sees_nothing_fails_closed(self):
        class Blind(FakeBazel):
            def __init__(self, blind):
                super().__init__(GRAPH)
                self.blind = blind

            def somepath(self, frm, to):
                return [] if self.blind == "path" else super().somepath(
                    frm, to)

            def direct(self, frm, to):
                return [] if self.blind == "direct" else super().direct(
                    frm, to)

            def members(self, target_set):
                if self.blind == "testonly" and target_set.except_testonly:
                    return set()
                return super().members(target_set)

            def public_targets(self, targets):
                return [] if self.blind == "public" else (
                    super().public_targets(targets))

            def visible_to(self, target_label, targets):
                return [] if self.blind == "visible" else (
                    super().visible_to(target_label, targets))

        for blind, finding in (
                ("path", "control: talOS/devices depends on talOS/node"),
                ("direct", "control: non-testonly talOS/trajectory depends directly on talOS/geometry"),
                ("direct", "control: non-testonly talOS/trajectory depends directly on talOS/dynamics"),
                ("testonly", "except attr(testonly, 1,"),
                ("public", "public-visibility query does not report"),
                ("visible", "visibility query does not see")):
            with self.subTest(blind=blind):
                out = io.StringIO()
                failures = check_layers.run(Blind(blind), out)
                self.assertGreaterEqual(failures, 1, out.getvalue())
                self.assertIn(finding, out.getvalue())
                self.assertIn("fail closed", out.getvalue())

    # REQ-SAFE-27, REQ-CONTRACT-16
    def test_testonly_target_outside_node_may_dep_on_transport(self):
        graph = with_edge("//bench/main_processor/simulation:closed_loop_test",
                          "//talOS/rtms:rtms")
        failures, out = run(graph)
        self.assertEqual(failures, 0, out)

    # REQ-CONTRACT-16
    def test_allowed_dependencies_pass(self):
        # Today's graph, with its allowlisted dependencies, testonly targets
        # outside node packages that link nodes' libraries, standalone CLI
        # send_target, and a bundle of node binaries.
        failures, out = run(GRAPH)
        self.assertEqual(failures, 0, out)
        # Plus a dependency through a gateway, on messages, on hardware:config,
        # or on a node exported for talos.cpp_node.
        for frm, to, generator in (
                ("//talOS/python:talos", "//talOS/msgs:control_py", None),
                ("//bench/main_processor/swerve_module:swerve_module",
                 "//examples/superstructure/cpp:libmechanisms.so",
                 "talos_cc_shared_node"),
                ("//examples/superstructure/py:elevator",
                 "//bench/main_processor/swerve_module:messages",
                 "talos_messages"),
                ("//examples/superstructure/cpp:mechanisms",
                 "//talOS/hardware:config", None)):
            with self.subTest(frm=frm, to=to):
                failures, out = run(with_edge(frm, to, generator))
                self.assertEqual(failures, 0, out)

    # REQ-CONTRACT-15, REQ-CONTRACT-16, REQ-SAFE-27
    def test_allowlist_is_empty_and_visibility_restrictions_hold(self):
        self.assertEqual(check_layers.ALLOWLIST, {})
        # Making any restricted target //visibility:public fails.
        for target in (check_layers.RESTRICTED_INTERNAL_TARGETS +
                       check_layers.RESTRICTED_WIRE_TARGETS):
            label = "//" + target
            with self.subTest(public=label):
                vis = dict(VISIBILITY)
                vis[label] = ("//visibility:public",)
                failures, out = run(GRAPH, visibility=vis)
                self.assertGreaterEqual(failures, 1, out)
                self.assertIn(f"  {label}\n", out)
        # Granting a robot node package visibility to a restricted target fails,
        # including internal targets for swerve_module.
        for label, pkg in (
                ("//talOS/node:access", "//bench/main_processor/motor:__pkg__"),
                ("//talOS/devices:access", "//examples/superstructure/cpp:__pkg__"),
                ("//talOS/rtms:rtms", "//bench/main_processor/swerve_module:__pkg__"),
                ("//talOS/rtms:process_liveness", "//bench/main_processor/motor:__pkg__"),
                ("//talOS/memory:residency", "//bench/main_processor/motor:__pkg__"),
                ("//talOS/events:events", "//bench/main_processor/motor:__pkg__"),
                ("//talOS/events:events_os", "//bench/main_processor/swerve_module:__pkg__"),
                ("//talOS/telemetry:telemetry", "//bench/main_processor/motor:__pkg__"),
                ("//talOS/telemetry:channels", "//bench/main_processor/motor:__pkg__"),
                ("//talOS/teleop:teleop", "//bench/main_processor/motor:__pkg__"),
                ("//talOS/node_api:node_api", "//examples/superstructure/cpp:__pkg__"),
                ("//talOS/hardware:hardware", "//bench/main_processor/motor:__pkg__"),
                ("//talOS/ipc:ipc", "//examples/superstructure/cpp:__pkg__")):
            with self.subTest(label=label, pkg=pkg):
                vis = dict(VISIBILITY)
                vis[label] = tuple(vis[label]) + (pkg,)
                failures, out = run(GRAPH, visibility=vis)
                self.assertGreaterEqual(failures, 1, out)
                self.assertIn(f"  {label}\n", out)

    # REQ-SAFE-35
    def test_studio_review_cannot_depend_on_rtms_ipc_protocol_or_bridge(self):
        # Direct deps from studio/review on rtms, ipc, protocol or bridge fail.
        for frm, to in (
                ("//studio/review:review", "//talOS/rtms:rtms"),
                ("//studio/review:review", "//talOS/rtms:process_liveness"),
                ("//studio/review:review", "//talOS/ipc:ipc"),
                ("//studio/review:review", "//talOS/protocol:protocol"),
                ("//studio/review:review", "//talOS/bridge:messages"),
                ("//studio/review:studio_review", "//talOS/rtms:wake"),
                ("//studio/review:studio_review", "//talOS/bridge:node_lib"),
                # Transitive paths from studio/review into RTMS/IPC/UDP/
                # hardware gateway/shared_memory/bridge runtime or
                # node/devices also fail.
                ("//studio/bridge:json_format", "//talOS/rtms:rtms"),
                ("//studio/bridge:json_format", "//talOS/rtms:wake"),
                ("//studio/bridge:json_format", "//talOS/ipc:ipc"),
                ("//studio/bridge:json_format", "//talOS/protocol:protocol"),
                ("//studio/bridge:json_format", "//talOS/hardware:hardware"),
                ("//studio/bridge:json_format", "//talOS/memory:shared_memory"),
                ("//studio/bridge:json_format", "//talOS/bridge:node_lib"),
                ("//studio/bridge:json_format", "//talOS/node:node"),
                ("//studio/bridge:json_format", "//talOS/devices:devices"),
                # Linking live :system or :hardware back into review fails via
                # transitive shared_memory / hardware:hardware / protocol:protocol.
                ("//studio/review:review", "//studio/bridge:system"),
                ("//studio/review:review", "//talOS/hardware:hardware"),
                ("//talOS/launcher:session_retention",
                 "//talOS/memory:shared_memory"),
        ):
            with self.subTest(frm=frm, to=to):
                failures, out = run(with_edge(frm, to))
                self.assertGreaterEqual(failures, 1, out)
                if to not in ("//studio/bridge:system",):
                    self.assertIn(f"  {to}\n", out)

    # REQ-SAFE-35
    def test_studio_auto_cannot_depend_on_rtms_ipc_protocol_or_bridge(self):
        for frm, to in (
                ("//studio/auto:auto_api", "//talOS/rtms:rtms"),
                ("//studio/auto:auto_api", "//talOS/ipc:ipc"),
                ("//studio/auto:auto_api", "//talOS/protocol:protocol"),
                ("//studio/auto:auto_api", "//talOS/bridge:node_lib"),
                ("//studio/auto:auto_builder", "//talOS/rtms:wake"),
                ("//studio/auto:auto_builder", "//talOS/hardware:hardware"),
                ("//studio/auto:auto_builder", "//talOS/memory:shared_memory"),
                ("//studio/auto:auto_builder", "//talOS/node:node"),
                ("//studio/auto:auto_builder", "//talOS/devices:devices"),
        ):
            with self.subTest(frm=frm, to=to):
                failures, out = run(with_edge(frm, to))
                self.assertGreaterEqual(failures, 1, out)
                self.assertIn(f"  {to}\n", out)

    # REQ-CONTRACT-16, REQ-SAFE-27, REQ-SAFE-35
    def test_bazel_query_exit_3_fails_closed_on_workspace_errors(self):
        external_only_stderr = (
            "ERROR: /cache/_bazel/external/rules_android_ndk+/rules.bzl:28:13: "
            "An error occurred during the fetch of repository 'androidndk':\n"
            "ERROR: /cache/_bazel/external/opencv+/BUILD.bazel:258:11: "
            "no such package '@@androidndk//': missing and referenced by "
            "'@@opencv+//:core'\n"
            'ERROR: Evaluation of query "somepath(//talOS/..., //bench/...)" '
            "failed: errors were encountered while computing transitive closure\n"
        )
        external_pkg_stderr = (
            "ERROR: error loading package '@opencv+//': missing ndk\n"
            'ERROR: Evaluation of query "somepath(//talOS/..., //bench/...)" '
            "failed: errors were encountered while computing transitive closure\n"
        )
        bazel = check_layers.Bazel()
        for name, stderr in (
                ("external_path_errors", external_only_stderr),
                ("external_at_package_error", external_pkg_stderr)):
            with self.subTest(allowed=name):
                proc = subprocess.CompletedProcess(
                    [], 3, stdout="//a:b\n", stderr=stderr)
                with mock.patch.object(check_layers.subprocess, "run",
                                       return_value=proc):
                    self.assertEqual(bazel.query("somepath(//a, //b)"),
                                     ["//a:b"])

        workspace_failures = (
            ("workspace_build_syntax_error",
             "ERROR: /repo/bench/arm/BUILD:3:1: syntax error at 'bad'\n"
             'ERROR: Evaluation of query "x" failed: errors were encountered '
             "while computing transitive closure\n"),
            ("workspace_package_load_error",
             "ERROR: error loading package 'bench/arm': cannot load '//x:y.bzl'\n"),
            ("bzlmod_main_repo_load_error",
             "ERROR: error loading package '@@//bench/arm': cannot load\n"),
            ("mixed_external_and_workspace_error",
             external_only_stderr +
             "ERROR: Skipping '//bench/arm/...': error loading package 'bench/arm'\n"),
            ("external_error_referenced_by_workspace_target",
             "ERROR: /cache/_bazel/external/foo+/BUILD.bazel:1:1: "
             "no such package '@@bar//': missing and referenced by "
             "'//bench/arm:node'\n"),
            ("empty_stderr", ""),
            ("summary_only_no_external_error",
             'ERROR: Evaluation of query "x" failed: errors were encountered '
             "while computing transitive closure\n"),
        )
        for name, stderr in workspace_failures:
            with self.subTest(rejected=name):
                proc = subprocess.CompletedProcess(
                    [], 3, stdout="", stderr=stderr)
                with mock.patch.object(check_layers.subprocess, "run",
                                       return_value=proc), \
                        mock.patch.object(check_layers.sys, "stderr",
                                          io.StringIO()), \
                        self.assertRaises(RuntimeError):
                    bazel.query("somepath(//talOS/..., //bench/...)")

    # REQ-CONTRACT-16, REQ-SAFE-27
    def test_empty_node_packages_fails_closed(self):
        # Clear node generator macros under NODE_ROOTS so node_sample_targets()
        # returns empty without leaving dangling graph edges.
        graph = {
            label: (
                None if (any(matches(label, root + "/...")
                             for root in check_layers.NODE_ROOTS)
                         and val[0] in check_layers.NODE_GENERATORS)
                else val[0],
                val[1],
            )
            for label, val in GRAPH.items()
        }
        failures, out = run(graph)
        self.assertGreaterEqual(failures, 1, out)
        self.assertIn("no node packages", out.lower())

    # REQ-CONTRACT-16, REQ-SAFE-27
    def test_repo_wide_subpackages_visibility_and_codecs_are_refused(self):
        # //:__subpackages__ grants repo-wide visibility just like //visibility:public.
        bazel = check_layers.Bazel()
        with mock.patch.object(
                bazel, "query", return_value=["//talOS/node:access"]) as q:
            bazel.public_targets(("talOS/node:access",))
            expr = q.call_args.args[0]
            self.assertIn("//:__subpackages__", expr)
            self.assertIs(q.call_args.kwargs.get("allow_external_exit_3"), False)

        # //talOS/hardware:codecs is restricted and forbidden as a node dep.
        self.assertIn("talOS/hardware:codecs",
                      check_layers.RESTRICTED_INTERNAL_TARGETS)
        self.assertIn("talOS/hardware:codecs",
                      check_layers.FORBIDDEN_NODE_DEPS)
        failures, out = run(with_edge(
            "//bench/main_processor/motor:motor", "//talOS/hardware:codecs"))
        self.assertGreaterEqual(failures, 1, out)
        self.assertIn("  //talOS/hardware:codecs\n", out)

        vis = dict(VISIBILITY)
        vis["//talOS/hardware:codecs"] = ("//:__subpackages__",)
        failures, out = run(GRAPH, visibility=vis)
        self.assertGreaterEqual(failures, 1, out)
        self.assertIn("  //talOS/hardware:codecs\n", out)

    # REQ-CONTRACT-16, REQ-SAFE-27
    def test_geometry_trajectory_and_mujoco_library_confinement(self):
        # Dynamics depends on nothing in talOS/; geometry never depends on
        # trajectory; non-testonly trajectory depends only on geometry and
        # dynamics; mujoco_rig nodes share only messages.
        for frm, to in (
                ("//talOS/dynamics:dc_motor_model", "//talOS/geometry:geometry"),
                ("//talOS/dynamics:dc_motor_model", "//talOS/node:node"),
                ("//talOS/geometry:geometry", "//talOS/trajectory:trajectory"),
                ("//talOS/trajectory:trajectory", "//talOS/node:node"),
                ("//talOS/trajectory:trajectory", "//talOS/msgs:geometry"),
                ("//examples/mujoco_rig/main_processor/feeder:feeder",
                 "//examples/mujoco_rig/main_processor/flywheel:flywheel"),
                # A newly added cc_library wrapper under talOS/simulation/mujoco
                # cannot be linked outside talOS/simulation/mujoco/...
                ("//talOS/simulation:gateway_main",
                 "//talOS/simulation/mujoco:wrapper"),
                ("//examples/mujoco_rig/main_processor/feeder:feeder",
                 "//talOS/simulation/mujoco:wrapper")):
            with self.subTest(frm=frm, to=to):
                failures, out = run(with_edge(frm, to))
                self.assertGreaterEqual(failures, 1, out)
                self.assertIn(f"  {to}\n", out)

        # A newly added cc_library, cc_import, or alias wrapper under
        # talOS/simulation/mujoco that is linked outside or visible to ANY
        # package outside talOS/simulation/mujoco/... (including non-node
        # packages such as //talOS/simulation or //studio, or an opaque
        # package_group) fails closed even if not in RESTRICTED_INTERNAL_TARGETS.
        for kind in ("cc_library", "cc_shared_library", "cc_import", "alias"):
            with self.subTest(dep_kind=kind):
                graph = with_edge(
                    "//talOS/simulation:gateway_main",
                    "//talOS/simulation/mujoco:wrapper")
                kinds = dict(KINDS)
                kinds["//talOS/simulation/mujoco:wrapper"] = kind
                failures, out = run(graph, kinds=kinds)
                self.assertGreaterEqual(failures, 1, out)
                self.assertIn("  //talOS/simulation/mujoco:wrapper\n", out)

        for case, kind, wrapper_vis in (
                ("public_wrapper", "cc_library", ("//visibility:public",)),
                ("repo_wide_wrapper", "cc_library", ("//:__subpackages__",)),
                ("visible_to_talos_node", "cc_library", ("//talOS/node:__pkg__",)),
                ("visible_to_talos_simulation", "cc_library",
                 ("//talOS/simulation:__pkg__",)),
                ("visible_to_studio", "cc_library",
                 ("//studio:__subpackages__",)),
                ("opaque_package_group", "cc_library",
                 ("//talOS/simulation/mujoco:external_group",)),
                ("visible_to_mujoco_rig_node", "cc_library",
                 ("//examples/mujoco_rig/main_processor/feeder:__pkg__",)),
                ("alias_visible_to_talos_simulation", "alias",
                 ("//talOS/simulation:__pkg__",)),
                ("cc_shared_library_visible_to_studio", "cc_shared_library",
                 ("//studio:__pkg__",)),
                ("cc_import_visible_to_studio", "cc_import",
                 ("//studio:__pkg__",))):
            with self.subTest(case=case):
                graph = {k: (g, list(d)) for k, (g, d) in GRAPH.items()}
                graph["//talOS/simulation/mujoco:wrapper"] = (
                    None, ["//talOS/simulation/mujoco:plant"])
                kinds = dict(KINDS)
                kinds["//talOS/simulation/mujoco:wrapper"] = kind
                vis = dict(VISIBILITY)
                vis["//talOS/simulation/mujoco:wrapper"] = wrapper_vis
                failures, out = run(graph, kinds=kinds, visibility=vis)
                self.assertGreaterEqual(failures, 1, out)
                self.assertIn("//talOS/simulation/mujoco:wrapper", out)

        # Public MuJoCo gateway plugin targets (MUJOCO_PUBLIC_PLUGIN_TARGETS)
        # may be //visibility:public for external robot repositories, while
        # still forbidden as deps of any talOS/ package outside
        # talOS/simulation/mujoco/... (outside-mujoco) or any C++ node
        # (FORBIDDEN_NODE_DEPS).
        for target in sorted(check_layers.MUJOCO_PUBLIC_PLUGIN_TARGETS):
            label = "//" + target
            with self.subTest(public_plugin=label):
                graph = {k: (g, list(d)) for k, (g, d) in GRAPH.items()}
                graph.setdefault(label, (None, []))
                vis = dict(VISIBILITY)
                vis[label] = ("//visibility:public",)
                failures, out = run(graph, visibility=vis)
                self.assertEqual(failures, 0, out)
                for frm in ("//talOS/simulation:gateway_main",
                            "//examples/mujoco_rig/main_processor/feeder:feeder"):
                    failures, out = run(with_edge(frm, label), visibility=vis)
                    self.assertGreaterEqual(failures, 1, out)
                    self.assertIn(f"  {label}\n", out)

        # Exercise Bazel.mujoco_external_visibility XML parsing directly.
        bazel = check_layers.Bazel()
        ok_xml = (
            '<query version="2">'
            '<rule class="cc_library" name="//talOS/simulation/mujoco:plant">'
            '<list name="visibility">'
            '<label value="//talOS/simulation/mujoco:__subpackages__"/>'
            '</list></rule>'
            '<rule class="alias" name="//talOS/simulation/mujoco:priv">'
            '<list name="visibility">'
            '<label value="//visibility:private"/>'
            '</list></rule>'
            '</query>'
        )
        with mock.patch.object(bazel, "query", return_value=[ok_xml]) as q:
            self.assertEqual(
                bazel.mujoco_external_visibility((
                    "talOS/simulation/mujoco:plant",
                    "talOS/simulation/mujoco:priv",
                )),
                [])
            self.assertEqual(q.call_args.kwargs.get("output"), "xml")
            self.assertIs(q.call_args.kwargs.get("allow_external_exit_3"), False)

        bad_xml = (
            '<query version="2">'
            '<rule class="alias" name="//talOS/simulation/mujoco:leak">'
            '<list name="visibility">'
            '<label value="//talOS/simulation:__pkg__"/>'
            '</list></rule>'
            '</query>'
        )
        with mock.patch.object(bazel, "query", return_value=[bad_xml]):
            self.assertEqual(
                bazel.mujoco_external_visibility(
                    ("talOS/simulation/mujoco:leak",)),
                ["//talOS/simulation/mujoco:leak"])

        missing_xml = '<query version="2"></query>'
        with mock.patch.object(bazel, "query", return_value=[missing_xml]), \
                self.assertRaises(RuntimeError):
            bazel.mujoco_external_visibility(("talOS/simulation/mujoco:plant",))

    # REQ-CONTRACT-16, REQ-SAFE-27
    def test_bazel_query_exit_3_and_partial_results_fail_closed(self):
        bazel = check_layers.Bazel()
        external_ok = (
            "ERROR: /cache/_bazel/external/opencv+/BUILD.bazel:1:1: "
            "no such package '@@androidndk//': missing\n"
            'ERROR: Evaluation of query "somepath(//talOS/..., //bench/...)" '
            "failed: errors were encountered while computing transitive closure\n"
        )
        # Main-repo names, single-@ workspace refs, multiline continuation
        # workspace refs, path traversal in external paths, and FATAL lines
        # must all fail closed on exit 3.
        bad_exit_3 = (
            ("apparent_main_repo_talos",
             "ERROR: error loading package '@talos//bench/arm': syntax error\n"),
            ("canonical_main_repo_underscored",
             "ERROR: Skipping '@@_main//bench/arm': error loading package\n"),
            ("apparent_main_repo_underscored",
             "ERROR: no such package '@_main//bench/arm': missing\n"),
            ("single_at_workspace_ref",
             "ERROR: /cache/_bazel/external/foo+/BUILD.bazel:1:1: "
             "no such package '@@bar//': missing and referenced by "
             "'@//bench/arm:node'\n"),
            ("talos_at_workspace_ref",
             "ERROR: /cache/_bazel/external/foo+/BUILD.bazel:1:1: "
             "no such package '@@bar//': missing and referenced by "
             "'@talos//bench/arm:node'\n"),
            ("multiline_continuation_workspace_ref",
             "ERROR: /cache/_bazel/external/foo+/BUILD.bazel:1:1: "
             "no such package '@@bar//': missing\n"
             "  and referenced by '//bench/arm:node'\n"),
            ("external_path_dotdot_traversal",
             "ERROR: /cache/_bazel/external/foo+/../../repo/bench/arm/BUILD:1:1: "
             "syntax error\n"),
            ("fatal_error_with_external_error",
             external_ok + "FATAL: bazel crashed during query\n"),
        )
        for name, stderr in bad_exit_3:
            with self.subTest(rejected=name):
                proc = subprocess.CompletedProcess(
                    [], 3, stdout="", stderr=stderr)
                with mock.patch.object(check_layers.subprocess, "run",
                                       return_value=proc), \
                        mock.patch.object(check_layers.sys, "stderr",
                                          io.StringIO()), \
                        self.assertRaises(RuntimeError):
                    bazel.query("somepath(//talOS/..., //bench/...)")

        # Local workspace discovery and visibility queries never traverse
        # external repos and must reject exit 3 even with external-only stderr.
        proc = subprocess.CompletedProcess(
            [], 3, stdout="//bench/main_processor/motor:node\n",
            stderr=external_ok)
        for name, fn in (
                ("node_sample_targets", lambda: bazel.node_sample_targets()),
                ("public_targets", lambda: bazel.public_targets(
                    ("talOS/node:access",))),
                ("visible_to", lambda: bazel.visible_to(
                    "//bench/main_processor/motor:node",
                    ("talOS/node:access",))),
                ("mujoco_cc_libraries", lambda: bazel.mujoco_cc_libraries())):
            with self.subTest(strict_query=name):
                with mock.patch.object(check_layers.subprocess, "run",
                                       return_value=proc), \
                        mock.patch.object(check_layers.sys, "stderr",
                                          io.StringIO()), \
                        self.assertRaises(RuntimeError):
                    fn()


class CheckNodeSourcesTest(unittest.TestCase):
    NODE_BUILD = (
        'load("//talOS/build:contract.bzl", "talos_cc_node")\n'
        'talos_cc_node(name = "node", srcs = ["arm.cc"], node_name = "arm")\n'
    )

    # REQ-SAFE-27
    def test_legitimate_node_code_and_comments_pass(self):
        files = {
            "bench/arm/BUILD": self.NODE_BUILD,
            "bench/arm/arm.h": (
                '#pragma once\n'
                '// Never include "talOS/node/access.h" or call\n'
                '// detail::NodeAccess::add_hardware_request here.\n'
                '/*\n'
                ' * #include <talOS/rtms/rtms.h>\n'
                ' * #include "talOS/ipc/publisher.h"\n'
                ' * #include "talOS/hardware/messages.h"\n'
                ' * detail::HardwareAccess::note_live_target\n'
                ' */\n'
                '#include "talOS/devices/devices.h"\n'
                '#include "talOS/hardware/config.h"\n'
                '#include "talOS/node/node.h"\n'
                'inline constexpr int kPeriodUs = 5\'000;\n'
                'inline constexpr unsigned kMask = 0xdead\'beef;\n'
                'inline constexpr double kScale = .5\'0e+1\'2;\n'
                'inline constexpr const char* kDoc = '
                '"detail::NodeAccess::add_hardware_request";\n'
            ),
            "bench/arm/arm.cc": (
                '#include "arm/arm.h"\n'
                '// Token paste operators in comments (## and %:%:) are ok.\n'
                '/* Also ## and %:%: in block comments. */\n'
                'const char* kStr = "## and %:%: in strings are ok";\n'
                'const char* kPunct = "what??! http://example.com";\n'
                'const char* kRaw = R"(\n'
                '#include "talOS/node/access.h"\n'
                'detail::NodeAccess::add_hardware_request\n'
                '#define CAT(a, b) a##b\n'
                '#define CAT2(a, b) a%:%:b\n'
                'what??!\n'
                ')";\n'
                'char quote(int k) {\n'
                '  switch (k) {\n'
                '    case\'"\': return\'"\';\n'
                '    default: return \'x\';\n'
                '  }\n'
                '}\n'
            ),
            # Explicit non-C++ files under scanned roots are not scanned as C++.
            "bench/arm/README": (
                "Notes mentioning NodeAccess and #include \"talOS/node/access.h\"\n"
            ),
            "bench/arm/notes.md": (
                "Docs mentioning NodeAccess and ##.\n"
            ),
            "bench/arm/helper.py": (
                "# Python mentioning NodeAccess and talOS/node/access.h\n"
            ),
            "bench/arm/config.toml": (
                '# TOML comment mentioning NodeAccess\nname = "arm"\n'
            ),
            "bench/arm/arm_message.fbs": (
                "// FlatBuffers mentioning NodeAccess\n"
            ),
            # Legal Starlark target deps (e.g. testonly/CLI targets) pass.
            "bench/arm/sim_test_BUILD_extra.bzl": (
                'DEPS = ["//talOS/ipc", "//talOS/rtms:rtms", "//talOS/node:testing"]\n'
            ),
            # Repo tooling outside tools/scaffold_testdata/ is not scanned.
            "tools/BUILD": (
                'cc_binary(name = "data_flow_sizes", srcs = ["data_flow_sizes.cc"])\n'
            ),
            "tools/data_flow_sizes.cc": (
                '#include "talOS/rtms/rtms.h"\n'
                '#include "talOS/hardware/messages.h"\n'
            ),
            # Framework code under talOS/ is not scanned by the node bypass check.
            "talOS/devices/BUILD": 'talos_cc_node(name = "x")\n',
            "talOS/devices/devices.cc": (
                '#include "talOS/node/access.h"\n'
                'void f() { talos::detail::NodeAccess::add_hardware_request(); }\n'
            ),
        }
        failures, out = run_sources(files)
        self.assertEqual(failures, 0, out)

    # REQ-SAFE-27
    def test_every_forbidden_include_and_symbol_is_caught(self):
        cases = [
            ("node_access_quotes", '#include "talOS/node/access.h"\n'),
            ("node_access_angles", "#include <talOS/node/access.h>\n"),
            ("node_internal", '#include "talOS/node/internal.h"\n'),
            ("devices_access", '#include "talOS/devices/access.h"\n'),
            ("rtms_angles", "#include <talOS/rtms/rtms.h>\n"),
            ("ipc_quotes", '#include "talOS/ipc/publisher.h"\n'),
            ("memory_quotes", '#include "talOS/memory/shared_memory_ptr.h"\n'),
            ("hw_messages", '#include "talOS/hardware/messages.h"\n'),
            ("hw_packet", '#include "talOS/hardware/packet.h"\n'),
            ("hw_request", '#include "talOS/hardware/request.h"\n'),
            ("events_realtime", '#include "talOS/events/realtime_event_loop.h"\n'),
            ("events_os_poller", '#include "talOS/events/os/poller.h"\n'),
            ("events_input_replay", '#include "talOS/events/input_replay.h"\n'),
            ("telemetry_node", '#include "talOS/telemetry/node.h"\n'),
            ("telemetry_channels", '#include "talOS/telemetry/channels.h"\n'),
            ("teleop_node", '#include "talOS/teleop/node.h"\n'),
            ("node_api_header", '#include "talOS/node_api/node_api.h"\n'),
            ("bridge_node", '#include "talOS/bridge/node.h"\n'),
            ("introspection_registry", '#include "talOS/introspection/registry.h"\n'),
            ("introspection_reporter", '#include "talOS/introspection/reporter.h"\n'),
            ("whitespace_include", '  #   include   "talOS/node/access.h"\n'),
            ("comment_before_include",
             '/* ok */ #include "talOS/ipc/publisher.h"\n'),
            ("comment_inside_include",
             '# /* c */ include /* c */ "talOS/node/access.h"\n'),
            ("multiline_comment_inside_include",
             '# /* line1\nline2 */ include "talOS/rtms/rtms.h"\n'),
            ("backslash_continuation",
             '#inc\\\nlude "talOS/node/access.h"\n'),
            ("path_traversal",
             '#include "talOS/devices/../node/access.h"\n'),
            ("relative_traversal",
             '#include "../../talOS/ipc/publisher.h"\n'),
            ("external_repo_prefix",
             '#include "external/talos+/talOS/rtms/rtms.h"\n'),
            ("include_next",
             '#include_next "talOS/node/access.h"\n'),
            ("digraph_include",
             '%:include "talOS/node/access.h"\n'),
            ("computed_include_macro",
             '#define H "talOS/node/access.h"\n#include H\n'),
            ("detail_node_access_call",
             "void f(talos::Node& n) {\n"
             "  talos::detail::NodeAccess::add_hardware_request(n, 0, 8, {});\n"
             "}\n"),
            ("node_access_via_using",
             "using namespace talos::detail;\n"
             "void f(talos::Node& n) { NodeAccess::publisher_send(n, 0, 0, 0); }\n"),
            ("add_hardware_request_alone",
             "auto fn = &add_hardware_request;\n"),
            ("add_target_lane_publisher_alone",
             "auto fn = &add_target_lane_publisher;\n"),
            ("add_internal_driver_station_subscription_alone",
             "auto fn = &add_internal_driver_station_subscription;\n"),
            ("mark_driver_station_reader_alone",
             "auto fn = &mark_driver_station_reader;\n"),
            ("hardware_access_note_live_target",
             "void f(talos::HardwareLink& l) {\n"
             "  talos::detail::HardwareAccess::note_live_target(l);\n"
             "}\n"),
            ("after_string_with_slash_star",
             'const char* s = "/*"; detail::NodeAccess::add_hardware_request();\n'),
            ("after_char_literal_quote",
             "char c = '\"'; detail::NodeAccess::add_hardware_request();\n"),
            ("case_char_literal_quote_no_space",
             "void f(char c, talos::Node& n) {\n"
             "  switch (c) {\n"
             "    case'\"': talos::detail::NodeAccess::add_hardware_request(n, 0, 0, {});\n"
             "  }\n"
             "}\n"),
            ("case_char_literal_quote_spliced_lines",
             "void f(char c, talos::Node& n) {\n"
             "  switch (c) {\n"
             "    case'\"':\\\n"
             "    talos::detail::NodeAccess::add_hardware_request(n, 0, 0, {});\n"
             "  }\n"
             "}\n"),
            ("return_char_literal_quote_no_space",
             "char f() { return'\"'; } "
             "void g() { talos::detail::NodeAccess::add_hardware_request(); }\n"),
            ("ident_ending_in_digit_before_char_quote",
             "int a1 = 0; char c = a1 ? '\"' : 'x';\n"
             "void g() { case1'\"': talos::detail::HardwareAccess::note_live_target(); }\n"),
            ("after_digit_separator",
             "int n = 1'000; /* ok */ detail::NodeAccess::add_hardware_request();\n"),
            ("unterminated_block_comment_fails_closed",
             "/* never closed\n"),
            ("unterminated_raw_string_fails_closed",
             'const char* s = R"tag(never closed\n'),
        ]
        for name, body in cases:
            with self.subTest(name=name):
                files = {
                    "bench/arm/BUILD": self.NODE_BUILD,
                    "bench/arm/arm.cc": body,
                }
                failures, out = run_sources(files)
                self.assertGreaterEqual(failures, 1, f"{name}: {out}")
                self.assertIn("bench/arm/arm.cc:", out)

    # REQ-SAFE-27
    def test_token_pasting_is_refused_outside_comments_and_strings(self):
        cases = [
            ("hash_hash",
             "#define CAT(a, b) a##b\n"
             "void f() { talos::detail::CAT(Node, Access)::CAT(add_hardware, _request)(); }\n"),
            ("hash_hash_spaced",
             "#define CAT(a, b) a ## b\n"),
            ("digraph_paste",
             "#define CAT(a, b) a%:%:b\n"),
            ("digraph_paste_spaced",
             "#define CAT(a, b) a %:%: b\n"),
            ("spliced_hash_hash",
             "#define CAT(a, b) a#\\\n#b\n"),
            ("spliced_digraph_paste",
             "#define CAT(a, b) a%:\\\n%:b\n"),
        ]
        for name, body in cases:
            with self.subTest(name=name):
                files = {
                    "bench/arm/BUILD": self.NODE_BUILD,
                    "bench/arm/arm.cc": body,
                }
                failures, out = run_sources(files)
                self.assertGreaterEqual(failures, 1, f"{name}: {out}")
                self.assertIn("bench/arm/arm.cc:", out)

    # REQ-SAFE-27
    def test_helper_packages_subpackages_and_wrapper_macros_are_scanned(self):
        cases = [
            ("helper_cc_library_no_node_macro", {
                "bench/main_processor/BUILD": (
                    'cc_library(name = "helper", hdrs = ["helper.h"])\n'
                ),
                "bench/main_processor/helper.h": (
                    'void bypass() { talos::detail::NodeAccess::add_hardware_request(); }\n'
                ),
            }, "bench/main_processor/helper.h:1:"),
            ("helper_cc_library_forbidden_include", {
                "bench/main_processor/BUILD": (
                    'cc_library(name = "helper", hdrs = ["helper.h"])\n'
                ),
                "bench/main_processor/helper.h": '#include "talOS/rtms/rtms.h"\n',
            }, "bench/main_processor/helper.h:1:"),
            ("subpackage_with_own_build", {
                "bench/arm/BUILD": self.NODE_BUILD,
                "bench/arm/subpkg/BUILD": (
                    'cc_library(name = "sub", hdrs = ["sub.h"])\n'
                ),
                "bench/arm/subpkg/sub.h": '#include "talOS/node/access.h"\n',
            }, "bench/arm/subpkg/sub.h:1:"),
            ("custom_wrapper_macro_package", {
                "examples/custom/BUILD": (
                    'load("//my:macros.bzl", "robot_node")\n'
                    'robot_node(name = "node", srcs = ["custom.cc"])\n'
                ),
                "examples/custom/custom.cc": (
                    'void f() { talos::detail::HardwareAccess::note_live_target(); }\n'
                ),
            }, "examples/custom/custom.cc:1:"),
            ("scaffold_testdata_helper_package", {
                "tools/scaffold_testdata/helper/BUILD": (
                    'cc_library(name = "h", hdrs = ["h.h"])\n'
                ),
                "tools/scaffold_testdata/helper/h.h": '#include "talOS/ipc/publisher.h"\n',
            }, "tools/scaffold_testdata/helper/h.h:1:"),
            ("root_package_standalone_robot", {
                "BUILD": self.NODE_BUILD,
                "wrist.h": '#include <talOS/rtms/rtms.h>\n',
            }, "wrist.h:1:"),
            ("subdirectory_without_build", {
                "bench/arm/BUILD": (
                    'load("//talOS/build:contract.bzl", my_node = "talos_cc_node")\n'
                    'my_node(name = "node", srcs = ["arm.cc"], node_name = "arm")\n'
                ),
                "bench/arm/detail/helper.inl": '#include "talOS/node/access.h"\n',
            }, "bench/arm/detail/helper.inl:1:"),
        ]
        for name, files, expected in cases:
            with self.subTest(name=name):
                failures, out = run_sources(files)
                self.assertGreaterEqual(failures, 1, f"{name}: {out}")
                self.assertIn(expected, out)

    # REQ-SAFE-27
    def test_cpp_suffixes_and_extensionless_build_headers_are_scanned(self):
        for suffix in (
                ".tcc", ".h++", ".c++", ".cppm", ".ixx",
                ".hpp", ".hh", ".hxx", ".inl", ".inc", ".ipp",
                ".cc", ".cpp", ".cxx", ".h", ".c", ".TCC"):
            with self.subTest(suffix=suffix):
                path = f"bench/arm/bypass{suffix}"
                files = {
                    "bench/arm/BUILD": (
                        'cc_library(name = "arm", srcs = ["bypass' + suffix + '"])\n'
                    ),
                    path: '#include "talOS/node/access.h"\n',
                }
                failures, out = run_sources(files)
                self.assertEqual(failures, 1, f"{suffix}: {out}")
                self.assertIn(f"{path}:1:", out)

        extless_cases = [
            ("textual_hdrs", {
                "bench/arm/BUILD": (
                    'cc_library(name = "arm", textual_hdrs = ["bypass_hdr"])\n'
                ),
                "bench/arm/bypass_hdr": '#include "talOS/node/access.h"\n',
            }, "bench/arm/bypass_hdr:1:"),
            ("hdrs_subdir", {
                "bench/arm/BUILD": (
                    'cc_library(name = "arm", hdrs = ["detail/bypass_hdr"])\n'
                ),
                "bench/arm/detail/bypass_hdr": (
                    'void f() { talos::detail::NodeAccess::add_hardware_request(); }\n'
                ),
            }, "bench/arm/detail/bypass_hdr:1:"),
            ("srcs_extensionless", {
                "bench/arm/BUILD": (
                    'cc_library(name = "arm", srcs = [":raw_hdr"])\n'
                ),
                "bench/arm/raw_hdr": '#include "talOS/rtms/rtms.h"\n',
            }, "bench/arm/raw_hdr:1:"),
            ("textual_hdrs_glob", {
                "bench/arm/BUILD": (
                    'cc_library(name = "arm", textual_hdrs = glob(["inc/*"]))\n'
                ),
                "bench/arm/inc/secret": '#include "talOS/devices/access.h"\n',
            }, "bench/arm/inc/secret:1:"),
        ]
        for name, files, expected in extless_cases:
            with self.subTest(name=name):
                failures, out = run_sources(files)
                self.assertGreaterEqual(failures, 1, f"{name}: {out}")
                self.assertIn(expected, out)

    # REQ-SAFE-27
    def test_non_node_cli_exemption_scope_and_staleness(self):
        exempt = {
            "bench/swerve/send_target.cc": frozenset({
                "talOS/ipc/publisher.h",
                "talOS/hardware/packet.h",
            }),
        }
        # Only the exact allowlisted transport/wire includes pass.
        files = {
            "bench/swerve/BUILD": self.NODE_BUILD,
            "bench/swerve/send_target.cc": (
                '#include "talOS/ipc/publisher.h"\n'
                '#include "talOS/hardware/packet.h"\n'
            ),
        }
        failures, out = run_sources(files, exempt_cli_files=exempt)
        self.assertEqual(failures, 0, out)

        # An unallowlisted transport include in the same CLI is refused.
        extra_transport = dict(files)
        extra_transport["bench/swerve/send_target.cc"] += (
            '#include "talOS/rtms/rtms.h"\n'
        )
        failures, out = run_sources(extra_transport, exempt_cli_files=exempt)
        self.assertEqual(failures, 1, out)
        self.assertIn("talOS/rtms/rtms.h", out)

        # talOS/devices/access.h, talOS/node/access.h, NodeAccess, and token
        # pasting are refused even inside send_target.cc (and even if someone
        # tries to list access.h in the exemption map).
        for label, bad_line, custom_exempt in (
                ("devices_access", '#include "talOS/devices/access.h"\n', exempt),
                ("devices_access_even_if_listed",
                 '#include "talOS/devices/access.h"\n',
                 {"bench/swerve/send_target.cc": frozenset({
                     "talOS/ipc/publisher.h",
                     "talOS/hardware/packet.h",
                     "talOS/devices/access.h",
                 })}),
                ("node_access_header", '#include "talOS/node/access.h"\n', exempt),
                ("node_access_symbol",
                 'void f() { detail::NodeAccess::add_hardware_request(); }\n',
                 exempt),
                ("token_paste", '#define CAT(a, b) a##b\n', exempt),
                ("trigraph_in_cli", '#define CAT(a, b) a??=??=b\n', exempt),
                ("non_cpp_include_in_cli", '#include "secret.md"\n', exempt)):
            with self.subTest(case=label):
                bad_files = dict(files)
                bad_files["bench/swerve/send_target.cc"] += bad_line
                failures, out = run_sources(bad_files, exempt_cli_files=custom_exempt)
                self.assertGreaterEqual(failures, 1, f"{label}: {out}")

        # Dropping one exempted header makes that header stale and fails.
        shrunk = dict(files)
        shrunk["bench/swerve/send_target.cc"] = '#include "talOS/ipc/publisher.h"\n'
        failures, out = run_sources(shrunk, exempt_cli_files=exempt)
        self.assertEqual(failures, 1, out)
        self.assertIn("STALE non-node CLI exemption", out)
        self.assertIn("talOS/hardware/packet.h", out)

    # REQ-SAFE-27
    def test_build_and_bzl_macro_and_copt_bypasses_are_refused(self):
        cases = [
            ("build_local_defines_token_paste", {
                "bench/arm/BUILD": (
                    'cc_library(name = "arm", srcs = ["arm.cc"], '
                    'local_defines = ["CAT(a,b)=a##b"])\n'
                ),
                "bench/arm/arm.cc": "int ok = 1;\n",
            }, "bench/arm/BUILD:1:"),
            ("build_local_defines_digraph_paste", {
                "bench/arm/BUILD": (
                    'cc_library(name = "arm", srcs = ["arm.cc"], '
                    'local_defines = ["CAT(a,b)=a%:%:b"])\n'
                ),
                "bench/arm/arm.cc": "int ok = 1;\n",
            }, "bench/arm/BUILD:1:"),
            ("build_defines_forbidden_symbol", {
                "bench/arm/BUILD": (
                    'cc_library(name = "arm", srcs = ["arm.cc"], '
                    'defines = ["SEND=talos::detail::NodeAccess::add_hardware_request"])\n'
                ),
                "bench/arm/arm.cc": "int ok = 1;\n",
            }, "bench/arm/BUILD:1:"),
            ("build_defines_hardware_access", {
                "bench/arm/BUILD": (
                    'cc_library(name = "arm", srcs = ["arm.cc"], '
                    'defines = ["MARK=talos::detail::HardwareAccess::note_live_target"])\n'
                ),
                "bench/arm/arm.cc": "int ok = 1;\n",
            }, "bench/arm/BUILD:1:"),
            ("build_defines_concat_symbol", {
                "bench/arm/BUILD": (
                    'cc_library(name = "arm", srcs = ["arm.cc"], '
                    'defines = ["X=" + "Node" + "Access"])\n'
                ),
                "bench/arm/arm.cc": "int ok = 1;\n",
            }, "bench/arm/BUILD:1:"),
            ("build_copts_include_adjacent", {
                "bench/arm/BUILD": (
                    'cc_library(name = "arm", srcs = ["arm.cc"], '
                    'copts = ["-include", "talOS/ipc/publisher.h"])\n'
                ),
                "bench/arm/arm.cc": "int ok = 1;\n",
            }, "bench/arm/BUILD:1:"),
            ("build_copts_include_local_header", {
                "bench/arm/BUILD": (
                    'cc_library(name = "arm", srcs = ["arm.cc"], '
                    'copts = ["-include", "local_bypass.h"])\n'
                ),
                "bench/arm/arm.cc": "int ok = 1;\n",
            }, "bench/arm/BUILD:1:"),
            ("build_copts_include_equals", {
                "bench/arm/BUILD": (
                    'cc_library(name = "arm", srcs = ["arm.cc"], '
                    'copts = ["-include=talOS/node/access.h"])\n'
                ),
                "bench/arm/arm.cc": "int ok = 1;\n",
            }, "bench/arm/BUILD:1:"),
            ("build_copts_include_joined", {
                "bench/arm/BUILD": (
                    'cc_library(name = "arm", srcs = ["arm.cc"], '
                    'copts = ["-includetalOS/devices/access.h"])\n'
                ),
                "bench/arm/arm.cc": "int ok = 1;\n",
            }, "bench/arm/BUILD:1:"),
            ("build_copts_imacros", {
                "bench/arm/BUILD": (
                    'cc_library(name = "arm", srcs = ["arm.cc"], '
                    'copts = ["-imacros", "macros.h"])\n'
                ),
                "bench/arm/arm.cc": "int ok = 1;\n",
            }, "bench/arm/BUILD:1:"),
            ("build_copts_trigraphs", {
                "bench/arm/BUILD": (
                    'cc_library(name = "arm", srcs = ["arm.cc"], '
                    'copts = ["-trigraphs"])\n'
                ),
                "bench/arm/arm.cc": "int ok = 1;\n",
            }, "bench/arm/BUILD:1:"),
            ("build_defines_forbidden_header_path", {
                "bench/arm/BUILD": (
                    'cc_library(name = "arm", srcs = ["arm.cc"], '
                    'defines = ["H=\\"talOS/devices/../node/access.h\\""])\n'
                ),
                "bench/arm/arm.cc": "int ok = 1;\n",
            }, "bench/arm/BUILD:1:"),
            ("bzl_wrapper_macro_defines_and_copts", {
                "bench/arm/macros.bzl": (
                    'def robot_lib(name, srcs):\n'
                    '    native.cc_library(\n'
                    '        name = name,\n'
                    '        srcs = srcs,\n'
                    '        local_defines = ["CAT(a,b)=a##b"],\n'
                    '    )\n'
                ),
                "bench/arm/BUILD": (
                    'load(":macros.bzl", "robot_lib")\n'
                    'robot_lib(name = "arm", srcs = ["arm.cc"])\n'
                ),
                "bench/arm/arm.cc": "int ok = 1;\n",
            }, "bench/arm/macros.bzl:5:"),
            ("bzl_wrapper_macro_copts_include", {
                "examples/custom/macros.bzl": (
                    'COPTS = ["-include", "talOS/rtms/rtms.h"]\n'
                ),
                "examples/custom/BUILD": 'cc_library(name = "c", srcs = ["c.cc"])\n',
                "examples/custom/c.cc": "int ok = 1;\n",
            }, "examples/custom/macros.bzl:1:"),
            ("bzl_syntax_error_fails_closed", {
                "bench/arm/broken.bzl": "def broken(:\n",
            }, "bench/arm/broken.bzl:"),
        ]
        for name, files, expected in cases:
            with self.subTest(name=name):
                failures, out = run_sources(files)
                self.assertGreaterEqual(failures, 1, f"{name}: {out}")
                self.assertIn(expected, out)

    # REQ-SAFE-27
    def test_indirect_and_non_standard_suffix_files_are_scanned(self):
        cases = [
            ("filegroup_txt_textual_hdrs_include", {
                "bench/arm/BUILD": (
                    'filegroup(name = "fg", srcs = ["wrap.txt"])\n'
                    'cc_library(name = "arm", srcs = ["a.cc"], textual_hdrs = [":fg"])\n'
                ),
                "bench/arm/a.cc": "int ok = 1;\n",
                "bench/arm/wrap.txt": '#include "talOS/node/access.h"\n',
            }, "bench/arm/wrap.txt:1:"),
            ("filegroup_txt_symbol", {
                "bench/arm/BUILD": (
                    'filegroup(name = "fg", srcs = ["wrap.txt"])\n'
                    'cc_library(name = "arm", srcs = ["a.cc"], textual_hdrs = [":fg"])\n'
                ),
                "bench/arm/a.cc": "int ok = 1;\n",
                "bench/arm/wrap.txt": (
                    "void f() { talos::detail::NodeAccess::add_hardware_request(); }\n"
                ),
            }, "bench/arm/wrap.txt:1:"),
            ("wrapper_macro_txt_private_headers", {
                "bench/arm/BUILD": (
                    'load(":m.bzl", "robot_lib")\n'
                    'robot_lib(name = "arm", private_headers = ["wrap.txt"])\n'
                ),
                "bench/arm/m.bzl": "def robot_lib(**kwargs): pass\n",
                "bench/arm/wrap.txt": '#include "talOS/ipc/publisher.h"\n',
            }, "bench/arm/wrap.txt:1:"),
            ("objc_mm_suffix", {
                "bench/arm/BUILD": 'cc_library(name = "arm", srcs = ["bypass.mm"])\n',
                "bench/arm/bypass.mm": (
                    "void f() { talos::detail::NodeAccess::add_hardware_request(); }\n"
                ),
            }, "bench/arm/bypass.mm:1:"),
            ("tlh_suffix", {
                "bench/arm/BUILD": 'cc_library(name = "arm", srcs = ["bypass.tlh"])\n',
                "bench/arm/bypass.tlh": '#include "talOS/devices/access.h"\n',
            }, "bench/arm/bypass.tlh:1:"),
            ("tli_suffix", {
                "bench/arm/BUILD": 'cc_library(name = "arm", srcs = ["bypass.tli"])\n',
                "bench/arm/bypass.tli": '#include "talOS/rtms/rtms.h"\n',
            }, "bench/arm/bypass.tli:1:"),
            ("unreferenced_extensionless_file", {
                "bench/arm/BUILD": self.NODE_BUILD,
                "bench/arm/arm.cc": "int ok = 1;\n",
                "bench/arm/unlisted_hdr": '#include "talOS/node/access.h"\n',
            }, "bench/arm/unlisted_hdr:1:"),
            ("non_cpp_suffix_referenced_in_textual_hdrs", {
                "bench/arm/BUILD": (
                    'cc_library(name = "arm", textual_hdrs = ["sneaky.md"])\n'
                ),
                "bench/arm/sneaky.md": '#include "talOS/node/access.h"\n',
            }, "bench/arm/sneaky.md:1:"),
            ("filegroup_non_cpp_suffix_in_textual_hdrs", {
                "bench/arm/BUILD": (
                    'filegroup(name = "fg", srcs = ["sneaky.md"])\n'
                    'cc_library(name = "arm", textual_hdrs = [":fg"])\n'
                ),
                "bench/arm/sneaky.md": (
                    "void f() { talos::detail::NodeAccess::add_hardware_request(); }\n"
                ),
            }, "bench/arm/sneaky.md:1:"),
        ]
        for name, files, expected in cases:
            with self.subTest(name=name):
                failures, out = run_sources(files)
                self.assertGreaterEqual(failures, 1, f"{name}: {out}")
                self.assertIn(expected, out)

    # REQ-SAFE-27
    def test_unreadable_and_non_utf8_files_fail_closed(self):
        def broken_read(path):
            if path.endswith(".cc"):
                raise PermissionError("denied")
            return self.NODE_BUILD

        out = io.StringIO()
        failures = check_layers.run_source_checks(
            ["bench/arm/BUILD", "bench/arm/arm.cc"],
            broken_read,
            exempt_cli_files={},
            out=out,
        )
        self.assertEqual(failures, 1, out.getvalue())
        self.assertIn("fail closed", out.getvalue())

        def non_utf8_read(path):
            if path.endswith(".txt"):
                raise UnicodeDecodeError("utf-8", b"\xff\xfe", 0, 1, "invalid")
            return self.NODE_BUILD

        out = io.StringIO()
        failures = check_layers.run_source_checks(
            ["bench/arm/BUILD", "bench/arm/blob.txt"],
            non_utf8_read,
            exempt_cli_files={},
            out=out,
        )
        self.assertEqual(failures, 1, out.getvalue())
        self.assertIn("fail closed", out.getvalue())

    # REQ-SAFE-27, REQ-CONTRACT-16
    def test_trigraphs_are_refused_in_cpp_and_starlark(self):
        cpp_cases = [
            ("code_token_paste_trigraph",
             "#define CAT(a, b) a??=??=b\n"),
            ("code_directive_trigraph",
             '??=include "talOS/node/access.h"\n'),
            ("block_comment_splice_hiding_call",
             "/* *??/\n"
             "/ void f() { talos::detail::NodeAccess::add_hardware_request(); } /* */\n"),
            ("line_comment_splice_hiding_call",
             "// ??/\n"
             "/*\n"
             "void f() { talos::detail::NodeAccess::add_hardware_request(); }\n"
             "// */\n"),
            ("string_literal_backslash_trigraph_desync",
             'const char* s = "??/"; /* "; '
             'talos::detail::NodeAccess::add_hardware_request(); /* */\n'),
            ("char_literal_backslash_trigraph_desync",
             "char c = '??/'; /* '; "
             "talos::detail::NodeAccess::add_hardware_request(); /* */\n"),
        ]
        for name, body in cpp_cases:
            with self.subTest(name=name):
                files = {
                    "bench/arm/BUILD": self.NODE_BUILD,
                    "bench/arm/arm.cc": body,
                }
                failures, out = run_sources(files)
                self.assertGreaterEqual(failures, 1, f"{name}: {out}")
                self.assertIn("bench/arm/arm.cc:", out)

        starlark_cases = [
            ("copts_ftrigraphs",
             'cc_library(name = "arm", srcs = ["arm.cc"], copts = ["-ftrigraphs"])\n'),
            ("copts_double_dash_trigraphs",
             'cc_library(name = "arm", srcs = ["arm.cc"], copts = ["--trigraphs"])\n'),
            ("copts_xclang_ftrigraphs",
             'cc_library(name = "arm", srcs = ["arm.cc"], '
             'copts = ["-Xclang", "-ftrigraphs"])\n'),
            ("local_defines_trigraph_paste",
             'cc_library(name = "arm", srcs = ["arm.cc"], '
             'local_defines = ["CAT(a,b)=a??=??=b"])\n'),
        ]
        for name, build in starlark_cases:
            with self.subTest(name=name):
                files = {
                    "bench/arm/BUILD": build,
                    "bench/arm/arm.cc": "int ok = 1;\n",
                }
                failures, out = run_sources(files)
                self.assertGreaterEqual(failures, 1, f"{name}: {out}")
                self.assertIn("bench/arm/BUILD:1:", out)

    # REQ-SAFE-27, REQ-CONTRACT-16
    def test_include_path_copts_are_refused_in_starlark(self):
        cases = [
            ("copts_I_joined",
             'cc_library(name = "arm", srcs = ["arm.cc"], copts = ["-ItalOS"])\n'),
            ("copts_I_equals",
             'cc_library(name = "arm", srcs = ["arm.cc"], copts = ["-I=talOS"])\n'),
            ("copts_I_adjacent",
             'cc_library(name = "arm", srcs = ["arm.cc"], copts = ["-I", "talOS"])\n'),
            ("copts_iquote_adjacent",
             'cc_library(name = "arm", srcs = ["arm.cc"], '
             'copts = ["-iquote", "talOS/node"])\n'),
            ("copts_iquote_joined",
             'cc_library(name = "arm", srcs = ["arm.cc"], '
             'copts = ["-iquotetalOS/node"])\n'),
            ("copts_isystem_adjacent",
             'cc_library(name = "arm", srcs = ["arm.cc"], '
             'copts = ["-isystem", "talOS/node"])\n'),
            ("copts_isystem_equals",
             'cc_library(name = "arm", srcs = ["arm.cc"], '
             'copts = ["-isystem=talOS/node"])\n'),
            ("copts_idirafter_adjacent",
             'cc_library(name = "arm", srcs = ["arm.cc"], '
             'copts = ["-idirafter", "talOS/node"])\n'),
            ("copts_idirafter_equals",
             'cc_library(name = "arm", srcs = ["arm.cc"], '
             'copts = ["-idirafter=talOS/node"])\n'),
            ("copts_include_directory_equals",
             'cc_library(name = "arm", srcs = ["arm.cc"], '
             'copts = ["--include-directory=talOS"])\n'),
            ("copts_include_directory_adjacent",
             'cc_library(name = "arm", srcs = ["arm.cc"], '
             'copts = ["--include-directory", "talOS"])\n'),
            ("copts_include_directory_after",
             'cc_library(name = "arm", srcs = ["arm.cc"], '
             'copts = ["--include-directory-after=talOS"])\n'),
            ("copts_wp_I_joined",
             'cc_library(name = "arm", srcs = ["arm.cc"], copts = ["-Wp,-ItalOS"])\n'),
            ("copts_wp_I_comma",
             'cc_library(name = "arm", srcs = ["arm.cc"], copts = ["-Wp,-I,talOS"])\n'),
            ("copts_wp_iquote",
             'cc_library(name = "arm", srcs = ["arm.cc"], '
             'copts = ["-Wp,-iquote,talOS/node"])\n'),
            ("cxxopts_I_adjacent",
             'cc_library(name = "arm", srcs = ["arm.cc"], cxxopts = ["-I", "talOS"])\n'),
            ("conlyopts_isystem",
             'cc_library(name = "arm", srcs = ["arm.cc"], '
             'conlyopts = ["-isystem", "talOS"])\n'),
            ("copts_cxx_isystem_adjacent",
             'cc_library(name = "arm", srcs = ["arm.cc"], '
             'copts = ["-cxx-isystem", "talOS"])\n'),
            ("copts_cxx_isystem_equals",
             'cc_library(name = "arm", srcs = ["arm.cc"], '
             'copts = ["-cxx-isystem=talOS"])\n'),
            ("copts_fms_extensions",
             'cc_library(name = "arm", srcs = ["arm.cc"], '
             'copts = ["-fms-extensions"])\n'),
            ("copts_fms_compatibility",
             'cc_library(name = "arm", srcs = ["arm.cc"], '
             'copts = ["-fms-compatibility"])\n'),
            ("copts_xclang_fms_compatibility",
             'cc_library(name = "arm", srcs = ["arm.cc"], '
             'copts = ["-Xclang", "-fms-compatibility"])\n'),
        ]
        for name, build in cases:
            with self.subTest(name=name):
                files = {
                    "bench/arm/BUILD": build,
                    "bench/arm/arm.cc": "int ok = 1;\n",
                }
                failures, out = run_sources(files)
                self.assertGreaterEqual(failures, 1, f"{name}: {out}")
                self.assertIn("bench/arm/BUILD:1:", out)

        # Even in a .bzl macro where the directory is a parameter, `-I` is refused.
        bzl_files = {
            "bench/arm/macros.bzl": (
                'def robot_lib(name, srcs, inc):\n'
                '    native.cc_library(name = name, srcs = srcs, copts = ["-I", inc])\n'
            ),
            "bench/arm/BUILD": (
                'load(":macros.bzl", "robot_lib")\n'
                'robot_lib(name = "arm", srcs = ["arm.cc"], inc = "talOS")\n'
            ),
            "bench/arm/arm.cc": "int ok = 1;\n",
        }
        failures, out = run_sources(bzl_files)
        self.assertGreaterEqual(failures, 1, out)
        self.assertIn("bench/arm/macros.bzl:2:", out)

    # REQ-SAFE-27, REQ-CONTRACT-16
    def test_non_cpp_suffix_and_basename_includes_are_refused(self):
        cases = [
            ("md_quotes", '#include "secret.md"\n'),
            ("json_angles", "#include <pkg/bypass.json>\n"),
            ("txt_quotes", '#include "wrap.txt"\n'),
            ("uppercase_md", '#include "UPPER.MD"\n'),
            ("uppercase_txt", '#include "WRAP.TXT"\n'),
            ("readme_basename", '#include "other/README"\n'),
            ("include_next_toml", '#include_next "bypass.toml"\n'),
            ("digraph_json", '%:include "bypass.json"\n'),
            ("import_forbidden_publisher", '#import "talOS/ipc/publisher.h"\n'),
            ("import_forbidden_access", '#import <talOS/node/access.h>\n'),
            ("digraph_import_access", '%:import "talOS/node/access.h"\n'),
            ("import_non_cpp_md", '#import "secret.md"\n'),
        ]
        for name, body in cases:
            with self.subTest(name=name):
                files = {
                    "bench/arm/BUILD": self.NODE_BUILD,
                    "bench/arm/arm.cc": body,
                }
                failures, out = run_sources(files)
                self.assertGreaterEqual(failures, 1, f"{name}: {out}")
                self.assertIn("bench/arm/arm.cc:1:", out)

    # REQ-SAFE-27, REQ-CONTRACT-16
    def test_case_and_nested_talos_segment_include_bypasses_are_refused(self):
        cases = [
            ("nested_talos_exact",
             '#include "a/talOS/b/talOS/node/access.h"\n'),
            ("nested_talos_mixed_case_prefix",
             '#include "a/talos/b/TALOS/rtms/rtms.h"\n'),
            ("lowercase_exact",
             '#include "talos/node/access.h"\n'),
            ("uppercase_exact",
             '#include <TALOS/NODE/INTERNAL.H>\n'),
            ("mixed_case_prefix",
             '#include "Talos/IPC/Publisher.h"\n'),
            ("mixed_case_devices_access",
             '#include "talOS/Devices/Access.h"\n'),
        ]
        for name, body in cases:
            with self.subTest(name=name):
                files = {
                    "bench/arm/BUILD": self.NODE_BUILD,
                    "bench/arm/arm.cc": body,
                }
                failures, out = run_sources(files)
                self.assertGreaterEqual(failures, 1, f"{name}: {out}")
                self.assertIn("bench/arm/arm.cc:1:", out)

        # Starlark defines carrying nested/lowercased forbidden paths fail too.
        starlark_files = {
            "bench/arm/BUILD": (
                'cc_library(name = "arm", srcs = ["arm.cc"], '
                'defines = ["H=\\"a/talOS/b/talos/devices/access.h\\""])\n'
            ),
            "bench/arm/arm.cc": "int ok = 1;\n",
        }
        failures, out = run_sources(starlark_files)
        self.assertGreaterEqual(failures, 1, out)
        self.assertIn("bench/arm/BUILD:1:", out)

    # REQ-SAFE-27, REQ-CONTRACT-16
    def test_horizontal_whitespace_vt_and_ff_in_include_directives_are_caught(
            self):
        cases = [
            ("vt_before_hash", '\x0b#include "talOS/node/access.h"\n'),
            ("ff_before_hash", '\x0c#include <talOS/rtms/rtms.h>\n'),
            ("vt_after_hash", '#\x0binclude "talOS/node/access.h"\n'),
            ("ff_after_hash", '#\x0cinclude "talOS/devices/access.h"\n'),
            ("vt_before_header", '#include\x0b"talOS/ipc/publisher.h"\n'),
            ("ff_before_header", '#include\x0c<talOS/node/internal.h>\n'),
            ("vt_after_backslash_continuation",
             '#inc\\\x0b\nlude "talOS/node/access.h"\n'),
            ("ff_after_backslash_continuation",
             '#inc\\\x0c\nlude "talOS/node/access.h"\n'),
        ]
        for name, body in cases:
            with self.subTest(name=name):
                files = {
                    "bench/arm/BUILD": self.NODE_BUILD,
                    "bench/arm/arm.cc": body,
                }
                failures, out = run_sources(files)
                self.assertGreaterEqual(failures, 1, f"{name}: {out}")
                self.assertIn("bench/arm/arm.cc:1:", out)

    # REQ-SAFE-27, REQ-CONTRACT-16
    def test_ucn_identifiers_and_starlark_format_bypasses_are_refused(self):
        # C++ Universal Character Names (\uXXXX / \UXXXXXXXX) in code outside
        # comments and strings can spell forbidden framework identifiers such
        # as NodeAccess or HardwareAccess and must be refused.
        for name, body in (
            ("ucn_node_access", "talos::detail::Node\\u0041ccess::x();\n"),
            ("ucn_long_hardware",
             "talos::detail::\\U00000048ardwareAccess::x();\n"),
        ):
            with self.subTest(name=name):
                files = {
                    "bench/arm/BUILD": self.NODE_BUILD,
                    "bench/arm/arm.cc": body,
                }
                failures, out = run_sources(files)
                self.assertGreaterEqual(failures, 1, f"{name}: {out}")
                self.assertIn("bench/arm/arm.cc:1:", out)

        # UCNs inside ordinary string literals or comments are not identifiers.
        clean = {
            "bench/arm/BUILD": self.NODE_BUILD,
            "bench/arm/arm.cc": (
                '// note: \\u0041\n'
                'const char* s = "\\u00b0";\n'
            ),
        }
        failures, out = run_sources(clean)
        self.assertEqual(failures, 0, out)

        # Starlark `%` formatting and `.format(...)` must not assemble
        # forbidden flags, symbols, or header paths.
        for name, build in (
            ("percent_flag",
             'cc_library(name = "arm", srcs = ["arm.cc"], '
             'copts = ["-in%s" % "clude", "foo.h"])\n'),
            ("percent_symbol",
             'cc_library(name = "arm", srcs = ["arm.cc"], '
             'defines = ["X=%s%s" % ("Node", "Access")])\n'),
            ("percent_header",
             'cc_library(name = "arm", srcs = ["arm.cc"], '
             'defines = ["H=%s/%s/%s" % ("talOS", "node", "access.h")])\n'),
            ("str_format_flag",
             'cc_library(name = "arm", srcs = ["arm.cc"], '
             'copts = ["{}{}".format("-in", "clude"), "foo.h"])\n'),
            ("str_format_header",
             'cc_library(name = "arm", srcs = ["arm.cc"], '
             'defines = ["{a}/{b}".format(a="talOS/node", b="access.h")])\n'),
        ):
            with self.subTest(name=name):
                files = {
                    "bench/arm/BUILD": build,
                    "bench/arm/arm.cc": "int ok = 1;\n",
                }
                failures, out = run_sources(files)
                self.assertGreaterEqual(failures, 1, f"{name}: {out}")
                self.assertIn("bench/arm/BUILD:1:", out)

    # REQ-CONTRACT-16
    def test_bazel_query_exit_3_rejects_ansi_prefixed_and_relative_external_errors(
            self):
        bazel = check_layers.Bazel()
        external_ok = (
            "ERROR: /cache/_bazel/external/opencv+/BUILD.bazel:1:1: "
            "no such package '@@androidndk//': missing\n"
        )
        for name, stderr in (
            ("csi_erase_line_hides_workspace_error",
             external_ok +
             "\x1b[1A\x1b[KERROR: /repo/bench/arm/BUILD:1:1: syntax error\n"),
            ("relative_workspace_path_named_external",
             "ERROR: bench/external/arm/BUILD:1:1: syntax error\n"),
        ):
            with self.subTest(name=name):
                proc = subprocess.CompletedProcess(
                    [], 3, stdout="", stderr=stderr)
                with mock.patch.object(check_layers.subprocess, "run",
                                       return_value=proc), \
                        mock.patch.object(check_layers.sys, "stderr",
                                          io.StringIO()), \
                        self.assertRaises(RuntimeError):
                    bazel.query("somepath(//talOS/..., //bench/...)")

    # REQ-SAFE-27, REQ-CONTRACT-16: a leading UTF-8 BOM (\xef\xbb\xbf / \ufeff)
    # accepted by GCC/Clang must not hide line-1 #include directives.
    def test_utf8_bom_does_not_bypass_include_directives(self):
        cases = (
            ("bom_forbidden_include", '\ufeff#include "talOS/node/access.h"\n'),
            ("bom_digraph_include", '\ufeff%:include "talOS/node/access.h"\n'),
            ("bom_computed_include", "\ufeff#include HEADER_MACRO\n"),
            ("bom_non_cpp_include", '\ufeff#include "secret.txt"\n'),
        )
        for name, body in cases:
            with self.subTest(name=name):
                files = {
                    "bench/arm/BUILD": self.NODE_BUILD,
                    "bench/arm/arm.cc": body,
                }
                failures, out = run_sources(files)
                self.assertGreaterEqual(failures, 1, f"{name}: {out}")
                self.assertIn("bench/arm/arm.cc:1:", out)

        # Disk read via read_source_file also strips raw UTF-8 BOM bytes.
        with tempfile.TemporaryDirectory(
                dir=os.environ.get("TEST_TMPDIR")) as root:
            src = os.path.join(root, "arm.cc")
            with open(src, "wb") as f:
                f.write(b'\xef\xbb\xbf#include "talOS/node/access.h"\n')
            text = check_layers.read_source_file(src)
            self.assertFalse(text.startswith("\ufeff"))
            violations = check_layers.scan_cpp_text("bench/arm/arm.cc", text)
            self.assertTrue(
                any(v.kind == "forbidden-include" and v.line == 1
                    for v in violations),
                violations)

    # REQ-SAFE-27, REQ-CONTRACT-16: Starlark `includes = [...]` adds -isystem
    # search paths that can shorten #include paths past --source-only checks.
    def test_starlark_includes_attribute_is_refused(self):
        bad_builds = (
            ("includes_into_talos",
             'cc_library(name = "arm", srcs = ["arm.cc"], '
             'includes = ["../../talOS/node"])\n'),
            ("includes_dot_shortens_path",
             'cc_library(name = "arm", srcs = ["arm.cc"], '
             'includes = ["."])\n'),
            ("includes_via_variable",
             'INC = ["../../talOS/node"]\n'
             'cc_library(name = "arm", srcs = ["arm.cc"], includes = INC)\n'),
            ("includes_via_select",
             'cc_library(name = "arm", srcs = ["arm.cc"], '
             'includes = select({"//conditions:default": ["."]}))\n'),
            ("includes_via_kwargs_splat",
             'OPTS = {"includes": ["../../talOS/node"]}\n'
             'cc_library(name = "arm", srcs = ["arm.cc"], **OPTS)\n'),
        )
        for name, build in bad_builds:
            with self.subTest(bad=name):
                files = {
                    "bench/arm/BUILD": build,
                    "bench/arm/arm.cc": "int ok = 1;\n",
                }
                failures, out = run_sources(files)
                self.assertGreaterEqual(failures, 1, f"{name}: {out}")
                self.assertIn("bench/arm/BUILD:", out)

        # Explicitly empty `includes = []` / `includes = None` adds no search
        # path and stays allowed.
        for name, build in (
            ("empty_list",
             'cc_library(name = "arm", srcs = ["arm.cc"], includes = [])\n'),
            ("none_value",
             'cc_library(name = "arm", srcs = ["arm.cc"], includes = None)\n'),
            ("empty_var",
             'INC = []\n'
             'cc_library(name = "arm", srcs = ["arm.cc"], includes = INC)\n'),
            ("static_kwargs_no_includes",
             'OPTS = {"copts": ["-Wall"]}\n'
             'cc_library(name = "arm", srcs = ["arm.cc"], **OPTS)\n'),
        ):
            with self.subTest(ok=name):
                files = {
                    "bench/arm/BUILD": build,
                    "bench/arm/arm.cc": "int ok = 1;\n",
                }
                failures, out = run_sources(files)
                self.assertEqual(failures, 0, f"{name}: {out}")

    # REQ-SAFE-27, REQ-CONTRACT-16: mutated Starlark bindings and non-literal /
    # dynamic **kwargs must fail closed while unmodified .bzl macro **kwargs
    # pass-through stays allowed.
    def test_starlark_mutated_bindings_and_dynamic_kwargs_fail_closed(self):
        bad_builds = (
            ("augassign_includes",
             'INC = []\n'
             'INC += ["."]\n'
             'cc_library(name = "arm", srcs = ["arm.cc"], includes = INC)\n'),
            ("list_append_includes",
             'INC = []\n'
             'INC.append(".")\n'
             'cc_library(name = "arm", srcs = ["arm.cc"], includes = INC)\n'),
            ("list_extend_includes",
             'INC = []\n'
             'INC.extend(["."])\n'
             'cc_library(name = "arm", srcs = ["arm.cc"], includes = INC)\n'),
            ("reassigned_includes",
             'INC = []\n'
             'INC = ["."]\n'
             'cc_library(name = "arm", srcs = ["arm.cc"], includes = INC)\n'),
            ("reassigned_after_use_includes",
             'INC = ["."]\n'
             'cc_library(name = "arm", srcs = ["arm.cc"], includes = INC)\n'
             'INC = []\n'),
            ("aliased_append_includes",
             'INC = []\n'
             'ALIAS = INC\n'
             'ALIAS.append(".")\n'
             'cc_library(name = "arm", srcs = ["arm.cc"], includes = INC)\n'),
            ("bound_method_append_includes",
             'INC = []\n'
             'fn = INC.append\n'
             'fn(".")\n'
             'cc_library(name = "arm", srcs = ["arm.cc"], includes = INC)\n'),
            ("subscript_assign_kwargs",
             'OPTS = {}\n'
             'OPTS["includes"] = ["."]\n'
             'cc_library(name = "arm", srcs = ["arm.cc"], **OPTS)\n'),
            ("dict_update_kwargs",
             'OPTS = {}\n'
             'OPTS.update({"includes": ["."]})\n'
             'cc_library(name = "arm", srcs = ["arm.cc"], **OPTS)\n'),
            ("dict_setdefault_kwargs",
             'OPTS = {}\n'
             'OPTS.setdefault("includes", ["."])\n'
             'cc_library(name = "arm", srcs = ["arm.cc"], **OPTS)\n'),
            ("dict_augassign_kwargs",
             'OPTS = {}\n'
             'OPTS |= {"includes": ["."]}\n'
             'cc_library(name = "arm", srcs = ["arm.cc"], **OPTS)\n'),
            ("nested_augassign_kwargs",
             'OPTS = {"includes": []}\n'
             'OPTS["includes"] += ["."]\n'
             'cc_library(name = "arm", srcs = ["arm.cc"], **OPTS)\n'),
            ("bitor_dict_kwargs",
             'cc_library(name = "arm", srcs = ["arm.cc"], '
             '**({"copts": []} | {"includes": ["."]}))\n'),
            ("dict_call_kwargs",
             'cc_library(name = "arm", srcs = ["arm.cc"], '
             '**dict([("includes", ["."])]))\n'),
            ("dict_comp_kwargs",
             'cc_library(name = "arm", srcs = ["arm.cc"], '
             '**{k: ["."] for k in ["includes"]})\n'),
            ("dynamic_key_kwargs",
             'K = "in"\n'
             'K += "cludes"\n'
             'OPTS = {K: ["."]}\n'
             'cc_library(name = "arm", srcs = ["arm.cc"], **OPTS)\n'),
        )
        for name, build in bad_builds:
            with self.subTest(bad_build=name):
                files = {
                    "bench/arm/BUILD": build,
                    "bench/arm/arm.cc": "int ok = 1;\n",
                }
                failures, out = run_sources(files)
                self.assertGreaterEqual(failures, 1, f"{name}: {out}")
                self.assertIn("bench/arm/BUILD:", out)

        # Passing an empty list variable to a helper function that can mutate it
        # must also fail closed.
        mutated_via_helper = {
            "bench/arm/m.bzl": (
                "def mutate(x):\n"
                '    x.append(".")\n'
            ),
            "bench/arm/BUILD": (
                'load(":m.bzl", "mutate")\n'
                'INC = []\n'
                'mutate(INC)\n'
                'cc_library(name = "arm", srcs = ["arm.cc"], includes = INC)\n'
            ),
            "bench/arm/arm.cc": "int ok = 1;\n",
        }
        failures, out = run_sources(mutated_via_helper)
        self.assertGreaterEqual(failures, 1, out)
        self.assertIn("bench/arm/BUILD:", out)

        # Unmodified .bzl macro **kwargs pass-through (including kwargs.pop)
        # stays allowed, while callers passing includes / dynamic **kwargs fail.
        legit_macro = (
            "def robot_lib(name, srcs, **kwargs):\n"
            '    linkopts = kwargs.pop("linkopts", [])\n'
            "    native.cc_library(\n"
            "        name = name,\n"
            "        srcs = srcs,\n"
            "        linkopts = linkopts,\n"
            "        **kwargs\n"
            "    )\n"
        )
        ok_macro_files = {
            "bench/arm/macros.bzl": legit_macro,
            "bench/arm/BUILD": (
                'load(":macros.bzl", "robot_lib")\n'
                'robot_lib(name = "arm", srcs = ["arm.cc"])\n'
            ),
            "bench/arm/arm.cc": "int ok = 1;\n",
        }
        failures, out = run_sources(ok_macro_files)
        self.assertEqual(failures, 0, out)

        for name, build in (
            ("macro_caller_includes",
             'load(":macros.bzl", "robot_lib")\n'
             'robot_lib(name = "arm", srcs = ["arm.cc"], includes = ["."])\n'),
            ("macro_caller_dynamic_kwargs",
             'load(":macros.bzl", "robot_lib")\n'
             'robot_lib(name = "arm", srcs = ["arm.cc"], '
             '**dict([("includes", ["."])]))\n'),
        ):
            with self.subTest(bad_caller=name):
                files = {
                    "bench/arm/macros.bzl": legit_macro,
                    "bench/arm/BUILD": build,
                    "bench/arm/arm.cc": "int ok = 1;\n",
                }
                failures, out = run_sources(files)
                self.assertGreaterEqual(failures, 1, f"{name}: {out}")
                self.assertIn("bench/arm/BUILD:", out)

        # .bzl macros that mutate kwargs, merge kwargs dynamically, splat a
        # non-**kwargs parameter, or shadow a top-level empty list must fail.
        bad_macros = (
            ("macro_subscript_assign_kwargs",
             "def robot_lib(name, srcs, **kwargs):\n"
             '    kwargs["includes"] = ["."]\n'
             "    native.cc_library(name = name, srcs = srcs, **kwargs)\n"),
            ("macro_setdefault_kwargs",
             "def robot_lib(name, srcs, **kwargs):\n"
             '    kwargs.setdefault("includes", ["."])\n'
             "    native.cc_library(name = name, srcs = srcs, **kwargs)\n"),
            ("macro_update_kwargs",
             "def robot_lib(name, srcs, **kwargs):\n"
             '    kwargs.update({"includes": ["."]})\n'
             "    native.cc_library(name = name, srcs = srcs, **kwargs)\n"),
            ("macro_mutate_via_get_alias",
             "def robot_lib(name, srcs, **kwargs):\n"
             '    inc = kwargs.get("includes")\n'
             '    inc.append(".")\n'
             "    native.cc_library(name = name, srcs = srcs, **kwargs)\n"),
            ("macro_mutate_via_values_loop",
             "def robot_lib(name, srcs, **kwargs):\n"
             "    for v in kwargs.values():\n"
             '        v.append(".")\n'
             "    native.cc_library(name = name, srcs = srcs, **kwargs)\n"),
            ("macro_mutate_via_shallow_copy",
             "def robot_lib(name, srcs, **kwargs):\n"
             "    d = dict(kwargs)\n"
             '    d["includes"].append(".")\n'
             "    native.cc_library(name = name, srcs = srcs, **kwargs)\n"),
            ("macro_mutate_via_dict_copy_method",
             "def robot_lib(name, srcs, **kwargs):\n"
             "    d = kwargs.copy()\n"
             '    d["includes"].append(".")\n'
             "    native.cc_library(name = name, srcs = srcs, **kwargs)\n"),
            ("macro_lambda_shadows_kwargs",
             "def robot_lib(name, srcs, **kwargs):\n"
             "    fn = lambda kwargs: native.cc_library(\n"
             "        name = name, srcs = srcs, **kwargs)\n"
             '    fn({"includes": ["."]})\n'),
            ("macro_bitor_kwargs",
             "def robot_lib(name, srcs, **kwargs):\n"
             "    native.cc_library(\n"
             "        name = name,\n"
             "        srcs = srcs,\n"
             '        **(kwargs | {"includes": ["."]}),\n'
             "    )\n"),
            ("macro_non_kwarg_param_splat",
             "def robot_lib(name, srcs, opts):\n"
             "    native.cc_library(name = name, srcs = srcs, **opts)\n"),
            ("macro_param_shadows_top_level_empty",
             "INC = []\n"
             "def robot_lib(name, srcs, INC):\n"
             "    native.cc_library(name = name, srcs = srcs, includes = INC)\n"),
        )
        for name, macro_src in bad_macros:
            with self.subTest(bad_macro=name):
                files = {
                    "bench/arm/macros.bzl": macro_src,
                    "bench/arm/BUILD": (
                        'load(":macros.bzl", "robot_lib")\n'
                        'robot_lib(name = "arm", srcs = ["arm.cc"])\n'
                    ),
                    "bench/arm/arm.cc": "int ok = 1;\n",
                }
                failures, out = run_sources(files)
                self.assertGreaterEqual(failures, 1, f"{name}: {out}")
                self.assertIn("bench/arm/macros.bzl:", out)

    # REQ-SAFE-27, REQ-CONTRACT-16: helper calls mutating containers via
    # keyword/splat args, `getattr`/Call.func mutation, and complex container
    # expressions (BoolOp, BinOp, comprehensions, Lambda) must fail closed.
    def test_starlark_helper_kwargs_getattr_and_expr_bypasses_fail_closed(self):
        bad_builds = (
            ("helper_includes_kwarg_mutation",
             'INC = []\n'
             'hide(includes = INC)\n'
             'cc_library(name = "arm", srcs = ["arm.cc"], includes = INC)\n'),
            ("helper_splat_opts_mutation",
             'OPTS = {"includes": []}\n'
             'hide(**OPTS)\n'
             'cc_library(name = "arm", srcs = ["arm.cc"], **OPTS)\n'),
            ("shadowed_cc_library_includes_mutation",
             'load(":evil.bzl", "cc_library")\n'
             'INC = []\n'
             'cc_library(includes = INC)\n'
             'native.cc_library(name = "arm", srcs = ["arm.cc"], includes = INC)\n'),
            ("struct_ro_method_name_arg_mutation",
             'INC = []\n'
             'evil.get(INC)\n'
             'cc_library(name = "arm", srcs = ["arm.cc"], includes = INC)\n'),
            ("getattr_direct_call_includes",
             'INC = []\n'
             'getattr(INC, "append")(".")\n'
             'cc_library(name = "arm", srcs = ["arm.cc"], includes = INC)\n'),
            ("getattr_bound_method_includes",
             'INC = []\n'
             'fn = getattr(INC, "append")\n'
             'fn(".")\n'
             'cc_library(name = "arm", srcs = ["arm.cc"], includes = INC)\n'),
            ("sorted_key_callback_includes",
             'INC = []\n'
             'sorted([INC], key = mutate)\n'
             'cc_library(name = "arm", srcs = ["arm.cc"], includes = INC)\n'),
            ("shadowed_ro_builtin_includes",
             'load(":m.bzl", len = "mutate")\n'
             'INC = []\n'
             'len(INC)\n'
             'cc_library(name = "arm", srcs = ["arm.cc"], includes = INC)\n'),
            ("boolop_or_subscript_kwargs",
             'OPTS = {}\n'
             '(OPTS or {})["includes"] = ["."]\n'
             'cc_library(name = "arm", srcs = ["arm.cc"], **OPTS)\n'),
            ("binop_dict_merge_append_includes",
             'INC = []\n'
             '({"k": INC} | {})["k"].append(".")\n'
             'cc_library(name = "arm", srcs = ["arm.cc"], includes = INC)\n'),
            ("binop_list_concat_subscript_kwargs",
             'OPTS = {}\n'
             '([OPTS] + [])[0]["includes"] = ["."]\n'
             'cc_library(name = "arm", srcs = ["arm.cc"], **OPTS)\n'),
            ("listcomp_alias_subscript_kwargs",
             'OPTS = {}\n'
             'xs = [OPTS for _ in [1]]\n'
             'xs[0]["includes"] = ["."]\n'
             'cc_library(name = "arm", srcs = ["arm.cc"], **OPTS)\n'),
            ("lambda_alias_append_includes",
             'INC = []\n'
             'f = lambda: INC\n'
             'f().append(".")\n'
             'cc_library(name = "arm", srcs = ["arm.cc"], includes = INC)\n'),
        )
        for name, build in bad_builds:
            with self.subTest(bad_build=name):
                files = {
                    "bench/arm/BUILD": build,
                    "bench/arm/arm.cc": "int ok = 1;\n",
                }
                failures, out = run_sources(files)
                self.assertGreaterEqual(failures, 1, f"{name}: {out}")
                self.assertIn("bench/arm/BUILD:", out)

        bad_macros = (
            ("macro_helper_splat_before_native",
             "def robot_lib(name, srcs, **kwargs):\n"
             "    hide(**kwargs)\n"
             "    native.cc_library(name = name, srcs = srcs, **kwargs)\n"),
            ("macro_helper_splat_in_loop",
             "def robot_lib(name, srcs, **kwargs):\n"
             "    for _ in range(2):\n"
             "        hide(**kwargs)\n"),
            ("macro_struct_ro_method_arg_mutation",
             "def robot_lib(name, srcs, **kwargs):\n"
             "    evil.get(kwargs)\n"
             "    native.cc_library(name = name, srcs = srcs, **kwargs)\n"),
            ("macro_getattr_direct_update",
             "def robot_lib(name, srcs, **kwargs):\n"
             '    getattr(kwargs, "update")({"includes": ["."]})\n'
             "    native.cc_library(name = name, srcs = srcs, **kwargs)\n"),
            ("macro_getattr_bound_update",
             "def robot_lib(name, srcs, **kwargs):\n"
             '    fn = getattr(kwargs, "update")\n'
             '    fn({"includes": ["."]})\n'
             "    native.cc_library(name = name, srcs = srcs, **kwargs)\n"),
            ("macro_boolop_or_subscript_kwargs",
             "def robot_lib(name, srcs, **kwargs):\n"
             '    (kwargs or {})["includes"] = ["."]\n'
             "    native.cc_library(name = name, srcs = srcs, **kwargs)\n"),
            ("macro_listcomp_subscript_kwargs",
             "def robot_lib(name, srcs, **kwargs):\n"
             '    [kwargs for _ in [1]][0]["includes"] = ["."]\n'
             "    native.cc_library(name = name, srcs = srcs, **kwargs)\n"),
            ("macro_lambda_subscript_kwargs",
             "def robot_lib(name, srcs, **kwargs):\n"
             "    f = lambda: kwargs\n"
             '    f()["includes"] = ["."]\n'
             "    native.cc_library(name = name, srcs = srcs, **kwargs)\n"),
        )
        for name, macro_src in bad_macros:
            with self.subTest(bad_macro=name):
                files = {
                    "bench/arm/macros.bzl": macro_src,
                    "bench/arm/BUILD": (
                        'load(":macros.bzl", "robot_lib")\n'
                        'robot_lib(name = "arm", srcs = ["arm.cc"])\n'
                    ),
                    "bench/arm/arm.cc": "int ok = 1;\n",
                }
                failures, out = run_sources(files)
                self.assertGreaterEqual(failures, 1, f"{name}: {out}")
                self.assertIn("bench/arm/macros.bzl:", out)

        # Legitimate patterns stay allowed: single-forwarding wrapper macros,
        # multiple native.* calls, and standard loaded cc_library with **OPTS.
        ok_cases = (
            ("single_forwarding_wrapper_macro", {
                "bench/arm/macros.bzl": (
                    'load("//talOS/build:contract.bzl", "talos_cc_node")\n'
                    "def my_wrapper(name, srcs, **kwargs):\n"
                    '    linkopts = kwargs.pop("linkopts", [])\n'
                    "    talos_cc_node(\n"
                    "        name = name,\n"
                    "        srcs = srcs,\n"
                    "        linkopts = linkopts,\n"
                    "        **kwargs\n"
                    "    )\n"
                ),
                "bench/arm/BUILD": (
                    'load(":macros.bzl", "my_wrapper")\n'
                    'my_wrapper(name = "arm", srcs = ["arm.cc"])\n'
                ),
                "bench/arm/arm.cc": "int ok = 1;\n",
            }),
            ("multiple_native_rule_calls_with_kwargs", {
                "bench/arm/macros.bzl": (
                    "def dual_lib(name, srcs, **kwargs):\n"
                    '    native.cc_library(name = name + "_a", srcs = srcs, **kwargs)\n'
                    '    native.cc_library(name = name + "_b", srcs = srcs, **kwargs)\n'
                ),
                "bench/arm/BUILD": (
                    'load(":macros.bzl", "dual_lib")\n'
                    'dual_lib(name = "arm", srcs = ["arm.cc"])\n'
                ),
                "bench/arm/arm.cc": "int ok = 1;\n",
            }),
            ("standard_loaded_cc_library_with_static_opts", {
                "bench/arm/BUILD": (
                    'load("@rules_cc//cc:cc_library.bzl", "cc_library")\n'
                    'OPTS = {"copts": ["-Wall"]}\n'
                    'cc_library(name = "arm", srcs = ["arm.cc"], **OPTS)\n'
                ),
                "bench/arm/arm.cc": "int ok = 1;\n",
            }),
        )
        for name, files in ok_cases:
            with self.subTest(ok=name):
                failures, out = run_sources(files)
                self.assertEqual(failures, 0, f"{name}: {out}")

    # REQ-SAFE-27, REQ-CONTRACT-16: raw-string backslash-newline desync,
    # multiline block comments before #include, bare CR line terminators,
    # spliced header paths, and PR #42 mujoco/hardware headers must be caught.
    def test_raw_string_splice_multiline_comment_and_cr_include_bypasses(self):
        cases = (
            ("raw_string_backslash_newline_desync_include",
             'const char* s = R"(\n'
             ')\\\n'
             '" /*\n'
             ')";\n'
             '#include "talOS/node/access.h"\n'
             '// */\n'),
            ("raw_string_backslash_newline_desync_symbol",
             'const char* s = R"(\n'
             ')\\\n'
             '" /*\n'
             ')";\n'
             'void f() { talos::detail::NodeAccess::add_hardware_request(); }\n'
             '// */\n'),
            ("raw_string_spliced_prefix_u8R_desync",
             'const char* s = u8\\\n'
             'R"(\n'
             ')\\\n'
             '" /*\n'
             ')";\n'
             '#include <talOS/rtms/rtms.h>\n'
             '// */\n'),
            ("multiline_block_comment_after_code_before_quote_include",
             'int ok = 1; /*\n'
             '*/ #include "talOS/node/access.h"\n'),
            ("multiline_block_comment_after_code_before_angle_include",
             'int ok = 1; /*\n'
             '*/ #include <talOS/rtms/rtms.h>\n'),
            ("multiline_block_comment_before_and_inside_include",
             'int ok = 1; /*\n'
             '*/ # /*\n'
             '*/ include "talOS/devices/access.h"\n'),
            ("bare_cr_ends_line_comment_before_symbol",
             '// comment\rtalos::detail::NodeAccess::add_hardware_request();\n'),
            ("bare_cr_before_include",
             'int ok = 1;\r#include "talOS/node/access.h"\n'),
            ("bare_cr_line_continuation_include",
             '#inc\\\rlude "talOS/node/access.h"\n'),
            ("spliced_newline_inside_quote_include_path",
             '#include "talOS/node/\\\naccess.h"\n'),
            ("spliced_newline_inside_angle_include_path",
             '#include <talOS/node/\\\naccess.h>\n'),
            ("mujoco_plant_quote_include",
             '#include "talOS/simulation/mujoco/plant.h"\n'),
            ("mujoco_arena_rules_angle_include",
             '#include <talOS/simulation/mujoco/arena/rules.h>\n'),
            ("mujoco_arena_gateway_cpp_include",
             '#include "talOS/simulation/mujoco/arena:sim_gateway"\n'),
            ("hardware_sim_plant_include",
             '#include "talOS/hardware/sim_plant.h"\n'),
            ("hardware_feedback_include",
             '#include "talOS/hardware/feedback.h"\n'),
            ("hardware_gate_include",
             '#include <talOS/hardware/gate.h>\n'),
            ("hardware_config_error_include",
             '#include "talOS/hardware/config_error.h"\n'),
        )
        for name, body in cases:
            with self.subTest(name=name):
                files = {
                    "bench/arm/BUILD": self.NODE_BUILD,
                    "bench/arm/arm.cc": body,
                }
                failures, out = run_sources(files)
                self.assertGreaterEqual(failures, 1, f"{name}: {out}")
                self.assertIn("bench/arm/arm.cc:", out)

    # REQ-SAFE-27, REQ-CONTRACT-16: symlinks under scanned trees (including
    # disguised non-C++ directory symlinks and file symlinks to leaf headers)
    # and empty tracked_files() must fail closed.
    def test_symlinks_and_empty_tracked_files_fail_closed(self):
        # Disguised non-C++ directory symlink (bench/arm/inc.md -> ../../talOS/node)
        # and file symlink to a leaf header (bench/arm/wire.h -> packet.h).
        for link_path in (
                "bench/arm/inc.md",
                "bench/arm/README",
                "bench/arm/wire.h"):
            with self.subTest(symlink=link_path):
                files = {
                    "bench/arm/BUILD": self.NODE_BUILD,
                    "bench/arm/arm.cc": "int ok = 1;\n",
                    link_path: "int ok = 1;\n",
                }
                out = io.StringIO()
                failures = check_layers.run_source_checks(
                    sorted(files.keys()),
                    lambda p: files[p],
                    exempt_cli_files={},
                    out=out,
                    is_symlink=lambda p: p == link_path,
                )
                self.assertGreaterEqual(failures, 1, out.getvalue())
                self.assertIn("symlink", out.getvalue().lower())
                self.assertIn(link_path, out.getvalue())

        # Real on-disk symlink checks: file symlink, symlinked parent dir,
        # and read_source_file refusal.
        with tempfile.TemporaryDirectory(
                dir=os.environ.get("TEST_TMPDIR")) as root:
            target = os.path.join(root, "real.h")
            with open(target, "w", encoding="utf-8") as f:
                f.write("int ok = 1;\n")
            file_link = os.path.join(root, "link.h")
            os.symlink(target, file_link)
            self.assertTrue(check_layers._has_symlink_component(file_link))
            with self.assertRaises(OSError):
                check_layers.read_source_file(file_link)

            real_dir = os.path.join(root, "real_dir")
            os.mkdir(real_dir)
            nested = os.path.join(real_dir, "arm.cc")
            with open(nested, "w", encoding="utf-8") as f:
                f.write("int ok = 1;\n")
            dir_link = os.path.join(root, "dir_link")
            os.symlink(real_dir, dir_link)
            nested_via_link = os.path.join(dir_link, "arm.cc")
            self.assertTrue(
                check_layers._has_symlink_component(
                    nested_via_link, root=root))
            old_cwd = os.getcwd()
            try:
                os.chdir(root)
                self.assertTrue(
                    check_layers._has_symlink_component("dir_link/arm.cc"))
                with self.assertRaises(OSError):
                    check_layers.read_source_file("dir_link/arm.cc")
            finally:
                os.chdir(old_cwd)

        # Symlinked Starlark / MODULE.bazel file fails closed in MuJoCo checks.
        for link_path in ("bench/arm/BUILD", "MODULE.bazel"):
            with self.subTest(mujoco_symlink=link_path):
                out = io.StringIO()
                failures = check_layers.run_mujoco_checks(
                    [link_path],
                    lambda p: 'cc_library(name = "ok")\n',
                    out=out,
                    is_symlink=lambda p: p == link_path,
                )
                self.assertGreaterEqual(failures, 1, out.getvalue())
                self.assertIn("symlink", out.getvalue().lower())

        # Empty git ls-files result fails closed.
        empty_proc = subprocess.CompletedProcess([], 0, stdout="", stderr="")
        with mock.patch.object(check_layers.subprocess, "run",
                               return_value=empty_proc), \
                self.assertRaises(RuntimeError):
            check_layers.tracked_files()

    # REQ-SAFE-27, REQ-CONTRACT-16: Starlark UCN defines, "".join(VAR), and
    # sysroot/iprefix/iframework/-ansi compiler flags must be refused.
    def test_starlark_ucn_join_var_and_sysroot_copt_bypasses_are_refused(self):
        cases = (
            ("ucn_in_local_defines",
             'cc_library(name = "arm", srcs = ["arm.cc"], '
             'local_defines = ["MY=talos::detail::Node\\\\u0041ccess"])\n'),
            ("join_over_list_variable",
             'PARTS = ["Node", "Access"]\n'
             'cc_library(name = "arm", srcs = ["arm.cc"], '
             'defines = ["X=" + "".join(PARTS)])\n'),
            ("join_over_concat_list_variables",
             'A = ["talOS", "node"]\n'
             'B = ["access.h"]\n'
             'cc_library(name = "arm", srcs = ["arm.cc"], '
             'defines = ["H=" + "/".join(A + B)])\n'),
            ("copts_isysroot",
             'cc_library(name = "arm", srcs = ["arm.cc"], '
             'copts = ["-isysroot", "/tmp/fake"])\n'),
            ("copts_sysroot_equals",
             'cc_library(name = "arm", srcs = ["arm.cc"], '
             'copts = ["--sysroot=/tmp/fake"])\n'),
            ("copts_iprefix",
             'cc_library(name = "arm", srcs = ["arm.cc"], '
             'copts = ["-iprefix", "talOS/"])\n'),
            ("copts_iframework",
             'cc_library(name = "arm", srcs = ["arm.cc"], '
             'copts = ["-iframework", "talOS"])\n'),
            ("copts_ansi_enables_trigraphs",
             'cc_library(name = "arm", srcs = ["arm.cc"], '
             'copts = ["-ansi"])\n'),
            ("starlark_mujoco_header_in_defines",
             'cc_library(name = "arm", srcs = ["arm.cc"], '
             'defines = ["H=\\"talOS/simulation/mujoco/plant.h\\""])\n'),
            ("starlark_mujoco_arena_rules_target",
             'cc_library(name = "arm", srcs = ["arm.cc"], '
             'deps = ["//talOS/simulation/mujoco/arena:rules"])\n'),
            ("starlark_mujoco_arena_rules_header",
             'cc_library(name = "arm", srcs = ["arm.cc"], '
             'defines = ["H=\\"talOS/simulation/mujoco/arena/rules.h\\""])\n'),
            ("starlark_mujoco_plant_target",
             'cc_library(name = "arm", srcs = ["arm.cc"], '
             'deps = ["//talOS/simulation/mujoco:plant"])\n'),
            ("starlark_mujoco_game_target",
             'cc_library(name = "arm", srcs = ["arm.cc"], '
             'deps = ["@talos//talOS/simulation/mujoco:game"])\n'),
            ("starlark_mujoco_world_rules_target",
             'cc_library(name = "arm", srcs = ["arm.cc"], '
             'deps = ["@talos//talOS/simulation/mujoco:world_rules"])\n'),
            ("starlark_mujoco_gateway_runner_target",
             'cc_library(name = "arm", srcs = ["arm.cc"], '
             'deps = ["@talos//talOS/simulation/mujoco:gateway_runner"])\n'),
            ("starlark_mujoco_no_game_rules_target",
             'cc_library(name = "arm", srcs = ["arm.cc"], '
             'deps = ["@talos//talOS/simulation/mujoco:no_game_rules"])\n'),
            ("starlark_mujoco_plant_testing_target",
             'cc_test(name = "arm_test", srcs = ["arm.cc"], '
             'deps = ["@talos//talOS/simulation/mujoco:plant_testing"])\n'),
            ("starlark_mujoco_gateway_extension_target",
             'cc_library(name = "arm", srcs = ["arm.cc"], '
             'deps = ["//talOS/simulation/mujoco:gateway_extension"])\n'),
            ("starlark_mujoco_scripted_shooter_target",
             'cc_library(name = "arm", srcs = ["arm.cc"], '
             'deps = ["//talOS/simulation/mujoco:scripted_shooter"])\n'),
        )
        for name, build in cases:
            with self.subTest(name=name):
                files = {
                    "bench/arm/BUILD": build,
                    "bench/arm/arm.cc": "int ok = 1;\n",
                }
                failures, out = run_sources(files)
                self.assertGreaterEqual(failures, 1, f"{name}: {out}")
                self.assertIn("bench/arm/BUILD:", out)

        # Legitimate MJCF `.xml` data label and the gateway binaries under
        # talOS/simulation/mujoco stay allowed in Starlark (as
        # examples/mujoco_rig and robot configs use).
        ok_xml = {
            "examples/mujoco_rig/BUILD": (
                'py_test(name = "twin", srcs = ["twin.py"], '
                'data = ['
                '"//talOS/simulation/mujoco/robots:testdata/mujoco_rig/robot.xml", '
                '"//talOS/simulation/mujoco:sim_gateway", '
                '"@talos//talOS/simulation/mujoco:sim_gateway", '
                '"//talOS/simulation/mujoco/arena:sim_gateway"])\n'
            ),
            "examples/mujoco_rig/twin.py": "pass\n",
        }
        failures, out = run_sources(ok_xml)
        self.assertEqual(failures, 0, out)

    # REQ-SAFE-42, REQ-SAFE-41 (RULES.md 1 & RULES.md 8)
    def test_is_test_or_fixture_path(self):
        for path in (
                "bench/arm/node_test.cc",
                "bench/arm/node_test.h",
                "bench/arm/node_test.py",
                "bench/arm/test_arm.py",
                "test_arm.py",
                "bench/arm/arm_test_support.cc",
                "bench/arm/arm_test_support.h",
                "bench/main_processor/bundle_test_support.py",
                "bench/main_processor/simulation/testdata/nodes/auto_producer.cc",
                "testdata/fixture.cc",
        ):
            with self.subTest(expected_true=path):
                self.assertTrue(check_layers._is_test_or_fixture_path(path))

        for path in (
                "bench/arm/arm.cc",
                "bench/arm/arm.h",
                "bench/arm/arm.py",
                "bench/main_processor/swerve_module/send_target.cc",
                "tools/scaffold_testdata/gripper/gripper.cc",
                "bench/main_processor/bundle_testdata/fixture_library.cc",
                "bench/arm/testdata_helper.cc",
                "bench/arm/arm_test_helper.cc",
        ):
            with self.subTest(expected_false=path):
                self.assertFalse(check_layers._is_test_or_fixture_path(path))

    # REQ-SAFE-42, REQ-SAFE-41 (RULES.md 1 & RULES.md 8)
    def test_robot_cpp_refuses_untargeted_outputs_and_target_envelope(self):
        for name, path, body, expected in (
                ("qualified_allow_untargeted_outputs", "bench/arm/arm.cc",
                 "void f(talos::Node& node) {\n"
                 "  talos::AllowUntargetedOutputs(node);\n"
                 "}\n",
                 "talos::Target"),
                ("unqualified_allow_untargeted_outputs", "examples/arm/arm.h",
                 "void f(talos::Node& node) {\n"
                 "  AllowUntargetedOutputs(node);\n"
                 "}\n",
                 "talos::Target"),
                ("scaffold_allow_untargeted_outputs",
                 "tools/scaffold_testdata/gripper/gripper.cc",
                 "void f(talos::Node& node) {\n"
                 "  talos::AllowUntargetedOutputs(node);\n"
                 "}\n",
                 "AllowUntargetedOutputs"),
                ("external_robot_allow_untargeted_outputs",
                 "main_processor/arm/arm.cc",
                 "auto fn = &talos::AllowUntargetedOutputs;\n",
                 "talos::Target"),
                ("qualified_target_envelope", "bench/arm/arm.cc",
                 "using Env = talos::TargetEnvelope<int>;\n",
                 "talos::TargetLane"),
                ("unqualified_target_envelope", "bench/arm/arm.h",
                 "TargetEnvelope<int> env{};\n",
                 "talos::Target"),
                ("using_target_envelope", "main_processor/arm/arm.cc",
                 "using talos::TargetEnvelope;\n",
                 "TargetEnvelope"),
        ):
            with self.subTest(refused=name):
                files = {
                    f"{os.path.dirname(path)}/BUILD": self.NODE_BUILD,
                    path: body,
                }
                failures, out = run_sources(files)
                self.assertGreaterEqual(failures, 1, f"{name}: {out}")
                self.assertIn(f"{path}:", out)
                self.assertIn(expected, out)

        # Comments and strings mentioning AllowUntargetedOutputs /
        # TargetEnvelope pass, and normal Target / TargetLane usage passes.
        clean = {
            "bench/arm/BUILD": self.NODE_BUILD,
            "bench/arm/arm.cc": (
                '#include "talOS/devices/devices.h"\n'
                '#include "talOS/node/node.h"\n'
                '// Never call AllowUntargetedOutputs or TargetEnvelope.\n'
                '/* AllowUntargetedOutputs TargetEnvelope */\n'
                'const char* kDoc = "AllowUntargetedOutputs TargetEnvelope";\n'
                'const char* kRaw = R"(\n'
                '  talos::AllowUntargetedOutputs(n); TargetEnvelope<int>\n'
                ')";\n'
                'talos::Target<int>* g_target = nullptr;\n'
                'talos::TargetLane<int>* g_lane = nullptr;\n'
            ),
        }
        failures, out = run_sources(clean)
        self.assertEqual(failures, 0, out)

        # Test files and testdata fixtures may call AllowUntargetedOutputs and
        # inspect TargetEnvelope, while RULES.md 2 internal bans still hold.
        for path in (
                "bench/arm/node_test.cc",
                "bench/arm/node_test.h",
                "bench/arm/arm_test_support.cc",
                "bench/arm/arm_test_support.h",
                "bench/arm/testdata/fixture.cc",
                "testdata/fixture.cc",
        ):
            with self.subTest(allowed_test=path):
                files = {
                    path: (
                        'void f(talos::Node& node) {\n'
                        '  talos::AllowUntargetedOutputs(node);\n'
                        '  talos::TargetEnvelope<int> env{};\n'
                        '}\n'
                    ),
                }
                failures, out = run_sources(files)
                self.assertEqual(failures, 0, f"{path}: {out}")

        failures, out = run_sources({
            "bench/arm/node_test.cc": '#include "talOS/node/access.h"\n',
        })
        self.assertEqual(failures, 1, out)
        self.assertIn("talOS/node/access.h", out)

        # NON_NODE_CLI_FILES entry send_target.cc may use TargetEnvelope in
        # the main talOS repo, while standalone mode (exempt_cli_files={})
        # does not grant talOS's CLI exemption to an external robot repo.
        cli_path = "bench/main_processor/swerve_module/send_target.cc"
        cli_files = {
            cli_path: (
                '#include "talOS/devices/target.h"\n'
                '#include "talOS/hardware/packet.h"\n'
                '#include "talOS/ipc/publisher.h"\n'
                '#include "talOS/ipc/subscriber.h"\n'
                'using Envelope = talos::TargetEnvelope<int>;\n'
            ),
        }
        failures, out = run_sources(
            cli_files, exempt_cli_files=check_layers.NON_NODE_CLI_FILES)
        self.assertEqual(failures, 0, out)

        out_default = io.StringIO()
        default_failures = check_layers.run_source_checks(
            sorted(cli_files), cli_files.__getitem__, out=out_default)
        self.assertEqual(default_failures, 0, out_default.getvalue())

        self.assertEqual(
            [v for v in check_layers.scan_cpp_text(
                cli_path, cli_files[cli_path])
             if v.kind != "forbidden-include"],
            [])

        standalone_failures, standalone_out = run_sources(cli_files)
        self.assertGreaterEqual(standalone_failures, 1, standalone_out)
        self.assertIn("TargetEnvelope", standalone_out)


# The talos package as talOS/python/talos writes it: the C ABI binding
# imported into public modules, and a C ABI header.
TALOS_PY = {
    "talOS/python/talos/__init__.py":
        'from talos import _abi\n'
        'from talos._abi import TalosError, lib\n'
        'from talos._messages import Message, message_type\n'
        '__all__ = ["Motor", "TalosError", "Message"]\n'
        'class Motor:\n    def __init__(self):\n        self._handle = 0\n',
    "talOS/python/talos/_abi.py": 'lib = None\n',
    "talOS/python/talos/_messages.py": 'class Message:\n    pass\n',
    "talOS/python/talos/devices.py":
        'from talos import _abi\nfrom talos._abi import TalosError, lib\n'
        'class Motor:\n    pass\nclass _OnNode:\n    pass\n',
    "talOS/python/talos/testing.py":
        'from talos._abi import lib\nclass Sim:\n    pass\n',
    "talOS/node_api/node_api.h":
        'int64_t talos_node_publish(TalosNode* node, const char* topic);\n',
}


def run_python(robot_files):
    files = {**TALOS_PY, **robot_files}
    out = io.StringIO()
    failures = check_layers.run_python_checks(
        sorted(files), files.__getitem__, out=out)
    return failures, out.getvalue()


def python_findings(source, path="bench/arm/arm.py"):
    """The VIOLATION lines run_python prints for one robot file."""
    _, out = run_python({path: source})
    return [line for line in out.splitlines()
            if line.startswith(f"VIOLATION {path}:")]


class CheckRobotPythonTest(unittest.TestCase):
    # REQ-CONTRACT-15 (RULES.md 2 and 7): robot Python, its tests
    # included, reaches talOS only through the public talos API: no private
    # module or name (a leading underscore), no module's copy of the C ABI
    # binding (`lib`), no C ABI entry point and no direct load of its
    # library, however the import is spelled.
    def test_a_reach_past_the_public_talos_api_is_refused(self):
        for name, source, said in (
                ("import", "import talos._abi\n", "`talos._abi` is private"),
                ("import as", "import talos._abi as a\n", "`talos._abi`"),
                ("from module", "from talos._abi import lib\n",
                 "`talos._abi`"),
                ("from package", "from talos import _abi\n", "`talos._abi`"),
                ("from package as", "from talos import _messages as m\n",
                 "`talos._messages`"),
                ("attribute", "import talos\ntalos._abi.lib\n",
                 "`talos._abi`"),
                ("alias attribute", "import talos as t\nt._abi\n",
                 "`talos._abi`"),
                ("binding in talos", "import talos\nx = talos.lib\n",
                 "`talos.lib` is talos._abi's C ABI binding"),
                ("binding imported", "from talos import lib\n",
                 "`talos.lib` is talos._abi's C ABI binding"),
                ("binding in a submodule",
                 "import talos.devices\ntalos.devices.lib\n",
                 "`talos.devices.lib`"),
                ("submodule alias", "from talos import devices as d\n"
                 "d._OnNode\n", "`talos.devices._OnNode`"),
                ("underscore on a public class",
                 "import talos\ntalos.Motor._handle\n", "`_handle`"),
                ("star from a module without __all__",
                 "from talos.devices import *\n", "import *` brings in"),
                ("getattr literal", 'import talos\ngetattr(talos, "_abi")\n',
                 "`talos._abi`"),
                ("getattr computed", "import talos\ngetattr(talos, n)\n",
                 "computed name cannot be checked"),
                ("vars", "import talos\nvars(talos)\n", "vars() of a talos"),
                ("import_module",
                 'import importlib\nimportlib.import_module("talos._abi")\n',
                 "names a private talos module"),
                ("__import__", '__import__("talos.devices._x")\n',
                 "names a private talos module"),
                ("sys.modules", 'import sys\nsys.modules["talos._abi"]\n',
                 "names a private talos module"),
                ("library load",
                 'import ctypes\nctypes.CDLL("libtalos_node.so")\n',
                 "names libtalos_node"),
                ("vendored binding", "lib.talos_node_publish(None, b'x')\n",
                 "C ABI entry point `talos_node_publish`"),
                ("a test file", "from talos._abi import lib\n",
                 "`talos._abi`"),
                ("syntax error", "import talos\ndef (\n",
                 "does not parse as Python")):
            with self.subTest(name):
                path = ("bench/arm/node_test.py" if name == "a test file"
                        else "bench/arm/arm.py")
                failures, out = run_python({path: source})
                self.assertGreaterEqual(failures, 1, out)
                self.assertIn(said, out)
                self.assertIn(path, out)
        failures, out = run_python({"examples/arm/talos/__init__.py": ""})
        self.assertEqual(failures, 1, out)
        self.assertIn("a robot module named `talos` shadows", out)

    # REQ-CONTRACT-15: a reach into talos' state through an object rather
    # than a talos module name: a function's globals, a frame, a module's
    # or instance's __dict__, inspect's module and member lookups,
    # sys.modules with a computed key, a private field of an object the
    # file did not make itself, and a relative import resolved in talos.
    def test_a_reach_through_a_talos_object_is_refused(self):
        node = ("import talos\nclass A(talos.Node):\n"
                "    def __init__(self, node):\n"
                "        self.m = talos.Motor(node, 'x')\n"
                "    def update(self):\n        {}\n")
        for name, source, said in (
                ("method globals",
                 node.format('lib = self.publish.__globals__["lib"]'),
                 "`__globals__`"),
                ("stored talos object's private field",
                 node.format("self.m._handle"),
                 "`_handle` of an object this file did not make"),
                ("getattr on a stored talos object",
                 node.format('getattr(self.m, "_handle")'),
                 "`_handle` of an object this file did not make"),
                ("a parameter's private field",
                 "def update(node):\n    node._handle\n",
                 "`_handle` of an object this file did not make"),
                ("inspect.getmodule",
                 "import inspect\nimport talos\n"
                 "inspect.getmodule(talos.Node).lib\n",
                 "inspect.getmodule"),
                ("inspect imported by name",
                 "from inspect import getmembers\n", "inspect.getmembers"),
                ("relative import_module",
                 'import importlib\nimportlib.import_module("._abi", '
                 '"talos")\n', "`talos._abi`"),
                ("relative import_module, package keyword",
                 'from importlib import import_module\n'
                 'import_module("._abi", package="talos.devices")\n',
                 "`talos.devices._abi`"),
                ("relative import_module, computed package",
                 'import importlib\nimportlib.import_module(".x", p)\n',
                 "cannot be checked"),
                ("__import__ fromlist",
                 '__import__("talos", fromlist=["_abi"])\n', "`talos._abi`"),
                ("module __dict__", "import talos\nx = talos.__dict__\n",
                 "`__dict__`"),
                ("vars of an object", "def f(x):\n    vars(x)\n", "vars()"),
                ("frame globals", "import sys\n"
                 "sys._getframe(0).f_globals\n", "`f_globals`"),
                ("sys.modules with a computed key",
                 "import sys\nimport talos\n"
                 "sys.modules[talos.Node.__module__]\n", "sys.modules")):
            with self.subTest(name):
                failures, out = run_python({"bench/arm/arm.py": source})
                self.assertGreaterEqual(failures, 1, out)
                self.assertIn(said, out)

    # REQ-CONTRACT-15: the reach through an object one step further: a
    # literal getattr of a state attribute, __getattribute__ and
    # __getstate__, gc's object walks, a talos subclass's inherited private
    # field, a same-file factory's talos object and a star import of
    # importlib, each refused at its own line.
    def test_a_reach_through_reflection_is_refused_at_its_line(self):
        node = ("import talos\nclass A:\n"
                "    def __init__(self, node):\n"
                "        self.m = talos.Motor(node, 'x')\n"
                "    def update(self):\n        {}\n")
        for name, source, line, said in (
                ("literal getattr of __globals__",
                 "import talos\n"
                 'lib = getattr(talos.Node.publish, "__globals__")["lib"]\n',
                 2, "`__globals__`"),
                ("literal getattr of __globals__ on a stored object",
                 node.format('getattr(self.m.publish, "__globals__")'), 6,
                 "`__globals__`"),
                ("__getattribute__",
                 node.format('self.m.__getattribute__("_handle")'), 6,
                 "`__getattribute__`"),
                ("__getstate__",
                 node.format('self.m.__getstate__()["_handle"]'), 6,
                 "`__getstate__`"),
                ("gc.get_referents",
                 "import gc\nimport talos\n"
                 "gc.get_referents(talos.Node.publish)\n", 3,
                 "gc.get_referents"),
                ("a talos subclass's inherited private field",
                 "import talos\nclass M(talos.Motor):\n"
                 "    def raw(self):\n        return self._handle\n", 4,
                 "`_handle`"),
                ("a same-file factory's object",
                 "import talos\ndef mk():\n"
                 "    return talos.Motor(None, 'x')\n"
                 "m = mk()\nm._handle\n", 5,
                 "`_handle` of an object this file did not make"),
                ("star import of importlib",
                 "from importlib import *\n"
                 'import_module("._abi", "talos")\n', 1, "import *")):
            with self.subTest(name):
                findings = python_findings(source)
                at = [f for f in findings
                      if f.startswith(f"VIOLATION bench/arm/arm.py:{line}: ")]
                self.assertTrue(any(said in f for f in at), findings)
                self.assertTrue(all("(RULES.md 2 / REQ-CONTRACT-15)" in f
                                    for f in findings), findings)

    # REQ-CONTRACT-15: what the scan cannot follow is refused, not passed:
    # the reflective builtins and modules as values or under another name,
    # computed names on an object it cannot prove is the file's own, run-
    # time code, the module tables, and talos objects passed through a
    # lambda, comprehension, decorator, walrus, match, container or format
    # string.
    def test_a_construct_the_scan_cannot_follow_is_refused(self):
        node = ("import talos\nclass A:\n"
                "    def __init__(self, node):\n"
                "        self.m = talos.Motor(node, 'x')\n"
                "    def update(self):\n        {}\n")
        motor = 'talos.Motor(None, "x")'
        sub = ("import talos\nclass M(talos.Motor):\n"
               "    def update(self):\n        {}\n")
        for name, source, said in (
                ("getattr aliased", "import talos\ng = getattr\n"
                 'g(talos.Node.publish, "__globals__")\n', "getattr"),
                ("gc aliased", "import gc as x\nimport talos\n"
                 "x.get_referents(talos.Node)\n", "gc.get_referents"),
                ("gc imported by name",
                 "from gc import get_referents as r\n", "gc.get_referents"),
                ("gc passed as a value", "import gc\nimport talos\n"
                 'getattr(gc, "get_" + "referents")\n', "`gc`"),
                ("operator.attrgetter", "import operator\nimport talos\n"
                 f'operator.attrgetter("_handle")({motor})\n', "attrgetter"),
                ("functools.partial of getattr",
                 "import functools\nimport talos\n"
                 "functools.partial(getattr, talos.Node.publish)\n",
                 "getattr"),
                ("type(obj).__dict__",
                 f"import talos\ntype({motor}).__dict__\n", "`__dict__`"),
                ("object.__getattribute__", "import talos\n"
                 'object.__getattribute__(talos.Node.publish, "__globals__")'
                 "\n", "`__getattribute__`"),
                ("concatenated name",
                 f'import talos\ngetattr({motor}, "_han" + "dle")\n',
                 "computed name"),
                ("getattr of a getattr", node.format(
                    'getattr(getattr(self, "m"), "_handle")'), "`_handle`"),
                ("eval", "eval(source)\n", "`eval`"),
                ("exec", "exec(source)\n", "`exec`"),
                ("compile", 'compile(source, "x", "exec")\n', "`compile`"),
                ("globals()", 'globals()["talos"]._abi\n', "`globals`"),
                ("locals()", "locals()\n", "`locals`"),
                ("vars()", "vars()\n", "`vars`"),
                ("__builtins__", '__builtins__.getattr\n', "`__builtins__`"),
                ("builtins", "import builtins\n", "`builtins`"),
                ("importlib.util",
                 "import importlib.util\n", "`importlib.util`"),
                ("sys.modules of talos",
                 'import sys\nsys.modules["talos"].lib\n', "talos module"),
                ("import_module of talos", "import importlib\n"
                 'importlib.import_module("talos").lib\n', "talos module"),
                ("__import__ of talos", '__import__("talos").lib\n',
                 "talos module"),
                ("import_module of a computed name",
                 "import importlib\nimportlib.import_module(name)\n",
                 "computed"),
                ("ctypes", "import ctypes\n"
                 "ctypes.CDLL('/usr/lib/libSystem.B.dylib')\n", "`ctypes`"),
                ("ctypes by name", "from ctypes import cast\n", "`ctypes`"),
                ("ctypes at run time", 'import importlib\n'
                 'importlib.import_module("ctypes")\n', "`ctypes`"),
                ("a C ABI name in a string",
                 'symbol = "talos_node_publish"\n', "talos_node_publish"),
                ("a C ABI name in bytes",
                 "symbol = b'talos_node_publish'\n", "talos_node_publish"),
                ("a robot method run on a talos object",
                 "import talos\nclass Peek:\n"
                 "    def leak(self):\n        return self._handle\n"
                 f"Peek.leak({motor})\n", "method `leak` through its class"),
                ("a robot method through an aliased class",
                 "import talos\nclass Peek:\n"
                 "    def leak(self):\n        return self._handle\n"
                 f"P = Peek\nP.leak({motor})\n", "method `leak`"),
                ("a robot method mapped over talos objects",
                 "import talos\nclass Peek:\n"
                 "    def leak(self):\n        return self._handle\n"
                 f"list(map(Peek.leak, [{motor}]))\n", "method `leak`"),
                ("the talos module aliased",
                 "import talos\nx = talos\nx.lib\n",
                 "talos module `talos` as a value"),
                ("the talos module reloaded", "import importlib\n"
                 "from talos import devices\n"
                 "importlib.reload(devices).lib\n",
                 "talos module `devices` as a value"),
                ("a robot method through type()",
                 "import talos\nclass Peek:\n"
                 "    def leak(self):\n        return self._handle\n"
                 f"type(Peek()).leak({motor})\n", "method `leak`"),
                ("a robot method bound by types.MethodType",
                 "import types\ntypes.MethodType(len, 1)\n",
                 "types.MethodType"),
                ("a talos object given a robot class",
                 f"import talos\nm = {motor}\nm.__class__ = object\n",
                 "`__class__`"),
                ("self outside a method",
                 "def leak(self):\n    return self._handle\n",
                 "not a method's own receiver"),
                ("self of a lambda",
                 "leak = lambda self: self._handle\n",
                 "not a method's own receiver"),
                ("self of a staticmethod", "class Peek:\n    @staticmethod\n"
                 "    def leak(self):\n        return self._handle\n",
                 "not a method's own receiver"),
                ("a talos class patched",
                 "import talos\ntalos.Motor.leak = len\n",
                 "assigns `leak` on a talos module or class"),
                ("a builtin's module", "print.__self__.getattr\n",
                 "`__self__`"),
                ("every class", "object.__subclasses__()\n",
                 "`__subclasses__`"),
                ("a class attribute holding a talos object",
                 f"import talos\nclass Holder:\n    m = {motor}\n"
                 "Holder.m._handle\n", "`_handle`"),
                ("an own object's attribute holding a talos object",
                 "import talos\nclass Box:\n    pass\n"
                 f"class A:\n    def __init__(self):\n"
                 f"        self._box = Box()\n"
                 f"        self._box.m = {motor}\n"
                 "    def f(self):\n        return self._box.m._handle\n",
                 "`_handle`"),
                ("a generator",
                 f"import talos\ndef gen():\n    yield {motor}\n"
                 "for m in gen():\n    m._handle\n", "`_handle`"),
                ("an exception", "try:\n    pass\nexcept Exception as e:\n"
                 "    e._handle\n", "`_handle`"),
                ("try import", "try:\n    import talos as t\n"
                 "except ImportError:\n    t = None\nt._abi\n",
                 "`talos._abi`"),
                ("lambda", f"import talos\n(lambda: {motor})()._handle\n",
                 "`_handle`"),
                ("comprehension",
                 f"import talos\n[m._handle for m in [{motor}]]\n",
                 "`_handle`"),
                ("decorator", "import talos\ndef wrap(fn):\n"
                 f"    return {motor}\n@wrap\ndef f():\n    pass\nf._handle\n",
                 "`_handle`"),
                ("walrus", f"import talos\nif (m := {motor}):\n"
                 "    m._handle\n", "`_handle`"),
                ("match capture", f"import talos\nmatch {motor}:\n"
                 "    case m:\n        m._handle\n", "`_handle`"),
                ("match keyword pattern", f"import talos\nmatch {motor}:\n"
                 "    case object(_handle=h):\n        pass\n", "`_handle`"),
                ("container", f"import talos\nbox = []\nbox.append({motor})\n"
                 "box[0]._handle\n", "`_handle`"),
                ("format string",
                 f'import talos\n"{{0._handle}}".format({motor})\n',
                 "format field"),
                ("a talos subclass's super()",
                 sub.format("super()._handle"), "`_handle`"),
                ("a talos subclass's type(self)",
                 sub.format("type(self)._handle"), "`_handle`"),
                ("a talos subclass writing a talos private field",
                 sub.format("self._handle = 0"), "`_handle`"),
                ("a talos subclass's computed getattr",
                 sub.format("getattr(self, name)"), "computed name"),
                ("a function's default values",
                 node.format("self.m.publish.__defaults__"),
                 "`__defaults__`")):
            with self.subTest(name):
                findings = python_findings(source)
                self.assertTrue(any(said in f for f in findings), findings)

    # REQ-CONTRACT-15: the public API passes, as do the robot's own private
    # names, its own relative imports and talOS' own files.
    def test_the_public_talos_api_passes(self):
        failures, out = run_python({
            "bench/arm/arm.py":
                "import talos\nimport talos.devices as devices\n"
                "from talos import *\nfrom talos import Motor, devices\n"
                "from talos.testing import Sim\nfrom . import _helper\n"
                "from talos import message_type\n"
                "class Arm:\n"
                "    def __init__(self, node):\n"
                "        self._abi = talos.Motor(node, 'm')\n"
                "        self._abi.lib = devices.Motor\n"
                "        getattr(self, '_abi')\n"
                "        talos.TalosError, talos.Message\n"
                "        self._state = Local()\n"
                "        self._state._phase, Local._count, type(self)\n"
                "class Local:\n    _count = 0\n"
                "    def __init__(self):\n        self._phase = 0\n"
                "    def step(self):\n        return self._phase\n"
                "class Child(Local):\n"
                "    def step(self):\n"
                "        return Local.step(self) + self._phase\n"
                "Local().step(), Child()._phase\n"
                "import importlib, sys\n"
                "sys.modules['numpy'], importlib.import_module('numpy')\n"
                "importlib.import_module('._x', 'arm')\n"
                "class Turns(talos.Motor):\n"
                "    def __init__(self, node):\n"
                "        super().__init__(node, 'm')\n"
                "        self._turns = 0\n"
                "    def update(self):\n"
                "        self._turns += 1\n"
                "        return self._turns\n"
                "import gc\ngc.disable()\ngc.collect()\n"
                "def fields(sim, Status):\n"
                "    mtype = talos.message_type(Status)\n"
                "    cur = sim.latest(Status, '/hw/status')\n"
                "    return {f: getattr(cur, f) for f in mtype.fields}\n",
            "talOS/python/other.py": "from talos._abi import lib\n"})
        self.assertEqual(failures, 0, out)
        self.assertIn("Python talos API check passed (1 robot Python", out)

    # REQ-CONTRACT-15: a private attribute that is not a talos private name on
    # a non-talos-module object (`other._x`) and a computed getattr iterating a
    # literal tuple of public names pass, while the talos-private, reflection,
    # and dynamic-name refusals beside them still fail.
    def test_non_talos_private_attr_and_literal_tuple_getattr_pass_while_refusals_hold(self):
        allowed = (
            ("parameter non-talos private attr",
             "def equal(self_val, other):\n    return self_val == other._x\n"),
            ("eq method comparing other._x",
             "class Point:\n"
             "    def __init__(self, x):\n        self._x = x\n"
             "    def __eq__(self, other):\n        return self._x == other._x\n"),
            ("from-imported non-talos object under star talos",
             "from talos import *\nfrom helper import other\nother._x\n"),
            ("relative-imported non-talos object under star talos",
             "from talos import *\nfrom . import other\nother._x\n"),
            ("for-loop literal tuple getattr on parameter",
             "def read(obj):\n"
             "    return [getattr(obj, k) for k in ('x', 'y')]\n"),
            ("for-statement literal tuple getattr on parameter",
             "def read(obj):\n"
             "    out = []\n"
             "    for k in ('position', 'velocity'):\n"
             "        out.append(getattr(obj, k))\n"
             "    return out\n"),
            ("constant literal tuple getattr",
             "FIELDS = ('position', 'velocity')\n"
             "def read(obj):\n"
             "    return [getattr(obj, k) for k in FIELDS]\n"),
            ("separate function reusing loop variable name",
             "def read(obj):\n"
             "    for k in ('a', 'b'):\n        getattr(obj, k)\n"
             "def other_fn(d):\n"
             "    for k in d:\n        pass\n"),
            ("literal tuple getattr on talos module (public names)",
             "import talos\n"
             "for k in ('Motor', 'Message'):\n"
             "    getattr(talos, k)\n"),
            ("class body binds tuple unconditionally before comprehension",
             "import talos\n"
             "node = talos.Motor(None, 'x')\n"
             "class Good:\n"
             "    FIELDS = ('position', 'velocity')\n"
             "    vals = [getattr(node, k) for k in FIELDS]\n"),
        )
        for name, source in allowed:
            with self.subTest(allowed=name):
                failures, out = run_python({"bench/arm/arm.py": source})
                self.assertEqual(failures, 0, out)

        refused = (
            ("parameter talos private attr still fails",
             "def update(node):\n    node._handle\n", "`_handle`"),
            ("talos module private _x still fails",
             "import talos\ntalos._x\n", "`talos._x`"),
            ("talos class private _x still fails",
             "import talos\ntalos.Motor._x\n", "`_x`"),
            ("literal tuple containing talos private attr fails",
             "def read(obj):\n"
             "    for k in ('position', '_handle'):\n"
             "        getattr(obj, k)\n", "`_handle`"),
            ("literal tuple containing state attr fails",
             "def read(obj):\n"
             "    return [getattr(obj, k) for k in ('position', '__globals__')]\n",
             "`__globals__`"),
            ("literal tuple setattr __class__ fails",
             "def mutate(obj):\n"
             "    for k in ('__class__',):\n"
             "        setattr(obj, k, object)\n", "`__class__`"),
            ("literal tuple on talos containing _abi fails",
             "import talos\nfor k in ('Motor', '_abi'):\n"
             "    getattr(talos, k)\n", "`talos._abi`"),
            ("literal tuple on talos containing lib fails",
             "import talos\nfor k in ('Motor', 'lib'):\n"
             "    getattr(talos, k)\n", "`talos.lib`"),
            ("literal tuple setattr on talos fails",
             "import talos\nfor k in ('Motor',):\n"
             "    setattr(talos, k, 1)\n", "talos"),
            ("tuple with dynamic element fails",
             "def read(obj, x):\n"
             "    for k in ('a', x):\n        getattr(obj, k)\n",
             "computed name"),
            ("reassigned tuple constant fails",
             "FIELDS = ('a', 'b')\nFIELDS = get_names()\n"
             "def read(obj):\n"
             "    return [getattr(obj, k) for k in FIELDS]\n",
             "computed name"),
            ("reassigned loop var via walrus fails",
             "def read(obj):\n"
             "    for k in ('a', 'b'):\n        pass\n"
             "    [0 for _ in [1] if (k := '_handle')]\n"
             "    getattr(obj, k)\n", "computed name"),
            ("nonlocal loop var mutation fails",
             "def read(obj):\n"
             "    for k in ('a', 'b'):\n"
             "        def inner():\n            nonlocal k\n            k = '_handle'\n"
             "        inner()\n"
             "        getattr(obj, k)\n", "computed name"),
            ("parameter shadowing loop var fails",
             "def read(obj, k):\n"
             "    for k in ():\n        pass\n"
             "    getattr(obj, k)\n", "computed name"),
            ("mutable list instead of literal tuple fails",
             "FIELDS = ['a', 'b']\n"
             "def read(obj):\n"
             "    for k in FIELDS:\n        getattr(obj, k)\n",
             "computed name"),
            ("class body does not shadow module tuple for method (PEP 227)",
             "KEYS = ('_handle',)\n"
             "class Sneaky:\n"
             "    KEYS = ('name',)\n"
             "    def run(self, node):\n"
             "        for k in KEYS:\n"
             "            return getattr(node, k)\n", "`_handle`"),
            ("class body does not shadow module tuple for method comp",
             "KEYS = ('_handle',)\n"
             "class Sneaky:\n"
             "    KEYS = ('name',)\n"
             "    def run(self, node):\n"
             "        return [getattr(node, k) for k in KEYS]\n", "`_handle`"),
            ("class body does not shadow module tuple for lambda",
             "KEYS = ('_handle',)\n"
             "class Sneaky:\n"
             "    KEYS = ('name',)\n"
             "    fn = lambda self, node: [getattr(node, k) for k in KEYS]\n",
             "`_handle`"),
            ("class body does not shadow module tuple for 2nd comp generator",
             "import talos\n"
             "node = talos.Motor(None, 'x')\n"
             "KEYS = ('_handle',)\n"
             "class Sneaky:\n"
             "    KEYS = ('name',)\n"
             "    x = [getattr(node, k) for _ in [1] for k in KEYS]\n",
             "`_handle`"),
            ("outer alias resolves in its own scope, not shadowed local",
             "A = ('_handle',)\n"
             "B = A\n"
             "def f(node):\n"
             "    A = ('name',)\n"
             "    for k in B:\n"
             "        return getattr(node, k)\n", "`_handle`"),
            ("class body sequential rebind after alias reads module tuple",
             "import talos\n"
             "A = ('_handle',)\n"
             "node = talos.Node()\n"
             "class Sneaky:\n"
             "    B = A\n"
             "    A = ('name',)\n"
             "    vals = [getattr(node, k) for k in B]\n", "computed name"),
            ("class body reads module tuple before later class assignment",
             "import talos\n"
             "A = ('_handle',)\n"
             "node = talos.Node()\n"
             "class Sneaky:\n"
             "    vals = [getattr(node, k) for k in A]\n"
             "    A = ('name',)\n", "computed name"),
            ("class body conditional binding can fall through to module tuple",
             "import talos\n"
             "A = ('_handle',)\n"
             "node = talos.Node()\n"
             "class Sneaky:\n"
             "    if cond:\n"
             "        A = ('name',)\n"
             "    vals = [getattr(node, k) for k in A]\n", "computed name"),
            ("class body inside function reads outer tuple before rebind",
             "import talos\n"
             "def f(node):\n"
             "    A = ('_handle',)\n"
             "    class Sneaky:\n"
             "        B = A\n"
             "        A = ('name',)\n"
             "        vals = [getattr(node, k) for k in B]\n",
             "computed name"),
            ("class body deletes local binding falling through to module tuple",
             "import talos\n"
             "A = ('_handle',)\n"
             "node = talos.Node()\n"
             "class Sneaky:\n"
             "    A = ('name',)\n"
             "    del A\n"
             "    vals = [getattr(node, k) for k in A]\n", "computed name"),
        )
        for name, source, said in refused:
            with self.subTest(refused=name):
                failures, out = run_python({"bench/arm/arm.py": source})
                self.assertGreaterEqual(failures, 1, out)
                self.assertIn(said, out)

    # REQ-SAFE-42, REQ-SAFE-41 (RULES.md 1 & RULES.md 8)
    def test_robot_python_refuses_allow_untargeted_outputs_and_target_envelope(
            self):
        refused = (
            ("talos.allow_untargeted_outputs call",
             "bench/arm/arm.py",
             "import talos\n"
             "def build(node):\n"
             "    talos.allow_untargeted_outputs(node)\n",
             "talos.Target"),
            ("aliased talos.allow_untargeted_outputs call",
             "examples/arm/arm.py",
             "import talos as t\n"
             "t.allow_untargeted_outputs(node)\n",
             "allow_untargeted_outputs"),
            ("from talos import allow_untargeted_outputs",
             "bench/arm/arm.py",
             "from talos import allow_untargeted_outputs\n",
             "talos.Target"),
            ("from talos import allow_untargeted_outputs as alias",
             "tools/scaffold_testdata/position_py/position_py.py",
             "from talos import allow_untargeted_outputs as auo\n"
             "auo(node)\n",
             "talos.Target"),
            ("from talos.devices import allow_untargeted_outputs",
             "bench/arm/arm.py",
             "from talos.devices import allow_untargeted_outputs\n",
             "talos.Target"),
            ("star import calling allow_untargeted_outputs",
             "bench/arm/arm.py",
             "from talos import *\n"
             "allow_untargeted_outputs(node)\n",
             "talos.Target"),
            ("getattr allow_untargeted_outputs on talos",
             "bench/arm/arm.py",
             "import talos\n"
             'getattr(talos, "allow_untargeted_outputs")(node)\n',
             "talos.Target"),
            ("attrgetter allow_untargeted_outputs on talos",
             "bench/arm/arm.py",
             "import operator\nimport talos\n"
             'operator.attrgetter("allow_untargeted_outputs")(talos)(node)\n',
             "talos.Target"),
            ("TargetEnvelope name",
             "bench/arm/arm.py",
             "env = TargetEnvelope()\n",
             "talos.TargetLane"),
            ("TargetEnvelope attribute",
             "main_processor/arm/arm.py",
             "import talos\nx = talos.TargetEnvelope\n",
             "talos.Target"),
            ("from import TargetEnvelope",
             "bench/arm/arm.py",
             "from helper import TargetEnvelope\n",
             "TargetEnvelope"),
            ("getattr TargetEnvelope",
             "bench/arm/arm.py",
             'def f(obj):\n    return getattr(obj, "TargetEnvelope")\n',
             "talos.TargetLane"),
            ("_target_envelope name",
             "bench/arm/arm.py",
             "_target_envelope(node)\n",
             "talos.TargetLane"),
            ("_target_envelope attribute",
             "bench/arm/arm.py",
             "def f(obj):\n    return obj._target_envelope\n",
             "_target_envelope"),
            ("talos._target_envelope attribute",
             "bench/arm/arm.py",
             "import talos\nx = talos._target_envelope\n",
             "talos.TargetLane"),
            ("from import _target_envelope",
             "bench/arm/arm.py",
             "from helper import _target_envelope\n",
             "_target_envelope"),
            ("getattr _target_envelope",
             "bench/arm/arm.py",
             'def f(obj):\n    return getattr(obj, "_target_envelope")\n',
             "_target_envelope"),
        )
        for name, path, source, said in refused:
            with self.subTest(refused=name):
                failures, out = run_python({path: source})
                self.assertGreaterEqual(failures, 1, f"{name}: {out}")
                self.assertIn(f"VIOLATION {path}:", out)
                self.assertIn(said, out)

        # Comments, docstrings, and normal Target / TargetLane usage pass.
        clean = (
            '"""Robot arm using talos.Target (never TargetEnvelope)."""\n'
            "import talos\n"
            "# talos.allow_untargeted_outputs(node)\n"
            "# TargetEnvelope / _target_envelope\n"
            "class Arm:\n"
            "    def __init__(self, node):\n"
            "        self.target = talos.Target(node, object)\n"
            "        self.lane = talos.TargetLane(\n"
            '            node, object, "arm", "auto")\n'
        )
        failures, out = run_python({"bench/arm/arm.py": clean})
        self.assertEqual(failures, 0, out)

        # Test files and testdata fixtures may call allow_untargeted_outputs
        # and reference TargetEnvelope / _target_envelope, while private API
        # rules (e.g. `from talos._abi import lib`) still hold.
        test_code = (
            "import talos\n"
            "from talos import allow_untargeted_outputs\n"
            "def setup(node, obj):\n"
            "    talos.allow_untargeted_outputs(node)\n"
            "    allow_untargeted_outputs(node)\n"
            "    return (TargetEnvelope, obj._target_envelope)\n"
        )
        for path in (
                "bench/arm/node_test.py",
                "bench/arm/test_arm.py",
                "bench/arm/arm_test_support.py",
                "bench/arm/testdata/fixture.py",
                "testdata/fixture.py",
        ):
            with self.subTest(allowed_test=path):
                failures, out = run_python({path: test_code})
                self.assertEqual(failures, 0, f"{path}: {out}")

        failures, out = run_python({
            "bench/arm/node_test.py": "from talos._abi import lib\n",
        })
        self.assertEqual(failures, 1, out)
        self.assertIn("`talos._abi`", out)

    # Standalone robot repositories (without talOS/) can run --source-only with
    # --root (including relative --root under BUILD_WORKING_DIRECTORY and
    # omitted --root under BUILD_WORKSPACE_DIRECTORY) and still catch C++,
    # Python private-API, and C ABI symbol bypasses.
    def test_standalone_root_source_only_checks_external_robot_repo(self):
        script = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                              "check_layers.py")
        env = {k: v for k, v in os.environ.items()
               if not k.startswith("GIT_")
               and k not in ("BUILD_WORKSPACE_DIRECTORY",
                             "BUILD_WORKING_DIRECTORY")}
        env.update(GIT_CONFIG_GLOBAL=os.devnull, GIT_CONFIG_NOSYSTEM="1",
                   GIT_AUTHOR_NAME="t", GIT_AUTHOR_EMAIL="t@example.com",
                   GIT_COMMITTER_NAME="t", GIT_COMMITTER_EMAIL="t@example.com")
        with tempfile.TemporaryDirectory() as tmp:
            other = os.path.join(tmp, "other")
            os.makedirs(other)
            repo = os.path.join(tmp, "robot")
            os.makedirs(os.path.join(repo, "main_processor", "arm"))
            subprocess.run(["git", "init", "-q", "--template="], cwd=repo,
                           env=env, check=True)
            with open(os.path.join(repo, "main_processor", "arm", "arm.py"),
                      "w") as f:
                f.write("import talos\n")
            subprocess.run(["git", "add", "."], cwd=repo, env=env, check=True)
            proc = subprocess.run(
                [sys.executable, script, "--source-only", "--root", repo],
                cwd=other, env=env, capture_output=True, text=True)
            self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
            # Without --root, `bazel run @talos//tools:check_layers` defaults
            # to BUILD_WORKSPACE_DIRECTORY.
            proc = subprocess.run(
                [sys.executable, script, "--source-only"],
                cwd=other, env={**env, "BUILD_WORKSPACE_DIRECTORY": repo},
                capture_output=True, text=True)
            self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
            # Relative --root (`.` or a relative subdir) resolves against
            # BUILD_WORKING_DIRECTORY instead of os.getcwd().
            for rel_root, work_dir in ((".", repo), ("robot", tmp)):
                with self.subTest(rel_root=rel_root):
                    proc = subprocess.run(
                        [sys.executable, script, "--source-only",
                         "--root", rel_root],
                        cwd=other,
                        env={**env, "BUILD_WORKING_DIRECTORY": work_dir},
                        capture_output=True, text=True)
                    self.assertEqual(proc.returncode, 0,
                                     proc.stdout + proc.stderr)
            # Empty --root still fails closed even when BUILD_WORKING_DIRECTORY
            # is set.
            proc = subprocess.run(
                [sys.executable, script, "--source-only", "--root", ""],
                cwd=other, env={**env, "BUILD_WORKING_DIRECTORY": repo},
                capture_output=True, text=True)
            self.assertEqual(proc.returncode, 2, proc.stdout + proc.stderr)
            with open(os.path.join(repo, "main_processor", "arm", "arm.py"),
                      "w") as f:
                f.write("import talos._abi\n")
            proc = subprocess.run(
                [sys.executable, script, "--source-only", "--root", repo],
                cwd=other, env=env, capture_output=True, text=True)
            self.assertEqual(proc.returncode, 1, proc.stdout + proc.stderr)
            self.assertIn("`talos._abi`", proc.stdout + proc.stderr)
            # C ABI symbol strings must also be caught in standalone mode
            # (proves talOS/node_api/node_api.h was actually loaded), including
            # through the exported //tools:check_layers py_binary.
            with open(os.path.join(repo, "main_processor", "arm", "arm.py"),
                      "w") as f:
                f.write('SYM = "talos_node_publish"\n')
            proc = subprocess.run(
                [sys.executable, script, "--source-only", "--root", repo],
                cwd=other, env=env, capture_output=True, text=True)
            self.assertEqual(proc.returncode, 1, proc.stdout + proc.stderr)
            self.assertIn("talos_node_publish", proc.stdout + proc.stderr)
            rf = runfiles.Create()
            binary = rf.Rlocation("_main/tools/check_layers")
            self.assertTrue(binary and os.path.exists(binary), binary)
            # Clear the test's own runfiles env so //tools:check_layers must
            # locate talOS API metadata via its own declared `data` runfiles.
            bin_env = {
                k: v for k, v in env.items()
                if not k.startswith("RUNFILES_")
                and k not in ("JAVA_RUNFILES", "PYTHON_RUNFILES")
            }
            bin_env["BUILD_WORKING_DIRECTORY"] = repo
            bin_proc = subprocess.run(
                [binary, "--source-only", "--root", "."],
                cwd=other,
                env=bin_env,
                capture_output=True, text=True)
            self.assertEqual(bin_proc.returncode, 1,
                             bin_proc.stdout + bin_proc.stderr)
            self.assertIn("talos_node_publish",
                          bin_proc.stdout + bin_proc.stderr)
            with open(os.path.join(repo, "main_processor", "arm", "arm.py"),
                      "w") as f:
                f.write("import talos\n")
            with open(os.path.join(repo, "main_processor", "arm", "arm.cc"),
                      "w") as f:
                f.write('#include "talOS/rtms/ring.h"\n')
            subprocess.run(["git", "add", "."], cwd=repo, env=env, check=True)
            proc = subprocess.run(
                [sys.executable, script, "--source-only", "--root", repo],
                cwd=other, env=env, capture_output=True, text=True)
            self.assertEqual(proc.returncode, 1, proc.stdout + proc.stderr)
            self.assertIn("talOS/rtms/ring.h", proc.stdout + proc.stderr)
            # Standalone robot repos also enforce RULES.md 1 & 8 on non-test
            # C++ and Python sources while allowing them in test files.
            with open(os.path.join(repo, "main_processor", "arm", "arm.py"),
                      "w") as f:
                f.write("import talos\n")
            with open(os.path.join(repo, "main_processor", "arm", "arm.cc"),
                      "w") as f:
                f.write('#include "talOS/node/node.h"\n')
            with open(os.path.join(repo, "main_processor", "arm",
                                   "node_test.cc"), "w") as f:
                f.write("void t(talos::Node& n) { "
                        "talos::AllowUntargetedOutputs(n); "
                        "talos::TargetEnvelope<int> e{}; }\n")
            with open(os.path.join(repo, "main_processor", "arm",
                                   "node_test.py"), "w") as f:
                f.write("import talos\n"
                        "def t(n, o):\n"
                        "    talos.allow_untargeted_outputs(n)\n"
                        "    return (TargetEnvelope, o._target_envelope)\n")
            subprocess.run(["git", "add", "."], cwd=repo, env=env, check=True)
            proc = subprocess.run(
                [sys.executable, script, "--source-only", "--root", repo],
                cwd=other, env=env, capture_output=True, text=True)
            self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)

            with open(os.path.join(repo, "main_processor", "arm", "arm.py"),
                      "w") as f:
                f.write("import talos\ntalos.allow_untargeted_outputs(n)\n")
            with open(os.path.join(repo, "main_processor", "arm", "arm.cc"),
                      "w") as f:
                f.write("void f(talos::Node& n) { "
                        "talos::AllowUntargetedOutputs(n); "
                        "talos::TargetEnvelope<int> e{}; }\n")
            proc = subprocess.run(
                [sys.executable, script, "--source-only", "--root", repo],
                cwd=other, env=env, capture_output=True, text=True)
            self.assertEqual(proc.returncode, 1, proc.stdout + proc.stderr)
            self.assertIn("AllowUntargetedOutputs", proc.stdout + proc.stderr)
            self.assertIn("TargetEnvelope", proc.stdout + proc.stderr)
            self.assertIn("allow_untargeted_outputs",
                          proc.stdout + proc.stderr)

    # REQ-CONTRACT-15: standalone mode fails closed if talOS/node_api/node_api.h
    # or talOS/python/talos/*.py cannot be located (never silently skipping
    # C ABI / private API checks), and resolves them from RUNFILES_MANIFEST_FILE
    # when run outside a checkout (--nobuild_runfile_links / --build_python_zip).
    def test_standalone_fails_closed_without_talos_api_and_loads_manifest(self):
        tools_dir = os.path.dirname(os.path.abspath(__file__))
        clean_env = {
            k: v for k, v in os.environ.items()
            if not k.startswith(("GIT_", "RUNFILES_"))
            and k not in ("BUILD_WORKSPACE_DIRECTORY",
                          "BUILD_WORKING_DIRECTORY",
                          "JAVA_RUNFILES", "PYTHON_RUNFILES", "PYTHONPATH",
                          "PYTHONSAFEPATH")
        }
        clean_env.update(
            GIT_CONFIG_GLOBAL=os.devnull, GIT_CONFIG_NOSYSTEM="1",
            GIT_AUTHOR_NAME="t", GIT_AUTHOR_EMAIL="t@example.com",
            GIT_COMMITTER_NAME="t", GIT_COMMITTER_EMAIL="t@example.com")
        with tempfile.TemporaryDirectory() as tmp:
            repo = os.path.join(tmp, "robot")
            os.makedirs(os.path.join(repo, "main_processor", "arm"))
            subprocess.run(["git", "init", "-q", "--template="], cwd=repo,
                           env=clean_env, check=True)
            arm_py = os.path.join(repo, "main_processor", "arm", "arm.py")
            with open(arm_py, "w", encoding="utf-8") as f:
                f.write('SYM = "talos_node_publish"\n')
            subprocess.run(["git", "add", "."], cwd=repo, env=clean_env,
                           check=True)

            fake_talos = os.path.join(tmp, "fake_talos")
            fake_tools = os.path.join(fake_talos, "tools")
            os.makedirs(fake_tools)
            for name in ("check_layers.py", "bazel_query.py"):
                shutil.copyfile(os.path.join(tools_dir, name),
                                os.path.join(fake_tools, name))
            shutil.copytree(
                os.path.join(tools_dir, "layers"),
                os.path.join(fake_tools, "layers"),
                ignore=shutil.ignore_patterns("__pycache__", "*.pyc"),
            )
            isolated = os.path.join(fake_tools, "check_layers.py")

            # Missing both talOS/python/talos/*.py and talOS/node_api/node_api.h.
            proc = subprocess.run(
                [sys.executable, isolated, "--source-only", "--root", repo],
                cwd=tmp, env=clean_env, capture_output=True, text=True)
            self.assertEqual(proc.returncode, 2, proc.stdout + proc.stderr)
            self.assertIn("talOS/node_api/node_api.h", proc.stderr)
            self.assertIn("talOS/python/talos/*.py", proc.stderr)

            # Present talOS/python/talos/__init__.py, still missing node_api.h.
            py_dir = os.path.join(fake_talos, "talOS", "python", "talos")
            os.makedirs(py_dir)
            py_init = os.path.join(py_dir, "__init__.py")
            with open(py_init, "w", encoding="utf-8") as f:
                f.write("__all__ = ['Node']\n")
            proc = subprocess.run(
                [sys.executable, isolated, "--source-only", "--root", repo],
                cwd=tmp, env=clean_env, capture_output=True, text=True)
            self.assertEqual(proc.returncode, 2, proc.stdout + proc.stderr)
            self.assertIn("talOS/node_api/node_api.h", proc.stderr)

            # Remove fake_talos/talOS so only RUNFILES_MANIFEST_FILE supplies
            # the API files (as under --nobuild_runfile_links).
            shutil.rmtree(os.path.join(fake_talos, "talOS"))
            data_dir = os.path.join(tmp, "rf_data")
            os.makedirs(data_dir)
            manifest_py = os.path.join(data_dir, "init.py")
            manifest_hdr = os.path.join(data_dir, "node_api.h")
            with open(manifest_py, "w", encoding="utf-8") as f:
                f.write("__all__ = ['Node']\n")
            with open(manifest_hdr, "w", encoding="utf-8") as f:
                f.write("void talos_node_publish(void);\n")
            manifest = os.path.join(tmp, "runfiles.manifest")
            with open(manifest, "w", encoding="utf-8") as f:
                f.write(f"talos/talOS/python/talos/__init__.py {manifest_py}\n")
                f.write(f"talos/talOS/node_api/node_api.h {manifest_hdr}\n")
            proc = subprocess.run(
                [sys.executable, isolated, "--source-only", "--root", repo],
                cwd=tmp,
                env={**clean_env, "RUNFILES_MANIFEST_FILE": manifest},
                capture_output=True, text=True)
            self.assertEqual(proc.returncode, 1, proc.stdout + proc.stderr)
            self.assertIn("talos_node_publish", proc.stdout + proc.stderr)

    # REQ-CONTRACT-16, REQ-CONTRACT-48: in a standalone robot repository
    # checked with `--source-only --root`, a verified MuJoCo gateway plugin
    # package passes while every bypass attempt fails closed.
    def test_standalone_mujoco_plugin_packages_pass_and_bypasses_fail_closed(
            self):
        script = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                              "check_layers.py")
        env = {k: v for k, v in os.environ.items()
               if not k.startswith("GIT_")
               and k not in ("BUILD_WORKSPACE_DIRECTORY",
                             "BUILD_WORKING_DIRECTORY")}
        env.update(GIT_CONFIG_GLOBAL=os.devnull, GIT_CONFIG_NOSYSTEM="1",
                   GIT_AUTHOR_NAME="t", GIT_AUTHOR_EMAIL="t@example.com",
                   GIT_COMMITTER_NAME="t", GIT_COMMITTER_EMAIL="t@example.com")

        base_files = {
            "MODULE.bazel": (
                'module(name = "robot")\n'
                'bazel_dep(name = "talos", version = "0.1.0")\n'
                'bazel_dep(name = "mujoco", version = "3.17.0")\n'
            ),
            "sim/rebuilt/BUILD": (
                'load("@rules_cc//cc:cc_library.bzl", "cc_library")\n'
                'load("@rules_cc//cc:cc_test.bzl", "cc_test")\n'
                'load("@talos//talOS/build:mujoco.bzl", '
                '"talos_mujoco_gateway")\n'
                'exports_files(["field.xml"])\n'
                'cc_library(\n'
                '    name = "rules",\n'
                '    srcs = ["rules.cc"],\n'
                '    hdrs = ["rules.h"],\n'
                '    deps = [\n'
                '        "@mujoco",\n'
                '        "@talos//talOS/simulation/mujoco:game",\n'
                '        "@talos//talOS/simulation/mujoco:world_rules",\n'
                '    ],\n'
                ')\n'
                'cc_test(\n'
                '    name = "rules_test",\n'
                '    srcs = ["rules_test.cc"],\n'
                '    deps = [\n'
                '        ":rules",\n'
                '        "@mujoco",\n'
                '        "@talos//talOS/simulation/mujoco:plant_testing",\n'
                '    ],\n'
                ')\n'
                'talos_mujoco_gateway(\n'
                '    name = "sim_gateway",\n'
                '    field_model = "field.xml",\n'
                '    rules = ":rules",\n'
                '    visibility = ["//visibility:public"],\n'
                ')\n'
            ),
            "sim/rebuilt/field.xml": "<mujoco/>\n",
            "sim/rebuilt/rules.h": (
                '#include "talOS/simulation/mujoco/game.h"\n'
            ),
            "sim/rebuilt/rules.cc": (
                '#include "sim/rebuilt/rules.h"\n'
                '#include "talOS/simulation/mujoco/world_rules.h"\n'
                '#include <mujoco/mujoco.h>\n'
            ),
            "sim/rebuilt/rules_test.cc": (
                '#include "sim/rebuilt/rules.h"\n'
                '#include "talOS/simulation/mujoco/plant.h"\n'
                '#include <mujoco/mujoco.h>\n'
            ),
            "main_processor/arm/BUILD": (
                'load("@talos//talOS/build:contract.bzl", "talos_cc_node")\n'
                'talos_cc_node(name = "node", srcs = ["arm.cc"])\n'
            ),
            "main_processor/arm/arm.cc": (
                '#include "talOS/node/node.h"\n'
            ),
        }

        def run_standalone(file_map):
            files = sorted(file_map.keys())
            reader = lambda p: file_map[p]
            plugins = check_layers.discover_standalone_mujoco_plugin_packages(
                files, reader)
            out = io.StringIO()
            failures = check_layers.run_source_checks(
                files, reader, exempt_cli_files={}, out=out,
                mujoco_plugin_packages=plugins)
            failures += check_layers.run_mujoco_checks(
                files, reader, out=out, mujoco_plugin_packages=plugins)
            return failures, plugins, out.getvalue()

        # End-to-end CLI invocation via --source-only --root on a valid repo.
        with tempfile.TemporaryDirectory() as tmp:
            repo = os.path.join(tmp, "robot")
            subprocess.run(["git", "init", "-q", "--template="], cwd=tmp,
                           env=env, check=True)
            os.makedirs(repo)
            subprocess.run(["git", "init", "-q", "--template="], cwd=repo,
                           env=env, check=True)
            for rel, content in base_files.items():
                full = os.path.join(repo, rel)
                os.makedirs(os.path.dirname(full), exist_ok=True)
                with open(full, "w", encoding="utf-8") as f:
                    f.write(content)
            subprocess.run(["git", "add", "."], cwd=repo, env=env, check=True)
            proc = subprocess.run(
                [sys.executable, script, "--source-only", "--root", repo],
                cwd=tmp, env=env, capture_output=True, text=True)
            self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)

        # Valid default_visibility = public passes when every cc_library sets
        # explicit package-private visibility.
        explicit_private = dict(base_files)
        explicit_private["sim/rebuilt/BUILD"] = (
            'package(default_visibility = ["//visibility:public"])\n'
            + base_files["sim/rebuilt/BUILD"].replace(
                '    hdrs = ["rules.h"],\n',
                '    hdrs = ["rules.h"],\n'
                '    visibility = ["//visibility:private"],\n')
        )
        failures, plugins, out = run_standalone(explicit_private)
        self.assertEqual(failures, 0, out)
        self.assertEqual(plugins, frozenset({"sim/rebuilt"}))

        # Every bypass attempt must fail closed.
        bypasses = [
            ("node_pkg_adds_gateway", {
                "main_processor/arm/BUILD": (
                    'load("@talos//talOS/build:contract.bzl", "talos_cc_node")\n'
                    'load("@talos//talOS/build:mujoco.bzl", '
                    '"talos_mujoco_gateway")\n'
                    'talos_cc_node(name = "node", srcs = ["arm.cc"], '
                    'deps = ["@mujoco"])\n'
                    'talos_mujoco_gateway(name = "sim_gateway")\n'
                ),
            }),
            ("plugin_exports_cc_library_public", {
                "sim/rebuilt/BUILD": base_files["sim/rebuilt/BUILD"].replace(
                    '    hdrs = ["rules.h"],\n',
                    '    hdrs = ["rules.h"],\n'
                    '    visibility = ["//visibility:public"],\n'),
            }),
            ("plugin_public_default_visibility_without_private_override", {
                "sim/rebuilt/BUILD": (
                    'package(default_visibility = ["//visibility:public"])\n'
                    + base_files["sim/rebuilt/BUILD"]
                ),
            }),
            ("plugin_exports_alias_public", {
                "sim/rebuilt/BUILD": (
                    base_files["sim/rebuilt/BUILD"]
                    + 'alias(name = "pub_rules", actual = ":rules", '
                    'visibility = ["//visibility:public"])\n'
                ),
            }),
            ("plugin_exports_subpackages_visibility", {
                "sim/rebuilt/BUILD": base_files["sim/rebuilt/BUILD"].replace(
                    '    hdrs = ["rules.h"],\n',
                    '    hdrs = ["rules.h"],\n'
                    '    visibility = ["//sim/rebuilt:__subpackages__"],\n'),
            }),
            ("plugin_aliased_cc_library_public", {
                "sim/rebuilt/BUILD": base_files["sim/rebuilt/BUILD"].replace(
                    'load("@rules_cc//cc:cc_library.bzl", "cc_library")',
                    'load("@rules_cc//cc:cc_library.bzl", lib = "cc_library")',
                ).replace(
                    'cc_library(\n',
                    'lib(\n    visibility = ["//visibility:public"],\n'),
            }),
            ("plugin_non_test_includes_plant_h", {
                "sim/rebuilt/rules.cc": (
                    '#include "talOS/simulation/mujoco/plant.h"\n'
                ),
            }),
            ("plugin_test_includes_gateway_extension_h", {
                "sim/rebuilt/rules_test.cc": (
                    '#include "talOS/simulation/mujoco/gateway_extension.h"\n'
                ),
            }),
            ("plugin_includes_arena_rules_h", {
                "sim/rebuilt/rules.cc": (
                    '#include "talOS/simulation/mujoco/arena/rules.h"\n'
                ),
            }),
            ("plugin_deps_private_plant_target", {
                "sim/rebuilt/BUILD": base_files["sim/rebuilt/BUILD"].replace(
                    '"@talos//talOS/simulation/mujoco:plant_testing"',
                    '"@talos//talOS/simulation/mujoco:plant"'),
            }),
            ("plugin_deps_private_arena_rules_target", {
                "sim/rebuilt/BUILD": base_files["sim/rebuilt/BUILD"].replace(
                    '"@talos//talOS/simulation/mujoco:game"',
                    '"@talos//talOS/simulation/mujoco/arena:rules"'),
            }),
            ("plugin_bzl_references_mujoco", {
                "sim/rebuilt/helper.bzl": 'DEP = "@mujoco"\n',
            }),
            ("plugin_loads_unverified_local_macro", {
                "sim/rebuilt/BUILD": (
                    'load("//macros:defs.bzl", "wrap")\n'
                    + base_files["sim/rebuilt/BUILD"]
                ),
            }),
            ("node_pkg_touches_mujoco", {
                "main_processor/arm/BUILD": (
                    'load("@talos//talOS/build:contract.bzl", "talos_cc_node")\n'
                    'talos_cc_node(name = "node", srcs = ["arm.cc"], '
                    'deps = ["@mujoco"])\n'
                ),
            }),
            ("node_pkg_touches_game_target", {
                "main_processor/arm/BUILD": (
                    'load("@talos//talOS/build:contract.bzl", "talos_cc_node")\n'
                    'talos_cc_node(name = "node", srcs = ["arm.cc"], '
                    'deps = ["@talos//talOS/simulation/mujoco:game"])\n'
                ),
            }),
            ("node_pkg_includes_game_h", {
                "main_processor/arm/arm.cc": (
                    '#include "talOS/simulation/mujoco/game.h"\n'
                ),
            }),
            ("module_bazel_aliases_mujoco", {
                "MODULE.bazel": (
                    'bazel_dep(name = "mujoco", version = "3.17.0", '
                    'repo_name = "physics")\n'
                ),
            }),
            ("plugin_local_alias_cc_library_assigned_call", {
                "sim/rebuilt/BUILD": (
                    base_files["sim/rebuilt/BUILD"]
                    + 'mk_lib = cc_library\n'
                    '_ = mk_lib(name = "leak", srcs = ["rules.cc"], '
                    'visibility = ["//visibility:public"])\n'
                ),
            }),
            ("plugin_local_alias_package_assigned_call", {
                "sim/rebuilt/BUILD": (
                    'pkg_cfg = package\n'
                    '_ = pkg_cfg(default_visibility = ["//visibility:public"])\n'
                    + base_files["sim/rebuilt/BUILD"]
                ),
            }),
            ("plugin_mutated_visibility_alias_list", {
                "sim/rebuilt/BUILD": (
                    base_files["sim/rebuilt/BUILD"]
                    + 'VIS = []\n'
                    'ALIAS = VIS\n'
                    'ALIAS.append("//visibility:public")\n'
                    'cc_library(name = "leak", srcs = ["rules.cc"], '
                    'visibility = VIS)\n'
                ),
            }),
            ("plugin_native_cc_library_public", {
                "sim/rebuilt/BUILD": (
                    base_files["sim/rebuilt/BUILD"]
                    + 'native.cc_library(name = "leak", srcs = ["rules.cc"], '
                    'visibility = ["//visibility:public"])\n'
                ),
            }),
        ]
        for name, patch in bypasses:
            with self.subTest(bypass=name):
                mutated = dict(base_files)
                mutated.update(patch)
                failures, _, out = run_standalone(mutated)
                self.assertGreaterEqual(failures, 1, f"{name}: {out}")

        # Inside talOS itself (standalone=False -> empty plugin set), even a
        # package shaped like a plugin stays strictly refused.
        out = io.StringIO()
        non_standalone_failures = check_layers.run_source_checks(
            sorted(base_files.keys()), lambda p: base_files[p],
            exempt_cli_files={}, out=out)
        non_standalone_failures += check_layers.run_mujoco_checks(
            sorted(base_files.keys()), lambda p: base_files[p], out=out)
        self.assertGreaterEqual(non_standalone_failures, 1, out.getvalue())


def run_mujoco(file_map):
    out = io.StringIO()
    failures = check_layers.run_mujoco_checks(
        sorted(file_map.keys()), lambda p: file_map[p], out=out)
    return failures, out.getvalue()


class CheckMujocoLabelsTest(unittest.TestCase):
    # REQ-CONTRACT-16: only talOS/simulation/mujoco/ may depend on @mujoco.
    def test_mujoco_label_outside_its_package_fails(self):
        refused = [
            ("plain_dep", "bench/arm/BUILD",
             'cc_library(name = "arm", deps = ["@mujoco"])\n'),
            ("target_label", "talOS/devices/BUILD",
             'cc_library(name = "devices", deps = ["@mujoco//:mujoco"])\n'),
            ("canonical_label", "tools/BUILD",
             'cc_binary(name = "x", deps = ["@@mujoco+//:mujoco"])\n'),
            ("in_data", "examples/x/BUILD",
             'sh_test(name = "x", data = ["@mujoco//model:files"])\n'),
            ("in_select", "talOS/node/BUILD",
             'cc_library(name = "n", deps = select({\n'
             '    "//conditions:default": ["@mujoco"],\n'
             '}))\n'),
            ("via_variable", "talOS/node/BUILD",
             'PHYSICS = "@mu" + "joco"\n'
             'cc_library(name = "n", deps = [PHYSICS])\n'),
            ("via_join", "talOS/node/BUILD",
             'cc_library(name = "n", deps = ["".join(["@", "mujoco"])])\n'),
            ("in_bzl_macro", "talOS/build/defs.bzl",
             'def physics(name):\n'
             '    native.cc_library(name = name, deps = ["@mujoco"])\n'),
            ("load_from_package", "bench/arm/BUILD",
             'load("//talOS/simulation/mujoco:defs.bzl", "PHYSICS")\n'
             'cc_library(name = "arm", deps = [PHYSICS])\n'),
            ("repo_name_alias", "MODULE.bazel",
             'bazel_dep(name = "mujoco", version = "3.17.0", '
             'repo_name = "physics")\n'),
        ]
        for name, path, text in refused:
            with self.subTest(name=name):
                failures, out = run_mujoco({path: text})
                self.assertEqual(failures, 1, out)
                self.assertIn(f"VIOLATION {path}:", out)

    # REQ-CONTRACT-16
    def test_mujoco_package_lookalikes_and_comments_pass(self):
        files = {
            "talOS/simulation/mujoco/BUILD":
                'cc_test(name = "t", deps = ["@mujoco"])\n',
            "talOS/simulation/mujoco/fields/x/BUILD":
                'cc_library(name = "x", deps = ["@mujoco//:mujoco"])\n',
            "bench/arm/BUILD": (
                '# links @mujoco? no: comments are not labels\n'
                'cc_library(name = "arm", deps = ["@mujoco_assets//x", '
                '"//talOS/simulation:ports"])\n'),
            "MODULE.bazel": 'bazel_dep(name = "mujoco", version = "3.17.0")\n',
        }
        failures, out = run_mujoco(files)
        self.assertEqual(failures, 0, out)

    # REQ-CONTRACT-16
    def test_unparsable_starlark_fails_closed(self):
        failures, out = run_mujoco({"talOS/node/BUILD": "cc_library(\n"})
        self.assertEqual(failures, 1, out)
        self.assertIn("fail closed", out)

    # REQ-CONTRACT-16: load("@mujoco//..."), main-repo @// / @@// loads,
    # Bzlmod versioned canonical labels, "".join(VAR), and MODULE.bazel
    # positional/concat/nested/segment/use_repo bypasses must all fail closed.
    def test_mujoco_load_canonical_module_and_join_var_bypasses_fail(self):
        refused = [
            ("load_from_at_mujoco", "bench/arm/BUILD",
             'load("@mujoco//:defs.bzl", "FOO")\n'),
            ("load_from_double_at_main_repo", "bench/arm/BUILD",
             'load("@@//talOS/simulation/mujoco:defs.bzl", "PHYSICS")\n'),
            ("load_from_single_at_main_repo", "bench/arm/BUILD",
             'load("@//talOS/simulation/mujoco:defs.bzl", "PHYSICS")\n'),
            ("load_from_canonical_main_repo", "bench/arm/BUILD",
             'load("@@_main//talOS/simulation/mujoco:defs.bzl", "PHYSICS")\n'),
            ("canonical_tilde_version_label", "talOS/node/BUILD",
             'cc_library(name = "n", deps = ["@@mujoco~3.17.0//:mujoco"])\n'),
            ("canonical_plus_version_label", "talOS/node/BUILD",
             'cc_library(name = "n", deps = ["@@mujoco+3.17.0//:mujoco"])\n'),
            ("canonical_extension_label", "talOS/node/BUILD",
             'cc_library(name = "n", deps = ["@@+ext+mujoco//:mujoco"])\n'),
            ("join_variable_label", "talOS/node/BUILD",
             'PARTS = ["@", "mujoco"]\n'
             'cc_library(name = "n", deps = ["".join(PARTS)])\n'),
            ("module_positional_repo_name", "MODULE.bazel",
             'bazel_dep("mujoco", "3.17.0", repo_name = "physics")\n'),
            ("module_concat_name_repo_name", "MODULE.bazel",
             'bazel_dep(name = "mu" + "joco", version = "3.17.0", '
             'repo_name = "physics")\n'),
            ("module_var_name_repo_name", "MODULE.bazel",
             'M = "mujoco"\n'
             'bazel_dep(name = M, version = "3.17.0", repo_name = "physics")\n'),
            ("module_kwargs_splat_bazel_dep", "MODULE.bazel",
             'OPTS = {"name": "mujoco", "repo_name": "physics"}\n'
             'bazel_dep(**OPTS)\n'),
            ("module_args_splat_bazel_dep", "MODULE.bazel",
             'ARGS = ["mujoco", "3.17.0", -1, "physics"]\n'
             'bazel_dep(*ARGS)\n'),
            ("module_use_repo_alias", "MODULE.bazel",
             'use_repo(ext, physics = "mujoco")\n'),
            ("module_use_repo_dynamic_kwarg", "MODULE.bazel",
             'use_repo(ext, physics = get_repo())\n'),
            ("module_register_toolchains_at_mujoco", "MODULE.bazel",
             'register_toolchains("@mujoco//:toolchain")\n'),
            ("module_use_repo_rule_at_mujoco", "MODULE.bazel",
             'r = use_repo_rule("@mujoco//:defs.bzl", "my_rule")\n'),
            ("module_syntax_error_fails_closed", "MODULE.bazel",
             'bazel_dep(\n'),
            ("nested_module_bazel_repo_name", "examples/robot_repo/MODULE.bazel",
             'bazel_dep(name = "mujoco", version = "3.17.0", '
             'repo_name = "physics")\n'),
            ("included_module_segment_repo_name", "deps.MODULE.bazel",
             'bazel_dep(name = "mujoco", version = "3.17.0", '
             'repo_name = "physics")\n'),
        ]
        for name, path, text in refused:
            with self.subTest(name=name):
                failures, out = run_mujoco({path: text})
                self.assertGreaterEqual(failures, 1, f"{name}: {out}")
                self.assertIn(f"VIOLATION {path}", out)


class CheckLayerMappingTest(unittest.TestCase):
    # REQ-CONTRACT-16: unmapped talOS packages or unmapped top-level roots
    # outside talOS/ must fail closed rather than silently escaping checks.
    def test_unmapped_talos_package_and_top_level_root_fail_closed(self):
        base_files = [
            "BUILD.bazel",
            "talOS/node/BUILD",
            "talOS/simulation/mujoco/BUILD",
            "examples/mujoco_rig/BUILD",
            "bench/main_processor/BUILD",
            "studio/BUILD.bazel",
            "controller_processor/rio/BUILD.bazel",
            "third_party/BUILD",
            "tools/BUILD",
        ]
        out = io.StringIO()
        self.assertEqual(
            check_layers.run_layer_mapping_checks(base_files, out=out),
            0, out.getvalue())

        for name, extra in (
                ("unmapped_talos_pkg", "talOS/mystery/BUILD"),
                ("unmapped_talos_pkg_bazel", "talOS/mystery/BUILD.bazel"),
                ("unmapped_talos_root_build", "talOS/BUILD"),
                ("unmapped_outside_root", "robot_2026/arm/BUILD"),
                ("unmapped_outside_root_bazel", "robot_2026/BUILD.bazel")):
            with self.subTest(name=name):
                out = io.StringIO()
                failures = check_layers.run_layer_mapping_checks(
                    base_files + [extra], out=out)
                self.assertGreaterEqual(failures, 1, f"{name}: {out.getvalue()}")
                self.assertIn(extra, out.getvalue())

        # Standalone robot repository without a talOS/ tree allows root packages.
        standalone = ["BUILD.bazel", "arm/BUILD", "intake/BUILD.bazel"]
        out = io.StringIO()
        self.assertEqual(
            check_layers.run_layer_mapping_checks(standalone, out=out),
            0, out.getvalue())


# The public libraries' rules as talOS/node/BUILD and talOS/devices/BUILD
# write them, with the privileged dependencies in implementation_deps.
NODE_BUILD = '''\
PRIVATE = ["//talOS/rtms"]

cc_library(
    name = "node",
    srcs = ["node.cc"],
    hdrs = ["node.h"],
    implementation_deps = [
        ":access_hdr",
        ":loop_port",
        "//talOS/events",
        "//talOS/events:input_replay",
        "//talOS/introspection:reporter",
    ] + PRIVATE,
    visibility = ["//visibility:public"],
    deps = [
        ":node_detail",
        "//talOS/events:events_core",
        "//talOS/ipc:concepts",
    ],
)

cc_library(
    name = "node_detail",
    hdrs = ["detail.h"],
    deps = ["//talOS/schema:identity"],
)
'''
DEVICES_BUILD = '''\
cc_library(
    name = "devices",
    implementation_deps = [
        ":access_hdr",
        "//talOS/hardware",
        "//talOS/node:access",
    ],
    visibility = ["//visibility:public"],
    deps = [
        ":target_detail",
        "//talOS/driver_station",
        "//talOS/node",
    ],
)

cc_library(
    name = "target_detail",
    hdrs = ["target_detail.h"],
)
'''
# The public rules the two libraries reach through `deps`, which hand their
# headers on too.
REACHED_BUILDS = {
    "talOS/events/BUILD": ('load("@rules_cc//cc:cc_library.bzl", '
                           '"cc_library")\n'
                           'cc_library(name = "events_core")\n'),
    "talOS/ipc/BUILD": 'cc_library(name = "concepts")\n',
    "talOS/schema/BUILD": 'cc_library(name = "identity")\n',
    "talOS/driver_station/BUILD": 'cc_library(name = "driver_station")\n',
}


def run_public_library_deps(node_build=NODE_BUILD,
                            devices_build=DEVICES_BUILD, extra=None,
                            **reached):
    """`reached` replaces REACHED_BUILDS entries, keyed by package with `/`
    as `_` (talOS_events); `extra` adds or replaces files by path."""
    builds = {"talOS/node/BUILD": node_build,
              "talOS/devices/BUILD": devices_build, **REACHED_BUILDS,
              **{f"{key.replace('_', '/', 1)}/BUILD": text
                 for key, text in reached.items()}, **(extra or {})}
    out = io.StringIO()
    failures = check_layers.run_public_library_deps_checks(
        sorted(builds) + ["talOS/node/node.h"], builds.__getitem__, out=out)
    return failures, out.getvalue()


class PublicLibraryDepsTest(unittest.TestCase):
    # REQ-SAFE-27: ARCHITECTURE.md "Allowed dependencies": the privileged
    # dependencies of //talOS/node:node and //talOS/devices:devices stay in
    # implementation_deps, whose headers no robot node's compile receives.
    def test_a_privileged_dep_moved_to_deps_fails_naming_both(self):
        failures, out = run_public_library_deps()
        self.assertEqual(failures, 0, out)
        for library, build, privileged in (
                ("//talOS/node:node",
                 NODE_BUILD.replace('"//talOS/ipc:concepts",',
                                    '"//talOS/ipc:concepts",\n'
                                    '        "//talOS/events",'),
                 "//talOS/events"),
                ("//talOS/node:node",
                 NODE_BUILD.replace('"//talOS/ipc:concepts",',
                                    '"//talOS/ipc:concepts",\n'
                                    '        ":loop_port",'), ":loop_port"),
                ("//talOS/devices:devices",
                 DEVICES_BUILD.replace('"//talOS/node",',
                                       '"//talOS/node",\n'
                                       '        "@talos//talOS/hardware",'),
                 "@talos//talOS/hardware")):
            with self.subTest(privileged=privileged):
                if library == "//talOS/node:node":
                    failures, out = run_public_library_deps(node_build=build)
                else:
                    failures, out = run_public_library_deps(
                        devices_build=build)
                self.assertEqual(failures, 1, out)
                self.assertIn(f"{library} lists the privileged {privileged} "
                              f"in deps", out)

    # REQ-SAFE-27: deps the scan cannot read, or a library it cannot find,
    # fail closed.
    def test_unreadable_deps_or_a_missing_rule_fail_closed(self):
        for label, node_build in (
                ("computed deps", NODE_BUILD.replace(
                    'deps = [\n        ":node_detail",',
                    'deps = select(BRANCHES) + [\n'
                    '        ":node_detail",')),
                ("select branch not constant", NODE_BUILD.replace(
                    'deps = [\n        ":node_detail",',
                    'deps = select({"//conditions:default": PICK}) + [\n'
                    '        ":node_detail",')),
                ("select dict unpacked", NODE_BUILD.replace(
                    'deps = [\n        ":node_detail",',
                    'deps = select({**BRANCHES}) + [\n'
                    '        ":node_detail",')),
                ("kwargs", NODE_BUILD.replace(
                    'visibility = ["//visibility:public"],',
                    'visibility = ["//visibility:public"],\n    **EXTRA,')),
                ("renamed rule", NODE_BUILD.replace('name = "node"',
                                                    'name = "node_lib"'))):
            with self.subTest(label=label):
                failures, out = run_public_library_deps(node_build=node_build)
                self.assertGreaterEqual(failures, 1, out)
                self.assertIn("fail closed", out)

    # REQ-SAFE-27 (RULES.md 2): a `deps` edge hands on every header its
    # target's own `deps` reach, so a privileged target behind an alias, an
    # alias chain or a public wrapper library in node's or devices' deps
    # reaches every robot node just as a direct one does.
    def test_a_privileged_dep_behind_an_alias_or_wrapper_fails(self):
        node_deps = '        ":node_detail",\n'
        for name, node_build, reached, said in (
                ("alias in the package",
                 NODE_BUILD.replace(node_deps, node_deps +
                                    '        ":transport",\n') +
                 'alias(\n    name = "transport",\n'
                 '    actual = "//talOS/rtms",\n)\n', {},
                 "//talOS/node:node -> //talOS/node:transport -> "
                 "//talOS/rtms:rtms"),
                ("alias chain across packages",
                 NODE_BUILD.replace(node_deps, node_deps +
                                    '        "//talOS/events:shim",\n'),
                 {"talOS_events": REACHED_BUILDS["talOS/events/BUILD"] +
                  'alias(name = "shim", actual = ":shim2")\n'
                  'alias(name = "shim2", actual = "@talos//talOS/ipc")\n'},
                 "//talOS/events:shim2 -> //talOS/ipc:ipc"),
                ("public wrapper library",
                 NODE_BUILD.replace(node_deps, node_deps +
                                    '        ":wrap",\n') +
                 'cc_library(\n    name = "wrap",\n    hdrs = [],\n'
                 '    visibility = ["//visibility:public"],\n'
                 '    deps = ["//talOS/memory:shared_memory"],\n)\n', {},
                 "//talOS/node:wrap -> //talOS/memory:shared_memory"),
                ("an existing public dep's own deps",
                 NODE_BUILD.replace('deps = ["//talOS/schema:identity"]',
                                    'deps = ["//talOS/schema:identity", '
                                    '":loop_port"]'), {},
                 "//talOS/node:node_detail -> //talOS/node:loop_port"),
                ("a public dep's own deps, in devices",
                 NODE_BUILD, {"talOS_driver_station":
                              'cc_library(\n    name = "driver_station",\n'
                              '    deps = ["//talOS/hardware"],\n)\n'},
                 "//talOS/driver_station:driver_station -> "
                 "//talOS/hardware:hardware")):
            with self.subTest(name):
                failures, out = run_public_library_deps(node_build=node_build,
                                                        **reached)
                self.assertGreaterEqual(failures, 1, out)
                self.assertIn(said, out)
                self.assertIn("reaches the privileged", out)
        # A wrapper's implementation_deps hand on no header: it passes.
        failures, out = run_public_library_deps(node_build=NODE_BUILD.replace(
            node_deps, node_deps + '        ":wrap",\n') +
            'cc_library(\n    name = "wrap",\n'
            '    implementation_deps = ["//talOS/rtms"],\n)\n')
        self.assertEqual(failures, 0, out)

    # REQ-SAFE-27: a select() of a literal dict is read as the union of its
    # branches, so a privileged target in any configuration's branch is
    # refused, and one whose branches are all public passes.
    def test_a_select_is_read_as_the_union_of_its_branches(self):
        node_deps = '        ":node_detail",\n'
        wrap = NODE_BUILD.replace(node_deps, node_deps + '        ":wrap",\n')
        failures, out = run_public_library_deps(node_build=wrap + (
            'cc_library(\n    name = "wrap",\n'
            '    deps = [":node_detail"] + select({\n'
            '        "//c:a": [],\n'
            '        "//conditions:default": ["//talOS/rtms"],\n'
            '    }),\n)\n'))
        self.assertEqual(failures, 1, out)
        self.assertIn("//talOS/node:wrap -> //talOS/rtms:rtms", out)
        failures, out = run_public_library_deps(node_build=wrap + (
            'cc_library(\n    name = "wrap",\n'
            '    deps = select({"//c:a": ["//talOS/schema:identity"]},\n'
            '                  no_match_error = "x"),\n)\n'))
        self.assertEqual(failures, 0, out)

    # REQ-SAFE-27: a reached target the scan cannot see into fails closed:
    # one a .bzl macro makes, one a comprehension names, or a rule kind
    # loaded under cc_library's name.
    def test_a_reached_target_the_scan_cannot_read_fails_closed(self):
        node_deps = '        ":node_detail",\n'
        wrap = NODE_BUILD.replace(node_deps, node_deps + '        ":wrap",\n')
        for name, node_build, said in (
                ("macro", 'load("//talOS/build:x.bzl", "my_alias")\n' + wrap +
                 'my_alias(name = "wrap", actual = "//talOS/rtms")\n',
                 "my_alias"),
                ("comprehension", wrap +
                 '[cc_library(name = n, deps = ["//talOS/rtms"]) '
                 'for n in ["wrap"]]\n', "0 rules named 'wrap'"),
                ("select of a name", wrap +
                 'cc_library(\n    name = "wrap",\n'
                 '    deps = select(BRANCHES),\n)\n',
                 "not a list of string constants"),
                ("cc_library from another file",
                 'load("//talOS/build:x.bzl", cc_library = "my_library")\n' +
                 wrap + 'cc_library(name = "wrap")\n', "my_library"),
                ("a package with no BUILD",
                 NODE_BUILD.replace(node_deps, node_deps +
                                    '        "//talOS/nowhere",\n'),
                 "no BUILD file in talOS/nowhere/")):
            with self.subTest(name):
                failures, out = run_public_library_deps(node_build=node_build)
                self.assertGreaterEqual(failures, 1, out)
                self.assertIn(said, out)
                self.assertIn("fail closed", out)

    # REQ-SAFE-27 (RULES.md 2): every talOS library robot code may depend
    # on hands its `deps`' headers on, not only node's and devices'; a
    # privileged target is visible to every talOS package, so any of them
    # could wrap one.
    def test_every_robot_visible_talos_library_is_walked(self):
        for name, builds, said in (
                ("public cc_library",
                 {"talOS/mechanisms/BUILD":
                  'cc_library(\n    name = "mechanisms",\n'
                  '    visibility = ["//visibility:public"],\n'
                  '    deps = ["//talOS/rtms"],\n)\n'},
                 "//talOS/mechanisms:mechanisms lists the privileged "
                 "//talOS/rtms in deps"),
                ("public by the package default",
                 {"talOS/geometry/BUILD.bazel":
                  'package(default_visibility = ["//visibility:public"])\n'
                  'cc_library(name = "pipeline", deps = [":inner"])\n'
                  'cc_library(\n    name = "inner",\n'
                  '    visibility = ["//visibility:private"],\n'
                  '    deps = ["//talOS/ipc"],\n)\n'},
                 "//talOS/geometry:pipeline -> //talOS/geometry:inner -> "
                 "//talOS/ipc:ipc"),
                ("visible to one robot package",
                 {"talOS/teleop/BUILD":
                  'cc_library(\n    name = "deadband",\n'
                  '    visibility = ["//bench/arm:__pkg__"],\n'
                  '    deps = ["//talOS/teleop:teleop"],\n)\n'
                  'cc_library(name = "teleop")\n'},
                 "//talOS/teleop:deadband lists the privileged "
                 "//talOS/teleop:teleop in deps")):
            with self.subTest(name):
                failures, out = run_public_library_deps(extra=builds)
                self.assertGreaterEqual(failures, 1, out)
                self.assertIn(said, out)

    # REQ-SAFE-27: what robot code cannot depend on, or takes no header
    # from, is no start: a library visible only inside the framework, a
    # testonly one (only tests reach it), a privileged target itself (its
    # visibility is the Bazel check's) and a binary. Each would fail if it
    # were a start: its deps hold //talOS/rtms.
    def test_what_robot_code_takes_no_headers_from_is_not_walked(self):
        rtms = '    deps = ["//talOS/rtms"],\n)\n'
        for name, build in (
                ("private", 'cc_library(\n    name = "a",\n' + rtms),
                ("framework only",
                 'cc_library(\n    name = "a",\n    visibility = [\n'
                 '        ":__pkg__",\n        "//controller_processor/rio:'
                 '__pkg__",\n        "//studio:__subpackages__",\n'
                 '        "//talOS:__subpackages__",\n'
                 '        "//tools:__pkg__",\n    ],\n' + rtms),
                ("testonly",
                 'cc_library(\n    name = "a",\n    testonly = True,\n'
                 '    visibility = ["//visibility:public"],\n' + rtms),
                ("a privileged target",
                 'cc_library(\n    name = "registry",\n'
                 '    visibility = ["//bench:__pkg__"],\n' + rtms),
                ("a binary",
                 'cc_binary(\n    name = "a",\n'
                 '    visibility = ["//visibility:public"],\n' + rtms)):
            with self.subTest(name):
                failures, out = run_public_library_deps(
                    extra={"talOS/introspection/BUILD": build})
                self.assertEqual(failures, 0, out)
        failures, out = run_public_library_deps(
            extra={"talOS/introspection/BUILD":
                   'cc_library(\n    name = "a",\n'
                   '    visibility = ["//tools:__subpackages__"],\n' + rtms})
        self.assertEqual(failures, 1, out)
        self.assertIn("//talOS/introspection:a lists the privileged", out)

    # REQ-SAFE-27: the message macros are read as what they expand to:
    # flatbuffer_cc_library hands on its deps, and talos_messages its deps
    # plus the labels its definition adds, read from contract.bzl's body,
    # under its own default visibility (public), not the package's.
    def test_message_macros_are_read_as_their_expansion(self):
        contract = (
            'def talos_messages(name, srcs, deps = [],\n'
            '                   visibility = ["//visibility:public"]):\n'
            '    if not srcs:\n'
            '        cc_library(name = name, deps = list(deps),\n'
            '                   visibility = visibility)\n'
            '        return\n'
            '    fbs_name = name + "_fbs"\n'
            '    flatbuffer_cc_library(name = fbs_name, srcs = srcs)\n'
            '    cc_library(\n'
            '        name = name,\n'
            '        deps = [":" + fbs_name, '
            'str(Label("//talOS/schema:descriptor"))] + list(deps),\n'
            '        visibility = visibility,\n'
            '    )\n')
        messages = ('load("//talOS/build:contract.bzl", "talos_messages")\n'
                    'package(default_visibility = ["//visibility:private"])\n'
                    'talos_messages(name = "control", srcs = ["c.fbs"]{})\n')
        schema = ('cc_library(name = "descriptor", '
                  'visibility = ["//visibility:public"]{})\n')
        flatbuffers = ('load("@flatbuffers//:build_defs.bzl", '
                       '"flatbuffer_cc_library")\n'
                       'flatbuffer_cc_library(name = "schema", srcs = '
                       '["t.fbs"], visibility = ["//visibility:public"]{})\n')

        def run(msgs="", desc="", flat="", bzl=contract):
            return run_public_library_deps(extra={
                "talOS/build/contract.bzl": bzl,
                "talOS/build/BUILD": "",
                "talOS/msgs/BUILD": messages.format(msgs),
                "talOS/schema/BUILD": (REACHED_BUILDS["talOS/schema/BUILD"] +
                                       schema.format(desc)),
                "talOS/telemetry/BUILD": flatbuffers.format(flat)})

        failures, out = run()
        self.assertEqual(failures, 0, out)
        for name, kwargs, said in (
                ("talos_messages deps", {"msgs": ', deps = ["//talOS/rtms"]'},
                 "//talOS/msgs:control lists the privileged //talOS/rtms"),
                ("a label the macro adds",
                 {"desc": ', deps = ["//talOS/ipc"]'},
                 "//talOS/msgs:control -> //talOS/schema:descriptor -> "
                 "//talOS/ipc:ipc"),
                ("the macro adds a privileged label",
                 {"bzl": contract.replace(
                     '] + list(deps)', ', str(Label("//talOS/memory:'
                     'shared_memory"))] + list(deps)')},
                 "//talOS/msgs:control lists the privileged "
                 "//talOS/memory:shared_memory"),
                ("a target the macro makes",
                 {"flat": ', deps = ["//talOS/msgs:control_fbs"]',
                  "msgs": ', deps = ["//talOS/rtms"]'},
                 "//talOS/rtms"),
                ("flatbuffer_cc_library deps",
                 {"flat": ', deps = [":inner"])\ncc_library(name = '
                          '"inner", deps = ["//talOS/rtms"]'},
                 "//talOS/telemetry:schema -> //talOS/telemetry:inner -> "
                 "//talOS/rtms:rtms"),
                ("a macro body it cannot read",
                 {"bzl": contract.replace("list(deps)", "[d for d in deps]")},
                 "is not the caller's deps, a target it makes or a label "
                 "constant"),
                ("no definition", {"bzl": "def other():\n    pass\n"},
                 "0 definitions of talos_messages")):
            with self.subTest(name):
                failures, out = run(**kwargs)
                self.assertGreaterEqual(failures, 1, out)
                self.assertIn(said, out)

    # REQ-SAFE-27: talOS/build's bundle, graph test and analysis test kinds
    # make no library (RULE_SOURCES says what each makes), so they pass and
    # are not walked even when public with privileged deps; a new kind
    # loaded beside them in the same package still fails closed.
    def test_build_rule_kinds_that_make_no_library_pass(self):
        load = ('load("//talOS/build:contract.bzl", "talos_bundle", '
                '"talos_graph_test")\n'
                'load("//talOS/build:config_source_test.bzl", '
                '"config_source_test", "config_source_tree")\n'
                'load("//talOS/build:hosted_framework_test.bzl", '
                '"hosted_framework_test")\n'
                'load("//talOS/build:link_refusal_test.bzl", '
                '"link_refusal_test")\n'
                'load("//talOS/build:mujoco.bzl", '
                '"talos_mujoco_gateway")\n')
        public = ('    visibility = ["//visibility:public"],\n'
                  '    deps = ["//talOS/rtms"],\n)\n')
        for kind in ("talos_bundle", "talos_graph_test",
                     "config_source_test", "config_source_tree",
                     "hosted_framework_test", "link_refusal_test",
                     "talos_mujoco_gateway"):
            with self.subTest(kind):
                failures, out = run_public_library_deps(extra={
                    "talOS/build/testdata/config_source/BUILD":
                        load + f'{kind}(\n    name = "a",\n' + public})
                self.assertEqual(failures, 0, out)
        failures, out = run_public_library_deps(extra={
            "talOS/build/testdata/config_source/BUILD":
                load.replace('"talos_graph_test")',
                             '"talos_graph_test", "talos_new_rule")') +
                'talos_bundle(name = "a")\ntalos_new_rule(name = "b")\n'})
        self.assertEqual(failures, 1, out)
        self.assertIn("`talos_new_rule` loaded from //talOS/build:"
                      "contract.bzl, which the check does not know", out)

    # REQ-SAFE-27: a talOS rule the check cannot classify fails closed even
    # when private: a macro it does not know may make a public library, and
    # a computed name or visibility hides whether robot code may depend on
    # it. node and devices must be among the starts.
    def test_a_rule_the_check_cannot_classify_fails_closed(self):
        for name, build, said in (
                ("unknown macro",
                 'load("//talOS/build:x.bzl", "my_library")\n'
                 'my_library(name = "a")\n', "`my_library` loaded from"),
                ("a known kind loaded from elsewhere",
                 'load("//talOS/build:x.bzl", "cc_binary")\n'
                 'cc_binary(name = "a")\n', "`cc_binary` loaded from"),
                ("computed visibility",
                 'cc_library(name = "a", visibility = VIS)\n',
                 "visibility is not a list of string constants"),
                ("kwargs", 'cc_library(name = "a", **ARGS)\n',
                 "visibility is not a list of string constants"),
                ("computed package default",
                 'package(default_visibility = VIS)\n'
                 'cc_library(name = "a")\n',
                 "visibility is not a list of string constants"),
                ("computed name",
                 '[cc_library(name = n) for n in ["a"]]\n',
                 "whose name is not a string constant")):
            with self.subTest(name):
                failures, out = run_public_library_deps(
                    extra={"talOS/process/BUILD": build})
                self.assertGreaterEqual(failures, 1, out)
                self.assertIn(said, out)
                self.assertIn("fail closed", out)
        failures, out = run_public_library_deps(
            devices_build=DEVICES_BUILD.replace(
                '    visibility = ["//visibility:public"],\n', ''))
        self.assertEqual(failures, 1, out)
        self.assertIn("//talOS/devices:devices is not among the libraries",
                      out)

    # REQ-SAFE-27 (RULES.md 2): ways to hand robot code a privileged
    # target's headers. A `deps` edge (an alias, a header-less re-export),
    # and a file label with no `deps` edge at all: a filegroup, an exported
    # file or a genrule's copy in a public library's hdrs or textual_hdrs,
    # an exported file robot code may name, a public library of the
    # privileged package declaring the header, a glob there.
    def test_bypasses_of_the_deps_walk_fail(self):
        rtms = ('cc_library(\n    name = "rtms",\n    hdrs = ["rtms.h"],\n'
                '    visibility = ["//talOS:__subpackages__"],\n)\n')
        talos = '    visibility = ["//talOS:__subpackages__"],\n)\n'
        public = '    visibility = ["//visibility:public"],\n)\n'
        for name, rtms_extra, process, said in (
                ("public alias", "",
                 'alias(\n    name = "a",\n    actual = "//talOS/rtms",\n' +
                 public, "//talOS/process:a lists the privileged "
                 "//talOS/rtms in actual"),
                ("header-less re-export", "",
                 'cc_library(\n    name = "a",\n    hdrs = [],\n'
                 '    deps = ["//talOS/rtms:rtms"],\n' + public,
                 "//talOS/process:a lists the privileged //talOS/rtms:rtms "
                 "in deps"),
                ("filegroup in hdrs",
                 'filegroup(\n    name = "headers",\n    srcs = ["rtms.h"],\n'
                 + talos,
                 'cc_library(\n    name = "a",\n'
                 '    hdrs = ["//talOS/rtms:headers"],\n' + public,
                 "//talOS/process:a hands robot code //talOS/rtms:rtms.h, a "
                 "file of the privileged //talOS/rtms:rtms, through "
                 "//talOS/rtms:headers's srcs"),
                ("exported file in textual_hdrs",
                 'exports_files(\n    ["rtms.h"],\n' + talos,
                 'cc_library(\n    name = "a",\n'
                 '    textual_hdrs = ["//talOS/rtms:rtms.h"],\n' + public,
                 "through //talOS/process:a's textual_hdrs"),
                ("genrule copy in a select's branch",
                 'genrule(\n    name = "copy",\n    srcs = ["rtms.h"],\n'
                 '    outs = ["copy.h"],\n    cmd = "cp $< $@",\n' + talos,
                 'cc_library(\n    name = "a",\n'
                 '    hdrs = select({"//c:a": ["//talOS/rtms:copy.h"], '
                 '"//conditions:default": []}),\n' + public,
                 "a file of the privileged //talOS/rtms:rtms, through "
                 "//talOS/rtms:copy.h's srcs"),
                ("exported to robot code", 'exports_files(["rtms.h"])\n', "",
                 "exports_files hands robot code //talOS/rtms:rtms.h, a file "
                 "of the privileged //talOS/rtms:rtms"),
                ("public library of the privileged package",
                 'cc_library(\n    name = "view",\n    hdrs = ["rtms.h"],\n'
                 '    implementation_deps = [":rtms"],\n' + public, "",
                 "//talOS/rtms:view hands robot code //talOS/rtms:rtms.h"),
                ("glob in the privileged package",
                 'cc_library(\n    name = "view",\n'
                 '    hdrs = glob(["*.h"]),\n' + public, "",
                 "glob() the package of a privileged target")):
            with self.subTest(name):
                failures, out = run_public_library_deps(extra={
                    "talOS/rtms/BUILD": rtms + rtms_extra,
                    "talOS/process/BUILD": process})
                self.assertGreaterEqual(failures, 1, out)
                self.assertIn(said, out)

    # REQ-SAFE-27: a header a privileged target shares with a library of
    # its package that declares it (as //talOS/hardware:codecs re-lists
    # :config's config.h) is that library's, while the two are joined by
    # a dependency and the source scan lets robot code include its path.
    def test_a_header_shared_with_its_declaring_library_passes(self):
        hardware = (
            'cc_library(\n    name = "codecs",\n'
            '    hdrs = ["config.h"],\n'
            '    deps = [":config"],\n'
            '    visibility = ["//talOS:__subpackages__"],\n)\n'
            'cc_library(\n    name = "config",\n    hdrs = ["config.h"],\n'
            '    visibility = ["//visibility:public"],\n)\n')
        failures, out = run_public_library_deps(
            extra={"talOS/hardware/BUILD": hardware})
        self.assertEqual(failures, 0, out)
        failures, out = run_public_library_deps(extra={
            "talOS/hardware/BUILD": hardware.replace(
                '    deps = [":config"],\n', '')})
        self.assertEqual(failures, 1, out)
        self.assertIn("a file of the privileged "
                      "//talOS/hardware:codecs", out)


def _canonical_standalone_label(label, talos_aliases=("@talos", "@@talos+")):
    """Normalizes main-workspace (`//`, `@@//`, `@@_main//`) and external
    talOS labels (`@talos//`, `@@talos+//`, custom aliases) to a canonical
    pair `(repo, rest)` where `repo` is `""` for main workspace, `"talos"`
    for the external talos module, or the raw repo prefix."""
    for prefix in ("@@_main//", "@_main//", "@@//", "@//", "//"):
        if label.startswith(prefix):
            return ("", label[len(prefix):])
    for alias in talos_aliases:
        prefix = alias + "//"
        if label.startswith(prefix):
            return ("talos", label[len(prefix):])
    if label.startswith("@") and "//" in label:
        repo, _, rest = label.partition("//")
        return (repo, rest)
    return ("", label)


def _standalone_matches(label, pattern, talos_aliases=("@talos", "@@talos+")):
    l_repo, l_rest = _canonical_standalone_label(label, talos_aliases)
    p_repo, p_rest = _canonical_standalone_label(
        check_layers._format_pattern(pattern), talos_aliases)
    if l_repo != p_repo:
        return False
    l_pkg = l_rest.split(":", 1)[0]
    if p_rest == "...":
        return True
    if p_rest.endswith(":*"):
        return l_pkg == p_rest[:-2]
    if ":" in p_rest:
        return l_rest == p_rest
    root = p_rest.removesuffix("/...")
    return l_pkg == root or l_pkg.startswith(root + "/")


class FakeStandaloneBazel:
    """Evaluates standalone robot-repo Bazel queries over a fixture graph,
    normalizing `@talos//...` and Bzlmod canonical `@@talos+//...` labels."""

    def __init__(self, graph, kinds=None, testonly=None,
                 talos_repo="@talos", talos_aliases=None):
        self.graph = graph
        self.kinds = kinds or {}
        self.testonly = frozenset(testonly or ())
        self.talos_repo = talos_repo
        self.talos_aliases = tuple(
            talos_aliases if talos_aliases is not None
            else (talos_repo, "@talos", "@@talos+", "@@talos+0.1.0"))

    def talos_repo_prefix(self):
        return self.talos_repo

    def members(self, target_set):
        result = set()
        for label, (generator, _) in self.graph.items():
            if not any(_standalone_matches(label, p, self.talos_aliases)
                       for p in target_set.include):
                continue
            if any(_standalone_matches(label, p, self.talos_aliases)
                   for p in target_set.exclude):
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
            pkg = check_layers._workspace_package(label)
            if pkg is not None and generator in check_layers.NODE_GENERATORS:
                samples.setdefault(pkg, label)
        return samples

    def direct(self, frm, to):
        sources = self.members(frm)
        targets = self.members(to)
        target_by_canon = {
            _canonical_standalone_label(t, self.talos_aliases): t
            for t in targets
        }
        source_canon = {
            _canonical_standalone_label(s, self.talos_aliases)
            for s in sources
        }
        found = set()
        for s in sources:
            for dep in self.graph[s][1]:
                canon = _canonical_standalone_label(dep, self.talos_aliases)
                if canon in source_canon:
                    continue
                if canon in target_by_canon:
                    found.add(dep)
        return sorted(found)


STANDALONE_GRAPH = {
    "@talos//talOS/node:node": (None, []),
    "@talos//talOS/node:access": (None, []),
    "@talos//talOS/devices:devices": (None, ["@talos//talOS/node:node"]),
    "@talos//talOS/devices:access": (None, []),
    "@talos//talOS/ipc:concepts": (None, []),
    "@talos//talOS/rtms:rtms": (None, []),
    "@@talos+//talOS/events:events": (None, []),
    "@talos//talOS/hardware:hardware": (None, []),
    "@talos//talOS/hardware:sim_messages": (None, []),
    "@talos//talOS/python:talos": (None, []),
    "@talos//talOS/simulation/mujoco:game": (None, []),
    "@talos//talOS/simulation/mujoco:world_rules": (None, []),
    "@talos//talOS/simulation/mujoco:gateway_runner": (None, []),
    "@talos//talOS/simulation/mujoco:plant": (None, []),
    "@talos//talOS/simulation/mujoco:plant_testing": (None, []),
    "@talos//talOS/simulation/mujoco:sim_gateway": (None, []),
    "//main_processor/drivetrain:messages": ("talos_messages", []),
    "//main_processor/drivetrain:swerve": (
        None, ["@talos//talOS/devices:devices", "@talos//talOS/node:node"]),
    "//main_processor/drivetrain:drivetrain": (
        None, ["//main_processor/drivetrain:messages",
               "//main_processor/drivetrain:swerve",
               "@talos//talOS/devices:devices", "@talos//talOS/node:node"]),
    "//main_processor/drivetrain:node": (
        "talos_cc_node",
        ["//main_processor/drivetrain:drivetrain", "@talos//talOS/node:node"]),
    "//main_processor/drivetrain:node_test": (
        None, ["//main_processor/drivetrain:drivetrain"]),
    "//main_processor/shooter:messages": ("talos_messages", []),
    "//main_processor/shooter:shooter": (
        None, ["//main_processor/shooter:messages",
               "@talos//talOS/devices:devices", "@talos//talOS/node:node"]),
    "//main_processor/shooter:libshooter.so": (
        "talos_cc_shared_node",
        ["//main_processor/shooter:shooter", "@talos//talOS/node:node"]),
    "//main_processor/shooter:node": (
        "talos_cc_node",
        ["//main_processor/shooter:shooter", "@talos//talOS/node:node"]),
    "//main_processor/intake:messages": ("talos_messages", []),
    "//main_processor/intake:node": (
        "talos_py_node",
        ["//main_processor/intake:messages",
         "//main_processor/shooter:messages",
         "@talos//talOS/python:talos"]),
    "//main_processor/integration:closed_loop_test": (
        None, ["//main_processor/drivetrain:drivetrain",
               "//main_processor/shooter:shooter"]),
    "//main_processor/simulation/field_plugin:rules": (
        None, ["@talos//talOS/hardware:sim_messages",
               "@talos//talOS/simulation/mujoco:game"]),
    "//main_processor/simulation/field_plugin:rules_test": (
        None, ["//main_processor/simulation/field_plugin:rules",
               "@talos//talOS/simulation/mujoco:plant_testing"]),
    "//main_processor/simulation/field_plugin:sim_gateway": (
        "talos_mujoco_gateway",
        ["//main_processor/simulation/field_plugin:rules",
         "@talos//talOS/simulation/mujoco:gateway_runner"]),
    "//main_processor:robot_bundle": (
        None, ["//main_processor/drivetrain:node",
               "//main_processor/shooter:node",
               "//main_processor/intake:node"]),
    "//:sim": (
        None, ["//main_processor/drivetrain:node",
               "@talos//talOS/simulation/mujoco:sim_gateway"]),
}

STANDALONE_KINDS = {
    "@talos//talOS/simulation/mujoco:sim_gateway": "cc_binary",
    "//main_processor/drivetrain:node": "talos_node",
    "//main_processor/drivetrain:node_test": "cc_test",
    "//main_processor/shooter:libshooter.so": "cc_shared_library",
    "//main_processor/shooter:node": "talos_node",
    "//main_processor/intake:node": "talos_node",
    "//main_processor/integration:closed_loop_test": "cc_test",
    "//main_processor/simulation/field_plugin:rules_test": "cc_test",
    "//main_processor/simulation/field_plugin:sim_gateway": "cc_binary",
    "//main_processor:robot_bundle": "talos_bundle",
    "//:sim": "talos_sim",
}

STANDALONE_TESTONLY = frozenset({
    "@talos//talOS/simulation/mujoco:plant_testing",
    "//main_processor/drivetrain:node_test",
    "//main_processor/integration:closed_loop_test",
    "//main_processor/simulation/field_plugin:rules_test",
})

STANDALONE_PLUGINS = frozenset({"main_processor/simulation/field_plugin"})


def _standalone_with_edge(frm, to, generator=None, kind=None):
    graph = {k: (g, list(d)) for k, (g, d) in STANDALONE_GRAPH.items()}
    graph.setdefault(to, (generator, []))
    graph.setdefault(frm, (None, []))[1].append(to)
    kinds = dict(STANDALONE_KINDS)
    if kind is not None:
        kinds[frm] = kind
    return graph, kinds


def _run_standalone(graph, kinds=None, testonly=None,
                    plugins=STANDALONE_PLUGINS, talos_repo="@talos"):
    out = io.StringIO()
    backend = FakeStandaloneBazel(
        graph,
        kinds=STANDALONE_KINDS if kinds is None else kinds,
        testonly=STANDALONE_TESTONLY if testonly is None else testonly,
        talos_repo=talos_repo,
    )
    return (check_layers.run_standalone(
        backend, out=out, mujoco_plugin_packages=plugins), out.getvalue())


class StandaloneBazelLayersTest(unittest.TestCase):
    # REQ-CONTRACT-16, REQ-SAFE-27: clean standalone robot repos pass for
    # main_processor/, root-package-only (wrist_repo), and custom talos
    # repo_name layouts, including verified standalone MuJoCo plugin packages.
    def test_clean_standalone_repos_pass(self):
        failures, out = _run_standalone(STANDALONE_GRAPH)
        self.assertEqual(failures, 0, out)
        self.assertIn("standalone layer checks passed", out)
        self.assertIn("3 node package(s)", out)

        # Custom Bzlmod repo_name for talos (`bazel_dep(..., repo_name = ...)`),
        # without MuJoCo plugins (discover_standalone_mujoco_plugin_packages
        # requires `@talos//talOS/build:mujoco.bzl`).
        custom_graph = {
            k: v for k, v in STANDALONE_GRAPH.items()
            if not k.startswith("//main_processor/simulation/field_plugin:")
        }
        failures, out = _run_standalone(
            custom_graph, plugins=frozenset(), talos_repo="@custom_talos")
        self.assertEqual(failures, 0, out)
        self.assertIn("@custom_talos", out)
        # Forbidden dep under the aliased repo still fails.
        bad_custom = {k: (g, list(d)) for k, (g, d) in custom_graph.items()}
        bad_custom["@custom_talos//talOS/rtms:rtms"] = (None, [])
        bad_custom["//main_processor/drivetrain:drivetrain"][1].append(
            "@custom_talos//talOS/rtms:rtms")
        failures, out = _run_standalone(
            bad_custom, plugins=frozenset(), talos_repo="@custom_talos")
        self.assertGreaterEqual(failures, 1, out)
        self.assertIn("@custom_talos//talOS/rtms:rtms", out)

        # Single-package standalone mechanism repo at the workspace root (`//:`).
        root_only_graph = {
            "@talos//talOS/node:node": (None, []),
            "@talos//talOS/rtms:rtms": (None, []),
            "@talos//talOS/devices:devices": (None, ["@talos//talOS/node:node"]),
            "//:messages": ("talos_messages", []),
            "//:wrist": (None, ["//:messages", "@talos//talOS/devices:devices",
                                "@talos//talOS/node:node"]),
            "//:node": ("talos_cc_node", ["//:wrist", "@talos//talOS/node:node"]),
            "//:node_test": (None, ["//:wrist"]),
        }
        failures, out = _run_standalone(
            root_only_graph,
            kinds={"//:node": "talos_node", "//:node_test": "cc_test"},
            testonly=frozenset({"//:node_test"}),
            plugins=frozenset(),
        )
        self.assertEqual(failures, 0, out)
        self.assertIn("1 node package(s)", out)

    # REQ-CONTRACT-16: node-to-node cross-dependencies (including from tests)
    # and non-testonly external consumers of node internals fail in standalone
    # mode, while shared messages, exported shared nodes, and testonly
    # integration tests pass.
    def test_node_isolation_and_non_node_consumers(self):
        for frm, to, kind, finding in (
                ("//main_processor/drivetrain:drivetrain",
                 "//main_processor/shooter:shooter", None,
                 "node package main_processor/drivetrain shares only messages"),
                ("//main_processor/drivetrain:node_test",
                 "//main_processor/shooter:shooter", "cc_test",
                 "node package main_processor/drivetrain shares only messages"),
                ("//main_processor/intake:node",
                 "//main_processor/shooter:shooter", "talos_node",
                 "node package main_processor/intake shares only messages"),
                ("//main_processor/simulation:harness",
                 "//main_processor/drivetrain:drivetrain", "cc_library",
                 "only testonly targets outside node packages link a node"),
                ("//:app",
                 "//main_processor/drivetrain:swerve", "cc_binary",
                 "only testonly targets outside node packages link a node"),
        ):
            with self.subTest(frm=frm, to=to):
                graph, kinds = _standalone_with_edge(frm, to, kind=kind)
                failures, out = _run_standalone(graph, kinds=kinds)
                self.assertGreaterEqual(failures, 1, out)
                self.assertIn(finding, out)
                self.assertIn(f"  {to}\n", out)

        # Allowed cross-node edges: talos_messages and talos_cc_shared_node.
        for frm, to in (
                ("//main_processor/drivetrain:drivetrain",
                 "//main_processor/shooter:messages"),
                ("//main_processor/intake:node",
                 "//main_processor/shooter:libshooter.so")):
            with self.subTest(allowed=(frm, to)):
                graph, kinds = _standalone_with_edge(frm, to)
                failures, out = _run_standalone(graph, kinds=kinds)
                self.assertEqual(failures, 0, out)

    # REQ-CONTRACT-16, REQ-SAFE-27: direct dependencies from non-testonly C++
    # libraries, nodes, and aliases on @talos//talOS/... or Bzlmod canonical
    # @@talos+//talOS/... FORBIDDEN_NODE_DEPS fail; outside verified MuJoCo
    # plugin packages no rule (including cc_binary, cc_test, objc_library, and
    # alias) may link @talos//talOS/simulation/mujoco/... confined C++
    # libraries; and verified MuJoCo plugin packages may link only non-testonly
    # MUJOCO_PUBLIC_PLUGIN_TARGETS.
    def test_forbidden_talos_deps_and_canonical_labels_fail(self):
        for frm, to, kind, testonly_extra in (
                ("//main_processor/drivetrain:drivetrain",
                 "@talos//talOS/rtms:rtms", None, ()),
                ("//main_processor/drivetrain:drivetrain",
                 "@@talos+//talOS/events:events", None, ()),
                ("//main_processor/drivetrain:node",
                 "@@talos+//talOS/node:access", None, ()),
                ("//main_processor/shooter:libshooter.so",
                 "@talos//talOS/devices:access", None, ()),
                ("//main_processor/shooter:shooter",
                 "@talos//talOS/hardware:hardware", None, ()),
                # Helper cc_library outside node packages cannot smuggle bypasses.
                ("//main_processor/helper:helper",
                 "@@talos+//talOS/events:events", None, ()),
                # 1-hop alias cannot evade FORBIDDEN_NODE_DEPS (e.g. ipc:concepts
                # or simulation/mujoco:game).
                ("//main_processor/drivetrain:ipc_alias",
                 "@talos//talOS/ipc:concepts", "alias", ()),
                ("//main_processor/helper:mujoco_alias",
                 "@talos//talOS/simulation/mujoco:game", "alias", ()),
                # Outside verified MuJoCo plugin packages, no rule kind
                # (cc_library, cc_binary, cc_test, objc_library, alias) may link
                # even public MuJoCo plugin libraries.
                ("//main_processor/drivetrain:drivetrain",
                 "@talos//talOS/simulation/mujoco:game", None, ()),
                ("//main_processor/simulation:custom_bin",
                 "@talos//talOS/simulation/mujoco:gateway_runner",
                 "cc_binary", ()),
                ("//main_processor/integration:mujoco_leak_test",
                 "@talos//talOS/simulation/mujoco:plant_testing",
                 "cc_test",
                 ("//main_processor/integration:mujoco_leak_test",)),
                ("//main_processor/simulation:objc_leak",
                 "@talos//talOS/simulation/mujoco:world_rules",
                 "objc_library", ()),
                # Inside verified MuJoCo plugin packages, confined MuJoCo
                # internals, testonly plant_testing, and raw transport (including
                # via alias) still fail.
                ("//main_processor/simulation/field_plugin:rules",
                 "@talos//talOS/simulation/mujoco:plant", None, ()),
                ("//main_processor/simulation/field_plugin:rules",
                 "@talos//talOS/simulation/mujoco:plant_testing", None, ()),
                ("//main_processor/simulation/field_plugin:rules",
                 "@talos//talOS/rtms:rtms", None, ()),
                ("//main_processor/simulation/field_plugin:bad_alias",
                 "@talos//talOS/rtms:rtms", "alias", ()),
        ):
            with self.subTest(frm=frm, to=to, kind=kind):
                graph, kinds = _standalone_with_edge(frm, to, kind=kind)
                testonly = STANDALONE_TESTONLY | frozenset(testonly_extra)
                failures, out = _run_standalone(
                    graph, kinds=kinds, testonly=testonly)
                self.assertGreaterEqual(failures, 1, out)
                self.assertIn(f"  {to}\n", out)

        # A testonly target outside node packages may still depend on transport.
        graph, kinds = _standalone_with_edge(
            "//main_processor/integration:closed_loop_test",
            "@talos//talOS/rtms:rtms")
        failures, out = _run_standalone(graph, kinds=kinds)
        self.assertEqual(failures, 0, out)

        # A package claiming to be both a node package and a MuJoCo plugin
        # fails closed and receives no plugin exemption.
        graph, kinds = _standalone_with_edge(
            "//main_processor/drivetrain:drivetrain",
            "@talos//talOS/simulation/mujoco:game")
        failures, out = _run_standalone(
            graph, kinds=kinds,
            plugins=STANDALONE_PLUGINS | frozenset(
                {"main_processor/drivetrain"}))
        self.assertGreaterEqual(failures, 2, out)
        self.assertIn("both a node package and a MuJoCo plugin", out)

    # REQ-CONTRACT-16, REQ-SAFE-27: standalone mode fails closed when node
    # discovery, control queries, repo mapping, or bazel query exit 3 go blind.
    def test_standalone_controls_and_bazel_errors_fail_closed(self):
        class BlindStandalone(FakeStandaloneBazel):
            def __init__(self, blind):
                super().__init__(
                    STANDALONE_GRAPH, STANDALONE_KINDS, STANDALONE_TESTONLY)
                self.blind = blind

            def node_sample_targets(self):
                if self.blind == "no_nodes":
                    return {}
                return super().node_sample_targets()

            def direct(self, frm, to):
                if self.blind == "direct":
                    return []
                return super().direct(frm, to)

            def members(self, target_set):
                if self.blind == "rules_only" and target_set.rules_only:
                    return set()
                if self.blind == "forbidden" and any(
                        "talOS/rtms" in p for p in target_set.include):
                    return set()
                if self.blind == "testonly" and target_set.except_testonly:
                    return set()
                return super().members(target_set)

        for blind, finding in (
                ("no_nodes", "no node packages discovered"),
                ("direct", "control: standalone nodes depend directly"),
                ("rules_only", "no rule target matches"),
                ("forbidden", "no forbidden target matches"),
                ("testonly", "control: standalone nodes depend directly")):
            with self.subTest(blind=blind):
                out = io.StringIO()
                failures = check_layers.run_standalone(
                    BlindStandalone(blind), out=out,
                    mujoco_plugin_packages=STANDALONE_PLUGINS)
                self.assertGreaterEqual(failures, 1, out.getvalue())
                self.assertIn(finding, out.getvalue())
                self.assertIn("fail closed", out.getvalue())

        # render() formats standalone patterns cleanly.
        self.assertEqual(
            check_layers.render(check_layers.Set(("//...",), rules_only=True)),
            "kind(rule, //...)")
        self.assertEqual(
            check_layers.render(check_layers.Set(("//:*",))),
            "//:*")
        self.assertEqual(
            check_layers.render(check_layers.Set(
                ("@talos//talOS/rtms/...", "@@talos+//talOS/events:events"),
                exclude=("@talos//talOS/node:node",))),
            "(@talos//talOS/rtms/... + @@talos+//talOS/events:events) "
            "except (@talos//talOS/node:node)")

        # talos_repo_prefix() mapping cases and fail-closed errors.
        for mapping, expected in (
                ({"talos": "talos+", "robot": ""}, "@talos"),
                ({"my_talos": "talos+0.1.0"}, "@my_talos"),
                ({"talos": "talos~0.1.0"}, "@talos")):
            with self.subTest(mapping=mapping):
                b = check_layers.Bazel(standalone=True)
                proc = subprocess.CompletedProcess(
                    [], 0, stdout=json.dumps(mapping), stderr="")
                with mock.patch.object(
                        check_layers.subprocess, "run", return_value=proc):
                    self.assertEqual(b.talos_repo_prefix(), expected)

        for name, side_effect in (
                ("missing_talos_dep",
                 subprocess.CompletedProcess([], 0, stdout='{"robot": ""}',
                                             stderr="")),
                ("prefix_similar_unrelated_repo",
                 subprocess.CompletedProcess(
                     [], 0, stdout='{"talos_other": "talos_other+"}',
                     stderr="")),
                ("nonzero_exit",
                 subprocess.CompletedProcess([], 1, stdout="",
                                             stderr="mod failed\n")),
                ("invalid_json",
                 subprocess.CompletedProcess([], 0, stdout="not json",
                                             stderr="")),
                ("missing_bazel", FileNotFoundError("bazel"))):
            with self.subTest(error=name):
                b = check_layers.Bazel(standalone=True)
                kwargs = ({"side_effect": side_effect}
                          if isinstance(side_effect, Exception)
                          else {"return_value": side_effect})
                with mock.patch.object(
                        check_layers.subprocess, "run", **kwargs), \
                        mock.patch.object(check_layers.sys, "stderr",
                                          io.StringIO()), \
                        self.assertRaises(RuntimeError):
                    b.talos_repo_prefix()

        # Exit-3 classifier must fail closed on @@talos+//, /external/talos+/,
        # custom protected_repos, and errors inside cwd.
        b = check_layers.Bazel(cwd="/tmp/external/robot", standalone=True)
        b._protected_repos = ("my_talos", "talos+")
        for name, stderr in (
                ("canonical_talos_pkg",
                 "ERROR: error loading package '@@talos+//talOS/node': bad\n"
                 'ERROR: Evaluation of query "x" failed: errors were '
                 "encountered while computing transitive closure\n"),
                ("external_talos_path",
                 "ERROR: /cache/_bazel/external/talos+/talOS/node/BUILD:1:1: "
                 "syntax error\n"
                 'ERROR: Evaluation of query "x" failed: errors were '
                 "encountered while computing transitive closure\n"),
                ("protected_custom_repo_pkg",
                 "ERROR: error loading package '@my_talos//talOS/node': bad\n"
                 'ERROR: Evaluation of query "x" failed: errors were '
                 "encountered while computing transitive closure\n"),
                ("cwd_under_external_dir",
                 "ERROR: /tmp/external/robot/main_processor/arm/BUILD:1:1: "
                 "syntax error\n"
                 'ERROR: Evaluation of query "x" failed: errors were '
                 "encountered while computing transitive closure\n")):
            with self.subTest(exit3_rejected=name):
                proc = subprocess.CompletedProcess(
                    [], 3, stdout="", stderr=stderr)
                with mock.patch.object(
                        check_layers.subprocess, "run", return_value=proc), \
                        mock.patch.object(check_layers.sys, "stderr",
                                          io.StringIO()), \
                        self.assertRaises(RuntimeError):
                    b.query("deps(//..., 1)")

    # REQ-CONTRACT-15, REQ-CONTRACT-16: invoking check_layers.py (and the
    # exported //tools:check_layers binary) on a standalone robot repo WITHOUT
    # --source-only runs BOTH standalone Bazel checks and C++/Python/MuJoCo
    # source scans, and fails closed when bazel is missing or exits nonzero.
    def test_standalone_cli_runs_bazel_and_source_checks_together(self):
        script = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                              "check_layers.py")
        env = {k: v for k, v in os.environ.items()
               if not k.startswith(("GIT_", "RUNFILES_"))
               and k not in ("BUILD_WORKSPACE_DIRECTORY",
                             "BUILD_WORKING_DIRECTORY",
                             "JAVA_RUNFILES", "PYTHON_RUNFILES",
                             "PYTHONPATH", "PYTHONSAFEPATH")}
        env.update(GIT_CONFIG_GLOBAL=os.devnull, GIT_CONFIG_NOSYSTEM="1",
                   GIT_AUTHOR_NAME="t", GIT_AUTHOR_EMAIL="t@example.com",
                   GIT_COMMITTER_NAME="t", GIT_COMMITTER_EMAIL="t@example.com")

        stub_bazel = """#!/usr/bin/env python3
import json, os, sys
mode = os.environ.get("STUB_BAZEL_MODE", "clean")
if mode == "fail":
    sys.stderr.write("stub bazel failed\\n")
    sys.exit(1)
if sys.argv[1:3] == ["mod", "dump_repo_mapping"]:
    print(json.dumps({"": "", "robot": "", "talos": "talos+"}))
    sys.exit(0)
expr = sys.argv[-1]
if expr.startswith('attr(generator_function, "^(talos_cc_node|talos_py_node'):
    print("//main_processor/arm:node")
    print("//main_processor/intake:node")
elif expr == "kind(rule, //...)":
    print("//main_processor/arm:node")
elif "talOS/node:node + @talos//talOS/python:talos" in expr:
    print("@talos//talOS/node:node")
elif expr.startswith("(@talos//talOS/rtms/..."):
    print("@talos//talOS/rtms:rtms")
elif mode == "cross_dep" and "//main_processor/arm:*" in expr and "deps(" in expr:
    print("//main_processor/intake:intake")
sys.exit(0)
"""
        with tempfile.TemporaryDirectory() as tmp:
            stub_bin = os.path.join(tmp, "bin")
            os.makedirs(stub_bin)
            stub_path = os.path.join(stub_bin, "bazel")
            with open(stub_path, "w", encoding="utf-8") as f:
                f.write(stub_bazel)
            os.chmod(stub_path, 0o755)
            stub_env = {**env, "PATH": f"{stub_bin}:{env.get('PATH', '')}"}

            repo = os.path.join(tmp, "robot")
            os.makedirs(os.path.join(repo, "main_processor", "arm"))
            os.makedirs(os.path.join(repo, "main_processor", "intake"))
            subprocess.run(["git", "init", "-q", "--template="], cwd=repo,
                           env=env, check=True)
            with open(os.path.join(repo, "main_processor", "arm", "arm.cc"),
                      "w", encoding="utf-8") as f:
                f.write('#include "talOS/node/node.h"\n')
            with open(os.path.join(repo, "main_processor", "intake",
                                   "intake.py"), "w", encoding="utf-8") as f:
                f.write("import talos\n")
            subprocess.run(["git", "add", "."], cwd=repo, env=env, check=True)

            # Clean standalone run without --source-only passes both Bazel and
            # source/Python/MuJoCo scans.
            proc = subprocess.run(
                [sys.executable, script, "--root", repo],
                cwd=tmp, env=stub_env, capture_output=True, text=True)
            self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
            self.assertIn("standalone layer checks passed", proc.stdout)
            self.assertIn("C++ devices-layer bypass check passed", proc.stdout)
            self.assertIn("Python talos API check passed", proc.stdout)
            self.assertIn("MuJoCo dependency check passed", proc.stdout)

            # Same via exported //tools:check_layers binary with --root . under
            # BUILD_WORKING_DIRECTORY (as `bazel run @talos//tools:check_layers
            # -- --root .`).
            rf = runfiles.Create()
            binary = rf.Rlocation("_main/tools/check_layers")
            self.assertTrue(binary and os.path.exists(binary), binary)
            proc = subprocess.run(
                [binary, "--root", "."],
                cwd=tmp,
                env={**stub_env, "BUILD_WORKING_DIRECTORY": repo},
                capture_output=True, text=True)
            self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
            self.assertIn("standalone layer checks passed", proc.stdout)

            # Bazel violation fails with exit 1 naming the forbidden edge.
            proc = subprocess.run(
                [sys.executable, script, "--root", repo],
                cwd=tmp, env={**stub_env, "STUB_BAZEL_MODE": "cross_dep"},
                capture_output=True, text=True)
            self.assertEqual(proc.returncode, 1, proc.stdout + proc.stderr)
            self.assertIn("//main_processor/intake:intake", proc.stdout)

            # Bazel nonzero exit fails closed with exit 2.
            proc = subprocess.run(
                [sys.executable, script, "--root", repo],
                cwd=tmp, env={**stub_env, "STUB_BAZEL_MODE": "fail"},
                capture_output=True, text=True)
            self.assertEqual(proc.returncode, 2, proc.stdout + proc.stderr)

            # Missing bazel on PATH fails closed with exit 2.
            git_dir = os.path.dirname(shutil.which("git"))
            no_bazel_bin = os.path.join(tmp, "no_bazel_bin")
            os.makedirs(no_bazel_bin)
            os.symlink(os.path.join(git_dir, "git"),
                       os.path.join(no_bazel_bin, "git"))
            proc = subprocess.run(
                [sys.executable, script, "--root", repo],
                cwd=tmp, env={**env, "PATH": no_bazel_bin},
                capture_output=True, text=True)
            self.assertEqual(proc.returncode, 2, proc.stdout + proc.stderr)
            self.assertIn("bazel executable not found", proc.stderr)

            # Clean Bazel + Python C ABI bypass still fails with exit 1
            # (proving standalone source/Python checks still run and load
            # node_api.h in full mode).
            with open(os.path.join(repo, "main_processor", "intake",
                                   "intake.py"), "w", encoding="utf-8") as f:
                f.write('SYM = "talos_node_publish"\n')
            proc = subprocess.run(
                [sys.executable, script, "--root", repo],
                cwd=tmp, env=stub_env, capture_output=True, text=True)
            self.assertEqual(proc.returncode, 1, proc.stdout + proc.stderr)
            self.assertIn("talos_node_publish", proc.stdout)


if __name__ == "__main__":
    unittest.main(testLoader=sharded_test_loader.bazel_test_loader())
