"""Unit tests for tools/check_layers.py standalone robot-repo Bazel checks."""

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

from tools.layers import bazel_checks, policy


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
        bazel_checks._format_pattern(pattern), talos_aliases)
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
            pkg = bazel_checks._workspace_package(label)
            if pkg is not None and generator in policy.NODE_GENERATORS:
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
    return (bazel_checks.run_standalone(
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
                failures = bazel_checks.run_standalone(
                    BlindStandalone(blind), out=out,
                    mujoco_plugin_packages=STANDALONE_PLUGINS)
                self.assertGreaterEqual(failures, 1, out.getvalue())
                self.assertIn(finding, out.getvalue())
                self.assertIn("fail closed", out.getvalue())

        # render() formats standalone patterns cleanly.
        self.assertEqual(
            bazel_checks.render(policy.Set(("//...",), rules_only=True)),
            "kind(rule, //...)")
        self.assertEqual(
            bazel_checks.render(policy.Set(("//:*",))),
            "//:*")
        self.assertEqual(
            bazel_checks.render(policy.Set(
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
                b = bazel_checks.Bazel(standalone=True)
                proc = subprocess.CompletedProcess(
                    [], 0, stdout=json.dumps(mapping), stderr="")
                with mock.patch.object(
                        subprocess, "run", return_value=proc):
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
                b = bazel_checks.Bazel(standalone=True)
                kwargs = ({"side_effect": side_effect}
                          if isinstance(side_effect, Exception)
                          else {"return_value": side_effect})
                with mock.patch.object(
                        subprocess, "run", **kwargs), \
                        mock.patch.object(sys, "stderr",
                                          io.StringIO()), \
                        self.assertRaises(RuntimeError):
                    b.talos_repo_prefix()

        # Exit-3 classifier must fail closed on @@talos+//, /external/talos+/,
        # custom protected_repos, and errors inside cwd.
        b = bazel_checks.Bazel(cwd="/tmp/external/robot", standalone=True)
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
                        subprocess, "run", return_value=proc), \
                        mock.patch.object(sys, "stderr",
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
    unittest.main()
