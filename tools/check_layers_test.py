"""Unit tests for tools/check_layers.py Bazel graph and layer-mapping checks."""

import io
import subprocess
import sys
import unittest
from unittest import mock

from tools.check_layers_test_support import (
    FakeBazel,
    GRAPH,
    KINDS,
    VISIBILITY,
    matches,
    run,
    with_edge,
)
from tools.layers import bazel_checks, policy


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
                ("//talOS/geometry:geometry", "//frc/trajectory:trajectory"),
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
                ("direct", "control: non-testonly frc/trajectory depends directly on talOS/geometry"),
                ("direct", "control: non-testonly frc/trajectory depends directly on talOS/dynamics"),
                ("testonly", "except attr(testonly, 1,"),
                ("public", "public-visibility query does not report"),
                ("visible", "visibility query does not see")):
            with self.subTest(blind=blind):
                out = io.StringIO()
                failures = bazel_checks.run(Blind(blind), out)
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
        self.assertEqual(policy.ALLOWLIST, {})
        # Making any restricted target //visibility:public fails.
        for target in (policy.RESTRICTED_INTERNAL_TARGETS +
                       policy.RESTRICTED_WIRE_TARGETS):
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
                ("//talOS/hardware:codecs", "//bench/main_processor/motor:__pkg__"),
                ("//talOS/hardware:endpoint", "//bench/main_processor/swerve_module:__pkg__"),
                ("//talOS/hardware:sim_backend", "//bench/main_processor/swerve_module:__pkg__"),
                ("//talOS/hardware:sim_physics", "//bench/main_processor/swerve_module:__pkg__"),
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
                ("//studio/bridge:json_format", "//talOS/hardware:endpoint"),
                ("//studio/bridge:json_format", "//talOS/hardware:hardware"),
                ("//studio/bridge:json_format", "//talOS/hardware:sim_backend"),
                ("//studio/bridge:json_format", "//talOS/hardware:sim_physics"),
                ("//studio/bridge:json_format", "//talOS/memory:shared_memory"),
                ("//studio/bridge:json_format", "//talOS/bridge:node_lib"),
                ("//studio/bridge:json_format", "//talOS/node:node"),
                ("//studio/bridge:json_format", "//talOS/devices:devices"),
                # Linking live :system or :hardware back into review fails via
                # transitive shared_memory / hardware:hardware / protocol:protocol.
                ("//studio/review:review", "//studio/bridge:system"),
                ("//studio/review:review", "//talOS/hardware:endpoint"),
                ("//studio/review:review", "//talOS/hardware:hardware"),
                ("//studio/review:review", "//talOS/hardware:sim_physics"),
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
                ("//studio/auto:auto_builder", "//talOS/hardware:endpoint"),
                ("//studio/auto:auto_builder", "//talOS/hardware:hardware"),
                ("//studio/auto:auto_builder", "//talOS/hardware:sim_physics"),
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
        bazel = bazel_checks.Bazel()
        for name, stderr in (
                ("external_path_errors", external_only_stderr),
                ("external_at_package_error", external_pkg_stderr)):
            with self.subTest(allowed=name):
                proc = subprocess.CompletedProcess(
                    [], 3, stdout="//a:b\n", stderr=stderr)
                with mock.patch.object(subprocess, "run",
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
                with mock.patch.object(subprocess, "run",
                                       return_value=proc), \
                        mock.patch.object(sys, "stderr",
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
                             for root in policy.NODE_ROOTS)
                         and val[0] in policy.NODE_GENERATORS)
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
        bazel = bazel_checks.Bazel()
        with mock.patch.object(
                bazel, "query", return_value=["//talOS/node:access"]) as q:
            bazel.public_targets(("talOS/node:access",))
            expr = q.call_args.args[0]
            self.assertIn("//:__subpackages__", expr)
            self.assertIs(q.call_args.kwargs.get("allow_external_exit_3"), False)

        # //talOS/hardware:codecs is restricted as a wire target and forbidden
        # as a node dep; :endpoint, :sim_backend, and :sim_physics are
        # restricted internal targets and forbidden as node deps.
        self.assertIn("talOS/hardware:codecs",
                      policy.RESTRICTED_WIRE_TARGETS)
        self.assertIn("talOS/hardware:codecs",
                      policy.FORBIDDEN_NODE_DEPS)
        for target in ("talOS/hardware:endpoint",
                       "talOS/hardware:sim_backend",
                       "talOS/hardware:sim_physics"):
            self.assertIn(target, policy.RESTRICTED_INTERNAL_TARGETS)
            self.assertIn(target, policy.FORBIDDEN_NODE_DEPS)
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
                ("//talOS/geometry:geometry", "//frc/trajectory:trajectory"),
                ("//frc/trajectory:trajectory", "//talOS/node:node"),
                ("//frc/trajectory:trajectory", "//talOS/msgs:geometry"),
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
        for target in sorted(policy.MUJOCO_PUBLIC_PLUGIN_TARGETS):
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
        bazel = bazel_checks.Bazel()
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
        bazel = bazel_checks.Bazel()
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
                with mock.patch.object(subprocess, "run",
                                       return_value=proc), \
                        mock.patch.object(sys, "stderr",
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
                with mock.patch.object(subprocess, "run",
                                       return_value=proc), \
                        mock.patch.object(sys, "stderr",
                                          io.StringIO()), \
                        self.assertRaises(RuntimeError):
                    fn()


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
            policy.run_layer_mapping_checks(base_files, out=out),
            0, out.getvalue())

        for name, extra in (
                ("unmapped_talos_pkg", "talOS/mystery/BUILD"),
                ("unmapped_talos_pkg_bazel", "talOS/mystery/BUILD.bazel"),
                ("unmapped_talos_root_build", "talOS/BUILD"),
                ("unmapped_outside_root", "robot_2026/arm/BUILD"),
                ("unmapped_outside_root_bazel", "robot_2026/BUILD.bazel")):
            with self.subTest(name=name):
                out = io.StringIO()
                failures = policy.run_layer_mapping_checks(
                    base_files + [extra], out=out)
                self.assertGreaterEqual(failures, 1, f"{name}: {out.getvalue()}")
                self.assertIn(extra, out.getvalue())

        # Standalone robot repository without a talOS/ tree allows root packages.
        standalone = ["BUILD.bazel", "arm/BUILD", "intake/BUILD.bazel"]
        out = io.StringIO()
        self.assertEqual(
            policy.run_layer_mapping_checks(standalone, out=out),
            0, out.getvalue())


if __name__ == "__main__":
    unittest.main()
