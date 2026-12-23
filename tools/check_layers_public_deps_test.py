"""Unit tests for tools/check_layers.py MuJoCo label and public-deps checks."""

import io
import unittest

from tools.layers import mujoco, public_deps


def run_mujoco(file_map):
    out = io.StringIO()
    failures = mujoco.run_mujoco_checks(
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
    failures = public_deps.run_public_library_deps_checks(
        sorted(builds) + ["talOS/node/node.h"], builds.__getitem__, out=out)
    return failures, out.getvalue()


class PublicLibraryDepsTest(unittest.TestCase):
    # REQ-SAFE-27 (layer isolation): the privileged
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

    # REQ-SAFE-27: a `deps` edge hands on every header its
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

    # REQ-SAFE-27: every talOS library robot code may depend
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
                 '    visibility = ["//visibility:public"],\n' + rtms),
                ("a public alias to a binary and config_setting",
                 'config_setting(\n    name = "c",\n'
                 '    constraint_values = [],\n)\n'
                 'cc_binary(\n    name = "a",\n'
                 '    visibility = ["//visibility:public"],\n' + rtms +
                 'alias(\n    name = "a_alias",\n    actual = ":a",\n'
                 '    visibility = ["//visibility:public"],\n)\n')):
            with self.subTest(name):
                failures, out = run_public_library_deps(
                    extra={"talOS/introspection/BUILD": build})
                self.assertEqual(failures, 0, out)
        # A cc_library depending on an alias to a cc_binary must still fail
        # closed even after the public alias itself was walked first.
        failures, out = run_public_library_deps(
            extra={"talOS/introspection/BUILD":
                   'cc_binary(\n    name = "bin",\n'
                   '    visibility = ["//visibility:public"],\n' + rtms +
                   'alias(\n    name = "a_alias",\n    actual = ":bin",\n'
                   '    visibility = ["//visibility:public"],\n)\n'
                   'cc_library(\n    name = "z_lib",\n'
                   '    deps = [":a_alias"],\n'
                   '    visibility = ["//visibility:public"],\n)\n'})
        self.assertEqual(failures, 1, out)
        self.assertIn("//talOS/introspection:bin is a cc_binary", out)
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

    # REQ-SAFE-27: ways to hand robot code a privileged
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


if __name__ == "__main__":
    unittest.main()
