"""Unit tests for tools/check_layers.py Starlark/BUILD bypass checks (no bazel)."""

import io
import subprocess
import sys
import unittest
from unittest import mock

from tools.check_layers_test_support import NODE_BUILD, run_sources
from tools.layers import bazel_checks


class CheckNodeStarlarkBypassesTest(unittest.TestCase):
    NODE_BUILD = NODE_BUILD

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
    def test_starlark_format_bypasses_are_refused(self):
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
        bazel = bazel_checks.Bazel()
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
                with mock.patch.object(subprocess, "run",
                                       return_value=proc), \
                        mock.patch.object(sys, "stderr",
                                          io.StringIO()), \
                        self.assertRaises(RuntimeError):
                    bazel.query("somepath(//talOS/..., //bench/...)")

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
             'INC = []\nINC += ["."]\ncc_library(name = "arm", srcs = ["arm.cc"], includes = INC)\n'),
            ("list_append_includes",
             'INC = []\nINC.append(".")\ncc_library(name = "arm", srcs = ["arm.cc"], includes = INC)\n'),
            ("reassigned_includes",
             'INC = []\nINC = ["."]\ncc_library(name = "arm", srcs = ["arm.cc"], includes = INC)\n'),
            ("aliased_append_includes",
             'INC = []\nALIAS = INC\nALIAS.append(".")\ncc_library(name = "arm", srcs = ["arm.cc"], includes = INC)\n'),
            ("subscript_assign_kwargs",
             'OPTS = {}\nOPTS["includes"] = ["."]\ncc_library(name = "arm", srcs = ["arm.cc"], **OPTS)\n'),
            ("dict_update_kwargs",
             'OPTS = {}\nOPTS.update({"includes": ["."]})\ncc_library(name = "arm", srcs = ["arm.cc"], **OPTS)\n'),
            ("dict_augassign_kwargs",
             'OPTS = {}\nOPTS |= {"includes": ["."]}\ncc_library(name = "arm", srcs = ["arm.cc"], **OPTS)\n'),
            ("bitor_dict_kwargs",
             'cc_library(name = "arm", srcs = ["arm.cc"], **({"copts": []} | {"includes": ["."]}))\n'),
            ("dict_call_kwargs",
             'cc_library(name = "arm", srcs = ["arm.cc"], **dict([("includes", ["."])]))\n'),
            ("dynamic_key_kwargs",
             'K = "in"\nK += "cludes"\nOPTS = {K: ["."]}\ncc_library(name = "arm", srcs = ["arm.cc"], **OPTS)\n'),
        )
        for name, build in bad_builds:
            with self.subTest(bad_build=name):
                failures, out = run_sources({"bench/arm/BUILD": build, "bench/arm/arm.cc": "int ok = 1;\n"})
                self.assertGreaterEqual(failures, 1, f"{name}: {out}")
                self.assertIn("bench/arm/BUILD:", out)

        # Passing an empty list variable to a helper function that can mutate it fails closed.
        failures, out = run_sources({
            "bench/arm/m.bzl": 'def mutate(x):\n    x.append(".")\n',
            "bench/arm/BUILD": (
                'load(":m.bzl", "mutate")\nINC = []\nmutate(INC)\n'
                'cc_library(name = "arm", srcs = ["arm.cc"], includes = INC)\n'
            ),
            "bench/arm/arm.cc": "int ok = 1;\n",
        })
        self.assertGreaterEqual(failures, 1, out)
        self.assertIn("bench/arm/BUILD:", out)

        # Unmodified .bzl macro **kwargs pass-through (including kwargs.pop)
        # stays allowed, while callers passing includes / dynamic **kwargs fail.
        legit_macro = (
            'def robot_lib(name, srcs, **kwargs):\n'
            '    linkopts = kwargs.pop("linkopts", [])\n'
            '    native.cc_library(name = name, srcs = srcs, linkopts = linkopts, **kwargs)\n'
        )
        failures, out = run_sources({
            "bench/arm/macros.bzl": legit_macro,
            "bench/arm/BUILD": 'load(":macros.bzl", "robot_lib")\nrobot_lib(name = "arm", srcs = ["arm.cc"])\n',
            "bench/arm/arm.cc": "int ok = 1;\n",
        })
        self.assertEqual(failures, 0, out)

        for name, build in (
            ("macro_caller_includes",
             'load(":macros.bzl", "robot_lib")\nrobot_lib(name = "arm", srcs = ["arm.cc"], includes = ["."])\n'),
            ("macro_caller_dynamic_kwargs",
             'load(":macros.bzl", "robot_lib")\nrobot_lib(name = "arm", srcs = ["arm.cc"], **dict([("includes", ["."])]))\n'),
        ):
            with self.subTest(bad_caller=name):
                failures, out = run_sources({
                    "bench/arm/macros.bzl": legit_macro,
                    "bench/arm/BUILD": build,
                    "bench/arm/arm.cc": "int ok = 1;\n",
                })
                self.assertGreaterEqual(failures, 1, f"{name}: {out}")
                self.assertIn("bench/arm/BUILD:", out)

        # .bzl macros that mutate kwargs, merge kwargs dynamically, or splat a
        # non-**kwargs parameter must fail.
        bad_macros = (
            ("macro_subscript_assign_kwargs",
             'def robot_lib(name, srcs, **kwargs):\n    kwargs["includes"] = ["."]\n    native.cc_library(name = name, srcs = srcs, **kwargs)\n'),
            ("macro_update_kwargs",
             'def robot_lib(name, srcs, **kwargs):\n    kwargs.update({"includes": ["."]})\n    native.cc_library(name = name, srcs = srcs, **kwargs)\n'),
            ("macro_bitor_kwargs",
             'def robot_lib(name, srcs, **kwargs):\n    native.cc_library(name = name, srcs = srcs, **(kwargs | {"includes": ["."]}))\n'),
            ("macro_non_kwarg_param_splat",
             'def robot_lib(name, srcs, opts):\n    native.cc_library(name = name, srcs = srcs, **opts)\n'),
            ("macro_param_shadows_top_level_empty",
             'INC = []\ndef robot_lib(name, srcs, INC):\n    native.cc_library(name = name, srcs = srcs, includes = INC)\n'),
        )
        for name, macro_src in bad_macros:
            with self.subTest(bad_macro=name):
                failures, out = run_sources({
                    "bench/arm/macros.bzl": macro_src,
                    "bench/arm/BUILD": 'load(":macros.bzl", "robot_lib")\nrobot_lib(name = "arm", srcs = ["arm.cc"])\n',
                    "bench/arm/arm.cc": "int ok = 1;\n",
                })
                self.assertGreaterEqual(failures, 1, f"{name}: {out}")
                self.assertIn("bench/arm/macros.bzl:", out)

    # REQ-SAFE-27, REQ-CONTRACT-16: legitimate wrapper macros and static **OPTS
    # stay allowed while helper-mutated includes/kwargs fail closed.
    def test_starlark_wrapper_macros_and_helper_mutations(self):
        bad_builds = (
            ("helper_includes_kwarg_mutation",
             'INC = []\n'
             'hide(includes = INC)\n'
             'cc_library(name = "arm", srcs = ["arm.cc"], includes = INC)\n'),
            ("helper_splat_opts_mutation",
             'OPTS = {"includes": []}\n'
             'hide(**OPTS)\n'
             'cc_library(name = "arm", srcs = ["arm.cc"], **OPTS)\n'),
            ("getattr_direct_call_includes",
             'INC = []\n'
             'getattr(INC, "append")(".")\n'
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

    # REQ-SAFE-27, REQ-CONTRACT-16: Starlark "".join(VAR), sysroot/iprefix/
    # iframework compiler flags, and MuJoCo internal targets must be refused.
    def test_starlark_join_var_sysroot_copt_and_mujoco_bypasses_are_refused(self):
        cases = (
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


if __name__ == "__main__":
    unittest.main()
