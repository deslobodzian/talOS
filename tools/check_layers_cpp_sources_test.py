"""Unit tests for tools/check_layers.py C++ node source scanning (no bazel)."""

import io
import os
import subprocess
import tempfile
import unittest
from unittest import mock

from tools.check_layers_test_support import NODE_BUILD, run_sources
from tools.layers import cpp_scan, mujoco, policy


class CheckNodeSourcesTest(unittest.TestCase):
    NODE_BUILD = NODE_BUILD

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
        failures = cpp_scan.run_source_checks(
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
        failures = cpp_scan.run_source_checks(
            ["bench/arm/BUILD", "bench/arm/blob.txt"],
            non_utf8_read,
            exempt_cli_files={},
            out=out,
        )
        self.assertEqual(failures, 1, out.getvalue())
        self.assertIn("fail closed", out.getvalue())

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
    def test_binary_media_assets_skipped_and_includes_refused(self):
        media_assets = (
            "docs/media/full_match_sim.mp4",
            "docs/media/clip.webm",
            "docs/media/robot.glb",
        )

        def read_with_binary_media(path):
            if path in media_assets:
                raise UnicodeDecodeError("utf-8", b"\xe8", 0, 1, "invalid")
            if path == "bench/arm/BUILD":
                return self.NODE_BUILD
            if path == "bench/arm/arm.cc":
                return "int ok = 1;\n"
            raise KeyError(path)

        out = io.StringIO()
        failures = cpp_scan.run_source_checks(
            sorted(["bench/arm/BUILD", "bench/arm/arm.cc", *media_assets]),
            read_with_binary_media,
            exempt_cli_files={},
            out=out,
        )
        self.assertEqual(failures, 0, out.getvalue())

        for name, body in (
            ("mp4_quotes", '#include "docs/media/full_match_sim.mp4"\n'),
            ("mp4_uppercase", '#include "DOCS/MEDIA/FULL_MATCH_SIM.MP4"\n'),
            ("webm_quotes", '#include "docs/media/clip.webm"\n'),
            ("glb_angles", "#include <docs/media/robot.glb>\n"),
        ):
            with self.subTest(name=name):
                files = {
                    "bench/arm/BUILD": self.NODE_BUILD,
                    "bench/arm/arm.cc": body,
                }
                failures, out_str = run_sources(files)
                self.assertGreaterEqual(failures, 1, f"{name}: {out_str}")
                self.assertIn("bench/arm/arm.cc:1:", out_str)
                self.assertIn("non-C++ filename", out_str)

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
            text = policy.read_source_file(src)
            self.assertFalse(text.startswith("\ufeff"))
            violations = cpp_scan.scan_cpp_text("bench/arm/arm.cc", text)
            self.assertTrue(
                any(v.kind == "forbidden-include" and v.line == 1
                    for v in violations),
                violations)

    # REQ-SAFE-27, REQ-CONTRACT-16: multiline block comments before #include,
    # bare CR line terminators, spliced header paths, and mujoco/hardware
    # headers must be caught.
    def test_multiline_comment_cr_splice_and_mujoco_include_bypasses(self):
        cases = (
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
                failures = cpp_scan.run_source_checks(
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
            self.assertTrue(policy._has_symlink_component(file_link))
            with self.assertRaises(OSError):
                policy.read_source_file(file_link)

            real_dir = os.path.join(root, "real_dir")
            os.mkdir(real_dir)
            nested = os.path.join(real_dir, "arm.cc")
            with open(nested, "w", encoding="utf-8") as f:
                f.write("int ok = 1;\n")
            dir_link = os.path.join(root, "dir_link")
            os.symlink(real_dir, dir_link)
            nested_via_link = os.path.join(dir_link, "arm.cc")
            self.assertTrue(
                policy._has_symlink_component(
                    nested_via_link, root=root))
            old_cwd = os.getcwd()
            try:
                os.chdir(root)
                self.assertTrue(
                    policy._has_symlink_component("dir_link/arm.cc"))
                with self.assertRaises(OSError):
                    policy.read_source_file("dir_link/arm.cc")
            finally:
                os.chdir(old_cwd)

        # Symlinked Starlark / MODULE.bazel file fails closed in MuJoCo checks.
        for link_path in ("bench/arm/BUILD", "MODULE.bazel"):
            with self.subTest(mujoco_symlink=link_path):
                out = io.StringIO()
                failures = mujoco.run_mujoco_checks(
                    [link_path],
                    lambda p: 'cc_library(name = "ok")\n',
                    out=out,
                    is_symlink=lambda p: p == link_path,
                )
                self.assertGreaterEqual(failures, 1, out.getvalue())
                self.assertIn("symlink", out.getvalue().lower())

        # Empty git ls-files result fails closed.
        empty_proc = subprocess.CompletedProcess([], 0, stdout="", stderr="")
        with mock.patch.object(subprocess, "run",
                               return_value=empty_proc), \
                self.assertRaises(RuntimeError):
            policy.tracked_files()

    # REQ-SAFE-42, REQ-SAFE-41 (AGENTS.md#hard-boundaries)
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
                self.assertTrue(policy._is_test_or_fixture_path(path))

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
                self.assertFalse(policy._is_test_or_fixture_path(path))

    # REQ-SAFE-42, REQ-SAFE-41 (AGENTS.md#hard-boundaries)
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
        # inspect TargetEnvelope, while REQ-SAFE-27 internal bans still hold.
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
            cli_files, exempt_cli_files=policy.NON_NODE_CLI_FILES)
        self.assertEqual(failures, 0, out)

        out_default = io.StringIO()
        default_failures = cpp_scan.run_source_checks(
            sorted(cli_files), cli_files.__getitem__, out=out_default)
        self.assertEqual(default_failures, 0, out_default.getvalue())

        self.assertEqual(
            [v for v in cpp_scan.scan_cpp_text(
                cli_path, cli_files[cli_path])
             if v.kind != "forbidden-include"],
            [])

        standalone_failures, standalone_out = run_sources(cli_files)
        self.assertGreaterEqual(standalone_failures, 1, standalone_out)
        self.assertIn("TargetEnvelope", standalone_out)


if __name__ == "__main__":
    unittest.main()
