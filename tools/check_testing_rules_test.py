"""Unit tests for tools/check_testing_rules.py (docs/TESTING.md §6.7, §8.2)."""

import os
import subprocess
import sys
import tempfile
import unittest

from tools.testing_rules import build_rules, common, pid_names, pid_ports, tautologies


VALID_SIM_CHECK = """
import os

def preserve_failure_artifacts(log, sessions):
    return os.environ.get("TEST_UNDECLARED_OUTPUTS_DIR")

def check():
    return preserve_failure_artifacts("a", "b")
"""

VALID_PERF_CC = """
#include <gtest/gtest.h>
#include "talOS/process/host_qualification.h"

TEST(SamplePerf, FastEnough) {
  talos::process::StallMeter meter;
  const auto stall = meter.Stop();
  if (stall > 1000) {
    ::testing::Test::RecordProperty("host_unqualified", "true");
    FAIL() << "[HOST_UNQUALIFIED] stalled";
  }
}
"""


def run_check(file_map):
    files = list(file_map.keys())
    return build_rules.check(files, lambda p: file_map[p])


def run_pid_ports(file_map):
    return pid_ports.check_pid_ports(list(file_map), lambda p: file_map[p], {})


class PerfHostQualificationTest(unittest.TestCase):
    def test_compliant_cpp_perf_target_passes(self):
        problems, stats = run_check({
            "talOS/build/sim_check.py": VALID_SIM_CHECK,
            "bench/BUILD": """
cc_test(
    name = "sample_perf_test",
    srcs = ["sample_perf_test.cc"],
    tags = [
        "exclusive",
        "perf",
    ],
    deps = [
        "//talOS/process:host_qualification",
        "@googletest//:gtest_main",
    ],
)
""",
            "bench/sample_perf_test.cc": VALID_PERF_CC,
        })
        self.assertEqual(problems, [])
        self.assertEqual(stats["perf"], 1)

    def test_perf_target_inside_talos_process_accepts_relative_dep(self):
        problems, stats = run_check({
            "talOS/build/sim_check.py": VALID_SIM_CHECK,
            "talOS/process/BUILD": """
cc_test(
    name = "stall_perf_test",
    srcs = ["stall_perf_test.cc"],
    tags = ["exclusive", "perf"],
    deps = [":host_qualification"],
)
""",
            "talOS/process/stall_perf_test.cc": VALID_PERF_CC,
        })
        self.assertEqual(problems, [])
        self.assertEqual(stats["perf"], 1)

    def test_perf_target_missing_host_qualification_dep_fails(self):
        problems, _ = run_check({
            "talOS/build/sim_check.py": VALID_SIM_CHECK,
            "pkg/BUILD": """
cc_test(
    name = "missing_dep_perf_test",
    srcs = ["missing_dep_perf_test.cc"],
    tags = [
        "exclusive",
        "perf",
    ],
    deps = ["@googletest//:gtest_main"],
)
""",
            "pkg/missing_dep_perf_test.cc": VALID_PERF_CC,
        })
        self.assertEqual(len(problems), 1, problems)
        self.assertIn("//talOS/process:host_qualification", problems[0])
        self.assertIn("//pkg:missing_dep_perf_test", problems[0])

    def test_perf_target_select_dep_only_in_one_branch_fails_closed(self):
        problems, _ = run_check({
            "talOS/build/sim_check.py": VALID_SIM_CHECK,
            "pkg/BUILD": """
cc_test(
    name = "partial_select_perf_test",
    srcs = ["partial_select_perf_test.cc"],
    tags = ["perf"],
    deps = select({
        "@platforms//os:macos": ["//talOS/process:host_qualification"],
        "//conditions:default": [],
    }),
)
""",
            "pkg/partial_select_perf_test.cc": VALID_PERF_CC,
        })
        self.assertEqual(len(problems), 1, problems)
        self.assertIn("//talOS/process:host_qualification", problems[0])

    def test_perf_target_select_dep_in_every_branch_or_concat_passes(self):
        problems, stats = run_check({
            "talOS/build/sim_check.py": VALID_SIM_CHECK,
            "pkg/BUILD": """
cc_test(
    name = "all_branch_select_perf_test",
    srcs = ["a_perf_test.cc"],
    tags = ["perf"],
    deps = select({
        "@platforms//os:macos": ["//talOS/process:host_qualification", ":mac"],
        "//conditions:default": ["//talOS/process:host_qualification"],
    }),
)
cc_test(
    name = "concat_select_perf_test",
    srcs = ["a_perf_test.cc"],
    tags = ["perf"],
    deps = ["//talOS/process:host_qualification"] + select({
        "@platforms//os:macos": [":mac"],
        "//conditions:default": [],
    }),
)
""",
            "pkg/a_perf_test.cc": VALID_PERF_CC,
        })
        self.assertEqual(problems, [])
        self.assertEqual(stats["perf"], 2)

    def test_perf_tag_hidden_in_select_or_variable_still_checked(self):
        problems, stats = run_check({
            "talOS/build/sim_check.py": VALID_SIM_CHECK,
            "pkg/BUILD": """
EXTRA = ["per" + "f"]
cc_test(
    name = "select_tag_perf_test",
    srcs = ["bad_perf_test.cc"],
    tags = select({
        "@platforms//os:linux": EXTRA,
        "//conditions:default": [],
    }),
    deps = [],
)
""",
            "pkg/bad_perf_test.cc": "int main() { return 0; }\n",
        })
        self.assertEqual(stats["perf"], 1)
        self.assertTrue(any("host_qualification" in p for p in problems), problems)
        self.assertTrue(any("StallMeter" in p for p in problems), problems)
        self.assertTrue(any("[HOST_UNQUALIFIED]" in p for p in problems), problems)

    def test_perf_comments_and_strings_cannot_spoof_stall_meter_or_marker(self):
        problems, _ = run_check({
            "talOS/build/sim_check.py": VALID_SIM_CHECK,
            "pkg/BUILD": """
cc_test(
    name = "spoof_perf_test",
    srcs = ["spoof_perf_test.cc"],
    tags = ["perf"],
    deps = ["//talOS/process:host_qualification"],
)
""",
            "pkg/spoof_perf_test.cc": """
// StallMeter [HOST_UNQUALIFIED] "host_unqualified"
/* StallMeter [HOST_UNQUALIFIED] "host_unqualified" */
const char* s = "StallMeter";
int main() { return 0; }
""",
        })
        self.assertTrue(any("StallMeter" in p for p in problems), problems)
        self.assertTrue(any("[HOST_UNQUALIFIED]" in p for p in problems), problems)
        self.assertTrue(any('"host_unqualified"' in p for p in problems), problems)

    def test_non_perf_targets_not_flagged(self):
        problems, stats = run_check({
            "talOS/build/sim_check.py": VALID_SIM_CHECK,
            "pkg/BUILD": """
TAGS = {"agent_test": ["integration"]}
cc_test(
    name = "unit_test",
    srcs = ["unit_test.cc"],
    deps = ["@googletest//:gtest_main"],
)
cc_test(
    name = "heavy_test",
    srcs = ["heavy_test.cc"],
    tags = ["heavy"],
    deps = ["@googletest//:gtest_main"],
)
js_test(
    name = "agent_test",
    tags = TAGS.get("agent_test", []),
)
""",
            "pkg/unit_test.cc": "int main() {}\n",
            "pkg/heavy_test.cc": "int main() {}\n",
        })
        self.assertEqual(problems, [])
        self.assertEqual(stats, {"perf": 0, "e2e": 0})


class E2eArtifactPreservationTest(unittest.TestCase):
    def test_direct_undeclared_outputs_and_sim_check_delegation_pass(self):
        problems, stats = run_check({
            "talOS/build/sim_check.py": VALID_SIM_CHECK,
            "pkg/BUILD": """
load("//talOS/build:contract.bzl", my_sim = "talos_sim_test")

py_test(
    name = "direct_e2e_test",
    srcs = ["direct_e2e_test.py"],
    tags = ["e2e", "exclusive"],
)

py_test(
    name = "delegated_e2e_test",
    srcs = ["delegated_e2e_test.py", "//talOS/build:sim_check.py"],
    tags = ["e2e"],
)

my_sim(
    name = "smoke_test",
    sim = ":sim",
)
""",
            "pkg/direct_e2e_test.py": (
                'import os\n'
                'OUT = os.environ.get("TEST_UNDECLARED_OUTPUTS_DIR")\n'
            ),
            "pkg/delegated_e2e_test.py": (
                'from talOS.build import sim_check\n'
                'sim_check.preserve_failure_artifacts("a", "b")\n'
            ),
        })
        self.assertEqual(problems, [])
        self.assertEqual(stats["e2e"], 3)

    def test_e2e_importing_sim_check_without_calling_preserve_fails(self):
        # Guards against the false-pass where sim_check.py is in srcs only for
        # udp_ports()/Launch()/wait_ready() without preserving artifacts.
        problems, _ = run_check({
            "talOS/build/sim_check.py": VALID_SIM_CHECK,
            "pkg/BUILD": """
py_test(
    name = "leaky_e2e_test",
    srcs = ["leaky_e2e_test.py", "//talOS/build:sim_check.py"],
    tags = ["e2e"],
)
""",
            "pkg/leaky_e2e_test.py": (
                'from talOS.build import sim_check\n'
                'sim_check.udp_ports()\n'
            ),
        })
        self.assertEqual(len(problems), 1, problems)
        self.assertIn("//pkg:leaky_e2e_test", problems[0])
        self.assertIn("TEST_UNDECLARED_OUTPUTS_DIR", problems[0])

    def test_e2e_docstring_or_comment_cannot_spoof_undeclared_outputs(self):
        problems, _ = run_check({
            "talOS/build/sim_check.py": VALID_SIM_CHECK,
            "pkg/BUILD": """
py_test(
    name = "docstring_spoof_e2e_test",
    srcs = ["spoof.py"],
    tags = ["e2e"],
)
""",
            "pkg/spoof.py": (
                '"""TODO: preserve under TEST_UNDECLARED_OUTPUTS_DIR."""\n'
                '# TEST_UNDECLARED_OUTPUTS_DIR\n'
                'def test_something():\n'
                '    """TEST_UNDECLARED_OUTPUTS_DIR"""\n'
                '    pass\n'
            ),
        })
        self.assertEqual(len(problems), 1, problems)
        self.assertIn("//pkg:docstring_spoof_e2e_test", problems[0])

    def test_removing_undeclared_outputs_from_sim_check_fails_sim_tests(self):
        problems, _ = run_check({
            "talOS/build/sim_check.py": (
                'def preserve_failure_artifacts(a, b):\n    return None\n'
            ),
            "pkg/BUILD": """
load("//talOS/build:contract.bzl", "talos_sim_test")
talos_sim_test(name = "smoke_test", sim = ":sim")
py_test(
    name = "delegated_e2e_test",
    srcs = ["delegated_e2e_test.py", "//talOS/build:sim_check.py"],
    tags = ["e2e"],
)
""",
            "pkg/delegated_e2e_test.py": (
                'from talOS.build import sim_check\n'
                'sim_check.preserve_failure_artifacts("a", "b")\n'
            ),
        })
        self.assertEqual(len(problems), 2, problems)
        self.assertTrue(all("sim_check.py" in p for p in problems), problems)

    def test_perf_tag_added_via_aug_assign_caught(self):
        problems, stats = run_check({
            "talOS/build/sim_check.py": VALID_SIM_CHECK,
            "pkg/BUILD": """
LANE_TAGS = ["exclusive"]
LANE_TAGS += ["perf"]
cc_test(
    name = "aug_perf_test",
    srcs = ["bad_perf_test.cc"],
    tags = LANE_TAGS,
    deps = [],
)
""",
            "pkg/bad_perf_test.cc": "int main() { return 0; }\n",
        })
        self.assertEqual(stats["perf"], 1)
        self.assertTrue(any("host_qualification" in p for p in problems), problems)
        self.assertTrue(any("StallMeter" in p for p in problems), problems)
        self.assertTrue(any("[HOST_UNQUALIFIED]" in p for p in problems), problems)

    def test_perf_tag_cleared_after_call_still_checked_in_statement_order(self):
        problems, stats = run_check({
            "talOS/build/sim_check.py": VALID_SIM_CHECK,
            "pkg/BUILD": """
LANE_TAGS = ["perf"]
cc_test(
    name = "rebound_after_perf_test",
    srcs = ["bad_perf_test.cc"],
    tags = LANE_TAGS,
    deps = [],
)
LANE_TAGS = []
""",
            "pkg/bad_perf_test.cc": "int main() { return 0; }\n",
        })
        self.assertEqual(stats["perf"], 1)
        self.assertTrue(any("host_qualification" in p for p in problems), problems)
        self.assertTrue(any("StallMeter" in p for p in problems), problems)
        self.assertTrue(any("[HOST_UNQUALIFIED]" in p for p in problems), problems)

    def test_aug_assign_with_non_literal_rhs_fails_closed(self):
        problems, _ = run_check({
            "talOS/build/sim_check.py": VALID_SIM_CHECK,
            "pkg/BUILD": """
LANE_TAGS = ["exclusive"]
LANE_TAGS += compute_tags()
cc_test(
    name = "dyn_aug_test",
    srcs = ["a.cc"],
    tags = LANE_TAGS,
    deps = [],
)
""",
            "pkg/a.cc": "int main() { return 0; }\n",
        })
        self.assertEqual(len(problems), 1, problems)
        self.assertIn("statically resolvable", problems[0])

    def test_cpp14_digit_separators_do_not_corrupt_strip_cpp(self):
        # Digit separator before StallMeter must not start a fake char literal.
        code_with_sep = "if (dt > 1'000) { StallMeter m; }\n"
        stripped_code = common.strip_cpp(code_with_sep, strip_strings=True)
        self.assertIn("StallMeter", stripped_code)

        # Digit separator before // comment must still strip the comment.
        commented = 'return 1\'000; // [HOST_UNQUALIFIED] "host_unqualified"\n'
        no_comments = common.strip_cpp(commented, strip_strings=False)
        self.assertNotIn("[HOST_UNQUALIFIED]", no_comments)
        self.assertNotIn('"host_unqualified"', no_comments)

        # End-to-end: valid perf test with 1'000 before StallMeter passes, while
        # a test hiding [HOST_UNQUALIFIED] in a // comment after 1'000 fails.
        ok_problems, _ = run_check({
            "talOS/build/sim_check.py": VALID_SIM_CHECK,
            "pkg/BUILD": """
cc_test(
    name = "digit_sep_ok_perf_test",
    srcs = ["ok.cc"],
    tags = ["perf"],
    deps = ["//talOS/process:host_qualification"],
)
""",
            "pkg/ok.cc": (
                "void f(int dt) {\n"
                "  if (dt > 1'000) { StallMeter m; }\n"
                '  RecordProperty("host_unqualified", "true");\n'
                '  FAIL() << "[HOST_UNQUALIFIED]";\n'
                "}\n"
            ),
        })
        self.assertEqual(ok_problems, [])

        bad_problems, _ = run_check({
            "talOS/build/sim_check.py": VALID_SIM_CHECK,
            "pkg/BUILD": """
cc_test(
    name = "digit_sep_spoof_perf_test",
    srcs = ["spoof.cc"],
    tags = ["perf"],
    deps = ["//talOS/process:host_qualification"],
)
""",
            "pkg/spoof.cc": (
                "int f() {\n"
                "  StallMeter m;\n"
                '  return 1\'000; // [HOST_UNQUALIFIED] "host_unqualified"\n'
                "}\n"
            ),
        })
        self.assertEqual(len(bad_problems), 1, bad_problems)
        self.assertIn("[HOST_UNQUALIFIED]", bad_problems[0])
        self.assertIn('"host_unqualified"', bad_problems[0])

    def test_fail_closed_on_build_syntax_error_and_dynamic_tags(self):
        problems, _ = run_check({
            "talOS/build/sim_check.py": VALID_SIM_CHECK,
            "bad/BUILD": "cc_test(name = 'x',\n",
            "dyn/BUILD": """
py_test(
    name = "opaque_tags_test",
    srcs = ["opaque.py"],
    tags = compute_tags(),
)
""",
            "dyn/opaque.py": "pass\n",
        })
        self.assertEqual(len(problems), 2, problems)
        self.assertTrue(any("cannot parse BUILD file" in p for p in problems))
        self.assertTrue(any("statically resolvable" in p for p in problems))

    def test_aliased_test_rules_and_sim_test_tags_fail_closed(self):
        problems, stats = run_check({
            "talOS/build/sim_check.py": VALID_SIM_CHECK,
            "pkg/BUILD": """
load("@rules_python//python:defs.bzl", py_suite = "py_test")
load("//custom:defs.bzl", custom_runner = "my_custom_test")
load("//talOS/build:contract.bzl", "talos_sim_test")

_cc = cc_test

py_suite(
    name = "aliased_py_dyn",
    srcs = ["a.py"],
    tags = compute_tags(),
)

custom_runner(
    name = "aliased_custom_dyn",
    srcs = ["a.py"],
    tags = compute_tags(),
)

_cc(
    name = "var_alias_cc_dyn",
    srcs = ["a.cc"],
    tags = compute_tags(),
)

talos_sim_test(
    name = "sim_with_perf",
    sim = ":sim",
    tags = ["perf"],
)

talos_sim_test(
    name = "sim_with_dyn_tags",
    sim = ":sim",
    tags = compute_tags(),
)

talos_sim_test(
    name = "sim_with_explicit_e2e",
    sim = ":sim",
    tags = ["e2e"],
)
""",
            "pkg/a.py": "pass\n",
            "pkg/a.cc": "int main() { return 0; }\n",
        })
        self.assertEqual(stats["perf"], 1)
        self.assertEqual(stats["e2e"], 3)
        self.assertEqual(len(problems), 5, problems)
        self.assertTrue(
            any("//pkg:aliased_py_dyn" in p and "statically resolvable" in p
                for p in problems),
            problems,
        )
        self.assertTrue(
            any("//pkg:aliased_custom_dyn" in p and "statically resolvable" in p
                for p in problems),
            problems,
        )
        self.assertTrue(
            any("//pkg:var_alias_cc_dyn" in p and "statically resolvable" in p
                for p in problems),
            problems,
        )
        self.assertTrue(
            any("//pkg:sim_with_perf" in p and "[HOST_UNQUALIFIED]" in p
                for p in problems),
            problems,
        )
        self.assertTrue(
            any("//pkg:sim_with_dyn_tags" in p and "statically resolvable" in p
                for p in problems),
            problems,
        )

    def test_non_expr_mutating_calls_and_aliased_containers_fail_closed(self):
        # `_ = TAGS.append("perf")` mutates TAGS inside an Assign statement.
        problems, stats = run_check({
            "talOS/build/sim_check.py": VALID_SIM_CHECK,
            "pkg/BUILD": """
TAGS = []
_ = TAGS.append("perf")
cc_test(
    name = "assign_append_perf_test",
    srcs = ["bad.cc"],
    tags = TAGS,
    deps = [],
)
""",
            "pkg/bad.cc": "int main() { return 0; }\n",
        })
        self.assertEqual(stats["perf"], 1)
        self.assertTrue(any("host_qualification" in p for p in problems), problems)
        self.assertTrue(any("StallMeter" in p for p in problems), problems)
        self.assertTrue(any("[HOST_UNQUALIFIED]" in p for p in problems), problems)

        # Mutating an alias (via method call, subscript assign, or `+=`) or
        # mutating the original while reading through an alias must invalidate
        # the aliased binding and fail closed.
        alias_cases = (
            (
                "alias_append_e2e",
                """
TAGS = []
A = TAGS
A.append("e2e")
py_test(
    name = "alias_append_e2e_test",
    srcs = ["bad.py"],
    tags = TAGS,
)
""",
                "pkg/bad.py",
                "pass\n",
            ),
            (
                "alias_subscript_perf",
                """
TAGS = ["fast"]
A = TAGS
A[0] = "perf"
cc_test(
    name = "alias_sub_perf_test",
    srcs = ["bad.cc"],
    tags = TAGS,
    deps = [],
)
""",
                "pkg/bad.cc",
                "int main() { return 0; }\n",
            ),
            (
                "original_append_read_via_alias",
                """
TAGS = []
A = TAGS
TAGS.append("perf")
cc_test(
    name = "orig_append_alias_read_test",
    srcs = ["bad.cc"],
    tags = A,
    deps = [],
)
""",
                "pkg/bad.cc",
                "int main() { return 0; }\n",
            ),
            (
                "alias_aug_assign_perf",
                """
TAGS = ["fast"]
A = TAGS
A += ["perf"]
cc_test(
    name = "alias_aug_perf_test",
    srcs = ["bad.cc"],
    tags = TAGS,
    deps = [],
)
""",
                "pkg/bad.cc",
                "int main() { return 0; }\n",
            ),
            (
                "contained_item_append_perf",
                """
TAGS = ["fast"]
BOX = [TAGS]
ITEM = BOX[0]
ITEM.append("perf")
cc_test(
    name = "contained_item_append_perf_test",
    srcs = ["bad.cc"],
    tags = TAGS,
    deps = [],
)
""",
                "pkg/bad.cc",
                "int main() { return 0; }\n",
            ),
            (
                "binop_container_subscript_append_perf",
                """
TAGS = ["fast"]
BOX = [TAGS] + []
BOX[0].append("perf")
cc_test(
    name = "binop_container_perf_test",
    srcs = ["bad.cc"],
    tags = TAGS,
    deps = [],
)
""",
                "pkg/bad.cc",
                "int main() { return 0; }\n",
            ),
            (
                "post_insert_dict_subscript_append_perf",
                """
TAGS = ["fast"]
BOX = {}
BOX["k"] = TAGS
BOX["k"].append("perf")
cc_test(
    name = "post_insert_dict_perf_test",
    srcs = ["bad.cc"],
    tags = TAGS,
    deps = [],
)
""",
                "pkg/bad.cc",
                "int main() { return 0; }\n",
            ),
            (
                "post_insert_list_append_then_mutate_perf",
                """
TAGS = ["fast"]
BOX = []
BOX.append(TAGS)
BOX[0].append("perf")
cc_test(
    name = "post_insert_list_perf_test",
    srcs = ["bad.cc"],
    tags = TAGS,
    deps = [],
)
""",
                "pkg/bad.cc",
                "int main() { return 0; }\n",
            ),
            (
                "ifexp_bare_name_alias_append_perf",
                """
TAGS = ["fast"]
ALIAS = TAGS if True else ["fast"]
ALIAS.append("perf")
cc_test(
    name = "ifexp_alias_perf_test",
    srcs = ["bad.cc"],
    tags = TAGS,
    deps = [],
)
""",
                "pkg/bad.cc",
                "int main() { return 0; }\n",
            ),
            (
                "listcomp_and_dict_call_append_perf",
                """
TAGS = ["fast"]
BOX = dict(k = TAGS)
BOX["k"].append("perf")
cc_test(
    name = "dict_call_perf_test",
    srcs = ["bad.cc"],
    tags = TAGS,
    deps = [],
)
""",
                "pkg/bad.cc",
                "int main() { return 0; }\n",
            ),
        )
        for case, build, src_path, src_text in alias_cases:
            with self.subTest(case=case):
                problems, _ = run_check({
                    "talOS/build/sim_check.py": VALID_SIM_CHECK,
                    "pkg/BUILD": build,
                    src_path: src_text,
                })
                self.assertGreaterEqual(len(problems), 1, problems)
                self.assertTrue(
                    any("statically resolvable" in p for p in problems),
                    problems,
                )


class PidPortTest(unittest.TestCase):
    """docs/TESTING.md §6.4: under Bazel's linux-sandbox each test run has
    its own PID namespace (the same small pid in every concurrent run) and
    the host's network namespace, so a port derived from the pid collides."""

    def test_port_from_pid_arithmetic_is_refused(self):
        cases = {
            "studio/tests/browser/drive_test.py":
                ("import os\n\ndef free_ports(count):\n"
                 "    ports, port = [], 20000 + os.getpid() % 10000\n"
                 "    return ports\n", 4),
            "pkg/helper_test.py":
                ("import os\n\nclass T:\n    def test_x(self):\n"
                 "        if True:\n"
                 "            gw_port = 20000 + (os.getpid() % 1000)\n", 6),
            "pkg/function_name_test.py":
                ("from os import getpid\n\ndef free_port():\n"
                 "    return 20000 + getpid() % 1000\n", 4),
            "pkg/link_test.cc":
                ("#include <unistd.h>\n// a comment\nvoid F() {\n"
                 "  const uint16_t port =\n"
                 "      static_cast<uint16_t>(20000 + ::getpid() % 10000);\n"
                 "}\n", 5),
            "pkg/testdata/ports.h":
                ("uint16_t TestPort() {\n"
                 "  return 20000 + getpid() % 1000;\n}\n", 2),
            "pkg/run_test.sh":
                ("#!/bin/sh\nPORT=$((20000 + $$ % 1000))\n", 2),
        }
        for path, (text, line) in cases.items():
            with self.subTest(path=path):
                problems, _ = run_pid_ports({path: text})
                self.assertEqual(len(problems), 1, problems)
                self.assertTrue(
                    problems[0].startswith(f"{path}:{line}: computes a "
                                           "number from the process id"),
                    problems)

    def test_pid_named_files_strings_and_non_tests_pass(self):
        files = {
            # Shared-memory and temp names: namespaced by TEST_TMPDIR.
            "talOS/rtms/test.cc":
                ('std::string P(std::string_view n) {\n'
                 '  return "/rtms_" + std::string{n} + "_" +\n'
                 '         std::to_string(::getpid());\n}\n'
                 'uint16_t port = 5802;\n'),
            "studio/bridge/stop_test.py":
                ('import os\nport = 0\n'
                 'args = [f"/test/telemetry/s{os.getpid()}", str(port)]\n'
                 'os.kill(os.getpid(), 9)\n'),
            # Comments and strings are not code.
            "pkg/comment_test.cc":
                ('// uint16_t port = 20000 + getpid() % 1000;\n'
                 'const char* kPort = "port = 20000 + getpid() % 1000";\n'),
            "pkg/doc_test.py":
                ('"""port = 20000 + os.getpid() % 1000"""\n'
                 '# port = 20000 + os.getpid() % 1000\n'),
            "pkg/comment_test.sh": "# PORT=$((20000 + $$ % 1000))\n",
            # Not a test source.
            "talOS/build/tool.py":
                "import os\nport = 20000 + os.getpid() % 1000\n",
        }
        problems, scanned = run_pid_ports(files)
        self.assertEqual(problems, [])
        self.assertEqual(scanned, 5)

    def test_pid_arithmetic_without_a_port_name_is_refused(self):
        # Each passed the port-name rule: the pid reaches a socket with no
        # identifier saying "port", through an alias, a variable, the
        # parent's or a thread's id, or a shell pid other than `$$`.
        cases = {
            "pkg/bind_test.py":
                ("import os, socket\ns = socket.socket()\n"
                 "s.bind(('127.0.0.1', 20000 + os.getpid() % 1000))\n", 3),
            "pkg/htons_test.cc":
                ("#include <unistd.h>\nvoid Open(sockaddr_in& a) {\n"
                 "  a.sin_family = AF_INET;\n"
                 "  uint16_t n = htons(20000 + getpid() % 1000);\n}\n", 4),
            "pkg/url_test.py":
                ('import os\n'
                 'url = f"127.0.0.1:{20000 + os.getpid() % 1000}"\n', 2),
            "pkg/from_alias_test.py":
                ("from os import getpid as gp\n"
                 "n = 20000 + gp() % 1000\n", 2),
            "pkg/module_alias_test.py":
                ("import os as o\nn = 20000 + o.getpid() % 1000\n", 2),
            "pkg/reference_test.py":
                ("import os\nme = os.getpid\nn = 20000 + me() % 1000\n", 3),
            "pkg/variable_test.py":
                ("import os\npid = os.getpid()\n\ndef f():\n"
                 "    return 20000 + pid % 1000\n", 5),
            "pkg/parent_test.py":
                ("import os\nn = 20000 + os.getppid() % 1000\n", 2),
            "pkg/thread_test.py":
                ("import threading\n"
                 "n = 20000 + threading.get_native_id() % 1000\n", 2),
            "pkg/process_test.py":
                ("import multiprocessing as mp\n"
                 "n = 20000 + mp.current_process().pid % 1000\n", 2),
            "pkg/seed_test.py":
                ("import os, random\n"
                 "n = random.Random(os.getpid()).randrange(20000, 30000)\n",
                 2),
            "pkg/variable_test.cc":
                ("const pid_t pid = ::getpid();\n"
                 "const int n = 20000 + static_cast<int>(pid) % 1000;\n", 2),
            "pkg/syscall_test.cc":
                ("long n = 20000 + syscall(SYS_gettid) % 1000;\n", 1),
            "pkg/shell_test.sh":
                ("#!/bin/sh\nP=$(( 20000 + $$ % 1000 ))\n", 2),
            "pkg/bashpid_test.sh":
                ("#!/bin/bash\nP=$(( 20000 + BASHPID % 1000 ))\n", 2),
            "pkg/shell_variable_test.sh":
                ('#!/bin/sh\nme=$$\nlet "n = 20000 + me % 1000"\n', 3),
        }
        for path, (text, line) in cases.items():
            with self.subTest(path=path):
                problems, _ = run_pid_ports({path: text})
                self.assertEqual(len(problems), 1, problems)
                self.assertTrue(
                    problems[0].startswith(f"{path}:{line}: "), problems)
                self.assertIn("process id", problems[0])

    # Each passed before: a same-file helper returning a pid,
    # the process group or session id (the sandbox's PID namespace repeats
    # them as it does the pid), and the pid read back from /proc/self.
    def test_pid_helpers_groups_and_proc_self_are_refused(self):
        cases = {
            "pkg/def_test.py":
                ("import os\n\ndef pid():\n    return os.getpid()\n\n"
                 "n = 20000 + pid() % 1000\n", 6),
            "pkg/method_test.py":
                ("import os\n\nclass T:\n    def _pid(self):\n"
                 "        return os.getpid()\n\n    def port(self):\n"
                 "        return 20000 + self._pid() % 1000\n", 8),
            "pkg/lambda_test.py":
                ("import os\npid = lambda: os.getpid()\n"
                 "n = 20000 + pid() % 1000\n", 3),
            "pkg/group_test.py":
                ("import os\nn = 20000 + os.getpgrp() % 1000\n", 2),
            "pkg/session_test.py":
                ("import os\nn = 20000 + os.getsid(0) % 1000\n", 2),
            "pkg/readlink_test.py":
                ("import os\nme = int(os.readlink('/proc/self'))\n", 2),
            "pkg/stat_test.py":
                ("from pathlib import Path\n"
                 "me = Path('/proc/self/stat').read_text()\n", 2),
            "pkg/helper_test.cc":
                ("static int Pid() { return getpid(); }\n"
                 "int n = 20000 + Pid() % 1000;\n", 2),
            "pkg/lambda_test.cc":
                ("void F() {\n  auto pid = [] { return ::getpid(); };\n"
                 "  int n = 20000 + pid() % 1000;\n}\n", 3),
            "pkg/group_test.cc":
                ("int n = 20000 + getpgrp() % 1000;\n", 1),
            "pkg/session_test.cc":
                ("int n = 20000 + getsid(0) % 1000;\n", 1),
            "pkg/stat_test.cc":
                ('std::ifstream stat("/proc/self/stat");\n', 1),
        }
        for path, (text, line) in cases.items():
            with self.subTest(path=path):
                problems, _ = run_pid_ports({path: text})
                self.assertEqual(len(problems), 1, problems)
                self.assertTrue(
                    problems[0].startswith(f"{path}:{line}: "), problems)
        # A helper returning the pid as text, and /proc/self's other
        # files, stay allowed.
        problems, _ = run_pid_ports({
            "pkg/text_test.py":
                ("import os\n\ndef tag():\n    return str(os.getpid())\n\n"
                 "name = 'run_' + tag()\n"
                 "fds = os.listdir('/proc/self/fd')\n"),
            "pkg/text_test.cc":
                ('std::string Tag() { return std::to_string(getpid()); }\n'
                 'std::string n = "run_" + Tag();\n'
                 'auto exe = std::filesystem::read_symlink('
                 '"/proc/self/exe");\n'),
        })
        self.assertEqual(problems, [])

    def test_test_helpers_and_other_languages_are_scanned(self):
        # Each was outside the scan: a suffix it did not read, a test name
        # in another case, a helper named for neither test nor testing but
        # a test rule's or testonly library's source.
        line = "20000 + getpid() % 1000;"
        cases = {
            "pkg/ports_test.c": f"int n = {line}\n",
            "pkg/fixture_ports.mm": f"int n = {line}\n",
            "studio/src/bridge.test.ts":
                "const n = 20000 + process.pid % 1000;\n",
            "studio/src/url.test.ts":
                "const url = `127.0.0.1:${process.pid}`;\n",
            "rio/src/main/java/LinkTest.java":
                "long n = 20000 + ProcessHandle.current().pid() % 1000;\n",
            "tools/udp_harness.py":
                "import os\nn = 20000 + os.getpid() % 1000\n",
        }
        for path, text in cases.items():
            with self.subTest(path=path):
                problems, scanned = run_pid_ports({path: text})
                self.assertEqual(scanned, 1)
                self.assertEqual(len(problems), 1, problems)
                self.assertTrue(problems[0].startswith(f"{path}:"), problems)
        build = ('py_test(\n    name = "a_test",\n'
                 '    srcs = ["a_test.py", "ports.py"],\n'
                 '    data = glob(["data/*.sh"]),\n)\n'
                 'cc_library(\n    name = "support",\n'
                 '    testonly = True,\n    hdrs = ["//pkg:support.h"],\n)\n'
                 'cc_library(\n    name = "lib",\n    srcs = ["lib.cc"],\n)\n')
        problems, scanned = run_pid_ports({
            "pkg/BUILD": build,
            "pkg/ports.py": "import os\nn = 20000 + os.getpid() % 1000\n",
            "pkg/support.h": f"int N() {{ return {line} }}\n",
            "pkg/data/run.sh": "P=$(( 20000 + $$ % 1000 ))\n",
            "pkg/lib.cc": f"int n = {line}\n",
        })
        self.assertEqual(scanned, 3)
        self.assertEqual(sorted(p.split(":")[0] for p in problems),
                         ["pkg/data/run.sh", "pkg/ports.py", "pkg/support.h"])

    def test_pid_as_text_or_process_argument_passes(self):
        files = {
            "pkg/names_test.py":
                ('import os\npid = os.getpid()\n'
                 'topic = "/test/telemetry/p" + str(pid)\n'
                 'line = "%d" % os.getpid()\n'
                 'os.kill(os.getpid(), 9)\n'
                 'same = os.getpid() == pid\n'),
            "pkg/names_test.cc":
                ('const auto pid = ::getpid();\n'
                 'std::string p = "/t_" + std::to_string(::getpid()) + "_";\n'
                 'std::cout << ::getpid() << " pid\\n";\n'
                 'kill(pid, SIGTERM);\n'
                 'bool same = getpid() == pid;\n'
                 'void* a = &pid;\n'),
            "pkg/names_test.sh":
                ('#!/bin/sh\necho $$ > "$TEST_TMPDIR/pid"\n'
                 'kill -TERM $$\nlog="run_$$.txt"\n'
                 'n=$((count + 1))\n'),
        }
        problems, _ = run_pid_ports(files)
        self.assertEqual(problems, [])

    def test_exemption_matches_one_line_and_goes_stale(self):
        path = "pkg/owner_test.cc"
        line = "const auto foreign = (::getpid() + 1) << 2;"
        exemptions = {(path, line): "a pid no live process has, not a port"}
        problems, _ = pid_ports.check_pid_ports(
            [path], lambda p: f"{line}\nint n = ::getpid() + 1;\n",
            exemptions)
        self.assertEqual(len(problems), 1, problems)
        self.assertTrue(problems[0].startswith(f"{path}:2: "), problems)
        problems, _ = pid_ports.check_pid_ports(
            [path], lambda p: "int n = 0;\n", exemptions)
        self.assertEqual(len(problems), 1, problems)
        self.assertIn("exemption", problems[0])

    # The exemptions are the linted tree's own file, so a tree
    # that is not talOS (a fixture) neither inherits talOS's entries nor
    # fails them as stale; a tree without the file exempts nothing.
    def test_the_exemptions_are_the_linted_trees_own(self):
        path = "pkg/owner_test.cc"
        line = "const auto foreign = (::getpid() + 1) << 2;"
        entry = f"{path}\t{line}\ta pid no live process has, not a port\n"
        exempted = {path: line + "\n",
                    pid_ports.PID_EXEMPTIONS: "# path, line, reason\n" + entry}
        problems, _ = pid_ports.check_pid_ports(list(exempted),
                                              exempted.__getitem__)
        self.assertEqual(problems, [])
        problems, _ = pid_ports.check_pid_ports([path], {path: line}.get)
        self.assertEqual(len(problems), 1, problems)
        self.assertTrue(problems[0].startswith(f"{path}:1: "), problems)
        stale = {"pkg/other_test.cc": "int n = 0;\n",
                 pid_ports.PID_EXEMPTIONS: entry}
        problems, _ = pid_ports.check_pid_ports(list(stale), stale.__getitem__)
        self.assertEqual(len(problems), 1, problems)
        self.assertIn(f"remove it from {pid_ports.PID_EXEMPTIONS}", problems[0])
        for name, text in (("two fields", f"{path}\t{line}\n"),
                           ("empty reason", f"{path}\t{line}\t \n"),
                           ("duplicate", entry + entry)):
            with self.subTest(name=name):
                files = {path: line + "\n", pid_ports.PID_EXEMPTIONS: text}
                problems, _ = pid_ports.check_pid_ports(list(files),
                                                      files.__getitem__)
                self.assertTrue(problems, name)
                self.assertTrue(problems[0].startswith(
                    f"{pid_ports.PID_EXEMPTIONS}:"), problems)

    def test_unparsable_or_unreadable_test_source_fails_closed(self):
        # A source the lint cannot read proves nothing, whether or not its
        # text names a pid (`getattr(os, "get" + "pid")` names none).
        for name, text in (("mentions", "import os\nport = (os.getpid()\n"),
                           ("hides", 'import os\nf = getattr(os, "get" + '
                                     '"pid")\nn = (f()\n')):
            with self.subTest(name=name):
                problems, _ = run_pid_ports({"pkg/broken_test.py": text})
                self.assertEqual(len(problems), 1, problems)
                self.assertTrue(
                    problems[0].startswith("pkg/broken_test.py:"), problems)
                self.assertIn("cannot parse test source", problems[0])

        def read(path):
            return b"n = 20000 + \xff".decode("utf-8")

        problems, _ = pid_ports.check_pid_ports(["pkg/latin1_test.cc"], read,
                                              {})
        self.assertEqual(len(problems), 1, problems)
        self.assertIn("pkg/latin1_test.cc: cannot read test source",
                      problems[0])


def run_pid_names(file_map):
    return pid_names.check_pid_names(list(file_map), file_map.__getitem__)


class PidNameTest(unittest.TestCase):
    """docs/TESTING.md §6.4: a name built from the pid repeats across
    concurrent sandboxed runs, so one that leaves the run's own TEST_TMPDIR
    (a TALOS_SHM_NAMESPACE, a path in /tmp or /dev/shm) collides."""

    def test_a_pid_named_namespace_or_shared_path_is_refused(self):
        cases = {
            "pkg/env_test.py":
                ('import os\nns = f"run_{os.getpid()}"\n'
                 'os.environ["TALOS_SHM_NAMESPACE"] = ns\n', 3),
            "pkg/env_dict_test.py":
                ('import os\n'
                 'env = dict(os.environ, TALOS_SHM_NAMESPACE=str(os.getpid()))'
                 '\n', 2),
            "pkg/path_test.py":
                ('import os\np = f"/tmp/sock_{os.getpid()}"\n', 2),
            "pkg/shm_test.py":
                ('import os\n'
                 'p = os.path.join("/dev/shm", "x" + str(os.getpid()))\n', 2),
            "pkg/env_test.cc":
                ('void F() {\n'
                 '  const std::string ns = "n_" + std::to_string(getpid());\n'
                 '  ::setenv("TALOS_SHM_NAMESPACE", ns.c_str(), 1);\n}\n', 3),
            "pkg/path_test.cc":
                ('void F() {\n'
                 '  std::string p = "/tmp/s_" + std::to_string(::getpid());\n'
                 '}\n', 2),
            "pkg/env_test.sh":
                ('#!/bin/sh\nexport TALOS_SHM_NAMESPACE="run_$$"\n', 2),
            # A helper of the file that returns the pid.
            "pkg/helper_test.cc":
                ('static int Pid() { return getpid(); }\n'
                 'void F() {\n'
                 '  std::string p = "/tmp/s" + std::to_string(Pid());\n'
                 '}\n', 3),
            # The directory and the pid in variables of their own; the
            # finished name's later uses are not counted again.
            "pkg/split_test.cc":
                ('void F() {\n'
                 '  std::string d = "/tmp/";\n'
                 '  auto p = getpid();\n'
                 '  auto s = std::to_string(p);\n'
                 '  std::string name = d + s;\n'
                 '  Bind(name + ".sock");\n'
                 '}\n', 5),
            "pkg/split_test.py":
                ('import os\nd = "/tmp/"\np = os.getpid()\ns = str(p)\n'
                 'name = d + s\nopen(name + ".sock")\n', 5),
            "pkg/pathlib_test.py":
                ('import os\nfrom pathlib import Path\n'
                 'p = Path("/dev/shm") / str(os.getpid())\n', 3),
            # The namespace variable's name held in a constant.
            "pkg/env_key_test.cc":
                ('constexpr char kNs[] = "TALOS_SHM_NAMESPACE";\n'
                 'void F() {\n'
                 '  ::setenv(kNs, std::to_string(getpid()).c_str(), 1);\n'
                 '}\n', 3),
            "pkg/env_key_test.py":
                ('import os\nNS = "TALOS_SHM_NAMESPACE"\n'
                 'os.environ[NS] = str(os.getpid())\n', 3),
        }
        for path, (text, line) in cases.items():
            with self.subTest(path=path):
                problems = run_pid_names({path: text})
                self.assertEqual(len(problems), 1, problems)
                self.assertTrue(problems[0].startswith(f"{path}:{line}: "),
                                problems)
        # A function that first checks TEST_TMPDIR is unset, a name under
        # TEST_TMPDIR, a namespace from elsewhere, and a pid only logged
        # pass.
        problems = run_pid_names({
            "pkg/guarded_test.cc":
                ('struct Ns {\n  Ns() {\n'
                 '    if (std::getenv("TEST_TMPDIR") == nullptr) {\n'
                 '      const std::string ns = "n_" + '
                 'std::to_string(::getpid());\n'
                 '      ::setenv("TALOS_SHM_NAMESPACE", ns.c_str(), 1);\n'
                 '    }\n  }\n};\n'),
            "pkg/guarded_test.py":
                ('import os\n\ndef isolate():\n'
                 '    if "TEST_TMPDIR" not in os.environ:\n'
                 '        os.environ["TALOS_SHM_NAMESPACE"] = '
                 'f"n{os.getpid()}"\n'),
            "pkg/local_test.py":
                ('import os, uuid\n'
                 'p = os.path.join(os.environ["TEST_TMPDIR"], '
                 'f"s{os.getpid()}")\n'
                 'os.environ["TALOS_SHM_NAMESPACE"] = uuid.uuid4().hex\n'
                 'print(f"/tmp is not used by {os.getpid()}")\n'),
        })
        self.assertEqual(problems, [])

    def test_pid_named_shared_paths_are_refused_unconditionally(self):
        # The rule is refusing with no baseline file; introducing a stale
        # pid_name_baseline.txt cannot suppress a pid-derived shared name.
        path = "pkg/path_test.py"
        files = {
            path: ('import os\na = f"/tmp/a_{os.getpid()}"\n'
                   'b = f"/tmp/b_{os.getpid()}"\n'),
            "tools/pid_name_baseline.txt": f"{path} 2\n",
        }
        problems = run_pid_names(files)
        self.assertEqual(len(problems), 2, problems)
        self.assertTrue(problems[0].startswith(f"{path}:2: "), problems)
        self.assertTrue(problems[1].startswith(f"{path}:3: "), problems)


def sanitizer_build(tags_block, above_rule=""):
    return (f'{above_rule}py_test(\n    name = "x_test",\n'
            f'    srcs = ["x_test.py"],\n{tags_block})\n')


class SanitizerReasonTest(unittest.TestCase):
    """docs/TESTING.md §8.5: a sanitizer opt-out tag gives its reason."""

    # REQ-DEV-46
    def test_an_opt_out_without_its_reason_is_refused(self):
        refused = {
            "no comment": '    tags = ["no_tsan"],\n',
            "in a list": '    tags = [\n        "e2e",\n        "no_asan",\n'
                         '    ],\n',
            # The rule's description is not the opt-out's reason.
            "above the rule": ('    tags = ["no_tsan"],\n',
                               "# Runs the robot in simulation.\n"),
            # A blank line ends the comment block above.
            "blank line": ('    # It forks; see launcher_test.\n\n'
                           '    tags = ["no_tsan"],\n'),
            # Another item's trailing comment is that item's reason.
            "another item's": ('    tags = [\n        "e2e",  # 2 s of real'
                               ' time\n        "no_macos_sanitizer",\n'
                               '    ],\n'),
            "punctuation only": '    tags = ["no_tsan"],  # -\n',
            "a list of its own": 'TAGS = ["no_asan"]\n',
        }
        for name, block in refused.items():
            with self.subTest(name):
                tags, above = block if isinstance(block, tuple) else (block,
                                                                      "")
                problems, seen = build_rules.check_sanitizer_reasons(
                    ["pkg/BUILD"], lambda _: sanitizer_build(tags, above))
                self.assertEqual(seen, 1)
                self.assertEqual(len(problems), 1, problems)
                self.assertIn("pkg/BUILD:", problems[0])
                self.assertIn("gives no reason", problems[0])

    # REQ-DEV-46
    def test_a_reason_on_its_line_or_directly_above_passes(self):
        given = {
            "same line": ('    tags = ["no_tsan"],  # one thread, a '
                          'wall-clock bound\n'),
            "above tags": ('    # A Python node cannot load the sanitizer\n'
                           '    # runtimes through ctypes.\n'
                           '    tags = [\n        "e2e",\n        "no_asan",\n'
                           '        "no_tsan",\n    ],\n'),
            "above the item": ('    tags = [\n        "e2e",\n'
                               '        # Forks under macOS TSan are slow.\n'
                               '        "no_macos_sanitizer",\n    ],\n'),
            "a list of its own": ('# ctypes cannot load the runtimes.\n'
                           'TAGS = ["no_asan"]\n'),
        }
        for name, tags in given.items():
            with self.subTest(name):
                problems, seen = build_rules.check_sanitizer_reasons(
                    ["pkg/BUILD.bazel", "pkg/rules.bzl", "pkg/x_test.py"],
                    lambda p, t=tags: (sanitizer_build(t) if p.endswith(
                        ("BUILD.bazel", ".bzl")) else '"no_asan"\n'))
                self.assertEqual(problems, [])
                self.assertGreaterEqual(seen, 2)

    # REQ-DEV-46
    def test_a_reason_that_says_nothing_is_refused(self):
        # A reason needs five words; the tree's shortest, "~70 resolver
        # starts; single-threaded; see above", has six.
        for name, tags in {
                "two letters": '    tags = ["no_tsan"],  # ok\n',
                "single letters": '    tags = ["no_tsan"],  # a b c d e\n',
                "one word repeated": '    tags = ["no_tsan"],  # x x x x x\n',
                "short words": '    tags = ["no_tsan"],  # it is so to be\n',
                "the same long word": ('    tags = ["no_tsan"],  # slow slow '
                                       'slow slow slow\n'),
                "four words above": ('    # see the test above\n'
                                     '    tags = ["no_asan"],\n'),
        }.items():
            with self.subTest(name):
                problems, seen = build_rules.check_sanitizer_reasons(
                    ["pkg/BUILD"], lambda _, t=tags: sanitizer_build(t))
                self.assertEqual(seen, 1)
                self.assertEqual(len(problems), 1, problems)
                self.assertIn("gives no reason", problems[0])
        # Five words pass, wrapped over lines as one block, and so do the
        # tree's shortest reasons (talOS/launcher/BUILD, tools/BUILD).
        for reason in ('    # Each spawn is two\n    # forks.\n',
                       '    # Each spawn is two fork()s; see launcher_test.\n',
                       '    # ~70 resolver starts; single-threaded; see '
                       'above\n'):
            with self.subTest(reason=reason):
                problems, _ = build_rules.check_sanitizer_reasons(
                    ["pkg/BUILD"], lambda _, r=reason: sanitizer_build(
                        r + '    tags = ["no_asan"],\n'))
                self.assertEqual(problems, [])

    # REQ-DEV-46
    def test_an_opt_out_built_from_parts_is_refused(self):
        reason = "  # one thread and a wall bound\n"
        built = {
            "concatenated": 'tags = ["no_" + "asan"]' + reason,
            "percent": 'tags = ["no_%s" % SAN]' + reason,
            "format": ('def m(san):\n    return ["no_{}".format(san)]' +
                       reason),
            "split thrice": 'tags = ["n" + "o_asa" + "n"]' + reason,
            "a prefix": 'PREFIX = "no_"\n',
            "a suffix": 'SAN = "_tsan"\n',
        }
        for name, text in built.items():
            with self.subTest(name):
                problems, _ = build_rules.check_sanitizer_reasons(
                    ["pkg/rules.bzl"], lambda _, t=text: t)
                self.assertEqual(len(problems), 1, problems)
                self.assertIn("pkg/rules.bzl:", problems[0])
                self.assertIn("builds a sanitizer opt-out tag", problems[0])
        # Other names built from parts are no finding.
        problems, _ = build_rules.check_sanitizer_reasons(
            ["pkg/BUILD"], lambda _: ('NAME = "%s_test" % "x"\n'
                                      'TAGS = ["no" + "-remote"]\n'
                                      'SRCS = "{}.cc".format(NAME) + "s"\n'))
        self.assertEqual(problems, [])

    # REQ-DEV-46
    def test_an_unparsable_build_file_with_an_opt_out_fails_closed(self):
        problems, _ = build_rules.check_sanitizer_reasons(
            ["pkg/BUILD"], lambda _: 'tags = ["no_tsan"\n')
        self.assertEqual(len(problems), 1, problems)
        self.assertIn("cannot parse BUILD file", problems[0])


class TautologyTest(unittest.TestCase):
    """docs/TESTING.md §4: literal tautologies in test assertions cannot fail."""

    def test_cpp_literal_tautologies_are_refused(self):
        cases = {
            "expect_true": ("pkg/a_test.cc", "TEST(A, B) {\n  EXPECT_TRUE(true);\n}\n", 2),
            "assert_true_multiline": (
                "pkg/b_test.cc",
                "TEST(A, B) {\n  ASSERT_TRUE(\n      true);\n}\n",
                2,
            ),
            "expect_false": ("pkg/c_test.cc", "TEST(A, B) {\n  EXPECT_FALSE(false) << \"x\";\n}\n", 2),
            "assert_false": ("pkg/d_test.cc", "TEST(A, B) {\n  ASSERT_FALSE(false);\n}\n", 2),
            "expect_eq_int": ("pkg/e_test.cc", "TEST(A, B) {\n  EXPECT_EQ(0, 0);\n}\n", 2),
            "assert_eq_int": ("pkg/f_test.cc", "TEST(A, B) {\n  ASSERT_EQ(1, 1);\n}\n", 2),
            "expect_eq_bool": ("pkg/g_test.cc", "TEST(A, B) {\n  EXPECT_EQ(true, true);\n}\n", 2),
            "expect_eq_neg_hex_sep": (
                "pkg/h_test.cc",
                "TEST(A, B) {\n  EXPECT_EQ(-1, -1);\n  ASSERT_EQ(0x10u, 0x10u);\n  EXPECT_EQ(1'000, 1'000);\n}\n",
                2,
            ),
            "header_testdata": ("pkg/testdata/helper.h", "inline void H() { EXPECT_EQ(42, 42); }\n", 1),
        }
        for name, (path, text, line) in cases.items():
            with self.subTest(name=name):
                problems = tautologies.check_tautologies([path], lambda _, t=text: t, set())
                expected_count = 3 if name == "expect_eq_neg_hex_sep" else 1
                self.assertEqual(len(problems), expected_count, problems)
                self.assertTrue(
                    problems[0].startswith(f"{path}:{line}: "),
                    problems,
                )

    def test_cpp_build_declared_helper_is_scanned_and_comments_ignored(self):
        files = {
            "pkg/BUILD": 'cc_test(name = "u_test", srcs = ["u_test.cc", "helpers.cc"])\n',
            "pkg/u_test.cc": (
                "// EXPECT_TRUE(true)\n"
                "/* ASSERT_EQ(1, 1) */\n"
                'const char* kCode = "EXPECT_FALSE(false)";\n'
                'const char* kRaw = R"(ASSERT_TRUE(true))";\n'
                "TEST(U, Ok) {\n"
                "  bool ok = true;\n"
                "  bool true_flag = false;\n"
                "  EXPECT_TRUE(ok);\n"
                "  EXPECT_TRUE(true_flag);\n"
                "  EXPECT_TRUE(true && ok);\n"
                "  EXPECT_EQ(1, 1 + 0);\n"
                "  EXPECT_EQ(1, 2);\n"
                "  MY_EXPECT_TRUE(true);\n"
                "}\n"
            ),
            "pkg/helpers.cc": "void Helper() {\n  ASSERT_EQ(7, 7);\n}\n",
            "pkg/lib.cc": "void LibraryHelper() {\n  EXPECT_TRUE(true);\n}\n",
        }
        problems = tautologies.check_tautologies(sorted(files), files.__getitem__)
        self.assertEqual(len(problems), 1, problems)
        self.assertTrue(problems[0].startswith("pkg/helpers.cc:2: "), problems)

    def test_python_literal_tautologies_are_refused(self):
        cases = {
            "assert_true": ("pkg/a_test.py", "def test_a():\n    assert True\n", 2),
            "assert_true_msg": ("pkg/b_test.py", "def test_a():\n    assert True, 'msg'\n", 2),
            "self_assert_true": ("pkg/c_test.py", "class T:\n    def test_a(self):\n        self.assertTrue(True, msg='x')\n", 3),
            "self_assert_false": ("pkg/d_test.py", "class T:\n    def test_a(self):\n        self.assertFalse(False)\n", 3),
            "eq_int": ("pkg/e_test.py", "class T:\n    def test_a(self):\n        self.assertEqual(0, 0)\n", 3),
            "eq_bool": ("pkg/f_test.py", "class T:\n    def test_a(self):\n        self.assertEqual(True, True)\n", 3),
            "eq_str": ("pkg/g_test.py", "class T:\n    def test_a(self):\n        self.assertEqual('abc', 'abc')\n", 3),
            "eq_none": ("pkg/h_test.py", "class T:\n    def test_a(self):\n        self.assertEqual(None, None)\n", 3),
            "eq_kwargs": ("pkg/i_test.py", "class T:\n    def test_a(self):\n        self.assertEqual(first=1, second=1)\n", 3),
        }
        for name, (path, text, line) in cases.items():
            with self.subTest(name=name):
                problems = tautologies.check_tautologies([path], lambda _, t=text: t, set())
                self.assertEqual(len(problems), 1, problems)
                self.assertTrue(problems[0].startswith(f"{path}:{line}: "), problems)

    def test_python_non_tautologies_and_type_distinction_pass(self):
        files = {
            "pkg/ok_test.py": (
                '"""assert True\nself.assertTrue(True)"""\n'
                "# self.assertEqual(1, 1)\n"
                "CODE = 'self.assertFalse(False)'\n"
                "class T:\n"
                "    def test_ok(self, x, *args):\n"
                "        assert False, 'reachable'\n"
                "        self.assertTrue(x)\n"
                "        self.assertFalse(x)\n"
                "        self.assertEqual(True, 1)\n"
                "        self.assertEqual(False, 0)\n"
                "        self.assertEqual(1, 1.0)\n"
                "        self.assertEqual(1, 2)\n"
                "        self.assertEqual('a', 'b')\n"
                "        self.assertEqual(None, x)\n"
                "        self.assertEqual(*args)\n"
            ),
            "pkg/tool.py": "assert True\n",
        }
        problems = tautologies.check_tautologies(sorted(files), files.__getitem__, set())
        self.assertEqual(problems, [])

    def test_main_runs_tautology_check_and_reports_in_summary(self):
        with tempfile.TemporaryDirectory() as tmp:
            env = {k: v for k, v in os.environ.items() if not k.startswith("GIT_")}
            env.update(
                GIT_CONFIG_GLOBAL=os.devnull,
                GIT_CONFIG_NOSYSTEM="1",
                GIT_AUTHOR_NAME="t",
                GIT_AUTHOR_EMAIL="t@example.com",
                GIT_COMMITTER_NAME="t",
                GIT_COMMITTER_EMAIL="t@example.com",
            )
            script = os.path.join(
                os.path.dirname(os.path.abspath(__file__)),
                "check_testing_rules.py",
            )
            subprocess.run(["git", "init", "-q", "--template="], cwd=tmp, env=env, check=True)
            os.makedirs(os.path.join(tmp, "talOS", "build"), exist_ok=True)
            with open(os.path.join(tmp, "talOS", "build", "sim_check.py"), "w", encoding="utf-8") as f:
                f.write(VALID_SIM_CHECK)
            with open(os.path.join(tmp, "sample_test.py"), "w", encoding="utf-8") as f:
                f.write("class T:\n    def test_ok(self):\n        self.assertEqual(1, 2)\n")
            subprocess.run(["git", "add", "."], cwd=tmp, env=env, check=True)

            ok = subprocess.run(
                [sys.executable, script],
                cwd=tmp,
                env=env,
                capture_output=True,
                text=True,
            )
            self.assertEqual(ok.returncode, 0, ok.stdout + ok.stderr)
            self.assertIn("tautology", ok.stdout.lower(), ok.stdout)

            with open(os.path.join(tmp, "sample_test.py"), "w", encoding="utf-8") as f:
                f.write("class T:\n    def test_bad(self):\n        self.assertTrue(True)\n")
            bad = subprocess.run(
                [sys.executable, script],
                cwd=tmp,
                env=env,
                capture_output=True,
                text=True,
            )
            self.assertEqual(bad.returncode, 1, bad.stdout + bad.stderr)
            self.assertIn("sample_test.py:3:", bad.stdout)

    def test_bare_assert_in_unittest_testcase_test_method_rejected(self):
        files = {
            "pkg/foo_test.py": (
                "import unittest\n"
                "class FooTest(unittest.TestCase):\n"
                "    def _helper(self, x):\n"
                "        assert x > 0\n"
                "    def test_bad(self):\n"
                "        assert 1 == 2\n"
                "    def test_ok(self):\n"
                "        self.assertEqual(1, 2)\n"
            ),
        }
        problems = tautologies.check_tautologies(sorted(files), files.__getitem__, set())
        self.assertEqual(len(problems), 1, problems)
        self.assertIn("pkg/foo_test.py:6:", problems[0])
        self.assertIn("python -O", problems[0])


if __name__ == "__main__":
    unittest.main()
