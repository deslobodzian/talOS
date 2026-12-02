"""Unit tests for tools/check_testing_rules.py (docs/TESTING.md §6.7, §8.2)."""

import unittest

try:
    from tools import check_testing_rules as checker
except ModuleNotFoundError:
    import check_testing_rules as checker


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
    return checker.check(files, lambda p: file_map[p])


class PerfHostQualificationTest(unittest.TestCase):
    # REQ-DEV-25, REQ-RT-07
    def test_compliant_cpp_perf_target_passes(self):
        problems, stats = run_check({
            "talOS/build/sim_check.py": VALID_SIM_CHECK,
            "bench/BUILD": """
cc_test(
    name = "sample_perf_test",
    srcs = ["sample_perf_test.cc"],
    tags = [
        "exclusive",
        "no_macos_sanitizer",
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

    # REQ-DEV-25, REQ-RT-07
    def test_perf_target_inside_talos_process_accepts_relative_dep(self):
        problems, stats = run_check({
            "talOS/build/sim_check.py": VALID_SIM_CHECK,
            "talOS/process/BUILD": """
cc_test(
    name = "stall_perf_test",
    srcs = ["stall_perf_test.cc"],
    tags = ["exclusive", "no_macos_sanitizer", "perf"],
    deps = [":host_qualification"],
)
""",
            "talOS/process/stall_perf_test.cc": VALID_PERF_CC,
        })
        self.assertEqual(problems, [])
        self.assertEqual(stats["perf"], 1)

    # REQ-DEV-25, REQ-RT-07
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

    # REQ-DEV-25, REQ-RT-07
    def test_perf_target_select_dep_only_in_one_branch_fails_closed(self):
        problems, _ = run_check({
            "talOS/build/sim_check.py": VALID_SIM_CHECK,
            "pkg/BUILD": """
cc_test(
    name = "partial_select_perf_test",
    srcs = ["partial_select_perf_test.cc"],
    tags = ["no_macos_sanitizer", "perf"],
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

    # REQ-DEV-25, REQ-RT-07
    def test_perf_target_select_dep_in_every_branch_or_concat_passes(self):
        problems, stats = run_check({
            "talOS/build/sim_check.py": VALID_SIM_CHECK,
            "pkg/BUILD": """
cc_test(
    name = "all_branch_select_perf_test",
    srcs = ["a_perf_test.cc"],
    tags = ["no_macos_sanitizer", "perf"],
    deps = select({
        "@platforms//os:macos": ["//talOS/process:host_qualification", ":mac"],
        "//conditions:default": ["//talOS/process:host_qualification"],
    }),
)
cc_test(
    name = "concat_select_perf_test",
    srcs = ["a_perf_test.cc"],
    tags = ["no_macos_sanitizer", "perf"],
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

    # REQ-DEV-25, REQ-RT-07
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

    # REQ-DEV-25, REQ-RT-07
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

    # REQ-DEV-25, REQ-RT-07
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
    # REQ-DEV-25, REQ-DEV-30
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

    # REQ-DEV-25, REQ-DEV-30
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

    # REQ-DEV-25, REQ-DEV-30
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

    # REQ-DEV-25, REQ-DEV-30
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

    # REQ-DEV-25, REQ-RT-07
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

    # REQ-DEV-25, REQ-RT-07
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

    # REQ-DEV-25, REQ-RT-07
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

    # REQ-DEV-25, REQ-RT-07
    def test_cpp14_digit_separators_do_not_corrupt_strip_cpp(self):
        # Digit separator before StallMeter must not start a fake char literal.
        code_with_sep = "if (dt > 1'000) { StallMeter m; }\n"
        stripped_code = checker.strip_cpp(code_with_sep, strip_strings=True)
        self.assertIn("StallMeter", stripped_code)

        # Digit separator before // comment must still strip the comment.
        commented = 'return 1\'000; // [HOST_UNQUALIFIED] "host_unqualified"\n'
        no_comments = checker.strip_cpp(commented, strip_strings=False)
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
    tags = ["no_macos_sanitizer", "perf"],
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
    tags = ["no_macos_sanitizer", "perf"],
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

    # REQ-DEV-25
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

    # REQ-DEV-25, REQ-RT-07, REQ-DEV-30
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

    # REQ-DEV-25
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


class HostGatedMacosSanitizerTagTest(unittest.TestCase):
    """docs/TESTING.md §6.7: a test depending on the host-qualification
    helper carries `no_macos_sanitizer`, however its tags and deps are
    spelled."""

    # REQ-DEV-25
    def test_dependent_without_the_tag_fails_closed(self):
        cases = {
            "multi_line_tags_plus_deps": """
cc_test(
    name = "gated_test",
    srcs = ["gated_test.cc"],
    tags = [
        "exclusive",
        "integration",
    ],
    deps = [
        "@googletest//:gtest_main",
    ] + [
        "//talOS/process:host_qualification",
    ],
)
""",
            "deps_through_a_variable_and_aug_assign": """
DEPS = ["@googletest//:gtest_main"]
DEPS += ["//talOS/process:host_qualification"]
cc_test(
    name = "gated_test",
    srcs = ["gated_test.cc"],
    tags = ["integration"],
    deps = DEPS,
)
""",
            "dep_in_one_select_branch": """
cc_test(
    name = "gated_test",
    srcs = ["gated_test.cc"],
    deps = select({
        "@platforms//os:linux": ["//talOS/process:host_qualification"],
        "//conditions:default": [],
    }),
)
""",
            "tag_in_one_select_branch": """
cc_test(
    name = "gated_test",
    srcs = ["gated_test.cc"],
    tags = select({
        "@platforms//os:macos": ["no_macos_sanitizer"],
        "//conditions:default": [],
    }),
    deps = ["//talOS/process:host_qualification"],
)
""",
            "deps_and_tags_in_kwargs": """
ARGS = {
    "deps": ["//talOS/process:host_qualification"],
    "tags": ["no_macos_sanitizer"],
}
cc_test(
    name = "gated_test",
    srcs = ["gated_test.cc"],
    **ARGS
)
""",
        }
        for case, build in cases.items():
            with self.subTest(case=case):
                problems, _ = run_check({
                    "talOS/build/sim_check.py": VALID_SIM_CHECK,
                    "pkg/BUILD": build,
                    "pkg/gated_test.cc": "int main() { return 0; }\n",
                })
                self.assertEqual(len(problems), 1, problems)
                self.assertIn("//pkg:gated_test", problems[0])
                self.assertIn("no_macos_sanitizer", problems[0])

        # Inside talOS/process the relative label is the same dependency.
        problems, _ = run_check({
            "talOS/build/sim_check.py": VALID_SIM_CHECK,
            "talOS/process/BUILD": """
cc_test(
    name = "gated_test",
    srcs = ["gated_test.cc"],
    deps = [":host_qualification"],
)
""",
            "talOS/process/gated_test.cc": "int main() { return 0; }\n",
        })
        self.assertEqual(len(problems), 1, problems)
        self.assertIn("//talOS/process:gated_test", problems[0])

        # Deps the lint cannot resolve are refused, not assumed clean.
        problems, _ = run_check({
            "talOS/build/sim_check.py": VALID_SIM_CHECK,
            "pkg/BUILD": """
cc_test(
    name = "gated_test",
    srcs = ["gated_test.cc"],
    deps = some_macro_deps(),
)
""",
            "pkg/gated_test.cc": "int main() { return 0; }\n",
        })
        self.assertEqual(len(problems), 1, problems)
        self.assertIn("statically resolvable", problems[0])

    # REQ-DEV-25
    def test_every_path_to_the_helper_but_a_direct_test_dep_fails(self):
        """Each way around the tag rule: another repository spelling of the
        label, a rule that is not a test (testonly library, alias, binary
        under an sh_test's data, a macro not named *_test, an opaque
        wrapper), the helper's visibility left open, or a .bzl naming it."""
        untagged = {
            "apparent_main_repo": """
cc_test(
    name = "t_test",
    srcs = ["t_test.cc"],
    deps = ["@//talOS/process:host_qualification"],
)
""",
            "canonical_main_repo": """
cc_test(
    name = "t_test",
    srcs = ["t_test.cc"],
    deps = ["@@//talOS/process:host_qualification"],
)
""",
            "dep_in_another_attribute": """
cc_test(
    name = "t_test",
    srcs = ["t_test.cc"],
    implementation_deps = ["//talOS/process:host_qualification"],
)
""",
        }
        not_tests = {
            "testonly_library_under_a_test": """
cc_library(
    name = "support",
    testonly = True,
    deps = ["//talOS/process:host_qualification"],
)
cc_test(
    name = "t_test",
    srcs = ["t_test.cc"],
    deps = [":support"],
)
""",
            "alias": """
alias(
    name = "hq",
    actual = "//talOS/process:host_qualification",
)
cc_test(
    name = "t_test",
    srcs = ["t_test.cc"],
    deps = [":hq"],
)
""",
            "macro_not_named_test": """
load("//tools:defs.bzl", "perf_gtest")
perf_gtest(
    name = "t",
    srcs = ["t.cc"],
    deps = ["//talOS/process:host_qualification"],
)
""",
            "binary_in_sh_test_data": """
cc_binary(
    name = "host_gated_binary",
    testonly = True,
    srcs = ["b.cc"],
    deps = ["//talOS/process:host_qualification"],
)
sh_test(
    name = "t_test",
    srcs = ["t_test.sh"],
    data = [":host_gated_binary"],
)
""",
            "opaque_wrapper_and_concatenation": """
HQ = "//talOS/process:" + "host_qualification"
cc_library(
    name = "support",
    deps = [dep for dep in [HQ]],
)
""",
        }
        for case, build in list(untagged.items()) + list(not_tests.items()):
            with self.subTest(case=case):
                problems, _ = run_check({
                    "talOS/build/sim_check.py": VALID_SIM_CHECK,
                    "pkg/BUILD": build,
                    "pkg/t_test.cc": "int main() { return 0; }\n",
                })
                self.assertEqual(len(problems), 1, problems)
                self.assertIn("host_qualification", problems[0])
                if case in not_tests:
                    self.assertIn("only a test rule", problems[0])
                else:
                    self.assertIn("no_macos_sanitizer", problems[0])

        open_visibility = {
            "public": '["//visibility:public"]',
            "subpackages": '["//talOS:__subpackages__"]',
            "package_group": '["//tools:host_gated_tests"]',
            "unresolvable": "VISIBLE",
            "missing": None,
        }
        for case, visibility in open_visibility.items():
            with self.subTest(case=case):
                line = ("" if visibility is None
                        else f"    visibility = {visibility},\n")
                problems, _ = run_check({
                    "talOS/build/sim_check.py": VALID_SIM_CHECK,
                    "talOS/process/BUILD": (
                        "cc_library(\n"
                        '    name = "host_qualification",\n'
                        "    testonly = True,\n" + line + ")\n"),
                })
                self.assertEqual(len(problems), 1, problems)
                self.assertIn("__pkg__", problems[0])

        problems, _ = run_check({
            "talOS/build/sim_check.py": VALID_SIM_CHECK,
            "tools/defs.bzl": (
                "def perf_gtest(name, **kwargs):\n"
                '    native.cc_test(name = name, deps = '
                '["@talos//talOS/process:host_qualification"], **kwargs)\n'),
        })
        self.assertEqual(len(problems), 1, problems)
        self.assertIn("tools/defs.bzl", problems[0])

    # REQ-DEV-25
    def test_no_route_around_the_helpers_visibility_passes(self):
        """In a package the helper's visibility admits, every value is
        resolved or refused; a constant loaded from a .bzl or .scl is
        evaluated; only a known test rule counts as a test; the helper's
        header is the helper; third_party is neither on the list nor
        unread."""
        helper = """
cc_library(
    name = "host_qualification",
    testonly = True,
    hdrs = ["host_qualification.h"],
    visibility = ["//pkg:__pkg__"],
)
"""
        untagged_user = """
cc_test(
    name = "user_test",
    srcs = ["user_test.cc"],
    deps = ["//pkg:support"],
)
"""
        public_support = """
cc_library(
    name = "support",
    testonly = True,
    visibility = ["//visibility:public"],
    deps = {deps},
)
"""
        cases = {
            "scl_constant": ({
                "tools/c.scl": 'HQ = "//talOS/process:host_qualification"\n',
                "pkg/BUILD": 'load("//tools:c.scl", "HQ")\n'
                             + public_support.format(deps="[HQ]"),
            }, ("tools/c.scl", "//pkg:support")),
            "bzl_constant_in_pieces": ({
                "tools/c.bzl":
                    'HQ = "//talOS/process:host_" + "qualification"\n',
                "pkg/BUILD": 'load("//tools:c.bzl", "HQ")\n'
                             + public_support.format(deps="[HQ]"),
            }, "//pkg:support"),
            "opaque_loaded_value": ({
                "pkg/BUILD": 'load("//x:y.bzl", "DEPS")\n'
                             + public_support.format(deps="DEPS"),
            }, "statically resolvable"),
            "format_call": ({
                "pkg/BUILD": public_support.format(
                    deps='["//talOS/process:{}".format("host_qualification")]'),
            }, "statically resolvable"),
            "test_named_macro_dropping_tags": ({
                "pkg/BUILD": """
load("//tools:t.bzl", "wrap_test")
wrap_test(
    name = "t_test",
    tags = ["no_macos_sanitizer"],
    deps = ["//talOS/process:host_qualification"],
)
""",
            }, "only a test rule"),
            "header_exported_by_another_target": ({
                "talOS/process/BUILD": helper + """
cc_library(
    name = "other",
    testonly = True,
    hdrs = ["host_qualification.h"],
    visibility = ["//visibility:public"],
)
""",
            }, "//talOS/process:other"),
            "header_by_label_elsewhere": ({
                "elsewhere/BUILD": """
cc_library(
    name = "copy",
    testonly = True,
    hdrs = ["//talOS/process:host_qualification.h"],
)
""",
            }, "//elsewhere:copy"),
            "third_party_on_the_visibility_list": ({
                "talOS/process/BUILD": helper.replace(
                    '["//pkg:__pkg__"]',
                    '["//pkg:__pkg__", "//third_party:__pkg__"]'),
            }, "third_party"),
            "third_party_bzl": ({
                "third_party/defs.bzl":
                    'HQ = "//talOS/process:host_qualification"\n',
            }, "third_party/defs.bzl"),
        }
        for case, (files, expected) in cases.items():
            with self.subTest(case=case):
                file_map = {
                    "talOS/build/sim_check.py": VALID_SIM_CHECK,
                    "talOS/process/BUILD": helper,
                    "other/BUILD": untagged_user,
                    "other/user_test.cc": "int main() { return 0; }\n",
                }
                file_map.update(files)
                problems, _ = run_check(file_map)
                if isinstance(expected, str):
                    expected = (expected,)
                self.assertEqual(len(problems), len(expected), problems)
                for want, problem in zip(expected, problems):
                    self.assertIn(want, problem)

        # What a visible package really holds stays clean: constants loaded
        # under another name from a generated manifest, and a glob.
        problems, _ = run_check({
            "talOS/build/sim_check.py": VALID_SIM_CHECK,
            "talOS/process/BUILD": helper,
            "pkg/manifest.bzl": 'NODES = ["//pkg:node"]\n',
            "pkg/BUILD": """
load("//pkg:manifest.bzl", PKG_NODES = "NODES")
cc_library(
    name = "support",
    srcs = glob(["*.cc"]),
    deps = ["//talOS/bridge:hardware_node"] + PKG_NODES,
)
""",
        })
        self.assertEqual(problems, [])

    # REQ-DEV-25
    def test_dependent_with_the_tag_and_the_helpers_own_test_pass(self):
        problems, _ = run_check({
            "talOS/build/sim_check.py": VALID_SIM_CHECK,
            "pkg/BUILD": """
TAGS = [
    "exclusive",
    "integration",
]
cc_test(
    name = "gated_test",
    srcs = ["gated_test.cc"],
    tags = TAGS + [
        "no_macos_sanitizer",  # host gate fails on the sanitizer runner
    ],
    deps = [
        "@googletest//:gtest_main",
    ] + ["//talOS/process:host_qualification"],
)
cc_library(
    name = "not_a_dependent",
    deps = ["//talOS/process:durable_sync"],
)
""",
            "talOS/process/BUILD": """
cc_library(
    name = "host_qualification",
    testonly = True,
    hdrs = ["host_qualification.h"],
    visibility = [
        "//pkg:__pkg__",
    ],
)
cc_test(
    name = "host_qualification_test",
    srcs = ["host_qualification_test.cc"],
    deps = [":host_qualification"],
)
""",
            "pkg/gated_test.cc": "int main() { return 0; }\n",
            "talOS/process/host_qualification_test.cc": "int main() {}\n",
        })
        self.assertEqual(problems, [])


if __name__ == "__main__":
    unittest.main()
