"""Unit tests for tools/check_deps_listed.py (REQ-DEV-34).

Every `bazel_dep(...)` in MODULE.bazel must have a contiguous `#` rationale
comment block of at least 3 words directly above it (no blank line between
the comment and the call, and not shared across consecutive `bazel_dep`s).
Syntax errors, `include(...)`, and non-static `bazel_dep` names fail closed.
"""

import os
import unittest

from tools import check_deps_listed

DOCUMENTED_MODULE = '''module(name = "talos")
# A comment naming bazel_dep(name = "commented") is not a dependency.

# C++ rules pinned for transitive solver version.
bazel_dep(name = "rules_cc", version = "0.2.22")
# Computer vision dependency across multiple
# lines of rationale comment.
bazel_dep(
    name = "opencv",
    version = "4.12.0",
)
# Positional name form must still be discovered.
bazel_dep("positional_dep", "1.0")
# Late keyword argument form must be discovered.
bazel_dep(version = "1.0", name = "late_name")
# Single-quoted module name with rationale comment.
bazel_dep(name = 'single_quoted', version = "1")
# Hash inside string literal does not break AST.
bazel_dep(
    repo_name = "a#b",  # inline comment
    name = "with_hash",
)
# Concatenated static name with rationale comment.
bazel_dep(name = ("paren_" + "concat"), version = "1.0")
# Triple-quoted static name with rationale comment.
bazel_dep(name = """triple_quoted""", version = "1.0")
# Inline comment between keyword and string value.
bazel_dep(
    name = # inline comment
        "after_comment",
    version = "1.0",
)
'''

EXPECTED_DEPS = {
    "rules_cc",
    "opencv",
    "positional_dep",
    "late_name",
    "single_quoted",
    "with_hash",
    "paren_concat",
    "triple_quoted",
    "after_comment",
}


class CheckDepsListedTest(unittest.TestCase):
    # REQ-DEV-34
    def test_documented_deps_and_empty_module_pass(self):
        self.assertEqual(check_deps_listed.check('module(name = "fixture")\n'), [])
        self.assertEqual(check_deps_listed.check(DOCUMENTED_MODULE), [])
        self.assertEqual(
            check_deps_listed.bazel_deps(DOCUMENTED_MODULE), EXPECTED_DEPS
        )

    # REQ-DEV-34
    def test_missing_or_insufficient_comments_fail(self):
        cases = (
            (
                "missing_on_first_line",
                'bazel_dep(name = "first_dep", version = "1.0")\n',
                "first_dep",
            ),
            (
                "missing_after_module",
                'module(name = "fixture")\n'
                'bazel_dep(name = "unlisted", version = "1")\n',
                "unlisted",
            ),
            (
                "blank_line_between_comment_and_dep",
                "# C++ unit test framework.\n\n"
                'bazel_dep(name = "googletest", version = "1.0")\n',
                "googletest",
            ),
            (
                "stub_comment_fewer_than_three_words",
                "# C++ tests\n"
                'bazel_dep(name = "googletest", version = "1.0")\n',
                "googletest",
            ),
            (
                "stub_comment_punctuation_only",
                "# --- --- ---\n"
                'bazel_dep(name = "googletest", version = "1.0")\n',
                "googletest",
            ),
            (
                "empty_hash_comment",
                "#\n"
                'bazel_dep(name = "googletest", version = "1.0")\n',
                "googletest",
            ),
            (
                "consecutive_deps_sharing_comment",
                "# Studio frontend tooling dependencies.\n"
                'bazel_dep(name = "aspect_rules_js", version = "2.8.2")\n'
                'bazel_dep(name = "rules_nodejs", version = "6.6.2")\n',
                "rules_nodejs",
            ),
            (
                "trailing_inline_comment_not_inherited",
                "# First dep rationale comment.\n"
                'bazel_dep(name = "first_dep", version = "1")  # rationale for second\n'
                'bazel_dep(name = "second_dep", version = "1")\n',
                "second_dep",
            ),
            (
                "same_line_multiple_deps",
                "# Rationale for two deps.\n"
                'bazel_dep(name = "first_dep", version = "1"); '
                'bazel_dep(name = "second_dep", version = "1")\n',
                "second_dep",
            ),
            (
                "string_literal_above_dep_not_comment",
                '"This is a string literal, not a comment."\n'
                'bazel_dep(name = "str_dep", version = "1")\n',
                "str_dep",
            ),
        )
        for label, module_text, dep_name in cases:
            with self.subTest(label=label):
                problems = check_deps_listed.check(module_text)
                self.assertTrue(problems, f"{label} silently passed")
                self.assertTrue(
                    any(dep_name in p for p in problems),
                    f"expected {dep_name!r} in {problems!r}",
                )

    # REQ-DEV-34
    def test_fail_closed_ast_constructs(self):
        cases = (
            ("include", 'module(name = "talos")\ninclude("//deps.MODULE.bazel")\n'),
            (
                "dynamic_name",
                "# Dynamic dependency name test.\n"
                'bazel_dep(name = get_dep(), version = "1.0")\n',
            ),
            (
                "empty_name",
                "# Empty dependency name test.\n"
                'bazel_dep(name = "", version = "1.0")\n',
            ),
            (
                "syntax_error",
                "# Broken syntax test.\n"
                'bazel_dep(name = "broken",\n',
            ),
        )
        for label, bad_module in cases:
            with self.subTest(label=label):
                problems = check_deps_listed.check(bad_module)
                self.assertTrue(problems, f"{label} silently passed")

    # REQ-DEV-34
    def test_real_module_bazel_passes(self):
        path = os.environ.get("MODULE_BAZEL")
        if path is None:
            if not os.path.exists(check_deps_listed.MODULE):
                self.skipTest("MODULE_BAZEL not set and MODULE.bazel not in cwd")
            path = check_deps_listed.MODULE
        with open(path, encoding="utf-8") as f:
            self.assertEqual(check_deps_listed.check(f.read()), [])


if __name__ == "__main__":
    unittest.main()
