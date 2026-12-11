"""Unit tests for shared tools helpers (`git_workspace`, `cpp_lex`, `build_ast_eval`).

Directly verifies the fail-closed invariants and regression fixes unified across
`tools/` linters:
- `tools/git_workspace.py`: revision flag-injection guard, `160000` gitlink
  exclusion and non-regular base blob rejection, `--root` subdirectory prefix
  stripping, and fail-closed empty-index checks.
- `tools/cpp_lex.py`: C++11 16-char raw-string delimiter cap and forbidden
  delimiter chars, leading-dot pp-numbers (`.5'0`), `case'"':` / `return'"';`
  char literals, and phase-2 backslash-newline splicing with 1-based line maps.
- `tools/build_ast_eval.py`: cycle-guarded string evaluation, `ast.AnnAssign`
  alias/containment preservation, explicit `include_contained` semantics, and
  unified `normalize_dep_label` / `normalize_src_path` normalization.
"""

import ast
import os
import subprocess
import tempfile
import unittest

from tools import build_ast_eval
from tools import cpp_lex
from tools import git_workspace


class GitWorkspaceTest(unittest.TestCase):
    def _git(self, cwd, env, *args):
        return subprocess.run(
            ["git", *args], cwd=cwd, env=env,
            capture_output=True, text=True, check=True).stdout

    # REQ-DEV-25
    def test_option_injection_and_regular_file_mode_fail_closed(self):
        with tempfile.TemporaryDirectory(
                dir=os.environ.get("TEST_TMPDIR")) as tmp:
            env = {k: v for k, v in os.environ.items()
                   if not k.startswith("GIT_")}
            env.update(
                GIT_CONFIG_GLOBAL=os.devnull,
                GIT_CONFIG_NOSYSTEM="1",
                GIT_AUTHOR_NAME="t",
                GIT_AUTHOR_EMAIL="t@example.com",
                GIT_COMMITTER_NAME="t",
                GIT_COMMITTER_EMAIL="t@example.com",
            )
            repo = os.path.join(tmp, "repo")
            os.makedirs(repo)
            self._git(repo, env, "init", "-q", "--template=")
            with open(os.path.join(repo, "a.txt"), "w", encoding="utf-8") as f:
                f.write("hello\n")
            os.symlink("a.txt", os.path.join(repo, "link.txt"))
            self._git(repo, env, "add", "a.txt", "link.txt")
            self._git(repo, env, "commit", "-qm", "init")

            # Flag-like base revisions are rejected before invoking git.
            for bad_rev in ("", "--all", "-n"):
                with self.assertRaises(ValueError):
                    git_workspace.base_blob_from_git(
                        repo, bad_rev, "a.txt", error_cls=ValueError)

            # Symlink (`120000`) at merge-base fails closed.
            with self.assertRaises(ValueError):
                git_workspace.base_blob_from_git(
                    repo, "HEAD", "link.txt", error_cls=ValueError)

            # Gitlink (`160000`) excluded by default, included when requested,
            # and rejected as a baseline blob.
            sub_sha = self._git(repo, env, "rev-parse", "HEAD").strip()
            self._git(
                repo, env, "update-index", "--add",
                "--cacheinfo", f"160000,{sub_sha},submod")
            self._git(repo, env, "commit", "-qm", "add gitlink")

            default_tracked = git_workspace.tracked_files(repo)
            self.assertIn("a.txt", default_tracked)
            self.assertNotIn("submod", default_tracked)
            all_tracked = git_workspace.tracked_files(
                repo, exclude_submodules=False)
            self.assertIn("submod", all_tracked)

            with self.assertRaises(ValueError):
                git_workspace.base_blob_from_git(
                    repo, "HEAD", "submod", error_cls=ValueError)

    # REQ-DEV-25
    def test_subdir_root_prefix_stripping_and_empty_index_fail_closed(self):
        with tempfile.TemporaryDirectory(
                dir=os.environ.get("TEST_TMPDIR")) as tmp:
            env = {k: v for k, v in os.environ.items()
                   if not k.startswith("GIT_")}
            env.update(
                GIT_CONFIG_GLOBAL=os.devnull,
                GIT_CONFIG_NOSYSTEM="1",
                GIT_AUTHOR_NAME="t",
                GIT_AUTHOR_EMAIL="t@example.com",
                GIT_COMMITTER_NAME="t",
                GIT_COMMITTER_EMAIL="t@example.com",
            )
            empty_repo = os.path.join(tmp, "empty")
            os.makedirs(empty_repo)
            self._git(empty_repo, env, "init", "-q", "--template=")
            with self.assertRaises(RuntimeError):
                git_workspace.tracked_files(
                    empty_repo, fail_on_empty=True, error_cls=RuntimeError)

            repo = os.path.join(tmp, "repo")
            sub = os.path.join(repo, "sub")
            os.makedirs(sub)
            self._git(repo, env, "init", "-q", "--template=")
            with open(os.path.join(sub, "base.txt"), "w", encoding="utf-8") as f:
                f.write("v1\n")
            with open(os.path.join(sub, "old.cc"), "w", encoding="utf-8") as f:
                f.write("int x = 1;\n")
            self._git(repo, env, "add", ".")
            self._git(repo, env, "commit", "-qm", "init")
            self._git(repo, env, "mv", "sub/old.cc", "sub/new.cc")

            rev, text, renames = git_workspace.base_blob_from_git(
                sub, "HEAD", "base.txt")
            self.assertEqual(len(rev), 40)
            self.assertEqual(text, "v1\n")
            self.assertEqual(renames, {"new.cc": "old.cc"})


class CppLexTest(unittest.TestCase):
    # REQ-CONTRACT-03
    def test_raw_string_delimiter_cap_and_forbidden_chars(self):
        # 16-char delimiter is valid C++11 raw string.
        d16 = "a" * 16
        ok = f'const char* s = R"{d16}(// not comment "quote")' + d16 + '";\n'
        stripped = cpp_lex.strip_cpp(ok, strip_strings=True)
        self.assertNotIn("not comment", stripped)

        # 17-char delimiter exceeds C++11 cap and must not swallow code.
        d17 = "a" * 17
        over = f'R"{d17}(foo){d17}"\nint kept = 1;\n'
        self.assertIn("int kept = 1;", cpp_lex.strip_cpp(over, strip_strings=True))

        # Forbidden delimiter characters (`)`, `\r`, `\v`, `\f`) reject raw delim.
        for bad in (")", "\r", "\v", "\f", "\\", " ", "\t"):
            src = f'R"a{bad}b(foo)a{bad}b"\nint after = 2;\n'
            self.assertIn(
                "int after = 2;",
                cpp_lex.strip_cpp(src, strip_strings=True),
                repr(bad),
            )

    # REQ-CONTRACT-03
    def test_case_quote_and_leading_dot_pp_numbers_and_phase2_splicing(self):
        # `case'"':` must lex `'"'` as a char literal, not a digit separator.
        src = 'switch (c) { case\'"\': real_call(); }\n'
        stripped = cpp_lex.strip_cpp(src, strip_strings=True)
        self.assertIn("real_call()", stripped)

        # Leading-dot pp-number `.5'0` must not open a char literal.
        frac = "double d = .5'0; // secret\nint ok = 1;\n"
        stripped_frac = cpp_lex.strip_cpp(frac, strip_strings=False)
        self.assertIn(".5'0", stripped_frac)
        self.assertNotIn("secret", stripped_frac)
        self.assertIn("int ok = 1;", stripped_frac)

        # Phase-2 backslash-newline splicing preserves exact 1-based line map.
        spliced_src = "int a = 1; \\\n  // spliced comment\nint b = 2;\n"
        text, lines = cpp_lex.strip_cpp_with_lines(
            spliced_src, strip_strings=True, splice_continuations=True)
        self.assertEqual(len(text), len(lines))
        self.assertNotIn("spliced comment", text)
        idx_b = text.index("int b")
        self.assertEqual(lines[idx_b], 3)


class BuildAstEvalTest(unittest.TestCase):
    # REQ-DEV-45, REQ-DEV-46
    def test_cycle_guard_and_annassign_alias_tracking(self):
        # Self-referential / mutually recursive bindings fail closed cleanly
        # without hitting RecursionError.
        env = {}
        env["A"] = build_ast_eval.BoundExpr(ast.parse("B", mode="eval").body, env)
        env["B"] = build_ast_eval.BoundExpr(ast.parse("A", mode="eval").body, env)
        self.assertIsNone(
            build_ast_eval.eval_str(ast.parse("A", mode="eval").body, env))

        # `ast.AnnAssign` preserves alias groups and contained container refs.
        tree = ast.parse(
            'A = ["fast"]\n'
            'B: list = A\n'
            'B.append("perf")\n'
            'C = ["ok"]\n'
            'D: list = [C]\n'
            'D[0].append("bad")\n'
        )
        state = build_ast_eval.BuildEvalState()
        build_ast_eval.walk_statements(tree.body, state)
        self.assertIsInstance(state.bindings["A"], build_ast_eval.Unresolvable)
        self.assertIsInstance(state.bindings["C"], build_ast_eval.Unresolvable)

        # Rebinding a container in an `if` branch with explicit
        # `branch_invalidate_contained=False` leaves contained vars intact,
        # while in-place mutation inside the branch still invalidates them.
        branch_tree = ast.parse(
            'INNER = ["fast"]\n'
            'OUTER = [INNER]\n'
            'if cond:\n'
            '    OUTER = ["other"]\n'
        )
        bstate = build_ast_eval.BuildEvalState()
        build_ast_eval.walk_statements(
            branch_tree.body, bstate, branch_invalidate_contained=False)
        self.assertIsInstance(bstate.bindings["OUTER"], build_ast_eval.Unresolvable)
        self.assertNotIsInstance(
            bstate.bindings["INNER"], build_ast_eval.Unresolvable)

    # REQ-CONTRACT-16, REQ-DEV-46
    def test_unified_label_and_src_path_normalization(self):
        # Main-repo prefixes normalize consistently across all forms.
        for raw in (
            "@@_main//talOS/node:access",
            "@_main//talOS/node:access",
            "@@talos//talOS/node:access",
            "@talos//talOS/node:access",
            "@@//talOS/node:access",
            "@//talOS/node:access",
            "//talOS/node:access",
        ):
            self.assertEqual(
                build_ast_eval.normalize_dep_label("bench", raw),
                "//talOS/node:access",
            )
            self.assertEqual(
                build_ast_eval.normalize_dep_label(
                    "bench", raw, keep_external=False,
                    include_leading_slashes=False),
                "talOS/node:access",
            )
            self.assertEqual(
                build_ast_eval.normalize_src_path("bench", raw),
                "talOS/node/access",
            )

        # External labels, empty targets, `..`, and absolute paths fail closed.
        self.assertEqual(
            build_ast_eval.normalize_dep_label("pkg", "@other//a:b", keep_external=True),
            "@other//a:b",
        )
        self.assertIsNone(
            build_ast_eval.normalize_dep_label("pkg", "@other//a:b", keep_external=False))
        for bad_src in ("", ":", "//", "//:", "//pkg:", "..", "../x.cc",
                        "//pkg:/etc/passwd", ":/etc/passwd", "@other//a:b.cc"):
            self.assertIsNone(
                build_ast_eval.normalize_src_path("", bad_src), repr(bad_src))
        self.assertIsNone(build_ast_eval.normalize_src_path("pkg", "../.."))
        self.assertEqual(
            build_ast_eval.normalize_src_path("pkg/sub", "../a.cc"),
            "pkg/a.cc",
        )

    # REQ-DEV-45, REQ-DEV-46
    def test_unified_parse_build_rules_eval_strings_and_glob_match(self):
        self.assertEqual(
            build_ast_eval.glob_match(
                ["**/*.cc"], exclude=["**/skip_*.cc"],
                package_files=["a.cc", "sub/b.cc", "sub/skip_c.cc", "d.h"],
            ),
            ["a.cc", "sub/b.cc"],
        )
        env = {"COMMON": ast.parse('["a", "b"]', mode="eval").body}
        expr = ast.parse(
            'COMMON + select({"//c:x": ["x", "shared"], "//conditions:default": ["y", "shared"]})',
            mode="eval",
        ).body
        self.assertIsNone(build_ast_eval.eval_strings(expr, env, mode="exact"))
        self.assertEqual(
            build_ast_eval.eval_strings(expr, env, mode="union"),
            ({"a", "b", "x", "y", "shared"}, True),
        )
        self.assertEqual(
            build_ast_eval.eval_strings(expr, env, mode="intersection"),
            {"a", "b", "shared"},
        )
        rules = build_ast_eval.parse_build_rules(
            "pkg/BUILD",
            'load("@rules_cc//cc:defs.bzl", my_test = "cc_test")\n'
            'NAMES = ["one", "two"]\n'
            '[my_test(name = n + "_test", srcs = glob(["*.cc"])) for n in NAMES]\n',
            package_files=["x.cc", "y.h"],
        )
        self.assertEqual(len(rules), 2)
        self.assertEqual([r.kind for r in rules], ["cc_test", "cc_test"])
        self.assertEqual([r.label for r in rules], ["//pkg:one_test", "//pkg:two_test"])
        self.assertEqual(rules[0].attrs["srcs"], ["x.cc"])

    # REQ-DEV-45, REQ-DEV-46
    def test_container_alias_and_subscript_mutations_invalidate_source_binding(self):
        cases = (
            ("alias_append", 'T = ["fast"]\nA = T\nA.append("x")\n', "T"),
            ("alias_subscript", 'T = ["fast"]\nA = T\nA[0] = "x"\n', "T"),
            ("orig_append_via_alias", 'T = []\nA = T\nT.append("x")\n', "A"),
            ("alias_aug_assign", 'T = ["fast"]\nA = T\nA += ["x"]\n', "T"),
            ("contained_item", 'T = ["fast"]\nB = [T]\nI = B[0]\nI.append("x")\n', "T"),
            ("binop_container", 'T = ["fast"]\nB = [T] + []\nB[0].append("x")\n', "T"),
            ("post_insert_dict", 'T = ["fast"]\nB = {}\nB["k"] = T\nB["k"].append("x")\n', "T"),
            ("post_insert_list", 'T = ["fast"]\nB = []\nB.append(T)\nB[0].append("x")\n', "T"),
            ("ifexp_alias", 'T = ["fast"]\nA = T if True else ["fast"]\nA.append("x")\n', "T"),
            ("dict_call_container", 'T = ["fast"]\nB = dict(k=T)\nB["k"].append("x")\n', "T"),
        )
        for name, code, check_var in cases:
            with self.subTest(case=name):
                state = build_ast_eval.BuildEvalState()
                build_ast_eval.walk_statements(ast.parse(code).body, state)
                self.assertIsInstance(
                    state.bindings[check_var], build_ast_eval.Unresolvable, name
                )


if __name__ == "__main__":
    unittest.main()
