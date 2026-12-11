"""Unit tests for tools/trace.py on an in-memory fixture tree."""

import datetime
import io
import os
import subprocess
import tempfile
import unittest.mock

from tools import trace
from tools.trace_lib import catalogue as trace_catalogue, engine as trace_engine

TODAY = datetime.date(2026, 11, 11)

HEADER = ("| ID | Requirement | P | Source | Observable | Cheapest tier |\n"
          "|---|---|---|---|---|---|\n")


def row(req_id, priority, source="ARCH", tier="component"):
    return f"| {req_id} | Does a thing. | {priority} | {source} | x | {tier} |\n"


def catalogue(*rows, scope=("`talOS/node`",)):
    entries = "".join(f"| {entry} | REQ-SAFE-01 |\n" for entry in scope)
    return ("# Requirements\n\n## Catalogue\n\n### SAFE\n\n" + HEADER +
            "".join(rows) + "\n## Package scope\n\n| Package | Serves |\n"
            "|---|---|\n" + entries)


def tree(**overrides):
    """A clean tree: every requirement that needs a test has one or cites a
    verification, every package is in scope."""
    files = {
        "docs/REQUIREMENTS.md": catalogue(
            row("REQ-SAFE-01", "P0"),
            row("REQ-SAFE-02", "P1", tier='bringup (BR "Link timing")'),
            row("REQ-CONTRACT-01", "P2", tier="contract (gap: TODO ARCH-2)"),
            row("REQ-RT-01", "P0", tier="bench (BENCH.md loop stall check)"),
            row("REQ-OPS-01", "P1")),
        "TODO.md": "## Open\n\n- [ ] **ARCH-2 — Layers are unchecked.**\n",
        "docs/BENCH.md": "# Bench\n## Loop stall check\n",
        "docs/BRINGUP.md": "# Bring-up\n## Link timing\n",
        "tools/trace_waivers.txt": "",
        "talOS/node/BUILD": (
            'cc_test(\n    name = "node_test",\n'
            '    srcs = ["node_test.cc"],\n)\n'
        ),
        "talOS/node/node_test.cc": "// REQ-SAFE-01\nTEST(Node, Neutral) {}\n",
    }
    files.update(overrides)
    return {path: text for path, text in files.items() if text is not None}


def check(files):
    out = io.StringIO()
    failures = trace_engine.check(sorted(files), lambda p: files.get(p, ""), TODAY,
                           out)
    return failures, out.getvalue()


class TraceTest(unittest.TestCase):

    def test_clean_tree_passes(self):
        failures, out = check(tree())
        self.assertEqual(failures, 0, out)

    # The fixture's P0 requirement stands for any: a safety requirement
    # losing its only test is what the check exists to catch.
    def test_untested_p0_requirement_fails_naming_it(self):
        failures, out = check(tree(**{
            "talOS/node/node_test.cc": "TEST(Node, Neutral) {}\n"}))
        self.assertEqual(failures, 1, out)
        self.assertIn("REQ-SAFE-01", out)

    def test_closed_todo_item_no_longer_verifies(self):
        failures, out = check(tree(**{"TODO.md": "## Open\n"}))
        self.assertEqual(failures, 1, out)
        self.assertIn("REQ-CONTRACT-01", out)

    def test_unknown_tag_fails_naming_file_and_line(self):
        failures, out = check(tree(**{
            "talOS/node/other_test.py":
                "import unittest\n\n\nclass T(unittest.TestCase):\n\n"
                "    # REQ-SAFE-01, REQ-SAFE-99: why\n"
                "    def test_x(self):\n        pass\n"}))
        self.assertEqual(failures, 1, out)
        self.assertIn("talOS/node/other_test.py:6:", out)
        self.assertIn("REQ-SAFE-99", out)

    def test_a_waiver_holds_a_gap_and_fails_once_the_gap_closes(self):
        untested = {"talOS/node/node_test.cc": "TEST(Node, Neutral) {}\n"}
        waiver = "REQ-SAFE-01 2026-11-01 ARCH-2 tag it\n"
        for name, files, expected in (
                ("waived gap", {**untested,
                                "tools/trace_waivers.txt": waiver}, 0),
                ("stale waiver", {"tools/trace_waivers.txt": waiver}, 1),
                ("closed TODO item", {**untested, "TODO.md": "",
                                      "tools/trace_waivers.txt": waiver}, 2),
                ("future date", {**untested, "tools/trace_waivers.txt":
                                 "REQ-SAFE-01 2026-12-01 ARCH-2\n"}, 1)):
            with self.subTest(name):
                failures, out = check(tree(**files))
                self.assertEqual(failures, expected, out)
                if expected:
                    self.assertIn("tools/trace_waivers.txt:1:", out)

    def test_quarantine_needs_a_current_dated_todo_item_and_hides_its_tags(self):
        build = ('cc_test(\n    name = "node_test",\n'
                 '    srcs = ["node_test.cc"],\n'
                 '    tags = ["manual", "quarantine"],\n)\n')
        todo = ("- [ ] **ARCH-2 — Layers are unchecked.**\n"
                "- [ ] **FLAKE-1 — `//talOS/node:node_test` fails.** "
                "Run 2026-11-10; fix or delete by {}.\n")
        for name, expiry, expected, needle in (
                ("in date", "2026-11-20", 1, "REQ-SAFE-01"),
                ("expired", "2026-11-10", 2, "expired"),
                ("too far out", "2026-12-01", 2, "more than 14 days"),
                ("no TODO item", None, 2, "without an open, dated")):
            with self.subTest(name):
                failures, out = check(tree(**{
                    "talOS/node/BUILD": build,
                    "TODO.md": todo.format(expiry) if expiry else
                               todo.splitlines()[0]}))
                self.assertEqual(failures, expected, out)
                self.assertIn(needle, out)
                # The quarantined test's tag does not count.
                self.assertIn("REQ-SAFE-01 (P0, SAFE) has no tagged test", out)

    def test_an_escaped_pipe_stays_inside_its_cell(self):
        # The form of REQ-OPS-37's row: Markdown's `\|` is a pipe inside a
        # cell, so the priority after it is still the third cell, here an
        # untested P0.
        escaped = ("| REQ-OPS-02 | A field named `alert_<error\\|warning>` "
                   "alerts. | P0 | ARCH | x | unit |\n")
        files = tree(**{"docs/REQUIREMENTS.md": catalogue(
            row("REQ-SAFE-01", "P0"), escaped)})
        failures, out = check(files)
        self.assertEqual(failures, 1, out)
        self.assertIn("REQ-OPS-02 (P0, OPS) has no tagged test", out)
        report = io.StringIO()
        trace_engine.report(sorted(files), lambda p: files.get(p, ""), TODAY, report)
        self.assertIn("REQ-OPS-02 P0 [unit]", report.getvalue())

    # REQ-DEV-30: a robot repository's tests tag talOS's rows, which its own
    # catalogue does not hold, and its check passes on exactly its own rows.
    def test_a_framework_catalogue_validates_tags_and_requires_no_tests(self):
        framework = "talos/docs/REQUIREMENTS.md"
        rows = (row("REQ-RT-06", "P0"), row("REQ-SAFE-09", "P0"))
        talos = catalogue(*rows, scope=("`talOS/nowhere`",))
        tagged = "// REQ-SAFE-01\n// REQ-RT-06\nTEST(Node, Neutral) {}\n"
        for name, files, expected, needles in (
                # The untested P0 there, REQ-SAFE-09, is no gap here, and
                # talOS's scope entry naming no directory here is not
                # checked.
                ("framework tag", {"talOS/node/node_test.cc": tagged}, 0, ()),
                ("duplicate ID", {framework: catalogue(
                    *rows, row("REQ-SAFE-01", "P1"))},
                 1, ("REQ-SAFE-01", "docs/REQUIREMENTS.md:", framework)),
                ("tag in neither", {"talOS/node/other_test.cc":
                                    "// REQ-RT-99\n"},
                 1, ("other_test.cc:1:", "REQ-RT-99",
                     f"docs/REQUIREMENTS.md or {framework}")),
                # No rows of its own: no scope table, only tags checked.
                ("no local catalogue", {"docs/REQUIREMENTS.md": None,
                                        "talOS/node/node_test.cc": tagged},
                 1, ("REQ-SAFE-01", f"not in {framework}"))):
            with self.subTest(name):
                files = tree(**{framework: talos, **files})
                out = io.StringIO()
                failures = trace_engine.check(sorted(files),
                                       lambda p, f=files: f.get(p, ""), TODAY,
                                       out, frameworks=[framework])
                self.assertEqual(failures, expected, out.getvalue())
                for needle in needles:
                    self.assertIn(needle, out.getvalue())

    # REQ-DEV-23: the repository new_robot writes passes `bazel test //...`
    # before `git init`; its trace then reads every file but Bazel's output
    # links and the talOS checkout .bazelignore keeps out.
    def test_outside_git_every_file_but_output_links_and_ignored_is_read(self):
        with tempfile.TemporaryDirectory() as root:
            for path in ("gate/node_test.py", "bazel-out/x_test.py",
                         "talos/tools/trace_test.py", ".git/x_test.py"):
                os.makedirs(os.path.dirname(os.path.join(root, path)),
                            exist_ok=True)
                open(os.path.join(root, path), "w").close()
            with open(os.path.join(root, ".bazelignore"), "w") as f:
                f.write("# a submodule of talOS\ntalos\n")
            cwd = os.getcwd()
            os.chdir(root)
            try:
                with unittest.mock.patch.dict(os.environ, {"GIT_DIR": "/nonexistent"}):
                    files = trace.tracked_files()
            finally:
                os.chdir(cwd)
        self.assertEqual(files, [".bazelignore", "gate/node_test.py"])

    def test_package_missing_from_scope_table_fails_naming_it(self):
        failures, out = check(tree(**{
            "talOS/widget/BUILD": "",
            "talOS/widget/testdata/BUILD": ""}))
        self.assertEqual(failures, 1, out)
        self.assertIn("package talOS/widget is missing", out)

    def test_cheapest_tier_is_enforced_against_bazel_lanes(self):
        # Clean tree reports cheapest tier enforced (no stale LANE-1 note).
        failures, out = check(tree())
        self.assertEqual(failures, 0, out)
        self.assertIn("cheapest tier enforced", out)
        self.assertNotIn("LANE-1", out)

        # A unit requirement tagged only in an integration test fails, naming
        # the requirement ID, required cheapest tier, and found lane.
        integ_build = (
            'cc_test(\n    name = "node_test",\n'
            '    srcs = ["node_test.cc"],\n'
            '    tags = ["integration"],\n)\n'
        )
        failures, out = check(tree(**{
            "docs/REQUIREMENTS.md": catalogue(
                row("REQ-SAFE-01", "P0", tier="unit")),
            "talOS/node/BUILD": integ_build,
        }))
        self.assertEqual(failures, 1, out)
        self.assertIn("REQ-SAFE-01", out)
        self.assertIn("`unit`", out)
        self.assertIn("integration", out)

        # A heavy test satisfies component/contract, but NOT unit.
        heavy_build = (
            'cc_test(\n    name = "node_test",\n'
            '    srcs = ["node_test.cc"],\n'
            '    tags = ["heavy"],\n)\n'
        )
        failures, out = check(tree(**{
            "docs/REQUIREMENTS.md": catalogue(
                row("REQ-SAFE-01", "P0", tier="component")),
            "talOS/node/BUILD": heavy_build,
        }))
        self.assertEqual(failures, 0, out)
        failures, out = check(tree(**{
            "docs/REQUIREMENTS.md": catalogue(
                row("REQ-SAFE-01", "P0", tier="unit")),
            "talOS/node/BUILD": heavy_build,
        }))
        self.assertEqual(failures, 1, out)
        self.assertIn("heavy", out)

        # Higher-tier composition tags remain allowed when a test at or below
        # the cheapest tier is also present.
        both_build = (
            'cc_test(\n    name = "node_test",\n'
            '    srcs = ["node_test.cc"],\n)\n'
            'cc_test(\n    name = "e2e_test",\n'
            '    srcs = ["e2e_test.cc"],\n'
            '    tags = ["e2e"],\n)\n'
        )
        failures, out = check(tree(**{
            "docs/REQUIREMENTS.md": catalogue(
                row("REQ-SAFE-01", "P0", tier="unit")),
            "talOS/node/BUILD": both_build,
            "talOS/node/e2e_test.cc": "// REQ-SAFE-01\nTEST(Node, E2e) {}\n",
        }))
        self.assertEqual(failures, 0, out)

        # An integration requirement is satisfied by either fast or integration,
        # but not e2e or manual/soak.
        for lane_tag, expected in (
                (None, 0),
                ("integration", 0),
                ("e2e", 1),
                ("manual", 1),
                ("perf", 1),
        ):
            with self.subTest(lane_tag=lane_tag):
                tags_line = (f'    tags = ["{lane_tag}"],\n'
                             if lane_tag else "")
                build = (
                    'cc_test(\n    name = "node_test",\n'
                    '    srcs = ["node_test.cc"],\n' + tags_line + ')\n'
                )
                failures, out = check(tree(**{
                    "docs/REQUIREMENTS.md": catalogue(
                        row("REQ-SAFE-01", "P0", tier="integration")),
                    "talOS/node/BUILD": build,
                }))
                self.assertEqual(failures, expected, out)

    def test_unwired_test_source_fails_closed_for_tier(self):
        # A test file not wired into any BUILD test rule has unknown lane and
        # cannot satisfy a runnable cheapest tier.
        failures, out = check(tree(**{
            "docs/REQUIREMENTS.md": catalogue(
                row("REQ-SAFE-01", "P0", tier="unit")),
            "talOS/node/BUILD": 'cc_test(\n    name = "other",\n)\n',
        }))
        self.assertEqual(failures, 1, out)
        self.assertIn("REQ-SAFE-01", out)
        self.assertIn("unknown", out)

    def test_gradlerio_studio_vitest_and_bench_tiers(self):
        # GradleRIO phoenixTest and Studio Vitest test files count as fast
        # (unit/component), and bench-only tiers skip Bazel tier enforcement.
        failures, out = check(tree(**{
            "docs/REQUIREMENTS.md": catalogue(
                row("REQ-SAFE-01", "P0", tier="unit"),
                row("REQ-SAFE-02", "P0", tier="unit"),
                row("REQ-SAFE-03", "P0",
                    tier="bench (RoboRIO build and console)"),
                scope=("`talOS/node`",)),
            "talOS/node/BUILD": (
                'cc_test(\n    name = "node_test",\n'
                '    srcs = ["node_test.cc"],\n'
                '    tags = ["e2e"],\n)\n'
            ),
            "talOS/node/node_test.cc": "// REQ-SAFE-03\nTEST(Bench, X) {}\n",
            "controller_processor/rio/src/test/cpp/Foo_test.cpp":
                "// REQ-SAFE-01\nTEST(Rio, Fast) {}\n",
            "studio/tests/view.test.tsx":
                "// REQ-SAFE-02\ntest('fast', () => {});\n",
        }))
        self.assertEqual(failures, 0, out)

    def test_tier_gap_waiver_holds_then_turns_stale(self):
        waiver = "REQ-SAFE-01 2026-11-01 ARCH-2 move to unit\n"
        integ_build = (
            'cc_test(\n    name = "node_test",\n'
            '    srcs = ["node_test.cc"],\n'
            '    tags = ["integration"],\n)\n'
        )
        # Waived tier gap passes.
        failures, out = check(tree(**{
            "docs/REQUIREMENTS.md": catalogue(
                row("REQ-SAFE-01", "P0", tier="unit")),
            "talOS/node/BUILD": integ_build,
            "tools/trace_waivers.txt": waiver,
        }))
        self.assertEqual(failures, 0, out)
        # Once moved to fast lane, the waiver is stale and fails.
        failures, out = check(tree(**{
            "docs/REQUIREMENTS.md": catalogue(
                row("REQ-SAFE-01", "P0", tier="unit")),
            "tools/trace_waivers.txt": waiver,
        }))
        self.assertEqual(failures, 1, out)
        self.assertIn("stale waiver", out)

    def test_ast_build_parsing_fails_closed_on_evasions_and_non_literals(self):
        req = catalogue(row("REQ-SAFE-01", "P0", tier="unit"))
        cases = (
            (
                "single-quoted integration tag",
                "cc_test(\n    name = 'node_test',\n"
                "    srcs = ['node_test.cc'],\n"
                "    tags = ['integration'],\n)\n",
                ("REQ-SAFE-01", "integration"),
            ),
            (
                "variable tags expression",
                'T = ["integration"]\n'
                'cc_test(\n    name = "node_test",\n'
                '    srcs = ["node_test.cc"],\n'
                '    tags = T,\n)\n',
                ("REQ-SAFE-01", "unknown"),
            ),
            (
                "select() tags expression",
                'cc_test(\n    name = "node_test",\n'
                '    srcs = ["node_test.cc"],\n'
                '    tags = select({"//conditions:default": ["integration"]}),\n)\n',
                ("REQ-SAFE-01", "unknown"),
            ),
            (
                "concatenated tags expression",
                'BASE = ["small"]\n'
                'cc_test(\n    name = "node_test",\n'
                '    srcs = ["node_test.cc"],\n'
                '    tags = BASE + ["integration"],\n)\n',
                ("REQ-SAFE-01", "unknown"),
            ),
            (
                "kwargs splat without explicit tags",
                'OPTS = {"tags": ["integration"]}\n'
                'cc_test(\n    name = "node_test",\n'
                '    srcs = ["node_test.cc"],\n'
                '    **OPTS\n)\n',
                ("REQ-SAFE-01", "unknown"),
            ),
            (
                "closing bracket inside comment in tags",
                'cc_test(\n    name = "node_test",\n'
                '    srcs = ["node_test.cc"],\n'
                '    tags = [\n'
                '        # note: ]\n'
                '        "integration",\n'
                '    ],\n)\n',
                ("REQ-SAFE-01", "integration"),
            ),
            (
                "commented-out empty tags before real integration tags",
                'cc_test(\n    name = "node_test",\n'
                '    srcs = ["node_test.cc"],\n'
                '    # tags = []\n'
                '    tags = ["integration"],\n)\n',
                ("REQ-SAFE-01", "integration"),
            ),
            (
                "commented-out srcs leaves source unwired",
                'cc_test(\n    name = "node_test",\n'
                '    # srcs = ["node_test.cc"],\n)\n',
                ("REQ-SAFE-01", "unknown"),
            ),
            (
                "non-literal srcs expression fails closed",
                'SRCS = ["node_test.cc"]\n'
                'cc_test(\n    name = "node_test",\n'
                '    srcs = SRCS,\n)\n',
                ("REQ-SAFE-01", "unknown"),
            ),
            (
                "BUILD syntax error fails closed",
                'cc_test(\n    name = "node_test",\n'
                '    srcs = ["node_test.cc",\n',
                ("cannot parse BUILD file", "REQ-SAFE-01", "unknown"),
            ),
        )
        for name, build, needles in cases:
            with self.subTest(name):
                failures, out = check(tree(**{
                    "docs/REQUIREMENTS.md": req,
                    "talOS/node/BUILD": build,
                }))
                self.assertGreaterEqual(failures, 1, out)
                for needle in needles:
                    self.assertIn(needle, out)

        # Single-quoted / comment-bracketed / concatenated quarantine tags are
        # caught by AST parsing; commented-out quarantine tags are ignored.
        for name, build in (
            (
                "single-quoted quarantine",
                "cc_test(\n    name = 'node_test',\n"
                "    srcs = ['node_test.cc'],\n"
                "    tags = ['quarantine'],\n)\n",
            ),
            (
                "comment bracket in quarantine tags",
                'cc_test(\n    name = "node_test",\n'
                '    srcs = ["node_test.cc"],\n'
                '    tags = [\n        # ]\n        "quarantine",\n    ],\n)\n',
            ),
            (
                "concatenated quarantine tags",
                'BASE = ["manual"]\n'
                'cc_test(\n    name = "node_test",\n'
                '    srcs = ["node_test.cc"],\n'
                '    tags = BASE + ["quarantine"],\n)\n',
            ),
        ):
            with self.subTest(quarantine=name):
                failures, out = check(tree(**{"talOS/node/BUILD": build}))
                self.assertEqual(failures, 2, out)
                self.assertIn("tagged quarantine without an open, dated", out)
                self.assertIn("REQ-SAFE-01 (P0, SAFE) has no tagged test", out)

        # A commented-out quarantine line does not quarantine the target.
        failures, out = check(tree(**{
            "talOS/node/BUILD": (
                'cc_test(\n    name = "node_test",\n'
                '    srcs = ["node_test.cc"],\n'
                '    # tags = ["quarantine"],\n)\n'
            ),
        }))
        self.assertEqual(failures, 0, out)

    def test_unknown_or_misspelled_cheapest_tier_fails_closed(self):
        for name, tier, needle in (
            ("misspelled unit", "unt", "`unt`"),
            ("misspelled integration", "integraton", "`integraton`"),
            ("mixed valid and misspelled", "unit + integraton",
             "`integraton`"),
            ("non-runnable plus typo", "bench + unt", "`unt`"),
            ("empty tier cell", "", "no recognized Cheapest tier"),
            ("parenthetical only", "(see docs)",
             "no recognized Cheapest tier"),
        ):
            with self.subTest(name):
                failures, out = check(tree(**{
                    "docs/REQUIREMENTS.md": catalogue(
                        row("REQ-SAFE-01", "P0", tier=tier)),
                }))
                self.assertGreaterEqual(failures, 1, out)
                self.assertIn("REQ-SAFE-01", out)
                self.assertIn(needle, out)

        # Nested parenthetical links (e.g. `bench ([BENCH.md](BENCH.md))`) are
        # stripped cleanly and pass.
        failures, out = check(tree(**{
            "docs/REQUIREMENTS.md": catalogue(
                row("REQ-SAFE-01", "P0",
                    tier="unit + integration (phoenixTest); "
                         "bench ([BENCH.md](BENCH.md))")),
        }))
        self.assertEqual(failures, 0, out)

    def test_bringup_citation_does_not_skip_cheapest_tier_for_tagged_tests(
            self):
        # The form of REQ-DEV-33's row: a P0 requirement citing BR "..." with
        # runnable Cheapest tier `unit` and only an `integration` tagged test
        # MUST fail.
        integ_build = (
            'cc_test(\n    name = "node_test",\n'
            '    srcs = ["node_test.cc"],\n'
            '    tags = ["integration"],\n)\n'
        )
        req = catalogue(
            row("REQ-SAFE-01", "P0", source='BR "Link timing"', tier="unit"))
        failures, out = check(tree(**{
            "docs/REQUIREMENTS.md": req,
            "talOS/node/BUILD": integ_build,
        }))
        self.assertEqual(failures, 1, out)
        self.assertIn("REQ-SAFE-01", out)
        self.assertIn("`unit`", out)
        self.assertIn("integration", out)

        # Adding a fast-lane test satisfies it while keeping the integration
        # test.
        both_build = (
            integ_build +
            'cc_test(\n    name = "unit_test",\n'
            '    srcs = ["unit_test.cc"],\n)\n'
        )
        failures, out = check(tree(**{
            "docs/REQUIREMENTS.md": req,
            "talOS/node/BUILD": both_build,
            "talOS/node/unit_test.cc": "// REQ-SAFE-01\nTEST(N, Fast) {}\n",
        }))
        self.assertEqual(failures, 0, out)

        # An open TODO.md citation still waives the tier gap while tracked,
        # and fails once the TODO item closes.
        todo_req = catalogue(
            row("REQ-SAFE-01", "P0", source="ARCH",
                tier="unit (gap: TODO ARCH-2)"))
        failures, out = check(tree(**{
            "docs/REQUIREMENTS.md": todo_req,
            "talOS/node/BUILD": integ_build,
        }))
        self.assertEqual(failures, 0, out)
        failures, out = check(tree(**{
            "docs/REQUIREMENTS.md": todo_req,
            "talOS/node/BUILD": integ_build,
            "TODO.md": "## Open\n",
        }))
        self.assertEqual(failures, 1, out)
        self.assertIn("REQ-SAFE-01", out)

    def test_leading_colon_src_resolves_for_lanes_and_quarantine(self):
        # Package-local `:node_test.cc` resolves for fast-lane tier checks.
        colon_build = (
            'cc_test(\n    name = "node_test",\n'
            '    srcs = [":node_test.cc"],\n)\n'
        )
        failures, out = check(tree(**{
            "docs/REQUIREMENTS.md": catalogue(
                row("REQ-SAFE-01", "P0", tier="unit")),
            "talOS/node/BUILD": colon_build,
        }))
        self.assertEqual(failures, 0, out)

        # Package-local `:node_test.cc` on a quarantined target still hides its
        # tags.
        q_build = (
            'cc_test(\n    name = "node_test",\n'
            '    srcs = [":node_test.cc"],\n'
            '    tags = ["manual", "quarantine"],\n)\n'
        )
        todo = (
            "- [ ] **ARCH-2 — Layers are unchecked.**\n"
            "- [ ] **FLAKE-1 — `//talOS/node:node_test` fails.** "
            "Fix by 2026-11-20.\n"
        )
        failures, out = check(tree(**{
            "talOS/node/BUILD": q_build,
            "TODO.md": todo,
        }))
        self.assertEqual(failures, 1, out)
        self.assertIn("REQ-SAFE-01 (P0, SAFE) has no tagged test", out)

    def test_quarantined_target_with_non_literal_srcs_fails_closed(self):
        q_build = (
            'SRCS = ["node_test.cc"]\n'
            'cc_test(\n    name = "node_test",\n'
            '    srcs = SRCS,\n'
            '    tags = ["manual", "quarantine"],\n)\n'
        )
        todo = (
            "- [ ] **ARCH-2 — Layers are unchecked.**\n"
            "- [ ] **FLAKE-1 — `//talOS/node:node_test` fails.** "
            "Fix by 2026-11-20.\n"
        )
        failures, out = check(tree(**{
            "docs/REQUIREMENTS.md": catalogue(
                row("REQ-SAFE-01", "P0", tier="bench")),
            "talOS/node/BUILD": q_build,
            "TODO.md": todo,
        }))
        self.assertGreaterEqual(failures, 1, out)
        self.assertIn("non-literal", out)

    def test_quarantine_label_requires_token_boundaries_in_todo(self):
        q_build = (
            'cc_test(\n    name = "node_test",\n'
            '    srcs = ["node_test.cc"],\n'
            '    tags = ["manual", "quarantine"],\n)\n'
        )
        # Substring matches (`node_test_extra`, `node_test2`, `node_test-slow`,
        # `foo//talOS/node:node_test`) must NOT satisfy the quarantine TODO.
        for bad_ref in (
            "`//talOS/node:node_test_extra`",
            "`//talOS/node:node_test2`",
            "`//talOS/node:node_test-slow`",
            "`foo//talOS/node:node_test`",
            "`//talOS/node:node_test.cc`",
        ):
            with self.subTest(bad_ref=bad_ref):
                todo = (
                    "- [ ] **ARCH-2 — Layers are unchecked.**\n"
                    f"- [ ] **FLAKE-1 — {bad_ref} fails.** Fix by 2026-11-20.\n"
                )
                failures, out = check(tree(**{
                    "talOS/node/BUILD": q_build,
                    "TODO.md": todo,
                }))
                self.assertEqual(failures, 2, out)
                self.assertIn("without an open, dated", out)

        # Punctuation delimiters around the exact label still match.
        for good_ref in (
            "//talOS/node:node_test.",
            "//talOS/node:node_test: fails",
            "(//talOS/node:node_test)",
        ):
            with self.subTest(good_ref=good_ref):
                todo = (
                    "- [ ] **ARCH-2 — Layers are unchecked.**\n"
                    f"- [ ] **FLAKE-1 — {good_ref} Fix by 2026-11-20.**\n"
                )
                failures, out = check(tree(**{
                    "talOS/node/BUILD": q_build,
                    "TODO.md": todo,
                }))
                self.assertEqual(failures, 1, out)
                self.assertNotIn("without an open, dated", out)

    def test_duplicate_requirement_id_row_fails_closed(self):
        # A duplicate REQ-ID in the same catalogue must fail rather than
        # silently overwriting the first row.
        dup_catalogue = catalogue(
            row("REQ-SAFE-01", "P0", tier="unit"),
            row("REQ-SAFE-01", "P2", tier="bench"),
        )
        failures, out = check(tree(**{"docs/REQUIREMENTS.md": dup_catalogue}))
        self.assertGreaterEqual(failures, 1, out)
        self.assertIn("duplicate requirement REQ-SAFE-01", out)

    def test_quarantine_variable_tags_kwargs_abs_srcs_and_bad_dates_fail_closed(
            self):
        # Quarantine tags hidden behind top-level variables, string
        # concatenation, or **kwargs splats must still be caught.
        for name, build in (
            (
                "variable_tag_list",
                'Q = ["manual", "quarantine"]\n'
                'cc_test(\n    name = "node_test",\n'
                '    srcs = ["node_test.cc"],\n'
                '    tags = Q,\n)\n',
            ),
            (
                "variable_tag_element",
                'Q = "quarantine"\n'
                'cc_test(\n    name = "node_test",\n'
                '    srcs = ["node_test.cc"],\n'
                '    tags = [Q],\n)\n',
            ),
            (
                "concatenated_tag_string",
                'cc_test(\n    name = "node_test",\n'
                '    srcs = ["node_test.cc"],\n'
                '    tags = ["quaran" + "tine"],\n)\n',
            ),
            (
                "kwargs_dict_quarantine",
                'OPTS = {"tags": ["manual", "quarantine"]}\n'
                'cc_test(\n    name = "node_test",\n'
                '    srcs = ["node_test.cc"],\n'
                '    **OPTS\n)\n',
            ),
        ):
            with self.subTest(case=name):
                failures, out = check(tree(**{"talOS/node/BUILD": build}))
                self.assertGreaterEqual(failures, 2, out)
                self.assertIn("tagged quarantine without an open, dated", out)
                self.assertIn("REQ-SAFE-01 (P0, SAFE) has no tagged test", out)

        # Repo-absolute `//pkg:file` in quarantined `srcs` must still exclude
        # that source's tags from requirement coverage.
        todo = (
            "- [ ] **ARCH-2 — Layers are unchecked.**\n"
            "- [ ] **FLAKE-1 — `//talOS/node:node_test` fails.** "
            "Fix by 2026-11-20.\n"
        )
        abs_src_build = (
            'cc_test(\n    name = "node_test",\n'
            '    srcs = ["//talOS/node:node_test.cc"],\n'
            '    tags = ["manual", "quarantine"],\n)\n'
        )
        failures, out = check(tree(**{
            "talOS/node/BUILD": abs_src_build,
            "TODO.md": todo,
        }))
        self.assertEqual(failures, 1, out)
        self.assertIn("REQ-SAFE-01 (P0, SAFE) has no tagged test", out)

        # An invalid calendar date in a quarantine TODO entry must fail cleanly
        # rather than crashing with ValueError.
        bad_date_todo = (
            "- [ ] **ARCH-2 — Layers are unchecked.**\n"
            "- [ ] **FLAKE-1 — `//talOS/node:node_test` fails.** "
            "Fix by 2026-02-30.\n"
        )
        q_build = (
            'cc_test(\n    name = "node_test",\n'
            '    srcs = ["node_test.cc"],\n'
            '    tags = ["manual", "quarantine"],\n)\n'
        )
        failures, out = check(tree(**{
            "talOS/node/BUILD": q_build,
            "TODO.md": bad_date_todo,
        }))
        self.assertGreaterEqual(failures, 2, out)
        self.assertIn("invalid", out.lower())

        # A fenced code block containing `## Foo` inside Catalogue must not
        # stop parsing subsequent requirements.
        fenced_cat = (
            "# Requirements\n\n## Catalogue\n\n"
            "```markdown\n## Not a section\n```\n\n"
            + HEADER
            + row("REQ-SAFE-01", "P0")
            + row("REQ-SAFE-98", "P0")
            + "\n## Package scope\n\n| Package | Serves |\n|---|---|\n"
            "| `talOS/node` | REQ-SAFE-01 |\n"
        )
        failures, out = check(tree(**{"docs/REQUIREMENTS.md": fenced_cat}))
        self.assertEqual(failures, 1, out)
        self.assertIn("REQ-SAFE-98", out)

    # BR "..." and BENCH.md references in the Source/Doc column
    # (such as REQ-SAFE-44 and REQ-DEV-33) or alongside a runnable Cheapest
    # tier must never silently exempt a requirement from needing tagged tests.
    def test_doc_column_and_runnable_tier_citations_do_not_exempt_tests(self):
        cases = (
            ("doc_column_bench_with_component_tier",
             row("REQ-SAFE-44", "P0",
                 source='code Foo.cpp; BENCH.md "Loop stall check"',
                 tier="component"),
             "REQ-SAFE-44"),
            ("doc_column_bringup_with_unit_tier",
             row("REQ-DEV-33", "P0",
                 source='RULES 4; BR "Link timing"; TEST §9',
                 tier="unit"),
             "REQ-DEV-33"),
            ("doc_column_bringup_even_with_non_runnable_tier",
             row("REQ-SAFE-45", "P0",
                 source='BR "Link timing"',
                 tier="bringup"),
             "REQ-SAFE-45"),
            ("doc_column_bench_even_with_non_runnable_tier",
             row("REQ-SAFE-46", "P0",
                 source="BENCH.md loop stall check",
                 tier="bench"),
             "REQ-SAFE-46"),
            ("runnable_plus_bench_citation_in_tier",
             row("REQ-RT-24", "P0",
                 tier="unit + bench (BENCH.md loop stall check)"),
             "REQ-RT-24"),
        )
        for name, extra_row, req_id in cases:
            with self.subTest(name=name):
                failures, out = check(tree(**{
                    "docs/REQUIREMENTS.md": catalogue(
                        row("REQ-SAFE-01", "P0"), extra_row),
                }))
                self.assertEqual(failures, 1, out)
                self.assertIn(f"{req_id} (P0,", out)
                self.assertIn("has no tagged test", out)

        # A purely non-runnable Cheapest tier citing a real BRINGUP.md or
        # BENCH.md heading in the Cheapest tier column itself passes.
        failures, out = check(tree(**{
            "docs/REQUIREMENTS.md": catalogue(
                row("REQ-SAFE-01", "P0"),
                row("REQ-SAFE-50", "P0", tier='bringup (BR "Link timing")'),
                row("REQ-SAFE-51", "P0",
                    tier="bench (BENCH.md loop stall check)")),
        }))
        self.assertEqual(failures, 0, out)

    def test_quarantine_tracks_aug_assign_mutating_calls_aliases_and_order(
            self):
        # Statement-order evaluation catches quarantine tags introduced via
        # `+=`, `.append()` (both Expr and non-Expr), post-call reassignment,
        # and fails closed on aliased or subscript-mutated bindings.
        for name, build in (
            (
                "aug_assign_quarantine",
                'TAGS = []\n'
                'TAGS += ["quarantine"]\n'
                'cc_test(\n    name = "node_test",\n'
                '    srcs = ["node_test.cc"],\n'
                '    tags = TAGS,\n)\n',
            ),
            (
                "append_quarantine",
                'TAGS = []\n'
                'TAGS.append("quarantine")\n'
                'cc_test(\n    name = "node_test",\n'
                '    srcs = ["node_test.cc"],\n'
                '    tags = TAGS,\n)\n',
            ),
            (
                "assign_append_quarantine",
                'TAGS = []\n'
                '_ = TAGS.append("quarantine")\n'
                'cc_test(\n    name = "node_test",\n'
                '    srcs = ["node_test.cc"],\n'
                '    tags = TAGS,\n)\n',
            ),
            (
                "reassigned_after_call",
                'TAGS = ["quarantine"]\n'
                'cc_test(\n    name = "node_test",\n'
                '    srcs = ["node_test.cc"],\n'
                '    tags = TAGS,\n)\n'
                'TAGS = []\n',
            ),
            (
                "aliased_append_fails_closed",
                'TAGS = ["fast"]\n'
                'A = TAGS\n'
                'A.append("quarantine")\n'
                'cc_test(\n    name = "node_test",\n'
                '    srcs = ["node_test.cc"],\n'
                '    tags = TAGS,\n)\n',
            ),
            (
                "subscript_mutation_fails_closed",
                'TAGS = ["fast"]\n'
                'TAGS[0] = "quarantine"\n'
                'cc_test(\n    name = "node_test",\n'
                '    srcs = ["node_test.cc"],\n'
                '    tags = TAGS,\n)\n',
            ),
            (
                "contained_list_subscript_append_fails_closed",
                'TAGS = ["fast"]\n'
                'BOX = [TAGS]\n'
                'BOX[0].append("quarantine")\n'
                'cc_test(\n    name = "node_test",\n'
                '    srcs = ["node_test.cc"],\n'
                '    tags = TAGS,\n)\n',
            ),
            (
                "binop_contained_list_item_append_fails_closed",
                'TAGS = ["fast"]\n'
                'BOX = [TAGS] + []\n'
                'ITEM = BOX[0]\n'
                'ITEM.append("quarantine")\n'
                'cc_test(\n    name = "node_test",\n'
                '    srcs = ["node_test.cc"],\n'
                '    tags = TAGS,\n)\n',
            ),
            (
                "post_insert_dict_subscript_fails_closed",
                'TAGS = ["fast"]\n'
                'BOX = {}\n'
                'BOX["k"] = TAGS\n'
                'BOX["k"].append("quarantine")\n'
                'cc_test(\n    name = "node_test",\n'
                '    srcs = ["node_test.cc"],\n'
                '    tags = TAGS,\n)\n',
            ),
            (
                "post_insert_list_append_fails_closed",
                'TAGS = ["fast"]\n'
                'BOX = []\n'
                'BOX.append(TAGS)\n'
                'BOX[0].append("quarantine")\n'
                'cc_test(\n    name = "node_test",\n'
                '    srcs = ["node_test.cc"],\n'
                '    tags = TAGS,\n)\n',
            ),
            (
                "ifexp_bare_name_alias_fails_closed",
                'TAGS = ["fast"]\n'
                'ALIAS = TAGS if True else ["fast"]\n'
                'ALIAS.append("quarantine")\n'
                'cc_test(\n    name = "node_test",\n'
                '    srcs = ["node_test.cc"],\n'
                '    tags = TAGS,\n)\n',
            ),
            (
                "dict_call_container_fails_closed",
                'TAGS = ["fast"]\n'
                'BOX = dict(k = TAGS)\n'
                'BOX["k"].append("quarantine")\n'
                'cc_test(\n    name = "node_test",\n'
                '    srcs = ["node_test.cc"],\n'
                '    tags = TAGS,\n)\n',
            ),
        ):
            with self.subTest(case=name):
                failures, out = check(tree(**{"talOS/node/BUILD": build}))
                self.assertGreaterEqual(failures, 2, out)
                self.assertIn("tagged quarantine without an open, dated", out)
                self.assertIn("REQ-SAFE-01 (P0, SAFE) has no tagged test", out)


UNATTACHED_CC = {
    "file header": "// REQ-SAFE-01: this file\n\nTEST(Node, Neutral) {}\n",
    "note between tests": ("TEST(Node, A) {}\n\n// REQ-SAFE-01\n\n"
                           "TEST(Node, B) {}\n"),
    "helper": ("// REQ-SAFE-01\nvoid Helper() {}\n"
               "TEST(Node, Neutral) { Helper(); }\n"),
    "after the last test": "TEST(Node, Neutral) {}\n// REQ-SAFE-01\n",
    "inside a body": ("TEST(Node, Neutral) {\n  // REQ-SAFE-01\n"
                      "  EXPECT_TRUE(true);\n}\n"),
    "disabled name": "// REQ-SAFE-01\nTEST(Node, DISABLED_Neutral) {}\n",
    "disabled suite": "// REQ-SAFE-01\nTEST_F(DISABLED_Node, Neutral) {}\n",
    "if 0": "#if 0\n// REQ-SAFE-01\nTEST(Node, Neutral) {}\n#endif\n",
    "skipped first": ("// REQ-SAFE-01\nTEST(Node, Neutral) {\n"
                      "  GTEST_SKIP() << \"later\";\n}\n"),
}
ATTACHED_CC = {
    "stacked": ("// REQ-RT-01: why\n// REQ-SAFE-01, REQ-OPS-01: why,\n"
                "// at length.\nTEST(Node, Neutral) {}\n"),
    "fixture test": "// REQ-SAFE-01\nTEST_F(NodeTest, Neutral) {}\n",
    "wrapped head": ("// REQ-SAFE-01\nTYPED_TEST(\n    NodeTest,\n"
                     "    Neutral) {}\n"),
    "else of if 0": ("#if 0\n#else\n// REQ-SAFE-01\nTEST(Node, Neutral) {}\n"
                     "#endif\n"),
    "fixture class": ("// REQ-SAFE-01\nclass Neutral : public "
                      "::testing::TestWithParam<bool> {};\n"
                      "TEST_P(Neutral, Holds) {}\n"),
    "platform guard": ("#ifdef __linux__\n// REQ-SAFE-01\nTEST(Node, Epoll) {}\n"
                       "#endif\n"),
    "defined guard": ("#if defined(__APPLE__)  // macOS\n// REQ-SAFE-01\n"
                      "TEST(Node, Mach) {}\n#endif\n"),
    "after a digit separator": ("TEST(Node, A) { int x = 1'000; }\n"
                                "// REQ-SAFE-01\nTEST(Node, B) {}\n"),
    "after a raw string": ('TEST(Node, A) { auto s = R"x(")x"; }\n'
                           "// REQ-SAFE-01\nTEST(Node, B) {}\n"),
    "derived fixture overrides skipping SetUp": (
        "class Base : public ::testing::Test {\n"
        "  void SetUp() override { GTEST_SKIP(); }\n};\n"
        "class Derived : public Base {\n"
        "  void SetUp() override {}\n};\n"
        "// REQ-SAFE-01\nTEST_F(Derived, Holds) {}\n"),
    "derived fixture calls skipping Base::SetUp() under #if 0": (
        "class Base : public ::testing::Test {\n"
        "  void SetUp() override { GTEST_SKIP(); }\n};\n"
        "class Derived : public Base {\n"
        "  void SetUp() override {\n"
        "#if 0\n"
        "    Base::SetUp();\n"
        "#endif\n"
        "  }\n};\n"
        "// REQ-SAFE-01\nTEST_F(Derived, Holds) {}\n"),
}
UNATTACHED_PY = {
    "module docstring": ('"""Tests.\n\nREQ-SAFE-01\n"""\n\n\n'
                         "def test_x():\n    pass\n"),
    "helper": "# REQ-SAFE-01\ndef helper():\n    pass\n",
    "string": ('def test_x():\n    text = """\n# REQ-SAFE-01\n"""\n'),
    "constant": "# REQ-SAFE-01\nLIMIT = 5\n",
    "skip": ("import unittest\n\n\n# REQ-SAFE-01\n@unittest.skip('later')\n"
             "def test_x():\n    pass\n"),
    "skipTest": ("# REQ-SAFE-01\ndef test_x(self):\n"
                 "    self.skipTest('later')\n"),
    "blank line": "# REQ-SAFE-01\n\ndef test_x():\n    pass\n",
}
PY_CASE = "import unittest\n\n\nclass T(unittest.TestCase):\n\n"
ATTACHED_PY = {
    "comment": PY_CASE + "    # REQ-SAFE-01\n    def test_x(self):\n"
                         "        pass\n",
    "above decorators": (PY_CASE + "    # REQ-SAFE-01\n"
                         "    @unittest.skipIf(False, 'never')\n"
                         "    def test_x(self):\n        pass\n"),
    "test docstring": (PY_CASE + '    def test_x(self):\n        """Does it.'
                       '\n\n        REQ-SAFE-01\n        """\n'),
    "TestCase class": ("import unittest\n\n\n# REQ-SAFE-01\n"
                       "class Neutral(unittest.TestCase):\n"
                       "    def test_x(self):\n        pass\n"),
    "platform guard": (
        "import sys\n" + PY_CASE + "    # REQ-SAFE-01\n"
        "    @unittest.skipUnless(sys.platform.startswith('linux') or\n"
        "                         sys.platform == 'darwin', 'POSIX')\n"
        "    def test_x(self):\n        pass\n"),
    "inherited from a mixin": (
        "import unittest\n\n\nclass Checks:\n\n    # REQ-SAFE-01\n"
        "    def test_x(self):\n        pass\n\n\n"
        "class T(Checks, unittest.TestCase):\n    pass\n"),
    "aliased TestCase": (
        "from unittest import TestCase as Case\n\n\nclass T(Case):\n\n"
        "    # REQ-SAFE-01\n    def test_x(self):\n        pass\n"),
    "platform if": (
        "import sys\nimport unittest\n\nif sys.platform == 'linux':\n"
        "    class T(unittest.TestCase):\n\n        # REQ-SAFE-01\n"
        "        def test_x(self):\n            pass\n"),
    "method": ("import unittest\n\n\nclass Neutral(unittest.TestCase):\n\n"
               "    # REQ-SAFE-01\n    async def test_x(self):\n"
               "        pass\n"),
}
UNATTACHED_TS = {
    "file header": "// REQ-SAFE-01\n\nimport {test} from 'node:test';\n",
    "skip": "// REQ-SAFE-01\ntest.skip('x', () => {});\n",
    "x prefix": "// REQ-SAFE-01\nxit('x', () => {});\n",
    "skip option": "// REQ-SAFE-01\ntest('x', {skip: true}, () => {});\n",
}
ATTACHED_TS = {
    "test": "// REQ-SAFE-01\ntest('x', () => {});\n",
    "skip false": "// REQ-SAFE-01\ntest('x', {skip: false}, () => {});\n",
    "skip 0": "// REQ-SAFE-01\ntest('x', {skip: 0, todo: ''}, () => {});\n",
    "if (true)": "if (true) {\n  // REQ-SAFE-01\n  test('x', () => {});\n}\n",
    "other option": "// REQ-SAFE-01\ntest('x', {timeout: 5}, () => {});\n",
    "named callback": "// REQ-SAFE-01\ntest('x', check);\n",
    "after a skipped sibling": ("describe('s', () => {\n"
                                "  it.skip('a', () => {});\n"
                                "  // REQ-SAFE-01\n  it('b', () => {});\n"
                                "});\n"),
    "it": "// REQ-SAFE-01\n  it('x', () => {});\n",
    "describe": "// REQ-SAFE-01\ndescribe('x', () => {});\n",
    "true && test": "// REQ-SAFE-01\ntrue && test('x', () => {});\n",
    "other.skip() in body": (
        "// REQ-SAFE-01\ntest('x', (t) => {\n  other.skip();\n});\n"),
}

# Cases that never run, each with a tag directly above it: (file, source,
# a word of the reason the check prints). None may hold its tag.
NEVER_RUN = {
    # Python, as unittest collects.
    "method of a skipped class": (
        "a/node_test.py",
        "import unittest\n\n\n@unittest.skip('later')\n"
        "class T(unittest.TestCase):\n\n    # REQ-SAFE-01\n"
        "    def test_x(self):\n        pass\n", "unittest.skip"),
    "method of a skipped base": (
        "a/node_test.py",
        "import unittest\n\n\n@unittest.skip('later')\n"
        "class Base(unittest.TestCase):\n    pass\n\n\nclass T(Base):\n\n"
        "    # REQ-SAFE-01\n    def test_x(self):\n        pass\n",
        "unittest.skip"),
    "nested test function": (
        "a/node_test.py",
        PY_CASE + "    def test_a(self):\n        # REQ-SAFE-01\n"
        "        def test_inner():\n            pass\n", "no test runner"),
    "module-level function": (
        "a/node_test.py",
        "import unittest\n\n\n# REQ-SAFE-01\ndef test_x():\n    pass\n\n\n"
        "if __name__ == '__main__':\n    unittest.main()\n", "module-level"),
    "helper named test-something": (
        "a/node_test.py", "# REQ-SAFE-01\ndef testdata_dir():\n    pass\n",
        "module-level"),
    "method of a plain class": (
        "a/node_test.py",
        "class Helper:\n\n    # REQ-SAFE-01\n    def test_x(self):\n"
        "        pass\n", "not a unittest.TestCase"),
    "Test-named plain class": (
        "a/node_test.py",
        "# REQ-SAFE-01\nclass TestHelper:\n    def test_x(self):\n"
        "        pass\n", "not a module-level"),
    "skip under an alias": (
        "a/node_test.py",
        "from unittest import skip as s\n" + PY_CASE +
        "    # REQ-SAFE-01\n    @s('later')\n    def test_x(self):\n"
        "        pass\n", "@s"),
    "module alias": (
        "a/node_test.py",
        "import unittest as ut\n\n\nclass T(ut.TestCase):\n\n"
        "    # REQ-SAFE-01\n    @ut.expectedFailure\n"
        "    def test_x(self):\n        pass\n", "expectedFailure"),
    "assigned alias": (
        "a/node_test.py",
        "import unittest\n\nlater = unittest.skip\n\n\n"
        "class T(unittest.TestCase):\n\n    # REQ-SAFE-01\n"
        "    @later('x')\n    def test_x(self):\n        pass\n", "@later"),
    "skipIf true": (
        "a/node_test.py",
        PY_CASE + "    # REQ-SAFE-01\n    @unittest.skipIf(True, 'x')\n"
        "    def test_x(self):\n        pass\n", "always skips"),
    "def under if False": (
        "a/node_test.py",
        "import unittest\n\nif False:\n    class T(unittest.TestCase):\n\n"
        "        # REQ-SAFE-01\n        def test_x(self):\n"
        "            pass\n", "never true"),
    "deleted class": (
        "a/node_test.py",
        PY_CASE + "    # REQ-SAFE-01\n    def test_x(self):\n        pass\n"
        "\n\ndel T\n", "deleted"),
    "method defined twice": (
        "a/node_test.py",
        PY_CASE + "    # REQ-SAFE-01\n    def test_x(self):\n        pass\n\n"
        "    def test_x(self):\n        pass\n", "defined again"),
    "setUpClass skips": (
        "a/node_test.py",
        PY_CASE + "    @classmethod\n    def setUpClass(cls):\n"
        "        raise unittest.SkipTest('x')\n\n    # REQ-SAFE-01\n"
        "    def test_x(self):\n        pass\n", "setUpClass"),
    # TypeScript.
    "it inside describe.skip": (
        "a/node.test.ts",
        "describe.skip('s', () => {\n  // REQ-SAFE-01\n"
        "  it('x', () => {});\n});\n", "disabled call on line 1"),
    "it inside describe.skipIf": (
        "a/node.test.ts",
        "describe.skipIf(process.env.CI)('s', () => {\n  // REQ-SAFE-01\n"
        "  it('x', () => {});\n});\n", "disabled call"),
    "it inside a skipped describe": (
        "a/node.test.ts",
        "describe('s', {skip: true}, () => {\n  // REQ-SAFE-01\n"
        "  it('x', () => {});\n});\n", "disabled case on line 1"),
    "skip option on the next line": (
        "a/node.test.ts",
        "// REQ-SAFE-01\ntest('x',\n  {skip: true},\n  () => {});\n",
        "`skip`"),
    "quoted skip option": (
        "a/node.test.ts",
        "// REQ-SAFE-01\ntest('x', {'skip': true}, () => {});\n", "`skip`"),
    "todo option": (
        "a/node.test.ts",
        "// REQ-SAFE-01\ntest('x', {todo: 'later'}, () => {});\n", "`todo`"),
    "options in a variable": (
        "a/node.test.ts",
        "// REQ-SAFE-01\ntest('x', options, () => {});\n", "variable"),
    "spread options": (
        "a/node.test.ts",
        "// REQ-SAFE-01\ntest('x', {...options}, () => {});\n", "spread"),
    "it in a template literal": (
        "a/node.test.ts",
        "const s = `\n// REQ-SAFE-01\nit('x', () => {});\n`;\n", None),
    # C++.
    "if 0 with a comment": (
        "a/node_test.cc",
        "#if 0  // off\n// REQ-SAFE-01\nTEST(Node, Neutral) {}\n#endif\n",
        "literal condition"),
    "if false": (
        "a/node_test.cc",
        "#if false\n// REQ-SAFE-01\nTEST(Node, Neutral) {}\n#endif\n",
        "literal condition"),
    "elif 0": (
        "a/node_test.cc",
        "#ifdef X\n#elif (0)\n// REQ-SAFE-01\nTEST(Node, Neutral) {}\n"
        "#endif\n", "literal condition"),
    "else of if 1": (
        "a/node_test.cc",
        "#if 1\n#else\n// REQ-SAFE-01\nTEST(Node, Neutral) {}\n#endif\n",
        "literal condition"),
    "skip after a statement": (
        "a/node_test.cc",
        "// REQ-SAFE-01\nTEST(Node, Neutral) {\n  Start();\n"
        "  if (Slow()) { Wait(); }\n#if 1\n#endif\n"
        "  GTEST_SKIP() << \"later\";\n}\n", "unconditionally"),
    "skipTest after a statement": (
        "a/node_test.py",
        PY_CASE + "    # REQ-SAFE-01\n    def test_x(self):\n"
        "        self.start()\n        with self.subTest('a'):\n"
        "            self.skipTest('later')\n", "always runs"),
    "pytest.skip": (
        "a/node_test.py",
        "import pytest\n" + PY_CASE + "    # REQ-SAFE-01\n"
        "    def test_x(self):\n        pytest.skip('later')\n",
        "always runs"),
    "test under if (false)": (
        "a/node.test.ts",
        "if (false) {\n  // REQ-SAFE-01\n  test('x', () => {});\n}\n",
        "`if` on line 1 that never runs"),
    "test in the else of if (true)": (
        "a/node.test.ts",
        "if (true) {\n} else\n  // REQ-SAFE-01\n  test('x', () => {});\n",
        "never runs"),
    "TEST in a raw string": (
        "a/node_test.cc",
        'const char* k = R"(\n// REQ-SAFE-01\nTEST(Node, Neutral) {}\n)";\n',
        None),
    "TEST in a block comment": (
        "a/node_test.cc",
        "/*\n// REQ-SAFE-01\nTEST(Node, Neutral) {}\n*/\n", None),
    "listener class": (
        "a/node_test.cc",
        "// REQ-SAFE-01\nclass L : public testing::EmptyTestEventListener "
        "{};\n", None),
    "fixture no test uses": (
        "a/node_test.cc",
        "// REQ-SAFE-01\nclass F : public ::testing::Test {};\n"
        "TEST(Other, X) {}\n", "suite of no live"),
    "fixture SetUp skips unconditionally": (
        "a/node_test.cc",
        "class F : public ::testing::Test {\n"
        "  void SetUp() override { GTEST_SKIP(); }\n};\n"
        "// REQ-SAFE-01\nTEST_F(F, X) {}\n", "SetUp"),
    "derived fixture inherits skipping SetUp": (
        "a/node_test.cc",
        "class Base : public ::testing::Test {\n"
        "  void SetUp() override { GTEST_SKIP(); }\n};\n"
        "class Derived : public Base {};\n"
        "// REQ-SAFE-01\nTEST_F(Derived, X) {}\n", "SetUp"),
    "fixture SetUpTestSuite skips unconditionally": (
        "a/node_test.cc",
        "class F : public ::testing::Test {\n"
        "  static void SetUpTestSuite() { GTEST_SKIP(); }\n};\n"
        "// REQ-SAFE-01\nTEST_F(F, X) {}\n", "SetUpTestSuite"),
    "node:test t.skip() unconditionally": (
        "a/node.test.ts",
        "// REQ-SAFE-01\ntest('x', (t) => {\n  t.skip('later');\n});\n",
        "t.skip()"),
    "node:test expression-arrow t.skip()": (
        "a/node.test.ts",
        "// REQ-SAFE-01\ntest('x', (t) => t.skip());\n", "t.skip()"),
    "TS false && test()": (
        "a/node.test.ts",
        "// REQ-SAFE-01\nfalse && test('x', () => {});\n", "&&"),
    "TS false && on previous line": (
        "a/node.test.ts",
        "false &&\n// REQ-SAFE-01\ntest('x', () => {});\n", "&&"),
    "TS test inside false && describe()": (
        "a/node.test.ts",
        "false && describe('s', () => {\n  // REQ-SAFE-01\n"
        "  test('x', () => {});\n});\n", "disabled case on line 1"),
    "TS true || test()": (
        "a/node.test.ts",
        "// REQ-SAFE-01\ntrue || test('x', () => {});\n", "||"),
    "TS false && parenthesized test()": (
        "a/node.test.ts",
        "false && (\n  // REQ-SAFE-01\n  test('x', () => {})\n);\n", "&&"),
    "fixture out-of-line SetUp skips unconditionally": (
        "a/node_test.cc",
        "class F : public ::testing::Test { void SetUp() override; };\n"
        "void F::SetUp() { GTEST_SKIP(); }\n"
        "// REQ-SAFE-01\nTEST_F(F, X) {}\n", "SetUp"),
    "derived fixture calls Base::SetUp() that skips": (
        "a/node_test.cc",
        "class Base : public ::testing::Test {\n"
        "  void SetUp() override { GTEST_SKIP(); }\n};\n"
        "class Derived : public Base {\n"
        "  void SetUp() override { Base::SetUp(); }\n};\n"
        "// REQ-SAFE-01\nTEST_F(Derived, X) {}\n", "SetUp"),
    "node:test ASI-preceded indented t.skip()": (
        "a/node.test.ts",
        "// REQ-SAFE-01\ntest('asi', (t) => {\n"
        "  const x = 1\n  t.skip('always')\n});\n", "t.skip()"),
    "node:test TS typed arrow return type t.skip()": (
        "a/node.test.ts",
        "// REQ-SAFE-01\ntest('x', (t: TestContext): void => {\n"
        "  t.skip('later');\n});\n", "t.skip()"),
    "node:test TS async Promise<void> arrow t.skip()": (
        "a/node.test.ts",
        "// REQ-SAFE-01\ntest('x', async (t: TestContext): Promise<void> => {\n"
        "  t.skip('later');\n});\n", "t.skip()"),
    "node:test TS typed function return type t.skip()": (
        "a/node.test.ts",
        "// REQ-SAFE-01\ntest('x', function (t: TestContext): void {\n"
        "  t.skip('later');\n});\n", "t.skip()"),
    "TS test inside false && (describe())": (
        "a/node.test.ts",
        "false && (describe('dead', () => {\n  // REQ-SAFE-01\n"
        "  test('dead', () => {});\n}));\n", "disabled case on line 1"),
    "TS test inside true || (describe())": (
        "a/node.test.ts",
        "true || (describe('dead', () => {\n  // REQ-SAFE-01\n"
        "  test('dead', () => {});\n}));\n", "disabled case on line 1"),
}


# Cases that run or skip on a condition decided at run time, each with a tag
# directly above it: (file, source, a word of the reason --report prints).
# Each holds its tag, marked as one that may skip.
MAY_SKIP = {
    "conditional GTEST_SKIP": (
        "a/node_test.cc",
        "// REQ-SAFE-01\nTEST(Node, Neutral) {\n"
        "  if (Slow()) GTEST_SKIP();\n}\n", "line 3 is conditional"),
    "GTEST_SKIP in a block": (
        "a/node_test.cc",
        "// REQ-SAFE-01\nTEST(Node, Neutral) {\n  if (Slow()) {\n"
        "    GTEST_SKIP();\n  }\n}\n", "conditional"),
    "GTEST_SKIP under a build guard": (
        "a/node_test.cc",
        "// REQ-SAFE-01\nTEST(Node, Neutral) {\n"
        "#if defined(__SANITIZE_ADDRESS__)\n  GTEST_SKIP() << \"asan\";\n"
        "#endif\n}\n", "conditional"),
    "skipUnless on an unknown condition": (
        "a/node_test.py",
        "import shutil\n" + PY_CASE + "    # REQ-SAFE-01\n"
        "    @unittest.skipUnless(shutil.which('git'), 'x')\n"
        "    def test_x(self):\n        pass\n", "decided at run time"),
    "pytest skipif on an unknown condition": (
        "a/node_test.py",
        "import pytest\nimport shutil\n" + PY_CASE + "    # REQ-SAFE-01\n"
        "    @pytest.mark.skipif(not shutil.which('git'), reason='x')\n"
        "    def test_x(self):\n        pass\n", "decided at run time"),
    "conditional skipTest": (
        "a/node_test.py",
        PY_CASE + "    # REQ-SAFE-01\n    def test_x(self):\n"
        "        if self.slow():\n            self.skipTest('later')\n",
        "conditional skip on line 9"),
    "conditional skip in setUpClass": (
        "a/node_test.py",
        PY_CASE + "    @classmethod\n    def setUpClass(cls):\n"
        "        if cls.slow():\n            raise unittest.SkipTest('x')\n\n"
        "    # REQ-SAFE-01\n    def test_x(self):\n        pass\n",
        "setUpClass"),
    "skip option decided at run time": (
        "a/node.test.ts",
        "// REQ-SAFE-01\ntest('x',\n"
        "     {skip: GLB ? false : 'unset, set it'},\n     () => {});\n",
        "`skip` option"),
    "skip option from a variable": (
        "a/node.test.ts",
        "// REQ-SAFE-01\ntest('x', {skip}, () => {});\n", "`skip` option"),
    "test under a run-time if": (
        "a/node.test.ts",
        "if (process.env.GLB) {\n  // REQ-SAFE-01\n  test('x', () => {});\n"
        "}\n", "`if` on line 1"),
    "it inside a describe that may skip": (
        "a/node.test.ts",
        "describe('s', {skip: !GLB}, () => {\n  // REQ-SAFE-01\n"
        "  it('x', () => {});\n});\n", "case on line 1"),
    "conditional GTEST_SKIP in fixture SetUp": (
        "a/node_test.cc",
        "class F : public ::testing::Test {\n"
        "  void SetUp() override { if (Slow()) GTEST_SKIP(); }\n};\n"
        "// REQ-SAFE-01\nTEST_F(F, X) {}\n", "SetUp"),
    "conditional GTEST_SKIP in derived fixture SetUp": (
        "a/node_test.cc",
        "class Base : public ::testing::Test {\n"
        "  void SetUp() override { if (Slow()) GTEST_SKIP(); }\n};\n"
        "class Derived : public Base {};\n"
        "// REQ-SAFE-01\nTEST_F(Derived, X) {}\n", "SetUp"),
    "conditional t.skip() in node:test": (
        "a/node.test.ts",
        "// REQ-SAFE-01\ntest('x', async (t) => {\n"
        "  if (slow) { t.skip('host'); return; }\n});\n",
        "t.skip() on line 3 is conditional"),
    "TS cond && test()": (
        "a/node.test.ts",
        "// REQ-SAFE-01\nprocess.env.CI && test('x', () => {});\n", "&&"),
    "TS test inside cond && describe()": (
        "a/node.test.ts",
        "process.env.CI && describe('s', () => {\n  // REQ-SAFE-01\n"
        "  test('x', () => {});\n});\n", "case on line 1"),
    "derived fixture calls skipping Base::SetUp() under #ifdef": (
        "a/node_test.cc",
        "class Base : public ::testing::Test {\n"
        "  void SetUp() override { GTEST_SKIP(); }\n};\n"
        "class Derived : public Base {\n"
        "  void SetUp() override {\n"
        "#ifdef __APPLE__\n"
        "    Base::SetUp();\n"
        "#endif\n"
        "  }\n};\n"
        "// REQ-SAFE-01\nTEST_F(Derived, X) {}\n", "SetUp"),
    "node:test t.skip() under multi-line if": (
        "a/node.test.ts",
        "// REQ-SAFE-01\ntest('x', (t) => {\n"
        "  if (a\n      && b)\n"
        "    t.skip('cond');\n});\n", "conditional"),
    "node:test t.skip() under for loop without braces": (
        "a/node.test.ts",
        "// REQ-SAFE-01\ntest('x', (t) => {\n"
        "  for (let i = 0; i < n; i++)\n"
        "    t.skip('cond');\n});\n", "conditional"),
}


class TagAttachmentTest(unittest.TestCase):
    """REQ-DEV-45: a tag counts only on the test case it is attached to."""

    def tags(self, path, text):
        return {(number, attached) for _, number, req_id, attached
                in trace_engine.find_tags([path], lambda _: text)
                if req_id == "REQ-SAFE-01"}

    def test_each_language_attaches_tags_only_to_a_live_test_case(self):
        for path, cases, attached in (
                ("a/node_test.cc", UNATTACHED_CC, False),
                ("a/node_test.cc", ATTACHED_CC, True),
                ("a/node_test.py", UNATTACHED_PY, False),
                ("a/node_test.py", ATTACHED_PY, True),
                ("a/node.test.ts", UNATTACHED_TS, False),
                ("a/node.test.ts", ATTACHED_TS, True)):
            for name, text in cases.items():
                with self.subTest(path=path, case=name):
                    found = self.tags(path, text)
                    self.assertTrue(found, text)
                    self.assertEqual({a for _, a in found}, {attached}, text)

    # A case that never runs (skipped, disabled, compiled out, or one the
    # runner does not collect) holds no tag, and the check says why.
    def test_a_case_that_never_runs_holds_no_tag(self):
        for name, (path, text, why) in NEVER_RUN.items():
            with self.subTest(case=name):
                reasons = {}
                found = {attached for _, _, req_id, attached
                         in trace_engine.find_tags([path], lambda _: text, reasons)
                         if req_id == "REQ-SAFE-01"}
                self.assertEqual(found, {False}, text)
                if why:
                    self.assertIn(why, " ".join(reasons.values()), text)

    # A case whose skip is decided at run time (a host's tool, an
    # environment variable) holds its tag, which --report marks as one that
    # may skip; a case that always runs is never marked.
    def test_a_case_that_may_skip_holds_its_tag_marked(self):
        for name, (path, text, why) in MAY_SKIP.items():
            with self.subTest(case=name):
                may_skip = {}
                found = {attached for _, _, req_id, attached
                         in trace_engine.find_tags([path], lambda _: text, {},
                                            may_skip)
                         if req_id == "REQ-SAFE-01"}
                self.assertEqual(found, {True}, text)
                self.assertIn(why, " ".join(may_skip.values()), text)
        for path, cases in (("a/node_test.cc", ATTACHED_CC),
                            ("a/node_test.py", ATTACHED_PY),
                            ("a/node.test.ts", ATTACHED_TS)):
            for name, text in cases.items():
                with self.subTest(path=path, case=name):
                    may_skip = {}
                    trace_engine.find_tags([path], lambda _: text, {}, may_skip)
                    self.assertEqual(may_skip, {}, text)

    # A row the check must verify is not proven by cases that may all skip
    # at run time; one case that always runs proves it, and --report marks
    # the row and each such case.
    def test_a_row_tested_only_by_cases_that_may_skip_fails(self):
        source = MAY_SKIP["conditional GTEST_SKIP"][1]
        failures, out = check(tree(**{"talOS/node/node_test.cc": source}))
        self.assertEqual(failures, 1, out)
        self.assertIn("REQ-SAFE-01 (P0, SAFE) has tagged tests only on cases "
                      "that may skip at run time (talOS/node/node_test.cc:1",
                      out)
        both = source + ATTACHED_CC["stacked"]
        files = tree(**{"talOS/node/node_test.cc": both})
        failures, out = check(files)
        self.assertEqual(failures, 0, out)
        self.assertIn("1 tag line(s) on cases that may skip", out)
        report = io.StringIO()
        trace_engine.report(sorted(files), lambda p: files.get(p, ""), TODAY, report)
        self.assertIn("talOS/node/node_test.cc:1 (may skip: GTEST_SKIP() on "
                      "line 3 is conditional)", report.getvalue())
        report = io.StringIO()
        files = tree(**{"talOS/node/node_test.cc": source})
        trace_engine.report(sorted(files), lambda p: files.get(p, ""), TODAY, report)
        self.assertIn("REQ-SAFE-01 P0 [component] (every tagged case may "
                      "skip)", report.getvalue())

    # A file-header tag and a free-standing one no longer cover the row: each
    # fails naming its line, and the row they named is untested.
    def test_an_unattached_tag_fails_and_covers_nothing(self):
        for name in ("file header", "note between tests"):
            with self.subTest(name):
                failures, out = check(tree(**{
                    "talOS/node/node_test.cc": UNATTACHED_CC[name]}))
                self.assertEqual(failures, 2, out)
                self.assertIn("talOS/node/node_test.cc:", out)
                self.assertIn("tag REQ-SAFE-01 is not attached to a test", out)
                self.assertIn("REQ-SAFE-01 (P0, SAFE) has no tagged test", out)

    # The baseline holds today's unattached tags at exact counts: a listed
    # one still counts and is reported, one more fails, one fewer fails.
    def test_the_unattached_baseline_holds_exact_counts(self):
        header = UNATTACHED_CC["file header"]
        listed = "talOS/node/node_test.cc REQ-SAFE-01 1\n"
        for name, source, baseline, expected, needle in (
                ("listed", header, listed, 0,
                 "1 tag(s) not attached to a test"),
                ("one more", "// REQ-SAFE-01\n" + header, listed, 2,
                 "lists 1 in this file"),
                ("fixed", ATTACHED_CC["stacked"], listed, 1,
                 "lists 1 unattached tag(s), 0 remain"),
                ("malformed", ATTACHED_CC["stacked"],
                 "talOS/node/node_test.cc REQ-SAFE-01\n", 1,
                 "want `<path> <REQ-ID> <count>`"),
                ("listed twice", header, listed + listed, 1,
                 "is listed twice")):
            with self.subTest(name):
                failures, out = check(tree(**{
                    "talOS/node/node_test.cc": source,
                    trace_catalogue.UNATTACHED: baseline}))
                self.assertEqual(failures, expected, out)
                self.assertIn(needle, out)

    # The list only shrinks against the list at the merge base: a line it
    # lacks there, or a count raised since, fails though the counts are
    # exact; a lowered or deleted line passes with no other file touched,
    # and a renamed file's line moves at its count or lower.
    def test_the_unattached_baseline_never_grows_past_its_base(self):
        a, b = "talOS/node/a_test.cc", "talOS/node/b_test.cc"
        base = f"{a} REQ-SAFE-01 2\n{a} REQ-OPS-01 1\n"
        for name, current, renames, needle in (
                ("unchanged", base, {}, None),
                ("lowered", f"{a} REQ-SAFE-01 1\n{a} REQ-OPS-01 1\n", {},
                 None),
                ("deleted", f"{a} REQ-OPS-01 1\n", {}, None),
                ("added", base + f"{b} REQ-SAFE-01 1\n", {},
                 f"{b} REQ-SAFE-01 is not in the list at the base"),
                ("new ID", base + f"{a} REQ-RT-01 1\n", {},
                 f"{a} REQ-RT-01 is not in the list at the base"),
                ("raised", f"{a} REQ-SAFE-01 3\n{a} REQ-OPS-01 1\n", {},
                 "lists 3 unattached tag(s), 2 at the base"),
                ("renamed", f"{b} REQ-SAFE-01 2\n{b} REQ-OPS-01 1\n",
                 {b: a}, None),
                ("renamed and lowered", f"{b} REQ-SAFE-01 1\n", {b: a},
                 None),
                ("renamed and raised", f"{b} REQ-SAFE-01 3\n", {b: a},
                 f"{b} REQ-SAFE-01 is not in the list at the base"),
                ("renamed, old line kept", base + f"{b} REQ-SAFE-01 2\n",
                 {b: a}, f"{b} REQ-SAFE-01 is not in the list at the base"),
                ("not a rename", f"{b} REQ-SAFE-01 2\n", {b: "c_test.cc"},
                 f"{b} REQ-SAFE-01 is not in the list at the base")):
            with self.subTest(name):
                found = trace_catalogue.baseline_growth(
                    trace_catalogue.parse_unattached_baseline(current)[0],
                    trace_catalogue.parse_unattached_baseline(base)[0], renames)
                if needle is None:
                    self.assertEqual(found, [])
                else:
                    self.assertEqual(len(found), 1, found)
                    self.assertIn(needle, found[0])

        # Through the check: one change that adds an unattached tag and its
        # line at the exact count passes without a base and fails with one.
        files = tree(**{"talOS/node/node_test.cc": UNATTACHED_CC["file header"],
                        trace_catalogue.UNATTACHED:
                            "talOS/node/node_test.cc REQ-SAFE-01 1\n"})
        out = io.StringIO()
        self.assertEqual(trace_engine.check(sorted(files), files.get, TODAY, out), 0)
        self.assertIn("not compared with a base", out.getvalue())
        out = io.StringIO()
        self.assertEqual(trace_engine.check(sorted(files), files.get, TODAY, out,
                                     base=("0" * 40, "", {})), 1)
        self.assertIn("is not in the list at the base", out.getvalue())
        # A merge base that lacks the unattached list holds no lines: every
        # item introduced or swapped in fails, even when its count is exact.
        out = io.StringIO()
        self.assertEqual(trace_engine.check(sorted(files), files.get, TODAY, out,
                                     base=("0" * 40, None, {})), 1)
        self.assertIn("is not in the list at the base", out.getvalue())
        swapped = tree(**{
            "talOS/node/other_test.cc": UNATTACHED_CC["file header"],
            trace_catalogue.UNATTACHED: "talOS/node/other_test.cc REQ-SAFE-01 1\n",
        })
        out = io.StringIO()
        self.assertEqual(trace_engine.check(sorted(swapped), swapped.get, TODAY, out,
                                     base=("0" * 40, "", {})), 1)
        self.assertIn("other_test.cc REQ-SAFE-01 is not in the list at the base",
                      out.getvalue())
        # Malformed lines in the base list fail closed.
        out = io.StringIO()
        self.assertEqual(
            trace_engine.check(sorted(files), files.get, TODAY, out,
                        base=("0" * 40, "malformed line\n", {})), 2)
        self.assertIn("malformed line", out.getvalue())

    # `--base`: the list at the merge base, and the renames since, come from
    # git; the work tree's renames count, a base without the list holds an
    # empty one (""), and a symlinked list or option-like rev fails closed.
    def test_the_base_list_and_renames_come_from_git(self):
        env = {"GIT_CONFIG_GLOBAL": os.devnull, "GIT_CONFIG_NOSYSTEM": "1",
               "GIT_AUTHOR_NAME": "t", "GIT_AUTHOR_EMAIL": "t@example.com",
               "GIT_COMMITTER_NAME": "t",
               "GIT_COMMITTER_EMAIL": "t@example.com"}
        body = "".join(f"TEST(Node, Case{i}) {{}}\n" for i in range(20))
        listed = "talOS/a_test.cc REQ-SAFE-01 1\n"
        with tempfile.TemporaryDirectory() as tmp, \
                unittest.mock.patch.dict(os.environ, env):
            cwd = os.getcwd()
            os.chdir(tmp)
            self.addCleanup(os.chdir, cwd)

            def git(*args):
                subprocess.run(["git", *args], check=True,
                               capture_output=True)

            def put(path, text):
                os.makedirs(os.path.dirname(path), exist_ok=True)
                with open(path, "w", encoding="utf-8") as f:
                    f.write(text)

            git("init", "-q", "--template=")
            put("talOS/a_test.cc", body)
            git("add", ".")
            git("commit", "-qm", "no list")
            first = trace_catalogue.base_baseline("HEAD")
            put(trace_catalogue.UNATTACHED, listed)
            git("add", ".")
            git("commit", "-qm", "list")
            git("mv", "talOS/a_test.cc", "talOS/b_test.cc")
            rev, text, renames = trace_catalogue.base_baseline("HEAD")
            with self.assertRaises(ValueError):
                trace_catalogue.base_baseline("no-such-revision")
            with self.assertRaises(ValueError):
                trace_catalogue.base_baseline("--all")
            os.unlink(trace_catalogue.UNATTACHED)
            os.symlink("a_test.cc", trace_catalogue.UNATTACHED)
            git("add", trace_catalogue.UNATTACHED)
            git("commit", "-qm", "symlink list")
            with self.assertRaises(ValueError):
                trace_catalogue.base_baseline("HEAD")
        self.assertEqual(first[1:], ("", {}))
        self.assertEqual((len(rev), text), (40, listed))
        self.assertEqual(renames, {"talOS/b_test.cc": "talOS/a_test.cc"})

    # A robot repository's unattached tags are reported and still count, so a
    # talOS update does not fail its trace before it has read them.
    def test_a_robot_repository_only_reports_unattached_tags(self):
        framework = "talos/docs/REQUIREMENTS.md"
        files = tree(**{framework: catalogue(row("REQ-RT-06", "P0"),
                                             scope=("`talOS/nowhere`",)),
                        "talOS/node/node_test.cc": UNATTACHED_CC["helper"]})
        out = io.StringIO()
        failures = trace_engine.check(sorted(files), lambda p: files.get(p, ""),
                               TODAY, out, frameworks=[framework])
        self.assertEqual(failures, 0, out.getvalue())
        self.assertIn("1 tag(s) not attached to a test", out.getvalue())


if __name__ == "__main__":
    unittest.main()
