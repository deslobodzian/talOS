"""Fast unit tests for tools/check_commissioning.py (no git subprocesses).

For RULES.md 4, it directly exercises TOML parsing, guarded-key extraction
(`commissioned`, `can_id`, `bus`, `include`, `[[subsystems]]`
`path`/`defaults`, `[subsystem]` `defaults`), 2-way and 3-way merge diffing,
path exemptions (`examples`, `tests`, `fixtures`, `*testdata`), raw diff-tree
parsing, fail-closed error handling, and `Commissioned-By:` trailer checking
without spawning git. Full end-to-end git-repository tests live in
`//tools:check_commissioning_test` (integration lane).
"""

import contextlib
import io
import tomllib
import unittest
from unittest import mock

from tools import check_commissioning as cc
from tools.commissioning import evaluator, git_stream, toml_guard


def _guarded(toml_text):
    return toml_guard.extract_guarded(tomllib.loads(toml_text))


class CheckCommissioningUnitTest(unittest.TestCase):

    # REQ-DEV-33, RULES.md 4: path exemptions are exact-case directories and
    # `*testdata`, while `.toml` matching is case-insensitive.
    def test_path_exemption_and_robot_config_matching(self):
        for path in (
            "bench/main_processor/configuration/robot.toml",
            "bench/main_processor/configuration/EXTRA.TOML",
            "bench/main_processor/configuration/Motor.Toml",
            "robot.toml",
            "examples.toml",
            "robot/examples.toml",
            "EXAMPLES/robot/robot.toml",
            "TESTS/robot/robot.toml",
            "FIXTURES/robot/robot.toml",
            "bench/TESTDATA/robot.toml",
        ):
            with self.subTest(guarded=path):
                self.assertFalse(toml_guard.is_exempt_path(path))
                self.assertTrue(toml_guard.is_robot_config(path))

        for path in (
            "examples/robot/robot.toml",
            "examples/robot/EXTRA.TOML",
            "tests/robot/robot.toml",
            "fixtures/robot/robot.toml",
            "a/b/examples/c.toml",
            "a/b/tests/c.toml",
            "a/b/fixtures/c.toml",
            "tools/scaffold_testdata/gripper/robot.toml",
            "bench/testdata/robot.toml",
        ):
            with self.subTest(exempt=path):
                self.assertTrue(toml_guard.is_exempt_path(path))
                self.assertFalse(toml_guard.is_robot_config(path))

        for path in (
            "bench/main_processor/README.md",
            "bench/main_processor/robot.toml.bak",
            "tools/check_commissioning.py",
        ):
            with self.subTest(non_toml=path):
                self.assertFalse(toml_guard.is_exempt_path(path))
                self.assertFalse(toml_guard.is_robot_config(path))

    # REQ-DEV-33, RULES.md 4: every valid TOML spelling of commissioned,
    # can_id, bus, include and subsystem pointers is extracted and diffed.
    def test_guarded_key_extraction_and_diffing(self):
        base = _guarded(
            '[robot]\ncommissioned = false\n'
            '[motors.drive]\ntype = "TalonFX"\ncan_id = 1\n'
        )
        edited = _guarded(
            '[robot]\ncommissioned = true\n'
            '[motors.drive]\ntype = "TalonFX"\ncan_id = 7\nbus = "Shooter"\n'
        )
        findings = toml_guard.compare_guarded(base, edited)
        self.assertEqual(
            findings,
            [
                'sets a CAN bus: motors.drive.bus = "Shooter"',
                "changes a CAN id: motors.drive.can_id from 1 to 7",
                "changes commissioned at robot.commissioned from false to true",
            ],
        )

        # Removing guarded keys is also reported.
        removed = toml_guard.compare_guarded(edited, _guarded('[motors.drive]\n'))
        self.assertEqual(
            removed,
            [
                'removes a CAN bus: motors.drive.bus = "Shooter"',
                "removes a CAN id: motors.drive.can_id = 7",
                "removes commissioned = true at robot.commissioned",
            ],
        )

        # Dotted, inline-table, quoted, unicode-escaped, and multiline strings.
        tricky = (
            'robot.commissioned = true\n'
            'a = { type = """\nTalonFX""", bus = "Drive", can_id = 3 }\n'
            r'b."\u0063an_id" = 4' + "\n"
            r'b."\U00000062us" = "canivore"' + "\n"
            'include = "other.toml"\n'
        )
        tricky_findings = "\n".join(toml_guard.compare_guarded({}, _guarded(tricky)))
        for needle in (
            "sets commissioned = true at robot.commissioned",
            'sets a CAN bus: a.bus = "Drive"',
            "sets a CAN id: a.can_id = 3",
            "sets a CAN id: b.can_id = 4",
            'sets a CAN bus: b.bus = "canivore"',
            'sets include: include = "other.toml"',
        ):
            self.assertIn(needle, tricky_findings)

        # Comments, string values, unrelated keys, container tables named like
        # a guarded key, and literal single-quoted escapes are not guarded.
        innocent = (
            '# commissioned = true\n'
            'note = "can_id = 3, bus = Shooter"\n'
            'can_bus = "rio"\n'
            'bus_name = "Shooter"\n'
            r"'\u0063an_id' = 5" + "\n"
            '[other]\n'
            r'"\\u0063an_id" = 6' + "\n"
            '[subsystems.bus]\nlabel = "ok"\n'
            '[teleop.defaults]\ndeadband = 0.05\n'
        )
        self.assertEqual(_guarded(innocent), {})

    # REQ-DEV-33, RULES.md 4: swapping table headers or subsystem pointers
    # changes the path->value mapping and is caught.
    def test_table_header_swap_and_subsystem_pointers(self):
        before_motors = _guarded(
            '[motors.lead]\ncan_id = 1\nbus = "Drive"\n'
            '[motors.follower]\ncan_id = 2\n'
        )
        after_motors = _guarded(
            '[motors.follower]\ncan_id = 1\nbus = "Drive"\n'
            '[motors.lead]\ncan_id = 2\n'
        )
        motor_findings = "\n".join(
            toml_guard.compare_guarded(before_motors, after_motors))
        self.assertIn("motors.lead.can_id from 1 to 2", motor_findings)
        self.assertIn("motors.follower.can_id from 2 to 1", motor_findings)
        self.assertIn("removes a CAN bus: motors.lead.bus", motor_findings)
        self.assertIn("sets a CAN bus: motors.follower.bus", motor_findings)

        before_manifest = _guarded(
            'include = "base.toml"\n'
            '[[subsystems]]\nname = "arm"\npath = "subsystems/arm.toml"\n'
            'defaults = "shared/arm.toml"\n'
            '[[subsystems]]\nname = "wrist"\npath = "subsystems/wrist.toml"\n'
        )
        after_manifest = _guarded(
            'include = "alt.toml"\n'
            '[[subsystems]]\nname = "wrist"\npath = "subsystems/arm.toml"\n'
            'defaults = "shared/other.toml"\n'
            '[[subsystems]]\nname = "arm"\npath = "subsystems/wrist.toml"\n'
        )
        manifest_findings = "\n".join(
            toml_guard.compare_guarded(before_manifest, after_manifest))
        for needle in (
            'changes include: include from "base.toml" to "alt.toml"',
            "subsystems[arm].path",
            "subsystems[arm].defaults",
            "subsystems[wrist].path",
            "subsystems[wrist].defaults",
        ):
            self.assertIn(needle, manifest_findings)

        # `[subsystem] defaults` is guarded; duplicate subsystem names fall
        # back to index-keyed pointer tracking.
        sub_before = _guarded('[subsystem]\nname = "arm"\ndefaults = "a.toml"\n')
        sub_after = _guarded('[subsystem]\nname = "arm"\ndefaults = "b.toml"\n')
        self.assertEqual(
            toml_guard.compare_guarded(sub_before, sub_after),
            ['changes a subsystem config pointer: subsystem.defaults '
             'from "a.toml" to "b.toml"'],
        )
        dup_before = _guarded(
            '[[subsystems]]\nname = "a"\npath = "1.toml"\n'
            '[[subsystems]]\nname = "a"\npath = "2.toml"\n'
        )
        dup_after = _guarded(
            '[[subsystems]]\nname = "a"\npath = "1.toml"\n'
            '[[subsystems]]\nname = "b"\npath = "2.toml"\n'
        )
        self.assertTrue(toml_guard.compare_guarded(dup_before, dup_after))

    # REQ-DEV-33, RULES.md 4: canonical() preserves TOML value types.
    def test_canonical_distinguishes_bool_int_float_and_nan(self):
        self.assertNotEqual(toml_guard.canonical(True), toml_guard.canonical(1))
        self.assertNotEqual(toml_guard.canonical(False), toml_guard.canonical(0))
        self.assertNotEqual(toml_guard.canonical(1), toml_guard.canonical(1.0))
        self.assertEqual(toml_guard.canonical(float("nan")),
                         toml_guard.canonical(float("nan")))

    # REQ-DEV-33, RULES.md 4: 3-way merge diff catches merge-introduced edits,
    # stale reverts and conflict resolutions while accepting clean merges.
    def test_compare_merge_guarded(self):
        base = _guarded("[m]\ncan_id = 1\n")
        p1_changed = _guarded("[m]\ncan_id = 5\n")
        p2_changed = _guarded("[m]\ncan_id = 6\n")
        other = _guarded("[m]\ncan_id = 9\n")

        # Clean merges where one parent changed and merge kept that change.
        self.assertEqual(
            toml_guard.compare_merge_guarded(base, p1_changed, base, p1_changed), [])
        self.assertEqual(
            toml_guard.compare_merge_guarded(base, base, p2_changed, p2_changed), [])

        # Merge introduces a brand new edit when neither parent changed.
        self.assertEqual(
            toml_guard.compare_merge_guarded(base, base, base, other),
            ["changes a CAN id: m.can_id from 1 to 9"],
        )

        # Merge reverts p1's change back to base (stale copy).
        self.assertEqual(
            toml_guard.compare_merge_guarded(base, p1_changed, base, base),
            ["changes a CAN id: m.can_id from 5 to 1"],
        )

        # Both parents changed the same key differently: conflict resolution
        # requires human sign-off regardless of which value was chosen.
        conflict = toml_guard.compare_merge_guarded(
            base, p1_changed, p2_changed, p1_changed)
        self.assertEqual(len(conflict), 1)
        self.assertIn("resolves a merge conflict on a CAN id: m.can_id",
                      conflict[0])

    # REQ-DEV-33, RULES.md 4: raw diff-tree parser filters configs/symlinks
    # and fails closed on unexpected records or rename/copy status.
    def test_parse_raw_diff_tree_and_fail_closed_loaders(self):
        oid1 = "1" * 40
        oid2 = "2" * 40
        zero = "0" * 40
        raw = b"\0".join([
            f":100644 100644 {oid1} {oid2} M".encode(),
            "bench/configuración/motor.toml".encode("utf-8"),
            f":000000 100644 {zero} {oid2} A".encode(),
            b"examples/robot/robot.toml",
            f":000000 100644 {zero} {oid2} A".encode(),
            b"bench/README.md",
            f":000000 120000 {zero} {oid2} A".encode(),
            b"robot/subsystems",
            f":000000 120000 {zero} {oid2} A".encode(),
            b"examples/robot/link",
            b"",
        ])
        parsed = git_stream.parse_raw_diff_tree(raw)
        self.assertEqual(
            parsed,
            {
                "bench/configuración/motor.toml": (
                    ("100644", oid1), ("100644", oid2)),
                "robot/subsystems": (None, ("120000", oid2)),
            },
        )

        for bad_raw in (
            b"not-a-record\0foo.toml\0",
            f":100644 100644 {oid1} {oid2} R100\0a.toml\0b.toml\0".encode(),
            f":100644 100644 {oid1} {oid2} M".encode(),
        ):
            with self.subTest(bad_raw=bad_raw):
                with self.assertRaises(toml_guard.CannotCheck):
                    git_stream.parse_raw_diff_tree(bad_raw)

        # Non-regular modes (symlink, gitlink) and invalid UTF-8/TOML fail
        # closed without calling real git.
        self.assertEqual(
            evaluator.load_guarded(("120000", oid1)),
            (None, "non-regular file mode 120000"),
        )
        self.assertEqual(
            evaluator.load_guarded(("160000", oid1), side_label="parent"),
            (None, "non-regular file mode 160000 (parent)"),
        )
        with mock.patch.object(git_stream, "git_bytes", return_value=b"\xff\xfe"):
            m, err = evaluator.load_guarded(("100644", oid1))
            self.assertIsNone(m)
            self.assertIn("invalid UTF-8", err)
        with mock.patch.object(git_stream, "git_bytes", return_value=b"[broken\n"):
            m, err = evaluator.load_guarded(("100644", oid1))
            self.assertIsNone(m)
            self.assertIn("invalid TOML", err)

        # Replacing a non-exempt non-TOML symlink with a regular non-TOML file
        # reports the parent symlink without parsing the regular file as TOML.
        with mock.patch.object(git_stream, "git_bytes") as mocked_cat:
            findings = evaluator.pair_findings(
                "robot/subsystems", ("120000", oid1), ("100644", oid2))
        mocked_cat.assert_not_called()
        self.assertEqual(
            findings,
            [("robot/subsystems", "non-regular file mode 120000 (parent)")],
        )

    # REQ-DEV-33, RULES.md 4: `Commissioned-By:` exempts only its own commit,
    # a blank trailer value does not exempt a commit, and shared-history
    # verification runs whenever the range is empty or contains a root commit.
    def test_commissioned_by_trailer_enforcement(self):
        c1 = "a" * 40
        c2 = "b" * 40
        c3 = "c" * 40
        base = "0" * 40
        raw_log = b"\0".join([
            f"COMMIT {c1} {base}".encode(),
            b"bench: commission\n\nCommissioned-By: A Person\n",
            b"",
            f"COMMIT {c2} {c1}".encode(),
            b"bench: blank trailer\n\nCommissioned-By:\n",
            b"",
            f"COMMIT {c3} {c2}".encode(),
            b"bench: whitespace trailer\n\nCommissioned-By:   \n",
            b"",
        ])

        def fake_git_bytes(*args):
            self.assertEqual(args[0], "log")
            return raw_log

        def fake_findings(_pinned, commit, _parents, _reach,
                          raw_records=None, read_blob=None):
            return [(f"bench/{commit[:4]}.toml", "sets commissioned = true")]

        with mock.patch.object(git_stream, "pinned_git", return_value=()), \
                mock.patch.object(git_stream, "git") as mocked_git, \
                mock.patch.object(git_stream, "git_bytes", side_effect=fake_git_bytes), \
                mock.patch.object(evaluator, "commit_findings",
                                  side_effect=fake_findings):
            found = evaluator.check(base)

        mocked_git.assert_not_called()
        self.assertEqual(
            found,
            [
                f"{c2[:12]} bench/{c2[:4]}.toml: sets commissioned = true",
                f"{c3[:12]} bench/{c3[:4]}.toml: sets commissioned = true",
            ],
        )

        # Empty range or a parentless (root/shallow) commit verifies merge-base.
        for label, stream in (
            ("empty", b""),
            ("root", b"\0".join([
                f"COMMIT {c1} ".encode(),
                b"bench: root\n\nCommissioned-By: A Person\n",
                b"",
            ])),
        ):
            with self.subTest(range=label):
                with mock.patch.object(git_stream, "pinned_git", return_value=()), \
                        mock.patch.object(git_stream, "git", return_value=base + "\n") as mg, \
                        mock.patch.object(git_stream, "git_bytes", return_value=stream):
                    self.assertEqual(evaluator.check(base), [])
                mg.assert_called_once_with("merge-base", base, "HEAD")

    # REQ-DEV-33, RULES.md 4: raw commit-message trailer parser accepts only a
    # strict final trailer block with ASCII `:` separator and printable value,
    # rejecting aliases, alternate separators, mid-body lines, prose-mixed
    # blocks, Unicode line breaks, control/zero-width values, and subject-only
    # commits.
    def test_has_commissioned_by_trailer_parsing(self):
        for label, message in (
            ("standard", "bench: commission\n\nCommissioned-By: A Person\n"),
            ("crlf", "bench: commission\r\n\r\nCommissioned-By: A Person\r\n"),
            ("case_insensitive",
             "bench: commission\n\ncommissioned-by: A Person\n"),
            ("no_space_after_colon",
             "bench: commission\n\nCommissioned-By:Alice\n"),
            ("folded_value",
             "bench: commission\n\nCommissioned-By:\n  A Person\n"),
            ("multiple_trailers",
             "bench: commission\n\nSigned-off-by: Bob <b@b>\n"
             "Commissioned-By: Alice\n"),
            ("trailing_blank_lines",
             "bench: commission\n\nCommissioned-By: Alice\n\n  \t \n"),
            ("cherry_pick",
             "bench: commission\n\nCommissioned-By: Alice\n"
             "(cherry picked from commit 1234567890abcdef)\n"),
            ("talos_commit_trailer",
             "bench: commission\n\nProblem: x\nFix: y\n"
             "Commissioned-By: Alice\n"),
            ("non_utf8_in_subject",
             b"bench: \xff\xfe commission\n\nCommissioned-By: Alice\n"),
        ):
            with self.subTest(accepted=label):
                self.assertTrue(toml_guard.has_commissioned_by_trailer(message))

        for label, message in (
            ("empty", ""),
            ("subject_only", "Commissioned-By: A Person\n"),
            ("no_subject_before_blank", "\n\nCommissioned-By: A Person\n"),
            ("alias_key", "bench: edit\n\ncb: A Person\n"),
            ("hash_separator", "bench: edit\n\nCommissioned-By# A Person\n"),
            ("equals_separator", "bench: edit\n\nCommissioned-By=A Person\n"),
            ("space_before_colon",
             "bench: edit\n\nCommissioned-By : A Person\n"),
            ("blank_value", "bench: edit\n\nCommissioned-By:\n"),
            ("whitespace_value", "bench: edit\n\nCommissioned-By:   \t \n"),
            ("zero_width_value", "bench: edit\n\nCommissioned-By: \u200b\n"),
            ("control_char_value", "bench: edit\n\nCommissioned-By: \x07\n"),
            ("bare_cr_value", "bench: edit\n\nCommissioned-By: \r\n"),
            ("not_last_block",
             "bench: edit\n\nCommissioned-By: A Person\n\nmore body\n"),
            ("prose_mixed_block",
             "bench: edit\n\nNot a trailer\nCommissioned-By: A Person\n"),
            ("signed_off_prose_mixed",
             "bench: edit\n\nSigned-off-by: Bob <b@b>\nNot a trailer\n"
             "Commissioned-By: A Person\n"),
            ("indented_trailer",
             "bench: edit\n\n  Commissioned-By: A Person\n"),
            ("continuation_of_other_key",
             "bench: edit\n\nNote: text\n  Commissioned-By: A Person\n"),
            ("continuation_after_cherry_pick",
             "bench: edit\n\nCommissioned-By:\n"
             "(cherry picked from commit 1234567890abcdef)\n  A Person\n"),
            ("unicode_line_separator",
             "bench: edit\n\nNote\u2028Commissioned-By: A Person\n"),
            ("bare_cr_separator",
             "bench: edit\n\nNote\rCommissioned-By: A Person\n"),
            ("trailing_comment",
             "bench: edit\n\nCommissioned-By: A Person\n# comment\n"),
            ("trailing_divider",
             "bench: edit\n\nCommissioned-By: A Person\n---\ndiff\n"),
        ):
            with self.subTest(rejected=label):
                self.assertFalse(toml_guard.has_commissioned_by_trailer(message))

    # REQ-DEV-33, RULES.md 4: NUL-framed log/diff-tree/cat-file parsers handle
    # adversarial filenames and trailers and fail closed on corrupt streams.
    def test_parse_log_stream_batch_diff_tree_and_blob_batch_fail_closed(self):
        c0 = "0" * 40
        c1 = "1" * 40
        c2 = "2" * 40
        m = "3" * 40
        b1 = "4" * 40
        b2 = "5" * 40
        zero = "0" * 40

        log_raw = b"\0".join([
            f"COMMIT {c0} ".encode(),
            b"",
            b"",
            f"COMMIT {c1} {c0}".encode(),
            b"bench: evil\n\nCOMMIT :evil\n\nCommissioned-By: A Person\n",
            f"\n:000000 100644 {zero} {b1} A".encode(),
            b":colon.toml",
            f":000000 100644 {zero} {b2} A".encode(),
            b"COMMIT fake.toml",
            b"",
            f"COMMIT {m} {c1} {c2}".encode(),
            b"",
            b"",
        ])
        parsed = git_stream.parse_log_stream(log_raw)
        self.assertEqual(len(parsed), 3)
        self.assertEqual(parsed[0], (c0, [], False, []))
        self.assertEqual(parsed[1][:3], (c1, [c0], True))
        self.assertEqual([p for _, p in parsed[1][3]],
                         [b":colon.toml", b"COMMIT fake.toml"])
        self.assertEqual(parsed[2], (m, [c1, c2], False, []))

        for bad_log in (
            f"COMMIT {c0} ".encode(),  # missing trailing NUL
            b"NOTCOMMIT " + c0.encode() + b"\0\0",
            b"COMMIT not-an-oid\0\0",
            f"COMMIT {c0} \0".encode(),  # missing trailer
            b"\0".join([f"COMMIT {c0} ".encode(), b"", b"", b""]),  # extra NUL
            b"\0".join([f"COMMIT {m} {c1} {c2}".encode(), b"",
                        f"\n:100644 100644 {b1} {b2} M".encode(),
                        b"a.toml", b""]),  # diff record on merge commit
            b"\0".join([f"COMMIT {c1} {c0}".encode(), b"",
                        f"\n:100644 100644 {b1} {b2} M".encode(), b""]),  # missing path
        ):
            with self.subTest(bad_log=bad_log):
                with self.assertRaises(toml_guard.CannotCheck):
                    git_stream.parse_log_stream(bad_log)

        # Duplicate path in one diff fails closed.
        dup_rec = f":100644 100644 {b1} {b2} M".encode()
        with self.assertRaises(toml_guard.CannotCheck):
            git_stream._filter_raw_records([(dup_rec, b"a.toml"), (dup_rec, b"a.toml")])

        # Batched diff-tree matches empty and non-empty parent diffs 1:1.
        queries = [(m, c1), (m, c2)]
        batch_raw = b"\0".join([
            m.encode(),
            m.encode(),
            f":100644 000000 {b1} {zero} D".encode(),
            b"b.toml",
            b"",
        ])
        batched = git_stream.parse_batch_diff_tree(batch_raw, queries)
        self.assertEqual(batched[(m, c1)], [])
        self.assertEqual([p for _, p in batched[(m, c2)]], [b"b.toml"])
        for bad_batch in (
            m.encode() + b"\0",  # missing second query
            b"\0".join([c1.encode(), m.encode(), b""]),  # wrong commit header
            b"\0".join([m.encode(), m.encode(), m.encode(), b""]),  # trailing
            b"\0".join([m.encode(), f":100644 100644 {b1} {b2} M".encode(), b""]),
        ):
            with self.subTest(bad_batch=bad_batch):
                with self.assertRaises(toml_guard.CannotCheck):
                    git_stream.parse_batch_diff_tree(bad_batch, queries)

        # BlobBatch fails closed on invalid OID or malformed cat-file stream.
        with self.assertRaises(toml_guard.CannotCheck):
            git_stream.BlobBatch().read("not-an-oid")
        for bad_stream in (
            b"",
            f"{b1} missing\n".encode(),
            f"{b1} tree 10\n".encode(),
            f"{b1} blob 5\nhi\n".encode(),  # truncated
            f"{b1} blob 2\nhiX".encode(),  # missing trailing newline
        ):
            with self.subTest(bad_blob_stream=bad_stream):
                batch = git_stream.BlobBatch()
                fake_proc = mock.Mock(
                    stdin=io.BytesIO(),
                    stdout=io.BytesIO(bad_stream),
                    stderr=io.BytesIO(b"err"),
                )
                with mock.patch.object(batch, "_start", return_value=fake_proc):
                    with self.assertRaises(toml_guard.CannotCheck):
                        batch.read(b1)

    # REQ-DEV-33, RULES.md 4: git pre-push stdin parser accepts valid SHA-1 and
    # SHA-256 ref-update lines (including deletions and local revisions with
    # spaces) and fails closed on malformed lines, wrong field counts, mixed
    # hash lengths, or non-hex OIDs.
    def test_parse_pre_push_lines(self):
        a40 = "a" * 40
        z40 = "0" * 40
        a64 = "A" * 64
        z64 = "0" * 64
        self.assertEqual(git_stream.parse_pre_push_lines(""), [])
        self.assertEqual(
            git_stream.parse_pre_push_lines(
                f"refs/heads/tune {a40} refs/heads/tune {z40}\n"
                f"(delete) {z40} refs/heads/old {a40}\n"
                f"HEAD^{{/a note}} {a40} refs/heads/tune {z40}\n"
                f"refs/tags/v1 {a64} refs/tags/v1 {z64}\n"
            ),
            [
                ("refs/heads/tune", a40, "refs/heads/tune", z40),
                ("(delete)", z40, "refs/heads/old", a40),
                ("HEAD^{/a note}", a40, "refs/heads/tune", z40),
                ("refs/tags/v1", a64.lower(), "refs/tags/v1", z64),
            ],
        )
        for bad in (
            "\n",
            f"refs/heads/tune {a40} refs/heads/tune\n",
            f"refs/heads/tune {a40} refs/heads/tune {z40} extra\n",
            f"refs/heads/tune  {a40} refs/heads/tune {z40}\n",
            f" refs/heads/tune {a40} refs/heads/tune {z40}\n",
            f"refs/heads/tune\t{a40}\trefs/heads/tune\t{z40}\n",
            f"refs/heads/tune not-an-oid refs/heads/tune {z40}\n",
            f"refs/heads/tune {'g' * 40} refs/heads/tune {z40}\n",
            f"refs/heads/tune {a40} refs/heads/tune {z64}\n",
            f"refs/heads/tune --all refs/heads/tune {z40}\n",
        ):
            with self.subTest(bad=bad):
                with self.assertRaises(toml_guard.CannotCheck):
                    git_stream.parse_pre_push_lines(bad)

    # REQ-DEV-33, RULES.md 4: failure banner includes exact copy-pasteable
    # git commit and git commit --amend trailer commands.
    def test_main_failure_banner_prints_copy_pasteable_trailer_commands(self):
        finding = "deadbeef1234 robot.toml: sets a CAN id: motors.m.can_id = 3"
        out = io.StringIO()
        with mock.patch.object(evaluator, "check", return_value=[finding]), \
                mock.patch.dict("os.environ",
                                {"BUILD_WORKSPACE_DIRECTORY": ""},
                                clear=False), \
                contextlib.redirect_stdout(out):
            status = cc.main(["--base", "origin/main"])
        text = out.getvalue()
        self.assertEqual(status, 1, text)
        self.assertIn(finding, text)
        self.assertIn('git commit --trailer "Commissioned-By: <name>"', text)
        self.assertIn(
            'git commit --amend --trailer "Commissioned-By: <name>"', text)


if __name__ == "__main__":
    unittest.main()
