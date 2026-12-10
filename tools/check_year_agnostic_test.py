"""Unit tests for tools/check_year_agnostic.py.

Each case copies the script into a throwaway git repository's tools/ and
runs it there, as it runs in talOS: it scans the work tree above its own
directory.
"""

import os
import shutil
import subprocess
import sys
import tempfile
import unittest

SCRIPT = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                      "check_year_agnostic.py")
GIT_WORKSPACE = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                             "git_workspace.py")

# One line of each class, with the path and line it lands on.
HITS = {
    "docs/a.md": ("intro\n"
                  "Runs in the 2026 robot.\n"
                  "See //2026-robot/main_processor/drivetrain:node.\n"),
    "talOS/b.cc": ("// x\n// y\n"
                   'const char* f = "rebuilt_2026";  // the REBUILT game\n'),
    "talOS/c.h": "// Score FUEL in the HUB from the CHUTE.\n",
    "talOS/d.h": "x\nauto f = kField2026;\n",
    "talOS/e.py": "LENGTH = 16.541188\nWIDTH = 317.69\n",
    "talOS/f.md": ("On the 2026 field.\n"
                   "Load drive_layout_2026.json.\n"
                   "The 2026-game rules, a 2026_session.\n"
                   "Read layout_2026/01_drive.json, field_2026-1.xml, "
                   "game_2026.2.xml, and season-2026/27.md.\n"),
    # A hit in the path: line 0, before the file's own lines.
    "talOS/rebuilt_2026/g.md": "A HUB.\n",
    # A phrase wrapped over a line break: at the first line, after that
    # line's own hit, and the line counts once.
    "docs/h.md": ("On the 2026 field, owned by the 2026\n"
                  "robot's catalogue.\n"),
    "talOS/i.cc": "int x;  // built for the 2026\n  // robot only\n",
    "talOS/j.py": "x = 1  # see the 2026\n# robot's repository\n",
    # A year that starts the continuation is text, not a list number.
    "docs/k.md": "In the field\n2026. This breaks it.\n",
    # A wrap in each comment or quote style, a wrapped Markdown list item,
    # and a prose wrap in a CRLF file.
    "talOS/l.cc": ("/// the 2026\n/// field\n"
                   "/* the 2026\n * robot */\n"
                   "// the 2026\n// season\n"),
    "talOS/m.sh": ("# the 2026\n# field\n"
                   "-- the 2026\n-- game\n"
                   "; the 2026\n; robot\n"),
    "docs/n.md": ("> the 2026\n> field\n"
                  "<!-- the 2026\nrobot -->\n"
                  "- a list item for the 2026\n  robot repository\n"),
    "docs/o.md": "intro\r\nthe 2026\r\nrobot\r\n",
}
EXPECTED = [
    "docs/a.md:2: robot-repository: 2026 robot",
    "docs/a.md:3: robot-repository: 2026-robot",
    "talOS/b.cc:3: game-name: rebuilt_2026",
    "talOS/b.cc:3: game-name: REBUILT",
    "talOS/c.h:1: game-element: FUEL",
    "talOS/c.h:1: game-element: HUB",
    "talOS/c.h:1: game-element: CHUTE",
    "talOS/d.h:2: field-preset: kField2026",
    "talOS/e.py:1: field-dimension: 16.541188",
    "talOS/e.py:2: field-dimension: 317.69",
    "talOS/f.md:1: game-year: 2026 field",
    "talOS/f.md:2: game-year: layout_2026",
    "talOS/f.md:3: game-year: 2026-game",
    "talOS/f.md:3: game-year: 2026_session",
    "talOS/f.md:4: game-year: layout_2026",
    "talOS/f.md:4: field-preset: field_2026",
    "talOS/f.md:4: game-year: field_2026",
    "talOS/f.md:4: game-year: game_2026",
    "talOS/f.md:4: game-year: season-2026",
    "talOS/rebuilt_2026/g.md:0: game-name: rebuilt_2026",
    "talOS/rebuilt_2026/g.md:1: game-element: HUB",
    "docs/h.md:1: game-year: 2026 field",
    "docs/h.md:1: robot-repository: 2026 robot",
    "talOS/i.cc:1: robot-repository: 2026 robot",
    "talOS/j.py:1: robot-repository: 2026 robot",
    "docs/k.md:1: game-year: field 2026",
    "talOS/l.cc:1: game-year: 2026 field",
    "talOS/l.cc:3: robot-repository: 2026 robot",
    "talOS/l.cc:5: game-year: 2026 season",
    "talOS/m.sh:1: game-year: 2026 field",
    "talOS/m.sh:3: game-year: 2026 game",
    "talOS/m.sh:5: robot-repository: 2026 robot",
    "docs/n.md:1: game-year: 2026 field",
    "docs/n.md:3: robot-repository: 2026 robot",
    "docs/n.md:5: robot-repository: 2026 robot",
    "docs/o.md:2: robot-repository: 2026 robot",
]

# A year beside no game or robot word: never a hit.
BARE_YEARS = (
    "Measured 2026-11-13.\n"
    "Needs WPILib 2026 and GradleRIO 2026.2.1.\n"
    "Image FRC_roboRIO_2026_v1.2, JDK ~/wpilib/2026/jdk.\n"
    'projectYear: "2026"\n'
    "std::mt19937 rng{20261202};\n"
    'Topic("/2026/state");\n'
    "bundle 20260101_000000_1\n"
    "The hub was rebuilt in 2026; fuel the robot.\n"
    "A 116.541 m or 8.0691.2 value.\n"
    # A version or date after a game's word.
    "GradleRIO's season 2026.2.1; the field 2026-03-01; game 2026/27.\n"
    # The same across a line break: a year, then a word of no game; a
    # game's word, then a version.
    "Built with WPILib 2026\n"
    "and GradleRIO's season\n"
    "2026.2.1 release.\n"
    # Lines that do not continue each other: a code line then a comment, a
    # line then a new list item, a trailing comment then another style.
    "WPILIB_YEAR = 2026\n"
    "# field orientation constants\n"
    "Supported since WPILib 2026\n"
    "- robot telemetry checks\n"
    "x = 1  # WPILib 2026\n"
    "// field offsets\n"
    "Released with WPILib 2026\n"
    "1. field checks\n")


class CheckYearAgnosticTest(unittest.TestCase):

    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.tmp = os.path.realpath(tmp.name)
        self.repo = os.path.join(self.tmp, "repo")
        self.env = {k: v for k, v in os.environ.items()
                    if not k.startswith("GIT_")}
        self.env.update(GIT_CONFIG_GLOBAL=os.devnull, GIT_CONFIG_NOSYSTEM="1")
        os.makedirs(os.path.join(self.repo, "tools"))
        shutil.copy(SCRIPT, os.path.join(self.repo, "tools"))
        shutil.copy(GIT_WORKSPACE, os.path.join(self.repo, "tools"))
        self.git("init", "-q", "--template=")

    def git(self, *args):
        subprocess.run(["git", *args], cwd=self.repo, env=self.env,
                       check=True, capture_output=True)

    def put(self, files, track=True):
        for path, data in files.items():
            full = os.path.join(self.repo, path)
            os.makedirs(os.path.dirname(full), exist_ok=True)
            with open(full, "wb") as f:
                f.write(data if isinstance(data, bytes)
                        else data.encode("utf-8"))
            if track:
                self.git("add", "--", path)

    def run_lint(self, *args, repo=None):
        """(exit, hit lines, summary line, output)."""
        script = os.path.join(repo or self.repo, "tools",
                              "check_year_agnostic.py")
        proc = subprocess.run([sys.executable, script, *args], cwd=self.tmp,
                              env=self.env, capture_output=True,
                              encoding="utf-8")
        out = proc.stdout + proc.stderr
        lines = proc.stdout.splitlines()
        hits = [line for line in lines if not line.startswith("year-agnostic")]
        summary = lines[-1] if lines else ""
        return proc.returncode, hits, summary, out

    # REQ-CONTRACT-48: each class is reported at its path and line, sorted,
    # a line with two hits prints both and counts once, a hit in a path
    # prints as line 0 before that file's lines and counts as one line, a
    # phrase wrapped over a line break (prose, a list item, each comment or
    # quote style, CRLF; a year starting the next line is no list number)
    # is reported at its first line, and a hit inside one line is reported
    # once although the next line exists.
    def test_each_class_is_reported_at_its_line(self):
        self.put(HITS)
        code, hits, summary, out = self.run_lint()
        self.assertEqual(sorted(hits), sorted(EXPECTED), out)
        self.assertEqual(hits, sorted(hits, key=lambda h: (
            h.split(":")[0], int(h.split(":")[1]))), out)
        self.assertEqual(summary,
                         "year-agnostic: 27 line(s) in 15 file(s)", out)
        self.assertEqual(code, 0, out)

    # REQ-CONTRACT-48: a year beside no game or robot word (dates, vendor
    # versions, seeds, topic segments, bundle stamps, lower-case English)
    # is not reported, so vendor versions are exempt by construction, nor
    # is a phrase across two lines the second of which does not continue
    # the first (another comment style, a new list item).
    def test_a_bare_year_is_not_reported(self):
        self.put({"docs/years.md": BARE_YEARS})
        code, hits, summary, out = self.run_lint("--check")
        self.assertEqual(hits, [], out)
        self.assertEqual(summary, "year-agnostic: 0 line(s) in 0 file(s)",
                         out)
        self.assertEqual(code, 0, out)

    # REQ-CONTRACT-48: an exempt path is not scanned; the same line at any
    # other path, CI host settings included, is reported.
    def test_only_the_exempt_paths_are_skipped(self):
        line = "Seen on the 2026 robot.\n"
        self.put({"TODO.md": line, "docs/BENCH_RESULTS.md": line,
                  "docs/TODO.md": line, "docs/BENCH_RESULTS.txt": line,
                  "scripts/gcp-cicd.env.sh": line})
        code, hits, _, out = self.run_lint()
        self.assertEqual(hits, [
            "docs/BENCH_RESULTS.txt:1: robot-repository: 2026 robot",
            "docs/TODO.md:1: robot-repository: 2026 robot",
            "scripts/gcp-cicd.env.sh:1: robot-repository: 2026 robot"], out)

    # REQ-CONTRACT-48: report mode exits 0 with hits; --check exits 1 with
    # hits and 0 without; --summary prints counts, not lines; a usage
    # error or a script outside a work tree exits 2.
    def test_exit_status_by_mode(self):
        self.put({"docs/a.md": HITS["docs/a.md"]})
        code, _, _, out = self.run_lint()
        self.assertEqual(code, 0, out)
        code, _, _, out = self.run_lint("--check")
        self.assertEqual(code, 1, out)
        code, hits, summary, out = self.run_lint("--summary")
        self.assertEqual((code, hits), (0, []), out)
        self.assertIn("year-agnostic: robot-repository: 2 hit(s)", out)
        self.assertEqual(summary, "year-agnostic: 2 line(s) in 1 file(s)",
                         out)
        code, hits, summary, out = self.run_lint("--check", "--summary")
        self.assertEqual((code, hits), (1, []), out)
        self.assertEqual(summary, "year-agnostic: 2 line(s) in 1 file(s)",
                         out)
        self.put({"docs/a.md": "fixed\n"})
        code, _, _, out = self.run_lint("--check")
        self.assertEqual(code, 0, out)
        code, _, summary, out = self.run_lint("--check", "--summary")
        self.assertEqual(code, 0, out)
        self.assertEqual(summary, "year-agnostic: 0 line(s) in 0 file(s)",
                         out)
        code, _, _, out = self.run_lint("--bogus")
        self.assertEqual(code, 2, out)
        outside = os.path.join(self.tmp, "plain")
        os.makedirs(os.path.join(outside, "tools"))
        shutil.copy(SCRIPT, os.path.join(outside, "tools"))
        shutil.copy(GIT_WORKSPACE, os.path.join(outside, "tools"))
        code, _, _, out = self.run_lint(repo=outside)
        self.assertEqual(code, 2, out)
        self.assertIn("cannot check", out)

    # REQ-CONTRACT-48: it fails closed on names git quotes (a space,
    # non-ASCII), scans only tracked files, reads past a byte that is not
    # UTF-8, skips binary contents, and scans a link's target as line 1
    # without dereferencing it (while matching paths at line 0).
    def test_odd_files_neither_evade_nor_crash_it(self):
        line = "the 2026 robot\n"
        blob = b"\0the 2026 robot\n"
        self.put({"docs/with space.md": line, "docs/café.md": line,
                  "docs/blob.bin": blob, "docs/rebuilt_2026/blob.bin": blob,
                  "docs/latin1.txt": b"caf\xe9\nthe 2026 robot\n",
                  "docs/gone.md": "clean\n"})
        os.unlink(os.path.join(self.repo, "docs/gone.md"))
        self.put({"docs/untracked.md": line}, track=False)
        os.symlink("with space.md",
                   os.path.join(self.repo, "docs/2026_field.md"))
        self.git("add", "--", "docs/2026_field.md")
        os.symlink("../2026-robot/README.md",
                   os.path.join(self.repo, "docs/upstream.md"))
        self.git("add", "--", "docs/upstream.md")
        code, hits, _, out = self.run_lint("--check")
        self.assertEqual(sorted(hits), [
            "docs/2026_field.md:0: game-year: 2026_field",
            "docs/café.md:1: robot-repository: 2026 robot",
            "docs/latin1.txt:2: robot-repository: 2026 robot",
            "docs/rebuilt_2026/blob.bin:0: game-name: rebuilt_2026",
            "docs/upstream.md:1: robot-repository: 2026-robot",
            "docs/with space.md:1: robot-repository: 2026 robot"], out)
        self.assertEqual(code, 1, out)

    # REQ-CONTRACT-48: game-year matches case-insensitively (Title-Case and
    # UPPER_CASE in prose, comments, and filenames) while keeping versioned
    # and dated forms out of hits.
    def test_game_year_is_case_insensitive(self):
        self.put({
            "docs/Field_2026.json": "{}\n",
            "docs/case.md": (
                "# 2026 Field\n"
                "Season 2026 rules.\n"
                "GAME_2026 and 2026_LAYOUT.\n"
                "Season 2026.2.1; FIELD 2026-03-01; GAME 2026/27.\n"
            ),
        })
        code, hits, _, out = self.run_lint("--check")
        self.assertEqual(hits, [
            "docs/Field_2026.json:0: game-year: Field_2026",
            "docs/case.md:1: game-year: 2026 Field",
            "docs/case.md:2: game-year: Season 2026",
            "docs/case.md:3: game-year: GAME_2026",
            "docs/case.md:3: game-year: 2026_LAYOUT",
        ], out)
        self.assertEqual(code, 1, out)

    # REQ-CONTRACT-48: an unreadable tracked file or parent directory fails
    # closed with exit 2 rather than being skipped silently.
    def test_unreadable_tracked_file_and_dir_fail_closed(self):
        if hasattr(os, "geteuid") and os.geteuid() == 0:
            self.skipTest("root bypasses chmod 000 read checks")
        self.put({"docs/secret.md": "clean\n"})
        secret = os.path.join(self.repo, "docs/secret.md")
        self.addCleanup(os.chmod, secret, 0o600)
        os.chmod(secret, 0)
        code, _, _, out = self.run_lint("--check")
        self.assertEqual(code, 2, out)
        self.assertIn("cannot check", out)
        os.chmod(secret, 0o600)

        self.put({"docs/locked/a.md": "clean\n"})
        locked = os.path.join(self.repo, "docs/locked")
        self.addCleanup(os.chmod, locked, 0o700)
        os.chmod(locked, 0)
        code, _, _, out = self.run_lint("--check")
        self.assertEqual(code, 2, out)
        self.assertIn("cannot check", out)
        os.chmod(locked, 0o700)


if __name__ == "__main__":
    unittest.main()
