"""Reports every tracked line that ties talOS to one game or robot.

    python3 tools/check_year_agnostic.py [--check] [--summary]

REQ-CONTRACT-48: talOS holds no game data or rules and names no robot
repository's nodes or labels. This lint lists each tracked line that breaks
it, as `<path>:<line>: <class>: <matched text>`, sorted by path then line,
then one line `year-agnostic: <N> line(s) in <M> file(s)` (a line with two
hits prints both and counts once). Each tracked path is itself matched too,
so a binary file named for a game is listed: a hit in the path prints as
line 0, before that file's line hits, and counts as one line.

The classes (CLASSES) match what names a game or a robot, never a bare
year, so dates, vendor versions (WPILib, GradleRIO, a RoboRIO image),
seeds, topic segments and bundle stamps are not hits by construction.

It reads the files `git ls-files` lists in the work tree whose `tools/`
holds this script (the workspace root), except EXEMPT. The contents of a
symbolic link, a directory (a submodule), a file missing from the work tree
and a file with a NUL byte (binary) are not read, though their paths are
matched; a byte that is not UTF-8 is read as U+FFFD, so it hides no hit on
another line.

Flags:
  (none)     report mode: exit 0 whatever it finds
  --check    exit 1 if any line is reported, 0 if none
  --summary  print only each class's hit count and the summary line
Exit 2: a usage error, or the workspace root is not a git work tree.
tools/source_lints.sh runs `--summary` in report mode until the tree holds
no hit (TODO.md ARCH-5).
"""

import argparse
import os
import re
import subprocess
import sys

# Paths never scanned, each with why.
EXEMPT = {
    # Dated bench evidence (REQ-CONTRACT-48 exempts it).
    "docs/BENCH_RESULTS.md",
    # The backlog names what is still to be removed (REQ-CONTRACT-48).
    "TODO.md",
    # Generated lock file: registry hashes and versions.
    "MODULE.bazel.lock",
    # This lint's own patterns.
    "tools/check_year_agnostic.py",
    # Its test's fixtures.
    "tools/check_year_agnostic_test.py",
}

# A number token: not adjoining a digit or another number's decimal point.
_NUM_START = r"(?<![\d.])"
_NUM_END = r"(?!\.?\d)"

# (class, compiled pattern), in report order. A year alone never matches:
# each pattern needs a game's or robot's word beside it.
CLASSES = (
    ("robot-repository",
     re.compile(r"(?<![A-Za-z0-9])20\d\d[-_ ]robot(?![A-Za-z0-9])",
                re.IGNORECASE)),
    ("game-name", re.compile(
        r"(?i:rebuilt[_-]20\d\d|20\d\d[_-]rebuilt)"
        # Upper case only: "rebuilt" is ordinary English.
        r"|\bREBUILT\b"
        r"|(?i:\b(?:Reefscape|Crescendo|Charged Up|Rapid React"
        r"|Infinite Recharge)\b)")),
    # Upper case whole words only: each is also ordinary English.
    ("game-element",
     re.compile(r"\b(?:FUEL|HUB|TRENCH|OUTPOST|DEPOT|BUMP|TOWER|CHUTE)\b")),
    ("field-preset", re.compile(r"(?:kField|Field|field_)20\d\d")),
    ("field-dimension", re.compile(
        _NUM_START + r"(?:16\.54\d*|8\.069\d*|17\.548|8\.052|651\.22"
        r"|317\.69)" + _NUM_END)),
    # A year then a game's word, spaced or joined (`2026 field`,
    # `2026_field`, `2026field`), a word hyphen/underscore-joined to a year
    # (`drive_layout_2026.json`, `layout_2026/01_drive.json`,
    # `field_2026-1.xml`, `game_2026.2.xml`, `season-2026/27.md`), or a word
    # followed by a space and a year where no digit or `.`, `/` or `-` and a
    # digit follows it, so prose dates/versions (`season 2026.2.1`,
    # `field 2026-03-01`, `game 2026/27`) stay out of hits.
    ("game-year", re.compile(
        r"(?<!\d)20\d\d[-_ ]?(?:field|game|season|drivetrain|config|layout"
        r"|cell|session|FRC Game Manual)"
        r"|(?:field|game|season|layout)[-_]20\d\d(?!\d)"
        r"|(?:field|game|season|layout) 20\d\d(?!(?:\d|[./-]\d))")),
)


class CannotCheck(Exception):
    pass


def line_hits(line):
    """[(class, matched text)] in one line, by position."""
    on_line = []
    for name, pattern in CLASSES:
        for match in pattern.finditer(line):
            on_line.append((match.start(), name, match.group(0)))
    on_line.sort()
    return [(name, matched) for _, name, matched in on_line]


def hits_in(text):
    """[(line, class, matched text)] in line order, then position."""
    return [(number, name, matched)
            for number, line in enumerate(text.splitlines(), 1)
            for name, matched in line_hits(line)]


def tracked(root):
    """The tracked paths under `root`, which must be a work tree's top."""
    try:
        top = subprocess.run(["git", "rev-parse", "--show-toplevel"],
                             cwd=root, capture_output=True)
    except OSError as error:
        raise CannotCheck(f"git: {error}") from error
    if top.returncode or (os.path.realpath(os.fsdecode(top.stdout.strip()))
                          != os.path.realpath(root)):
        raise CannotCheck(f"{root} is not the top of a git work tree")
    listed = subprocess.run(["git", "ls-files", "-z"], cwd=root,
                            capture_output=True)
    if listed.returncode:
        raise CannotCheck("git ls-files: " +
                          listed.stderr.decode(errors="replace").strip())
    return sorted(os.fsdecode(p) for p in listed.stdout.split(b"\0") if p)


def read(root, path):
    """The file's text, or None when it is not a scanned file."""
    full = os.path.join(root, path)
    if os.path.islink(full) or not os.path.isfile(full):
        return None
    try:
        with open(full, "rb") as f:
            data = f.read()
    except OSError:
        return None
    if b"\0" in data:
        return None
    return data.decode("utf-8", errors="replace")


def scan(root):
    """{path: [(line, class, matched text)]} for every path with a hit."""
    found = {}
    for path in tracked(root):
        if path in EXEMPT:
            continue
        # Line 0: the path itself.
        hits = [(0, name, matched) for name, matched in line_hits(path)]
        text = read(root, path)
        if text is not None:
            hits.extend(hits_in(text))
        if hits:
            found[path] = hits
    return found


def report(found, summary, out):
    lines = sum(len({line for line, _, _ in hits})
                for hits in found.values())
    if summary:
        counts = {name: 0 for name, _ in CLASSES}
        for hits in found.values():
            for _, name, _ in hits:
                counts[name] += 1
        for name, count in counts.items():
            print(f"year-agnostic: {name}: {count} hit(s)", file=out)
    else:
        for path in sorted(found):
            for line, name, matched in found[path]:
                print(f"{path}:{line}: {name}: {matched}", file=out)
    print(f"year-agnostic: {lines} line(s) in {len(found)} file(s)", file=out)
    return lines


def main(argv=None):
    parser = argparse.ArgumentParser(
        prog="check_year_agnostic.py",
        description="Report tracked lines that name a game or a robot "
        "repository (REQ-CONTRACT-48).")
    parser.add_argument("--check", action="store_true",
                        help="exit 1 if any line is reported")
    parser.add_argument("--summary", action="store_true",
                        help="print only per-class counts and the summary")
    args = parser.parse_args(argv)
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(errors="backslashreplace")
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    try:
        found = scan(root)
    except CannotCheck as error:
        print(f"check_year_agnostic: cannot check: {error}", file=sys.stderr)
        return 2
    lines = report(found, args.summary, sys.stdout)
    return 1 if args.check and lines else 0


if __name__ == "__main__":
    sys.exit(main())
