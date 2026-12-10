"""Reports every tracked line that ties talOS to one game or robot.

    python3 tools/check_year_agnostic.py [--check] [--summary]

REQ-CONTRACT-48: talOS holds no game data or rules and names no robot
repository's nodes or labels. This lint lists each tracked line that breaks
it, as `<path>:<line>: <class>: <matched text>`, sorted by path then line,
then one line `year-agnostic: <N> line(s) in <M> file(s)` (a line with two
hits prints both and counts once). A phrase wrapped over a line break
(prose, a list item, or a comment or quote continued in its own style on
the next line; _continues) is reported at its first line, its text joined
by one space (hits_in). Each tracked path is itself
matched too, so a binary file named for a game is listed: a hit in the path
prints as line 0, before that file's line hits, and counts as one line.

The classes (CLASSES) match what names a game or a robot, never a bare
year, so dates, vendor versions (WPILib, GradleRIO, a RoboRIO image),
seeds, topic segments and bundle stamps are not hits by construction.

It reads the files `git ls-files` lists in the work tree whose `tools/`
holds this script (the workspace root), except EXEMPT. A symbolic link's
target path (`os.readlink`) is scanned as line 1 without dereferencing; a
directory (a submodule), a file missing from the work tree and a file with a
NUL byte (binary) have no contents read, though their paths are matched; an
unreadable tracked file or parent directory fails closed with exit 2; a byte
that is not UTF-8 is read as U+FFFD, so it hides no hit on another line.

Flags:
  (none)     report mode: exit 0 whatever it finds
  --check    exit 1 if any line is reported, 0 if none
  --summary  print only each class's hit count and the summary line
Exit 2: a usage error, the workspace root is not a git work tree, or a
tracked file or parent directory cannot be read.
tools/source_lints.sh runs `--check` so any hit outside EXEMPT fails CI and
prepush.
"""

import argparse
import os
import re
import stat
import sys

if __package__:
    from . import git_workspace as _git_workspace
else:
    try:
        from tools import git_workspace as _git_workspace
    except ModuleNotFoundError as _err:
        if _err.name not in ("tools", "tools.git_workspace"):
            raise
        for _candidate in (
            os.path.dirname(os.path.abspath(__file__)),
            os.path.dirname(os.path.realpath(__file__)),
        ):
            if os.path.isfile(os.path.join(_candidate, "git_workspace.py")):
                if _candidate not in sys.path:
                    sys.path.insert(0, _candidate)
                break
        import git_workspace as _git_workspace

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
        r"|(?:field|game|season|layout) 20\d\d(?!(?:\d|[./-]\d))",
        re.IGNORECASE)),
)


class CannotCheck(Exception):
    pass


# A line's leading marker after indentation, one named group per kind,
# followed by a space, a tab or the line's end. `*` is a comment
# marker only inside a `/*` block (_style); elsewhere it is a bullet. A list
# number has at most three digits, so a year starting a line is text.
_MARKER = re.compile(
    r"[ \t]*(?:(?:(?P<html><!--)|(?P<block>/\*+)"
    r"|(?:(?P<comment>/{2,}|#+|--|;+)|(?P<quote>>(?:[ \t]*>)*)"
    r"|(?P<star>\*(?!/))|(?P<bullet>[-+*]|\d{1,3}[.)]))(?=[ \t]|$))"
    r"[ \t]*)?")
# A comment after code (`x = 1  # note`): `//` or `#` between blanks.
_TRAILING = re.compile(r"(?<=[ \t])(/{2,}|#+)(?=[ \t])")


def _style(line, in_block):
    """(style, where the text after the marker starts) of one line.

    style: "plain" (no marker), "item" (a list bullet or number), "html"
    or "block" (a line opening `<!--` or `/*`), "*" (a `*` line inside a
    block), or the comment or quote marker itself (`//`, `###`, `>>`)."""
    match = _MARKER.match(line)
    kind = match.lastgroup
    if kind is None:
        return "plain", match.end()
    marker = match.group(kind)
    if kind == "star":
        return ("*" if in_block else "item"), match.end()
    if kind == "bullet":
        return "item", match.end()
    if kind == "quote":
        return ">" * marker.count(">"), match.end()
    if kind == "comment":
        return marker, match.end()
    return kind, match.end()


def _continues(first, second):
    """Whether a line of style `second` continues one of style `first`.

    A wrap continues the same prose or the same comment or quote style:
    prose (a list item's or an opened `<!--` comment's text included) with
    a plain line, `//` with `//` (`///` with `///`), `#` with `#`, `--`,
    `;` and `>` runs with the same run, a `/*` or `*` line with a `*` line
    of its block. A new list item, a new comment, and code then a comment
    (or a comment then code) start something new, so they never join."""
    if second == "plain":
        return first in ("plain", "item", "html")
    if second == "*":
        return first in ("block", "*")
    return second not in ("item", "html", "block") and first == second


def _positioned(text):
    """[(start, end, class, matched text)] in one string, by position."""
    found = [(match.start(), match.end(), name, match.group(0))
             for name, pattern in CLASSES for match in pattern.finditer(text)]
    found.sort()
    return found


def line_hits(line):
    """[(class, matched text)] in one line, by position."""
    return [(name, matched) for _, _, name, matched in _positioned(line)]


def hits_in(text):
    """[(line, class, matched text)] in line order, then position.

    Prose and comments wrap, so a line is also joined by one space to the
    next line's text (after its marker) when the next line continues it
    (_continues; `splitlines` drops a CRLF's `\\r`), and a hit that starts
    in the first line and ends in the second is reported at the first
    line, after that line's own hits. A hit inside one line is reported
    only at its own line."""
    lines = text.splitlines()
    hits = []
    in_block = False
    # Per line: (style it is judged by as a continuation, where its text
    # starts, style a continuation of it must have). A code line's trailing
    # comment wraps onto a comment line, so it sets only the last.
    styles = []
    for line in lines:
        style, start = _style(line, in_block)
        trailing = _TRAILING.search(line) if style == "plain" else None
        styles.append((style, start,
                       trailing.group(1) if trailing else style))
        if style == "block":
            in_block = "*/" not in line[start:]
        elif in_block and "*/" in line:
            in_block = False
    for number, line in enumerate(lines, 1):
        hits.extend((number, name, matched)
                    for name, matched in line_hits(line))
        if number == len(lines):
            break
        following = lines[number]
        second, start, _ = styles[number]
        if not _continues(styles[number - 1][2], second):
            continue
        head = following[start:]
        tail = line.rstrip()
        if not head or not tail:
            continue
        hits.extend((number, name, matched)
                    for begin, end, name, matched
                    in _positioned(tail + " " + head)
                    if begin < len(tail) and end > len(tail) + 1)
    return hits


def tracked(root):
    """The tracked paths under `root`, which must be a work tree's top."""
    _git_workspace.repo_root(root, verify_toplevel=True, error_cls=CannotCheck)
    return sorted(_git_workspace.tracked_files(
        root, exclude_submodules=False, error_cls=CannotCheck))


def read(root, path):
    """(is_symlink, text) for a scanned entry, or (False, None) if skipped.

    A tracked path deleted from the work tree returns (False, None). Any
    other stat/read error (e.g. PermissionError on an unreadable file or
    parent directory) raises CannotCheck so the check fails closed. A
    tracked symbolic link returns (True, target_path) via os.readlink
    without dereferencing.
    """
    full = os.path.join(root, path)
    try:
        st = os.lstat(full)
    except FileNotFoundError:
        return False, None
    except OSError as error:
        raise CannotCheck(f"{path}: {error}") from error
    if stat.S_ISLNK(st.st_mode):
        try:
            target = os.readlink(os.fsencode(full))
        except OSError as error:
            raise CannotCheck(f"{path}: {error}") from error
        return True, target.decode("utf-8", errors="replace")
    if not stat.S_ISREG(st.st_mode):
        return False, None
    try:
        with open(full, "rb") as f:
            data = f.read()
    except OSError as error:
        raise CannotCheck(f"{path}: {error}") from error
    if b"\0" in data:
        return False, None
    return False, data.decode("utf-8", errors="replace")


def scan(root):
    """{path: [(line, class, matched text)]} for every path with a hit."""
    found = {}
    for path in tracked(root):
        if path in EXEMPT:
            continue
        # Line 0: the path itself.
        hits = [(0, name, matched) for name, matched in line_hits(path)]
        is_link, text = read(root, path)
        if text is not None:
            if is_link:
                hits.extend((1, name, matched)
                            for name, matched in line_hits(text))
            else:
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
