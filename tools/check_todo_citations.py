"""Checks that every TODO.md entry a tracked file cites still exists.

    python3 tools/check_todo_citations.py   # anywhere in the work tree

A citation is an area ID of TODO.md's form, `<FAMILY>-<N>` (capitals, a
hyphen, digits), in any tracked file but the ones SKIPPED names, the
directories SKIPPED_DIRS names and binary files (a NUL byte). The family
is one of FAMILIES, every family TODO.md has used, or one its entries use
now: a family whose last entry closed is still checked, and an entry of a
family FAMILIES lacks fails until it is added there. The ID must stand
alone: one directly after another word and a hyphen (a requirement ID's
tail, `REQ-` then family and number, or a FEATURES.md ID's) is not a
citation, nor is one in lowercase, nor one split across two lines.

TODO.md holds an ID only as an open entry of its own: a line
`- [ ] **<ID> `. An ID that TODO.md mentions only inside another entry's
text, or as an entry ticked `[x]`, is not held: nothing tracks it.

tools/todo_citations_baseline.txt (BASELINE) lists known citations, one
`<ID> <path>` per line: every citation of that ID in that file passes. A
line that no citation matches fails, so the list only shrinks.

Symbolic links are not followed (the file a tracked link names is checked
as itself when it is tracked), and a tracked file missing from the work
tree has nothing to cite.

Prints each finding as `file:line: cites <ID>, which TODO.md does not hold`.
Exit: 0 none, 1 a finding, 2 it cannot check (not in a git work tree, no
TODO.md, a file it cannot read, a malformed baseline line).
"""

import os
import re
import subprocess
import sys

TODO = "TODO.md"
BASELINE = "tools/todo_citations_baseline.txt"
# A dated record, the tests' fixtures of a tool that reads IDs, the
# baseline, and vendored code: none cites an entry that must be open.
SKIPPED = frozenset({TODO, "docs/BENCH_RESULTS.md", "tools/trace_test.py",
                     BASELINE})
SKIPPED_DIRS = ("third_party/",)

# Every family TODO.md's entries have used (its git history, at the time
# this list was written), so a family with no open entry left is still
# checked. A new family is refused until it is added here.
FAMILIES = frozenset("""
    AIM ALLOC API ARCH AUTO BENCH CAM CAN CFG CI DEPLOY DEVICES DOC DRIVE
    DRY EST EVENTS FIELD HW INC LANE LAUNCH LIMIT LINT LOG MAC MATRIX MECH
    OBS OPS PARITY PLATFORM POSE PROTO RADIO REPLAY REPO REPORT RESET RIO RT
    RTMS SAFE SCALE SCOPE SIM SIMPLE SPEC STUDIO TELEMETRY TELEOP TEST TIME
    TOOLS TRACE TRAJ VERIFY VIS VISION WIRE
""".split())

ENTRY = re.compile(r"^- \[ \] \*\*([A-Z]+)-(\d+) ")
BASELINE_LINE = re.compile(r"^([A-Z]+-\d+) (\S.*)$")


class CannotCheck(Exception):
    pass


def held_entries(todo_text):
    """({ID: line} of TODO.md's entries, [(line, ID)] of entries whose
    family FAMILIES lacks)."""
    held, unlisted = {}, []
    for number, line in enumerate(todo_text.splitlines(), 1):
        match = ENTRY.match(line)
        if match:
            entry = f"{match.group(1)}-{match.group(2)}"
            held.setdefault(entry, number)
            if match.group(1) not in FAMILIES:
                unlisted.append((number, entry))
    return held, unlisted


def citation_pattern(families):
    names = "|".join(sorted(families, key=lambda f: (-len(f), f)))
    return re.compile(r"(?<![A-Za-z0-9_-])(?:" + names +
                      r")-\d+(?![A-Za-z0-9_])")


def parse_baseline(text):
    """{(ID, path): line} of BASELINE's lines; CannotCheck on a malformed
    or repeated line."""
    listed = {}
    for number, line in enumerate(text.splitlines(), 1):
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        match = BASELINE_LINE.match(line)
        if not match:
            raise CannotCheck(f"{BASELINE}:{number}: want `<ID> <path>`: "
                              f"{line}")
        key = (match.group(1), match.group(2))
        if key in listed:
            raise CannotCheck(f"{BASELINE}:{number}: {line} is listed twice")
        listed[key] = number
    return listed


def check(files, read, out=sys.stdout):
    """Prints each finding; returns how many there were. `files` is every
    tracked path; `read` returns a file's text, or None for a file with
    nothing to check (binary, a link, missing). CannotCheck when TODO.md
    or the baseline cannot be read."""
    if TODO not in files or read(TODO) is None:
        raise CannotCheck(f"no {TODO} to hold the citations")
    held, unlisted = held_entries(read(TODO))
    families = FAMILIES | {entry.split("-")[0] for entry in held}
    pattern = citation_pattern(families)
    baseline = {}
    if BASELINE in files:
        baseline = parse_baseline(read(BASELINE) or "")

    findings, matched = 0, set()
    for number, entry in unlisted:
        findings += 1
        print(f"{TODO}:{number}: entry {entry}'s family is not in "
              f"tools/check_todo_citations.py's FAMILIES: add it, so a "
              f"citation of the family stays checked once its last entry "
              f"closes", file=out)
    for path in sorted(files):
        if path in SKIPPED or path.startswith(SKIPPED_DIRS):
            continue
        text = read(path)
        if text is None:
            continue
        for number, line in enumerate(text.splitlines(), 1):
            for match in pattern.finditer(line):
                entry = match.group(0)
                if entry in held:
                    continue
                if (entry, path) in baseline:
                    matched.add((entry, path))
                    continue
                findings += 1
                print(f"{path}:{number}: cites {entry}, which {TODO} does "
                      f"not hold", file=out)
    for (entry, path), number in sorted(baseline.items(),
                                        key=lambda item: item[1]):
        if (entry, path) not in matched:
            findings += 1
            print(f"{BASELINE}:{number}: {entry} {path}: no such citation "
                  f"is left; delete the line", file=out)
    print(f"{findings} finding(s)" if findings else
          f"every cited {TODO} entry exists" +
          (f" ({len(baseline)} baseline line(s))" if baseline else ""),
          file=out)
    return findings


def git(root, *args):
    proc = subprocess.run(["git", *args], cwd=root, capture_output=True)
    if proc.returncode:
        raise CannotCheck(f"git {' '.join(args)}: "
                          f"{proc.stderr.decode(errors='replace').strip()}")
    return proc.stdout.decode()


def tracked_files(root):
    return [p for p in git(root, "ls-files", "-z").split("\0") if p]


def reader(root):
    """`read` for `check` over the work tree at `root`."""

    def read(path):
        full = os.path.join(root, path)
        if os.path.islink(full) or os.path.isdir(full):
            return None
        try:
            with open(full, "rb") as f:
                data = f.read()
        except FileNotFoundError:
            return None
        except OSError as error:
            raise CannotCheck(f"{path}: {error}") from error
        if b"\0" in data:
            return None
        return data.decode("utf-8", errors="replace")

    return read


def main():
    try:
        root = git(os.getcwd(), "rev-parse", "--show-toplevel").strip()
        return 1 if check(tracked_files(root), reader(root)) else 0
    except CannotCheck as error:
        print(f"check_todo_citations: cannot check: {error}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
