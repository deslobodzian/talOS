"""Checks that every TODO.md entry a tracked file cites still exists.

    python3 tools/check_todo_citations.py [--base REV]  # anywhere in the work tree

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
`- [ ] **<ID> — <summary>**`. An ID that TODO.md mentions only inside another
entry's text, or as an entry ticked `[x]`, is not held: nothing tracks it.
Ticked `[x]`/`[X]` entries (closed items must be removed rather than ticked),
malformed `- [ ]` entries missing the `— <summary>**`, and duplicate open
`<ID>` entries in TODO.md are refused.

tools/todo_citations_baseline.txt (BASELINE) lists known citations, one
`<ID> <path>` per line: every citation of that ID in that file passes. A
line that no citation matches fails, and with `--base REV`
(tools/source_lints.sh passes CI's and prepush's) a line that the baseline
at the merge base with `REV` lacks fails too (a renamed file may carry its
old path's ID once the old line is gone; a base without the file holds no
line), so the list only shrinks. Without `--base` growth is not checked
and the summary says so.

Symbolic links are not followed (the file a tracked link names is checked
as itself when it is tracked), and a tracked file missing from the work
tree has nothing to cite.

Prints each finding as `file:line: cites <ID>, which TODO.md does not hold`.
Exit: 0 none, 1 a finding, 2 it cannot check (not in a git work tree, no
TODO.md, a file it cannot read, a malformed or symlinked baseline, bad
arguments or unreachable `--base`).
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
TICKED_ENTRY = re.compile(r"^\s*-\s*\[[xX]\]")
OPEN_CHECKBOX = re.compile(r"^\s*-\s*\[ \]")
OPEN_ENTRY_ID = re.compile(r"^\s*-\s*\[ \]\s*\*\*([A-Z]+-\d+)\b")
VALID_ENTRY = re.compile(r"^- \[ \] \*\*([A-Z]+)-(\d+) — (.+?)\*\*")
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


def todo_entry_problems(todo_text):
    """[(line, message)] for ticked [x]/[X] entries, malformed open entries,
    and duplicate open IDs in TODO.md."""
    problems, seen = [], {}
    for number, line in enumerate(todo_text.splitlines(), 1):
        if TICKED_ENTRY.match(line):
            problems.append((
                number,
                f"ticked entry left in {TODO}; remove closed items instead of "
                "ticking [x]",
            ))
            continue
        if OPEN_CHECKBOX.match(line):
            id_match = OPEN_ENTRY_ID.match(line)
            if id_match:
                entry = id_match.group(1)
                if entry in seen:
                    problems.append((
                        number,
                        f"duplicate open entry {entry} (first at line "
                        f"{seen[entry]})",
                    ))
                else:
                    seen[entry] = number
            valid_match = VALID_ENTRY.match(line)
            if not valid_match or not valid_match.group(3).strip():
                problems.append((
                    number,
                    "malformed open entry; expected '- [ ] **<ID> — "
                    "<summary>**'",
                ))
    return problems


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


def baseline_growth(current, base, renames=None):
    """Findings for lines of BASELINE (`current`, {(ID, path): line}) that
    the baseline at the merge base (`base`, {(ID, path): line} or set)
    lacks: the list only shrinks. `renames` maps each path git found renamed
    since the base to its old path; a renamed path may carry its old path's
    ID once the old path's line is gone."""
    renames = renames or {}
    problems = []
    for (entry, path), number in sorted(current.items(),
                                        key=lambda item: item[1]):
        if (entry, path) in base:
            continue
        old = renames.get(path)
        if old is not None and (entry, old) in base and (entry,
                                                         old) not in current:
            continue
        problems.append(
            f"{BASELINE}:{number}: {entry} {path}: is not in the baseline at "
            f"the base; the list only shrinks")
    return problems


def base_baseline(root, base):
    """({(ID, path): line} of BASELINE at the merge base with `base`,
    {new path: old path} of renames from it to the work tree) for
    `--base REV`; CannotCheck when git cannot say or the base list is
    malformed or not a regular file. A merge base with no baseline holds no
    line, so every line a branch introduces fails under --base."""
    rev = git(root, "merge-base", base, "HEAD").strip()
    ls = git(root, "ls-tree", rev, "--", BASELINE).strip()
    if not ls:
        return {}, {}
    parts = ls.split(None, 3)
    if len(parts) < 3 or parts[1] != "blob" or parts[0] == "120000":
        raise CannotCheck(
            f"--base {base}: {BASELINE} at {rev} is not a regular file")
    try:
        entries = parse_baseline(git(root, "show", f"{rev}:{BASELINE}"))
    except CannotCheck as error:
        raise CannotCheck(f"--base {base}: {rev}: {error}") from error
    fields = git(root, "diff", "-M", "--name-status", "-z", rev,
                 "--").split("\0")
    renames, i = {}, 0
    while i < len(fields) and fields[i]:
        if fields[i][:1] in "RC":
            if fields[i][0] == "R":
                renames[fields[i + 2]] = fields[i + 1]
            i += 3
        else:
            i += 2
    return entries, renames


def check(files, read, out=sys.stdout, base=None):
    """Prints each finding; returns how many there were. `files` is every
    tracked path; `read` returns a file's text, or None for a file with
    nothing to check (binary, a link, missing). `base` is `base_baseline`'s
    answer for `--base`: BASELINE is then held to the list at the merge
    base (`baseline_growth`). CannotCheck when TODO.md or the baseline
    cannot be read."""
    if TODO not in files:
        raise CannotCheck(f"no {TODO} to hold the citations")
    todo_text = read(TODO)
    if todo_text is None:
        raise CannotCheck(f"no {TODO} to hold the citations")
    held, unlisted = held_entries(todo_text)
    entry_problems = todo_entry_problems(todo_text)
    families = FAMILIES | {entry.split("-")[0] for entry in held}
    pattern = citation_pattern(families)
    baseline = {}
    if BASELINE in files:
        baseline_text = read(BASELINE)
        if baseline_text is None:
            raise CannotCheck(f"cannot read {BASELINE}")
        baseline = parse_baseline(baseline_text)

    findings, matched = 0, set()
    for number, message in entry_problems:
        findings += 1
        print(f"{TODO}:{number}: {message}", file=out)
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
    if base is not None:
        base_entries, renames = base
        for problem in baseline_growth(baseline, base_entries, renames):
            findings += 1
            print(problem, file=out)
    if findings:
        print(f"{findings} finding(s)", file=out)
    else:
        details = []
        if baseline:
            details.append(f"{len(baseline)} baseline line(s)")
        if base is None:
            details.append("baseline growth not compared: no --base")
        suffix = f" ({'; '.join(details)})" if details else ""
        print(f"every cited {TODO} entry exists{suffix}", file=out)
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


def main(argv=None):
    args = list(sys.argv[1:] if argv is None else argv)
    base = None
    if args:
        if len(args) != 2 or args[0] != "--base" or not args[1]:
            print("usage: check_todo_citations.py [--base REV]",
                  file=sys.stderr)
            return 2
        base = args[1]
    try:
        root = git(os.getcwd(), "rev-parse", "--show-toplevel").strip()
        base_state = base_baseline(root, base) if base is not None else None
        return 1 if check(tracked_files(root), reader(root),
                          base=base_state) else 0
    except CannotCheck as error:
        print(f"check_todo_citations: cannot check: {error}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
