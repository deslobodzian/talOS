"""Allowlist/frozen-baseline parsing, merge-base ratchet, and lint engine.

Top internal layer of `tools/test_time`: depends on `.scanner` and
`.build_graph`. Parses `tools/lint_test_time_allowlist.txt` and
`tools/lint_test_time_frozen.txt`, enforces the shrink-only git merge-base
ratchet (`frozen_growth`, `base_frozen`), verifies reviewed test lane claims,
and reports every finding (`lint`).
"""

import subprocess
import sys

from .build_graph import (
    BuildGraph,
    LANES,
    OUTSIDE_BAZEL,
    check_lane,
    claimed_lane,
)
from .scanner import (
    ALLOWED_KINDS,
    is_studio_test,
    is_test_helper,
    is_test_source,
    scan,
)

ALLOWLIST = "tools/lint_test_time_allowlist.txt"
BASELINE = "baseline:"

# The baseline is closed: the file below, in the tree being linted, holds
# every (path, kind) a `baseline:` line may name with its exact count (its
# header says why). It is the tree's own, so a tree without it (a fixture,
# another repository running these lints) has no baseline, and every
# `baseline:` line there fails.
FROZEN = "tools/lint_test_time_frozen.txt"


def parse_frozen(text):
    """({(path, kind): count}, [errors]) from the frozen baseline's text."""
    frozen, errors = {}, []
    for number, line in enumerate((text or "").removeprefix(
            "\ufeff").splitlines(), 1):
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        fields = line.split()
        if (len(fields) != 3 or fields[1] not in ALLOWED_KINDS or
                not fields[2].isdigit() or int(fields[2]) < 1 or
                (fields[0], fields[1]) in frozen):
            errors.append(f"{FROZEN}:{number}: want one `<path> sleep|clock|"
                          f"random|io|lock|retry <count>` per key: {line}")
            continue
        frozen[(fields[0], fields[1])] = int(fields[2])
    return frozen, errors


def parse_allowlist(text):
    """({(path, kind): count or None}, [errors], {(path, kind): reason},
    {(path, kind): baseline count}) from the allowlist's text. A line whose
    reason starts `baseline:` records hits observed unreviewed when a
    pattern was added: it needs a count, may sit beside one reviewed line
    of the same file and kind, and the two counts add up."""
    text = text.removeprefix("\ufeff")
    entries, errors, reasons, baseline = {}, [], {}, {}
    for number, line in enumerate(text.splitlines(), 1):
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        fields = line.split(None, 2)
        count = None
        if len(fields) == 3 and fields[2][:1].isdigit():
            first, _, reason = fields[2].partition(" ")
            count = int(first) if first.isdigit() and int(first) > 0 else 0
            fields[2] = reason.strip()
        if (len(fields) < 3 or not fields[2] or count == 0 or
                fields[1] not in ALLOWED_KINDS):
            errors.append(f"{ALLOWLIST}:{number}: want `<path> sleep|clock|"
                          f"random|io|lock|retry [<count>] <reason>`: {line}")
            continue
        key = (fields[0], fields[1])
        observed = fields[2].startswith(BASELINE)
        if key in (baseline if observed else reasons):
            errors.append(f"{ALLOWLIST}:{number}: duplicate entry for "
                          f"`{fields[0]} {fields[1]}`")
            continue
        if observed and count is None:
            errors.append(f"{ALLOWLIST}:{number}: a baseline line needs its "
                          f"count: {line}")
            continue
        if observed:
            baseline[key] = count
        else:
            reasons[key] = fields[2]
            entries[key] = count
    for key, count in baseline.items():
        if key in entries and entries[key] is None:
            errors.append(f"{ALLOWLIST}: `{key[0]} {key[1]}` has a baseline "
                          f"line beside a line with no count")
        entries[key] = (entries.get(key) or 0) + count
    return entries, errors, reasons, baseline


def frozen_growth(current, base, renames=None):
    """Findings for lines of FROZEN (`current`, {(path, kind): count}) that
    the frozen baseline at the merge base (`base`, the same) lacks or holds
    at a lower count: the baseline only shrinks, so one commit cannot raise
    a baseline count in both ALLOWLIST and FROZEN together. `renames` maps
    each path git found renamed since the base to its old path; a renamed
    path may carry its old path's count or lower once the old key is gone."""
    renames = renames or {}
    failures = []
    for (path, kind), count in sorted(current.items()):
        if (path, kind) in base:
            was = base[(path, kind)]
            if count > was:
                failures.append(
                    f"{FROZEN}: `{path} {kind}` count {count} is above {was} "
                    f"at the base; the baseline only shrinks")
            continue
        old = renames.get(path)
        if old is not None and (old, kind) in base and (old,
                                                        kind) not in current:
            was = base[(old, kind)]
            if count > was:
                failures.append(
                    f"{FROZEN}: `{path} {kind}` (renamed from `{old}`) count "
                    f"{count} is above {was} at the base; the baseline only "
                    f"shrinks")
            continue
        failures.append(
            f"{FROZEN}: `{path} {kind} {count}` is not in the frozen list at "
            f"the base; the baseline only shrinks")
    return failures


def base_frozen(base, root=None):
    """({(path, kind): count} of FROZEN at the merge base with `base`,
    {new path: old path} of renames from it to the work tree) for
    `--base REV`; ValueError when git cannot say or the base file is
    malformed or not a regular file. A merge base without FROZEN holds no
    entry, so every line a branch introduces fails under --base."""

    def git(*args):
        proc = subprocess.run(["git", *args], cwd=root, capture_output=True)
        if proc.returncode:
            raise ValueError(f"--base {base}: git {' '.join(args)}: "
                             f"{proc.stderr.decode(errors='replace').strip()}")
        return proc.stdout.decode("utf-8", errors="replace")

    rev = git("merge-base", base, "HEAD").strip()
    ls = git("ls-tree", rev, "--", FROZEN).strip()
    if not ls:
        return {}, {}
    parts = ls.split(None, 3)
    if len(parts) < 3 or parts[1] != "blob" or parts[0] == "120000":
        raise ValueError(
            f"--base {base}: {FROZEN} at {rev} is not a regular file")
    counts, errors = parse_frozen(git("show", f"{rev}:{FROZEN}"))
    if errors:
        raise ValueError(f"--base {base}: {FROZEN} at {rev} does not parse: "
                         f"{errors[0]}")
    fields = git("diff", "-M", "--name-status", "-z", rev, "--").split("\0")
    renames, i = {}, 0
    while i < len(fields) and fields[i]:
        if fields[i][:1] in "RC":
            if fields[i][0] == "R":
                renames[fields[i + 2]] = fields[i + 1]
            i += 3
        else:
            i += 2
    return counts, renames


def lint(files, read, allowlist_text, out=sys.stdout, base=None):
    """Prints each failure; returns how many there were. The frozen
    baseline is the tree's own FROZEN file, read through `read`. `base` is
    `base_frozen`'s answer for `--base`: FROZEN is then held against the
    merge base (`frozen_growth`)."""
    hits = scan(files, read)
    allowed, errors, reasons, baseline = parse_allowlist(allowlist_text)
    frozen_set, frozen_errors = parse_frozen(
        read(FROZEN) if FROZEN in files else "")
    errors += frozen_errors
    if base is not None:
        base_counts, renames = base
        errors += frozen_growth(frozen_set, base_counts, renames)
    for error in errors:
        print(error, file=out)
    failures = len(errors)
    for (path, kind), count in sorted(baseline.items()):
        frozen = frozen_set.get((path, kind))
        if frozen is None:
            failures += 1
            print(f"{ALLOWLIST}: `{path} {kind}` is no hit the baseline "
                  f"froze ({FROZEN}); a new hit is removed, or reviewed "
                  f"above with its lane and reason, not baselined", file=out)
        elif count > frozen:
            failures += 1
            print(f"{ALLOWLIST}: `{path} {kind}` baseline {count} is above "
                  f"its frozen {frozen}; the baseline only shrinks", file=out)
        elif count < frozen:
            failures += 1
            print(f"{ALLOWLIST}: `{path} {kind}` baseline {count} is below "
                  f"its frozen {frozen}; lower its line in {FROZEN} to "
                  f"{count}, so the baseline cannot grow back", file=out)
    # Judged once the allowlist parses: a malformed baseline line is not
    # yet a missing one.
    for path, kind in sorted(set(frozen_set) - set(baseline)
                             if not errors else ()):
        failures += 1
        print(f"{ALLOWLIST}: `{path} {kind}` is frozen with no baseline "
              f"line; delete its line from {FROZEN}, so the frozen set "
              f"shrinks with the baseline", file=out)
    graph = BuildGraph(files, read)
    tracked = set(files)
    unverified = 0
    for (path, kind), reason in sorted(reasons.items()):
        if not (is_test_source(path) or is_test_helper(path) or
                is_studio_test(path)):
            continue
        lane = claimed_lane(reason)
        if lane is None:
            failures += 1
            rules = sorted(f"{label} ({rule_lane})"
                           for label, rule_lane in graph.reach(path)[0])
            print(f"{ALLOWLIST}: `{path} {kind}` names no lane; a test's "
                  f"reason starts with its lane ({', '.join(LANES)}), the "
                  f"one its target's tags put it in (docs/TESTING.md §9), "
                  f"or the build that runs it outside Bazel "
                  f"({', '.join(OUTSIDE_BAZEL)})" +
                  (f": {', '.join(rules)}" if rules else ""), file=out)
            continue
        wrong, notes = check_lane(path, lane, graph, tracked, read)
        for problem in wrong:
            failures += 1
            print(f"{ALLOWLIST}: `{path} {kind}` {problem}", file=out)
        if notes and not wrong:
            unverified += 1
            print(f"unverified lane claim: `{path} {kind}` says {lane}: "
                  f"{'; '.join(notes)}", file=out)
    for (path, kind), lines in sorted(hits.items()):
        where = ", ".join(str(n) for n in lines)
        if (path, kind) not in allowed:
            failures += 1
            if kind == "random":
                print(f"{path}:{where}: {kind} (METHODOLOGY.md §9; REQ-RT-17)."
                      f" Node code must be deterministic; remove randomness "
                      f"or list it in {ALLOWLIST} with its reason.",
                      file=out)
            elif kind in ("io", "lock"):
                print(f"{path}:{where}: {kind} (RULES.md 3; METHODOLOGY.md §10;"
                      f" REQ-RT-06, REQ-RT-17). Node code must not do blocking"
                      f" I/O, locks, logging, or print; move it out of node"
                      f" code or list non-update() uses in {ALLOWLIST} with a"
                      f" count and reason.", file=out)
            else:
                print(f"{path}:{where}: {kind} (docs/TESTING.md §6.1, §8.1; "
                      f"METHODOLOGY.md §9). Wait on an event, take the clock "
                      f"as a parameter, or list it in {ALLOWLIST} with its "
                      f"reason.", file=out)
            continue
        count = allowed[(path, kind)]
        if count is not None and len(lines) > count:
            failures += 1
            if kind in ("io", "lock"):
                print(f"{path}:{where}: {len(lines)} {kind} hits, {count} "
                      f"allowed by {ALLOWLIST} (RULES.md 3; METHODOLOGY.md "
                      f"§10).", file=out)
            elif kind == "random":
                print(f"{path}:{where}: {len(lines)} {kind} hits, {count} "
                      f"allowed by {ALLOWLIST} (METHODOLOGY.md §9; REQ-RT-17).",
                      file=out)
            else:
                print(f"{path}:{where}: {len(lines)} {kind} hits, {count} "
                      f"allowed by {ALLOWLIST} (docs/TESTING.md §6.1, §8.1). "
                      f"Wait on an event or take the clock as a parameter.",
                      file=out)
        elif count is not None and len(lines) < count:
            failures += 1
            observed = baseline.get((path, kind), 0)
            if observed:
                fewer = count - len(lines)
                lower = (f"lower its baseline line to {observed - fewer}"
                         if fewer < observed else
                         f"delete its baseline line and lower the other to "
                         f"{len(lines)}")
                print(f"{ALLOWLIST}: `{path} {kind}` allows {count} hits "
                      f"(baseline {observed}), more than its {len(lines)}; "
                      f"{lower}", file=out)
            else:
                print(f"{ALLOWLIST}: `{path} {kind} {count}` allows more than "
                      f"its {len(lines)} hits; lower it to {len(lines)}",
                      file=out)
    for path, kind in sorted(set(allowed) - set(hits)):
        failures += 1
        print(f"{ALLOWLIST}: stale entry `{path} {kind}`: no such hit left; "
              f"delete the line", file=out)
    if not failures:
        note = (" (frozen baseline held to base)" if base is not None
                else " (frozen baseline not compared: no --base)")
        print(f"no new test-time or retry hits ({len(allowed)} allowlisted, "
              f"{unverified} unverified lane claims){note}", file=out)
    return failures
