"""Tag attachment dispatch and traceability check/report orchestration.

Top-level orchestration module of `tools/trace_lib`: combines catalogue,
language attachment engines (`attach_cpp`, `attach_ts`, `attach_py`), and
BUILD AST analysis (`build_ast`) to evaluate requirement coverage, cheapest
tiers, quarantine expiries, package scope, waivers, and unattached baselines.
"""

import datetime
import os
import sys

from .attach_cpp import _cc_attachment
from .attach_py import _python_attachment
from .attach_ts import _ts_attachment
from .build_ast import (
    _parse_build_file,
    _todo_mentions_label,
    quarantined_targets,
    test_source_lanes,
)
from .catalogue import (
    BENCH,
    BRINGUP,
    DATE,
    LANE_RANK,
    QUARANTINE_DAYS,
    REQ_ID,
    REQUIREMENTS,
    TAG_LINE,
    TEST_SOURCE,
    TODO,
    UNATTACHED,
    UNKNOWN_LANE_RANK,
    WAIVERS,
    baseline_growth,
    bazel_packages,
    cited_verification,
    framework_ids,
    headings,
    in_scope,
    open_todo_items,
    parse_cheapest_tier,
    parse_requirements,
    parse_unattached_baseline,
    parse_waivers,
    tracked_directories,
)


def attached_lines(path, text):
    """Line numbers of `text` on which a tag is attached to a test case that
    runs:

    - C++ (`.cc`, `.cpp`): the `//` comment block directly above a gtest
      case, or above a fixture class (`testing::Test` or `TestWithParam`
      base) that a live `TEST_F`, `TEST_P` or `TYPED_TEST` of the file uses
      (no blank line between). Comments, string literals and raw strings
      are no code. Not a case whose suite or name starts with `DISABLED_`,
      whose body or fixture `SetUp` / `SetUpTestSuite` / `SetUpTestCase`
      (same-file inheritance included) has a `GTEST_SKIP` statement of its
      own (outside any block, condition or preprocessor branch), or that
      sits in a preprocessor branch a literal condition rules out (`#if 0`,
      `#if false`, the `#else` of `#if 1`); a branch on anything else
      (`#ifdef __linux__`, `#if defined(__APPLE__)`) is a platform guard
      that compiles on some CI host, and its cases count;
    - TypeScript: the `//` comment block directly above an `it(`, `test(`
      or `describe(` call, not one inside a disabled suite's call
      (`describe.skip(`, `.todo(`, `.skipIf(...)(`, `.runIf(...)(`,
      `xdescribe(`) or one disabled itself, by its name (`.skip`, `.todo`,
      `x`), by a `skip` or `todo` option (any quoting) whose value is a
      literal true one (`true`, a nonzero integer, a non-empty string), by
      an unconditional `<ctx>.skip()` statement in its callback body
      (node:test's `t.skip()`), by an enclosing `if` branch a literal
      condition rules out (`if (false)`, the `else` of `if (true)`), or by
      a short-circuit guard a literal rules out (`false && test(...)`,
      `true || test(...)`); an option object with a spread, or options in
      a variable (a third argument that is not a literal or a function),
      fail closed;
    - Python, as unittest collects: the `#` comment block directly above a
      `test*` method of a `unittest.TestCase` class (its decorators
      included), a line of its docstring, or the same for the class itself
      when it has such a method. A class is a TestCase when a base resolves
      to `unittest.TestCase` (any import alias), names a class ending in
      `TestCase`, or is a TestCase class of the same file; a method of a
      plain class of the file counts when a TestCase class there inherits
      it. Not a case that a skip decorator holds (`skip`, `skipIf`,
      `skipUnless`, `expectedFailure`, under any import alias, on the method,
      its class or a base class of the file; `skipIf` / `skipUnless` /
      `pytest.mark.skipif` skip only on a literal condition that skips, and
      one made of `sys.platform`, `os.name` and `platform.system()` alone is
      a platform guard that runs it), whose body or whose class's `setUp` /
      `setUpClass` has a statement of its own (a `with` block's included)
      that is a `skipTest(` or `pytest.skip(` call or `raise SkipTest`,
      that a later definition of the same name replaces or a `del` removes,
      or that is defined anywhere unittest does not collect (a module-level
      function, a nested function or class, a method of a class no TestCase
      inherits, a branch of an `if` whose condition is neither literal nor
      a platform guard).

    Anything else (a file header, a helper, a note between tests, a tag
    inside a test's body) is not attached.

    A case may also skip on a condition decided at run time, which
    `attachment` names: a skip statement of those kinds under a condition,
    a loop or a preprocessor branch (including a gtest fixture's `SetUp` or
    a node:test callback's `<ctx>.skip()`); a skip decorator, `skip` or
    `todo` option, enclosing TypeScript `if`, or short-circuit `&&`/`||`
    guard whose condition is no literal (a platform guard runs it). Such a
    case holds its tags. Left to review (not read): a skip inside a helper
    function, a C++ macro alias for `GTEST_SKIP`, and an early `return`."""
    return attachment(path, text)[0]


def attachment(path, text):
    """(`attached_lines`, {line: why} for each line of the comment block
    above a test case that never runs, {line: why} for each attached line
    whose case may skip on a condition decided at run time)."""
    lines = text.splitlines()
    if path.endswith(".py"):
        return _python_attachment(text, lines)
    if path.endswith((".ts", ".tsx")):
        return _ts_attachment(text, lines)
    return _cc_attachment(text, lines)


def find_tags(files, read, reasons=None, may_skip=None):
    """[(path, line number, id, attached)] for every tag in a test source;
    `attached` is whether the tag line is one of a test case's own
    (`attached_lines`). `reasons`, when given, receives `{(path, line):
    why}` for each tag line above a test case that never runs, and
    `may_skip` the same for each attached tag line whose case may skip on
    a condition decided at run time."""
    tags = []
    for path in files:
        if not TEST_SOURCE.search(path):
            continue
        text = read(path)
        attached, why, maybe = attachment(path, text)
        for number, line in enumerate(text.splitlines(), 1):
            if TAG_LINE.match(line):
                tags.extend((path, number, i, number in attached)
                            for i in REQ_ID.findall(line))
                if reasons is not None and number in why:
                    reasons[(path, number)] = why[number]
                if may_skip is not None and number in maybe:
                    may_skip[(path, number)] = maybe[number]
    return tags


def may_skip_only(tagged, may_skip):
    """Whether every one of the tagged `(path, line)`s is on a case that may
    skip at run time (`find_tags`' `may_skip`)."""
    return bool(tagged) and all(tag in may_skip for tag in tagged)


def trace(files, read, today, frameworks=(), base=None):
    """(failures, {id: [(path, line)]}, {id: citation}, catalogue,
    {(path, id): [line]} of tags attached to no test). `base` is
    `base_baseline`'s answer for `--base`: UNATTACHED is then held to the
    list at that merge base (`baseline_growth`)."""
    failures = []
    catalogue, scope, duplicates = parse_requirements(read(REQUIREMENTS))
    for number, req_id in duplicates:
        failures.append(
            f"{REQUIREMENTS}:{number}: duplicate requirement {req_id}")
    # A repository with no catalogue of its own has no scope table either.
    check_scope = REQUIREMENTS in files or not frameworks
    framework, errors = framework_ids(catalogue, frameworks, read)
    failures.extend(errors)
    catalogues = " or ".join(([REQUIREMENTS] if check_scope else []) +
                             list(frameworks))
    todo_text = read(TODO)
    todo_items = open_todo_items(todo_text)
    bench_headings = headings(read(BENCH))
    bringup_headings = headings(read(BRINGUP))
    waivers, errors = parse_waivers(read(WAIVERS), today)
    failures.extend(errors)

    for path in files:
        if os.path.basename(path) in ("BUILD", "BUILD.bazel"):
            _, err = _parse_build_file(path, read(path))
            if err:
                failures.append(err)

    quarantined = quarantined_targets(files, read)
    quarantined_sources = {s for _, _, sources, _ in quarantined for s in sources}
    source_lanes = test_source_lanes(files, read)
    tests = {}
    # A robot repository (one checked against a framework catalogue) only
    # reports unattached tags; talOS refuses one its baseline does not list.
    enforce_attachment = not frameworks
    baseline, errors = parse_unattached_baseline(read(UNATTACHED))
    failures.extend(errors)
    unattached, reasons, may_skip = {}, {}, {}
    for path, number, req_id, attached in find_tags(files, read, reasons,
                                                    may_skip):
        if req_id not in catalogue and req_id not in framework:
            failures.append(f"{path}:{number}: tag {req_id} is not in "
                            f"{catalogues}")
            continue
        if not attached:
            unattached.setdefault((path, req_id), []).append(number)
            if enforce_attachment and (path, req_id) not in baseline:
                why = reasons.get((path, number))
                failures.append(
                    f"{path}:{number}: tag {req_id} is not attached to a "
                    f"test" + (f" that runs ({why})" if why else "") +
                    f": put it in the comment directly above the test "
                    f"case it proves (docs/TESTING.md §3)")
                continue
        if req_id in catalogue and path not in quarantined_sources:
            tests.setdefault(req_id, []).append((path, number))
    if enforce_attachment:
        for (path, req_id), (count, number) in sorted(baseline.items()):
            found = len(unattached.get((path, req_id), ()))
            if found < count:
                failures.append(
                    f"{UNATTACHED}:{number}: {path} {req_id} lists {count} "
                    f"unattached tag(s), {found} remain; lower the count or "
                    f"delete the line")
            elif found > count:
                failures.extend(
                    f"{path}:{line}: tag {req_id} is not attached to a test "
                    f"({UNATTACHED}:{number} lists {count} in this file)"
                    for line in unattached[(path, req_id)])
        if base is not None:
            base_rev, base_text, renames = base
            base_entries, base_errors = parse_unattached_baseline(
                base_text or "")
            failures.extend(f"base {base_rev[:12]}: {err}"
                            for err in base_errors)
            failures.extend(baseline_growth(baseline, base_entries, renames))

    for label, build, _, non_literal_srcs in quarantined:
        if non_literal_srcs:
            failures.append(
                f"{build}: {label} is tagged quarantine with non-literal "
                f"srcs/main; list literal source paths so its tags can be "
                f"excluded (docs/TESTING.md §8.3)")
        entries = [text for text in todo_items.values()
                   if _todo_mentions_label(text, label)]
        raw_dates = sorted(d for text in entries for d in DATE.findall(text))
        if not raw_dates:
            failures.append(f"{build}: {label} is tagged quarantine without "
                            f"an open, dated {TODO} item naming it "
                            f"(docs/TESTING.md §8.3)")
            continue
        parsed_dates = []
        invalid_dates = []
        for raw in raw_dates:
            try:
                parsed_dates.append((datetime.date.fromisoformat(raw), raw))
            except ValueError:
                invalid_dates.append(raw)
        if invalid_dates:
            failures.append(
                f"{build}: {label}'s quarantine {TODO} item has invalid "
                f"date(s): {', '.join(invalid_dates)}")
            continue
        expiry, expiry_str = max(parsed_dates)
        if expiry < today:
            failures.append(f"{build}: {label}'s quarantine expired on "
                            f"{expiry_str}: fix or delete it "
                            f"(docs/TESTING.md §8.3)")
        elif (expiry - today).days > QUARANTINE_DAYS:
            failures.append(f"{build}: {label}'s quarantine date {expiry_str} "
                            f"is more than {QUARANTINE_DAYS} days out")

    citations = {}
    for req in catalogue.values():
        citation = cited_verification(req, todo_items, bench_headings,
                                      bringup_headings)
        if citation:
            citations[req.id] = citation
        has_todo_citation = bool(citation and citation.startswith("TODO.md "))
        # A case that may skip on a condition decided at run time counts,
        # but not alone: a row it must verify needs a case that runs.
        may_only = may_skip_only(tests.get(req.id), may_skip)
        missing_test = (req.must_verify() and
                        (req.id not in tests or may_only) and not citation)
        tier_gap_msg = None
        if req.must_verify():
            required, unknown_tiers, has_known_tier = parse_cheapest_tier(
                req.tier)
            if unknown_tiers:
                unknown_text = ", ".join(f"`{t}`" for t in unknown_tiers)
                failures.append(
                    f"{REQUIREMENTS}: {req.id} ({req.priority}, {req.area}) "
                    f"has unrecognized Cheapest tier token(s): {unknown_text} "
                    f"in `{req.tier}`")
            elif not has_known_tier:
                failures.append(
                    f"{REQUIREMENTS}: {req.id} ({req.priority}, {req.area}) "
                    f"has no recognized Cheapest tier token in `{req.tier}`")
            elif (required is not None and req.id in tests and
                  not has_todo_citation):
                tier_name, max_rank, max_lane = required
                found_lanes = set()
                for path, _ in tests[req.id]:
                    found_lanes.update(source_lanes.get(path, {"unknown"}))
                min_rank = min(LANE_RANK.get(lane, UNKNOWN_LANE_RANK)
                               for lane in found_lanes)
                if min_rank > max_rank:
                    lanes_text = ", ".join(sorted(found_lanes))
                    files_text = ", ".join(sorted({p for p, _ in tests[req.id]}))
                    tier_gap_msg = (
                        f"{REQUIREMENTS}: {req.id} ({req.priority}, {req.area}) "
                        f"requires cheapest tier `{tier_name}` (lane <= `{max_lane}`), "
                        f"but only has tagged tests in: {lanes_text} ({files_text}); "
                        f"add a test at or below `{tier_name}` "
                        f"(docs/TESTING.md §2, §3)")
        gap = missing_test or (tier_gap_msg is not None)
        waiver = waivers.pop(req.id, None)
        if gap and not waiver:
            if missing_test and may_only:
                path, number = tests[req.id][0]
                failures.append(
                    f"{REQUIREMENTS}: {req.id} ({req.priority}, {req.area}) "
                    f"has tagged tests only on cases that may skip at run "
                    f"time ({path}:{number}: {may_skip[(path, number)]}); "
                    f"tag a case that runs whatever the host, or cite an open "
                    f"TODO.md item or bench section (docs/TESTING.md §3)")
            elif missing_test:
                failures.append(
                    f"{REQUIREMENTS}: {req.id} ({req.priority}, {req.area}) has "
                    f"no tagged test and cites no open TODO.md item or bench "
                    f"section; tag the test that proves it (docs/TESTING.md §3)")
            else:
                failures.append(tier_gap_msg)
        elif waiver and not gap:
            why = ("needs no test by this check" if not req.must_verify() else
                   "now has a tagged test at or below its cheapest tier "
                   "or a cited verification")
            failures.append(f"{WAIVERS}:{waiver[2]}: stale waiver: {req.id} "
                            f"{why}; delete the line")

    packages = bazel_packages(files) if check_scope else set()
    for package in sorted(packages):
        waiver = waivers.pop(package, None)
        if not in_scope(package, scope) and not waiver:
            failures.append(f"{REQUIREMENTS}: package {package} is missing "
                            f"from the package scope table "
                            f"(docs/DESIGN.md §6)")
        elif waiver and in_scope(package, scope):
            failures.append(f"{WAIVERS}:{waiver[2]}: stale waiver: package "
                            f"{package} is in the scope table; delete the "
                            f"line")
    directories = tracked_directories(files)
    for entry in sorted(set(scope)):
        if entry not in directories:
            failures.append(f"{REQUIREMENTS}: package scope entry `{entry}` "
                            f"names no tracked directory")

    for subject, (_, _, number) in sorted(waivers.items()):
        failures.append(f"{WAIVERS}:{number}: {subject} is neither a "
                        f"catalogue requirement nor a Bazel package")
    for subject, (_, todo_id, number) in sorted(
            parse_waivers(read(WAIVERS), today)[0].items()):
        if todo_id not in todo_items:
            failures.append(f"{WAIVERS}:{number}: {subject}'s {todo_id} is "
                            f"not an open {TODO} item")
    return failures, tests, citations, catalogue, unattached, may_skip


def check(files, read, today, out=sys.stdout, frameworks=(), base=None):
    """Prints each failure; returns how many there were."""
    failures, tests, _, catalogue, unattached, may_skip = trace(
        files, read, today, frameworks, base)
    for failure in failures:
        print(failure, file=out)
    listed = [f"{path}:{line} {req_id}"
              for (path, req_id), lines in sorted(unattached.items())
              for line in lines]
    if listed:
        where = (f"listed in {UNATTACHED}" if not frameworks else
                 "reported only in a robot repository")
        print(f"trace: {len(listed)} tag(s) not attached to a test "
              f"({where}; docs/TESTING.md §3):", file=out)
        for entry in listed:
            print(f"    {entry}", file=out)
    if not failures:
        waived = len(parse_waivers(read(WAIVERS), today)[0])
        print(f"trace: {len(catalogue)} requirements, {len(tests)} with "
              f"tagged tests, {waived} waived; cheapest tier enforced; "
              f"{len(may_skip)} tag line(s) on cases that may skip at run "
              f"time (--report marks them)" +
              "".join(f"; tags of {path} accepted" for path in frameworks),
              file=out)
    if not frameworks:
        note = (f"compared with the list at {base[0][:12]}" if base else
                "not compared with a base (no --base)")
        print(f"trace: {UNATTACHED} {note}", file=out)
    return len(failures)


def report(files, read, today, out=sys.stdout, frameworks=()):
    failures, tests, citations, catalogue, _, may_skip = trace(
        files, read, today, frameworks)
    for req in catalogue.values():
        print(f"{req.id} {req.priority} [{req.tier}]" +
              (" (every tagged case may skip)"
               if may_skip_only(tests.get(req.id), may_skip) else ""),
              file=out)
        for path, number in tests.get(req.id, []):
            why = may_skip.get((path, number))
            print(f"    {path}:{number}" + (f" (may skip: {why})" if why
                                            else ""), file=out)
        if req.id in citations:
            print(f"    cites {citations[req.id]}", file=out)
        if req.id not in tests and req.id not in citations:
            print("    (none)", file=out)
    for failure in failures:
        print(f"FAIL {failure}", file=out)
