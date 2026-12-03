#!/usr/bin/env python3
"""Run clang-tidy-18 on C++ sources and headers changed since a base ref.

Used by both .github/workflows/continuous-integration.yaml and tools/tidy.sh.
Analyzes TUs in compile_commands.json: each changed source (tests included),
plus up to TUS_PER_HEADER includers of each changed header (direct or
transitive; production includers for a production header, falling back to test
includers when no production TU includes it). Exits 1 if any file has findings
or a changed in-graph source is missing from the database.

clang-tidy reads only the entries Bazel built (`built_entry`): an entry in a
configuration Bazel produced nothing in (an analysis test's transition, whose
targets are analysed and never built), or naming a _virtual_includes
directory that does not exist, cannot find its generated headers. A changed
source with only such entries, or a changed header all of whose includers
have only such entries, fails the run as having no built compile entry.

clang-tidy reports a finding in a header only when .clang-tidy's
HeaderFilterRegex matches its path, so a changed first-party header outside
it fails the run as an error (its includers are still analyzed, but nothing
found in it would be shown).
"""

import concurrent.futures
import json
import os
import pathlib
import re
import shlex
import subprocess
import sys
import tempfile
import time

SOURCES = ('.c', '.cc', '.cpp')
HEADERS = ('.h', '.hpp')
# Sources the active host's Bazel build graph never compiles, so they have no
# compilation database entry: the GradleRIO program and its tests (rio-adapter
# job) and platform-specific sources for other OSes. Paths in .bazelignore are
# outside the graph too and are read from there.
OFF_GRAPH = (
    'controller_processor/rio/',
    'talOS/vision/capture/unsupported_source.cc',
) + (
    (
        'talOS/events/os/epoll_poller.cc',
        'talOS/vision/capture/v4l2_source.cc',
        'talOS/vision/capture/v4l2_source_test.cc',
    )
    if sys.platform == 'darwin'
    else (
        'talOS/events/os/kqueue_poller.cc',
        'talOS/vision/capture/avfoundation_source.mm',
    )
)
# A changed header is analyzed through at most this many translation units
# that include it, nearest includers first.
TUS_PER_HEADER = 4
# Test code reads an optional after gtest's ASSERT_TRUE(opt), which this check
# cannot see through; every other check applies to tests.
TEST_CHECKS = '-bugprone-unchecked-optional-access'


def header_filter(text):
    """The HeaderFilterRegex of a .clang-tidy file's text, compiled, or None
    when it sets none (then clang-tidy reports no header)."""
    m = re.search(r"^HeaderFilterRegex:\s*'((?:[^']|'')*)'\s*$", text, re.M)
    return re.compile(m.group(1).replace("''", "'")) if m else None


def unfiltered(headers, regex):
    """The first-party headers among `headers` that `regex` (a
    header_filter) does not match, in which clang-tidy reports nothing.
    OFF_GRAPH ones are left out: run_rio_clang_tidy.py analyzes the RoboRIO
    program with a header filter of its own."""
    return [
        h
        for h in headers
        if ours(h)
        and not h.startswith(OFF_GRAPH)
        and not (regex and regex.search(h))
    ]


HEDRON_HEADERS = '.hedron.compile-commands.headers'


def built_configurations(root):
    """The bazel-out configurations under `root` holding any file besides the
    header lists Hedron's extractor writes while it refreshes the database:
    the ones Bazel built something in."""
    out = os.path.join(root, 'bazel-out')
    try:
        names = os.listdir(out)
    except OSError:
        return set()
    built = set()
    for name in names:
        for _, _, files in os.walk(os.path.join(out, name)):
            if any(not f.endswith(HEDRON_HEADERS) for f in files):
                built.add(name)
                break
    return built


def built_entry(entry, built):
    """Whether compilation database `entry` can be analysed: a Bazel compile
    (its `-o` under bazel-out/) in a configuration of `built` whose every
    _virtual_includes directory exists. An entry with no bazel-out output is
    not Bazel's and is kept."""
    args = entry.get('arguments') or shlex.split(entry.get('command', ''))
    output = next(
        (args[i + 1] for i, a in enumerate(args[:-1]) if a == '-o'), None
    )
    parts = pathlib.PurePosixPath(output or '').parts
    if len(parts) < 2 or parts[0] != 'bazel-out':
        return True
    if parts[1] not in built:
        return False
    for i, a in enumerate(args):
        if a in ('-I', '-iquote', '-isystem') and i + 1 < len(args):
            path = args[i + 1]
        elif a.startswith('-I') and len(a) > 2:
            path = a[2:]
        else:
            continue
        if '_virtual_includes' in path and not os.path.isdir(
            os.path.join(entry['directory'], path)
        ):
            return False
    return True


def git(*args):
    # NUL-delimited git output handles paths containing whitespace.
    return [
        p for p in subprocess.check_output(['git', *args]).decode().split('\0') if p
    ]


def ours(rel):
    return not {'external', 'third_party'}.intersection(
        pathlib.PurePosixPath(rel).parts
    )


def production(rel):
    path = pathlib.PurePosixPath(rel)
    return ours(rel) and not (
        {'test', 'tests', 'testing', 'testdata'}.intersection(path.parts)
        or path.stem in {'test', 'testing'}
        or path.stem.endswith(('_test', '_testing'))
        or 'fuzz' in path.stem
    )


def select_includers(header, includers, tus, limit=TUS_PER_HEADER):
    """Selects up to `limit` TUs in `tus` that include `header` (direct or
    transitive, nearest and same-directory first).

    For a production header, prefers production TUs; when no production TU
    includes it (e.g. a test-only support header without `test` in its name),
    falls back to test TUs so the header is still analyzed.

    Returns `(selected_tus, used_test_fallback)`.
    """
    is_prod_header = production(header)
    found, fallback, seen, frontier = [], [], {header}, [header]
    while frontier and len(found) < limit:
        level = sorted(
            {i for h in frontier for i in includers.get(h, ())} - seen,
            key=lambda p: (
                os.path.dirname(p) != os.path.dirname(header),
                p,
            ),
        )
        seen.update(level)
        for p in level:
            if p not in tus:
                continue
            if not is_prod_header or production(p):
                if len(found) < limit:
                    found.append(p)
            elif len(fallback) < limit:
                fallback.append(p)
        frontier = [p for p in level if p.endswith(HEADERS)]
    if found:
        return found, False
    if fallback:
        return fallback, True
    return [], False


def main():
    if len(sys.argv) != 2 or sys.argv[1] in ('-h', '--help'):
        print('usage: run_clang_tidy.py <base-ref>', file=sys.stderr)
        return 0 if len(sys.argv) == 2 else 2
    base = sys.argv[1]

    with open('.bazelignore') as f:
        ignored = tuple(
            line.strip().rstrip('/') + '/'
            for line in f
            if line.strip() and not line.startswith('#')
        )
    with open('compile_commands.json') as f:
        db = json.load(f)
    root = os.path.realpath(os.getcwd())
    built = built_configurations(root)
    # tus: sources with an entry clang-tidy can analyse; listed: with any.
    usable, tus, listed = [], set(), set()
    for e in db:
        ok = built_entry(e, built)
        if ok:
            usable.append(e)
        if e['file'].endswith(SOURCES):
            rel = os.path.relpath(
                os.path.realpath(os.path.join(e['directory'], e['file'])), root
            )
            if ours(rel):
                listed.add(rel)
                if ok:
                    tus.add(rel)

    changed = [
        rel
        for rel in git(
            'diff',
            '--name-only',
            '--diff-filter=d',
            '-z',
            base,
            'HEAD',
            '--',
            *('*' + ext for ext in SOURCES + HEADERS),
        )
        if ours(rel) and not rel.startswith(ignored)
    ]
    targets, missing, unbuilt = [], [], []
    for rel in changed:
        if not rel.endswith(SOURCES):
            continue
        if rel in tus:
            targets.append(rel)
        elif rel in listed:
            unbuilt.append(rel)
        elif not rel.startswith(OFF_GRAPH):
            missing.append(rel)

    headers = [rel for rel in changed if rel.endswith(HEADERS)]
    unfiltered_headers = []
    if headers:
        try:
            with open('.clang-tidy', encoding='utf-8') as f:
                regex = header_filter(f.read())
        except OSError:
            regex = None
        unfiltered_headers = unfiltered(headers, regex)
        for header in unfiltered_headers:
            print(
                f'::error file={header}::.clang-tidy HeaderFilterRegex does '
                'not match this header, so clang-tidy reports nothing in it'
            )
        # Reverse include graph over tracked files. A quoted include next to
        # its includer resolves there; otherwise to every tracked header whose
        # path ends with the spelling, which over-approximates when two headers
        # share a suffix: an extra includer is analyzed, none missed.
        tracked = git('ls-files', '-z', *('*' + ext for ext in SOURCES + HEADERS))
        tracked_set = set(tracked)
        by_name = {}
        for rel in tracked:
            if rel.endswith(HEADERS):
                by_name.setdefault(os.path.basename(rel), []).append(rel)
        include = re.compile(rb'^\s*#\s*include\s*(["<])([^">]+)[">]', re.M)
        includers = {}
        for rel in tracked:
            with open(rel, 'rb') as f:
                for quote, spelled in include.findall(f.read()):
                    spelled = spelled.decode(errors='replace')
                    local = os.path.normpath(
                        os.path.join(os.path.dirname(rel), spelled)
                    )
                    if quote == b'"' and local in tracked_set:
                        resolved = [local]
                    else:
                        resolved = [
                            h
                            for h in by_name.get(os.path.basename(spelled), ())
                            if h == spelled or h.endswith('/' + spelled)
                        ]
                    for header in resolved:
                        includers.setdefault(header, set()).add(rel)
        for header in headers:
            found, used_test_fallback = select_includers(header, includers, tus)
            if found and used_test_fallback:
                print(
                    f'{header}: via {", ".join(found)} '
                    '(test fallback: no production TU includes it)'
                )
                targets += found
            elif found:
                print(f'{header}: via {", ".join(found)}')
                targets += found
            elif select_includers(header, includers, listed)[0]:
                unbuilt.append(header)
            else:
                print(f'{header}: no translation unit includes it; not analyzed')
    targets = list(dict.fromkeys(targets))

    for rel in missing:
        print(
            f'::error file={rel}::changed source has no compilation '
            'database entry; add it to a Bazel target or to OFF_GRAPH in '
            'tools/run_clang_tidy.py'
        )
    for rel in unbuilt:
        print(
            f'::error file={rel}::no built compile entry: every compilation '
            'database entry for it (or, for a header, its includers) is in a '
            'configuration Bazel built nothing in or names a _virtual_includes '
            'directory that does not exist; build its target before clang-tidy'
        )
    if not targets:
        print('No changed C++ to analyze.')
        return 1 if missing or unbuilt or unfiltered_headers else 0

    # clang-tidy runs every entry -p holds for a file, so it reads a database
    # of the built entries only.
    with tempfile.TemporaryDirectory() as built_db:
        with open(os.path.join(built_db, 'compile_commands.json'), 'w') as f:
            json.dump(usable, f)

        # One clang-tidy per core: a single process over a large PR's
        # translation units ran for most of an hour.
        def tidy(path):
            checks = [] if production(path) else [f'--checks={TEST_CHECKS}']
            return subprocess.run(
                ['clang-tidy-18', '-p', built_db, '--quiet', *checks, path],
                capture_output=True,
                text=True,
            )

        failed = 0
        start = time.monotonic()
        with concurrent.futures.ThreadPoolExecutor(os.cpu_count()) as pool:
            for path, r in zip(targets, pool.map(tidy, targets)):
                if r.returncode != 0:
                    failed += 1
                    print(f'::group::{path}')
                    print(r.stdout + r.stderr, end='')
                    print('::endgroup::')
    print(
        f'clang-tidy: {len(targets)} files, {failed} with findings, '
        f'{time.monotonic() - start:.1f}s'
    )
    return 1 if failed or missing or unbuilt or unfiltered_headers else 0


if __name__ == '__main__':
    sys.exit(main())
