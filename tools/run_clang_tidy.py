#!/usr/bin/env python3
"""Run clang-tidy-18 on C++ sources and headers changed since a base ref.

Used by both .github/workflows/continuous-integration.yaml and tools/tidy.sh,
and provides shared parallel execution, test-source detection, and diagnostic
classification helpers for tools/run_rio_clang_tidy.py.

Analyzes TUs in compile_commands.json: each changed source (tests included),
plus up to TUS_PER_HEADER includers of each changed header (direct or
transitive; production includers for a production header, falling back to test
includers when no production TU includes it). Exits 1 if any file has findings
or a changed in-graph source is missing from the database.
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
OFF_GRAPH = ('controller_processor/rio/',) + (
    ('talOS/events/os/epoll_poller.cc', 'talOS/simulation/gamepad_linux.cc')
    if sys.platform == 'darwin'
    else ('talOS/events/os/kqueue_poller.cc', 'talOS/simulation/gamepad_stub.cc')
)
TUS_PER_HEADER = 4
# Test code reads an optional after gtest's ASSERT_TRUE(opt), which this check
# cannot see through; every other check applies to tests.
TEST_CHECKS = '-bugprone-unchecked-optional-access'
HEDRON_HEADERS = '.hedron.compile-commands.headers'

TOOL_ERROR_MARKERS = (
    '[clang-diagnostic-error]',
    'Found compiler error(s).',
    'LLVM ERROR:',
    'Error parsing ',
    'YAML:',
    'Compile command not found',
    'Unknown command line argument',
    'error: unable to handle compilation',
    'Error while trying to load a compilation database',
    ': fatal error: ',
)
DRIVER_ERROR_RE = re.compile(r'^error:\s', re.MULTILINE)
TIDY_DIAGNOSTIC_RE = re.compile(r':\d+:\d+: (?:warning|error): .+ \[([^\]\s]+)\]')


def header_filter(text):
    """The HeaderFilterRegex of a .clang-tidy file's text, compiled, or None."""
    m = re.search(r"^HeaderFilterRegex:\s*'((?:[^']|'')*)'\s*$", text, re.M)
    return re.compile(m.group(1).replace("''", "'")) if m else None


def unfiltered(headers, regex):
    """First-party in-graph headers among `headers` not matched by `regex`."""
    return [
        h for h in headers
        if ours(h) and not h.startswith(OFF_GRAPH) and not (regex and regex.search(h))
    ]


def built_configurations(root):
    """The bazel-out configurations under `root` holding any non-Hedron file."""
    out = os.path.join(root, 'bazel-out')
    try:
        names = os.listdir(out)
    except OSError:
        return set()
    return {
        name for name in names
        if any(not f.endswith(HEDRON_HEADERS)
               for _, _, files in os.walk(os.path.join(out, name)) for f in files)
    }


def built_entry(entry, built):
    """Whether compilation database `entry` is in a built configuration and has
    every referenced `_virtual_includes` directory on disk."""
    args = entry.get('arguments') or shlex.split(entry.get('command', ''))
    output = next((args[i + 1] for i, a in enumerate(args[:-1]) if a == '-o'), None)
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
    return [p for p in subprocess.check_output(['git', *args]).decode().split('\0') if p]


def ours(rel):
    return not {'external', 'third_party'}.intersection(pathlib.PurePosixPath(rel).parts)


def is_test_source(path, root=None):
    """True when `path` is a test source.

    When `root` is given, only components below `root` are inspected; for an
    unrooted absolute path only the filename stem is checked so an ancestor
    directory named `test` outside the repo never disables production checks.
    """
    p = pathlib.Path(path)
    if root is not None:
        try:
            p = p.resolve().relative_to(pathlib.Path(root).resolve())
        except ValueError:
            p = pathlib.Path(p.name)
    elif p.is_absolute():
        p = pathlib.Path(p.name)
    return bool(
        {'test', 'tests', 'testing', 'testdata'}.intersection(p.parts)
        or p.stem in {'test', 'testing'}
        or p.stem.endswith(('_test', '_testing'))
        or 'fuzz' in p.stem
    )


def production(rel):
    return ours(rel) and not is_test_source(rel)


def has_tool_error(output):
    """True when clang-tidy output indicates a tool, config, driver, or
    compiler parse error (even if clang-tidy exited 0)."""
    return (
        any(marker in output for marker in TOOL_ERROR_MARKERS)
        or bool(DRIVER_ERROR_RE.search(output))
        or any('clang-diagnostic-error' in c for c in TIDY_DIAGNOSTIC_RE.findall(output))
    )


def is_lint_finding_only(returncode, output):
    """True only when clang-tidy exited 0 or 1 solely due to non-compiler lint hits."""
    return (
        returncode in (0, 1)
        and not has_tool_error(output)
        and bool(TIDY_DIAGNOSTIC_RE.search(output))
    )


def run_one(tidy_bin, db_dir, source, header_filter='', root=None, *, quiet=False):
    """Run clang-tidy on a single source file and return `(source, rc, output)`."""
    cmd = [tidy_bin, '-p', str(db_dir)]
    if quiet:
        cmd.append('--quiet')
    if header_filter:
        cmd.append(f'--header-filter={header_filter}')
    if is_test_source(source, root=root):
        cmd.append(f'--checks={TEST_CHECKS}')
    cmd.append(str(source))
    proc = subprocess.run(
        cmd,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    )
    out = (proc.stdout or '') + (proc.stderr or '')
    return source, proc.returncode, out


def run_tidy_batch(
    targets,
    db_entries,
    *,
    tidy_bin='clang-tidy-18',
    header_filter='',
    quiet=False,
    jobs=None,
    root_fn=None,
    label_fn=None,
    classify_errors=False,
    temp_prefix='tidy-',
):
    """Write `db_entries` to a temp compilation DB and run clang-tidy in parallel.

    Returns `(findings, tool_errors, elapsed_seconds)`.
    """
    findings = 0
    tool_errors = 0
    start = time.monotonic()
    with tempfile.TemporaryDirectory(prefix=temp_prefix) as db_dir:
        with open(os.path.join(db_dir, 'compile_commands.json'), 'w', encoding='utf-8') as f:
            json.dump(db_entries, f)

        def _invoke(src):
            return run_one(
                tidy_bin,
                db_dir,
                src,
                header_filter=header_filter,
                root=root_fn(src) if root_fn else None,
                quiet=quiet,
            )

        with concurrent.futures.ThreadPoolExecutor(max_workers=jobs) as pool:
            for src, rc, out in pool.map(_invoke, targets):
                label = label_fn(src) if label_fn else str(src)
                if not classify_errors:
                    if rc != 0:
                        findings += 1
                        print(f'::group::{label}')
                        print(out, end='')
                        print('::endgroup::')
                    continue
                if rc != 0:
                    if is_lint_finding_only(rc, out):
                        findings += 1
                    else:
                        tool_errors += 1
                    print(f'::group::{label}')
                    print(out.rstrip() if out else f'clang-tidy exited with code {rc} (no output)')
                    print('::endgroup::')
                elif has_tool_error(out):
                    tool_errors += 1
                    print(f'::group::{label}')
                    print(out.rstrip())
                    print('::endgroup::')
                elif TIDY_DIAGNOSTIC_RE.search(out):
                    findings += 1
                    print(f'::group::{label}')
                    print(out.rstrip())
                    print('::endgroup::')
    return findings, tool_errors, time.monotonic() - start


def select_includers(header, includers, tus, limit=TUS_PER_HEADER):
    """Selects up to `limit` TUs in `tus` that include `header` (direct or
    transitive, nearest and same-directory first).

    Returns `(selected_tus, used_test_fallback)`.
    """
    is_prod_header = production(header)
    found, fallback, seen, frontier = [], [], {header}, [header]
    while frontier and len(found) < limit:
        level = sorted(
            {i for h in frontier for i in includers.get(h, ())} - seen,
            key=lambda p: (os.path.dirname(p) != os.path.dirname(header), p),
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
    return (found, False) if found else ((fallback, True) if fallback else ([], False))


def main():
    if len(sys.argv) != 2 or sys.argv[1] in ('-h', '--help'):
        print('usage: run_clang_tidy.py <base-ref>', file=sys.stderr)
        return 0 if len(sys.argv) == 2 else 2
    base = sys.argv[1]

    with open('.bazelignore', encoding='utf-8') as f:
        ignored = tuple(
            line.strip().rstrip('/') + '/'
            for line in f if line.strip() and not line.startswith('#')
        )
    with open('compile_commands.json', encoding='utf-8') as f:
        db = json.load(f)
    root = os.path.realpath(os.getcwd())
    built = built_configurations(root)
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
        rel for rel in git(
            'diff', '--name-only', '--diff-filter=d', '-z', base, 'HEAD', '--',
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
                    local = os.path.normpath(os.path.join(os.path.dirname(rel), spelled))
                    resolved = (
                        [local] if quote == b'"' and local in tracked_set else [
                            h for h in by_name.get(os.path.basename(spelled), ())
                            if h == spelled or h.endswith('/' + spelled)
                        ]
                    )
                    for header in resolved:
                        includers.setdefault(header, set()).add(rel)
        for header in headers:
            found, used_test_fallback = select_includers(header, includers, tus)
            if found:
                suffix = ' (test fallback: no production TU includes it)' if used_test_fallback else ''
                print(f'{header}: via {", ".join(found)}{suffix}')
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

    failed, _, elapsed = run_tidy_batch(
        targets, usable, quiet=True, jobs=os.cpu_count(),
    )
    print(f'clang-tidy: {len(targets)} files, {failed} with findings, {elapsed:.1f}s')
    return 1 if failed or missing or unbuilt or unfiltered_headers else 0


if __name__ == '__main__':
    sys.exit(main())
