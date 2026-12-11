#!/usr/bin/env python3
"""Run clang-tidy-18 on controller_processor/rio's GradleRIO compile_commands.json.

Adapts GradleRIO's compilation database (stripping `-nostdinc` and host GCC/system
`-isystem` paths so Clang uses its own intrinsics and compatible libstdc++ while
keeping WPILib, Phoenix 6, and talOS include flags intact) and delegates parallel
execution, test-source checks, and fail-closed diagnostic classification to
`tools/run_clang_tidy.py`.
"""

import argparse
import json
import os
import pathlib
import shlex
import shutil
import sys

if __package__:
    from . import run_clang_tidy as _tidy
else:
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import run_clang_tidy as _tidy

DEFAULT_DB = pathlib.Path(
    'controller_processor/rio/build/TargetedCompileCommands/'
    'linuxx86-64release/compile_commands.json'
)
DEFAULT_SRC_DIR = pathlib.Path('controller_processor/rio/src/main/cpp')
DEFAULT_TEST_SRC_DIR = pathlib.Path('controller_processor/rio/src/test/cpp')
DEFAULT_SRC_DIRS = (DEFAULT_SRC_DIR, DEFAULT_TEST_SRC_DIR)
DEFAULT_HEADER_FILTER = (
    r'^.*(controller_processor/rio/src/(?:main|test)/include|talOS)/.*'
)
STRIP_ISYSTEM_MARKERS = ('/lib/gcc/', '/c++/')
STRIP_ISYSTEM_EXACT = frozenset({'/usr/include', '/usr/local/include'})

# Re-export shared runner constants/helpers for existing callers and tests.
TEST_CHECKS = _tidy.TEST_CHECKS
TOOL_ERROR_MARKERS = _tidy.TOOL_ERROR_MARKERS
DRIVER_ERROR_RE = _tidy.DRIVER_ERROR_RE
TIDY_DIAGNOSTIC_RE = _tidy.TIDY_DIAGNOSTIC_RE
is_test_source = _tidy.is_test_source
has_tool_error = _tidy.has_tool_error
is_lint_finding_only = _tidy.is_lint_finding_only


def _is_host_gcc_isystem(path_str):
    norm = os.path.normpath(path_str)
    return (
        norm in STRIP_ISYSTEM_EXACT
        or (norm.startswith('/usr/include/') and norm.count('/') == 3)
        or any(marker in norm for marker in STRIP_ISYSTEM_MARKERS)
    )


def sanitize_arguments(args, gcc_install_dir=''):
    """Strip -nostdinc and host GCC -isystem paths from one compile command."""
    out, i = [], 0
    while i < len(args):
        arg = args[i]
        if arg in ('-nostdinc', '-nostdinc++'):
            i += 1
        elif arg == '-isystem' and i + 1 < len(args):
            if not _is_host_gcc_isystem(args[i + 1]):
                out.extend((arg, args[i + 1]))
            i += 2
        elif arg.startswith('-isystem') and len(arg) > 8 and _is_host_gcc_isystem(arg[8:]):
            i += 1
        else:
            out.append(arg)
            i += 1
    if gcc_install_dir:
        out.append(f'--gcc-install-dir={gcc_install_dir}')
    return out


def _resolve_entry_file(entry):
    raw = pathlib.Path(entry['file'])
    if not raw.is_absolute() and 'directory' in entry:
        raw = pathlib.Path(entry['directory']) / raw
    return raw.resolve()


def sanitize_database(entries, gcc_install_dir=''):
    """Return a sanitized copy of a compile_commands.json entry list."""
    cleaned = []
    for entry in entries:
        if not isinstance(entry, dict) or 'file' not in entry:
            continue
        copy = dict(entry)
        if 'arguments' in copy:
            raw_args = list(copy['arguments'])
        elif 'command' in copy:
            raw_args = shlex.split(copy.pop('command'))
        else:
            continue
        copy['file'] = str(_resolve_entry_file(copy))
        copy['arguments'] = sanitize_arguments(raw_args, gcc_install_dir=gcc_install_dir)
        cleaned.append(copy)
    return cleaned


def collect_sources(src_dirs, entries):
    """Return sorted deduplicated absolute source paths and any missing from DB."""
    dirs = (pathlib.Path(src_dirs),) if isinstance(src_dirs, (str, os.PathLike)) else tuple(
        pathlib.Path(d) for d in src_dirs
    )
    sources = sorted({p.resolve() for d in dirs for p in d.rglob('*.cpp')})
    db_files = {_resolve_entry_file(entry) for entry in entries}
    return sources, [p for p in sources if p not in db_files]


def run_one(tidy_bin, db_dir, source, header_filter=DEFAULT_HEADER_FILTER, root=None):
    return _tidy.run_one(tidy_bin, db_dir, source, header_filter=header_filter, root=root)


def _fail(msg):
    print(f'rio-clang-tidy: {msg}', file=sys.stderr)
    return 2


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--db', type=pathlib.Path, default=DEFAULT_DB)
    parser.add_argument('--src-dir', action='append', type=pathlib.Path, default=None)
    parser.add_argument('--header-filter', default=DEFAULT_HEADER_FILTER)
    parser.add_argument('--tidy-bin', default='clang-tidy-18')
    parser.add_argument('--gcc-install-dir', default='')
    parser.add_argument('--observe', action='store_true')
    parser.add_argument('--jobs', type=int, default=max(1, min(os.cpu_count() or 1, 8)))
    args = parser.parse_args(argv)

    if not args.db.is_file():
        return _fail(
            f'missing compilation database: {args.db} '
            '(run ./gradlew setupCompileCommands in controller_processor/rio)'
        )
    if shutil.which(args.tidy_bin) is None:
        return _fail(f'executable not found: {args.tidy_bin}')
    try:
        raw_entries = json.loads(args.db.read_text(encoding='utf-8'))
    except (OSError, json.JSONDecodeError) as exc:
        return _fail(f'cannot read {args.db}: {exc}')
    if not isinstance(raw_entries, list) or not raw_entries:
        return _fail(f'empty compilation database: {args.db}')
    cleaned = sanitize_database(raw_entries, gcc_install_dir=args.gcc_install_dir)
    if not cleaned:
        return _fail(f'no usable entries in {args.db}')

    src_dirs = tuple(args.src_dir) if args.src_dir else DEFAULT_SRC_DIRS
    for src_dir in src_dirs:
        if not src_dir.is_dir():
            return _fail(f'source directory not found: {src_dir}')
        if not any(src_dir.rglob('*.cpp')):
            return _fail(f'no *.cpp files under {src_dir}')

    repo_root = pathlib.Path.cwd().resolve()
    rel_label = lambda p: str(p.relative_to(repo_root)) if p.is_relative_to(repo_root) else str(p)
    sources, missing = collect_sources(src_dirs, cleaned)
    if missing:
        return _fail(f'sources missing from {args.db}: {", ".join(rel_label(p) for p in missing)}')

    roots = (repo_root, args.db.resolve().parent, *(d.resolve() for d in src_dirs))
    findings, tool_errors, elapsed = _tidy.run_tidy_batch(
        sources,
        cleaned,
        tidy_bin=args.tidy_bin,
        header_filter=args.header_filter,
        jobs=max(1, args.jobs),
        root_fn=lambda src: next((r for r in roots if src.is_relative_to(r)), None),
        label_fn=rel_label,
        classify_errors=True,
        temp_prefix='rio-tidy-',
    )
    mode = ' (observe mode)' if args.observe else ''
    print(
        f'rio-clang-tidy: {len(sources)} files, {findings} with findings, '
        f'{tool_errors} with tool/parse errors, {elapsed:.1f}s{mode}'
    )
    if tool_errors > 0:
        return 2
    return 1 if findings > 0 and not args.observe else 0


if __name__ == '__main__':
    raise SystemExit(main())
