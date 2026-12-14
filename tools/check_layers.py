"""Checks the Bazel dependency graph and robot node sources against
ARCHITECTURE.md's layers and RULES.md 1, 2, 7, and 8
(REQ-CONTRACT-15, REQ-CONTRACT-16, REQ-SAFE-27, REQ-SAFE-35, REQ-SAFE-42).

    python3 tools/check_layers.py                # from the workspace root
    python3 tools/check_layers.py --source-only  # static source/BUILD checks only (no Bazel)
    python3 tools/check_layers.py --root DIR     # full Bazel + source checks on a standalone robot repo

Implementation is organized into cohesive modules under `tools/layers/`:
- `policy.py`: layer definitions, policy tables, shared dataclasses, file/symlink
  helpers, git file discovery, and layer package mapping.
- `starlark.py`: Starlark AST constant evaluation, mutation/alias tracking, and
  BUILD helpers.
- `bazel_checks.py`: Bazel dependency-graph checks, controls, query rendering,
  and the `Bazel` query backend.
- `cpp_scan.py`: C++ comment/directive lexer, C++ and Starlark devices-layer
  bypass scans, and `run_source_checks`.
- `mujoco.py`: `@mujoco` confinement and standalone gateway plugin verification.
- `public_deps.py`: static BUILD walk ensuring public talOS libraries never leak
  privileged targets or headers through `deps`/`actual`/`hdrs`/`exports_files`.
- `python_objects.py`: pass-2 Python object-graph taint and reflection scanner.
- `python_scan.py`: Python `talos` public API metadata extraction, pass-1 AST
  scan, and `run_python_checks`.
"""

import argparse
import os
import posixpath
import sys

if not __package__:
    for _base in (os.path.abspath(__file__), os.path.realpath(__file__)):
        _root = os.path.dirname(os.path.dirname(_base))
        if os.path.isdir(os.path.join(_root, "tools", "layers")):
            if _root not in sys.path:
                sys.path.insert(0, _root)
            break

from tools.layers.bazel_checks import Bazel, checks, run, run_standalone
from tools.layers.cpp_scan import run_source_checks
from tools.layers.mujoco import (
    discover_standalone_mujoco_plugin_packages,
    run_mujoco_checks,
)
from tools.layers.policy import (
    DEFAULT_CLI_ENVELOPE_FILES,
    NODE_ROOTS,
    ROBOT_CONFIG,
    SIM_PARITY_TEST_INCLUDES,
    _has_symlink_component,
    _is_in_scanned_tree,
    read_source_file,
    robot_roots,
    run_layer_mapping_checks,
    tracked_files,
)
from tools.layers.public_deps import run_public_library_deps_checks
from tools.layers.python_scan import (
    NODE_API_HEADER,
    TALOS_PYTHON_PACKAGE,
    run_python_checks,
)


def _read_utf8_file(full_path):
    with open(full_path, "r", encoding="utf-8-sig") as f:
        return f.read()


def _parse_runfiles_manifest(manifest_path):
    """Maps Bazel runfiles logical path -> target filesystem path."""
    mapping = {}
    with open(manifest_path, "rb") as f:
        for raw in f:
            line = raw.decode("utf-8", "surrogateescape").rstrip("\n")
            if not line:
                continue
            if line.startswith(" "):
                rpath, _, target = line[1:].partition(" ")
                rpath = (rpath.replace("\\s", " ")
                         .replace("\\n", "\n")
                         .replace("\\b", "\\"))
            else:
                rpath, _, target = line.partition(" ")
            if target:
                mapping[rpath] = target
    return mapping


def _collect_talos_api_from_dir(base_dir, follow_symlinks=False):
    """Collects {logical_path: full_path} for talOS/python/talos/*.py and
    talOS/node_api/node_api.h under `base_dir`."""
    found = {}
    py_dir = os.path.join(base_dir, "talOS", "python", "talos")
    if os.path.isdir(py_dir):
        for name in sorted(os.listdir(py_dir)):
            if not name.endswith(".py"):
                continue
            full = os.path.join(py_dir, name)
            if not follow_symlinks and os.path.islink(full):
                continue
            if os.path.isfile(full):
                found[f"{TALOS_PYTHON_PACKAGE}{name}"] = full
    api_dir = os.path.join(base_dir, "talOS", "node_api")
    if os.path.isdir(api_dir):
        for name in sorted(os.listdir(api_dir)):
            if not (name.startswith("node_api") and name.endswith(".h")):
                continue
            full = os.path.join(api_dir, name)
            if not follow_symlinks and os.path.islink(full):
                continue
            if os.path.isfile(full):
                found[f"talOS/node_api/{name}"] = full
    return found


def _has_complete_talos_api(found):
    has_py = any(
        p.startswith(TALOS_PYTHON_PACKAGE) and p.endswith(".py")
        and "/" not in p[len(TALOS_PYTHON_PACKAGE):]
        for p in found
    )
    return has_py and NODE_API_HEADER in found


def _load_standalone_talos_api(talos_root):
    """Locates talOS/python/talos/*.py and talOS/node_api/node_api.h for
    standalone robot repository checks, searching `talos_root` and then
    Bazel runfiles (manifest or directory, including --build_python_zip and
    --nobuild_runfile_links). Fails closed if either is missing or unreadable.
    """
    found = _collect_talos_api_from_dir(talos_root, follow_symlinks=False)
    if _has_complete_talos_api(found):
        reader = (lambda p: read_source_file(p, root=talos_root))
        try:
            reader(NODE_API_HEADER)
        except (OSError, UnicodeDecodeError) as exc:
            raise RuntimeError(
                f"cannot read {NODE_API_HEADER} under {talos_root}: {exc} "
                f"(fail closed)") from exc
        return sorted(found), reader

    rf_env = dict(os.environ)
    repo = "_main"
    try:
        from python.runfiles import runfiles as bazel_runfiles
        rf = bazel_runfiles.Create()
        if rf is not None:
            rf_env.update(rf.EnvVars())
            repo = rf.CurrentRepository() or "_main"
    except ImportError:
        pass

    manifest = rf_env.get("RUNFILES_MANIFEST_FILE")
    if manifest and os.path.isfile(manifest):
        try:
            entries = _parse_runfiles_manifest(manifest)
        except OSError:
            entries = {}
        prefixes = (f"{repo}/",) if repo != "_main" else ("_main/", "talos/")
        for prefix in prefixes:
            rf_found = {}
            for rpath, target in entries.items():
                if not rpath.startswith(prefix):
                    continue
                rel = rpath[len(prefix):]
                if (
                    rel == NODE_API_HEADER
                    or (
                        rel.startswith("talOS/node_api/node_api")
                        and rel.endswith(".h")
                        and "/" not in rel[len("talOS/node_api/"):]
                    )
                    or (
                        rel.startswith(TALOS_PYTHON_PACKAGE)
                        and rel.endswith(".py")
                        and "/" not in rel[len(TALOS_PYTHON_PACKAGE):]
                    )
                ):
                    if os.path.isfile(target):
                        rf_found[rel] = target
            if _has_complete_talos_api(rf_found):
                try:
                    _read_utf8_file(rf_found[NODE_API_HEADER])
                except (OSError, UnicodeDecodeError) as exc:
                    raise RuntimeError(
                        f"cannot read {NODE_API_HEADER} from runfiles "
                        f"manifest: {exc} (fail closed)") from exc
                return (sorted(rf_found),
                        lambda p, m=rf_found: _read_utf8_file(m[p]))

    rf_dir = rf_env.get("RUNFILES_DIR")
    if rf_dir and os.path.isdir(rf_dir):
        candidates = (repo,) if repo != "_main" else ("_main", "talos")
        for cand in candidates:
            base = os.path.join(rf_dir, cand)
            if os.path.isdir(base):
                rf_found = _collect_talos_api_from_dir(
                    base, follow_symlinks=True)
                if _has_complete_talos_api(rf_found):
                    try:
                        _read_utf8_file(rf_found[NODE_API_HEADER])
                    except (OSError, UnicodeDecodeError) as exc:
                        raise RuntimeError(
                            f"cannot read {NODE_API_HEADER} from runfiles: "
                            f"{exc} (fail closed)") from exc
                    return (sorted(rf_found),
                            lambda p, m=rf_found: _read_utf8_file(m[p]))

    missing = []
    if not any(p.startswith(TALOS_PYTHON_PACKAGE) for p in found):
        missing.append(f"{TALOS_PYTHON_PACKAGE}*.py")
    if NODE_API_HEADER not in found:
        missing.append(NODE_API_HEADER)
    raise RuntimeError(
        f"cannot locate talOS API metadata ({', '.join(missing)}) under "
        f"{talos_root} or Bazel runfiles (fail closed)")


def _resolve_root(arg_root):
    if arg_root is None:
        return os.environ.get("BUILD_WORKSPACE_DIRECTORY") or None
    if arg_root and not os.path.isabs(arg_root):
        base = os.environ.get("BUILD_WORKING_DIRECTORY")
        if base:
            return os.path.join(base, arg_root)
    return arg_root


def load_cli_allowlist(path):
    """Loads a repo-reviewed standalone-CLI `TargetEnvelope` allowlist file.

    Each non-blank, non-`#` line names one normalized repo-relative path
    (optionally followed by `# <reason>`). Duplicates, `..` traversals,
    absolute paths, backslashes, or extra tokens fail closed.
    """
    entries = []
    seen = set()
    with open(path, encoding="utf-8") as fh:
        for lineno, raw in enumerate(fh, 1):
            body = raw.split("#", 1)[0].strip()
            if not body:
                continue
            tokens = body.split()
            if len(tokens) != 1:
                raise ValueError(
                    f"{path}:{lineno}: expected one path per line, got {body!r}")
            rel = tokens[0]
            if ("\\" in rel or rel.startswith("/") or
                    ".." in rel.split("/") or rel != posixpath.normpath(rel)):
                raise ValueError(
                    f"{path}:{lineno}: invalid repo-relative path {rel!r}")
            if rel in seen:
                raise ValueError(
                    f"{path}:{lineno}: duplicate allowlist entry {rel!r}")
            seen.add(rel)
            entries.append(rel)
    return frozenset(entries)


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Checks Bazel layer dependencies and C++ RULES.md 2 bypasses.")
    parser.add_argument(
        "--source-only", action="store_true",
        help="Run only the C++ node-source bypass scan (no Bazel needed).")
    parser.add_argument(
        "--root", metavar="DIR",
        help="Check the git repository rooted at DIR (standalone robot repos "
             "without talOS/ run standalone Bazel layer checks plus source, "
             "Python, and MuJoCo checks; pass --source-only to skip Bazel).")
    parser.add_argument(
        "--cli-allowlist", metavar="FILE",
        help="Optional allowlist of standalone cc_binary CLI `.cc`/`.cpp` "
             "sources permitted to observe raw `TargetEnvelope` (verified "
             "against BUILD AST; never allows AllowUntargetedOutputs or "
             "forbidden headers).")
    args = parser.parse_args(argv)
    root = _resolve_root(args.root)
    if root is not None and not os.path.isdir(root):
        print(f"check_layers: --root is not a directory: {root}",
              file=sys.stderr)
        return 2
    cli_envelope_files = frozenset()
    if args.cli_allowlist:
        allow_path = args.cli_allowlist
        if not os.path.isabs(allow_path) and root is not None:
            allow_path = os.path.join(root, allow_path)
        try:
            cli_envelope_files = load_cli_allowlist(allow_path)
        except (OSError, UnicodeDecodeError, ValueError) as exc:
            print(f"check_layers: cannot load --cli-allowlist: {exc}",
                  file=sys.stderr)
            return 2

    failures = 0
    files = tracked_files(root=root)
    talos_root = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
    target_root = os.path.realpath(root if root is not None else os.getcwd())
    standalone = (target_root != talos_root
                  and not any(p.startswith("talOS/") for p in files))
    if not standalone and not args.cli_allowlist:
        cli_envelope_files = DEFAULT_CLI_ENVELOPE_FILES
    reader = (lambda p: read_source_file(p, root=root))
    symlink_check = (lambda p: _has_symlink_component(
        os.path.join(root, p) if root is not None else p, root=root))
    plugin_packages = (
        discover_standalone_mujoco_plugin_packages(
            files, reader, is_symlink=symlink_check)
        if standalone else frozenset())
    talos_files, talos_read = None, None
    if standalone:
        try:
            talos_files, talos_read = _load_standalone_talos_api(talos_root)
        except RuntimeError as exc:
            print(f"check_layers: {exc}", file=sys.stderr)
            return 2
    if not args.source_only:
        if standalone:
            try:
                failures += run_standalone(
                    Bazel(cwd=root, standalone=True),
                    mujoco_plugin_packages=plugin_packages)
            except RuntimeError as exc:
                print(f"check_layers: {exc}", file=sys.stderr)
                return 2
        else:
            robots = robot_roots(files)
            failures += run(Bazel(robots, cwd=root), robots=robots)
    if not standalone:
        failures += run_layer_mapping_checks(files)
        failures += run_public_library_deps_checks(files, reader)
    failures += run_source_checks(
        files, reader,
        exempt_cli_files={} if standalone else None,
        is_symlink=symlink_check,
        mujoco_plugin_packages=plugin_packages,
        cli_envelope_files=cli_envelope_files,
        exempt_test_files={} if standalone else SIM_PARITY_TEST_INCLUDES)
    failures += run_python_checks(
        files, reader, is_symlink=symlink_check,
        talos_files=talos_files, talos_read=talos_read,
        exempt_cli_files={} if standalone else None)
    failures += run_mujoco_checks(
        files, reader, is_symlink=symlink_check,
        mujoco_plugin_packages=plugin_packages)
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
