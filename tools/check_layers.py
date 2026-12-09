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

All public and test-inspected symbols are re-exported from this module so both
`from tools import check_layers` and direct `python3 tools/check_layers.py`
invocations from any working directory remain 100% compatible.
"""

import argparse
import os
import posixpath
import subprocess  # noqa: F401 - re-exported for test patching (`check_layers.subprocess`)
import sys

if __package__:
    from .layers import (
        bazel_checks as _bazel_checks,
        cpp_scan as _cpp_scan,
        mujoco as _mujoco,
        policy as _policy,
        public_deps as _public_deps,
        python_objects as _python_objects,
        python_scan as _python_scan,
        starlark as _starlark,
    )
else:
    try:
        from tools.layers import (
            bazel_checks as _bazel_checks,
            cpp_scan as _cpp_scan,
            mujoco as _mujoco,
            policy as _policy,
            public_deps as _public_deps,
            python_objects as _python_objects,
            python_scan as _python_scan,
            starlark as _starlark,
        )
    except ModuleNotFoundError:
        _tools_dir = os.path.dirname(os.path.abspath(__file__))
        if _tools_dir not in sys.path:
            sys.path.insert(0, _tools_dir)
        from layers import (
            bazel_checks as _bazel_checks,
            cpp_scan as _cpp_scan,
            mujoco as _mujoco,
            policy as _policy,
            public_deps as _public_deps,
            python_objects as _python_objects,
            python_scan as _python_scan,
            starlark as _starlark,
        )

bazel_query = _bazel_checks.bazel_query

# Layer policy, dataclasses, path helpers, and package mapping.
ALLOWLIST = _policy.ALLOWLIST
BESIDE_THE_STACK = _policy.BESIDE_THE_STACK
CC_NODE_DEP_ROOTS = _policy.CC_NODE_DEP_ROOTS
CC_NODE_GENERATORS = _policy.CC_NODE_GENERATORS
Check = _policy.Check
DEFAULT_CLI_ENVELOPE_FILES = _policy.DEFAULT_CLI_ENVELOPE_FILES
EXCLUDED_SOURCE_PREFIXES = _policy.EXCLUDED_SOURCE_PREFIXES
FORBIDDEN_INCLUDE_EXACT = _policy.FORBIDDEN_INCLUDE_EXACT
FORBIDDEN_INCLUDE_EXACT_LOWER = _policy.FORBIDDEN_INCLUDE_EXACT_LOWER
FORBIDDEN_INCLUDE_PREFIXES = _policy.FORBIDDEN_INCLUDE_PREFIXES
FORBIDDEN_INCLUDE_PREFIXES_LOWER = _policy.FORBIDDEN_INCLUDE_PREFIXES_LOWER
FORBIDDEN_INCLUDE_SUFFIXES = _policy.FORBIDDEN_INCLUDE_SUFFIXES
FORBIDDEN_NODE_DEPS = _policy.FORBIDDEN_NODE_DEPS
FORBIDDEN_NODE_DEPS_EXCLUDE = _policy.FORBIDDEN_NODE_DEPS_EXCLUDE
FORBIDDEN_SYMBOLS = _policy.FORBIDDEN_SYMBOLS
HARDWARE = _policy.HARDWARE
HARDWARE_CONFIG = _policy.HARDWARE_CONFIG
KNOWN_TALOS_PACKAGES = _policy.KNOWN_TALOS_PACKAGES
KNOWN_TOP_LEVEL_BUILD_ROOTS = _policy.KNOWN_TOP_LEVEL_BUILD_ROOTS
MUJOCO_CONFINED_KINDS = _policy.MUJOCO_CONFINED_KINDS
MUJOCO_INCLUDE_PREFIX_LOWER = _policy.MUJOCO_INCLUDE_PREFIX_LOWER
MUJOCO_PLUGIN_CPP_HEADERS_LOWER = _policy.MUJOCO_PLUGIN_CPP_HEADERS_LOWER
MUJOCO_PLUGIN_NON_TESTONLY_TARGETS = _policy.MUJOCO_PLUGIN_NON_TESTONLY_TARGETS
MUJOCO_PLUGIN_TEST_CPP_HEADERS_LOWER = _policy.MUJOCO_PLUGIN_TEST_CPP_HEADERS_LOWER
MUJOCO_PUBLIC_PLUGIN_TARGETS = _policy.MUJOCO_PUBLIC_PLUGIN_TARGETS
MUJOCO_PUBLIC_PLUGIN_TARGETS_LOWER = _policy.MUJOCO_PUBLIC_PLUGIN_TARGETS_LOWER
MUJOCO_STARLARK_GATEWAY_BINARIES_LOWER = _policy.MUJOCO_STARLARK_GATEWAY_BINARIES_LOWER
MUJOCO_TARGET_PREFIX_LOWER = _policy.MUJOCO_TARGET_PREFIX_LOWER
NEVER_EXEMPT_INCLUDES = _policy.NEVER_EXEMPT_INCLUDES
NEVER_EXEMPT_INCLUDES_LOWER = _policy.NEVER_EXEMPT_INCLUDES_LOWER
NODE_GENERATORS = _policy.NODE_GENERATORS
NODE_ROOTS = _policy.NODE_ROOTS
NON_CPP_BASENAMES = _policy.NON_CPP_BASENAMES
NON_CPP_BASENAMES_LOWER = _policy.NON_CPP_BASENAMES_LOWER
NON_CPP_SUFFIXES = _policy.NON_CPP_SUFFIXES
NON_NODE_CLI_FILES = _policy.NON_NODE_CLI_FILES
ON_THE_STACK = _policy.ON_THE_STACK
OUTSIDE_TALOS = _policy.OUTSIDE_TALOS
PUBLIC_FRAMEWORK_LIBRARIES = _policy.PUBLIC_FRAMEWORK_LIBRARIES
PYTHON_GATEWAYS = _policy.PYTHON_GATEWAYS
RESTRICTED_INTERNAL_TARGETS = _policy.RESTRICTED_INTERNAL_TARGETS
RESTRICTED_WIRE_TARGETS = _policy.RESTRICTED_WIRE_TARGETS
REVIEW_FORBIDDEN_DIRECT_DEPS = _policy.REVIEW_FORBIDDEN_DIRECT_DEPS
REVIEW_FORBIDDEN_TRANSITIVE_DEPS = _policy.REVIEW_FORBIDDEN_TRANSITIVE_DEPS
ROBOT_CONFIG = _policy.ROBOT_CONFIG
ROBOT_SAFETY_CPP_SYMBOLS = _policy.ROBOT_SAFETY_CPP_SYMBOLS
ROBOT_SAFETY_FORMAT_FIELD_RE = _policy.ROBOT_SAFETY_FORMAT_FIELD_RE
ROBOT_SAFETY_PYTHON_NAMES = _policy.ROBOT_SAFETY_PYTHON_NAMES
SCANNED_SOURCE_ROOTS = _policy.SCANNED_SOURCE_ROOTS
SHARED_GENERATORS = _policy.SHARED_GENERATORS
SIM_PARITY_TEST_INCLUDES = _policy.SIM_PARITY_TEST_INCLUDES
STACK = _policy.STACK
STARLARK_BASENAMES = _policy.STARLARK_BASENAMES
STARLARK_SUFFIXES = _policy.STARLARK_SUFFIXES
Set = _policy.Set
SourceViolation = _policy.SourceViolation
WIRE_CLI_PACKAGES = _policy.WIRE_CLI_PACKAGES
_PRIVILEGED_FRAMEWORK_LIBRARIES = _policy._PRIVILEGED_FRAMEWORK_LIBRARIES
_has_symlink_component = _policy._has_symlink_component
_is_forbidden_include = _policy._is_forbidden_include
_is_in_scanned_tree = _policy._is_in_scanned_tree
_is_non_cpp_file = _policy._is_non_cpp_file
_is_non_cpp_include = _policy._is_non_cpp_include
_is_plugin_test_cpp = _policy._is_plugin_test_cpp
_is_starlark_file = _policy._is_starlark_file
_is_test_or_fixture_path = _policy._is_test_or_fixture_path
_normalize_include = _policy._normalize_include
_owning_bazel_package = _policy._owning_bazel_package
read_source_file = _policy.read_source_file
recursive = _policy.recursive
robot_roots = _policy.robot_roots
run_layer_mapping_checks = _policy.run_layer_mapping_checks
tracked_files = _policy.tracked_files

# Starlark AST evaluation and BUILD helpers.
STARLARK_COPT_JOINED_RE = _starlark.STARLARK_COPT_JOINED_RE
STARLARK_PATH_TOKEN_RE = _starlark.STARLARK_PATH_TOKEN_RE
_STANDARD_BAZEL_RULE_LOAD_PREFIXES = _starlark._STANDARD_BAZEL_RULE_LOAD_PREFIXES
_STARLARK_KWARG_PASSTHROUGH_METHODS = _starlark._STARLARK_KWARG_PASSTHROUGH_METHODS
_STARLARK_NON_MUTATING_RULES = _starlark._STARLARK_NON_MUTATING_RULES
_STARLARK_READONLY_BUILTINS = _starlark._STARLARK_READONLY_BUILTINS
_STARLARK_READONLY_METHODS = _starlark._STARLARK_READONLY_METHODS
_collect_shadowed_names = _starlark._collect_shadowed_names
_collect_starlark_bindings = _starlark._collect_starlark_bindings
_container_root_names = _starlark._container_root_names
_eval_starlark_str = _starlark._eval_starlark_str
_eval_starlark_str_seq = _starlark._eval_starlark_str_seq
_extract_starlark_header_candidates = _starlark._extract_starlark_header_candidates
_function_mutates_kwarg = _starlark._function_mutates_kwarg
_glob_to_regex = _starlark._glob_to_regex
_is_empty_starlark_includes = _starlark._is_empty_starlark_includes
_is_non_mutating_bazel_rule_call = _starlark._is_non_mutating_bazel_rule_call
_is_ro_builtin_call = _starlark._is_ro_builtin_call
_is_safe_starlark_kwargs_dict = _starlark._is_safe_starlark_kwargs_dict
_iter_assigned_names = _starlark._iter_assigned_names
_propagate_aliases = _starlark._propagate_aliases
_record_target_mutations = _starlark._record_target_mutations
_resolve_build_label = _starlark._resolve_build_label

# Bazel dependency-graph checks, controls, and query backend.
Bazel = _bazel_checks.Bazel
PUBLIC_NODE_API = _bazel_checks.PUBLIC_NODE_API
_ANSI_STRIP_RE = _bazel_checks._ANSI_STRIP_RE
_EXIT3_DOTDOT_RE = _bazel_checks._EXIT3_DOTDOT_RE
_EXIT3_EXTERNAL_TALOS_PATH_RE = _bazel_checks._EXIT3_EXTERNAL_TALOS_PATH_RE
_EXIT3_FATAL_RE = _bazel_checks._EXIT3_FATAL_RE
_EXIT3_MAIN_REPO_PKG_RE = _bazel_checks._EXIT3_MAIN_REPO_PKG_RE
_EXIT3_WORKSPACE_REF_RE = _bazel_checks._EXIT3_WORKSPACE_REF_RE
_exit_3_is_safe_external_only = _bazel_checks._exit_3_is_safe_external_only
_format_pattern = _bazel_checks._format_pattern
_is_allowed_mujoco_visibility = _bazel_checks._is_allowed_mujoco_visibility
_set_shape = _bazel_checks._set_shape
_talos_repo_from_mapping = _bazel_checks._talos_repo_from_mapping
_workspace_package = _bazel_checks._workspace_package
checks = _bazel_checks.checks
controls = _bazel_checks.controls
render = _bazel_checks.render
run = _bazel_checks.run
run_controls = _bazel_checks.run_controls
run_standalone = _bazel_checks.run_standalone
run_standalone_controls = _bazel_checks.run_standalone_controls
standalone_checks = _bazel_checks.standalone_checks
standalone_controls = _bazel_checks.standalone_controls
strip_pattern = _bazel_checks.strip_pattern

# C++ and Starlark devices-layer bypass scans.
FORBIDDEN_COPT_ADJACENT_FLAGS = _cpp_scan.FORBIDDEN_COPT_ADJACENT_FLAGS
FORBIDDEN_COPT_FLAG_RE = _cpp_scan.FORBIDDEN_COPT_FLAG_RE
HEADER_NAME_RE = _cpp_scan.HEADER_NAME_RE
INCLUDE_DIRECTIVE_RE = _cpp_scan.INCLUDE_DIRECTIVE_RE
TOKEN_PASTE_RE = _cpp_scan.TOKEN_PASTE_RE
TRIGRAPH_RE = _cpp_scan.TRIGRAPH_RE
UCN_RE = _cpp_scan.UCN_RE
_extract_build_referenced_files = _cpp_scan._extract_build_referenced_files
_is_ascii_digit = _cpp_scan._is_ascii_digit
_is_exempt_cli_violation = _cpp_scan._is_exempt_cli_violation
_is_ident_char = _cpp_scan._is_ident_char
_strip_cpp_comments = _cpp_scan._strip_cpp_comments
discover_scanned_files = _cpp_scan.discover_scanned_files
run_source_checks = _cpp_scan.run_source_checks
scan_cpp_text = _cpp_scan.scan_cpp_text
scan_starlark_ast = _cpp_scan.scan_starlark_ast

# MuJoCo dependency confinement and standalone plugin verifier.
MUJOCO_LABEL_RE = _mujoco.MUJOCO_LABEL_RE
MUJOCO_LOAD_RE = _mujoco.MUJOCO_LOAD_RE
MUJOCO_PACKAGE = _mujoco.MUJOCO_PACKAGE
_STANDALONE_MUJOCO_GATEWAY_BZL_RE = _mujoco._STANDALONE_MUJOCO_GATEWAY_BZL_RE
_STANDALONE_NODE_RULE_NAMES = _mujoco._STANDALONE_NODE_RULE_NAMES
_STANDALONE_PLUGIN_NESTED_CALL_ALLOWLIST = _mujoco._STANDALONE_PLUGIN_NESTED_CALL_ALLOWLIST
_STANDALONE_PLUGIN_PRIVATE_CPP_KINDS = _mujoco._STANDALONE_PLUGIN_PRIVATE_CPP_KINDS
_is_module_bazel_file = _mujoco._is_module_bazel_file
_is_package_private_visibility = _mujoco._is_package_private_visibility
_is_verified_standalone_mujoco_plugin_build = _mujoco._is_verified_standalone_mujoco_plugin_build
_normalize_external_bzl_source = _mujoco._normalize_external_bzl_source
_scan_module_bazel = _mujoco._scan_module_bazel
_standalone_plugin_rule_sources = _mujoco._standalone_plugin_rule_sources
_statement_context = _mujoco._statement_context
discover_standalone_mujoco_plugin_packages = _mujoco.discover_standalone_mujoco_plugin_packages
run_mujoco_checks = _mujoco.run_mujoco_checks
scan_mujoco_labels = _mujoco.scan_mujoco_labels

# Public library deps / implementation_deps BUILD walk.
FILE_ATTRS = _public_deps.FILE_ATTRS
HEADER_KINDS = _public_deps.HEADER_KINDS
MACRO_DEFAULT_VISIBILITY = _public_deps.MACRO_DEFAULT_VISIBILITY
MESSAGE_MACROS = _public_deps.MESSAGE_MACROS
RULE_SOURCES = _public_deps.RULE_SOURCES
TALOS_MESSAGES_BZL = _public_deps.TALOS_MESSAGES_BZL
_FRAMEWORK_ONLY_VISIBILITY = _public_deps._FRAMEWORK_ONLY_VISIBILITY
_RULES_PYTHON = _public_deps._RULES_PYTHON
_TALOS_CONTRACT = _public_deps._TALOS_CONTRACT
_TALOS_MUJOCO = _public_deps._TALOS_MUJOCO
_eval_label_list = _public_deps._eval_label_list
_macro_dep_parts = _public_deps._macro_dep_parts
_main_repo_label = _public_deps._main_repo_label
_robot_visible = _public_deps._robot_visible
_rule_kind = _public_deps._rule_kind
_rules_cc = _public_deps._rules_cc
_talos_messages_model = _public_deps._talos_messages_model
run_public_library_deps_checks = _public_deps.run_public_library_deps_checks

# Pass-2 Python object-graph taint and reflection scanner.
GETATTR_BUILTINS = _python_objects.GETATTR_BUILTINS
IMPORTLIB_MEMBERS = _python_objects.IMPORTLIB_MEMBERS
INSPECT_STATE_FUNCTIONS = _python_objects.INSPECT_STATE_FUNCTIONS
PRIVATE_FORMAT_FIELD_RE = _python_objects.PRIVATE_FORMAT_FIELD_RE
PYTHON_DIRECT_CALLS = _python_objects.PYTHON_DIRECT_CALLS
PYTHON_REFLECTION_ATTRS = _python_objects.PYTHON_REFLECTION_ATTRS
PYTHON_REFUSED_BUILTINS = _python_objects.PYTHON_REFUSED_BUILTINS
PYTHON_REFUSED_MODULES = _python_objects.PYTHON_REFUSED_MODULES
PYTHON_STATE_ATTRS = _python_objects.PYTHON_STATE_ATTRS
REFLECTIVE_MODULE_MEMBERS = _python_objects.REFLECTIVE_MODULE_MEMBERS

# Python talos public API metadata and pass-1 AST scanner.
C_ABI_NAME_RE = _python_scan.C_ABI_NAME_RE
C_ABI_SYMBOL_RE = _python_scan.C_ABI_SYMBOL_RE
NODE_API_HEADER = _python_scan.NODE_API_HEADER
PRIVATE_TALOS_STRING_RE = _python_scan.PRIVATE_TALOS_STRING_RE
TALOS_LIBRARY_STRING = _python_scan.TALOS_LIBRARY_STRING
TALOS_PYTHON_PACKAGE = _python_scan.TALOS_PYTHON_PACKAGE
_literal_string_tuple_names = _python_scan._literal_string_tuple_names
_scan_python_objects = _python_scan._scan_python_objects
c_abi_symbols = _python_scan.c_abi_symbols
run_python_checks = _python_scan.run_python_checks
scan_python_text = _python_scan.scan_python_text
talos_private_names = _python_scan.talos_private_names
talos_python_api = _python_scan.talos_python_api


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
    hdr = os.path.join(base_dir, NODE_API_HEADER)
    if (follow_symlinks or not os.path.islink(hdr)) and os.path.isfile(hdr):
        found[NODE_API_HEADER] = hdr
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
                if rel == NODE_API_HEADER or (
                    rel.startswith(TALOS_PYTHON_PACKAGE)
                    and rel.endswith(".py")
                    and "/" not in rel[len(TALOS_PYTHON_PACKAGE):]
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
