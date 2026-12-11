"""C++ and Starlark devices-layer bypass scans (RULES.md 1, 2, 8; REQ-SAFE-27).

Uses `tools/cpp_lex.strip_cpp_with_lines` to scan tracked C++ sources and
BUILD/`.bzl` files outside `talOS/` for forbidden internal `#include`
directives, computed/non-C++ includes, forbidden internal and safety symbols,
token pasting (`##`/`%:%:`), forbidden compiler flags (`-include`, `-I`,
`-isystem`, ...), and non-empty or dynamic `includes`/`**kwargs` splats.
"""

import ast
import os
import posixpath
import re
import sys

from .. import cpp_lex as _cpp_lex
from .policy import (
    FORBIDDEN_SYMBOLS,
    NEVER_EXEMPT_INCLUDES_LOWER,
    NON_NODE_CLI_FILES,
    ROBOT_SAFETY_CPP_SYMBOLS,
    STARLARK_BASENAMES,
    SourceViolation,
    _is_forbidden_include,
    _is_in_scanned_tree,
    _is_non_cpp_file,
    _is_non_cpp_include,
    _is_plugin_test_cpp,
    _is_starlark_file,
    _is_test_or_fixture_path,
    _normalize_include,
    _owning_bazel_package,
)
from .starlark import (
    _collect_starlark_bindings,
    _eval_starlark_str,
    _extract_starlark_header_candidates,
    _function_mutates_kwarg,
    _glob_to_regex,
    _is_empty_starlark_includes,
    _is_safe_starlark_kwargs_dict,
    _resolve_build_label,
    scan_frc_library_only_nodes,
    verify_cli_envelope_files,
)

INCLUDE_DIRECTIVE_RE = re.compile(
    r"^[ \t]*(?:#|%:)[ \t]*(include(?:_next)?|import)\b(.*)$")
HEADER_NAME_RE = re.compile(r'^(?:"([^"]*)"|<([^>]*)>)')
TOKEN_PASTE_RE = re.compile(r"##|%:%:")
FORBIDDEN_COPT_FLAG_RE = re.compile(
    r"^(?:--?(?:include|imacros|fms-(?:extensions|compatibility)|"
    r"iquote|(?:cxx-)?isystem|idirafter|iwithprefix|iwithsysroot|"
    r"isysroot|sysroot|iprefix|iframework(?:withsysroot)?)|-I)"
)
FORBIDDEN_COPT_ADJACENT_FLAGS = frozenset({
    "-include", "--include",
    "-imacros", "--imacros",
    "-I",
    "-iquote", "--iquote",
    "-isystem", "--isystem",
    "-cxx-isystem", "--cxx-isystem",
    "-idirafter", "--idirafter",
    "--include-directory", "--include-directory-after",
    "-iwithprefix", "-iwithprefixbefore", "-iwithsysroot",
    "-isysroot", "--isysroot", "--sysroot",
    "-iprefix", "-iframework", "-iframeworkwithsysroot",
})


def scan_cpp_text(path, text, *, mujoco_plugin=False, is_test_cpp=False,
                  exempt_cli=None):
    """Returns a list of SourceViolation found in one C++ source/header."""
    text = text.removeprefix("\ufeff").replace("\r\n", "\n").replace("\r", "\n")
    errors = []
    with_strings, line_map = _cpp_lex.strip_cpp_with_lines(
        text, strip_strings=False, strip_raw_strings=True,
        splice_continuations=True, collapse_directive_comments=True,
        errors=errors)
    no_strings, _ = _cpp_lex.strip_cpp_with_lines(
        text, strip_strings=True, splice_continuations=True)

    violations = [
        SourceViolation(path, lineno, kind, detail)
        for lineno, kind, detail in errors
    ]

    # Check every logical line for #include / #include_next / #import.
    offset = 0
    total_len = len(with_strings)
    while offset < total_len:
        nl = with_strings.find("\n", offset)
        end = total_len if nl == -1 else nl + 1
        line_text = with_strings[offset:end].rstrip("\r\n")
        m = INCLUDE_DIRECTIVE_RE.match(line_text)
        if m:
            lineno = line_map[offset + m.start()] if line_map else 1
            directive = m.group(1)
            rest = m.group(2).strip(" \t")
            hm = HEADER_NAME_RE.match(rest)
            if not hm:
                violations.append(SourceViolation(
                    path, lineno, "computed-include",
                    f"#{directive} {rest or '<empty>'} (computed #include "
                    f"cannot be verified statically)"))
            else:
                raw_header = hm.group(1) if hm.group(1) is not None else hm.group(2)
                norm = _normalize_include(raw_header)
                if _is_forbidden_include(norm, mujoco_plugin=mujoco_plugin,
                                         is_test_cpp=is_test_cpp):
                    violations.append(SourceViolation(
                        path, lineno, "forbidden-include",
                        f"#{directive} \"{raw_header}\" (normalized: {norm})",
                        header=norm))
                elif _is_non_cpp_include(norm):
                    violations.append(SourceViolation(
                        path, lineno, "non-cpp-include",
                        f"#{directive} \"{raw_header}\" (non-C++ filename "
                        f"cannot be included; bypasses source discovery)"))
        offset = end

    for symbol, pattern in FORBIDDEN_SYMBOLS:
        for m in pattern.finditer(no_strings):
            lineno = line_map[m.start()] if line_map else 1
            violations.append(SourceViolation(
                path, lineno, "forbidden-symbol",
                f"references forbidden framework internal `{symbol}`"))

    in_cli = (path in NON_NODE_CLI_FILES) if exempt_cli is None else bool(exempt_cli)
    if not _is_test_or_fixture_path(path) and not in_cli:
        for _, pattern, kind, detail, rule in ROBOT_SAFETY_CPP_SYMBOLS:
            for m in pattern.finditer(no_strings):
                lineno = line_map[m.start()] if line_map else 1
                violations.append(SourceViolation(
                    path, lineno, kind, detail, rule=rule))

    for m in TOKEN_PASTE_RE.finditer(no_strings):
        lineno = line_map[m.start()] if line_map else 1
        violations.append(SourceViolation(
            path, lineno, "token-paste",
            f"uses preprocessor token pasting `{m.group(0)}` (can assemble "
            f"forbidden framework internals)"))

    violations.sort(key=lambda v: (v.line, v.kind, v.detail))
    return violations


def scan_starlark_ast(path, tree, *, mujoco_plugin=False):
    """Refuses BUILD / `.bzl` string constants carrying bypass symbols,
    token pasting, forbidden header paths, forbidden compiler flags (`-include`,
    `-I`, `-isystem`, ...), and non-empty or dynamic `includes`/`**kwargs`."""
    bindings = _collect_starlark_bindings(tree)
    safe_bindings = _collect_starlark_bindings(tree, container_safe=True)
    violations = []
    seen_keys = set()
    reported_flag_nodes = set()

    def add(lineno, kind, detail, header=""):
        key = (lineno, kind, detail)
        if key not in seen_keys:
            seen_keys.add(key)
            violations.append(SourceViolation(path, lineno, kind, detail,
                                              header=header))

    def check_calls(node, passthrough_kwargs):
        if isinstance(node, (ast.FunctionDef, ast.Lambda)):
            args = node.args
            shadowed = {
                a.arg for a in (args.posonlyargs + args.args + args.kwonlyargs +
                                [x for x in (args.vararg, args.kwarg) if x])
            }
            inner = set(passthrough_kwargs) - shadowed
            if (isinstance(node, ast.FunctionDef) and args.kwarg and
                    not _function_mutates_kwarg(node, args.kwarg.arg)):
                inner.add(args.kwarg.arg)
            for d in args.defaults + [x for x in args.kw_defaults if x is not None]:
                check_calls(d, passthrough_kwargs)
            if isinstance(node, ast.FunctionDef):
                for dec in node.decorator_list:
                    check_calls(dec, passthrough_kwargs)
                for stmt in node.body:
                    check_calls(stmt, frozenset(inner))
            else:
                check_calls(node.body, frozenset(inner))
            return
        if isinstance(node, ast.Call):
            for kw in node.keywords:
                if kw.arg == "includes":
                    if not _is_empty_starlark_includes(kw.value, safe_bindings):
                        lineno = getattr(kw, "lineno", getattr(node, "lineno", 1))
                        add(lineno, "starlark-forbidden-includes",
                            "Starlark call sets `includes` (adds -isystem "
                            "search paths that can shorten #include paths)")
                elif kw.arg is None:
                    if (isinstance(kw.value, ast.Name) and
                            kw.value.id in passthrough_kwargs):
                        continue
                    if not _is_safe_starlark_kwargs_dict(
                            kw.value, safe_bindings, bindings):
                        lineno = getattr(kw, "lineno", getattr(node, "lineno", 1))
                        add(lineno, "starlark-forbidden-includes",
                            "Starlark call sets `includes` or uses "
                            "dynamic/mutated **kwargs (adds -isystem search "
                            "paths or cannot verify statically that `includes` "
                            "is unset)")
        for child in ast.iter_child_nodes(node):
            check_calls(child, passthrough_kwargs)

    check_calls(tree, frozenset())

    for node in ast.walk(tree):
        if isinstance(node, (ast.List, ast.Tuple)):
            elts = node.elts
            for idx in range(len(elts) - 1):
                flag = _eval_starlark_str(elts[idx], bindings)
                if flag in FORBIDDEN_COPT_ADJACENT_FLAGS:
                    arg = _eval_starlark_str(elts[idx + 1], bindings)
                    if arg is not None:
                        lineno = getattr(elts[idx], "lineno", 1)
                        add(lineno, "starlark-forbidden-copt",
                            f"Starlark list uses forbidden compiler flag "
                            f"`{flag}` with `{arg}`")
                        reported_flag_nodes.add(id(elts[idx]))

    for node in ast.walk(tree):
        if not isinstance(node, (ast.Constant, ast.BinOp, ast.Call)):
            continue
        val = _eval_starlark_str(node, bindings)
        if val is None:
            continue
        lineno = getattr(node, "lineno", 1)

        for symbol, pattern in FORBIDDEN_SYMBOLS:
            if pattern.search(val):
                add(lineno, "starlark-forbidden-symbol",
                    f"Starlark string references forbidden framework internal "
                    f"`{symbol}`")

        for m in TOKEN_PASTE_RE.finditer(val):
            add(lineno, "starlark-token-paste",
                f"Starlark string uses preprocessor token pasting "
                f"`{m.group(0)}` (can assemble forbidden framework internals)")

        if id(node) not in reported_flag_nodes:
            for tok in re.findall(r"[^\s,]+", val):
                if FORBIDDEN_COPT_FLAG_RE.match(tok):
                    add(lineno, "starlark-forbidden-copt",
                        f"Starlark string uses forbidden compiler flag `{tok}`")

        for cand in _extract_starlark_header_candidates(val):
            norm = _normalize_include(cand)
            if _is_forbidden_include(norm, starlark=True,
                                     mujoco_plugin=mujoco_plugin):
                add(lineno, "starlark-forbidden-include",
                    f"Starlark string references forbidden header `{norm}`",
                    header=norm)

    violations.sort(key=lambda v: (v.line, v.kind, v.detail))
    return violations


def _extract_build_referenced_files(build_path, tree, tracked_set, pkg_files):
    """Extracts tracked files referenced in BUILD `hdrs` or `textual_hdrs`
    (expanding same-package `filegroup`s), so even a non-C++ suffix file is
    scanned as C++ if explicitly included as a header."""
    pkg = os.path.dirname(build_path)
    bindings = _collect_starlark_bindings(tree)

    def extract_strings(node, seen=frozenset()):
        val = _eval_starlark_str(node, bindings, seen)
        if val is not None:
            yield val
            return
        if isinstance(node, ast.Name) and node.id in bindings:
            if node.id not in seen:
                yield from extract_strings(bindings[node.id], seen | {node.id})
            return
        if (isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and
                node.func.id == "glob"):
            inc_patterns, exc_patterns = [], []
            if node.args:
                inc_patterns.extend(extract_strings(node.args[0], seen))
            for kw in node.keywords:
                if kw.arg == "include":
                    inc_patterns.extend(extract_strings(kw.value, seen))
                elif kw.arg == "exclude":
                    exc_patterns.extend(extract_strings(kw.value, seen))
            inc_res = [_glob_to_regex(p) for p in inc_patterns]
            exc_res = [_glob_to_regex(p) for p in exc_patterns]
            for rel in pkg_files:
                if (any(r.match(rel) for r in inc_res) and
                        not any(r.match(rel) for r in exc_res)):
                    yield rel
            return
        for child in ast.iter_child_nodes(node):
            yield from extract_strings(child, seen)

    filegroups = {}
    for node in ast.walk(tree):
        if (isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and
                node.func.id == "filegroup"):
            fg_name, fg_srcs = None, []
            for kw in node.keywords:
                if kw.arg == "name":
                    fg_name = _eval_starlark_str(kw.value, bindings)
                elif kw.arg == "srcs":
                    fg_srcs.extend(extract_strings(kw.value))
            if fg_name:
                filegroups[fg_name] = fg_srcs

    def resolve_with_filegroups(raw, seen_fg=frozenset()):
        candidate = _resolve_build_label(pkg, raw)
        if not candidate:
            return
        if candidate in tracked_set:
            yield candidate
            return
        fg_key = None
        if raw.startswith(":"):
            fg_key = raw[1:]
        elif raw.startswith("//"):
            body = raw[2:]
            if ":" in body:
                target_pkg, target_name = body.split(":", 1)
                if target_pkg == pkg:
                    fg_key = target_name
        elif "/" not in raw:
            fg_key = raw
        if fg_key and fg_key in filegroups and fg_key not in seen_fg:
            for src in filegroups[fg_key]:
                yield from resolve_with_filegroups(src, seen_fg | {fg_key})

    found = set()
    for node in ast.walk(tree):
        if not isinstance(node, ast.Call):
            continue
        for kw in node.keywords:
            if kw.arg not in ("hdrs", "textual_hdrs"):
                continue
            for raw in extract_strings(kw.value):
                for candidate in resolve_with_filegroups(raw):
                    if _is_in_scanned_tree(candidate) and not _is_starlark_file(candidate):
                        found.add(candidate)
    return found


def discover_scanned_files(files, read):
    """Discovers every tracked source and Starlark file under scanned trees."""
    tracked_set = set(files)
    by_pkg = {}
    for path in files:
        if not _is_in_scanned_tree(path):
            continue
        parts = path.split("/")
        for depth in range(len(parts)):
            by_pkg.setdefault("/".join(parts[:depth]), []).append(
                "/".join(parts[depth:]))

    cpp_files, starlark_trees, read_errors = set(), [], []
    for path in sorted(files):
        if not _is_in_scanned_tree(path):
            continue
        if _is_starlark_file(path):
            try:
                content = read(path).removeprefix("\ufeff")
            except (OSError, UnicodeDecodeError) as exc:
                read_errors.append((path, f"cannot read Starlark file: {exc}"))
                continue
            try:
                tree = ast.parse(content, filename=path)
            except SyntaxError as exc:
                read_errors.append((path, f"cannot parse Starlark file: {exc}"))
                continue
            starlark_trees.append((path, tree))
            if os.path.basename(path) in STARLARK_BASENAMES:
                pkg = os.path.dirname(path)
                cpp_files.update(_extract_build_referenced_files(
                    path, tree, tracked_set, by_pkg.get(pkg, ())))
            continue
        if not _is_non_cpp_file(path):
            cpp_files.add(path)
    return sorted(cpp_files), starlark_trees, read_errors


def _is_exempt_cli_violation(violation, exempt_cli_files):
    allowed_headers = exempt_cli_files.get(violation.path)
    if not allowed_headers or violation.kind != "forbidden-include":
        return False
    if violation.header.lower() in NEVER_EXEMPT_INCLUDES_LOWER:
        return False
    return violation.header in allowed_headers


def run_source_checks(files, read, exempt_cli_files=None, out=sys.stdout,
                      is_symlink=None, mujoco_plugin_packages=frozenset(),
                      cli_envelope_files=frozenset(),
                      exempt_test_files=None):
    """Scans C++ sources and BUILD/`.bzl` files outside `talOS/` for RULES.md 2
    bypasses. Returns the number of failures."""
    if exempt_cli_files is None:
        exempt_cli_files = NON_NODE_CLI_FILES
    exempt_test_map = {} if exempt_test_files is None else exempt_test_files
    cli_envelope_set = frozenset(cli_envelope_files)
    failures = 0
    non_symlink_files = []
    for path in files:
        if (is_symlink is not None and _is_in_scanned_tree(path) and
                is_symlink(path)):
            failures += 1
            print(f"VIOLATION {path}: symlink under scanned tree cannot be "
                  f"verified statically (fail closed)", file=out)
            continue
        non_symlink_files.append(path)

    cpp_files, starlark_trees, read_errors = discover_scanned_files(
        non_symlink_files, read)
    for path, detail in read_errors:
        failures += 1
        print(f"VIOLATION {path}: {detail} (fail closed)", file=out)

    verified_cli_envelope, cli_errors = verify_cli_envelope_files(
        cli_envelope_set, cpp_files, starlark_trees)
    for detail in cli_errors:
        failures += 1
        print(f"VIOLATION {detail}", file=out)

    build_pkgs = frozenset(
        posixpath.dirname(p) for p in non_symlink_files
        if _is_in_scanned_tree(p) and
        posixpath.basename(p) in STARLARK_BASENAMES)

    for path, tree in starlark_trees:
        is_plugin_build = (
            posixpath.basename(path) in STARLARK_BASENAMES and
            posixpath.dirname(path) in mujoco_plugin_packages)
        for violation in scan_starlark_ast(path, tree,
                                           mujoco_plugin=is_plugin_build):
            failures += 1
            print(f"VIOLATION {violation.path}:{violation.line}: "
                  f"{violation.detail} (RULES.md 2 / REQ-SAFE-27)", file=out)
        for violation in scan_frc_library_only_nodes(path, tree):
            failures += 1
            print(f"VIOLATION {violation.path}:{violation.line}: "
                  f"{violation.detail} (REQ-CONTRACT-15)", file=out)

    for path, allowed_headers in sorted(exempt_cli_files.items()):
        if not allowed_headers:
            failures += 1
            print(f"STALE non-node CLI exemption {path}: empty header list; "
                  f"delete the entry", file=out)
            continue
        for header in sorted(allowed_headers):
            if header.lower() in NEVER_EXEMPT_INCLUDES_LOWER:
                failures += 1
                print(f"VIOLATION {path}: exemption cannot allow {header} "
                      f"(NEVER_EXEMPT_INCLUDES)", file=out)

    for path, allowed_headers in sorted(exempt_test_map.items()):
        if not path.endswith("_test.cc"):
            failures += 1
            print(f"VIOLATION {path}: parity test header exemption only "
                  f"allows *_test.cc sources (fail closed)", file=out)
            continue
        if not allowed_headers:
            failures += 1
            print(f"STALE parity test exemption {path}: empty header list; "
                  f"delete the entry", file=out)
            continue
        for header in sorted(allowed_headers):
            if header.lower() in NEVER_EXEMPT_INCLUDES_LOWER:
                failures += 1
                print(f"VIOLATION {path}: exemption cannot allow {header} "
                      f"(NEVER_EXEMPT_INCLUDES)", file=out)

    used_exemptions, used_test_exemptions, used_cli_envelope = set(), set(), set()
    for path in cpp_files:
        try:
            text = read(path)
        except (OSError, UnicodeDecodeError) as exc:
            failures += 1
            print(f"VIOLATION {path}: cannot read source file: {exc} "
                  f"(fail closed)", file=out)
            continue
        in_plugin_pkg = (
            bool(mujoco_plugin_packages) and
            _owning_bazel_package(path, build_pkgs) in mujoco_plugin_packages)
        for violation in scan_cpp_text(
                path, text,
                mujoco_plugin=in_plugin_pkg,
                is_test_cpp=_is_plugin_test_cpp(path),
                exempt_cli=(path in exempt_cli_files)):
            if _is_exempt_cli_violation(violation, exempt_cli_files):
                used_exemptions.add((path, violation.header))
                continue
            if (path.endswith("_test.cc") and
                    _is_exempt_cli_violation(violation, exempt_test_map)):
                used_test_exemptions.add((path, violation.header))
                continue
            if (path in verified_cli_envelope and
                    violation.kind == "forbidden-target-envelope"):
                used_cli_envelope.add(path)
                continue
            failures += 1
            rule = violation.rule or "RULES.md 2 / REQ-SAFE-27"
            print(f"VIOLATION {violation.path}:{violation.line}: "
                  f"{violation.detail} ({rule})", file=out)

    for path in sorted(verified_cli_envelope):
        if path not in used_cli_envelope:
            failures += 1
            print(f"STALE CLI TargetEnvelope allowlist entry {path}: "
                  f"no TargetEnvelope hit left; delete the entry", file=out)

    for path, allowed_headers in sorted(exempt_test_map.items()):
        if not path.endswith("_test.cc"):
            continue
        for header in sorted(allowed_headers):
            if (header.lower() not in NEVER_EXEMPT_INCLUDES_LOWER and
                    (path, header) not in used_test_exemptions):
                failures += 1
                print(f"STALE parity test exemption {path} ({header}): "
                      f"no exempted hit left; delete the entry", file=out)

    for path, allowed_headers in sorted(exempt_cli_files.items()):
        for header in sorted(allowed_headers):
            if (header.lower() not in NEVER_EXEMPT_INCLUDES_LOWER and
                    (path, header) not in used_exemptions):
                failures += 1
                print(f"STALE non-node CLI exemption {path} ({header}): "
                      f"no exempted hit left; delete the entry", file=out)

    exempt_header_count = sum(len(h) for h in exempt_cli_files.values())
    if failures:
        print(f"{failures} RULES.md 2 C++ bypass check(s) failed", file=out)
    else:
        print(f"C++ devices-layer bypass check passed "
              f"({len(cpp_files)} source file(s), "
              f"{len(starlark_trees)} Starlark file(s), "
              f"{exempt_header_count} allowlisted CLI header(s))", file=out)
    return failures
