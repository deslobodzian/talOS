"""Starlark AST evaluation and BUILD helpers for layer checks.

Delegates constant string/sequence evaluation, Bazel glob compilation, and
workspace path normalization to `tools/build_ast_eval.py`. Provides single-
assignment binding collection, `includes` / `**kwargs` checks, `--cli-allowlist`
verification (`verify_cli_envelope_files`), and `frc/` library-only enforcement
(`scan_frc_library_only_nodes`).
"""

import ast
import posixpath
import re

from .. import build_ast_eval as _build_ast_eval
from .policy import NODE_GENERATORS, STARLARK_BASENAMES, SourceViolation

STARLARK_COPT_JOINED_RE = re.compile(r"^--?(?:include|imacros)=?(.+)$")
STARLARK_PATH_TOKEN_RE = re.compile(r"[^\s\"'<>(),;=]+")

_glob_to_regex = _build_ast_eval.glob_to_regex
_resolve_build_label = _build_ast_eval.normalize_src_path

_STANDARD_NON_MUTATING_RULES = frozenset({
    "alias", "cc_binary", "cc_import", "cc_library", "cc_proto_library",
    "cc_shared_library", "cc_test", "config_setting", "exports_files",
    "filegroup", "genrule", "glob", "package", "package_group", "platform",
    "py_binary", "py_library", "py_runtime", "py_test", "select",
    "sh_binary", "sh_library", "sh_test", "test_suite",
})
_CC_BINARY_LOAD_FILES = frozenset({
    "@rules_cc//cc:cc_binary.bzl",
    "@rules_cc//cc:defs.bzl",
})
_CLI_ENVELOPE_SOURCE_SUFFIXES = (".cc", ".cpp")


def _eval_starlark_str(node, bindings, seen=frozenset()):
    return _build_ast_eval.eval_str(node, bindings, seen, extended=True)


def _eval_starlark_str_seq(node, bindings, seen=frozenset()):
    return _build_ast_eval.eval_strings(node, bindings, mode="exact", seen=seen, extended=True)


def _iter_assigned_names(target):
    return (n.id for n in ast.walk(target) if isinstance(n, ast.Name))


def _root_name(node):
    while isinstance(node, (ast.Subscript, ast.Attribute)):
        node = node.value
    return node.id if isinstance(node, ast.Name) else None


def _collect_starlark_bindings(tree, *, container_safe=False):
    """Returns single-assigned, unmutated top-level Starlark bindings."""
    top_level = {
        stmt.targets[0].id: stmt.value
        for stmt in tree.body
        if isinstance(stmt, ast.Assign) and len(stmt.targets) == 1 and isinstance(stmt.targets[0], ast.Name)
    }
    assign_counts, mutated, aliases = {}, set(), {}

    for node in ast.walk(tree):
        if isinstance(node, ast.Assign):
            for t in node.targets:
                if len(node.targets) == 1 and isinstance(t, ast.Name):
                    assign_counts[t.id] = assign_counts.get(t.id, 0) + 1
                elif isinstance(t, (ast.Subscript, ast.Attribute)):
                    if (root := _root_name(t.value)):
                        mutated.add(root)
                else:
                    mutated.update(_iter_assigned_names(t))
                if isinstance(t, ast.Name):
                    aliases.setdefault(t.id, set()).update(_build_ast_eval.expr_ref_names(node.value))
        elif isinstance(node, (ast.AugAssign, ast.AnnAssign, ast.NamedExpr)):
            if isinstance(node.target, (ast.Subscript, ast.Attribute)):
                if (root := _root_name(node.target.value)):
                    mutated.add(root)
            else:
                mutated.update(_iter_assigned_names(node.target))
        elif isinstance(node, ast.Delete):
            for t in node.targets:
                mutated.update(_iter_assigned_names(t))
        elif isinstance(node, (ast.For, ast.comprehension)):
            mutated.update(_iter_assigned_names(node.target))
        elif isinstance(node, (ast.FunctionDef, ast.Lambda)):
            if isinstance(node, ast.FunctionDef):
                mutated.add(node.name)
            args = node.args
            mutated.update(a.arg for a in (*args.posonlyargs, *args.args, *args.kwonlyargs,
                                           *(x for x in (args.vararg, args.kwarg) if x)))
        elif isinstance(node, ast.Attribute) and node.attr in _build_ast_eval.MUTATING_METHODS:
            if (root := _root_name(node.value)):
                mutated.add(root)
        elif isinstance(node, ast.Call):
            if isinstance(node.func, ast.Name) and node.func.id == "load":
                mutated.update(a.value for a in node.args[1:]
                               if isinstance(a, ast.Constant) and isinstance(a.value, str))
                mutated.update(kw.arg for kw in node.keywords if kw.arg)
            elif container_safe and not (
                    (isinstance(node.func, ast.Name) and node.func.id in _STANDARD_NON_MUTATING_RULES) or
                    (isinstance(node.func, ast.Attribute) and isinstance(node.func.value, ast.Name)
                     and node.func.value.id == "native")):
                for expr in (*node.args, *(kw.value for kw in node.keywords)):
                    mutated.update(_build_ast_eval.expr_ref_names(expr))

    mutated.update(name for name, count in assign_counts.items() if count > 1)
    if container_safe:
        changed = True
        while changed:
            changed = False
            for name in list(mutated):
                for ref in aliases.get(name, ()):
                    if ref not in mutated:
                        mutated.add(ref)
                        changed = True
    return {k: v for k, v in top_level.items() if k not in mutated}


def _function_mutates_kwarg(func_node, kw_name):
    """True when `func_node`'s `**kw_name` parameter is rebound or mutated."""
    mutating = _build_ast_eval.MUTATING_METHODS - {"pop"}
    for node in ast.walk(func_node):
        targets = (node.targets if isinstance(node, ast.Assign) else
                   [node.target] if isinstance(node, (ast.AugAssign, ast.AnnAssign, ast.NamedExpr)) else ())
        if any((isinstance(t, ast.Name) and t.id == kw_name) or
               (isinstance(t, (ast.Subscript, ast.Attribute)) and _root_name(t.value) == kw_name)
               for t in targets):
            return True
        if isinstance(node, ast.Attribute) and node.attr in mutating and _root_name(node.value) == kw_name:
            return True
    return False


def _is_empty_starlark_includes(node, bindings, seen=frozenset()):
    """True only when `includes` is provably empty (`[]`, `()`, or `None`)."""
    if isinstance(node, ast.Constant) and node.value is None:
        return True
    if isinstance(node, (ast.List, ast.Tuple)):
        return len(node.elts) == 0
    if isinstance(node, ast.Name) and node.id in bindings and node.id not in seen:
        return _is_empty_starlark_includes(bindings[node.id], bindings, seen | {node.id})
    return False


def _is_safe_starlark_kwargs_dict(node, safe_bindings, str_bindings, seen=frozenset()):
    """True only when `node` is a static literal dict whose keys are statically
    known strings and none sets a non-empty `includes`."""
    if isinstance(node, ast.Name):
        return (node.id in safe_bindings and node.id not in seen and
                _is_safe_starlark_kwargs_dict(
                    safe_bindings[node.id], safe_bindings, str_bindings, seen | {node.id}))
    if not isinstance(node, ast.Dict):
        return False
    for k, v in zip(node.keys, node.values):
        if k is None:
            if not _is_safe_starlark_kwargs_dict(v, safe_bindings, str_bindings, seen):
                return False
        else:
            key_str = _eval_starlark_str(k, str_bindings)
            if key_str is None or (key_str == "includes" and not _is_empty_starlark_includes(v, safe_bindings)):
                return False
    return True


def _extract_starlark_header_candidates(value):
    """Yields header-path candidates embedded in a Starlark string."""
    for tok in STARLARK_PATH_TOKEN_RE.findall(value.replace("\\", "/")):
        yield tok
        if (m := STARLARK_COPT_JOINED_RE.match(tok)):
            yield m.group(1)
        if ":" in tok:
            pkg, name = tok.rsplit(":", 1)
            if "." in name or "/" in name:
                yield f"{pkg}/{name}"


def _cc_binary_names(tree):
    """Names bound to `cc_binary` in a BUILD file (`cc_binary` or loaded alias)."""
    names = {"cc_binary"}
    for stmt in tree.body:
        call = stmt.value if isinstance(stmt, ast.Expr) and isinstance(stmt.value, ast.Call) else None
        if (call and isinstance(call.func, ast.Name) and call.func.id == "load"
                and call.args and isinstance(call.args[0], ast.Constant)
                and call.args[0].value in _CC_BINARY_LOAD_FILES):
            names.update(kw.arg for kw in call.keywords
                         if kw.arg and isinstance(kw.value, ast.Constant) and kw.value.value == "cc_binary")
    return names


def verify_cli_envelope_files(cli_paths, cpp_files, starlark_trees):
    """Fail-closed BUILD AST proof for `--cli-allowlist` paths: each entry must
    be a tracked `.cc`/`.cpp` file in a `cc_binary`'s `srcs` and NO other rule."""
    if not cli_paths:
        return frozenset(), []
    cpp_set = set(cpp_files)
    build_trees = [
        (bpath, posixpath.dirname(bpath), tree,
         _collect_starlark_bindings(tree), _cc_binary_names(tree))
        for bpath, tree in starlark_trees
        if posixpath.basename(bpath) in ("BUILD", "BUILD.bazel")
    ]
    build_pkgs = {pkg for _, pkg, _, _, _ in build_trees}

    verified, errors = set(), []
    for path in sorted(cli_paths):
        if not path.endswith(_CLI_ENVELOPE_SOURCE_SUFFIXES):
            errors.append(f"{path}: --cli-allowlist only allows .cc/.cpp sources "
                          "(headers and non-C++ files are never exempted)")
            continue
        if path not in cpp_set:
            errors.append(f"{path}: --cli-allowlist path is not a tracked non-symlink "
                          "scanned C++ source (fail closed)")
            continue
        cur, owner_pkg = posixpath.dirname(path), None
        while cur not in build_pkgs and cur:
            cur = posixpath.dirname(cur)
        owner_pkg = cur if cur in build_pkgs else None
        if owner_pkg is None:
            errors.append(f"{path}: --cli-allowlist source has no owning BUILD file (fail closed)")
            continue

        in_cc_binary, blocked = False, None
        for bpath, pkg, tree, bindings, cc_bin_names in build_trees:
            for node in ast.walk(tree):
                if not isinstance(node, ast.Call) or (
                        isinstance(node.func, ast.Name) and node.func.id in ("load", "package")):
                    continue
                is_cc_bin = isinstance(node.func, ast.Name) and node.func.id in cc_bin_names
                rule_name = _build_ast_eval.call_rule_name(node) or "<expr>"
                for kw in node.keywords:
                    if kw.arg is None:
                        if pkg == owner_pkg:
                            blocked = (f"{bpath}: dynamic **kwargs on `{rule_name}` "
                                       "prevents static verification (fail closed)")
                            break
                    elif kw.arg in ("srcs", "hdrs", "textual_hdrs"):
                        items = _eval_starlark_str_seq(kw.value, bindings)
                        if items is None:
                            if pkg == owner_pkg:
                                blocked = (f"{bpath}: non-constant `{kw.arg}` on `{rule_name}` "
                                           "prevents static verification (fail closed)")
                                break
                        elif path in {_resolve_build_label(pkg, r) for r in items}:
                            if is_cc_bin and kw.arg == "srcs":
                                in_cc_binary = True
                            else:
                                blocked = (f"{bpath}: referenced by `{rule_name}` (`{kw.arg}`); "
                                           "--cli-allowlist only allows standalone `cc_binary` srcs")
                                break
                if not blocked:
                    for arg in node.args:
                        items = _eval_starlark_str_seq(arg, bindings)
                        if items and path in {_resolve_build_label(pkg, r) for r in items}:
                            blocked = (f"{bpath}: referenced by `{rule_name}`; "
                                       "--cli-allowlist only allows standalone `cc_binary` srcs")
                            break
                if blocked:
                    break
            if blocked:
                break
        if blocked:
            errors.append(f"{path}: {blocked}")
        elif not in_cc_binary:
            errors.append(f"{path}: not listed in any `cc_binary` `srcs` in its owning BUILD file (fail closed)")
        else:
            verified.add(path)
    return frozenset(verified), errors


def scan_frc_library_only_nodes(path, tree):
    """Enforces that `frc/` stays library-only: BUILD files under `frc/` may
    never declare non-testonly talOS node rules."""
    if not path.startswith("frc/") or posixpath.basename(path) not in STARLARK_BASENAMES:
        return []
    node_names = set(NODE_GENERATORS)
    for node in ast.walk(tree):
        if isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and node.func.id == "load":
            node_names.update(kw.arg for kw in node.keywords
                              if kw.arg and isinstance(kw.value, ast.Constant)
                              and kw.value.value in NODE_GENERATORS)
    for stmt in getattr(tree, "body", ()):
        if (isinstance(stmt, ast.Assign) and len(stmt.targets) == 1
                and isinstance(stmt.targets[0], ast.Name)
                and isinstance(stmt.value, ast.Name) and stmt.value.id in node_names):
            node_names.add(stmt.targets[0].id)

    return [
        SourceViolation(
            path, node.lineno, "frc-production-node",
            f"declares non-testonly `{callee}` under `frc/` (`frc/` provides "
            "reusable libraries only; production robot nodes belong in robot repositories)")
        for node in ast.walk(tree)
        if isinstance(node, ast.Call)
        and (callee := _build_ast_eval.call_rule_name(node)) in node_names
        and not any(kw.arg == "testonly" and isinstance(kw.value, ast.Constant) and kw.value.value is True
                    for kw in node.keywords)
    ]
