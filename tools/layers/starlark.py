"""Starlark AST constant evaluation, mutation/alias tracking, and BUILD helpers.

Provides fail-closed single-assignment binding collection, container/kwargs
mutation tracking, constant string/sequence evaluation (`+`, `%`, `.format`,
`.join`), Bazel `glob` regex compilation, and BUILD file-label resolution.
"""

import ast
import posixpath
import re

if __package__ and "." in __package__:
    from .. import build_ast_eval as _build_ast_eval
    from .policy import NODE_GENERATORS, STARLARK_BASENAMES, SourceViolation
else:
    import build_ast_eval as _build_ast_eval
    from layers.policy import NODE_GENERATORS, STARLARK_BASENAMES, SourceViolation


STARLARK_COPT_JOINED_RE = re.compile(r"^--?(?:include|imacros)=?(.+)$")
STARLARK_PATH_TOKEN_RE = re.compile(r"[^\s\"'<>(),;=]+")


def _glob_to_regex(pattern):
    """Compiles a Bazel glob pattern (`*`, `**`, `?`) to a regex."""
    parts = ["^"]
    i = 0
    n = len(pattern)
    while i < n:
        if pattern[i:i + 3] == "**/":
            parts.append("(?:.*/)?")
            i += 3
        elif pattern[i:i + 2] == "**":
            parts.append(".*")
            i += 2
        elif pattern[i] == "*":
            parts.append("[^/]*")
            i += 1
        elif pattern[i] == "?":
            parts.append("[^/]")
            i += 1
        else:
            parts.append(re.escape(pattern[i]))
            i += 1
    parts.append("$")
    return re.compile("".join(parts))


_resolve_build_label = _build_ast_eval.normalize_src_path


# Starlark methods that cannot mutate their receiver container. Any other
# attribute/method access (including `append`, `extend`, `insert`, `pop`,
# `popitem`, `remove`, `clear`, `update`, `setdefault`, or an unknown method)
# marks the receiver variable as mutated (fail closed).
_STARLARK_READONLY_METHODS = frozenset({
    "get",
    "keys",
    "values",
    "items",
    "copy",
    "index",
    "count",
    "elems",
    # Immutable string methods.
    "capitalize",
    "codepoints",
    "endswith",
    "find",
    "format",
    "isalnum",
    "isalpha",
    "isdigit",
    "islower",
    "isspace",
    "istitle",
    "isupper",
    "join",
    "lower",
    "lstrip",
    "partition",
    "removeprefix",
    "removesuffix",
    "replace",
    "rfind",
    "rpartition",
    "rsplit",
    "rstrip",
    "split",
    "splitlines",
    "startswith",
    "strip",
    "title",
    "upper",
})
# Methods safe on a `.bzl` macro's `**kwargs` pass-through parameter: read-only
# methods plus `pop` (which only removes a key and can never add `includes`).
_STARLARK_KWARG_PASSTHROUGH_METHODS = _STARLARK_READONLY_METHODS | frozenset({
    "pop",
})
# Built-in functions that do not mutate list/dict arguments passed to them
# (`getattr` is intentionally excluded: `getattr(obj, "append")` returns a
# mutating bound method).
_STARLARK_READONLY_BUILTINS = frozenset({
    "all",
    "any",
    "bool",
    "dict",
    "dir",
    "enumerate",
    "hasattr",
    "hash",
    "len",
    "list",
    "max",
    "min",
    "repr",
    "reversed",
    "set",
    "sorted",
    "str",
    "tuple",
    "type",
    "zip",
})
# Standard Bazel rules that cannot mutate Starlark list/dict containers passed
# to them via keyword or `**kwargs` arguments (when unshadowed or loaded from
# a standard Bazel ruleset).
_STARLARK_NON_MUTATING_RULES = frozenset({
    "alias",
    "cc_binary",
    "cc_import",
    "cc_library",
    "cc_proto_library",
    "cc_shared_library",
    "cc_test",
    "config_setting",
    "exports_files",
    "filegroup",
    "genrule",
    "glob",
    "package",
    "package_group",
    "platform",
    "py_binary",
    "py_library",
    "py_runtime",
    "py_test",
    "select",
    "sh_binary",
    "sh_library",
    "sh_test",
    "test_suite",
})
_STANDARD_BAZEL_RULE_LOAD_PREFIXES = (
    "@rules_cc//",
    "@rules_python//",
    "@rules_shell//",
    "@bazel_tools//",
)


def _container_root_names(node, skip_popped=False):
    """Yields every variable name referenced by `node` (fail closed).

    When `skip_popped=True`, omits the receiver of `.pop(...)` because the
    returned value has been detached from that container (arguments to `.pop`
    such as its default value are still traversed, and shallow copies such as
    `list(...)`, `dict(...)`, and `.copy()` still alias nested elements and
    are never skipped).
    """
    if isinstance(node, ast.Name):
        yield node.id
        return
    if (skip_popped and isinstance(node, ast.Call) and
            isinstance(node.func, ast.Attribute) and node.func.attr == "pop"):
        for a in node.args:
            yield from _container_root_names(a, skip_popped=skip_popped)
        for kw in node.keywords:
            yield from _container_root_names(kw.value, skip_popped=skip_popped)
        return
    for child in ast.iter_child_nodes(node):
        yield from _container_root_names(child, skip_popped=skip_popped)


def _iter_assigned_names(target):
    if isinstance(target, ast.Name):
        yield target.id
    elif isinstance(target, (ast.Tuple, ast.List)):
        for elt in target.elts:
            yield from _iter_assigned_names(elt)
    elif isinstance(target, ast.Starred):
        yield from _iter_assigned_names(target.value)


def _collect_shadowed_names(tree):
    """Returns `(shadowed_builtins, shadowed_rules)` for names bound or loaded
    from non-standard modules anywhere in `tree`."""
    assigned_or_param = set()
    shadowed_builtins = set()
    shadowed_rules = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Assign):
            for target in node.targets:
                assigned_or_param.update(_iter_assigned_names(target))
        elif isinstance(node, (ast.AugAssign, ast.AnnAssign, ast.NamedExpr,
                               ast.For, ast.comprehension)):
            assigned_or_param.update(_iter_assigned_names(node.target))
        elif isinstance(node, ast.FunctionDef):
            assigned_or_param.add(node.name)
            for arg in (list(node.args.posonlyargs) + list(node.args.args) +
                        list(node.args.kwonlyargs)):
                assigned_or_param.add(arg.arg)
            if node.args.vararg:
                assigned_or_param.add(node.args.vararg.arg)
            if node.args.kwarg:
                assigned_or_param.add(node.args.kwarg.arg)
        elif isinstance(node, ast.Lambda):
            for arg in (list(node.args.posonlyargs) + list(node.args.args) +
                        list(node.args.kwonlyargs)):
                assigned_or_param.add(arg.arg)
            if node.args.vararg:
                assigned_or_param.add(node.args.vararg.arg)
            if node.args.kwarg:
                assigned_or_param.add(node.args.kwarg.arg)
        elif (isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and
              node.func.id == "load"):
            mod = (node.args[0].value
                   if (node.args and isinstance(node.args[0], ast.Constant) and
                       isinstance(node.args[0].value, str))
                   else None)
            is_std_rule_mod = (
                mod is not None and
                mod.startswith(_STANDARD_BAZEL_RULE_LOAD_PREFIXES))
            for a in node.args[1:]:
                if isinstance(a, ast.Constant) and isinstance(a.value, str):
                    shadowed_builtins.add(a.value)
                    if not (is_std_rule_mod and
                            a.value in _STARLARK_NON_MUTATING_RULES):
                        shadowed_rules.add(a.value)
            for kw in node.keywords:
                if kw.arg:
                    shadowed_builtins.add(kw.arg)
                    orig = (kw.value.value
                            if (isinstance(kw.value, ast.Constant) and
                                isinstance(kw.value.value, str))
                            else None)
                    if not (is_std_rule_mod and
                            orig in _STARLARK_NON_MUTATING_RULES and
                            kw.arg in _STARLARK_NON_MUTATING_RULES):
                        shadowed_rules.add(kw.arg)
    shadowed_builtins |= assigned_or_param
    shadowed_rules |= assigned_or_param
    return frozenset(shadowed_builtins), frozenset(shadowed_rules)


def _is_ro_builtin_call(node, shadowed_builtins):
    if not (isinstance(node.func, ast.Name) and
            node.func.id in _STARLARK_READONLY_BUILTINS and
            node.func.id not in shadowed_builtins):
        return False
    # `sorted`/`max`/`min` can invoke a caller-supplied `key` callback that
    # mutates container elements in place.
    if (node.func.id in ("sorted", "max", "min") and
            any(kw.arg in ("key", None) for kw in node.keywords)):
        return False
    return True


def _is_non_mutating_bazel_rule_call(node, shadowed_builtins, shadowed_rules):
    if (isinstance(node.func, ast.Attribute) and
            isinstance(node.func.value, ast.Name) and
            node.func.value.id == "native" and
            "native" not in shadowed_builtins):
        return True
    if (isinstance(node.func, ast.Name) and
            node.func.id in _STARLARK_NON_MUTATING_RULES and
            node.func.id not in shadowed_rules):
        return True
    return False


def _record_target_mutations(target, assign_counts, mutated,
                             count_simple_name=False):
    if isinstance(target, ast.Name):
        if count_simple_name:
            assign_counts[target.id] = assign_counts.get(target.id, 0) + 1
        else:
            mutated.add(target.id)
    elif isinstance(target, (ast.Subscript, ast.Attribute)):
        mutated.update(_container_root_names(target.value))
    elif isinstance(target, (ast.Tuple, ast.List)):
        for elt in target.elts:
            _record_target_mutations(elt, assign_counts, mutated,
                                     count_simple_name=False)
    elif isinstance(target, ast.Starred):
        _record_target_mutations(target.value, assign_counts, mutated,
                                 count_simple_name=False)


def _propagate_aliases(mutated, alias_refs):
    changed = True
    while changed:
        changed = False
        for name in list(mutated):
            for ref in alias_refs.get(name, ()):
                if ref not in mutated:
                    mutated.add(ref)
                    changed = True


def _collect_starlark_bindings(tree, *, container_safe=False,
                               shadowed_names=None):
    """Returns single-assigned, unmutated top-level Starlark bindings.

    Any variable reassigned more than once, targeted by `AugAssign`,
    subscript/attribute assignment, loop/parameter binding, or a non-read-only
    method/attribute access (including through aliases when
    `container_safe=True`) is excluded (fail closed). With
    `container_safe=True`, variables passed to any call (including via
    `Call.func`, positional args, or keyword/splat args — exempting only
    `includes = ...` and `**var` on known non-mutating native/standard Bazel
    rules) are also excluded so helper calls cannot mutate containers in place.
    """
    if shadowed_names is None:
        shadowed_builtins, shadowed_rules = _collect_shadowed_names(tree)
    else:
        shadowed_builtins, shadowed_rules = shadowed_names

    top_level = {}
    for stmt in tree.body:
        if (isinstance(stmt, ast.Assign) and len(stmt.targets) == 1 and
                isinstance(stmt.targets[0], ast.Name)):
            top_level[stmt.targets[0].id] = stmt.value

    assign_counts = {}
    mutated = set()
    def_names = set()
    alias_refs = {}

    for node in ast.walk(tree):
        if isinstance(node, ast.Assign):
            simple = len(node.targets) == 1
            for target in node.targets:
                _record_target_mutations(target, assign_counts, mutated,
                                         count_simple_name=simple)
                for name in _iter_assigned_names(target):
                    alias_refs.setdefault(name, set()).update(
                        _container_root_names(node.value, skip_popped=True))
        elif isinstance(node, ast.AugAssign):
            _record_target_mutations(node.target, assign_counts, mutated,
                                     count_simple_name=False)
        elif isinstance(node, ast.AnnAssign):
            _record_target_mutations(node.target, assign_counts, mutated,
                                     count_simple_name=False)
            if node.value is not None:
                for name in _iter_assigned_names(node.target):
                    alias_refs.setdefault(name, set()).update(
                        _container_root_names(node.value, skip_popped=True))
        elif isinstance(node, ast.NamedExpr):
            _record_target_mutations(node.target, assign_counts, mutated,
                                     count_simple_name=False)
            for name in _iter_assigned_names(node.target):
                alias_refs.setdefault(name, set()).update(
                    _container_root_names(node.value, skip_popped=True))
        elif isinstance(node, ast.Delete):
            for target in node.targets:
                _record_target_mutations(target, assign_counts, mutated,
                                         count_simple_name=False)
        elif isinstance(node, (ast.For, ast.comprehension)):
            _record_target_mutations(node.target, assign_counts, mutated,
                                     count_simple_name=False)
            for name in _iter_assigned_names(node.target):
                alias_refs.setdefault(name, set()).update(
                    _container_root_names(node.iter, skip_popped=True))
        elif isinstance(node, ast.FunctionDef):
            def_names.add(node.name)
            alias_refs.setdefault(node.name, set()).update(
                _container_root_names(node, skip_popped=True))
            for arg in (list(node.args.posonlyargs) + list(node.args.args) +
                        list(node.args.kwonlyargs)):
                mutated.add(arg.arg)
            if node.args.vararg:
                mutated.add(node.args.vararg.arg)
            if node.args.kwarg:
                mutated.add(node.args.kwarg.arg)
        elif isinstance(node, ast.Lambda):
            for arg in (list(node.args.posonlyargs) + list(node.args.args) +
                        list(node.args.kwonlyargs)):
                mutated.add(arg.arg)
            if node.args.vararg:
                mutated.add(node.args.vararg.arg)
            if node.args.kwarg:
                mutated.add(node.args.kwarg.arg)
        elif isinstance(node, ast.Attribute):
            if node.attr not in _STARLARK_READONLY_METHODS:
                mutated.update(_container_root_names(node.value))
        elif isinstance(node, ast.Call):
            if isinstance(node.func, ast.Name) and node.func.id == "load":
                for a in node.args[1:]:
                    if isinstance(a, ast.Constant) and isinstance(a.value, str):
                        mutated.add(a.value)
                for kw in node.keywords:
                    if kw.arg:
                        mutated.add(kw.arg)
                continue
            if container_safe:
                is_ro_builtin = _is_ro_builtin_call(node, shadowed_builtins)
                is_ro_method = (
                    isinstance(node.func, ast.Attribute) and
                    node.func.attr in _STARLARK_READONLY_METHODS)
                is_non_mutating_rule = _is_non_mutating_bazel_rule_call(
                    node, shadowed_builtins, shadowed_rules)
                if not is_ro_builtin:
                    if not is_ro_method:
                        mutated.update(
                            _container_root_names(node.func, skip_popped=True))
                    for a in node.args:
                        mutated.update(
                            _container_root_names(a, skip_popped=True))
                    for kw in node.keywords:
                        if not (is_non_mutating_rule and
                                kw.arg in ("includes", None)):
                            mutated.update(
                                _container_root_names(
                                    kw.value, skip_popped=True))

    for name, count in assign_counts.items():
        if count > 1:
            mutated.add(name)

    if container_safe:
        _propagate_aliases(mutated, alias_refs)
    return {k: v for k, v in top_level.items()
            if k not in mutated and k not in def_names}


def _function_mutates_kwarg(func_node, kw_name, shadowed_builtins=frozenset(),
                            shadowed_rules=frozenset()):
    """True when `func_node`'s `**kw_name` parameter may be mutated, rebound,
    or forwarded to a non-builtin helper alongside another `**kw_name` call
    (or inside a loop/nested function) (fail closed)."""
    mutated = set()
    alias_refs = {}
    total_kw_splats = 0
    non_builtin_kw_splats = 0
    non_builtin_kw_splat_in_loop_or_nested = False

    def walk(node, in_loop_or_nested):
        nonlocal total_kw_splats, non_builtin_kw_splats
        nonlocal non_builtin_kw_splat_in_loop_or_nested
        if isinstance(node, ast.Assign):
            for target in node.targets:
                if isinstance(target, ast.Name):
                    if target.id == kw_name:
                        mutated.add(kw_name)
                else:
                    _record_target_mutations(target, {}, mutated,
                                             count_simple_name=False)
                for name in _iter_assigned_names(target):
                    alias_refs.setdefault(name, set()).update(
                        _container_root_names(node.value, skip_popped=True))
        elif isinstance(node, ast.AugAssign):
            _record_target_mutations(node.target, {}, mutated,
                                     count_simple_name=False)
        elif isinstance(node, ast.AnnAssign):
            _record_target_mutations(node.target, {}, mutated,
                                     count_simple_name=False)
            if node.value is not None:
                for name in _iter_assigned_names(node.target):
                    alias_refs.setdefault(name, set()).update(
                        _container_root_names(node.value, skip_popped=True))
        elif isinstance(node, ast.NamedExpr):
            _record_target_mutations(node.target, {}, mutated,
                                     count_simple_name=False)
            for name in _iter_assigned_names(node.target):
                alias_refs.setdefault(name, set()).update(
                    _container_root_names(node.value, skip_popped=True))
        elif isinstance(node, ast.Delete):
            for target in node.targets:
                _record_target_mutations(target, {}, mutated,
                                         count_simple_name=False)
        elif isinstance(node, (ast.For, ast.comprehension)):
            _record_target_mutations(node.target, {}, mutated,
                                     count_simple_name=False)
            for name in _iter_assigned_names(node.target):
                alias_refs.setdefault(name, set()).update(
                    _container_root_names(node.iter, skip_popped=True))
        elif isinstance(node, ast.FunctionDef):
            alias_refs.setdefault(node.name, set()).update(
                _container_root_names(node, skip_popped=True))
        elif isinstance(node, ast.Attribute):
            if node.attr not in _STARLARK_KWARG_PASSTHROUGH_METHODS:
                mutated.update(_container_root_names(node.value,
                                                     skip_popped=True))
        elif isinstance(node, ast.Call):
            is_ro_builtin = _is_ro_builtin_call(node, shadowed_builtins)
            is_safe_method = (
                isinstance(node.func, ast.Attribute) and
                node.func.attr in _STARLARK_KWARG_PASSTHROUGH_METHODS)
            is_non_mutating_rule = _is_non_mutating_bazel_rule_call(
                node, shadowed_builtins, shadowed_rules)
            if not is_ro_builtin:
                if not is_safe_method:
                    mutated.update(
                        _container_root_names(node.func, skip_popped=True))
                for a in node.args:
                    mutated.update(_container_root_names(a, skip_popped=True))
                for kw in node.keywords:
                    if (kw.arg is None and isinstance(kw.value, ast.Name) and
                            kw.value.id == kw_name):
                        total_kw_splats += 1
                        if not is_non_mutating_rule:
                            non_builtin_kw_splats += 1
                            if in_loop_or_nested:
                                non_builtin_kw_splat_in_loop_or_nested = True
                    else:
                        mutated.update(
                            _container_root_names(kw.value, skip_popped=True))

        child_in_loop_or_nested = in_loop_or_nested or isinstance(
            node, (ast.For, ast.While, ast.comprehension,
                   ast.Lambda, ast.FunctionDef))
        for child in ast.iter_child_nodes(node):
            walk(child, child_in_loop_or_nested)

    for stmt in func_node.body:
        walk(stmt, False)

    if non_builtin_kw_splat_in_loop_or_nested:
        mutated.add(kw_name)
    if non_builtin_kw_splats > 0 and total_kw_splats > 1:
        mutated.add(kw_name)

    _propagate_aliases(mutated, alias_refs)
    return kw_name in mutated


def _is_safe_starlark_kwargs_dict(node, safe_bindings, str_bindings,
                                  seen=frozenset()):
    """True only when `node` resolves to a literal Starlark dict whose keys
    are all statically known strings (or recursively safe unpacked dicts)
    and none sets a non-empty `includes`."""
    if isinstance(node, ast.Name):
        if node.id in safe_bindings and node.id not in seen:
            return _is_safe_starlark_kwargs_dict(
                safe_bindings[node.id], safe_bindings, str_bindings,
                seen | {node.id})
        return False
    if not isinstance(node, ast.Dict):
        return False
    for k, v in zip(node.keys, node.values):
        if k is None:
            if not _is_safe_starlark_kwargs_dict(
                    v, safe_bindings, str_bindings, seen):
                return False
            continue
        key_str = _eval_starlark_str(k, str_bindings)
        if key_str is None:
            return False
        if (key_str == "includes" and
                not _is_empty_starlark_includes(v, safe_bindings)):
            return False
    return True


def _eval_starlark_str_seq(node, bindings, seen=frozenset()):
    """Evaluates a Starlark list/tuple of constant strings (including variable
    references and `+` list/tuple concatenations)."""
    if isinstance(node, ast.Name) and node.id in bindings and node.id not in seen:
        return _eval_starlark_str_seq(
            bindings[node.id], bindings, seen | {node.id})
    if isinstance(node, (ast.List, ast.Tuple)):
        parts = []
        for elt in node.elts:
            val = _eval_starlark_str(elt, bindings, seen)
            if val is None:
                return None
            parts.append(val)
        return parts
    if isinstance(node, ast.BinOp) and isinstance(node.op, ast.Add):
        left = _eval_starlark_str_seq(node.left, bindings, seen)
        right = _eval_starlark_str_seq(node.right, bindings, seen)
        if left is not None and right is not None:
            return left + right
    return None


def _eval_starlark_str(node, bindings, seen=frozenset()):
    """Evaluates a Starlark string constant, constant `+` concat, `%` format,
    `.format(...)`, or `.join(...)`."""
    if isinstance(node, ast.Constant) and isinstance(node.value, str):
        return node.value
    if isinstance(node, ast.Name) and node.id in bindings:
        if node.id not in seen:
            return _eval_starlark_str(bindings[node.id], bindings,
                                      seen | {node.id})
        return None
    if isinstance(node, ast.BinOp) and isinstance(node.op, ast.Add):
        left = _eval_starlark_str(node.left, bindings, seen)
        right = _eval_starlark_str(node.right, bindings, seen)
        if left is not None and right is not None:
            return left + right
        return None
    if isinstance(node, ast.BinOp) and isinstance(node.op, ast.Mod):
        fmt = _eval_starlark_str(node.left, bindings, seen)
        if fmt is None:
            return None
        rhs = node.right
        if isinstance(rhs, ast.Name) and rhs.id in bindings and rhs.id not in seen:
            rhs = bindings[rhs.id]
            seen = seen | {node.right.id}
        if isinstance(rhs, ast.Tuple):
            items = [_eval_starlark_str(e, bindings, seen) for e in rhs.elts]
            if any(v is None for v in items):
                return None
            arg = tuple(items)
        elif isinstance(rhs, ast.Dict):
            arg = {}
            for k, v in zip(rhs.keys, rhs.values):
                if k is None:
                    return None
                ks = _eval_starlark_str(k, bindings, seen)
                vs = _eval_starlark_str(v, bindings, seen)
                if ks is None or vs is None:
                    return None
                arg[ks] = vs
        else:
            arg = _eval_starlark_str(rhs, bindings, seen)
            if arg is None:
                return None
        try:
            return fmt % arg
        except (TypeError, ValueError, KeyError):
            return None
    if (isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute) and
            node.func.attr == "format"):
        fmt = _eval_starlark_str(node.func.value, bindings, seen)
        if fmt is None:
            return None
        pos = []
        for a in node.args:
            val = _eval_starlark_str(a, bindings, seen)
            if val is None:
                return None
            pos.append(val)
        kw = {}
        for k in node.keywords:
            if k.arg is None:
                return None
            val = _eval_starlark_str(k.value, bindings, seen)
            if val is None:
                return None
            kw[k.arg] = val
        try:
            return fmt.format(*pos, **kw)
        except (ValueError, KeyError, IndexError):
            return None
    if (isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute) and
            node.func.attr == "join" and len(node.args) == 1 and
            not node.keywords):
        sep = _eval_starlark_str(node.func.value, bindings, seen)
        if sep is None:
            return None
        parts = _eval_starlark_str_seq(node.args[0], bindings, seen)
        if parts is None:
            return None
        return sep.join(parts)
    return None


def _extract_starlark_header_candidates(value):
    """Yields header-path candidates embedded in a Starlark string."""
    s_slash = value.replace("\\", "/")
    for tok in STARLARK_PATH_TOKEN_RE.findall(s_slash):
        yield tok
        m = STARLARK_COPT_JOINED_RE.match(tok)
        if m:
            yield m.group(1)
        if ":" in tok:
            pkg, name = tok.rsplit(":", 1)
            if "." in name or "/" in name:
                yield f"{pkg}/{name}"


def _is_empty_starlark_includes(node, bindings, seen=frozenset()):
    """True only when a Starlark `includes` value is provably empty (`[]`, `()`,
    or `None`, directly or via top-level bindings)."""
    if isinstance(node, ast.Constant) and node.value is None:
        return True
    if isinstance(node, (ast.List, ast.Tuple)):
        return len(node.elts) == 0
    if (isinstance(node, ast.Name) and node.id in bindings and
            node.id not in seen):
        return _is_empty_starlark_includes(
            bindings[node.id], bindings, seen | {node.id})
    return False


_CC_BINARY_LOAD_FILES = frozenset({
    "@rules_cc//cc:cc_binary.bzl",
    "@rules_cc//cc:defs.bzl",
})
_CLI_ENVELOPE_SOURCE_SUFFIXES = (".cc", ".cpp")


def _cc_binary_names(tree):
    """Names bound to `cc_binary` in a BUILD file (`cc_binary` or loaded alias)."""
    names = {"cc_binary"}
    for stmt in tree.body:
        if (not isinstance(stmt, ast.Expr) or
                not isinstance(stmt.value, ast.Call) or
                not isinstance(stmt.value.func, ast.Name) or
                stmt.value.func.id != "load" or not stmt.value.args):
            continue
        mod = stmt.value.args[0]
        if not (isinstance(mod, ast.Constant) and
                mod.value in _CC_BINARY_LOAD_FILES):
            continue
        for arg in stmt.value.args[1:]:
            if isinstance(arg, ast.Constant) and arg.value == "cc_binary":
                names.add("cc_binary")
        for kw in stmt.value.keywords:
            if (kw.arg and isinstance(kw.value, ast.Constant) and
                    kw.value == "cc_binary"):
                names.add(kw.arg)
    return names


def verify_cli_envelope_files(cli_paths, cpp_files, starlark_trees):
    """Fail-closed BUILD AST proof for `--cli-allowlist` paths.

    Each entry must be a tracked `.cc`/`.cpp` file inside `cpp_files` that
    appears in a `cc_binary`'s `srcs` and in NO other rule (no `talos_cc_node`,
    `cc_library`, `exports_files`, custom macro, or `hdrs`/`textual_hdrs` in
    any BUILD file). Returns `(verified_set, error_messages)`.
    """
    if not cli_paths:
        return frozenset(), []
    cpp_set = set(cpp_files)
    build_trees = []
    build_pkgs = set()
    for bpath, tree in starlark_trees:
        base = posixpath.basename(bpath)
        if base in ("BUILD", "BUILD.bazel"):
            pkg = posixpath.dirname(bpath)
            build_pkgs.add(pkg)
            build_trees.append((bpath, pkg, tree,
                                _collect_starlark_bindings(tree),
                                _cc_binary_names(tree)))

    verified = set()
    errors = []
    for path in sorted(cli_paths):
        if not path.endswith(_CLI_ENVELOPE_SOURCE_SUFFIXES):
            errors.append(
                f"{path}: --cli-allowlist only allows .cc/.cpp sources "
                f"(headers and non-C++ files are never exempted)")
            continue
        if path not in cpp_set:
            errors.append(
                f"{path}: --cli-allowlist path is not a tracked non-symlink "
                f"scanned C++ source (fail closed)")
            continue
        # Owning package: nearest ancestor with a BUILD file.
        cur = posixpath.dirname(path)
        owner_pkg = None
        while True:
            if cur in build_pkgs:
                owner_pkg = cur
                break
            if not cur:
                break
            cur = posixpath.dirname(cur)
        if owner_pkg is None:
            errors.append(
                f"{path}: --cli-allowlist source has no owning BUILD file "
                f"(fail closed)")
            continue

        in_cc_binary = False
        blocked_reason = None
        for bpath, pkg, tree, bindings, cc_bin_names in build_trees:
            for node in ast.walk(tree):
                if not isinstance(node, ast.Call):
                    continue
                if (isinstance(node.func, ast.Name) and
                        node.func.id in ("load", "package")):
                    continue
                is_cc_bin = (isinstance(node.func, ast.Name) and
                             node.func.id in cc_bin_names)
                rule_name = (node.func.id if isinstance(node.func, ast.Name)
                             else "<expr>")
                for kw in node.keywords:
                    if kw.arg is None:
                        if pkg == owner_pkg:
                            blocked_reason = (
                                f"{bpath}: dynamic **kwargs on `{rule_name}` "
                                f"prevents static verification (fail closed)")
                            break
                        continue
                    if kw.arg not in ("srcs", "hdrs", "textual_hdrs"):
                        continue
                    items = _eval_starlark_str_seq(kw.value, bindings)
                    if items is None:
                        if pkg == owner_pkg:
                            blocked_reason = (
                                f"{bpath}: non-constant `{kw.arg}` on "
                                f"`{rule_name}` prevents static verification "
                                f"(fail closed)")
                            break
                        continue
                    resolved = {
                        r for raw in items
                        if (r := _resolve_build_label(pkg, raw)) is not None
                    }
                    if path not in resolved:
                        continue
                    if is_cc_bin and kw.arg == "srcs":
                        in_cc_binary = True
                    else:
                        blocked_reason = (
                            f"{bpath}: referenced by `{rule_name}` "
                            f"(`{kw.arg}`); --cli-allowlist only allows "
                            f"standalone `cc_binary` srcs")
                        break
                if blocked_reason:
                    break
                # Also reject positional args (e.g. exports_files(["monitor.cc"])).
                for arg in node.args:
                    items = _eval_starlark_str_seq(arg, bindings)
                    if items is None:
                        continue
                    resolved = {
                        r for raw in items
                        if (r := _resolve_build_label(pkg, raw)) is not None
                    }
                    if path in resolved:
                        blocked_reason = (
                            f"{bpath}: referenced by `{rule_name}`; "
                            f"--cli-allowlist only allows standalone "
                            f"`cc_binary` srcs")
                        break
                if blocked_reason:
                    break
            if blocked_reason:
                break

        if blocked_reason:
            errors.append(f"{path}: {blocked_reason}")
        elif not in_cc_binary:
            errors.append(
                f"{path}: not listed in any `cc_binary` `srcs` in its owning "
                f"BUILD file (fail closed)")
        else:
            verified.add(path)
    return frozenset(verified), errors


def scan_frc_library_only_nodes(path, tree):
    """Enforces that `frc/` stays library-only: BUILD files under `frc/` may
    never declare non-testonly talOS node rules (`talos_cc_node`,
    `talos_py_node`, `talos_cc_shared_node`). Production robot nodes belong in
    each robot repository; `testonly = True` fixture nodes stay allowed for
    in-repo integration tests."""
    if not path.startswith("frc/") or posixpath.basename(path) not in STARLARK_BASENAMES:
        return []
    node_names = set(NODE_GENERATORS)
    for node in ast.walk(tree):
        if isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and node.func.id == "load":
            for kw in node.keywords:
                if (kw.arg and isinstance(kw.value, ast.Constant)
                        and kw.value.value in NODE_GENERATORS):
                    node_names.add(kw.arg)
    # Track simple aliases (`n = talos_cc_node`).
    for stmt in getattr(tree, "body", ()):
        if (isinstance(stmt, ast.Assign) and len(stmt.targets) == 1
                and isinstance(stmt.targets[0], ast.Name)
                and isinstance(stmt.value, ast.Name)
                and stmt.value.id in node_names):
            node_names.add(stmt.targets[0].id)

    violations = []
    for node in ast.walk(tree):
        if not isinstance(node, ast.Call):
            continue
        callee_name = None
        if isinstance(node.func, ast.Name):
            callee_name = node.func.id
        elif isinstance(node.func, ast.Attribute):
            callee_name = node.func.attr
        if callee_name not in node_names:
            continue
        is_testonly = any(
            kw.arg == "testonly"
            and isinstance(kw.value, ast.Constant)
            and kw.value.value is True
            for kw in node.keywords)
        if not is_testonly:
            violations.append(SourceViolation(
                path, node.lineno, "frc-production-node",
                f"declares non-testonly `{callee_name}` under `frc/` "
                f"(`frc/` provides reusable libraries only; production robot "
                f"nodes belong in robot repositories)"))
    return violations
