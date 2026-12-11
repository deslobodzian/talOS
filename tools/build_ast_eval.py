"""Shared stdlib-only Starlark BUILD AST evaluator, walker, and label normalizer.

Provides:
- Unified main-repository Bazel label/source-path normalizers
  (`normalize_dep_label`, `normalize_src_path`, `strip_main_repo_prefix`).
- Unified Bazel glob compilation/matching (`glob_to_regex`, `glob_match`),
  BUILD parsing (`parse_build_file`, `call_rule_name`), top-level rule &
  comprehension evaluator (`Unknown`, `Select`, `BuildRule`,
  `eval_build_expr`, `parse_build_rules`), and unified string/list evaluation
  (`eval_str`, `eval_strings(mode="exact"|"union"|"intersection")`).
- Statement-order Starlark BUILD AST walker (`BuildEvalState`,
  `walk_statements`, `walk_expr_calls`, `apply_assign`, `apply_aug_assign`,
  `apply_mutating_call`) with mutable-container alias and containment tracking.

Imported as `tools.build_ast_eval` under Bazel and as `build_ast_eval` when a
script is invoked directly as `python3 tools/<script>.py`.
"""

import ast
import os
import posixpath
import re

MAIN_REPO_PREFIXES = (
    "@@_main//", "@_main//", "@@talos//", "@talos//", "@@//", "@//",
)
MUTATING_METHODS = frozenset({
    "append", "extend", "insert", "pop", "remove", "clear",
    "update", "setdefault",
})


def strip_main_repo_prefix(label):
    """Rewrites main-repository prefixes (`@@_main//`, `@talos//`, ...) to `//`."""
    for prefix in MAIN_REPO_PREFIXES:
        if label.startswith(prefix):
            return "//" + label[len(prefix):]
    return label


def normalize_dep_label(package, label, *, keep_external=True,
                        include_leading_slashes=True):
    """Normalizes a Bazel dep label in `package` to `//pkg:target` (or `pkg:target`)."""
    label = strip_main_repo_prefix(label)
    if label.startswith("@"):
        return label if keep_external else None
    if label.startswith("//"):
        body = label[2:]
        pkg, target = (body.split(":", 1) if ":" in body
                       else (body, posixpath.basename(body)))
    else:
        pkg, target = package, (label[1:] if label.startswith(":") else label)
    return f"//{pkg}:{target}" if include_leading_slashes else f"{pkg}:{target}"


def normalize_src_path(package, src):
    """Workspace-relative POSIX path for a Bazel file label in `package`, or None."""
    if not src:
        return None
    src = strip_main_repo_prefix(src)
    if src.startswith("@"):
        return None
    if src.startswith("//"):
        body = src[2:]
        if ":" in body:
            target_pkg, name = body.split(":", 1)
            candidate = (posixpath.join(target_pkg, name) if target_pkg else name) if name else ""
        else:
            candidate = body
    else:
        rel = src[1:] if src.startswith(":") else src
        candidate = (posixpath.join(package, rel) if package else rel) if rel else ""
    if not candidate:
        return None
    norm = posixpath.normpath(candidate)
    return None if norm in ("", ".", "..") or norm.startswith(("../", "/")) else norm


def parse_build_file(path, text):
    """Returns `(ast.Module, None)` or `(None, error_str)` for a BUILD file."""
    try:
        return ast.parse(text.removeprefix("\ufeff"), filename=path), None
    except SyntaxError as exc:
        loc = f" (line {exc.lineno})" if exc.lineno else ""
        return None, f"{path}: cannot parse BUILD file: {exc.msg}{loc}"


def call_rule_name(call):
    """Returns the rule/macro identifier for an `ast.Call`, or None."""
    if isinstance(call.func, ast.Name):
        return call.func.id
    return call.func.attr if isinstance(call.func, ast.Attribute) else None


def glob_to_regex(pattern):
    """Compiles a Bazel glob pattern (`*`, `**`, `?`) to a regex."""
    segments = pattern.split("/")
    out = ["^"]
    for i, seg in enumerate(segments):
        last = i == len(segments) - 1
        if seg == "**":
            out.append("(?:[^/]+/)*" + ("[^/]+" if last else ""))
        else:
            piece = (re.escape(seg).replace(r"\*\*", ".*")
                     .replace(r"\*", "[^/]*").replace(r"\?", "[^/]"))
            out.append(piece + ("" if last else "/"))
    out.append("$")
    return re.compile("".join(out))


def glob_match(patterns, exclude=(), package_files=()):
    """Matches relative `package_files` against Bazel `glob` include/exclude."""
    include = [glob_to_regex(p) for p in patterns]
    excluded = [glob_to_regex(p) for p in exclude]
    return [f for f in sorted(package_files)
            if any(r.match(f) for r in include) and not any(r.match(f) for r in excluded)]


class Unresolvable:
    """Sentinel for a binding whose static value cannot be proven."""


UNRESOLVABLE = Unresolvable()


class BoundExpr:
    """AST expression captured with the bindings active at definition time."""

    __slots__ = ("node", "env")

    def __init__(self, node, env):
        self.node, self.env = node, env


class AugBinding:
    """Augmented binding (`NAME += rhs`, `NAME |= rhs`, `NAME.append(rhs)`)."""

    __slots__ = ("left", "right", "is_add")

    def __init__(self, left, right, is_add=True):
        self.left, self.right, self.is_add = left, right, is_add


def eval_str_binding(val, seen=frozenset(), bindings=None, *, extended=False):
    """Evaluates a stored binding value as a static string, or returns None."""
    if isinstance(val, Unresolvable):
        return None
    if isinstance(val, BoundExpr):
        return eval_str(val.node, val.env, seen, extended=extended)
    if isinstance(val, AugBinding):
        if not val.is_add:
            return None
        left = eval_str_binding(val.left, seen, bindings, extended=extended)
        right = eval_str_binding(val.right, seen, bindings, extended=extended)
        return (left + right) if (left is not None and right is not None) else None
    return eval_str(val, bindings or {}, seen, extended=extended) if isinstance(val, ast.AST) else None


def _eval_mod_str(node, bindings, seen):
    fmt = eval_str(node.left, bindings, seen, extended=True)
    if fmt is None:
        return None
    rhs, env, cur_seen = node.right, bindings, seen
    if isinstance(rhs, ast.Name) and rhs.id in bindings and rhs.id not in seen:
        bound, cur_seen = bindings[rhs.id], seen | {rhs.id}
        if isinstance(bound, BoundExpr):
            rhs, env = bound.node, bound.env
        elif isinstance(bound, ast.AST):
            rhs = bound
        else:
            return None
    if isinstance(rhs, ast.Tuple):
        items = [eval_str(e, env, cur_seen, extended=True) for e in rhs.elts]
        arg = None if any(v is None for v in items) else tuple(items)
    elif isinstance(rhs, ast.Dict):
        pairs = [(None if k is None else eval_str(k, env, cur_seen, extended=True),
                  eval_str(v, env, cur_seen, extended=True))
                 for k, v in zip(rhs.keys, rhs.values)]
        arg = None if any(k is None or v is None for k, v in pairs) else dict(pairs)
    else:
        arg = eval_str(rhs, env, cur_seen, extended=True)
    if arg is None:
        return None
    try:
        return fmt % arg
    except (TypeError, ValueError, KeyError):
        return None


def eval_str(node, bindings=None, seen=frozenset(), *, extended=False):
    """Evaluates a static Starlark string expression with cycle protection,
    or returns None. With `extended=True`, also handles `%`, `.format()`, `.join()`."""
    bindings = bindings or {}
    if isinstance(node, ast.Constant) and isinstance(node.value, str):
        return node.value
    if isinstance(node, ast.Name) and node.id in bindings and node.id not in seen:
        return eval_str_binding(bindings[node.id], seen | {node.id}, bindings, extended=extended)
    if isinstance(node, ast.BinOp) and isinstance(node.op, ast.Add):
        left = eval_str(node.left, bindings, seen, extended=extended)
        right = eval_str(node.right, bindings, seen, extended=extended)
        return (left + right) if (left is not None and right is not None) else None
    if not extended:
        return None
    if isinstance(node, ast.BinOp) and isinstance(node.op, ast.Mod):
        return _eval_mod_str(node, bindings, seen)
    if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute):
        if node.func.attr == "format":
            fmt = eval_str(node.func.value, bindings, seen, extended=True)
            pos = [eval_str(a, bindings, seen, extended=True) for a in node.args]
            kw = {k.arg: eval_str(k.value, bindings, seen, extended=True)
                  for k in node.keywords if k.arg is not None}
            if (fmt is None or any(v is None for v in pos) or
                    len(kw) != len(node.keywords) or any(v is None for v in kw.values())):
                return None
            try:
                return fmt.format(*pos, **kw)
            except (ValueError, KeyError, IndexError):
                return None
        if node.func.attr == "join" and len(node.args) == 1 and not node.keywords:
            sep = eval_str(node.func.value, bindings, seen, extended=True)
            parts = None if sep is None else eval_strings(
                node.args[0], bindings, mode="exact", seen=seen, extended=True)
            return sep.join(parts) if parts is not None else None
    return None


def _resolve_dict(node, bindings, seen=frozenset()):
    if isinstance(node, ast.Dict):
        return node, bindings
    if isinstance(node, ast.Name) and node.id in bindings and node.id not in seen:
        val, next_seen = bindings[node.id], seen | {node.id}
        if isinstance(val, BoundExpr):
            return _resolve_dict(val.node, val.env, next_seen)
        if isinstance(val, ast.AST):
            return _resolve_dict(val, bindings, next_seen)
    return None, None


def _empty_for_mode(mode):
    return None if mode == "exact" else ((set(), False) if mode == "union" else set())


def _eval_strings_binding(val, mode, seen, bindings, extended):
    if isinstance(val, Unresolvable):
        return _empty_for_mode(mode)
    if isinstance(val, BoundExpr):
        return eval_strings(val.node, val.env, mode=mode, seen=seen, extended=extended)
    if isinstance(val, AugBinding):
        if mode != "union" and not val.is_add:
            return _empty_for_mode(mode)
        left = _eval_strings_binding(val.left, mode, seen, bindings, extended)
        right = _eval_strings_binding(val.right, mode, seen, bindings, extended)
        if mode == "union":
            return left[0] | right[0], left[1] and right[1]
        if mode == "exact":
            return (left + right) if (left is not None and right is not None) else None
        return left | right
    return (eval_strings(val, bindings, mode=mode, seen=seen, extended=extended)
            if isinstance(val, ast.AST) else _empty_for_mode(mode))


def eval_strings(node, bindings=None, *, mode="exact", seen=frozenset(), extended=False):
    """Evaluates strings from a Starlark AST expression:
    - `mode="exact"`: `list[str] | None` for static list/tuple/+ expressions.
    - `mode="union"`: `(set[str], resolved_bool)` unioning `select()`, dict
      `.get()`, `IfExp`, `ListComp`, and `+`/`|` (for `tags`).
    - `mode="intersection"`: `set[str]` guaranteed across all `select()`
      branches (for `deps`), or `set()` on dynamic/unknown expressions.
    """
    bindings = bindings or {}
    if mode not in ("exact", "union", "intersection"):
        raise ValueError(f"unknown eval_strings mode: {mode!r}")
    if mode == "union" and (s := eval_str(node, bindings, seen, extended=extended)) is not None:
        return {s}, True
    if isinstance(node, ast.Name):
        if node.id in bindings and node.id not in seen:
            return _eval_strings_binding(
                bindings[node.id], mode, seen | {node.id}, bindings, extended)
        return _empty_for_mode(mode)
    if isinstance(node, (ast.List, ast.Tuple)) or (mode == "union" and isinstance(node, ast.Set)):
        if mode == "exact":
            vals = [eval_str(e, bindings, seen, extended=extended) for e in node.elts]
            return None if any(v is None for v in vals) else vals
        if mode == "intersection":
            return {v for e in node.elts if (v := eval_str(e, bindings, seen, extended=extended)) is not None}
        out, ok = set(), True
        for e in node.elts:
            v, eok = eval_strings(e, bindings, mode="union", seen=seen, extended=extended)
            out |= v
            ok = ok and eok
        return out, ok
    if isinstance(node, ast.BinOp) and (
            isinstance(node.op, ast.Add) or (mode == "union" and isinstance(node.op, ast.BitOr))):
        left = eval_strings(node.left, bindings, mode=mode, seen=seen, extended=extended)
        right = eval_strings(node.right, bindings, mode=mode, seen=seen, extended=extended)
        if mode == "exact":
            return (left + right) if (left is not None and right is not None) else None
        return (left[0] | right[0], left[1] and right[1]) if mode == "union" else (left | right)
    if mode == "exact":
        return None
    if mode == "union":
        if isinstance(node, ast.Dict):
            out, ok = set(), True
            for v in node.values:
                vs, vok = eval_strings(v, bindings, mode="union", seen=seen, extended=extended)
                out |= vs
                ok = ok and vok
            return out, ok
        if isinstance(node, ast.IfExp):
            bv, bok = eval_strings(node.body, bindings, mode="union", seen=seen, extended=extended)
            ev, eok = eval_strings(node.orelse, bindings, mode="union", seen=seen, extended=extended)
            return bv | ev, bok and eok
        if isinstance(node, ast.ListComp):
            comp_env = dict(bindings)
            for gen in node.generators:
                for n in ast.walk(gen.target):
                    if isinstance(n, ast.Name):
                        comp_env[n.id] = UNRESOLVABLE
            return eval_strings(node.elt, comp_env, mode="union", seen=seen, extended=extended)
    if isinstance(node, ast.Call):
        if (isinstance(node.func, ast.Name) and node.func.id == "select"
                and len(node.args) == 1 and not node.keywords):
            dnode, denv = _resolve_dict(node.args[0], bindings, seen)
            if dnode is None:
                return _empty_for_mode(mode)
            if mode == "union":
                return eval_strings(dnode, denv, mode="union", seen=seen, extended=extended)
            if not dnode.values or any(k is None for k in dnode.keys):
                return set()
            return set.intersection(*(
                eval_strings(v, denv, mode="intersection", seen=seen, extended=extended)
                for v in dnode.values))
        if (mode == "union" and isinstance(node.func, ast.Attribute) and node.func.attr == "get"
                and not node.keywords and 1 <= len(node.args) <= 2):
            dnode, denv = _resolve_dict(node.func.value, bindings, seen)
            if dnode is not None:
                vals, ok = eval_strings(dnode, denv, mode="union", seen=seen, extended=extended)
                if len(node.args) == 2:
                    dv, dok = eval_strings(node.args[1], bindings, mode="union", seen=seen, extended=extended)
                    vals, ok = vals | dv, ok and dok
                return vals, ok
    return _empty_for_mode(mode)


def is_static_value(node, bindings, seen=frozenset()):
    """True when `node` evaluates purely from static literals/bindings."""
    if isinstance(node, Unresolvable):
        return False
    if isinstance(node, BoundExpr):
        return is_static_value(node.node, node.env, seen)
    if isinstance(node, AugBinding):
        return is_static_value(node.left, bindings, seen) and is_static_value(node.right, bindings, seen)
    if isinstance(node, ast.Constant):
        return True
    if isinstance(node, ast.Name):
        return (node.id in bindings and node.id not in seen and
                is_static_value(bindings[node.id], bindings, seen | {node.id}))
    if isinstance(node, (ast.List, ast.Tuple, ast.Set)):
        return all(is_static_value(e, bindings, seen) for e in node.elts)
    if isinstance(node, ast.Dict):
        return all(k is not None and is_static_value(k, bindings, seen) and
                   is_static_value(v, bindings, seen) for k, v in zip(node.keys, node.values))
    if isinstance(node, ast.BinOp) and isinstance(node.op, (ast.Add, ast.BitOr)):
        return is_static_value(node.left, bindings, seen) and is_static_value(node.right, bindings, seen)
    if isinstance(node, ast.IfExp):
        return is_static_value(node.body, bindings, seen) and is_static_value(node.orelse, bindings, seen)
    return False


def references_unresolvable(node, bindings, seen=frozenset()):
    """True when `node` references any `Unresolvable` binding transitively."""
    if isinstance(node, Unresolvable):
        return True
    if isinstance(node, BoundExpr):
        return references_unresolvable(node.node, node.env, seen)
    if isinstance(node, AugBinding):
        return (references_unresolvable(node.left, bindings, seen) or
                references_unresolvable(node.right, bindings, seen))
    if isinstance(node, ast.Name):
        return (node.id in bindings and node.id not in seen and
                references_unresolvable(bindings[node.id], bindings, seen | {node.id}))
    return any(references_unresolvable(c, bindings, seen) for c in ast.iter_child_nodes(node))


class Unknown:
    """A BUILD expression value that static evaluation cannot read, and why."""

    def __init__(self, why):
        self.why = why


class Select:
    """A `select()` expression: every branch value a build may take."""

    def __init__(self, branches):
        self.branches = branches


class BuildRule:
    """One rule instantiated by a BUILD file with evaluated attributes."""

    def __init__(self, kind, package, attrs, splat=False, why=None, lineno=1):
        self.kind, self.package, self.attrs = kind, package, attrs
        self.splat, self.why, self.lineno = splat, why, lineno
        name = attrs.get("name")
        self.label = f"//{package}:{name if isinstance(name, str) else '?'}"


def _eval_add(left, right):
    if isinstance(left, Unknown):
        return left
    if isinstance(right, Unknown):
        return right
    if isinstance(left, Select):
        return Select([_eval_add(b, right) for b in left.branches])
    if isinstance(right, Select):
        return Select([_eval_add(left, b) for b in right.branches])
    if (isinstance(left, list) and isinstance(right, list)) or (
            isinstance(left, str) and isinstance(right, str)):
        return left + right
    return Unknown("a `+` the lint cannot add")


def eval_build_expr(node, env, package_files=None):
    """Evaluates a BUILD expression (constants, lists, dicts, names, `+`,
    `select()`, `glob()`, dict methods). Anything else returns `Unknown`."""
    if isinstance(node, ast.Constant):
        return node.value
    if isinstance(node, (ast.List, ast.Tuple)):
        items = [eval_build_expr(e, env, package_files) for e in node.elts]
        for item in items:
            if isinstance(item, Unknown):
                return item
            if isinstance(item, Select):
                return Unknown("a select() inside a list")
        return items
    if isinstance(node, ast.Dict):
        if any(k is None for k in node.keys):
            return Unknown("a `**` in a dict")
        keys = [eval_build_expr(k, env, package_files) for k in node.keys]
        values = [eval_build_expr(v, env, package_files) for v in node.values]
        if any(isinstance(x, (Unknown, Select)) for x in keys + values):
            return Unknown("a dict holding a value the lint cannot read")
        if not all(isinstance(k, (str, int, bool)) for k in keys):
            return Unknown("a dict with a key the lint cannot read")
        return dict(zip(keys, values))
    if isinstance(node, ast.Name):
        return env.get(node.id, Unknown(f"`{node.id}`, a name the file does not define"))
    if isinstance(node, ast.BinOp) and isinstance(node.op, ast.Add):
        return _eval_add(eval_build_expr(node.left, env, package_files),
                         eval_build_expr(node.right, env, package_files))
    if isinstance(node, ast.Call):
        func = node.func
        args = [eval_build_expr(a, env, package_files) for a in node.args]
        kws = {kw.arg: eval_build_expr(kw.value, env, package_files)
               for kw in node.keywords if kw.arg}
        if any(kw.arg is None for kw in node.keywords) or any(
                isinstance(v, (Unknown, Select)) for v in args + list(kws.values())):
            return Unknown(f"`{ast.unparse(func)}()` of a value the lint cannot read")
        if isinstance(func, ast.Name) and func.id == "select" and args and isinstance(args[0], dict):
            return Select(list(args[0].values()))
        if (isinstance(func, ast.Name) and func.id == "glob" and package_files is not None
                and args and isinstance(args[0], list) and all(isinstance(p, str) for p in args[0])
                and set(kws) <= {"exclude", "allow_empty"}
                and all(isinstance(p, str) for p in kws.get("exclude", []))):
            return glob_match(args[0], kws.get("exclude", []), package_files)
        if isinstance(func, ast.Attribute) and not kws:
            obj = eval_build_expr(func.value, env, package_files)
            if isinstance(obj, dict):
                if func.attr == "items" and not args:
                    return [[k, v] for k, v in obj.items()]
                if func.attr == "keys" and not args:
                    return list(obj)
                if func.attr == "values" and not args:
                    return list(obj.values())
                if func.attr == "get" and 1 <= len(args) <= 2 and isinstance(args[0], (str, int, bool)):
                    return obj.get(args[0], args[1] if len(args) == 2 else None)
        return Unknown(f"`{ast.unparse(func)}()`")
    return Unknown(f"`{ast.unparse(node)}`")


def parse_build_rules(path, text, *, package_files=None, rule_cls=BuildRule):
    """Evaluates top-level rules and static list comprehensions in a BUILD file,
    resolving `load` aliases. Returns `None` on SyntaxError."""
    tree, _ = parse_build_file(path, text)
    if tree is None:
        return None
    package, env, kinds, rules = os.path.dirname(path), {}, {}, []
    kind_of = lambda f: (kinds.get(f.id, f.id) if isinstance(f, ast.Name)
                         else f.attr if isinstance(f, ast.Attribute) else "?")

    def make_rule(call, scope):
        attrs = {kw.arg: eval_build_expr(kw.value, scope, package_files)
                 for kw in call.keywords if kw.arg}
        return rule_cls(kind_of(call.func), package, attrs,
                        splat=any(kw.arg is None for kw in call.keywords),
                        lineno=getattr(call, "lineno", 1))

    def eval_comp(comp):
        unreadable = lambda why: [rule_cls(kind_of(comp.elt.func), package, {},
                                           why=f"a comprehension over {why}",
                                           lineno=getattr(comp.elt, "lineno", 1))]
        if len(comp.generators) != 1 or comp.generators[0].is_async:
            return unreadable("more than one `for`")
        gen = comp.generators[0]
        items = eval_build_expr(gen.iter, env, package_files)
        if not isinstance(items, list):
            return unreadable(items.why if isinstance(items, Unknown) else "a value that is not a list")
        if isinstance(gen.target, ast.Name):
            names = [gen.target.id]
        elif isinstance(gen.target, ast.Tuple) and all(isinstance(e, ast.Name) for e in gen.target.elts):
            names = [e.id for e in gen.target.elts]
        else:
            return unreadable("a target the lint cannot bind")
        out = []
        for item in items:
            values = [item] if len(names) == 1 else (
                item if isinstance(item, list) and len(item) == len(names) else None)
            if values is None:
                return unreadable("items that do not unpack")
            scope, keep = {**env, **dict(zip(names, values))}, True
            for cond in gen.ifs:
                res = eval_build_expr(cond, scope, package_files)
                if isinstance(res, (Unknown, Select)):
                    return unreadable("a condition the lint cannot read")
                keep = keep and bool(res)
            if keep:
                out.append(make_rule(comp.elt, scope))
        return out

    for stmt in tree.body:
        value = getattr(stmt, "value", None)
        if (isinstance(stmt, ast.Expr) and isinstance(value, ast.Call) and
                isinstance(value.func, ast.Name) and value.func.id == "load"):
            for arg in value.args[1:]:
                if isinstance(arg, ast.Constant):
                    env[arg.value] = Unknown(f"`{arg.value}`, loaded from a .bzl file")
                    kinds[arg.value] = arg.value
            for kw in value.keywords:
                if kw.arg and isinstance(kw.value, ast.Constant):
                    env[kw.arg] = Unknown(f"`{kw.arg}`, loaded from a .bzl file")
                    kinds[kw.arg] = kw.value.value
        elif (isinstance(stmt, ast.Assign) and len(stmt.targets) == 1 and
              isinstance(stmt.targets[0], ast.Name)):
            env[stmt.targets[0].id] = eval_build_expr(value, env, package_files)
        elif isinstance(stmt, ast.Expr) and isinstance(value, ast.Call):
            rules.append(make_rule(value, env))
        elif isinstance(stmt, ast.Expr) and isinstance(value, ast.ListComp) and isinstance(value.elt, ast.Call):
            rules.extend(eval_comp(value))
    return rules


def expr_ref_names(node):
    """Variable names referenced in `node` (skipping bare `Call.func` names)."""
    if node is None:
        return set()
    skip = {id(n.func) for n in ast.walk(node)
            if isinstance(n, ast.Call) and isinstance(n.func, ast.Name)}
    return {n.id for n in ast.walk(node) if isinstance(n, ast.Name) and id(n) not in skip}


def container_ref_names(node):
    """Variable names embedded in expressions that may hold/alias containers."""
    if isinstance(node, (ast.List, ast.Tuple, ast.Set, ast.Dict, ast.ListComp,
                         ast.SetComp, ast.DictComp, ast.IfExp, ast.Call)):
        return expr_ref_names(node)
    if isinstance(node, ast.BinOp) and isinstance(node.op, (ast.Add, ast.BitOr, ast.Mult)):
        return (container_ref_names(node.left) | container_ref_names(node.right)
                | (expr_ref_names(node.left) if isinstance(node.left, (ast.Name, ast.Subscript)) else set())
                | (expr_ref_names(node.right) if isinstance(node.right, (ast.Name, ast.Subscript)) else set()))
    return set()


def subscript_root_name(node):
    """Returns the root variable name of a chained subscript, or None."""
    cur = node
    while isinstance(cur, ast.Subscript):
        cur = cur.value
    return cur.id if isinstance(cur, ast.Name) else None


def iter_calls_postorder(node):
    """Yields every `ast.Call` in `node` in evaluation order (args first)."""
    for child in ast.iter_child_nodes(node):
        yield from iter_calls_postorder(child)
    if isinstance(node, ast.Call):
        yield node


class BuildEvalState:
    """Base statement-order evaluation and mutable-container alias tracker."""

    def __init__(self, *, call_handler=None):
        self._call_handler = call_handler
        self.bindings, self.alias_group, self.contained_names = {}, {}, {}
        self.next_alias_id = 1

    def copy_base_into(self, target):
        target.bindings = dict(self.bindings)
        target.alias_group = dict(self.alias_group)
        target.contained_names = {k: set(v) for k, v in self.contained_names.items()}
        target.next_alias_id = self.next_alias_id
        return target

    def clone_scope(self):
        return self.copy_base_into(BuildEvalState(call_handler=self._call_handler))

    def merge_scope(self, other):
        pass

    def handle_call(self, call):
        if self._call_handler is not None:
            self._call_handler(call, self)

    def on_invalidate(self, name):
        pass

    def on_assign_start(self, value):
        return None

    def on_assign_name(self, tid, value, ctx):
        pass

    def allow_aug_rhs(self, rhs_node):
        return True

    def alloc_alias_id(self):
        gid = self.next_alias_id
        self.next_alias_id += 1
        return gid

    def alias_members(self, name):
        gid = self.alias_group.get(name)
        return {name} if gid is None else {k for k, v in self.alias_group.items() if v == gid}

    def invalidate_with_aliases(self, name, include_self=True, *, include_contained=False):
        visited, queue = set(), list(self.alias_members(name))
        if include_contained:
            for member in list(queue):
                queue.extend(self.contained_names.get(member, ()))
        while queue:
            cur = queue.pop()
            if cur in visited:
                continue
            visited.add(cur)
            queue.extend(m for m in self.alias_members(cur) if m not in visited)
            if include_contained:
                queue.extend(x for x in self.contained_names.get(cur, ()) if x not in visited)
        affected = set()
        for var in visited:
            if include_self or var != name:
                self.bindings[var] = UNRESOLVABLE
                self.on_invalidate(var)
                affected.add(var)
        return affected


def _record_inserted(state, name, exprs):
    inserted = set().union(*(expr_ref_names(e) for e in exprs)) if exprs else set()
    if inserted:
        state.contained_names.setdefault(name, set()).update(inserted)


def apply_mutating_call(expr, state):
    """Tracks in-place list/dict mutations across aliases and subscripts."""
    if not (isinstance(expr, ast.Call) and isinstance(expr.func, ast.Attribute)
            and expr.func.attr in MUTATING_METHODS):
        return set()
    method, recv = expr.func.attr, expr.func.value
    arg_exprs = [*expr.args, *(kw.value for kw in expr.keywords)]
    if isinstance(recv, ast.Name):
        target = recv.id
        if target not in state.bindings and target not in state.alias_group:
            return set()
        if (method in ("append", "extend") and len(expr.args) == 1 and not expr.keywords
                and target in state.bindings and state.allow_aug_rhs(expr.args[0])):
            state.bindings[target] = AugBinding(
                state.bindings[target], BoundExpr(expr.args[0], dict(state.bindings)), is_add=True)
            modified = {target} | state.invalidate_with_aliases(target, False, include_contained=True)
        else:
            modified = state.invalidate_with_aliases(target, True, include_contained=True)
        _record_inserted(state, target, arg_exprs)
        return modified
    if isinstance(recv, ast.Subscript):
        root = subscript_root_name(recv)
        if root and (root in state.bindings or root in state.alias_group):
            modified = state.invalidate_with_aliases(root, True, include_contained=True)
            _record_inserted(state, root, arg_exprs)
            return modified
    return set()


def walk_expr_calls(expr, state):
    """Visits all calls in `expr` in evaluation order and tracks mutations."""
    modified = set()
    for call in iter_calls_postorder(expr):
        state.handle_call(call)
        modified |= apply_mutating_call(call, state)
    return modified


def apply_assign(targets, value, state):
    """Applies regular or annotated assignment preserving alias/containment."""
    snap_env, assign_ctx = dict(state.bindings), state.on_assign_start(value)
    alias_source = (value.id if isinstance(value, ast.Name) else
                    subscript_root_name(value) if isinstance(value, ast.Subscript) else None)
    contained = container_ref_names(value)
    shared_gid = (state.alias_group.setdefault(alias_source, state.alloc_alias_id())
                  if alias_source is not None else None)
    modified = set()
    for target in targets:
        if isinstance(target, ast.Name):
            tid = target.id
            modified.add(tid)
            state.bindings[tid] = BoundExpr(value, snap_env)
            state.alias_group[tid] = shared_gid if shared_gid is not None else state.alloc_alias_id()
            if contained:
                state.contained_names[tid] = set(contained)
            else:
                state.contained_names.pop(tid, None)
            state.on_assign_name(tid, value, assign_ctx)
        elif isinstance(target, ast.Subscript):
            if (root := subscript_root_name(target)):
                modified |= state.invalidate_with_aliases(root, True, include_contained=True)
                _record_inserted(state, root, [value])
        else:
            for node in ast.walk(target):
                if isinstance(node, ast.Name):
                    modified.add(node.id)
                    state.bindings[node.id] = UNRESOLVABLE
                    state.alias_group[node.id] = state.alloc_alias_id()
                    state.contained_names.pop(node.id, None)
                    state.on_invalidate(node.id)
    return modified


def apply_aug_assign(target, op, value, state):
    """Applies an augmented assignment (`target op= value`) to `state`."""
    snap_env, modified = dict(state.bindings), set()
    if isinstance(target, ast.Name):
        tid = target.id
        modified.add(tid)
        state.on_invalidate(tid)
        if isinstance(op, (ast.Add, ast.BitOr)) and state.allow_aug_rhs(value):
            state.bindings[tid] = AugBinding(
                state.bindings.get(tid, UNRESOLVABLE),
                BoundExpr(value, snap_env), is_add=isinstance(op, ast.Add))
            modified |= state.invalidate_with_aliases(tid, False, include_contained=True)
            _record_inserted(state, tid, [value])
        else:
            modified |= state.invalidate_with_aliases(tid, True, include_contained=True)
    elif isinstance(target, ast.Subscript) and (root := subscript_root_name(target)):
        modified |= state.invalidate_with_aliases(root, True, include_contained=True)
        _record_inserted(state, root, [value])
    return modified


def walk_statements(stmts, state, *, branch_invalidate_contained=False):
    """Evaluates BUILD statements in source order, returning modified names."""
    modified = set()
    for stmt in stmts:
        if isinstance(stmt, ast.Expr):
            modified |= walk_expr_calls(stmt.value, state)
        elif isinstance(stmt, ast.Assign):
            for t in stmt.targets:
                modified |= walk_expr_calls(t, state)
            modified |= walk_expr_calls(stmt.value, state)
            modified |= apply_assign(stmt.targets, stmt.value, state)
        elif isinstance(stmt, ast.AugAssign):
            modified |= walk_expr_calls(stmt.target, state) | walk_expr_calls(stmt.value, state)
            modified |= apply_aug_assign(stmt.target, stmt.op, stmt.value, state)
        elif isinstance(stmt, ast.AnnAssign):
            modified |= walk_expr_calls(stmt.target, state)
            if stmt.value is not None:
                modified |= walk_expr_calls(stmt.value, state)
                modified |= apply_assign([stmt.target], stmt.value, state)
        elif isinstance(stmt, (ast.For, ast.If)):
            modified |= walk_expr_calls(stmt.iter if isinstance(stmt, ast.For) else stmt.test, state)
            inner_mod = set()
            if isinstance(stmt, ast.For):
                sub = state.clone_scope()
                for n in ast.walk(stmt.target):
                    if isinstance(n, ast.Name):
                        sub.bindings[n.id] = UNRESOLVABLE
                        sub.on_invalidate(n.id)
                        modified.add(n.id)
                for block in (stmt.body, stmt.orelse):
                    inner_mod |= walk_statements(block, sub, branch_invalidate_contained=branch_invalidate_contained)
                state.merge_scope(sub)
            else:
                for block in (stmt.body, stmt.orelse):
                    sub = state.clone_scope()
                    inner_mod |= walk_statements(block, sub, branch_invalidate_contained=branch_invalidate_contained)
                    state.merge_scope(sub)
            for name in inner_mod:
                modified |= state.invalidate_with_aliases(name, True, include_contained=branch_invalidate_contained)
        elif isinstance(stmt, ast.FunctionDef):
            fn_state = state.clone_scope()
            for arg in (stmt.args.posonlyargs + stmt.args.args + stmt.args.kwonlyargs +
                        [a for a in (stmt.args.vararg, stmt.args.kwarg) if a]):
                fn_state.bindings[arg.arg] = UNRESOLVABLE
                fn_state.on_invalidate(arg.arg)
            walk_statements(stmt.body, fn_state, branch_invalidate_contained=branch_invalidate_contained)
            state.merge_scope(fn_state)
        else:
            modified |= walk_expr_calls(stmt, state)
    return modified
