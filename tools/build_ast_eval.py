"""Shared stdlib-only Starlark BUILD AST walker and Bazel label normalizer.

Provides:
- Unified main-repository Bazel label/source-path normalizers
  (`normalize_dep_label`, `normalize_src_path`) handling `@@_main//`,
  `@_main//`, `@@talos//`, `@talos//`, `@@//`, `@//`, POSIX normalization,
  empty targets, and workspace-escape (`..` / leading `/`) rejection.
- Statement-order Starlark BUILD AST walker (`BuildEvalState`,
  `walk_statements`, `walk_expr_calls`, `apply_assign`, `apply_aug_assign`,
  `apply_mutating_call`) with mutable-container alias and containment tracking,
  cycle-guarded string evaluation (`eval_str`, `eval_str_binding`), unified
  `ast.AnnAssign` alias handling, and explicit `include_contained` semantics.

Imported as `tools.build_ast_eval` under Bazel and as `build_ast_eval` when a
script is invoked directly as `python3 tools/<script>.py` (including symlinked
robot-repository runs of `tools/trace.py`).
"""

import ast
import posixpath

MAIN_REPO_PREFIXES = (
    "@@_main//",
    "@_main//",
    "@@talos//",
    "@talos//",
    "@@//",
    "@//",
)

MUTATING_METHODS = frozenset({
    "append",
    "extend",
    "insert",
    "pop",
    "remove",
    "clear",
    "update",
    "setdefault",
})


def strip_main_repo_prefix(label):
    """Rewrites main-repository prefixes (`@@_main//`, `@talos//`, `@@//`, ...)
    to canonical `//...`; leaves other labels untouched."""
    for prefix in MAIN_REPO_PREFIXES:
        if label.startswith(prefix):
            return "//" + label[len(prefix):]
    return label


def normalize_dep_label(package, label, *, keep_external=True,
                        include_leading_slashes=True):
    """Normalizes a Bazel dep label written in `package` to `//pkg:target`
    (or `pkg:target` when `include_leading_slashes=False`).

    Returns `label` unchanged for external `@repo//...` labels when
    `keep_external=True`, or `None` when `keep_external=False`.
    """
    label = strip_main_repo_prefix(label)
    if label.startswith("@"):
        return label if keep_external else None
    if label.startswith("//"):
        body = label[2:]
        if ":" in body:
            pkg, target = body.split(":", 1)
        else:
            pkg = body
            target = posixpath.basename(body)
    else:
        pkg = package
        target = label[1:] if label.startswith(":") else label
    return f"//{pkg}:{target}" if include_leading_slashes else f"{pkg}:{target}"


def normalize_src_path(package, src):
    """Workspace-relative POSIX path for a Bazel file label written in
    `package`, or `None` for an external repository label, empty target, or
    path escaping the workspace (`..`, `../...`, `/...`)."""
    if not src:
        return None
    src = strip_main_repo_prefix(src)
    if src.startswith("@"):
        return None
    if src.startswith("//"):
        body = src[2:]
        if ":" in body:
            target_pkg, name = body.split(":", 1)
            if not name:
                return None
            candidate = posixpath.join(target_pkg, name) if target_pkg else name
        else:
            if not body:
                return None
            candidate = body
    else:
        rel = src[1:] if src.startswith(":") else src
        if not rel:
            return None
        candidate = posixpath.join(package, rel) if package else rel
    norm = posixpath.normpath(candidate)
    if norm in ("", ".") or norm == ".." or norm.startswith(("../", "/")):
        return None
    return norm


class Unresolvable:
    """Sentinel for a binding whose static value cannot be proven."""


UNRESOLVABLE = Unresolvable()


class BoundExpr:
    """AST expression captured with the bindings active at definition time."""

    __slots__ = ("node", "env")

    def __init__(self, node, env):
        self.node = node
        self.env = env


class AugBinding:
    """Augmented binding (`NAME += rhs`, `NAME |= rhs`, `NAME.append(rhs)`)."""

    __slots__ = ("left", "right", "is_add")

    def __init__(self, left, right, is_add=True):
        self.left = left
        self.right = right
        self.is_add = is_add


def eval_str_binding(val, seen=frozenset()):
    """Evaluates a stored binding value as a static string, or returns None."""
    if isinstance(val, Unresolvable):
        return None
    if isinstance(val, BoundExpr):
        return eval_str(val.node, val.env, seen)
    if isinstance(val, AugBinding):
        if not val.is_add:
            return None
        left = eval_str_binding(val.left, seen)
        right = eval_str_binding(val.right, seen)
        if left is not None and right is not None:
            return left + right
        return None
    if isinstance(val, ast.AST):
        return eval_str(val, {}, seen)
    return None


def eval_str(node, bindings, seen=frozenset()):
    """Evaluates a static Starlark string expression with cycle protection,
    or returns None."""
    if isinstance(node, ast.Constant) and isinstance(node.value, str):
        return node.value
    if (isinstance(node, ast.Name) and node.id in bindings and
            node.id not in seen):
        return eval_str_binding(bindings[node.id], seen | {node.id})
    if isinstance(node, ast.BinOp) and isinstance(node.op, ast.Add):
        left = eval_str(node.left, bindings, seen)
        right = eval_str(node.right, bindings, seen)
        if left is not None and right is not None:
            return left + right
    return None


def expr_ref_names(node):
    """Variable names referenced in an expression (skipping bare Call.func
    names like `dict(...)` so rule/builtin names do not pollute aliases)."""
    if node is None:
        return set()
    skip = set()
    for n in ast.walk(node):
        if isinstance(n, ast.Call) and isinstance(n.func, ast.Name):
            skip.add(id(n.func))
    return {
        n.id for n in ast.walk(node)
        if isinstance(n, ast.Name) and id(n) not in skip
    }


def container_ref_names(node):
    """Variable names embedded inside expressions that may hold or alias
    mutable containers (literals, BinOp, IfExp, comprehensions, Call)."""
    if isinstance(node, (ast.List, ast.Tuple, ast.Set, ast.Dict,
                         ast.ListComp, ast.SetComp, ast.DictComp,
                         ast.IfExp, ast.Call)):
        return expr_ref_names(node)
    if isinstance(node, ast.BinOp) and isinstance(
        node.op, (ast.Add, ast.BitOr, ast.Mult)
    ):
        return (
            container_ref_names(node.left) | container_ref_names(node.right)
            | (expr_ref_names(node.left)
               if isinstance(node.left, (ast.Name, ast.Subscript)) else set())
            | (expr_ref_names(node.right)
               if isinstance(node.right, (ast.Name, ast.Subscript)) else set())
        )
    return set()


def subscript_root_name(node):
    """Returns the root variable name of a chained subscript, or None."""
    cur = node
    while isinstance(cur, ast.Subscript):
        cur = cur.value
    return cur.id if isinstance(cur, ast.Name) else None


def iter_calls_postorder(node):
    """Yields every `ast.Call` inside `node` in Starlark evaluation order
    (arguments before enclosing call)."""
    for child in ast.iter_child_nodes(node):
        yield from iter_calls_postorder(child)
    if isinstance(node, ast.Call):
        yield node


class BuildEvalState:
    """Base statement-order evaluation and mutable-container alias tracker.

    Subclasses customize domain-specific rule analysis by overriding
    `clone_scope`, `merge_scope`, `handle_call`, `on_invalidate`,
    `on_assign_start`, `on_assign_name`, and `allow_aug_rhs`.
    """

    def __init__(self, *, call_handler=None):
        self._call_handler = call_handler
        self.bindings = {}
        self.alias_group = {}
        self.contained_names = {}
        self.next_alias_id = 1

    def copy_base_into(self, target):
        """Copies shared binding/alias/containment state into `target`."""
        target.bindings = dict(self.bindings)
        target.alias_group = dict(self.alias_group)
        target.contained_names = {
            k: set(v) for k, v in self.contained_names.items()
        }
        target.next_alias_id = self.next_alias_id
        return target

    def clone_scope(self):
        return self.copy_base_into(
            BuildEvalState(call_handler=self._call_handler))

    def merge_scope(self, other):
        """Hook invoked after walking a forked branch/loop/function scope."""

    def handle_call(self, call):
        """Hook invoked for each `ast.Call` before mutating-method tracking."""
        if self._call_handler is not None:
            self._call_handler(call, self)

    def on_invalidate(self, name):
        """Hook invoked whenever `name` is invalidated or rebound to unknown."""

    def on_assign_start(self, value):
        """Hook invoked before binding targets in `apply_assign`."""
        return None

    def on_assign_name(self, tid, value, ctx):
        """Hook invoked after binding `tid = value` in `apply_assign`."""

    def allow_aug_rhs(self, rhs_node):
        """Whether `target += rhs_node` / `target.append(rhs_node)` may record
        an `AugBinding` instead of immediately invalidating `target`."""
        return True

    def alloc_alias_id(self):
        gid = self.next_alias_id
        self.next_alias_id += 1
        return gid

    def alias_members(self, name):
        gid = self.alias_group.get(name)
        if gid is None:
            return {name}
        return {k for k, v in self.alias_group.items() if v == gid}

    def invalidate_with_aliases(self, name, include_self=True, *,
                                include_contained=False):
        """Marks `name`'s alias group (and embedded container references when
        `include_contained=True`) as `UNRESOLVABLE`, returning all affected
        variable names."""
        visited = set()
        queue = list(self.alias_members(name))
        if include_contained:
            for member in list(queue):
                queue.extend(self.contained_names.get(member, ()))
        while queue:
            cur = queue.pop()
            if cur in visited:
                continue
            visited.add(cur)
            for member in self.alias_members(cur):
                if member not in visited:
                    queue.append(member)
            if include_contained:
                for inner in self.contained_names.get(cur, ()):
                    if inner not in visited:
                        queue.append(inner)
        affected = set()
        for var in visited:
            if not include_self and var == name:
                continue
            self.bindings[var] = UNRESOLVABLE
            self.on_invalidate(var)
            affected.add(var)
        return affected


def apply_mutating_call(expr, state):
    """Tracks in-place list/dict mutations like `TAGS.append('perf')`,
    including across variable aliases and subscripted containers."""
    if not isinstance(expr, ast.Call):
        return set()
    func = expr.func
    if not isinstance(func, ast.Attribute):
        return set()
    method = func.attr
    if method not in MUTATING_METHODS:
        return set()
    inserted = set()
    for arg in expr.args:
        inserted |= expr_ref_names(arg)
    for kw in expr.keywords:
        inserted |= expr_ref_names(kw.value)
    if isinstance(func.value, ast.Name):
        target = func.value.id
        if target not in state.bindings and target not in state.alias_group:
            return set()
        if (method in ("append", "extend") and len(expr.args) == 1
                and not expr.keywords and target in state.bindings
                and state.allow_aug_rhs(expr.args[0])):
            snap_env = dict(state.bindings)
            state.bindings[target] = AugBinding(
                state.bindings[target], BoundExpr(expr.args[0], snap_env),
                is_add=True,
            )
            modified = {target}
            modified |= state.invalidate_with_aliases(
                target, include_self=False, include_contained=True)
            if inserted:
                state.contained_names.setdefault(target, set()).update(inserted)
            return modified
        modified = state.invalidate_with_aliases(
            target, include_self=True, include_contained=True)
        if inserted:
            state.contained_names.setdefault(target, set()).update(inserted)
        return modified
    if isinstance(func.value, ast.Subscript):
        root = subscript_root_name(func.value)
        if root and (root in state.bindings or root in state.alias_group):
            modified = state.invalidate_with_aliases(
                root, include_self=True, include_contained=True)
            if inserted:
                state.contained_names.setdefault(root, set()).update(inserted)
            return modified
    return set()


def walk_expr_calls(expr, state):
    """Visits all calls in `expr` in Starlark evaluation order (arguments
    before enclosing call) and applies any mutating method calls, returning
    the set of variable names modified."""
    modified = set()
    for call in iter_calls_postorder(expr):
        state.handle_call(call)
        modified |= apply_mutating_call(call, state)
    return modified


def apply_assign(targets, value, state):
    """Applies a regular or annotated assignment (`targets = value`) to
    `state`, preserving mutable-container alias groups and contained refs."""
    snap_env = dict(state.bindings)
    assign_ctx = state.on_assign_start(value)

    alias_source = None
    if isinstance(value, ast.Name):
        alias_source = value.id
    elif isinstance(value, ast.Subscript):
        alias_source = subscript_root_name(value)

    contained = container_ref_names(value)
    shared_gid = None
    if alias_source is not None:
        shared_gid = state.alias_group.get(alias_source)
        if shared_gid is None:
            shared_gid = state.alloc_alias_id()
            state.alias_group[alias_source] = shared_gid

    modified = set()
    for target in targets:
        if isinstance(target, ast.Name):
            tid = target.id
            modified.add(tid)
            state.bindings[tid] = BoundExpr(value, snap_env)
            state.alias_group[tid] = (
                shared_gid if shared_gid is not None
                else state.alloc_alias_id()
            )
            if contained:
                state.contained_names[tid] = set(contained)
            else:
                state.contained_names.pop(tid, None)
            state.on_assign_name(tid, value, assign_ctx)
        elif isinstance(target, ast.Subscript):
            root = subscript_root_name(target)
            if root:
                modified |= state.invalidate_with_aliases(
                    root, include_self=True, include_contained=True)
                inserted = expr_ref_names(value)
                if inserted:
                    state.contained_names.setdefault(root, set()).update(
                        inserted)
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
    snap_env = dict(state.bindings)
    modified = set()
    if isinstance(target, ast.Name):
        tid = target.id
        modified.add(tid)
        state.on_invalidate(tid)
        if (isinstance(op, (ast.Add, ast.BitOr))
                and state.allow_aug_rhs(value)):
            prev = state.bindings.get(tid, UNRESOLVABLE)
            state.bindings[tid] = AugBinding(
                prev, BoundExpr(value, snap_env),
                is_add=isinstance(op, ast.Add),
            )
            # In Starlark, `A += [...]` mutates a list in place, so any
            # variable aliased to `tid` (or embedded in an aliased container)
            # may observe the mutation.
            modified |= state.invalidate_with_aliases(
                tid, include_self=False, include_contained=True)
            inserted = expr_ref_names(value)
            if inserted:
                state.contained_names.setdefault(tid, set()).update(inserted)
        else:
            modified |= state.invalidate_with_aliases(
                tid, include_self=True, include_contained=True)
    elif isinstance(target, ast.Subscript):
        root = subscript_root_name(target)
        if root:
            modified |= state.invalidate_with_aliases(
                root, include_self=True, include_contained=True)
            inserted = expr_ref_names(value)
            if inserted:
                state.contained_names.setdefault(root, set()).update(inserted)
    return modified


def walk_statements(stmts, state, *, branch_invalidate_contained=False):
    """Evaluates BUILD statements in source order, returning names modified.

    `ast.AnnAssign` is routed through `apply_assign` so annotated assignments
    preserve alias groups and contained container references identically to
    `ast.Assign`. On `ast.For` / `ast.If`, `branch_invalidate_contained`
    controls whether post-branch invalidation also traverses `contained_names`
    (in-place container mutations inside the branch already include contained
    names in `inner_mod`).
    """
    modified = set()
    for stmt in stmts:
        if isinstance(stmt, ast.Expr):
            modified |= walk_expr_calls(stmt.value, state)
        elif isinstance(stmt, ast.Assign):
            for target in stmt.targets:
                modified |= walk_expr_calls(target, state)
            modified |= walk_expr_calls(stmt.value, state)
            modified |= apply_assign(stmt.targets, stmt.value, state)
        elif isinstance(stmt, ast.AugAssign):
            modified |= walk_expr_calls(stmt.target, state)
            modified |= walk_expr_calls(stmt.value, state)
            modified |= apply_aug_assign(
                stmt.target, stmt.op, stmt.value, state)
        elif isinstance(stmt, ast.AnnAssign):
            modified |= walk_expr_calls(stmt.target, state)
            if stmt.value is not None:
                modified |= walk_expr_calls(stmt.value, state)
                modified |= apply_assign([stmt.target], stmt.value, state)
        elif isinstance(stmt, ast.For):
            modified |= walk_expr_calls(stmt.iter, state)
            loop_state = state.clone_scope()
            for node in ast.walk(stmt.target):
                if isinstance(node, ast.Name):
                    loop_state.bindings[node.id] = UNRESOLVABLE
                    loop_state.on_invalidate(node.id)
                    modified.add(node.id)
            inner_mod = walk_statements(
                stmt.body, loop_state,
                branch_invalidate_contained=branch_invalidate_contained)
            inner_mod |= walk_statements(
                stmt.orelse, loop_state,
                branch_invalidate_contained=branch_invalidate_contained)
            state.merge_scope(loop_state)
            for name in inner_mod:
                modified |= state.invalidate_with_aliases(
                    name, include_self=True,
                    include_contained=branch_invalidate_contained)
        elif isinstance(stmt, ast.If):
            modified |= walk_expr_calls(stmt.test, state)
            then_state = state.clone_scope()
            else_state = state.clone_scope()
            inner_mod = walk_statements(
                stmt.body, then_state,
                branch_invalidate_contained=branch_invalidate_contained)
            inner_mod |= walk_statements(
                stmt.orelse, else_state,
                branch_invalidate_contained=branch_invalidate_contained)
            state.merge_scope(then_state)
            state.merge_scope(else_state)
            for name in inner_mod:
                modified |= state.invalidate_with_aliases(
                    name, include_self=True,
                    include_contained=branch_invalidate_contained)
        elif isinstance(stmt, ast.FunctionDef):
            fn_state = state.clone_scope()
            for arg in (stmt.args.posonlyargs + stmt.args.args +
                        stmt.args.kwonlyargs):
                fn_state.bindings[arg.arg] = UNRESOLVABLE
                fn_state.on_invalidate(arg.arg)
            if stmt.args.vararg:
                fn_state.bindings[stmt.args.vararg.arg] = UNRESOLVABLE
                fn_state.on_invalidate(stmt.args.vararg.arg)
            if stmt.args.kwarg:
                fn_state.bindings[stmt.args.kwarg.arg] = UNRESOLVABLE
                fn_state.on_invalidate(stmt.args.kwarg.arg)
            walk_statements(
                stmt.body, fn_state,
                branch_invalidate_contained=branch_invalidate_contained)
            state.merge_scope(fn_state)
        else:
            modified |= walk_expr_calls(stmt, state)
    return modified
