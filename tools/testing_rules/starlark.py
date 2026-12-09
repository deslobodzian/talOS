"""Fail-closed Starlark AST evaluation and BUILD statement-order walker.

Evaluates static string, list, dict, and `select(...)` expressions in BUILD
files (`_possible_strings` unions branches for `tags`; `_guaranteed_strings`
intersects branches for `deps`) and tracks statement-order bindings, rule
aliases from `load(...)`, variable aliases, and in-place container mutations
(`_BuildState`, `_walk_statements`).
"""

import ast

from .common import CC_TEST_RULES, KNOWN_TEST_RULES, SIM_TEST_RULES


class _Unresolvable:
    """Sentinel for a binding whose static value cannot be proven."""


_UNRESOLVABLE = _Unresolvable()


class _BoundExpr:
    """AST expression captured with the bindings active at definition time."""

    __slots__ = ("node", "env")

    def __init__(self, node, env):
        self.node = node
        self.env = env


class _AugBinding:
    """Augmented binding (`NAME += rhs` or `NAME |= rhs`)."""

    __slots__ = ("left", "right", "is_add")

    def __init__(self, left, right, is_add=True):
        self.left = left
        self.right = right
        self.is_add = is_add


def _eval_str_binding(val):
    if isinstance(val, _Unresolvable):
        return None
    if isinstance(val, _BoundExpr):
        return _eval_str(val.node, val.env)
    if isinstance(val, _AugBinding):
        if not val.is_add:
            return None
        left = _eval_str_binding(val.left)
        right = _eval_str_binding(val.right)
        if left is not None and right is not None:
            return left + right
        return None
    return None


def _eval_str(node, bindings):
    """Evaluates a static Starlark string expression, or returns None."""
    if isinstance(node, ast.Constant) and isinstance(node.value, str):
        return node.value
    if isinstance(node, ast.Name) and node.id in bindings:
        return _eval_str_binding(bindings[node.id])
    if isinstance(node, ast.BinOp) and isinstance(node.op, ast.Add):
        left = _eval_str(node.left, bindings)
        right = _eval_str(node.right, bindings)
        if left is not None and right is not None:
            return left + right
    return None


def _resolve_dict_binding(val):
    if isinstance(val, _BoundExpr):
        if isinstance(val.node, ast.Dict):
            return val.node, val.env
        if isinstance(val.node, ast.Name) and val.node.id in val.env:
            return _resolve_dict_binding(val.env[val.node.id])
    return None, None


def _resolve_dict(node, bindings):
    if isinstance(node, ast.Dict):
        return node, bindings
    if isinstance(node, ast.Name) and node.id in bindings:
        return _resolve_dict_binding(bindings[node.id])
    return None, None


def _call_rule_name(call):
    """Returns the rule/macro identifier for an ast.Call, or None."""
    if isinstance(call.func, ast.Name):
        return call.func.id
    if isinstance(call.func, ast.Attribute):
        return call.func.attr
    return None


def _is_test_rule(rule_name, test_rule_names):
    if not rule_name:
        return False
    return rule_name in test_rule_names or rule_name.endswith("_test")


def _possible_strings_binding(val):
    if isinstance(val, _Unresolvable):
        return set(), False
    if isinstance(val, _BoundExpr):
        return _possible_strings(val.node, val.env)
    if isinstance(val, _AugBinding):
        l_vals, l_ok = _possible_strings_binding(val.left)
        r_vals, r_ok = _possible_strings_binding(val.right)
        return l_vals | r_vals, l_ok and r_ok
    return set(), False


def _possible_strings(node, bindings):
    """Returns (set_of_strings, resolved_bool) for all string values a
    Starlark expression can produce (for `tags`).

    Unions branches of `select({...})`, dict `.get(...)` values, list
    concatenations, and conditionals so a tag appearing in any branch triggers
    the lint. Returns `(found_so_far, False)` when an opaque expression cannot
    be statically proven free of lane tags.
    """
    s = _eval_str(node, bindings)
    if s is not None:
        return {s}, True

    if isinstance(node, ast.Name):
        if node.id in bindings:
            return _possible_strings_binding(bindings[node.id])
        return set(), False

    if isinstance(node, (ast.List, ast.Tuple, ast.Set)):
        out = set()
        ok = True
        for elt in node.elts:
            vals, elt_ok = _possible_strings(elt, bindings)
            out |= vals
            ok = ok and elt_ok
        return out, ok

    if isinstance(node, ast.Dict):
        out = set()
        ok = True
        for val in node.values:
            vals, val_ok = _possible_strings(val, bindings)
            out |= vals
            ok = ok and val_ok
        return out, ok

    if isinstance(node, ast.BinOp) and isinstance(node.op, (ast.Add, ast.BitOr)):
        l_vals, l_ok = _possible_strings(node.left, bindings)
        r_vals, r_ok = _possible_strings(node.right, bindings)
        return l_vals | r_vals, l_ok and r_ok

    if isinstance(node, ast.IfExp):
        b_vals, b_ok = _possible_strings(node.body, bindings)
        e_vals, e_ok = _possible_strings(node.orelse, bindings)
        return b_vals | e_vals, b_ok and e_ok

    if isinstance(node, ast.ListComp):
        comp_bindings = dict(bindings)
        for gen in node.generators:
            for target_node in ast.walk(gen.target):
                if isinstance(target_node, ast.Name):
                    comp_bindings[target_node.id] = _UNRESOLVABLE
        return _possible_strings(node.elt, comp_bindings)

    if isinstance(node, ast.Call):
        # select({...}) -> union of all branch values.
        if (isinstance(node.func, ast.Name) and node.func.id == "select" and
                len(node.args) == 1 and not node.keywords):
            dict_node, dict_env = _resolve_dict(node.args[0], bindings)
            if dict_node is not None:
                return _possible_strings(dict_node, dict_env)
            return set(), False
        # DICT.get(key[, default]) -> union of all dict values and default.
        if (isinstance(node.func, ast.Attribute) and node.func.attr == "get"
                and not node.keywords and 1 <= len(node.args) <= 2):
            dict_node, dict_env = _resolve_dict(node.func.value, bindings)
            if dict_node is not None:
                vals, ok = _possible_strings(dict_node, dict_env)
                if len(node.args) == 2:
                    d_vals, d_ok = _possible_strings(node.args[1], bindings)
                    vals |= d_vals
                    ok = ok and d_ok
                return vals, ok
        return set(), False

    return set(), False


def _guaranteed_strings_binding(val):
    if isinstance(val, _Unresolvable):
        return set()
    if isinstance(val, _BoundExpr):
        return _guaranteed_strings(val.node, val.env)
    if isinstance(val, _AugBinding):
        if not val.is_add:
            return set()
        return (_guaranteed_strings_binding(val.left) |
                _guaranteed_strings_binding(val.right))
    return set()


def _guaranteed_strings(node, bindings):
    """Returns the set of strings guaranteed to be present in a Starlark list
    expression (for `deps`).

    Intersects branches of `select({...})` so a required dep placed in only
    one branch fails closed. Unknown/dynamic expressions yield an empty set.
    """
    if isinstance(node, (ast.List, ast.Tuple)):
        out = set()
        for elt in node.elts:
            val = _eval_str(elt, bindings)
            if val is not None:
                out.add(val)
        return out

    if isinstance(node, ast.Name):
        if node.id in bindings:
            return _guaranteed_strings_binding(bindings[node.id])
        return set()

    if isinstance(node, ast.BinOp) and isinstance(node.op, ast.Add):
        return (_guaranteed_strings(node.left, bindings) |
                _guaranteed_strings(node.right, bindings))

    if isinstance(node, ast.Call):
        if (isinstance(node.func, ast.Name) and node.func.id == "select" and
                len(node.args) == 1 and not node.keywords):
            dict_node, dict_env = _resolve_dict(node.args[0], bindings)
            if dict_node is None or not dict_node.values:
                return set()
            if any(k is None for k in dict_node.keys):
                return set()
            branch_sets = [
                _guaranteed_strings(val, dict_env)
                for val in dict_node.values
            ]
            return set.intersection(*branch_sets) if branch_sets else set()

    return set()


def _resolve_string_list_binding(val):
    if isinstance(val, _Unresolvable):
        return None
    if isinstance(val, _BoundExpr):
        return _resolve_string_list(val.node, val.env)
    if isinstance(val, _AugBinding):
        if not val.is_add:
            return None
        left = _resolve_string_list_binding(val.left)
        right = _resolve_string_list_binding(val.right)
        if left is not None and right is not None:
            return left + right
        return None
    return None


def _resolve_string_list(node, bindings):
    """Resolves a static list of strings (supporting `Name` and `+`), or
    returns None if any element or container cannot be resolved statically."""
    if isinstance(node, (ast.List, ast.Tuple)):
        out = []
        for elt in node.elts:
            val = _eval_str(elt, bindings)
            if val is None:
                return None
            out.append(val)
        return out
    if isinstance(node, ast.Name):
        if node.id in bindings:
            return _resolve_string_list_binding(bindings[node.id])
        return None
    if isinstance(node, ast.BinOp) and isinstance(node.op, ast.Add):
        left = _resolve_string_list(node.left, bindings)
        right = _resolve_string_list(node.right, bindings)
        if left is not None and right is not None:
            return left + right
        return None
    return None


class _BuildState:
    """Statement-order evaluation state for one BUILD file."""

    def __init__(self, path, package, files_set, read, sim_check_ok,
                 sim_check_err, on_call=None):
        self.path = path
        self.package = package
        self.files_set = files_set
        self.read = read
        self.sim_check_ok = sim_check_ok
        self.sim_check_err = sim_check_err
        self.on_call = on_call
        self.bindings = {}
        self.alias_group = {}
        self.next_alias_id = 1
        self.contained_names = {}
        self.cc_names = set(CC_TEST_RULES)
        self.sim_names = set(SIM_TEST_RULES)
        self.test_rule_names = set(KNOWN_TEST_RULES)
        self.problems = []
        self.perf_count = 0
        self.e2e_count = 0

    def clone_scope(self):
        copy = _BuildState(
            self.path, self.package, self.files_set, self.read,
            self.sim_check_ok, self.sim_check_err, on_call=self.on_call,
        )
        copy.bindings = dict(self.bindings)
        copy.alias_group = dict(self.alias_group)
        copy.next_alias_id = self.next_alias_id
        copy.contained_names = {
            k: set(v) for k, v in self.contained_names.items()
        }
        copy.cc_names = set(self.cc_names)
        copy.sim_names = set(self.sim_names)
        copy.test_rule_names = set(self.test_rule_names)
        return copy

    def merge_results(self, other):
        self.problems.extend(other.problems)
        self.perf_count += other.perf_count
        self.e2e_count += other.e2e_count

    def discard_rule_aliases(self, name):
        self.cc_names.discard(name)
        self.sim_names.discard(name)
        self.test_rule_names.discard(name)

    def alloc_alias_id(self):
        gid = self.next_alias_id
        self.next_alias_id += 1
        return gid

    def alias_members(self, name):
        gid = self.alias_group.get(name)
        if gid is None:
            return {name}
        return {k for k, v in self.alias_group.items() if v == gid}

    def invalidate_with_aliases(self, name, include_self=True,
                                include_contained=False):
        """Marks `name`'s alias group (and optionally embedded container refs)
        as `_UNRESOLVABLE`, returning all affected variable names."""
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
            self.bindings[var] = _UNRESOLVABLE
            self.discard_rule_aliases(var)
            affected.add(var)
        return affected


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


def _expr_ref_names(node):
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


def _container_ref_names(node):
    """Variable names embedded inside expressions that may hold or alias
    mutable containers (literals, BinOp, IfExp, comprehensions, Call)."""
    if isinstance(node, (ast.List, ast.Tuple, ast.Set, ast.Dict,
                         ast.ListComp, ast.SetComp, ast.DictComp,
                         ast.IfExp, ast.Call)):
        return _expr_ref_names(node)
    if isinstance(node, ast.BinOp) and isinstance(
        node.op, (ast.Add, ast.BitOr, ast.Mult)
    ):
        return (
            _container_ref_names(node.left) | _container_ref_names(node.right)
            | (_expr_ref_names(node.left)
               if isinstance(node.left, (ast.Name, ast.Subscript)) else set())
            | (_expr_ref_names(node.right)
               if isinstance(node.right, (ast.Name, ast.Subscript)) else set())
        )
    return set()


def _subscript_root_name(node):
    cur = node
    while isinstance(cur, ast.Subscript):
        cur = cur.value
    return cur.id if isinstance(cur, ast.Name) else None


def _apply_load(call, state):
    """Registers test-rule aliases introduced by a Starlark `load(...)` call."""
    for arg in call.args[1:]:
        if isinstance(arg, ast.Constant) and isinstance(arg.value, str):
            sym = arg.value
            if sym in CC_TEST_RULES:
                state.cc_names.add(sym)
                state.test_rule_names.add(sym)
            elif sym in SIM_TEST_RULES:
                state.sim_names.add(sym)
                state.test_rule_names.add(sym)
            elif sym in KNOWN_TEST_RULES or sym.endswith("_test"):
                state.test_rule_names.add(sym)
    for kw in call.keywords:
        if not (kw.arg and isinstance(kw.value, ast.Constant) and
                isinstance(kw.value.value, str)):
            continue
        orig = kw.value.value
        local = kw.arg
        state.discard_rule_aliases(local)
        state.bindings.pop(local, None)
        if orig in CC_TEST_RULES:
            state.cc_names.add(local)
            state.test_rule_names.add(local)
        elif orig in SIM_TEST_RULES:
            state.sim_names.add(local)
            state.test_rule_names.add(local)
        elif orig in KNOWN_TEST_RULES or orig.endswith("_test"):
            state.test_rule_names.add(local)


def _iter_calls_postorder(node):
    for child in ast.iter_child_nodes(node):
        yield from _iter_calls_postorder(child)
    if isinstance(node, ast.Call):
        yield node


def _walk_expr_calls(expr, state):
    """Checks all calls in `expr` in Starlark evaluation order (arguments
    before enclosing call) and applies any mutating method calls, returning
    the set of variable names modified."""
    modified = set()
    for call in _iter_calls_postorder(expr):
        if state.on_call is not None:
            state.on_call(call, state)
        elif isinstance(call.func, ast.Name) and call.func.id == "load":
            _apply_load(call, state)
        modified |= _apply_mutating_call(call, state)
    return modified


def _apply_assign(targets, value, state):
    snap_env = dict(state.bindings)
    prev_cc = set(state.cc_names)
    prev_sim = set(state.sim_names)
    prev_test = set(state.test_rule_names)

    alias_of = None
    if isinstance(value, ast.Name):
        alias_of = value.id
    elif isinstance(value, ast.Attribute):
        alias_of = value.attr

    alias_source = None
    if isinstance(value, ast.Name):
        alias_source = value.id
    elif isinstance(value, ast.Subscript):
        alias_source = _subscript_root_name(value)

    contained = _container_ref_names(value)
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
            state.bindings[tid] = _BoundExpr(value, snap_env)
            if shared_gid is not None:
                state.alias_group[tid] = shared_gid
            else:
                state.alias_group[tid] = state.alloc_alias_id()
            if contained:
                state.contained_names[tid] = set(contained)
            else:
                state.contained_names.pop(tid, None)
            state.discard_rule_aliases(tid)
            if alias_of:
                if alias_of in prev_cc:
                    state.cc_names.add(tid)
                    state.test_rule_names.add(tid)
                if alias_of in prev_sim:
                    state.sim_names.add(tid)
                    state.test_rule_names.add(tid)
                if alias_of in prev_test or alias_of.endswith("_test"):
                    state.test_rule_names.add(tid)
        elif isinstance(target, ast.Subscript):
            root = _subscript_root_name(target)
            if root:
                modified |= state.invalidate_with_aliases(
                    root, include_self=True, include_contained=True)
                inserted = _expr_ref_names(value)
                if inserted:
                    state.contained_names.setdefault(root, set()).update(
                        inserted)
        else:
            for node in ast.walk(target):
                if isinstance(node, ast.Name):
                    modified.add(node.id)
                    state.bindings[node.id] = _UNRESOLVABLE
                    state.alias_group[node.id] = state.alloc_alias_id()
                    state.contained_names.pop(node.id, None)
                    state.discard_rule_aliases(node.id)
    return modified


def _apply_aug_assign(target, op, value, state):
    snap_env = dict(state.bindings)
    modified = set()
    if isinstance(target, ast.Name):
        tid = target.id
        modified.add(tid)
        state.discard_rule_aliases(tid)
        if isinstance(op, (ast.Add, ast.BitOr)):
            prev = state.bindings.get(tid, _UNRESOLVABLE)
            state.bindings[tid] = _AugBinding(
                prev, _BoundExpr(value, snap_env),
                is_add=isinstance(op, ast.Add),
            )
            # In Starlark, `A += [...]` mutates a list in place, so any
            # variable aliased to `tid` (or embedded in an aliased container)
            # may observe the mutation.
            modified |= state.invalidate_with_aliases(
                tid, include_self=False, include_contained=True)
            inserted = _expr_ref_names(value)
            if inserted:
                state.contained_names.setdefault(tid, set()).update(inserted)
        else:
            modified |= state.invalidate_with_aliases(
                tid, include_self=True, include_contained=True)
    elif isinstance(target, ast.Subscript):
        root = _subscript_root_name(target)
        if root:
            modified |= state.invalidate_with_aliases(
                root, include_self=True, include_contained=True)
            inserted = _expr_ref_names(value)
            if inserted:
                state.contained_names.setdefault(root, set()).update(inserted)
    return modified


def _apply_mutating_call(expr, state):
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
        inserted |= _expr_ref_names(arg)
    for kw in expr.keywords:
        inserted |= _expr_ref_names(kw.value)
    if isinstance(func.value, ast.Name):
        target = func.value.id
        if target not in state.bindings and target not in state.alias_group:
            return set()
        if (method in ("append", "extend") and len(expr.args) == 1
                and not expr.keywords and target in state.bindings):
            snap_env = dict(state.bindings)
            state.bindings[target] = _AugBinding(
                state.bindings[target], _BoundExpr(expr.args[0], snap_env),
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
        root = _subscript_root_name(func.value)
        if root and (root in state.bindings or root in state.alias_group):
            modified = state.invalidate_with_aliases(
                root, include_self=True, include_contained=True)
            if inserted:
                state.contained_names.setdefault(root, set()).update(inserted)
            return modified
    return set()


def _walk_statements(stmts, state):
    """Evaluates BUILD statements in source order, returning names modified."""
    modified = set()
    for stmt in stmts:
        if isinstance(stmt, ast.Expr):
            modified |= _walk_expr_calls(stmt.value, state)
        elif isinstance(stmt, ast.Assign):
            for target in stmt.targets:
                modified |= _walk_expr_calls(target, state)
            modified |= _walk_expr_calls(stmt.value, state)
            modified |= _apply_assign(stmt.targets, stmt.value, state)
        elif isinstance(stmt, ast.AugAssign):
            modified |= _walk_expr_calls(stmt.target, state)
            modified |= _walk_expr_calls(stmt.value, state)
            modified |= _apply_aug_assign(
                stmt.target, stmt.op, stmt.value, state)
        elif isinstance(stmt, ast.AnnAssign):
            modified |= _walk_expr_calls(stmt.target, state)
            if stmt.value is not None:
                modified |= _walk_expr_calls(stmt.value, state)
                modified |= _apply_assign([stmt.target], stmt.value, state)
        elif isinstance(stmt, ast.For):
            modified |= _walk_expr_calls(stmt.iter, state)
            loop_state = state.clone_scope()
            for node in ast.walk(stmt.target):
                if isinstance(node, ast.Name):
                    loop_state.bindings[node.id] = _UNRESOLVABLE
                    loop_state.discard_rule_aliases(node.id)
                    modified.add(node.id)
            inner_mod = _walk_statements(stmt.body, loop_state)
            inner_mod |= _walk_statements(stmt.orelse, loop_state)
            state.merge_results(loop_state)
            for name in inner_mod:
                modified |= state.invalidate_with_aliases(
                    name, include_self=True)
        elif isinstance(stmt, ast.If):
            modified |= _walk_expr_calls(stmt.test, state)
            then_state = state.clone_scope()
            else_state = state.clone_scope()
            inner_mod = _walk_statements(stmt.body, then_state)
            inner_mod |= _walk_statements(stmt.orelse, else_state)
            state.merge_results(then_state)
            state.merge_results(else_state)
            for name in inner_mod:
                modified |= state.invalidate_with_aliases(
                    name, include_self=True)
        elif isinstance(stmt, ast.FunctionDef):
            fn_state = state.clone_scope()
            for arg in (stmt.args.posonlyargs + stmt.args.args +
                        stmt.args.kwonlyargs):
                fn_state.bindings[arg.arg] = _UNRESOLVABLE
                fn_state.discard_rule_aliases(arg.arg)
            if stmt.args.vararg:
                fn_state.bindings[stmt.args.vararg.arg] = _UNRESOLVABLE
            if stmt.args.kwarg:
                fn_state.bindings[stmt.args.kwarg.arg] = _UNRESOLVABLE
            _walk_statements(stmt.body, fn_state)
            state.merge_results(fn_state)
        else:
            modified |= _walk_expr_calls(stmt, state)
    return modified
