"""Fail-closed Starlark AST evaluation and BUILD statement-order walker.

Evaluates static string, list, dict, and `select(...)` expressions in BUILD
files (`_possible_strings` unions branches for `tags`; `_guaranteed_strings`
intersects branches for `deps`) and extends `tools/build_ast_eval.py`'s shared
statement-order BUILD walker with `load(...)` and test-rule alias tracking
(`_BuildState`, `_walk_statements`).
"""

import ast

if __package__ and "." in __package__:
    from .. import build_ast_eval as _build_ast_eval
else:
    import build_ast_eval as _build_ast_eval

from .common import CC_TEST_RULES, KNOWN_TEST_RULES, SIM_TEST_RULES

_Unresolvable = _build_ast_eval.Unresolvable
_UNRESOLVABLE = _build_ast_eval.UNRESOLVABLE
_BoundExpr = _build_ast_eval.BoundExpr
_AugBinding = _build_ast_eval.AugBinding
MUTATING_METHODS = _build_ast_eval.MUTATING_METHODS
_eval_str_binding = _build_ast_eval.eval_str_binding
_eval_str = _build_ast_eval.eval_str
_expr_ref_names = _build_ast_eval.expr_ref_names
_container_ref_names = _build_ast_eval.container_ref_names
_subscript_root_name = _build_ast_eval.subscript_root_name
_iter_calls_postorder = _build_ast_eval.iter_calls_postorder
_walk_expr_calls = _build_ast_eval.walk_expr_calls
_apply_assign = _build_ast_eval.apply_assign
_apply_aug_assign = _build_ast_eval.apply_aug_assign
_apply_mutating_call = _build_ast_eval.apply_mutating_call


def _resolve_dict_binding(val, seen=frozenset()):
    if isinstance(val, _BoundExpr):
        if isinstance(val.node, ast.Dict):
            return val.node, val.env
        if (isinstance(val.node, ast.Name) and val.node.id in val.env and
                val.node.id not in seen):
            return _resolve_dict_binding(
                val.env[val.node.id], seen | {val.node.id})
    return None, None


def _resolve_dict(node, bindings, seen=frozenset()):
    if isinstance(node, ast.Dict):
        return node, bindings
    if isinstance(node, ast.Name) and node.id in bindings and node.id not in seen:
        return _resolve_dict_binding(bindings[node.id], seen | {node.id})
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


def _possible_strings_binding(val, seen=frozenset()):
    if isinstance(val, _Unresolvable):
        return set(), False
    if isinstance(val, _BoundExpr):
        return _possible_strings(val.node, val.env, seen)
    if isinstance(val, _AugBinding):
        l_vals, l_ok = _possible_strings_binding(val.left, seen)
        r_vals, r_ok = _possible_strings_binding(val.right, seen)
        return l_vals | r_vals, l_ok and r_ok
    return set(), False


def _possible_strings(node, bindings, seen=frozenset()):
    """Returns (set_of_strings, resolved_bool) for all string values a
    Starlark expression can produce (for `tags`).

    Unions branches of `select({...})`, dict `.get(...)` values, list
    concatenations, and conditionals so a tag appearing in any branch triggers
    the lint. Returns `(found_so_far, False)` when an opaque expression cannot
    be statically proven free of lane tags.
    """
    s = _eval_str(node, bindings, seen)
    if s is not None:
        return {s}, True

    if isinstance(node, ast.Name):
        if node.id in bindings and node.id not in seen:
            return _possible_strings_binding(
                bindings[node.id], seen | {node.id})
        return set(), False

    if isinstance(node, (ast.List, ast.Tuple, ast.Set)):
        out = set()
        ok = True
        for elt in node.elts:
            vals, elt_ok = _possible_strings(elt, bindings, seen)
            out |= vals
            ok = ok and elt_ok
        return out, ok

    if isinstance(node, ast.Dict):
        out = set()
        ok = True
        for val in node.values:
            vals, val_ok = _possible_strings(val, bindings, seen)
            out |= vals
            ok = ok and val_ok
        return out, ok

    if isinstance(node, ast.BinOp) and isinstance(node.op, (ast.Add, ast.BitOr)):
        l_vals, l_ok = _possible_strings(node.left, bindings, seen)
        r_vals, r_ok = _possible_strings(node.right, bindings, seen)
        return l_vals | r_vals, l_ok and r_ok

    if isinstance(node, ast.IfExp):
        b_vals, b_ok = _possible_strings(node.body, bindings, seen)
        e_vals, e_ok = _possible_strings(node.orelse, bindings, seen)
        return b_vals | e_vals, b_ok and e_ok

    if isinstance(node, ast.ListComp):
        comp_bindings = dict(bindings)
        for gen in node.generators:
            for target_node in ast.walk(gen.target):
                if isinstance(target_node, ast.Name):
                    comp_bindings[target_node.id] = _UNRESOLVABLE
        return _possible_strings(node.elt, comp_bindings, seen)

    if isinstance(node, ast.Call):
        # select({...}) -> union of all branch values.
        if (isinstance(node.func, ast.Name) and node.func.id == "select" and
                len(node.args) == 1 and not node.keywords):
            dict_node, dict_env = _resolve_dict(node.args[0], bindings, seen)
            if dict_node is not None:
                return _possible_strings(dict_node, dict_env, seen)
            return set(), False
        # DICT.get(key[, default]) -> union of all dict values and default.
        if (isinstance(node.func, ast.Attribute) and node.func.attr == "get"
                and not node.keywords and 1 <= len(node.args) <= 2):
            dict_node, dict_env = _resolve_dict(node.func.value, bindings, seen)
            if dict_node is not None:
                vals, ok = _possible_strings(dict_node, dict_env, seen)
                if len(node.args) == 2:
                    d_vals, d_ok = _possible_strings(
                        node.args[1], bindings, seen)
                    vals |= d_vals
                    ok = ok and d_ok
                return vals, ok
        return set(), False

    return set(), False


def _guaranteed_strings_binding(val, seen=frozenset()):
    if isinstance(val, _Unresolvable):
        return set()
    if isinstance(val, _BoundExpr):
        return _guaranteed_strings(val.node, val.env, seen)
    if isinstance(val, _AugBinding):
        if not val.is_add:
            return set()
        return (_guaranteed_strings_binding(val.left, seen) |
                _guaranteed_strings_binding(val.right, seen))
    return set()


def _guaranteed_strings(node, bindings, seen=frozenset()):
    """Returns the set of strings guaranteed to be present in a Starlark list
    expression (for `deps`).

    Intersects branches of `select({...})` so a required dep placed in only
    one branch fails closed. Unknown/dynamic expressions yield an empty set.
    """
    if isinstance(node, (ast.List, ast.Tuple)):
        out = set()
        for elt in node.elts:
            val = _eval_str(elt, bindings, seen)
            if val is not None:
                out.add(val)
        return out

    if isinstance(node, ast.Name):
        if node.id in bindings and node.id not in seen:
            return _guaranteed_strings_binding(
                bindings[node.id], seen | {node.id})
        return set()

    if isinstance(node, ast.BinOp) and isinstance(node.op, ast.Add):
        return (_guaranteed_strings(node.left, bindings, seen) |
                _guaranteed_strings(node.right, bindings, seen))

    if isinstance(node, ast.Call):
        if (isinstance(node.func, ast.Name) and node.func.id == "select" and
                len(node.args) == 1 and not node.keywords):
            dict_node, dict_env = _resolve_dict(node.args[0], bindings, seen)
            if dict_node is None or not dict_node.values:
                return set()
            if any(k is None for k in dict_node.keys):
                return set()
            branch_sets = [
                _guaranteed_strings(val, dict_env, seen)
                for val in dict_node.values
            ]
            return set.intersection(*branch_sets) if branch_sets else set()

    return set()


def _resolve_string_list_binding(val, seen=frozenset()):
    if isinstance(val, _Unresolvable):
        return None
    if isinstance(val, _BoundExpr):
        return _resolve_string_list(val.node, val.env, seen)
    if isinstance(val, _AugBinding):
        if not val.is_add:
            return None
        left = _resolve_string_list_binding(val.left, seen)
        right = _resolve_string_list_binding(val.right, seen)
        if left is not None and right is not None:
            return left + right
        return None
    return None


def _resolve_string_list(node, bindings, seen=frozenset()):
    """Resolves a static list of strings (supporting `Name` and `+`), or
    returns None if any element or container cannot be resolved statically."""
    if isinstance(node, (ast.List, ast.Tuple)):
        out = []
        for elt in node.elts:
            val = _eval_str(elt, bindings, seen)
            if val is None:
                return None
            out.append(val)
        return out
    if isinstance(node, ast.Name):
        if node.id in bindings and node.id not in seen:
            return _resolve_string_list_binding(
                bindings[node.id], seen | {node.id})
        return None
    if isinstance(node, ast.BinOp) and isinstance(node.op, ast.Add):
        left = _resolve_string_list(node.left, bindings, seen)
        right = _resolve_string_list(node.right, bindings, seen)
        if left is not None and right is not None:
            return left + right
        return None
    return None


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


class _BuildState(_build_ast_eval.BuildEvalState):
    """Statement-order evaluation state for one BUILD file."""

    def __init__(self, path, package, files_set, read, sim_check_ok,
                 sim_check_err, on_call=None):
        super().__init__()
        self.path = path
        self.package = package
        self.files_set = files_set
        self.read = read
        self.sim_check_ok = sim_check_ok
        self.sim_check_err = sim_check_err
        self.on_call = on_call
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
        self.copy_base_into(copy)
        copy.cc_names = set(self.cc_names)
        copy.sim_names = set(self.sim_names)
        copy.test_rule_names = set(self.test_rule_names)
        return copy

    def merge_results(self, other):
        self.problems.extend(other.problems)
        self.perf_count += other.perf_count
        self.e2e_count += other.e2e_count

    def merge_scope(self, other):
        self.merge_results(other)

    def discard_rule_aliases(self, name):
        self.cc_names.discard(name)
        self.sim_names.discard(name)
        self.test_rule_names.discard(name)

    def on_invalidate(self, name):
        self.discard_rule_aliases(name)

    def handle_call(self, call):
        if self.on_call is not None:
            self.on_call(call, self)
        elif isinstance(call.func, ast.Name) and call.func.id == "load":
            _apply_load(call, self)

    def on_assign_start(self, value):
        alias_of = None
        if isinstance(value, ast.Name):
            alias_of = value.id
        elif isinstance(value, ast.Attribute):
            alias_of = value.attr
        return (
            alias_of,
            set(self.cc_names),
            set(self.sim_names),
            set(self.test_rule_names),
        )

    def on_assign_name(self, tid, _value, ctx):
        alias_of, prev_cc, prev_sim, prev_test = ctx
        self.discard_rule_aliases(tid)
        if alias_of:
            if alias_of in prev_cc:
                self.cc_names.add(tid)
                self.test_rule_names.add(tid)
            if alias_of in prev_sim:
                self.sim_names.add(tid)
                self.test_rule_names.add(tid)
            if alias_of in prev_test or alias_of.endswith("_test"):
                self.test_rule_names.add(tid)


def _walk_statements(stmts, state):
    """Evaluates BUILD statements in source order, returning names modified."""
    return _build_ast_eval.walk_statements(
        stmts, state, branch_invalidate_contained=False)
