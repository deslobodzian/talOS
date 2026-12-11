"""BUILD statement-order walker and test-rule alias tracking for testing rules.

Delegates Starlark string/list/select evaluation and statement-order mutation
tracking to `tools/build_ast_eval.py`.
"""

import ast

from .. import build_ast_eval as _build_ast_eval
from .common import CC_TEST_RULES, KNOWN_TEST_RULES, SIM_TEST_RULES

_call_rule_name = _build_ast_eval.call_rule_name
_eval_str = _build_ast_eval.eval_str


def _is_test_rule(rule_name, test_rule_names):
    return bool(rule_name) and (
        rule_name in test_rule_names or rule_name.endswith("_test")
    )


def _possible_strings(node, bindings):
    return _build_ast_eval.eval_strings(node, bindings, mode="union")


def _guaranteed_strings(node, bindings):
    return _build_ast_eval.eval_strings(node, bindings, mode="intersection")


def _resolve_string_list(node, bindings):
    return _build_ast_eval.eval_strings(node, bindings, mode="exact")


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
        orig, local = kw.value.value, kw.arg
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

    def merge_scope(self, other):
        self.problems.extend(other.problems)
        self.perf_count += other.perf_count
        self.e2e_count += other.e2e_count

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
        alias_of = (value.id if isinstance(value, ast.Name)
                    else value.attr if isinstance(value, ast.Attribute)
                    else None)
        return (alias_of, set(self.cc_names), set(self.sim_names),
                set(self.test_rule_names))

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
