"""Bazel `BUILD` AST analysis for quarantined targets and test-source lanes.

Uses `tools/build_ast_eval.py`'s shared statement-order BUILD walker and
workspace-path normalizer to fail closed on `quarantine` targets, matches Bazel
labels with token boundaries in `TODO.md`, and maps test sources to Bazel
execution lanes (`rule_lane`, `test_source_lanes`).
"""

import ast
import os
import re

if __package__ and "." in __package__:
    from .. import build_ast_eval as _build_ast_eval
else:
    import build_ast_eval as _build_ast_eval

_MutatedBinding = _build_ast_eval.Unresolvable
_MUTATED = _build_ast_eval.UNRESOLVABLE
_BoundExpr = _build_ast_eval.BoundExpr
_AugBinding = _build_ast_eval.AugBinding
_MUTATING_METHODS = _build_ast_eval.MUTATING_METHODS
_subscript_root_name = _build_ast_eval.subscript_root_name
_eval_str_binding = _build_ast_eval.eval_str_binding
_eval_str = _build_ast_eval.eval_str
_expr_ref_names = _build_ast_eval.expr_ref_names
_container_ref_names = _build_ast_eval.container_ref_names
_iter_calls_postorder = _build_ast_eval.iter_calls_postorder
_apply_quarantine_mutating_call = _build_ast_eval.apply_mutating_call
_walk_quarantine_expr = _build_ast_eval.walk_expr_calls
_normalize_pkg_src = _build_ast_eval.normalize_src_path


def _parse_build_file(path, text):
    """(ast.Module | None, error_str | None) for a BUILD / BUILD.bazel file."""
    try:
        return ast.parse(text, filename=path), None
    except SyntaxError as exc:
        loc = f" (line {exc.lineno})" if exc.lineno else ""
        return None, f"{path}: cannot parse BUILD file: {exc.msg}{loc}"


def _build_calls(tree):
    """Yields every named function call in a BUILD AST in source order."""
    calls = [node for node in ast.walk(tree)
             if isinstance(node, ast.Call) and isinstance(node.func, ast.Name)]
    calls.sort(key=lambda n: (getattr(n, "lineno", 0),
                              getattr(n, "col_offset", 0)))
    return calls


def _literal_string(node):
    """Returns str if `node` is a string constant, else None."""
    if isinstance(node, ast.Constant) and isinstance(node.value, str):
        return node.value
    return None


def _literal_string_list(node):
    """Returns [str, ...] if `node` is a list/tuple of string constants,
    else None (non-literal expression)."""
    if not isinstance(node, (ast.List, ast.Tuple)):
        return None
    values = []
    for elt in node.elts:
        val = _literal_string(elt)
        if val is None:
            return None
        values.append(val)
    return values


def _is_static_value_binding(val, seen=frozenset()):
    if isinstance(val, _MutatedBinding):
        return False
    if isinstance(val, _BoundExpr):
        return _is_static_value(val.node, val.env, seen)
    if isinstance(val, _AugBinding):
        return (_is_static_value_binding(val.left, seen) and
                _is_static_value_binding(val.right, seen))
    if isinstance(val, ast.AST):
        return _is_static_value(val, {}, seen)
    return False


def _is_static_value(node, bindings, seen=frozenset()):
    """True when `node` evaluates purely from static literals/bindings."""
    if isinstance(node, ast.Constant):
        return True
    if isinstance(node, ast.Name):
        if node.id in bindings and node.id not in seen:
            return _is_static_value_binding(bindings[node.id], seen | {node.id})
        return False
    if isinstance(node, (ast.List, ast.Tuple, ast.Set)):
        return all(_is_static_value(e, bindings, seen) for e in node.elts)
    if isinstance(node, ast.Dict):
        return all(
            (k is not None and _is_static_value(k, bindings, seen) and
             _is_static_value(v, bindings, seen))
            for k, v in zip(node.keys, node.values)
        )
    if isinstance(node, ast.BinOp) and isinstance(node.op, (ast.Add, ast.BitOr)):
        return (_is_static_value(node.left, bindings, seen) and
                _is_static_value(node.right, bindings, seen))
    if isinstance(node, ast.IfExp):
        return (_is_static_value(node.body, bindings, seen) and
                _is_static_value(node.orelse, bindings, seen))
    return False


def _contains_string_constant_binding(val, target, seen=frozenset()):
    if isinstance(val, _MutatedBinding):
        return True
    if isinstance(val, _BoundExpr):
        return _contains_string_constant(val.node, target, val.env, seen)
    if isinstance(val, _AugBinding):
        return (_contains_string_constant_binding(val.left, target, seen) or
                _contains_string_constant_binding(val.right, target, seen))
    if isinstance(val, ast.AST):
        return _contains_string_constant(val, target, {}, seen)
    return False


def _contains_string_constant(node, target, bindings=None, seen=frozenset()):
    """Whether any static string value reachable from `node` (following
    statement-order bindings and `+` string concatenation) equals `target`,
    or fails closed when `node` references a mutated binding."""
    bindings = bindings or {}
    val = _eval_str(node, bindings, seen)
    if val is not None:
        return val == target
    if isinstance(node, ast.Name) and node.id in bindings and node.id not in seen:
        return _contains_string_constant_binding(
            bindings[node.id], target, seen | {node.id})
    return any(
        _contains_string_constant(child, target, bindings, seen)
        for child in ast.iter_child_nodes(node)
    )


class _QuarantineEvalState(_build_ast_eval.BuildEvalState):
    """Statement-order binding tracker for `quarantined_targets()`."""

    def __init__(self, package, build_path):
        super().__init__()
        self.package = package
        self.build_path = build_path
        self.targets = []

    def clone_scope(self):
        copy = _QuarantineEvalState(self.package, self.build_path)
        self.copy_base_into(copy)
        copy.targets = self.targets
        return copy

    def handle_call(self, call):
        _check_quarantine_call(call, self)

    def allow_aug_rhs(self, rhs_node):
        return _is_static_value(rhs_node, self.bindings)

    def mark_mutated(self, name, include_self=True, include_contained=True):
        return self.invalidate_with_aliases(
            name, include_self=include_self,
            include_contained=include_contained)


def _check_quarantine_call(call, state):
    if not isinstance(call.func, ast.Name):
        return
    kws = {kw.arg: kw.value for kw in call.keywords if kw.arg is not None}
    tags_node = kws.get("tags")
    is_quarantined = False
    if tags_node is not None:
        parsed_tags = _literal_string_list(tags_node)
        is_quarantined = (
            "quarantine" in parsed_tags if parsed_tags is not None
            else _contains_string_constant(tags_node, "quarantine",
                                           state.bindings))
    if not is_quarantined:
        is_quarantined = any(
            _contains_string_constant(kw.value, "quarantine", state.bindings)
            for kw in call.keywords if kw.arg is None
        )
    if not is_quarantined:
        return
    name = _literal_string(kws.get("name"))
    if name is None:
        name = f"<dynamic:line{getattr(call, 'lineno', 0)}>"
    sources = []
    non_literal_srcs = False
    if "srcs" in kws:
        parsed_srcs = _literal_string_list(kws["srcs"])
        if parsed_srcs is None:
            non_literal_srcs = True
        else:
            for src in parsed_srcs:
                norm = _normalize_pkg_src(state.package, src)
                if norm is not None:
                    sources.append(norm)
    if "main" in kws:
        main_src = _literal_string(kws["main"])
        if main_src is None:
            non_literal_srcs = True
        else:
            norm = _normalize_pkg_src(state.package, main_src)
            if norm is not None and norm not in sources:
                sources.append(norm)
    if ("srcs" not in kws and "main" not in kws and
            any(kw.arg is None for kw in call.keywords)):
        non_literal_srcs = True
    state.targets.append((f"//{state.package}:{name}", state.build_path,
                          sources, non_literal_srcs))


def _walk_quarantine_stmts(stmts, state):
    return _build_ast_eval.walk_statements(
        stmts, state, branch_invalidate_contained=True)


def _todo_mentions_label(text, label):
    """True when `text` names `label` as a whole Bazel target label token."""
    pattern = re.compile(
        r"(?<![\w./:@+-])" + re.escape(label) +
        r"(?![\w/@+-]|[.:](?=[\w/@+-]))"
    )
    return pattern.search(text) is not None


def quarantined_targets(files, read):
    """[(label, BUILD path, [source paths], has_non_literal_srcs)] of targets
    tagged quarantine."""
    targets = []
    for path in files:
        if os.path.basename(path) not in ("BUILD", "BUILD.bazel"):
            continue
        tree, _ = _parse_build_file(path, read(path))
        if tree is None:
            continue
        state = _QuarantineEvalState(os.path.dirname(path), path)
        _walk_quarantine_stmts(tree.body, state)
        targets.extend(state.targets)
    return targets


def rule_lane(rule_tags):
    """The Bazel lane of a test rule from its tags (docs/TESTING.md §9)."""
    if "manual" in rule_tags:
        return "soak"
    # Fail closed: if multiple lane tags appear on one rule, take the
    # costliest (highest rank) lane.
    for lane in ("perf", "e2e", "integration", "heavy"):
        if lane in rule_tags:
            return lane
    return "fast"


def test_source_lanes(files, read):
    """{source_path: {lane, ...}} for every non-quarantined test source."""
    lanes = {}
    for path in files:
        if os.path.basename(path) in ("BUILD", "BUILD.bazel"):
            tree, _ = _parse_build_file(path, read(path))
            if tree is None:
                continue
            package = os.path.dirname(path)
            for call in _build_calls(tree):
                if not call.func.id.endswith("_test"):
                    continue
                kws = {kw.arg: kw.value for kw in call.keywords
                       if kw.arg is not None}
                has_splat = any(kw.arg is None for kw in call.keywords)
                if "tags" in kws:
                    parsed_tags = _literal_string_list(kws["tags"])
                    if parsed_tags is None:
                        # Fail closed on non-literal tags (variable, select(),
                        # list concatenation, etc.).
                        lane = "unknown"
                    else:
                        rule_tags = set(parsed_tags)
                        if "quarantine" in rule_tags:
                            continue
                        lane = rule_lane(rule_tags)
                elif has_splat:
                    # `**kwargs` may pass lane/quarantine tags dynamically.
                    lane = "unknown"
                else:
                    lane = "fast"

                rel_srcs = []
                if "srcs" in kws:
                    parsed_srcs = _literal_string_list(kws["srcs"])
                    if parsed_srcs is not None:
                        rel_srcs.extend(parsed_srcs)
                if "main" in kws:
                    main_src = _literal_string(kws["main"])
                    if main_src is not None:
                        rel_srcs.append(main_src)
                for src in rel_srcs:
                    joined = _normalize_pkg_src(package, src)
                    if joined is not None:
                        lanes.setdefault(joined, set()).add(lane)
        elif path.startswith("controller_processor/rio/src/test/cpp/"):
            lanes.setdefault(path, set()).add("fast")
        elif (path.startswith(("studio/tests/", "studio/auto/tests/")) and
              re.search(r"\.test\.tsx?$", path)):
            lanes.setdefault(path, set()).add("fast")
    return lanes
