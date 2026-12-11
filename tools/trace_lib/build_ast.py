"""Bazel `BUILD` AST analysis for quarantined targets and test-source lanes.

Delegates Starlark parsing, statement-order binding/mutation tracking, string
evaluation, and path normalization to `tools/build_ast_eval.py`.
"""

import ast
import os
import re

from .. import build_ast_eval as _build_ast_eval

_parse_build_file = _build_ast_eval.parse_build_file
_normalize_pkg_src = _build_ast_eval.normalize_src_path


def _has_quarantine_tag(node, bindings):
    """True when `node` can evaluate to `"quarantine"` or references a mutated
    binding (fail closed)."""
    vals, ok = _build_ast_eval.eval_strings(node, bindings, mode="union")
    if "quarantine" in vals:
        return True
    return not ok and _build_ast_eval.references_unresolvable(node, bindings)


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

    def allow_aug_rhs(self, rhs_node):
        return _build_ast_eval.is_static_value(rhs_node, self.bindings)

    def handle_call(self, call):
        if not isinstance(call.func, ast.Name):
            return
        kws = {kw.arg: kw.value for kw in call.keywords if kw.arg is not None}
        tags_node = kws.get("tags")
        is_quarantined = (
            tags_node is not None and _has_quarantine_tag(tags_node, self.bindings)
        ) or any(
            _has_quarantine_tag(kw.value, self.bindings)
            for kw in call.keywords if kw.arg is None
        )
        if not is_quarantined:
            return
        name = _build_ast_eval.eval_str(kws.get("name"))
        if name is None:
            name = f"<dynamic:line{getattr(call, 'lineno', 0)}>"
        sources = []
        non_literal_srcs = False
        if "srcs" in kws:
            parsed_srcs = _build_ast_eval.eval_strings(kws["srcs"], mode="exact")
            if parsed_srcs is None:
                non_literal_srcs = True
            else:
                for src in parsed_srcs:
                    norm = _normalize_pkg_src(self.package, src)
                    if norm is not None:
                        sources.append(norm)
        if "main" in kws:
            main_src = _build_ast_eval.eval_str(kws["main"])
            if main_src is None:
                non_literal_srcs = True
            else:
                norm = _normalize_pkg_src(self.package, main_src)
                if norm is not None and norm not in sources:
                    sources.append(norm)
        if ("srcs" not in kws and "main" not in kws and
                any(kw.arg is None for kw in call.keywords)):
            non_literal_srcs = True
        self.targets.append((
            f"//{self.package}:{name}", self.build_path,
            sources, non_literal_srcs,
        ))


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
        _build_ast_eval.walk_statements(
            tree.body, state, branch_invalidate_contained=True)
        targets.extend(state.targets)
    return targets


def rule_lane(rule_tags):
    """The Bazel lane of a test rule from its tags (docs/TESTING.md §9)."""
    if "manual" in rule_tags:
        return "soak"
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
            calls = [
                n for n in ast.walk(tree)
                if isinstance(n, ast.Call) and isinstance(n.func, ast.Name)
            ]
            calls.sort(key=lambda n: (getattr(n, "lineno", 0),
                                      getattr(n, "col_offset", 0)))
            for call in calls:
                if not call.func.id.endswith("_test"):
                    continue
                kws = {kw.arg: kw.value for kw in call.keywords
                       if kw.arg is not None}
                has_splat = any(kw.arg is None for kw in call.keywords)
                if "tags" in kws:
                    parsed_tags = _build_ast_eval.eval_strings(
                        kws["tags"], mode="exact")
                    if parsed_tags is None:
                        lane = "unknown"
                    else:
                        rule_tags = set(parsed_tags)
                        if "quarantine" in rule_tags:
                            continue
                        lane = rule_lane(rule_tags)
                elif has_splat:
                    lane = "unknown"
                else:
                    lane = "fast"

                rel_srcs = []
                if "srcs" in kws:
                    parsed_srcs = _build_ast_eval.eval_strings(
                        kws["srcs"], mode="exact")
                    if parsed_srcs is not None:
                        rel_srcs.extend(parsed_srcs)
                if "main" in kws:
                    main_src = _build_ast_eval.eval_str(kws["main"])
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
