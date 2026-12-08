"""Checks that every bazel_dep in MODULE.bazel has a rationale comment above it.

    python3 tools/check_deps_listed.py   # from the workspace root

REQ-DEV-34: MODULE.bazel is the single source of truth for Bazel module
dependencies and their rationales. Every `bazel_dep(...)` call in the root
MODULE.bazel must have a contiguous `#` rationale comment block of at least 3
words directly above it (no blank line between the comment block and the call,
and no sharing one comment across consecutive `bazel_dep` calls).

Fails closed on syntax errors, `include(...)`, or `bazel_dep(...)` calls whose
`name` cannot be resolved statically. CI's lint job and tools/prepush.sh run it
through tools/source_lints.sh.
"""

import ast
import sys

MODULE = "MODULE.bazel"
MIN_RATIONALE_WORDS = 3


def _eval_str(node, bindings, seen=frozenset()):
    """Evaluates a static Starlark string expression, or None."""
    if isinstance(node, ast.Constant) and isinstance(node.value, str):
        return node.value
    if isinstance(node, ast.Name) and node.id in bindings and node.id not in seen:
        return _eval_str(bindings[node.id], bindings, seen | {node.id})
    if isinstance(node, ast.BinOp) and isinstance(node.op, ast.Add):
        left = _eval_str(node.left, bindings, seen)
        right = _eval_str(node.right, bindings, seen)
        if left is not None and right is not None:
            return left + right
    return None


def _parse_module_deps(module_text):
    """Returns ([(lineno, dep_name), ...], [error_lines]) from MODULE.bazel.

    Fails closed on syntax errors, `include(...)` calls (segments outside the
    root MODULE.bazel are not scanned), or `bazel_dep(...)` calls whose name
    cannot be resolved statically.
    """
    try:
        tree = ast.parse(module_text, filename=MODULE)
    except SyntaxError as exc:
        loc = f":{exc.lineno}" if exc.lineno else ""
        return [], [f"{MODULE}{loc}: cannot parse {MODULE}: {exc.msg}"]

    bindings = {}
    for stmt in tree.body:
        if isinstance(stmt, ast.Assign):
            for target in stmt.targets:
                if isinstance(target, ast.Name):
                    bindings[target.id] = stmt.value

    deps, errors = [], []
    for node in ast.walk(tree):
        if not (isinstance(node, ast.Call) and isinstance(node.func, ast.Name)):
            continue
        lineno = getattr(node, "lineno", 1)
        if node.func.id == "include":
            errors.append(
                f"{MODULE}:{lineno}: include() is not supported; declare "
                f"every bazel_dep in the root {MODULE}"
            )
            continue
        if node.func.id != "bazel_dep":
            continue
        name_node = next(
            (kw.value for kw in node.keywords if kw.arg == "name"),
            node.args[0] if node.args else None,
        )
        dep_name = _eval_str(name_node, bindings) if name_node is not None else None
        if not dep_name:
            errors.append(
                f"{MODULE}:{lineno}: bazel_dep() name must be a static string "
                f"literal"
            )
        else:
            deps.append((lineno, dep_name))
    deps.sort()
    return deps, errors


def _rationale_block(lines, lineno):
    """Returns contiguous `#` comment lines directly above 1-based `lineno`."""
    block = []
    idx = lineno - 2
    while idx >= 0 and lines[idx].lstrip().startswith("#"):
        block.append(lines[idx])
        idx -= 1
    block.reverse()
    return block


def _rationale_words(comment_lines):
    """Extracts alphanumeric word tokens from a `#` comment block."""
    words = []
    for line in comment_lines:
        body = line.lstrip().lstrip("#")
        words.extend(w for w in body.split() if any(ch.isalnum() for ch in w))
    return words


def bazel_deps(module_text):
    """The `name` argument of every bazel_dep call outside a comment."""
    deps, errors = _parse_module_deps(module_text)
    if errors:
        raise ValueError("; ".join(errors))
    return {name for _, name in deps}


def check(module_text):
    """Returns each problem as a diagnostic line."""
    deps, problems = _parse_module_deps(module_text)
    lines = module_text.splitlines()
    seen_lines = set()
    for lineno, dep_name in deps:
        if lineno in seen_lines:
            problems.append(
                f"{MODULE}:{lineno}: bazel_dep {dep_name} shares a line with "
                f"another bazel_dep; put each on its own line with a # rationale "
                f"comment"
            )
            continue
        seen_lines.add(lineno)
        block = _rationale_block(lines, lineno)
        if not block:
            problems.append(
                f"{MODULE}:{lineno}: bazel_dep {dep_name} has no # rationale "
                f"comment directly above it"
            )
            continue
        word_count = len(_rationale_words(block))
        if word_count < MIN_RATIONALE_WORDS:
            problems.append(
                f"{MODULE}:{lineno}: bazel_dep {dep_name} rationale comment has "
                f"{word_count} words (need at least {MIN_RATIONALE_WORDS})"
            )
    return problems


def main():
    with open(MODULE, encoding="utf-8") as f:
        module_text = f.read()
    problems = check(module_text)
    for problem in problems:
        print(problem)
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
