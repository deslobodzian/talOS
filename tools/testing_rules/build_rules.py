"""Bazel BUILD/`.bzl` tag rules (docs/TESTING.md §6.7, §8.2, §8.5).

Enforces:
- §6.7: `perf`-tagged targets depend unconditionally on
  `//talOS/process:host_qualification` (C++), use `StallMeter`, and record
  `"host_unqualified"` and `[HOST_UNQUALIFIED]` (`_check_perf_target`).
- §8.2: `e2e`/`soak` targets and `talos_sim_test` rules preserve failure
  artifacts under `TEST_UNDECLARED_OUTPUTS_DIR` (`_check_e2e_target`, `check`).
- §8.5 (REQ-DEV-46): `no_asan`, `no_tsan`, and `no_macos_sanitizer` literals in
  BUILD/`.bzl` files carry a prose reason comment and are never assembled from
  string fragments (`check_sanitizer_reasons`).
"""

import ast
import io
import os
import re
import tokenize

from .common import (
    CPP_SUFFIXES,
    HOST_QUALIFICATION_DEP,
    SHELL_SUFFIXES,
    SIM_CHECK_PATH,
    _is_build_file,
    _normalize_dep_label,
    _normalize_src_path,
    strip_cpp,
)
from .starlark import (
    _BuildState,
    _apply_load,
    _call_rule_name,
    _eval_str,
    _guaranteed_strings,
    _is_test_rule,
    _possible_strings,
    _resolve_string_list,
    _walk_statements,
)

STALL_METER_RE = re.compile(r"\bStallMeter\b")
HOST_UNQUALIFIED_MARKER = "[HOST_UNQUALIFIED]"
HOST_UNQUALIFIED_PROP = '"host_unqualified"'
UNDECLARED_OUTPUTS_ENV = "TEST_UNDECLARED_OUTPUTS_DIR"


def _docstring_nodes(tree):
    """Returns the set of ast.Constant nodes that serve as Python docstrings."""
    docs = set()
    for node in ast.walk(tree):
        if isinstance(node, (ast.Module, ast.ClassDef, ast.FunctionDef,
                             ast.AsyncFunctionDef)):
            if (node.body and isinstance(node.body[0], ast.Expr) and
                    isinstance(node.body[0].value, ast.Constant) and
                    isinstance(node.body[0].value.value, str)):
                docs.add(node.body[0].value)
    return docs


def _py_non_docstring_strings(tree):
    """Yields every non-docstring string constant value in a Python AST."""
    docs = _docstring_nodes(tree)
    for node in ast.walk(tree):
        if (isinstance(node, ast.Constant) and isinstance(node.value, str) and
                node not in docs):
            yield node.value


def _py_calls_sim_check_preservation(tree):
    """True when a Python module calls `sim_check.preserve_failure_artifacts`,
    `sim_check.check`, or an imported `preserve_failure_artifacts`."""
    sim_check_aliases = {"sim_check"}
    direct_helpers = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.ImportFrom):
            mod = node.module or ""
            if mod == "talOS.build" or mod.endswith(".build"):
                for alias in node.names:
                    if alias.name == "sim_check":
                        sim_check_aliases.add(alias.asname or alias.name)
            elif mod.endswith("sim_check"):
                for alias in node.names:
                    if alias.name in ("preserve_failure_artifacts", "check"):
                        direct_helpers.add(alias.asname or alias.name)
        elif isinstance(node, ast.Import):
            for alias in node.names:
                if alias.name == "sim_check" or alias.name.endswith(".sim_check"):
                    sim_check_aliases.add(alias.asname or alias.name)

    for node in ast.walk(tree):
        if not isinstance(node, ast.Call):
            continue
        func = node.func
        if isinstance(func, ast.Attribute):
            if func.attr == "preserve_failure_artifacts":
                if (isinstance(func.value, ast.Name) and
                        func.value.id in sim_check_aliases):
                    return True
            elif func.attr == "check":
                if (isinstance(func.value, ast.Name) and
                        func.value.id in sim_check_aliases):
                    return True
        elif isinstance(func, ast.Name) and func.id in direct_helpers:
            return True
    return False


def _sim_check_preserves_artifacts(files_set, read):
    """Verifies that talOS/build/sim_check.py itself preserves artifacts under
    TEST_UNDECLARED_OUTPUTS_DIR."""
    if SIM_CHECK_PATH not in files_set:
        return False, f"{SIM_CHECK_PATH}: missing from workspace"
    try:
        text = read(SIM_CHECK_PATH)
    except (OSError, UnicodeDecodeError) as exc:
        return False, f"{SIM_CHECK_PATH}: cannot read file: {exc}"
    try:
        tree = ast.parse(text, filename=SIM_CHECK_PATH)
    except SyntaxError as exc:
        return False, f"{SIM_CHECK_PATH}: cannot parse Python: {exc.msg}"
    has_env = any(
        UNDECLARED_OUTPUTS_ENV in s for s in _py_non_docstring_strings(tree)
    )
    fn_names = {
        node.name for node in tree.body if isinstance(node, ast.FunctionDef)
    }
    if not has_env or "preserve_failure_artifacts" not in fn_names:
        return (
            False,
            f"{SIM_CHECK_PATH}: must preserve failure artifacts under "
            f"{UNDECLARED_OUTPUTS_ENV} in preserve_failure_artifacts()",
        )
    return True, None


def _source_mentions_marker(path, text, marker, allow_sim_check=False):
    """Checks one source file for `marker` (outside comments & Python
    docstrings), and optionally for a sim_check preservation call.

    Returns (matched_bool, error_or_None).
    """
    if path.endswith(".py"):
        try:
            tree = ast.parse(text, filename=path)
        except SyntaxError as exc:
            return False, f"{path}:{exc.lineno or 1}: cannot parse Python: {exc.msg}"
        if any(marker in s for s in _py_non_docstring_strings(tree)):
            return True, None
        if allow_sim_check and _py_calls_sim_check_preservation(tree):
            return True, None
        return False, None

    if path.endswith(CPP_SUFFIXES + (".h", ".hpp")):
        no_comments = strip_cpp(text, strip_strings=False)
        return marker in no_comments, None

    if path.endswith(SHELL_SUFFIXES):
        for line in text.splitlines():
            code = line.split("#", 1)[0]
            if marker in code:
                return True, None
        return False, None

    # Generic fallback (e.g., JS/TS): strip C-style comments.
    no_comments = strip_cpp(text, strip_strings=False)
    return marker in no_comments, None


def _extract_target_sources(label, build_path, lineno, kws, package, bindings):
    """Returns ([workspace_relative_src, ...], error_or_None)."""
    srcs = []
    if "srcs" in kws:
        raw = _resolve_string_list(kws["srcs"], bindings)
        if raw is None:
            return [], (
                f"{build_path}:{lineno}: {label}: srcs must be statically "
                f"resolvable"
            )
        for item in raw:
            norm = _normalize_src_path(package, item)
            if norm is not None and norm not in srcs:
                srcs.append(norm)
    if "main" in kws:
        main_val = _eval_str(kws["main"], bindings)
        if main_val is None:
            return [], (
                f"{build_path}:{lineno}: {label}: main must be a static string"
            )
        norm = _normalize_src_path(package, main_val)
        if norm is not None and norm not in srcs:
            srcs.append(norm)
    if not srcs:
        return [], (
            f"{build_path}:{lineno}: {label}: declares no resolvable source "
            f"files"
        )
    return srcs, None


def _check_perf_target(label, build_path, lineno, is_cpp, kws, package,
                       bindings, files_set, read, default_srcs=None):
    """Checks a `perf`-tagged target against docs/TESTING.md §6.7."""
    problems = []

    if default_srcs and "srcs" not in kws and "main" not in kws:
        srcs, src_err = list(default_srcs), None
    else:
        srcs, src_err = _extract_target_sources(
            label, build_path, lineno, kws, package, bindings)
    if src_err:
        problems.append(src_err)
        return problems

    if not is_cpp:
        is_cpp = any(s.endswith(CPP_SUFFIXES) for s in srcs)

    if is_cpp:
        deps_node = kws.get("deps")
        guaranteed = (
            _guaranteed_strings(deps_node, bindings)
            if deps_node is not None else set()
        )
        normalized_deps = {
            _normalize_dep_label(package, d) for d in guaranteed
        }
        if HOST_QUALIFICATION_DEP not in normalized_deps:
            problems.append(
                f"{build_path}:{lineno}: {label} (perf) must unconditionally "
                f"depend on {HOST_QUALIFICATION_DEP} (docs/TESTING.md §6.7)"
            )

        has_stall_meter = False
        has_marker = False
        has_prop = False
        for src in srcs:
            if src not in files_set:
                problems.append(
                    f"{build_path}:{lineno}: {label} (perf) source {src} "
                    f"not found in workspace"
                )
                continue
            try:
                text = read(src)
            except (OSError, UnicodeDecodeError) as exc:
                problems.append(f"{src}: cannot read source: {exc}")
                continue
            code_only = strip_cpp(text, strip_strings=True)
            no_comments = strip_cpp(text, strip_strings=False)
            if STALL_METER_RE.search(code_only):
                has_stall_meter = True
            if HOST_UNQUALIFIED_MARKER in no_comments:
                has_marker = True
            if HOST_UNQUALIFIED_PROP in no_comments:
                has_prop = True
        if not has_stall_meter:
            problems.append(
                f"{build_path}:{lineno}: {label} (perf) must use StallMeter "
                f"in its source (docs/TESTING.md §6.7)"
            )
        if not has_marker or not has_prop:
            missing = []
            if not has_marker:
                missing.append(HOST_UNQUALIFIED_MARKER)
            if not has_prop:
                missing.append(HOST_UNQUALIFIED_PROP)
            problems.append(
                f"{build_path}:{lineno}: {label} (perf) must record "
                f"{' and '.join(missing)} on host stall (docs/TESTING.md §6.7)"
            )
        return problems

    # Non-C++ perf target: must record [HOST_UNQUALIFIED].
    has_marker = False
    for src in srcs:
        if src not in files_set:
            problems.append(
                f"{build_path}:{lineno}: {label} (perf) source {src} "
                f"not found in workspace"
            )
            continue
        try:
            text = read(src)
        except (OSError, UnicodeDecodeError) as exc:
            problems.append(f"{src}: cannot read source: {exc}")
            continue
        matched, err = _source_mentions_marker(
            src, text, HOST_UNQUALIFIED_MARKER)
        if err:
            problems.append(err)
        elif matched:
            has_marker = True
    if not has_marker:
        problems.append(
            f"{build_path}:{lineno}: {label} (perf) must record "
            f"{HOST_UNQUALIFIED_MARKER} on host stall (docs/TESTING.md §6.7)"
        )
    return problems


def _check_e2e_target(label, build_path, lineno, kws, package, bindings,
                      files_set, read, sim_check_ok, sim_check_err):
    """Checks an `e2e`- or `soak`-tagged target against docs/TESTING.md §8.2."""
    problems = []
    srcs, src_err = _extract_target_sources(
        label, build_path, lineno, kws, package, bindings)
    if src_err:
        problems.append(src_err)
        return problems

    uses_sim_check_src = SIM_CHECK_PATH in srcs
    own_srcs = [s for s in srcs if s != SIM_CHECK_PATH]
    if not own_srcs:
        # Target directly runs sim_check.py as its sole source.
        if not sim_check_ok:
            problems.append(
                f"{build_path}:{lineno}: {label} (e2e): {sim_check_err}"
            )
        return problems

    preserved = False
    delegated_to_sim_check = False
    for src in own_srcs:
        if src not in files_set:
            problems.append(
                f"{build_path}:{lineno}: {label} (e2e) source {src} "
                f"not found in workspace"
            )
            continue
        try:
            text = read(src)
        except (OSError, UnicodeDecodeError) as exc:
            problems.append(f"{src}: cannot read source: {exc}")
            continue
        direct, err = _source_mentions_marker(
            src, text, UNDECLARED_OUTPUTS_ENV, allow_sim_check=False)
        if err:
            problems.append(err)
            continue
        if direct:
            preserved = True
            continue
        if uses_sim_check_src:
            via_sim, err = _source_mentions_marker(
                src, text, UNDECLARED_OUTPUTS_ENV, allow_sim_check=True)
            if err:
                problems.append(err)
            elif via_sim:
                delegated_to_sim_check = True

    if delegated_to_sim_check and not sim_check_ok:
        problems.append(
            f"{build_path}:{lineno}: {label} (e2e) delegates to "
            f"{SIM_CHECK_PATH}, but {sim_check_err}"
        )
        return problems

    if not preserved and not delegated_to_sim_check:
        problems.append(
            f"{build_path}:{lineno}: {label} (e2e) must preserve failure "
            f"artifacts under {UNDECLARED_OUTPUTS_ENV} (directly or via "
            f"sim_check.preserve_failure_artifacts / sim_check.check; "
            f"docs/TESTING.md §8.2)"
        )
    return problems


def _check_call(call, state):
    if isinstance(call.func, ast.Name) and call.func.id == "load":
        _apply_load(call, state)
        return

    rule_name = _call_rule_name(call)
    lineno = getattr(call, "lineno", 1)
    kws = {kw.arg: kw.value for kw in call.keywords if kw.arg is not None}
    star_kwargs = [kw.value for kw in call.keywords if kw.arg is None]

    name_val = (
        _eval_str(kws["name"], state.bindings)
        if "name" in kws else None
    )
    target_name = name_val or f"<dynamic:line{lineno}>"
    label = (
        f"//{state.package}:{target_name}"
        if state.package else f"//:{target_name}"
    )

    is_sim_test = rule_name in state.sim_names
    if is_sim_test:
        # talos_sim_test implicitly tags its underlying py_test with "e2e"
        # and runs talOS/build/sim_check.py. Still fall through so dynamic
        # tags/**kwargs or explicit "perf" tags are checked.
        state.e2e_count += 1
        if not state.sim_check_ok:
            state.problems.append(
                f"{state.path}:{lineno}: {label} (talos_sim_test): "
                f"{state.sim_check_err}"
            )

    possible_tags = set()
    tags_resolved = True
    if "tags" in kws:
        t_vals, t_ok = _possible_strings(kws["tags"], state.bindings)
        possible_tags |= t_vals
        tags_resolved = tags_resolved and t_ok
    for kw_node in star_kwargs:
        k_vals, k_ok = _possible_strings(kw_node, state.bindings)
        possible_tags |= k_vals
        tags_resolved = tags_resolved and k_ok

    if not tags_resolved and _is_test_rule(rule_name, state.test_rule_names):
        state.problems.append(
            f"{state.path}:{lineno}: {label}: tags/kwargs on test rule "
            f"{rule_name} must be statically resolvable"
        )

    if "perf" in possible_tags:
        state.perf_count += 1
        default_srcs = [SIM_CHECK_PATH] if is_sim_test else None
        state.problems.extend(_check_perf_target(
            label, state.path, lineno, rule_name in state.cc_names, kws,
            state.package, state.bindings, state.files_set, state.read,
            default_srcs=default_srcs,
        ))

    if not is_sim_test and ("e2e" in possible_tags or "soak" in possible_tags):
        state.e2e_count += 1
        state.problems.extend(_check_e2e_target(
            label, state.path, lineno, kws, state.package, state.bindings,
            state.files_set, state.read, state.sim_check_ok,
            state.sim_check_err,
        ))


def check(files, read):
    """Returns (problems, stats) across the workspace's tracked files."""
    files_set = set(files)
    problems = []
    perf_count = 0
    e2e_count = 0

    sim_check_ok, sim_check_err = _sim_check_preserves_artifacts(
        files_set, read)

    for path in sorted(files):
        if not _is_build_file(path):
            continue
        try:
            text = read(path)
        except (OSError, UnicodeDecodeError) as exc:
            problems.append(f"{path}: cannot read BUILD file: {exc}")
            continue
        try:
            tree = ast.parse(text, filename=path)
        except SyntaxError as exc:
            loc = f":{exc.lineno}" if exc.lineno else ""
            problems.append(f"{path}{loc}: cannot parse BUILD file: {exc.msg}")
            continue

        package = os.path.dirname(path)
        state = _BuildState(
            path, package, files_set, read, sim_check_ok, sim_check_err,
            on_call=_check_call)
        _walk_statements(tree.body, state)
        problems.extend(state.problems)
        perf_count += state.perf_count
        e2e_count += state.e2e_count

    return problems, {"perf": perf_count, "e2e": e2e_count}


SANITIZER_OPT_OUTS = frozenset({"no_asan", "no_tsan", "no_macos_sanitizer"})
# A reason is prose: at least _REASON_MIN_WORDS words (runs of two or more
# letters), _REASON_MIN_LONG_WORDS of them different words of four or more
# letters, so `# a b c d e` and `# slow slow slow slow slow` say nothing.
# The tree's shortest, "~70 resolver starts; single-threaded; see above",
# has six and five.
_REASON_MIN_WORDS = 5
_REASON_MIN_LONG_WORDS = 3
# A string that is the first or last three or more characters of an
# opt-out ("no_", "_tsan") is a piece of one.
_OPT_OUT_FRAGMENTS = frozenset(
    piece for tag in SANITIZER_OPT_OUTS for i in range(3, len(tag))
    for piece in (tag[:i], tag[-i:]))
_PERCENT_SPEC_RE = re.compile(
    r"%(?:\([^)]*\))?[-#0 +]*\d*(?:\.\d+)?[a-zA-Z%]")
_FORMAT_FIELD_RE = re.compile(r"\{[^{}]*\}")
# A line of a tag list that holds no reason of its own: `tags = [`, a
# variable's `NAME = [`, or one string item.
_TAG_LIST_LINE_RE = re.compile(
    r'^\s*(?:\w+\s*[+]?=\s*\[|"[^"]*"\s*,?|\'[^\']*\'\s*,?)\s*$')


def _comments_by_line(path, text):
    """{line number: comment text} of a Starlark file; raises SyntaxError
    when it does not tokenize."""
    comments = {}
    try:
        tokens = list(tokenize.generate_tokens(io.StringIO(text).readline))
    except (tokenize.TokenError, IndentationError) as exc:
        raise SyntaxError(f"cannot tokenize: {exc}") from exc
    for token in tokens:
        if token.type == tokenize.COMMENT:
            comments[token.start[0]] = token.string.lstrip("#").strip()
    return comments


def _has_reason(comment):
    if comment is None:
        return False
    words = re.findall(r"[A-Za-z]{2,}", comment)
    return (len(words) >= _REASON_MIN_WORDS and
            len({w.lower() for w in words if len(w) >= 4}) >=
            _REASON_MIN_LONG_WORDS)


def _formatted_pattern(template, field_re):
    """(regex, has a literal character) for what a `%` or `.format`
    template can produce: each field matches anything."""
    parts = field_re.split(template)
    return ".*".join(re.escape(part) for part in parts), any(parts)


def _string_pattern(node):
    """(regex, has a literal character) for what a Starlark string
    expression can evaluate to; anything but a string literal, or a `+`,
    `%` or `.format` of literals, matches anything."""
    if isinstance(node, ast.Constant) and isinstance(node.value, str):
        return re.escape(node.value), bool(node.value)
    if isinstance(node, ast.BinOp) and isinstance(node.op, ast.Add):
        left, left_literal = _string_pattern(node.left)
        right, right_literal = _string_pattern(node.right)
        return left + right, left_literal or right_literal
    if (isinstance(node, ast.BinOp) and isinstance(node.op, ast.Mod) and
            isinstance(node.left, ast.Constant) and
            isinstance(node.left.value, str)):
        return _formatted_pattern(node.left.value, _PERCENT_SPEC_RE)
    if (isinstance(node, ast.Call) and
            isinstance(node.func, ast.Attribute) and
            node.func.attr == "format" and
            isinstance(node.func.value, ast.Constant) and
            isinstance(node.func.value.value, str)):
        return _formatted_pattern(node.func.value.value, _FORMAT_FIELD_RE)
    return ".*", False


def _builds_opt_out(node):
    """Whether an expression assembles a sanitizer opt-out tag from
    parts: a `+`, `%` or `.format` that can produce one, or a string that
    is a piece of one."""
    if isinstance(node, ast.Constant):
        return node.value in _OPT_OUT_FRAGMENTS
    if not (isinstance(node, ast.BinOp) and
            isinstance(node.op, (ast.Add, ast.Mod)) or
            isinstance(node, ast.Call)):
        return False
    pattern, literal = _string_pattern(node)
    return literal and any(
        re.fullmatch(pattern, tag, re.DOTALL) for tag in SANITIZER_OPT_OUTS)


def _reason_above(number, comments, lines):
    """The comment block directly above line `number`, past the lines of
    its tag list, joined into one text; None when there is none."""
    above = number - 1
    while above >= 1:
        if above in comments:
            if not lines[above - 1].strip().startswith("#"):
                return None  # a trailing comment is that line's own reason
            block = []
            while above >= 1 and above in comments and lines[
                    above - 1].strip().startswith("#"):
                block.insert(0, comments[above])
                above -= 1
            return " ".join(block)
        if not _TAG_LIST_LINE_RE.match(lines[above - 1]):
            return None
        above -= 1
    return None


def check_sanitizer_reasons(files, read):
    """docs/TESTING.md §8.5: a sanitizer opt-out tag (`no_asan`, `no_tsan`,
    `no_macos_sanitizer`) in a tracked BUILD, BUILD.bazel or .bzl file gives
    its reason, of _REASON_MIN_WORDS words or more (_has_reason), in a
    comment on its own line or directly above it: above it in its tag
    list, or above the `tags = [` (or `NAME = [`) that opens the list,
    with only other items between; a comment block wrapped over lines is read
    whole. A comment above the rule does not count: it describes the target,
    not the opt-out. A tag is written as its literal: a `+`, `%` or `.format`
    that can produce one, and a string that is its first or last three or more
    characters, are refused. Not seen: a tag built only from names holding
    its middle pieces, or through another call (`.lower()`). Returns
    (problems, number of opt-out tags read)."""
    problems = []
    seen = 0
    for path in sorted(files):
        if not (_is_build_file(path) or path.endswith(".bzl")):
            continue
        try:
            text = read(path)
        except (OSError, UnicodeDecodeError) as exc:
            problems.append(f"{path}: cannot read BUILD file: {exc}")
            continue
        try:
            tree = ast.parse(text, filename=path)
            comments = _comments_by_line(path, text)
        except SyntaxError as exc:
            loc = f":{exc.lineno}" if exc.lineno else ""
            problems.append(f"{path}{loc}: cannot parse BUILD file: {exc.msg}")
            continue
        lines = text.split("\n")
        built = set()
        for node in ast.walk(tree):
            if _builds_opt_out(node) and node.lineno not in built:
                built.add(node.lineno)
                problems.append(
                    f"{path}:{node.lineno}: builds a sanitizer opt-out tag "
                    "from parts: write \"no_asan\", \"no_tsan\" or "
                    "\"no_macos_sanitizer\" as that literal, with its "
                    "reason (docs/TESTING.md §8.5)")
            if not (isinstance(node, ast.Constant) and
                    node.value in SANITIZER_OPT_OUTS):
                continue
            seen += 1
            number = node.lineno
            if _has_reason(comments.get(number)) or _has_reason(
                    _reason_above(number, comments, lines)):
                continue
            problems.append(
                f"{path}:{number}: \"{node.value}\" gives no reason: put "
                "why the test cannot run under that sanitizer, in "
                f"{_REASON_MIN_WORDS} words or more, in a comment on its "
                "line or directly above it (docs/TESTING.md §8.5)")
    return problems, seen
