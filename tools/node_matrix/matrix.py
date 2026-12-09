"""Workspace source cache, parity verification, matrix check, and baselines.

Combines C++ (`cpp_parse`, `cpp_cases`) and Python (`py_analysis`) analyzers
through the cross-file `Sources` cache, enforces `matrix: role`, `matrix: n/a`,
and `matrix: parity` comment directives (`scenario_steps`, `parity_claims`),
evaluates one test file's matrix (`check`), and checks shrink-only baselines
(`read_baseline`, `stale_entries`).
"""

import ast
import os
import re

from .common import (
    CASES,
    FUNCTION,
    MAY_SKIP,
    PYTHON_EXEMPT,
    SKIPS,
    MatrixError,
    _is_skip_node,
    _repository_root,
    callee,
    own_nodes,
    read,
    reason,
    snake,
)
from .cpp_cases import _cpp_cases, _cpp_test_names
from .cpp_parse import _cpp_file
from .py_analysis import _py_imports, _py_module_analysis, _python_test_names

# Directives are whole-line comments, so a string or docstring that quotes
# one is not read as one.
ROLE = re.compile(r"^[ \t]*(?://|#)[ \t]*matrix:[ \t]*role[ \t]+(\w+)(.*)$",
                  re.MULTILINE)
NOT_APPLICABLE = re.compile(
    r"^[ \t]*(?://|#)[ \t]*matrix:[ \t]*n/a[ \t]+(\d+(?:[ \t]*,[ \t]*\d+)*)"
    r"(.*)$", re.MULTILINE)
PARITY = re.compile(r"^[ \t]*#[ \t]*matrix:[ \t]*parity\b(.*)$",
                    re.MULTILINE)
PARITY_CLAIM = re.compile(
    r"^[ \t]+(\d+)[ \t]+([\w./-]+\.cc)[ \t]+"
    r"(\"[^\"]+\"(?:[ \t]*,[ \t]*\"[^\"]+\")*)[ \t]*$")
# A parity run compares the listed topics and outputs at every tick (each
# boundary of the node's period) and at each step's end (talos.parity), not
# a constructor or an allocation count.
NOT_PARITY = {9: "construction", 12: "allocation"}


class Sources:
    """The files a test reaches outside itself, read from `workspace`: the
    headers its quoted `#include`s name and the modules its imports name.
    A name resolves to the first existing file among: (an include) the
    including file's directory; then the root of the Bazel repository the
    file is in (_repository_root) and the workspace. A file outside the
    workspace, or none, resolves to None and is not followed."""

    def __init__(self, workspace):
        self.workspace = os.path.realpath(workspace)
        self.texts, self.summaries, self.units, self.py_mods = {}, {}, {}, {}
        self._impls, self._includes, self._repo_roots = {}, {}, {}

    def text(self, path):
        if path not in self.texts:
            try:
                self.texts[path] = read(path)
            except (OSError, UnicodeDecodeError):
                self.texts[path] = None
        return self.texts[path]

    def cpp(self, path, host):
        """_cpp_file of the C++ file `path` on `host`, or None."""
        text = self.text(path)
        if text is None:
            return None
        key = ((path, host) if ("__linux__" in text or "__APPLE__" in text)
               else (path, None))
        if key not in self.units:
            self.units[key] = _cpp_file(text, host)
        return self.units[key]

    def cpp_implementation(self, header):
        """Paired C++ source file (`.cc`, `.cpp`, `.cxx`) beside `header`,
        or None."""
        if header not in self._impls:
            stem, ext = os.path.splitext(header)
            if ext not in (".h", ".hh", ".hpp", ".hxx"):
                self._impls[header] = None
            else:
                self._impls[header] = self._first(
                    stem + suffix for suffix in (".cc", ".cpp", ".cxx"))
        return self._impls[header]

    def _first(self, candidates):
        for candidate in candidates:
            real = os.path.realpath(candidate)
            if os.path.isfile(real) and os.path.commonpath(
                    [self.workspace, real]) == self.workspace:
                return real
        return None

    def _roots(self, path):
        real = os.path.realpath(path)
        if real not in self._repo_roots:
            self._repo_roots[real] = [
                _repository_root(self.workspace, real), self.workspace]
        return self._repo_roots[real]

    def include(self, includer, name):
        """The file `#include "name"` in `includer` reads, or None."""
        if os.path.isabs(name):
            return None
        key = (includer, name)
        if key not in self._includes:
            self._includes[key] = self._first(
                os.path.join(root, name) for root in
                [os.path.dirname(os.path.realpath(includer))]
                + self._roots(includer))
        return self._includes[key]

    def module(self, importer, dotted, level=0):
        """The file of module `dotted` (relative `level` dots up) imported
        by `importer`, or None."""
        parts = dotted.split(".") if dotted else []
        if level:
            base = os.path.dirname(os.path.realpath(importer))
            for _ in range(level - 1):
                base = os.path.dirname(base)
            bases = [base]
        else:
            bases = self._roots(importer)
        if not parts and not level:
            return None
        return self._first(
            candidate for base in bases for candidate in (
                os.path.join(base, *parts) + ".py",
                os.path.join(base, *parts, "__init__.py")))

    def py_module(self, path):
        """(tree, imported_symbols, imported_modules, classes) of Python file
        `path`, or None if unreadable or unparsable."""
        if path not in self.py_mods:
            self.py_mods[path] = None
            text = self.text(path)
            if text is not None:
                try:
                    tree = ast.parse(text.removeprefix("\ufeff"))
                except SyntaxError:
                    return None
                imported, modules = _py_imports(tree, path, self)
                classes = {n.name: n for n in tree.body
                           if isinstance(n, ast.ClassDef)}
                self.py_mods[path] = (tree, imported, modules, classes)
        return self.py_mods[path]

    def summary(self, path):
        """({functions that assert}, {functions that always skip},
        {functions that may skip}) among the module-level functions of the
        Python file `path`; empty for a file that cannot be read or parsed,
        or while it is being read (an import cycle)."""
        if path not in self.summaries:
            self.summaries[path] = (set(), set(), set())
            info = self.py_module(path)
            if info is None:
                return self.summaries[path]
            tree = info[0]
            _, skips, any_skips, asserts, _, _, _, _, _, _ = (
                _py_module_analysis(tree, path, self))
            top = {node.name for node in tree.body if isinstance(
                node, (ast.FunctionDef, ast.AsyncFunctionDef))}
            self.summaries[path] = (asserts & top, skips & top,
                                    any_skips & top)
        return self.summaries[path]


def binding(scope, name, before):
    """How `scope` (a function or the module) binds `name`: None when it
    does not, else the list literal its last assignment before line
    `before` gives it, or False when that is not readable (a parameter, a
    non-assignment binding or a non-literal value)."""
    if isinstance(scope, FUNCTION):
        args = scope.args
        if name in {a.arg for a in (*args.posonlyargs, *args.args,
                                    *args.kwonlyargs, args.vararg,
                                    args.kwarg) if a}:
            return False
    bound = []
    for node in own_nodes(scope):
        if isinstance(node, ast.Name) and node.id == name and isinstance(
                node.ctx, ast.Store):
            bound.append(node)
    if not bound:
        return None
    values = {}
    for node in own_nodes(scope):
        if isinstance(node, ast.Assign) and any(
                isinstance(t, ast.Name) and t.id == name
                for t in node.targets):
            values[node.lineno] = node.value
    # Module-level names are read when the test runs, after the module.
    lines = [n.lineno for n in bound
             if not isinstance(scope, FUNCTION) or n.lineno < before]
    if not lines:
        return False
    value = values.get(max(lines))
    return value if isinstance(value, (ast.List, ast.Tuple)) else False


def scenario_steps(text):
    """The step names of the scenarios `text` passes to
    assert_same_behaviour (its fifth argument or `scenario=`): a list
    literal there, or a name the calling function, an enclosing one or the
    module last assigned one, resolved as Python does; None when the file
    has no such call. Returned with [why] for each call whose steps it
    does not count: one in a skipped test (a skip decorator on it or its
    class, or a skipTest call in it), whose steps never run, and one whose
    scenario is no such literal (built from another, say), whose steps
    cannot be read."""
    try:
        tree = ast.parse(text.removeprefix("\ufeff"))
    except SyntaxError as error:
        raise MatrixError(f"cannot parse the file: {error}")
    parents = {child: node for node in ast.walk(tree)
               for child in ast.iter_child_nodes(node)}
    steps, unread = None, []
    for call in ast.walk(tree):
        if not (isinstance(call, ast.Call)
                and callee(call) == "assert_same_behaviour"):
            continue
        enclosing = []
        node = call
        while node in parents:
            node = parents[node]
            enclosing.append(node)
        steps = steps or set()
        skipped = [node for scope in enclosing
                   for node in getattr(scope, "decorator_list", ())
                   if callee(node) in SKIPS]
        skipped += [node for scope in enclosing
                    if isinstance(scope, FUNCTION)
                    for node in own_nodes(scope)
                    if _is_skip_node(node)]
        if skipped:
            unread.append(f"line {call.lineno} is in a test skipped at line "
                          f"{min(n.lineno for n in skipped)}")
            continue
        scenario = next((k.value for k in call.keywords
                         if k.arg == "scenario"),
                        call.args[4] if len(call.args) > 4 else None)
        if isinstance(scenario, ast.Name):
            name, scenario = scenario.id, None
            for scope in [s for s in enclosing
                          if isinstance(s, (*FUNCTION, ast.Module))]:
                if (found := binding(scope, name, call.lineno)) is not None:
                    scenario = found or None
                    break
        if not isinstance(scenario, (ast.List, ast.Tuple)):
            unread.append(f"line {call.lineno}'s scenario is not a list "
                          f"literal or a name the test or its module "
                          f"assigns one")
            continue
        steps.update(step.elts[0].value for step in scenario.elts
                     if isinstance(step, ast.Tuple) and step.elts
                     and isinstance(step.elts[0], ast.Constant)
                     and isinstance(step.elts[0].value, str))
    return steps, unread


def parity_claims(text, role, sibling, path=None, sources=None):
    """{case: detail} from a Python test's `matrix: parity` comments, each
    checked; `sibling(name)` is the text of a file beside the test, or None;
    `path` and `sources` let the C++ file's includes be followed.
    Raises MatrixError naming the case of a claim that does not hold."""
    claims = {}
    steps_run = unread = None
    for match in PARITY.finditer(text):
        claim = PARITY_CLAIM.match(match.group(1))
        if not claim:
            raise MatrixError(
                f"matrix: parity{match.group(1)}: expected "
                f'\'parity <case> <C++ test file> "<step>"[, "<step>"]\'')
        case, cc_file = int(claim.group(1)), claim.group(2)
        steps = re.findall(r'"([^"]+)"', claim.group(3))
        if case in NOT_PARITY:
            raise MatrixError(f"matrix: parity {case}: a parity run does not "
                              f"compare {NOT_PARITY[case]}")
        if case not in CASES[role]:
            raise MatrixError(f"matrix: parity {case}: not a case of the "
                              f"{role} role")
        if unread is None:
            try:
                steps_run, unread = scenario_steps(text)
            except MatrixError as error:
                raise MatrixError(f"matrix: parity {case}: {error}")
        if steps_run is None:
            raise MatrixError(f"matrix: parity {case}: the file runs no "
                              f"talos.parity assert_same_behaviour")
        cc_text = sibling(cc_file)
        if cc_text is None:
            raise MatrixError(f"matrix: parity {case}: no C++ test file "
                              f"{cc_file}")
        name = CASES[role][case]
        cc_path = path and os.path.join(os.path.dirname(path), cc_file)
        if name not in _cpp_test_names(cc_text, cc_path, sources):
            raise MatrixError(f"matrix: parity {case}: {cc_file} has no "
                              f"test {name}")
        for step in steps:
            if step not in steps_run:
                raise MatrixError(
                    f"matrix: parity {case}: no step {step!r} in a scenario "
                    f"an assert_same_behaviour call runs"
                    + "".join(f"; not counted: {why}" for why in unread))
        claims.setdefault(case, (f"{cc_file} {name}", []))[1].extend(steps)
    return {case: f"{test}; steps " + ", ".join(repr(s) for s in steps)
            for case, (test, steps) in claims.items()}


def check(text, lang, role, sibling=lambda name: None, path=None,
          sources=None):
    """(role, {case: (status, detail)}) for one test file's text, `role`
    being the package's inferred role: status is "present", "may skip"
    (a case of MAY_SKIP whose test runs but may skip at run time), "n/a",
    "parity" or "missing"; detail is the case's name in `lang` (with why it
    may skip, or why it is missing when a test of that name exists), the
    n/a reason or the parity claim. `sibling(name)` reads a file beside the
    test (None when there is none), for a parity claim's C++ test; `path`,
    the test file's, and `sources` (Sources) let helpers in the files it
    includes or imports be followed. Raises MatrixError for a role override
    or a parity claim the rules refuse."""
    text = text.removeprefix("\ufeff")
    if lang == "py":
        cases = {name: ("present", "")
                 for name in _python_test_names(text, path, sources)}
    else:
        cases = _cpp_cases(text, path, sources)
    names = {name for name, (status, _) in cases.items()
             if status != "missing"}
    for match in ROLE.finditer(text):
        override, why = match.group(1), reason(match.group(2))
        if override not in CASES:
            raise MatrixError(f"unknown matrix role {override!r}")
        if not why:
            raise MatrixError(f"matrix: role {override} gives no reason")
        if role == "actuator" and override != "actuator":
            raise MatrixError(
                f"matrix: role {override} on an actuator node: its sources "
                f"construct an output device")
        if override == "hosted" and names:
            raise MatrixError("matrix: role hosted in a file that defines "
                              "tests")
        role = override
    not_applicable = {}
    for match in NOT_APPLICABLE.finditer(text):
        for case in re.findall(r"\d+", match.group(1)):
            not_applicable[int(case)] = reason(match.group(2))
    parity = {}
    if lang == "py":
        for case, why in PYTHON_EXEMPT.items():
            not_applicable.setdefault(case, why)
        parity = parity_claims(text, role, sibling, path, sources)
    result = {}
    for case, name in CASES[role].items():
        name = f"test_{snake(name)}" if lang == "py" else name
        status, why = cases.get(name, ("missing", ""))
        if status == "may skip":
            why = f"may skip at run time: {why}"
        if status == "present":
            result[case] = ("present", name)
        elif status == "may skip" and case in MAY_SKIP:
            result[case] = ("may skip", f"{name} ({why})")
        elif case in parity:
            result[case] = ("parity", parity[case])
        elif not_applicable.get(case):
            result[case] = ("n/a", not_applicable[case])
        elif case in not_applicable:
            result[case] = ("missing", f"{name} (n/a without a reason)")
        else:
            result[case] = ("missing", f"{name} ({why})" if why else name)
    return role, result


def read_baseline(text):
    """{(path, case)} from baseline lines `<path> <case> [<case>...]`."""
    text = text.removeprefix("\ufeff")
    entries = set()
    for number, line in enumerate(text.splitlines(), 1):
        fields = line.split("#", 1)[0].split()
        if not fields:
            continue
        if len(fields) < 2 or not all(f.isdigit() for f in fields[1:]):
            raise MatrixError(f"baseline line {number}: expected "
                              f"'<path> <case> [<case>...]', got {line!r}")
        entries.update((fields[0], int(case)) for case in fields[1:])
    return entries


def stale_entries(baseline, missing, checked, exists):
    """Baseline entries that no longer hold: the path was checked and the
    case is not missing, or the path no longer exists."""
    return sorted(entry for entry in baseline - missing
                  if entry[0] in checked or not exists(entry[0]))
