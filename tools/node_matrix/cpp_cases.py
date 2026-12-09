"""C++ GoogleTest case assertion, skip, fixture, and multi-host analysis.

Consumes parsed C++ translation units from `cpp_parse` to evaluate body
reachability, named-lambda closures, cross-unit free-function and fixture
method fixed points, transitive `#include` + paired `.cc` traversal, and
per-host test case verdicts (`_cpp_cases`, `_cpp_test_names`).
"""

import functools
import os
import re

from .cpp_parse import (
    CC_KEYWORDS,
    CC_NAMED_LAMBDA,
    CODE,
    HOSTS,
    _block_end,
    _cpp_calls,
    _cpp_file,
    _cpp_parse,
    _first_unconditional,
    _merge_cpp_parsed,
    _unconditional,
)

CC_TEST = re.compile(r"^\s*(TEST(?:_F|_P)?)\(\s*(\w+)\s*,\s*(\w+)\s*\)\s*\{",
                     re.MULTILINE)
# What makes a C++ test assert: a gtest assertion (EXPECT_EQ, ASSERT_THAT,
# EXPECT_DEATH, ...) or an explicit failure.
CC_ASSERTION = re.compile(r"\b(?:(?:EXPECT|ASSERT)_[A-Z_]+|FAIL|ADD_FAILURE"
                          r"(?:_AT)?)\s*\(")
# An assertion of a literal truth, which cannot fail: no assertion at all.
CC_LITERAL_TRUTH = re.compile(
    r"\b(?:EXPECT|ASSERT)_(?:TRUE\s*\(\s*(?:true|1)|FALSE\s*\(\s*(?:false|0))"
    r"\s*\)")
CC_SKIP = re.compile(r"\bGTEST_SKIP\s*\(")
CC_RETURN = re.compile(r"\breturn\b")


def _live(body):
    """The part of `body` that runs: up to its first unconditional return."""
    if "return" not in body:
        return body
    end = _first_unconditional(body, CC_RETURN)
    return body if end is None else body[:end]


def _without_named_lambdas(body):
    """`body` with the bodies of the lambdas it binds to a name blanked: a
    skip or assertion there is taken only through a call of that name."""
    if "[" not in body:
        return body
    for match in CC_NAMED_LAMBDA.finditer(body):
        end = _block_end(body, match.end()) - 1
        body = body[:match.end()] + " " * (end - match.end()) + body[end:]
    return body


def _local_lambdas(body):
    """{name: [lambda body]} for named lambdas declared inside `body`."""
    if "[" not in body:
        return {}
    found = {}
    for match in CC_NAMED_LAMBDA.finditer(body):
        name = match.group(1)
        if name in CC_KEYWORDS:
            continue
        found.setdefault(name, []).append(
            body[match.end():_block_end(body, match.end()) - 1])
    return found


def _skips(body, skips):
    if not skips and "GTEST_SKIP" not in body:
        return False
    lambdas = _local_lambdas(body)
    if lambdas:
        local = set(skips)
        changed = True
        while changed:
            changed = False
            for name, bodies in lambdas.items():
                if name not in local and any(_skips(b, local) for b in bodies):
                    local.add(name)
                    changed = True
        skips = local
        body = _without_named_lambdas(body)
    if "GTEST_SKIP" in body and _first_unconditional(body, CC_SKIP) is not None:
        return True
    if not skips:
        return False
    return any(name in skips and _unconditional(body, pos)
               for pos, name in _cpp_calls(body))


@functools.lru_cache(maxsize=16384)
def _body_assert_summary(body):
    """`(direct, calls)` for a C++ body without local lambdas, else `None`."""
    if _local_lambdas(body):
        return None
    live = _live(body)
    cleaned = CC_LITERAL_TRUTH.sub("", live)
    direct = bool(CC_ASSERTION.search(cleaned))
    calls = frozenset() if direct else frozenset(
        name for _, name in _cpp_calls(cleaned))
    return direct, calls


def _asserts(body, asserts):
    lambdas = _local_lambdas(body)
    if lambdas:
        local = set(asserts)
        changed = True
        while changed:
            changed = False
            for name, bodies in lambdas.items():
                if name not in local and all(
                        _asserts(b, local) for b in bodies):
                    local.add(name)
                    changed = True
        asserts = local
        body = _without_named_lambdas(body)
    body = _live(body)
    body = CC_LITERAL_TRUTH.sub("", body)
    return bool(CC_ASSERTION.search(body)) or (
        bool(asserts) and any(
            name in asserts for _, name in _cpp_calls(body)))


def _may_skip(body, may):
    """(offset, what) of the first statement of `body` that may skip: a
    GTEST_SKIP, or a call of a function in `may`; else None."""
    if not may and "GTEST_SKIP" not in body:
        return None
    lambdas = _local_lambdas(body)
    if lambdas:
        local = set(may)
        changed = True
        while changed:
            changed = False
            for name, bodies in lambdas.items():
                if name not in local and any(
                        _may_skip(b, local) is not None for b in bodies):
                    local.add(name)
                    changed = True
        may = local
    body = _without_named_lambdas(body)
    found = ([(m.start(), "GTEST_SKIP()") for m in CC_SKIP.finditer(body)]
             if "GTEST_SKIP" in body else [])
    if may:
        found += [(pos, f"{name}(), which may skip,")
                  for pos, name in _cpp_calls(body) if name in may]
    return min(found) if found else None


def _resolve_cpp_units(parsed_units):
    """Resolves out-of-line qualified definitions across `parsed_units`
    ([_cpp_parse]), returning per-unit `(free_defs, free_decls, methods,
    method_decls, set_ups)` plus the merged class inheritance map."""
    all_classes = set().union(*(u["classes"] for u in parsed_units))
    all_namespaces = set().union(*(u["namespaces"] for u in parsed_units))
    bases = {}
    resolved = []
    for u in parsed_units:
        free = {k: list(v) for k, v in u["free"].items()}
        methods = {c: {m: list(bs) for m, bs in ms.items()}
                   for c, ms in u["methods"].items()}
        set_ups = {c: list(bs) for c, bs in u["set_ups"].items()}
        for c, parents in u["bases"].items():
            bases.setdefault(c, []).extend(parents)
        for qual, name, body in u["out_of_line"]:
            if qual in all_classes or qual not in all_namespaces:
                methods.setdefault(qual, {}).setdefault(name, []).append(body)
                if name in ("SetUp", "SetUpTestSuite", "SetUpTestCase"):
                    set_ups.setdefault(qual, []).append(body)
            else:
                free.setdefault(name, []).append(body)
        resolved.append((free, u["free_decls"], methods, u["method_decls"],
                         set_ups))
    return resolved, bases


def _ancestors(cls, bases):
    """`cls` followed by its transitive base classes, cycle-safe."""
    order, seen = [], set()
    queue = [cls]
    while queue:
        cur = queue.pop(0)
        if cur in seen:
            continue
        seen.add(cur)
        order.append(cur)
        queue.extend(bases.get(cur, ()))
    return order


def _cpp_skips_and_asserts(parsed_units, need_skips=True, need_asserts=True):
    """Computes free-function and per-class method skip/assert sets across
    `parsed_units` (the test file first, then each reached file):
    - Free functions see only free functions (never class members). A free
      function declared without a body in a reached unit contributes an empty
      definition list so it cannot borrow another header's definition.
    - Class methods see free functions and methods of their own class and
      its transitive base classes (never unrelated classes)."""
    resolved, bases = _resolve_cpp_units(parsed_units)
    own_free = resolved[0][0]
    free_defs = {}
    for idx, (free, free_decls, _, _, _) in enumerate(resolved):
        for name, bodies in free.items():
            if idx == 0 or name not in own_free:
                free_defs.setdefault(name, []).append(bodies)
        for name in free_decls:
            if name not in free and (idx == 0 or name not in own_free):
                free_defs.setdefault(name, []).append([])

    own_methods = resolved[0][2]
    method_defs = {}  # (cls, name) -> [[bodies], ...]
    for idx, (_, _, methods, method_decls, _) in enumerate(resolved):
        for cls, ms in methods.items():
            own_cls = own_methods.get(cls, {})
            for name, bodies in ms.items():
                if idx == 0 or name not in own_cls:
                    method_defs.setdefault((cls, name), []).append(bodies)
        for cls, decls in method_decls.items():
            own_cls = own_methods.get(cls, {})
            cls_methods = methods.get(cls, {})
            for name in decls:
                if name not in cls_methods and (idx == 0 or name not in own_cls):
                    method_defs.setdefault((cls, name), []).append([])

    methods_by_cls = {}
    for cls, name in method_defs:
        methods_by_cls.setdefault(cls, []).append(name)

    all_classes = (set(bases) | set(methods_by_cls)
                   | {c for _, _, _, _, su in resolved for c in su})
    chain = {c: _ancestors(c, bases) for c in all_classes}

    free_skips, free_asserts = set(), set()
    method_skips_by_cls = {}   # cls -> set[name]
    method_asserts_by_cls = {}  # cls -> set[name]

    def visible_skips(cls):
        visible = set(free_skips)
        for anc in chain.get(cls, (cls,)):
            s = method_skips_by_cls.get(anc)
            if s:
                visible.update(s)
        return visible

    def visible_asserts(cls):
        # Nearest class in cls's inheritance chain that defines/declares m wins.
        visible = set(free_asserts)
        decided = set()
        for anc in chain.get(cls, (cls,)):
            names = methods_by_cls.get(anc)
            if not names:
                continue
            asserted = method_asserts_by_cls.get(anc, ())
            for m in names:
                if m not in decided:
                    decided.add(m)
                    if m in asserted:
                        visible.add(m)
        return visible

    def body_asserts(body, allowed):
        info = _body_assert_summary(body)
        if info is None:
            return _asserts(body, allowed)
        direct, calls = info
        return direct or (bool(allowed) and not calls.isdisjoint(allowed))

    changed = True
    while changed:
        changed = False
        for name, files in free_defs.items():
            if need_skips and name not in free_skips and any(
                    _skips(body, free_skips)
                    for bodies in files for body in bodies):
                free_skips.add(name)
                changed = True
            if need_asserts and name not in free_asserts and files and all(
                    any(body_asserts(body, free_asserts) for body in bodies)
                    for bodies in files):
                free_asserts.add(name)
                changed = True
        for cls, names in methods_by_cls.items():
            v_skips = visible_skips(cls) if need_skips else None
            v_asserts = visible_asserts(cls) if need_asserts else None
            c_skips = method_skips_by_cls.setdefault(cls, set())
            c_asserts = method_asserts_by_cls.setdefault(cls, set())
            for name in names:
                files = method_defs[(cls, name)]
                if need_skips and name not in c_skips and any(
                        _skips(body, v_skips)
                        for bodies in files for body in bodies):
                    c_skips.add(name)
                    v_skips.add(name)
                    changed = True
                if need_asserts and name not in c_asserts and files and all(
                        any(body_asserts(body, v_asserts) for body in bodies)
                        for bodies in files):
                    c_asserts.add(name)
                    v_asserts.add(name)
                    changed = True
    return (free_skips, free_asserts, visible_skips, visible_asserts,
            resolved, bases)


def _cpp_may_skip(parsed_units):
    """(free_may, visible_may_fn) of functions/methods that may skip at run
    time across `parsed_units`."""
    resolved, bases = _resolve_cpp_units(parsed_units)
    all_classes = (set(bases) | {c for _, _, ms, _, _ in resolved for c in ms}
                   | {c for _, _, _, _, su in resolved for c in su})
    chain = {c: _ancestors(c, bases) for c in all_classes}
    free_may = set()
    method_may_by_cls = {}

    def visible_may(cls):
        visible = set(free_may)
        for anc in chain.get(cls, (cls,)):
            s = method_may_by_cls.get(anc)
            if s:
                visible.update(s)
        return visible

    changed = True
    while changed:
        changed = False
        for free, _, methods, _, _ in resolved:
            for name, bodies in free.items():
                if name not in free_may and any(
                        _may_skip(b, free_may) is not None for b in bodies):
                    free_may.add(name)
                    changed = True
            for cls, ms in methods.items():
                v_may = visible_may(cls)
                c_may = method_may_by_cls.setdefault(cls, set())
                for name, bodies in ms.items():
                    if name not in c_may and any(
                            _may_skip(b, v_may) is not None for b in bodies):
                        c_may.add(name)
                        v_may.add(name)
                        changed = True
    return free_may, visible_may


def _fixtures(resolved, bases, skipping_for):
    """{fixture: why} of classes whose SetUp (or SetUpTestSuite)
    `skipping_for(cls, body)` holds for, or that derive from one that does."""
    found = {}
    for _, _, _, _, set_ups in resolved:
        for cls, bodies in set_ups.items():
            if any(skipping_for(cls, body) for body in bodies):
                found.setdefault(cls, f"fixture {cls}'s SetUp")
    changed = True
    while changed:
        changed = False
        for cls, parents in bases.items():
            parent = next((p for p in parents if p in found), None)
            if cls not in found and parent:
                found[cls] = found[parent]
                changed = True
    return found


def _cpp_units(text, path, sources, host):
    """[_cpp_file] of the test file `text` and of each file its quoted
    `#include`s reach (Sources.include, paired with any matching
    `.cc`/`.cpp`/`.cxx` implementation file via Sources.cpp_implementation)
    on `host`, the test file first. A file reached only through a guarded
    include has no sure part."""
    units, seen = [], set()
    empty_parsed = _cpp_parse("")

    def visit(file_path, unit, certain):
        impl_path = (sources.cpp_implementation(file_path)
                     if sources is not None and file_path is not None
                     else None)
        impl_unit = None
        if impl_path and impl_path not in seen:
            seen.add(impl_path)
            impl_unit = sources.cpp(impl_path, host)
        if impl_unit is not None:
            units.append({
                "includes": list(unit["includes"]),
                "sure": unit["sure"],
                "maybe": unit["maybe"],
                "sure_parsed": (
                    _merge_cpp_parsed(unit["sure_parsed"],
                                      impl_unit["sure_parsed"])
                    if certain else empty_parsed),
                "maybe_parsed": _merge_cpp_parsed(unit["maybe_parsed"],
                                                  impl_unit["maybe_parsed"]),
            })
        else:
            units.append(unit if certain else dict(
                unit, sure=" " * len(unit["sure"]), sure_parsed=empty_parsed))
        if sources is None or file_path is None:
            return
        for inc_path, inc_unit in ((file_path, unit), (impl_path, impl_unit)):
            if inc_unit is None:
                continue
            for name, state in inc_unit["includes"]:
                target = sources.include(inc_path, name)
                if target and target not in seen:
                    seen.add(target)
                    included = sources.cpp(target, host)
                    if included is not None:
                        visit(target, included, certain and state == CODE)

    if path is not None:
        seen.add(os.path.realpath(path))
    visit(path, _cpp_file(text, host), True)
    return units


def _host_cases(units):
    """({test name: why}, {guarded test names}) of the test file, the first
    of `units` (_cpp_units' for one host). Listed: each test compiled
    there that asserts (_cpp_skips_and_asserts) and is neither disabled
    (DISABLED_) nor always skipped (its body takes a GTEST_SKIP, or calls a
    function that does, in a statement that runs whenever the body runs, or
    its fixture's SetUp does, a guarded line read as compiled); why is ""
    when nothing in it may skip, else the first statement that may (a
    GTEST_SKIP, or a call of a function with one, under a condition or a
    loop), or its fixture's SetUp that may. A name listed with "" once is
    present.
    Guarded: the tests compiled there only under a condition the lint
    cannot decide."""
    _, free_asserts, _, visible_asserts, _, _ = _cpp_skips_and_asserts(
        [unit["sure_parsed"] for unit in units],
        need_skips=False, need_asserts=True)
    # A skip on a guarded line is read as compiled: always taken when its
    # statement runs whenever the body does.
    (free_skips, _, visible_skips, _, maybe_resolved,
     maybe_bases) = _cpp_skips_and_asserts(
         [unit["maybe_parsed"] for unit in units],
         need_skips=True, need_asserts=False)
    free_may, visible_may = _cpp_may_skip(
        [unit["maybe_parsed"] for unit in units])
    skipped = _fixtures(
        maybe_resolved, maybe_bases,
        lambda cls, body: _skips(body, visible_skips(cls)))
    may_fixtures = _fixtures(
        maybe_resolved, maybe_bases,
        lambda cls, body: _may_skip(body, visible_may(cls)) is not None)
    sure, maybe = units[0]["sure"], units[0]["maybe"]
    cases = {}
    for match in CC_TEST.finditer(sure):
        macro, suite, name = match.group(1), match.group(2), match.group(3)
        body = sure[match.end():_block_end(sure, match.end()) - 1]
        compiled = maybe[match.end():_block_end(maybe, match.end()) - 1]
        is_fixture = macro in ("TEST_F", "TEST_P")
        allowed_asserts = (visible_asserts(suite) if is_fixture
                           else free_asserts)
        allowed_skips = visible_skips(suite) if is_fixture else free_skips
        allowed_may = visible_may(suite) if is_fixture else free_may
        if (suite.startswith("DISABLED_") or name.startswith("DISABLED_")
                or (is_fixture and suite in skipped)
                or _skips(compiled, allowed_skips)
                or not _asserts(body, allowed_asserts)):
            continue
        skip = _may_skip(compiled, allowed_may)
        why = ""
        if skip:
            line = maybe.count("\n", 0, match.end() + skip[0]) + 1
            why = f"{skip[1]} on line {line} is conditional"
        elif is_fixture and suite in may_fixtures:
            why = f"{may_fixtures[suite]} may skip"
        if cases.get(name) != "":
            cases[name] = why
    guarded = {match.group(3) for match in CC_TEST.finditer(maybe)
               if not sure[match.start():match.end()].strip()}
    return cases, guarded


def _cpp_cases(text, path=None, sources=None):
    """{test name: (status, why)} of the C++ tests `text` defines, read on
    each of HOSTS (_host_cases): "present" when on every host a test of
    that name runs and nothing in it may skip; "may skip", with why, when
    on every host one runs but may skip at run time; "missing", with why,
    when on some host none runs: none is compiled there, or only under a
    condition the lint cannot decide. A test that never runs is not
    listed. `path` and `sources` (Sources) let it follow includes."""
    found, guarded = {}, {}
    for host in HOSTS:
        found[host], guarded[host] = _host_cases(
            _cpp_units(text, path, sources, host))
    cases = {}
    for name in set().union(*found.values(), *guarded.values()):
        absent = [host for host in HOSTS if name not in found[host]]
        if absent:
            cases[name] = ("missing", "; ".join(
                f"compiled on {host} only under a preprocessor condition "
                f"the lint cannot decide" if name in guarded[host] else
                f"none runs on {host}" for host in absent))
            continue
        why = next((found[host][name] for host in HOSTS
                    if found[host][name]), "")
        cases[name] = ("may skip", why) if why else ("present", "")
    return cases


def _cpp_test_names(text, path=None, sources=None):
    """The C++ tests of `text` that run on every host (_cpp_cases), whether
    or not they may skip at run time."""
    return {name for name, (status, _) in _cpp_cases(
        text, path, sources).items() if status != "missing"}
