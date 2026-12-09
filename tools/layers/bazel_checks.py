"""Bazel dependency-graph layer checks, controls, query rendering, and backend.

Enforces ARCHITECTURE.md "Layers" and "Allowed dependencies" (REQ-CONTRACT-15,
REQ-CONTRACT-16), RULES.md 2 structural visibility/direct-dep isolation
(REQ-SAFE-27), REQ-SAFE-35 offline Studio viewer isolation, standalone robot
repository Bazel checks, and fail-closed blindness controls (`run_controls`,
`run_standalone_controls`).
"""

import json
import os
import re
import subprocess
import sys
import xml.etree.ElementTree as ET

if __package__ and "." in __package__:
    from .. import bazel_query
else:
    import bazel_query

from .policy import (
    ALLOWLIST,
    CC_NODE_DEP_ROOTS,
    CC_NODE_GENERATORS,
    Check,
    FORBIDDEN_NODE_DEPS,
    FORBIDDEN_NODE_DEPS_EXCLUDE,
    HARDWARE,
    HARDWARE_CONFIG,
    MUJOCO_CONFINED_KINDS,
    MUJOCO_PLUGIN_NON_TESTONLY_TARGETS,
    MUJOCO_PUBLIC_PLUGIN_TARGETS,
    NODE_GENERATORS,
    NODE_ROOTS,
    ON_THE_STACK,
    OUTSIDE_TALOS,
    PYTHON_GATEWAYS,
    RESTRICTED_INTERNAL_TARGETS,
    RESTRICTED_WIRE_TARGETS,
    REVIEW_FORBIDDEN_DIRECT_DEPS,
    REVIEW_FORBIDDEN_TRANSITIVE_DEPS,
    SHARED_GENERATORS,
    STACK,
    Set,
    WIRE_CLI_PACKAGES,
    recursive,
)


def checks(node_packages, robots=()):
    """Every check, given the robot, example and bench node packages and the
    in-tree robots' roots (robot_roots)."""
    outside_talos = OUTSIDE_TALOS + tuple(
        r for r in robots if r not in OUTSIDE_TALOS)
    node_roots = NODE_ROOTS + tuple(r for r in robots if r not in NODE_ROOTS)
    cc_node_dep_roots = CC_NODE_DEP_ROOTS + tuple(
        r for r in robots if r not in CC_NODE_DEP_ROOTS)
    result = []
    for i, (layer, packages) in enumerate(STACK):
        above = [p for _, higher in STACK[i + 1:] for p in higher]
        above += ON_THE_STACK
        exclude = ()
        if layer == "node":
            above.append(HARDWARE)
            exclude = (HARDWARE_CONFIG,)
        elif layer != "devices":
            above.append(HARDWARE)
        for package in packages:
            result.append(Check(f"{layer} layer below {', '.join(above)}",
                                recursive(package),
                                tuple(recursive(p) for p in above),
                                exclude=exclude))
    result.append(Check("talOS/ below robots, examples, bench and studio",
                        "talOS/...",
                        tuple(recursive(p) for p in outside_talos)))
    result.append(Check(
        "talOS/dynamics depends on no other talOS/ package",
        "talOS/dynamics/...", ("talOS/...",), kind="direct",
        exclude=("talOS/dynamics/...",),
        source=Set(("talOS/dynamics/...",), rules_only=True,
                   except_testonly=True)))
    result.append(Check(
        "talOS/geometry below talOS/trajectory",
        "talOS/geometry/...",
        ("talOS/trajectory/...",)))
    result.append(Check(
        "talOS/trajectory depends within talOS/ only on talOS/geometry and talOS/dynamics",
        "talOS/trajectory/...", ("talOS/...",), kind="direct",
        exclude=("talOS/trajectory/...", "talOS/geometry/...",
                 "talOS/dynamics/..."),
        source=Set(("talOS/trajectory/...",), rules_only=True,
                   except_testonly=True)))
    result.append(Check(
        "only talOS/simulation/mujoco/... links its C++ libraries",
        "outside-mujoco",
        ("talOS/simulation/mujoco/...",),
        kind="direct",
        only_kinds=MUJOCO_CONFINED_KINDS,
        source=Set(
            ("talOS/...",) + tuple(recursive(p) for p in outside_talos),
            exclude=("talOS/simulation/mujoco/...",),
            rules_only=True,
        ),
    ))
    result.append(Check(
        "talOS/python reaches talOS only through talOS/node_api",
        "talOS/python/...", ("talOS/...",), kind="direct",
        exclude=tuple(recursive(p) for p in ("talOS/python",) +
                      PYTHON_GATEWAYS),
        except_generators=("talos_cc_shared_node",)))
    for package in node_packages:
        others = tuple(f"{p}:*" for p in node_packages if p != package)
        if others:
            result.append(Check(
                f"node package {package} shares only messages", f"{package}:*",
                others, kind="direct", rules_only=True,
                except_generators=SHARED_GENERATORS))
    every_node = tuple(f"{p}:*" for p in node_packages)
    for root in node_roots:
        if not every_node:
            break
        # Node binaries are executables a bundle carries, not a class.
        result.append(Check(
            f"only testonly targets outside node packages under {root} link "
            f"a node", recursive(root), every_node, kind="direct",
            rules_only=True,
            except_generators=SHARED_GENERATORS + NODE_GENERATORS,
            source=Set((recursive(root),), every_node, rules_only=True,
                       except_testonly=True)))
    result.append(Check(
        "C++ nodes and libraries outside talOS/ never depend directly on "
        "raw transport, hardware wire or internal node targets (RULES.md 2)",
        "outside-talOS-cc-nodes",
        FORBIDDEN_NODE_DEPS,
        kind="direct",
        exclude=FORBIDDEN_NODE_DEPS_EXCLUDE,
        source=Set(
            tuple(recursive(r) for r in cc_node_dep_roots),
            only_kinds=("cc_library",),
            only_generators=CC_NODE_GENERATORS,
            except_testonly=True,
        ),
    ))
    # REQ-SAFE-35: studio/review is an offline log viewer.
    result.append(Check(
        "studio/review has no direct dependency on talOS/rtms, talOS/ipc, "
        "talOS/protocol or talOS/bridge (REQ-SAFE-35)",
        "studio/review/...",
        REVIEW_FORBIDDEN_DIRECT_DEPS,
        kind="direct",
        source=Set(("studio/review/...",), rules_only=True,
                   except_testonly=True),
    ))
    result.append(Check(
        "studio/review has no transitive dependency on RTMS, IPC, UDP "
        "protocol, hardware UDP endpoint, shared_memory, bridge runtime or "
        "node/devices (REQ-SAFE-35)",
        "studio/review/...",
        REVIEW_FORBIDDEN_TRANSITIVE_DEPS,
        kind="path",
        source=Set(("studio/review/...",), rules_only=True,
                   except_testonly=True),
    ))
    # REQ-SAFE-35: studio/auto is an offline path/routine builder.
    result.append(Check(
        "studio/auto has no direct dependency on talOS/rtms, talOS/ipc, "
        "talOS/protocol or talOS/bridge (REQ-SAFE-35)",
        "studio/auto/...",
        REVIEW_FORBIDDEN_DIRECT_DEPS,
        kind="direct",
        source=Set(("studio/auto/...",), rules_only=True,
                   except_testonly=True),
    ))
    result.append(Check(
        "studio/auto has no transitive dependency on RTMS, IPC, UDP "
        "protocol, hardware UDP endpoint, shared_memory, bridge runtime or "
        "node/devices (REQ-SAFE-35)",
        "studio/auto/...",
        REVIEW_FORBIDDEN_TRANSITIVE_DEPS,
        kind="path",
        source=Set(("studio/auto/...",), rules_only=True,
                   except_testonly=True),
    ))
    return result


def controls():
    """Checks whose result must NOT be empty: dependencies ARCHITECTURE.md
    requires, asked through the same render() and backend calls as the
    checks (a path, and a direct dependency from a filtered source set), so
    a query that cannot see a dependency fails the run instead of passing
    every check it judges."""
    return (
        Check("control: talOS/devices depends on talOS/node",
              "talOS/devices/...", ("talOS/node/...",)),
        Check("control: non-testonly talOS/trajectory depends directly on "
              "talOS/geometry",
              "talOS/trajectory/...", ("talOS/geometry/...",), kind="direct",
              source=Set(("talOS/trajectory/...",), rules_only=True,
                         except_testonly=True)),
        Check("control: non-testonly talOS/trajectory depends directly on "
              "talOS/dynamics",
              "talOS/trajectory/...", ("talOS/dynamics/...",), kind="direct",
              source=Set(("talOS/trajectory/...",), rules_only=True,
                         except_testonly=True)),
    )


# The public node API every node package sees (the visibility controls).
PUBLIC_NODE_API = "talOS/node:node"


def _set_shape(target_set):
    """What render() makes of a Set besides its patterns: its filters."""
    return (bool(target_set.exclude), target_set.rules_only,
            target_set.except_generators, target_set.except_testonly,
            target_set.only_kinds, target_set.only_generators)


def run_controls(backend, all_checks, node_samples, out=sys.stdout):
    """Fails closed when the queries could not see a violation: a control
    (controls()) that comes back empty, a shape of set (its filters,
    _set_shape) of which no check's set matches any target, or the
    visibility queries not seeing the public node API. Returns the failure
    count."""
    failures = 0
    for control in controls():
        if not control.search(backend, control.to):
            failures += 1
            source = control.source or Set((control.frm,))
            print(f"VIOLATION {control.name} ({render(source)} to "
                  f"{render(control.target_set(control.to))}): the query "
                  f"found nothing, so every check it judges would pass "
                  f"vacuously (fail closed)", file=out)
    by_shape = {}
    for check in all_checks:
        for target_set in (check.source or Set((check.frm,)),
                           check.target_set(check.to)):
            by_shape.setdefault(_set_shape(target_set), []).append(
                (check.name, target_set))
    for sets in by_shape.values():
        if not any(backend.members(target_set) for _, target_set in sets):
            failures += 1
            name, target_set = sets[0]
            print(f"VIOLATION no target matches any set shaped like "
                  f"{render(target_set)} (in {name} and {len(sets) - 1} "
                  f"more): the checks over those sets would pass vacuously "
                  f"(fail closed)", file=out)
    if not backend.public_targets((PUBLIC_NODE_API,)):
        failures += 1
        print(f"VIOLATION control: the public-visibility query does not "
              f"report //{PUBLIC_NODE_API} (fail closed)", file=out)
    for pkg, target in sorted(node_samples.items())[:1]:
        if not backend.visible_to(target, (PUBLIC_NODE_API,)):
            failures += 1
            print(f"VIOLATION control: the visibility query does not see "
                  f"//{PUBLIC_NODE_API} from //{pkg} ({target}) (fail "
                  f"closed)", file=out)
    return failures


def strip_pattern(pattern):
    """The package a single-package or recursive pattern names."""
    return pattern.removesuffix("/...").removesuffix(":*")


def run(backend, out=sys.stdout, robots=()):
    """Runs every Bazel check against `backend`, with the in-tree robots'
    roots (robot_roots; `backend` discovers their node packages); returns the
    failure count."""
    failures = 0
    used = set()
    node_samples = backend.node_sample_targets()
    node_pkgs = sorted(node_samples.keys())
    if not node_samples:
        failures += 1
        print(f"VIOLATION no node packages discovered under NODE_ROOTS "
              f"({', '.join(NODE_ROOTS)}) (fail closed)", file=out)
    all_checks = checks(node_pkgs, robots)
    failures += run_controls(backend, all_checks, node_samples, out)
    for check in all_checks:
        frm = strip_pattern(check.frm)
        allowed = [t for t in check.to if (frm, strip_pattern(t)) in ALLOWLIST]
        unallowed = [t for t in check.to if t not in allowed]
        found = check.search(backend, unallowed) if unallowed else []
        if found:
            failures += 1
            what = "path" if check.kind == "path" else "direct dependencies"
            print(f"VIOLATION {check.name} ({check.frm}); {what}:", file=out)
            for label in found:
                print(f"  {label}", file=out)
        for t in allowed:
            entry = (frm, strip_pattern(t))
            used.add(entry)
            if not check.search(backend, [t]):
                failures += 1
                print(f"STALE allowlist entry {entry[0]} -> {entry[1]}: the "
                      f"dependency is gone; delete the entry", file=out)
    for frm, to in sorted(set(ALLOWLIST) - used):
        failures += 1
        print(f"STALE allowlist entry {frm} -> {to}: no check covers it",
              file=out)
    # Structural Bazel visibility checks (RULES.md 2): none of the
    # restricted targets (including every cc_library under
    # talOS/simulation/mujoco/... outside MUJOCO_PUBLIC_PLUGIN_TARGETS) may be
    # //visibility:public or //:__subpackages__, and node packages may not see
    # targets restricted to framework/CLI packages.
    mujoco_libs = tuple(
        label.removeprefix("//") for label in backend.mujoco_cc_libraries()
        if label.removeprefix("//") not in MUJOCO_PUBLIC_PLUGIN_TARGETS)
    restricted_internal = tuple(dict.fromkeys(
        RESTRICTED_INTERNAL_TARGETS + mujoco_libs))
    all_restricted = restricted_internal + RESTRICTED_WIRE_TARGETS
    public = backend.public_targets(all_restricted)
    if public:
        failures += 1
        print("VIOLATION restricted internal/transport targets must not be "
              "//visibility:public or //:__subpackages__ (RULES.md 2):",
              file=out)
        for label in public:
            print(f"  {label}", file=out)
    if mujoco_libs:
        exposed_mujoco = backend.mujoco_external_visibility(mujoco_libs)
        if exposed_mujoco:
            failures += 1
            print("VIOLATION talOS/simulation/mujoco C++ libraries must not "
                  "be visible outside talOS/simulation/mujoco/...:", file=out)
            for label in exposed_mujoco:
                print(f"  {label}", file=out)
    for pkg, target in sorted(node_samples.items()):
        forbidden = list(restricted_internal)
        if pkg not in WIRE_CLI_PACKAGES:
            forbidden.extend(RESTRICTED_WIRE_TARGETS)
        visible = backend.visible_to(target, forbidden)
        if visible:
            failures += 1
            print(f"VIOLATION restricted targets visible to node package "
                  f"//{pkg} ({target}) (RULES.md 2):", file=out)
            for label in visible:
                print(f"  {label}", file=out)
    visibility_checks = 1 + (1 if mujoco_libs else 0) + len(node_pkgs)
    if failures:
        print(f"{failures} layer check(s) failed (docs/DESIGN.md §3)",
              file=out)
    else:
        print(f"{len(all_checks) + visibility_checks} layer checks passed, "
              f"{len(ALLOWLIST)} allowlisted dependencies remain; their "
              f"queries see the {len(controls())} control dependencies, "
              f"the public node API and a target of every set shape",
              file=out)
    return failures


def standalone_checks(node_packages, talos_repo="@talos",
                      mujoco_plugin_packages=frozenset()):
    """Robot-repo Bazel layer checks for a standalone robot repository where
    `talOS` is consumed as an external repository (`talos_repo`, e.g.
    `"@talos"` or `"@@talos+"`)."""
    result = []
    for package in node_packages:
        others = tuple(f"//{p}:*" for p in node_packages if p != package)
        if others:
            pkg_name = package or "//"
            result.append(Check(
                f"node package {pkg_name} shares only messages",
                f"//{package}:*",
                others, kind="direct", rules_only=True,
                except_generators=SHARED_GENERATORS))
    every_node = tuple(f"//{p}:*" for p in node_packages)
    if every_node:
        # Node binaries are executables a bundle carries, not a class.
        result.append(Check(
            "only testonly targets outside node packages link a node",
            "//...", every_node, kind="direct",
            rules_only=True,
            except_generators=SHARED_GENERATORS + NODE_GENERATORS,
            source=Set(("//...",), every_node, rules_only=True,
                       except_testonly=True)))
    forbidden_deps = tuple(f"{talos_repo}//{p}" for p in FORBIDDEN_NODE_DEPS)
    forbidden_exclude = tuple(
        f"{talos_repo}//{p}" for p in FORBIDDEN_NODE_DEPS_EXCLUDE)
    plugin_patterns = tuple(
        f"//{p}:*" for p in sorted(mujoco_plugin_packages))
    result.append(Check(
        f"only verified MuJoCo gateway plugin packages link "
        f"{talos_repo}//talOS/simulation/mujoco/... C++ libraries",
        "standalone-outside-mujoco",
        (f"{talos_repo}//talOS/simulation/mujoco/...",),
        kind="direct",
        only_kinds=MUJOCO_CONFINED_KINDS,
        source=Set(
            ("//...",),
            exclude=plugin_patterns,
            rules_only=True,
        ),
    ))
    result.append(Check(
        "C++ nodes, libraries and aliases never depend directly on "
        "raw transport, hardware wire or internal node targets (RULES.md 2)",
        "standalone-cc-nodes",
        forbidden_deps,
        kind="direct",
        exclude=forbidden_exclude,
        source=Set(
            ("//...",),
            exclude=plugin_patterns,
            only_kinds=("cc_library", "alias"),
            only_generators=CC_NODE_GENERATORS,
            except_testonly=True,
        ),
    ))
    if plugin_patterns:
        plugin_allowed = tuple(
            f"{talos_repo}//{t}" for t in MUJOCO_PLUGIN_NON_TESTONLY_TARGETS)
        result.append(Check(
            "MuJoCo gateway plugin libraries and aliases never depend "
            "directly on confined MuJoCo internals, raw transport, hardware "
            "wire or internal node targets (RULES.md 2)",
            "standalone-mujoco-plugin-libs",
            forbidden_deps,
            kind="direct",
            exclude=forbidden_exclude + plugin_allowed,
            source=Set(
                plugin_patterns,
                only_kinds=("cc_library", "alias"),
                only_generators=CC_NODE_GENERATORS,
                except_testonly=True,
            ),
        ))
    return result


def standalone_controls(talos_repo="@talos"):
    """Checks whose result must NOT be empty in a standalone robot
    repository: workspace node rules must depend directly on
    `<talos_repo>//talOS/node:node` (C++ nodes) or
    `<talos_repo>//talOS/python:talos` (Python nodes), asked through the same
    render() and backend.direct() calls as the checks."""
    return (
        Check(
            f"control: standalone nodes depend directly on "
            f"{talos_repo}//talOS/node:node or "
            f"{talos_repo}//talOS/python:talos",
            "standalone-nodes",
            (f"{talos_repo}//talOS/node:node",
             f"{talos_repo}//talOS/python:talos"),
            kind="direct",
            source=Set(
                ("//...",),
                only_generators=NODE_GENERATORS,
                except_testonly=True,
            ),
        ),
    )


def run_standalone_controls(backend, talos_repo="@talos", out=sys.stdout):
    """Fails closed when standalone Bazel queries could not see a violation:
    the node->talos control query comes back empty, workspace rules_only set
    is empty, or the forbidden `@talos` target set matches nothing. Returns
    the failure count."""
    failures = 0
    for control in standalone_controls(talos_repo):
        if not control.search(backend, control.to):
            failures += 1
            source = control.source or Set((control.frm,))
            print(f"VIOLATION {control.name} ({render(source)} to "
                  f"{render(control.target_set(control.to))}): the query "
                  f"found nothing, so standalone checks would pass vacuously "
                  f"(fail closed)", file=out)
    workspace_rules = Set(("//...",), rules_only=True)
    if not backend.members(workspace_rules):
        failures += 1
        print(f"VIOLATION control: no rule target matches "
              f"{render(workspace_rules)} (fail closed)", file=out)
    forbidden_set = Set(
        tuple(f"{talos_repo}//{p}" for p in FORBIDDEN_NODE_DEPS),
        exclude=tuple(
            f"{talos_repo}//{p}" for p in FORBIDDEN_NODE_DEPS_EXCLUDE),
    )
    if not backend.members(forbidden_set):
        failures += 1
        print(f"VIOLATION control: no forbidden target matches "
              f"{render(forbidden_set)} (fail closed)", file=out)
    return failures


def run_standalone(backend, out=sys.stdout,
                   mujoco_plugin_packages=frozenset()):
    """Runs standalone robot-repository Bazel layer checks against `backend`;
    returns the failure count."""
    failures = 0
    talos_repo = backend.talos_repo_prefix()
    node_samples = backend.node_sample_targets()
    node_pkgs = sorted(node_samples.keys())
    if not node_samples:
        failures += 1
        print("VIOLATION no node packages discovered in standalone "
              "repository (//...) (fail closed)", file=out)
    plugin_overlap = sorted(set(node_pkgs) & set(mujoco_plugin_packages))
    for pkg in plugin_overlap:
        failures += 1
        print(f"VIOLATION package //{pkg} is both a node package and a "
              f"MuJoCo plugin package (fail closed)", file=out)
    effective_plugins = frozenset(mujoco_plugin_packages) - set(node_pkgs)
    all_checks = standalone_checks(
        node_pkgs, talos_repo=talos_repo,
        mujoco_plugin_packages=effective_plugins)
    failures += run_standalone_controls(
        backend, talos_repo=talos_repo, out=out)
    for check in all_checks:
        found = check.search(backend, check.to) if check.to else []
        if found:
            failures += 1
            what = "path" if check.kind == "path" else "direct dependencies"
            print(f"VIOLATION {check.name} ({check.frm}); {what}:", file=out)
            for label in found:
                print(f"  {label}", file=out)
    if failures:
        print(f"{failures} standalone layer check(s) failed "
              f"(docs/DESIGN.md §3)", file=out)
    else:
        print(f"{len(all_checks)} standalone layer checks passed "
              f"({len(node_pkgs)} node package(s)); their queries see the "
              f"standalone control dependencies and forbidden "
              f"{talos_repo} targets", file=out)
    return failures


def _format_pattern(pattern):
    """Formats a Set pattern as a Bazel query target pattern."""
    if pattern.startswith(("@", "//")):
        return pattern
    return f"//{pattern}"


def render(target_set):
    """The bazel query expression for a Set."""
    def union(patterns):
        return " + ".join(_format_pattern(p) for p in patterns)
    expr = union(target_set.include)
    if target_set.exclude:
        expr = f"({expr}) except ({union(target_set.exclude)})"
    if target_set.only_kinds or target_set.only_generators:
        parts = []
        if target_set.only_kinds:
            kinds = "|".join(f"^{k} rule$" for k in target_set.only_kinds)
            parts.append(f'kind("{kinds}", {expr})')
        if target_set.only_generators:
            generators = "|".join(target_set.only_generators)
            parts.append(
                f'attr(generator_function, "^({generators})$", {expr})')
        expr = " + ".join(parts)
    elif target_set.rules_only:
        expr = f"kind(rule, {expr})"
    if target_set.except_generators:
        generators = "|".join(target_set.except_generators)
        expr = (f"({expr}) except "
                f"attr(generator_function, \"^({generators})$\", {expr})")
    if target_set.except_testonly:
        expr = f"({expr}) except attr(testonly, 1, {expr})"
    return expr


_ANSI_STRIP_RE = re.compile(r"\x1b\[[0-9;?]*[A-Za-z]|\r")
_EXIT3_MAIN_REPO_PKG_RE = re.compile(
    r"^(?:error loading package|no such package|Skipping)\s+"
    r"'@@?(?:talos(?:[+~][^'/]*)?|_main)?//")
_EXIT3_WORKSPACE_REF_RE = re.compile(
    r"referenced by '(?:@@?(?:talos(?:[+~][^'/]*)?|_main)?)?//")
_EXIT3_EXTERNAL_TALOS_PATH_RE = re.compile(
    r"[/\\]external[/\\]talos(?:[+~][^/\\:]*)?[/\\]")
_EXIT3_DOTDOT_RE = re.compile(r"(?:^|[/\\])\.\.(?:[/\\]|$)")
_EXIT3_FATAL_RE = re.compile(r"^FATAL:")


def _exit_3_is_safe_external_only(stderr, cwd=None, protected_repos=()):
    """Fail-closed wrapper over `bazel_query.exit_3_is_external_only`.

    Also rejects main-repo apparent/canonical names (`@talos//`, `@@talos+//`,
    `@@_main//`, `@_main//`), single-`@` or main-repo `referenced by` clauses
    on any line (including multiline error continuations), `/external/talos+/`
    or `protected_repos` paths, errors under `cwd`, `..` path traversal inside
    `/external/` paths, and `FATAL:` lines."""
    if not bazel_query.exit_3_is_external_only(stderr):
        return False
    cwd_prefixes = ()
    if cwd is not None:
        cwd_prefixes = (
            os.path.realpath(cwd) + os.sep,
            os.path.abspath(cwd) + os.sep,
        )
    protected_pkg_res = []
    protected_ref_res = []
    protected_path_res = []
    for repo in protected_repos:
        if not repo:
            continue
        esc = re.escape(repo)
        protected_pkg_res.append(re.compile(
            rf"^(?:error loading package|no such package|Skipping)\s+"
            rf"'@@?{esc}//"))
        protected_ref_res.append(re.compile(
            rf"referenced by '@@?{esc}//"))
        protected_path_res.append(re.compile(
            rf"[/\\]external[/\\]{esc}[/\\]"))
    for raw_line in stderr.splitlines():
        line = _ANSI_STRIP_RE.sub("", raw_line).strip()
        if not line:
            continue
        if _EXIT3_FATAL_RE.match(line):
            return False
        if _EXIT3_WORKSPACE_REF_RE.search(line):
            return False
        if any(rx.search(line) for rx in protected_ref_res):
            return False
        if line.startswith("ERROR:"):
            body = line[len("ERROR:"):].strip()
            if cwd_prefixes and any(body.startswith(p) for p in cwd_prefixes):
                return False
            if _EXIT3_MAIN_REPO_PKG_RE.match(body):
                return False
            if any(rx.match(body) for rx in protected_pkg_res):
                return False
            path_part = body.split(":", 1)[0]
            if _EXIT3_EXTERNAL_TALOS_PATH_RE.search(path_part):
                return False
            if any(rx.search(path_part) for rx in protected_path_res):
                return False
            if ("external/" in path_part or "external\\" in path_part) and (
                    _EXIT3_DOTDOT_RE.search(path_part)):
                return False
    return True


def _workspace_package(label):
    """Package path of a main-workspace Bazel label (`//pkg:t`, `//:t`,
    `@@//pkg:t`, `@@_main//pkg:t`), or None for an external repository."""
    for prefix in ("@@_main//", "@_main//", "@@//", "@//", "//"):
        if label.startswith(prefix):
            return label[len(prefix):].split(":", 1)[0]
    return None


def _talos_repo_from_mapping(mapping):
    """Returns `(apparent_prefix, protected_repos)` for the external `talos`
    module from `bazel mod dump_repo_mapping ""`, or `(None, ())` if absent.
    `apparent_prefix` is e.g. `"@talos"` (or `"@<repo_name>"` when aliased)."""
    if not isinstance(mapping, dict):
        return None, ()
    matches = []
    for apparent, canonical in mapping.items():
        if not apparent or not isinstance(apparent, str):
            continue
        if not isinstance(canonical, str):
            continue
        if (canonical == "talos" or
                canonical.startswith(("talos+", "talos~"))):
            matches.append((apparent, canonical))
    if not matches:
        return None, ()
    matches.sort()
    chosen = next((m for m in matches if m[0] == "talos"), matches[0])
    protected = tuple(sorted({n for pair in matches for n in pair if n}))
    return f"@{chosen[0]}", protected


class Bazel:
    """Answers the checks with `bazel query` in the current workspace, whose
    in-tree robots' roots are `robots` (robot_roots), or in a standalone robot
    repository when `standalone=True`."""

    def __init__(self, robots=(), cwd=None, standalone=False):
        self.robots = tuple(robots)
        self.cwd = cwd
        self.standalone = standalone
        self._talos_repo = None
        self._protected_repos = ()

    def talos_repo_prefix(self):
        """Resolves the external `@talos` apparent repository prefix in a
        standalone Bzlmod workspace via `bazel mod dump_repo_mapping ""`."""
        if self._talos_repo is not None:
            return self._talos_repo
        try:
            proc = subprocess.run(
                ["bazel", "mod", "dump_repo_mapping", ""],
                cwd=self.cwd, capture_output=True, text=True, check=False)
        except FileNotFoundError as exc:
            raise RuntimeError(
                "bazel executable not found on PATH (fail closed)") from exc
        if proc.returncode != 0:
            sys.stderr.write(proc.stderr)
            raise RuntimeError(
                f"bazel mod dump_repo_mapping failed ({proc.returncode}) "
                f"(fail closed)")
        try:
            mapping = json.loads(proc.stdout)
        except json.JSONDecodeError as exc:
            raise RuntimeError(
                f"cannot parse bazel mod dump_repo_mapping output: {exc} "
                f"(fail closed)") from exc
        repo, protected = _talos_repo_from_mapping(mapping)
        if repo is None:
            raise RuntimeError(
                "cannot locate external talos repository in bazel mod "
                "dump_repo_mapping (fail closed)")
        self._talos_repo = repo
        self._protected_repos = protected
        return self._talos_repo

    def query(self, expr, output="label", allow_external_exit_3=True):
        # --keep_going: some external packages cannot load on every host
        # (opencv's Android branch); the query then exits 3 with every
        # other edge evaluated (docs/DEVELOPMENT.md §5). Fail closed if any
        # load/eval error occurs outside allowed external `@` repositories,
        # or on any exit 3 for local workspace queries (`allow_external_exit_3=False`).
        try:
            proc = subprocess.run(
                ["bazel", "query", "--keep_going", "--noimplicit_deps",
                 "--noshow_progress", f"--output={output}", expr],
                cwd=self.cwd, capture_output=True, text=True, check=False)
        except FileNotFoundError as exc:
            raise RuntimeError(
                "bazel executable not found on PATH (fail closed)") from exc
        if proc.returncode not in (0, 3):
            sys.stderr.write(proc.stderr)
            raise RuntimeError(f"bazel query failed ({proc.returncode}): "
                               f"{expr}")
        if proc.returncode == 3 and (
                not allow_external_exit_3 or
                not _exit_3_is_safe_external_only(
                    proc.stderr, cwd=self.cwd,
                    protected_repos=self._protected_repos)):
            sys.stderr.write(proc.stderr)
            raise RuntimeError(
                f"bazel query exited 3 with disallowed/non-external error: "
                f"{expr}")
        return [line for line in proc.stdout.splitlines() if line]

    def node_sample_targets(self):
        """One generated node rule label per node package under NODE_ROOTS
        (or under `//...` in a standalone robot repository)."""
        generators = "|".join(NODE_GENERATORS)
        if self.standalone:
            scope = "//..."
        else:
            scope = " + ".join(f"//{r}/..." for r in NODE_ROOTS + tuple(
                r for r in self.robots if r not in NODE_ROOTS))
        labels = sorted(self.query(
            f"attr(generator_function, \"^({generators})$\", {scope})",
            output="label", allow_external_exit_3=False))
        samples = {}
        for label in labels:
            pkg = _workspace_package(label)
            if pkg is None:
                raise RuntimeError(
                    f"unexpected external label from node discovery query: "
                    f"{label} (fail closed)")
            samples.setdefault(pkg, label)
        return samples

    def node_packages(self):
        return sorted(self.node_sample_targets().keys())

    def mujoco_cc_libraries(self):
        """Every `cc_library`, `cc_import`, or `alias` rule under
        `//talOS/simulation/mujoco/...`."""
        kinds = "|".join(f"^{k} rule$" for k in MUJOCO_CONFINED_KINDS)
        return sorted(self.query(
            f'kind("{kinds}", //talOS/simulation/mujoco/...)',
            output="label", allow_external_exit_3=False))

    def mujoco_external_visibility(self, targets):
        """Returns any target in `targets` whose Bazel visibility grants
        access outside `//talOS/simulation/mujoco/...` (including opaque
        `package_group` targets)."""
        if not targets:
            return []
        expr = " + ".join(f"//{t}" for t in targets)
        xml_text = "\n".join(self.query(
            expr, output="xml", allow_external_exit_3=False))
        root = ET.fromstring(xml_text)
        expected = {f"//{t}" for t in targets}
        seen = set()
        exposed = []
        for rule in root.findall("rule"):
            label = rule.get("name", "")
            seen.add(label)
            vis_list = None
            for child in rule:
                if child.tag == "list" and child.get("name") == "visibility":
                    vis_list = child
                    break
            if vis_list is None:
                continue
            for item in vis_list:
                if (item.tag != "label" or
                        not _is_allowed_mujoco_visibility(
                            item.get("value", ""))):
                    exposed.append(label)
                    break
        if seen != expected:
            missing = sorted(expected - seen)
            raise RuntimeError(
                f"bazel query --output=xml did not return all MuJoCo "
                f"targets (missing: {missing})")
        return sorted(exposed)

    def public_targets(self, targets):
        if not targets:
            return []
        expr = " + ".join(f"//{t}" for t in targets)
        return sorted(self.query(
            f'attr(visibility, "//visibility:public|//:__subpackages__", '
            f'{expr})',
            allow_external_exit_3=False))

    def visible_to(self, target_label, targets):
        if not targets:
            return []
        expr = " + ".join(f"//{t}" for t in targets)
        return sorted(self.query(
            f"visible({target_label}, {expr})",
            allow_external_exit_3=False))

    def members(self, target_set):
        return self.query(render(target_set))

    def somepath(self, frm, to):
        return self.query(f"somepath({render(frm)}, {render(to)})")

    def direct(self, frm, to):
        source = render(frm)
        return self.query(f"(deps({source}, 1) except ({source})) "
                          f"intersect ({render(to)})")


def _is_allowed_mujoco_visibility(vis_label):
    """True only for `//visibility:private` or package/subpackage visibility
    strictly within `//talOS/simulation/mujoco/...`."""
    if vis_label == "//visibility:private":
        return True
    if not vis_label.startswith("//talOS/simulation/mujoco"):
        return False
    pkg, sep, name = vis_label.partition(":")
    if not sep or name not in ("__pkg__", "__subpackages__"):
        return False
    return (pkg == "//talOS/simulation/mujoco" or
            pkg.startswith("//talOS/simulation/mujoco/"))
