"""Reusable MODULE.bazel, .bazelrc/.bazelversion, and submodule pin checks.

Shared library (`@talos//tools:robot_pin_lib`) for robot repositories depending
on talOS. Extracts generic pin verification so each robot repository writes
only a short declarative pin specification:

- AST parsing of `MODULE.bazel` `bazel_dep(...)`, `local_path_override(...)`,
  and `python.toolchain(..., is_default = True)` declarations;
- shared `bazel_dep` version parity checks against `@talos` and any additional
  submodules, plus `apple_support`-before-`rules_cc` Bzlmod BFS ordering;
- `local_path_override` existence, canonicalization, and `MODULE.bazel` checks;
- `.bazelrc` `import <talos>/talos.bazelrc`, `.bazelversion`, default Python
  toolchain, and `--workspace_status_command` parity checks;
- git submodule gitlink vs checked-out HEAD verification (top-level and nested);
- `talos_pin_test.py` byte-equality check against
  `examples/robot_repo/talos_pin_test.py`.
"""

import ast
from collections.abc import Iterator, Mapping, Sequence
from dataclasses import dataclass
import os
import shlex
import shutil
import subprocess
import sys
import unittest

from python.runfiles import runfiles

GITLINK_MODE = "160000"
GIT_STAGE_META_FIELDS = 3
TALOS_PIN_FIXTURE_RELPATH = os.path.join(
    "examples", "robot_repo", "talos_pin_test.py"
)


def _find_windows_runfiles_manifest() -> str | None:
    """Locate Bazel's runfiles manifest on Windows even when --enable_runfiles
    omits RUNFILES_MANIFEST_FILE from the test environment."""
    candidates: list[str] = []
    env_manifest = os.environ.get("RUNFILES_MANIFEST_FILE")
    if env_manifest:
        candidates.append(env_manifest)
    rf_dir = os.environ.get("RUNFILES_DIR")
    if rf_dir:
        stripped = rf_dir.rstrip("/\\")
        candidates.append(os.path.join(stripped, "MANIFEST"))
        candidates.append(stripped + "_manifest")
    if sys.argv and sys.argv[0]:
        exe = sys.argv[0]
        candidates.append(exe + ".runfiles_manifest")
        candidates.append(os.path.join(exe + ".runfiles", "MANIFEST"))
    for cand in candidates:
        if cand and os.path.isfile(cand):
            return cand
    return None


def rlocation(rel_path: str) -> str:
    """Resolve `rel_path` through Bazel runfiles, raising if missing.

    On Windows, Bazel may populate `RUNFILES_DIR` with file copies rather than
    symlinks to the source checkout while the runfiles manifest (`MANIFEST` or
    `*.runfiles_manifest`) still maps each runfile directly to its real source
    path. Prefer the manifest on Windows so `os.path.realpath(rlocation(...))`
    resolves into the workspace and `@talos` checkout just as symlinked
    runfiles do on POSIX.
    """
    if os.name == "nt":
        manifest = _find_windows_runfiles_manifest()
        if manifest:
            manifest_resolver = runfiles.Create(
                env={"RUNFILES_MANIFEST_FILE": manifest}
            )
            if manifest_resolver is not None:
                found = manifest_resolver.Rlocation(rel_path)
                if not found or not os.path.exists(found):
                    found = manifest_resolver.Rlocation(
                        rel_path, source_repo=""
                    )
                if found and os.path.exists(found):
                    return found
    resolver = runfiles.Create()
    found = resolver.Rlocation(rel_path) if resolver is not None else None
    if not found or not os.path.exists(found):
        raise FileNotFoundError(f"{rel_path} is not in the runfiles ({found})")
    return found


def rlocation_from_env(env_var: str) -> str:
    """Resolve a Bazel runfiles path stored in environment variable `env_var`."""
    rel = os.environ.get(env_var)
    if not rel:
        raise RuntimeError(f"{env_var} is not set")
    return rlocation(rel)


def read_text(path: str) -> str:
    """Read UTF-8 text from `path`."""
    with open(path, encoding="utf-8") as handle:
        return handle.read()


def bazel_deps(
    module_text: str, filename: str = "MODULE.bazel"
) -> dict[str, str | None]:
    """Map `bazel_dep` name -> version string (or None) in source order."""
    tree = ast.parse(module_text, filename=filename)
    calls = [
        node
        for node in ast.walk(tree)
        if (
            isinstance(node, ast.Call)
            and isinstance(node.func, ast.Name)
            and node.func.id == "bazel_dep"
        )
    ]
    calls.sort(key=lambda node: (node.lineno, node.col_offset))
    deps: dict[str, str | None] = {}
    for node in calls:
        kws = {kw.arg: kw.value for kw in node.keywords}
        name_node = kws.get("name", node.args[0] if len(node.args) > 0 else None)
        ver_node = kws.get(
            "version", node.args[1] if len(node.args) > 1 else None
        )
        if not (
            isinstance(name_node, ast.Constant)
            and isinstance(name_node.value, str)
        ):
            raise ValueError(
                f"{filename}:{node.lineno}: bazel_dep name is not a string literal"
            )
        name = name_node.value
        if name in deps:
            raise ValueError(
                f"{filename}:{node.lineno}: duplicate bazel_dep({name!r})"
            )
        if ver_node is None:
            version = None
        elif isinstance(ver_node, ast.Constant) and isinstance(
            ver_node.value, str
        ):
            version = ver_node.value
        else:
            raise ValueError(
                f"{filename}:{node.lineno}: bazel_dep({name!r}) version is "
                "not a string literal"
            )
        deps[name] = version
    return deps


def local_path_overrides(
    module_text: str, filename: str = "MODULE.bazel"
) -> dict[str, str]:
    """Map `local_path_override` module_name -> path string in source order."""
    tree = ast.parse(module_text, filename=filename)
    calls = [
        node
        for node in ast.walk(tree)
        if (
            isinstance(node, ast.Call)
            and isinstance(node.func, ast.Name)
            and node.func.id == "local_path_override"
        )
    ]
    calls.sort(key=lambda node: (node.lineno, node.col_offset))
    overrides: dict[str, str] = {}
    for node in calls:
        kws = {kw.arg: kw.value for kw in node.keywords}
        name_node = kws.get(
            "module_name", node.args[0] if len(node.args) > 0 else None
        )
        path_node = kws.get(
            "path", node.args[1] if len(node.args) > 1 else None
        )
        if not (
            isinstance(name_node, ast.Constant)
            and isinstance(name_node.value, str)
        ):
            raise ValueError(
                f"{filename}:{node.lineno}: local_path_override module_name "
                "is not a string literal"
            )
        name = name_node.value
        if not (
            isinstance(path_node, ast.Constant)
            and isinstance(path_node.value, str)
        ):
            raise ValueError(
                f"{filename}:{node.lineno}: local_path_override({name!r}) "
                "path is not a string literal"
            )
        if name in overrides:
            raise ValueError(
                f"{filename}:{node.lineno}: duplicate "
                f"local_path_override({name!r})"
            )
        overrides[name] = path_node.value
    return overrides


def default_python(
    module_text: str, filename: str = "MODULE.bazel"
) -> str | None:
    """Return `python_version` of `python.toolchain(is_default = True)` or None."""
    tree = ast.parse(module_text, filename=filename)
    for node in ast.walk(tree):
        if (
            isinstance(node, ast.Call)
            and isinstance(node.func, ast.Attribute)
            and node.func.attr == "toolchain"
            and isinstance(node.func.value, ast.Name)
            and node.func.value.id == "python"
        ):
            kws = {kw.arg: kw.value for kw in node.keywords}
            is_default = kws.get("is_default")
            version = kws.get("python_version")
            if (
                isinstance(is_default, ast.Constant)
                and is_default.value is True
                and isinstance(version, ast.Constant)
                and isinstance(version.value, str)
            ):
                return version.value
    return None


def rc_lines(text: str) -> Iterator[list[str]]:
    """Yield `.bazelrc` lines as shlex token lists, skipping blanks/comments."""
    for line in text.splitlines():
        if line.strip() and not line.lstrip().startswith("#"):
            yield shlex.split(line, comments=True)


def resolve_rc_path(workspace: str, path: str) -> str:
    """Resolve a `.bazelrc` path, expanding `%workspace%` against `workspace`."""
    expanded = path.replace("%workspace%", workspace)
    return os.path.realpath(os.path.join(workspace, expanded))


def check_bazelrc_imports_talos(
    bazelrc_path: str,
    workspace: str,
    talos_dir: str,
    *,
    fetched: bool | None = None,
) -> str | None:
    """Return an error string unless `bazelrc_path` imports talOS's bazelrc."""
    talos_real = os.path.realpath(talos_dir)
    expected = os.path.join(talos_real, "talos.bazelrc")
    if not os.path.isfile(expected):
        return f"{talos_real} (@talos) has no talos.bazelrc"
    is_fetched = (
        os.path.basename(os.path.dirname(talos_real)) == "external"
        if fetched is None
        else fetched
    )
    imports = [
        resolve_rc_path(workspace, args[1])
        for args in rc_lines(read_text(bazelrc_path))
        if len(args) == 2 and args[0] == "import"
    ]
    if is_fetched:
        expected_text = read_text(expected)
        matching = [
            p for p in imports if os.path.isfile(p) and read_text(p) == expected_text
        ]
    else:
        matching = [p for p in imports if p == expected]
    if not matching:
        return (
            f"{bazelrc_path} imports {imports or 'nothing'}; it must "
            f"`import` {expected}, talOS's flags from the checkout "
            "MODULE.bazel's local_path_override names (a copy of it when "
            "@talos is fetched by git_override). try-import does not count: "
            "it skips a missing file without a word"
        )
    return None


def check_bazel_version_matches(
    robot_bazelversion_path: str, talos_dir: str
) -> str | None:
    """Return an error string unless `.bazelversion` equals talOS's."""
    talos_version_path = os.path.join(talos_dir, ".bazelversion")
    if not os.path.isfile(talos_version_path):
        return f"{talos_version_path} is missing"
    ours = read_text(robot_bazelversion_path).strip()
    talos = read_text(talos_version_path).strip()
    if ours != talos:
        return (
            f".bazelversion is {ours}; talOS at {talos_dir} "
            f"is built with Bazel {talos}"
        )
    return None


def check_default_python_matches(
    robot_module_path: str, talos_module_path: str
) -> str | None:
    """Return an error string unless default Python toolchain matches talOS's."""
    ours = default_python(read_text(robot_module_path), robot_module_path)
    talos = default_python(read_text(talos_module_path), talos_module_path)
    if talos is None:
        return f"{talos_module_path} names no default Python toolchain"
    if ours != talos:
        return (
            "MODULE.bazel's python.toolchain(is_default = True) "
            f"is {ours}; talOS's Python nodes and wheels are built for {talos}"
        )
    return None


def check_workspace_status_commands(
    bazelrc_path: str, workspace: str
) -> str | None:
    """Return an error string if any `--workspace_status_command` is missing/non-exec."""
    for args in rc_lines(read_text(bazelrc_path)):
        i = 1
        while i < len(args):
            arg = args[i]
            raw = None
            if arg.startswith("--workspace_status_command="):
                raw = arg.split("=", 1)[1]
            elif arg == "--workspace_status_command" and i + 1 < len(args):
                raw = args[i + 1]
                i += 1
            if raw is not None:
                is_bare_cmd = (
                    "/" not in raw
                    and "\\" not in raw
                    and "%workspace%" not in raw
                )
                if is_bare_cmd:
                    if shutil.which(raw) is not None:
                        i += 1
                        continue
                    # Under Bazel's --incompatible_strict_action_env, test PATH
                    # excludes user/venv Python script dirs. Accept the canonical
                    # `talos-workspace-status` entry point when talOS ships its
                    # backing `tools/workspace_status.py` (installed via pyproject.toml).
                    if raw == "talos-workspace-status":
                        tools_dir = os.path.dirname(os.path.realpath(__file__))
                        if (
                            os.path.isfile(os.path.join(tools_dir, "workspace_status.py"))
                            or os.path.isfile(os.path.join(workspace, "talos", "tools", "workspace_status.py"))
                            or os.path.isfile(os.path.join(workspace, "tools", "workspace_status.py"))
                        ):
                            i += 1
                            continue
                    return f"{arg}: {raw!r} is not an executable on PATH"
                command = resolve_rc_path(workspace, raw)
                is_exec = os.path.isfile(command) and (
                    os.name == "nt" or os.access(command, os.X_OK)
                )
                if not is_exec:
                    return f"{arg}: {command} is not an executable file"
            i += 1
    return None


def check_talos_pin_test_fixture(
    talos_pin_test_path: str, talos_dir: str
) -> str | None:
    """Return an error string unless `talos_pin_test.py` equals talOS's fixture."""
    fixture = os.path.join(talos_dir, TALOS_PIN_FIXTURE_RELPATH)
    if not os.path.isfile(fixture):
        return (
            f"{fixture} is missing: the pinned talOS no longer has the "
            "fixture's pin test"
        )
    if read_text(talos_pin_test_path) != read_text(fixture):
        return (
            f"talos_pin_test.py differs from {fixture}; copy it again: "
            f"cp talos/{TALOS_PIN_FIXTURE_RELPATH} ."
        )
    return None


def check_shared_deps(
    robot_deps: Mapping[str, str | None],
    other_deps: Mapping[str, str | None],
    required: Sequence[str],
    robot_file: str,
    other_file: str,
    other_label: str,
) -> str | None:
    """Return an error string unless required deps exist and all shared match."""
    shared = set(robot_deps) & set(other_deps)
    missing = sorted(set(required) - shared)
    if missing:
        return (
            f"expected shared bazel_deps {missing} in both {robot_file} "
            f"and {other_file}; found shared={sorted(shared)}"
        )
    mismatches = [
        f"{name}: robot has {robot_deps[name]!r}, {other_label} has "
        f"{other_deps[name]!r}"
        for name in sorted(shared)
        if robot_deps[name] != other_deps[name]
    ]
    if mismatches:
        return (
            f"MODULE.bazel duplicates {other_label} bazel_dep version(s) "
            f"that differ from {other_file}:\n  " + "\n  ".join(mismatches)
        )
    return None


def check_local_path_overrides(
    overrides: Mapping[str, str],
    expected_rel_paths: Mapping[str, str],
    workspace: str,
    filename: str = "MODULE.bazel",
) -> str | None:
    """Return an error string unless overrides match and resolve to submodules."""
    workspace_real = os.path.realpath(workspace)
    for module_name, expected_rel in expected_rel_paths.items():
        if module_name not in overrides:
            return (
                f"{filename} is missing local_path_override("
                f'module_name = "{module_name}", path = "{expected_rel}")'
            )
        actual_rel = overrides[module_name]
        if (
            os.path.isabs(actual_rel)
            or os.path.normpath(actual_rel) != os.path.normpath(expected_rel)
        ):
            return (
                f"{filename} local_path_override({module_name!r}) has path "
                f"{actual_rel!r}, expected {expected_rel!r}"
            )
        expected_dir = os.path.normpath(
            os.path.join(workspace_real, expected_rel)
        )
        resolved_dir = os.path.realpath(
            os.path.join(workspace_real, actual_rel)
        )
        if not os.path.isdir(resolved_dir):
            return (
                f"local_path_override({module_name!r}) path {actual_rel!r} "
                f"does not exist at {resolved_dir}; run "
                "`git submodule update --init --recursive`"
            )
        if os.path.normcase(resolved_dir) != os.path.normcase(expected_dir):
            return (
                f"local_path_override({module_name!r}) path {actual_rel!r} "
                f"resolves to {resolved_dir}, expected submodule directory "
                f"{expected_dir}"
            )
        if not os.path.isfile(os.path.join(resolved_dir, "MODULE.bazel")):
            return (
                f"local_path_override({module_name!r}) directory "
                f"{resolved_dir} has no MODULE.bazel; run "
                "`git submodule update --init --recursive`"
            )
    return None


def check_apple_support_order(
    deps: Mapping[str, str | None], filename: str = "MODULE.bazel"
) -> str | None:
    """Return an error string unless `apple_support` precedes `rules_cc`."""
    order = list(deps)
    if "apple_support" not in deps:
        return f'{filename} is missing bazel_dep(name = "apple_support")'
    if "rules_cc" not in deps:
        return f'{filename} is missing bazel_dep(name = "rules_cc")'
    if order.index("apple_support") >= order.index("rules_cc"):
        return (
            f'{filename} must declare bazel_dep(name = "apple_support") '
            "before rules_cc so Bzlmod registers the Apple CC toolchain ahead "
            "of rules_cc's generic Unix CC toolchain for macOS objc_library "
            "targets"
        )
    return None


def git_run(cwd: str, *args: str) -> subprocess.CompletedProcess[str]:
    """Run a read-only git command without touching optional lock files."""
    return subprocess.run(
        ["git", "--no-optional-locks", "-C", cwd, *args],
        capture_output=True,
        text=True,
        check=False,
    )


def recorded_submodule_commit(workspace: str, submodule: str = "talos") -> str:
    """Return the 40-char gitlink commit recorded in the index for `submodule`."""
    proc = git_run(workspace, "ls-files", "--stage", "--", submodule)
    if proc.returncode != 0:
        raise RuntimeError(
            f"git ls-files --stage {submodule} failed: {proc.stderr.strip()}"
        )
    lines = [line for line in proc.stdout.splitlines() if line.strip()]
    if len(lines) != 1:
        raise RuntimeError(
            f"expected one gitlink entry for {submodule!r} in {workspace}, "
            f"got {lines!r}"
        )
    meta, path = lines[0].split("\t", 1)
    parts = meta.split()
    if (
        len(parts) != GIT_STAGE_META_FIELDS
        or parts[0] != GITLINK_MODE
        or path != submodule
    ):
        raise RuntimeError(
            f"{submodule!r} in {workspace} is not a gitlink submodule: "
            f"{lines[0]!r}"
        )
    return parts[1]


def checkout_head_commit(repo_dir: str) -> str:
    """Return HEAD commit SHA of `repo_dir`, failing if uninitialized."""
    top = git_run(repo_dir, "rev-parse", "--show-toplevel")
    if top.returncode != 0:
        raise RuntimeError(
            f"cannot resolve git root for {repo_dir}: {top.stderr.strip()}"
        )
    if os.path.realpath(top.stdout.strip()) != os.path.realpath(repo_dir):
        raise RuntimeError(
            f"{repo_dir} is not an initialized git checkout "
            f"(git toplevel is {top.stdout.strip()!r}); run "
            "`git submodule update --init --recursive`"
        )
    proc = git_run(repo_dir, "rev-parse", "--verify", "HEAD^{commit}")
    if proc.returncode != 0:
        raise RuntimeError(
            f"cannot resolve HEAD in {repo_dir}: {proc.stderr.strip()}"
        )
    return proc.stdout.strip()


def require_workspace_git_root(
    case: unittest.TestCase, workspace: str
) -> None:
    """Skip if `workspace` has no `.git`; else assert it is its git toplevel."""
    if not os.path.exists(os.path.join(workspace, ".git")):
        case.skipTest(f"{workspace} has no .git entry (e.g. git archive)")
    top = git_run(workspace, "rev-parse", "--show-toplevel")
    case.assertEqual(
        top.returncode,
        0,
        f"git rev-parse --show-toplevel failed in {workspace}: "
        f"{top.stderr.strip()}",
    )
    case.assertEqual(
        os.path.realpath(top.stdout.strip()),
        os.path.realpath(workspace),
        f"{workspace} is not its git repository root ({top.stdout.strip()})",
    )


def check_submodule_at_recorded_commit(
    superproject_dir: str,
    submodule_rel: str,
    *,
    checkout_dir: str | None = None,
    display_path: str | None = None,
    hint: str | None = None,
) -> str | None:
    """Return an error string unless submodule HEAD matches its gitlink."""
    recorded = recorded_submodule_commit(superproject_dir, submodule_rel)
    target_dir = checkout_dir or os.path.join(superproject_dir, submodule_rel)
    actual = checkout_head_commit(target_dir)
    if actual != recorded:
        shown = display_path or submodule_rel
        remedy = hint or (
            f"run `git submodule update --init --recursive` "
            f"(or `git add {submodule_rel}` when intentionally moving the pin)"
        )
        return (
            f"{shown} is checked out at {actual}, but its superproject records "
            f"{recorded}; {remedy}"
        )
    return None


@dataclass(frozen=True)
class SharedDepsSpec:
    """Declarative spec for checking shared `bazel_dep` versions."""

    label: str
    required_deps: tuple[str, ...]
    module_rel_path: str | None = None
    use_talos_module: bool = False


@dataclass(frozen=True)
class SubmodulePinSpec:
    """Declarative spec for checking one gitlink submodule commit."""

    submodule_rel: str
    superproject_rel: str = ""
    skip_if_outside_workspace: bool = False
    display_path: str = ""
    hint: str = ""


class RobotPinTestMixin:
    """Reusable `unittest.TestCase` mixin for robot-repository pin checks."""

    ROBOT_MODULE_ENV: str = "ROBOT_MODULE_BAZEL"
    TALOS_MODULE_ENV: str = "TALOS_MODULE_BAZEL"
    TALOS_PIN_TEST_ENV: str | None = "TALOS_PIN_TEST"

    @classmethod
    def setUpClass(cls) -> None:
        cls.robot_module = os.path.realpath(
            rlocation_from_env(cls.ROBOT_MODULE_ENV)
        )
        cls.talos_module = os.path.realpath(
            rlocation_from_env(cls.TALOS_MODULE_ENV)
        )
        cls.talos_pin_test = (
            os.path.realpath(rlocation_from_env(cls.TALOS_PIN_TEST_ENV))
            if cls.TALOS_PIN_TEST_ENV
            else None
        )
        cls.workspace = os.path.dirname(cls.robot_module)
        cls.talos = os.path.dirname(cls.talos_module)

    def assert_talos_pin_fixture(self) -> None:
        self.assertIsNotNone(
            self.talos_pin_test, "TALOS_PIN_TEST_ENV is not configured"
        )
        err = check_talos_pin_test_fixture(self.talos_pin_test, self.talos)
        self.assertIsNone(err, err)

    def assert_shared_deps_match(self, spec: SharedDepsSpec) -> None:
        if spec.use_talos_module:
            other_module = self.talos_module
        else:
            self.assertIsNotNone(
                spec.module_rel_path,
                f"SharedDepsSpec({spec.label!r}) needs module_rel_path",
            )
            other_module = os.path.join(self.workspace, spec.module_rel_path)
            self.assertTrue(
                os.path.isfile(other_module),
                f"{other_module} is missing; run "
                "`git submodule update --init --recursive`",
            )
        ours = bazel_deps(read_text(self.robot_module), self.robot_module)
        theirs = bazel_deps(read_text(other_module), other_module)
        err = check_shared_deps(
            ours,
            theirs,
            spec.required_deps,
            self.robot_module,
            other_module,
            spec.label,
        )
        self.assertIsNone(err, err)

    def assert_local_path_overrides(
        self, expected_rel_paths: Mapping[str, str]
    ) -> None:
        overrides = local_path_overrides(
            read_text(self.robot_module), self.robot_module
        )
        err = check_local_path_overrides(
            overrides, expected_rel_paths, self.workspace, self.robot_module
        )
        self.assertIsNone(err, err)

    def assert_apple_support_precedes_rules_cc(self) -> None:
        ours = bazel_deps(read_text(self.robot_module), self.robot_module)
        err = check_apple_support_order(ours, self.robot_module)
        self.assertIsNone(err, err)

    def assert_submodule_pinned(self, spec: SubmodulePinSpec) -> None:
        require_workspace_git_root(self, self.workspace)
        superproject = (
            os.path.join(self.workspace, spec.superproject_rel)
            if spec.superproject_rel
            else self.workspace
        )
        expected_dir = os.path.realpath(
            os.path.join(superproject, spec.submodule_rel)
        )
        if spec.skip_if_outside_workspace and spec.submodule_rel == "talos":
            if self.talos != expected_dir:
                self.skipTest(
                    f"@talos ({self.talos}) is overridden outside "
                    f"{expected_dir}"
                )
        display = spec.display_path or (
            os.path.join(spec.superproject_rel, spec.submodule_rel)
            if spec.superproject_rel
            else f"{spec.submodule_rel}/"
        )
        err = check_submodule_at_recorded_commit(
            superproject,
            spec.submodule_rel,
            checkout_dir=expected_dir,
            display_path=display,
            hint=spec.hint or None,
        )
        self.assertIsNone(err, err)


def make_robot_pin_test_case(
    *,
    shared_deps: Sequence[SharedDepsSpec] = (),
    local_overrides: Mapping[str, str] | None = None,
    submodules: Sequence[SubmodulePinSpec] = (),
    check_apple_support: bool = True,
    check_talos_pin_fixture: bool = True,
    robot_module_env: str = "ROBOT_MODULE_BAZEL",
    talos_module_env: str = "TALOS_MODULE_BAZEL",
    talos_pin_test_env: str | None = "TALOS_PIN_TEST",
    class_name: str = "RobotPinTest",
) -> type[unittest.TestCase]:
    """Build a declarative `unittest.TestCase` for a robot repo's pins."""
    attrs: dict[str, object] = {
        "ROBOT_MODULE_ENV": robot_module_env,
        "TALOS_MODULE_ENV": talos_module_env,
        "TALOS_PIN_TEST_ENV": talos_pin_test_env,
    }

    if check_talos_pin_fixture:
        def test_talos_pin_test_equals_pinned_fixture(self) -> None:
            self.assert_talos_pin_fixture()

        attrs["test_talos_pin_test_equals_pinned_fixture"] = (
            test_talos_pin_test_equals_pinned_fixture
        )

    for spec in shared_deps:
        safe = "".join(c if c.isalnum() else "_" for c in spec.label.lower())
        method_name = f"test_duplicated_module_versions_match_{safe}"

        def _make_shared(bound_spec: SharedDepsSpec):
            def _test(self) -> None:
                self.assert_shared_deps_match(bound_spec)

            return _test

        attrs[method_name] = _make_shared(spec)

    if local_overrides:
        frozen_overrides = dict(local_overrides)

        def test_local_path_overrides_resolve_to_submodules(self) -> None:
            self.assert_local_path_overrides(frozen_overrides)

        attrs["test_local_path_overrides_resolve_to_submodules"] = (
            test_local_path_overrides_resolve_to_submodules
        )

    if check_apple_support:
        def test_apple_support_precedes_rules_cc(self) -> None:
            self.assert_apple_support_precedes_rules_cc()

        attrs["test_apple_support_precedes_rules_cc"] = (
            test_apple_support_precedes_rules_cc
        )

    for spec in submodules:
        joined = (
            f"{spec.superproject_rel}_{spec.submodule_rel}"
            if spec.superproject_rel
            else spec.submodule_rel
        )
        safe = "".join(c if c.isalnum() else "_" for c in joined.lower())
        method_name = f"test_submodule_{safe}_is_at_recorded_commit"

        def _make_sub(bound_spec: SubmodulePinSpec):
            def _test(self) -> None:
                self.assert_submodule_pinned(bound_spec)

            return _test

        attrs[method_name] = _make_sub(spec)

    return type(class_name, (RobotPinTestMixin, unittest.TestCase), attrs)
