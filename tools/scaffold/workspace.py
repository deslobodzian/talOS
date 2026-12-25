"""Workspace layout, TOML resource scanning, simulation setup, and write planning."""

import ast
import collections
import os
import posixpath
import re
import tomllib
import typing

from tools import sync_manifest

from .common import (
    MAX_CAN_ID,
    MAX_DIO,
    PERIOD_US,
    TELEOP_BUTTONS,
    TELEOP_NODE,
    Refused,
    check_kind,
    check_name,
    checkout_problem,
    fill,
    in_contents_cache,
    in_output_base,
    pascal,
    read,
    register_package_scope,
    rel,
    talos_checkout,
    validate_standalone_target,
)
from .packages import package_files
from .starlark_edit import (
    SIM_TESTS,
    find_build_file,
    find_calls,
    retarget_talos_sim,
    sim_test_loads,
    str_const,
)
from .templates_estimator import ESTIMATOR_SUBSYSTEM_TOML
from .templates_roller import ROLLER_SUBSYSTEM_TOML
from .templates_toml import (
    MANIFEST_ENTRY,
    POSITION_RAW_SUBSYSTEM_TOML,
    POSITION_SUBSYSTEM_TOML,
    SUBSYSTEM_TOML,
    simulation_block,
    without_producer,
)

def _walk_dict_entries(value, match):
    """Yield matched values from nested dicts/lists without recursing into matches."""
    if isinstance(value, dict):
        for key, item in value.items():
            if match(key, item):
                yield item
            else:
                yield from _walk_dict_entries(item, match)
    elif isinstance(value, list):
        for item in value:
            yield from _walk_dict_entries(item, match)


def int_values(tree, keys):
    """Every int under one of `keys` anywhere in `tree` (nested dicts and
    lists)."""
    return set(_walk_dict_entries(
        tree, lambda k, v: k in keys and isinstance(v, int)))


def table_values(tree, key):
    """Every value under `key` anywhere in `tree` (nested dicts and
    lists)."""
    return list(_walk_dict_entries(tree, lambda k, _: k == key))


def _effective(root, config, overrides=None, err_prefix="cannot read",
               context=""):
    """Call `sync_manifest.effective`, translating ManifestError to Refused."""
    try:
        return sync_manifest.effective(root, config, overrides=overrides)
    except sync_manifest.ManifestError as err:
        raise Refused(f"{err_prefix} {config}{context}: {err}")


def generate_manifest(root, path, overrides=None, verb="regenerate"):
    """Call `sync_manifest.generate`, translating ManifestError to Refused."""
    try:
        return sync_manifest.generate(root, path, overrides=overrides)
    except sync_manifest.ManifestError as err:
        raise Refused(f"cannot {verb} the manifest of {path}: {err}")


def _load_toml_optional(path):
    """Parse TOML at `path`, returning None if unreadable or invalid."""
    try:
        with open(path, "rb") as f:
            return tomllib.load(f)
    except (OSError, tomllib.TOMLDecodeError):
        return None


def _is_sim_only(doc):
    return isinstance(doc, dict) and doc.get("robot", {}).get("simulation_only") is True


def _toml_configs_in_dir(root, cfg_dir_rel):
    """Sorted workspace-relative `*.toml` paths directly inside `cfg_dir_rel`."""
    cfg_dir = os.path.join(root, cfg_dir_rel)
    if not os.path.isdir(cfg_dir):
        return []
    return [
        posixpath.normpath(posixpath.join(cfg_dir_rel, entry))
        for entry in sorted(os.listdir(cfg_dir))
        if entry.endswith(".toml") and os.path.isfile(os.path.join(cfg_dir, entry))
    ]


def used_can_ids(subsystems):
    """Every can_id in the effective [subsystems] view: inherited through
    `include`, layered from `defaults` files, read from custom `path`s."""
    return int_values(subsystems, ("can_id",))


def mxp_pwm_shared_dio(channel):
    """The DIO pin an MXP PWM channel shares (talOS/hardware/config.h
    MxpPwmSharedDio): PWM 10..13 are DIO 10..13 and PWM 14..19 are DIO
    18..23; a header PWM channel (0..9) shares none (None)."""
    if 10 <= channel <= 13:
        return channel
    if 14 <= channel <= 19:
        return channel + 4
    return None


def used_dio_channels(subsystems):
    """Every DIO pin in the effective [subsystems] view: a DIO channel
    (dio, dio_a, dio_b) and the pin an MXP PWM output's channel holds."""
    used = int_values(subsystems, ("dio", "dio_a", "dio_b"))
    pwm = set()
    for outputs in table_values(subsystems, "pwm_outputs"):
        if isinstance(outputs, dict):
            pwm |= int_values(outputs, ("channel",))
    return used | {pin for pin in map(mxp_pwm_shared_dio, pwm)
                   if pin is not None}


def free_dio_channel(used):
    """The lowest DIO channel, 0..MAX_DIO, not in `used`, or None."""
    return next((i for i in range(MAX_DIO + 1) if i not in used), None)


# A binding a subsystem file keeps commented until its gains are tuned, as
# this scaffold writes it: `# [[teleop.bindings]]` and its `# key = value`
# lines.
COMMENTED_BINDING = re.compile(
    r"^#[ \t]*\[\[teleop\.bindings\]\][ \t]*\n((?:#[ \t]*\w+[ \t]*=.*\n)*)",
    re.M)


class Layout(typing.NamedTuple):
    """Where a robot keeps its config and node packages, all paths relative
    to the workspace root ("" is the root itself)."""
    config: str  # the robot config the [[subsystems]] entry goes in
    packages: str  # the directory that holds the robot's node packages
    talos: str  # label prefix of talOS: "" in talOS, "@talos" outside it
    configs_root: str  # searched for other configs that include `config`

    @property
    def configuration(self):
        return posixpath.dirname(self.config)

    def package(self, name):
        return posixpath.join(self.packages, name)


def talos_robots(root):
    """The robot directories at the root of the talOS workspace `root`: each
    holds main_processor/configuration/robot.toml (layout_of)."""
    return sorted(
        entry for entry in os.listdir(root)
        if not entry.startswith((".", "bazel-")) and os.path.isfile(
            os.path.join(root, layout_of(entry).config)))


def layout_of(robot):
    """`robot` as a Layout: a Layout as it is, a robot directory of talOS
    (`<robot>/main_processor/{configuration/robot.toml,<name>}`) otherwise."""
    if isinstance(robot, Layout):
        return robot
    processor = f"{robot}/main_processor"
    return Layout(f"{processor}/configuration/robot.toml", processor, "",
                  robot)


def _talos_repo_name_from_module(workspace_root):
    """Apparent repository name for `talos` declared by
    `bazel_dep(name = "talos", repo_name = ...)` in `<workspace_root>/MODULE.bazel`
    via Python `ast`, or None if absent or unreadable."""
    if not workspace_root:
        return None
    module_path = os.path.join(workspace_root, "MODULE.bazel")
    if not os.path.isfile(module_path):
        return None
    try:
        with open(module_path, encoding="utf-8") as f:
            tree = ast.parse(f.read(), filename=module_path)
    except (OSError, SyntaxError):
        return None
    for node in find_calls(tree, "bazel_dep"):
        kwargs = {
            kw.arg: val for kw in node.keywords
            if kw.arg in ("name", "repo_name")
            and (val := str_const(kw.value)) is not None
        }
        name = kwargs.get("name") or (
            str_const(node.args[0]) if node.args else None)
        if name == "talos":
            return kwargs.get("repo_name") or None
    return None


def talos_module(workspace_root=None):
    """The label prefix of talOS as the workspace being worked in names it:
    "" when talOS is the main repository, else `@<apparent>` from
    `sync_manifest.talos_repo_prefix()` (and `<workspace>/MODULE.bazel`'s
    `bazel_dep(name = "talos", repo_name = ...)` when present)."""
    prefix = sync_manifest.talos_repo_prefix().removesuffix("//")
    if not prefix:
        return ""
    root = (workspace_root if workspace_root is not None
            else os.environ.get("BUILD_WORKSPACE_DIRECTORY"))
    if repo_name := _talos_repo_name_from_module(root):
        return f"@{repo_name}"
    return prefix


# A robot repository's config when --config is not given: the layout of
# examples/robot_repo, then a talOS robot's moved into its own repository.
DEPENDENT_CONFIGS = ("robot.toml", "main_processor/configuration/robot.toml")


def dependent_layout(root, config=None, packages=None, talos="@talos"):
    """The Layout of the robot repository at `root`, which depends on talOS
    as `talos`. `config`: the robot config (default: the first of
    DEPENDENT_CONFIGS that exists). `packages`: where node packages go
    (default: package_dir's choice)."""
    if config is None:
        config = next((c for c in DEPENDENT_CONFIGS
                       if os.path.isfile(os.path.join(root, c))), None)
        if config is None:
            raise Refused(f"no {' or '.join(DEPENDENT_CONFIGS)} in {root}; "
                          "name the robot config with --config")
    config = in_repository(root, config, "--config")
    if not os.path.isfile(os.path.join(root, config)):
        raise Refused(f"--config {config} not found")
    if packages is None:
        subsystems, _ = _effective(root, config)
        packages = package_dir(subsystems, config)
    packages = in_repository(root, packages, "--package-dir")
    return Layout(config, packages, talos, "")


REPOSITORY_MARKERS = ("MODULE.bazel", "WORKSPACE", "WORKSPACE.bazel")


def in_repository(root, path, flag):
    """`path` (relative to `root`, or absolute) as a path relative to the
    repository at `root` ("" for the root itself), refused naming `flag`
    when it resolves outside the repository (after `..` and symlinks) or
    into a repository nested in it, such as the talos/ submodule: its labels
    would name nothing, and its writes would land outside the robot. An
    absolute path inside the repository is taken as its relative form."""
    top = os.path.realpath(root)
    full = os.path.realpath(os.path.join(root, path))
    relative = os.path.relpath(full, top).replace(os.sep, "/")
    if relative == ".." or relative.startswith("../"):
        raise Refused(f"{flag} {path} is outside the robot repository {root}")
    relative = "" if relative == "." else relative
    parts = relative.split("/") if relative else []
    for depth in range(1, len(parts) + 1):
        directory = os.path.join(top, *parts[:depth])
        if any(os.path.isfile(os.path.join(directory, marker))
               for marker in REPOSITORY_MARKERS):
            nested = "/".join(parts[:depth])
            raise Refused(f"{flag} {path} is in {nested}/, a repository "
                          "nested in the robot repository (it holds a "
                          "MODULE.bazel or WORKSPACE), not the robot's")
    return relative


def package_dir(subsystems, config):
    """Where the robot of `config` keeps its node packages: the directory
    holding most of its own nodes' packages (`//gate:node` -> "",
    `//main_processor/shooter:node` -> "main_processor"); with none, the
    config's directory, or its parent when that is `configuration`, as in a
    talOS robot."""
    parents = collections.Counter()
    for table in subsystems.values():
        node = table.get("node") if isinstance(table, dict) else None
        if isinstance(node, str) and node.startswith("//"):
            parents[posixpath.dirname(node[2:].partition(":")[0])] += 1
    if parents:
        return parents.most_common(1)[0][0]
    directory = posixpath.dirname(config)
    if posixpath.basename(directory) == "configuration":
        return posixpath.dirname(directory)
    return directory


def teleop_button(root, robot):
    """The lowest of TELEOP_BUTTONS that no joystick 0 button of `robot` (a
    robot directory or a Layout) takes: a [[teleop.bindings]] button in the
    effective view of its config or of its simulation config, one still
    commented in a file they read, or a node's `*_button_id` parameter
    (driver's rezero_button_id)."""
    layout = layout_of(robot)
    configs = [layout.config]
    sim, sim_exists = sim_config(root, layout)
    if sim_exists:
        configs.append(sim)
    taken, files = set(), set()
    for config in configs:
        subsystems, read_files = _effective(root, config)
        files.update([config, *read_files])
        for table in subsystems.values():
            for binding in table.get("teleop", {}).get("bindings", []):
                if (binding.get("port", 0) == 0
                        and isinstance(binding.get("button"), int)):
                    taken.add(binding["button"])
            taken.update(value for key, value in table.items()
                         if key.endswith("_button_id")
                         and isinstance(value, int))
    binding_files = []
    for path in sorted(files):
        if not path.endswith(".toml"):
            continue  # A robot model or other binary the config names.
        with open(os.path.join(root, path), encoding="utf-8") as f:
            text = f.read()
        try:
            header = tomllib.loads(text).get("subsystem", {})
        except tomllib.TOMLDecodeError:
            header = {}
        node = header.get("node")
        if isinstance(node, str) and node.endswith(TELEOP_NODE):
            continue
        if "teleop.bindings" in text or "_button_id" in text:
            binding_files.append(path)
        for match in COMMENTED_BINDING.finditer(text):
            keys = dict(re.findall(r"^#[ \t]*(\w+)[ \t]*=[ \t]*(\S+)",
                                   match.group(1), re.M))
            if keys.get("port", "0") == "0" and keys.get("button",
                                                         "").isdigit():
                taken.add(int(keys["button"]))
    button = next((b for b in TELEOP_BUTTONS if b not in taken), None)
    if button is None:
        raise Refused(
            f"every joystick 0 button {TELEOP_BUTTONS[0]}.."
            f"{TELEOP_BUTTONS[-1]} is bound (live or commented) in "
            f"{', '.join(binding_files)}; free one for the new binding")
    return button


def plan(root, robot, name, lang, kind="velocity", raw=False, wire_sim=False):
    """([(path, old content or None, new content)], placeholder CAN id, or
    None for an estimator, which owns no devices). `robot`: a robot directory
    of talOS, or the Layout of a robot repository (dependent_layout)."""
    if problem := check_name(name) or check_kind(name, lang, kind, raw):
        raise Refused(problem)
    if wire_sim and kind == "estimator":
        raise Refused("--wire-sim wires a mechanism into simulation; "
                      "--type estimator owns no devices")
    layout = layout_of(robot)
    config = layout.config
    configuration = os.path.join(root, layout.configuration)
    robot_toml = os.path.join(root, config)
    if not os.path.isfile(robot_toml):
        raise Refused(f"{config} not found; is --robot right?")
    package = os.path.join(root, layout.package(name))
    subsystem_toml = os.path.join(configuration, "subsystems", f"{name}.toml")
    if os.path.exists(package):
        raise Refused(f"{rel(root, package)} already exists")
    if os.path.exists(subsystem_toml):
        raise Refused(f"{rel(root, subsystem_toml)} already exists")
    subsystems, _ = _effective(root, config)
    if name in subsystems:
        raise Refused(f"{config} already has subsystem '{name}'")

    can_id = button = None
    if kind != "estimator":
        button = teleop_button(root, layout)
        used = used_can_ids(subsystems)
        can_id = next((i for i in range(1, MAX_CAN_ID + 1) if i not in used),
                      None)
        if can_id is None:
            raise Refused(f"every CAN id 1..{MAX_CAN_ID} is taken in "
                          f"{rel(root, configuration)}")
    dio = None
    if kind in ("position", "roller"):
        dio = free_dio_channel(used_dio_channels(subsystems))
        if dio is None:
            raise Refused(f"every DIO channel 0..{MAX_DIO} is taken in "
                          f"{rel(root, configuration)}")

    writes = [(os.path.join(package, path), None, content)
              for path, content in package_files(
                  name, lang, kind=kind, raw=raw,
                  talos=layout.talos).items()]
    subsystem = fill(
        POSITION_RAW_SUBSYSTEM_TOML if raw else
        {"velocity": SUBSYSTEM_TOML,
         "position": POSITION_SUBSYSTEM_TOML,
         "roller": ROLLER_SUBSYSTEM_TOML,
         "estimator": ESTIMATOR_SUBSYSTEM_TOML}[kind],
        NAME=name, PASCAL=pascal(name), CONFIG=config,
        PACKAGE=layout.package(name), PERIOD=PERIOD_US,
        CAN_ID=can_id, DIO=dio, BUTTON=button, TALOS=layout.talos)
    configs = including_configs(root, layout)
    if kind != "estimator" and coverage_required(root, configs):
        subsystem = without_producer(subsystem, name)
    writes.append((subsystem_toml, None, subsystem))

    old = read(robot_toml)
    new_robot = old.rstrip("\n") + "\n" + fill(MANIFEST_ENTRY, NAME=name)
    writes.append((robot_toml, old, new_robot))

    overrides = {config: new_robot, rel(root, subsystem_toml): subsystem}
    # A robot repository has no simulation config until its first
    # mechanism: give it one, with the tests that check it.
    sim_writes = (robot_sim_files(root, layout, overrides)
                  if layout.talos and kind != "estimator" else [])
    if wire_sim:
        pending_sim = next(
            ((rel(root, path), content) for path, old_c, content in sim_writes
             if old_c is None and path.endswith(".toml")),
            None,
        )
        sim_path = find_wire_sim_config(root, layout, configs, pending_sim)
        block = simulation_block(name, kind, button, raw,
                                 posixpath.basename(config))
        full_sim = os.path.join(root, sim_path)
        if pending_sim is not None and pending_sim[0] == sim_path:
            new_sim = pending_sim[1].rstrip("\n") + "\n\n" + block
            _validate_wired_sim(root, sim_path, new_sim, overrides, name)
            manifest_rel = sync_manifest.manifest_path(sim_path)
            new_manifest = generate_manifest(
                root, sim_path, overrides={**overrides, sim_path: new_sim})
            sim_writes = [
                (full_sim, None, new_sim) if p == full_sim else
                (p, old_c, new_manifest) if rel(root, p) == manifest_rel else
                (p, old_c, content)
                for p, old_c, content in sim_writes
            ]
        else:
            old_sim = read(full_sim)
            new_sim = old_sim.rstrip("\n") + "\n\n" + block
            _validate_wired_sim(root, sim_path, new_sim, overrides, name)
            overrides[sim_path] = new_sim
            writes.append((full_sim, old_sim, new_sim))

    # The bundle and graph test take their node and file lists from the
    # generated manifest, so regenerate it from the edited config, and every
    # other manifest in the robot whose config reads it (an `include` of
    # it), which the new entry changes too.
    for path in configs:
        manifest = generate_manifest(root, path, overrides=overrides)
        manifest_file = os.path.join(root, sync_manifest.manifest_path(path))
        old = read(manifest_file) if os.path.isfile(manifest_file) else None
        writes.append((manifest_file, old, manifest))
    writes += sim_writes
    if layout.talos:
        req_path = os.path.join(root, "docs", "REQUIREMENTS.md")
        if os.path.isfile(req_path):
            old_req = read(req_path)
            status, new_req = register_package_scope(old_req, layout.package(name))
            if status == "inserted":
                writes.append((req_path, old_req, new_req))
    return writes, can_id


def including_configs(root, robot):
    """The config of `robot` (a robot directory or a Layout), then every
    other config of the robot that has a manifest and reads it (an `include`
    of it): the configs a new [[subsystems]] entry changes."""
    layout = layout_of(robot)
    configs = [layout.config]
    for other in robot_configs(root, layout.configs_root):
        if other == layout.config:
            continue
        try:
            _, files = sync_manifest.resolve(root, other)
        except sync_manifest.ManifestError as err:
            raise Refused(f"cannot regenerate the manifest of {other}: {err}")
        if layout.config in files:
            configs.append(other)
    return configs


def coverage_required(root, configs):
    """Whether any of `configs` resolves [robot] require_target_coverage
    true (talOS/configuration/config_parser.h: the key, which defaults to
    `commissioned`), with its `include` (one level) merged under it."""
    for path in configs:
        robot = robot_table(root, path)
        if robot.get("require_target_coverage",
                     robot.get("commissioned", False)) is True:
            return True
    return False


def robot_table(root, config):
    """The [robot] table of `config` with its `include` (one level) merged
    under it, as config_parser.h resolves it."""
    with open(os.path.join(root, config), "rb") as f:
        table = tomllib.load(f)
    robot = {}
    include = table.get("include")
    if isinstance(include, str):
        base = (include if posixpath.isabs(include) else posixpath.join(
            posixpath.dirname(config), include))
        with open(os.path.join(root, base), "rb") as f:
            robot.update(tomllib.load(f).get("robot", {}))
    robot.update(table.get("robot", {}))
    return robot


# The hardware bridge and simulator talOS provides, as a robot repository
# names them; used for the printed build when [robot] names neither. The
# launcher itself starts a simulator only when the config names one
# (talOS/launcher/roster.cc).
DEFAULT_PROGRAMS = {"hardware_node": "//talOS/bridge:hardware_node",
                    "sim_gateway": "//talOS/simulation:sim_gateway"}


def sim_programs(root, config, talos):
    """Labels of the hardware bridge and simulator `config` runs: its
    [robot] hardware_node and sim_gateway, else talOS's."""
    robot = robot_table(root, config)
    return [robot.get(key) if isinstance(robot.get(key), str)
            else talos + label for key, label in DEFAULT_PROGRAMS.items()]


def sim_target_config(root, overrides=None):
    """The config the root package's talos_sim (`//:sim`, else the only
    one) runs, workspace-relative, or None if the BUILD file has none or
    names it by anything but a string literal. `overrides`, when given, maps
    absolute paths to pending file contents (for --dry-run)."""
    overrides = overrides or {}
    for build in ("BUILD.bazel", "BUILD"):
        path = os.path.join(root, build)
        if path in overrides:
            text = overrides[path]
            break
        if os.path.isfile(path):
            with open(path, encoding="utf-8") as f:
                text = f.read()
            break
    else:
        return None
    try:
        module = ast.parse(text)
    except SyntaxError:
        return None
    # Every talos_sim, its config None when it is no string literal: a
    # //:sim (or an only target) whose config cannot be read runs an
    # unknown config, never another target's.
    configs = []
    for node in find_calls(module, "talos_sim"):
        keywords = {k.arg: k.value for k in node.keywords}
        configs.append((
            getattr(keywords.get("name"), "value", None),
            str_const(keywords.get("config"))))
    sims = [config for name, config in configs if name == "sim"]
    label = (sims[0] if len(sims) == 1 else None) if sims else (
        configs[0][1] if len(configs) == 1 else None)
    if label is None:
        return None
    if label.startswith("//"):
        package, _, target = label[2:].partition(":")
        return posixpath.join(package, target or posixpath.basename(package))
    return label.removeprefix(":")


def robot_configs(root, directory):
    """Workspace-relative configs under `directory` that have a manifest,
    outside any repository nested in it (a robot repository's talOS
    submodule)."""
    found = []
    top = os.path.join(root, directory)
    for current, dirs, files in os.walk(top):
        if current != top and any(f in files for f in REPOSITORY_MARKERS):
            dirs[:] = []
            continue
        dirs[:] = sorted(d for d in dirs if not d.startswith((".", "bazel-")))
        for f in sorted(files):
            if f.endswith("_manifest.bzl"):
                stem = f.removesuffix("_manifest.bzl")
                config = os.path.join(current, stem + ".toml")
                if os.path.isfile(config):
                    found.append(rel(root, config))
    return found


def plan_standalone(target_dir, name, lang, talos_root, kind="velocity",
                    raw=False):
    """[(path, None, content)] for a standalone Bzlmod subsystem repository
    that builds against the talOS checkout at `talos_root` as it stands.

    Writes `local_path_override` (and `.bazelrc`'s import) using
    `os.path.relpath` from `target_dir` to `talos_root` (with resolved real
    paths), matching `new_robot`'s accepted relative-path policy."""
    if problem := check_name(name) or check_kind(name, lang, kind, raw):
        raise Refused(problem)
    _, talos_real, target_real = validate_standalone_target(
        target_dir, talos_root, "standalone")
    files = package_files(name, lang, standalone=True, kind=kind, raw=raw)
    # Real paths, so a symlinked directory (macOS /tmp) cannot skew it.
    talos_path = os.path.relpath(talos_real, target_real).replace(os.sep, "/")
    files["MODULE.bazel"] += (
        "\n# The talOS checkout this repository was generated from. Replace it\n"
        "# with a registry version once talos is published to one.\n"
        "local_path_override(\n"
        '    module_name = "talos",\n'
        f'    path = "{talos_path}",\n'
        ")\n")
    # talOS's build flags and Bazel version are per workspace, not carried
    # by the module: the new workspace imports the flags from the checkout
    # the override names (the same path) and takes its Bazel version.
    if not os.path.isfile(os.path.join(talos_root, "talos.bazelrc")):
        raise Refused(f"{talos_root} has no talos.bazelrc for the new "
                      "repository's .bazelrc to import; it is not a talOS "
                      "checkout this tool can build against")
    if not os.path.isfile(os.path.join(talos_root, ".bazelversion")):
        raise Refused(f"{talos_root} has no .bazelversion for the new "
                      "repository to take its Bazel version from; it is not "
                      "a talOS checkout this tool can build against")
    files[".bazelrc"] = (
        "# talOS's build flags, from the talOS checkout MODULE.bazel's\n"
        "# local_path_override names (the same path).\n"
        f"import %workspace%/{talos_path}/talos.bazelrc\n")
    files[".bazelversion"] = read(os.path.join(talos_root, ".bazelversion"))
    return [(os.path.join(target_dir, path), None, content)
            for path, content in files.items()]


# The robot's simulation-only configs, in the order next_steps looks for
# one: `include = "robot.toml"` plus each mechanism's simulation block.
# new_robot writes robot_sim.toml with its manifest (in a robot
# repository the first mechanism's scaffold does: robot_sim_files); bench's
# is robot_physics_sim.toml.
SIM_CONFIGS = ("robot_sim.toml", "robot_physics_sim.toml")

SIM_CONFIG_HEADER = """\
# Simulation only: ./sim.sh --config @CONFIG@ --sim-gateway
# robot.toml never reads this file, so nothing here reaches the robot.
include = "robot.toml"

[robot]
# The launcher and hardware_node refuse this config without --sim.
simulation_only = true
"""


def _config_includes(doc, config_path):
    """Workspace-relative paths `doc`'s `include` resolves to."""
    inc = doc.get("include")
    items = ([inc] if isinstance(inc, str) else
             inc if isinstance(inc, list) else [])
    here = posixpath.dirname(config_path)
    return [
        posixpath.normpath(item if posixpath.isabs(item) else
                           posixpath.join(here, item))
        for item in items if isinstance(item, str)
    ]


def _sibling_sim_configs(root, layout):
    """Sorted workspace-relative `*.toml` beside `layout.config` that set
    `[robot] simulation_only = true` and include `layout.config`."""
    target_config = posixpath.normpath(layout.config)
    return [
        candidate
        for candidate in _toml_configs_in_dir(root, layout.configuration)
        if candidate != target_config
        and (doc := _load_toml_optional(os.path.join(root, candidate))) is not None
        and _is_sim_only(doc)
        and target_config in _config_includes(doc, candidate)
    ]


def _assert_not_included_by_real_config(root, layout, sim_path, configs):
    """Fail closed if `layout.config` or any non-simulation_only config
    includes `sim_path`."""
    target = posixpath.normpath(sim_path)
    checked = set(configs) | set(_toml_configs_in_dir(root, layout.configuration))
    for path in sorted(checked):
        norm = posixpath.normpath(path)
        if norm == target:
            continue
        doc = _load_toml_optional(os.path.join(root, norm))
        if doc is None or _is_sim_only(doc):
            continue
        if target in _config_includes(doc, norm):
            raise Refused(
                f"{norm} includes {sim_path} without simulation_only = true; "
                "refusing --wire-sim so simulation values cannot reach a real "
                "robot")


def _validate_wired_sim(root, sim_path, new_sim, overrides, name):
    """Verify the edited simulation config parses and resolves cleanly."""
    try:
        tomllib.loads(new_sim)
    except tomllib.TOMLDecodeError as err:
        raise Refused(f"wired simulation block makes {sim_path} invalid "
                      f"TOML: {err}") from err
    subsystems, _ = _effective(
        root, sim_path, overrides={**overrides, sim_path: new_sim},
        err_prefix="cannot resolve", context=" with --wire-sim")
    if name not in subsystems:
        raise Refused(f"{sim_path} does not include subsystem '{name}' after "
                      "wiring; refusing --wire-sim")


def find_wire_sim_config(root, robot, configs=(), pending_sim=None):
    """Workspace-relative path of the `simulation_only = true` config beside
    `robot`'s config to append `simulation_block` to, or Refused."""
    layout = layout_of(robot)
    target_config = posixpath.normpath(layout.config)
    sim_path = None
    doc = None
    for name in SIM_CONFIGS:
        candidate = posixpath.normpath(
            posixpath.join(layout.configuration, name))
        full = os.path.join(root, candidate)
        if not os.path.isfile(full):
            continue
        if candidate == target_config:
            raise Refused(
                f"{candidate} is the primary robot config; refusing --wire-sim")
        try:
            with open(full, "rb") as f:
                doc = tomllib.load(f)
        except (OSError, tomllib.TOMLDecodeError) as err:
            raise Refused(f"cannot read {candidate} for --wire-sim: {err}")
        if not _is_sim_only(doc):
            raise Refused(
                f"{candidate} does not set [robot] simulation_only = true; "
                "refusing --wire-sim")
        if target_config not in _config_includes(doc, candidate):
            raise Refused(
                f"{candidate} does not include {target_config}; "
                "refusing --wire-sim")
        sim_path = candidate
        break
    if sim_path is None:
        siblings = _sibling_sim_configs(root, layout)
        if len(siblings) == 1:
            sim_path = siblings[0]
        elif len(siblings) > 1:
            raise Refused(
                f"multiple simulation_only = true configs beside "
                f"{layout.config}: {', '.join(siblings)}")
        elif pending_sim is not None:
            candidate, text = pending_sim
            doc = tomllib.loads(text)
            if (_is_sim_only(doc)
                    and target_config in _config_includes(doc, candidate)):
                sim_path = posixpath.normpath(candidate)
    if sim_path is None:
        raise Refused(
            f"no simulation_only = true config found beside {layout.config} "
            f"(expected {' or '.join(SIM_CONFIGS)}); create one first or "
            "omit --wire-sim")
    _assert_not_included_by_real_config(root, layout, sim_path, configs)
    return sim_path


def sim_config(root, robot):
    """(workspace-relative simulation config of `robot`, a robot directory or
    a Layout, whether it exists): the first of SIM_CONFIGS beside its config
    that does, else a unique sibling `simulation_only = true` config, else
    robot_sim.toml to create."""
    layout = layout_of(robot)
    configuration = layout.configuration
    for name in SIM_CONFIGS:
        if os.path.isfile(os.path.join(root, configuration, name)):
            return posixpath.join(configuration, name), True
    siblings = _sibling_sim_configs(root, layout)
    if len(siblings) == 1:
        return siblings[0], True
    return posixpath.join(configuration, SIM_CONFIGS[0]), False


def sim_config_header(robot, sim_path):
    """The opening of a new simulation config `sim_path` of `robot` (a robot
    directory or a Layout): it includes the robot's config. In a robot
    repository the launcher, not ./sim.sh, runs it."""
    layout = layout_of(robot)
    header = fill(SIM_CONFIG_HEADER, CONFIG=sim_path)
    if layout.talos:
        header = header.replace(f"./sim.sh --config {sim_path} --sim-gateway",
                                "the launcher runs it with --sim")
    # The include is resolved from this file's directory, which is the
    # config's (sim_config), so it is the config's file name.
    base = posixpath.basename(layout.config)
    return header.replace('include = "robot.toml"',
                          f'include = "{base}"').replace(
                              "# robot.toml never reads", f"# {base} never reads")


def robot_sim_files(root, layout, overrides):
    """[(path, old, new)] that give the robot repository of `layout` its
    simulation config: robot_sim.toml (sim_config_header), its manifest from
    `overrides` (the pending files), and its manifest_sync_test and
    talos_graph_test in the BUILD of its package, so that a mistake in it
    fails `bazel test //...`. When that BUILD is the root package's and has a
    `talos_sim(name = "sim", ...)` pointed at the robot config with its
    manifest's `CONFIG_FILES` and `NODES`, it also retargets `//:sim` to the
    simulation config, `SIM_CONFIG_FILES` and `SIM_NODES`. [] when the
    scaffold cannot place the tests (no BUILD there, one that already
    declares their names, or one whose loads sim_test_loads cannot extend
    without risking it); next_steps then says nothing checks it."""
    sim_path, exists = sim_config(root, layout)
    if exists:
        return []
    try:
        package = sync_manifest.package_of(root, sim_path)
    except sync_manifest.ManifestError:
        return []
    build_file = find_build_file(os.path.join(root, package))
    old_build = read(build_file)
    taken = ("sim_manifest_sync_test", "sim_graph_test", "SIM_CONFIG_FILES",
             "SIM_NODES")
    if any(re.search(rf"\b{name}\b", old_build) for name in taken):
        return []
    in_package = posixpath.relpath(sim_path, package or ".")
    manifest = sync_manifest.manifest_path(sim_path)
    manifest_in_package = posixpath.relpath(manifest, package or ".")
    text = sim_config_header(layout, sim_path)
    generated = generate_manifest(
        root, sim_path, overrides={**overrides, sim_path: text},
        verb="generate")
    build = sim_test_loads(old_build, layout.talos, manifest_in_package)
    if build is None:
        return []
    if not package:
        old_manifest = sync_manifest.manifest_path(layout.config)
        build = retarget_talos_sim(build, layout.config, in_package,
                                   old_manifest)
    build = build.rstrip("\n") + "\n" + fill(
        SIM_TESTS, SIM=in_package, CONFIG=posixpath.basename(layout.config),
        MANIFEST=manifest_in_package)
    return [(os.path.join(root, sim_path), None, text),
            (os.path.join(root, manifest), None, generated),
            (build_file, old_build, build)]
