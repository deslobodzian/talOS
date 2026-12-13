"""Scaffolds a talos subsystem: a node package plus its robot wiring.

    bazel run //tools:new_subsystem -- <name> --lang cpp|py \\
        [--type velocity|position|roller|estimator] [--raw] [--wire-sim] \\
        (--robot DIR | --standalone DIR) [--dry-run]

Writes <robot>/main_processor/<name>/ (messages, node, Sim test, testdata),
<robot> being --robot, a robot directory at the workspace root like bench/
(without it the tool refuses, naming the robots it found): a velocity node
driving one motor (a --type position node wraps talos::mechanisms::PositionMechanism, in Python
talos.mechanisms.PositionMechanism; with --raw it writes the homing and
limits out in the node's own file instead, on its Motor), or for
--type estimator a hardware-free node publishing geometry.PoseEstimate from
the PoseObservations of its `cameras`, then adds
configuration/subsystems/<name>.toml and its [[subsystems]] entry in
configuration/robot.toml, and regenerates configuration/robot_manifest.bzl
(//tools:sync_manifest), which the bundle and graph test read, plus the
manifest of every other config in the robot that includes robot.toml.
Names and CAN ids already taken are read from the effective config, so a
subsystem inherited through `include`, `defaults` or a custom `path` counts;
the teleop binding it writes commented, and its `Next:` simulation block,
take the lowest joystick 0 button from 3 that no other binding of the robot
(live, or commented in a subsystem file) uses.
Everything is checked before anything is written, so a refused run leaves the
tree untouched. --standalone writes the package as its own Bzlmod repository
in DIR instead, building against this checkout (from a robot repository:
the talOS checkout the tool runs from, such as its talos/ submodule, or
--talos-checkout DIR, relative to the repository root; either is refused
when it is not a talOS checkout or is a module Bazel fetched).

From a robot repository that depends on talOS (sync_manifest's test: this
script runs from the talOS module, not the main repository):

    bazel run @talos//tools:new_subsystem -- <name> --lang cpp|py \\
        [--type ...] [--raw] [--config PATH/robot.toml] [--package-dir DIR]

writes the same package with every talOS label as @talos//..., into the
directory that holds most of the config's own nodes (`//gate:node`: the
root; `//main_processor/shooter:node`: main_processor/), else beside the
config (its parent when that is `configuration/`), and the subsystem file,
entry and manifests as above, with every config of the repository that
includes the edited one, outside a nested repository such as the talos/
submodule. --config defaults to robot.toml, else
main_processor/configuration/robot.toml.

Run it with `bazel run` (`bazel run //tools:new_subsystem -- --help` lists the
options): it imports //tools:sync_manifest, which finds the configuration
resolver in Bazel runfiles. Implementation modules live under `tools/scaffold/`
and are re-exported here for callers and tests.
"""

import argparse
import os
import sys

try:  # under Bazel the repository root is on sys.path
    from tools import sync_manifest
except ModuleNotFoundError as _err:
    if _err.name != "tools":
        raise
    _repo_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    if _repo_root not in sys.path:
        sys.path.insert(0, _repo_root)
    from tools import sync_manifest

from tools.scaffold.common import (
    ABBREVIATIONS,
    CPP_KEYWORDS,
    DIRECTION_SUFFIXES,
    KINDS,
    LAUNCHER_MEMBERS,
    LONGEST_LANE,
    MAX_CAN_ID,
    MAX_DIO,
    MAX_SEGMENT_BYTES,
    MAX_TOPIC_BYTES,
    NEWLINES,
    PACKAGE_TARGETS,
    PERIOD_US,
    POSITION_CONTROL,
    RESERVED_OWNERS,
    SUBSYSTEM_FILE_KEYS,
    TAKEN_PACKAGES,
    TELEOP_BUTTONS,
    TELEOP_NODE,
    Refused,
    bazel_list,
    buildifier_sorted,
    cc_test_deps,
    check_kind,
    check_name,
    check_node_name,
    check_package_name,
    edited,
    fill,
    import_lines,
    includes,
    kind_summary,
    label_order,
    package_in_requirements_scope,
    pascal,
    read,
    register_package_scope,
    rel,
    show,
    shown,
    string_list,
)
from tools.scaffold.guidance import (
    LAUNCHER_STARTUP_GRACE_S,
    MODE_SCHEDULE,
    SIM_DURATION_S,
    SIM_SCHEDULE_S,
    dependent_sim_run,
    gateway_schedule_args,
    joystick_schedule,
    launcher_sim_run,
    next_steps,
    sim_run,
    simulation_block,
    standalone_next_steps,
)
from tools.scaffold.packages import (
    estimator_files,
    estimator_fixtures,
    mechanism_files,
    neighbor_of,
    package_files,
    roller_files,
)
from tools.scaffold.starlark_edit import (
    SIM_TESTS,
    STARLARK_TOKEN,
    Load,
    ast_span,
    header_end,
    list_name_refs,
    load_item,
    load_order,
    load_statements,
    read_load,
    retarget_talos_sim,
    sim_test_loads,
    with_load,
)
from tools.scaffold.templates_cpp import (
    CC_BUILD,
    CC_HEADER,
    CC_IMPL,
    CC_MAIN,
    CC_POSITION_CLASS_DOC,
    CC_POSITION_FIXTURE,
    CC_POSITION_HEADER,
    CC_POSITION_IMPL,
    CC_POSITION_PARAMETERS,
    CC_POSITION_RAW_HEADER,
    CC_POSITION_RAW_IMPL,
    CC_POSITION_RAW_TESTS,
    CC_POSITION_TESTS,
    CC_TEST,
    CC_TEST_FIXTURE_END,
    CC_TEST_HEAD,
    CC_TEST_RUNFILE,
    NAMESPACE_END,
)
from tools.scaffold.templates_estimator import (
    CC_ESTIMATOR_HEADER,
    CC_ESTIMATOR_IMPL,
    CC_ESTIMATOR_TEST,
    ESTIMATOR_DOC,
    ESTIMATOR_MESSAGES_BUILD,
    ESTIMATOR_SUBSYSTEM_TOML,
    ESTIMATOR_TESTDATA_ROBOT,
    PY_ESTIMATOR_NODE,
    PY_ESTIMATOR_TEST,
    STANDALONE_ESTIMATOR_DEFAULTS_TOML,
)
from tools.scaffold.templates_py import (
    PY_BUILD,
    PY_NODE,
    PY_POSITION_DOC,
    PY_POSITION_NODE,
    PY_POSITION_PARAMETERS,
    PY_POSITION_RAW_NODE,
    PY_POSITION_RAW_TESTS,
    PY_POSITION_TESTS,
    PY_TEST,
    PY_TEST_END,
    PY_TEST_SETUP,
)
from tools.scaffold.templates_roller import (
    CC_ROLLER_HEADER,
    CC_ROLLER_IMPL,
    CC_ROLLER_TEST,
    CC_ROLLER_TESTDATA_SUBSYSTEM,
    PY_ROLLER_NODE,
    PY_ROLLER_TEST,
    PY_ROLLER_TESTDATA_ROBOT,
    ROLLER_FBS,
    ROLLER_SUBSYSTEM_TOML,
    STANDALONE_ROLLER_DEFAULTS_TOML,
    TESTDATA_ROLLER_PARAMETERS,
)
from tools.scaffold.templates_toml import (
    CC_POSITION_RAW_TESTDATA_SUBSYSTEM,
    CC_POSITION_TESTDATA_SUBSYSTEM,
    CC_TESTDATA_NEIGHBOR,
    CC_TESTDATA_POSITION_DEVICES,
    CC_TESTDATA_ROBOT,
    CC_TESTDATA_SUBSYSTEM,
    CC_TESTDATA_SUBSYSTEM_TABLE,
    FBS,
    MANIFEST_ENTRY,
    MESSAGES_BUILD,
    MOTOR_CAN_ID,
    MOTOR_LIMIT_CEILINGS,
    POSITION_FBS,
    POSITION_MOTOR_HEAD,
    POSITION_RAW_FBS,
    POSITION_RAW_SUBSYSTEM_TOML,
    POSITION_SUBSYSTEM_TOML,
    PY_POSITION_RAW_TESTDATA_ROBOT,
    PY_POSITION_TESTDATA_ROBOT,
    PY_TESTDATA_NEIGHBOR,
    PY_TESTDATA_POSITION_DEVICES,
    PY_TESTDATA_ROBOT,
    STANDALONE_DEFAULTS_TOML,
    STANDALONE_MODULE,
    STANDALONE_MOTOR_HEAD,
    STANDALONE_POSITION_DEFAULTS_TOML,
    STANDALONE_POSITION_MOTOR_TAIL,
    STANDALONE_POSITION_RAW_DEFAULTS_TOML,
    STANDALONE_SUBSYSTEM_TABLE,
    SUBSYSTEM_FILE_HEADER,
    SUBSYSTEM_TABLE,
    SUBSYSTEM_TOML,
    TARGETS_COMMENT,
    TELEOP_BINDING_COMMENT,
    TESTDATA_NEIGHBOR_ROBOT,
    TESTDATA_POSITION_PARAMETERS,
    TESTDATA_ROBOT_TABLE,
)
from tools.scaffold.workspace import (
    COMMENTED_BINDING,
    DEFAULT_PROGRAMS,
    DEPENDENT_CONFIGS,
    REPOSITORY_MARKERS,
    SIM_CONFIG_HEADER,
    SIM_CONFIGS,
    Layout,
    _talos_repo_name_from_module,
    checkout_problem,
    coverage_required,
    dependent_layout,
    find_wire_sim_config,
    free_dio_channel,
    in_contents_cache,
    in_output_base,
    in_repository,
    including_configs,
    int_values,
    layout_of,
    mxp_pwm_shared_dio,
    package_dir,
    plan,
    plan_standalone,
    robot_configs,
    robot_sim_files,
    robot_table,
    sim_config,
    sim_config_header,
    sim_programs,
    sim_target_config,
    table_values,
    talos_checkout,
    talos_module,
    talos_robots,
    teleop_button,
    used_can_ids,
    used_dio_channels,
    without_producer,
)


def main(argv):
    # Run from a robot repository (`bazel run @talos//tools:new_subsystem`),
    # talOS is a dependency: its labels take this prefix, and the robot is
    # that repository's (--config), not a directory of talOS (--robot).
    talos = talos_module()
    parser = argparse.ArgumentParser(
        prog=f"bazel run {talos}//tools:new_subsystem --",
        description="Scaffold a talos subsystem node package and wire it into "
        "a robot, or generate a standalone Bzlmod subsystem repository.")
    parser.add_argument("name", help="node name, e.g. wrist "
                        "(talOS/introspection/names.h)")
    parser.add_argument("--lang", choices=("cpp", "py"), required=True)
    parser.add_argument("--type", dest="kind",
                        choices=tuple(KINDS),
                        default="velocity",
                        help="archetype: a velocity, position, or roller "
                        "mechanism, or a hardware-free pose estimator "
                        "(default: %(default)s)")
    parser.add_argument("--raw", action="store_true",
                        help="with --type position: write every line of "
                        "homing and limits in the node's own file, with its "
                        "tests, instead of using talOS/mechanisms' "
                        "PositionMechanism (less code, shared behaviour)")
    parser.add_argument("--wire-sim", action="store_true",
                        help="append simulation_block to the "
                        "simulation_only = true sim config beside the robot "
                        "config (subsystems/<name>.toml stays untouched with "
                        "zero gains and commented bindings)")
    parser.add_argument("--robot", metavar="DIR",
                        help="in talOS, required unless --standalone: the "
                        "robot directory at the workspace root, e.g. bench")
    parser.add_argument("--config", metavar="PATH",
                        help="in a robot repository: the robot config that "
                        "gets the [[subsystems]] entry (default: "
                        f"{' or '.join(DEPENDENT_CONFIGS)}, whichever exists)")
    parser.add_argument("--package-dir", metavar="DIR",
                        help="in a robot repository: the directory the node "
                        "package goes in (default: where the config's own "
                        "nodes are, else beside the config)")
    parser.add_argument("--standalone", metavar="DIR",
                        help="scaffold a standalone Bzlmod subsystem repo in DIR "
                        "instead of wiring into --robot")
    parser.add_argument("--talos-checkout", metavar="DIR",
                        help="with --standalone in a robot repository: the "
                        "talOS checkout the new repository builds against, "
                        "relative to the robot repository's root (default: "
                        "the one this tool runs from, when it is a checkout "
                        "such as the talos/ submodule)")
    parser.add_argument("--dry-run", action="store_true",
                        help="print every file and edit without writing")
    args = parser.parse_args(argv)
    if args.raw and args.kind != "position":
        parser.error(f"--raw writes a position node's homing and limits; "
                     f"it takes --type position, not --type {args.kind}")
    if args.wire_sim and args.kind == "estimator":
        parser.error("--wire-sim wires a mechanism into simulation; "
                     "--type estimator owns no devices")
    if args.wire_sim and args.standalone:
        parser.error("--wire-sim cannot be used with --standalone "
                     "(a standalone repository has no robot simulation config)")

    if talos and args.robot:
        parser.error("--robot names a robot directory of talOS; in a robot "
                     "repository name its config with --config")
    if args.talos_checkout and not (talos and args.standalone):
        parser.error("--talos-checkout is for --standalone in a robot "
                     "repository; in talOS the new repository builds against "
                     "this checkout")
    if not talos and (args.config or args.package_dir):
        parser.error("--config and --package-dir are for a robot repository; "
                     "in talOS name the robot directory with --robot")

    root = os.environ.get("BUILD_WORKSPACE_DIRECTORY")
    if not root:
        print("new_subsystem: BUILD_WORKSPACE_DIRECTORY is unset; run it with "
              f"`bazel run {talos}//tools:new_subsystem -- ...`",
              file=sys.stderr)
        return 2
    robot = args.robot
    try:
        if not talos and not args.standalone and not robot:
            robots = talos_robots(root)
            raise Refused(
                "name the robot with --robot DIR: "
                + (f"the robots here are {', '.join(robots)}" if robots else
                   "there is none here (//tools:new_robot makes one)"))
        if talos and not args.standalone:
            robot = dependent_layout(root, args.config, args.package_dir,
                                     talos)
        if args.standalone:
            target_dir = os.path.join(root, args.standalone)
            # The new repository overrides @talos with a talOS checkout and
            # takes its .bazelrc: this one in talOS; from a robot
            # repository, the checkout this tool runs from (its submodule).
            talos_root = root
            if talos and args.talos_checkout:
                talos_root = os.path.join(root, args.talos_checkout)
                if problem := checkout_problem(talos_root):
                    raise Refused(f"--talos-checkout {args.talos_checkout} "
                                  f"({talos_root}) is not a talOS checkout "
                                  f"the new repository can point at: "
                                  f"{problem}")
            elif talos:
                talos_root = talos_checkout(__file__)
                if talos_root is None:
                    raise Refused(
                        "the talOS this tool runs from is Bazel's copy of a "
                        "fetched module, not a checkout the new repository "
                        "can point at; pass --talos-checkout DIR (the talOS "
                        "checkout, e.g. the talos/ submodule)")
            writes = plan_standalone(target_dir, args.name, args.lang,
                                     talos_root, kind=args.kind, raw=args.raw)
            can_id = None
        else:
            writes, can_id = plan(root, robot, args.name, args.lang,
                                  kind=args.kind, raw=args.raw,
                                  wire_sim=args.wire_sim)
            # Plan's choice, from the robot as it stands before the writes.
            button = (teleop_button(root, robot)
                      if can_id is not None else None)
            # The simulation config as the writes leave it (robot_sim_files
            # may create it), whether or not they are made (--dry-run).
            sim_path, sim_exists = sim_config(root, robot)
            sim = (sim_path, sim_exists or any(
                path == os.path.join(root, sim_path) for path, _, _ in writes))
    except Refused as refused:
        print(f"new_subsystem: refused: {refused}", file=sys.stderr)
        return 1

    if args.dry_run:
        show(root, writes)
    else:
        for path, _, content in writes:
            os.makedirs(os.path.dirname(path), exist_ok=True)
            with open(path, "w", encoding="utf-8",
                      newline=NEWLINES.get(path, "\n")) as f:
                f.write(content)
            print(f"wrote {shown(root, path)}")
    print(kind_summary(args.kind, raw=args.raw))
    if args.standalone:
        print(standalone_next_steps(shown(root, target_dir), args.name,
                                    args.kind, args.raw, talos))
    else:
        golden_test = os.path.isfile(os.path.join(
            root, layout_of(robot).configuration, "config_golden_test.cc"))
        coverage = can_id is not None and coverage_required(
            root, including_configs(root, robot))
        layout = layout_of(robot)
        sim_target = programs = None
        if layout.talos:
            sim_target = sim_target_config(
                root, {path: content for path, _, content in writes})
            programs = sim_programs(root, layout.config, layout.talos)
        has_source_lints = os.path.isfile(
            os.path.join(root, "tools", "source_lints.sh"))
        req_path = os.path.join(root, "docs", "REQUIREMENTS.md")
        has_requirements = bool(layout.talos) and os.path.isfile(req_path)
        requirements_registered = False
        if has_requirements:
            requirements_registered = (
                any(path == req_path for path, _, _ in writes)
                or package_in_requirements_scope(
                    read(req_path), layout.package(args.name))
            )
        print(next_steps(robot, args.name, can_id, args.kind, args.lang,
                         golden_test, sim, button,
                         args.raw, coverage, sim_target, programs or (),
                         wire_sim=args.wire_sim,
                         has_source_lints=has_source_lints,
                         has_requirements=has_requirements,
                         requirements_registered=requirements_registered))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
