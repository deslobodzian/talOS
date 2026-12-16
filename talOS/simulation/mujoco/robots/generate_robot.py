#!/usr/bin/env python3
"""Writes a robot's MuJoCo model (MJCF) from its parameter file.

    generate_robot.py --parameters <robot_params.toml> --out <robot.xml>
    generate_robot.py --check --parameters <...> --out <...>

Stdlib only (Python 3.11, `tomllib`). README.md gives every parameter, the
conventions the model follows and what it does not model. REQ-DEV-41,
REQ-DEV-53.

Implementation is organized into cohesive sibling modules:
- `robot_params.py`: TOML parameter schema, type/range/XML-name validation,
  and cross-part motor/geometry ownership rules (`ParameterError`,
  `read_parameters`).
- `robot_builder.py`: 3D geometry/SDF math, deterministic numeric formatting,
  MJCF part assembly, composite CG/MOI rigid-body inertia balance, and overlap
  / exit / preload clearance checks (`_Builder`, `build_robot_xml`).

Frame: x forward (the intake side), y left, z up, metres, origin on the
carpet under the frame centre. Positive rotation of every motor's joint is
the mechanism's forward action (drive: +x on the carpet at steer 0; intake
roller: ingest; feeder: its underside toward the rear; flywheel: shoot).

Output is a function of the file's contents and name alone: attributes are
written in a fixed order and every number as `%.6g`, so a last-bit
difference between two hosts' libm shows only at a rounding boundary.
"""

import argparse
import difflib
import os
import shlex
import sys
import tomllib

if __package__:
    from . import robot_builder as _robot_builder
    from . import robot_params as _robot_params
else:
    try:
        from talOS.simulation.mujoco.robots import (
            robot_builder as _robot_builder,
            robot_params as _robot_params,
        )
    except ModuleNotFoundError as _err:
        if _err.name not in (
            "talOS",
            "talOS.simulation",
            "talOS.simulation.mujoco",
            "talOS.simulation.mujoco.robots",
            "talOS.simulation.mujoco.robots.robot_builder",
            "talOS.simulation.mujoco.robots.robot_geometry",
            "talOS.simulation.mujoco.robots.robot_params",
        ):
            raise
        for _candidate in (
            os.path.dirname(os.path.abspath(__file__)),
            os.path.dirname(os.path.realpath(__file__)),
        ):
            if os.path.isfile(os.path.join(_candidate, "robot_params.py")):
                if _candidate not in sys.path:
                    sys.path.insert(0, _candidate)
                break
        import robot_params as _robot_params
        import robot_builder as _robot_builder

ParameterError = _robot_params.ParameterError
read_parameters = _robot_params.read_parameters
_Builder = _robot_builder._Builder
_Solid = _robot_builder._Solid
_comment_safe = _robot_params._comment_safe

_TARGET = "//talOS/simulation/mujoco/robots:generate_robot"


def generate(data, source):
    """The MJCF text for a parsed parameter file named `source`."""
    return _robot_builder.build_robot_xml(read_parameters(data), source)


def generate_file(path):
    with open(path, "rb") as f:
        data = tomllib.load(f)
    return generate(data, os.path.basename(path))


def _repo_mapping():
    """The lines of Bazel's runfiles repository mapping, `source,apparent,
    canonical`, or none outside Bazel's runfiles."""
    path = None
    if os.environ.get("RUNFILES_DIR"):
        path = os.path.join(os.environ["RUNFILES_DIR"], "_repo_mapping")
    elif os.environ.get("RUNFILES_MANIFEST_FILE"):
        try:
            with open(os.environ["RUNFILES_MANIFEST_FILE"],
                      encoding="utf-8") as f:
                for line in f:
                    if line.startswith("_repo_mapping "):
                        path = line.rstrip("\n").split(" ", 1)[1]
        except OSError:
            return []
    try:
        with open(path, encoding="utf-8") as f:
            return [line.rstrip("\n").split(",") for line in f]
    except (OSError, TypeError):
        return []


def command(repository):
    """The regenerate command as the main repository names this program:
    `//...` in talOS itself, `@<apparent>//...` where talOS is the
    dependency the canonical `repository` names, and `@@<canonical>//...`
    when the runfiles carry no mapping for it."""
    if not repository:
        return f"bazel run {_TARGET} --"
    for entry in _repo_mapping():
        if len(entry) == 3 and entry[0] == "" and entry[2] == repository:
            return f"bazel run @{entry[1]}{_TARGET} --"
    return f"bazel run @@{repository}{_TARGET} --"


def main(argv=None):
    parser = argparse.ArgumentParser(
        prog="generate_robot",
        description="Write a robot's MuJoCo model from its parameter file, "
        "or check that the model is current.")
    parser.add_argument("--parameters", required=True,
                        help="the robot's parameter file (TOML)")
    parser.add_argument("--out", required=True, help="the model to write")
    parser.add_argument("--check", action="store_true",
                        help="write nothing; exit 1 if --out is stale")
    parser.add_argument("--talos-repository", default="",
                        help="talOS's canonical repository name, for the "
                        "regenerate command --check prints (empty: talOS is "
                        "the main repository)")
    args = parser.parse_args(argv)

    # `bazel run` sets BUILD_WORKSPACE_DIRECTORY; `bazel test` runs in the
    # runfiles root, which mirrors the workspace layout.
    root = os.environ.get("BUILD_WORKSPACE_DIRECTORY") or os.getcwd()
    parameters = os.path.join(root, args.parameters)
    out = os.path.join(root, args.out)
    try:
        text = generate_file(parameters)
    except ParameterError as err:
        print(f"generate_robot: {args.parameters}: {err}", file=sys.stderr)
        return 1
    except (OSError, tomllib.TOMLDecodeError) as err:
        print(f"generate_robot: {args.parameters}: {err}", file=sys.stderr)
        return 1
    fix = (f"Regenerate it with:\n    {command(args.talos_repository)} "
           f"--parameters {shlex.quote(args.parameters)} "
           f"--out {shlex.quote(args.out)}\n")
    invalid_utf8 = False
    try:
        with open(out, encoding="utf-8", newline="") as f:
            current = f.read()
    except FileNotFoundError:
        current = None
    except UnicodeDecodeError:
        current = None
        invalid_utf8 = True
    except OSError as err:
        print(f"generate_robot: --out {args.out}: {err.strerror}",
              file=sys.stderr)
        return 1
    if args.check:
        if invalid_utf8:
            print(f"{args.out} is not valid UTF-8. {fix}", file=sys.stderr)
            return 1
        if current is None:
            print(f"{args.out} is missing. {fix}", file=sys.stderr)
            return 1
        if current != text:
            diff = "".join(difflib.unified_diff(
                current.splitlines(keepends=True),
                text.splitlines(keepends=True), f"{args.out} (checked in)",
                f"{args.out} (from {args.parameters})"))
            print(f"{args.out} is stale. {fix}\n{diff}", file=sys.stderr)
            return 1
        return 0
    if current == text:
        print(f"{args.out} is up to date")
        return 0
    try:
        with open(out, "w", encoding="utf-8", newline="\n") as f:
            f.write(text)
    except OSError as err:
        print(f"generate_robot: --out {args.out}: {err.strerror}",
              file=sys.stderr)
        return 1
    print(f"wrote {args.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
