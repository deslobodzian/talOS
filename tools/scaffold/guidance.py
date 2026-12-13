"""Simulation schedules, TOML snippets, and post-scaffold Next: instructions."""

import posixpath
import textwrap

from .common import TELEOP_BUTTONS
from .templates_toml import simulation_block
from .workspace import SIM_CONFIGS, layout_of, sim_config_header

# What ./sim.sh drives a scaffold with: teleop after a second disabled, and
# joystick 0's button (button 3: bit 2) pressed from second 3 to second 6,
# after a neutral sample that arms the teleop lane (talos::OperatorArming).
# The schedules last SIM_SCHEDULE_S from the schedule start the launcher
# writes to sim_gateway's --schedule-start-file once every non-observer
# member's loop has started: the release at second 6 and 2 s to see the
# mechanism go neutral after it.
SIM_SCHEDULE_S = 8
# The launcher counts --duration-s from its first spawn, while sim_gateway's
# schedules count from the schedule start written once every non-observer
# member's loop has started. The launcher kills a member that has not claimed
# its row by the startup grace (talOS/launcher/roster.h
# heartbeat_startup_grace_ms, 5 s by default; the printed command keeps it),
# so a session whose roster comes up within that grace starts the schedules at
# most that long after the duration began. The printed duration adds that
# grace to the schedules' length, so start-up within the grace cuts no second
# off the button's window.
LAUNCHER_STARTUP_GRACE_S = 5
SIM_DURATION_S = LAUNCHER_STARTUP_GRACE_S + SIM_SCHEDULE_S
MODE_SCHEDULE = "disabled:1,teleop:10"


def joystick_schedule(button):
    return (f"0:axes=0;buttons=0;pov=-1|3:axes=0;buttons={1 << (button - 1)};"
            "pov=-1|6:axes=0;buttons=0;pov=-1")


def sim_run(button):
    return (f"--sim-gateway --no-studio --duration-s {SIM_DURATION_S} "
            f"--mode-schedule '{MODE_SCHEDULE}' \\\n      "
            f"--joystick-schedule '{joystick_schedule(button)}'")


def launcher_sim_run(talos, config, button):
    """sim_run's schedules for the launcher itself, run from a robot
    repository on its simulation config, as talos_sim runs it (--sim,
    --start-sim-gateway, the physics simulator)."""
    return (f"bazel run {talos}//talOS/launcher -- --config $PWD/{config} "
            f"--sim --duration-s {SIM_DURATION_S} \\\n      "
            "--start-sim-gateway --sim-gateway-arg --physics \\\n      "
            + gateway_schedule_args(button))


def dependent_sim_run(button):
    """sim_run's schedules as a robot repository's `bazel run //:sim`
    (talos_sim: the launcher with --sim --start-sim-gateway) takes them."""
    return (f"bazel run //:sim -- --duration-s {SIM_DURATION_S} \\\n      "
            + gateway_schedule_args(button))


def gateway_schedule_args(button):
    """sim_run's schedules passed through the launcher to the simulator."""
    return ("--sim-gateway-arg --mode-schedule "
            f"--sim-gateway-arg '{MODE_SCHEDULE}' \\\n      "
            "--sim-gateway-arg --joystick-schedule "
            f"--sim-gateway-arg '{joystick_schedule(button)}'")


def next_steps(robot, name, can_id, kind="velocity", lang="cpp",
               golden_test=False, sim=None, button=TELEOP_BUTTONS[0],
               raw=False, coverage=False, sim_target=None,
               programs=(), wire_sim=False, has_source_lints=False,
               has_requirements=False, requirements_registered=False):
    """What to do after scaffolding `name` into `robot`. `golden_test`: the
    robot has configuration/config_golden_test.cc. `sim`: sim_config's
    (path, exists) for the robot; default, a robot_sim.toml that exists.
    `button`: teleop_button's choice for the robot before the scaffold.
    `raw`: a --raw position node, whose constants are in its own file
    (`lang` names it); otherwise both languages read the same keys.
    `coverage`: the robot requires target coverage, so the subsystem file
    lists no lane (without_producer) until its producer is added.
    `robot`: a robot directory of talOS, or a Layout; in a robot repository
    the commands are the ones it runs (`@talos//` tools). There
    `sim_target` is sim_target_config's answer for the repository (the
    config its root talos_sim runs, or None if it cannot tell): `bazel run
    //:sim` runs the simulation config only when that is it, otherwise the
    launcher runs it directly after `programs` (the hardware bridge and
    simulator the config names) are built. `wire_sim`: simulation_block was
    already appended to `sim_path` by `--wire-sim`. `has_source_lints`: the
    workspace contains `tools/source_lints.sh`. `has_requirements`: the
    standalone robot repository contains `docs/REQUIREMENTS.md`.
    `requirements_registered`: the new package is already covered by or was
    auto-registered in `docs/REQUIREMENTS.md`'s Package scope table."""
    layout = layout_of(robot)
    package_path = layout.package(name)
    package = f"//{package_path}"
    configuration = layout.configuration
    subsystem = posixpath.join(configuration, "subsystems", f"{name}.toml")
    sim_path, sim_exists = sim or (
        posixpath.join(configuration, SIM_CONFIGS[0]), True)
    talos = layout.talos
    if talos:
        build = ("  bazel test //...    # the graph test and manifest check "
                 "of the robot repository")
    else:
        build = (f"  bazel build //talOS/launcher //talOS/bridge:hardware_node "
                 f"//{layout.packages}/...")
    launcher = f"{talos}//talOS/launcher"
    requirements_step = (
        f"\n  docs/REQUIREMENTS.md:\n"
        f"    Register `{package_path}` in the Package scope table (unless a "
        f"parent directory is already listed)\n"
        f"    so `bazel test //:trace_test` and `tools/source_lints.sh` stay "
        f"green."
        if (talos and has_requirements and not requirements_registered) else ""
    )
    lint_step = "\n  bash tools/source_lints.sh" if has_source_lints else ""
    commit_step = (
        f"{requirements_step}{lint_step}\n"
        "  Commit (adds robot config entries / CAN ids; REQ-DEV-33):\n"
        '    git commit --trailer "Commissioned-By: <name>"'
    )
    # An estimator owns no device, so it has no teleop button (`button` is
    # None) and its next steps run no joystick-driven simulation.
    if can_id is None:
        return f"""\
Next:
  bazel test {package}:all
{build}
  bazel run {launcher} -- --config $PWD/{layout.config} --describe-only
  {subsystem}
    List the camera nodes in `cameras`; point telemetry at the pose with
    [studio] pose_topic = "/{name}/state".{commit_step}"""
    if talos:
        if sim_target == sim_path:
            run = f"  {dependent_sim_run(button)}"
        else:
            why = (f"//:sim runs {sim_target}, not {sim_path}"
                   if sim_target else
                   f"no root talos_sim names {sim_path} as its config")
            run = (f"  {why}, so run it with the launcher:\n"
                   f"  bazel build {' '.join(programs)}\n"
                   f"  {launcher_sim_run(talos, sim_path, button)}")
        sync = f"bazel run {talos}//tools:sync_manifest --"
        # The scaffold writes the config and its tests itself
        # (robot_sim_files) unless it cannot edit the BUILD they go in.
        checks = ("nothing reads until that BUILD has a manifest_sync_test "
                  "and talos_graph_test of it")
    else:
        run = f"  ./sim.sh --config {sim_path} {sim_run(button)}"
        sync = "bazel run //tools:sync_manifest --"
        checks = "./sim.sh checks"
    if wire_sim:
        sim_intro = (
            f"  Simulation wiring was appended to {sim_path} (--wire-sim);\n"
            f"  {subsystem} keeps its binding commented and its gains zero.\n"
            f"  Check the graph and run it (button {button} held from second "
            f"3 to 6):"
        )
    else:
        lines = simulation_block(name, kind, button, raw,
                                 posixpath.basename(layout.config))
        if sim_exists:
            step, manifest = "append these lines to", ""
        else:
            step = "create"
            lines = sim_config_header(layout, sim_path) + lines
            manifest = (
                f"\n  and generate its manifest, which {checks}:\n"
                f"  {sync} {sim_path}")
        lines = textwrap.indent(lines, "    ").rstrip("\n")
        sim_intro = (
            f"  To see it move in simulation, {step} {sim_path},\n"
            f"  the simulation-only config; {subsystem}\n"
            f"  keeps its binding commented and its gains zero:\n"
            f"{lines}{manifest}\n"
            f"  Then check the graph and run it (button {button} held from "
            f"second 3 to 6):"
        )
    travel = """
    The home switch's dio is a placeholder too: replace it with its physical
    channel. Set max_rot to the measured travel. Wire the switch normally
    open to ground; check that homing_v (-0.5 V) moves toward it, and set
    homing_timeout_us.
    Only the node's clamp stops the mechanism past the top: wire a forward
    limit switch to the TalonFX's limit input and set
    forward_limit_switch.""" if kind == "position" else ""
    own = ""
    if raw:
        source = (f"{layout.package(name)}/"
                  + (f"{name}.h" if lang == "cpp" else f"{name}.py"))
        constants = ("kMaxRot, kHomingVolts, kMaxPushTicks and kHomeMarginRot"
                     if lang == "cpp" else
                     "MAX_ROT, HOMING_VOLTS, MAX_PUSH_TICKS and HOME_MARGIN_ROT")
        travel = f"""
    The home switch's dio is a placeholder too: replace it with its physical
    channel. Wire the switch normally open to ground. Set stator_limit_a
    (20 A, provisional) for your mechanism.
    Only the node's clamp stops the mechanism past the top: wire a forward
    limit switch to the TalonFX's limit input and set
    forward_limit_switch."""
        own = f"""
  In {source}:
    {constants}
    are placeholders sized for the simulation: measure the travel, check
    the push moves toward the switch, time it, and set each."""
    listing = (' and listing teleop = ["teleop"] in its [targets]'
               if coverage else "")
    if kind == "roller":
        tuning = f"""
    The piece sensor's dio is a placeholder too: replace it with its physical
    channel, and check sensor_inverted and sensor_debounce_us.
    Set intake_v, eject_v and feed_v (currently 0.0) on the mechanism before
    uncommenting its teleop binding{listing}."""
    else:
        tuning = (f"{travel}\n    Tune slot0 on the mechanism before "
                  f"uncommenting its teleop binding{listing}.")
    golden = f"""
  {configuration}/config_golden_test.cc
    checks robot configuration invariants (such as hardware config or safety
    policies): run it and update if your new subsystem changes a checked invariant.""" \
        if golden_test else ""
    return f"""\
Next:
  bazel test {package}:all
{sim_intro}
{build}
  bazel run {launcher} -- --config $PWD/{sim_path} --describe-only
{run}
  Before a real robot drives the motor, in {subsystem}:
    can_id = {can_id} is a placeholder: replace it with the motor's physical id.{tuning}{own}{golden}{commit_step}"""


def standalone_next_steps(target_dir, name, kind="velocity", raw=False,
                          talos=""):
    edit = {"velocity": "add the motor's physical can_id",
            "position": "add the motor's physical can_id and the home "
                        "switch's dio, set its travel and homing_v",
            "roller": "add the motor's physical can_id and the piece "
                      "sensor's dio, and set intake_v, eject_v and feed_v",
            "estimator": "list its camera nodes in `cameras`"}[kind]
    if raw:  # its travel and homing push are constants in the node
        edit = "add the motor's physical can_id and the home switch's dio"
    return f"""\
Next (standalone subsystem repo at {target_dir}):
  1. Run its tests (MODULE.bazel overrides @talos with this checkout):
       cd {target_dir} && bazel test //...
  2. Consume it from a robot repo's MODULE.bazel:
       bazel_dep(name = "{name}", version = "0.1.0")
       local_path_override(module_name = "{name}", path = "{target_dir}")
  3. Copy {target_dir}/defaults.toml to the robot's
     configuration/subsystems/{name}.toml, {edit},
     list it in robot.toml ([[subsystems]] name = "{name}",
     path = "subsystems/{name}.toml") and regenerate the manifest:
       bazel run {talos}//tools:sync_manifest -- <robot.toml>"""
