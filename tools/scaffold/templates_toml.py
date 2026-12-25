"""FlatBuffers schema, testdata, subsystem config, and standalone TOML templates."""

from .common import TELEOP_BUTTONS, edited

ZERO_SLOT0 = "p = 0.0, i = 0.0, d = 0.0, s = 0.0, v = 0.0, a = 0.0, g = 0.0"
SLOT0_ZERO = f"slot0 = {{ {ZERO_SLOT0} }}\n"

FBS = """\
namespace @NAME@;

// What a producer asks for on its lane, /@NAME@/target/<source>. The node
// drives the motor only while the robot is enabled and a lane of its target
// policy is live.
struct @PASCAL@Target {
  velocity_rps:double;
}

// What the @NAME@ is doing, published every tick.
struct @PASCAL@State {
  enabled:bool;
  velocity_rps:double;
  connected:bool;
}
"""

POSITION_FBS = """\
namespace @NAME@;

// What a producer asks for on its lane, /@NAME@/target/<source>. The node
// drives the motor with Motion Magic only while the robot is enabled and a
// lane of its target policy is live.
struct @PASCAL@Target {
  position_rot:double;
}

// Whether positions count from the home switch yet: HOMING until the switch
// zeroes the motor (it drives toward the switch only with a live target);
// FAILED once homing timed out or stalled, or the switch read closed well
// away from the zero (neutral until the Driver Station reports disabled).
enum @PASCAL@Homing : ubyte { HOMING, HOMED, FAILED }

// What the @NAME@ is doing, published every tick. enabled: it drove the motor
// this tick (homing or Motion Magic). position_rot counts from the home
// switch once HOMED; before that it is the motor's unhomed position.
struct @PASCAL@State {
  enabled:bool;
  position_rot:double;
  connected:bool;
  at_goal:bool;
  homing:@PASCAL@Homing;
}
"""

POSITION_RAW_FBS = POSITION_FBS.replace(
    "// FAILED once homing timed out or stalled, or the switch read closed well\n"
    "// away from the zero (neutral until the Driver Station reports disabled).\n",
    "// FAILED once the push toward the switch ran past its bound, or the switch\n"
    "// still read closed after the first move off it (neutral until the Driver\n"
    "// Station reports disabled).\n")
assert POSITION_RAW_FBS != POSITION_FBS

MESSAGES_BUILD = """\
# @PASCAL@Target / @PASCAL@State (namespace @NAME@) and the @NAME@'s topics.
# Producers write their own lanes, /@NAME@/target/<source>, through
# talos::TargetLane / talos.TargetLane; the @NAME@ reads them with
# talos::Target, whose policy comes from [robot.targets] and the subsystem's
# [targets].
talos_messages(
    name = "messages",
    srcs = ["@NAME@_message.fbs"],
    include_prefix = "@NAME@",
    topics = {
        "state": "/@NAME@/state",
    },
)
"""

# Fragments of the test robots below. Every one has this [robot] table.
TESTDATA_ROBOT_TABLE = """\
[robot]
name = "@NAME@_test"
period_us = @PERIOD@
command_timeout_us = 100000
"""

# Why a mechanism's test robot has a neighbor, and that [robot] table.
TESTDATA_NEIGHBOR_ROBOT = """\
# The @NEIGHBOR@ subsystem's motor stays connected: losing the node's motor
# is one device lost, as on a robot, which only the node's own feedback
# gate stops. Losing every motor and CAN sensor is the gateway's fault.
""" + TESTDATA_ROBOT_TABLE

# A position mechanism's test parameters, under its [<name>] table.
TESTDATA_POSITION_PARAMETERS = """\
tolerance_rot = 0.05
min_rot = 0.0
max_rot = 100.0
homing = "limit_switch"
limit_switch = "@NAME@_home"
homing_v = -1.0
homing_timeout_us = 500000
homing_stall_rps = 0.1
homing_stall_us = 200000
home_margin_rot = 0.5
"""

CC_TESTDATA_ROBOT = """\
# Local @NAME@ fixture. Device IDs are assigned by the normal parser.
""" + TESTDATA_NEIGHBOR_ROBOT + """\
status_hz = 200.0
commissioned = false

[[subsystems]]
name = "@NAME@"
path = "@NAME@.toml"

[[subsystems]]
name = "@NEIGHBOR@"
path = "@NEIGHBOR@.toml"
"""

# Another subsystem's motor, which a test never disconnects.
CC_TESTDATA_NEIGHBOR = """\
[subsystem]
name = "@NEIGHBOR@"
period_us = @PERIOD@

[motors.wheel]
type = "TalonFX"
bus = "can_s2"
can_id = 2
"""

# A subsystem file's head in the C++ test robot.
CC_TESTDATA_SUBSYSTEM_TABLE = """\
[subsystem]
name = "@NAME@"
period_us = @PERIOD@

"""

PY_TESTDATA_NEIGHBOR = """\
[subsystems.@NEIGHBOR@.motors.wheel]
type = "TalonFX"
bus = "test"
can_id = 2
"""


def build_testdata_devices(prefix, motor, bus, *, position_frame=False,
                           digital_input=None):
    """Build a testdata motor table plus optional digital_inputs table."""
    frame = 'position_frame = "rezero"\n' if position_frame else ""
    body = (
        f"[{prefix}motors.{motor}]\n"
        'type = "TalonFX"\n'
        f'bus = "{bus}"\n'
        "can_id = 1\n"
        f"{frame}{SLOT0_ZERO}"
    )
    if digital_input is not None:
        body += f"\n[{prefix}digital_inputs.{digital_input}]\ndio = 0\n"
    return body


def build_cc_testdata_subsystem(motor, *, params=None, position_frame=False,
                                digital_input=None):
    """Build a C++ testdata subsystem TOML with optional [@NAME@] parameters."""
    params_block = f"[@NAME@]\n{params}\n" if params is not None else ""
    return (
        CC_TESTDATA_SUBSYSTEM_TABLE
        + params_block
        + build_testdata_devices("", motor, "can_s2",
                                 position_frame=position_frame,
                                 digital_input=digital_input)
    )


def build_py_testdata_robot(description, motor, *, params=None,
                            position_frame=False, digital_input=None):
    """Build a single-file Python testdata robot TOML."""
    params_block = (
        f"\n[subsystems.@NAME@.@NAME@]\n{params}" if params is not None else ""
    )
    devices = build_testdata_devices(
        "subsystems.@NAME@.", motor, "test",
        position_frame=position_frame, digital_input=digital_input)
    return (
        f"# @PASCAL@ test robot: {description}\n"
        + TESTDATA_NEIGHBOR_ROBOT
        + params_block
        + "\n"
        + devices
        + "\n"
        + PY_TESTDATA_NEIGHBOR
    )


CC_TESTDATA_POSITION_DEVICES = build_testdata_devices(
    "", "@NAME@", "can_s2", position_frame=True, digital_input="@NAME@_home")
CC_TESTDATA_SUBSYSTEM = build_cc_testdata_subsystem("@NAME@_motor")
CC_POSITION_TESTDATA_SUBSYSTEM = build_cc_testdata_subsystem(
    "@NAME@", params=TESTDATA_POSITION_PARAMETERS, position_frame=True,
    digital_input="@NAME@_home")
CC_POSITION_RAW_TESTDATA_SUBSYSTEM = build_cc_testdata_subsystem(
    "@NAME@", position_frame=True, digital_input="@NAME@_home")

PY_TESTDATA_POSITION_DEVICES = (
    build_testdata_devices("subsystems.@NAME@.", "@NAME@", "test",
                           position_frame=True, digital_input="@NAME@_home")
    + "\n"
)
PY_POSITION_TESTDATA_ROBOT = build_py_testdata_robot(
    "one motor homed on one switch, and a neighbor.", "@NAME@",
    params=TESTDATA_POSITION_PARAMETERS, position_frame=True,
    digital_input="@NAME@_home")
PY_POSITION_RAW_TESTDATA_ROBOT = build_py_testdata_robot(
    "one motor homed on one switch, and a neighbor.", "@NAME@",
    position_frame=True, digital_input="@NAME@_home")
PY_TESTDATA_ROBOT = build_py_testdata_robot(
    "one motor, and a neighbor.", "@NAME@_motor")

# Fragments of the subsystem files below, the same in each.
# Its first lines; the raw position file continues the last one.
SUBSYSTEM_FILE_HEADER = """\
# @PASCAL@ subsystem, generated by @TALOS@//tools:new_subsystem. Parsed via the
# [[subsystems]] manifest in @CONFIG@
# and merged with the other subsystem files into one canonical view before
# validation."""

SUBSYSTEM_TABLE = """\
[subsystem]
name = "@NAME@"
node = "//@PACKAGE@:node"
period_us = @PERIOD@
"""

# The commented teleop binding up to its `while_held` line (each file's
# own), and the commented [targets] table after it.
TELEOP_BINDING_COMMENT = """\
# Zero-code robot wiring: uncomment to have the teleop node write a
# Driver Station button on the /@NAME@/target/teleop lane, without editing any
# C++ or Python files in other packages. Only once slot0 is tuned on the
# mechanism: every config of this robot reads this file. A simulation-only
# binding goes in the simulation-only config new_subsystem's `Next:` names.
# [[teleop.bindings]]
# button = @BUTTON@
"""

TARGETS_COMMENT = """\
# Which /@NAME@/target/<source> lanes drive the @NAME@ in each Driver Station
# mode, highest priority first. Without this table [robot.targets] applies
# (teleop = ["teleop"], autonomous = ["auto"]); listed modes replace it.
# [targets]
# teleop = ["teleop"]
# autonomous = ["auto"]
"""

# A motor's type, bus and placeholder CAN id.
MOTOR_CAN_ID = """\
type = "TalonFX"
bus = "can_s2"
# PLACEHOLDER: the lowest id the robot config does not use yet, not the
# motor's.
# Replace it with the physical CAN id before the robot drives this motor.
can_id = @CAN_ID@
"""

# The gateway's ceilings on the limits a motor's table sets
# (talOS/hardware/config.h kCeiling*; new_subsystem_test holds the numbers to
# them).
MOTOR_LIMIT_CEILINGS = """\
# The gateway configures at most supply_limit_a = 80, stator_limit_a = 160,
# max_voltage = 12 and max_velocity_rps = 130; config load refuses more.
"""

# A position motor's table up to its supply limit.
POSITION_MOTOR_HEAD = """\
# Device names are robot-wide, so the motor is named after the subsystem.
[motors.@NAME@]
""" + MOTOR_CAN_ID + """\
# Flip `inverted` if a positive position moves the mechanism the wrong way;
# `brake` resists motion while no target drives it, coast lets it move freely.
inverted = false
brake = true
""" + MOTOR_LIMIT_CEILINGS + """\
supply_limit_a = 40.0
"""

_POSITION_PROFILE_TAIL = """\
sensor_to_mechanism_ratio = 1.0
max_velocity_rps = 100.0
# The Motion Magic profile every move follows (cruise at most
# max_velocity_rps); raise it once the mechanism is tuned.
cruise_velocity_rps = 1.0
acceleration_rps2 = 2.0
"""

_OVERTRAVEL_COMMENT = """\
# Overtravel: that clamp is the only top-of-travel protection in software. At
# the robot, wire a forward limit switch to the TalonFX's own limit input,
# which stops forward output in every control mode whatever the frame, and
# set forward_limit_switch = "NormallyOpen" (Phoenix's default) or
# "NormallyClosed" to match it."""

_POSITION_SLOT0_HEAD = """\
# Position gains (slot 0). ALL ZERO means UNTUNED: the motor will not follow
# its target. Tune g to hold the mechanism against gravity (add
# gravity_type = "Arm" for a pivot), s to break static friction, v and a
# until it tracks the profile, then p until it settles """

_HOME_SWITCH_HEAD = """\
# The home switch at the reverse end of travel (position 0): normally open,
# between the DIO signal pin and ground, so the input's pull-up reads true off
# the switch and false on it. A cut or unplugged wire reads "not home": """

SUBSYSTEM_TOML = (SUBSYSTEM_FILE_HEADER + "\n" + SUBSYSTEM_TABLE + "\n"
                  + TELEOP_BINDING_COMMENT) + """\
# while_held = { velocity_rps = 20.0 }

""" + TARGETS_COMMENT + """
# Device names are robot-wide, so the key carries the subsystem's name.
[motors.@NAME@_motor]
""" + MOTOR_CAN_ID + """\
# Flip `inverted` if a positive velocity turns the mechanism the wrong way;
# `brake` holds it at stop, coast lets it spin down freely.
inverted = false
brake = true
""" + MOTOR_LIMIT_CEILINGS + """\
supply_limit_a = 40.0
stator_limit_a = 80.0
max_voltage = 12.0
sensor_to_mechanism_ratio = 1.0
max_velocity_rps = 100.0
# Velocity-loop gains (slot 0). ALL ZERO means UNTUNED: the motor will not
# follow its demand. Tune v (volts per rps) until measured ~= requested, then
# p until the step response stops lagging, then s to break static friction.
""" + SLOT0_ZERO

POSITION_SUBSYSTEM_TOML = (SUBSYSTEM_FILE_HEADER + "\n"
                           + SUBSYSTEM_TABLE) + """
# The @NAME@'s talos::mechanisms::PositionMechanism parameters (keys and
# units: talOS/mechanisms/position_mechanism.h in the talos repository).
[@NAME@]
# /@NAME@/state reports at_goal while the motor is within this of its target.
tolerance_rot = 0.05
# Travel, in rotations from the home switch: targets clamp to
# min_rot..max_rot. PLACEHOLDER: this confines every target to within 0.001
# rotations of the switch until a human measures the travel. Nothing stops
# the mechanism past the top but this clamp; see "Overtravel" below.
min_rot = 0.0
max_rot = 0.001
# Homing drives at homing_v volts (negative: toward the switch at min_rot)
# while unzeroed and a target is live. It gives up, neutral, after
# homing_timeout_us, or once the motor has moved slower than homing_stall_rps
# for homing_stall_us. PLACEHOLDER: check the direction (`inverted`) before
# the first enable, then set a timeout a little longer than the slowest
# full-travel move at that voltage.
homing = "limit_switch"
limit_switch = "@NAME@_home"
homing_v = -0.5
homing_timeout_us = 3000000
homing_stall_rps = 0.05
homing_stall_us = 500000
# The switch reading closed with the zeroed motor more than this from it is a
# stuck or miswired switch: the @NAME@ stops, neutral. PLACEHOLDER: must be
# less than the travel from home_rot to the far limit; raise with max_rot.
home_margin_rot = 0.0005
# The switch zeroes the motor only after reading closed on this many
# consecutive ticks, so one glitched sample mid-travel does not.
home_samples = 3

""" + TELEOP_BINDING_COMMENT + """\
# while_held = { position_rot = 0.0 }

""" + TARGETS_COMMENT + "\n" + POSITION_MOTOR_HEAD + """\
stator_limit_a = 80.0
# homing_v may be at most half of this.
max_voltage = 12.0
# Sensor rotations per mechanism rotation: positions, the profile and the
# travel above are in mechanism rotations.
""" + _POSITION_PROFILE_TAIL + """\
# Positions count from the home switch, not from where the motor powered on:
# Motion Magic goals go out neutral until the switch zeroes the motor and it
# has come to rest, and again after a motor reset or RoboRIO reboot drops that zero. Only a remote
# CANcoder's frame may be "absolute" (usable unzeroed, surviving a reset).
position_frame = "rezero"
# No hardware soft limits: the TalonFX applies them to its power-on position
# in every control mode, so after a reset partway along the travel they sit
# in the wrong place and can stop homing; config load refuses them unless
# position_frame = "absolute". max_rot bounds targets.
""" + _OVERTRAVEL_COMMENT + """ talOS cannot move soft-limit thresholds after
# a rezero.
soft_limits = false
""" + _POSITION_SLOT0_HEAD + "within tolerance_rot.\n" + SLOT0_ZERO + "\n" + (
    _HOME_SWITCH_HEAD + """\
homing
# then times out or stalls instead of zeroing mid-travel. PLACEHOLDER: the
# lowest DIO channel the robot config does not use yet, not the switch's.
# Replace it with the physical channel.
[digital_inputs.@NAME@_home]
dio = @DIO@
""")

# --type position --raw: the travel, push and margin are constants in the
# node's own file, so the subsystem file has no [<name>] table.
POSITION_RAW_SUBSYSTEM_TOML = SUBSYSTEM_FILE_HEADER + """\
 The @NAME@'s travel, homing push and switch margin are
# constants in its node (kMaxRot, kHomingVolts, kMaxPushTicks,
# kHomeMarginRot in C++; MAX_ROT, ... in Python), not keys here.
""" + SUBSYSTEM_TABLE + "\n" + TELEOP_BINDING_COMMENT + """\
# while_held = { position_rot = 0.0 }

""" + TARGETS_COMMENT + "\n" + POSITION_MOTOR_HEAD + """\
# How hard any command, the homing push included, can drive the mechanism
# into a stop. PLACEHOLDER: a provisional low value, not the motor's 80 A
# limit; choose the real one for your mechanism.
stator_limit_a = 20.0
max_voltage = 12.0
# Sensor rotations per mechanism rotation: positions, the profile and the
# node's travel are in mechanism rotations.
""" + _POSITION_PROFILE_TAIL + """\
# Positions count from the home switch, not from where the motor powered on:
# Motion Magic goals go out neutral until the node zeroes the motor on the
# switch (Motor::rezero), and again after a motor reset or RoboRIO reboot
# drops that zero.
position_frame = "rezero"
# No hardware soft limits: the TalonFX applies them to its power-on position
# in every control mode, which a rezero does not move; config load refuses
# them unless position_frame = "absolute". The node's kMaxRot bounds goals.
""" + _OVERTRAVEL_COMMENT + """
soft_limits = false
""" + _POSITION_SLOT0_HEAD + "at the goal.\n" + SLOT0_ZERO + "\n" + (
    _HOME_SWITCH_HEAD + """\
the
# homing push then fails at its bound instead of zeroing mid-travel.
# PLACEHOLDER: the lowest DIO channel the robot config does not use yet, not
# the switch's. Replace it with the physical channel.
[digital_inputs.@NAME@_home]
dio = @DIO@
""")

MANIFEST_ENTRY = """\

[[subsystems]]
name = "@NAME@"
path = "subsystems/@NAME@.toml"
"""

STANDALONE_MODULE = """\
module(
    name = "@NAME@",
    version = "0.1.0",
)

bazel_dep(name = "talos", version = "0.1.0")
@EXTRA_DEPS@"""

# Fragments of the defaults files below: SUBSYSTEM_TABLE naming the
# repository's node, a motor's first keys, and motor tails.
STANDALONE_SUBSYSTEM_TABLE = SUBSYSTEM_TABLE.replace('"//@PACKAGE@:node"',
                                                     '"@@NAME@//:node"')

STANDALONE_MOTOR_HEAD = """\
type = "TalonFX"
bus = "can_s2"
inverted = false
brake = true
supply_limit_a = 40.0
"""

STANDALONE_MOTOR_TAIL = f"""\
max_voltage = 12.0
sensor_to_mechanism_ratio = 1.0
max_velocity_rps = 100.0
{SLOT0_ZERO}"""

STANDALONE_POSITION_MOTOR_TAIL = f"""\
max_voltage = 12.0
sensor_to_mechanism_ratio = 1.0
max_velocity_rps = 100.0
cruise_velocity_rps = 1.0
acceleration_rps2 = 2.0
position_frame = "rezero"
soft_limits = false
{SLOT0_ZERO}
# The home switch, normally open to ground; the robot's file adds its dio.
[digital_inputs.@NAME@_home]
"""


def build_standalone_defaults(header_comment, motor, stator_limit_a, *,
                              params=None, motor_tail=STANDALONE_MOTOR_TAIL,
                              extra_tail=""):
    """Build a standalone subsystem defaults.toml template."""
    params_block = f"\n[@NAME@]\n{params}" if params is not None else ""
    return (
        f"{header_comment}{STANDALONE_SUBSYSTEM_TABLE}{params_block}\n"
        f"[motors.{motor}]\n{STANDALONE_MOTOR_HEAD}"
        f"stator_limit_a = {stator_limit_a}\n{motor_tail}{extra_tail}"
    )


STANDALONE_DEFAULTS_TOML = build_standalone_defaults(
    "# @PASCAL@ subsystem defaults, shipped by the @@NAME@ repository.\n"
    "# The robot's own subsystem file starts as a copy of this one, with the\n"
    "# motor's physical can_id added; inversions and tuned slot0 gains go there.\n",
    "@NAME@_motor",
    "80.0",
)

STANDALONE_POSITION_DEFAULTS_TOML = build_standalone_defaults(
    "# @PASCAL@ subsystem defaults, shipped by the @@NAME@ repository.\n"
    "# The robot's own subsystem file starts as a copy of this one, with the\n"
    "# motor's physical can_id and the home switch's dio added; inversions, the\n"
    "# measured travel (max_rot), the homing voltage and tuned slot0 gains go\n"
    "# there. Until then the travel confines every target to within 0.001\n"
    "# rotations of the home switch. The motor requires a zero from the home switch\n"
    "# (normally open, to ground) and has no hardware soft limits; see the node's\n"
    "# header comment and talOS/mechanisms/position_mechanism.h in the talos\n"
    "# repository for the [@NAME@] keys.\n",
    "@NAME@",
    "80.0",
    params=(
        "tolerance_rot = 0.05\n"
        "min_rot = 0.0\n"
        "max_rot = 0.001\n"
        'homing = "limit_switch"\n'
        'limit_switch = "@NAME@_home"\n'
        "homing_v = -0.5\n"
        "homing_timeout_us = 3000000\n"
        "homing_stall_rps = 0.05\n"
        "homing_stall_us = 500000\n"
        "home_margin_rot = 0.0005\n"
        "home_samples = 3\n"
    ),
    motor_tail=STANDALONE_POSITION_MOTOR_TAIL,
)

STANDALONE_POSITION_RAW_DEFAULTS_TOML = build_standalone_defaults(
    "# @PASCAL@ subsystem defaults, shipped by the @@NAME@ repository.\n"
    "# The robot's own subsystem file starts as a copy of this one, with the\n"
    "# motor's physical can_id and the home switch's dio added; inversions, the\n"
    "# stator limit and tuned slot0 gains go there. The travel, homing push and\n"
    "# switch margin are constants in the node (@NAME@.h or @NAME@.py): set them\n"
    "# for the mechanism. The motor requires a zero from the home switch\n"
    "# (normally open, to ground) and has no hardware soft limits; see the node's\n"
    "# header comment.\n",
    "@NAME@",
    "20.0",
    motor_tail=STANDALONE_POSITION_MOTOR_TAIL,
)


def simulation_block(name, kind, button=TELEOP_BUTTONS[0], raw=False,
                     config="robot.toml"):
    """The TOML appended to the robot's simulation config so that `name` moves
    under `./sim.sh --sim-gateway` (or `//:sim`) with joystick 0's `button`
    held (teleop_button's choice). A --raw position node's travel is a
    constant in its file, so its block sets none. `config` is the file name
    of the robot config the simulation config includes.

    The values go there, not in the subsystem file, because the robot's own
    configs never read the simulation config: a live button binding, gains or
    voltages nobody tuned, and an unmeasured travel cannot reach a real robot,
    commissioned or not. The scaffold leaves the subsystem file with its
    binding commented and every gain/voltage zero.
    """
    lane = f"/{name}/target/teleop"
    sub = f"subsystems.{name}"
    if kind == "position":
        motor, demand = name, "position_rot = 1.0"
        before_real = "tune slot0 on the mechanism and\n# measure its travel"
    elif kind == "roller":
        motor, demand = name, 'command = "INTAKE"'
        before_real = "set intake_v, eject_v and feed_v on the mechanism"
    else:
        motor, demand = f"{name}_motor", "velocity_rps = 20.0"
        before_real = "tune slot0 on the mechanism"
    block = f"""\
# {name}: simulation values only. {config} never reads this file; before
# a real robot drives the {name}, {before_real}.
# Holding joystick button {button} writes {demand} on {lane}.
[[{sub}.teleop.bindings]]
button = {button}
while_held = {{ {demand} }}
# Until an autonomous node writes /{name}/target/auto, the binding is the
# {name}'s only producer; a policy that lists "auto" with
# require_target_coverage = true refuses the graph without this. Its lane
# is listed here, since the subsystem file may list none.
[{sub}.targets]
teleop = ["teleop"]
autonomous = []
"""
    if kind == "roller":
        return block + f"""\
# The simulated roller voltages, not the mechanism's: with every voltage zero
# the roller does not spin.
[{sub}.{name}]
intake_v = 6.0
hold_v = 1.0
eject_v = -8.0
feed_v = 8.0
"""
    if kind == "position":
        gains = (ZERO_SLOT0.replace("p = 0.0", "p = 1.0")
                 .replace("d = 0.0", "d = 0.05").replace("v = 0.0", "v = 0.12"))
        travel = "" if raw else f"""\
# The simulated travel.
[{sub}.{name}]
max_rot = 2.0
home_margin_rot = 0.5
"""
        push = "the homing push" if raw else "homing_v"
        return block + travel + f"""\
# The simulated home switch: it reads closed while the motor, which starts
# at 0, is at or below -0.1 rotations, where {push} drives it.
[{sub}.digital_inputs.{name}_home]
sim_motor = "{motor}"
sim_closed_at_rot = -0.1
# The simulated motor's gains, not the mechanism's.
[{sub}.motors.{motor}]
slot0 = {{ {gains} }}
"""
    return block + f"""\
# The simulated motor's feedforward (volts per rps), not the mechanism's:
# with every gain zero the physics simulation stalls the motor.
[{sub}.motors.{motor}]
slot0 = {{ {ZERO_SLOT0.replace("v = 0.0", "v = 0.12")} }}
"""


def without_producer(subsystem, name):
    """`subsystem` (a filled subsystem file) for a robot that requires
    target coverage: an explicit [targets] table with every mode empty. The
    launcher's coverage lint judges only a mode whose policy lists a lane,
    and with no lane talos::Target::get() is null, so the node stays
    neutral until a person lists a lane together with its producer."""
    return edited(subsystem, [
        ("# binding goes in the simulation-only config new_subsystem's "
         "`Next:` names.\n",
         "# binding goes in the simulation-only config new_subsystem's "
         "`Next:` names.\n"
         '# Uncomment it together with teleop = ["teleop"] in [targets] '
         "below.\n"),
        (f"# Which /{name}/target/<source> lanes drive the {name} in each "
         "Driver Station\n"
         "# mode, highest priority first. Without this table [robot.targets] "
         "applies\n"
         '# (teleop = ["teleop"], autonomous = ["auto"]); listed modes '
         "replace it.\n"
         "# [targets]\n"
         '# teleop = ["teleop"]\n'
         '# autonomous = ["auto"]\n',
         f"# Which /{name}/target/<source> lanes drive the {name} in each "
         "Driver Station\n"
         "# mode, highest priority first; listed modes replace "
         "[robot.targets]. The\n"
         f"# {name} has no producer yet, and this robot requires a writer for "
         "every\n"
         "# lane a mode lists ([robot] require_target_coverage), so every "
         "mode is\n"
         f"# empty and the {name} stays neutral. List a lane together with "
         "its\n"
         '# producer: "teleop" with the teleop binding above, "auto" once an\n'
         f"# autonomous node writes /{name}/target/auto.\n"
         "[targets]\n"
         "teleop = []\n"
         "autonomous = []\n"
         "test = []\n"),
    ])
