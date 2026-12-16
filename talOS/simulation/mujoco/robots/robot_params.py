"""TOML parameter schema and validation for MuJoCo robot generation.

Validates a parsed `robot_params.toml` dictionary into normalized plain dicts
keyed by robot part (frame, bumpers, motors, swerve, intake, hopper, feeder,
flywheel, climber, beam_breaks, preload) and enforces cross-part ownership and
XML-safe device naming rules. Fails closed with `ParameterError(key, why)` on
any missing, unknown, non-finite, or physically invalid parameter. Stdlib only.
REQ-DEV-41, REQ-DEV-53.
"""

import math

# Default swerve wheel contact settings (README.md "Contact", REQ-DEV-53).
# condim=3 (isotropic sliding friction only) is required as the default under
# cone="elliptic" + impratio=10: MuJoCo's elliptic cone sets R_tors / R_slide =
# (mu_slide / mu_tors)^2 (~48,400 for 1.1 / 0.005), so condim=4 projects active
# steering spin into severe normal-force conic dilatancy (+3.8x static load at
# 6 V steer) and spurious wheel slip. condim=4/6 remain explicit opt-ins.
DEFAULT_WHEEL_FRICTION = 1.1
DEFAULT_WHEEL_TORSIONAL_FRICTION_M = 0.005
DEFAULT_WHEEL_ROLLING_FRICTION_M = 0.0001
DEFAULT_WHEEL_CONDIM = 3
WHEEL_CONDIM_OPTIONS = (3, 4, 6)

# Coaxial drive-steer couple ratio limit in CTRE rotor-space units
# (drive-rotor rotations per module rotation with wheel held, signed),
# matching frc/kinematics/geometry.h kMaxCoupleRatio.
MAX_COUPLE_RATIO = 10.0

# Default climber hook settings (REQ-DEV-41, REQ-DEV-53).
DEFAULT_CLIMBER_HOOK_DEPTH_M = 0.08
DEFAULT_CLIMBER_HOOK_THICKNESS_M = 0.025
DEFAULT_CLIMBER_HOOK_DIRECTION = "rear"
CLIMBER_HOOK_DIRECTIONS = ("front", "rear")

# Parameter limits shared with hardware/sim contracts.
MAX_PRELOADS = 8
MAX_ROLLERS = 8
MAX_NAME_BYTES = 63  # talOS/hardware/config.h kMaxConfigNameLength
MIN_SWERVE_MODULES = 3
COLLINEAR_AREA_TOLERANCE_M2 = 1e-6
MAX_BELLY_CLEARANCE_M = 0.30
MAX_RAMP_ANGLE_DEG = 90
MAX_HOPPER_SLOPE_DEG = 45
MAX_HOOD_ANGLE_DEG = 90
VECTOR_LENGTH = 3


class ParameterError(ValueError):
    """A parameter is missing, unknown or impossible; `key` names it."""

    def __init__(self, key, why):
        super().__init__(f"{key}: {why}")
        self.key = key


class _Table:
    """One TOML table, read key by key; `close` refuses the keys not read."""

    def __init__(self, data, path):
        if not isinstance(data, dict):
            raise ParameterError(path, "is not a table")
        self.data = data
        self.path = path
        self.used = set()

    def key(self, name):
        return f"{self.path}.{name}" if self.path else name

    def has(self, name):
        return name in self.data

    def _get(self, name, optional):
        self.used.add(name)
        if name not in self.data:
            if optional:
                return None
            raise ParameterError(self.key(name), "is required")
        return self.data[name]

    def number(self, name, *, above=None, minimum=None, below=None,
               maximum=None, optional=False):
        value = self._get(name, optional)
        if value is None:
            return None
        return _check_number(value, self.key(name), above=above,
                             minimum=minimum, below=below, maximum=maximum)

    def integer(self, name, *, minimum, maximum):
        value = self._get(name, False)
        if isinstance(value, bool) or not isinstance(value, int):
            raise ParameterError(self.key(name), "is not an integer")
        if not minimum <= value <= maximum:
            raise ParameterError(self.key(name),
                                 f"must be from {minimum} to {maximum}")
        return value

    def name(self, name):
        value = self._get(name, False)
        return _check_name(value, self.key(name))

    def choice(self, name, options, *, optional=False):
        value = self._get(name, optional)
        if value is None:
            return None
        if value not in options:
            raise ParameterError(self.key(name),
                                 "must be one of " + ", ".join(options))
        return value

    def choice_int(self, name, options, *, optional=False):
        value = self._get(name, optional)
        if value is None:
            return None
        if isinstance(value, bool) or not isinstance(value, int):
            raise ParameterError(self.key(name), "is not an integer")
        if value not in options:
            raise ParameterError(
                self.key(name),
                "must be one of " + ", ".join(str(o) for o in options))
        return value

    def vector(self, name):
        return _check_vector(self._get(name, False), self.key(name))

    def vectors(self, name):
        value = self._get(name, False)
        if not isinstance(value, list):
            raise ParameterError(self.key(name), "is not an array")
        return [_check_vector(v, f"{self.key(name)}[{i}]")
                for i, v in enumerate(value)]

    def table(self, name, optional=False):
        value = self._get(name, optional)
        return None if value is None else _Table(value, self.key(name))

    def tables(self, name, optional=False):
        value = self._get(name, optional)
        if value is None:
            return []
        if not isinstance(value, list) or not value:
            raise ParameterError(self.key(name),
                                 "is not a non-empty array of tables")
        return [_Table(v, f"{self.key(name)}[{i}]") for i, v in enumerate(value)]

    def close(self):
        for name in self.data:
            if name not in self.used:
                raise ParameterError(self.key(name), "is not a parameter")


def _check_number(value, key, *, above=None, minimum=None, below=None,
                  maximum=None):
    if (isinstance(value, bool) or not isinstance(value, (int, float)) or
            not math.isfinite(value)):
        raise ParameterError(key, "is not a finite number")
    value = float(value)
    if above is not None and not value > above:
        raise ParameterError(key, f"must be above {above:g}")
    if minimum is not None and not value >= minimum:
        raise ParameterError(key, f"must be at least {minimum:g}")
    if below is not None and not value < below:
        raise ParameterError(key, f"must be below {below:g}")
    if maximum is not None and not value <= maximum:
        raise ParameterError(key, f"must be at most {maximum:g}")
    return value


def _invalid_xml_char(c):
    code = ord(c)
    return (code < 0x20 or code == 0x7F or 0xD800 <= code <= 0xDFFF or
            code in (0xFFFE, 0xFFFF))


def _comment_safe(text):
    """Sanitizes `text` for inclusion in a single-line XML 1.0 comment:
    replaces control and illegal XML characters, and breaks any `--`
    sequence so the comment cannot be malformed or closed early."""
    safe = "".join(" " if _invalid_xml_char(c) else c for c in str(text))
    while "--" in safe:
        safe = safe.replace("--", "- -")
    return safe


def _check_name(value, key):
    """A device name as a hardware config accepts it: a non-empty string of
    at most 63 bytes. Control characters and XML 1.0 non-characters are
    refused too: XML cannot carry them, and a parser turns a tab or newline
    in an attribute into a space, so the model would name a different device."""
    if not isinstance(value, str) or not value:
        raise ParameterError(key, "is not a non-empty string")
    if len(value.encode("utf-8")) > MAX_NAME_BYTES:
        raise ParameterError(key, f"is longer than {MAX_NAME_BYTES} bytes, "
                             "a hardware config's limit on a device name")
    if any(_invalid_xml_char(c) for c in value):
        raise ParameterError(key, "holds a control or non-XML character, "
                             "which the model's XML cannot carry unchanged")
    return value


def _check_vector(value, key):
    if not isinstance(value, list) or len(value) != VECTOR_LENGTH:
        raise ParameterError(key, "is not an array of three numbers")
    return tuple(_check_number(v, f"{key}[{i}]") for i, v in enumerate(value))


def read_parameters(data):
    """Validates a parsed parameter file; returns plain dicts by part."""
    top = _Table(data, "")
    p = {}

    t = top.table("robot")
    p["robot"] = {
        "name": t.name("name"),
        "root": t.choice("root", ("free", "welded")),
        "mass_kg": t.number("mass_kg", above=0),
        "cg_height_m": t.number("cg_height_m", above=0, optional=True),
        "cg_offset_x_m": t.number("cg_offset_x_m", optional=True),
        "cg_offset_y_m": t.number("cg_offset_y_m", optional=True),
        "moment_of_inertia_kg_m2": t.number(
            "moment_of_inertia_kg_m2", above=0, optional=True),
    }
    t.close()

    t = top.table("game_piece")
    radius = t.number("radius_m", above=0)
    p["game_piece"] = {"radius_m": radius}
    t.close()

    t = top.table("frame")
    length = t.number("length_m", above=0)
    width = t.number("width_m", above=0)
    p["frame"] = {
        "length_m": length,
        "width_m": width,
        "belly_clearance_m": t.number("belly_clearance_m", minimum=0,
                                      below=MAX_BELLY_CLEARANCE_M),
        "rail_height_m": t.number("rail_height_m", above=0),
        "rail_width_m": t.number("rail_width_m", above=0,
                                 below=min(length, width) / 2),
    }
    t.close()

    t = top.table("bumpers")
    p["bumpers"] = {
        # Below the game piece's equator, so a piece is pushed, not ridden.
        "bottom_m": t.number("bottom_m", minimum=0, below=radius),
        "height_m": t.number("height_m", above=0),
        "thickness_m": t.number("thickness_m", above=0),
    }
    t.close()

    motors = {}
    t = top.table("motors", optional=True)
    if t is not None:
        for name in t.data:
            _check_name(name, t.key(name))
            m = t.table(name)
            motors[name] = {
                "gear": m.number("gear", above=0),
                "rotor_inertia_kg_m2": m.number("rotor_inertia_kg_m2",
                                                above=0),
            }
            m.close()
        t.close()
    p["motors"] = motors

    t = top.table("swerve", optional=True)
    if t is not None:
        modules = []
        for m in t.tables("modules"):
            x = m.number("x_m", above=-length / 2, below=length / 2)
            y = m.number("y_m", above=-width / 2, below=width / 2)
            modules.append({
                "name": m.name("name"), "key": m.path, "x_m": x, "y_m": y,
                "drive_motor": m.name("drive_motor"),
                "steer_motor": m.name("steer_motor"),
            })
            m.close()
        if len(modules) < MIN_SWERVE_MODULES:
            raise ParameterError(t.key("modules"), "holds fewer than three "
                                 "modules; a swerve drivetrain needs three "
                                 "off one line")

        def area(a, b, c):
            return abs((b["x_m"] - a["x_m"]) * (c["y_m"] - a["y_m"]) -
                       (b["y_m"] - a["y_m"]) * (c["x_m"] - a["x_m"]))

        if all(area(a, b, c) < COLLINEAR_AREA_TOLERANCE_M2
               for i, a in enumerate(modules)
               for j, b in enumerate(modules[:i]) for c in modules[:j]):
            raise ParameterError(t.key("modules"), "are all on one line")
        friction = t.number("friction", above=0, optional=True)
        torsional = t.number("torsional_friction", minimum=0, optional=True)
        rolling = t.number("rolling_friction", minimum=0, optional=True)
        condim = t.choice_int("condim", WHEEL_CONDIM_OPTIONS, optional=True)
        couple_ratio = t.number("couple_ratio", minimum=-MAX_COUPLE_RATIO,
                                maximum=MAX_COUPLE_RATIO, optional=True)
        p["swerve"] = {
            "wheel_radius_m": t.number("wheel_radius_m", above=0),
            "wheel_mass_kg": t.number("wheel_mass_kg", above=0),
            "module_mass_kg": t.number("module_mass_kg", above=0),
            "friction": (DEFAULT_WHEEL_FRICTION if friction is None
                         else friction),
            "torsional_friction": (DEFAULT_WHEEL_TORSIONAL_FRICTION_M
                                   if torsional is None else torsional),
            "rolling_friction": (DEFAULT_WHEEL_ROLLING_FRICTION_M
                                 if rolling is None else rolling),
            "condim": (DEFAULT_WHEEL_CONDIM if condim is None else condim),
            "couple_ratio": 0.0 if couple_ratio is None else couple_ratio,
            "modules": modules,
        }
        t.close()

    diameter = 2 * radius
    t = top.table("intake", optional=True)
    if t is not None:
        first = t.number("roller_first_fraction", minimum=0, maximum=1)
        p["intake"] = {
            "motor": t.name("motor"),
            "roller_count": t.integer("roller_count", minimum=1,
                                      maximum=MAX_ROLLERS),
            "roller_radius_m": t.number("roller_radius_m", above=0),
            "roller_mass_kg": t.number("roller_mass_kg", above=0),
            "roller_first_fraction": first,
            "roller_last_fraction": t.number("roller_last_fraction",
                                             minimum=first, maximum=1),
            "ramp_angle_deg": t.number("ramp_angle_deg", above=0,
                                       below=MAX_RAMP_ANGLE_DEG),
            "lip_height_m": t.number("lip_height_m", minimum=0),
            "top_above_bumper_m": t.number("top_above_bumper_m", minimum=0),
            "width_m": t.number("width_m", above=diameter),
            "compression_m": t.number("compression_m", minimum=0,
                                      below=diameter),
        }
        t.close()

    t = top.table("hopper", optional=True)
    if t is not None:
        p["hopper"] = {
            "width_m": t.number("width_m", above=diameter),
            "floor_front_m": t.number("floor_front_m", above=0, optional=True),
            "floor_front_key": t.key("floor_front_m"),
            # A step down from the intake's bridge: a piece rolling forward
            # (braking, a nose-down tilt) meets a wall it cannot climb.
            "step_m": t.number("step_m", above=0, below=radius, optional=True),
            "step_key": t.key("step_m"),
            "floor_slope_deg": t.number("floor_slope_deg", above=0,
                                        below=MAX_HOPPER_SLOPE_DEG),
            "wall_top_m": t.number("wall_top_m", above=0),
        }
        t.close()

    t = top.table("feeder", optional=True)
    if t is not None:
        p["feeder"] = {
            "motor": t.name("motor"),
            "ratio": t.number("ratio", optional=True),
            "ratio_key": t.key("ratio"),
            "x_m": t.number("x_m"),
            "roller_radius_m": t.number("roller_radius_m", above=0),
            "roller_mass_kg": t.number("roller_mass_kg", above=0),
            "compression_m": t.number("compression_m", minimum=0,
                                      below=diameter),
        }
        t.close()

    t = top.table("flywheel", optional=True)
    if t is not None:
        p["flywheel"] = {
            "motor": t.name("motor"),
            "radius_m": t.number("radius_m", above=0),
            "width_m": t.number("width_m", above=0),
            "mass_kg": t.number("mass_kg", above=0),
            "inertia_kg_m2": t.number("inertia_kg_m2", above=0),
            "axle_x_m": t.number("axle_x_m"),
            "axle_z_m": t.number("axle_z_m", above=0),
            "compression_m": t.number("compression_m", minimum=0,
                                      below=diameter),
            "hood_start_deg": t.number("hood_start_deg",
                                       above=-MAX_HOOD_ANGLE_DEG,
                                       below=MAX_HOOD_ANGLE_DEG),
            "exit_elevation_deg": t.number("exit_elevation_deg", above=0,
                                           below=MAX_HOOD_ANGLE_DEG),
            "exit_offset_m": t.number("exit_offset_m", minimum=0),
            "efficiency": t.number("efficiency", above=0, maximum=1),
        }
        t.close()

    t = top.table("climber", optional=True)
    if t is not None:
        hook_depth = t.number("hook_depth_m", above=0, optional=True)
        hook_thickness = t.number("hook_thickness_m", above=0, optional=True)
        hook_direction = t.choice("hook_direction", CLIMBER_HOOK_DIRECTIONS,
                                  optional=True)
        p["climber"] = {
            "motor": t.name("motor"),
            "x_m": t.number("x_m", minimum=-length / 2, maximum=length / 2),
            "y_m": t.number("y_m", minimum=-width / 2, maximum=width / 2),
            "retracted_z_m": t.number("retracted_z_m", above=0),
            "stroke_m": t.number("stroke_m", above=0),
            "carriage_mass_kg": t.number("carriage_mass_kg", above=0),
            "width_m": t.number("width_m", above=0),
            "hook_depth_m": (DEFAULT_CLIMBER_HOOK_DEPTH_M
                             if hook_depth is None else hook_depth),
            "hook_thickness_m": (DEFAULT_CLIMBER_HOOK_THICKNESS_M
                                 if hook_thickness is None
                                 else hook_thickness),
            "spool_radius_m": t.number("spool_radius_m", above=0),
            "hook_direction": (DEFAULT_CLIMBER_HOOK_DIRECTION
                               if hook_direction is None else hook_direction),
        }
        t.close()

    beams = []
    for b in top.tables("beam_breaks", optional=True):
        direction = b.vector("direction")
        if max(abs(v) for v in direction) == 0.0:
            raise ParameterError(b.key("direction"), "is the zero vector")
        beams.append({
            "name": b.name("name"), "key": b.path,
            "position_m": b.vector("position_m"),
            "direction": direction,
            "cutoff_m": b.number("cutoff_m", above=0),
        })
        b.close()
    p["beam_breaks"] = beams

    t = top.table("preload", optional=True)
    p["preload"] = []
    if t is not None:
        positions = t.vectors("positions_m")
        if len(positions) > MAX_PRELOADS:
            raise ParameterError(t.key("positions_m"),
                                 f"holds {len(positions)} positions; a robot "
                                 f"starts with at most {MAX_PRELOADS}")
        p["preload"] = positions
        t.close()

    top.close()
    _check_parts(p)
    return p


def _check_parts(p):
    """Cross-part rules: which parts need which, and who owns each motor."""
    root = p["robot"]["root"]
    if root == "free" and "swerve" not in p:
        raise ParameterError("robot.root", "a free root needs [swerve]")
    if root == "welded" and "swerve" in p:
        raise ParameterError("swerve", "a welded root has no drivetrain")
    for part, needs in (("hopper", ("flywheel", "feeder")),
                        ("feeder", ("hopper",)), ("flywheel", ("hopper",))):
        for need in needs:
            if part in p and need not in p:
                raise ParameterError(part, f"needs [{need}]")
    if "hopper" in p:
        hopper = p["hopper"]
        with_intake = "intake" in p
        for key, value, wanted in (
                (hopper["floor_front_key"], hopper["floor_front_m"],
                 not with_intake),
                (hopper["step_key"], hopper["step_m"], with_intake)):
            if wanted and value is None:
                raise ParameterError(key, "is required " + (
                    "with an [intake]" if with_intake else
                    "without an [intake]"))
            if not wanted and value is not None:
                raise ParameterError(key, "is refused " + (
                    "with an [intake]" if with_intake else
                    "without an [intake]"))
        if with_intake and p["intake"]["width_m"] > hopper["width_m"]:
            raise ParameterError("intake.width_m", "is wider than the "
                                 "hopper it delivers into")

    # Each motor drives one part; the feeder alone may share the intake's.
    references = []
    for module in p.get("swerve", {}).get("modules", []):
        references.append((module["drive_motor"],
                           module["key"] + ".drive_motor"))
        references.append((module["steer_motor"],
                           module["key"] + ".steer_motor"))
    for part in ("intake", "feeder", "flywheel", "climber"):
        if part in p:
            references.append((p[part]["motor"], part + ".motor"))
    owner = {}
    for motor, key in references:
        if motor not in p["motors"]:
            raise ParameterError(key, f"names motor '{motor}', which "
                                 "[motors] does not declare")
        shared = (key == "feeder.motor" and owner.get(motor) == "intake.motor")
        if motor in owner and not shared:
            raise ParameterError(key, f"motor '{motor}' already drives "
                                 f"{owner[motor]}")
        owner.setdefault(motor, key)
    for motor in p["motors"]:
        if motor not in owner:
            raise ParameterError(f"motors.{motor}", "drives no part")
    if "feeder" in p:
        feeder = p["feeder"]
        belted = "intake" in p and feeder["motor"] == p["intake"]["motor"]
        if belted and feeder["ratio"] is None:
            raise ParameterError(feeder["ratio_key"], "is required for a "
                                 "feeder belted to the intake's motor")
        if not belted and feeder["ratio"] is not None:
            raise ParameterError(feeder["ratio_key"], "applies only to a "
                                 "feeder belted to the intake's motor")
        if belted and feeder["ratio"] == 0:
            raise ParameterError(feeder["ratio_key"], "must not be zero")

    # talOS device names are unique across a config's motors and inputs.
    devices = {m: f"motors.{m}" for m in p["motors"]}
    for beam in p["beam_breaks"]:
        if beam["name"] in devices:
            raise ParameterError(beam["key"] + ".name",
                                 f"'{beam['name']}' is also "
                                 f"{devices[beam['name']]}")
        devices[beam["name"]] = beam["key"] + ".name"
