"""Config narrowing, startup/timing log checks, and gateway summary parsing.

Leaf module of `tools/rio_loop`: standard library only (`math`, `re`, lazy
`tomllib` inside `robot_settings`). Holds the bench subject config narrowing
(`subject_config`), restored-config startup check (`check_nothing_restored`),
summary rotation parser (`rotations_of`), and RoboRIO loop timing/phase/latency
log verification (`check_loop_timing_text`).
"""

import math
import re

# The simulated RoboRIO loop ticks every 5 ms and a loaded desktop delays a
# tick by tens of milliseconds; an interval past this is a stall.
LOOP_INTERVAL_LIMIT_US = 250_000

# Where the RoboRIO program, under desktop simulation, saves each acknowledged
# configuration and restores it from at startup (Robot.cpp kConfigPath,
# relative to the Gradle project simulateNative runs in). TALOS_SIM_DS=auto
# waits for a push acknowledged in this boot, never a restored configuration
# (SimDriverStation), but the scenarios run two configurations (narrowed and
# whole), and each would otherwise start configured with the last one's.
# Every WPILib scenario therefore starts the program with none saved, and
# refuses one that restored anything anyway (the startup line's "config=", 0
# for none).
SIM_SAVED_CONFIG = "controller_processor/rio/talos_config.bin"
GATEWAY_STARTED = re.compile(r"hardware gateway config=(\d+) commissioned=\d+ "
                             r"\(waiting for config push\)")

SUMMARY = re.compile(r"^sim_(?:gateway|robot):.*$", re.MULTILINE)

# RioLog's periodic timing, phase and latency reports and LoopWatchdog's stall
# report (through HAL_SendError, "Error at talos loop watchdog: [<s>.<ms>]
# RoboRIO loop stalled ...").
LOOP_TIMING = re.compile(
    r"\[rio\] loop timing: (\d+) overruns .*?, (\d+) late ticks .*"
    r"max interval (\d+) us")
LOOP_STALLED = "RoboRIO loop stalled past an expired command"
TICK_PHASES = re.compile(
    r"\[rio\] tick phases: refresh mean/max \d+\.\d+/\d+\.\d+ us, "
    r"devices \d+\.\d+/\d+\.\d+ us, control \d+\.\d+/\d+\.\d+ us, "
    r"health \d+\.\d+/\d+\.\d+ us, other \d+\.\d+/\d+\.\d+ us, "
    r"link \d+\.\d+/\d+\.\d+ us, driver station \d+\.\d+/\d+\.\d+ us, "
    r"loop \d+\.\d+/\d+\.\d+ us over (\d+) ticks "
    r"\(motors=(\d+) sensors=(\d+)\)")
RIO_LATENCY = re.compile(
    r"\[rio\] latency: command age accepted p50/p99/max "
    r"(?:\d+/\d+/\d+|-/-/-) us over (\d+), "
    r"refused (?:\d+/\d+/\d+|-/-/-) us over (\d+); "
    r"driver station refresh to send (?:\d+/\d+/\d+|-/-/-) us over (\d+)")

# The subject: the bench swerve module's package, node name and config.
SUBJECT = "swerve_module"
SUBJECT_PACKAGE = "bench/main_processor/swerve_module"
SUBJECT_CONFIG = "bench/main_processor/configuration/robot.toml"

TOML_HEADER = re.compile(
    r"^\s*(?:(\[\[)\s*([\w.-]+)\s*\]\]|(\[)\s*([\w.-]+)\s*\])\s*(?:#.*)?$"
)
TOML_NAME = re.compile(r'^\s*name\s*=\s*"([^"]*)"\s*(?:#.*)?$')
TOML_PATH = re.compile(r'^(\s*(?:path|defaults)\s*=\s*)"([^"]*)"(\s*(?:#.*)?)$')


def rotations_of(summary):
    found = re.search(r"first_wheel_rotations=([^\s]+)", summary)
    if not found:
        raise RuntimeError(f"Unreadable gateway summary: {summary}")
    try:
        value = float(found.group(1))
    except ValueError as exc:
        raise RuntimeError(f"Unreadable gateway summary: {summary}") from exc
    if not math.isfinite(value):
        raise RuntimeError(f"Non-finite wheel rotations in summary: {summary}")
    return value


def check_loop_timing_text(text, log_path):
    """Validate RoboRIO loop timing, watchdog, phase, and latency lines."""
    # The timing report names the cause, so it is checked before the
    # watchdog's stall report.
    for overruns, _late, interval in LOOP_TIMING.findall(text):
        if int(interval) <= LOOP_INTERVAL_LIMIT_US:
            continue
        cause = ("overruns: blocking work in the tick" if int(overruns)
                 else "late ticks only: the loop was not scheduled, "
                 "not slow work in the tick")
        raise RuntimeError(
            f"The RoboRIO loop went {int(interval) / 1000:.0f} ms between "
            f"ticks ({cause}); see {log_path}")
    if LOOP_STALLED in text:
        raise RuntimeError(
            f"The RoboRIO loop watchdog reported a stalled loop; see "
            f"{log_path}")
    # Every clean exit flushes the final partial window, so every WPILib
    # scenario emits at least one tick phases line (with ticks > 0) and
    # one latency line. Every scenario pushes the subject config (two
    # TalonFX and a CANcoder) before it exits, so the last window's
    # device counts, those of its last tick, are not 0.
    phases = [tuple(map(int, groups))
              for groups in TICK_PHASES.findall(text)]
    if not phases or any(ticks <= 0 for ticks, _m, _s in phases):
        raise RuntimeError(
            f"The RoboRIO printed no [rio] tick phases line with positive "
            f"ticks; see {log_path}")
    _ticks, motors, sensors = phases[-1]
    if motors == 0 or sensors == 0:
        raise RuntimeError(
            f"The RoboRIO's last [rio] tick phases line counts "
            f"motors={motors} sensors={sensors} with the subject config "
            f"pushed; see {log_path}")
    if not RIO_LATENCY.search(text):
        raise RuntimeError(
            f"The RoboRIO printed no [rio] latency line; see {log_path}")


def check_nothing_restored(gateway_text, saved):
    """Refuse a RoboRIO program that restored a saved configuration.

    Each scenario's bring-up (start disabled, the bridge's push lands, then
    the Driver Station enables) holds only for a program that starts
    unconfigured; see SIM_SAVED_CONFIG.
    """
    started = GATEWAY_STARTED.search(gateway_text)
    if started is None:
        raise RuntimeError("the RoboRIO program printed no startup line "
                           "naming the configuration it restored")
    restored = int(started.group(1))
    if restored != 0:
        raise RuntimeError(
            f"the RoboRIO program restored configuration {restored} at "
            f"startup, though {saved} was removed first: it would enable on "
            f"that configuration and refuse the bridge's push of another")


def robot_settings(config, *keys):
    """Values from robot.toml's [robot] table, which sets them directly."""
    # Imported here: tomllib is Python 3.11+, and only --wpilib needs it, so
    # an older system python3 still runs the sim_gateway mode.
    import tomllib
    robot = tomllib.loads(config.read_text()).get("robot", {})
    missing = [key for key in keys if key not in robot]
    if missing:
        raise RuntimeError(f"{config} sets no [robot] {', '.join(missing)}")
    return [robot[key] for key in keys]


def subject_config(config, output):
    """`config` narrowed to the subject's own subsystem, written in output.

    The gateways' exit summary (the driving and disabled scenarios' verdict)
    reports the first motor by logical id, and logical ids follow (subsystem,
    device name) order (talOS/configuration/config_parser.h), so in bench's
    robot.toml that is the bench motor's Kraken, which the subject never
    drives. This config is that file's [robot] tables, verbatim, and the
    subject's [[subsystems]] entry with its paths made absolute, so its
    subsystem file is read in place: the same robot settings, devices, CAN
    ids and buses, with the subject's drive motor first, and nothing copied
    by hand. [studio], [field] and [simulation] (including [simulation.*] and
    [[simulation.*]]) are left out (no Studio, field display or physics
    simulator runs here).
    It is cut line by
    line, not through tomllib, which the system python3 the sim_gateway mode
    supports (3.8) lacks, and it fails closed: a top-level key, a table it
    does not know (a future hardware table must not be dropped unseen), a
    header it cannot read or a missing entry fails the run, and anything
    else the node and bridge cannot load fails it there.
    """
    blocks = []  # (bracket, table name, lines)
    for line in config.read_text().splitlines():
        header = TOML_HEADER.match(line)
        if header:
            bracket = header.group(1) or header.group(3)
            name = header.group(2) or header.group(4)
            blocks.append((bracket, name, [line]))
        elif line.lstrip().startswith("["):
            raise RuntimeError(f"{config}: cannot read the header "
                               f"{line.strip()!r}")
        elif blocks:
            blocks[-1][2].append(line)
        elif line.strip() and not line.lstrip().startswith("#"):
            raise RuntimeError(f"{config}: top-level key {line.strip()!r} "
                               f"is not copied")
    kept = []
    entries = 0
    for bracket, name, lines in blocks:
        if name == "robot" or name.startswith("robot."):
            kept += lines
        elif bracket == "[" and name in ("studio", "field"):
            continue
        elif (bracket == "[" and name == "simulation") or name.startswith(
                "simulation."):
            continue
        elif bracket != "[[" or name != "subsystems":
            raise RuntimeError(f"{config}: {lines[0].strip()} is not "
                               f"[robot], [robot.*], [studio], [field], "
                               f"[simulation], [simulation.*], "
                               f"[[simulation.*]] or [[subsystems]], so the "
                               f"subject config would drop it")
        else:
            names = [m.group(1) for m in map(TOML_NAME.match, lines) if m]
            if names != [SUBJECT]:
                continue
            entries += 1
            for line in lines:
                path = TOML_PATH.match(line)
                if path:
                    absolute = (config.parent / path.group(2)).resolve()
                    line = f'{path.group(1)}"{absolute}"{path.group(3)}'
                kept.append(line)
    if entries != 1:
        raise RuntimeError(f"{config} has {entries} [[subsystems]] entries "
                           f"named '{SUBJECT}'; expected one")
    narrowed = output / "subject.toml"
    narrowed.write_text(f"# {config}, narrowed to [[subsystems]] {SUBJECT} "
                        f"by tools/test_rio_in_the_loop.py\n" +
                        "\n".join(kept) + "\n")
    return narrowed
