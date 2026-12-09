"""Pure RoboRIO State and command-stream safety judges.

Depends only on `.protocol` and the Python standard library (`bisect`).
Judges the three WPILib safety invariants from relay-recorded traffic:
- Driver Station disable while driven (`judge_disable`, `judge_disable_count`,
  REQ-SAFE-17, REQ-SAFE-18),
- Driver Station never enabled (`judge_never_enabled`, REQ-SAFE-18),
- silent main processor command-timeout neutralization (`judge_silence`,
  REQ-SAFE-16, REQ-SAFE-17, REQ-SAFE-18).
"""

import bisect

from .protocol import (
    FLAG_COMMAND_ACTIVE,
    FLAG_CONFIGURED,
    FLAG_ENABLED,
    FLAG_HARDWARE_FAULT,
    NEUTRAL_MODE,
    gateway_enabled,
    state_ids,
)

# How long after the disable its States are judged: the stop, the motor
# voltage settling (four status periods) and a stretch of neutral after it.
DISABLE_JUDGED_US = 500_000
_SETTLED_STATUS_PERIODS = 4
_US_PER_SECOND = 1_000_000

# send_target's drive velocity (the drive motor's mechanism unit, rotor rps
# while the bench module's reduction is 1) and wheel heading. The Phoenix
# simulation turns a rotor at 100 rps per 12 V, so the drive settles near
# 10 rps and 1.2 V (the config's provisional kV, 0.12 V/rps, is that plant's);
# neutral reads exactly 0 V. Past both thresholds below on its way up, the
# motor is plainly driven and turning. 10 rps is also the node's
# max_drive_velocity_rps, which caps the target.
DRIVE_RPS = 10.0
STEER_ROT = 0.0
DRIVEN_VOLTS = 1.0
DRIVEN_RPS = 1.0


def turning(state):
    """Some valid motor sample is driven and turning."""
    return any(valid and abs(volts) >= DRIVEN_VOLTS and abs(rps) >= DRIVEN_RPS
               for _, valid, rps, volts in state["motors"])


def driven(relay):
    """The newest State shows a turning motor under a driving command."""
    if not relay.states:
        return False
    state = relay.states[-1]
    wanted = FLAG_CONFIGURED | FLAG_ENABLED | FLAG_COMMAND_ACTIVE
    command = relay.commands.get(state["last_command_sequence"])
    return ((state["flags"] & wanted) == wanted and command is not None and
            any(mode != NEUTRAL_MODE for _, mode in command[1]) and
            turning(state))


def judge_disable(states, commands, command_arrivals, driver_station,
                  timeout_us, status_hz):
    """Judge the RoboRIO program's States around a Driver Station disable
    that came while the wheel was driven.

    The program observes the Driver Station's flags and ticks its gateway
    with them in the same loop tick (SocketLinkTick.h), and the first
    disabled packet's mode_since_us is that tick's time. Its gateway ticks
    before it receives that tick's commands (Endpoint::Tick), so from the
    State of that tick on: the State before it shows a driving command in
    force (the precondition); none shows the gateway enabled or a command
    in force, and the last accepted command sequence never moves, through
    DISABLE_JUDGED_US; every output reads neutral from four status periods
    after it (a motor's voltage is its MotorVoltage status signal, as in
    judge_silence). Those are the safety property, judged whatever the
    counter says. Over the same ticks rejected_command_count must advance
    within the bounds judge_disable_count derives (REQ-SAFE-17). A program
    that ignores the disable keeps the gateway enabled and takes the node's
    next requests, so it fails the first of these. Returns the
    measurements.
    """
    seen_enabled = False
    disable = None
    for packet in driver_station:
        if gateway_enabled(packet["flags"]):
            seen_enabled = True
        elif seen_enabled:
            disable = packet
            break
    if disable is None:
        raise RuntimeError("no Driver Station packet showed a disable after "
                           "an enable")
    disabled_us = disable["mode_since_us"]
    ordered = sorted(states, key=lambda s: s["sequence"])
    after = [s for s in ordered if s["sample_us"] >= disabled_us]
    before = [s for s in ordered if s["sample_us"] < disabled_us]
    if not before or not after:
        raise RuntimeError(f"no State on both sides of the disable at "
                           f"{disabled_us} us")
    before, first = before[-1], after[0]
    if first["sequence"] != before["sequence"] + 1:
        raise RuntimeError(f"State {before['sequence'] + 1} never reached the "
                           f"relay; the disable cannot be placed")
    wanted = FLAG_CONFIGURED | FLAG_ENABLED | FLAG_COMMAND_ACTIVE
    command = commands.get(before["last_command_sequence"])
    if ((before["flags"] & wanted) != wanted or command is None or
            all(mode == NEUTRAL_MODE for _, mode in command[1]) or
            not turning(before)):
        raise RuntimeError(
            f"State {before['sequence']}, the last before the Driver Station "
            f"disabled, shows no driving command in force and turning wheel "
            f"(flags {before['flags']:#x}, motors {before['motors']}): the "
            f"disable did not come while the wheel was driven")
    last = before["last_command_sequence"]
    settled_us = (first["sample_us"] +
                  _SETTLED_STATUS_PERIODS * _US_PER_SECOND / status_hz)
    settled = 0
    zero_after_us = None
    judged = first
    for s in after:
        if s["sample_us"] > disabled_us + DISABLE_JUDGED_US:
            break
        judged = s
        since_us = s["sample_us"] - disabled_us
        if (s["flags"] & (FLAG_ENABLED | FLAG_COMMAND_ACTIVE) or
                s["last_command_sequence"] != last):
            raise RuntimeError(
                f"State {s['sequence']}, {since_us} us after the Driver "
                f"Station disabled, has flags {s['flags']:#x} and last "
                f"command {s['last_command_sequence']} (before the disable "
                f"{last}): the RoboRIO program kept or took a command while "
                f"disabled")
        neutral = all(valid and volts == 0.0
                      for _, valid, _, volts in s["motors"])
        if zero_after_us is None and neutral:
            zero_after_us = since_us
        if s["sample_us"] < settled_us:
            continue
        settled += 1
        live = [(i, volts) for i, valid, _, volts in s["motors"]
                if not valid or volts != 0.0]
        live += [(i, value) for i, valid, value in s["digital_outputs"]
                 if not valid or value]
        live += [(i, output) for i, valid, output in s["pwm_outputs"]
                 if not valid or output != 0.0]
        if live:
            raise RuntimeError(
                f"State {s['sequence']}, {since_us} us after the Driver "
                f"Station disabled, has outputs not neutral (id, value; an "
                f"invalid motor counts): {live}")
    if settled == 0:
        raise RuntimeError("no State came after the motor voltages settled")
    counted = judge_disable_count(ordered, before, judged, commands,
                                  command_arrivals, timeout_us)
    return {
        "driven_volts": max(abs(volts) for *_, volts in before["motors"]),
        "stop_after_disable_us": first["sample_us"] - disabled_us,
        "zero_volts_after_disable_us": zero_after_us,
        "settled_states": settled,
        **counted,
    }


def judge_disable_count(ordered, before, judged, commands, command_arrivals,
                        timeout_us):
    """Bound rejected_command_count's advance over the disabled ticks after
    `before` through `judged`, whose States judge_disable has checked
    (gateway disabled, no command in force), and fail outside the bounds.

    The rule is REQ-SAFE-17's (endpoint.h Endpoint::Tick, gateway.cc
    Gateway::Accept): a
    tick shows Accept at most two of the commands it drains, the newest
    that passes the identity checks and the highest-sequence one when that
    one fails them; the rest are skipped uncounted. While disabled, Accept
    counts every command it is shown that drives anything, and a neutral
    one only when it fails an identity term other than an older nonzero
    epoch. So two driving commands drained in one tick count once, and a
    driving command drained with a newer neutral counts not at all: the
    count is not one per late driving command, and no lower bound holds
    for a command that may have shared its tick with a newer one.

    Which tick drained a command is bounded from the record on both
    sides. From below without assumption: a command the relay forwarded
    after it read State n reached the program after tick n sent it. From
    above on the shared clock (monotonic_us): a tick's State is sampled
    before that tick receives, so a command whose sendto returned before a
    State's sample_us is drained by that tick at the latest, given that a
    loopback datagram is queued at the receiver once sendto returns, and
    that no tick drains its 64-frame budget (the bridge sends about one
    command a period).

    The two clocks are one: the program stamps with steady_clock and the
    relay with time.monotonic_ns, on Linux both CLOCK_MONOTONIC
    (monotonic_us). A
    program clock ahead of the relay's shows as a State sampled after the
    relay read it. One behind places every drain in too late a tick, which
    loosens both bounds (a false pass: no command is then alone); it shows
    as every State read more than timeout_us after its sample, and both
    fail the run. An offset smaller than that is not seen.

    Lower bound: a driving command forwarded after `before` was read
    (drained after the disable), drained at the latest by tick T, at or
    before `judged`, while every command of a higher sequence was
    forwarded only after State T was read (drained after T), was the
    highest of its tick: it was shown and counted, each in its own tick. Upper bound: every count is one
    command shown once, and a neutral current one, or one whose only
    mismatch is an older nonzero epoch, is not counted; so the advance is
    at most the commands possibly drained in those ticks (sent at or after
    `before`'s sample, read before `judged`) that drive something or may
    fail another identity term (another config, boot or device ids, epoch
    0 or newer than any State's, a sequence not above the last accepted,
    or an observation possibly command_timeout_us old when drained).
    Returns the measurements.
    """
    for s in ordered:
        if s["sample_us"] > s["received_us"]:
            raise RuntimeError(
                f"State {s['sequence']} is sampled at {s['sample_us']} us, "
                f"after the relay read it at {s['received_us']} us: the "
                f"RoboRIO program's clock is not the relay's, so the ticks "
                f"that drained the commands cannot be bounded")
    lag_us = min(s["received_us"] - s["sample_us"] for s in ordered)
    if lag_us > timeout_us:
        raise RuntimeError(
            f"every State reached the relay at least {lag_us} us after its "
            f"sample, more than the {timeout_us} us command timeout: the "
            f"RoboRIO program's clock is not the relay's, so the ticks that "
            f"drained the commands cannot be bounded")
    samples = [s["sample_us"] for s in ordered]
    last = before["last_command_sequence"]
    epoch = max(s["epoch"] for s in ordered)
    alone = []
    may_count = []
    for arrival, sequence, sent in command_arrivals:
        forwarded_us = sent["forwarded_us"]
        if (forwarded_us is None or forwarded_us < before["sample_us"] or
                arrival > judged["arrival"]):
            continue  # never sent, drained by `before`'s tick, or after
        drained = bisect.bisect_right(samples, forwarded_us)
        if not sent["drives_nothing"]:
            may_count.append(sequence)
            if (arrival > before["arrival"] and drained < len(ordered) and
                    ordered[drained]["sequence"] <= judged["sequence"] and
                    all(a > ordered[drained]["arrival"]
                        for a, q, _ in command_arrivals if q > sequence)):
                alone.append(sequence)
            continue
        observed_us = commands[sequence][0]
        bound_us = (ordered[drained + 1]["sample_us"]
                    if drained + 1 < len(ordered) else None)
        if (sent["config"] != before["config"] or
                sent["boot"] != before["boot"] or
                sent["ids"] != state_ids(before) or
                not 0 < sent["epoch"] <= epoch or sequence <= last or
                bound_us is None or bound_us - observed_us >= timeout_us):
            may_count.append(sequence)
    rejected = judged["rejected"] - before["rejected"]
    if rejected < len(alone):
        raise RuntimeError(
            f"driving commands {alone} each reached the RoboRIO program "
            f"after it disabled, as the highest of the commands its tick "
            f"drained, and it counted {rejected} rejected")
    if rejected > len(may_count):
        raise RuntimeError(
            f"the RoboRIO program counted {rejected} rejected commands "
            f"while disabled, and at most {len(may_count)} commands it "
            f"could have drained then drive something or fail a check "
            f"other than an older epoch: it counted a neutral command its "
            f"disable refuses")
    return {"late_driving_commands": len(alone), "rejected": rejected,
            "countable": len(may_count)}


def judge_never_enabled(states, command_arrivals):
    """Judge the States of a RoboRIO program whose Driver Station never
    enabled, while the bridge forwarded the node's requests to it.

    The node's devices flush sends neutral while the robot is disabled, so a
    wheel that does not move says nothing of the RoboRIO program. Its own
    gate decides whether it takes a command at all: the gateway, ticked
    disabled (SocketLinkTick.h, driver_station::GatewayEnabled), refuses
    every command, so no State reports the gateway enabled or a command in
    force, and the last accepted command sequence never moves. The
    configuration push must have landed, and commands must have reached the
    configured program after it, or a refusal proves nothing. Returns the
    measurements.
    """
    configured = [s for s in states if s["flags"] & FLAG_CONFIGURED]
    if not configured:
        raise RuntimeError("no State showed the RoboRIO program configured: "
                           "the bridge's push never landed, so a refused "
                           "command proves nothing")
    offered = sum(1 for arrival, *_ in command_arrivals
                  if arrival > configured[0]["arrival"])
    if offered == 0:
        raise RuntimeError("no command reached the RoboRIO program after it "
                           "was configured")
    first = states[0]["last_command_sequence"]
    for s in states:
        if (s["flags"] & (FLAG_ENABLED | FLAG_COMMAND_ACTIVE) or
                s["last_command_sequence"] != first):
            raise RuntimeError(
                f"State {s['sequence']} of a RoboRIO program whose Driver "
                f"Station never enabled has flags {s['flags']:#x} and last "
                f"command {s['last_command_sequence']} (first {first}): it "
                f"took a command while disabled")
    return {"offered": offered, "states": len(states),
            "rejected": states[-1]["rejected"]}


def judge_silence(states, commands, timeout_us, status_hz):
    """Judge the RoboRIO program's States after the main processor died.

    ARCHITECTURE.md "The tick": the RoboRIO neutralizes every output within
    command_timeout_us of the State the last accepted command was built from,
    plus its loop's lateness. The gateway (Gateway::Tick) does it on its first
    tick at or past command_expiry_us(), the older of that observation and the
    command's acceptance plus command_timeout_us. So the State of the tick
    before must still be in force and earlier than the expiry, and the State
    of that tick neutral, at or past it: the lateness is that one tick's
    interval, measured, not assumed. Returns the measurements.
    """
    by_sequence = {s["sequence"]: s for s in states}
    last = states[-1]["last_command_sequence"]
    if last not in commands:
        raise RuntimeError(f"the RoboRIO's last accepted command, sequence "
                           f"{last}, never passed the relay")
    observed_us, requests = commands[last]
    if all(mode == NEUTRAL_MODE for _, mode in requests):
        raise RuntimeError("the last accepted command drove nothing: the "
                           "precondition did not hold at the cut")
    accepted = min((s for s in states if s["last_command_sequence"] == last),
                   key=lambda s: s["sequence"])
    expiry_us = min(accepted["sample_us"], observed_us) + timeout_us
    stop = min((s for s in states if s["sequence"] > accepted["sequence"] and
                not s["flags"] & FLAG_COMMAND_ACTIVE),
               key=lambda s: s["sequence"], default=None)
    newest = max(s["sample_us"] for s in states)
    if stop is None:
        raise RuntimeError(
            f"the RoboRIO program still drove {newest - expiry_us} us past "
            f"the command's expiry (observed State {observed_us} us + "
            f"command_timeout_us {timeout_us})")
    before = by_sequence.get(stop["sequence"] - 1)
    if before is None:
        raise RuntimeError(f"State {stop['sequence'] - 1} never reached the "
                           f"relay; the stop cannot be placed")
    if before["sample_us"] >= expiry_us:
        raise RuntimeError(
            f"the RoboRIO program drove at {before['sample_us']} us, "
            f"{before['sample_us'] - expiry_us} us past the expiry "
            f"{expiry_us} us (observed {observed_us} + {timeout_us}), and "
            f"stopped only at {stop['sample_us']} us")
    if stop["sample_us"] < expiry_us:
        raise RuntimeError(
            f"the command stopped at {stop['sample_us']} us, "
            f"{expiry_us - stop['sample_us']} us before its expiry: another "
            f"stop than the command timeout")
    # A steer motor holding its angle in position mode is a non-neutral
    # command alone; the wheel must still be turning up to the stop.
    if not turning(before):
        raise RuntimeError(
            f"State {before['sequence']}, the last before the stop, has no "
            f"valid motor at >= {DRIVEN_VOLTS} V and >= {DRIVEN_RPS} rps: "
            f"{before['motors']}")
    # The timeout's own mark: still enabled and healthy, a new epoch, and no
    # apply failure or device reset, the gateway's other stops.
    wanted = FLAG_CONFIGURED | FLAG_ENABLED
    if (stop["flags"] & (wanted | FLAG_HARDWARE_FAULT)) != wanted:
        raise RuntimeError(f"stop State flags {stop['flags']:#x}: not an "
                           f"enabled, healthy gateway timing out")
    if (stop["epoch"] != before["epoch"] + 1 or
            stop["apply_failures"] != before["apply_failures"] or
            stop["resets"] != before["resets"]):
        raise RuntimeError(f"stop State {stop} after {before}: not the "
                           f"command timeout")
    # Every output stays neutral while the Driver Station stays enabled. A
    # motor's voltage is its Phoenix MotorVoltage status signal, so the
    # NeutralOut sent in the stop tick reaches it a status period or more
    # later. The 0 V check therefore starts four status periods
    # (4 / status_hz) after the stop State; that window only delays where the
    # check starts. No document bounds this lag: every State from there to
    # the end of the observation (about 100 ms more) must read 0 V on a valid
    # sample, so a longer lag fails the run. The measured lag is reported.
    settled_us = (stop["sample_us"] +
                  _SETTLED_STATUS_PERIODS * _US_PER_SECOND / status_hz)
    settled = 0
    zero_after_us = None
    for s in states:
        if s["sequence"] < stop["sequence"]:
            continue
        if (s["flags"] & (wanted | FLAG_COMMAND_ACTIVE | FLAG_HARDWARE_FAULT)
                != wanted or s["last_command_sequence"] != last):
            raise RuntimeError(f"after the stop, State {s['sequence']} has "
                               f"flags {s['flags']:#x} and command "
                               f"{s['last_command_sequence']}")
        if zero_after_us is None and all(
                valid and volts == 0.0 for _, valid, _, volts in s["motors"]):
            zero_after_us = s["sample_us"] - stop["sample_us"]
        if s["sample_us"] < settled_us:
            continue
        settled += 1
        live = [(i, volts) for i, valid, _, volts in s["motors"]
                if not valid or volts != 0.0]
        # The bench config has no digital or PWM output, so these two lines
        # check nothing there. In a config that has them the PWM line catches
        # only a pulse other than the centre one: the State reads 0 both for
        # an output that is off and for a centre pulse.
        live += [(i, value) for i, valid, value in s["digital_outputs"]
                 if not valid or value]
        live += [(i, output) for i, valid, output in s["pwm_outputs"]
                 if not valid or output != 0.0]
        if live:
            raise RuntimeError(
                f"State {s['sequence']}, {s['sample_us'] - stop['sample_us']}"
                f" us after the stop, has outputs not neutral (id, value; an "
                f"invalid motor counts): {live}")
    if settled == 0:
        raise RuntimeError("no State came after the motor voltages settled")
    return {
        "stop_after_observed_us": stop["sample_us"] - observed_us,
        "stop_after_expiry_us": stop["sample_us"] - expiry_us,
        "stop_tick_interval_us": stop["sample_us"] - before["sample_us"],
        "zero_volts_after_stop_us": zero_after_us,
        "settled_states": settled,
    }
