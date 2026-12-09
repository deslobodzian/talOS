"""Loopback UDP relay recording RoboRIO States, commands, and Driver Station frames.

Depends only on `.protocol` and the Python standard library. Accepts an
injectable `clock_us` callable so callers control timestamping cleanly without
embedding wall-clock reads inside the relay module.
"""

import json
import selectors
import socket
import threading
import time

from .protocol import (
    COMMAND_FRAME,
    DRIVER_STATION_FRAME,
    STATE_FRAME,
    command_identity,
    decode_command,
    decode_driver_station,
    decode_frame,
    decode_state,
)

# Bounds only a hang: every wait below ends on a State or a process exit.
SILENT_WAIT_SECONDS = 30
_ROBOT_PORT = 5802
_BRIDGE_PORT = 5803
_MAX_DATAGRAM_BYTES = 65536
_SELECT_TIMEOUT_S = 0.1
_WAIT_POLL_S = 0.5
_US_PER_SECOND = 1_000_000


def _default_clock_us():
    return time.monotonic_ns() // 1000


class Relay:
    """The main processor's end of the RoboRIO link, as the RoboRIO sees it.

    It holds 127.0.0.1:5803, where the RoboRIO program sends, and relays
    every datagram both ways between it and a bridge started on other
    ports, recording each State it receives and each command it forwards,
    each with its arrival: its place among the frames the relay saw, both
    ways. A command that arrives after a State reaches the RoboRIO program
    after the tick that sent that State.
    The cut (`wait(..., cut=True)`) is the main processor dying: from then
    on nothing crosses the relay in either direction, and it only listens. Its
    sends keep leaving without an error, as they would towards a powered-off
    host, which answers nothing.
    """

    def __init__(self, clock_us=None):
        self._clock_us = (
            clock_us if clock_us is not None else _default_clock_us
        )
        self.robot_side = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.bridge_side = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self.robot_side.bind(("127.0.0.1", _BRIDGE_PORT))
            self.bridge_side.bind(("127.0.0.1", 0))
            # The bridge takes no port 0, so one is reserved and released for
            # it; another process could take it first, and the bridge's
            # failed bind then fails the run.
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
                probe.bind(("127.0.0.1", 0))
                self.bridge_port = probe.getsockname()[1]
        except OSError:
            self.robot_side.close()
            self.bridge_side.close()
            raise
        self.relay_port = self.bridge_side.getsockname()[1]
        self.condition = threading.Condition()
        self.forwarding = True
        self.forwarded_after_cut = 0
        self.arrivals = 0
        self.states = []
        self.commands = {}
        # (arrival, frame sequence, command_identity with forwarded_us) of
        # every forwarded command, in order.
        self.command_arrivals = []
        # Every Driver Station packet the RoboRIO program sent, in order.
        self.driver_station = []
        self.driver_station_after_cut = 0
        self.error = None
        self.stopping = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        selector = selectors.DefaultSelector()
        selector.register(self.robot_side, selectors.EVENT_READ)
        selector.register(self.bridge_side, selectors.EVENT_READ)
        try:
            while not self.stopping.is_set():
                for key, _ in selector.select(timeout=_SELECT_TIMEOUT_S):
                    try:
                        data = key.fileobj.recv(_MAX_DATAGRAM_BYTES)
                    except ConnectionRefusedError:
                        continue  # an earlier send found no bridge bound
                    if key.fileobj is self.robot_side:
                        self._from_robot(data)
                    else:
                        self._from_bridge(data)
        except Exception as error:  # reported to the waiting thread
            with self.condition:
                self.error = error
                self.condition.notify_all()
        finally:
            selector.close()

    def _from_robot(self, data):
        frame = decode_frame(data)
        with self.condition:
            # Under the lock, as on the other path: nothing is forwarded
            # once the cut is made.
            if self.forwarding:
                self._send(self.bridge_side, data, self.bridge_port)
            if frame is None:
                return
            frame_type, _sequence, payload = frame
            self.arrivals += 1
            if frame_type == STATE_FRAME:
                state = decode_state(payload)
                state["arrival"] = self.arrivals
                state["received_us"] = self._clock_us()
                self.states.append(state)
                self.condition.notify_all()
            elif frame_type == DRIVER_STATION_FRAME:
                packet = decode_driver_station(payload)
                packet["arrival"] = self.arrivals
                self.driver_station.append(packet)
                if not self.forwarding:
                    self.driver_station_after_cut += 1

    def _from_bridge(self, data):
        with self.condition:
            if not self.forwarding:
                return
            frame = decode_frame(data)
            sent = None
            if frame is not None:
                self.arrivals += 1
                if frame[0] == COMMAND_FRAME:
                    self.commands[frame[1]] = decode_command(frame[2])
                    sent = command_identity(frame[2])
                    self.command_arrivals.append((self.arrivals, frame[1],
                                                  sent))
            forwarded = self._send(self.robot_side, data, _ROBOT_PORT)
            if sent is not None:
                # Read once sendto has returned, on the clock the RoboRIO
                # program samples its States on (judge_disable).
                sent["forwarded_us"] = self._clock_us() if forwarded else None

    def _send(self, sock, data, port):
        # Called with the lock held. Both callers return before this once the
        # link is cut, so the count stays 0 unless a later edit forwards
        # without checking `forwarding`: the harness checking itself.
        # Returns whether the datagram was handed to the kernel.
        if not self.forwarding:
            self.forwarded_after_cut += 1
        try:
            sock.sendto(data, ("127.0.0.1", port))
        except OSError:
            return False  # nobody bound there yet: lost, as on a link
        return True

    def recorded(self):
        """Copies of what the relay recorded: States, commands by sequence,
        command arrivals and Driver Station packets. Raises if the relay
        stopped on an error, since its record then ends early."""
        with self.condition:
            if self.error is not None:
                raise RuntimeError(f"relay failed: {self.error!r}")
            return (list(self.states), dict(self.commands),
                    list(self.command_arrivals), list(self.driver_station))

    def link(self):
        """The bridge's arguments that put this relay in front of it."""
        return ["--remote", "127.0.0.1", "--remote-port", str(self.relay_port),
                "--local-port", str(self.bridge_port)]

    def wait(self, predicate, what, exited, cut=False):
        """Wait for predicate() over the recorded traffic, under the lock.

        exited() names a process that ended first, or returns None. With cut,
        the cut is made under the same lock that saw predicate() hold, so no
        datagram passes between the two.
        """
        deadline_us = self._clock_us() + SILENT_WAIT_SECONDS * _US_PER_SECOND
        with self.condition:
            while not predicate():
                if self.error is not None:
                    raise RuntimeError(f"relay failed: {self.error!r}")
                ended = exited()
                if ended:
                    raise RuntimeError(f"{what}: {ended} first")
                remaining = (deadline_us - self._clock_us()) / _US_PER_SECOND
                if remaining <= 0:
                    raise RuntimeError(f"{what}: not within "
                                       f"{SILENT_WAIT_SECONDS} s")
                self.condition.wait(min(remaining, _WAIT_POLL_S))
            if cut:
                self.forwarding = False

    def dump(self, output):
        """Write what the relay recorded, one JSON object a line, for CI's
        artifacts: every State (relay_states.jsonl) and every forwarded
        command by frame sequence (relay_commands.jsonl)."""
        with self.condition:
            states = list(self.states)
            commands = sorted(self.commands.items())
        with (output / "relay_states.jsonl").open("w") as out:
            for state in states:
                out.write(json.dumps(state) + "\n")
        with (output / "relay_commands.jsonl").open("w") as out:
            for sequence, (observed_us, motors) in commands:
                out.write(json.dumps({"sequence": sequence,
                                      "observed_us": observed_us,
                                      "motors": motors}) + "\n")

    def close(self):
        self.stopping.set()
        self.thread.join()
        self.robot_side.close()
        self.bridge_side.close()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()
        return False
