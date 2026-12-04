"""Real 200 Hz IPC/WebSocket load probe; run directly with --measure."""
import argparse
import concurrent.futures
import json
import os
from pathlib import Path
import selectors
import signal
import socket
import sys
import struct
import subprocess
import tempfile
import time
import threading
import unittest
import urllib.request

sys.path.insert(0, str(Path(__file__).resolve().parent))
from bridge_client import BINARY, TEXT, bound_port, receive


def connect(port, stalled=False):
    sock = socket.socket()
    if stalled:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1024)
    sock.settimeout(2)
    sock.connect(("127.0.0.1", port))
    sock.sendall(b"GET /telemetry HTTP/1.1\r\nHost: localhost\r\nUpgrade: websocket\r\n"
                 b"Connection: Upgrade\r\nSec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\n"
                 b"Sec-WebSocket-Version: 13\r\n\r\n")
    headers = b""
    while not headers.endswith(b"\r\n\r\n"):
        headers += receive(sock, 1)
    return sock, headers


# Frames every reader receives before the probe ends. The non-reading client
# takes its turns beside them until it backs up: at the latest once every
# reader has FILL_AT frames, when it pings to fill its window (fill_window);
# the other ten, and those the wait for the next graph refresh adds, are
# sent while the bridge holds it.
SERVED_FRAMES = 20
FILL_AT = 10

# A server's pong (RFC 6455 section 5.5.3).
PONG = 0x8A


def fill_window(sock):
    """Makes the bridge back up on a client that stopped reading.

    The bridge sees a client backed up once the kernel takes no more for it:
    its own send buffer (telemetry.h ClientSendBuffer, 16 KiB at four
    clients, which Linux doubles) and the client's receive window are full.
    Linux honours the client's 1 KiB SO_RCVBUF, so that is about 11 updates
    in. macOS keeps a loopback window of about 20 segments of its 16 KiB
    MSS, about 320 KiB however small a buffer the client asks for, which at
    the client's 40 kB/s share takes eight seconds. So the client pings, and
    the bridge's WebSocket answers every ping with a pong (uWS, outside the
    budget) until the window and send buffer are full and output is
    buffered: the state a client that stopped reading long ago is in.
    """
    payload = b"p" * 125  # the largest control frame payload
    # A client masks its frames; a zero key leaves the payload as it is.
    ping = bytes([0x89, 0x80 | len(payload)]) + bytes(4) + payload
    window = sock.getsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF)
    pongs = (window + 4 * 16 * 1024) // (2 + len(payload)) + 1
    sock.sendall(ping * pongs)

# Vtable offsets of Frame's sequence_id and timestamp_ns (talOS/telemetry/telemetry.fbs).
SEQUENCE, TIMESTAMP = 6, 8

# The clock a frame's timestamp_ns counts on: the producer's
# std::chrono::steady_clock, CLOCK_MONOTONIC on Linux and CLOCK_MONOTONIC_RAW
# on macOS, where time.monotonic (mach_absolute_time) does not count sleep.
STEADY_CLOCK = time.CLOCK_MONOTONIC_RAW if sys.platform == "darwin" else time.CLOCK_MONOTONIC


def field(payload, voffset):
    table = 4 + struct.unpack_from("<I", payload, 4)[0]
    vtable = table - struct.unpack_from("<i", payload, table)[0]
    # FlatBuffers omits a scalar equal to its default (0) from the table.
    if voffset >= struct.unpack_from("<H", payload, vtable)[0]:
        return 0
    offset = struct.unpack_from("<H", payload, vtable + voffset)[0]
    return struct.unpack_from("<Q", payload, table + offset)[0] if offset else 0


def frames_in(buffer):
    """Removes and yields each whole WebSocket frame at the front of `buffer`."""
    while len(buffer) >= 2:
        first, length = buffer[0], buffer[1]
        assert first in (TEXT, BINARY, PONG), first
        # A server never masks its frames (RFC 6455 section 5.1).
        assert not length & 0x80, "server frame is masked"
        header, length = 2, length & 127
        if length == 126:
            if len(buffer) < 4:
                return
            header, length = 4, struct.unpack_from("!H", buffer, 2)[0]
        elif length == 127:
            if len(buffer) < 10:
                return
            header, length = 10, struct.unpack_from("!Q", buffer, 2)[0]
        if len(buffer) < header + length:
            return
        payload = bytes(buffer[header:header + length])
        del buffer[:header + length]
        yield first, payload, header + length


def read_all(sockets, stop, served, end, filling=None, wake=None):
    """Drains every reader's socket on one thread until `stop` is readable.

    One thread reads whichever socket has bytes, so no reader falls behind
    because another reader's thread was scheduled first. Returns, per
    reader, what arrived in order: ("binary", sequence) for each telemetry
    update after the dictionary page, ("text", None) for each graph message.
    Sets `filling`, if given, once every reader has FILL_AT frames. Sets
    `wake`, if given, whenever it sets either event and on every graph
    message: the bridge sends one only after a refresh of the system graph
    (system.h GraphFeed), so the caller polls /system.json on that event.
    """
    selector = selectors.DefaultSelector()
    selector.register(stop, selectors.EVENT_READ)
    readers = []
    for sock in sockets:
        sock.setblocking(False)
        reader = {"socket": sock, "buffer": bytearray(), "bytes": 0, "frames": 0,
                  "ages": [], "received": []}
        selector.register(sock, selectors.EVENT_READ, reader)
        readers.append(reader)
    while time.monotonic() < end:
        events = selector.select(timeout=max(0, end - time.monotonic()))
        if any(key.data is None for key, _ in events):
            break
        for key, _ in events:
            reader = key.data
            chunk = reader["socket"].recv(65536)
            if not chunk:
                raise EOFError("WebSocket closed")
            reader["buffer"] += chunk
            for opcode, payload, size in frames_in(reader["buffer"]):
                reader["bytes"] += size
                if opcode != BINARY:
                    reader["received"].append(("text", None))
                    if wake:
                        wake.set()
                    continue
                # The first binary is the dictionary page, whose
                # timestamp is the tick it was published on.
                if reader["frames"]:
                    reader["ages"].append(
                        (time.clock_gettime_ns(STEADY_CLOCK) - field(payload, TIMESTAMP)) / 1e6)
                    reader["received"].append(("binary", field(payload, SEQUENCE)))
                reader["frames"] += 1
        if filling and all(reader["frames"] >= FILL_AT for reader in readers):
            if not filling.is_set():
                filling.set()
                if wake:
                    wake.set()
        if all(reader["frames"] >= SERVED_FRAMES for reader in readers):
            if not served.is_set():
                served.set()
                if wake:
                    wake.set()
    selector.close()
    results = []
    for reader in readers:
        ages = sorted(reader["ages"])
        results.append({"bytes": reader["bytes"], "frames": reader["frames"],
                        "age_p99_ms": round(ages[int(len(ages) * .99)], 2) if ages else None,
                        "age_max_ms": round(max(ages), 2) if ages else None,
                        "received": reader["received"]})
    return results


def count_window(results):
    """Each reader's sends in the window every reader was served through.

    The window is the producer ticks after the last reader's first update
    (its keyframe, sent as it joined, outside the rotation) through the
    oldest tick any reader ended on. The bridge stamps each update with the
    latest tick, so the updates stamped inside the window are one unbroken
    run of the bridge's sends, whenever the test got around to reading them.
    `updates` counts a reader's updates in that run; `graph` its graph
    messages from its first update in the window to its first one past it,
    the turns in which it may have been sent a graph message instead.
    """
    sequences = [[s for kind, s in r["received"] if kind == "binary"] for r in results]
    complete = all(sequences)
    low = high = None
    if complete:
        low, high = max(s[0] for s in sequences), min(s[-1] for s in sequences)
    for result in results:
        result["sequences"] = sequences.pop(0)
        updates = graph = 0
        inside = False
        for kind, sequence in result.pop("received"):
            if not complete:
                break
            if kind == "binary":
                if sequence > high:
                    break
                inside = sequence > low
                updates += inside
            elif inside:
                graph += 1
        result["updates"] = updates if complete else None
        result["graph"] = graph if complete else None
    return low, high


def last_before(sock, high):
    """The newest tick a non-reading client was sent before `high`.

    Reads the client's backlog in order: what it was sent before it backed
    up, then, once reading lets it drain, an update of a tick at or past
    `high`, the latest when the window closed. None if no update before
    `high` arrived.
    """
    buffer, frames, last = bytearray(), 0, None
    while True:
        chunk = sock.recv(65536)
        if not chunk:
            raise EOFError("WebSocket closed")
        buffer += chunk
        for opcode, payload, _ in frames_in(buffer):
            if opcode != BINARY:
                continue
            frames += 1
            if frames == 1:  # the dictionary page
                continue
            sequence = field(payload, SEQUENCE)
            if sequence >= high:
                return last
            last = sequence


def probe(binaries, clients, seconds=None, stalled=False, excess=False):
    processes, sockets = [], []
    with tempfile.TemporaryDirectory() as root:
        topic = f"/test/telemetry/p{os.getpid()}"
        config = Path(root, "robot.toml")
        config.write_text("[studio]\nmax_clients = 4\n"
                          "# Placeholder CAN id; this probe never opens hardware.\n"
                          "[subsystems.alpha.motors.m1]\n"
                          "type = \"TalonFX\"\nbus = \"rio\"\ncan_id = 1\n")
        try:
            mock = subprocess.Popen([str(binaries / "studio_mock"), topic, "64"],
                                    stdout=subprocess.PIPE, text=True)
            processes.append(mock)
            assert mock.stdout.readline().strip() == "ready"
            bridge = subprocess.Popen([str(binaries / "studio_bridge"),
                                       topic, "0", root,
                                       "--host", "127.0.0.1",
                                       "--config", str(config)],
                                      stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                      text=True)
            processes.append(bridge)
            # The bridge reports its port once it listens, so it accepts the
            # clients below at once. It has sent nothing before then, so its
            # egress is measured from here, not from its spawn.
            port = bound_port(bridge)
            started = time.monotonic()
            if stalled:
                sock, headers = connect(port, True)
                sockets.append(sock)
                assert b"101 " in headers, headers
            active = clients - int(stalled)
            for _ in range(active):
                sock, headers = connect(port)
                sockets.append(sock)
                assert b"101 " in headers, headers
            refused = False
            if excess:
                sock, headers = connect(port)
                sockets.append(sock)
                refused = b"503 " in headers
            served, filling, wake = threading.Event(), threading.Event(), threading.Event()
            stop, stopped = socket.socketpair()
            end = time.monotonic() + (seconds if seconds is not None else 5)
            with concurrent.futures.ThreadPoolExecutor(max_workers=1) as pool:
                reading = pool.submit(read_all, sockets[int(stalled):int(stalled) + active],
                                      stopped, served, end, filling if stalled else None, wake)
                served_ns, filled = None, False
                try:
                    while True:
                        wake.clear()
                        with urllib.request.urlopen(f"http://127.0.0.1:{port}/system.json") as response:
                            document = json.load(response)
                        stats = document["bridge"]
                        if filling.is_set() and not filled:
                            fill_window(sockets[0])
                            filled = True
                        if seconds is None:
                            # Finish on evidence, not an eight-second latency sample:
                            # every healthy reader has kept receiving beside the
                            # non-reading client.
                            if served_ns is None and served.is_set():
                                served_ns = time.time_ns()
                            # /system.json is the bridge's last refresh, taken
                            # every 250 ms (main.cc), so it can predate the
                            # clients connecting; finish on the first refresh
                            # taken after every reader was served. A later
                            # refresh changes the graph's values, which the
                            # bridge then sends every reader (wake).
                            if served_ns is not None and int(document["wall_ns"]) >= served_ns:
                                break
                        remaining = end - time.monotonic()
                        if remaining <= 0:
                            if seconds is None:
                                raise AssertionError("bridge made no progress before deadline")
                            break
                        wake.wait(timeout=remaining)
                finally:
                    stop.send(b"x")
                results = reading.result()
            stop.close()
            stopped.close()
            elapsed = time.monotonic() - started
            low, high = count_window(results)
            stall = None
            if stalled and high is not None:
                last = last_before(sockets[0], high)
                # Each reader's updates after the non-reading client's last,
                # while the bridge sent that client nothing.
                stall = {"last": last,
                         "reader_updates": [sum(last is None or last < s < high
                                                for s in r["sequences"])
                                            for r in results]}
            for result in results:
                del result["sequences"]
                result["bytes_s"] = round(result["bytes"] / elapsed)
            rss = None
            status = Path(f"/proc/{bridge.pid}/status")
            if status.exists():
                rss = next(int(line.split()[1]) for line in status.read_text().splitlines()
                           if line.startswith("VmRSS:"))
            for sock in sockets:
                sock.close()
            bridge.send_signal(signal.SIGTERM)
            _, errors = bridge.communicate(timeout=5)
            summary = dict(pair.split("=", 1) for pair in errors.split()
                           if pair.count("=") == 1)
            return {"clients": clients, "elapsed_s": elapsed,
                    "stalled": stalled, "excess_refused": refused, "stall": stall,
                    "rss_kib": rss, "readers": results, "stats": stats,
                    "held": int(summary["held"])}
        finally:
            for sock in sockets:
                sock.close()
            for process in reversed(processes):
                if process.poll() is None:
                    process.send_signal(signal.SIGTERM)
                    process.wait(timeout=5)
                for stream in (process.stdout, process.stderr):
                    if stream:
                        stream.close()


class BandwidthTest(unittest.TestCase):
    # REQ-OPS-23
    def test_limit_budget_and_stalled_isolation(self):
        workspace = Path(os.environ["TEST_SRCDIR"]) / os.environ.get("TEST_WORKSPACE", "_main")
        result = probe(workspace / "studio/bridge", 4, stalled=True, excess=True)
        print(json.dumps(result), flush=True)
        self.assertTrue(result["excess_refused"])
        self.assertEqual(result["stats"]["clients"], 4)
        self.assertGreaterEqual(int(result["stats"]["refused"]), 1)
        # docs/DATA_FLOW.md "Studio's bridge sends at most
        # 160,000 B/s": with no dashboard layout every send is charged to one
        # shared bucket of R = 160,000 B/s (EgressBudget::kBytesPerSecond)
        # holding at most the 64,000 B burst (EgressBudget::kBurstBytes), so
        # t seconds after it listens the bridge has sent at most
        # R x t + 64,000 B. elapsed_s runs from "listening" to after the
        # last /system.json that egress_bytes comes from, so it is no shorter
        # than that t. Pongs are not WebSocket sends of the bridge's and are
        # not counted.
        self.assertLessEqual(int(result["stats"]["egress_bytes"]),
                             160000 * result["elapsed_s"] + 64000)
        for reader in result["readers"]:
            self.assertGreaterEqual(reader["frames"], SERVED_FRAMES)
        # The shared bucket is granted in rotation: of the readers, each able
        # to take a send throughout the window (they read promptly, and the
        # mock makes every update the same size), none is sent to twice before
        # every other one is sent to once. So two readers' updates differ by
        # at most one, plus the turns the one with fewer spent on a graph
        # message instead.
        readers = result["readers"]
        for a in readers:
            for b in readers:
                self.assertLessEqual(a["updates"], b["updates"] + 1 + b["graph"], readers)
        # The client that stopped reading backed up and was held: the bridge
        # counted passes it held for buffered output, and after its last
        # update every reader was sent at least four while it was sent none.
        # Able to take a send, it would have had a turn between any two of
        # theirs, and its own budget alone affords about three updates in
        # such a span; held, it costs the readers no turn and the budget no
        # byte.
        self.assertGreater(result["held"], 0)
        stall = result["stall"]
        self.assertIsNotNone(stall["last"], stall)
        for updates in stall["reader_updates"]:
            self.assertGreaterEqual(updates, 4, stall)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--measure", type=Path)
    parser.add_argument("--seconds", type=float, default=8)
    args, remaining = parser.parse_known_args()
    if args.measure:
        for count, stalled, excess in [(1, False, False), (4, False, False),
                                        (4, False, True), (4, True, True)]:
            print(json.dumps(probe(args.measure.resolve(), count, args.seconds, stalled, excess)), flush=True)
    else:
        unittest.main(argv=[__file__] + remaining)
