"""Exercise real IPC -> WebSocket bytes with bridge_client's stdlib WebSocket client."""
import base64
import contextlib
import ctypes
import json
import mmap
import os
from pathlib import Path
import re
import secrets
import shutil
import signal
import socket
import struct
import subprocess
import sys
import tempfile
import time
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from bridge_client import (BINARY, CLOSE, TEXT, any_frame, assert_http_status,
                           bound_port, bridge_binaries, fast_slots, frame_of,
                           http_json, http_request, receive,
                           running_bridge, stop, upgrade)
from talOS.memory.shm_name import shm_name


# An RTMS segment's header (talOS/rtms/rtms.h RTMSHeader, version 9, 2368 B):
# the magic at 0 and the version at 8; ten u64 fields, the 128 B schema name
# and the lifetime word, then the 64 B-aligned Writer, whose owner process
# word is at 256 + 8; reader slot i of 32 at 320 + 64 i, its state word at
# + 8, holding its claimant's process word above two state bits. A process
# word (talOS/rtms/process_liveness.h) holds the pid in its low 22 bits, the
# low 20 bits of the process's start above them, and its pid namespace's code
# above that. A segment of another version is skipped: no process of this
# build can hold it, and its reader table is not at these offsets.
RTMS_MAGIC = 0x32534D54534F4C41
RTMS_VERSION = 10
RTMS_HEADER_BYTES = 4608
RTMS_WRITER_OWNER = 264
RTMS_READERS, RTMS_MAX_READERS = 512, 32
PID_MASK = (1 << 22) - 1
PROCESS_WORD_MASK = (1 << 62) - 1
PROCESS_START_SHIFT, PROCESS_NAMESPACE_SHIFT = 22, 42
PROCESS_START_MASK = PROCESS_NAMESPACE_OPAQUE = (1 << 20) - 1
INITIAL_PID_NAMESPACE_INODE = 0xEFFFFFFC


def parse_rtms_header(header):
    """(writer word or None, reader words) from an RTMS v10 header, or None."""
    if (len(header) < RTMS_HEADER_BYTES
            or struct.unpack_from("<QQ", header) != (RTMS_MAGIC, RTMS_VERSION)):
        return None
    owner = struct.unpack_from("<Q", header, RTMS_WRITER_OWNER)[0] & PROCESS_WORD_MASK
    readers = {struct.unpack_from("<Q", header, RTMS_READERS + 128 * i + 8)[0] >> 2
               for i in range(RTMS_MAX_READERS)}
    return (owner or None, readers - {0})


def pids_of(parsed):
    """(writer pid or None, reader pids) of a parse_rtms_header result. A pid
    names a process only on macOS, which has no pid namespaces: on Linux
    compare process_word instead."""
    writer, readers = parsed
    return (writer & PID_MASK if writer else None, {word & PID_MASK for word in readers})


def process_word(pid):
    """Linux process `pid`'s word as an RTMS segment records it
    (process_liveness.h OwnProcessWord): its pid, its start in clock ticks
    since boot (/proc/<pid>/stat field 22) and its pid namespace's code.

    A pid alone does not name a process here: /dev/shm is the host's, while
    Bazel's sandbox runs each test in its own pid namespace, where the same
    small pids recur, so another test's segment can record this one's pids."""
    stat = Path(f"/proc/{pid}/stat").read_text()
    start = int(stat.rsplit(")", 1)[1].split()[19])
    offset = os.stat(f"/proc/{pid}/ns/pid").st_ino - INITIAL_PID_NAMESPACE_INODE
    code = offset + 1 if 0 <= offset < PROCESS_NAMESPACE_OPAQUE - 1 else PROCESS_NAMESPACE_OPAQUE
    return (pid | (start & PROCESS_START_MASK) << PROCESS_START_SHIFT
            | code << PROCESS_NAMESPACE_SHIFT)


def rtms_segments():
    """(name, writer word, reader words) of every RTMS segment this user can read."""
    segments = []
    for entry in os.scandir("/dev/shm"):
        try:
            with open(entry.path, "rb") as handle:
                header = handle.read(RTMS_HEADER_BYTES)
        except OSError:
            continue
        parsed = parse_rtms_header(header)
        if parsed is None:
            continue
        segments.append((entry.name, parsed[0], parsed[1]))
    return segments


VMMAP_REGION_RE = re.compile(r"\]\s+([r-][w-][x-])/([r-][w-][x-])\s+SM=(\S+)")
DARWIN_NON_SOCKET_TYPES = frozenset({
    "REG", "VREG", "DIR", "VDIR", "CHR", "VCHR", "BLK", "VBLK",
    "FIFO", "VFIFO", "PIPE", "KQUEUE", "VNODE", "NPOLICY", "GUARD",
    "PSXSHM", "PSXSEM", "FSEVENTS", "NEXUS", "CHANNEL",
})


def darwin_rtms_segment(topic):
    """(writer pid, reader pids) of `topic`'s POSIX shm segment on macOS."""
    if "TALOS_SHM_NAMESPACE" in os.environ:
        ns = os.environ["TALOS_SHM_NAMESPACE"]
    else:
        ns = os.environ.get("TEST_TMPDIR", "")
    segment = shm_name(topic, ns)
    libc = ctypes.CDLL(None, use_errno=True)
    # Declare only the two fixed parameters: O_RDONLY never reads the variadic
    # mode_t argument, keeping arm64 macOS ABI exact.
    libc.shm_open.argtypes = [ctypes.c_char_p, ctypes.c_int]
    libc.shm_open.restype = ctypes.c_int
    fd = libc.shm_open(segment.encode(), os.O_RDONLY)
    if fd < 0:
        err = ctypes.get_errno()
        raise OSError(err, os.strerror(err), segment)
    try:
        with mmap.mmap(fd, RTMS_HEADER_BYTES, access=mmap.ACCESS_READ) as mapping:
            header = mapping[:RTMS_HEADER_BYTES]
    finally:
        os.close(fd)
    parsed = parse_rtms_header(header)
    if parsed is None:
        raise AssertionError(f"segment {segment} for {topic} is not an RTMS v{RTMS_VERSION} header")
    return pids_of(parsed)


def darwin_tool(name, fallback):
    """Locates a macOS inspection tool even when Bazel's PATH omits /usr/sbin."""
    return shutil.which(name) or fallback


def darwin_writable_shm_regions(pid):
    """Writable `SM=SHM` region lines from `vmmap -wide <pid>` on macOS.

    Catches closed-fd `SharedMemoryPtr` mappings that `lsof` cannot see.
    """
    proc = subprocess.run(
        [darwin_tool("vmmap", "/usr/bin/vmmap"), "-wide", str(pid)],
        capture_output=True, text=True, timeout=15,
    )
    if proc.returncode != 0:
        raise AssertionError(f"vmmap failed ({proc.returncode}): {proc.stderr}")
    writable = []
    for line in proc.stdout.splitlines():
        stripped = line.strip()
        # Newer macOS libmalloc maps its own allocator metadata with SM=SHM;
        # exclude only that allocator tag so all user shared-memory maps are
        # still caught fail-closed.
        if stripped.startswith(("MALLOC metadata ", "MALLOC metadata\t")):
            continue
        match = VMMAP_REGION_RE.search(line)
        if match and "w" in match.group(1) and match.group(3) == "SHM":
            writable.append(stripped)
    return writable


def parse_lsof_fields(text):
    """Parses `lsof -F ftPTan` output into a list of per-fd dicts."""
    records = []
    current = None
    for line in text.splitlines():
        if not line:
            continue
        tag, value = line[0], line[1:]
        if tag == "f":
            current = {"fd": value}
            records.append(current)
        elif current is not None:
            if tag == "T":
                if value.startswith("ST="):
                    current["state"] = value[3:]
            else:
                current[tag] = value
    return records


def socket_inodes(pid):
    """The inode of every socket process `pid` holds open."""
    inodes = set()
    for fd in os.scandir(f"/proc/{pid}/fd"):
        try:
            target = os.readlink(fd.path)
        except OSError:
            continue
        if target.startswith("socket:["):
            inodes.add(int(target[len("socket:["):-1]))
    return inodes


def table_inodes(*tables):
    """The socket inodes /proc/net/<table> lists, for each table given."""
    inodes = set()
    for table in tables:
        path = Path("/proc/net", table)
        if not path.exists():
            continue
        lines = path.read_text().splitlines()[1:]
        # The inode is column 9 of the inet tables and column 6 of unix.
        column = 6 if table == "unix" else 9
        inodes |= {int(line.split()[column]) for line in lines if len(line.split()) > column}
    return inodes


@contextlib.contextmanager
def running_mock(topic, *args, stdin=None):
    """Runs studio_mock until it prints 'ready', then reaps it and checks exit 0."""
    proc = subprocess.Popen(
        [str(bridge_binaries() / "studio_mock"), topic, *map(str, args)],
        stdin=stdin, stdout=subprocess.PIPE, text=True)
    try:
        line = proc.stdout.readline().strip()
        assert line == "ready", f"studio_mock failed: {line!r}"
        yield proc
    finally:
        if proc.stdin:
            proc.stdin.close()
        stop([proc])
        assert proc.returncode == 0, f"studio_mock exited {proc.returncode}"


class BridgeIntegration(unittest.TestCase):
    def _assert_read_only_descriptors(self, bridge_pid, mock_pid, topic, port, ws,
                                      *, expected_darwin_shm, client_label):
        if sys.platform.startswith("linux"):
            bridge_word = process_word(bridge_pid)
            mock_word = process_word(mock_pid)
            segments = rtms_segments()
            written = [name for name, writer, _ in segments if writer == bridge_word]
            self.assertEqual(written, [], f"bridge pid {bridge_pid} writes {written}")
            telemetry = [(writer, readers) for _, writer, readers in segments
                         if bridge_word in readers]
            self.assertIn((mock_word, {bridge_word}), telemetry,
                          f"no segment written by the mock ({mock_pid}) and read by "
                          f"the bridge ({bridge_pid}): {segments}")

            held = socket_inodes(bridge_pid)
            datagram = held & table_inodes("udp", "udp6", "udplite", "udplite6",
                                           "raw", "raw6")
            self.assertEqual(datagram, set(),
                             f"bridge holds UDP or raw sockets {datagram}")
            tcp, unix = table_inodes("tcp", "tcp6"), table_inodes("unix")
            self.assertTrue(held & tcp,
                            f"none of {held} is TCP: the listener is missing")
            self.assertEqual(held - tcp - unix, set(),
                             f"bridge sockets neither TCP nor Unix: {held - tcp - unix}")
            return

        # macOS: verify the RTMS header directly via shm_open(O_RDONLY), check
        # writable SM=SHM VM regions via vmmap (catches closed-fd
        # SharedMemoryPtr maps), and enforce a strict socket allowlist via lsof.
        writer, readers = darwin_rtms_segment(topic)
        self.assertNotEqual(writer, bridge_pid,
                            f"bridge pid {bridge_pid} owns writer on {topic}")
        self.assertEqual(writer, mock_pid,
                         f"expected mock pid {mock_pid} as writer, got {writer}")
        self.assertIn(bridge_pid, readers,
                      f"bridge pid {bridge_pid} not listed in readers {readers}")

        writable_shm = darwin_writable_shm_regions(bridge_pid)
        self.assertEqual(
            len(writable_shm), expected_darwin_shm,
            f"expected exactly {expected_darwin_shm} writable SM=SHM region(s), "
            f"got {len(writable_shm)}: {writable_shm}",
        )

        lsof_bin = darwin_tool("lsof", "/usr/sbin/lsof")
        udp = subprocess.run(
            [lsof_bin, "-n", "-P", "-a", "-p", str(bridge_pid), "-i", "UDP"],
            capture_output=True, text=True, timeout=10,
        )
        self.assertIn(udp.returncode, (0, 1), udp.stderr)
        if udp.returncode == 1:
            self.assertEqual(udp.stderr, "", f"lsof -i UDP failed: {udp.stderr}")
        self.assertEqual(udp.stdout.strip(), "",
                         f"bridge holds UDP sockets:\n{udp.stdout}")

        all_fds = subprocess.run(
            [lsof_bin, "-n", "-P", "-a", "-p", str(bridge_pid), "-F", "ftPTan"],
            capture_output=True, text=True, timeout=10,
        )
        self.assertEqual(all_fds.returncode, 0, all_fds.stderr)
        records = parse_lsof_fields(all_fds.stdout)
        self.assertTrue(records, "lsof returned no descriptors for bridge")

        port_re = re.compile(rf":{port}(?:$|[^0-9])")
        ws_port_re = re.compile(rf":{ws.getsockname()[1]}(?:$|[^0-9])")
        tcp_listeners = []
        tcp_clients = []
        for rec in records:
            fd_type = rec.get("t", "")
            proto = rec.get("P", "")
            state = rec.get("state", "")
            access = rec.get("a", "")
            name = rec.get("n", "")
            if fd_type == "PSXSHM":
                self.assertNotIn(access, ("w", "u"),
                                 f"bridge holds writable shm descriptor: {rec}")
                continue
            if fd_type in DARWIN_NON_SOCKET_TYPES and not proto:
                continue
            if fd_type == "unix":
                continue
            # macOS libnetwork/getaddrinfo opens an internal com.apple.netsrc
            # kernel-control socket for address-selection queries (cannot transmit).
            if fd_type == "systm" and name.startswith("[ctl com.apple.netsrc "):
                continue
            # Strict socket allowlist: reject every non-unix socket except the
            # single TCP LISTEN socket on :{port} and this test's ESTABLISHED ws.
            self.assertIn(fd_type, ("IPv4", "IPv6"),
                          f"bridge holds disallowed socket type: {rec}")
            self.assertEqual(proto, "TCP", f"bridge holds non-TCP socket: {rec}")
            local, sep, remote = name.partition("->")
            if not sep and state == "LISTEN" and port_re.search(local):
                tcp_listeners.append(rec)
            elif (sep and state == "ESTABLISHED"
                  and port_re.search(local)
                  and ws_port_re.search(remote)):
                tcp_clients.append(rec)
            else:
                self.fail(f"bridge holds unexpected TCP socket: {rec}")
        self.assertEqual(
            len(tcp_listeners), 1,
            f"expected exactly 1 TCP LISTEN socket on port {port}, "
            f"got {tcp_listeners} in {records}",
        )
        self.assertEqual(
            len(tcp_clients), 1,
            f"expected 1 ESTABLISHED {client_label} socket, "
            f"got {tcp_clients} in {records}",
        )

    # REQ-SAFE-35
    @unittest.skipUnless(
        sys.platform.startswith("linux") or sys.platform == "darwin",
        "inspects open sockets and shared memory via /proc+/dev/shm (Linux) or lsof+shm_open (macOS)",
    )
    def test_running_bridge_opens_no_writer_and_no_datagram_socket(self):
        """A bridge serving a client holds no RTMS writer and no UDP or raw socket.

        A viewer that wrote a topic (a target lane, /hw/request/<node>) or
        sent a frame to the RoboRIO (UDP) could move the robot. Every RTMS
        segment on the host records its live writer's process, so none may
        name the bridge; every socket the bridge holds must be TCP (HTTP and
        WebSocket) or Unix-domain (the wake channel). Neither check can pass
        by reading nothing: the telemetry segment must show the mock as its
        writer and the bridge as a reader, and the bridge's listener must be
        found among its TCP sockets.
        """
        topic = f"/test/telemetry/s{os.getpid()}"
        with tempfile.TemporaryDirectory() as webroot, \
                running_mock(topic) as mock, \
                running_bridge(topic, webroot) as (bridge, port, _):
            with socket.create_connection(("127.0.0.1", port), timeout=10) as ws:
                self.assertIn(b"101 Switching Protocols", upgrade(ws))
                # A telemetry page reached the client: the bridge has
                # attached, read the topic and sent on the socket.
                self.assertEqual(frame_of(ws, BINARY)[8:12], b"TLM3")
                # RegistryReader maps O_RDONLY (r--/r--) and --session-id
                # is unset, so only the subscribed telemetry topic is mapped rw-.
                self._assert_read_only_descriptors(
                    bridge.pid, mock.pid, topic, port, ws,
                    expected_darwin_shm=1, client_label="ws client")
        self.assertEqual(bridge.returncode, 0)

    def test_transports(self):
        # A multi-segment name, like every real topic (talOS/NAMING.md).
        #
        # This was a flat "/studio_test_<pid>", which meant the test never
        # exercised the one thing that makes a real topic name special: the
        # interior slash. POSIX does not allow it in a shared-memory name, so
        # RTMS maps the topic to a segment name, and a direct shm_open on the
        # unmapped topic in the bridge's publisher pre-check went unnoticed
        # because no test used a name that needed mapping. Keep this shaped
        # like a real topic.
        topic = f"/test/telemetry/p{os.getpid()}"
        with tempfile.TemporaryDirectory() as webroot, \
                tempfile.TemporaryDirectory() as outputs:
            Path(webroot, "index.html").write_text("studio integration")
            declared = Path(outputs, "graph.json")
            declared_bytes = (b'{"session_id":"7","config_path":"robot.toml",'
                              b'"nodes":[{"name":"drivetrain",'
                              b'"target":"//robot/drivetrain:node",'
                              b'"sources":[{"kind":"SENDER","name":"/drivetrain/state",'
                              b'"message_bytes":48,"external":false,"optional":false}]}],'
                              b'"diagnostics":[]}')
            declared.write_bytes(declared_bytes)
            manifest = Path(outputs, "manifest.json")
            manifest_bytes = (b'{"session_id":"7","config_path":"robot.toml",'
                              b'"nodes":[{"name":"drivetrain","restart_count":0,'
                              b'"exit_code":0}]}')
            manifest.write_bytes(manifest_bytes)
            # The bridges start before the publisher: each serves HTTP and
            # waits for the telemetry segment, then attaches to it.
            with running_bridge(topic, webroot,
                                "--declared", declared,
                                "--manifest", manifest) as (bridge, http_port, _), \
                    running_bridge(topic, webroot) as (bare, bare_port, _):
                socket.create_connection(("127.0.0.1", bare_port), timeout=1).close()
                ws = socket.create_connection(("127.0.0.1", http_port), timeout=1)
                with running_mock(topic):
                    _, _, index_body = http_request(http_port, "GET", "/", timeout=3)
                    self.assertEqual(index_body, b"studio integration")
                    with ws:
                        ws.settimeout(5)
                        self.assertIn(b"101 Switching Protocols", upgrade(ws))
                        graph = json.loads(frame_of(ws, TEXT).decode())
                        self.assertEqual(graph["kind"], "talos.system_graph")
                        self.assertEqual(graph["bridge"]["topic"], topic)
                        self.assertIn("studio_bridge", [n["name"] for n in graph["nodes"]])
                        self.assertIn(topic, [t["name"] for t in graph["topics"]])

                        packet = frame_of(ws, BINARY)
                        self.assertEqual(struct.unpack_from("<I", packet)[0], len(packet) - 4)
                        self.assertEqual(packet[8:12], b"TLM3")
                        self.assertIn(b"drive/velocity", packet)
                        self.assertIn(b"intake/inhibit", packet)
                        following = frame_of(ws, BINARY)
                        self.assertEqual(following[8:12], b"TLM3")
                        self.assertNotIn(b"drive/velocity", following)
                        self.assertLess(len(following), len(packet))
                        self.assertNotEqual(following, packet)

                        _, _, channels_doc = http_json(http_port, "GET", "/channels.json", timeout=3)
                        self.assertEqual(channels_doc["kind"], "talos.telemetry.channels")
                        self.assertEqual(channels_doc["version"], 3)
                        names = [c["name"] for c in channels_doc["channels"]]
                        self.assertIn("drive/velocity", names)
                        inhibit = next(c for c in channels_doc["channels"]
                                       if c["name"] == "intake/inhibit")
                        self.assertIn("TARGET_STALE", inhibit["labels"])

                        _, _, telemetry_doc = http_json(http_port, "GET", "/telemetry.json", timeout=3)
                        self.assertEqual(telemetry_doc["kind"], "talos.telemetry")
                        self.assertEqual(telemetry_doc["version"], 3)
                        self.assertIsInstance(telemetry_doc["stream_id"], str)
                        self.assertIsInstance(telemetry_doc["sequence_id"], str)
                        self.assertIsInstance(telemetry_doc["timestamp_ns"], str)
                        self.assertIn("age_ms", telemetry_doc)
                        channels_now = telemetry_doc["channels"]
                        self.assertIn("value", channels_now["drive/velocity"])
                        self.assertEqual(channels_now["drive/velocity"]["unit"], "m/s")

                        for _ in range(20):
                            update = json.loads(frame_of(ws, TEXT, limit=2000).decode())
                            if update["kind"] == "talos.system_graph":
                                graph = update
                                continue
                            self.assertEqual(update["kind"], "talos.system_graph.update")
                            self.assertEqual(update["structure"], graph["structure"])
                            slots = fast_slots(graph)
                            self.assertEqual(len(update["values"]), len(slots))
                            for (owner, key), value in zip(slots, update["values"]):
                                if owner[key] is not None and value is not None:
                                    self.assertIs(type(value), type(owner[key]), key)
                                owner[key] = value
                            if int(graph["bridge"]["frames_forwarded"]) > 0:
                                break
                        self.assertGreater(int(graph["bridge"]["frames_forwarded"]), 0)
                        self.assertEqual(graph["bridge"]["clients"], 1)

                    _, _, graph = http_json(http_port, "GET", "/system.json", timeout=3)
                    self.assertEqual(graph["kind"], "talos.system_graph")
                    self.assertEqual(graph["version"], 3)
                    for node in graph["nodes"]:
                        for source in node["sources"]:
                            self.assertIn("external", source)
                            self.assertIn("optional", source)
                    for entry in graph["topics"]:
                        self.assertIn(
                            entry["health"],
                            ["ok", "orphaned", "unread", "bridged",
                             "unconnected", "lossy", "idle"])

                    _, decl_hdrs, decl_body = http_request(
                        http_port, "GET", "/declared.json", timeout=3)
                    self.assertEqual(decl_body, declared_bytes)
                    self.assertEqual(decl_hdrs["content-type"], "application/json")

                    _, man_hdrs, man_body = http_request(
                        http_port, "GET", "/manifest.json", timeout=3)
                    self.assertEqual(man_body, manifest_bytes)
                    self.assertEqual(man_hdrs["content-type"], "application/json")
                    updated_manifest_bytes = manifest_bytes.replace(
                        b'"restart_count":0', b'"restart_count":1')
                    manifest.write_bytes(updated_manifest_bytes)
                    _, _, man_body2 = http_request(
                        http_port, "GET", "/manifest.json", timeout=3)
                    self.assertEqual(man_body2, updated_manifest_bytes)

                    assert_http_status(self, f"http://127.0.0.1:{bare_port}/declared.json",
                                       404, bare_port)
                    assert_http_status(self, f"http://127.0.0.1:{bare_port}/manifest.json",
                                       404, bare_port)
                    with socket.create_connection(("127.0.0.1", http_port), timeout=3) as http:
                        http.sendall(b"GET /%2e%2e/secret HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n")
                        self.assertIn(b"400 Bad Request", http.recv(1024))
                    with socket.create_connection(("127.0.0.1", bare_port), timeout=3) as safari_ws:
                        key = base64.b64encode(os.urandom(16)).decode()
                        safari_ws.sendall((
                            f"GET /telemetry HTTP/1.1\r\nHost: localhost\r\n"
                            f"User-Agent: Mozilla/5.0 Version/15.1 Safari/605.1.15\r\n"
                            f"Upgrade: websocket\r\nConnection: Upgrade\r\n"
                            f"Sec-WebSocket-Key: {key}\r\n"
                            f"Sec-WebSocket-Protocol: ignored-subproto\r\n"
                            f"Sec-WebSocket-Version: 13\r\n\r\n").encode())
                        safari_headers = b""
                        while not safari_headers.endswith(b"\r\n\r\n"):
                            safari_headers += receive(safari_ws, 1)
                        self.assertIn(b"101 Switching Protocols", safari_headers)
                        self.assertNotIn(b"Sec-WebSocket-Protocol", safari_headers)
                    with socket.create_connection(("127.0.0.1", bare_port), timeout=3) as smuggle:
                        smuggle.sendall(
                            b"GET /system.json HTTP/1.1\r\nHost: localhost\r\n"
                            b"Content-Length: 0\r\nContent-Length: 40\r\n\r\n"
                            b"GET /index.html HTTP/1.1\r\nHost: localhost\r\n\r\n")
                        self.assertIn(b"400 Bad Request", smuggle.recv(1024))
                    with socket.create_connection(("127.0.0.1", bare_port), timeout=3) as post_sock:
                        post_sock.sendall(
                            b"POST /system.json HTTP/1.1\r\nHost: localhost\r\n"
                            b"Connection: close\r\n\r\n")
                        post_reply = post_sock.recv(1024)
                        self.assertIn(b"405 Method Not Allowed", post_reply)
                        self.assertIn(b"Allow: GET", post_reply)
                    oversized = Path(webroot, "oversized.js")
                    with oversized.open("wb") as handle:
                        handle.truncate(4 * 1024 * 1024 + 1)
                    assert_http_status(self, f"http://127.0.0.1:{http_port}/oversized.js",
                                       413, http_port)
            self.assertEqual(bridge.returncode, 0)
            self.assertEqual(bare.returncode, 0)

    # REQ-OPS-35
    def test_drive_feed_slots_and_layout(self):
        """/drive is served outside max_clients, evicts its oldest, and needs a layout.

        With the only programmer slot taken, a driver dashboard still
        connects; it is sent the dictionary, its masked values and the drive
        summary, never the system graph; a second dashboard past
        drive_clients evicts the first with a close the page can show. A
        bridge without a layout answers 404 to both /drive endpoints.
        """
        topic = f"/test/telemetry/d{os.getpid()}"
        with tempfile.TemporaryDirectory() as webroot, \
                tempfile.TemporaryDirectory() as configs:
            Path(configs, "robot.toml").write_text(
                "[robot]\nperiod_us = 5000\n\n"
                "[studio]\nmax_clients = 1\ndashboard = \"dashboard.toml\"\n\n"
                "[subsystems.alpha]\nnode = \"//test:alpha\"\ncritical = false\n")
            Path(configs, "dashboard.toml").write_text(
                "[dashboard]\ntitle = \"Pit\"\ndrive_clients = 1\n\n"
                "[[widgets]]\nkind = \"number\"\nat = [0, 0, 2, 1]\n"
                "channel = \"drive/velocity\"\n")
            with running_mock(topic), \
                    running_bridge(topic, webroot,
                                   "--config", Path(configs, "robot.toml")) as (bridge, port, _), \
                    running_bridge(topic, webroot) as (bare, bare_port, _):
                _, _, layout = http_json(port, "GET", "/drive/layout.json", timeout=3)
                self.assertEqual(layout["title"], "Pit")
                self.assertEqual(layout["channels"],
                                 ["drive/velocity",
                                  "hw/status/alert_error_link_lost",
                                  "hw/status/alert_error_protocol_mismatch"])
                assert_http_status(self, f"http://127.0.0.1:{bare_port}/drive/layout.json",
                                   404, bare_port)
                with socket.create_connection(("127.0.0.1", bare_port), timeout=10) as ws:
                    self.assertIn(b" 404 ", upgrade(ws, "/drive").split(b"\r\n")[0])

                with socket.create_connection(("127.0.0.1", port), timeout=10) as programmer, \
                        socket.create_connection(("127.0.0.1", port), timeout=10) as refused, \
                        socket.create_connection(("127.0.0.1", port), timeout=10) as first, \
                        socket.create_connection(("127.0.0.1", port), timeout=10) as second:
                    self.assertIn(b"101 Switching Protocols", upgrade(programmer))
                    self.assertIn(b"503", upgrade(refused).split(b"\r\n")[0])
                    self.assertIn(b"101 Switching Protocols", upgrade(first, "/drive"))

                    binary, summary = [], None
                    while summary is None or len(binary) < 3:
                        opcode, payload = any_frame(first)
                        if opcode == BINARY:
                            self.assertEqual(payload[8:12], b"TLM3")
                            binary.append(payload)
                            continue
                        self.assertEqual(opcode, TEXT)
                        document = json.loads(payload.decode())
                        if document["kind"] == "talos.drive.heartbeat":
                            continue
                        self.assertEqual(document["kind"], "talos.drive.summary",
                                         "a drive client was sent another text message")
                        summary = document
                    self.assertIn(b"drive/velocity", binary[0])
                    self.assertLessEqual(len(json.dumps(summary)), 4096)
                    self.assertFalse(summary["supervised"])
                    self.assertEqual([(n["name"], n["critical"], n["alive"])
                                      for n in summary["nodes"]],
                                     [("hardware_node", True, False), ("alpha", False, False)])
                    self.assertEqual(summary["omitted"], 0)

                    self.assertIn(b"101 Switching Protocols", upgrade(second, "/drive"))
                    while True:
                        opcode, payload = any_frame(first)
                        if opcode == CLOSE:
                            break
                    code = struct.unpack("!H", payload[:2])[0]
                    self.assertEqual(code, 4000)
                    self.assertEqual(payload[2:], b"replaced by a newer driver dashboard")
                    self.assertEqual(any_frame(second)[0], BINARY)
            self.assertEqual(bridge.returncode, 0)
            self.assertEqual(bare.returncode, 0)

    # REQ-DEV-43
    def test_game_pieces_reach_programmer_clients_only(self):
        """A programmer client gets a keyframe of the pieces, then their changes.

        With the mock publishing /sim/telemetry/pieces as the MuJoCo gateway
        does, a /telemetry client is sent a PCS1 keyframe of all 504 pieces in
        millimetres, then deltas naming only the ten pieces that move; a
        /drive client is sent no pieces message at all. Telemetry of 600
        changing channels wants far more than the client's share, and the
        deltas keep coming beside it through the bridge's whole send path:
        judged against the telemetry pages the same client received, not
        against any clock, so a slow or stalled host thins both.
        """
        topic = f"/test/telemetry/p{os.getpid()}"
        with tempfile.TemporaryDirectory() as webroot, \
                tempfile.TemporaryDirectory() as configs:
            Path(configs, "robot.toml").write_text(
                "[robot]\nperiod_us = 5000\n\n"
                "[studio]\nmax_clients = 2\ndashboard = \"dashboard.toml\"\n\n"
                "[subsystems]\n")
            Path(configs, "dashboard.toml").write_text(
                "[dashboard]\ntitle = \"Pit\"\ndrive_clients = 1\n\n"
                "[[widgets]]\nkind = \"number\"\nat = [0, 0, 2, 1]\n"
                "channel = \"drive/velocity\"\n")
            with running_mock(topic, "600", "--pieces"), \
                    running_bridge(topic, webroot,
                                   "--config", Path(configs, "robot.toml")) as (bridge, port, _):
                def pieces_message(payload):
                    flags, records, count = struct.unpack_from("<BxHI", payload, 4)
                    entries = {}
                    for r in range(records):
                        index, play, x, y, z = struct.unpack_from("<HBxiii", payload, 24 + 16 * r)
                        entries[index] = (bool(play & 1), x, y, z)
                    self.assertEqual(len(payload), 24 + 16 * records)
                    return bool(flags & 1), count, entries

                with socket.create_connection(("127.0.0.1", port), timeout=10) as programmer, \
                        socket.create_connection(("127.0.0.1", port), timeout=10) as drive:
                    self.assertIn(b"101 Switching Protocols", upgrade(programmer))
                    self.assertIn(b"101 Switching Protocols", upgrade(drive, "/drive"))
                    messages, pages = [], 0
                    for _ in range(20000):
                        opcode, payload = any_frame(programmer)
                        if opcode != BINARY:
                            continue
                        if payload[:4] == b"PCS1":
                            messages.append(pieces_message(payload))
                        elif messages:
                            pages += 1
                            if pages == 200:
                                break
                    self.assertEqual(pages, 200)
                    self.assertGreaterEqual(len(messages) - 1, 40,
                                            "pieces starved beside telemetry")
                    keyframe, count, entries = messages[0]
                    self.assertTrue(keyframe)
                    self.assertEqual(count, 504)
                    self.assertEqual(len(entries), 504)
                    self.assertEqual(entries[100], (True, 3000, 1600, 75))
                    self.assertFalse(entries[500][0])
                    for keyframe, count, entries in messages[1:4]:
                        self.assertFalse(keyframe)
                        self.assertEqual(count, 504)
                        self.assertTrue(entries)
                        self.assertLessEqual(set(entries), set(range(10)))

                    for _ in range(20):
                        opcode, payload = any_frame(drive)
                        self.assertNotEqual(payload[:4], b"PCS1")
            self.assertEqual(bridge.returncode, 0)

    # REQ-OPS-34
    def test_cache_headers(self):
        """Hashed assets are cached for good; pages and live JSON are not."""
        topic = f"/test/telemetry/c{os.getpid()}"
        with tempfile.TemporaryDirectory() as webroot, \
                tempfile.TemporaryDirectory() as configs:
            Path(webroot, "index.html").write_text("studio")
            Path(webroot, "drive.html").write_text("drive")
            Path(webroot, "favicon.svg").write_text("<svg/>")
            Path(webroot, "assets").mkdir()
            Path(webroot, "assets", "index-3-nMjUae.js").write_text("hashed")
            Path(webroot, "assets", "logo.svg").write_text("<svg/>")
            Path(configs, "robot.toml").write_text(
                "[robot]\nperiod_us = 5000\n\n"
                "[studio]\ndashboard = \"dashboard.toml\"\n\n"
                "[subsystems.alpha]\nnode = \"//test:alpha\"\n")
            Path(configs, "dashboard.toml").write_text(
                "[dashboard]\ntitle = \"Pit\"\n\n"
                "[[widgets]]\nkind = \"number\"\nat = [0, 0, 2, 1]\n"
                "channel = \"drive/velocity\"\n")
            with running_mock(topic), \
                    running_bridge(topic, webroot,
                                   "--config", Path(configs, "robot.toml")) as (bridge, port, _):
                with socket.create_connection(("127.0.0.1", port), timeout=5) as ws:
                    self.assertIn(b"101 ", upgrade(ws))
                    self.assertEqual(frame_of(ws, BINARY)[8:12], b"TLM3")
                    self.assertEqual(frame_of(ws, BINARY)[8:12], b"TLM3")

                immutable = "public, max-age=31536000, immutable"
                expected = {
                    "/": "no-cache",
                    "/index.html": "no-cache",
                    "/drive": "no-cache",
                    "/drive.html": "no-cache",
                    "/favicon.svg": "no-cache",
                    "/assets/logo.svg": "no-cache",
                    "/assets/index-3-nMjUae.js": immutable,
                    "/channels.json": "no-store",
                    "/telemetry.json": "no-store",
                    "/system.json": "no-store",
                    "/drive/layout.json": "no-store",
                }
                for path, header in expected.items():
                    with self.subTest(path=path):
                        _, hdrs, _ = http_request(port, "GET", path, timeout=3)
                        self.assertEqual(hdrs.get("cache-control"), header)
            self.assertEqual(bridge.returncode, 0)

    # REQ-RT-21
    def test_sleeps_until_a_publication_or_a_deadline(self):
        """An idle bridge wakes only for its deadlines; a publication wakes it."""
        binaries = bridge_binaries()
        topic = f"/test/telemetry/w{os.getpid()}"
        with tempfile.TemporaryDirectory() as webroot, \
                running_mock(topic, "--on-stdin", stdin=subprocess.PIPE) as mock:
            bridge = subprocess.Popen([str(binaries / "studio_bridge"), topic, "0", webroot,
                                       "--host", "127.0.0.1"],
                                      stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                      text=True)
            try:
                started = time.monotonic()
                port = bound_port(bridge)
                with socket.create_connection(("127.0.0.1", port), timeout=5) as ws:
                    self.assertIn(b"101 Switching Protocols", upgrade(ws))
                    for _ in range(4):
                        self.assertIn(json.loads(frame_of(ws, TEXT).decode())["kind"],
                                      ("talos.system_graph", "talos.system_graph.update"))
                    mock.stdin.write("tick\n")
                    mock.stdin.flush()
                    self.assertEqual(mock.stdout.readline().strip(), "published 0")
                    self.assertEqual(frame_of(ws, BINARY)[8:12], b"TLM3")
                    self.assertEqual(frame_of(ws, BINARY)[8:12], b"TLM3")
                bridge.send_signal(signal.SIGTERM)
                _, errors = bridge.communicate(timeout=5)
                elapsed_s = time.monotonic() - started
                self.assertEqual(bridge.returncode, 0, errors)
                summary = dict(field.split("=", 1) for field in errors.split()
                               if field.count("=") == 1)
                bound = 25 * elapsed_s + 20
                self.assertLessEqual(int(summary["wakes"]), bound,
                                     f"{summary['wakes']} wakes in {elapsed_s:.2f} s; "
                                     f"bound {bound:.0f} (25/s + 20): {errors}")
                self.assertGreaterEqual(int(summary["publication_wakes"]), 1, errors)
            finally:
                stop([bridge])
                if bridge.stderr:
                    bridge.stderr.close()

    # REQ-OPS-34, REQ-OPS-35, REQ-OPS-36
    def test_refusal_file_serves_drive_summary_layout_and_ws_without_config(self):
        """With --refusal-file, the bridge binds port 0, serves /drive,
        a minimal /drive/layout.json, /drive/summary.json, and ws /drive with
        launch_refused + refusal_reason (plus heartbeats), and fails fast if
        the requested port is already held."""
        bridge_bin = str(bridge_binaries() / "studio_bridge")
        with tempfile.TemporaryDirectory() as tmp:
            webroot = Path(tmp, "webroot")
            webroot.mkdir()
            (webroot / "drive.html").write_text("<html>drive</html>")
            refusal_path = Path(tmp, "last_refusal.json")
            refusal_path.write_text(json.dumps({
                "refused": True,
                "reason": "error: motor_py: unread parameter key unread.value_m",
                "config_path": "/opt/talos/current/robot.toml",
                "wall_ns": 123456789,
            }))
            with running_bridge("/talos/telemetry", webroot,
                                "--refusal-file", refusal_path) as (bridge, port, _):
                status, _, body = http_request(port, "GET", "/drive", timeout=3)
                self.assertEqual(status, 200)
                self.assertIn(b"drive", body)
                _, _, layout = http_json(port, "GET", "/drive/layout.json", timeout=3)
                self.assertEqual(layout["columns"], 1)
                self.assertEqual(layout["rows"], 1)
                self.assertEqual(layout["widgets"], [])
                _, _, summary = http_json(port, "GET", "/drive/summary.json", timeout=3)
                self.assertEqual(summary["kind"], "talos.drive.summary")
                self.assertTrue(summary["launch_refused"])
                self.assertIn("unread.value_m", summary["refusal_reason"])
                with socket.create_connection(("127.0.0.1", port), timeout=3) as ws:
                    self.assertIn(b"101 Switching Protocols", upgrade(ws, "/drive"))
                    ws.settimeout(3)
                    got_summary = None
                    got_heartbeat = False
                    for _ in range(10):
                        opcode, payload = any_frame(ws)
                        self.assertEqual(opcode, TEXT)
                        doc = json.loads(payload)
                        if doc["kind"] == "talos.drive.summary":
                            got_summary = doc
                        elif doc["kind"] == "talos.drive.heartbeat":
                            got_heartbeat = True
                        if got_summary and got_heartbeat:
                            break
                    self.assertIsNotNone(got_summary)
                    self.assertTrue(got_summary["launch_refused"])
                    self.assertIn("unread.value_m", got_summary["refusal_reason"])
                    self.assertTrue(got_heartbeat)

                conflict = subprocess.run(
                    [bridge_bin, "/talos/telemetry", str(port), str(webroot),
                     "--refusal-file", str(refusal_path)],
                    capture_output=True, text=True, timeout=5)
                self.assertNotEqual(conflict.returncode, 0)
                self.assertNotIn("listening", conflict.stdout)
            self.assertEqual(bridge.returncode, 0)

    # REQ-SAFE-35
    @unittest.skipUnless(
        sys.platform.startswith("linux") or sys.platform == "darwin",
        "inspects open sockets and shared memory via /proc+/dev/shm (Linux) or lsof+shm_open (macOS)",
    )
    def test_configured_supervised_drive_bridge_opens_no_writer_and_no_datagram_socket(self):
        """A configured, supervised bridge serving /drive holds no RTMS writer and no UDP/raw socket."""
        topic = f"/test/telemetry/sd{os.getpid()}"
        session_id = str(os.getpid())
        with tempfile.TemporaryDirectory() as webroot, \
                tempfile.TemporaryDirectory() as configs:
            Path(configs, "robot.toml").write_text(
                "[robot]\nperiod_us = 5000\n\n"
                "[studio]\nmax_clients = 1\ndashboard = \"dashboard.toml\"\n\n"
                "[subsystems.alpha]\nnode = \"//test:alpha\"\ncritical = false\n")
            Path(configs, "dashboard.toml").write_text(
                "[dashboard]\ntitle = \"Pit\"\ndrive_clients = 1\n\n"
                "[[widgets]]\nkind = \"number\"\nat = [0, 0, 2, 1]\n"
                "channel = \"drive/velocity\"\n")
            with running_mock(topic) as mock, \
                    running_bridge(topic, webroot,
                                   "--config", Path(configs, "robot.toml"),
                                   "--session-id", session_id) as (bridge, port, _):
                with socket.create_connection(("127.0.0.1", port), timeout=10) as ws:
                    self.assertIn(b"101 Switching Protocols", upgrade(ws, "/drive"))
                    got_binary = False
                    got_summary = False
                    while not (got_binary and got_summary):
                        opcode, payload = any_frame(ws)
                        if opcode == BINARY:
                            self.assertEqual(payload[8:12], b"TLM3")
                            got_binary = True
                        else:
                            self.assertEqual(opcode, TEXT)
                            document = json.loads(payload.decode())
                            if document["kind"] == "talos.drive.summary":
                                got_summary = True
                    # With --session-id nonzero, NodeRegistration maps the live
                    # node registry rw- in addition to the telemetry topic.
                    self._assert_read_only_descriptors(
                        bridge.pid, mock.pid, topic, port, ws,
                        expected_darwin_shm=2, client_label="/drive ws client")

                _, _, graph = http_json(port, "GET", "/system.json", timeout=3)
                self.assertTrue(graph["registry"]["available"])
                bridge_nodes = [n for n in graph["nodes"] if n["name"] == "studio_bridge"]
                self.assertEqual(len(bridge_nodes), 1, graph["nodes"])
                self.assertTrue(bridge_nodes[0]["alive"])
                self.assertEqual(str(bridge_nodes[0]["session_id"]), session_id)
            self.assertEqual(bridge.returncode, 0)

    def test_websocket_origin_check_allows_same_host_loopback_and_cli_rejects_cross_origin(self):
        """WebSocket upgrades allow absent/same-host/loopback Origin and reject cross-origin (403)."""
        topic = f"/test/telemetry/o{os.getpid()}"

        def raw_upgrade(port, path, host, extra_headers=""):
            key = base64.b64encode(os.urandom(16)).decode()
            req = (
                f"GET {path} HTTP/1.1\r\n"
                f"Host: {host}\r\n"
                f"Upgrade: websocket\r\n"
                f"Connection: Upgrade\r\n"
                f"Sec-WebSocket-Key: {key}\r\n"
                f"Sec-WebSocket-Version: 13\r\n"
                f"{extra_headers}\r\n"
            ).encode()
            with socket.create_connection(("127.0.0.1", port), timeout=5) as ws:
                ws.sendall(req)
                headers = b""
                while not headers.endswith(b"\r\n\r\n"):
                    headers += receive(ws, 1)
                return headers

        with tempfile.TemporaryDirectory() as webroot, \
                running_bridge(topic, webroot, "--refusal-reason", "test") as (bridge, port, _):
            for path in ("/telemetry", "/drive"):
                self.assertIn(
                    b"101 Switching Protocols",
                    raw_upgrade(port, path, f"127.0.0.1:{port}"),
                    f"{path} without Origin",
                )
                self.assertIn(
                    b"101 Switching Protocols",
                    raw_upgrade(port, path, f"127.0.0.1:{port}",
                                f"Origin: http://127.0.0.1:{port}\r\n"),
                    f"{path} loopback Host/Origin",
                )
                self.assertIn(
                    b"101 Switching Protocols",
                    raw_upgrade(port, path, f"localhost:{port}",
                                "Origin: http://127.0.0.1:5173\r\n"),
                    f"{path} loopback localhost/127.0.0.1 Origin",
                )
                for bad_host, bad_extra in (
                    (f"rebind.attacker:{port}",
                     f"Origin: http://rebind.attacker:{port}\r\n"),
                    (f"10.0.0.2:{port}", f"Origin: http://10.0.0.2:{port}\r\n"),
                    ("127.0.0.1", f"Origin: http://127.0.0.1:{port}\r\n"),
                    (f"127.0.0.1:{port}", "Origin: https://evil.example\r\n"),
                    (f"127.0.0.1:{port}", "Origin: null\r\n"),
                    (f"127.0.0.1:{port}", "Origin: \r\n"),
                    (f"127.0.0.1:{port}",
                     "Origin: http://localhost.evil.example:5800\r\n"),
                    (f"127.0.0.1:{port}",
                     f"Origin: http://127.0.0.1:{port}\r\n"
                     "Origin: https://evil.example\r\n"),
                ):
                    reply = raw_upgrade(port, path, bad_host, bad_extra)
                    self.assertIn(
                        b"403 Forbidden",
                        reply,
                        f"{path} host={bad_host!r} {bad_extra!r}: {reply!r}",
                    )
        self.assertEqual(bridge.returncode, 0)

        with tempfile.TemporaryDirectory() as webroot, \
                running_bridge(topic, webroot, "--host", "0.0.0.0",
                               "--refusal-reason", "test") as (bridge, port, _):
            for path in ("/telemetry", "/drive"):
                self.assertIn(
                    b"101 Switching Protocols",
                    raw_upgrade(port, path, f"10.0.0.2:{port}"),
                    f"{path} wildcard without Origin",
                )
                self.assertIn(
                    b"101 Switching Protocols",
                    raw_upgrade(port, path, f"10.0.0.2:{port}",
                                f"Origin: http://10.0.0.2:{port}\r\n"),
                    f"{path} wildcard matching Host Origin",
                )
                self.assertIn(
                    b"101 Switching Protocols",
                    raw_upgrade(port, path, f"10.0.0.2:{port}",
                                "Origin: http://127.0.0.1:5173\r\n"),
                    f"{path} wildcard loopback Origin",
                )
                self.assertIn(
                    b"101 Switching Protocols",
                    raw_upgrade(port, path, f"robot.local:{port}",
                                f"Origin: http://robot.local:{port}\r\n"),
                    f"{path} wildcard .local Origin",
                )
                for bad_host, bad_extra in (
                    (f"rebind.attacker:{port}",
                     f"Origin: http://rebind.attacker:{port}\r\n"),
                    (f"10.0.0.2:{port}", "Origin: https://evil.example\r\n"),
                    (f"10.0.0.2:{port}", "Origin: null\r\n"),
                    (f"10.0.0.2:{port}", "Origin: \r\n"),
                    (f"10.0.0.2:{port}",
                     "Origin: http://localhost.evil.example:5800\r\n"),
                    (f"10.0.0.2:{port}",
                     f"Origin: http://10.0.0.2:{port}\r\n"
                     "Origin: https://evil.example\r\n"),
                ):
                    reply = raw_upgrade(port, path, bad_host, bad_extra)
                    self.assertIn(
                        b"403 Forbidden",
                        reply,
                        f"{path} wildcard host={bad_host!r} {bad_extra!r}: {reply!r}",
                    )
        self.assertEqual(bridge.returncode, 0)

    # REQ-SAFE-35
    def test_default_bridge_refuses_sim_ds_and_keeps_zero_udp_sockets(self):
        """Non---sim bridge refuses --sim-ds-port(-file), returns 405 on POST /api/sim/ds, and holds zero UDP sockets."""
        bridge_bin = str(bridge_binaries() / "studio_bridge")
        for flag_args in (["--sim-ds-port", "12345"], ["--sim-ds-port-file", "/tmp/unused"]):
            proc = subprocess.run(
                [bridge_bin, *flag_args], capture_output=True, text=True, timeout=15
            )
            self.assertNotEqual(proc.returncode, 0, flag_args)
            self.assertIn("--sim", proc.stderr)

        desc = subprocess.run(
            [bridge_bin, "--describe", "--sim-ds-port", "12345",
             "--sim-ds-port-file", "/nonexistent", "--field-glb",
             "/nonexistent.glb", "--robot-glb", "/nonexistent_robot.glb"],
            capture_output=True, text=True, timeout=15,
        )
        self.assertEqual(desc.returncode, 0, desc.stderr)

        topic = f"/test/telemetry/nosim_{secrets.token_hex(6)}"
        with tempfile.TemporaryDirectory() as webroot, \
                running_bridge(topic, webroot) as (bridge, port, _):
            _, _, caps = http_json(port, "GET", "/api/capabilities")
            self.assertIs(caps["simulation"], False)
            self.assertIs(caps["sim_ds_enabled"], False)
            self.assertIsNone(caps["field_glb"])
            self.assertIsNone(caps["robot_glb"])

            status, hdrs, _ = http_request(
                port, "POST", "/api/sim/ds",
                body=b'{"mode":"teleop","enabled":true}',
                headers={"Content-Type": "application/json"},
            )
            self.assertEqual(status, 405)
            self.assertEqual(hdrs.get("allow"), "GET")

            glb_status, _, _ = http_request(port, "GET", "/field.glb")
            self.assertEqual(glb_status, 404)

            robot_glb_status, _, _ = http_request(port, "GET", "/robot.glb")
            self.assertEqual(robot_glb_status, 404)

            if sys.platform.startswith("linux"):
                held = socket_inodes(bridge.pid)
                datagram = held & table_inodes("udp", "udp6", "udplite", "udplite6")
                self.assertEqual(datagram, set(), f"non-sim bridge holds UDP sockets: {datagram}")
                bridge_word = process_word(bridge.pid)
                written = [n for n, w, _ in rtms_segments() if w == bridge_word]
                self.assertEqual(written, [], f"non-sim bridge writes RTMS segments: {written}")
        self.assertEqual(bridge.returncode, 0)

    # REQ-DEV-05, REQ-DEV-42, REQ-DEV-56, REQ-SAFE-35
    def test_sim_bridge_forwards_virtual_ds_udp_and_serves_field_glb(self):
        """--sim bridge delivers valid TALOSVDS UDP datagrams and serves symlinked /field.glb and /robot.glb."""
        topic = f"/test/telemetry/simds_{secrets.token_hex(6)}"

        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as udp_rx, \
                tempfile.TemporaryDirectory() as tmp:
            udp_rx.settimeout(3.0)
            udp_rx.bind(("127.0.0.1", 0))
            udp_port = udp_rx.getsockname()[1]

            tmp_path = Path(tmp)
            webroot = tmp_path / "webroot"
            webroot.mkdir()
            real_glb = tmp_path / "real_field.glb"
            glb_bytes = b"glTF" + struct.pack("<II", 2, 20) + b"JSON\x00\x00\x00\x00"
            real_glb.write_bytes(glb_bytes)
            symlink_glb = tmp_path / "field_link.glb"
            symlink_glb.symlink_to(real_glb)

            real_robot_glb = tmp_path / "real_robot.glb"
            robot_glb_bytes = b"glTF" + struct.pack("<II", 2, 24) + b"JSON\x04\x00\x00\x00{}  "
            real_robot_glb.write_bytes(robot_glb_bytes)
            symlink_robot_glb = tmp_path / "robot_link.glb"
            symlink_robot_glb.symlink_to(real_robot_glb)

            with running_bridge(
                topic, webroot, "--sim",
                "--sim-ds-port", udp_port,
                "--field-glb", symlink_glb,
                "--robot-glb", symlink_robot_glb,
            ) as (bridge, port, _):
                _, _, caps = http_json(port, "GET", "/api/capabilities")
                self.assertIs(caps["simulation"], True)
                self.assertIs(caps["sim_ds_enabled"], True)
                self.assertEqual(caps["field_glb"], "/field.glb")
                self.assertEqual(caps["robot_glb"], "/robot.glb")

                _, glb_hdrs, glb_body = http_request(port, "GET", "/field.glb")
                self.assertEqual(glb_hdrs.get("content-type"), "model/gltf-binary")
                self.assertEqual(glb_hdrs.get("x-content-type-options"), "nosniff")
                self.assertEqual(glb_hdrs.get("cache-control"), "no-cache")
                self.assertEqual(glb_body, glb_bytes)

                robot_status, robot_hdrs, robot_body = http_request(port, "GET", "/robot.glb")
                self.assertEqual(robot_status, 200)
                self.assertEqual(robot_hdrs.get("content-type"), "model/gltf-binary")
                self.assertEqual(robot_hdrs.get("x-content-type-options"), "nosniff")
                self.assertEqual(robot_hdrs.get("cache-control"), "no-cache")
                self.assertEqual(robot_body, robot_glb_bytes)

                opt_status, _, _ = http_request(
                    port, "OPTIONS", "/api/sim/ds",
                    headers={"Origin": "http://127.0.0.1:5173"},
                )
                self.assertEqual(opt_status, 204)

                bad_status, _, _ = http_request(
                    port, "POST", "/api/sim/ds",
                    body=b'{"mode":"teleop","enabled":true}',
                    headers={"Origin": "https://evil.example",
                             "Content-Type": "application/json"},
                )
                self.assertEqual(bad_status, 403)

                post_status, _, post_doc = http_json(
                    port, "POST", "/api/sim/ds",
                    {
                        "mode": "teleop", "enabled": True, "alliance": "red", "station": 2,
                        "override_joysticks": True,
                        "joysticks": [{"port": 0, "connected": True,
                                       "axes": [0.25, -0.5, 0.75], "buttons": 5, "povs": [180]}],
                    },
                    headers={"Origin": "http://127.0.0.1:5173"},
                )
                self.assertEqual(post_status, 200, post_doc)
                self.assertIs(post_doc["ok"], True)
                self.assertEqual(post_doc["sequence"], 1)
                self.assertEqual(post_doc["port"], udp_port)

                datagram, sender = udp_rx.recvfrom(2048)
                self.assertEqual(sender[0], "127.0.0.1")
                magic, version, ctrl_flags, payload_len, seq = struct.unpack_from(
                    "<QHHIQ", datagram, 0)
                self.assertEqual(magic, 0x534456534F4C4154)
                self.assertEqual(version, 1)
                self.assertEqual(ctrl_flags, 1 << 2)
                self.assertEqual(seq, 1)
                self.assertEqual(len(datagram), 24 + payload_len)
                _, mode_since, _, ds_flags, alliance_id, station_id = struct.unpack_from(
                    "<QQQIBB", datagram, 24)
                self.assertGreater(mode_since, 0)
                self.assertEqual(ds_flags, (1 << 0) | (1 << 2) | (1 << 4))
                self.assertEqual(alliance_id, 1)  # Alliance::kRed
                self.assertEqual(station_id, 2)
            self.assertEqual(bridge.returncode, 0)


if __name__ == "__main__":
    unittest.main()
