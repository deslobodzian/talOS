"""What the Studio bridge's Python tests share: a stdlib WebSocket client, the
system graph's fast-value order, a bridge process's start, port and stop, and
loopback HTTP requests."""
import base64
import contextlib
import http.client
import json
import os
from pathlib import Path
import shutil
import signal
import struct
import subprocess
import sys
import urllib.error
import urllib.request

_NO_PROXY_OPENER = urllib.request.build_opener(urllib.request.ProxyHandler({}))

LOOPBACK_HOST = "127.0.0.1"
HTTP_TIMEOUT_S = 5.0


def receive(sock, count):
    data = b""
    while len(data) < count:
        chunk = sock.recv(count - len(data))
        if not chunk:
            raise EOFError("WebSocket closed")
        data += chunk
    return data


# The socket carries two message families: telemetry frames as binary, and the
# system graph as text. Returning the opcode rather than asserting one keeps
# the caller in charge of which it is waiting for.
TEXT, BINARY = 0x81, 0x82


def frame(sock):
    first, length = receive(sock, 2)
    assert first in (TEXT, BINARY), first
    # A server never masks its frames (RFC 6455 section 5.1).
    assert not length & 0x80, "server frame is masked"
    length &= 127
    if length == 126:
        length = struct.unpack("!H", receive(sock, 2))[0]
    elif length == 127:
        length = struct.unpack("!Q", receive(sock, 8))[0]
    return first, receive(sock, length)


# The system graph's fast values in the order studio/bridge/system.h
# BuildSystemGraph appends them, the one source of that order. An update's
# `values` are written over these slots of the client's document.
# fast_slots_test holds this walk to the bridge's golden files.
def fast_slots(document):
    slots = [(document, "wall_ns")]
    slots += [(document["bridge"], key) for key in
              ("clients", "frames_forwarded", "invalid", "ws_drops", "refused", "egress_bytes")]
    for node in document["nodes"]:
        slots += [(node, key) for key in ("heartbeat_wall_ns", "dispatch_count", "alive")]
        slots += [(node["delivery"], key) for key in
                  ("wake_failures", "stalled_arms", "wake_fallbacks", "requests_skipped")]
        for source in node["sources"]:
            slots += [(source, key) for key in
                      ("events", "dropped", "sequence", "last_monotonic_ns",
                       "last_latency_ns", "max_latency_ns")]
        slots += [(selection, "selected") for selection in node["selections"]]
        if "outputs_held" in node:
            slots.append((node, "outputs_held"))
    for topic in document["topics"]:
        slots += [(topic, key) for key in ("published", "received", "dropped", "health")]
    return slots


def frame_of(sock, opcode, limit=20):
    """The next frame of one family, skipping the other."""
    for _ in range(limit):
        first, payload = frame(sock)
        if first == opcode:
            return payload
    raise AssertionError(f"no frame with opcode {opcode:#x} in {limit} frames")


def bound_port(bridge):
    """The port a bridge started with port 0 reports once it is listening.

    The OS picks the port at bind time, so no other process can take it
    between choosing and listening, as it could a port reserved and closed by
    the test first.
    """
    line = bridge.stdout.readline()
    assert line.startswith("listening "), f"bridge exited before listening: {line!r}"
    return int(line.split()[1])


def bridge_binaries():
    """The runfiles directory holding studio/bridge's binaries in a test."""
    return (Path(os.environ["TEST_SRCDIR"]) / os.environ.get("TEST_WORKSPACE", "_main")
            / "studio/bridge")


@contextlib.contextmanager
def running_bridge(topic, webroot, *args, binary=None, env=None):
    """Runs `studio_bridge topic 0 webroot --host 127.0.0.1 *args` and
    yields (process, port, base_url) once it reports its port.

    `binary` defaults to the test's runfiles studio_bridge and `env` to the
    test's environment; stderr is the test's, so a failure's log holds it.
    Leaving the block stops and reaps the bridge however the block ends,
    including when the bridge exits before listening.
    """
    command = [str(binary or bridge_binaries() / "studio_bridge"), topic, "0", str(webroot),
               "--host", LOOPBACK_HOST, *map(str, args)]
    process = subprocess.Popen(command, stdout=subprocess.PIPE, text=True, env=env)
    try:
        port = bound_port(process)
        yield process, port, f"http://{LOOPBACK_HOST}:{port}"
    finally:
        stop([process])


def stop(processes):
    """SIGTERM every process still running, then reap each (SIGKILL after 5 s).

    All are signalled before any is waited for, so their stops overlap.
    """
    for process in processes:
        if process.poll() is None:
            process.send_signal(signal.SIGTERM)
    for process in reversed(processes):
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
        if process.stdout:
            process.stdout.close()


def upgrade(sock, path="/telemetry"):
    """Sends a WebSocket upgrade for `path` and returns the reply headers."""
    key = base64.b64encode(os.urandom(16)).decode()
    sock.sendall((f"GET {path} HTTP/1.1\r\nHost: localhost\r\nUpgrade: websocket\r\n"
                  f"Connection: Upgrade\r\nSec-WebSocket-Key: {key}\r\n"
                  f"Sec-WebSocket-Version: 13\r\n\r\n").encode())
    headers = b""
    while not headers.endswith(b"\r\n\r\n"):
        headers += receive(sock, 1)
    return headers


CLOSE = 0x88


def any_frame(sock):
    """The next frame of any kind, close frames included: (opcode, payload)."""
    first, length = receive(sock, 2)
    length &= 127
    if length == 126:
        length = struct.unpack("!H", receive(sock, 2))[0]
    elif length == 127:
        length = struct.unpack("!Q", receive(sock, 8))[0]
    return first, receive(sock, length)


def http_request(port, method, path, *, headers=None, body=None, timeout=HTTP_TIMEOUT_S):
    """One loopback HTTP request: (status, lowercased headers, body bytes).

    Any status is returned rather than raised, and no proxy is consulted.
    """
    connection = http.client.HTTPConnection(LOOPBACK_HOST, port, timeout=timeout)
    try:
        connection.request(method, path, body=body, headers=dict(headers or {}))
        response = connection.getresponse()
        payload = response.read()
        return (response.status,
                {key.lower(): value for key, value in response.getheaders()}, payload)
    finally:
        connection.close()


def http_json(port, method, path, payload=None, *, headers=None, timeout=HTTP_TIMEOUT_S):
    """http_request() with `payload` (when not None) sent as JSON:
    (status, lowercased headers, parsed body, or None for an empty body)."""
    headers = dict(headers or {})
    body = None
    if payload is not None:
        body = json.dumps(payload).encode("utf-8")
        headers.setdefault("Content-Type", "application/json")
    status, reply_headers, raw = http_request(port, method, path, headers=headers,
                                              body=body, timeout=timeout)
    return status, reply_headers, json.loads(raw) if raw else None


def http_open(url, timeout=3):
    """Opens `url` directly without consulting host or environment proxies."""
    return _NO_PROXY_OPENER.open(url, timeout=timeout)


def _describe_port_listeners(port):
    """Best-effort summary of processes listening on TCP `port` for failure diagnostics."""
    commands = []
    if sys.platform == "darwin":
        lsof = shutil.which("lsof") or "/usr/sbin/lsof"
        commands.append([lsof, "-n", "-P", f"-iTCP:{port}", "-sTCP:LISTEN"])
    else:
        ss = shutil.which("ss")
        if ss:
            commands.append([ss, "-tlpn", f"sport = :{port}"])
        lsof = shutil.which("lsof")
        if lsof:
            commands.append([lsof, "-n", "-P", f"-iTCP:{port}", "-sTCP:LISTEN"])
    for cmd in commands:
        try:
            proc = subprocess.run(cmd, capture_output=True, text=True, timeout=5)
            out = (proc.stdout + proc.stderr).strip()
            if out:
                return f"{' '.join(cmd)}:\n{out}"
        except (OSError, subprocess.SubprocessError):
            continue
    return "(listener inspection unavailable)"


def assert_http_status(test_case, url, expected_code, port, timeout=3):
    """Fetches `url` expecting `HTTPError` with `expected_code`, reporting
    headers, body snippet, and port listener ownership on any mismatch."""
    try:
        with http_open(url, timeout=timeout) as resp:
            body = resp.read(512)
            test_case.fail(
                f"expected HTTP {expected_code} from {url}, got {resp.status}\n"
                f"headers={dict(resp.headers.items())}\n"
                f"body={body!r}\n"
                f"listeners:\n{_describe_port_listeners(port)}"
            )
    except urllib.error.HTTPError as err:
        try:
            body = err.read()
        finally:
            err.close()
        if err.code != expected_code:
            test_case.fail(
                f"expected HTTP {expected_code} from {url}, got {err.code} ({err.reason})\n"
                f"headers={dict(err.headers.items()) if err.headers else {}}\n"
                f"body={body[:512]!r}\n"
                f"listeners:\n{_describe_port_listeners(port)}"
            )
        return err, body
