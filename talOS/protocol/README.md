# TalOS Controller Protocol

This package is the wire contract between the companion bridge
(`//talOS/bridge:hardware_node`) and the realtime controller gateway
(`talOS/hardware`, run by the RoboRIO program or `sim_gateway`).

The end-to-end [data-flow reference](../../docs/DATA_FLOW.md) records link
rates, exact payload/slot sizes, config chunking, and the current robot budget.

## Frames

Each UDP datagram contains one frame. `EncodeFrame` explicitly encodes
multi-byte header fields little-endian; native C++ layout is not the wire
layout ([byte order](../../docs/DATA_FLOW.md#dynamic-and-multi-frame-messages)
and how it is checked). Ports, protocol version, header and payload sizes are recorded in the
[data-flow reference](../../docs/DATA_FLOW.md#udp-frame-and-payload-sizes).

| `FrameType` | Value | Direction | Payload |
|---|---|---|---|
| `kHardwareState` | 20 | gateway → companion | `hardware::State` (`talOS/hardware/messages.h`) |
| `kHardwareCommand` | 21 | companion → gateway | `hardware::Command` |
| `kHardwareConfig` | 22 | companion → gateway | one chunk of the serialized `hardware::Config` (`config_wire.h`) |
| `kHardwareConfigAck` | 23 | gateway → companion | `ConfigAckPayload` |
| `kDriverStation` | 24 | gateway → companion | Driver Station snapshot (`talOS/driver_station`) |
| `kClockProbe` | 25 | companion → gateway | empty; header send time echoed in a subsequent State |

Payload codecs live with the payload owners; this package only frames bytes.
The frame decoder rejects incompatible protocol versions before payload
decoding. Clock probes do not authorize actuation and work while disabled.

## Trust

The link is neither authenticated nor encrypted. The connected socket at
each end discards datagrams from any other source address and port, which
keeps out a second program on another host or port, but any host on the
robot's network that forges the other end's source address is taken for it.
The link therefore assumes a trusted robot network: the robot's own switch
and radio and the team's Driver Station, no shared pit or shop network. A
host there that forges an end's address can:

- send configuration chunks the gateway applies while disabled (a push
  carries no identity the gateway checks beyond its own consistency);
- send States of an unseen boot id, which the bridge drops once it is in a
  boot unless they echo one of its own clock probes sent less than
  `command_timeout_us` before they arrive and after the one its boot was
  entered on
  ([boot admission](../bridge/README.md#boot-admission)); a host that sees
  the probes, or guesses a recent probe's send time, can echo one, and its
  boot is then entered and the real gateway's retired until
  `hardware_node` restarts or the gateway reboots; and the first State
  `hardware_node` receives after it starts enters its boot unanswered, so a
  forged one arriving first after a restart of `hardware_node` makes the
  nodes that were already in the real boot retire it: the bridge enters the
  real boot again on its first answer, but those nodes ignore it and stay
  neutral until they restart;
- knowing the identity words a State carries (boot id, configuration id,
  epoch, a recent sample time), command the outputs while the Driver Station
  has the robot enabled, or, with Driver Station frames of that boot id,
  choose the mode and joysticks the nodes see.

A command frame that fails the gateway's identity check, whatever its
sequence, neither displaces the bridge's command of its tick nor changes
whether a later one is accepted
([runtime contract](../hardware/README.md#runtime-contract)).

## Low-Latency UDP API

`RuntimeUdpPeer` is the hot-path socket wrapper for both sides:

- connected UDP, so the kernel discards datagrams whose source address and
  port are not the peer's (a filter, not authentication: [trust](#trust));
- non-blocking by default: a loop waits for a datagram on `NativeFd()`
  (POSIX) with its poller, then drains with `TryReceive()`;
- fixed TX/RX packet buffers, no allocation per send or receive;
- explicit sequence numbers and sequence-gap counters;
- version/header validation before payload interpretation;
- DSCP EF (`0xB8`) requested through `IP_TOS` where the OS honors it;
- a send never raises `SIGPIPE` (`MSG_NOSIGNAL` on every send where the SDK
  defines it, Linux and current macOS SDKs, and `SO_NOSIGPIPE` on the socket
  on macOS, which alone covers an SDK without `MSG_NOSIGNAL`): a socket that can no longer send fails it with `kSocketError` and
  the errno in `stats().last_send_error`, and `Reopen()` replaces the socket
  on the same addresses and ports, keeping the send sequence and stats.
  `SendErrorNeedsNewSocket(errno)` tells a send error only a new socket clears
  from one the network clears on the same socket, and
  `ReceiveErrorNeedsNewSocket(errno)` does the same for `TryReceive()`
  (`stats().last_recv_error`); both ends decide with them.
  A new socket is needed on send for `EPIPE` (shut down, or a socket macOS
  marked defunct around sleep and wake), `ENOTCONN`, `EDESTADDRREQ`, `EBADF`,
  `ENOTSOCK`, and a source address that left the host: `connect()` fixed the
  source, so
  after an address change (a new DHCP lease, a link that re-addresses) every
  send on the old socket fails, on Linux with `ENETUNREACH` and on macOS with
  `EADDRNOTAVAIL`, while a new socket sends from the new address
  (`udp_address_change_test`). `ENETUNREACH` also means no route at all; a new
  socket's `connect()` then fails the same way, and the caller retries the
  open on its cadence, as at boot. On receive, `ReceiveErrorNeedsNewSocket`
  replaces the socket for `EBADF`, `ENOTCONN`, `ENOTSOCK`, `EPIPE`,
  `ENETUNREACH` and `EADDRNOTAVAIL`, and keeps it for transient errors such as
  `ECONNREFUSED`, `EAGAIN`, `EWOULDBLOCK` and `EINTR`. On send, the socket is
  kept for `ECONNREFUSED`, `ENETDOWN`, `EHOSTUNREACH` and `ENOBUFS`, which
  clear on it (Windows: the `WSAE` equivalents).
  When `Open()` is given a specific IPv4 `local_address` (rather than
  `"0.0.0.0"` or `""`), `bind()` requires that address to be present on the
  host (failing with `EADDRNOTAVAIL` while absent instead of falling back to
  `0.0.0.0`), and `Reopen()` binds the same address again so a second
  interface on the host cannot hijack the socket's source address
  (`udp_address_change_test`).
  The bridge's use of it is in the
  [data-flow reference](../../docs/DATA_FLOW.md#link-rates-and-endpoints), the
  RoboRIO program's in [talOS/hardware](../hardware/README.md#roborio).

Use `MutablePayloadBuffer()` plus `SendBufferedFrame()` to build the payload
directly inside the outgoing datagram buffer, avoiding an extra copy.
`SendFrame()` copies from a caller buffer.

Loopback tests expecting a sent frame use the test-only
`udp_test_helpers.h` `testing::ReceiveFrame()` delivery barrier. It bounds
wall-clock waiting without advancing simulated time or resending, and returns
socket/decode errors immediately. Negative receive assertions still use
`TryReceive()` directly.

## Safety Boundary

The protocol carries commands; it does not make them safe. The gateway must
still enforce freshness, enable state, command bounds, and subsystem-specific
safety rules before any command reaches hardware.
