"""Cohesive modules backing tools/test_rio_in_the_loop.py (REQ-DEV-06).

Acyclic module hierarchy:
- `protocol.py`: RoboRIO UDP frame, State, Command, and Driver Station codecs,
  command identity/neutrality decoding, and gateway boot checks.
- `config.py`: bench `robot.toml` narrowing (`subject_config`), `[robot]`
  setting reads, restored-config startup check, gateway summary rotation
  parsing, and RoboRIO loop timing/phase/latency log verification.
- `session_lock.py`: launcher POSIX session-lock acquisition/cleanup and UDP
  port availability checks.
- `relay.py`: loopback UDP relay recording States, commands, arrivals, and
  Driver Station traffic with atomic link-cut support (`Relay`).
- `judges.py`: safety judges for disable-while-driven (`judge_disable`,
  `judge_disable_count`), never-enabled (`judge_never_enabled`), and
  silent-main-processor command-timeout stop (`judge_silence`).
"""

from . import config, judges, protocol, relay, session_lock

__all__ = ["config", "judges", "protocol", "relay", "session_lock"]
