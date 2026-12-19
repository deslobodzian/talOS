#!/usr/bin/env python3
"""Differential conformance checker (muta-assist style) for talOS wire codecs.

Compiles the production C++20 implementations (`talOS/protocol/frame.cc` and
`talOS/hardware/gateway_health.cc`) with a small test harness into a temporary
directory, runs both the C++20 binary and the Lean 4 `diff_oracle` executable
across deterministic boundary vectors and seeded pseudo-random vectors, and
asserts 100% bit-for-bit identical status, decoded fields, and encoded bytes.

Requirement traceability: REQ-OPS-51, REQ-SAFE-07, REQ-OPS-20.
"""

from __future__ import annotations

import os
from pathlib import Path
import random
import struct
import subprocess
import sys
import tempfile

FRAME_HEADER_SIZE_BYTES = 40
MAX_PAYLOAD_SIZE_BYTES = 1432
MAX_FRAME_SIZE_BYTES = 1472
PROTOCOL_VERSION = 15
FRAME_MAGIC = 0x4F4952534F4C4154
GATEWAY_HEALTH_SIZE_BYTES = 60
GATEWAY_HEALTH_KNOWN_FLAGS = 1
PRNG_SEED = 0x54414C4F53

CPP_HARNESS_SOURCE = r"""
#include <array>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

#include "controller_processor/rio/src/main/include/VoltageDutyCap.h"
#include "talOS/hardware/gateway_health.h"
#include "talOS/protocol/frame.h"

namespace {

bool ParseHex(const std::string& hex, std::vector<uint8_t>& out) {
  out.clear();
  if (hex == "-") {
    return true;
  }
  if (hex.size() % 2 != 0) {
    return false;
  }
  out.reserve(hex.size() / 2);
  auto nibble = [](char c) -> int {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
  };
  for (std::size_t i = 0; i < hex.size(); i += 2) {
    const int hi = nibble(hex[i]);
    const int lo = nibble(hex[i + 1]);
    if (hi < 0 || lo < 0) return false;
    out.push_back(static_cast<uint8_t>((hi << 4) | lo));
  }
  return true;
}

std::string ToHex(const uint8_t* data, std::size_t size) {
  if (size == 0) {
    return "-";
  }
  static constexpr char kHex[] = "0123456789abcdef";
  std::string out;
  out.reserve(size * 2);
  for (std::size_t i = 0; i < size; ++i) {
    out.push_back(kHex[data[i] >> 4]);
    out.push_back(kHex[data[i] & 0x0F]);
  }
  return out;
}

std::string HandleVoltageDutyCap(std::istringstream& iss) {
  int max_finite = 0;
  long long max_mv = 0;
  int bat_valid = 0;
  int bat_finite = 0;
  long long bat_mv = 0;
  if (!(iss >> max_finite >> max_mv >> bat_valid >> bat_finite >> bat_mv) ||
      (max_finite != 0 && max_finite != 1) ||
      (bat_valid != 0 && bat_valid != 1) ||
      (bat_finite != 0 && bat_finite != 1)) {
    return "PARSE_ERROR";
  }
  const double max_v = static_cast<double>(max_mv) / 1000.0;
  const double bat_v =
      bat_valid ? (static_cast<double>(bat_mv) / 1000.0) : 0.0;
  if (max_finite == 0) {
    for (const double bad : {std::numeric_limits<double>::quiet_NaN(),
                             std::numeric_limits<double>::infinity(),
                             -std::numeric_limits<double>::infinity()}) {
      if (talos::rio::VoltageDutyCap(bad, bat_v) != 0.0) {
        return "ERR non_finite_max_voltage";
      }
    }
    return "OK 0";
  }
  if (bat_finite == 0) {
    for (const double bad : {std::numeric_limits<double>::quiet_NaN(),
                             std::numeric_limits<double>::infinity(),
                             -std::numeric_limits<double>::infinity()}) {
      if (talos::rio::VoltageDutyCap(max_v, bad) != 0.0) {
        return "ERR non_finite_battery";
      }
    }
    return "OK 0";
  }
  const double cap = talos::rio::VoltageDutyCap(max_v, bat_v);
  if (!std::isfinite(cap) || cap < 0.0 || cap > 1.0) {
    return "ERR out_of_bounds";
  }
  const long long permille =
      static_cast<long long>(std::floor(cap * 1000.0 + 1e-9));
  return "OK " + std::to_string(permille);
}

}  // namespace

int main() {
  std::ios::sync_with_stdio(false);
  std::cin.tie(nullptr);

  std::string line;
  while (std::getline(std::cin, line)) {
    if (!line.empty() && line.back() == '\r') {
      line.pop_back();
    }
    std::istringstream iss(line);
    std::string cmd;
    if (!(iss >> cmd)) {
      continue;
    }

    if (cmd == "DECODE_FRAME") {
      std::string hex;
      std::vector<uint8_t> bytes;
      if (!(iss >> hex) || !ParseHex(hex, bytes)) {
        std::cout << "PARSE_ERROR\n";
        continue;
      }
      uint8_t dummy = 0;
      const uint8_t* ptr = bytes.empty() ? &dummy : bytes.data();
      talos::protocol::DecodedFrame decoded{};
      const talos::protocol::DecodeStatus status =
          talos::protocol::DecodeFrame(ptr, bytes.size(), &decoded);
      if (status == talos::protocol::DecodeStatus::kOk) {
        const auto& h = decoded.header;
        std::cout << "OK magic=" << h.magic
                  << " version=" << h.version
                  << " header_size=" << h.header_size
                  << " type=" << static_cast<uint16_t>(h.type)
                  << " flags=" << h.flags
                  << " sequence=" << h.sequence
                  << " monotonic_time_us=" << h.monotonic_time_us
                  << " payload_size=" << h.payload_size
                  << " reserved=" << h.reserved
                  << " payload=" << ToHex(decoded.payload, decoded.payload_size)
                  << "\n";
      } else if (status == talos::protocol::DecodeStatus::kUnsupportedVersion) {
        std::cout << "ERR UnsupportedVersion version="
                  << decoded.header.version << "\n";
      } else {
        std::cout << "ERR " << talos::protocol::DecodeStatusName(status)
                  << "\n";
      }
    } else if (cmd == "ENCODE_FRAME") {
      uint16_t frame_type = 0;
      uint16_t flags = 0;
      uint64_t sequence = 0;
      uint64_t monotonic_time_us = 0;
      std::string payload_hex;
      std::vector<uint8_t> payload;
      if (!(iss >> frame_type >> flags >> sequence >> monotonic_time_us >>
            payload_hex) ||
          !ParseHex(payload_hex, payload)) {
        std::cout << "PARSE_ERROR\n";
        continue;
      }
      std::array<uint8_t, talos::protocol::kMaxFrameSize> out{};
      const std::size_t written = talos::protocol::EncodeFrame(
          static_cast<talos::protocol::FrameType>(frame_type), flags, sequence,
          monotonic_time_us, payload.empty() ? nullptr : payload.data(),
          payload.size(), out.data(), out.size());
      if (written == 0) {
        std::cout << "ERR\n";
      } else {
        std::cout << "OK " << written << " " << ToHex(out.data(), written)
                  << "\n";
      }
    } else if (cmd == "DECODE_HEALTH") {
      std::string hex;
      std::vector<uint8_t> bytes;
      if (!(iss >> hex) || !ParseHex(hex, bytes)) {
        std::cout << "PARSE_ERROR\n";
        continue;
      }
      talos::hardware::GatewayHealth health{};
      if (!talos::hardware::Decode(bytes, health)) {
        std::cout << "ERR\n";
      } else {
        std::cout << "OK boot_id=" << health.boot_id
                  << " config_id=" << health.config_id
                  << " sample_time_us=" << health.sample_time_us
                  << " loop_overrun=" << health.loop_overrun_count
                  << " max_tick=" << health.max_tick_us
                  << " watchdog_stall=" << health.watchdog_stall_count
                  << " neutral_fail=" << health.neutral_send_failure_count
                  << " restore_attempt=" << health.restore_attempt_count
                  << " sensor_fault=" << health.sensor_fault_mask
                  << " encoder_fault=" << health.encoder_fault_mask
                  << " unlicensed=" << health.motor_unlicensed_mask
                  << " flags=" << health.flags << "\n";
      }
    } else if (cmd == "ENCODE_HEALTH") {
      talos::hardware::GatewayHealth h{};
      if (!(iss >> h.boot_id >> h.config_id >> h.sample_time_us >>
            h.loop_overrun_count >> h.max_tick_us >> h.watchdog_stall_count >>
            h.neutral_send_failure_count >> h.restore_attempt_count >>
            h.sensor_fault_mask >> h.encoder_fault_mask >>
            h.motor_unlicensed_mask >> h.flags)) {
        std::cout << "PARSE_ERROR\n";
        continue;
      }
      std::array<uint8_t, talos::hardware::kGatewayHealthSize> out{};
      const std::size_t written = talos::hardware::Encode(h, out);
      if (written == 0) {
        std::cout << "ERR\n";
      } else {
        std::cout << "OK " << written << " " << ToHex(out.data(), written)
                  << "\n";
      }
    } else if (cmd == "VOLTAGE_DUTY_CAP") {
      std::cout << HandleVoltageDutyCap(iss) << "\n";
    } else {
      std::cout << "PARSE_ERROR\n";
    }
  }
  return 0;
}
"""


def to_hex(data: bytes) -> str:
    return "-" if not data else data.hex()


def pack_frame_raw(
    magic: int = FRAME_MAGIC,
    version: int = PROTOCOL_VERSION,
    header_size: int = FRAME_HEADER_SIZE_BYTES,
    frame_type: int = 20,
    flags: int = 0,
    sequence: int = 0,
    monotonic_time_us: int = 0,
    payload_size: int | None = None,
    reserved: int = 0,
    payload: bytes = b"",
) -> bytes:
    declared_len = len(payload) if payload_size is None else payload_size
    header = struct.pack(
        "<QHHHHQQII",
        magic,
        version,
        header_size,
        frame_type,
        flags,
        sequence,
        monotonic_time_us,
        declared_len,
        reserved,
    )
    return header + payload


def pack_health_raw(fields: tuple[int, ...]) -> bytes:
    return struct.pack("<QQQIIIIIIIII", *fields)


def build_test_vectors() -> list[tuple[str, str]]:
    """Returns `(label, command_line)` pairs covering boundary & random cases."""
    vectors: list[tuple[str, str]] = []
    rng = random.Random(PRNG_SEED)

    def add(label: str, cmd: str) -> None:
        vectors.append((label, cmd))

    # 1. Frame decode boundary lengths (0..1500)
    for size in (
        0,
        1,
        2,
        7,
        8,
        38,
        39,
        40,
        41,
        59,
        60,
        61,
        100,
        1432,
        1433,
        1471,
        1472,
        1473,
        1500,
    ):
        raw = bytes((i * 31 + 7) & 0xFF for i in range(size))
        add(f"frame_raw_len_{size}", f"DECODE_FRAME {to_hex(raw)}")
        if size >= FRAME_HEADER_SIZE_BYTES:
            payload_len = size - FRAME_HEADER_SIZE_BYTES
            if payload_len <= MAX_PAYLOAD_SIZE_BYTES:
                valid = pack_frame_raw(
                    frame_type=20,
                    sequence=size,
                    monotonic_time_us=size * 1000,
                    payload=raw[FRAME_HEADER_SIZE_BYTES:],
                )
                add(f"frame_valid_total_len_{size}", f"DECODE_FRAME {to_hex(valid)}")

    # 2. Magic bit-flips (every byte + all-0 + all-FF + big-endian reversed)
    for bit in (0, 1, 7, 8, 15, 16, 24, 31, 32, 40, 48, 55, 56, 63):
        bad_magic = FRAME_MAGIC ^ (1 << bit)
        add(
            f"frame_magic_flip_bit_{bit}",
            f"DECODE_FRAME {to_hex(pack_frame_raw(magic=bad_magic))}",
        )
    for label, bad_magic in (
        ("zero", 0),
        ("all_ff", (1 << 64) - 1),
        ("byte_swapped", int.from_bytes(FRAME_MAGIC.to_bytes(8, "little"), "big")),
    ):
        add(
            f"frame_magic_{label}",
            f"DECODE_FRAME {to_hex(pack_frame_raw(magic=bad_magic))}",
        )

    # 3. Protocol versions (0, 1, 14, 15, 16, 255, 256, 32768, 65535)
    for version in (0, 1, 14, 15, 16, 255, 256, 32768, 65535):
        add(
            f"frame_version_{version}",
            f"DECODE_FRAME {to_hex(pack_frame_raw(version=version))}",
        )

    # 4. Bad header sizes
    for hdr_size in (0, 1, 39, 40, 41, 60, 1024, 65535):
        add(
            f"frame_header_size_{hdr_size}",
            f"DECODE_FRAME {to_hex(pack_frame_raw(header_size=hdr_size))}",
        )

    # 5. Oversized declared payload_size
    for declared in (1432, 1433, 1472, 1473, 65535, 0x7FFFFFFF, 0xFFFFFFFF):
        payload = b"\xAB" * min(declared, MAX_PAYLOAD_SIZE_BYTES)
        add(
            f"frame_declared_payload_{declared}",
            f"DECODE_FRAME {to_hex(pack_frame_raw(payload_size=declared, payload=payload))}",
        )

    # 6. Truncated and trailing-byte frames
    for declared, actual in (
        (1, 0),
        (0, 1),
        (10, 9),
        (10, 11),
        (60, 59),
        (60, 61),
        (1432, 1431),
        (1432, 1433),
        (100, 0),
    ):
        payload = bytes(i & 0xFF for i in range(actual))
        add(
            f"frame_mismatch_{declared}_vs_{actual}",
            f"DECODE_FRAME {to_hex(pack_frame_raw(payload_size=declared, payload=payload))}",
        )

    # 7. Nonzero reserved & all FrameTypes & extreme u64 fields
    for reserved in (0, 1, 0xDEADBEEF, 0xFFFFFFFF):
        add(
            f"frame_reserved_{reserved:#x}",
            f"DECODE_FRAME {to_hex(pack_frame_raw(reserved=reserved, payload=b'ok'))}",
        )
    for ftype in (0, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 65535):
        add(
            f"frame_type_{ftype}",
            f"ENCODE_FRAME {ftype} 0 42 123456 {to_hex(b'abc')}",
        )
        add(
            f"frame_decode_type_{ftype}",
            f"DECODE_FRAME {to_hex(pack_frame_raw(frame_type=ftype, payload=b'abc'))}",
        )
    extreme_u64 = (
        0,
        1,
        0x0102030405060708,
        0x7FFFFFFFFFFFFFFF,
        0x8000000000000000,
        0xFFFFFFFFFFFFFFFF,
    )
    for idx, val in enumerate(extreme_u64):
        payload = bytes((i + idx) & 0xFF for i in range(8))
        add(
            f"frame_encode_extreme_u64_{idx}",
            f"ENCODE_FRAME 20 65535 {val} {(val ^ 0xFFFFFFFFFFFFFFFF)} {to_hex(payload)}",
        )
        add(
            f"frame_decode_extreme_u64_{idx}",
            f"DECODE_FRAME {to_hex(pack_frame_raw(flags=0xFFFF, sequence=val, monotonic_time_us=val ^ 0xFFFFFFFFFFFFFFFF, payload=payload))}",
        )

    # 8. ENCODE_FRAME boundary payload lengths including over-MTU rejections
    for plen in (0, 1, 7, 39, 40, 59, 60, 61, 255, 1431, 1432, 1433, 1472):
        payload = bytes((i * 13 + 3) & 0xFF for i in range(plen))
        add(f"frame_encode_len_{plen}", f"ENCODE_FRAME 28 0 99 500000 {to_hex(payload)}")

    # 9. GatewayHealth boundary lengths
    for size in (0, 1, 39, 40, 59, 60, 61, 100):
        raw = bytes(size)
        add(f"health_zero_len_{size}", f"DECODE_HEALTH {to_hex(raw)}")

    # 10. GatewayHealth flag bit sweep (all 32 single bits + valid & invalid combos)
    base_fields = (
        0x0102030405060708,
        0x1112131415161718,
        0x2122232425262728,
        1,
        2,
        3,
        4,
        5,
        0xA5A5A5A5,
        0x5A5A5A5A,
        0xFFFFFFFF,
    )
    flag_cases = [0, 1, 3, 0xFFFFFFFE, 0xFFFFFFFF] + [1 << b for b in range(1, 32)]
    for flags in flag_cases:
        fields = base_fields + (flags,)
        args = " ".join(str(x) for x in fields)
        add(f"health_encode_flags_{flags:#x}", f"ENCODE_HEALTH {args}")
        add(
            f"health_decode_flags_{flags:#x}",
            f"DECODE_HEALTH {to_hex(pack_health_raw(fields))}",
        )

    # 11. GatewayHealth extreme field values + end-to-end framed GatewayHealth
    extreme_health_cases = (
        (0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0),
        (
            0xFFFFFFFFFFFFFFFF,
            0xFFFFFFFFFFFFFFFF,
            0xFFFFFFFFFFFFFFFF,
            0xFFFFFFFF,
            0xFFFFFFFF,
            0xFFFFFFFF,
            0xFFFFFFFF,
            0xFFFFFFFF,
            0xFFFFFFFF,
            0xFFFFFFFF,
            0xFFFFFFFF,
            1,
        ),
        (
            0x8000000000000000,
            0x7FFFFFFFFFFFFFFF,
            100000,
            10,
            4999,
            2,
            1,
            3,
            0x80000001,
            0x40000002,
            0x00000004,
            1,
        ),
    )
    for idx, fields in enumerate(extreme_health_cases):
        raw_health = pack_health_raw(fields)
        add(
            f"health_extreme_encode_{idx}",
            f"ENCODE_HEALTH {' '.join(str(x) for x in fields)}",
        )
        add(f"health_extreme_decode_{idx}", f"DECODE_HEALTH {to_hex(raw_health)}")
        add(
            f"health_framed_encode_{idx}",
            f"ENCODE_FRAME 28 0 {idx + 1} {fields[2]} {to_hex(raw_health)}",
        )
        add(
            f"health_framed_decode_{idx}",
            f"DECODE_FRAME {to_hex(pack_frame_raw(frame_type=28, sequence=idx + 1, monotonic_time_us=fields[2], payload=raw_health))}",
        )

    # 12. Seeded pseudo-random vectors (120 mixed valid & adversarial cases)
    for i in range(40):
        plen = rng.choice([0, 1, 2, 16, 60, rng.randint(0, MAX_PAYLOAD_SIZE_BYTES)])
        payload = rng.randbytes(plen)
        ft = rng.randint(0, 0xFFFF)
        fl = rng.randint(0, 0xFFFF)
        seq = rng.getrandbits(64)
        ts = rng.getrandbits(64)
        add(
            f"rand_frame_encode_{i}",
            f"ENCODE_FRAME {ft} {fl} {seq} {ts} {to_hex(payload)}",
        )
        raw = bytearray(
            pack_frame_raw(
                frame_type=ft,
                flags=fl,
                sequence=seq,
                monotonic_time_us=ts,
                reserved=rng.getrandbits(32),
                payload=payload,
            )
        )
        add(f"rand_frame_decode_valid_{i}", f"DECODE_FRAME {to_hex(bytes(raw))}")
        # Mutate a random byte in the header or truncate/extend
        mode = i % 3
        if mode == 0:
            pos = rng.randint(0, FRAME_HEADER_SIZE_BYTES - 1)
            raw[pos] ^= rng.randint(1, 255)
        elif mode == 1 and len(raw) > 0:
            del raw[rng.randint(0, len(raw) - 1) :]
        else:
            raw.extend(rng.randbytes(rng.randint(1, 16)))
        add(f"rand_frame_decode_mut_{i}", f"DECODE_FRAME {to_hex(bytes(raw))}")

    for i in range(40):
        flags = rng.choice([0, 1, rng.getrandbits(32)])
        fields = (
            rng.getrandbits(64),
            rng.getrandbits(64),
            rng.getrandbits(64),
            rng.getrandbits(32),
            rng.getrandbits(32),
            rng.getrandbits(32),
            rng.getrandbits(32),
            rng.getrandbits(32),
            rng.getrandbits(32),
            rng.getrandbits(32),
            rng.getrandbits(32),
            flags,
        )
        add(
            f"rand_health_encode_{i}",
            f"ENCODE_HEALTH {' '.join(str(x) for x in fields)}",
        )
        add(
            f"rand_health_decode_{i}",
            f"DECODE_HEALTH {to_hex(pack_health_raw(fields))}",
        )

    # 13. VoltageDutyCap boundary, non-finite, invalid-battery, and seeded random vectors
    voltage_boundary_cases = [
        # Non-finite maxVoltage (tested with NaN, +Inf, -Inf on C++ side)
        (0, 6000, 1, 1, 12000),
        (0, 0, 0, 1, 0),
        (0, 6000, 1, 0, 12000),
        # Non-finite battery
        (1, 6000, 1, 0, 12000),
        (1, 6000, 0, 0, 12000),
        # Invalid battery flag
        (1, 6000, 0, 1, 12000),
        (1, 12000, 0, 1, 12000),
        # Battery <= kMinValidBatteryMv (1000 mV)
        (1, 6000, 1, 1, -5000),
        (1, 6000, 1, 1, 0),
        (1, 6000, 1, 1, 999),
        (1, 6000, 1, 1, 1000),
        # Just above 1.0 V (1001 mV)
        (1, 0, 1, 1, 1001),
        (1, 500, 1, 1, 1001),
        (1, 1001, 1, 1, 1001),
        (1, 6000, 1, 1, 1001),
        # Negative, zero, fractional, equal, and > battery max_voltage
        (1, -2000, 1, 1, 12000),
        (1, 0, 1, 1, 12000),
        (1, 1400, 1, 1, 7000),
        (1, 3000, 1, 1, 7000),
        (1, 6000, 1, 1, 12000),
        (1, 12000, 1, 1, 12000),
        (1, 16000, 1, 1, 12000),
    ]
    for idx, (max_fin, max_mv, bat_valid, bat_fin, bat_mv) in enumerate(
        voltage_boundary_cases
    ):
        add(
            f"voltage_duty_cap_boundary_{idx}",
            f"VOLTAGE_DUTY_CAP {max_fin} {max_mv} {bat_valid} {bat_fin} {bat_mv}",
        )
    for i in range(60):
        max_fin = 0 if i % 15 == 0 else 1
        bat_valid = 0 if i % 11 == 0 else 1
        bat_fin = 0 if i % 13 == 0 else 1
        max_mv = rng.randint(-3000, 18000)
        bat_mv = rng.choice([0, 999, 1000, 1001, rng.randint(500, 16000)])
        add(
            f"rand_voltage_duty_cap_{i}",
            f"VOLTAGE_DUTY_CAP {max_fin} {max_mv} {bat_valid} {bat_fin} {bat_mv}",
        )

    return vectors


def ensure_lean_oracle(proofs_dir: Path) -> Path:
    oracle_bin = proofs_dir / ".lake" / "build" / "bin" / "diff_oracle"
    if oracle_bin.is_file():
        return oracle_bin

    env = os.environ.copy()
    elan_bin = Path.home() / ".elan" / "bin"
    if elan_bin.is_dir():
        env["PATH"] = f"{elan_bin}{os.pathsep}{env.get('PATH', '')}"

    subprocess.run(
        ["lake", "build", "diff_oracle"],
        cwd=proofs_dir,
        env=env,
        check=True,
    )
    if not oracle_bin.is_file():
        raise RuntimeError(f"Lean oracle binary not found at {oracle_bin}")
    return oracle_bin


def compile_cpp_oracle(repo_root: Path, tmp_dir: Path) -> Path:
    harness_cc = tmp_dir / "diff_harness.cc"
    harness_cc.write_text(CPP_HARNESS_SOURCE, encoding="utf-8")
    cpp_bin = tmp_dir / "cpp_oracle"
    cmd = [
        "g++",
        "-std=c++20",
        "-O2",
        "-Wall",
        "-Wextra",
        f"-I{repo_root}",
        str(harness_cc),
        str(repo_root / "talOS" / "protocol" / "frame.cc"),
        str(repo_root / "talOS" / "hardware" / "gateway_health.cc"),
        "-o",
        str(cpp_bin),
    ]
    subprocess.run(cmd, check=True)
    return cpp_bin


def run_oracle(binary: Path, stdin_payload: str) -> list[str]:
    proc = subprocess.run(
        [str(binary)],
        input=stdin_payload,
        text=True,
        capture_output=True,
        check=True,
    )
    return proc.stdout.splitlines()


def main() -> int:
    proofs_dir = Path(__file__).resolve().parent
    repo_root = proofs_dir.parent

    lean_bin = ensure_lean_oracle(proofs_dir)
    vectors = build_test_vectors()
    stdin_payload = "\n".join(cmd for _, cmd in vectors) + "\n"

    with tempfile.TemporaryDirectory(prefix="talos_diff_check_") as tmp:
        cpp_bin = compile_cpp_oracle(repo_root, Path(tmp))
        cpp_out = run_oracle(cpp_bin, stdin_payload)
        lean_out = run_oracle(lean_bin, stdin_payload)

    if len(cpp_out) != len(vectors) or len(lean_out) != len(vectors):
        print(
            f"FAIL: output line count mismatch: vectors={len(vectors)}, "
            f"cpp={len(cpp_out)}, lean={len(lean_out)}",
            file=sys.stderr,
        )
        return 1

    mismatches = 0
    for idx, ((label, cmd), c_line, l_line) in enumerate(
        zip(vectors, cpp_out, lean_out)
    ):
        if c_line == "PARSE_ERROR" or l_line == "PARSE_ERROR":
            print(
                f"FAIL [{idx}] {label}: PARSE_ERROR (cpp={c_line!r}, lean={l_line!r}) "
                f"cmd={cmd[:120]!r}",
                file=sys.stderr,
            )
            mismatches += 1
        elif c_line != l_line:
            print(
                f"MISMATCH [{idx}] {label}:\n"
                f"  cmd : {cmd[:120]}\n"
                f"  cpp : {c_line}\n"
                f"  lean: {l_line}",
                file=sys.stderr,
            )
            mismatches += 1
            if mismatches >= 10:
                break

    if mismatches:
        print(f"FAIL: {mismatches} differential mismatch(es) detected.", file=sys.stderr)
        return 1

    ok_count = sum(1 for line in cpp_out if line.startswith("OK"))
    err_count = len(cpp_out) - ok_count
    print(
        f"diff_check: PASS ({len(vectors)} vectors: {ok_count} OK, {err_count} ERR; "
        f"100% bit-for-bit match between C++20 and Lean 4 diff_oracle)"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
