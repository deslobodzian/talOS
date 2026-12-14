/-
Formal wire-codec specification and proofs for `talOS/hardware/gateway_health.{h,cc}`.

Requirement traceability:
- `REQ-OPS-51`: Wire format and known-flag enforcement (`kGatewayHealthKnownFlags = 1`)
  so unknown flag bits fail closed until `kProtocolVersion` is bumped.
- `REQ-SAFE-07`: Fail-closed decode rejecting any wrong-length or unknown-flag payload.
- `REQ-OPS-20`: Low-rate (10 Hz) gateway and RoboRIO loop health telemetry carried in
  `FrameType::kGatewayHealth` (60 B payload, 100 B framed), decoupled from the 200 Hz
  State frame to preserve Ethernet/UDP MTU headroom.

This module is a Flight-tier Lean 4 model of `talOS/hardware/gateway_health.cc` using
the shared little-endian helpers from `TalosProofs.ProtocolFrame`.
-/

import TalosProofs.ProtocolFrame

namespace TalosProofs.GatewayHealth

open TalosProofs.ProtocolFrame

/-- Emission period for `FrameType::kGatewayHealth` in microseconds (10 Hz). -/
def kGatewayHealthPeriodUs : UInt64 := 100000

/-- Flag bit 0: diagnostic-only telemetry fields were zeroed due to stale signals. -/
def kGatewayHealthDiagnosticZeroed : UInt32 := 1

/-- Bitmask of all known `GatewayHealth::flags` bits (`talOS/hardware/gateway_health.h`). -/
def kGatewayHealthKnownFlags : UInt32 := kGatewayHealthDiagnosticZeroed

/-- Canonical little-endian wire size: 3 × u64 (24 B) + 9 × u32 (36 B) = 60 B. -/
def kGatewayHealthSize : Nat := 3 * 8 + 9 * 4

/-- Low-rate gateway and RoboRIO health telemetry mirroring `talos::hardware::GatewayHealth`. -/
structure GatewayHealth where
  bootId : UInt64 := 0
  configId : UInt64 := 0
  sampleTimeUs : UInt64 := 0
  loopOverrunCount : UInt32 := 0
  maxTickUs : UInt32 := 0
  watchdogStallCount : UInt32 := 0
  neutralSendFailureCount : UInt32 := 0
  restoreAttemptCount : UInt32 := 0
  sensorFaultMask : UInt32 := 0
  encoderFaultMask : UInt32 := 0
  motorUnlicensedMask : UInt32 := 0
  flags : UInt32 := 0
  deriving DecidableEq, Repr, BEq

/-- True iff `flags` has no bits set outside `kGatewayHealthKnownFlags`. -/
@[inline] def flagsValid (flags : UInt32) : Bool :=
  (flags &&& ~~~kGatewayHealthKnownFlags) == 0

/-- Pack all 12 fields of `GatewayHealth` into the canonical 60-byte LE array. -/
def encodeGatewayHealthArray (h : GatewayHealth) : Array UInt8 :=
  #[
    -- offset 0..7: boot_id (u64 LE)
    u64Byte0 h.bootId, u64Byte1 h.bootId, u64Byte2 h.bootId, u64Byte3 h.bootId,
    u64Byte4 h.bootId, u64Byte5 h.bootId, u64Byte6 h.bootId, u64Byte7 h.bootId,
    -- offset 8..15: config_id (u64 LE)
    u64Byte0 h.configId, u64Byte1 h.configId, u64Byte2 h.configId, u64Byte3 h.configId,
    u64Byte4 h.configId, u64Byte5 h.configId, u64Byte6 h.configId, u64Byte7 h.configId,
    -- offset 16..23: sample_time_us (u64 LE)
    u64Byte0 h.sampleTimeUs, u64Byte1 h.sampleTimeUs,
    u64Byte2 h.sampleTimeUs, u64Byte3 h.sampleTimeUs,
    u64Byte4 h.sampleTimeUs, u64Byte5 h.sampleTimeUs,
    u64Byte6 h.sampleTimeUs, u64Byte7 h.sampleTimeUs,
    -- offset 24..27: loop_overrun_count (u32 LE)
    u32Byte0 h.loopOverrunCount, u32Byte1 h.loopOverrunCount,
    u32Byte2 h.loopOverrunCount, u32Byte3 h.loopOverrunCount,
    -- offset 28..31: max_tick_us (u32 LE)
    u32Byte0 h.maxTickUs, u32Byte1 h.maxTickUs,
    u32Byte2 h.maxTickUs, u32Byte3 h.maxTickUs,
    -- offset 32..35: watchdog_stall_count (u32 LE)
    u32Byte0 h.watchdogStallCount, u32Byte1 h.watchdogStallCount,
    u32Byte2 h.watchdogStallCount, u32Byte3 h.watchdogStallCount,
    -- offset 36..39: neutral_send_failure_count (u32 LE)
    u32Byte0 h.neutralSendFailureCount, u32Byte1 h.neutralSendFailureCount,
    u32Byte2 h.neutralSendFailureCount, u32Byte3 h.neutralSendFailureCount,
    -- offset 40..43: restore_attempt_count (u32 LE)
    u32Byte0 h.restoreAttemptCount, u32Byte1 h.restoreAttemptCount,
    u32Byte2 h.restoreAttemptCount, u32Byte3 h.restoreAttemptCount,
    -- offset 44..47: sensor_fault_mask (u32 LE)
    u32Byte0 h.sensorFaultMask, u32Byte1 h.sensorFaultMask,
    u32Byte2 h.sensorFaultMask, u32Byte3 h.sensorFaultMask,
    -- offset 48..51: encoder_fault_mask (u32 LE)
    u32Byte0 h.encoderFaultMask, u32Byte1 h.encoderFaultMask,
    u32Byte2 h.encoderFaultMask, u32Byte3 h.encoderFaultMask,
    -- offset 52..55: motor_unlicensed_mask (u32 LE)
    u32Byte0 h.motorUnlicensedMask, u32Byte1 h.motorUnlicensedMask,
    u32Byte2 h.motorUnlicensedMask, u32Byte3 h.motorUnlicensedMask,
    -- offset 56..59: flags (u32 LE)
    u32Byte0 h.flags, u32Byte1 h.flags,
    u32Byte2 h.flags, u32Byte3 h.flags
  ]

theorem encodeGatewayHealthArray_size (h : GatewayHealth) :
    (encodeGatewayHealthArray h).size = kGatewayHealthSize := by
  rfl

/-- Encode `GatewayHealth` mirroring `talos::hardware::Encode`.
    Returns `none` if any unknown flag bit is set. -/
def encodeGatewayHealth (h : GatewayHealth) : Option ByteArray :=
  if (h.flags &&& ~~~kGatewayHealthKnownFlags) != 0 then
    none
  else
    some (ByteArray.mk (encodeGatewayHealthArray h))

/-- Unpack all 12 fields from a 60-byte little-endian buffer. -/
def readGatewayHealth (bytes : ByteArray) : GatewayHealth :=
  { bootId := readU64LEAt bytes 0
    configId := readU64LEAt bytes 8
    sampleTimeUs := readU64LEAt bytes 16
    loopOverrunCount := readU32LEAt bytes 24
    maxTickUs := readU32LEAt bytes 28
    watchdogStallCount := readU32LEAt bytes 32
    neutralSendFailureCount := readU32LEAt bytes 36
    restoreAttemptCount := readU32LEAt bytes 40
    sensorFaultMask := readU32LEAt bytes 44
    encoderFaultMask := readU32LEAt bytes 48
    motorUnlicensedMask := readU32LEAt bytes 52
    flags := readU32LEAt bytes 56 }

/-- Decode `GatewayHealth` mirroring `talos::hardware::Decode`.
    Rejects any payload whose length is not 60 bytes or whose flags carry
    bits outside `kGatewayHealthKnownFlags`. -/
def decodeGatewayHealth (bytes : ByteArray) : Option GatewayHealth :=
  if bytes.size != kGatewayHealthSize then
    none
  else
    let decoded := readGatewayHealth bytes
    if (decoded.flags &&& ~~~kGatewayHealthKnownFlags) != 0 then
      none
    else
      some decoded

-- ============================================================================
-- Machine-checked GatewayHealth theorems (REQ-OPS-51, REQ-SAFE-07, REQ-OPS-20)
-- ============================================================================

/-- Decoupled `GatewayHealth` (60 B) + protocol header (40 B) = 100 B, fitting
    comfortably inside the 1472 B unfragmented UDP Ethernet MTU. -/
theorem gateway_health_fits_in_frame :
    kFrameHeaderSize + kGatewayHealthSize ≤ kMaxFrameSize ∧
    kGatewayHealthSize ≤ kMaxPayloadSize := by
  decide

/-- Encoding rejects any `GatewayHealth` with unknown flag bits. -/
theorem encode_rejects_unknown_flags (h : GatewayHealth)
    (hbad : (h.flags &&& ~~~kGatewayHealthKnownFlags) ≠ 0) :
    encodeGatewayHealth h = none := by
  simp [encodeGatewayHealth, hbad]

/-- Exact round-trip: every `GatewayHealth` with valid flags encodes to 60 bytes
    and decodes back to the exact original structure. -/
theorem decode_encode_roundtrip (h : GatewayHealth)
    (hflags : (h.flags &&& ~~~kGatewayHealthKnownFlags) = 0) :
    ∃ encoded,
      encodeGatewayHealth h = some encoded ∧
      encoded.size = kGatewayHealthSize ∧
      decodeGatewayHealth encoded = some h := by
  let arr := encodeGatewayHealthArray h
  let encoded := ByteArray.mk arr
  have harr_size : arr.size = kGatewayHealthSize := rfl
  have henc_size : encoded.size = kGatewayHealthSize := rfl
  refine ⟨encoded, by simp [encodeGatewayHealth, hflags, encoded, arr], henc_size, ?_⟩
  have hget : ∀ (i : Nat) (hi : i < kGatewayHealthSize),
      byteAt encoded i = arr[i]'(harr_size ▸ hi) := by
    intro i hi
    unfold byteAt
    exact getElem!_pos arr i (harr_size ▸ hi)
  have hread : readGatewayHealth encoded = h := by
    unfold readGatewayHealth readU64LEAt readU32LEAt
    simp only [
      hget 0 (by decide), hget 1 (by decide), hget 2 (by decide), hget 3 (by decide),
      hget 4 (by decide), hget 5 (by decide), hget 6 (by decide), hget 7 (by decide),
      hget 8 (by decide), hget 9 (by decide), hget 10 (by decide), hget 11 (by decide),
      hget 12 (by decide), hget 13 (by decide), hget 14 (by decide), hget 15 (by decide),
      hget 16 (by decide), hget 17 (by decide), hget 18 (by decide), hget 19 (by decide),
      hget 20 (by decide), hget 21 (by decide), hget 22 (by decide), hget 23 (by decide),
      hget 24 (by decide), hget 25 (by decide), hget 26 (by decide), hget 27 (by decide),
      hget 28 (by decide), hget 29 (by decide), hget 30 (by decide), hget 31 (by decide),
      hget 32 (by decide), hget 33 (by decide), hget 34 (by decide), hget 35 (by decide),
      hget 36 (by decide), hget 37 (by decide), hget 38 (by decide), hget 39 (by decide),
      hget 40 (by decide), hget 41 (by decide), hget 42 (by decide), hget 43 (by decide),
      hget 44 (by decide), hget 45 (by decide), hget 46 (by decide), hget 47 (by decide),
      hget 48 (by decide), hget 49 (by decide), hget 50 (by decide), hget 51 (by decide),
      hget 52 (by decide), hget 53 (by decide), hget 54 (by decide), hget 55 (by decide),
      hget 56 (by decide), hget 57 (by decide), hget 58 (by decide), hget 59 (by decide)]
    simp only [arr, encodeGatewayHealthArray, List.getElem_toArray, List.getElem_cons_zero,
      List.getElem_cons_succ, readU64LE_roundtrip, readU32LE_roundtrip]
  simp [decodeGatewayHealth, henc_size, hread, hflags]

/-- Fail-closed: any payload whose size is not 60 bytes is rejected with `none`. -/
theorem decode_rejects_wrong_size (bytes : ByteArray)
    (hsize : bytes.size ≠ kGatewayHealthSize) :
    decodeGatewayHealth bytes = none := by
  simp [decodeGatewayHealth, hsize]

/-- Fail-closed (`REQ-OPS-51`): any 60-byte payload whose flags carry unknown bits
    (any bit outside `kGatewayHealthKnownFlags`) is rejected with `none`. -/
theorem decode_rejects_unknown_flags (bytes : ByteArray)
    (hbad : (readU32LEAt bytes 56 &&& ~~~kGatewayHealthKnownFlags) ≠ 0) :
    decodeGatewayHealth bytes = none := by
  unfold decodeGatewayHealth
  by_cases hsize : bytes.size != kGatewayHealthSize
  · simp [hsize]
  · simp [hsize, readGatewayHealth, hbad]

end TalosProofs.GatewayHealth
