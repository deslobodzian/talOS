/-
Formal wire-codec specification and proofs for `talOS/protocol/frame.{h,cc}`.

Requirement traceability:
- `REQ-OPS-51`: Hardware protocol version (`kProtocolVersion = 16`) enforcement;
  frames carrying any other version are rejected fail-closed with the received
  version reported.
- `REQ-SAFE-07`: Fail-closed wire boundary so malformed, truncated, oversized,
  or wrong-magic/header-size datagrams are never accepted as valid frames.

This module is a Flight-tier Lean 4 model of `talOS/protocol/frame.cc` using
explicit little-endian shift packing and unpacking with zero external
dependencies (fully machine-checked in the Lean 4 kernel).
-/

namespace TalosProofs.ProtocolFrame

/-- Fixed wire header size in bytes (`talOS/protocol/frame.h: kFrameHeaderSize`). -/
def kFrameHeaderSize : Nat := 40

/-- Maximum payload size in bytes (`talOS/protocol/frame.h: kMaxPayloadSize`). -/
def kMaxPayloadSize : Nat := 1432

/-- Maximum unfragmented UDP frame size (`1500 - 20 IPv4 - 8 UDP = 1472`). -/
def kMaxFrameSize : Nat := kFrameHeaderSize + kMaxPayloadSize

/-- Current wire protocol version (`talOS/protocol/types.h: kProtocolVersion`). -/
def kProtocolVersion : UInt16 := 16

/-- Little-endian `"TALOSRIO"` magic word (`talOS/protocol/types.h: kFrameMagic`). -/
def kFrameMagic : UInt64 := 0x4F4952534F4C4154

/-- Known `FrameType` wire discriminants (`talOS/protocol/types.h`). -/
def kFrameTypeHardwareState : UInt16 := 20
def kFrameTypeHardwareCommand : UInt16 := 21
def kFrameTypeHardwareConfig : UInt16 := 22
def kFrameTypeHardwareConfigAck : UInt16 := 23
def kFrameTypeDriverStation : UInt16 := 24
def kFrameTypeClockProbe : UInt16 := 25
def kFrameTypeHardwareTuning : UInt16 := 26
def kFrameTypeHardwareTuningAck : UInt16 := 27
def kFrameTypeGatewayHealth : UInt16 := 28

/-- Wire decode status mirroring `talos::protocol::DecodeStatus`. -/
inductive DecodeStatus where
  | ok
  | tooSmall
  | badMagic
  | unsupportedVersion
  | badHeaderSize
  | payloadTooLarge
  | truncated
  deriving DecidableEq, Repr, BEq

/-- Wire frame header mirroring `talos::protocol::FrameHeader`. -/
structure FrameHeader where
  magic : UInt64 := kFrameMagic
  version : UInt16 := kProtocolVersion
  headerSize : UInt16 := kFrameHeaderSize.toUInt16
  frameType : UInt16 := 0
  flags : UInt16 := 0
  sequence : UInt64 := 0
  monotonicTimeUs : UInt64 := 0
  payloadSize : UInt32 := 0
  reserved : UInt32 := 0
  deriving DecidableEq, Repr, BEq

/-- Decoded frame mirroring `talos::protocol::DecodedFrame`. -/
structure DecodedFrame where
  header : FrameHeader
  payload : ByteArray
  deriving DecidableEq, BEq

/-- Result of `decodeFrame`, preserving `receivedVersion` on version mismatch
    just as `talos::protocol::DecodeFrame` sets `out->header.version`. -/
inductive DecodeResult where
  | ok (frame : DecodedFrame)
  | tooSmall
  | badMagic
  | unsupportedVersion (receivedVersion : UInt16)
  | badHeaderSize
  | payloadTooLarge
  | truncated
  deriving DecidableEq, BEq

def DecodeResult.status : DecodeResult → DecodeStatus
  | .ok _ => .ok
  | .tooSmall => .tooSmall
  | .badMagic => .badMagic
  | .unsupportedVersion _ => .unsupportedVersion
  | .badHeaderSize => .badHeaderSize
  | .payloadTooLarge => .payloadTooLarge
  | .truncated => .truncated

def decodeStatusName : DecodeStatus → String
  | .ok => "Ok"
  | .tooSmall => "TooSmall"
  | .badMagic => "BadMagic"
  | .unsupportedVersion => "UnsupportedVersion"
  | .badHeaderSize => "BadHeaderSize"
  | .payloadTooLarge => "PayloadTooLarge"
  | .truncated => "Truncated"

-- ============================================================================
-- Little-endian integer byte packing & unpacking (shared with GatewayHealth)
-- ============================================================================

@[inline] def u16Byte0 (v : UInt16) : UInt8 := v.toUInt8
@[inline] def u16Byte1 (v : UInt16) : UInt8 := (v >>> 8).toUInt8

@[inline] def readU16LE (b0 b1 : UInt8) : UInt16 :=
  b0.toUInt16 ||| (b1.toUInt16 <<< 8)

@[inline] def u32Byte0 (v : UInt32) : UInt8 := v.toUInt8
@[inline] def u32Byte1 (v : UInt32) : UInt8 := (v >>> 8).toUInt8
@[inline] def u32Byte2 (v : UInt32) : UInt8 := (v >>> 16).toUInt8
@[inline] def u32Byte3 (v : UInt32) : UInt8 := (v >>> 24).toUInt8

@[inline] def readU32LE (b0 b1 b2 b3 : UInt8) : UInt32 :=
  b0.toUInt32 |||
  (b1.toUInt32 <<< 8) |||
  (b2.toUInt32 <<< 16) |||
  (b3.toUInt32 <<< 24)

@[inline] def u64Byte0 (v : UInt64) : UInt8 := v.toUInt8
@[inline] def u64Byte1 (v : UInt64) : UInt8 := (v >>> 8).toUInt8
@[inline] def u64Byte2 (v : UInt64) : UInt8 := (v >>> 16).toUInt8
@[inline] def u64Byte3 (v : UInt64) : UInt8 := (v >>> 24).toUInt8
@[inline] def u64Byte4 (v : UInt64) : UInt8 := (v >>> 32).toUInt8
@[inline] def u64Byte5 (v : UInt64) : UInt8 := (v >>> 40).toUInt8
@[inline] def u64Byte6 (v : UInt64) : UInt8 := (v >>> 48).toUInt8
@[inline] def u64Byte7 (v : UInt64) : UInt8 := (v >>> 56).toUInt8

@[inline] def readU64LE (b0 b1 b2 b3 b4 b5 b6 b7 : UInt8) : UInt64 :=
  b0.toUInt64 |||
  (b1.toUInt64 <<< 8) |||
  (b2.toUInt64 <<< 16) |||
  (b3.toUInt64 <<< 24) |||
  (b4.toUInt64 <<< 32) |||
  (b5.toUInt64 <<< 40) |||
  (b6.toUInt64 <<< 48) |||
  (b7.toUInt64 <<< 56)

private theorem bitvec_mod256_getElem {w : Nat} (x : BitVec w) (i : Nat) (hi : i < w)
    (hw : 8 < w) :
    (x % BitVec.ofNat w 256)[i] = (decide (i < 8) && x[i]) := by
  have h1 : (x % BitVec.ofNat w 256)[i] = (x % BitVec.ofNat w 256).toNat.testBit i := rfl
  have h2 : x[i] = x.toNat.testBit i := rfl
  rw [h1, h2, BitVec.toNat_umod, BitVec.toNat_ofNat]
  have hlt : 256 < 2 ^ w := by
    have hpow : 2 ^ 9 ≤ 2 ^ w := Nat.pow_le_pow_right (by omega) (by omega)
    omega
  rw [Nat.mod_eq_of_lt hlt]
  have h256 : (256 : Nat) = 2 ^ 8 := by decide
  rw [h256, Nat.testBit_mod_two_pow]

theorem readU16LE_roundtrip (v : UInt16) :
    readU16LE (u16Byte0 v) (u16Byte1 v) = v := by
  apply UInt16.eq_of_toBitVec_eq
  apply BitVec.eq_of_getLsbD_eq
  intro i hi
  simp only [readU16LE, u16Byte0, u16Byte1]
  by_cases h8 : i < 8
  · simp [hi, h8, bitvec_mod256_getElem]
  · have h1 : i - 8 < 8 := by omega
    have h2 : 8 + (i - 8) = i := by omega
    simp [hi, h8, bitvec_mod256_getElem, h1, h2]

theorem readU32LE_roundtrip (v : UInt32) :
    readU32LE (u32Byte0 v) (u32Byte1 v) (u32Byte2 v) (u32Byte3 v) = v := by
  apply UInt32.eq_of_toBitVec_eq
  apply BitVec.eq_of_getLsbD_eq
  intro i hi
  simp only [readU32LE, u32Byte0, u32Byte1, u32Byte2, u32Byte3]
  by_cases h8 : i < 8
  · have h16 : i < 16 := by omega
    have h24 : i < 24 := by omega
    simp [hi, h8, h16, h24, bitvec_mod256_getElem]
  · by_cases h16 : i < 16
    · have h24 : i < 24 := by omega
      have ha : 8 + (i - 8) = i := by omega
      have hb : i - 8 < 8 := by omega
      simp [hi, h8, h16, h24, bitvec_mod256_getElem, ha, hb]
    · by_cases h24 : i < 24
      · have ha : 16 + (i - 16) = i := by omega
        have hb : i - 16 < 8 := by omega
        have hc : ¬ (i - 8 < 8) := by omega
        simp [hi, h8, h16, h24, bitvec_mod256_getElem, ha, hb, hc]
      · have ha : 24 + (i - 24) = i := by omega
        have hb : i - 24 < 8 := by omega
        have hc : ¬ (i - 8 < 8) := by omega
        have hd : ¬ (i - 16 < 8) := by omega
        simp [hi, h8, h16, h24, bitvec_mod256_getElem, ha, hb, hc, hd]

theorem readU64LE_roundtrip (v : UInt64) :
    readU64LE (u64Byte0 v) (u64Byte1 v) (u64Byte2 v) (u64Byte3 v)
              (u64Byte4 v) (u64Byte5 v) (u64Byte6 v) (u64Byte7 v) = v := by
  apply UInt64.eq_of_toBitVec_eq
  apply BitVec.eq_of_getLsbD_eq
  intro i hi
  simp only [readU64LE, u64Byte0, u64Byte1, u64Byte2, u64Byte3,
    u64Byte4, u64Byte5, u64Byte6, u64Byte7]
  by_cases h8 : i < 8
  · have h16 : i < 16 := by omega
    have h24 : i < 24 := by omega
    have h32 : i < 32 := by omega
    have h40 : i < 40 := by omega
    have h48 : i < 48 := by omega
    have h56 : i < 56 := by omega
    simp [hi, h8, h16, h24, h32, h40, h48, h56, bitvec_mod256_getElem]
  · by_cases h16 : i < 16
    · have h24 : i < 24 := by omega
      have h32 : i < 32 := by omega
      have h40 : i < 40 := by omega
      have h48 : i < 48 := by omega
      have h56 : i < 56 := by omega
      have ha : 8 + (i - 8) = i := by omega
      have hb : i - 8 < 8 := by omega
      simp [hi, h8, h16, h24, h32, h40, h48, h56, bitvec_mod256_getElem, ha, hb]
    · by_cases h24 : i < 24
      · have h32 : i < 32 := by omega
        have h40 : i < 40 := by omega
        have h48 : i < 48 := by omega
        have h56 : i < 56 := by omega
        have ha : 16 + (i - 16) = i := by omega
        have hb : i - 16 < 8 := by omega
        have hc : ¬ (i - 8 < 8) := by omega
        simp [hi, h8, h16, h24, h32, h40, h48, h56, bitvec_mod256_getElem, ha, hb, hc]
      · by_cases h32 : i < 32
        · have h40 : i < 40 := by omega
          have h48 : i < 48 := by omega
          have h56 : i < 56 := by omega
          have ha : 24 + (i - 24) = i := by omega
          have hb : i - 24 < 8 := by omega
          have hc : ¬ (i - 8 < 8) := by omega
          have hd : ¬ (i - 16 < 8) := by omega
          simp [hi, h8, h16, h24, h32, h40, h48, h56, bitvec_mod256_getElem, ha, hb, hc, hd]
        · by_cases h40 : i < 40
          · have h48 : i < 48 := by omega
            have h56 : i < 56 := by omega
            have ha : 32 + (i - 32) = i := by omega
            have hb : i - 32 < 8 := by omega
            have hc : ¬ (i - 8 < 8) := by omega
            have hd : ¬ (i - 16 < 8) := by omega
            have he : ¬ (i - 24 < 8) := by omega
            simp [hi, h8, h16, h24, h32, h40, h48, h56, bitvec_mod256_getElem, ha, hb, hc, hd, he]
          · by_cases h48 : i < 48
            · have h56 : i < 56 := by omega
              have ha : 40 + (i - 40) = i := by omega
              have hb : i - 40 < 8 := by omega
              have hc : ¬ (i - 8 < 8) := by omega
              have hd : ¬ (i - 16 < 8) := by omega
              have he : ¬ (i - 24 < 8) := by omega
              have hf : ¬ (i - 32 < 8) := by omega
              simp [hi, h8, h16, h24, h32, h40, h48, h56, bitvec_mod256_getElem, ha, hb, hc, hd, he, hf]
            · by_cases h56 : i < 56
              · have ha : 48 + (i - 48) = i := by omega
                have hb : i - 48 < 8 := by omega
                have hc : ¬ (i - 8 < 8) := by omega
                have hd : ¬ (i - 16 < 8) := by omega
                have he : ¬ (i - 24 < 8) := by omega
                have hf : ¬ (i - 32 < 8) := by omega
                have hg : ¬ (i - 40 < 8) := by omega
                simp [hi, h8, h16, h24, h32, h40, h48, h56, bitvec_mod256_getElem, ha, hb, hc, hd, he, hf, hg]
              · have ha : 56 + (i - 56) = i := by omega
                have hb : i - 56 < 8 := by omega
                have hc : ¬ (i - 8 < 8) := by omega
                have hd : ¬ (i - 16 < 8) := by omega
                have he : ¬ (i - 24 < 8) := by omega
                have hf : ¬ (i - 32 < 8) := by omega
                have hg : ¬ (i - 40 < 8) := by omega
                have hh : ¬ (i - 48 < 8) := by omega
                simp [hi, h8, h16, h24, h32, h40, h48, h56, bitvec_mod256_getElem, ha, hb, hc, hd, he, hf, hg, hh]

/-- Read a byte at index `i` from a `ByteArray` (0 if out of bounds). -/
@[inline] def byteAt (b : ByteArray) (i : Nat) : UInt8 :=
  b.data[i]!

@[inline] def readU16LEAt (b : ByteArray) (off : Nat) : UInt16 :=
  readU16LE (byteAt b off) (byteAt b (off + 1))

@[inline] def readU32LEAt (b : ByteArray) (off : Nat) : UInt32 :=
  readU32LE (byteAt b off) (byteAt b (off + 1)) (byteAt b (off + 2)) (byteAt b (off + 3))

@[inline] def readU64LEAt (b : ByteArray) (off : Nat) : UInt64 :=
  readU64LE (byteAt b off) (byteAt b (off + 1)) (byteAt b (off + 2)) (byteAt b (off + 3))
            (byteAt b (off + 4)) (byteAt b (off + 5)) (byteAt b (off + 6)) (byteAt b (off + 7))

-- ============================================================================
-- Frame header serialization & deserialization (`talOS/protocol/frame.cc`)
-- ============================================================================

/-- Pack the 40-byte canonical frame header matching `EncodeFrameInPlace`. -/
def encodeHeaderArray (frameType : UInt16) (flags : UInt16) (sequence : UInt64)
    (monotonicTimeUs : UInt64) (payloadSize : UInt32) : Array UInt8 :=
  #[
    -- offset 0..7: magic (u64 LE)
    u64Byte0 kFrameMagic, u64Byte1 kFrameMagic, u64Byte2 kFrameMagic, u64Byte3 kFrameMagic,
    u64Byte4 kFrameMagic, u64Byte5 kFrameMagic, u64Byte6 kFrameMagic, u64Byte7 kFrameMagic,
    -- offset 8..9: version (u16 LE)
    u16Byte0 kProtocolVersion, u16Byte1 kProtocolVersion,
    -- offset 10..11: header_size (u16 LE)
    u16Byte0 kFrameHeaderSize.toUInt16, u16Byte1 kFrameHeaderSize.toUInt16,
    -- offset 12..13: type (u16 LE)
    u16Byte0 frameType, u16Byte1 frameType,
    -- offset 14..15: flags (u16 LE)
    u16Byte0 flags, u16Byte1 flags,
    -- offset 16..23: sequence (u64 LE)
    u64Byte0 sequence, u64Byte1 sequence, u64Byte2 sequence, u64Byte3 sequence,
    u64Byte4 sequence, u64Byte5 sequence, u64Byte6 sequence, u64Byte7 sequence,
    -- offset 24..31: monotonic_time_us (u64 LE)
    u64Byte0 monotonicTimeUs, u64Byte1 monotonicTimeUs,
    u64Byte2 monotonicTimeUs, u64Byte3 monotonicTimeUs,
    u64Byte4 monotonicTimeUs, u64Byte5 monotonicTimeUs,
    u64Byte6 monotonicTimeUs, u64Byte7 monotonicTimeUs,
    -- offset 32..35: payload_size (u32 LE)
    u32Byte0 payloadSize, u32Byte1 payloadSize, u32Byte2 payloadSize, u32Byte3 payloadSize,
    -- offset 36..39: reserved = 0 (u32 LE)
    u32Byte0 0, u32Byte1 0, u32Byte2 0, u32Byte3 0
  ]

theorem encodeHeaderArray_size (frameType flags : UInt16)
    (sequence monotonicTimeUs : UInt64) (payloadSize : UInt32) :
    (encodeHeaderArray frameType flags sequence monotonicTimeUs payloadSize).size =
      kFrameHeaderSize := by
  rfl

/-- Encode a frame mirroring `talos::protocol::EncodeFrame`.
    Returns `none` when `payload.size > kMaxPayloadSize`. -/
def encodeFrame (frameType : UInt16) (flags : UInt16) (sequence : UInt64)
    (monotonicTimeUs : UInt64) (payload : ByteArray) : Option ByteArray :=
  if payload.size > kMaxPayloadSize then
    none
  else
    let hdr := encodeHeaderArray frameType flags sequence monotonicTimeUs payload.size.toUInt32
    some (ByteArray.mk (hdr ++ payload.data))

/-- Parse the 40-byte header fields at the front of `bytes`. -/
def readFrameHeader (bytes : ByteArray) : FrameHeader :=
  { magic := readU64LEAt bytes 0
    version := readU16LEAt bytes 8
    headerSize := readU16LEAt bytes 10
    frameType := readU16LEAt bytes 12
    flags := readU16LEAt bytes 14
    sequence := readU64LEAt bytes 16
    monotonicTimeUs := readU64LEAt bytes 24
    payloadSize := readU32LEAt bytes 32
    reserved := readU32LEAt bytes 36 }

/-- Decode a frame mirroring `talos::protocol::DecodeFrame` in exact check order. -/
def decodeFrame (bytes : ByteArray) : DecodeResult :=
  if bytes.size < kFrameHeaderSize then
    .tooSmall
  else
    let header := readFrameHeader bytes
    if header.magic != kFrameMagic then
      .badMagic
    else if header.version != kProtocolVersion then
      .unsupportedVersion header.version
    else if header.headerSize != kFrameHeaderSize.toUInt16 then
      .badHeaderSize
    else if header.payloadSize.toNat > kMaxPayloadSize then
      .payloadTooLarge
    else
      let frameSize := kFrameHeaderSize + header.payloadSize.toNat
      if bytes.size != frameSize then
        .truncated
      else
        .ok { header := header
              payload := ByteArray.mk (bytes.data.extract kFrameHeaderSize frameSize) }

-- ============================================================================
-- Helper lemmas for ByteArray append / indexing / extract
-- ============================================================================

theorem byteAt_append_left (hdr rest : Array UInt8) (i : Nat) (hi : i < hdr.size) :
    byteAt (ByteArray.mk (hdr ++ rest)) i = hdr[i]'hi := by
  unfold byteAt
  have hlt : i < (hdr ++ rest).size := by simp; omega
  rw [getElem!_pos (hdr ++ rest) i hlt, Array.getElem_append_left hi]

theorem extract_append_right (hdr rest : Array UInt8) :
    (hdr ++ rest).extract hdr.size (hdr.size + rest.size) = rest := by
  apply Array.ext
  · simp
  · intro i hi1 hi2
    rw [Array.getElem_extract]
    rw [Array.getElem_append_right (by omega)]
    simp

-- ============================================================================
-- Machine-checked protocol frame theorems (REQ-OPS-51, REQ-SAFE-07)
-- ============================================================================

/-- Encoded frame size is always `kFrameHeaderSize + payload.size ≤ 1472` (MTU). -/
theorem encode_size_le_mtu (frameType flags : UInt16)
    (sequence monotonicTimeUs : UInt64) (payload : ByteArray)
    (hsize : payload.size ≤ kMaxPayloadSize) :
    ∃ encoded,
      encodeFrame frameType flags sequence monotonicTimeUs payload = some encoded ∧
      encoded.size = kFrameHeaderSize + payload.size ∧
      encoded.size ≤ kMaxFrameSize := by
  have hnot : ¬ (payload.size > kMaxPayloadSize) := by omega
  refine ⟨ByteArray.mk (encodeHeaderArray frameType flags sequence monotonicTimeUs payload.size.toUInt32 ++ payload.data), ?_, ?_, ?_⟩
  · simp [encodeFrame, hnot]
  · change (encodeHeaderArray frameType flags sequence monotonicTimeUs payload.size.toUInt32 ++ payload.data).size =
      kFrameHeaderSize + payload.data.size
    rw [Array.size_append, encodeHeaderArray_size]
  · change (encodeHeaderArray frameType flags sequence monotonicTimeUs payload.size.toUInt32 ++ payload.data).size ≤
      kFrameHeaderSize + kMaxPayloadSize
    rw [Array.size_append, encodeHeaderArray_size]
    exact Nat.add_le_add_left hsize kFrameHeaderSize

/-- Encoding rejects any payload exceeding `kMaxPayloadSize` (1432 bytes). -/
theorem encode_rejects_oversized (frameType flags : UInt16)
    (sequence monotonicTimeUs : UInt64) (payload : ByteArray)
    (hbig : payload.size > kMaxPayloadSize) :
    encodeFrame frameType flags sequence monotonicTimeUs payload = none := by
  simp [encodeFrame, hbig]

/-- Exact round-trip: every frame encoded with `payload.size ≤ 1432` decodes
    back to the identical header and payload bytes. -/
theorem decode_encode_roundtrip (frameType flags : UInt16)
    (sequence monotonicTimeUs : UInt64) (payload : ByteArray)
    (hsize : payload.size ≤ kMaxPayloadSize) :
    ∃ encoded,
      encodeFrame frameType flags sequence monotonicTimeUs payload = some encoded ∧
      decodeFrame encoded = .ok {
        header := {
          magic := kFrameMagic
          version := kProtocolVersion
          headerSize := kFrameHeaderSize.toUInt16
          frameType := frameType
          flags := flags
          sequence := sequence
          monotonicTimeUs := monotonicTimeUs
          payloadSize := payload.size.toUInt32
          reserved := 0
        }
        payload := payload
      } := by
  have hnot : ¬ (payload.size > kMaxPayloadSize) := by omega
  let hdr := encodeHeaderArray frameType flags sequence monotonicTimeUs payload.size.toUInt32
  let encoded := ByteArray.mk (hdr ++ payload.data)
  refine ⟨encoded, by simp [encodeFrame, hnot, encoded, hdr], ?_⟩
  have hhdr_size : hdr.size = kFrameHeaderSize := rfl
  have henc_size : encoded.size = kFrameHeaderSize + payload.size := by
    change (hdr ++ payload.data).size = kFrameHeaderSize + payload.data.size
    rw [Array.size_append, hhdr_size]
  have hps_toNat : payload.size.toUInt32.toNat = payload.size := by
    change (UInt32.ofNat payload.size).toNat = payload.size
    rw [UInt32.toNat_ofNat']
    have hlt : payload.size < 2 ^ 32 := by
      have : kMaxPayloadSize < 2 ^ 32 := by decide
      omega
    exact Nat.mod_eq_of_lt hlt
  have hread : readFrameHeader encoded = {
      magic := kFrameMagic
      version := kProtocolVersion
      headerSize := kFrameHeaderSize.toUInt16
      frameType := frameType
      flags := flags
      sequence := sequence
      monotonicTimeUs := monotonicTimeUs
      payloadSize := payload.size.toUInt32
      reserved := 0
    } := by
    have hget : ∀ (i : Nat) (hi : i < kFrameHeaderSize),
        byteAt encoded i = hdr[i]'(hhdr_size ▸ hi) := fun i hi =>
      byteAt_append_left hdr payload.data i (hhdr_size ▸ hi)
    unfold readFrameHeader readU64LEAt readU32LEAt readU16LEAt
    simp only [hget 0 (by decide), hget 1 (by decide), hget 2 (by decide), hget 3 (by decide),
      hget 4 (by decide), hget 5 (by decide), hget 6 (by decide), hget 7 (by decide),
      hget 8 (by decide), hget 9 (by decide), hget 10 (by decide), hget 11 (by decide),
      hget 12 (by decide), hget 13 (by decide), hget 14 (by decide), hget 15 (by decide),
      hget 16 (by decide), hget 17 (by decide), hget 18 (by decide), hget 19 (by decide),
      hget 20 (by decide), hget 21 (by decide), hget 22 (by decide), hget 23 (by decide),
      hget 24 (by decide), hget 25 (by decide), hget 26 (by decide), hget 27 (by decide),
      hget 28 (by decide), hget 29 (by decide), hget 30 (by decide), hget 31 (by decide),
      hget 32 (by decide), hget 33 (by decide), hget 34 (by decide), hget 35 (by decide),
      hget 36 (by decide), hget 37 (by decide), hget 38 (by decide), hget 39 (by decide)]
    simp only [hdr, encodeHeaderArray, List.getElem_toArray, List.getElem_cons_zero,
      List.getElem_cons_succ, readU64LE_roundtrip, readU32LE_roundtrip, readU16LE_roundtrip]
  unfold decodeFrame
  have hnot_small : ¬ (kFrameHeaderSize + payload.size < kFrameHeaderSize) := by omega
  simp only [henc_size, hnot_small, ↓reduceIte, hread, bne_self_eq_false, Bool.false_eq_true,
    hps_toNat, hnot]
  cases payload with
  | mk pdata =>
    have h40 : kFrameHeaderSize = hdr.size := rfl
    change DecodeResult.ok {
        header := {
          magic := kFrameMagic
          version := kProtocolVersion
          headerSize := kFrameHeaderSize.toUInt16
          frameType := frameType
          flags := flags
          sequence := sequence
          monotonicTimeUs := monotonicTimeUs
          payloadSize := pdata.size.toUInt32
          reserved := 0
        }
        payload := ByteArray.mk ((hdr ++ pdata).extract kFrameHeaderSize (kFrameHeaderSize + pdata.size))
      } = _
    rw [h40, extract_append_right hdr pdata]
    rfl

/-- Fail-closed: any buffer shorter than 40 bytes is rejected with `.tooSmall`. -/
theorem decode_rejects_short (bytes : ByteArray) (h : bytes.size < kFrameHeaderSize) :
    decodeFrame bytes = .tooSmall := by
  simp [decodeFrame, h]

/-- Fail-closed: any buffer of length `≥ 40` with wrong magic is rejected with `.badMagic`. -/
theorem decode_rejects_bad_magic (bytes : ByteArray)
    (hlen : bytes.size ≥ kFrameHeaderSize)
    (hmagic : (readFrameHeader bytes).magic ≠ kFrameMagic) :
    decodeFrame bytes = .badMagic := by
  have hns : ¬ (bytes.size < kFrameHeaderSize) := by omega
  simp [decodeFrame, hns, hmagic]

/-- Fail-closed (`REQ-OPS-51`): valid magic with any protocol version `≠ 15`
    is rejected with `.unsupportedVersion` carrying the received version. -/
theorem decode_rejects_wrong_version (bytes : ByteArray)
    (hlen : bytes.size ≥ kFrameHeaderSize)
    (hmagic : (readFrameHeader bytes).magic = kFrameMagic)
    (hver : (readFrameHeader bytes).version ≠ kProtocolVersion) :
    decodeFrame bytes = .unsupportedVersion (readFrameHeader bytes).version := by
  have hns : ¬ (bytes.size < kFrameHeaderSize) := by omega
  simp [decodeFrame, hns, hmagic, hver]

/-- Fail-closed: valid magic and version with `headerSize ≠ 40` is rejected with `.badHeaderSize`. -/
theorem decode_rejects_bad_header_size (bytes : ByteArray)
    (hlen : bytes.size ≥ kFrameHeaderSize)
    (hmagic : (readFrameHeader bytes).magic = kFrameMagic)
    (hver : (readFrameHeader bytes).version = kProtocolVersion)
    (hhdr : (readFrameHeader bytes).headerSize ≠ kFrameHeaderSize.toUInt16) :
    decodeFrame bytes = .badHeaderSize := by
  have hns : ¬ (bytes.size < kFrameHeaderSize) := by omega
  simp [decodeFrame, hns, hmagic, hver, hhdr]

/-- Fail-closed: valid magic/version/headerSize with `payloadSize > 1432`
    is rejected with `.payloadTooLarge`. -/
theorem decode_rejects_oversized_payload (bytes : ByteArray)
    (hlen : bytes.size ≥ kFrameHeaderSize)
    (hmagic : (readFrameHeader bytes).magic = kFrameMagic)
    (hver : (readFrameHeader bytes).version = kProtocolVersion)
    (hhdr : (readFrameHeader bytes).headerSize = kFrameHeaderSize.toUInt16)
    (hbig : (readFrameHeader bytes).payloadSize.toNat > kMaxPayloadSize) :
    decodeFrame bytes = .payloadTooLarge := by
  have hns : ¬ (bytes.size < kFrameHeaderSize) := by omega
  simp [decodeFrame, hns, hmagic, hver, hhdr, hbig]

/-- Fail-closed: valid header whose declared `40 + payloadSize` does not match
    the actual buffer size (truncated or trailing bytes) is rejected with `.truncated`. -/
theorem decode_rejects_truncated (bytes : ByteArray)
    (hlen : bytes.size ≥ kFrameHeaderSize)
    (hmagic : (readFrameHeader bytes).magic = kFrameMagic)
    (hver : (readFrameHeader bytes).version = kProtocolVersion)
    (hhdr : (readFrameHeader bytes).headerSize = kFrameHeaderSize.toUInt16)
    (hsize : (readFrameHeader bytes).payloadSize.toNat ≤ kMaxPayloadSize)
    (hmismatch : bytes.size ≠ kFrameHeaderSize + (readFrameHeader bytes).payloadSize.toNat) :
    decodeFrame bytes = .truncated := by
  have hns : ¬ (bytes.size < kFrameHeaderSize) := by omega
  have hnbig : ¬ ((readFrameHeader bytes).payloadSize.toNat > kMaxPayloadSize) := by omega
  simp [decodeFrame, hns, hmagic, hver, hhdr, hnbig, hmismatch]

end TalosProofs.ProtocolFrame
