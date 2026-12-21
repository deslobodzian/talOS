/-
Formal wire-codec specification and proofs for `talOS/rtms_udp/wire.{h,cc}`.

Requirement traceability:
- `REQ-CONTRACT-03`: Canonical little-endian wire encoding and strict version
  (`kRtmsProtocolVersion = 1`) + magic (`"TALOSNET"`) enforcement for the
  non-safety-critical RTMS-over-UDP relay.
- `REQ-SAFE-07`: Fail-closed wire boundary rejecting truncated, oversized,
  wrong-magic, unsupported-version, unknown-flag, bad-frame-type, invalid-chunk,
  or malformed clock-exchange datagrams.
- `REQ-SAFE-27`: Distinct `"TALOSNET"` framing kept strictly separate from the
  hardware gateway protocol (`"TALOSRIO"`).
- `REQ-RT-06`: Fixed single-MTU (`<= 1472 B`) datagram sizing with bounded
  chunking (`kMaxChunks = 4`, `kMaxMessageBytes = 4096`) for zero-allocation
  encoding and reassembly.

This module is a Flight-tier Lean 4 model of `talOS/rtms_udp/wire.cc` reusing
the little-endian helpers and `ByteArray` lemmas from `TalosProofs.ProtocolFrame`.
-/

import TalosProofs.ProtocolFrame

namespace TalosProofs.RtmsUdpFrame

open TalosProofs.ProtocolFrame

/-- Fixed wire header size in bytes (`talOS/rtms_udp/wire.h: kHeaderBytes`). -/
def kRtmsHeaderBytes : Nat := 48

/-- Maximum unfragmented IPv4 UDP datagram size (`1500 - 20 - 8 = 1472`). -/
def kRtmsMaxDatagramBytes : Nat := 1472

/-- Maximum data chunk payload bytes (`kRtmsMaxDatagramBytes - kRtmsHeaderBytes`). -/
def kRtmsMaxPayloadBytes : Nat := kRtmsMaxDatagramBytes - kRtmsHeaderBytes

/-- Maximum logical RTMS message size across chunks (`talOS/rtms_udp/wire.h`). -/
def kRtmsMaxMessageBytes : Nat := 4096

/-- Maximum number of chunks per message (`talOS/rtms_udp/wire.h: kMaxChunks`). -/
def kRtmsMaxChunks : Nat := 4

/-- Fixed payload size for `kClockPing` / `kClockPong` frames (`3 * 8 = 24 B`). -/
def kClockExchangePayloadBytes : Nat := 24

/-- Current RTMS-UDP wire protocol version (`talOS/rtms_udp/wire.h`). -/
def kRtmsProtocolVersion : UInt16 := 1

/-- Little-endian `"TALOSNET"` magic word (`'T','A','L','O','S','N','E','T'`). -/
def kRtmsMagic : UInt64 := 0x54454E534F4C4154

/-- Known `FrameType` wire discriminants (`talOS/rtms_udp/wire.h`). -/
def kFrameTypeData : UInt8 := 1
def kFrameTypeClockPing : UInt8 := 2
def kFrameTypeClockPong : UInt8 := 3

/-- Flag bit 0: sender clock is synchronized (`kWireFlagClockSynced`). -/
def kWireFlagClockSynced : UInt8 := 1

/-- Wire header mirroring `talos::rtms_udp::WireHeader`. -/
structure WireHeader where
  frameType : UInt8 := kFrameTypeData
  flags : UInt8 := 0
  bootId : UInt32 := 0
  topicHash : UInt64 := 0
  schemaHash : UInt64 := 0
  msgSeq : UInt32 := 0
  chunkIndex : UInt8 := 0
  chunkCount : UInt8 := 1
  totalBytes : UInt16 := 0
  publishTimeUs : UInt64 := 0
  deriving DecidableEq, Repr, BEq

/-- Clock-sync payload mirroring `talos::rtms_udp::ClockExchangePayload`. -/
structure ClockExchangePayload where
  t1Us : UInt64 := 0
  t2Us : UInt64 := 0
  t3Us : UInt64 := 0
  deriving DecidableEq, Repr, BEq

/-- Decoded datagram mirroring `talos::rtms_udp::DecodedDatagram`. -/
structure DecodedDatagram where
  header : WireHeader
  payload : ByteArray
  deriving DecidableEq, BEq

/-- True iff `raw` is a defined `talos::rtms_udp::FrameType`. -/
@[inline] def validFrameTypeRaw (raw : UInt8) : Bool :=
  raw == kFrameTypeData || raw == kFrameTypeClockPing || raw == kFrameTypeClockPong

/-- Mirrors `talos::rtms_udp::ExpectedChunkCount`. -/
def expectedChunkCount (totalBytes : Nat) : Nat :=
  if totalBytes == 0 || totalBytes > kRtmsMaxMessageBytes then
    0
  else
    (totalBytes + kRtmsMaxPayloadBytes - 1) / kRtmsMaxPayloadBytes

/-- Mirrors `talos::rtms_udp::ExpectedChunkPayloadBytes`. -/
def expectedChunkPayloadBytes (totalBytes : Nat) (chunkIndex chunkCount : UInt8) : Nat :=
  if chunkCount.toNat == 0 || chunkCount.toNat > kRtmsMaxChunks ||
     chunkIndex.toNat >= chunkCount.toNat ||
     expectedChunkCount totalBytes != chunkCount.toNat then
    0
  else if chunkIndex.toNat + 1 < chunkCount.toNat then
    kRtmsMaxPayloadBytes
  else
    totalBytes - chunkIndex.toNat * kRtmsMaxPayloadBytes

/-- Mirrors `ValidClockExchangePayload` in `talOS/rtms_udp/wire.cc`. -/
def validClockExchangePayload (frameType : UInt8) (p : ClockExchangePayload) : Bool :=
  if p.t1Us == 0 then
    false
  else if frameType == kFrameTypeClockPing then
    p.t2Us == 0 && p.t3Us == 0
  else if frameType == kFrameTypeClockPong then
    p.t2Us != 0 && p.t3Us >= p.t2Us
  else
    false

/-- Mirrors `talos::rtms_udp::ValidateHeader`. -/
def validateHeader (h : WireHeader) : Bool :=
  if !validFrameTypeRaw h.frameType then
    false
  else if (h.flags &&& ~~~kWireFlagClockSynced) != 0 then
    false
  else if h.bootId == 0 || h.msgSeq == 0 then
    false
  else if h.chunkCount.toNat == 0 || h.chunkCount.toNat > kRtmsMaxChunks ||
          h.chunkIndex.toNat >= h.chunkCount.toNat then
    false
  else if h.frameType == kFrameTypeClockPing || h.frameType == kFrameTypeClockPong then
    h.topicHash == 0 && h.schemaHash == 0 && h.publishTimeUs == 0 &&
      h.chunkCount == 1 && h.chunkIndex == 0 &&
      h.totalBytes.toNat == kClockExchangePayloadBytes
  else
    if h.topicHash == 0 || h.schemaHash == 0 then
      false
    else
      let expected := expectedChunkCount h.totalBytes.toNat
      expected != 0 && h.chunkCount.toNat == expected

-- ============================================================================
-- Header, clock-exchange, and datagram serialization (`talOS/rtms_udp/wire.cc`)
-- ============================================================================

/-- Pack the 48-byte canonical RTMS-UDP wire header. -/
def encodeRtmsHeaderArray (h : WireHeader) : Array UInt8 :=
  #[
    -- offset 0..7: magic "TALOSNET" (u64 LE)
    u64Byte0 kRtmsMagic, u64Byte1 kRtmsMagic, u64Byte2 kRtmsMagic, u64Byte3 kRtmsMagic,
    u64Byte4 kRtmsMagic, u64Byte5 kRtmsMagic, u64Byte6 kRtmsMagic, u64Byte7 kRtmsMagic,
    -- offset 8..9: version (u16 LE)
    u16Byte0 kRtmsProtocolVersion, u16Byte1 kRtmsProtocolVersion,
    -- offset 10: frame_type (u8)
    h.frameType,
    -- offset 11: flags (u8)
    h.flags,
    -- offset 12..15: boot_id (u32 LE)
    u32Byte0 h.bootId, u32Byte1 h.bootId, u32Byte2 h.bootId, u32Byte3 h.bootId,
    -- offset 16..23: topic_hash (u64 LE)
    u64Byte0 h.topicHash, u64Byte1 h.topicHash, u64Byte2 h.topicHash, u64Byte3 h.topicHash,
    u64Byte4 h.topicHash, u64Byte5 h.topicHash, u64Byte6 h.topicHash, u64Byte7 h.topicHash,
    -- offset 24..31: schema_hash (u64 LE)
    u64Byte0 h.schemaHash, u64Byte1 h.schemaHash, u64Byte2 h.schemaHash, u64Byte3 h.schemaHash,
    u64Byte4 h.schemaHash, u64Byte5 h.schemaHash, u64Byte6 h.schemaHash, u64Byte7 h.schemaHash,
    -- offset 32..35: msg_seq (u32 LE)
    u32Byte0 h.msgSeq, u32Byte1 h.msgSeq, u32Byte2 h.msgSeq, u32Byte3 h.msgSeq,
    -- offset 36: chunk_index (u8)
    h.chunkIndex,
    -- offset 37: chunk_count (u8)
    h.chunkCount,
    -- offset 38..39: total_bytes (u16 LE)
    u16Byte0 h.totalBytes, u16Byte1 h.totalBytes,
    -- offset 40..47: publish_time_us (u64 LE)
    u64Byte0 h.publishTimeUs, u64Byte1 h.publishTimeUs,
    u64Byte2 h.publishTimeUs, u64Byte3 h.publishTimeUs,
    u64Byte4 h.publishTimeUs, u64Byte5 h.publishTimeUs,
    u64Byte6 h.publishTimeUs, u64Byte7 h.publishTimeUs
  ]

theorem encodeRtmsHeaderArray_size (h : WireHeader) :
    (encodeRtmsHeaderArray h).size = kRtmsHeaderBytes := by
  rfl

/-- Encode `WireHeader` mirroring `talos::rtms_udp::EncodeHeader`. -/
def encodeRtmsHeader (h : WireHeader) : Option ByteArray :=
  if validateHeader h then
    some (ByteArray.mk (encodeRtmsHeaderArray h))
  else
    none

/-- Unpack the 48-byte header fields at the front of `bytes`. -/
def readRtmsHeader (bytes : ByteArray) : WireHeader :=
  { frameType := byteAt bytes 10
    flags := byteAt bytes 11
    bootId := readU32LEAt bytes 12
    topicHash := readU64LEAt bytes 16
    schemaHash := readU64LEAt bytes 24
    msgSeq := readU32LEAt bytes 32
    chunkIndex := byteAt bytes 36
    chunkCount := byteAt bytes 37
    totalBytes := readU16LEAt bytes 38
    publishTimeUs := readU64LEAt bytes 40 }

/-- Decode and validate a header mirroring `talos::rtms_udp::DecodeHeader`. -/
def decodeRtmsHeader (bytes : ByteArray) : Option WireHeader :=
  if bytes.size < kRtmsHeaderBytes || bytes.size > kRtmsMaxDatagramBytes then
    none
  else if readU64LEAt bytes 0 != kRtmsMagic then
    none
  else if readU16LEAt bytes 8 != kRtmsProtocolVersion then
    none
  else
    let hdr := readRtmsHeader bytes
    if validateHeader hdr then some hdr else none

/-- Pack the 24-byte clock-exchange payload. -/
def encodeClockExchangeArray (p : ClockExchangePayload) : Array UInt8 :=
  #[
    u64Byte0 p.t1Us, u64Byte1 p.t1Us, u64Byte2 p.t1Us, u64Byte3 p.t1Us,
    u64Byte4 p.t1Us, u64Byte5 p.t1Us, u64Byte6 p.t1Us, u64Byte7 p.t1Us,
    u64Byte0 p.t2Us, u64Byte1 p.t2Us, u64Byte2 p.t2Us, u64Byte3 p.t2Us,
    u64Byte4 p.t2Us, u64Byte5 p.t2Us, u64Byte6 p.t2Us, u64Byte7 p.t2Us,
    u64Byte0 p.t3Us, u64Byte1 p.t3Us, u64Byte2 p.t3Us, u64Byte3 p.t3Us,
    u64Byte4 p.t3Us, u64Byte5 p.t3Us, u64Byte6 p.t3Us, u64Byte7 p.t3Us
  ]

theorem encodeClockExchangeArray_size (p : ClockExchangePayload) :
    (encodeClockExchangeArray p).size = kClockExchangePayloadBytes := by
  rfl

/-- Encode `ClockExchangePayload` mirroring `talos::rtms_udp::EncodeClockExchange`. -/
def encodeClockExchange (frameType : UInt8) (p : ClockExchangePayload) : Option ByteArray :=
  if validClockExchangePayload frameType p then
    some (ByteArray.mk (encodeClockExchangeArray p))
  else
    none

/-- Unpack 24-byte `ClockExchangePayload`. -/
def readClockExchange (bytes : ByteArray) : ClockExchangePayload :=
  { t1Us := readU64LEAt bytes 0
    t2Us := readU64LEAt bytes 8
    t3Us := readU64LEAt bytes 16 }

/-- Decode `ClockExchangePayload` mirroring `talos::rtms_udp::DecodeClockExchange`. -/
def decodeClockExchange (frameType : UInt8) (bytes : ByteArray) : Option ClockExchangePayload :=
  if bytes.size != kClockExchangePayloadBytes then
    none
  else
    let p := readClockExchange bytes
    if validClockExchangePayload frameType p then some p else none

/-- Expected payload length for a validated header. -/
def expectedDatagramPayloadBytes (h : WireHeader) : Nat :=
  if h.frameType == kFrameTypeData then
    expectedChunkPayloadBytes h.totalBytes.toNat h.chunkIndex h.chunkCount
  else
    kClockExchangePayloadBytes

/-- Encode a complete datagram mirroring `talos::rtms_udp::EncodeDatagram`. -/
def encodeRtmsDatagram (h : WireHeader) (payload : ByteArray) : Option ByteArray :=
  if !validateHeader h then
    none
  else
    let expected := expectedDatagramPayloadBytes h
    if expected == 0 || payload.size != expected then
      none
    else if kRtmsHeaderBytes + payload.size > kRtmsMaxDatagramBytes then
      none
    else
      some (ByteArray.mk (encodeRtmsHeaderArray h ++ payload.data))

/-- Decode a complete datagram mirroring `talos::rtms_udp::DecodeDatagram`. -/
def decodeRtmsDatagram (datagram : ByteArray) : Option DecodedDatagram :=
  match decodeRtmsHeader datagram with
  | none => none
  | some h =>
    let payload := ByteArray.mk (datagram.data.extract kRtmsHeaderBytes datagram.size)
    if h.frameType == kFrameTypeClockPing || h.frameType == kFrameTypeClockPong then
      match decodeClockExchange h.frameType payload with
      | none => none
      | some _ => some { header := h, payload := payload }
    else
      let expected := expectedChunkPayloadBytes h.totalBytes.toNat h.chunkIndex h.chunkCount
      if expected == 0 || payload.size != expected then
        none
      else
        some { header := h, payload := payload }

-- ============================================================================
-- Machine-checked RTMS-UDP theorems (REQ-CONTRACT-03, REQ-SAFE-07, REQ-SAFE-27, REQ-RT-06)
-- ============================================================================

/-- MTU and chunking arithmetic invariants (`REQ-CONTRACT-03`, `REQ-RT-06`). -/
theorem rtms_mtu_and_chunk_bounds :
    kRtmsHeaderBytes + kRtmsMaxPayloadBytes = kRtmsMaxDatagramBytes ∧
    kRtmsMaxDatagramBytes ≤ 1472 ∧
    kRtmsMaxChunks * kRtmsMaxPayloadBytes ≥ kRtmsMaxMessageBytes ∧
    kRtmsHeaderBytes + kClockExchangePayloadBytes ≤ kRtmsMaxDatagramBytes ∧
    kRtmsMagic ≠ kFrameMagic := by
  decide

/-- Every valid chunk payload size fits within `kRtmsMaxPayloadBytes` (1424 B),
    guaranteeing single-MTU datagrams (`REQ-RT-06`). -/
theorem expectedChunkPayloadBytes_le_max (total : Nat) (idx cnt : UInt8) :
    expectedChunkPayloadBytes total idx cnt ≤ kRtmsMaxPayloadBytes := by
  unfold expectedChunkPayloadBytes
  split
  · exact Nat.zero_le _
  · split
    · exact Nat.le_refl _
    · rename_i hnot1 hnot2
      simp only [Bool.or_eq_true, beq_iff_eq, decide_eq_true_eq, bne_iff_ne, not_or,
        Decidable.not_not] at hnot1
      rcases hnot1 with ⟨⟨⟨hcnt0, _hcntMax⟩, hidxLt⟩, hEq⟩
      have hcnt_pos : cnt.toNat ≠ 0 := hcnt0
      have hlast : idx.toNat + 1 = cnt.toNat := by omega
      unfold expectedChunkCount at hEq
      by_cases hbad : total == 0 || decide (total > kRtmsMaxMessageBytes)
      · simp [hbad] at hEq
        exact absurd hEq.symm hcnt_pos
      · simp [hbad] at hEq
        change total - idx.toNat * 1424 ≤ 1424
        have hEq' : (total + 1424 - 1) / 1424 = cnt.toNat := hEq
        omega

/-- Exact header round-trip: every valid `WireHeader` encodes to 48 bytes and
    decodes back identically (`REQ-CONTRACT-03`). -/
theorem decodeRtmsHeader_encodeRtmsHeader_roundtrip (h : WireHeader)
    (hvalid : validateHeader h = true) :
    ∃ encoded,
      encodeRtmsHeader h = some encoded ∧
      encoded.size = kRtmsHeaderBytes ∧
      decodeRtmsHeader encoded = some h := by
  let arr := encodeRtmsHeaderArray h
  let encoded := ByteArray.mk arr
  have harr_size : arr.size = kRtmsHeaderBytes := rfl
  have henc_size : encoded.size = kRtmsHeaderBytes := rfl
  refine ⟨encoded, by simp [encodeRtmsHeader, hvalid, encoded, arr], henc_size, ?_⟩
  have hget : ∀ (i : Nat) (hi : i < kRtmsHeaderBytes),
      byteAt encoded i = arr[i]'(harr_size ▸ hi) := by
    intro i hi
    unfold byteAt
    exact getElem!_pos arr i (harr_size ▸ hi)
  have hmagic : readU64LEAt encoded 0 = kRtmsMagic := by
    unfold readU64LEAt
    simp only [
      hget 0 (by decide), hget 1 (by decide), hget 2 (by decide), hget 3 (by decide),
      hget 4 (by decide), hget 5 (by decide), hget 6 (by decide), hget 7 (by decide)]
    simp only [arr, encodeRtmsHeaderArray, List.getElem_toArray, List.getElem_cons_zero,
      List.getElem_cons_succ, readU64LE_roundtrip]
  have hver : readU16LEAt encoded 8 = kRtmsProtocolVersion := by
    unfold readU16LEAt
    simp only [hget 8 (by decide), hget 9 (by decide)]
    simp only [arr, encodeRtmsHeaderArray, List.getElem_toArray, List.getElem_cons_zero,
      List.getElem_cons_succ, readU16LE_roundtrip]
  have hread : readRtmsHeader encoded = h := by
    unfold readRtmsHeader readU64LEAt readU32LEAt readU16LEAt
    simp only [
      hget 10 (by decide), hget 11 (by decide),
      hget 12 (by decide), hget 13 (by decide), hget 14 (by decide), hget 15 (by decide),
      hget 16 (by decide), hget 17 (by decide), hget 18 (by decide), hget 19 (by decide),
      hget 20 (by decide), hget 21 (by decide), hget 22 (by decide), hget 23 (by decide),
      hget 24 (by decide), hget 25 (by decide), hget 26 (by decide), hget 27 (by decide),
      hget 28 (by decide), hget 29 (by decide), hget 30 (by decide), hget 31 (by decide),
      hget 32 (by decide), hget 33 (by decide), hget 34 (by decide), hget 35 (by decide),
      hget 36 (by decide), hget 37 (by decide), hget 38 (by decide), hget 39 (by decide),
      hget 40 (by decide), hget 41 (by decide), hget 42 (by decide), hget 43 (by decide),
      hget 44 (by decide), hget 45 (by decide), hget 46 (by decide), hget 47 (by decide)]
    simp only [arr, encodeRtmsHeaderArray, List.getElem_toArray, List.getElem_cons_zero,
      List.getElem_cons_succ, readU64LE_roundtrip, readU32LE_roundtrip, readU16LE_roundtrip]
  have hbounds : ¬ (encoded.size < kRtmsHeaderBytes ∨ encoded.size > kRtmsMaxDatagramBytes) := by
    rw [henc_size]; decide
  simp [decodeRtmsHeader, hbounds, hmagic, hver, hread, hvalid]

/-- Exact clock-exchange round-trip: every valid `ClockExchangePayload` encodes
    to 24 bytes and decodes back identically (`REQ-CONTRACT-03`). -/
theorem decodeClockExchange_encodeClockExchange_roundtrip (ft : UInt8)
    (p : ClockExchangePayload) (hvalid : validClockExchangePayload ft p = true) :
    ∃ encoded,
      encodeClockExchange ft p = some encoded ∧
      encoded.size = kClockExchangePayloadBytes ∧
      decodeClockExchange ft encoded = some p := by
  let arr := encodeClockExchangeArray p
  let encoded := ByteArray.mk arr
  have harr_size : arr.size = kClockExchangePayloadBytes := rfl
  have henc_size : encoded.size = kClockExchangePayloadBytes := rfl
  refine ⟨encoded, by simp [encodeClockExchange, hvalid, encoded, arr], henc_size, ?_⟩
  have hget : ∀ (i : Nat) (hi : i < kClockExchangePayloadBytes),
      byteAt encoded i = arr[i]'(harr_size ▸ hi) := by
    intro i hi
    unfold byteAt
    exact getElem!_pos arr i (harr_size ▸ hi)
  have hread : readClockExchange encoded = p := by
    unfold readClockExchange readU64LEAt
    simp only [
      hget 0 (by decide), hget 1 (by decide), hget 2 (by decide), hget 3 (by decide),
      hget 4 (by decide), hget 5 (by decide), hget 6 (by decide), hget 7 (by decide),
      hget 8 (by decide), hget 9 (by decide), hget 10 (by decide), hget 11 (by decide),
      hget 12 (by decide), hget 13 (by decide), hget 14 (by decide), hget 15 (by decide),
      hget 16 (by decide), hget 17 (by decide), hget 18 (by decide), hget 19 (by decide),
      hget 20 (by decide), hget 21 (by decide), hget 22 (by decide), hget 23 (by decide)]
    simp only [arr, encodeClockExchangeArray, List.getElem_toArray, List.getElem_cons_zero,
      List.getElem_cons_succ, readU64LE_roundtrip]
  simp [decodeClockExchange, henc_size, hread, hvalid]

/-- Exact `kData` datagram round-trip: every valid data chunk encodes inside the
    1472 B MTU and decodes back to the exact header and payload (`REQ-CONTRACT-03`, `REQ-RT-06`). -/
theorem decodeRtmsDatagram_encodeRtmsDatagram_data_roundtrip
    (h : WireHeader) (payload : ByteArray)
    (hvalid : validateHeader h = true)
    (hdata : h.frameType = kFrameTypeData)
    (hexp : payload.size = expectedChunkPayloadBytes h.totalBytes.toNat h.chunkIndex h.chunkCount)
    (hpos : payload.size > 0) :
    ∃ encoded,
      encodeRtmsDatagram h payload = some encoded ∧
      encoded.size ≤ kRtmsMaxDatagramBytes ∧
      decodeRtmsDatagram encoded = some { header := h, payload := payload } := by
  have hle_max : payload.size ≤ kRtmsMaxPayloadBytes := by
    rw [hexp]
    exact expectedChunkPayloadBytes_le_max h.totalBytes.toNat h.chunkIndex h.chunkCount
  have hmtu : kRtmsHeaderBytes + payload.size ≤ kRtmsMaxDatagramBytes := by
    have : kRtmsHeaderBytes + kRtmsMaxPayloadBytes = kRtmsMaxDatagramBytes := by decide
    omega
  have hexp_ne : expectedDatagramPayloadBytes h ≠ 0 := by
    unfold expectedDatagramPayloadBytes
    simp [hdata]
    omega
  let hdr := encodeRtmsHeaderArray h
  let encoded := ByteArray.mk (hdr ++ payload.data)
  have hhdr_size : hdr.size = kRtmsHeaderBytes := rfl
  have henc_size : encoded.size = kRtmsHeaderBytes + payload.size := by
    change (hdr ++ payload.data).size = kRtmsHeaderBytes + payload.data.size
    rw [Array.size_append, hhdr_size]
  have henc_eq : encodeRtmsDatagram h payload = some encoded := by
    unfold encodeRtmsDatagram expectedDatagramPayloadBytes
    have hpos_exp : expectedChunkPayloadBytes h.totalBytes.toNat h.chunkIndex h.chunkCount ≠ 0 := by omega
    simp [hvalid, hdata, hexp, hpos_exp, encoded, hdr]
    rw [← hexp]
    exact hmtu
  refine ⟨encoded, henc_eq, by omega, ?_⟩
  have hget : ∀ (i : Nat) (hi : i < kRtmsHeaderBytes),
      byteAt encoded i = hdr[i]'(hhdr_size ▸ hi) := by
    intro i hi
    exact byteAt_append_left hdr payload.data i (hhdr_size ▸ hi)
  have hmagic : readU64LEAt encoded 0 = kRtmsMagic := by
    unfold readU64LEAt
    simp only [
      hget 0 (by decide), hget 1 (by decide), hget 2 (by decide), hget 3 (by decide),
      hget 4 (by decide), hget 5 (by decide), hget 6 (by decide), hget 7 (by decide)]
    simp only [hdr, encodeRtmsHeaderArray, List.getElem_toArray, List.getElem_cons_zero,
      List.getElem_cons_succ, readU64LE_roundtrip]
  have hver : readU16LEAt encoded 8 = kRtmsProtocolVersion := by
    unfold readU16LEAt
    simp only [hget 8 (by decide), hget 9 (by decide)]
    simp only [hdr, encodeRtmsHeaderArray, List.getElem_toArray, List.getElem_cons_zero,
      List.getElem_cons_succ, readU16LE_roundtrip]
  have hread : readRtmsHeader encoded = h := by
    unfold readRtmsHeader readU64LEAt readU32LEAt readU16LEAt
    simp only [
      hget 10 (by decide), hget 11 (by decide),
      hget 12 (by decide), hget 13 (by decide), hget 14 (by decide), hget 15 (by decide),
      hget 16 (by decide), hget 17 (by decide), hget 18 (by decide), hget 19 (by decide),
      hget 20 (by decide), hget 21 (by decide), hget 22 (by decide), hget 23 (by decide),
      hget 24 (by decide), hget 25 (by decide), hget 26 (by decide), hget 27 (by decide),
      hget 28 (by decide), hget 29 (by decide), hget 30 (by decide), hget 31 (by decide),
      hget 32 (by decide), hget 33 (by decide), hget 34 (by decide), hget 35 (by decide),
      hget 36 (by decide), hget 37 (by decide), hget 38 (by decide), hget 39 (by decide),
      hget 40 (by decide), hget 41 (by decide), hget 42 (by decide), hget 43 (by decide),
      hget 44 (by decide), hget 45 (by decide), hget 46 (by decide), hget 47 (by decide)]
    simp only [hdr, encodeRtmsHeaderArray, List.getElem_toArray, List.getElem_cons_zero,
      List.getElem_cons_succ, readU64LE_roundtrip, readU32LE_roundtrip, readU16LE_roundtrip]
  have hbounds : ¬ (encoded.size < kRtmsHeaderBytes ∨ encoded.size > kRtmsMaxDatagramBytes) := by
    omega
  have hdec_hdr : decodeRtmsHeader encoded = some h := by
    simp [decodeRtmsHeader, hbounds, hmagic, hver, hread, hvalid]
  have hextract : ByteArray.mk (encoded.data.extract kRtmsHeaderBytes encoded.size) = payload := by
    rw [henc_size]
    cases payload with
    | mk pdata =>
      change ByteArray.mk ((hdr ++ pdata).extract hdr.size (hdr.size + pdata.size)) = ByteArray.mk pdata
      rw [extract_append_right]
  have hnot_clock : (h.frameType == kFrameTypeClockPing || h.frameType == kFrameTypeClockPong) = false := by
    rw [hdata]; decide
  have hpos_exp : expectedChunkPayloadBytes h.totalBytes.toNat h.chunkIndex h.chunkCount ≠ 0 := by omega
  simp [decodeRtmsDatagram, hdec_hdr, hextract, hnot_clock, hexp, hpos_exp]

/-- Fail-closed (`REQ-SAFE-07`): any buffer shorter than 48 bytes is rejected. -/
theorem decodeRtmsHeader_rejects_too_short (bytes : ByteArray)
    (hshort : bytes.size < kRtmsHeaderBytes) :
    decodeRtmsHeader bytes = none := by
  simp [decodeRtmsHeader, hshort]

/-- Fail-closed (`REQ-SAFE-07`, `REQ-RT-06`): any datagram exceeding 1472 bytes is rejected. -/
theorem decodeRtmsDatagram_rejects_oversized (bytes : ByteArray)
    (hbig : bytes.size > kRtmsMaxDatagramBytes) :
    decodeRtmsDatagram bytes = none := by
  have hhdr : decodeRtmsHeader bytes = none := by
    simp [decodeRtmsHeader, hbig]
  simp [decodeRtmsDatagram, hhdr]

/-- Fail-closed (`REQ-SAFE-07`, `REQ-SAFE-27`): wrong magic word (including
    `"TALOSRIO"` hardware frames) is always rejected. -/
theorem decodeRtmsHeader_rejects_bad_magic (bytes : ByteArray)
    (hbad : readU64LEAt bytes 0 ≠ kRtmsMagic) :
    decodeRtmsHeader bytes = none := by
  unfold decodeRtmsHeader
  split
  · rfl
  · simp [hbad]

/-- Fail-closed (`REQ-CONTRACT-03`): unsupported protocol version is always rejected. -/
theorem decodeRtmsHeader_rejects_bad_version (bytes : ByteArray)
    (hbad : readU16LEAt bytes 8 ≠ kRtmsProtocolVersion) :
    decodeRtmsHeader bytes = none := by
  unfold decodeRtmsHeader
  split
  · rfl
  · split
    · rfl
    · simp [hbad]

/-- Fail-closed (`REQ-SAFE-07`): clock-exchange payload of wrong length is rejected. -/
theorem decodeClockExchange_rejects_wrong_size (ft : UInt8) (bytes : ByteArray)
    (hbad : bytes.size ≠ kClockExchangePayloadBytes) :
    decodeClockExchange ft bytes = none := by
  simp [decodeClockExchange, hbad]

/-- Fail-closed (`REQ-SAFE-07`): clock-exchange payload with `t1_us == 0` is rejected. -/
theorem decodeClockExchange_rejects_zero_t1 (ft : UInt8) (bytes : ByteArray)
    (hzero : readU64LEAt bytes 0 = 0) :
    decodeClockExchange ft bytes = none := by
  unfold decodeClockExchange
  split
  · rfl
  · simp [readClockExchange, validClockExchangePayload, hzero]

end TalosProofs.RtmsUdpFrame
