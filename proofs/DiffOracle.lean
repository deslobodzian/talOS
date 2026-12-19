/-
Differential conformance oracle executable (`muta-assist` style) comparing the
verified Lean 4 models in `TalosProofs.ProtocolFrame`, `TalosProofs.GatewayHealth`,
and `TalosProofs.VoltageSafety` against the production C++20 code in
`talOS/protocol/frame.cc`, `talOS/hardware/gateway_health.cc`, and
`controller_processor/rio/src/main/include/VoltageDutyCap.h`.

Requirement traceability: `REQ-OPS-51`, `REQ-SAFE-07`, `REQ-SAFE-09`, `REQ-OPS-20`.

Stdin line protocol (whitespace-delimited tokens; `-` denotes an empty byte buffer):
  DECODE_FRAME <hex_or_dash>
  ENCODE_FRAME <type_u16> <flags_u16> <sequence_u64> <monotonic_time_us_u64> <payload_hex_or_dash>
  DECODE_HEALTH <hex_or_dash>
  ENCODE_HEALTH <boot_id> <config_id> <sample_time_us> <loop_overrun> <max_tick>
                <watchdog_stall> <neutral_fail> <restore_attempt> <sensor_fault>
                <encoder_fault> <unlicensed> <flags>
  VOLTAGE_DUTY_CAP <max_finite:0|1> <max_mv> <bat_valid:0|1> <bat_finite:0|1> <bat_mv>
-/

import TalosProofs.ProtocolFrame
import TalosProofs.GatewayHealth
import TalosProofs.VoltageSafety

open TalosProofs.ProtocolFrame
open TalosProofs.GatewayHealth
open TalosProofs.VoltageSafety

namespace DiffOracle

private def hexDigitVal (c : Char) : Option Nat :=
  if '0' ≤ c ∧ c ≤ '9' then some (c.toNat - '0'.toNat)
  else if 'a' ≤ c ∧ c ≤ 'f' then some (c.toNat - 'a'.toNat + 10)
  else if 'A' ≤ c ∧ c ≤ 'F' then some (c.toNat - 'A'.toNat + 10)
  else none

private def nibbleToHex (n : UInt8) : Char :=
  let v := n.toNat
  if v < 10 then Char.ofNat ('0'.toNat + v)
  else Char.ofNat ('a'.toNat + (v - 10))

private def bytesToHex (bytes : ByteArray) : String :=
  if bytes.size == 0 then
    "-"
  else Id.run do
    let mut out : Array Char := Array.mkEmpty (bytes.size * 2)
    for i in [:bytes.size] do
      let b := bytes.data[i]!
      out := out.push (nibbleToHex (b >>> 4))
      out := out.push (nibbleToHex (b &&& 0x0F))
    return String.ofList out.toList

private def hexToBytes (s : String) : Option ByteArray :=
  if s == "-" then
    some ByteArray.empty
  else
    let chars := s.toList
    if chars.length % 2 != 0 then
      none
    else
      let rec go : List Char → Array UInt8 → Option ByteArray
        | [], acc => some (ByteArray.mk acc)
        | c1 :: c2 :: rest, acc =>
          match hexDigitVal c1, hexDigitVal c2 with
          | some hi, some lo => go rest (acc.push (UInt8.ofNat (hi * 16 + lo)))
          | _, _ => none
        | _, _ => none
      go chars (Array.mkEmpty (chars.length / 2))

private def parseU16 (s : String) : Option UInt16 := do
  let n ← s.toNat?
  if n < UInt16.size then some (UInt16.ofNat n) else none

private def parseU32 (s : String) : Option UInt32 := do
  let n ← s.toNat?
  if n < UInt32.size then some (UInt32.ofNat n) else none

private def parseU64 (s : String) : Option UInt64 := do
  let n ← s.toNat?
  if n < UInt64.size then some (UInt64.ofNat n) else none

private def parseBool01 (s : String) : Option Bool :=
  if s == "0" then some false
  else if s == "1" then some true
  else none

private def parseInt (s : String) : Option Int := s.toInt?

private def handleCommand (tokens : List String) : String :=
  match tokens with
  | ["DECODE_FRAME", hexStr] =>
    match hexToBytes hexStr with
    | none => "PARSE_ERROR"
    | some bytes =>
      match decodeFrame bytes with
      | .ok f =>
        let h := f.header
        s!"OK magic={h.magic} version={h.version} header_size={h.headerSize} type={h.frameType} flags={h.flags} sequence={h.sequence} monotonic_time_us={h.monotonicTimeUs} payload_size={h.payloadSize} reserved={h.reserved} payload={bytesToHex f.payload}"
      | .unsupportedVersion v =>
        s!"ERR UnsupportedVersion version={v}"
      | other =>
        s!"ERR {decodeStatusName other.status}"
  | ["ENCODE_FRAME", typeStr, flagsStr, seqStr, timeStr, payloadHex] =>
    match parseU16 typeStr, parseU16 flagsStr, parseU64 seqStr, parseU64 timeStr,
          hexToBytes payloadHex with
    | some ft, some fl, some seq, some ts, some payload =>
      match encodeFrame ft fl seq ts payload with
      | none => "ERR"
      | some encoded => s!"OK {encoded.size} {bytesToHex encoded}"
    | _, _, _, _, _ => "PARSE_ERROR"
  | ["DECODE_HEALTH", hexStr] =>
    match hexToBytes hexStr with
    | none => "PARSE_ERROR"
    | some bytes =>
      match decodeGatewayHealth bytes with
      | none => "ERR"
      | some h =>
        s!"OK boot_id={h.bootId} config_id={h.configId} sample_time_us={h.sampleTimeUs} loop_overrun={h.loopOverrunCount} max_tick={h.maxTickUs} watchdog_stall={h.watchdogStallCount} neutral_fail={h.neutralSendFailureCount} restore_attempt={h.restoreAttemptCount} sensor_fault={h.sensorFaultMask} encoder_fault={h.encoderFaultMask} unlicensed={h.motorUnlicensedMask} flags={h.flags}"
  | ["ENCODE_HEALTH", bootStr, cfgStr, tsStr, ovStr, mtStr, wsStr, nfStr, raStr, sfStr, efStr, ulStr, flStr] =>
    match parseU64 bootStr, parseU64 cfgStr, parseU64 tsStr,
          parseU32 ovStr, parseU32 mtStr, parseU32 wsStr,
          parseU32 nfStr, parseU32 raStr, parseU32 sfStr,
          parseU32 efStr, parseU32 ulStr, parseU32 flStr with
    | some b, some c, some t, some ov, some mt, some ws,
      some nf, some ra, some sf, some ef, some ul, some fl =>
      let h : GatewayHealth := {
        bootId := b
        configId := c
        sampleTimeUs := t
        loopOverrunCount := ov
        maxTickUs := mt
        watchdogStallCount := ws
        neutralSendFailureCount := nf
        restoreAttemptCount := ra
        sensorFaultMask := sf
        encoderFaultMask := ef
        motorUnlicensedMask := ul
        flags := fl
      }
      match encodeGatewayHealth h with
      | none => "ERR"
      | some encoded => s!"OK {encoded.size} {bytesToHex encoded}"
    | _, _, _, _, _, _, _, _, _, _, _, _ => "PARSE_ERROR"
  | ["VOLTAGE_DUTY_CAP", maxFinStr, maxMvStr, batValidStr, batFinStr, batMvStr] =>
    match parseBool01 maxFinStr, parseInt maxMvStr, parseBool01 batValidStr,
          parseBool01 batFinStr, parseInt batMvStr with
    | some maxFin, some maxMv, some batValid, some batFin, some batMv =>
      let maxV : GuardedValue := { isFinite := maxFin, value := maxMv }
      let bat : BatterySample := { valid := batValid, isFinite := batFin, voltageMv := batMv }
      s!"OK {voltageDutyCap maxV bat}"
    | _, _, _, _, _ => "PARSE_ERROR"
  | _ => "PARSE_ERROR"

private def splitWhitespace (line : String) : List String :=
  (line.splitOn " ").filter (fun s => !s.isEmpty)

private def stripCR (s : String) : String :=
  if s.endsWith "\r" then s.dropEnd 1 |>.toString else s

partial def loop (stdin : IO.FS.Stream) : IO Unit := do
  let line ← stdin.getLine
  if line.isEmpty then
    return ()
  let cleaned := stripCR (if line.endsWith "\n" then (line.dropEnd 1).toString else line)
  let tokens := splitWhitespace cleaned
  if !tokens.isEmpty then
    IO.println (handleCommand tokens)
  loop stdin

end DiffOracle

def main : IO Unit := do
  let stdin ← IO.getStdin
  DiffOracle.loop stdin
