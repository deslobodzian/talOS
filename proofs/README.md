# talOS Formal Proofs (Lean 4)

Machine-checked Lean 4 proofs and differential C++20 conformance checks for
talOS's highest-leverage safety kernels, wire codecs, and real-time sequence
invariants.

## 3-Tier Verification Approach

This directory follows Meta's tiered "Code Proof for Everybody" methodology
(Breeze / Flight / Cert), matching verification effort to consequence:

1. **Breeze (simplified Lean 4 state-machine models — `TalosProofs/Safety/`):**
   Pure Lean 4 transition models proving safety, liveness, and sequence
   conservation across arbitrary finite event traces (`List Event -> State`),
   without formalizing all of C++.
2. **Flight + `diff_check.py` (bit-exact models + `muta-assist`-style differential conformance):**
   Exact byte-level Lean 4 models of binary codecs and bounded voltage/duty
   guards, paired with a compiled Lean oracle (`DiffOracle.lean`) and
   `diff_check.py`. The harness compiles the real C++20 production sources
   with `g++ -std=c++20` and verifies 100% bit-for-bit identical output against
   the Lean oracle across boundary and randomized vectors.
3. **Selective Cert (CompCert / ProofCert):**
   Reserved for small sequential C kernels only where proving the absence of
   C undefined behavior is mandatory. Not currently required for talOS.

## Proof Scope & Requirement Traceability

Every theorem module cites requirement IDs defined in
[docs/REQUIREMENTS.md](../docs/REQUIREMENTS.md) and is enforced to contain
**zero `sorry`**, **zero `admit`**, and **zero custom `axiom`** declarations.

| Module | Tier | Production Source | Requirements | Core Properties Proven |
|---|---|---|---|---|
| `TalosProofs/ProtocolFrame.lean` | Flight + diff | [talOS/protocol/frame.cc](../talOS/protocol/frame.cc) | `REQ-OPS-51`, `REQ-SAFE-07` | MTU bound (`<= 1472` B), encode/decode round-trip, fail-closed rejection on short/bad magic/version/header/oversized/truncated frames |
| `TalosProofs/GatewayHealth.lean` | Flight + diff | [talOS/hardware/gateway_health.cc](../talOS/hardware/gateway_health.cc) | `REQ-OPS-51`, `REQ-SAFE-07`, `REQ-OPS-20` | Fits in UDP frame (`40 + 60 <= 1472`), exact round-trip for known flags, rejects wrong size or unknown flag bits |
| `TalosProofs/RtmsUdpFrame.lean` | Flight + diff | [talOS/rtms_udp/wire.cc](../talOS/rtms_udp/wire.cc) | `REQ-CONTRACT-03`, `REQ-SAFE-07`, `REQ-SAFE-27`, `REQ-RT-06` | Single-MTU (`<= 1472` B) `"TALOSNET"` chunked framing disjoint from `"TALOSRIO"`, exact header/clock/data round-trip, fail-closed rejection on short/oversized/bad-magic/bad-version/malformed-clock frames |
| `TalosProofs/VoltageSafety.lean` | Flight | [talOS/systemcore/voltage_duty_cap.h](../talOS/systemcore/voltage_duty_cap.h) | `REQ-SAFE-07`, `REQ-SAFE-09` | Invalid, non-finite, or `<= 1.0 V` battery fails closed to 0 duty; capped duty stays in `[-1, 1]` with no division by zero |
| `TalosProofs/Safety/TrustGate.lean` | Breeze | [talOS/hardware/gateway.cc](../talOS/hardware/gateway.cc), [talOS/bridge/command_merge.cc](../talOS/bridge/command_merge.cc) | `REQ-SAFE-02`, `REQ-SAFE-07`, `REQ-RT-20` | Any failed enable/commissioning/identity/timeout/ownership gate outputs strictly neutral; single-owner zero delay and bounded coalescing latency |
| `TalosProofs/Safety/FieldOrientedArming.lean` | Breeze | [frc/driver/field_oriented.h](../frc/driver/field_oriented.h), [talOS/teleop/deadband.h](../talOS/teleop/deadband.h) | `REQ-SAFE-02`, `REQ-SAFE-13`, `REQ-SAFE-14` | Non-neutral stick while disarmed outputs zero velocity; returning inside deadband arms in one step; pose lockout alerts and zeros heading hold |
| `TalosProofs/Safety/RtmsConservation.lean` | Breeze | [talOS/rtms/rtms.cc](../talOS/rtms/rtms.cc), [talOS/events/realtime_event_loop.cc](../talOS/events/realtime_event_loop.cc) | `REQ-RT-12`, `REQ-OPS-17` | Across any finite trace, `delivered + dropped = reader_seq <= writer_seq`; overwritten slots never return `.ok` |
| `TalosProofs/Safety/AutoInterlock.lean` | Breeze | [frc/autonomous/match_session.h](../frc/autonomous/match_session.h), [frc/autonomous/routine_runner.h](../frc/autonomous/routine_runner.h) | `REQ-SAFE-02`, `REQ-SAFE-07`, `REQ-SAFE-38`, `REQ-SAFE-41`, `REQ-RT-06` | Spinup/feed flapping preserves latched shot timer until abort; disabled/aborted/idle releases all lanes; feed requires shooter at speed |

## Zero Bazel & Deployment Isolation

`proofs/` intentionally stays completely outside the Bazel build and robot
deployment graph:

- No `BUILD` or `BUILD.bazel` files live under `proofs/`.
- Zero `Mathlib` or external Lean packages are used (`lean-toolchain` pins
  standalone Lean 4), keeping clean builds to a few seconds.
- `bazel build //...`, `bazel test //...`, and robot release bundles never
  invoke `elan` or `lake`.
- CI verifies proofs in a dedicated path-filtered workflow
  ([code-proofs.yaml](../.github/workflows/code-proofs.yaml)) on free
  `ubuntu-latest` runners (zero GCP Spot VM quota).

## Running Locally

Install `elan` (the Lean version manager) once if `lake` is not already in
`$HOME/.elan/bin`:

```sh
curl https://elan.lean-lang.org/elan-init.sh -sSf | sh -s -- -y --default-toolchain none
export PATH="$HOME/.elan/bin:$PATH"
```

Run the full verification suite (Lean kernel build, zero `sorry`/`admit`/`axiom`
scan, `docs/REQUIREMENTS.md` tag check, and C++20 differential conformance):

```sh
bash proofs/check_proofs.sh
```

For quick proof-only checks without compiling the C++20 differential harness:

```sh
bash proofs/check_proofs.sh --skip-diff
```

## When to Update Proofs

Update the corresponding Lean model and run `bash proofs/check_proofs.sh`
whenever modifying:

- Hardware UDP framing or gateway health codecs (`talOS/protocol/**`,
  `talOS/hardware/gateway_health.*`)
- RTMS-over-UDP wire framing (`talOS/rtms_udp/wire.*`)
- Battery-voltage duty capping (`talOS/systemcore/voltage_duty_cap.h`, `talOS/systemcore/phoenix_backend.cc`)
- Gateway/bridge trust gates or command coalescing (`talOS/hardware/gateway*`,
  `talOS/bridge/command_merge*`)
- Field-oriented arming or deadband logic (`frc/driver/field_oriented.h`)
- RTMS overwrite/torn sequence accounting (`talOS/rtms/rtms.cc`)
- Autonomous phase/lane interlocks (`frc/autonomous/match_session.h`)
