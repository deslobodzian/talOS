/-!
# Hardware Gateway & Bridge Trust Gate Proofs

Formal model and machine-checked safety proofs for:
- `talOS/hardware/gateway.cc` (`Gateway::Accept`, `Gateway::Tick`)
- `talOS/bridge/command_merge.cc` (`HardwareNode::Impl::MergeAndPublishCommands`,
  `HardwareNode::Impl::CommandDueUs`)
- `talOS/bridge/node.h` (`HardwareNode::kCommandCoalesceWindowUs = 1500`)

## Requirements Verified
- `REQ-SAFE-02`: Disabled or uncommissioned robots never actuate outputs.
- `REQ-SAFE-07`: Fail-closed hardware trust gating across identity, epoch,
  ownership, and owner-timeout boundaries.
- `REQ-RT-20`: Bounded multi-owner UDP TX coalescing (`kCommandCoalesceWindowUs = 1500` us)
  with zero added delay on single-owner or edge transitions and no starvation.
-/

namespace TalosProofs.Safety.TrustGate

/-- Multi-owner UDP command coalescing window in microseconds
    (`HardwareNode::kCommandCoalesceWindowUs` in `talOS/bridge/node.h`, `REQ-RT-20`). -/
def kCommandCoalesceWindowUs : Nat := 1500

/-- Trust-gate predicates evaluated across the bridge (`HasRequestIdentity`,
    `OwnsRequestDevices`, `MergeOwner::Expire`) and gateway (`Gateway::Accept`,
    `Gateway::Tick`). -/
structure TrustGateInput where
  enabled : Bool
  commissioned : Bool
  boot_match : Bool
  config_match : Bool
  epoch_match : Bool
  owner_timed_out : Bool
  owns_device : Bool
  deriving DecidableEq, Repr

/-- Abstract actuator command emitted on the hardware boundary. -/
inductive EmittedCommand where
  | neutral
  | drive (demand : Int)
  deriving DecidableEq, Repr

/-- Combined fail-closed trust predicate (`REQ-SAFE-02`, `REQ-SAFE-07`).
    Every gate must hold simultaneously; failure of any single gate neutralizes output. -/
def trustGatePasses (g : TrustGateInput) : Bool :=
  g.enabled && g.commissioned && g.boot_match && g.config_match &&
    g.epoch_match && !g.owner_timed_out && g.owns_device

/-- Emits `requested` only when all trust gates pass; otherwise forces `.neutral`. -/
def gateCommand (g : TrustGateInput) (requested : EmittedCommand) : EmittedCommand :=
  if trustGatePasses g then requested else .neutral

/-- `REQ-SAFE-02`, `REQ-SAFE-07`: If ANY trust gate fails
    (`!enabled ∨ !commissioned ∨ !boot_match ∨ !config_match ∨ !epoch_match ∨
    owner_timed_out ∨ !owns_device`), the emitted command is strictly `.neutral`. -/
theorem disabled_or_untrusted_always_neutral
    (g : TrustGateInput) (req : EmittedCommand)
    (h_fail :
      g.enabled = false ∨
      g.commissioned = false ∨
      g.boot_match = false ∨
      g.config_match = false ∨
      g.epoch_match = false ∨
      g.owner_timed_out = true ∨
      g.owns_device = false) :
    gateCommand g req = .neutral := by
  unfold gateCommand trustGatePasses
  rcases h_fail with h | h | h | h | h | h | h <;> simp [h]

/-- `REQ-SAFE-02`, `REQ-SAFE-07`: Converse — emitting any non-neutral drive demand
    requires every single trust gate to pass. -/
theorem drive_command_requires_all_gates
    (g : TrustGateInput) (req : EmittedCommand) (d : Int)
    (h_drive : gateCommand g req = .drive d) :
    g.enabled = true ∧
    g.commissioned = true ∧
    g.boot_match = true ∧
    g.config_match = true ∧
    g.epoch_match = true ∧
    g.owner_timed_out = false ∧
    g.owns_device = true := by
  unfold gateCommand trustGatePasses at h_drive
  cases h_en : g.enabled <;>
  cases h_co : g.commissioned <;>
  cases h_bo : g.boot_match <;>
  cases h_cf : g.config_match <;>
  cases h_ep : g.epoch_match <;>
  cases h_to : g.owner_timed_out <;>
  cases h_ow : g.owns_device <;>
  simp [h_en, h_co, h_bo, h_cf, h_ep, h_to, h_ow] at h_drive ⊢

/-- Snapshot of bridge TX coalescing state for `HardwareNode::Impl::CommandDueUs`
    (`talOS/bridge/command_merge.cc`, `REQ-RT-20`). -/
structure CoalesceState where
  have_last_sent : Bool
  owner_expired_since_send : Bool
  changed : Bool
  gateway_ready : Bool
  active_owner_count : Nat
  all_active_observed_current : Bool
  last_send_us : Nat
  heartbeat_us : Nat
  coalesce_pending_since_us : Option Nat
  deriving DecidableEq, Repr

/-- Exact model of `HardwareNode::Impl::CommandDueUs(now_us)` (`talOS/bridge/command_merge.cc`).
    Computes the earliest microsecond timestamp at which the merged command is due on the wire. -/
def commandDueUs (s : CoalesceState) (now_us : Nat) : Nat :=
  if !s.have_last_sent || s.owner_expired_since_send then
    now_us
  else
    let heartbeat_due_us := s.last_send_us + s.heartbeat_us
    if !s.changed then
      heartbeat_due_us
    else if !s.gateway_ready then
      now_us
    else if s.active_owner_count ≤ 1 || s.all_active_observed_current then
      now_us
    else
      let pending_since_us := s.coalesce_pending_since_us.getD now_us
      let coalesce_due_us := pending_since_us + kCommandCoalesceWindowUs
      min coalesce_due_us heartbeat_due_us

/-- `REQ-RT-20`: Single active owner (with a changed command), first send (`!have_last_sent`),
    owner expiration edge (`owner_expired_since_send`), or full multi-owner convergence
    (`all_active_observed_current`) incurs zero coalescing delay (`due_us = now_us`). -/
theorem single_owner_or_edge_zero_coalesce_delay
    (s : CoalesceState) (now_us : Nat)
    (h_immediate :
      s.have_last_sent = false ∨
      s.owner_expired_since_send = true ∨
      (s.changed = true ∧ (s.active_owner_count ≤ 1 ∨ s.all_active_observed_current = true))) :
    commandDueUs s now_us = now_us := by
  unfold commandDueUs
  rcases h_immediate with h_first | h_exp | ⟨h_chg, h_fast⟩
  · simp [h_first]
  · simp [h_exp]
  · cases h_have : s.have_last_sent
    · simp
    · cases h_exp : s.owner_expired_since_send
      · cases h_ready : s.gateway_ready
        · simp [h_chg]
        · rcases h_fast with h_one | h_all
          · simp [h_chg, h_one]
          · simp [h_chg, h_all]
      · simp

/-- `REQ-RT-20`: For any pending multi-owner command recorded at `first_pending_us`,
    the transmit deadline is bounded above by `first_pending_us + 1500` us
    (`kCommandCoalesceWindowUs`), guaranteeing bounded latency and preventing starvation. -/
theorem coalesce_deadline_bounded
    (s : CoalesceState) (now_us first_pending_us : Nat)
    (h_have : s.have_last_sent = true)
    (h_no_exp : s.owner_expired_since_send = false)
    (h_changed : s.changed = true)
    (h_ready : s.gateway_ready = true)
    (h_multi : s.active_owner_count > 1)
    (h_staggered : s.all_active_observed_current = false)
    (h_pending : s.coalesce_pending_since_us = some first_pending_us) :
    commandDueUs s now_us ≤ first_pending_us + 1500 := by
  unfold commandDueUs kCommandCoalesceWindowUs
  have h_not_le : ¬(s.active_owner_count ≤ 1) := Nat.not_le_of_gt h_multi
  simp only [h_have, Bool.not_true, h_no_exp, Bool.or_false, Bool.false_eq_true, ↓reduceIte,
    h_changed, h_ready, h_not_le, h_staggered, decide_false, h_pending, Option.getD_some]
  exact Nat.min_le_left _ _

/-- `REQ-RT-20`: Once `now_us` reaches `first_pending_us + 1500`, the pending
    multi-owner command is guaranteed due (`commandDueUs s now_us ≤ now_us`),
    so coalescing can never starve transmission. -/
theorem coalesce_never_starves
    (s : CoalesceState) (now_us first_pending_us : Nat)
    (h_have : s.have_last_sent = true)
    (h_no_exp : s.owner_expired_since_send = false)
    (h_changed : s.changed = true)
    (h_ready : s.gateway_ready = true)
    (h_multi : s.active_owner_count > 1)
    (h_staggered : s.all_active_observed_current = false)
    (h_pending : s.coalesce_pending_since_us = some first_pending_us)
    (h_elapsed : first_pending_us + 1500 ≤ now_us) :
    commandDueUs s now_us ≤ now_us := by
  have h_bound :=
    coalesce_deadline_bounded s now_us first_pending_us
      h_have h_no_exp h_changed h_ready h_multi h_staggered h_pending
  exact Nat.le_trans h_bound h_elapsed

end TalosProofs.Safety.TrustGate
