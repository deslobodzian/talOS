/-!
# Autonomous Interlock & Shot-Timer Latching Proofs

Formal model and machine-checked safety proofs for:
- `frc/autonomous/match_session.h` (`ActiveTimer`, match progress & abort gating)
- `frc/autonomous/routine_runner.h` (`RunnerPhase`, fail-closed lane release)
- `frc/autonomous/auto_coordinator.cc` (`Phase::SPINUP`, `Phase::FEED`, `Phase::DRIVE`,
  `Phase::ABORTED`, `Phase::IDLE`, shot-timer latching & shooter-gated feed)

## Requirements Verified
- `REQ-SAFE-02`: Disabled ticks never emit non-neutral actuator targets.
- `REQ-SAFE-07`: Fail-closed autonomous target-lane gating — disabled, `Idle`, or
  `Aborted` phases release all actuator target lanes (`drive`, `shooter`, `intake`).
- `REQ-SAFE-38`: Timed feed/intake phases advance only while enabled and cancel
  fail-closed on disable or timeout (`Spinup <-> Feed` flapping cannot reset
  `shot_started` and starve the spinup timeout abort).
- `REQ-SAFE-41`: Target-lane contract — `intake` feed commands are emitted only
  when `enabled ∧ shooter_at_speed ∧ phase = .feed`, and released lanes emit `none`.
- `REQ-RT-06`: Pure, fixed-state, zero-allocation step transition semantics.
-/

namespace TalosProofs.Safety.AutoInterlock

/-- Autonomous routine execution phases (`REQ-SAFE-07`, `REQ-SAFE-38`). -/
inductive AutoPhase where
  | idle
  | spinup
  | feed
  | drive
  | collect
  | done
  | aborted
  deriving DecidableEq, Repr

/-- Target command emitted onto the drivetrain lane. -/
structure DriveTarget where
  vx_mmps : Int
  vy_mmps : Int
  omega_mradps : Int
  deriving DecidableEq, Repr

/-- Target command emitted onto the shooter lane. -/
structure ShooterTarget where
  rpm : Nat
  deriving DecidableEq, Repr

/-- Target command emitted onto the intake/feeder lane. -/
inductive IntakeCommand where
  | collect
  | feed
  deriving DecidableEq, Repr

/-- The three actuator target lanes owned by the autonomous coordinator
    (`none` represents a released lane). -/
structure TargetLanes where
  drive : Option DriveTarget
  shooter : Option ShooterTarget
  intake : Option IntakeCommand
  deriving DecidableEq, Repr

/-- All three target lanes released (`none`). -/
def releasedLanes : TargetLanes :=
  { drive := none, shooter := none, intake := none }

/-- Static timeout and setpoint configuration (milliseconds / RPM). -/
structure AutoConfig where
  spinup_timeout_ms : Nat
  collect_timeout_ms : Nat
  shooter_rpm : Nat
  deriving DecidableEq, Repr

/-- Latched autonomous state machine variables. -/
structure AutoState where
  phase : AutoPhase
  /-- Latched start timestamp (ms) shared across `Spinup` and `Feed`; never reset
      when flapping between `Spinup` and `Feed` (`REQ-SAFE-38`). -/
  shot_started_ms : Option Nat
  /-- Latched start timestamp (ms) for `Collect` bounded timeout (`collect_timeout_ms`). -/
  collect_started_ms : Option Nat
  deriving DecidableEq, Repr

/-- Per-tick sensors, enable state, and completion predicates. -/
structure AutoInput where
  enabled : Bool
  now_ms : Nat
  shooter_at_speed : Bool
  shot_complete : Bool
  drive_complete : Bool
  collect_complete : Bool
  drive_cmd : DriveTarget
  deriving DecidableEq, Repr

/-- Pure state transition for one tick of the autonomous interlock state machine
    (`REQ-SAFE-07`, `REQ-SAFE-38`, `REQ-RT-06`). -/
def stepState (cfg : AutoConfig) (st : AutoState) (inp : AutoInput) : AutoState :=
  if !inp.enabled then
    st
  else
    match st.phase with
    | .idle => st
    | .spinup =>
        let started := st.shot_started_ms.getD inp.now_ms
        if inp.now_ms - started ≥ cfg.spinup_timeout_ms then
          { st with phase := .aborted, shot_started_ms := some started }
        else if inp.shooter_at_speed then
          { st with phase := .feed, shot_started_ms := some started }
        else
          { st with phase := .spinup, shot_started_ms := some started }
    | .feed =>
        let started := st.shot_started_ms.getD inp.now_ms
        if inp.now_ms - started ≥ cfg.spinup_timeout_ms then
          { st with phase := .aborted, shot_started_ms := some started }
        else if inp.shot_complete then
          { st with phase := .drive, shot_started_ms := none }
        else if !inp.shooter_at_speed then
          -- Shooter dipped below speed: return to `Spinup` while preserving
          -- the latched `shot_started_ms`.
          { st with phase := .spinup, shot_started_ms := some started }
        else
          { st with phase := .feed, shot_started_ms := some started }
    | .drive =>
        if inp.drive_complete then
          { st with phase := .collect, collect_started_ms := some inp.now_ms }
        else
          st
    | .collect =>
        let started := st.collect_started_ms.getD inp.now_ms
        if inp.now_ms - started ≥ cfg.collect_timeout_ms then
          { st with phase := .aborted, collect_started_ms := some started }
        else if inp.collect_complete then
          { st with phase := .done, collect_started_ms := none }
        else
          { st with phase := .collect, collect_started_ms := some started }
    | .done => st
    | .aborted => st

/-- Target-lane emission law (`REQ-SAFE-02`, `REQ-SAFE-07`, `REQ-SAFE-38`, `REQ-SAFE-41`). -/
def emitLanes (cfg : AutoConfig) (phase : AutoPhase) (inp : AutoInput) : TargetLanes :=
  if !inp.enabled then
    releasedLanes
  else
    match phase with
    | .idle => releasedLanes
    | .aborted => releasedLanes
    | .done => releasedLanes
    | .spinup =>
        { drive := none
          shooter := some { rpm := cfg.shooter_rpm }
          intake := none }
    | .feed =>
        { drive := none
          shooter := some { rpm := cfg.shooter_rpm }
          intake := if inp.shooter_at_speed then some .feed else none }
    | .drive =>
        { drive := some inp.drive_cmd
          shooter := none
          intake := none }
    | .collect =>
        { drive := none
          shooter := none
          intake := some .collect }

/-- Combined autonomous step: advances state first, then emits lanes for the
    resulting phase (so an abort or speed dip releases lanes on the same tick). -/
def stepAuto (cfg : AutoConfig) (st : AutoState) (inp : AutoInput) :
    AutoState × TargetLanes :=
  let next := stepState cfg st inp
  (next, emitLanes cfg next.phase inp)

/-- Applies a finite sequence of enabled/disabled inputs to `stepState`. -/
def runTrace (cfg : AutoConfig) (st : AutoState) (trace : List AutoInput) : AutoState :=
  trace.foldl (stepState cfg) st

/-- Helper: a single non-completing enabled tick in `Spinup` or `Feed` preserves
    `shot_started_ms = some t0` and stays within `{.spinup, .feed, .aborted}`. -/
theorem spinup_feed_step_preserves_shot_started
    (cfg : AutoConfig) (st : AutoState) (inp : AutoInput) (t0 : Nat)
    (h_phase : st.phase = .spinup ∨ st.phase = .feed)
    (h_latched : st.shot_started_ms = some t0)
    (h_en : inp.enabled = true)
    (h_not_done : inp.shot_complete = false) :
    let next := stepState cfg st inp
    next.shot_started_ms = some t0 ∧
    (next.phase = .spinup ∨ next.phase = .feed ∨ next.phase = .aborted) := by
  unfold stepState
  rcases h_phase with hp | hp
  · simp only [h_en, Bool.not_true, Bool.false_eq_true, ↓reduceIte, hp, h_latched,
      Option.getD_some]
    split
    · exact ⟨rfl, Or.inr (Or.inr rfl)⟩
    · split
      · exact ⟨rfl, Or.inr (Or.inl rfl)⟩
      · exact ⟨rfl, Or.inl rfl⟩
  · simp only [h_en, Bool.not_true, Bool.false_eq_true, ↓reduceIte, hp, h_latched,
      Option.getD_some, h_not_done]
    split
    · exact ⟨rfl, Or.inr (Or.inr rfl)⟩
    · split
      · exact ⟨rfl, Or.inl rfl⟩
      · exact ⟨rfl, Or.inr (Or.inl rfl)⟩

/-- Helper: across an arbitrary finite trace of enabled, non-completing ticks
    (including arbitrary `Spinup <-> Feed` flapping as `shooter_at_speed` toggles),
    `shot_started_ms` stays latched at `some t0` and `phase` remains in
    `{.spinup, .feed, .aborted}`. -/
theorem spinup_feed_trace_preserves_shot_started
    (cfg : AutoConfig) (st : AutoState) (trace : List AutoInput) (t0 : Nat)
    (h_phase : st.phase = .spinup ∨ st.phase = .feed ∨ st.phase = .aborted)
    (h_latched : st.shot_started_ms = some t0)
    (h_trace : ∀ inp ∈ trace, inp.enabled = true ∧ inp.shot_complete = false) :
    let final := runTrace cfg st trace
    final.shot_started_ms = some t0 ∧
    (final.phase = .spinup ∨ final.phase = .feed ∨ final.phase = .aborted) := by
  induction trace generalizing st with
  | nil =>
      exact ⟨h_latched, h_phase⟩
  | cons inp rest ih =>
      have ⟨h_en, h_not_done⟩ := h_trace inp (by simp)
      have h_rest : ∀ x ∈ rest, x.enabled = true ∧ x.shot_complete = false :=
        fun x hx => h_trace x (by simp [hx])
      rcases h_phase with hp | hp | hp
      · have ⟨h_l', h_p'⟩ :=
          spinup_feed_step_preserves_shot_started cfg st inp t0 (Or.inl hp)
            h_latched h_en h_not_done
        exact ih (stepState cfg st inp) h_p' h_l' h_rest
      · have ⟨h_l', h_p'⟩ :=
          spinup_feed_step_preserves_shot_started cfg st inp t0 (Or.inr hp)
            h_latched h_en h_not_done
        exact ih (stepState cfg st inp) h_p' h_l' h_rest
      · have h_ab : stepState cfg st inp = st := by
          simp [stepState, h_en, hp]
        rw [runTrace, List.foldl_cons, h_ab]
        exact ih st (Or.inr (Or.inr hp)) h_latched h_rest

/-- `REQ-SAFE-38`: Transitioning `Spinup <-> Feed` across any arbitrary flapping
    trace preserves `shot_started_ms = some t0`, so as soon as a tick arrives with
    `now_ms - t0 ≥ cfg.spinup_timeout_ms`, the machine deterministically transitions
    to (or remains in) `.aborted`. -/
theorem spinup_feed_flap_cannot_reset_shot_started
    (cfg : AutoConfig) (st : AutoState) (flap_trace : List AutoInput)
    (final_inp : AutoInput) (t0 : Nat)
    (h_phase : st.phase = .spinup ∨ st.phase = .feed)
    (h_latched : st.shot_started_ms = some t0)
    (h_flap : ∀ inp ∈ flap_trace, inp.enabled = true ∧ inp.shot_complete = false)
    (h_en : final_inp.enabled = true)
    (h_timeout : final_inp.now_ms - t0 ≥ cfg.spinup_timeout_ms) :
    let mid := runTrace cfg st flap_trace
    let next := stepState cfg mid final_inp
    mid.shot_started_ms = some t0 ∧ next.phase = .aborted := by
  have ⟨h_mid_latched, h_mid_phase⟩ :=
    spinup_feed_trace_preserves_shot_started cfg st flap_trace t0
      (match h_phase with
       | Or.inl h => Or.inl h
       | Or.inr h => Or.inr (Or.inl h))
      h_latched h_flap
  refine ⟨h_mid_latched, ?_⟩
  unfold stepState
  rcases h_mid_phase with hp | hp | hp
  · simp [h_en, hp, h_mid_latched, h_timeout]
  · simp [h_en, hp, h_mid_latched, h_timeout]
  · simp [h_en, hp]

/-- `REQ-SAFE-38`: Bounded `Collect` timeout — if `now_ms - t0 ≥ cfg.collect_timeout_ms`
    while enabled in `.collect`, the machine transitions to `.aborted`. -/
theorem collect_timeout_aborts
    (cfg : AutoConfig) (st : AutoState) (inp : AutoInput) (t0 : Nat)
    (h_phase : st.phase = .collect)
    (h_latched : st.collect_started_ms = some t0)
    (h_en : inp.enabled = true)
    (h_timeout : inp.now_ms - t0 ≥ cfg.collect_timeout_ms) :
    (stepState cfg st inp).phase = .aborted := by
  simp [stepState, h_en, h_phase, h_latched, h_timeout]

/-- `REQ-SAFE-02`, `REQ-SAFE-07`, `REQ-SAFE-41`: Whenever `!enabled ∨ phase = .aborted ∨ phase = .idle`,
    all three target lanes (`drive`, `shooter`, `intake`) are released (`none`). -/
theorem aborted_or_disabled_releases_all_lanes
    (cfg : AutoConfig) (phase : AutoPhase) (inp : AutoInput)
    (h : inp.enabled = false ∨ phase = .aborted ∨ phase = .idle) :
    let lanes := emitLanes cfg phase inp
    lanes.drive = none ∧ lanes.shooter = none ∧ lanes.intake = none := by
  unfold emitLanes releasedLanes
  rcases h with h_dis | h_ab | h_idle
  · simp [h_dis]
  · cases inp.enabled <;> simp [h_ab]
  · cases inp.enabled <;> simp [h_idle]

/-- `REQ-SAFE-38`, `REQ-SAFE-41`: An intake `.feed` command is emitted ONLY
    when `enabled = true ∧ shooter_at_speed = true ∧ phase = .feed`. -/
theorem feed_requires_shooter_at_speed
    (cfg : AutoConfig) (phase : AutoPhase) (inp : AutoInput)
    (h_feed : (emitLanes cfg phase inp).intake = some .feed) :
    inp.enabled = true ∧ inp.shooter_at_speed = true ∧ phase = .feed := by
  unfold emitLanes releasedLanes at h_feed
  cases h_en : inp.enabled
  · simp [h_en] at h_feed
  · cases phase <;> simp [h_en] at h_feed
    cases h_spd : inp.shooter_at_speed <;> simp [h_spd] at h_feed
    exact ⟨rfl, rfl, rfl⟩

end TalosProofs.Safety.AutoInterlock
