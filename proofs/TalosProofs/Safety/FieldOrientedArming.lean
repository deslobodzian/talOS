/-!
# Field-Oriented Drive Arming & Heading Lockout Proofs

Formal model and machine-checked safety proofs for:
- `frc/driver/field_oriented.h` (`driver::FieldOrientedFrame`, `DriveFrame::kWaitingForNeutral`)
- `frc/driver/heading_hold.h` (`driver::HeadingHold`)
- `talOS/teleop/deadband.h` (`talos::teleop::Deadband`, `talos::teleop::ArmingNeutral`)

## Requirements Verified
- `REQ-SAFE-02`: Unarmed / waiting-for-neutral states never emit chassis motion.
- `REQ-SAFE-13`: Invalid or unlocalized heading raises `alert_warning_heading_lockout`
  and disables heading-hold actuation, without silently reinterpreting held sticks.
- `REQ-SAFE-14`: Operator arming requires returning sticks inside `deadband_frac`
  and recovers cleanly in one step once sticks are neutral and pose is valid.
-/

namespace TalosProofs.Safety.FieldOrientedArming

/-- Fixed-point scale representing full stick deflection (`1.0` = `1000`). -/
def kStickScale : Nat := 1000

/-- States of the safe field-oriented arming & heading-lockout machine. -/
inductive FrameState where
  | WaitingForNeutral
  | Armed
  | HeadingLockedOut
  deriving DecidableEq, Repr

/-- Per-tick operator and localization inputs (scaled integer units). -/
structure DriveInput where
  /-- Scaled stick translation magnitude (`0..1000`). -/
  stick_mag : Nat
  /-- Scaled deadband threshold (`deadband_frac * kStickScale`, valid in `[0, 1000)`). -/
  deadband_scaled : Nat
  /-- Requested translational velocities (scaled mm/s). -/
  vx_req : Int
  vy_req : Int
  /-- Requested heading-hold angular velocity (scaled mrad/s). -/
  heading_hold_omega_req : Int
  /-- Whether robot pose / heading is localized, fresh, and finite. -/
  pose_valid : Bool
  deriving DecidableEq, Repr

/-- Output of one evaluation step of `FieldOrientedFrame`. -/
structure StepOutput where
  next_state : FrameState
  vx_out : Int
  vy_out : Int
  heading_hold_omega_out : Int
  heading_hold_active : Bool
  alert_warning_heading_lockout : Bool
  deriving DecidableEq, Repr

/-- Neutrality predicate mirroring `talos::teleop::ArmingNeutral` (`talOS/teleop/deadband.h`):
    deadband must lie strictly below full scale and stick magnitude must lie inside it. -/
def isStickNeutral (stick_mag deadband_scaled : Nat) : Bool :=
  decide (deadband_scaled < kStickScale ∧ stick_mag ≤ deadband_scaled)

/-- One deterministic evaluation step of the field-oriented arming and heading-lockout
    state machine (`REQ-SAFE-02`, `REQ-SAFE-13`, `REQ-SAFE-14`). -/
def stepFrame (state : FrameState) (inp : DriveInput) : StepOutput :=
  let neutral := isStickNeutral inp.stick_mag inp.deadband_scaled
  match state with
  | .WaitingForNeutral =>
      if !inp.pose_valid then
        { next_state := if neutral then .HeadingLockedOut else .WaitingForNeutral
          vx_out := 0
          vy_out := 0
          heading_hold_omega_out := 0
          heading_hold_active := false
          alert_warning_heading_lockout := true }
      else if neutral then
        -- Neutral stick with valid pose arms in 1 step; the arming tick itself
        -- emits zero velocity (`REQ-SAFE-14`).
        { next_state := .Armed
          vx_out := 0
          vy_out := 0
          heading_hold_omega_out := 0
          heading_hold_active := false
          alert_warning_heading_lockout := false }
      else
        { next_state := .WaitingForNeutral
          vx_out := 0
          vy_out := 0
          heading_hold_omega_out := 0
          heading_hold_active := false
          alert_warning_heading_lockout := false }
  | .Armed =>
      if !inp.pose_valid then
        { next_state := .HeadingLockedOut
          vx_out := 0
          vy_out := 0
          heading_hold_omega_out := 0
          heading_hold_active := false
          alert_warning_heading_lockout := true }
      else
        { next_state := .Armed
          vx_out := if neutral then 0 else inp.vx_req
          vy_out := if neutral then 0 else inp.vy_req
          heading_hold_omega_out := inp.heading_hold_omega_req
          heading_hold_active := true
          alert_warning_heading_lockout := false }
  | .HeadingLockedOut =>
      if !inp.pose_valid then
        { next_state := .HeadingLockedOut
          vx_out := 0
          vy_out := 0
          heading_hold_omega_out := 0
          heading_hold_active := false
          alert_warning_heading_lockout := true }
      else if neutral then
        { next_state := .Armed
          vx_out := 0
          vy_out := 0
          heading_hold_omega_out := 0
          heading_hold_active := false
          alert_warning_heading_lockout := false }
      else
        -- Pose recovered while stick was still held: must return to neutral
        -- before field-frame translation resumes (`frc/driver/field_oriented.h`).
        { next_state := .WaitingForNeutral
          vx_out := 0
          vy_out := 0
          heading_hold_omega_out := 0
          heading_hold_active := false
          alert_warning_heading_lockout := false }

/-- `REQ-SAFE-02`, `REQ-SAFE-14`: While in `WaitingForNeutral`, any non-neutral
    stick input outputs strictly `0` velocity and keeps the machine in
    `WaitingForNeutral`. -/
theorem waiting_for_neutral_never_outputs_motion
    (inp : DriveInput)
    (h_non_neutral : isStickNeutral inp.stick_mag inp.deadband_scaled = false) :
    let out := stepFrame .WaitingForNeutral inp
    out.vx_out = 0 ∧ out.vy_out = 0 ∧ out.next_state = .WaitingForNeutral := by
  unfold stepFrame
  cases inp.pose_valid <;> simp [h_non_neutral]

/-- `REQ-SAFE-14`: Returning sticks inside the valid deadband with a valid pose
    transitions to `Armed` in 1 step from any state (no permanent deadlock). -/
theorem neutral_stick_arms_in_one_step
    (state : FrameState) (inp : DriveInput)
    (h_db : inp.deadband_scaled < kStickScale)
    (h_mag : inp.stick_mag ≤ inp.deadband_scaled)
    (h_pose : inp.pose_valid = true) :
    (stepFrame state inp).next_state = .Armed := by
  have h_neutral : isStickNeutral inp.stick_mag inp.deadband_scaled = true := by
    unfold isStickNeutral
    simp [h_db, h_mag]
  unfold stepFrame
  cases state <;> simp [h_neutral, h_pose]

/-- `REQ-SAFE-13`: Whenever pose/heading is invalid or unlocalized (`pose_valid = false`),
    `alert_warning_heading_lockout` is raised (`true`) and heading-hold output is
    disabled (`heading_hold_active = false`, `heading_hold_omega_out = 0`). -/
theorem lockout_raises_alert_and_zeros_heading_hold
    (state : FrameState) (inp : DriveInput)
    (h_invalid : inp.pose_valid = false) :
    let out := stepFrame state inp
    out.alert_warning_heading_lockout = true ∧
    out.heading_hold_active = false ∧
    out.heading_hold_omega_out = 0 := by
  unfold stepFrame
  cases state <;> simp [h_invalid]

/-- `REQ-SAFE-13`, `REQ-SAFE-14`: Recovering a valid pose from `HeadingLockedOut`
    while the stick is held outside deadband never emits motion and transitions
    to `WaitingForNeutral` until the operator releases the stick. -/
theorem lockout_recovery_with_held_stick_waits_for_neutral
    (inp : DriveInput)
    (h_pose : inp.pose_valid = true)
    (h_non_neutral : isStickNeutral inp.stick_mag inp.deadband_scaled = false) :
    let out := stepFrame .HeadingLockedOut inp
    out.next_state = .WaitingForNeutral ∧ out.vx_out = 0 ∧ out.vy_out = 0 := by
  unfold stepFrame
  simp [h_pose, h_non_neutral]

end TalosProofs.Safety.FieldOrientedArming
