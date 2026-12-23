/-
Formal voltage-safety specification and proofs for `VoltageDutyCap()` and
battery-health debouncing in `talOS/systemcore/voltage_duty_cap.h` and
`talOS/systemcore/phoenix_backend.cc`.

Requirement traceability:
- `REQ-SAFE-07`: Fail-closed output gating — when battery voltage is invalid,
  non-finite, or `≤ 1.0 V` (`kMinValidBatteryV`), `VoltageDutyCap` returns `0`
  and duty-cycle output is forced to `0` (never dividing by zero or amplifying
  output on a dead/glitching ADC reading).
- `REQ-SAFE-09`: Mode-boundary and actuation safety — every computed duty cap
  remains within `[0, 1]` and every capped duty remains within `[-1, 1]` and
  within `[-cap, cap]`, while sustained invalid battery reads debounce to
  fail-closed zero within `kBatteryInvalidDebounceTicks = 5` (25 ms at 200 Hz).

Fixed-point representation (Flight-tier exact integer model):
- Voltages are scaled in millivolts (`1.0 V = 1000 mV`).
- Duty cycles are scaled in permille (`1.0 = 1000`, unit interval `[-1, 1]` is `[-1000, 1000]`).
- IEEE-754 finiteness (`std::isfinite`) is modeled explicitly via `isFinite : Bool`.
-/

namespace TalosProofs.VoltageSafety

/-- Unit scale for voltages (mV per V) and duty cycle (permille per unit duty). -/
def kUnitScale : Int := 1000

/-- Minimum valid battery voltage (`1.0 V = 1000 mV`), matching `kMinValidBatteryV = 1.0`. -/
def kMinValidBatteryMv : Int := 1000

/-- RoboRIO poll period in milliseconds (200 Hz). -/
def kBatteryPollPeriodMs : Nat := 5

/-- Invalid-battery debounce window in milliseconds. -/
def kBatteryInvalidDebounceMs : Nat := 25

/-- Consecutive invalid/low battery reads before fail-closed invalidation (`25 / 5 = 5`). -/
def kBatteryInvalidDebounceTicks : Nat := kBatteryInvalidDebounceMs / kBatteryPollPeriodMs

/-- Explicitly finiteness-guarded scaled integer value (models `double` + `std::isfinite`). -/
structure GuardedValue where
  isFinite : Bool
  value : Int
  deriving DecidableEq, Repr, BEq

/-- Battery telemetry reading combining validity, finiteness, and millivolt reading. -/
structure BatterySample where
  valid : Bool
  isFinite : Bool
  voltageMv : Int
  deriving DecidableEq, Repr, BEq

/-- Clamp `x` to the closed interval `[lo, hi]`. -/
def clampInt (x lo hi : Int) : Int :=
  if x < lo then lo
  else if x > hi then hi
  else x

/-- Predicate characterizing when `battery` is valid, finite, and strictly above `1.0 V`. -/
def batteryActive (battery : BatterySample) : Bool :=
  battery.valid && battery.isFinite && decide (battery.voltageMv > kMinValidBatteryMv)

/-- Exact fixed-point model of `VoltageDutyCap(max_voltage, battery_v)` from
    `talOS/systemcore/voltage_duty_cap.h`:
    - Fails closed (`0`) if `battery` is invalid, non-finite, or `≤ 1.0 V` (`1000 mV`),
      or if `maxVoltage` is non-finite.
    - Otherwise returns `clamp((maxVoltageMv * 1000) / batteryMv, 0, 1000)`. -/
def voltageDutyCap (maxVoltage : GuardedValue) (battery : BatterySample) : Int :=
  if !batteryActive battery || !maxVoltage.isFinite then
    0
  else
    clampInt ((maxVoltage.value * kUnitScale) / battery.voltageMv) 0 kUnitScale

/-- Exact model of `DutyCycleOut` clamping in `PhoenixBackend::Apply`:
    - Non-finite demand is neutralized (`0`, matching `MotorRequestAllowed`).
    - Otherwise `clamp(demand, -cap, cap)` where `cap = voltageDutyCap maxVoltage battery`. -/
def cappedDuty (demand : GuardedValue) (maxVoltage : GuardedValue)
    (battery : BatterySample) : Int :=
  if !demand.isFinite then
    0
  else
    let cap := voltageDutyCap maxVoltage battery
    clampInt demand.value (-cap) cap

-- ============================================================================
-- Battery debounce state machine (`PhoenixBackend::Read`, lines 196-219)
-- ============================================================================

/-- Persistent battery debounce state inside `PhoenixBackend`. -/
structure BatteryDebounceState where
  invalidTicks : Nat := 0
  lastBatteryMv : Int := 0
  healthValid : Bool := false
  deriving DecidableEq, Repr, BEq

/-- One 200 Hz tick of the battery debounce filter in `PhoenixBackend::Read`. -/
def stepBatteryDebounce (s : BatteryDebounceState) (sample : GuardedValue) :
    BatteryDebounceState :=
  if sample.isFinite && decide (sample.value > kMinValidBatteryMv) then
    { invalidTicks := 0
      lastBatteryMv := sample.value
      healthValid := true }
  else
    let nextTicks :=
      if s.invalidTicks < kBatteryInvalidDebounceTicks then
        s.invalidTicks + 1
      else
        s.invalidTicks
    if nextTicks ≥ kBatteryInvalidDebounceTicks ||
       !decide (s.lastBatteryMv > kMinValidBatteryMv) then
      { invalidTicks := nextTicks
        lastBatteryMv := 0
        healthValid := false }
    else
      { invalidTicks := nextTicks
        lastBatteryMv := s.lastBatteryMv
        healthValid := true }

/-- Convert the debounced battery state into the `BatterySample` passed to `voltageDutyCap`. -/
def BatteryDebounceState.toSample (s : BatteryDebounceState) : BatterySample :=
  { valid := s.healthValid
    isFinite := true
    voltageMv := s.lastBatteryMv }

-- ============================================================================
-- Helper lemmas for `clampInt`
-- ============================================================================

theorem clampInt_bounds (x lo hi : Int) (h : lo ≤ hi) :
    lo ≤ clampInt x lo hi ∧ clampInt x lo hi ≤ hi := by
  unfold clampInt
  split
  · omega
  · split <;> omega

theorem clampInt_zero (x : Int) : clampInt x 0 0 = 0 := by
  unfold clampInt
  split
  · rfl
  · split <;> omega

-- ============================================================================
-- Machine-checked voltage-safety theorems (REQ-SAFE-07, REQ-SAFE-09)
-- ============================================================================

/-- Whenever `batteryActive battery = true`, the divisor `battery.voltageMv`
    is strictly greater than `1000` (hence strictly positive: division by zero
    is statically impossible). -/
theorem divisor_strictly_positive_when_active (battery : BatterySample)
    (h : batteryActive battery = true) :
    battery.voltageMv > kMinValidBatteryMv ∧ battery.voltageMv > 0 := by
  simp only [batteryActive, Bool.and_eq_true, decide_eq_true_eq] at h
  have hgt : battery.voltageMv > kMinValidBatteryMv := h.2
  have hpos : battery.voltageMv > 0 := by unfold kMinValidBatteryMv at hgt; omega
  exact ⟨hgt, hpos⟩

/-- Fail-closed (`REQ-SAFE-07`): an invalid, non-finite, or `≤ 1.0 V` battery
    reading always yields `voltageDutyCap = 0` AND `cappedDuty = 0`. -/
theorem invalid_or_low_battery_fails_closed
    (demand maxVoltage : GuardedValue) (battery : BatterySample)
    (hbad : battery.valid = false ∨ battery.isFinite = false ∨
            battery.voltageMv ≤ kMinValidBatteryMv) :
    voltageDutyCap maxVoltage battery = 0 ∧
    cappedDuty demand maxVoltage battery = 0 := by
  have hact : batteryActive battery = false := by
    unfold batteryActive
    rcases hbad with h1 | h2 | h3
    · simp [h1]
    · simp [h2]
    · have hng : ¬ (battery.voltageMv > kMinValidBatteryMv) := by omega
      simp [hng]
  have hcap : voltageDutyCap maxVoltage battery = 0 := by
    simp [voltageDutyCap, hact]
  refine ⟨hcap, ?_⟩
  unfold cappedDuty
  split
  · rfl
  · simp [hcap, clampInt_zero]

/-- Fail-closed: non-finite `maxVoltage` yields `0` cap and `0` duty. -/
theorem nonfinite_max_voltage_fails_closed
    (demand maxVoltage : GuardedValue) (battery : BatterySample)
    (hbad : maxVoltage.isFinite = false) :
    voltageDutyCap maxVoltage battery = 0 ∧
    cappedDuty demand maxVoltage battery = 0 := by
  have hcap : voltageDutyCap maxVoltage battery = 0 := by
    simp [voltageDutyCap, hbad]
  refine ⟨hcap, ?_⟩
  unfold cappedDuty
  split
  · rfl
  · simp [hcap, clampInt_zero]

/-- Fail-closed: non-finite demand yields `0` duty. -/
theorem nonfinite_demand_fails_closed
    (demand maxVoltage : GuardedValue) (battery : BatterySample)
    (hbad : demand.isFinite = false) :
    cappedDuty demand maxVoltage battery = 0 := by
  simp [cappedDuty, hbad]

/-- `voltageDutyCap` is always within `[0, 1]` (`[0, kUnitScale]`). -/
theorem voltage_duty_cap_within_unit_bounds
    (maxVoltage : GuardedValue) (battery : BatterySample) :
    0 ≤ voltageDutyCap maxVoltage battery ∧
    voltageDutyCap maxVoltage battery ≤ kUnitScale := by
  unfold voltageDutyCap
  split
  · unfold kUnitScale; omega
  · exact clampInt_bounds _ 0 kUnitScale (by decide)

/-- Unit-bounds safety (`REQ-SAFE-07`, `REQ-SAFE-09`): `cappedDuty` is always
    within `[-1, 1]` (`[-kUnitScale, kUnitScale]`) and within `[-cap, cap]`,
    with the divisor strictly positive whenever division occurs. -/
theorem capped_duty_within_unit_bounds
    (demand maxVoltage : GuardedValue) (battery : BatterySample) :
    -kUnitScale ≤ cappedDuty demand maxVoltage battery ∧
    cappedDuty demand maxVoltage battery ≤ kUnitScale ∧
    -(voltageDutyCap maxVoltage battery) ≤ cappedDuty demand maxVoltage battery ∧
    cappedDuty demand maxVoltage battery ≤ voltageDutyCap maxVoltage battery := by
  have ⟨hcap_lo, hcap_hi⟩ := voltage_duty_cap_within_unit_bounds maxVoltage battery
  unfold cappedDuty
  split
  · refine ⟨?_, ?_, ?_, ?_⟩ <;> (unfold kUnitScale at *; omega)
  · dsimp only
    have ⟨hd_lo, hd_hi⟩ :=
      clampInt_bounds demand.value (-(voltageDutyCap maxVoltage battery))
        (voltageDutyCap maxVoltage battery) (by omega)
    refine ⟨by omega, by omega, hd_lo, hd_hi⟩

/-- Effective voltage bound: for valid non-negative `maxVoltage ≤ battery`,
    the integer-floored duty cap never commands more than `maxVoltage`. -/
theorem capped_voltage_respects_max_voltage
    (maxVoltage : GuardedValue) (battery : BatterySample)
    (hfin : maxVoltage.isFinite = true)
    (hnn : 0 ≤ maxVoltage.value)
    (hact : batteryActive battery = true)
    (hle : maxVoltage.value ≤ battery.voltageMv) :
    voltageDutyCap maxVoltage battery * battery.voltageMv ≤
      maxVoltage.value * kUnitScale := by
  have ⟨_, hpos⟩ := divisor_strictly_positive_when_active battery hact
  have hdiv_nn : 0 ≤ (maxVoltage.value * kUnitScale) / battery.voltageMv := by
    apply Int.ediv_nonneg
    · have : (0 : Int) ≤ kUnitScale := by decide
      exact Int.mul_nonneg hnn this
    · omega
  have hdiv_le : (maxVoltage.value * kUnitScale) / battery.voltageMv ≤ kUnitScale := by
    have hmul : maxVoltage.value * kUnitScale ≤ battery.voltageMv * kUnitScale := by
      have hk : (0 : Int) ≤ kUnitScale := by decide
      exact Int.mul_le_mul_of_nonneg_right hle hk
    have hmul' : maxVoltage.value * kUnitScale <
        kUnitScale * battery.voltageMv + battery.voltageMv := by
      rw [Int.mul_comm kUnitScale battery.voltageMv]
      omega
    exact (Int.ediv_le_iff_le_mul hpos).mpr hmul'
  have hcap_eq : voltageDutyCap maxVoltage battery =
      (maxVoltage.value * kUnitScale) / battery.voltageMv := by
    simp only [voltageDutyCap, hact, hfin, Bool.not_true, Bool.or_self, Bool.false_eq_true, ↓reduceIte]
    unfold clampInt
    have h1 : ¬ ((maxVoltage.value * kUnitScale) / battery.voltageMv < 0) := by omega
    have h2 : ¬ ((maxVoltage.value * kUnitScale) / battery.voltageMv > kUnitScale) := by omega
    simp [h1, h2]
  rw [hcap_eq]
  have hle_self : ((maxVoltage.value * kUnitScale) / battery.voltageMv) * battery.voltageMv ≤
      maxVoltage.value * kUnitScale := by
    have hrem := Int.mul_ediv_add_emod (maxVoltage.value * kUnitScale) battery.voltageMv
    have hmod_nn : 0 ≤ (maxVoltage.value * kUnitScale) % battery.voltageMv :=
      Int.emod_nonneg _ (by omega)
    rw [Int.mul_comm] at hrem
    omega
  exact hle_self

/-- Boot fail-closed: before any valid battery sample has been observed
    (`lastBatteryMv = 0`), a single invalid/low reading keeps `healthValid = false`
    and `lastBatteryMv = 0`. -/
theorem debounce_boot_fails_closed_on_invalid
    (sample : GuardedValue)
    (hbad : sample.isFinite = false ∨ sample.value ≤ kMinValidBatteryMv) :
    let s1 := stepBatteryDebounce {} sample
    s1.healthValid = false ∧ s1.lastBatteryMv = 0 := by
  have hcond : (sample.isFinite && decide (sample.value > kMinValidBatteryMv)) = false := by
    rcases hbad with hf | hle
    · simp [hf]
    · have : ¬ (sample.value > kMinValidBatteryMv) := by omega
      simp [this]
  dsimp only
  unfold stepBatteryDebounce
  rw [hcond]
  simp [kMinValidBatteryMv]

/-- Sustained invalid/low battery fail-closed: five consecutive bad ticks (25 ms
    at 200 Hz) unconditionally invalidate health, zero `lastBatteryMv`, and force
    `voltageDutyCap = 0` and `cappedDuty = 0`. -/
theorem debounce_fails_closed_after_five_invalid_ticks
    (s0 : BatteryDebounceState) (demand maxVoltage : GuardedValue)
    (r1 r2 r3 r4 r5 : GuardedValue)
    (hb1 : r1.isFinite = false ∨ r1.value ≤ kMinValidBatteryMv)
    (hb2 : r2.isFinite = false ∨ r2.value ≤ kMinValidBatteryMv)
    (hb3 : r3.isFinite = false ∨ r3.value ≤ kMinValidBatteryMv)
    (hb4 : r4.isFinite = false ∨ r4.value ≤ kMinValidBatteryMv)
    (hb5 : r5.isFinite = false ∨ r5.value ≤ kMinValidBatteryMv) :
    let s1 := stepBatteryDebounce s0 r1
    let s2 := stepBatteryDebounce s1 r2
    let s3 := stepBatteryDebounce s2 r3
    let s4 := stepBatteryDebounce s3 r4
    let s5 := stepBatteryDebounce s4 r5
    s5.healthValid = false ∧
    s5.lastBatteryMv = 0 ∧
    voltageDutyCap maxVoltage s5.toSample = 0 ∧
    cappedDuty demand maxVoltage s5.toSample = 0 := by
  have bad_step : ∀ (st : BatteryDebounceState) (r : GuardedValue),
      (r.isFinite = false ∨ r.value ≤ kMinValidBatteryMv) →
      (stepBatteryDebounce st r).invalidTicks =
        if st.invalidTicks < kBatteryInvalidDebounceTicks then st.invalidTicks + 1 else st.invalidTicks := by
    intro st r hb
    have hc : (r.isFinite && decide (r.value > kMinValidBatteryMv)) = false := by
      rcases hb with hf | hle
      · simp [hf]
      · have : ¬ (r.value > kMinValidBatteryMv) := by omega
        simp [this]
    unfold stepBatteryDebounce
    rw [hc]
    simp only [Bool.false_eq_true, ↓reduceIte]
    split <;> split <;> rfl
  let s1 := stepBatteryDebounce s0 r1
  let s2 := stepBatteryDebounce s1 r2
  let s3 := stepBatteryDebounce s2 r3
  let s4 := stepBatteryDebounce s3 r4
  let s5 := stepBatteryDebounce s4 r5
  have ht1 : s1.invalidTicks = if s0.invalidTicks < 5 then s0.invalidTicks + 1 else s0.invalidTicks :=
    bad_step s0 r1 hb1
  have ht2 : s2.invalidTicks = if s1.invalidTicks < 5 then s1.invalidTicks + 1 else s1.invalidTicks :=
    bad_step s1 r2 hb2
  have ht3 : s3.invalidTicks = if s2.invalidTicks < 5 then s2.invalidTicks + 1 else s2.invalidTicks :=
    bad_step s2 r3 hb3
  have ht4 : s4.invalidTicks = if s3.invalidTicks < 5 then s3.invalidTicks + 1 else s3.invalidTicks :=
    bad_step s3 r4 hb4
  have hge4 : s4.invalidTicks ≥ 4 := by
    split at ht1 <;> split at ht2 <;> split at ht3 <;> split at ht4 <;> omega
  have hc5 : (r5.isFinite && decide (r5.value > kMinValidBatteryMv)) = false := by
    rcases hb5 with hf | hle
    · simp [hf]
    · have : ¬ (r5.value > kMinValidBatteryMv) := by omega
      simp [this]
  have hs5_fields : s5.healthValid = false ∧ s5.lastBatteryMv = 0 := by
    change (stepBatteryDebounce s4 r5).healthValid = false ∧
           (stepBatteryDebounce s4 r5).lastBatteryMv = 0
    unfold stepBatteryDebounce
    rw [hc5]
    simp only [Bool.false_eq_true, ↓reduceIte]
    have hnext : (if s4.invalidTicks < kBatteryInvalidDebounceTicks then s4.invalidTicks + 1
                  else s4.invalidTicks) ≥ kBatteryInvalidDebounceTicks := by
      change (if s4.invalidTicks < 5 then s4.invalidTicks + 1 else s4.invalidTicks) ≥ 5
      split <;> omega
    simp [hnext]
  have ⟨hcap, hduty⟩ := invalid_or_low_battery_fails_closed demand maxVoltage s5.toSample
    (Or.inl hs5_fields.1)
  exact ⟨hs5_fields.1, hs5_fields.2, hcap, hduty⟩

end TalosProofs.VoltageSafety
