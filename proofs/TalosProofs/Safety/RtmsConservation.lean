/-!
# RTMS Ring-Buffer Sequence Conservation & Torn-Read Safety Proofs

Formal model and machine-checked safety proofs for:
- `talOS/rtms/rtms.cc` (`RTMSQueue::write`, `RTMSQueue::select_sequence`,
  `RTMSQueue::slot_still_valid`, `RTMSQueue::read_next`,
  `RTMSQueue::advance_reader_to_head`)
- `talOS/events/realtime_event_loop.cc` (`RealtimeEventLoopCore::drain_messages`
  `OVERWRITE_OLDEST` & `ReadResult::TORN` drop accounting)

## Requirements Verified
- `REQ-RT-12`: Lock-free ring-buffer read validation never delivers a lapped /
  torn slot as `ReadResult::OK`, and reader cursors never overtake the writer.
- `REQ-OPS-17`: Exact drop accounting across writes, overwrites, `OK` reads,
  `EMPTY` reads, and `TORN` recoveries (`delivered + dropped = reader_seq`).
-/

namespace TalosProofs.Safety.RtmsConservation

/-- Abstract state of an `OVERWRITE_OLDEST` RTMS ring queue and one subscriber's
    cumulative delivery / drop counters (`talOS/rtms/rtms.cc`, `REQ-RT-12`, `REQ-OPS-17`). -/
structure RTMSQueue where
  slots : Nat
  h_slots : slots > 0
  writer_seq : Nat
  reader_seq : Nat
  delivered : Nat
  dropped : Nat
  deriving DecidableEq

/-- Initial empty queue state with `slots > 0` and all counters starting at `0`. -/
def initQueue (slots : Nat) (h_slots : slots > 0) : RTMSQueue :=
  { slots := slots
    h_slots := h_slots
    writer_seq := 0
    reader_seq := 0
    delivered := 0
    dropped := 0 }

/-- Sequence-conservation and cursor-ordering invariant (`REQ-RT-12`, `REQ-OPS-17`). -/
def Conserved (q : RTMSQueue) : Prop :=
  q.delivered + q.dropped = q.reader_seq ∧ q.reader_seq ≤ q.writer_seq

/-- Validation predicate mirroring `RTMSQueue::slot_still_valid` under
    `OverflowPolicy::OVERWRITE_OLDEST` (`talOS/rtms/rtms.cc`):
    a candidate slot is intact iff `writer_seq - candidate_seq < slots`. -/
def slotStillValid (slots writer_seq candidate_seq : Nat) : Bool :=
  decide (writer_seq - candidate_seq < slots)

/-- Result of a single `RTMSQueue::read_next` validation attempt. -/
inductive ReadOutcome where
  | ok (seq : Nat) (dropped : Nat)
  | empty
  | torn
  deriving DecidableEq, Repr

/-- Models post-copy read validation in `RTMSQueue::read_next`: if `slotStillValid`
    fails against the post-copy `writer_seq`, the candidate is rejected as `.torn`
    and never returned as `.ok`. -/
def validateRead (slots reader_seq writer_seq candidate_seq : Nat) : ReadOutcome :=
  if slotStillValid slots writer_seq candidate_seq then
    .ok candidate_seq (candidate_seq - reader_seq)
  else
    .torn

/-- Candidate sequence selection mirroring `RTMSQueue::select_sequence` under
    `OverflowPolicy::OVERWRITE_OLDEST` (for both `ReadMode::SEQUENCE` and
    `ReadMode::LATEST`). Returns `none` when the queue is empty
    (`reader_seq ≥ writer_seq`). -/
def selectCandidate (q : RTMSQueue) (latest_only : Bool) : Option Nat :=
  if q.reader_seq ≥ q.writer_seq then
    none
  else if latest_only then
    some (q.writer_seq - 1)
  else if q.writer_seq - q.reader_seq ≥ q.slots then
    -- Oldest intact slot is `writer_seq - slots + 1` (clamped at `writer_seq - 1`
    -- for the degenerate `slots = 1` ring so `candidate < writer_seq` always holds).
    some (min (q.writer_seq - q.slots + 1) (q.writer_seq - 1))
  else
    some q.reader_seq

/-- Ring-buffer and event-loop trace events (`write`, `read_ok`, `read_empty`,
    `read_torn_advance`). -/
inductive Event where
  | write
  | read_ok (latest_only : Bool)
  | read_empty
  | read_torn_advance
  deriving DecidableEq, Repr

/-- Single-step state transition for an RTMS queue (`REQ-RT-12`, `REQ-OPS-17`). -/
def step (q : RTMSQueue) (ev : Event) : RTMSQueue :=
  match ev with
  | .write =>
      -- `OVERWRITE_OLDEST`: writer always advances `writer_seq` by 1.
      { q with writer_seq := q.writer_seq + 1 }
  | .read_ok latest_only =>
      match selectCandidate q latest_only with
      | none => q
      | some cand =>
          { q with
            reader_seq := cand + 1
            delivered := q.delivered + 1
            dropped := q.dropped + (cand - q.reader_seq) }
  | .read_empty =>
      -- `ReadResult::EMPTY` leaves cursor and counters unchanged.
      q
  | .read_torn_advance =>
      -- `RealtimeEventLoopCore::drain_messages` on `ReadResult::TORN`:
      -- `TORN` can only occur while `reader_seq < writer_seq`, so
      -- `skipped = advance_reader_to_head() = writer_seq - reader_seq ≥ 1`
      -- and `max(skipped, 1) = skipped`.
      if q.reader_seq < q.writer_seq then
        let skipped := q.writer_seq - q.reader_seq
        { q with
          reader_seq := q.writer_seq
          dropped := q.dropped + max skipped 1 }
      else
        q

/-- Applies a finite sequence of RTMS events via left fold. -/
def applyTrace (q : RTMSQueue) (trace : List Event) : RTMSQueue :=
  trace.foldl step q

/-- Helper: any candidate selected by `selectCandidate` satisfies
    `q.reader_seq ≤ cand` and `cand < q.writer_seq`. -/
theorem selectCandidate_bounds (q : RTMSQueue) (latest_only : Bool) (cand : Nat)
    (h_sel : selectCandidate q latest_only = some cand) :
    q.reader_seq ≤ cand ∧ cand < q.writer_seq := by
  have h_slots := q.h_slots
  unfold selectCandidate at h_sel
  split at h_sel
  · cases h_sel
  · split at h_sel
    · cases h_sel
      omega
    · split at h_sel
      · cases h_sel
        omega
      · cases h_sel
        omega

/-- Helper: every single `Event` preserves the `Conserved` invariant. -/
theorem step_preserves_conserved (q : RTMSQueue) (ev : Event) (h : Conserved q) :
    Conserved (step q ev) := by
  rcases h with ⟨h_sum, h_le⟩
  cases ev with
  | write =>
      constructor <;> simp [step] <;> omega
  | read_ok latest_only =>
      cases h_sel : selectCandidate q latest_only with
      | none =>
          simp only [step, h_sel]
          exact ⟨h_sum, h_le⟩
      | some cand =>
          have ⟨h_ge_r, h_lt_w⟩ := selectCandidate_bounds q latest_only cand h_sel
          simp only [step, h_sel]
          constructor <;> dsimp <;> omega
  | read_empty =>
      exact ⟨h_sum, h_le⟩
  | read_torn_advance =>
      simp only [step]
      split
      · rename_i h_lt
        constructor <;> dsimp <;> omega
      · exact ⟨h_sum, h_le⟩

/-- Helper: any finite trace preserves `Conserved`. -/
theorem applyTrace_preserves_conserved (q : RTMSQueue) (trace : List Event)
    (h : Conserved q) :
    Conserved (applyTrace q trace) := by
  induction trace generalizing q with
  | nil =>
      exact h
  | cons ev rest ih =>
      exact ih (step q ev) (step_preserves_conserved q ev h)

/-- `REQ-RT-12`, `REQ-OPS-17`: Starting from `0` with any `slots > 0`, across ANY
    finite trace (`List Event`) of writes, overwrites, `OK` reads, `EMPTY` reads,
    and `TORN` recoveries:
    1. `state.delivered + state.dropped = state.reader_seq` (exact sequence conservation)
    2. `state.reader_seq ≤ state.writer_seq` (reader never overtakes writer). -/
theorem sequence_conservation_invariant
    (slots : Nat) (h_slots : slots > 0) (trace : List Event) :
    let final := applyTrace (initQueue slots h_slots) trace
    final.delivered + final.dropped = final.reader_seq ∧
    final.reader_seq ≤ final.writer_seq := by
  have h_init : Conserved (initQueue slots h_slots) := by
    constructor <;> simp [initQueue]
  exact applyTrace_preserves_conserved (initQueue slots h_slots) trace h_init

/-- `REQ-RT-12`: If `writer_seq - candidate_seq ≥ slots` during post-copy read
    validation, `slotStillValid = false` and `validateRead` never returns `.ok`
    (no torn or lapped payload is ever delivered to a subscriber). -/
theorem torn_never_returns_ok
    (slots reader_seq writer_seq candidate_seq : Nat)
    (h_lapped : writer_seq - candidate_seq ≥ slots) :
    slotStillValid slots writer_seq candidate_seq = false ∧
    ∀ s d, validateRead slots reader_seq writer_seq candidate_seq ≠ .ok s d := by
  have h_not_lt : ¬(writer_seq - candidate_seq < slots) := Nat.not_lt.mpr h_lapped
  have h_invalid : slotStillValid slots writer_seq candidate_seq = false := by
    unfold slotStillValid
    simp [h_not_lt]
  refine ⟨h_invalid, ?_⟩
  intro s d
  unfold validateRead
  simp [h_invalid]

end TalosProofs.Safety.RtmsConservation
