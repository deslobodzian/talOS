"""Deterministic FRC sim2real perturbation tiers and paired CRN scorecard.

Pure Python standard library (zero external dependencies, zero @mujoco
dependency). Provides:

1. Isolated, process-independent deterministic RNG streams (`derive_seed`)
   keyed on `(stream, base_seed, task_id, tier, idx)` so physical `spec`
   perturbations and `sensor` noise streams never interfere across edits or
   hosts (independent of `PYTHONHASHSEED`).
2. Calibrated FRC perturbation tiers (`T0` nominal, `T1` moderate domain
   randomization, `T2` adversarial domain randomization) emitting exact
   `sim_gateway` CLI flags (`--friction-scale`, `--mass-scale`,
   `--cg-offset-m`, `--wheel-radius-scale`, `--battery-voltage-offset-v`,
   `--battery-resistance-scale`) and episode manifest records tagged with
   `scene_sha256`.
3. A paired Common Random Numbers (CRN) exact one-sided McNemar comparator
   (`compare_paired_runs`) with fail-closed pairing/scene-hash integrity checks
   and hard safety vetoes (NaN, fatal MuJoCo warning, solver saturation,
   excessive contact penetration, field escape, or deadline miss -> immediate
   `WORSE`).

REQ-DEV-53, REQ-SAFE-31.
"""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from dataclasses import dataclass
import enum
import hashlib
import math
from pathlib import Path
import random
from typing import Any

# Exact McNemar promotion thresholds (one-sided alpha = 0.025 requires at
# least 6 discordant pairs because 2^-5 = 0.03125 > 0.025 > 2^-6 = 0.015625).
DEFAULT_MCNEMAR_ALPHA = 0.025
DEFAULT_MIN_DISCORDANT_PAIRS = 6

# Default hard safety veto ceilings.
DEFAULT_MAX_PENETRATION_M = 0.005
DEFAULT_MAX_SOLVER_SATURATION_STEPS = 0
DEFAULT_MAX_DEADLINE_MISSES = 0

# Deterministic seed & formatting constants.
_SEED_DOMAIN_TAG = "talos.frc.gauntlet.v1"
_SEED_BYTES = 8
_FLOAT_PRECISION_BITS = 60
_ZERO_SNAP_EPS = 1e-12
_IDENTITY_SCALE = 1.0
_ZERO_OFFSET = 0.0


class PerturbationTier(enum.Enum):
    """FRC sim2real perturbation difficulty tiers."""

    T0 = "T0"  # Nominal baseline (identity perturbations only).
    T1 = "T1"  # Moderate competition-day domain randomization.
    T2 = "T2"  # Adversarial domain randomization envelope.


class Verdict(enum.Enum):
    """Paired CRN scorecard promotion verdict."""

    BETTER = "BETTER"
    WORSE = "WORSE"
    EQUIVALENT = "EQUIVALENT"
    INVALID = "INVALID"


@dataclass(frozen=True)
class TierBounds:
    """Closed `[min, max]` uniform sampling bounds for one perturbation tier."""

    friction_scale: tuple[float, float]
    mass_scale: tuple[float, float]
    wheel_radius_scale: tuple[float, float]
    cg_offset_x_m: tuple[float, float]
    cg_offset_y_m: tuple[float, float]
    cg_offset_z_m: tuple[float, float]
    battery_voltage_offset_v: tuple[float, float]
    battery_resistance_scale: tuple[float, float]


# Calibrated FRC drivetrain/robot domain-randomization bounds.
TIER_BOUNDS: Mapping[PerturbationTier, TierBounds] = {
    PerturbationTier.T0: TierBounds(
        friction_scale=(1.0, 1.0),
        mass_scale=(1.0, 1.0),
        wheel_radius_scale=(1.0, 1.0),
        cg_offset_x_m=(0.0, 0.0),
        cg_offset_y_m=(0.0, 0.0),
        cg_offset_z_m=(0.0, 0.0),
        battery_voltage_offset_v=(0.0, 0.0),
        battery_resistance_scale=(1.0, 1.0),
    ),
    PerturbationTier.T1: TierBounds(
        friction_scale=(0.85, 1.15),
        mass_scale=(0.85, 1.15),
        wheel_radius_scale=(0.97, 1.03),
        cg_offset_x_m=(-0.025, 0.025),
        cg_offset_y_m=(-0.025, 0.025),
        cg_offset_z_m=(-0.020, 0.020),
        battery_voltage_offset_v=(-0.6, 0.3),
        battery_resistance_scale=(0.90, 1.25),
    ),
    PerturbationTier.T2: TierBounds(
        friction_scale=(0.60, 1.40),
        mass_scale=(0.65, 1.45),
        wheel_radius_scale=(0.93, 1.07),
        cg_offset_x_m=(-0.050, 0.050),
        cg_offset_y_m=(-0.050, 0.050),
        cg_offset_z_m=(-0.040, 0.040),
        battery_voltage_offset_v=(-1.5, 0.5),
        battery_resistance_scale=(0.80, 1.60),
    ),
}


def _check_nonneg_int(value: Any, label: str) -> int:
    if isinstance(value, bool) or not isinstance(value, int) or value < 0:
        raise ValueError(f"{label} must be a non-negative integer: {value!r}")
    return value


def _check_finite_float(value: Any, label: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{label} must be a finite number: {value!r}")
    out = float(value)
    if not math.isfinite(out):
        raise ValueError(f"{label} must be finite: {value!r}")
    return out


def _check_pos_float(value: Any, label: str) -> float:
    out = _check_finite_float(value, label)
    if not out > 0.0:
        raise ValueError(f"{label} must be positive: {value!r}")
    return out


def _check_nonempty_str(value: Any, label: str) -> str:
    if not isinstance(value, str) or not value:
        raise ValueError(f"{label} must be a non-empty string: {value!r}")
    return value


def _fmt_flag_float(value: float) -> str:
    if abs(value) < _ZERO_SNAP_EPS:
        value = 0.0
    return f"{value:.6g}"


def derive_seed(
    stream: str,
    base_seed: int,
    task_id: str,
    tier: PerturbationTier,
    idx: int,
) -> int:
    """Derive a cross-process deterministic non-zero uint64 RNG seed.

    Uses domain-separated SHA-256 over `(stream, base_seed, task_id, tier, idx)`
    so `spec` and `sensor` streams are isolated and independent of Python's
    `PYTHONHASHSEED`.
    """
    _check_nonempty_str(stream, "stream")
    _check_nonneg_int(base_seed, "base_seed")
    _check_nonempty_str(task_id, "task_id")
    if not isinstance(tier, PerturbationTier):
        raise ValueError(f"tier must be a PerturbationTier: {tier!r}")
    _check_nonneg_int(idx, "idx")

    hasher = hashlib.sha256()
    parts = (
        _SEED_DOMAIN_TAG,
        stream,
        str(base_seed),
        task_id,
        tier.value,
        str(idx),
    )
    for part in parts:
        encoded = part.encode("utf-8")
        hasher.update(len(encoded).to_bytes(4, "big"))
        hasher.update(encoded)
    seed = int.from_bytes(hasher.digest()[:_SEED_BYTES], "big")
    return seed if seed != 0 else 1


def compute_content_sha256(blobs: Mapping[str, bytes]) -> str:
    """Compute a canonical SHA-256 digest over named byte payloads."""
    if not blobs:
        raise ValueError("blobs must not be empty")
    hasher = hashlib.sha256()
    for name in sorted(blobs):
        _check_nonempty_str(name, "blob name")
        payload = blobs[name]
        if not isinstance(payload, (bytes, bytearray)):
            raise ValueError(f"blob {name!r} must be bytes")
        name_bytes = name.encode("utf-8")
        hasher.update(len(name_bytes).to_bytes(4, "big"))
        hasher.update(name_bytes)
        hasher.update(len(payload).to_bytes(8, "big"))
        hasher.update(payload)
    return hasher.hexdigest()


def compute_scene_sha256(paths: Sequence[Path | str]) -> str:
    """Compute a deterministic SHA-256 digest over scene asset files."""
    if not paths:
        raise ValueError("paths must not be empty")
    blobs: dict[str, bytes] = {}
    for raw in paths:
        path = Path(raw)
        key = path.as_posix()
        if key in blobs:
            raise ValueError(f"duplicate scene path: {key!r}")
        blobs[key] = path.read_bytes()
    return compute_content_sha256(blobs)


@dataclass(frozen=True)
class PerturbationSample:
    """Concrete physical perturbations and noise seed for one episode."""

    friction_scale: float = _IDENTITY_SCALE
    mass_scale: float = _IDENTITY_SCALE
    wheel_radius_scale: float = _IDENTITY_SCALE
    cg_offset_x_m: float = _ZERO_OFFSET
    cg_offset_y_m: float = _ZERO_OFFSET
    cg_offset_z_m: float = _ZERO_OFFSET
    battery_voltage_offset_v: float = _ZERO_OFFSET
    battery_resistance_scale: float = _IDENTITY_SCALE
    noise_seed: int = 1

    def __post_init__(self) -> None:
        _check_pos_float(self.friction_scale, "friction_scale")
        _check_pos_float(self.mass_scale, "mass_scale")
        _check_pos_float(self.wheel_radius_scale, "wheel_radius_scale")
        _check_finite_float(self.cg_offset_x_m, "cg_offset_x_m")
        _check_finite_float(self.cg_offset_y_m, "cg_offset_y_m")
        _check_finite_float(self.cg_offset_z_m, "cg_offset_z_m")
        _check_finite_float(
            self.battery_voltage_offset_v, "battery_voltage_offset_v"
        )
        _check_pos_float(
            self.battery_resistance_scale, "battery_resistance_scale"
        )
        _check_nonneg_int(self.noise_seed, "noise_seed")

    def to_gateway_args(self, *, include_identity: bool = False) -> list[str]:
        """Format talOS `sim_gateway` CLI perturbation flags."""
        args: list[str] = []
        if include_identity or self.friction_scale != _IDENTITY_SCALE:
            args.extend(
                ["--friction-scale", _fmt_flag_float(self.friction_scale)]
            )
        if include_identity or self.mass_scale != _IDENTITY_SCALE:
            args.extend(["--mass-scale", _fmt_flag_float(self.mass_scale)])
        if include_identity or self.wheel_radius_scale != _IDENTITY_SCALE:
            args.extend(
                [
                    "--wheel-radius-scale",
                    _fmt_flag_float(self.wheel_radius_scale),
                ]
            )
        has_cg = (
            self.cg_offset_x_m != _ZERO_OFFSET
            or self.cg_offset_y_m != _ZERO_OFFSET
            or self.cg_offset_z_m != _ZERO_OFFSET
        )
        if include_identity or has_cg:
            cg_str = ",".join(
                (
                    _fmt_flag_float(self.cg_offset_x_m),
                    _fmt_flag_float(self.cg_offset_y_m),
                    _fmt_flag_float(self.cg_offset_z_m),
                )
            )
            args.extend(["--cg-offset-m", cg_str])
        if include_identity or self.battery_voltage_offset_v != _ZERO_OFFSET:
            args.extend(
                [
                    "--battery-voltage-offset-v",
                    _fmt_flag_float(self.battery_voltage_offset_v),
                ]
            )
        if include_identity or self.battery_resistance_scale != _IDENTITY_SCALE:
            args.extend(
                [
                    "--battery-resistance-scale",
                    _fmt_flag_float(self.battery_resistance_scale),
                ]
            )
        return args

    def to_dict(self) -> dict[str, Any]:
        return {
            "friction_scale": self.friction_scale,
            "mass_scale": self.mass_scale,
            "wheel_radius_scale": self.wheel_radius_scale,
            "cg_offset_x_m": self.cg_offset_x_m,
            "cg_offset_y_m": self.cg_offset_y_m,
            "cg_offset_z_m": self.cg_offset_z_m,
            "battery_voltage_offset_v": self.battery_voltage_offset_v,
            "battery_resistance_scale": self.battery_resistance_scale,
            "noise_seed": self.noise_seed,
        }


@dataclass(frozen=True)
class EpisodeSpec:
    """Deterministic manifest entry for one gauntlet episode."""

    task_id: str
    tier: PerturbationTier
    idx: int
    base_seed: int
    spec_seed: int
    noise_seed: int
    scene_sha256: str
    perturbation: PerturbationSample

    def __post_init__(self) -> None:
        _check_nonempty_str(self.task_id, "task_id")
        if not isinstance(self.tier, PerturbationTier):
            raise ValueError(f"tier must be a PerturbationTier: {self.tier!r}")
        _check_nonneg_int(self.idx, "idx")
        _check_nonneg_int(self.base_seed, "base_seed")
        _check_nonneg_int(self.spec_seed, "spec_seed")
        _check_nonneg_int(self.noise_seed, "noise_seed")
        _check_nonempty_str(self.scene_sha256, "scene_sha256")
        if self.noise_seed != self.perturbation.noise_seed:
            raise ValueError("EpisodeSpec.noise_seed must match perturbation")

    def to_dict(self) -> dict[str, Any]:
        return {
            "task_id": self.task_id,
            "tier": self.tier.value,
            "idx": self.idx,
            "base_seed": self.base_seed,
            "spec_seed": self.spec_seed,
            "noise_seed": self.noise_seed,
            "scene_sha256": self.scene_sha256,
            "gateway_args": self.perturbation.to_gateway_args(),
            "perturbation": self.perturbation.to_dict(),
        }


def _sample_uniform(rng: random.Random, bounds: tuple[float, float]) -> float:
    low, high = bounds
    if low == high:
        return low
    return rng.uniform(low, high)


def sample_episode(
    base_seed: int,
    task_id: str,
    tier: PerturbationTier,
    idx: int,
    scene_sha256: str,
) -> EpisodeSpec:
    """Deterministically sample one `EpisodeSpec` for `(task_id, tier, idx)`."""
    spec_seed = derive_seed("spec", base_seed, task_id, tier, idx)
    noise_seed = derive_seed("sensor", base_seed, task_id, tier, idx)
    bounds = TIER_BOUNDS[tier]
    rng = random.Random(spec_seed)
    perturbation = PerturbationSample(
        friction_scale=_sample_uniform(rng, bounds.friction_scale),
        mass_scale=_sample_uniform(rng, bounds.mass_scale),
        wheel_radius_scale=_sample_uniform(rng, bounds.wheel_radius_scale),
        cg_offset_x_m=_sample_uniform(rng, bounds.cg_offset_x_m),
        cg_offset_y_m=_sample_uniform(rng, bounds.cg_offset_y_m),
        cg_offset_z_m=_sample_uniform(rng, bounds.cg_offset_z_m),
        battery_voltage_offset_v=_sample_uniform(
            rng, bounds.battery_voltage_offset_v
        ),
        battery_resistance_scale=_sample_uniform(
            rng, bounds.battery_resistance_scale
        ),
        noise_seed=noise_seed,
    )
    return EpisodeSpec(
        task_id=task_id,
        tier=tier,
        idx=idx,
        base_seed=base_seed,
        spec_seed=spec_seed,
        noise_seed=noise_seed,
        scene_sha256=scene_sha256,
        perturbation=perturbation,
    )


def build_tier_manifest(
    base_seed: int,
    task_id: str,
    tier: PerturbationTier,
    count: int,
    scene_sha256: str,
) -> list[EpisodeSpec]:
    """Build `count` deterministic `EpisodeSpec` entries for one tier."""
    _check_nonneg_int(count, "count")
    if count == 0:
        raise ValueError("count must be positive")
    return [
        sample_episode(base_seed, task_id, tier, idx, scene_sha256)
        for idx in range(count)
    ]


@dataclass(frozen=True)
class SafetyCounters:
    """Out-of-band physics & real-time safety telemetry for one episode."""

    nan_count: int = 0
    fatal_warning_count: int = 0
    solver_saturation_steps: int = 0
    max_penetration_m: float = 0.0
    field_escape_count: int = 0
    deadline_miss_count: int = 0

    def __post_init__(self) -> None:
        _check_nonneg_int(self.nan_count, "nan_count")
        _check_nonneg_int(self.fatal_warning_count, "fatal_warning_count")
        _check_nonneg_int(
            self.solver_saturation_steps, "solver_saturation_steps"
        )
        pen = _check_finite_float(self.max_penetration_m, "max_penetration_m")
        if pen < 0.0:
            raise ValueError(
                f"max_penetration_m must be non-negative: {self.max_penetration_m!r}"
            )
        _check_nonneg_int(self.field_escape_count, "field_escape_count")
        _check_nonneg_int(self.deadline_miss_count, "deadline_miss_count")


@dataclass(frozen=True)
class SafetyLimits:
    """Hard safety veto ceilings applied to every candidate episode."""

    max_penetration_m: float = DEFAULT_MAX_PENETRATION_M
    max_solver_saturation_steps: int = DEFAULT_MAX_SOLVER_SATURATION_STEPS
    max_deadline_misses: int = DEFAULT_MAX_DEADLINE_MISSES

    def __post_init__(self) -> None:
        pen = _check_finite_float(self.max_penetration_m, "max_penetration_m")
        if pen < 0.0:
            raise ValueError("max_penetration_m must be non-negative")
        _check_nonneg_int(
            self.max_solver_saturation_steps, "max_solver_saturation_steps"
        )
        _check_nonneg_int(self.max_deadline_misses, "max_deadline_misses")


DEFAULT_SAFETY_LIMITS = SafetyLimits()


def safety_violations(
    counters: SafetyCounters,
    limits: SafetyLimits = DEFAULT_SAFETY_LIMITS,
) -> tuple[str, ...]:
    """Return every hard safety veto triggered by `counters`."""
    found: list[str] = []
    if counters.nan_count > 0:
        found.append("nan")
    if counters.fatal_warning_count > 0:
        found.append("fatal_warning")
    if counters.solver_saturation_steps > limits.max_solver_saturation_steps:
        found.append("solver_saturation")
    if counters.max_penetration_m > limits.max_penetration_m:
        found.append("excessive_penetration")
    if counters.field_escape_count > 0:
        found.append("field_escape")
    if counters.deadline_miss_count > limits.max_deadline_misses:
        found.append("deadline_miss")
    return tuple(found)


@dataclass(frozen=True)
class EpisodeOutcome:
    """Graded result for one episode in a baseline or candidate run."""

    task_id: str
    tier: PerturbationTier
    idx: int
    spec_seed: int
    noise_seed: int
    scene_sha256: str
    passed: bool
    safety: SafetyCounters = SafetyCounters()

    def __post_init__(self) -> None:
        _check_nonempty_str(self.task_id, "task_id")
        if not isinstance(self.tier, PerturbationTier):
            raise ValueError(f"tier must be a PerturbationTier: {self.tier!r}")
        _check_nonneg_int(self.idx, "idx")
        _check_nonneg_int(self.spec_seed, "spec_seed")
        _check_nonneg_int(self.noise_seed, "noise_seed")
        _check_nonempty_str(self.scene_sha256, "scene_sha256")
        if not isinstance(self.passed, bool):
            raise ValueError(f"passed must be bool: {self.passed!r}")

    @property
    def pair_key(self) -> tuple[str, PerturbationTier, int]:
        return (self.task_id, self.tier, self.idx)


@dataclass(frozen=True)
class SafetyVeto:
    """Hard safety veto triggered on a specific candidate episode."""

    task_id: str
    tier: PerturbationTier
    idx: int
    violations: tuple[str, ...]


@dataclass(frozen=True)
class ComparisonResult:
    """Complete result of a paired CRN exact McNemar scorecard comparison."""

    verdict: Verdict
    paired_count: int
    baseline_passed: int
    candidate_passed: int
    n10_candidate_wins: int
    n01_baseline_wins: int
    n11_both_passed: int
    n00_both_failed: int
    discordant_pairs: int
    p_better: float
    p_worse: float
    safety_vetoes: tuple[SafetyVeto, ...] = ()
    invalid_reasons: tuple[str, ...] = ()
    t0_only: bool = False


def exact_mcnemar_one_sided_p(wins: int, losses: int) -> float:
    """Exact one-sided McNemar p-value `P(Binomial(wins + losses, 0.5) >= wins)`.

    Uses exact integer binomial summation (`math.comb`) with bit-shifted
    `math.ldexp` scaling so arbitrarily large discordant counts never overflow.
    """
    _check_nonneg_int(wins, "wins")
    _check_nonneg_int(losses, "losses")
    discordant = wins + losses
    if discordant == 0:
        return 1.0
    tail_sum = sum(math.comb(discordant, k) for k in range(wins, discordant + 1))
    if tail_sum == 0:
        return 0.0
    shift_down = max(0, tail_sum.bit_length() - _FLOAT_PRECISION_BITS)
    scaled = tail_sum >> shift_down
    return math.ldexp(float(scaled), -(discordant - shift_down))


def _index_outcomes(
    outcomes: Sequence[EpisodeOutcome],
    label: str,
    reasons: list[str],
) -> dict[tuple[str, PerturbationTier, int], EpisodeOutcome]:
    indexed: dict[tuple[str, PerturbationTier, int], EpisodeOutcome] = {}
    for outcome in outcomes:
        key = outcome.pair_key
        if key in indexed:
            reasons.append(
                f"duplicate {label} episode ({key[0]}, {key[1].value}, {key[2]})"
            )
        else:
            indexed[key] = outcome
    return indexed


def compare_paired_runs(
    baseline: Sequence[EpisodeOutcome],
    candidate: Sequence[EpisodeOutcome],
    *,
    alpha: float = DEFAULT_MCNEMAR_ALPHA,
    min_discordant: int = DEFAULT_MIN_DISCORDANT_PAIRS,
    safety_limits: SafetyLimits = DEFAULT_SAFETY_LIMITS,
    require_dr_tiers: bool = False,
) -> ComparisonResult:
    """Compare baseline vs candidate runs under paired CRN + exact McNemar.

    Verdict precedence (fail closed):
    1. `INVALID`: empty inputs, duplicate keys, mismatched `(task_id, tier, idx)`
       sets, or mismatched `spec_seed` / `noise_seed` / `scene_sha256` on any
       paired episode.
    2. `WORSE`: any candidate episode triggers a hard safety veto (`nan`,
       `fatal_warning`, `solver_saturation`, `excessive_penetration`,
       `field_escape`, `deadline_miss`).
    3. `BETTER`: `discordant >= min_discordant`, `n10 > n01`, `p_better < alpha`
       (and at least one non-T0 episode when `require_dr_tiers=True`).
    4. `WORSE`: `discordant >= min_discordant`, `n01 > n10`, `p_worse < alpha`.
    5. `EQUIVALENT`: otherwise.
    """
    alpha_val = _check_finite_float(alpha, "alpha")
    if not 0.0 < alpha_val < 1.0:
        raise ValueError(f"alpha must be in (0, 1): {alpha!r}")
    _check_nonneg_int(min_discordant, "min_discordant")

    invalid_reasons: list[str] = []
    if not baseline:
        invalid_reasons.append("baseline outcomes are empty")
    if not candidate:
        invalid_reasons.append("candidate outcomes are empty")

    base_map = _index_outcomes(baseline, "baseline", invalid_reasons)
    cand_map = _index_outcomes(candidate, "candidate", invalid_reasons)

    for key in sorted(
        base_map.keys() - cand_map.keys(),
        key=lambda k: (k[0], k[1].value, k[2]),
    ):
        invalid_reasons.append(
            f"missing candidate episode ({key[0]}, {key[1].value}, {key[2]})"
        )
    for key in sorted(
        cand_map.keys() - base_map.keys(),
        key=lambda k: (k[0], k[1].value, k[2]),
    ):
        invalid_reasons.append(
            f"unexpected candidate episode ({key[0]}, {key[1].value}, {key[2]})"
        )

    common_keys = sorted(
        base_map.keys() & cand_map.keys(),
        key=lambda k: (k[0], k[1].value, k[2]),
    )
    for key in common_keys:
        b = base_map[key]
        c = cand_map[key]
        tag = f"({key[0]}, {key[1].value}, {key[2]})"
        if b.spec_seed != c.spec_seed:
            invalid_reasons.append(
                f"spec_seed mismatch on {tag}: {b.spec_seed} != {c.spec_seed}"
            )
        if b.noise_seed != c.noise_seed:
            invalid_reasons.append(
                f"noise_seed mismatch on {tag}: {b.noise_seed} != {c.noise_seed}"
            )
        if b.scene_sha256 != c.scene_sha256:
            invalid_reasons.append(
                f"scene_sha256 mismatch on {tag}: "
                f"{b.scene_sha256} != {c.scene_sha256}"
            )

    if invalid_reasons:
        return ComparisonResult(
            verdict=Verdict.INVALID,
            paired_count=0,
            baseline_passed=0,
            candidate_passed=0,
            n10_candidate_wins=0,
            n01_baseline_wins=0,
            n11_both_passed=0,
            n00_both_failed=0,
            discordant_pairs=0,
            p_better=1.0,
            p_worse=1.0,
            safety_vetoes=(),
            invalid_reasons=tuple(invalid_reasons),
            t0_only=False,
        )

    n10 = 0
    n01 = 0
    n11 = 0
    n00 = 0
    vetoes: list[SafetyVeto] = []
    t0_only = True
    for key in common_keys:
        b = base_map[key]
        c = cand_map[key]
        if key[1] != PerturbationTier.T0:
            t0_only = False
        violations = safety_violations(c.safety, safety_limits)
        if violations:
            vetoes.append(
                SafetyVeto(
                    task_id=c.task_id,
                    tier=c.tier,
                    idx=c.idx,
                    violations=violations,
                )
            )
        if b.passed and c.passed:
            n11 += 1
        elif (not b.passed) and c.passed:
            n10 += 1
        elif b.passed and (not c.passed):
            n01 += 1
        else:
            n00 += 1

    discordant = n10 + n01
    p_better = exact_mcnemar_one_sided_p(n10, n01)
    p_worse = exact_mcnemar_one_sided_p(n01, n10)

    if vetoes:
        verdict = Verdict.WORSE
    elif (
        discordant >= min_discordant
        and n10 > n01
        and p_better < alpha_val
        and not (require_dr_tiers and t0_only)
    ):
        verdict = Verdict.BETTER
    elif discordant >= min_discordant and n01 > n10 and p_worse < alpha_val:
        verdict = Verdict.WORSE
    else:
        verdict = Verdict.EQUIVALENT

    return ComparisonResult(
        verdict=verdict,
        paired_count=len(common_keys),
        baseline_passed=n11 + n01,
        candidate_passed=n11 + n10,
        n10_candidate_wins=n10,
        n01_baseline_wins=n01,
        n11_both_passed=n11,
        n00_both_failed=n00,
        discordant_pairs=discordant,
        p_better=p_better,
        p_worse=p_worse,
        safety_vetoes=tuple(vetoes),
        invalid_reasons=(),
        t0_only=t0_only,
    )


def format_comparison_summary(result: ComparisonResult) -> str:
    """Format a concise deterministic text summary of `ComparisonResult`."""
    lines = [
        f"verdict={result.verdict.value} paired={result.paired_count} "
        f"baseline={result.baseline_passed}/{result.paired_count} "
        f"candidate={result.candidate_passed}/{result.paired_count} "
        f"n10={result.n10_candidate_wins} n01={result.n01_baseline_wins} "
        f"p_better={result.p_better:.6g} p_worse={result.p_worse:.6g}"
    ]
    for reason in result.invalid_reasons:
        lines.append(f"  invalid: {reason}")
    for veto in result.safety_vetoes:
        joined = ",".join(veto.violations)
        lines.append(
            f"  safety_veto ({veto.task_id}, {veto.tier.value}, {veto.idx}): "
            f"{joined}"
        )
    return "\n".join(lines)
