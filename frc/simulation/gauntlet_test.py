"""Hermetic unit tests for frc/simulation/gauntlet.py (REQ-DEV-53, REQ-SAFE-31)."""

import math
from pathlib import Path
import tempfile
import unittest

from frc.simulation import gauntlet


def _outcome(
    idx: int,
    passed: bool,
    *,
    task_id: str = "auto_score",
    tier: gauntlet.PerturbationTier = gauntlet.PerturbationTier.T1,
    spec_seed: int = 101,
    noise_seed: int = 202,
    scene_sha256: str = "abc123",
    safety: gauntlet.SafetyCounters | None = None,
) -> gauntlet.EpisodeOutcome:
    return gauntlet.EpisodeOutcome(
        task_id=task_id,
        tier=tier,
        idx=idx,
        spec_seed=spec_seed + idx,
        noise_seed=noise_seed + idx,
        scene_sha256=scene_sha256,
        passed=passed,
        safety=gauntlet.SafetyCounters() if safety is None else safety,
    )


# REQ-DEV-53, REQ-SAFE-31
class GauntletSeedsAndTiersTest(unittest.TestCase):

    def test_seed_derivation_is_deterministic_and_stream_isolated(self):
        t1 = gauntlet.PerturbationTier.T1
        t2 = gauntlet.PerturbationTier.T2
        s_a = gauntlet.derive_seed("spec", 42, "drive_path", t1, 0)
        s_b = gauntlet.derive_seed("spec", 42, "drive_path", t1, 0)
        self.assertEqual(s_a, s_b)
        self.assertGreater(s_a, 0)

        # Changing any coordinate (stream, base_seed, task_id, tier, idx) yields
        # a distinct seed.
        variants = {
            s_a,
            gauntlet.derive_seed("sensor", 42, "drive_path", t1, 0),
            gauntlet.derive_seed("spec", 43, "drive_path", t1, 0),
            gauntlet.derive_seed("spec", 42, "other_task", t1, 0),
            gauntlet.derive_seed("spec", 42, "drive_path", t2, 0),
            gauntlet.derive_seed("spec", 42, "drive_path", t1, 1),
        }
        self.assertEqual(len(variants), 6)

        with self.assertRaises(ValueError):
            gauntlet.derive_seed("", 42, "task", t1, 0)
        with self.assertRaises(ValueError):
            gauntlet.derive_seed("spec", -1, "task", t1, 0)
        with self.assertRaises(ValueError):
            gauntlet.derive_seed("spec", True, "task", t1, 0)  # type: ignore[arg-type]

    def test_tier_parameter_bounds_and_gateway_cli_formatting(self):
        scene_hash = "deadbeef"
        t0_ep = gauntlet.sample_episode(
            7, "drive", gauntlet.PerturbationTier.T0, 0, scene_hash
        )
        self.assertEqual(t0_ep.perturbation.friction_scale, 1.0)
        self.assertEqual(t0_ep.perturbation.mass_scale, 1.0)
        self.assertEqual(t0_ep.perturbation.wheel_radius_scale, 1.0)
        self.assertEqual(t0_ep.perturbation.cg_offset_x_m, 0.0)
        self.assertEqual(t0_ep.perturbation.cg_offset_y_m, 0.0)
        self.assertEqual(t0_ep.perturbation.cg_offset_z_m, 0.0)
        self.assertEqual(t0_ep.perturbation.battery_voltage_offset_v, 0.0)
        self.assertEqual(t0_ep.perturbation.battery_resistance_scale, 1.0)
        self.assertEqual(t0_ep.perturbation.to_gateway_args(), [])
        self.assertEqual(
            len(t0_ep.perturbation.to_gateway_args(include_identity=True)), 12
        )

        # Sample many episodes across T1 and T2 and assert strict bound containment
        # plus valid gateway flag generation and strict T2 envelope widening.
        for tier in (gauntlet.PerturbationTier.T1, gauntlet.PerturbationTier.T2):
            bounds = gauntlet.TIER_BOUNDS[tier]
            manifest = gauntlet.build_tier_manifest(
                base_seed=1234,
                task_id="teleop_cycle",
                tier=tier,
                count=25,
                scene_sha256=scene_hash,
            )
            self.assertEqual(len(manifest), 25)
            for idx, ep in enumerate(manifest):
                self.assertEqual(ep.idx, idx)
                self.assertEqual(ep.scene_sha256, scene_hash)
                self.assertNotEqual(ep.spec_seed, ep.noise_seed)
                p = ep.perturbation
                self.assertTrue(
                    bounds.friction_scale[0]
                    <= p.friction_scale
                    <= bounds.friction_scale[1]
                )
                self.assertTrue(
                    bounds.mass_scale[0] <= p.mass_scale <= bounds.mass_scale[1]
                )
                self.assertTrue(
                    bounds.wheel_radius_scale[0]
                    <= p.wheel_radius_scale
                    <= bounds.wheel_radius_scale[1]
                )
                self.assertTrue(
                    bounds.cg_offset_x_m[0]
                    <= p.cg_offset_x_m
                    <= bounds.cg_offset_x_m[1]
                )
                self.assertTrue(
                    bounds.cg_offset_y_m[0]
                    <= p.cg_offset_y_m
                    <= bounds.cg_offset_y_m[1]
                )
                self.assertTrue(
                    bounds.cg_offset_z_m[0]
                    <= p.cg_offset_z_m
                    <= bounds.cg_offset_z_m[1]
                )
                self.assertTrue(
                    bounds.battery_voltage_offset_v[0]
                    <= p.battery_voltage_offset_v
                    <= bounds.battery_voltage_offset_v[1]
                )
                self.assertTrue(
                    bounds.battery_resistance_scale[0]
                    <= p.battery_resistance_scale
                    <= bounds.battery_resistance_scale[1]
                )
                cli = p.to_gateway_args()
                for flag in (
                    "--friction-scale",
                    "--mass-scale",
                    "--wheel-radius-scale",
                    "--cg-offset-m",
                    "--battery-voltage-offset-v",
                    "--battery-resistance-scale",
                ):
                    self.assertIn(flag, cli)
                cg_val = cli[cli.index("--cg-offset-m") + 1]
                self.assertEqual(len(cg_val.split(",")), 3)
                record = ep.to_dict()
                self.assertEqual(record["tier"], tier.value)
                self.assertEqual(record["scene_sha256"], scene_hash)
                self.assertEqual(record["gateway_args"], cli)

        # Replay stability: rebuilding the manifest produces identical specs.
        first = gauntlet.build_tier_manifest(
            99, "auto", gauntlet.PerturbationTier.T2, 5, scene_hash
        )
        second = gauntlet.build_tier_manifest(
            99, "auto", gauntlet.PerturbationTier.T2, 5, scene_hash
        )
        self.assertEqual(first, second)

    def test_scene_sha256_detects_file_edits_and_fails_closed(self):
        with tempfile.TemporaryDirectory() as tmp:
            robot = Path(tmp) / "robot.xml"
            field = Path(tmp) / "field.xml"
            robot.write_text("<mujoco model='r'/>", encoding="utf-8")
            field.write_text("<mujoco model='f'/>", encoding="utf-8")
            h1 = gauntlet.compute_scene_sha256([robot, field])
            h2 = gauntlet.compute_scene_sha256([field, robot])
            self.assertEqual(h1, h2)
            self.assertEqual(len(h1), 64)
            robot.write_text("<mujoco model='r2'/>", encoding="utf-8")
            h3 = gauntlet.compute_scene_sha256([robot, field])
            self.assertNotEqual(h1, h3)
            with self.assertRaises(ValueError):
                gauntlet.compute_scene_sha256([robot, robot])
        with self.assertRaises(ValueError):
            gauntlet.compute_scene_sha256([])
        with self.assertRaises(ValueError):
            gauntlet.PerturbationSample(friction_scale=0.0)
        with self.assertRaises(ValueError):
            gauntlet.PerturbationSample(cg_offset_x_m=math.nan)


# REQ-DEV-53, REQ-SAFE-31
class GauntletMcNemarScorecardTest(unittest.TestCase):

    def test_exact_mcnemar_one_sided_p_values(self):
        self.assertEqual(gauntlet.exact_mcnemar_one_sided_p(0, 0), 1.0)
        # 5-0: 1 / 32 = 0.03125 > 0.025 (insufficient).
        self.assertAlmostEqual(
            gauntlet.exact_mcnemar_one_sided_p(5, 0), 1.0 / 32.0, places=15
        )
        # 6-0: 1 / 64 = 0.015625 < 0.025 (minimum BETTER case).
        self.assertAlmostEqual(
            gauntlet.exact_mcnemar_one_sided_p(6, 0), 1.0 / 64.0, places=15
        )
        # 6-1: (1 + 7) / 128 = 0.0625 >= 0.025.
        self.assertAlmostEqual(
            gauntlet.exact_mcnemar_one_sided_p(6, 1), 8.0 / 128.0, places=15
        )
        # 8-1: (1 + 9) / 512 = 0.01953125 < 0.025.
        self.assertAlmostEqual(
            gauntlet.exact_mcnemar_one_sided_p(8, 1), 10.0 / 512.0, places=15
        )
        # Large discordant counts do not overflow float conversion.
        p_large = gauntlet.exact_mcnemar_one_sided_p(1200, 1000)
        self.assertTrue(0.0 <= p_large < 1e-4)

    def test_paired_verdicts_better_equivalent_worse(self):
        # 6 candidate wins, 0 losses, 4 concordant -> BETTER.
        base = [_outcome(i, False) for i in range(6)] + [
            _outcome(i, True) for i in range(6, 10)
        ]
        cand = [_outcome(i, True) for i in range(10)]
        res = gauntlet.compare_paired_runs(base, cand)
        self.assertEqual(res.verdict, gauntlet.Verdict.BETTER)
        self.assertEqual(res.n10_candidate_wins, 6)
        self.assertEqual(res.n01_baseline_wins, 0)
        self.assertEqual(res.n11_both_passed, 4)
        self.assertAlmostEqual(res.p_better, 1.0 / 64.0, places=15)
        self.assertIn("verdict=BETTER", gauntlet.format_comparison_summary(res))

        # 5 candidate wins, 0 losses -> EQUIVALENT (below 6 discordant pairs).
        res_5 = gauntlet.compare_paired_runs(base[:5], cand[:5])
        self.assertEqual(res_5.verdict, gauntlet.Verdict.EQUIVALENT)
        self.assertAlmostEqual(res_5.p_better, 1.0 / 32.0, places=15)

        # Reverse (0 wins, 6 losses) -> WORSE.
        res_worse = gauntlet.compare_paired_runs(cand, base)
        self.assertEqual(res_worse.verdict, gauntlet.Verdict.WORSE)
        self.assertAlmostEqual(res_worse.p_worse, 1.0 / 64.0, places=15)

        # T0-only run cannot promote to BETTER when require_dr_tiers=True.
        t0_base = [
            _outcome(i, False, tier=gauntlet.PerturbationTier.T0)
            for i in range(6)
        ]
        t0_cand = [
            _outcome(i, True, tier=gauntlet.PerturbationTier.T0)
            for i in range(6)
        ]
        res_t0_guard = gauntlet.compare_paired_runs(
            t0_base, t0_cand, require_dr_tiers=True
        )
        self.assertTrue(res_t0_guard.t0_only)
        self.assertEqual(res_t0_guard.verdict, gauntlet.Verdict.EQUIVALENT)

    def test_hard_safety_vetoes_override_statistical_win(self):
        base = [_outcome(i, False) for i in range(8)]
        veto_cases = [
            ("nan", gauntlet.SafetyCounters(nan_count=1)),
            ("fatal_warning", gauntlet.SafetyCounters(fatal_warning_count=1)),
            (
                "solver_saturation",
                gauntlet.SafetyCounters(solver_saturation_steps=1),
            ),
            (
                "excessive_penetration",
                gauntlet.SafetyCounters(max_penetration_m=0.006),
            ),
            ("field_escape", gauntlet.SafetyCounters(field_escape_count=1)),
            ("deadline_miss", gauntlet.SafetyCounters(deadline_miss_count=1)),
        ]
        for expected_code, bad_safety in veto_cases:
            with self.subTest(veto=expected_code):
                cand = [_outcome(i, True) for i in range(7)] + [
                    _outcome(7, True, safety=bad_safety)
                ]
                res = gauntlet.compare_paired_runs(base, cand)
                self.assertEqual(res.verdict, gauntlet.Verdict.WORSE)
                self.assertEqual(len(res.safety_vetoes), 1)
                self.assertIn(expected_code, res.safety_vetoes[0].violations)
                self.assertIn(
                    expected_code, gauntlet.format_comparison_summary(res)
                )

    def test_pairing_or_scene_hash_mismatch_is_invalid(self):
        base = [_outcome(0, False), _outcome(1, True)]
        bad_cases = [
            ("empty candidate", base, []),
            ("missing episode", base, [_outcome(0, True)]),
            (
                "duplicate episode",
                base,
                [_outcome(0, True), _outcome(0, True)],
            ),
            (
                "spec_seed mismatch",
                base,
                [_outcome(0, True, spec_seed=999), _outcome(1, True)],
            ),
            (
                "noise_seed mismatch",
                base,
                [_outcome(0, True, noise_seed=999), _outcome(1, True)],
            ),
            (
                "scene_sha256 mismatch",
                base,
                [_outcome(0, True, scene_sha256="other"), _outcome(1, True)],
            ),
            (
                "tier mismatch",
                base,
                [
                    _outcome(0, True, tier=gauntlet.PerturbationTier.T2),
                    _outcome(1, True),
                ],
            ),
        ]
        for label, b, c in bad_cases:
            with self.subTest(label):
                res = gauntlet.compare_paired_runs(b, c)
                self.assertEqual(res.verdict, gauntlet.Verdict.INVALID)
                self.assertTrue(res.invalid_reasons)


if __name__ == "__main__":
    unittest.main()
