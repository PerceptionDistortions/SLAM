"""Unit tests for the deterministic parts of SLAM Sentinel. Run: .venv/bin/python -m unittest discover tests"""

import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from sentinel.evaluation import Trajectory, associate, evaluate, umeyama_sim3  # noqa: E402
from sentinel.expressions import RuleError, evaluate_rule  # noqa: E402
from sentinel.knowledge import KnowledgeBase  # noqa: E402
from sentinel.runner import set_dotted  # noqa: E402
from sentinel.settings import AGENT_DIR, RewardWeights  # noqa: E402
from sentinel.reward import compute_reward  # noqa: E402
from sentinel.telemetry import failure_streaks, summarize  # noqa: E402
from sentinel.tuner import validate_params  # noqa: E402


def rotation_z(angle):
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def helix(n=400):
    t = np.linspace(0, 20, n)
    return t, np.stack([np.cos(t), np.sin(t), 0.1 * t], axis=1) * 3.0


class EvaluationTests(unittest.TestCase):
    def test_umeyama_recovers_similarity(self):
        _, gt = helix()
        scale, rot, trans = 0.25, rotation_z(0.7), np.array([1.0, -2.0, 0.5])
        est = (scale * (rot @ gt.T)).T + trans
        s, r, t = umeyama_sim3(est, gt)
        recovered = (s * (r @ est.T)).T + t
        self.assertLess(np.abs(recovered - gt).max(), 1e-9)
        self.assertAlmostEqual(s, 1 / scale, places=9)

    def test_ate_zero_for_scaled_copy(self):
        times, gt = helix()
        est = 0.1 * (rotation_z(-1.2) @ gt.T).T + 5.0
        metrics = evaluate(Trajectory(times, est), Trajectory(times, gt))
        self.assertTrue(metrics.evaluable)
        self.assertLess(metrics.ate_rmse_m, 1e-9)
        self.assertLess(metrics.scale_drift, 1e-6)

    def test_scale_drift_detected(self):
        times, gt = helix()
        steps = np.diff(gt, axis=0)
        factors = np.linspace(1.0, 2.0, len(steps))[:, None]   # scale grows along the trajectory
        est = np.vstack([gt[:1], gt[:1] + np.cumsum(steps * factors, axis=0)])
        metrics = evaluate(Trajectory(times, est), Trajectory(times, gt))
        self.assertGreater(metrics.scale_drift, 0.3)
        self.assertGreater(metrics.ate_rmse_m, 0.1)

    def test_association_respects_max_dt(self):
        est = Trajectory(np.array([0.0, 1.0, 2.0]), np.zeros((3, 3)))
        gt = Trajectory(np.array([0.001, 1.5, 2.005]), np.ones((3, 3)))
        t, _, _ = associate(est, gt, max_dt=0.02)
        self.assertEqual(list(t), [0.0, 2.0])

    def test_not_evaluable_when_empty(self):
        metrics = evaluate(Trajectory(np.empty(0), np.empty((0, 3))), Trajectory(*helix()))
        self.assertFalse(metrics.evaluable)


class ExpressionTests(unittest.TestCase):
    def test_basic_rules(self):
        m = {"a": 3, "b": 0.5, "frames_total": 100}
        self.assertTrue(evaluate_rule("a > 2 and b < 1", m))
        self.assertTrue(evaluate_rule("a / frames_total < 0.1", m))
        self.assertTrue(evaluate_rule("1 < a < 5", m))
        self.assertTrue(evaluate_rule("abs(b - 1.0) < 0.6", m))

    def test_missing_metric_is_false(self):
        self.assertFalse(evaluate_rule("missing > 1", {}))
        self.assertFalse(evaluate_rule("has(missing)", {}))
        self.assertTrue(evaluate_rule("missing > 1 or 2 > 1", {}))

    def test_rejects_code(self):
        for rule in ["__import__('os').system('true')", "a.real > 0", "[x for x in y]", "open('f')"]:
            with self.assertRaises(RuleError):
                evaluate_rule(rule, {"a": 1})


class KnowledgeBaseTests(unittest.TestCase):
    def setUp(self):
        self.kb = KnowledgeBase.load(AGENT_DIR / "knowledge" / "slam_failure_modes.yaml")

    def test_all_rules_compile_and_ids_unique(self):
        self.assertGreater(len(self.kb.modes), 15)
        self.assertEqual(len(self.kb.by_id), len(self.kb.modes))

    def test_related_params_are_tunable(self):
        import yaml
        space = yaml.safe_load((AGENT_DIR / "tuning_space.yaml").read_text())
        for mode in self.kb.modes:
            for param in mode.related_params:
                self.assertIn(param, space, f"{mode.id} references untunable {param}")

    def test_detect_unit_scale_chaining(self):
        metrics = {"frames_essential": 50, "essential_step_cv": 0.001, "essential_step_mean": 1.0}
        ids = [mode.id for mode, _ in self.kb.detect(metrics)]
        self.assertIn("MONO_PER_FRAME_UNIT_SCALE", ids)

    def test_detect_sorted_by_severity(self):
        metrics = {"crashed": 1, "keyframe_rate": 0.9}
        ids = [mode.id for mode, _ in self.kb.detect(metrics)]
        self.assertEqual(ids[0], "RUN_CRASHED")


class TelemetryTests(unittest.TestCase):
    def frames(self):
        frames = [{"frame_id": 0, "timestamp": 0.0, "status": "first_frame"}]
        for i in range(1, 30):
            status = "pose_estimation_failed" if 10 <= i < 16 else "ok"
            frames.append({"frame_id": i, "timestamp": i * 0.05, "status": status,
                           "mode": "essential" if i < 20 else "pnp", "t_total_ms": 40.0 + i,
                           "t_pose_ms": 5.0, "num_tracks": 100 * i,
                           **({"fail_reason": "pnp_too_few_correspondences"} if status != "ok" else {})})
        return frames

    def test_streaks(self):
        streaks = failure_streaks(self.frames())
        self.assertEqual(len(streaks), 1)
        self.assertEqual(streaks[0]["length"], 6)
        self.assertEqual(streaks[0]["start_frame"], 10)

    def test_summary(self):
        frames = self.frames()
        times = np.array([f["timestamp"] for f in frames if f["status"] == "ok"])
        positions = np.cumsum(np.ones((len(times), 3)) / np.sqrt(3), axis=0)  # unit steps
        m = summarize(frames, Trajectory(times, positions), frame_budget_ms=50.0)
        self.assertEqual(m["frames_failed"], 6)
        self.assertEqual(m["longest_failure_streak"], 6)
        self.assertEqual(m["frames_to_first_pnp"], 20)
        self.assertAlmostEqual(m["essential_step_mean"], 1.0, places=6)
        self.assertLess(m["essential_step_cv"], 1e-6)
        self.assertGreater(m["budget_overrun_fraction"], 0)


class MiscTests(unittest.TestCase):
    def test_validate_params(self):
        space = {"a.b": {"type": "int", "low": 1, "high": 4}}
        self.assertEqual(validate_params(space, {"a.b": 2.0}), {"a.b": 2})
        with self.assertRaises(ValueError):
            validate_params(space, {"a.b": 9})
        with self.assertRaises(ValueError):
            validate_params(space, {"x.y": 1})

    def test_set_dotted_rejects_unknown_keys(self):
        config = {"pnp": {"threshold": 3.0}}
        set_dotted(config, "pnp.threshold", 2.0)
        self.assertEqual(config["pnp"]["threshold"], 2.0)
        with self.assertRaises(KeyError):
            set_dotted(config, "pnp.typo", 1)

    def test_reward(self):
        weights = RewardWeights()
        bad, _ = compute_reward({"crashed": 1}, weights)
        self.assertEqual(bad, weights.crash_reward)
        good, _ = compute_reward({"evaluable": True, "ate_rmse_m": 0.1, "lost_fraction": 0.0,
                                  "pose_coverage": 1.0, "scale_drift": 0.0, "budget_overrun": 0.0}, weights)
        worse, _ = compute_reward({"evaluable": True, "ate_rmse_m": 0.5, "lost_fraction": 0.2,
                                   "pose_coverage": 0.8, "scale_drift": 0.4, "budget_overrun": 0.0}, weights)
        self.assertGreater(good, worse)


if __name__ == "__main__":
    unittest.main()
