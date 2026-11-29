"""Scalar reward for one run. Higher is better; used by the optimizer and to judge experiments."""

from __future__ import annotations

from typing import Any

from .settings import RewardWeights


def compute_reward(metrics: dict[str, Any], weights: RewardWeights) -> tuple[float, dict[str, float]]:
    if metrics.get("crashed") or metrics.get("timed_out") or not metrics.get("evaluable"):
        return weights.crash_reward, {"not_evaluable": weights.crash_reward}

    terms = {
        "ate": -weights.ate_weight * float(metrics["ate_rmse_m"]),
        # Lost frames and missing poses both mean the trajectory does not cover the sequence.
        "lost": -weights.lost_weight * max(float(metrics.get("lost_fraction", 0.0)),
                                           1.0 - float(metrics.get("pose_coverage", 1.0))),
        "scale_drift": -weights.scale_drift_weight * float(metrics.get("scale_drift") or 0.0),
        "runtime": -weights.runtime_weight * float(metrics.get("budget_overrun", 0.0)),
    }
    return sum(terms.values()), terms
