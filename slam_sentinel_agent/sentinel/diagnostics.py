"""Deterministic analysis of one run directory: metrics, trajectory accuracy, detected failure modes."""

from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from .evaluation import evaluate, load_body_to_camera, load_euroc_ground_truth, load_tum
from .knowledge import KnowledgeBase
from .settings import Settings
from .telemetry import failure_streaks, load_frames, summarize


@dataclass
class RunAnalysis:
    run_id: str
    metrics: dict[str, Any]
    findings: list[dict[str, Any]]
    streaks: list[dict[str, Any]]

    def to_dict(self) -> dict[str, Any]:
        return {"run_id": self.run_id, "metrics": self.metrics, "findings": self.findings,
                "failure_streaks": self.streaks}


_ground_truth_cache: dict[Path, Any] = {}


def ground_truth(settings: Settings):
    if settings.ground_truth_csv not in _ground_truth_cache:
        extrinsics = load_body_to_camera(settings.camera_sensor_yaml) if settings.camera_sensor_yaml.exists() else None
        _ground_truth_cache[settings.ground_truth_csv] = load_euroc_ground_truth(settings.ground_truth_csv, extrinsics)
    return _ground_truth_cache[settings.ground_truth_csv]


def analyze_run(settings: Settings, run_dir: Path, kb: KnowledgeBase) -> RunAnalysis:
    run_info = json.loads((run_dir / "run.json").read_text()) if (run_dir / "run.json").exists() else {}
    frames = load_frames(run_dir / "frames.jsonl")
    frontend = load_tum(run_dir / "trajectory_frontend.tum")
    estimator = load_tum(run_dir / "trajectory_estimator.tum")

    metrics: dict[str, Any] = summarize(frames, frontend, settings.frame_budget_ms)
    metrics["crashed"] = int(bool(run_info) and not run_info.get("ok", False) and not run_info.get("timed_out", False))
    metrics["timed_out"] = int(bool(run_info.get("timed_out", False)))
    metrics["stalled"] = int(bool(run_info.get("stalled", False)))
    metrics["run_seconds"] = run_info.get("seconds")
    metrics["pose_coverage"] = len(frontend) / max(1, metrics.get("frames_total", 0)) if frames else 0.0

    if settings.ground_truth_csv.exists():
        truth = ground_truth(settings)
        for prefix, trajectory in (("", frontend), ("estimator_", estimator)):
            result = evaluate(trajectory, truth)
            for key, value in result.to_dict().items():
                metrics[f"{prefix}{key}"] = value
    else:
        metrics["evaluable"] = False
        metrics["reason"] = f"ground truth not found: {settings.ground_truth_csv}"

    findings = [
        {"mode_id": mode.id, "title": mode.title, "severity": mode.severity, "phase": mode.phase,
         "evidence": evidence}
        for mode, evidence in kb.detect(metrics)
    ]
    analysis = RunAnalysis(run_dir.name, metrics, findings, failure_streaks(frames))
    (run_dir / "analysis.json").write_text(json.dumps(analysis.to_dict(), indent=2, default=str))
    return analysis
