"""Per-frame telemetry (frames.jsonl) -> flat metrics used by diagnostics, reward and the agent."""

from __future__ import annotations

import json
from collections import Counter
from pathlib import Path
from typing import Any

import numpy as np

from .evaluation import Trajectory

PHASES = [
    "preprocess", "detect", "match", "correspondences", "pose", "track_update",
    "gating", "parallax", "triangulation", "landmarks_prune",
]
NON_FAILURE_STATUSES = {"ok", "first_frame"}


def load_frames(path: Path) -> list[dict[str, Any]]:
    if not path.exists():
        return []
    frames = []
    for line in path.read_text().splitlines():
        line = line.strip()
        if not line:
            continue
        try:
            frames.append(json.loads(line))
        except json.JSONDecodeError:
            # A crash can leave a truncated last line.
            continue
    return frames


def _values(frames: list[dict[str, Any]], key: str) -> np.ndarray:
    return np.array([f[key] for f in frames if isinstance(f.get(key), (int, float)) and not isinstance(f.get(key), bool)],
                    dtype=float)


def _stats(values: np.ndarray, prefix: str) -> dict[str, float]:
    if values.size == 0:
        return {}
    return {
        f"{prefix}_mean": float(values.mean()),
        f"{prefix}_p50": float(np.percentile(values, 50)),
        f"{prefix}_p95": float(np.percentile(values, 95)),
        f"{prefix}_max": float(values.max()),
        f"{prefix}_min": float(values.min()),
    }


def failure_streaks(frames: list[dict[str, Any]]) -> list[dict[str, Any]]:
    """Consecutive runs of failed frames: start/end frame, length, dominant reason."""
    streaks: list[dict[str, Any]] = []
    current: list[dict[str, Any]] = []
    for frame in frames + [{"status": "ok"}]:
        if frame.get("status") in NON_FAILURE_STATUSES:
            if current:
                reasons = Counter(f.get("fail_reason") or f.get("status") for f in current)
                streaks.append({
                    "start_frame": current[0].get("frame_id"),
                    "end_frame": current[-1].get("frame_id"),
                    "length": len(current),
                    "reasons": dict(reasons.most_common()),
                })
                current = []
        else:
            current.append(frame)
    return streaks


def _ratio(numerators: np.ndarray, denominators: np.ndarray) -> np.ndarray:
    mask = denominators > 0
    return numerators[mask] / denominators[mask]


def summarize(frames: list[dict[str, Any]], frontend: Trajectory | None = None,
              frame_budget_ms: float = 50.0) -> dict[str, Any]:
    m: dict[str, Any] = {"frames_total": len(frames)}
    if not frames:
        return m

    statuses = Counter(f.get("status", "unknown") for f in frames)
    reasons = Counter(f.get("fail_reason") for f in frames if f.get("fail_reason"))
    failed = [f for f in frames if f.get("status") not in NON_FAILURE_STATUSES]
    m["status_counts"] = dict(statuses)
    m["fail_reason_counts"] = dict(reasons)
    m["frames_ok"] = statuses.get("ok", 0)
    m["frames_failed"] = len(failed)
    m["lost_fraction"] = len(failed) / max(1, len(frames) - statuses.get("first_frame", 0))
    for status, count in statuses.items():
        m[f"status_{status}"] = count
    for reason, count in reasons.items():
        m[f"reason_{reason}"] = count

    streaks = failure_streaks(frames)
    m["failure_streaks"] = len(streaks)
    m["longest_failure_streak"] = max((s["length"] for s in streaks), default=0)
    m["first_failure_frame"] = streaks[0]["start_frame"] if streaks else None

    # Pose estimation mode over time.
    modes = [f.get("mode") for f in frames if f.get("mode")]
    m["frames_essential"] = modes.count("essential")
    m["frames_pnp"] = modes.count("pnp")
    switches = sum(1 for a, b in zip(modes, modes[1:]) if a != b)
    m["mode_switches"] = switches
    m["pnp_to_essential_switches"] = sum(1 for a, b in zip(modes, modes[1:]) if a == "pnp" and b == "essential")
    first_pnp = next((f.get("frame_id") for f in frames if f.get("mode") == "pnp"), None)
    m["frames_to_first_pnp"] = first_pnp

    # Timing.
    totals = _values(frames, "t_total_ms")
    m.update(_stats(totals, "t_total_ms"))
    if totals.size:
        m["budget_overrun_fraction"] = float((totals > frame_budget_ms).mean())
        m["budget_overrun"] = max(0.0, float(np.percentile(totals, 95)) / frame_budget_ms - 1.0)
        m["fps_mean"] = 1000.0 / float(totals.mean()) if totals.mean() > 0 else None
    phase_means = {}
    for phase in PHASES:
        values = _values(frames, f"t_{phase}_ms")
        m.update(_stats(values, f"t_{phase}_ms"))
        if values.size:
            phase_means[phase] = float(values.mean())
    total_phase = sum(phase_means.values())
    if total_phase > 0:
        for phase, mean in phase_means.items():
            m[f"share_{phase}"] = mean / total_phase
        m["dominant_phase"] = max(phase_means, key=phase_means.get)
        m["dominant_phase_share"] = phase_means[m["dominant_phase"]] / total_phase

    # Feature and geometry quality.
    for key in ["num_keypoints", "num_matches", "num_valid_correspondences", "geometric_inliers",
                "pose_inliers", "pnp_candidates", "pnp_inliers", "pnp_mean_reprojection_px",
                "triangulation_candidates", "triangulated_valid", "num_tracks", "map_landmarks_after"]:
        m.update(_stats(_values(frames, key), key))

    ok = [f for f in frames if f.get("status") == "ok"]
    corr = _values(ok, "num_valid_correspondences")
    pose_inl = _values(ok, "pose_inliers")
    if corr.size == pose_inl.size and corr.size:
        m.update(_stats(_ratio(pose_inl, corr), "pose_inlier_ratio"))
    pnp_frames = [f for f in frames if f.get("mode") == "pnp" and f.get("pnp_candidates")]
    pnp_c, pnp_i = _values(pnp_frames, "pnp_candidates"), _values(pnp_frames, "pnp_inliers")
    if pnp_c.size == pnp_i.size and pnp_c.size:
        m.update(_stats(_ratio(pnp_i, pnp_c), "pnp_inlier_ratio"))
    tri_frames = [f for f in frames if f.get("triangulation_candidates")]
    tri_c, tri_v = _values(tri_frames, "triangulation_candidates"), _values(tri_frames, "triangulated_valid")
    if tri_c.size == tri_v.size and tri_c.size:
        m.update(_stats(_ratio(tri_v, tri_c), "triangulation_success_ratio"))
    keyframes = sum(1 for f in frames if f.get("keyframe") is True)
    m["keyframes_created"] = keyframes
    m["keyframe_rate"] = keyframes / max(1, len(ok))
    last = frames[-1]
    m["final_map_landmarks"] = last.get("map_landmarks_after", last.get("map_landmarks"))
    m["final_map_keyframes"] = last.get("map_keyframes")

    # Cost growth: does pose time scale with the number of tracks (e.g. linear search per match)?
    pairs = [(f["num_tracks"], f["t_pose_ms"]) for f in frames
             if isinstance(f.get("num_tracks"), (int, float)) and isinstance(f.get("t_pose_ms"), (int, float))]
    if len(pairs) >= 20:
        tracks, pose_ms = np.array(pairs, dtype=float).T
        if tracks.std() > 0 and pose_ms.std() > 0:
            m["pose_time_vs_tracks_corr"] = float(np.corrcoef(tracks, pose_ms)[0, 1])
            m["pose_time_ms_per_1k_tracks"] = float(np.polyfit(tracks, pose_ms, 1)[0] * 1000.0)

    # Translation step lengths while in essential-matrix mode.
    if frontend is not None and len(frontend) >= 3:
        mode_by_time = {round(float(f["timestamp"]), 6): f.get("mode") for f in frames if "timestamp" in f}
        steps = np.linalg.norm(np.diff(frontend.positions, axis=0), axis=1)
        step_modes = [mode_by_time.get(round(float(t), 6)) for t in frontend.timestamps[1:]]
        ess = np.array([s for s, mode in zip(steps, step_modes) if mode == "essential"])
        if ess.size >= 3:
            m["essential_step_mean"] = float(ess.mean())
            m["essential_step_cv"] = float(ess.std() / ess.mean()) if ess.mean() > 0 else None
        pnp_steps = np.array([s for s, mode in zip(steps, step_modes) if mode == "pnp"])
        if pnp_steps.size >= 3:
            m["pnp_step_mean"] = float(pnp_steps.mean())
            m["pnp_step_cv"] = float(pnp_steps.std() / pnp_steps.mean()) if pnp_steps.mean() > 0 else None
    return m


def frame_window(frames: list[dict[str, Any]], start: int, end: int,
                 keys: list[str] | None = None, limit: int = 60) -> list[dict[str, Any]]:
    rows = [f for f in frames if isinstance(f.get("frame_id"), (int, float)) and start <= f["frame_id"] <= end]
    if keys:
        rows = [{k: f.get(k) for k in ["frame_id", "status", *keys] if k in f} for f in rows]
    return rows[:limit]
