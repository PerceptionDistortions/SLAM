"""Trajectory accuracy for monocular SLAM: Sim(3)-aligned ATE, RPE and scale drift.

Monocular scale is unobservable, so the estimate is aligned to ground truth with a similarity
transform (rotation, translation, scale) before any error is measured.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any

import numpy as np
import yaml


@dataclass
class Trajectory:
    timestamps: np.ndarray  # (N,) seconds
    positions: np.ndarray   # (N, 3)

    def __len__(self) -> int:
        return len(self.timestamps)


def load_tum(path: Path) -> Trajectory:
    if not path.exists() or path.stat().st_size == 0:
        return Trajectory(np.empty(0), np.empty((0, 3)))
    data = np.loadtxt(path, ndmin=2)
    return Trajectory(data[:, 0], data[:, 1:4])


def quat_wxyz_to_matrix(q: np.ndarray) -> np.ndarray:
    w, x, y, z = q / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def load_body_to_camera(sensor_yaml: Path) -> np.ndarray:
    """T_BS (sensor/camera pose in the body frame) from a EuRoC sensor.yaml."""
    text = "\n".join(line for line in sensor_yaml.read_text().splitlines() if not line.startswith("%YAML"))
    data = yaml.safe_load(text)
    return np.array(data["T_BS"]["data"], dtype=float).reshape(4, 4)


def load_euroc_ground_truth(csv_path: Path, body_to_camera: np.ndarray | None = None) -> Trajectory:
    """Camera positions in the world frame from EuRoC state_groundtruth_estimate0 (body poses)."""
    data = np.loadtxt(csv_path, delimiter=",", comments="#", ndmin=2)
    timestamps = data[:, 0] * 1e-9
    positions = data[:, 1:4].copy()
    if body_to_camera is not None:
        lever_arm = body_to_camera[:3, 3]
        for i in range(len(data)):
            positions[i] += quat_wxyz_to_matrix(data[i, 4:8]) @ lever_arm
    return Trajectory(timestamps, positions)


def associate(estimate: Trajectory, truth: Trajectory, max_dt: float = 0.02) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Nearest-timestamp pairs. Returns (timestamps, estimate positions, truth positions)."""
    if len(estimate) == 0 or len(truth) == 0:
        return np.empty(0), np.empty((0, 3)), np.empty((0, 3))
    order = np.argsort(truth.timestamps)
    gt_t = truth.timestamps[order]
    gt_p = truth.positions[order]
    idx = np.clip(np.searchsorted(gt_t, estimate.timestamps), 1, len(gt_t) - 1)
    left, right = gt_t[idx - 1], gt_t[idx]
    nearest = np.where(np.abs(estimate.timestamps - left) <= np.abs(estimate.timestamps - right), idx - 1, idx)
    keep = np.abs(gt_t[nearest] - estimate.timestamps) <= max_dt
    return estimate.timestamps[keep], estimate.positions[keep], gt_p[nearest[keep]]


def umeyama_sim3(source: np.ndarray, target: np.ndarray) -> tuple[float, np.ndarray, np.ndarray]:
    """Least-squares (s, R, t) with target ~= s * R @ source + t (Umeyama 1991)."""
    mu_s, mu_t = source.mean(axis=0), target.mean(axis=0)
    xs, xt = source - mu_s, target - mu_t
    cov = xt.T @ xs / len(source)
    u, d, vt = np.linalg.svd(cov)
    sign = np.eye(3)
    if np.linalg.det(u) * np.linalg.det(vt) < 0:
        sign[2, 2] = -1
    rotation = u @ sign @ vt
    variance = (xs ** 2).sum() / len(source)
    scale = float(np.trace(np.diag(d) @ sign) / variance) if variance > 1e-12 else 1.0
    translation = mu_t - scale * rotation @ mu_s
    return scale, rotation, translation


@dataclass
class TrajectoryMetrics:
    evaluable: bool
    reason: str = ""
    num_poses: int = 0
    num_associated: int = 0
    duration_s: float = 0.0
    gt_path_length_m: float = 0.0
    ate_rmse_m: float | None = None
    ate_mean_m: float | None = None
    ate_max_m: float | None = None
    rpe_1s_rmse_m: float | None = None
    sim3_scale: float | None = None
    scale_drift: float | None = None          # max/min segment scale - 1
    segment_scales: list[float] | None = None

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


def _segment_scales(est: np.ndarray, gt: np.ndarray, segments: int = 5, min_points: int = 15) -> list[float]:
    scales = []
    for chunk_est, chunk_gt in zip(np.array_split(est, segments), np.array_split(gt, segments)):
        if len(chunk_est) < min_points:
            continue
        # A segment that barely moves gives no scale information.
        if np.linalg.norm(chunk_gt.max(axis=0) - chunk_gt.min(axis=0)) < 0.2:
            continue
        scale, _, _ = umeyama_sim3(chunk_est, chunk_gt)
        if scale > 0:
            scales.append(scale)
    return scales


def evaluate(estimate: Trajectory, truth: Trajectory, min_poses: int = 10) -> TrajectoryMetrics:
    if len(estimate) < min_poses:
        return TrajectoryMetrics(False, f"only {len(estimate)} estimated poses", num_poses=len(estimate))

    t, est, gt = associate(estimate, truth)
    if len(t) < min_poses:
        return TrajectoryMetrics(False, f"only {len(t)} poses matched ground truth timestamps",
                                 num_poses=len(estimate), num_associated=len(t))
    if np.linalg.norm(est.max(axis=0) - est.min(axis=0)) < 1e-9:
        return TrajectoryMetrics(False, "estimated trajectory does not move",
                                 num_poses=len(estimate), num_associated=len(t))

    scale, rotation, translation = umeyama_sim3(est, gt)
    aligned = (scale * (rotation @ est.T)).T + translation
    errors = np.linalg.norm(aligned - gt, axis=1)

    # RPE over ~1 s windows on aligned positions.
    rpe = []
    j = 0
    for i in range(len(t)):
        while j < len(t) and t[j] - t[i] < 1.0:
            j += 1
        if j >= len(t):
            break
        rpe.append(np.linalg.norm((aligned[j] - aligned[i]) - (gt[j] - gt[i])))

    seg_scales = _segment_scales(est, gt)
    drift = (max(seg_scales) / min(seg_scales) - 1.0) if len(seg_scales) >= 2 else None

    return TrajectoryMetrics(
        evaluable=True,
        num_poses=len(estimate),
        num_associated=len(t),
        duration_s=float(t[-1] - t[0]),
        gt_path_length_m=float(np.linalg.norm(np.diff(gt, axis=0), axis=1).sum()),
        ate_rmse_m=float(np.sqrt(np.mean(errors ** 2))),
        ate_mean_m=float(errors.mean()),
        ate_max_m=float(errors.max()),
        rpe_1s_rmse_m=float(np.sqrt(np.mean(np.square(rpe)))) if rpe else None,
        sim3_scale=float(scale),
        scale_drift=float(drift) if drift is not None else None,
        segment_scales=[float(s) for s in seg_scales],
    )
