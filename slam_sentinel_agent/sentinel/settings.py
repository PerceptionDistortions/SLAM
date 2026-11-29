"""Settings loaded from sentinel_config.yaml, with every path resolved to an absolute Path."""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

import yaml

AGENT_DIR = Path(__file__).resolve().parent.parent
DEFAULT_CONFIG = AGENT_DIR / "sentinel_config.yaml"


@dataclass(frozen=True)
class RewardWeights:
    ate_weight: float = 1.0
    lost_weight: float = 1.0
    scale_drift_weight: float = 0.5
    runtime_weight: float = 0.2
    crash_reward: float = -10.0


@dataclass(frozen=True)
class AgentSettings:
    model: str = "claude-opus-5-5"
    effort: str = "high"
    max_iterations: int = 40
    max_tokens: int = 16000


@dataclass(frozen=True)
class Settings:
    project_root: Path
    build_dir: Path
    slam_binary: Path
    base_config: Path
    runs_dir: Path
    state_dir: Path
    dataset_root: Path
    ground_truth_csv: Path
    camera_sensor_yaml: Path
    tuning_space: Path
    knowledge_base: Path
    run_timeout_seconds: int = 1800
    stall_seconds: float = 60.0
    frame_budget_ms: float = 50.0
    reward: RewardWeights = field(default_factory=RewardWeights)
    agent: AgentSettings = field(default_factory=AgentSettings)

    @property
    def history_db(self) -> Path:
        return self.state_dir / "history.sqlite"

    @property
    def study_db(self) -> Path:
        return self.state_dir / "optuna.sqlite"


def load_settings(config_path: Path = DEFAULT_CONFIG) -> Settings:
    raw = yaml.safe_load(config_path.read_text()) or {}
    root = (config_path.parent / raw.get("project_root", "..")).resolve()

    def project_path(key: str, default: str) -> Path:
        value = Path(raw.get(key, default))
        return value if value.is_absolute() else root / value

    dataset_root = project_path("dataset_root", "datasets/euroc/mav0")
    settings = Settings(
        project_root=root,
        build_dir=project_path("build_dir", "build"),
        slam_binary=project_path("slam_binary", "build/slam_app"),
        base_config=project_path("base_config", "config/tempconfig.yaml"),
        runs_dir=project_path("runs_dir", "slam_sentinel_agent/runs"),
        state_dir=project_path("state_dir", "slam_sentinel_agent/state"),
        dataset_root=dataset_root,
        ground_truth_csv=dataset_root / raw.get("ground_truth_csv", "state_groundtruth_estimate0/data.csv"),
        camera_sensor_yaml=dataset_root / raw.get("camera_sensor_yaml", "cam0/sensor.yaml"),
        tuning_space=AGENT_DIR / "tuning_space.yaml",
        knowledge_base=AGENT_DIR / "knowledge" / "slam_failure_modes.yaml",
        run_timeout_seconds=int(raw.get("run_timeout_seconds", 1800)),
        stall_seconds=float(raw.get("stall_seconds", 60.0)),
        frame_budget_ms=float(raw.get("frame_budget_ms", 50.0)),
        reward=RewardWeights(**(raw.get("reward") or {})),
        agent=AgentSettings(**(raw.get("agent") or {})),
    )
    settings.runs_dir.mkdir(parents=True, exist_ok=True)
    settings.state_dir.mkdir(parents=True, exist_ok=True)
    return settings
