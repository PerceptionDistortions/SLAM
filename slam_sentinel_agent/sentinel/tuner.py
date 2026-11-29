"""Bayesian optimization (Optuna TPE) over tuning_space.yaml, persisted across sessions.

Every completed run is reported with its reward, so the sampler's model of "which parameters work"
improves with each run. Agent hypotheses enter the same study as enqueued trials.
"""

from __future__ import annotations

from pathlib import Path
from typing import Any

import optuna
import yaml

from .runner import get_dotted
from .settings import Settings

STUDY_NAME = "slam_sentinel"
optuna.logging.set_verbosity(optuna.logging.WARNING)


def load_space(path: Path) -> dict[str, dict[str, Any]]:
    return yaml.safe_load(path.read_text()) or {}


def validate_params(space: dict[str, dict[str, Any]], params: dict[str, Any]) -> dict[str, Any]:
    """Coerce and range-check a param set. Raises ValueError with a readable message."""
    clean = {}
    for key, value in params.items():
        if key not in space:
            raise ValueError(f"{key} is not in tuning_space.yaml (allowed: {', '.join(sorted(space))})")
        spec = space[key]
        coerced = int(round(float(value))) if spec["type"] == "int" else float(value)
        if not spec["low"] <= coerced <= spec["high"]:
            raise ValueError(f"{key}={coerced} outside [{spec['low']}, {spec['high']}]")
        clean[key] = coerced
    return clean


class Tuner:
    def __init__(self, settings: Settings):
        self.settings = settings
        self.space = load_space(settings.tuning_space)
        self.study = optuna.create_study(
            study_name=STUDY_NAME,
            storage=f"sqlite:///{settings.study_db}",
            direction="maximize",
            sampler=optuna.samplers.TPESampler(seed=None, multivariate=True),
            load_if_exists=True,
        )

    def baseline_params(self) -> dict[str, Any]:
        base = yaml.safe_load(self.settings.base_config.read_text())
        return {key: get_dotted(base, key) for key in self.space}

    def enqueue(self, params: dict[str, Any]) -> None:
        """Ask the sampler to evaluate this point next (e.g. an agent hypothesis)."""
        full = {**self.baseline_params(), **validate_params(self.space, params)}
        self.study.enqueue_trial(full, skip_if_exists=True)

    def ask(self) -> optuna.trial.Trial:
        trial = self.study.ask()
        for key, spec in self.space.items():
            if spec["type"] == "int":
                trial.suggest_int(key, int(spec["low"]), int(spec["high"]), step=int(spec.get("step", 1)))
            else:
                trial.suggest_float(key, float(spec["low"]), float(spec["high"]), log=bool(spec.get("log", False)))
        return trial

    def tell(self, trial: optuna.trial.Trial, reward: float) -> None:
        self.study.tell(trial, reward)

    def report_external(self, params: dict[str, Any], reward: float) -> None:
        """Feed a run made outside ask/tell (manual or agent experiment) into the model."""
        full = {**self.baseline_params(), **validate_params(self.space, params)}
        distributions = {}
        for key, spec in self.space.items():
            if spec["type"] == "int":
                distributions[key] = optuna.distributions.IntDistribution(
                    int(spec["low"]), int(spec["high"]), step=int(spec.get("step", 1)))
            else:
                distributions[key] = optuna.distributions.FloatDistribution(float(spec["low"]), float(spec["high"]))
        # Snap ints onto the step grid so the distribution accepts them.
        for key, spec in self.space.items():
            if spec["type"] == "int":
                step = int(spec.get("step", 1))
                full[key] = int(spec["low"]) + round((int(full[key]) - int(spec["low"])) / step) * step
        try:
            self.study.add_trial(optuna.trial.create_trial(params=full, distributions=distributions, value=reward))
        except ValueError:
            # Baseline value outside the declared range: the run still exists in history, just not in the model.
            pass

    def best(self) -> dict[str, Any] | None:
        completed = [t for t in self.study.trials if t.state == optuna.trial.TrialState.COMPLETE]
        if not completed:
            return None
        best = self.study.best_trial
        return {"reward": best.value, "params": best.params, "trial": best.number}

    def parameter_importance(self) -> dict[str, float]:
        completed = [t for t in self.study.trials if t.state == optuna.trial.TrialState.COMPLETE]
        if len(completed) < 5:
            return {}
        try:
            return {k: float(v) for k, v in optuna.importance.get_param_importances(self.study).items()}
        except (RuntimeError, ValueError, ZeroDivisionError):
            return {}
