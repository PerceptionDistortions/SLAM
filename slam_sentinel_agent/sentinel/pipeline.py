"""One learning step: run -> analyze -> reward -> record -> update optimizer -> close experiment."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

from .diagnostics import RunAnalysis, analyze_run
from .history import History
from .knowledge import KnowledgeBase
from .report import render
from .reward import compute_reward
from .runner import RunResult, build, execute
from .settings import Settings, load_settings
from .tuner import Tuner


@dataclass
class Context:
    settings: Settings
    kb: KnowledgeBase
    history: History
    tuner: Tuner

    @classmethod
    def create(cls) -> "Context":
        settings = load_settings()
        return cls(settings, KnowledgeBase.load(settings.knowledge_base), History(settings.history_db), Tuner(settings))


@dataclass
class StepResult:
    run: RunResult
    analysis: RunAnalysis
    reward: float
    reward_terms: dict[str, float]
    experiment: dict[str, Any] | None = None


def ensure_built(ctx: Context) -> None:
    result = build(ctx.settings)
    if not result.ok:
        raise RuntimeError(f"Build failed:\n{result.log_tail}")


def run_step(ctx: Context, params: dict[str, Any], label: str | None = None,
             trial=None, experiment_id: int | None = None) -> StepResult:
    run = execute(ctx.settings, params, label)
    analysis = analyze_run(ctx.settings, run.run_dir, ctx.kb)
    reward, terms = compute_reward(analysis.metrics, ctx.settings.reward)
    ctx.history.record_run(run.to_dict(), reward, terms, analysis.metrics, analysis.findings,
                           trial.number if trial is not None else None, label)

    if trial is not None:
        ctx.tuner.tell(trial, reward)
    else:
        ctx.tuner.report_external(params, reward)

    experiment = ctx.history.complete_experiment(experiment_id, run.run_id) if experiment_id is not None else None
    (run.run_dir / "report.md").write_text(render(analysis, ctx.kb, reward, terms, params))
    return StepResult(run, analysis, reward, terms, experiment)


def tune_step(ctx: Context) -> StepResult:
    """Pending agent experiments first (targeted hypotheses), then a Bayesian-optimization trial."""
    pending = ctx.history.pending_experiments()
    if pending:
        exp = pending[0]
        return run_step(ctx, exp["param_changes"], label=f"exp{exp['id']}", experiment_id=exp["id"])
    trial = ctx.tuner.ask()
    return run_step(ctx, dict(trial.params), label=f"trial{trial.number}", trial=trial)
