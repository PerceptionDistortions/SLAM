"""Deterministic Markdown report for one run (no LLM)."""

from __future__ import annotations

from typing import Any

from .diagnostics import RunAnalysis
from .knowledge import KnowledgeBase
from .telemetry import PHASES


def _fmt(value: Any, digits: int = 3) -> str:
    if value is None:
        return "-"
    if isinstance(value, float):
        return f"{value:.{digits}f}"
    return str(value)


def render(analysis: RunAnalysis, kb: KnowledgeBase, reward: float, reward_terms: dict[str, float],
           params: dict[str, Any]) -> str:
    m = analysis.metrics
    lines = [f"# SLAM Sentinel report: {analysis.run_id}", ""]
    lines += [f"**Reward:** {reward:.3f}  (" + ", ".join(f"{k} {v:.3f}" for k, v in reward_terms.items()) + ")", ""]
    if params:
        lines += ["**Parameter overrides:** " + ", ".join(f"`{k}={v}`" for k, v in sorted(params.items())), ""]

    lines += ["## Trajectory (Sim(3)-aligned)", "", "| | Frontend | Estimator |", "|---|---|---|"]
    for key, label in [("evaluable", "Evaluable"), ("num_poses", "Poses"), ("ate_rmse_m", "ATE RMSE (m)"),
                       ("ate_max_m", "ATE max (m)"), ("rpe_1s_rmse_m", "RPE 1 s RMSE (m)"),
                       ("sim3_scale", "Sim(3) scale"), ("scale_drift", "Scale drift (max/min - 1)")]:
        lines.append(f"| {label} | {_fmt(m.get(key))} | {_fmt(m.get('estimator_' + key))} |")
    if not m.get("evaluable"):
        lines += ["", f"Not evaluable: {m.get('reason', '')}"]
    lines.append("")

    lines += ["## Tracking", "",
              f"- Frames: {m.get('frames_total', 0)}, ok {m.get('frames_ok', 0)}, failed {m.get('frames_failed', 0)} "
              f"(lost fraction {_fmt(m.get('lost_fraction'))}, pose coverage {_fmt(m.get('pose_coverage'))})",
              f"- Mode: essential {m.get('frames_essential', 0)} frames, PnP {m.get('frames_pnp', 0)} frames, "
              f"first PnP at frame {_fmt(m.get('frames_to_first_pnp'))}, PnP->essential switches "
              f"{m.get('pnp_to_essential_switches', 0)}",
              f"- Longest failure streak: {m.get('longest_failure_streak', 0)} frames",
              f"- Status counts: {m.get('status_counts', {})}",
              f"- Failure reasons: {m.get('fail_reason_counts', {}) or '-'}", ""]

    lines += ["## Timing per phase (ms)", "", "| Phase | mean | p95 | max | share |", "|---|---|---|---|---|"]
    for phase in PHASES:
        if f"t_{phase}_ms_mean" in m:
            lines.append(f"| {phase} | {_fmt(m[f't_{phase}_ms_mean'], 2)} | {_fmt(m.get(f't_{phase}_ms_p95'), 2)} | "
                         f"{_fmt(m.get(f't_{phase}_ms_max'), 2)} | {_fmt(m.get(f'share_{phase}'), 2)} |")
    lines += [f"| **total** | {_fmt(m.get('t_total_ms_mean'), 2)} | {_fmt(m.get('t_total_ms_p95'), 2)} | "
              f"{_fmt(m.get('t_total_ms_max'), 2)} | |", "",
              f"Budget overrun fraction: {_fmt(m.get('budget_overrun_fraction'))}", ""]

    lines += ["## Detected failure modes", ""]
    if not analysis.findings:
        lines += ["None detected.", ""]
    for finding in analysis.findings:
        mode = kb.by_id[finding["mode_id"]]
        evidence = ", ".join(f"{k}={_fmt(v)}" for k, v in finding["evidence"].items())
        lines += [f"### {mode.id} ({mode.severity}, {mode.phase})", "", f"**{mode.title}**", "",
                  f"Evidence: {evidence}", "", mode.mechanism.strip(), ""]
        if mode.root_causes:
            lines += ["Likely causes:"] + [f"- {c}" for c in mode.root_causes] + [""]
        if mode.fixes:
            lines += ["Fixes:"] + [f"- {f}" for f in mode.fixes] + [""]

    if analysis.streaks:
        lines += ["## Longest failure streaks", "", "| Frames | Length | Reasons |", "|---|---|---|"]
        for streak in sorted(analysis.streaks, key=lambda s: -s["length"])[:8]:
            lines.append(f"| {streak['start_frame']}-{streak['end_frame']} | {streak['length']} | {streak['reasons']} |")
        lines.append("")
    return "\n".join(lines)
