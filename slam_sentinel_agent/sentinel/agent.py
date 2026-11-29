"""Root-cause analysis agent (Claude, Messages API tool runner).

The agent reads deterministic diagnostics, telemetry, the knowledge base, past experiments and the
source code, then writes a root-cause report. It may propose parameter experiments (queued for the
optimizer) and record lessons. It cannot edit code or start runs.
"""

from __future__ import annotations

import json
import re
from pathlib import Path
from typing import Any

import anthropic
from anthropic import beta_tool
from anthropic.lib.tools import ToolError
import yaml

from .diagnostics import analyze_run
from .history import History
from .knowledge import KnowledgeBase
from .runner import get_dotted
from .settings import Settings
from .telemetry import frame_window, load_frames
from .tuner import Tuner, validate_params

MAX_RESULT_CHARS = 20000
SOURCE_DIRS = ("include", "src", "config")
SOURCE_SUFFIXES = {".h", ".hpp", ".cpp", ".cc", ".yaml", ".yml", ".txt"}

SYSTEM_PROMPT = """You are SLAM Sentinel, an expert in monocular visual SLAM (multiple-view geometry, \
initialization and scale, tracking, mapping, bundle adjustment, real-time performance) reviewing runs of \
a C++ SLAM pipeline on the EuRoC dataset.

Your job for each request: find the root causes of inaccurate trajectories, tracking failures and \
inefficient phases, and say what to change.

How to work:
- Start from the deterministic findings you are given. They are symptoms with evidence; your job is \
the cause behind them.
- Verify before you claim. Check the telemetry (get_frames, get_run_analysis) and read the code that \
produces the behaviour (search_source, read_source). A root cause is confirmed only when telemetry and \
code agree; otherwise call it probable or a hypothesis.
- Prefer the earliest failure in the causal chain. Initialization and scale problems usually explain \
later PnP, drift and ATE symptoms; say which findings are consequences of which.
- Use the knowledge base for mechanisms and known causes, and get_fix_statistics / get_lessons for what \
has already been tried in this codebase. Do not re-propose an experiment that already failed.
- Distinguish code defects from parameter problems. Propose experiments (propose_experiment) only for \
parameters in the tuning space and only when a parameter plausibly addresses the cause. Change one or \
two related parameters per experiment so the outcome can be attributed. Recommend code changes in the \
report instead of forcing them into parameter experiments.
- Record a lesson (record_lesson) only for a root cause confirmed by both telemetry and code, with the \
file:line evidence.
- Monocular trajectories are scale-ambiguous; ATE is reported after Sim(3) alignment.

Final answer: a Markdown report with these sections:
1. Summary (3-5 sentences: the main root cause and its effect on the trajectory)
2. Root causes, ordered by impact. For each: claim, mechanism, evidence (metric values and \
file:line references), confidence (confirmed / probable / hypothesis), and which findings it explains
3. Inefficient phases (timing evidence, cause, fix)
4. Recommended code changes, in order
5. Experiments proposed (ids and hypotheses), or why none
6. Open questions: what extra telemetry would settle the uncertain points

Knowledge base index (query_knowledge_base for details):
{kb_index}
"""


def _clip(value: Any) -> str:
    text = value if isinstance(value, str) else json.dumps(value, indent=1, default=str)
    if len(text) > MAX_RESULT_CHARS:
        text = text[:MAX_RESULT_CHARS] + f"\n... [truncated, {len(text) - MAX_RESULT_CHARS} more characters]"
    return text


class SentinelAgent:
    def __init__(self, settings: Settings, kb: KnowledgeBase, history: History, tuner: Tuner):
        self.settings = settings
        self.kb = kb
        self.history = history
        self.tuner = tuner
        self.root = settings.project_root.resolve()
        self.proposed: list[int] = []

    # ------------------------------------------------------------------ helpers
    def _run_dir(self, run_id: str) -> Path:
        path = (self.settings.runs_dir / run_id).resolve()
        if path.parent != self.settings.runs_dir.resolve() or not path.is_dir():
            raise ToolError(f"Unknown run_id: {run_id}")
        return path

    def _source_path(self, relative: str) -> Path:
        path = (self.root / relative).resolve()
        allowed = [self.root / d for d in SOURCE_DIRS] + [self.root / "CMakeLists.txt"]
        if not any(path == a or a in path.parents for a in allowed):
            raise ToolError(
                f"Access denied: {relative}. Allowed: {', '.join(SOURCE_DIRS)}, CMakeLists.txt")
        return path

    def _analysis(self, run_id: str) -> dict[str, Any]:
        run_dir = self._run_dir(run_id)
        cached = run_dir / "analysis.json"
        if cached.exists():
            return json.loads(cached.read_text())
        return analyze_run(self.settings, run_dir, self.kb).to_dict()

    # ------------------------------------------------------------------ tools
    def tools(self) -> list[Any]:
        agent = self

        @beta_tool
        def list_runs(limit: int = 10) -> str:
            """List recent runs with reward, detected failure modes and parameter overrides.

            Args:
                limit: Maximum number of runs, newest first.
            """
            return _clip(agent.history.runs(min(max(limit, 1), 50)))

        @beta_tool
        def get_run_analysis(run_id: str, include_all_metrics: bool = False) -> str:
            """Deterministic analysis of a run: trajectory accuracy, telemetry metrics, detected failure modes
            with evidence, and failure streaks.

            Args:
                run_id: Run identifier from list_runs.
                include_all_metrics: Include every per-phase statistic (larger output).
            """
            analysis = agent._analysis(run_id)
            metrics = analysis["metrics"]
            if not include_all_metrics:
                metrics = {k: v for k, v in metrics.items()
                           if not re.search(r"_(p50|min)$", k) and not k.startswith(("reason_", "status_"))}
            return _clip({**analysis, "metrics": metrics, "failure_streaks": analysis["failure_streaks"][:15]})

        @beta_tool
        def compare_runs(run_a: str, run_b: str) -> str:
            """Compare two runs: parameter differences, metric changes and failure modes gained or lost.

            Args:
                run_a: Reference run id.
                run_b: Run id to compare against the reference.
            """
            a, b = agent._analysis(run_a), agent._analysis(run_b)
            ra, rb = agent.history.run(run_a) or {}, agent.history.run(run_b) or {}
            pa, pb = ra.get("params") or {}, rb.get("params") or {}
            numeric = {}
            for key, va in a["metrics"].items():
                vb = b["metrics"].get(key)
                if isinstance(va, (int, float)) and isinstance(vb, (int, float)) and va != vb \
                        and not re.search(r"_(p50|min)$", key):
                    numeric[key] = {"a": va, "b": vb}
            modes_a = {f["mode_id"] for f in a["findings"]}
            modes_b = {f["mode_id"] for f in b["findings"]}
            return _clip({
                "reward": {"a": ra.get("reward"), "b": rb.get("reward")},
                "param_changes": {k: {"a": pa.get(k), "b": pb.get(k)} for k in sorted(set(pa) | set(pb))
                                  if pa.get(k) != pb.get(k)},
                "modes_resolved_in_b": sorted(modes_a - modes_b),
                "modes_new_in_b": sorted(modes_b - modes_a),
                "metric_changes": numeric,
            })

        @beta_tool
        def get_frames(run_id: str, start_frame: int, end_frame: int, keys: list[str] | None = None) -> str:
            """Per-frame telemetry rows for a frame range (counts, timings in ms, mode, status, fail_reason).

            Args:
                run_id: Run identifier.
                start_frame: First frame id (inclusive).
                end_frame: Last frame id (inclusive). At most 60 rows are returned.
                keys: Optional subset of fields, e.g. ["mode", "num_matches", "pose_inliers", "t_pose_ms"].
            """
            frames = load_frames(agent._run_dir(run_id) / "frames.jsonl")
            return _clip(frame_window(frames, start_frame, end_frame, keys))

        @beta_tool
        def query_knowledge_base(query: str) -> str:
            """Look up failure modes in the expert knowledge base by id (e.g. SCALE_DRIFT) or keyword.

            Args:
                query: Failure mode id or keyword such as "parallax", "pnp", "scale".
            """
            matches = agent.kb.search(query)
            return _clip([m.to_dict() for m in matches[:6]] or f"No failure mode matches {query!r}.")

        @beta_tool
        def get_fix_statistics(mode_id: str) -> str:
            """Empirical record for a failure mode in this codebase: how often it was detected, experiments
            run against it, and whether they improved reward or resolved the mode.

            Args:
                mode_id: Failure mode id from the knowledge base.
            """
            return _clip(agent.history.fix_statistics(mode_id))

        @beta_tool
        def get_lessons() -> str:
            """Confirmed lessons from earlier analyses (root cause, evidence, fix, confidence)."""
            return _clip(agent.history.lessons() or "No lessons recorded yet.")

        @beta_tool
        def search_source(pattern: str, path: str = "src") -> str:
            """Search the SLAM source with a regular expression. Returns file:line matches (max 60).

            Args:
                pattern: Python regular expression, e.g. "getLandmarkCount\\(\\) >= ".
                path: Directory or file under include/, src/ or config/ to search.
            """
            try:
                regex = re.compile(pattern)
            except re.error as exc:
                raise ToolError(f"Invalid regex: {exc}")
            base = agent._source_path(path)
            files = [base] if base.is_file() else sorted(p for p in base.rglob("*") if p.suffix in SOURCE_SUFFIXES)
            hits = []
            for file in files:
                for number, line in enumerate(file.read_text(errors="replace").splitlines(), 1):
                    if regex.search(line):
                        hits.append(f"{file.relative_to(agent.root)}:{number}: {line.strip()[:200]}")
                        if len(hits) >= 60:
                            return _clip("\n".join(hits) + "\n... [more matches; narrow the pattern]")
            return _clip("\n".join(hits) or "No matches.")

        @beta_tool
        def read_source(path: str, start_line: int = 1, end_line: int = 200) -> str:
            """Read lines of a source file under include/, src/ or config/ (max 250 lines per call).

            Args:
                path: File path relative to the project root, e.g. "src/Frontend/VisualFrontend/Pipeline/MonocularVisualFrontend.cpp".
                start_line: First line (1-based).
                end_line: Last line (inclusive).
            """
            file = agent._source_path(path)
            if not file.is_file():
                raise ToolError(f"Not a file: {path}")
            lines = file.read_text(errors="replace").splitlines()
            start = max(1, start_line)
            end = min(len(lines), end_line, start + 249)
            body = "\n".join(f"{n:5d}  {lines[n - 1]}" for n in range(start, end + 1))
            return _clip(f"{path} lines {start}-{end} of {len(lines)}\n{body}")

        @beta_tool
        def get_tuning_space() -> str:
            """Tunable parameters with ranges, baseline values, best values found so far and their
            estimated importance."""
            return _clip({
                "space": agent.tuner.space,
                "baseline": agent.tuner.baseline_params(),
                "best": agent.tuner.best(),
                "importance": agent.tuner.parameter_importance(),
            })

        @beta_tool
        def get_run_config_value(run_id: str, key: str) -> str:
            """Value of a dotted config key as used by a run, e.g. "pnp.minimum_landmark_pnp".

            Args:
                run_id: Run identifier.
                key: Dotted YAML path.
            """
            config = yaml.safe_load((agent._run_dir(run_id) / "config.yaml").read_text())
            try:
                return _clip({key: get_dotted(config, key)})
            except (KeyError, TypeError):
                raise ToolError(f"Key not found: {key}")

        @beta_tool
        def propose_experiment(base_run_id: str, param_changes: dict[str, float], hypothesis: str,
                               mode_id: str | None = None) -> str:
            """Queue a parameter experiment. It runs in the next tuning cycle and its outcome (reward change,
            whether the failure mode disappears) is recorded against mode_id.

            Args:
                base_run_id: Run whose parameters the changes apply on top of.
                param_changes: Dotted keys from the tuning space mapped to new values.
                hypothesis: What should change and why, e.g. "Lower parallax gate lets more tracks triangulate,
                    so PnP starts earlier".
                mode_id: Failure mode the experiment targets.
            """
            if mode_id and mode_id not in agent.kb.by_id:
                raise ToolError(f"Unknown mode_id {mode_id}")
            base = agent.history.run(base_run_id)
            if base is None:
                raise ToolError(f"Unknown base run {base_run_id}")
            try:
                changes = validate_params(agent.tuner.space, param_changes)
            except ValueError as exc:
                raise ToolError(str(exc))
            params = {**(base.get("params") or {}), **changes}
            for previous in agent.history.experiments(mode_id):
                if previous["param_changes"] == params:
                    return f"Already tried as experiment {previous['id']} (status {previous['status']}, " \
                           f"reward_delta {previous['reward_delta']}). Not queued again."
            experiment_id = agent.history.add_experiment(base_run_id, hypothesis, params, mode_id)
            agent.proposed.append(experiment_id)
            return f"Queued experiment {experiment_id}: {json.dumps(changes)}"

        @beta_tool
        def record_lesson(root_cause: str, evidence: str, confidence: str, mode_id: str | None = None,
                          fix: str | None = None, run_ids: list[str] | None = None) -> str:
            """Save a confirmed root cause so later analyses start from it.

            Args:
                root_cause: The cause in one or two sentences.
                evidence: Telemetry values and file:line references supporting it.
                confidence: "confirmed" or "probable".
                mode_id: Related failure mode id.
                fix: The fix that addresses it.
                run_ids: Runs that show it.
            """
            if confidence not in ("confirmed", "probable"):
                raise ToolError('confidence must be "confirmed" or "probable"')
            commit = (agent.history.run(run_ids[0]) or {}).get("git_commit") if run_ids else None
            lesson_id = agent.history.add_lesson(root_cause, evidence, confidence, mode_id, fix, run_ids, commit)
            return f"Recorded lesson {lesson_id}."

        return [list_runs, get_run_analysis, compare_runs, get_frames, query_knowledge_base, get_fix_statistics,
                get_lessons, search_source, read_source, get_tuning_space, get_run_config_value,
                propose_experiment, record_lesson]

    # ------------------------------------------------------------------ run
    def analyze(self, run_id: str, question: str | None = None, verbose: bool = True) -> str:
        analysis = self._analysis(run_id)
        brief = {
            "run_id": run_id,
            "findings": [{"mode_id": f["mode_id"], "severity": f["severity"], "evidence": f["evidence"]}
                         for f in analysis["findings"]],
            "key_metrics": {k: analysis["metrics"].get(k) for k in (
                "evaluable", "reason", "ate_rmse_m", "rpe_1s_rmse_m", "scale_drift", "sim3_scale",
                "estimator_ate_rmse_m", "pose_coverage", "lost_fraction", "frames_total", "frames_essential",
                "frames_pnp", "frames_to_first_pnp", "longest_failure_streak", "t_total_ms_mean",
                "t_total_ms_p95", "dominant_phase", "dominant_phase_share", "crashed", "timed_out")},
            "pending_experiments": len(self.history.pending_experiments()),
            "lessons_recorded": len(self.history.lessons()),
        }
        task = question or "Find the root causes of this run's trajectory error, tracking failures and slow phases."
        user_message = (
            f"{task}\n\nRun brief (deterministic diagnostics):\n```json\n{json.dumps(brief, indent=1, default=str)}\n```\n"
            "Check get_lessons first. Then investigate and write the report."
        )

        client = anthropic.Anthropic()
        runner = client.beta.messages.tool_runner(
            model=self.settings.agent.model,
            max_tokens=self.settings.agent.max_tokens,
            max_iterations=self.settings.agent.max_iterations,
            system=SYSTEM_PROMPT.format(kb_index=self.kb.index()),
            tools=self.tools(),
            messages=[{"role": "user", "content": user_message}],
            output_config={"effort": self.settings.agent.effort},
            cache_control={"type": "ephemeral"},
            betas=["server-side-fallback-2026-07-01"],
            fallbacks="default",
        )

        final = None
        for message in runner:
            final = message
            if verbose:
                for block in message.content:
                    if block.type == "tool_use":
                        print(f"  -> {block.name}({json.dumps(block.input, default=str)[:140]})")

        if final is None:
            raise RuntimeError("Agent returned no message.")
        if final.stop_reason == "refusal":
            details = getattr(final, "stop_details", None)
            raise RuntimeError(f"Request declined ({getattr(details, 'category', None)}).")
        report = "\n".join(block.text for block in final.content if block.type == "text").strip()
        if final.stop_reason == "max_tokens":
            report += "\n\n[Report truncated: max_tokens reached.]"
        if not report:
            report = (f"[No final report: the agent stopped with stop_reason={final.stop_reason} "
                      f"(max_iterations={self.settings.agent.max_iterations} may have been reached).]")
        (self._run_dir(run_id) / "agent_report.md").write_text(report + "\n")
        return report
