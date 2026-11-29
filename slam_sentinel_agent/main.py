"""SLAM Sentinel command line.

  python main.py architecture                 architecture contract check (no run)
  python main.py run [--set key=value ...]    build, run once, analyze, record
  python main.py report [RUN_ID]              deterministic report of a run (latest by default)
  python main.py analyze [RUN_ID]             AI root-cause analysis of a run (needs Anthropic credentials)
  python main.py tune --iterations N          pending experiments, then Bayesian-optimization trials
  python main.py cycle --iterations N         tune step + AI analysis after each run
  python main.py history | lessons | experiments | kb [QUERY]
"""

from __future__ import annotations

import argparse
import json
import sys

import anthropic
import yaml


def parse_overrides(pairs: list[str]) -> dict:
    params = {}
    for pair in pairs or []:
        key, sep, value = pair.partition("=")
        if not sep:
            raise SystemExit(f"--set expects key=value, got {pair!r}")
        params[key.strip()] = yaml.safe_load(value)
    return params


def print_step(step) -> None:
    m = step.analysis.metrics
    status = "ok" if step.run.ok else ("timed out" if step.run.timed_out else f"exit {step.run.exit_code}")
    print(f"\nRun {step.run.run_id}: {status}, {step.run.seconds:.0f} s, reward {step.reward:.3f}")
    print(f"  ATE {m.get('ate_rmse_m')}  scale drift {m.get('scale_drift')}  lost {m.get('lost_fraction')}  "
          f"frames {m.get('frames_total')}  ms/frame {m.get('t_total_ms_mean')}")
    print("  Failure modes: " + (", ".join(f["mode_id"] for f in step.analysis.findings) or "none"))
    if step.experiment:
        print(f"  Experiment {step.experiment['experiment_id']}: reward delta {step.experiment['reward_delta']}, "
              f"mode resolved {step.experiment['mode_resolved']}")
    print(f"  Report: {step.run.run_dir / 'report.md'}")


def run_agent(ctx, run_id: str, question: str | None) -> None:
    from sentinel.agent import SentinelAgent

    agent = SentinelAgent(ctx.settings, ctx.kb, ctx.history, ctx.tuner)
    print(f"Analyzing {run_id} with {ctx.settings.agent.model}...")
    try:
        report = agent.analyze(run_id, question)
    except anthropic.AuthenticationError:
        raise SystemExit("Anthropic credentials missing or invalid. Set ANTHROPIC_API_KEY, "
                         "or install the `ant` CLI and run `ant auth login`.")
    except anthropic.APIConnectionError as exc:
        raise SystemExit(f"Could not reach the Anthropic API: {exc}")
    except TypeError as exc:
        if "api_key" in str(exc) or "auth" in str(exc).lower():
            raise SystemExit("Anthropic credentials not found. Set ANTHROPIC_API_KEY, "
                             "or install the `ant` CLI and run `ant auth login`.")
        raise
    print("\n" + report)
    if agent.proposed:
        print(f"\nQueued experiments: {agent.proposed} (run `python main.py tune` to execute them)")


def main() -> None:
    parser = argparse.ArgumentParser(description="SLAM Sentinel: run analysis, root-cause diagnosis and tuning")
    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("architecture")
    p_run = sub.add_parser("run")
    p_run.add_argument("--set", action="append", default=[], metavar="KEY=VALUE")
    p_run.add_argument("--label")
    p_run.add_argument("--no-build", action="store_true")
    p_report = sub.add_parser("report")
    p_report.add_argument("run_id", nargs="?")
    p_analyze = sub.add_parser("analyze")
    p_analyze.add_argument("run_id", nargs="?")
    p_analyze.add_argument("--question")
    for name in ("tune", "cycle"):
        p = sub.add_parser(name)
        p.add_argument("--iterations", type=int, default=1)
        p.add_argument("--no-build", action="store_true")
    p_hist = sub.add_parser("history")
    p_hist.add_argument("--limit", type=int, default=15)
    sub.add_parser("lessons")
    sub.add_parser("experiments")
    p_kb = sub.add_parser("kb")
    p_kb.add_argument("query", nargs="?")
    args = parser.parse_args()

    if args.command == "architecture":
        from engineering_ai.architecture.architecture_validator import ArchitectureValidator
        from engineering_ai.architecture.project_scanner import ProjectScanner
        from sentinel.settings import load_settings

        validator = ArchitectureValidator(ProjectScanner(str(load_settings().project_root)).scan())
        validator.validate()
        validator.print_report()
        return

    from sentinel.diagnostics import analyze_run
    from sentinel.pipeline import Context, ensure_built, run_step, tune_step
    from sentinel.report import render
    from sentinel.reward import compute_reward

    ctx = Context.create()

    if args.command == "run":
        params = parse_overrides(args.set)
        if not args.no_build:
            ensure_built(ctx)
        print_step(run_step(ctx, params, label=args.label))

    elif args.command == "report":
        run_id = args.run_id or ctx.history.latest_run_id()
        if run_id is None:
            raise SystemExit("No runs recorded yet.")
        analysis = analyze_run(ctx.settings, ctx.settings.runs_dir / run_id, ctx.kb)
        reward, terms = compute_reward(analysis.metrics, ctx.settings.reward)
        record = ctx.history.run(run_id) or {}
        text = render(analysis, ctx.kb, reward, terms, record.get("params") or {})
        (ctx.settings.runs_dir / run_id / "report.md").write_text(text)
        print(text)

    elif args.command == "analyze":
        run_id = args.run_id or ctx.history.latest_run_id()
        if run_id is None:
            raise SystemExit("No runs recorded yet. Start with `python main.py run`.")
        run_agent(ctx, run_id, args.question)

    elif args.command in ("tune", "cycle"):
        if not args.no_build:
            ensure_built(ctx)
        for i in range(args.iterations):
            print(f"\n=== Iteration {i + 1}/{args.iterations} ===")
            step = tune_step(ctx)
            print_step(step)
            if args.command == "cycle":
                run_agent(ctx, step.run.run_id, None)
        best = ctx.tuner.best()
        if best:
            print(f"\nBest so far: reward {best['reward']:.3f} with {json.dumps(best['params'])}")

    elif args.command == "history":
        for run in ctx.history.runs(args.limit):
            reward = f"{run['reward']:.3f}" if run["reward"] is not None else "-"
            print(f"{run['run_id']:<32} reward {reward:>8}  modes: {', '.join(run['modes']) or '-'}")

    elif args.command == "lessons":
        for lesson in ctx.history.lessons():
            print(f"[{lesson['id']}] ({lesson['confidence']}, {lesson['mode_id']}) {lesson['root_cause']}\n"
                  f"    evidence: {lesson['evidence']}\n    fix: {lesson['fix']}\n")

    elif args.command == "experiments":
        for exp in ctx.history.experiments(limit=50):
            print(f"[{exp['id']}] {exp['status']:<8} mode {exp['mode_id']}  delta {exp['reward_delta']}  "
                  f"resolved {exp['mode_resolved']}\n    {exp['hypothesis']}\n    {exp['param_changes']}")

    elif args.command == "kb":
        modes = ctx.kb.search(args.query) if args.query else ctx.kb.modes
        for mode in modes:
            print(f"{mode.id} [{mode.severity}, {mode.phase}]: {mode.title}")
            if args.query:
                print(yaml.safe_dump(mode.to_dict(), sort_keys=False))


if __name__ == "__main__":
    sys.path.insert(0, str(__import__("pathlib").Path(__file__).resolve().parent))
    main()

# Camera calibration validation	Intrinsics/distortion are correct
# IMU calibration & bias validation	IMU data/bias handling is sane
# Timestamp / synchronization validation	Camera–IMU temporal alignment is correct
# Feature detection validation	Features are sufficient and stable
# Feature matching validation	Correspondences are reliable
# RANSAC / geometric verification	Outliers are rejected
# Triangulation validation	3D landmarks are geometrically valid
# Pose estimation validation	Estimated motion is physically/geometrically consistent
# Tracking quality validation	Tracking doesn't silently degrade
# State-estimator consistency	EKF/ESEKF covariance and innovations make sense
# Trajectory accuracy validation	SLAM trajectory is actually correct
# Map quality validation	Landmarks/map are geometrically meaningful
# Loop-closure validation	False loops don't corrupt the map
# Failure/degradation validation	System behaves sensibly under bad input
# Runtime/performance validation	Meets real-time XR constraints
