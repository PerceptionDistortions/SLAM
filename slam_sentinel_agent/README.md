# SLAM Sentinel

Finds why a SLAM run is inaccurate or slow, and gets better at it with every run.

```
build -> run -> telemetry + trajectory -> deterministic diagnostics -> reward -> history
                                               |                                  |
                                     expert knowledge base               Bayesian optimizer
                                               |                                  |
                                AI root-cause agent (Claude) --- proposes experiments / records lessons
```

## What each part does

| Part | File | Role |
|---|---|---|
| Telemetry (C++) | `include/Telemetry/Telemetry.h` | Per-frame JSON lines (counts, phase timings, mode, status, failure reason) and TUM trajectories for frontend and estimator. Enabled only when `slam_app` gets an output directory. |
| Runner | `sentinel/runner.py` | Builds, writes a run config with parameter overrides, runs `slam_app <config> <run_dir>`. |
| Evaluation | `sentinel/evaluation.py` | ATE / RPE after Sim(3) (Umeyama) alignment, per-segment scale drift. Ground truth converted from body to camera frame with cam0 `T_BS`. |
| Telemetry analysis | `sentinel/telemetry.py` | Failure streaks, mode switches, phase timing and shares, inlier ratios, cost growth vs. track count, step-length pattern in essential mode. |
| Knowledge base | `knowledge/slam_failure_modes.yaml` | Expert failure modes: detection rule, mechanism, root causes, checks, fixes, related parameters, code hints, references. |
| Diagnostics | `sentinel/diagnostics.py` | Runs every detection rule against the run's metrics; findings come with the metric values that triggered them. |
| Reward | `sentinel/reward.py` | `-(ATE) - lost/coverage - scale drift - runtime overrun`; crashes get a fixed penalty. Weights in `sentinel_config.yaml`. |
| History | `sentinel/history.py` | SQLite: runs, findings, experiments (hypothesis -> measured reward change, mode resolved?), lessons. |
| Optimizer | `sentinel/tuner.py` | Optuna TPE over `tuning_space.yaml`, persisted; every run (trial, experiment or manual) updates it. |
| Agent | `sentinel/agent.py` | Claude Opus 5.5 with tools over runs, frames, knowledge base, fix statistics, lessons and source code. Writes a root-cause report; may queue experiments and record lessons. Cannot edit code or start runs. |

## How it learns

There is no neural policy: one run takes minutes, far too few episodes for reinforcement learning to
converge. Learning happens in three places, all persisted in `state/`:

1. **Parameters:** the Bayesian optimizer models reward as a function of the tuning space and proposes
   better points after each run.
2. **Fix effectiveness:** every agent experiment is a hypothesis tied to a failure mode. When it runs, its
   reward change and whether the mode disappeared are recorded, so `get_fix_statistics` tells the agent
   what has actually worked in this codebase.
3. **Lessons:** root causes the agent confirmed in telemetry *and* code are stored and read at the start of
   every analysis.

## Setup

```bash
cd slam_sentinel_agent
python3 -m venv --without-pip .venv            # python3-venv/ensurepip is not installed on this machine
pip --python .venv/bin/python install -r requirements.txt
```

The agent needs Anthropic credentials: set `ANTHROPIC_API_KEY`, or install the `ant` CLI and run
`ant auth login`. Everything except `analyze` and `cycle` works without them.

## Usage

```bash
.venv/bin/python main.py run                                  # baseline run + deterministic report
.venv/bin/python main.py run --set pnp.pnp_reprojection_threshold=4.0 --label thr4
.venv/bin/python main.py report                               # latest run's report
.venv/bin/python main.py analyze                              # AI root-cause analysis of the latest run
.venv/bin/python main.py tune --iterations 10                 # queued experiments first, then optimizer trials
.venv/bin/python main.py cycle --iterations 3                 # tune step + AI analysis after each run
.venv/bin/python main.py history | lessons | experiments | kb [QUERY]
.venv/bin/python main.py architecture                         # original architecture contract check
.venv/bin/python -m unittest discover tests
```

Each run directory (`runs/<run_id>/`) holds `config.yaml`, `params.json`, `stdout.log`, `frames.jsonl`,
both trajectories, `analysis.json`, `report.md` and, after `analyze`, `agent_report.md`.

## Extending

- **New failure mode:** add an entry to the knowledge base. Rules can use any metric in `analysis.json`.
- **New metric:** add the field to the C++ `FrameRecord` (`frameRecord.set("name", value)`), summarize it in
  `telemetry.py`, then use it in rules.
- **New tunable parameter:** it must be read from YAML by `NewConfigLoader`; then add it to `tuning_space.yaml`.
  Hardcoded constants (e.g. the 20-landmark PnP switch) have to move to config first.
- **Cost:** `analyze` makes one agent session per call (Opus 5.5, effort `high`, up to 40 tool turns).
  `cycle` does this after every run; use `tune` for unattended runs and `analyze` selectively.
