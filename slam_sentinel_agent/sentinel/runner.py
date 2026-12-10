"""Build the SLAM app and execute one run with a parameter override set."""

from __future__ import annotations

import copy
import json
import signal
import subprocess
import time
from dataclasses import asdict, dataclass
from datetime import datetime
from pathlib import Path
from typing import Any

import yaml

from .settings import Settings


@dataclass
class BuildResult:
    ok: bool
    seconds: float
    log_tail: str


@dataclass
class RunResult:
    run_id: str
    run_dir: Path
    ok: bool
    exit_code: int | None
    timed_out: bool
    stalled: bool
    seconds: float
    params: dict[str, Any]
    git_commit: str
    git_dirty: bool

    def to_dict(self) -> dict[str, Any]:
        data = asdict(self)
        data["run_dir"] = str(self.run_dir)
        return data


def build(settings: Settings) -> BuildResult:
    start = time.monotonic()
    proc = subprocess.run(
        # ONE JOB, LOW PRIORITY: 3.7 GiB SERVER FROZE ON PARALLEL BUILDS ("-j" ALONE = UNLIMITED JOBS)
        ["nice", "-n", "10", "cmake", "--build", str(settings.build_dir), "-j1"],
        cwd=settings.project_root,
        capture_output=True,
        text=True,
    )
    log = (proc.stdout + proc.stderr).splitlines()
    return BuildResult(proc.returncode == 0, time.monotonic() - start, "\n".join(log[-40:]))


def git_state(root: Path) -> tuple[str, bool]:
    try:
        commit = subprocess.run(
            ["git", "rev-parse", "--short", "HEAD"], cwd=root, capture_output=True, text=True, check=True
        ).stdout.strip()
        dirty = bool(
            subprocess.run(
                ["git", "status", "--porcelain", "--untracked-files=no"],
                cwd=root, capture_output=True, text=True, check=True,
            ).stdout.strip()
        )
        return commit, dirty
    except (subprocess.CalledProcessError, FileNotFoundError):
        return "unknown", True


def set_dotted(config: dict[str, Any], dotted_key: str, value: Any) -> None:
    node = config
    parts = dotted_key.split(".")
    for part in parts[:-1]:
        if part not in node or not isinstance(node[part], dict):
            raise KeyError(f"Config section not found: {dotted_key}")
        node = node[part]
    if parts[-1] not in node:
        raise KeyError(f"Config key not found: {dotted_key}")
    node[parts[-1]] = value


def get_dotted(config: dict[str, Any], dotted_key: str) -> Any:
    node: Any = config
    for part in dotted_key.split("."):
        node = node[part]
    return node


def write_run_config(settings: Settings, params: dict[str, Any], destination: Path) -> dict[str, Any]:
    base = yaml.safe_load(settings.base_config.read_text())
    config = copy.deepcopy(base)
    for key, value in params.items():
        set_dotted(config, key, value)
    # Unattended runs: never wait for key presses.
    config["slam_system"]["controlled_playback"] = False
    destination.write_text(yaml.safe_dump(config, sort_keys=False))
    return config


def new_run_id(label: str | None = None) -> str:
    stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
    return f"{stamp}-{label}" if label else stamp


def execute(settings: Settings, params: dict[str, Any], label: str | None = None) -> RunResult:
    run_id = new_run_id(label)
    run_dir = settings.runs_dir / run_id
    run_dir.mkdir(parents=True, exist_ok=False)

    config_path = run_dir / "config.yaml"
    write_run_config(settings, params, config_path)
    commit, dirty = git_state(settings.project_root)
    (run_dir / "params.json").write_text(json.dumps(params, indent=2, sort_keys=True))

    exit_code, timed_out, stalled, seconds = _run_with_watchdog(
        [str(settings.slam_binary), str(config_path), str(run_dir)],
        cwd=settings.project_root,
        log_path=run_dir / "stdout.log",
        progress_path=run_dir / "frames.jsonl",
        timeout=settings.run_timeout_seconds,
        stall_seconds=settings.stall_seconds,
    )

    result = RunResult(
        run_id=run_id,
        run_dir=run_dir,
        # A stall after frames were processed still yields evaluable data.
        ok=(exit_code == 0 and not timed_out) or stalled,
        exit_code=exit_code,
        timed_out=timed_out,
        stalled=stalled,
        seconds=seconds,
        params=params,
        git_commit=commit,
        git_dirty=dirty,
    )
    (run_dir / "run.json").write_text(json.dumps(result.to_dict(), indent=2))
    return result


def _stop(proc: subprocess.Popen) -> None:
    proc.send_signal(signal.SIGTERM)
    try:
        proc.wait(timeout=10)
    except subprocess.TimeoutExpired:
        proc.kill()
        proc.wait()


def _run_with_watchdog(cmd: list[str], cwd: Path, log_path: Path, progress_path: Path,
                       timeout: float, stall_seconds: float, startup_grace: float = 120.0,
                       poll: float = 2.0) -> tuple[int | None, bool, bool, float]:
    """Run cmd; stop it when its telemetry stops growing (stall) or the total timeout passes.

    Returns (exit_code, timed_out, stalled, seconds).
    """
    start = time.monotonic()
    last_size, last_growth = -1, start
    # The app resolves dataset paths relative to the project root, so run from there.
    with log_path.open("w") as log:
        proc = subprocess.Popen(cmd, cwd=cwd, stdout=log, stderr=subprocess.STDOUT)
        while True:
            try:
                code = proc.wait(timeout=poll)
                return code, False, False, time.monotonic() - start
            except subprocess.TimeoutExpired:
                pass
            now = time.monotonic()
            size = progress_path.stat().st_size if progress_path.exists() else 0
            if size != last_size:
                last_size, last_growth = size, now
            if now - start > timeout:
                _stop(proc)
                return None, True, False, now - start
            limit = stall_seconds if size > 0 else startup_grace
            if now - last_growth > limit:
                _stop(proc)
                # No frames at all within the grace period counts as a failed run, not a stall.
                return (None, size == 0, size > 0, now - start)
