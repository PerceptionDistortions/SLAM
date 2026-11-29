"""Persistent memory across runs: runs, detected failure modes, experiments and lessons (SQLite)."""

from __future__ import annotations

import json
import sqlite3
from datetime import datetime
from pathlib import Path
from typing import Any

SCHEMA = """
CREATE TABLE IF NOT EXISTS runs (
    run_id TEXT PRIMARY KEY,
    created_at TEXT NOT NULL,
    label TEXT,
    git_commit TEXT,
    git_dirty INTEGER,
    params TEXT NOT NULL,
    ok INTEGER NOT NULL,
    reward REAL,
    reward_terms TEXT,
    metrics TEXT,
    trial_number INTEGER
);
CREATE TABLE IF NOT EXISTS findings (
    run_id TEXT NOT NULL REFERENCES runs(run_id),
    mode_id TEXT NOT NULL,
    severity TEXT,
    evidence TEXT,
    PRIMARY KEY (run_id, mode_id)
);
-- A hypothesis: "changing these params on top of base_run fixes mode_id".
CREATE TABLE IF NOT EXISTS experiments (
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    created_at TEXT NOT NULL,
    base_run_id TEXT NOT NULL,
    mode_id TEXT,
    hypothesis TEXT NOT NULL,
    param_changes TEXT NOT NULL,
    status TEXT NOT NULL DEFAULT 'pending',      -- pending | done
    result_run_id TEXT,
    reward_delta REAL,
    mode_resolved INTEGER,
    source TEXT NOT NULL DEFAULT 'agent'
);
-- Confirmed knowledge about this codebase, written by the agent with evidence.
CREATE TABLE IF NOT EXISTS lessons (
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    created_at TEXT NOT NULL,
    mode_id TEXT,
    root_cause TEXT NOT NULL,
    evidence TEXT NOT NULL,
    fix TEXT,
    confidence TEXT NOT NULL,
    run_ids TEXT,
    git_commit TEXT
);
"""


def _now() -> str:
    return datetime.now().isoformat(timespec="seconds")


class History:
    def __init__(self, path: Path):
        self.conn = sqlite3.connect(path)
        self.conn.row_factory = sqlite3.Row
        self.conn.executescript(SCHEMA)

    # ------------------------------------------------------------------ runs
    def record_run(self, run: dict[str, Any], reward: float, reward_terms: dict[str, float],
                   metrics: dict[str, Any], findings: list[dict[str, Any]], trial_number: int | None = None,
                   label: str | None = None) -> None:
        with self.conn:
            self.conn.execute(
                "INSERT OR REPLACE INTO runs VALUES (?,?,?,?,?,?,?,?,?,?,?)",
                (run["run_id"], _now(), label, run.get("git_commit"), int(run.get("git_dirty", True)),
                 json.dumps(run.get("params", {}), sort_keys=True), int(run.get("ok", False)), reward,
                 json.dumps(reward_terms), json.dumps(metrics, default=str), trial_number),
            )
            self.conn.execute("DELETE FROM findings WHERE run_id = ?", (run["run_id"],))
            self.conn.executemany(
                "INSERT INTO findings VALUES (?,?,?,?)",
                [(run["run_id"], f["mode_id"], f["severity"], json.dumps(f["evidence"], default=str)) for f in findings],
            )

    def runs(self, limit: int = 20) -> list[dict[str, Any]]:
        rows = self.conn.execute(
            "SELECT run_id, created_at, label, git_commit, git_dirty, params, ok, reward FROM runs "
            "ORDER BY created_at DESC LIMIT ?", (limit,)).fetchall()
        result = []
        for row in rows:
            item = dict(row)
            item["params"] = json.loads(item["params"])
            item["modes"] = [r["mode_id"] for r in self.conn.execute(
                "SELECT mode_id FROM findings WHERE run_id = ?", (row["run_id"],))]
            result.append(item)
        return result

    def run(self, run_id: str) -> dict[str, Any] | None:
        row = self.conn.execute("SELECT * FROM runs WHERE run_id = ?", (run_id,)).fetchone()
        if row is None:
            return None
        item = dict(row)
        for key in ("params", "reward_terms", "metrics"):
            item[key] = json.loads(item[key]) if item[key] else None
        item["findings"] = [
            {"mode_id": r["mode_id"], "severity": r["severity"], "evidence": json.loads(r["evidence"])}
            for r in self.conn.execute("SELECT * FROM findings WHERE run_id = ?", (run_id,))
        ]
        return item

    def latest_run_id(self) -> str | None:
        row = self.conn.execute("SELECT run_id FROM runs ORDER BY created_at DESC LIMIT 1").fetchone()
        return row["run_id"] if row else None

    def best_run(self) -> dict[str, Any] | None:
        row = self.conn.execute("SELECT run_id FROM runs WHERE reward IS NOT NULL ORDER BY reward DESC LIMIT 1").fetchone()
        return self.run(row["run_id"]) if row else None

    # ------------------------------------------------------------------ experiments
    def add_experiment(self, base_run_id: str, hypothesis: str, param_changes: dict[str, Any],
                       mode_id: str | None, source: str = "agent") -> int:
        with self.conn:
            cur = self.conn.execute(
                "INSERT INTO experiments (created_at, base_run_id, mode_id, hypothesis, param_changes, source) "
                "VALUES (?,?,?,?,?,?)",
                (_now(), base_run_id, mode_id, hypothesis, json.dumps(param_changes, sort_keys=True), source),
            )
        return int(cur.lastrowid)

    def pending_experiments(self) -> list[dict[str, Any]]:
        rows = self.conn.execute("SELECT * FROM experiments WHERE status = 'pending' ORDER BY id").fetchall()
        return [{**dict(r), "param_changes": json.loads(r["param_changes"])} for r in rows]

    def complete_experiment(self, experiment_id: int, result_run_id: str) -> dict[str, Any]:
        exp = self.conn.execute("SELECT * FROM experiments WHERE id = ?", (experiment_id,)).fetchone()
        base = self.run(exp["base_run_id"])
        result = self.run(result_run_id)
        delta = None
        if base and result and base["reward"] is not None and result["reward"] is not None:
            delta = result["reward"] - base["reward"]
        resolved = None
        if exp["mode_id"] and result:
            resolved = int(exp["mode_id"] not in {f["mode_id"] for f in result["findings"]})
        with self.conn:
            self.conn.execute(
                "UPDATE experiments SET status='done', result_run_id=?, reward_delta=?, mode_resolved=? WHERE id=?",
                (result_run_id, delta, resolved, experiment_id),
            )
        return {"experiment_id": experiment_id, "reward_delta": delta, "mode_resolved": resolved}

    def experiments(self, mode_id: str | None = None, limit: int = 30) -> list[dict[str, Any]]:
        query = "SELECT * FROM experiments"
        args: tuple[Any, ...] = ()
        if mode_id:
            query += " WHERE mode_id = ?"
            args = (mode_id,)
        rows = self.conn.execute(query + " ORDER BY id DESC LIMIT ?", (*args, limit)).fetchall()
        return [{**dict(r), "param_changes": json.loads(r["param_changes"])} for r in rows]

    def fix_statistics(self, mode_id: str) -> dict[str, Any]:
        """What has empirically worked against this failure mode in this codebase."""
        rows = self.experiments(mode_id, limit=200)
        done = [r for r in rows if r["status"] == "done"]
        improved = [r for r in done if (r["reward_delta"] or 0) > 0]
        resolved = [r for r in done if r["mode_resolved"]]
        return {
            "mode_id": mode_id,
            "experiments_done": len(done),
            "improved_reward": len(improved),
            "resolved_mode": len(resolved),
            "best": sorted(done, key=lambda r: r["reward_delta"] or float("-inf"), reverse=True)[:3],
            "times_detected": self.conn.execute(
                "SELECT COUNT(*) FROM findings WHERE mode_id = ?", (mode_id,)).fetchone()[0],
        }

    # ------------------------------------------------------------------ lessons
    def add_lesson(self, root_cause: str, evidence: str, confidence: str, mode_id: str | None = None,
                   fix: str | None = None, run_ids: list[str] | None = None, git_commit: str | None = None) -> int:
        with self.conn:
            cur = self.conn.execute(
                "INSERT INTO lessons (created_at, mode_id, root_cause, evidence, fix, confidence, run_ids, git_commit) "
                "VALUES (?,?,?,?,?,?,?,?)",
                (_now(), mode_id, root_cause, evidence, fix, confidence, json.dumps(run_ids or []), git_commit),
            )
        return int(cur.lastrowid)

    def lessons(self, limit: int = 30) -> list[dict[str, Any]]:
        rows = self.conn.execute("SELECT * FROM lessons ORDER BY id DESC LIMIT ?", (limit,)).fetchall()
        return [{**dict(r), "run_ids": json.loads(r["run_ids"] or "[]")} for r in rows]
