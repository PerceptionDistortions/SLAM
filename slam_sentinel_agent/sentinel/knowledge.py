"""Expert knowledge base of SLAM failure modes (knowledge/slam_failure_modes.yaml)."""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import yaml

from .expressions import compile_rule, evaluate_rule, referenced_metrics

SEVERITY_ORDER = {"critical": 0, "high": 1, "medium": 2, "low": 3}


@dataclass
class FailureMode:
    id: str
    title: str
    phase: str
    severity: str
    detect: str
    mechanism: str = ""
    root_causes: list[str] = field(default_factory=list)
    checks: list[str] = field(default_factory=list)
    fixes: list[str] = field(default_factory=list)
    related_params: list[str] = field(default_factory=list)
    code_hints: list[str] = field(default_factory=list)
    references: list[str] = field(default_factory=list)

    def to_dict(self) -> dict[str, Any]:
        return dict(self.__dict__)


class KnowledgeBase:
    def __init__(self, modes: list[FailureMode]):
        self.modes = modes
        self.by_id = {m.id: m for m in modes}

    @classmethod
    def load(cls, path: Path) -> "KnowledgeBase":
        raw = yaml.safe_load(path.read_text()) or {}
        modes = []
        for entry in raw.get("failure_modes", []):
            mode = FailureMode(**entry)
            compile_rule(mode.detect)  # fail fast on a bad rule
            if mode.severity not in SEVERITY_ORDER:
                raise ValueError(f"{mode.id}: unknown severity {mode.severity!r}")
            modes.append(mode)
        ids = [m.id for m in modes]
        duplicates = {i for i in ids if ids.count(i) > 1}
        if duplicates:
            raise ValueError(f"duplicate failure mode ids: {sorted(duplicates)}")
        return cls(modes)

    def detect(self, metrics: dict[str, Any]) -> list[tuple[FailureMode, dict[str, Any]]]:
        """Detected modes, most severe first, each with the metric values its rule used."""
        hits = []
        for mode in self.modes:
            if evaluate_rule(mode.detect, metrics):
                evidence = {name: metrics.get(name) for name in referenced_metrics(mode.detect)}
                hits.append((mode, evidence))
        hits.sort(key=lambda hit: SEVERITY_ORDER[hit[0].severity])
        return hits

    def search(self, query: str) -> list[FailureMode]:
        q = query.lower()
        if q.upper() in self.by_id:
            return [self.by_id[q.upper()]]
        return [m for m in self.modes
                if q in " ".join([m.id, m.title, m.phase, m.mechanism, *m.root_causes, *m.code_hints]).lower()]

    def index(self) -> str:
        """One line per mode, for the agent's system prompt."""
        return "\n".join(f"- {m.id} [{m.severity}, {m.phase}]: {m.title}" for m in self.modes)
