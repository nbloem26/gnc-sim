"""Replay workload performance-budget consistency (issue #150)."""

from __future__ import annotations

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def test_entity_lifecycle_replay_has_measured_output_and_runtime_budgets() -> None:
    budget = json.loads((ROOT / "configs" / "perf_budget.json").read_text())
    replay = budget["replay_workloads"]
    workload = replay["entity_lifecycle"]

    assert workload["max_output_bytes"] >= 31_979
    assert 0 < workload["max_ns_per_step"] <= 500.0
    assert budget["budgets_ns_per_step"]["entity_lifecycle"] == workload["max_ns_per_step"]

    fixture = ROOT / "configs" / "entity_lifecycle.json"
    assert fixture.exists()


def test_entity_replay_is_exposed_with_explicit_limitations() -> None:
    fixture = json.loads((ROOT / "configs" / "entity_lifecycle.json").read_text())
    web_fixture = json.loads(
        (ROOT / "web" / "public" / "scenarios" / "entity_lifecycle.json").read_text()
    )
    assert web_fixture == fixture

    index = json.loads((ROOT / "web" / "public" / "scenarios" / "index.json").read_text())
    preset = next(item for item in index["presets"] if item["id"] == "entity_lifecycle")
    assert {entity["model"] for entity in fixture["entities"]} >= {
        "fixed_wing_3dof",
        "kinematic_bicycle",
        "surface_vessel_kinematic",
    }
    assert "Kinematic" in preset["description"]
    assert "no aero" in preset["description"]
