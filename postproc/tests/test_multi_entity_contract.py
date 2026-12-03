"""Regression guards for the issue #128 multi-entity contract proposal."""

from __future__ import annotations

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
EXAMPLES = ROOT / "docs" / "examples"


def test_mixed_entity_fixture_shapes():
    config = json.loads((EXAMPLES / "multi_entity_mixed.json").read_text())
    result = json.loads((EXAMPLES / "multi_entity_mixed_result.json").read_text())

    assert config["schema_version"] == 2
    assert config["scenario_id"] == result["scenario_id"]
    assert config["dt_s"] == result["dt_s"]

    config_ids = [entity["entity_id"] for entity in config["entities"]]
    result_ids = [entity["entity_id"] for entity in result["entities"]]
    assert config_ids == result_ids == ["aircraft-1", "ground-1"]
    assert len(set(config_ids)) == len(config_ids)

    assert {entity["kind"] for entity in config["entities"]} == {
        "aircraft",
        "ground_vehicle",
    }


def test_mixed_entity_result_alignment_and_units():
    config = json.loads((EXAMPLES / "multi_entity_mixed.json").read_text())
    result = json.loads((EXAMPLES / "multi_entity_mixed_result.json").read_text())

    assert len(result["timestamps_s"]) == 2
    assert result["timestamps_s"][0] == config["start_time_s"]
    assert result["timestamps_s"] == [0.0, 0.005]

    for entity in result["entities"]:
        assert entity["terminal"] is None
        assert len(entity["channels"]["position_m"]) == len(result["timestamps_s"])
        assert len(entity["channels"]["velocity_mps"]) == len(result["timestamps_s"])
