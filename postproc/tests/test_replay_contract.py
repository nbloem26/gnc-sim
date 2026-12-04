"""Replay contract checks for the issue #148 web fixture shape."""

from __future__ import annotations

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def test_mixed_replay_fixture_has_aligned_clock() -> None:
    fixture = json.loads(
        (ROOT / "docs" / "examples" / "multi_entity_mixed_result.json").read_text()
    )
    assert fixture["schema_version"] == 2
    assert fixture["timestamps_s"] == [0.0, 0.005]
    assert len(fixture["entities"]) == 2
    for entity in fixture["entities"]:
        assert len(entity["channels"]["position_m"]) == len(fixture["timestamps_s"])
        assert len(entity["channels"]["velocity_mps"]) == len(fixture["timestamps_s"])
