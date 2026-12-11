"""Contract fixtures for web multi-run replay (issue #159)."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
FIXTURE_DIR = ROOT / "web" / "public" / "fixtures"


def _fixture(name: str) -> dict:
    return json.loads((FIXTURE_DIR / name).read_text())


def _sample(values: list[float], times_s: list[float], time_s: float) -> float | None:
    if time_s < times_s[0] or time_s > times_s[-1]:
        return None
    upper = next((index for index, sample_s in enumerate(times_s) if sample_s >= time_s), 0)
    if times_s[upper] == time_s:
        return values[upper]
    lower = upper - 1
    fraction = (time_s - times_s[lower]) / (times_s[upper] - times_s[lower])
    return values[lower] + (values[upper] - values[lower]) * fraction


def test_multirun_fixtures_are_valid_and_have_distinct_sample_grids() -> None:
    coarse = _fixture("multirun_coarse.json")
    fine = _fixture("multirun_fine.json")
    assert coarse["series"]["t"] != fine["series"]["t"]
    for result in (coarse, fine):
        assert result["schema_version"] == 1
        times_s = result["series"]["t"]
        assert times_s == sorted(set(times_s))
        for channel in ("veh_x", "veh_y", "veh_z", "tgt_x", "tgt_y", "tgt_z"):
            assert len(result["series"][channel]) == len(times_s)


@pytest.mark.parametrize(
    "time_s,coarse_x,fine_x", [(0.0, 0.0, 20.0), (0.75, 75.0, 95.0), (2.0, 200.0, 220.0)]
)
def test_multirun_fixtures_share_one_interpolated_clock(
    time_s: float, coarse_x: float, fine_x: float
) -> None:
    coarse = _fixture("multirun_coarse.json")["series"]
    fine = _fixture("multirun_fine.json")["series"]
    assert _sample(coarse["veh_x"], coarse["t"], time_s) == pytest.approx(coarse_x)
    assert _sample(fine["veh_x"], fine["t"], time_s) == pytest.approx(fine_x)
    assert _sample(fine["veh_x"], fine["t"], 2.1) is None
