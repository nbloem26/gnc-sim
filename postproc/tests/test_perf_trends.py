"""Unit tests for non-gating performance trend reporting (issue #160)."""

from __future__ import annotations

import json
import math
from pathlib import Path

from postproc.gncpost.perf import compare, summarize, synthetic_slowdown

ROOT = Path(__file__).resolve().parents[2]


def _artifact() -> dict:
    metadata = {
        "benchmark_version": "2",
        "runner_class": "native-core",
        "build_type": "Release",
        "compiler": "gcc-test",
        "compiler_metadata_authoritative": True,
        "config_sha256": "abc",
        "mode": "single",
        "workers": 1,
        "cases": 1,
        "steps_per_run": 100,
        "work_unit": "step",
        "platform": "Linux-test",
        "machine": "x86_64",
        "node_version": "",
        "v8_version": "",
    }
    return {
        "benchmark_version": "2",
        "warning_percent": 20.0,
        "workloads": [
            {
                "id": "native_single",
                "metadata": metadata,
                "samples_ns_per_work": [10.0, 11.0, 9.0],
                "summary": summarize([1000.0, 1100.0, 900.0], 100.0),
            }
        ],
    }


def test_summarize_reports_normalized_repeated_run_variance() -> None:
    result = summarize([100.0, 110.0, 90.0], 10.0)
    assert result["sample_count"] == 3
    assert result["mean_ns_per_work"] == 10.0
    assert result["median_ns_per_work"] == 10.0
    assert math.isclose(result["cv_percent"], 10.0)


def test_synthetic_slowdown_is_detected_without_a_timing_failure() -> None:
    baseline = _artifact()
    current = synthetic_slowdown(baseline, 1.5)
    report = compare(current, baseline, 20.0)
    assert report["timing_gate"] is False
    assert report["comparisons"][0]["warning"] is True
    assert "SLOWDOWN" in report["warnings"][0]


def test_different_toolchain_metadata_is_not_compared() -> None:
    baseline = _artifact()
    current = _artifact()
    current["workloads"][0]["metadata"]["compiler"] = "clang-test"
    report = compare(current, baseline, 20.0)
    assert report["comparisons"] == []
    assert "NO COMPARISON" in report["warnings"][0]


def test_different_node_or_v8_runtime_metadata_is_not_compared() -> None:
    baseline = _artifact()
    baseline["workloads"][0]["metadata"].update(
        {"runner_class": "wasm-node-web-entry", "node_version": "20.1", "v8_version": "11.3"}
    )
    for field, value in (("node_version", "22.1"), ("v8_version", "12.4")):
        current = _artifact()
        current["workloads"][0]["metadata"].update(baseline["workloads"][0]["metadata"])
        current["workloads"][0]["metadata"][field] = value
        report = compare(current, baseline, 20.0)
        assert report["comparisons"] == []
        assert "NO COMPARISON" in report["warnings"][0]


def test_wasm_fallback_toolchain_metadata_is_never_compared() -> None:
    baseline = _artifact()
    baseline["workloads"][0]["metadata"].update(
        {
            "runner_class": "wasm-node-web-entry",
            "compiler": "Emscripten (artifact metadata unavailable)",
            "compiler_metadata_authoritative": False,
            "node_version": "20.1",
            "v8_version": "11.3",
        }
    )
    current = _artifact()
    current["workloads"][0]["metadata"].update(baseline["workloads"][0]["metadata"])
    report = compare(current, baseline, 20.0)
    assert report["comparisons"] == []
    assert "lacks authoritative compiler or runtime metadata" in report["warnings"][0]


def test_manifest_covers_required_workload_classes() -> None:
    manifest = json.loads((ROOT / "configs" / "perf_benchmarks.json").read_text())
    workloads = {item["id"]: item for item in manifest["workloads"]}
    assert workloads["native_single_3dof"]["mode"] == "single"
    assert workloads["native_hifi_6dof"]["config"].endswith("homing_6dof_hifi.json")
    assert workloads["native_monte_carlo"]["mode"] == "monte-carlo"
    assert workloads["wasm_web_single_3dof"]["runner"] == "wasm"
    assert all(int(item["repeats"]) >= 3 for item in workloads.values())
