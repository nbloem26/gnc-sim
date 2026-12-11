"""Performance trend artifact analysis (issue #160)."""

from __future__ import annotations

import argparse
import copy
import hashlib
import json
import os
import platform
import statistics
import sys
from pathlib import Path
from typing import Any

METADATA_FIELDS = (
    "benchmark_version",
    "runner_class",
    "build_type",
    "compiler",
    "compiler_metadata_authoritative",
    "config_sha256",
    "mode",
    "workers",
    "cases",
    "steps_per_run",
    "work_unit",
    "platform",
    "machine",
    "cpu_model",
    "logical_cpu_count",
    "runner_name",
    "node_version",
    "v8_version",
)


def config_digest(path: Path) -> str:
    """Return a stable identity for the workload's input configuration."""
    return hashlib.sha256(path.read_bytes()).hexdigest()


def measurement_id(record: dict[str, Any]) -> str:
    """Build the identity under which historical timings are comparable."""
    metadata = record["metadata"]
    values = [str(metadata.get(field, "")) for field in METADATA_FIELDS]
    return "|".join([record["id"], *values])


def summarize(samples_ns: list[float], work: float) -> dict[str, float]:
    """Quantify repeated-run location and variance, normalized to one work unit."""
    if not samples_ns or work <= 0:
        raise ValueError("summary requires positive samples and work")
    normalized = [value / work for value in samples_ns]
    mean = statistics.fmean(normalized)
    stdev = statistics.stdev(normalized) if len(normalized) > 1 else 0.0
    return {
        "sample_count": float(len(normalized)),
        "mean_ns_per_work": mean,
        "median_ns_per_work": statistics.median(normalized),
        "min_ns_per_work": min(normalized),
        "max_ns_per_work": max(normalized),
        "stdev_ns_per_work": stdev,
        "cv_percent": (100.0 * stdev / mean) if mean else 0.0,
    }


def artifact_metadata() -> dict[str, str]:
    """Record host facts that define whether two runs may be compared."""
    cpu_model = platform.processor()
    cpuinfo = Path("/proc/cpuinfo")
    if cpuinfo.exists():
        for line in cpuinfo.read_text(errors="replace").splitlines():
            if line.lower().startswith("model name"):
                cpu_model = line.split(":", 1)[1].strip()
                break
    return {
        "platform": platform.platform(),
        "machine": platform.machine(),
        "cpu_model": cpu_model or "unknown",
        "logical_cpu_count": str(os.cpu_count() or 0),
        "runner_name": os.environ.get("RUNNER_NAME", "local"),
        "processor": platform.processor(),
        "python": platform.python_version(),
    }


def _runtime_metadata_is_comparable(record: dict[str, Any]) -> bool:
    """Reject WASM fallback identities that do not identify the actual build/runtime."""
    metadata = record["metadata"]
    if metadata["runner_class"] != "wasm-node-web-entry":
        return True
    return bool(
        metadata.get("compiler_metadata_authoritative")
        and metadata.get("node_version")
        and metadata.get("v8_version")
    )


def compare(
    current: dict[str, Any], baseline: dict[str, Any], threshold_percent: float
) -> dict[str, Any]:
    """Compare only metadata-identical measurements and return warnings, never a hard timing gate."""
    previous = {measurement_id(record): record for record in baseline["workloads"]}
    comparisons: list[dict[str, Any]] = []
    warnings: list[str] = []
    for record in current["workloads"]:
        key = measurement_id(record)
        old = previous.get(key)
        if not _runtime_metadata_is_comparable(record):
            warnings.append(
                f"NO COMPARISON: {record['id']} lacks authoritative compiler or runtime metadata"
            )
            continue
        if old is None or not _runtime_metadata_is_comparable(old):
            warnings.append(f"NO COMPARISON: {record['id']} has no metadata-matching baseline")
            continue
        old_median = float(old["summary"]["median_ns_per_work"])
        new_median = float(record["summary"]["median_ns_per_work"])
        change_percent = 100.0 * (new_median - old_median) / old_median
        comparison = {
            "id": record["id"],
            "baseline_ns_per_work": old_median,
            "current_ns_per_work": new_median,
            "change_percent": change_percent,
            "work_unit": record["metadata"]["work_unit"],
            "current_cv_percent": float(record["summary"]["cv_percent"]),
            "warning": change_percent > threshold_percent,
        }
        comparisons.append(comparison)
        if comparison["warning"]:
            warnings.append(
                f"SLOWDOWN: {record['id']} +{change_percent:.1f}% "
                f"(warning threshold {threshold_percent:.1f}%)"
            )
    return {
        "benchmark_version": current["benchmark_version"],
        "warning_threshold_percent": threshold_percent,
        "comparisons": comparisons,
        "warnings": warnings,
        "timing_gate": False,
    }


def synthetic_slowdown(artifact: dict[str, Any], factor: float) -> dict[str, Any]:
    """Create a controlled slower copy used to self-test trend detection."""
    slowed = copy.deepcopy(artifact)
    for workload in slowed["workloads"]:
        for key in workload["summary"]:
            if key not in {"sample_count", "cv_percent"}:
                workload["summary"][key] *= factor
        workload["samples_ns_per_work"] = [
            value * factor for value in workload["samples_ns_per_work"]
        ]
    return slowed


def markdown_report(report: dict[str, Any]) -> str:
    """Render an artifact-friendly markdown summary."""
    lines = [
        "# Performance trend report",
        "",
        "Timing comparisons are informational; correctness/parity gates are independent.",
        "",
        "| Workload | Baseline ns/work | Current ns/work | Change | Current CV | Status |",
        "|---|---:|---:|---:|---:|---|",
    ]
    for item in report["comparisons"]:
        status = "WARNING" if item["warning"] else "ok"
        lines.append(
            f"| `{item['id']}` | {item['baseline_ns_per_work']:.2f} | "
            f"{item['current_ns_per_work']:.2f} | {item['change_percent']:+.1f}% | "
            f"{item['current_cv_percent']:.1f}% | {status} |"
        )
    if report["warnings"]:
        lines.extend(["", "## Warnings", ""])
        lines.extend(f"- {warning}" for warning in report["warnings"])
    return "\n".join(lines) + "\n"


def _main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("current", type=Path)
    parser.add_argument("baseline", type=Path)
    parser.add_argument("--report", type=Path)
    parser.add_argument("--synthetic-slowdown", type=float)
    parser.add_argument("--assert-detected", action="store_true")
    args = parser.parse_args()
    current = json.loads(args.current.read_text())
    baseline = json.loads(args.baseline.read_text())
    threshold = float(current.get("warning_percent", 20.0))
    if args.synthetic_slowdown is not None:
        if args.synthetic_slowdown <= 1.0:
            parser.error("--synthetic-slowdown must be greater than 1")
        current = synthetic_slowdown(current, args.synthetic_slowdown)
    report = compare(current, baseline, threshold)
    rendered = markdown_report(report)
    if args.report:
        args.report.parent.mkdir(parents=True, exist_ok=True)
        args.report.write_text(rendered)
    else:
        print(rendered, end="")
    if args.assert_detected:
        if not any(item["warning"] for item in report["comparisons"]):
            print("Synthetic slowdown was not detected", file=sys.stderr)
            return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(_main())
