#!/usr/bin/env python3
"""Run repeated native and WASM workloads and emit a portable trend artifact."""

from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from postproc.gncpost.perf import artifact_metadata, config_digest, summarize  # noqa: E402


def run_json(command: list[str]) -> dict[str, Any]:
    completed = subprocess.run(
        command,
        cwd=ROOT,
        check=True,
        capture_output=True,
        text=True,
        env={**os.environ, "LC_ALL": "C"},
    )
    lines = [line for line in completed.stdout.splitlines() if line.strip()]
    if not lines:
        raise RuntimeError(f"benchmark emitted no JSON: {' '.join(command)}")
    return json.loads(lines[-1])


def command_for(workload: dict[str, Any], native_bench: Path) -> list[str]:
    common = [
        "--config",
        str(workload["config"]),
        "--label",
        str(workload["label"]),
        "--iters",
        str(workload["iters"]),
        "--warmup",
        str(workload["warmup"]),
    ]
    if workload["runner"] == "wasm":
        return ["node", "scripts/wasm-perf-benchmark.mjs", *common]
    return [
        str(native_bench),
        *common,
        "--mode",
        str(workload["mode"]),
        "--workers",
        str(workload.get("workers", 1)),
        "--cases",
        str(workload.get("cases", 0)),
        "--json",
    ]


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", type=Path, default=Path("configs/perf_benchmarks.json"))
    parser.add_argument("--bench", type=Path, default=Path("build-perf/apps/bench/gncsim-bench"))
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--skip-wasm", action="store_true")
    args = parser.parse_args()

    manifest = json.loads((ROOT / args.manifest).read_text())
    host = artifact_metadata()
    workloads: list[dict[str, Any]] = []
    for definition in manifest["workloads"]:
        if args.skip_wasm and definition["runner"] == "wasm":
            continue
        command = command_for(definition, args.bench)
        repeats: list[dict[str, Any]] = []
        for repeat in range(int(definition["repeats"])):
            print(f"[{repeat + 1}/{definition['repeats']}] {definition['id']}", file=sys.stderr)
            repeats.append(run_json(command))
        exemplar = repeats[0]
        for repeat in repeats[1:]:
            stable = (
                "benchmark_version",
                "runner_class",
                "mode",
                "build_type",
                "compiler",
                "compiler_metadata_authoritative",
                "node_version",
                "v8_version",
                "workers",
                "cases",
                "steps_per_run",
                "work",
                "work_unit",
            )
            if any(repeat[field] != exemplar[field] for field in stable):
                raise RuntimeError(
                    f"unstable benchmark metadata within repeated run: {definition['id']}"
                )

        work = float(exemplar["work"])
        raw_samples = [float(sample) for repeat in repeats for sample in repeat["sample_ns"]]
        config_path = ROOT / definition["config"]
        metadata = {
            **host,
            "benchmark_version": str(exemplar["benchmark_version"]),
            "runner_class": str(exemplar["runner_class"]),
            "build_type": str(exemplar["build_type"]),
            "compiler": str(exemplar["compiler"]),
            "compiler_metadata_authoritative": bool(exemplar["compiler_metadata_authoritative"]),
            "node_version": str(exemplar["node_version"]),
            "v8_version": str(exemplar["v8_version"]),
            "config": str(definition["config"]),
            "config_sha256": config_digest(config_path),
            "mode": str(exemplar["mode"]),
            "workers": int(exemplar["workers"]),
            "cases": int(exemplar["cases"]),
            "steps_per_run": int(exemplar["steps_per_run"]),
            "work": int(exemplar["work"]),
            "work_unit": str(exemplar["work_unit"]),
        }
        workloads.append(
            {
                "id": definition["id"],
                "metadata": metadata,
                "repeats": int(definition["repeats"]),
                "measured_iterations": int(definition["iters"]),
                "warmup_iterations": int(definition["warmup"]),
                "samples_ns_per_work": [sample / work for sample in raw_samples],
                "summary": summarize(raw_samples, work),
                "output_bytes": int(exemplar["output_bytes"]),
            }
        )

    artifact = {
        "schema_version": 1,
        "benchmark_version": str(manifest["benchmark_version"]),
        "warning_percent": float(manifest["warning_percent"]),
        "host": host,
        "workloads": workloads,
    }
    output = ROOT / args.output
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(artifact, indent=2, sort_keys=True) + "\n")
    print(f"wrote {output} ({len(workloads)} workloads)", file=sys.stderr)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
