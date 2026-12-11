# Performance benchmarks and trends

Performance measurements are an independent, informational leg of validation. CTest, golden
outputs, and native↔WASM parity remain deterministic correctness gates; a timing warning never
replaces or bypasses them. Simulation physics and hot-path code are not changed for benchmarking.

## Workloads

`configs/perf_benchmarks.json` defines repeated workloads built on the native benchmark introduced
for the #150 budget infrastructure:

- single-run 3DOF native core,
- representative 6DOF high-fidelity native run,
- a fixed 32-case serial Monte Carlo batch,
- the selected `run_sim` WASM entry point used by the web app (including JSON encode/decode).

Work is normalized to nanoseconds per integration step for single runs and nanoseconds per case for
Monte Carlo. Each workload records median, mean, min/max, standard deviation, coefficient of
variation, raw samples, compiler, build mode, runner class, config digest, case/step count, worker
count, platform, and benchmark version. WASM measurements additionally record the Node and V8
versions; these runtime versions are part of comparison identity so artifact upgrades never mix
with historical timings from another JavaScript engine runtime. `build-wasm.sh` persists the exact
Emscripten identity in `gncsim-metadata.json` beside the WASM artifact and exports it to
`GITHUB_ENV` in CI. If authoritative compiler or runtime metadata is unavailable, the benchmark
may still run, but trend analysis refuses to compare it.

## Run locally

```bash
cmake -S . -B build-perf -DCMAKE_BUILD_TYPE=Release
cmake --build build-perf -j"$(nproc)" --target gncsim-bench
python scripts/run-perf-benchmarks.py --skip-wasm --output runs/perf/current.json
```

After `./scripts/build-wasm.sh`, omit `--skip-wasm` to include the web/WASM workload. Use the same
machine, build mode, compiler, runner class, config digest, and case/step count for historical
comparisons. The report tool deliberately refuses to compare mismatched metadata.

```bash
python -m postproc.gncpost.perf runs/perf/current.json runs/perf/baseline.json \
  --report runs/perf/report.md
```

The trend threshold is warning-only. CI uploads `performance-trends` containing the JSON artifact and
report. If there is no metadata-matching prior main-branch artifact, the report warns that no
comparison was possible. Absolute benchmark times from different machines or toolchains are not
interpreted.

## Variance and synthetic slowdown test

Repeated invocations quantify ordinary runner variance. The trend analyzer has a controlled
slowdown transform used by CI and unit tests:

```bash
python -m postproc.gncpost.perf runs/perf/current.json runs/perf/current.json \
  --synthetic-slowdown 1.5 --assert-detected
```

A detected slowdown produces a warning report but does not fail ordinary benchmark jobs. The command
fails only the explicit self-test when the analyzer fails to detect the synthetic change.

The legacy `gncsim-bench --budget` size check still protects replay output. Runtime budgets are
informational (`--enforce-budget` is available only as an explicit developer opt-in); no CTest or CI
correctness path hard-fails on wall-clock timing.
