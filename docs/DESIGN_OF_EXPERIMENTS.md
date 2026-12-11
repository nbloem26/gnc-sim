# Declarative parameter studies

Issue #156 provides reproducible grid, one-at-a-time (OAT), and Saltelli/Sobol sensitivity-study plans in `gncpost.sweep`.  A spec is JSON and uses the following fields:

- `schema_version`: required, currently `1` (unknown or missing versions are rejected)
- `name`: human-readable study name
- `base_config`: base scenario JSON, resolved relative to the spec
- `method`: `grid`, `oat`, or `sobol`
- `parameters`: entries with `path`, optional `unit`, and either `bounds` or `levels`
- `seed`: master seed for deterministic case seeds
- `case_count`: exact grid/OAT or exact Sobol sample count
- `resource_limits`: `max_cases` and `max_workers`

Grid plans include both bounds when `levels` is an integer.  Grid order follows parameter declaration and dictionary-independent canonical JSON, so map key insertion order does not affect the plan.  `configs/studies/sweep_fixture.json` is the checked-in nine-case grid; its `(launch speed, nav constant)` order is `(850,3)`, `(850,4)`, `(850,5)`, `(900,3)`, `(900,4)`, `(900,5)`, `(950,3)`, `(950,4)`, `(950,5)`. The checked-in OAT version, `sweep_oat_fixture.json`, has the baseline plus `850`, `950`, `3`, and `5` one-factor cases.  OAT plans contain one baseline case and one changed case per parameter level, excluding duplicate baseline values.

Sobol is a separate **sensitivity-analysis** mode, not a parameter-sweep design.  It uses the existing `uq.saltelli_sample` and records A, B, and AB matrix metadata on every case. Its model count is exactly `n_base * (d + 2)`.  `monte_carlo` is removed from sensitivity evaluations because every Saltelli point is a materialized single run. After execution, `analyze_sobol_study` passes the recorded outputs through the same estimator used by `uq.sobol_indices`; this estimator must not be applied to grid or OAT cases.

Paths use dot notation and may select list indices numerically.  Unknown paths, duplicate parameters, non-numeric or non-finite values, integer-field fractions, undeclared or mismatched units, invalid bounds, duplicate levels, unknown fields, and excessive case/worker limits are rejected before a plan or registry row is created.  The materialized plan adds a SHA-256 digest of the base config, so changing only the referenced base scenario creates a distinct registry record instead of silently reusing an old study.

```python
from gncpost.sweep import load_and_expand_sweep
plan = load_and_expand_sweep("configs/studies/sweep_fixture.json")
for case in plan.cases:
    print(case.index, case.seed, case.values)
```

The run database (`gncpost.rundb.RunDB`) integrates each DOE execution with the issue-#155 registry.  The study's canonical `spec_hash` identifies a reproducible **plan**, but it is not a deduplication key: every execution creates a distinct experiment and `study_id`. Each materialized case creates an individual `runs` row associated with that experiment, retaining its normalized config, config hash, seed, source revision/dirty state, tier, tags, status, and output artifact references. Existing `RunDB.list_runs`, tag filters, experiment queries, and artifact queries therefore work for DOE cases without a parallel registry.

`execute_sweep` creates a new study by default. To recover an interrupted execution, pass its explicit `resume_study_id`; the registry validates the spec and complete materialized plan before resuming. Plan insertion and case completion are transactions, and invalid writes cannot leave a success-shaped partial study.

Before touching the filesystem, an executor atomically claims the next pending case with an opaque unique token, monotonically increasing lease generation, owner label, and expiry. Two executors cannot claim the same case: each writes to a token/generation staging directory, and completion verifies the exact token, generation, and unexpired lease. Reusing an owner label cannot authorize an older process after recovery. `recover_stale_study_claims` returns expired leases to pending/queued state. Resume also requires the same Git provenance as the study; a code/worktree change requires a distinct execution instead of rewriting completed-run provenance.

Completion requires a real manifest artifact and schema-specific result artifacts: legacy v1 uses `vehicle.csv`, while v2 uses `entities.csv` plus `events.csv`. The manifest must parse as JSON and contain finite, type-valid `schema_version`, `miss_distance`, and `intercept` values that exactly equal the in-memory output. The selected result CSV must have a `t` column and every data row must have the declared width, no missing values, and finite numeric telemetry; at least one row is required. Only after validation does it change the case and individual registry run to success and record artifact hashes. A failed process leaves a resumable claim rather than a success-shaped row. Completed outputs are returned in case order. Sobol deliberately rejects integer-valued parameter paths rather than silently quantizing continuous samples into duplicate discrete values.
