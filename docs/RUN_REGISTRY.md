# Run and experiment registry

`postproc/gncpost/rundb.py` extends the original SQLite Monte Carlo campaign database. It records
reproducible provenance and metadata; telemetry and artifact contents stay in the normal run output
directory. SQLite from the Python standard library is the only runtime dependency.

## Data model

- **campaigns / cases** preserve the issue-#43 API and each case in `summary.csv` shape.
- **runs** represent distinct single executions or campaigns. Equal content/config hashes are still
  separate rows; this includes every declarative DOE case.
- **studies / study_cases** represent a distinct execution of a DOE plan. `spec_hash` is a stable
  query/index of the plan, not an execution or deduplication key. Each study owns a unique
  experiment and its case rows reference individual `runs` records.
- **experiments** group related runs and retain a canonical JSON specification plus tags. Reusing a
  name is allowed only with identical description, specification, and tags; conflicts are rejected.
- **run_tags / experiment_tags** provide exact, repeatable filter terms.
- **artifacts** index external paths, optional canonical SHA-256 hashes, and nonnegative byte sizes;
  artifact data is never copied into SQLite. Supplied metadata must match an existing local file.
- **schema_migrations** records additive migrations. Opening a legacy campaign-only v1 database
  creates the v2 registry tables and v3 DOE study tables, then applies v4 claim-token/generation
  fencing, and backfills one campaign run per existing campaign.

A run stores the normalized config JSON, config hash, seed, scenario/model, model tier, Git revision
and dirty state, config schema version, status, timestamps, and optional experiment/campaign links.
For a dirty worktree, `git_version` includes a deterministic content fingerprint of the tracked diff
and all untracked file contents, so two different dirty snapshots cannot resume as one provenance.

## Python API

```python
from gncpost.rundb import RunDB, record_summary_dir

with RunDB("runs/registry.db") as db:
    experiment_id = db.create_experiment(
        "guidance-sweep", spec={"nav_constants": [3, 4]}, tags=["nightly"]
    )
    run_id = db.record_run(
        config=config,
        seed=42,
        scenario="homing",
        model="3dof",
        experiment_id=experiment_id,
        tier="fast",
        status="running",
        tags=["guidance"],
    )
    db.add_artifact(run_id, "manifest", "runs/run_001/manifest.json")
    db.update_run_status(run_id, "success")

    campaign_id = record_summary_dir(
        db, "runs/batch_001", config=config, seed=42,
        scenario="homing", model="3dof", tags=["batch"]
    )
    summary = db.load_summary(campaign_id)
    runs = db.list_runs(experiment_id=experiment_id, tags=["guidance"], status="success")
```

For SDK batches, pass the dictionary returned by `gncsim.monte_carlo(...)` to
`db.record_monte_carlo(result=batch, ...)`. `cases_from_monte_carlo` performs the same column-to-case
conversion independently.

All queries return newest IDs first. Multi-tag filters require every requested tag. Content hashes are
indexes only: neither runs nor artifacts are deduplicated.

## Transactions and recovery

`RunDB.transaction()` uses SQLite savepoints, supports nested registry operations, and rolls back the
whole unit on any failure, including interrupts. It commits only after normal completion. Each public
write is independently atomic as well, so an invalid artifact or a duplicate campaign case cannot
leave a success-shaped partial row.

A status of `pending`, `queued`, or `running` is non-terminal. After the caller has confirmed that its
writers are gone, `recover_interrupted_runs()` explicitly marks remaining active rows `interrupted`;
opening a database does not guess that another process stopped. DOE cases use the separate
`claim_next_study_case` lease protocol: a unique opaque token and monotonically increasing lease
generation are recorded atomically before output is created, and completion verifies both plus
expiry. Owner labels are diagnostic only. `recover_stale_study_claims()` returns expired claims to
queued state; token/generation staging paths and fenced completion prevent stale writers—even when
reusing the same owner label—from overwriting or completing a later claim.

## CLI

Run from the repository root with `PYTHONPATH=postproc` as needed:

```bash
python -m gncpost.rundb --db runs/registry.db experiment-create sweep --tag nightly --spec '{"N": [3,4]}'
python -m gncpost.rundb --db runs/registry.db run-register \
  --config configs/homing_3dof.json --seed 1 --scenario homing --model 3dof \
  --experiment-id 1 --tier fast --status running --tag nightly
python -m gncpost.rundb --db runs/registry.db run-list --tag nightly --status running
python -m gncpost.rundb --db runs/registry.db run-status 1 success
python -m gncpost.rundb --db runs/registry.db artifact-add 1 runs/run_001/manifest.json --kind manifest
python -m gncpost.rundb --db runs/registry.db campaign-register runs/batch_001 \
  --config configs/montecarlo.json --seed 42 --scenario homing --model 3dof --workers 8
python -m gncpost.rundb --db runs/registry.db run-recover
```

The CLI emits JSON for list/show operations and the integer database ID for create/register
operations. The legacy `record_campaign`, `load_summary`, `load_config`, `get_campaign`, and
`list_campaigns` Python APIs are unchanged.
