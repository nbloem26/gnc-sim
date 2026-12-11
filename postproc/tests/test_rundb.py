"""Run-database round-trip tests (issue #43).

A campaign written to the SQLite run DB must read back with identical per-case metrics, intact
provenance (config hash + seed + git version), and a ``summary.csv``-shaped DataFrame that the
existing CEP analysis consumes unchanged.
"""

from __future__ import annotations

import hashlib
import json
import sqlite3

import numpy as np
import pandas as pd
import pytest
from gncpost.montecarlo import compute_stats
from gncpost.rundb import (
    CaseRow,
    RunDB,
    _main,
    cases_from_monte_carlo,
    cases_from_summary,
    config_hash,
    git_version,
)


def _rows(n: int) -> list[CaseRow]:
    rng = np.random.default_rng(0)
    miss = rng.uniform(0.0, 20.0, n)
    return [
        CaseRow(
            case_index=i,
            seed=1000 + i,
            miss_distance_m=float(miss[i]),
            intercept_time_s=4.0 + 0.01 * i,
            intercept=bool(miss[i] < 3.0),
        )
        for i in range(n)
    ]


def test_config_hash_is_order_independent() -> None:
    a = {"scenario": "homing", "seed": 1, "monte_carlo": {"num_cases": 10}}
    b = {"monte_carlo": {"num_cases": 10}, "seed": 1, "scenario": "homing"}
    assert config_hash(a) == config_hash(b)
    # dict and its JSON-string form hash identically.
    assert config_hash(a) == config_hash(json.dumps(b))
    # A real change in content changes the hash.
    c = dict(a, seed=2)
    assert config_hash(a) != config_hash(c)


def test_record_and_load_round_trip() -> None:
    cfg = {"scenario": "homing", "model": "3dof", "seed": 42, "monte_carlo": {"num_cases": 25}}
    rows = _rows(25)
    with RunDB(":memory:") as db:
        cid = db.record_campaign(
            config=cfg,
            seed=42,
            scenario="homing",
            model="3dof",
            cases=rows,
            num_workers=8,
            wall_time_s=1.23,
            git="abc1234",
        )

        # Per-case metrics survive the round trip exactly.
        summary = db.load_summary(cid)
        assert list(summary["case"]) == [r.case_index for r in rows]
        assert np.array_equal(
            summary["miss_distance"].to_numpy(),
            np.array([r.miss_distance_m for r in rows]),
        )
        assert np.array_equal(
            summary["intercept_time"].to_numpy(),
            np.array([r.intercept_time_s for r in rows]),
        )
        assert list(summary["seed"]) == [r.seed for r in rows]

        # Provenance is intact.
        meta = db.get_campaign(cid)
        assert meta.scenario == "homing"
        assert meta.model == "3dof"
        assert meta.seed == 42
        assert meta.num_cases == 25
        assert meta.num_workers == 8
        assert meta.wall_time_s == pytest.approx(1.23)
        assert meta.git_version == "abc1234"
        assert meta.config_hash == config_hash(cfg)
        expected_hits = sum(r.intercept for r in rows)
        assert meta.intercepts == expected_hits
        assert meta.p_kill == pytest.approx(expected_hits / 25)

        # The stored config round-trips, so the campaign is reproducible from the DB alone.
        assert db.load_config(cid) == cfg


def test_loaded_summary_feeds_compute_stats() -> None:
    """The DB's summary DataFrame is consumable by the existing CEP analysis with no adaptation."""
    rows = _rows(40)
    with RunDB(":memory:") as db:
        cid = db.record_campaign(
            config={"scenario": "homing"},
            seed=7,
            scenario="homing",
            model="3dof",
            cases=rows,
        )
        summary = db.load_summary(cid)

    stats = compute_stats(summary)
    miss = np.array([r.miss_distance_m for r in rows])
    assert stats.n == 40
    assert stats.cep == pytest.approx(float(np.median(miss)))
    assert stats.mean == pytest.approx(float(np.mean(miss)))
    assert stats.intercept_rate == pytest.approx(np.mean([r.intercept for r in rows]))


def test_cases_from_summary_matches_records() -> None:
    """A summary.csv-shaped DataFrame converts back to the same CaseRows that produced it."""
    rows = _rows(12)
    df = pd.DataFrame(
        {
            "case": [r.case_index for r in rows],
            "seed": [r.seed for r in rows],
            "miss_distance": [r.miss_distance_m for r in rows],
            "intercept_time": [r.intercept_time_s for r in rows],
            "intercept": [1 if r.intercept else 0 for r in rows],
        }
    )
    back = cases_from_summary(df)
    assert back == rows


def test_find_by_config_hash_and_list() -> None:
    cfg = {"scenario": "homing", "seed": 1}
    with RunDB(":memory:") as db:
        c1 = db.record_campaign(config=cfg, seed=1, scenario="homing", model="3dof", cases=_rows(5))
        c2 = db.record_campaign(config=cfg, seed=1, scenario="homing", model="3dof", cases=_rows(6))
        # Different config -> different hash bucket.
        db.record_campaign(
            config={"scenario": "ballistic"},
            seed=2,
            scenario="ballistic",
            model="3dof",
            cases=_rows(4),
        )

        found = db.find_by_config_hash(config_hash(cfg))
        assert {m.campaign_id for m in found} == {c1, c2}
        assert len(db.list_campaigns()) == 3


def test_git_version_returns_string() -> None:
    # On a git checkout this yields a short SHA (optionally -dirty); off one, "unknown".
    v = git_version()
    assert isinstance(v, str) and v


def test_persists_to_disk(tmp_path) -> None:
    """A file-backed DB reopens with the same campaign (durability across processes)."""
    db_path = tmp_path / "campaigns.db"
    rows = _rows(8)
    with RunDB(db_path) as db:
        cid = db.record_campaign(
            config={"scenario": "homing"}, seed=3, scenario="homing", model="3dof", cases=rows
        )
    # Reopen.
    with RunDB(db_path) as db2:
        summary = db2.load_summary(cid)
        assert len(summary) == 8
        assert db2.get_campaign(cid).num_cases == 8


def test_experiment_run_registry_filters_and_artifacts() -> None:
    cfg_a = {"scenario": "homing", "schema_version": 2}
    with RunDB(":memory:") as db:
        eid = db.create_experiment(
            "baseline",
            description="baseline campaign",
            spec={"sweep": [1, 2]},
            tags=["nightly", "baseline"],
        )
        rid = db.record_run(
            config=cfg_a,
            seed=123,
            scenario="homing",
            model="3dof",
            experiment_id=eid,
            tier="fast",
            status="running",
            git="deadbee-dirty",
            tags=["gpu", "nightly"],
            artifacts=[{"kind": "manifest", "path": "run.json", "sha256": "a" * 64}],
        )

        run = db.get_run(rid)
        assert run.experiment_id == eid
        assert run.status == "running"
        assert run.git_revision == "deadbee"
        assert run.git_dirty is True
        assert run.config_schema_version == 2
        assert run.tags == ("gpu", "nightly")
        assert run.artifacts[0].sha256 == "a" * 64
        assert db.load_run_config(rid) == cfg_a

        db.update_run_status(rid, "success")
        assert db.get_run(rid).status == "success"
        assert db.get_run(rid).completed_utc is not None

        assert len(db.list_runs(experiment_id=eid, tags=["nightly", "gpu"], status="success")) == 1
        assert len(db.list_runs(config_hash=config_hash(cfg_a))) == 1

        experiment = db.get_experiment(eid)
        assert experiment.name == "baseline"
        assert experiment.tags == ("baseline", "nightly")


def test_campaign_is_registered_and_associated_with_experiment() -> None:
    cfg = {"scenario": "homing", "seed": 42}
    with RunDB(":memory:") as db:
        eid = db.create_experiment("mc-study", tags=["monte-carlo"])
        cid = db.record_campaign(
            config=cfg,
            seed=42,
            scenario="homing",
            model="3dof",
            cases=_rows(3),
            experiment_id=eid,
            tier="fast",
            tags=["campaign", "nightly"],
        )
        runs = db.list_runs(experiment_id=eid)
        assert len(runs) == 1
        assert runs[0].campaign_id == cid
        assert runs[0].kind == "campaign"
        assert runs[0].tags == ("campaign", "nightly")
        assert db.load_run_config(runs[0].run_id) == cfg


def test_invalid_run_write_is_atomic() -> None:
    with RunDB(":memory:") as db:
        eid = db.create_experiment("atomic")
        with pytest.raises(ValueError, match="artifact path"):
            db.record_run(
                config={"scenario": "homing"},
                seed=1,
                scenario="homing",
                model="3dof",
                experiment_id=eid,
                artifacts=[{"kind": "manifest", "path": ""}],
            )
        assert db.list_runs(experiment_id=eid) == []

        with pytest.raises(KeyError):
            db.record_run(
                config={"scenario": "homing"},
                seed=1,
                scenario="homing",
                model="3dof",
                experiment_id=999,
            )
        assert db.list_runs() == []


def test_existing_campaign_is_backfilled_as_run() -> None:
    cfg = {"scenario": "homing"}
    with RunDB(":memory:") as db:
        cid = db.record_campaign(
            config=cfg, seed=7, scenario="homing", model="3dof", cases=_rows(2)
        )
        runs = db.find_runs(config_hash=config_hash(cfg), status="success")
        assert len(runs) == 1
        assert runs[0].campaign_id == cid


def test_legacy_campaign_database_is_migrated_additively(tmp_path) -> None:
    path = tmp_path / "legacy.db"
    cfg = {"scenario": "homing", "schema_version": 1}
    with sqlite3.connect(path) as conn:
        conn.executescript(
            """
            CREATE TABLE campaigns (
                campaign_id INTEGER PRIMARY KEY AUTOINCREMENT,
                scenario TEXT NOT NULL, model TEXT NOT NULL, seed TEXT NOT NULL,
                num_cases INTEGER NOT NULL, num_workers INTEGER NOT NULL,
                config_hash TEXT NOT NULL, git_version TEXT NOT NULL,
                config_json TEXT NOT NULL, wall_time_s REAL NOT NULL,
                created_utc TEXT NOT NULL, schema_version INTEGER NOT NULL
            );
            CREATE TABLE cases (
                campaign_id INTEGER NOT NULL, case_index INTEGER NOT NULL,
                seed TEXT NOT NULL, miss_distance_m REAL NOT NULL,
                intercept_time_s REAL NOT NULL, intercept INTEGER NOT NULL,
                PRIMARY KEY (campaign_id, case_index)
            );
            """
        )
        conn.execute(
            "INSERT INTO campaigns VALUES (1,?,?,?,?,?,?,?,?,?,?,?)",
            (
                "homing",
                "3dof",
                "7",
                1,
                1,
                config_hash(cfg),
                "abc1234-dirty",
                json.dumps(cfg),
                1.5,
                "2020-01-01T00:00:00+00:00",
                1,
            ),
        )
        conn.execute("INSERT INTO cases VALUES (1,0,'8',2.5,4.0,1)")

    with RunDB(path) as db:
        assert db.load_config(1) == cfg
        assert db.load_summary(1).iloc[0].to_dict() == {
            "case": 0,
            "seed": 8,
            "miss_distance": 2.5,
            "intercept_time": 4.0,
            "intercept": 1,
        }
        run = db.list_runs()[0]
        assert run.campaign_id == 1
        assert run.git_revision == "abc1234"
        assert run.git_dirty is True
        assert db.get_campaign(1).num_cases == 1
        assert db._conn.execute("PRAGMA user_version").fetchone()[0] == 4


def test_filtering_is_stable_and_uses_all_requested_tags() -> None:
    cfg = {"scenario": "homing", "seed": 1}
    with RunDB(":memory:") as db:
        eid = db.create_experiment("filters", tags=["nightly", "flight"])
        first = db.record_run(
            config=cfg,
            seed=1,
            scenario="homing",
            model="3dof",
            experiment_id=eid,
            status="success",
            tags=["nightly"],
            git="abc-clean",
        )
        second = db.record_run(
            config=cfg,
            seed=1,
            scenario="homing",
            model="3dof",
            experiment_id=eid,
            status="running",
            tags=["nightly", "fast"],
            git="def-dirty",
        )
        third = db.record_run(
            config={"scenario": "ballistic"},
            seed=2,
            scenario="ballistic",
            model="6dof",
            tags=["nightly"],
            git="ghi-clean",
        )

        assert [r.run_id for r in db.list_runs()] == [third, second, first]
        assert [r.run_id for r in db.list_runs(tags=["fast", "nightly"])] == [second]
        assert [r.run_id for r in db.list_runs(tags=["nightly"], status="success")] == [
            third,
            first,
        ]
        assert [r.run_id for r in db.list_runs(scenario="homing", model="3dof")] == [
            second,
            first,
        ]
        assert [r.run_id for r in db.list_runs(git_dirty=True)] == [second]
        assert db.list_experiments(tags=["nightly", "flight"])[0].experiment_id == eid


def test_campaign_write_is_atomic_on_duplicate_case() -> None:
    rows = _rows(2)
    duplicate = CaseRow(rows[0].case_index, rows[1].seed, 1.0, 2.0, False)
    with RunDB(":memory:") as db:
        with pytest.raises(sqlite3.IntegrityError):
            db.record_campaign(
                config={"scenario": "homing"},
                seed=1,
                scenario="homing",
                model="3dof",
                cases=[*rows, duplicate],
            )
        assert db.list_campaigns() == []
        assert db.list_runs() == []


def test_transaction_rolls_back_grouped_writes_and_failed_members() -> None:
    with RunDB(":memory:") as db:
        with pytest.raises(RuntimeError, match="stop"):
            with db.transaction():
                db.create_experiment("rolled-back")
                db.record_run(
                    config={"scenario": "homing"},
                    seed=1,
                    scenario="homing",
                    model="3dof",
                )
                raise RuntimeError("stop")
        assert db.list_experiments() == []
        assert db.list_runs() == []

        with db.transaction():
            eid = db.create_experiment("kept")
            with pytest.raises(ValueError, match="artifact path"):
                db.record_run(
                    config={"scenario": "homing"},
                    seed=1,
                    scenario="homing",
                    model="3dof",
                    experiment_id=eid,
                    artifacts=[{"path": ""}],
                )
        assert len(db.list_experiments()) == 1
        assert db.list_runs() == []


def test_base_exception_rolls_back_partial_transaction() -> None:
    with RunDB(":memory:") as db:
        with pytest.raises(KeyboardInterrupt):
            with db.transaction():
                db.create_experiment("interrupted")
                db.record_run(
                    config={"scenario": "homing"},
                    seed=1,
                    scenario="homing",
                    model="3dof",
                    status="running",
                )
                raise KeyboardInterrupt
        assert db.list_experiments() == []
        assert db.list_runs() == []


def test_duplicate_experiment_requires_identical_metadata() -> None:
    with RunDB(":memory:") as db:
        experiment_id = db.create_experiment(
            "fixed-name",
            description="baseline",
            spec={"values": [1, 2]},
            tags=["nightly", "flight"],
        )
        assert (
            db.create_experiment(
                "fixed-name",
                description="baseline",
                spec={"values": [1, 2]},
                tags=["flight", "nightly"],
            )
            == experiment_id
        )
        with pytest.raises(ValueError, match="different metadata"):
            db.create_experiment(
                "fixed-name",
                description="changed",
                spec={"values": [1, 2]},
                tags=["nightly", "flight"],
            )
        with pytest.raises(ValueError, match="different metadata"):
            db.create_experiment(
                "fixed-name",
                description="baseline",
                spec={"values": [3]},
                tags=["nightly", "flight"],
            )
        with pytest.raises(ValueError, match="different metadata"):
            db.create_experiment(
                "fixed-name",
                description="baseline",
                spec={"values": [1, 2]},
                tags=["nightly"],
            )
        assert len(db.list_experiments()) == 1
        assert db.get_experiment(experiment_id).tags == ("flight", "nightly")


def test_artifact_hashes_are_indexes_not_deduplication_keys(tmp_path) -> None:
    artifact = tmp_path / "manifest.json"
    artifact.write_text('{"ok":true}\n', encoding="utf-8")
    expected_hash = hashlib.sha256(artifact.read_bytes()).hexdigest()
    with RunDB(":memory:") as db:
        ids = [
            db.record_run(
                config={"scenario": "homing"},
                seed=index,
                scenario="homing",
                model="3dof",
                artifacts=[str(artifact)],
            )
            for index in range(2)
        ]
        assert ids != []
        assert [ref.sha256 for ref in db.find_artifacts(sha256=expected_hash)] == [
            expected_hash,
            expected_hash,
        ]
        assert [ref.run_id for ref in db.find_artifacts(kind="file")] == ids
        with pytest.raises(ValueError, match="artifact path"):
            db.add_artifact(ids[0], "file", "")


def test_artifact_metadata_is_canonical_and_verified(tmp_path) -> None:
    artifact = tmp_path / "result.json"
    artifact.write_text('{"result":1}\n', encoding="utf-8")
    expected_hash = hashlib.sha256(artifact.read_bytes()).hexdigest()
    expected_size = artifact.stat().st_size
    with RunDB(":memory:") as db:
        run_id = db.record_run(
            config={"scenario": "homing"},
            seed=1,
            scenario="homing",
            model="3dof",
        )
        artifact_id = db.add_artifact(
            run_id,
            "result",
            str(artifact),
            sha256=expected_hash.upper(),
            size_bytes=expected_size,
        )
        stored = db.list_artifacts(run_id)[0]
        assert stored.artifact_id == artifact_id
        assert stored.sha256 == expected_hash
        assert stored.size_bytes == expected_size

        invalid = [
            {"path": "missing", "sha256": "short"},
            {"path": "missing", "size_bytes": -1},
            {"path": str(artifact), "sha256": "0" * 64},
            {"path": str(artifact), "size_bytes": expected_size + 1},
        ]
        for metadata in invalid:
            with pytest.raises(ValueError):
                db.record_run(
                    config={"scenario": "homing"},
                    seed=2,
                    scenario="homing",
                    model="3dof",
                    artifacts=[metadata],
                )
            with pytest.raises(ValueError):
                db.add_artifact(run_id, "file", **metadata)
        assert len(db.list_runs()) == 1
        assert len(db.list_artifacts(run_id)) == 1


def test_recover_interrupted_runs_explicitly() -> None:
    with RunDB(":memory:") as db:
        pending = db.record_run(
            config={"scenario": "homing"},
            seed=1,
            scenario="homing",
            model="3dof",
            status="pending",
        )
        success = db.record_run(
            config={"scenario": "homing"},
            seed=2,
            scenario="homing",
            model="3dof",
            status="success",
        )
        recovered = db.recover_interrupted_runs()
        assert [run.run_id for run in recovered] == [pending]
        assert db.get_run(pending).status == "interrupted"
        assert db.get_run(pending).completed_utc is not None
        assert db.get_run(success).status == "success"


def test_python_sdk_monte_carlo_result_round_trip() -> None:
    result = {
        "index": np.array([0, 1]),
        "seed": np.array([10, 11], dtype=np.uint64),
        "miss_distance": np.array([2.5, 4.5]),
        "intercept_time": np.array([3.0, 3.5]),
        "intercept": np.array([True, False]),
    }
    expected = cases_from_monte_carlo(result)
    with RunDB(":memory:") as db:
        campaign_id = db.record_monte_carlo(
            result=result,
            config={"scenario": "homing"},
            seed=1,
            scenario="homing",
            model="3dof",
            num_workers=2,
        )
        assert cases_from_summary(db.load_summary(campaign_id)) == expected


def test_cli_registers_queries_and_recovers_runs(tmp_path, capsys) -> None:
    db_path = tmp_path / "registry.db"
    assert _main(["--db", str(db_path), "experiment-create", "cli", "--tag", "nightly"]) == 0
    experiment_id = int(capsys.readouterr().out.strip())
    config = {"scenario": "homing", "schema_version": 1}
    assert (
        _main(
            [
                "--db",
                str(db_path),
                "run-register",
                "--config",
                json.dumps(config),
                "--seed",
                "9",
                "--scenario",
                "homing",
                "--model",
                "3dof",
                "--experiment-id",
                str(experiment_id),
                "--status",
                "running",
                "--tag",
                "nightly",
                "--artifact",
                "runs/example/manifest.json",
            ]
        )
        == 0
    )
    run_id = int(capsys.readouterr().out.strip())
    assert _main(["--db", str(db_path), "run-show", str(run_id)]) == 0
    shown = json.loads(capsys.readouterr().out)
    assert shown["artifacts"][0]["path"] == "runs/example/manifest.json"
    assert shown["tags"] == ["nightly"]
    assert (
        _main(
            [
                "--db",
                str(db_path),
                "run-list",
                "--experiment-id",
                str(experiment_id),
                "--tag",
                "nightly",
                "--config-hash",
                config_hash(config),
                "--status",
                "running",
            ]
        )
        == 0
    )
    assert [run["run_id"] for run in json.loads(capsys.readouterr().out)] == [run_id]
    assert _main(["--db", str(db_path), "run-recover"]) == 0
    recovered = json.loads(capsys.readouterr().out)
    assert recovered[0]["status"] == "interrupted"


def test_cli_registers_campaign_from_csv_workflow(tmp_path, capsys) -> None:
    batch_dir = tmp_path / "batch"
    batch_dir.mkdir()
    pd.DataFrame(
        {
            "case": [0, 1],
            "seed": [3, 4],
            "miss_distance": [1.0, 5.0],
            "intercept_time": [2.0, 2.5],
            "intercept": [1, 0],
        }
    ).to_csv(batch_dir / "summary.csv", index=False)
    db_path = tmp_path / "registry.db"
    assert (
        _main(
            [
                "--db",
                str(db_path),
                "campaign-register",
                str(batch_dir),
                "--config",
                '{"scenario":"homing"}',
                "--seed",
                "3",
                "--scenario",
                "homing",
                "--model",
                "3dof",
                "--workers",
                "4",
                "--tag",
                "csv",
            ]
        )
        == 0
    )
    campaign_id = int(capsys.readouterr().out.strip())
    with RunDB(db_path) as db:
        assert db.load_summary(campaign_id)["case"].to_list() == [0, 1]
        assert db.list_runs(tags=["csv"])[0].kind == "campaign"
