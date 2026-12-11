"""Declarative sweep/DOE tests (issue #156)."""

from __future__ import annotations

import copy
import json
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from threading import Barrier

import numpy as np
import pytest
from gncpost.rundb import RunDB, StudyCase
from gncpost.sweep import (
    SweepSpec,
    SweepValidationError,
    expand_sweep_spec,
    load_and_expand_sweep,
)

FIXTURE = str(Path(__file__).resolve().parents[2] / "configs/studies/sweep_fixture.json")
OAT_FIXTURE = str(Path(__file__).resolve().parents[2] / "configs/studies/sweep_oat_fixture.json")


def _completion(tmp_path: Path, case_index: int, miss_distance: float = 1.25):
    root = tmp_path / f"completion-{case_index}"
    root.mkdir(exist_ok=True)
    manifest_path = root / "manifest.json"
    result_path = root / "vehicle.csv"
    output = {
        "schema_version": 1,
        "miss_distance": miss_distance,
        "intercept": miss_distance < 3.0,
    }
    manifest_path.write_text(json.dumps(output))
    result_path.write_text("t,x,y,z\n0,0,0,0\n")
    return output, [
        {"kind": "manifest", "path": str(manifest_path)},
        {"kind": "result", "path": str(result_path)},
    ]


def test_checked_fixture_grid_is_exact_and_ordered() -> None:
    plan = load_and_expand_sweep(FIXTURE)
    assert plan.method == "grid"
    assert len(plan.cases) == 9

    speeds = [case.values["vehicle.launch_speed"] for case in plan.cases]
    navs = [case.values["guidance.nav_constant"] for case in plan.cases]
    assert set(speeds) == {850.0, 900.0, 950.0}
    assert set(navs) == {3.0, 4.0, 5.0}
    assert speeds[:3] == [850.0, 850.0, 850.0]
    assert navs[:3] == [3.0, 4.0, 5.0]
    assert speeds[-3:] == [950.0, 950.0, 950.0]


def test_grid_plan_is_reproducible_independent_of_dict_order(tmp_path: Path) -> None:
    a = load_and_expand_sweep(FIXTURE)
    raw = json.loads(Path(FIXTURE).read_text())
    reordered = dict(reversed(list(raw.items())))
    reordered["parameters"] = [dict(reversed(list(item.items()))) for item in raw["parameters"]]
    reordered_path = tmp_path / "reordered.json"
    reordered_path.write_text(json.dumps(reordered))

    from gncpost.sweep import SweepSpec

    # Supply the fixture directory because this temporary spec retains the relative base path.
    base_path = Path(FIXTURE).parent
    spec = SweepSpec.from_dict(reordered, base_path)
    from gncpost.sweep import expand_sweep_spec

    b = expand_sweep_spec(spec)
    assert a.spec_hash == b.spec_hash
    assert [(c.index, c.seed, c.config) for c in a.cases] == [
        (c.index, c.seed, c.config) for c in b.cases
    ]


def test_grid_fixture_has_materialized_configs_and_unique_case_seeds() -> None:
    plan = load_and_expand_sweep(FIXTURE)
    for c in plan.cases:
        assert c.config["vehicle"]["launch_speed"] == c.values["vehicle.launch_speed"]
        assert c.config["guidance"]["nav_constant"] == c.values["guidance.nav_constant"]
    assert len({c.seed for c in plan.cases}) == len(plan.cases)


def test_oat_starts_at_baseline_and_changes_one_factor_at_a_time() -> None:
    grid = load_and_expand_sweep(FIXTURE)
    base = copy.deepcopy(grid.cases[4].config)
    oat = load_and_expand_sweep(OAT_FIXTURE)

    assert oat.spec["schema_version"] == 1
    assert len(oat.cases) == 5
    assert [case.values for case in oat.cases] == [
        {},
        {"vehicle.launch_speed": 850.0},
        {"vehicle.launch_speed": 950.0},
        {"guidance.nav_constant": 3.0},
        {"guidance.nav_constant": 5.0},
    ]
    baseline = oat.cases[0]
    assert baseline.values == {}
    assert baseline.config["vehicle"]["launch_speed"] == base["vehicle"]["launch_speed"]
    assert baseline.config["guidance"]["nav_constant"] == base["guidance"]["nav_constant"]
    for c in oat.cases[1:]:
        assert len(c.values) == 1


def test_invalid_unknown_path_and_bounds_rejected() -> None:
    plan = load_and_expand_sweep(FIXTURE)
    base = plan.cases[0].config

    from gncpost.sweep import SweepSpec

    bad = {
        "schema_version": 1,
        "base_config": FIXTURE,
        "method": "grid",
        "seed": 1,
        "parameters": [{"path": "missing.path", "bounds": [1, 2], "levels": 2}],
    }
    with pytest.raises(SweepValidationError, match="unknown parameter path"):
        expand_sweep_spec(SweepSpec.from_dict(bad), base_config=base)

    bad["parameters"] = [{"path": "vehicle.launch_speed", "bounds": [950, 800], "levels": 2}]
    with pytest.raises(SweepValidationError, match="invalid bounds"):
        expand_sweep_spec(SweepSpec.from_dict(bad), base_config=base)


def test_spec_version_and_base_provenance_are_validated() -> None:
    from gncpost.sweep import SweepSpec

    raw = json.loads(Path(FIXTURE).read_text())
    raw.pop("schema_version")
    with pytest.raises(SweepValidationError, match="schema_version"):
        SweepSpec.from_dict(raw, Path(FIXTURE).parent)

    raw = json.loads(Path(FIXTURE).read_text())
    raw["base_config_hash"] = "0" * 64
    with pytest.raises(SweepValidationError, match="does not match"):
        expand_sweep_spec(SweepSpec.from_dict(raw, Path(FIXTURE).parent))


def test_case_limit_and_unit_type_validation() -> None:
    plan = load_and_expand_sweep(FIXTURE)
    base = plan.cases[0].config
    from gncpost.sweep import SweepSpec

    limited = {
        "schema_version": 1,
        "base_config": FIXTURE,
        "method": "grid",
        "seed": 1,
        "parameters": [{"path": "vehicle.launch_speed", "bounds": [800, 1000], "levels": 100}],
        "resource_limits": {"max_cases": 10},
    }
    with pytest.raises(SweepValidationError, match="exceeding max_cases"):
        expand_sweep_spec(SweepSpec.from_dict(limited), base_config=base)

    wrong_unit = {
        "schema_version": 1,
        "base_config": FIXTURE,
        "method": "grid",
        "seed": 1,
        "parameters": [
            {"path": "vehicle.launch_speed", "unit": "kmps", "bounds": [800, 1000], "levels": 2}
        ],
    }
    with pytest.raises(SweepValidationError, match="unit mismatch"):
        expand_sweep_spec(SweepSpec.from_dict(wrong_unit), base_config=base)

    integer_base = copy.deepcopy(base)
    integer_base["monte_carlo"] = {"num_cases": 10}
    wrong_type = {
        "schema_version": 1,
        "base_config": FIXTURE,
        "method": "grid",
        "parameters": [{"path": "monte_carlo.num_cases", "levels": [10, 10.5]}],
    }
    with pytest.raises(SweepValidationError, match="integer parameter"):
        expand_sweep_spec(SweepSpec.from_dict(wrong_type), base_config=integer_base)


def test_jpda_confirmation_count_is_not_inferred_as_metres() -> None:
    base = json.loads(Path("configs/track_jpda.json").read_text())
    spec = {
        "schema_version": 1,
        "base_config": "configs/track_jpda.json",
        "method": "grid",
        "parameters": [{"path": "trackers.association.confirm_m", "levels": [2, 3]}],
    }
    plan = expand_sweep_spec(SweepSpec.from_dict(spec), base_config=base)
    assert [case.config["trackers"]["association"]["confirm_m"] for case in plan.cases] == [2, 3]

    spec["parameters"][0]["unit"] = "m"
    with pytest.raises(SweepValidationError, match="not declared by the contract"):
        expand_sweep_spec(SweepSpec.from_dict(spec), base_config=base)


def test_sobol_plan_uses_saltelli_size_and_is_separate() -> None:
    plan = load_and_expand_sweep(FIXTURE)
    base = plan.cases[0].config
    from gncpost.sweep import SweepSpec

    spec = {
        "schema_version": 1,
        "base_config": FIXTURE,
        "method": "sobol",
        "seed": 42,
        "case_count": 20,
        "parameters": [
            {"path": "vehicle.launch_speed", "bounds": [800, 1000]},
            {"path": "guidance.nav_constant", "bounds": [3, 5]},
        ],
    }
    sobol = expand_sweep_spec(SweepSpec.from_dict(spec), base_config=base)
    assert len(sobol.cases) == 20
    assert {c.matrix for c in sobol.cases} == {"A", "B", "AB1", "AB2"}
    assert "monte_carlo" not in sobol.cases[0].config


def test_sobol_rejects_integer_parameter_paths() -> None:
    from gncpost.sweep import SweepSpec

    base = load_and_expand_sweep(FIXTURE).cases[0].config
    base["monte_carlo"] = {"num_cases": 10}
    spec = SweepSpec.from_dict(
        {
            "schema_version": 1,
            "base_config": FIXTURE,
            "method": "sobol",
            "case_count": 12,
            "parameters": [{"path": "monte_carlo.num_cases", "bounds": [8, 12]}],
        }
    )
    with pytest.raises(SweepValidationError, match="integer-valued"):
        expand_sweep_spec(spec, base_config=base)


def test_sobol_outputs_feed_existing_uq_estimator() -> None:
    from gncpost.sweep import SweepSpec, analyze_sobol_study
    from gncpost.uq import sobol_indices

    plan = load_and_expand_sweep(FIXTURE)
    spec = SweepSpec.from_dict(
        {
            "schema_version": 1,
            "base_config": FIXTURE,
            "method": "sobol",
            "seed": 42,
            "case_count": 32,
            "parameters": [
                {"path": "vehicle.launch_speed", "bounds": [800, 1000]},
                {"path": "guidance.nav_constant", "bounds": [3, 5]},
            ],
        }
    )
    sensitivity = expand_sweep_spec(spec, base_config=plan.cases[4].config)
    outputs = []
    for case in sensitivity.cases:
        speed = case.config["vehicle"]["launch_speed"]
        nav = case.config["guidance"]["nav_constant"]
        outputs.append({"miss_distance": speed / 1000.0 + 2.0 * nav})

    actual = analyze_sobol_study(sensitivity, outputs)
    expected = sobol_indices(
        lambda x: x[:, 0] / 1000.0 + 2.0 * x[:, 1],
        [(800, 1000), (3, 5)],
        ["vehicle.launch_speed", "guidance.nav_constant"],
        n_base=8,
        seed=42,
    )
    assert np.allclose(actual.first_order, expected.first_order)
    assert np.allclose(actual.total_order, expected.total_order)
    with pytest.raises(SweepValidationError, match="requires a method='sobol'"):
        analyze_sobol_study(plan, [{} for _ in plan.cases])


def test_study_registry_record_resume_and_complete_round_trip(tmp_path: Path) -> None:
    plan = load_and_expand_sweep(FIXTURE)
    with RunDB(":memory:") as db:
        cases = [
            StudyCase(c.index, c.seed, c.config, c.values, c.matrix, c.row) for c in plan.cases
        ]
        sid = db.record_study(
            spec=plan.spec,
            method=plan.method,
            seed=plan.seed,
            cases=cases,
            name="fixture",
            git="testgit",
        )
        assert db.get_study(sid).status == "running"
        claimed = db.claim_next_study_case(sid, owner="worker-0")
        assert claimed is not None and claimed.case_index == 0
        output, artifacts = _completion(tmp_path, 0)
        db.complete_study_case(
            sid,
            0,
            output,
            claim_token=claimed.claim_token or "",
            claim_generation=claimed.claim_generation,
            artifacts=artifacts,
        )
        assert db.load_study(sid)[0].status == "complete"

        pending = db.pending_study_cases(sid)
        assert [c.case_index for c in pending] == list(range(1, 9))
        fresh_id = db.record_study(
            spec=plan.spec,
            method=plan.method,
            seed=plan.seed,
            cases=cases,
            name="fixture",
            git="testgit",
        )
        assert fresh_id != sid
        assert [study.study_id for study in db.find_studies_by_spec_hash(plan.spec_hash)] == [
            fresh_id,
            sid,
        ]
        registry = db.list_runs(experiment_id=db.get_study(sid).experiment_id)
        assert len(registry) == 9
        assert {run.status for run in registry} == {"queued", "success"}
        assert all("doe" in run.tags and run.config_hash for run in registry)

        for c in pending:
            owner = f"worker-{c.case_index}"
            claimed = db.claim_next_study_case(sid, owner=owner)
            assert claimed is not None and claimed.case_index == c.case_index
            output, artifacts = _completion(tmp_path, c.case_index)
            db.complete_study_case(
                sid,
                c.case_index,
                output,
                claim_token=claimed.claim_token or "",
                claim_generation=claimed.claim_generation,
                artifacts=artifacts,
            )
        assert db.get_study(sid).status == "complete"
        completed_run = db.get_run(db.load_study(sid)[0].run_id or 0)
        assert {artifact.kind for artifact in completed_run.artifacts} == {
            "manifest",
            "result",
        }


def test_study_create_is_atomic_across_connections(tmp_path: Path) -> None:
    plan = load_and_expand_sweep(FIXTURE)
    cases = [StudyCase(c.index, c.seed, c.config, c.values, c.matrix, c.row) for c in plan.cases]
    db_path = tmp_path / "atomic.sqlite"
    barrier = Barrier(2)

    def create() -> int:
        with RunDB(db_path) as db:
            barrier.wait()
            return db.record_study(
                spec=plan.spec,
                method=plan.method,
                seed=plan.seed,
                cases=cases,
                git="testgit",
            )

    with ThreadPoolExecutor(max_workers=2) as pool:
        ids = list(pool.map(lambda _index: create(), range(2)))
    assert ids[0] != ids[1]
    with RunDB(db_path) as db:
        assert len(db.find_studies_by_spec_hash(plan.spec_hash)) == 2
        assert len(db.load_study(ids[0])) == len(cases)
        assert len(db.load_study(ids[1])) == len(cases)


def test_dirty_git_fingerprint_preserves_distinct_dirty_snapshots(tmp_path: Path) -> None:
    import subprocess

    repo = tmp_path / "repo"
    repo.mkdir()
    subprocess.run(["git", "init", "-q"], cwd=repo, check=True)
    subprocess.run(["git", "config", "user.email", "test@example.com"], cwd=repo, check=True)
    subprocess.run(["git", "config", "user.name", "Test"], cwd=repo, check=True)
    tracked = repo / "tracked.txt"
    tracked.write_text("initial\n")
    subprocess.run(["git", "add", "tracked.txt"], cwd=repo, check=True)
    subprocess.run(["git", "commit", "-qm", "initial"], cwd=repo, check=True)

    from gncpost.rundb import git_version

    clean = git_version(repo)
    tracked.write_text("dirty-one\n")
    dirty_one = git_version(repo)
    tracked.write_text("dirty-two\n")
    dirty_two = git_version(repo)
    (repo / "untracked.txt").write_text("extra\n")
    with_untracked = git_version(repo)
    assert clean != dirty_one != dirty_two != with_untracked
    assert "-dirty+" in dirty_one and "-dirty+" in dirty_two


def test_existing_study_validates_materialized_plan(tmp_path: Path) -> None:
    plan = load_and_expand_sweep(FIXTURE)
    cases = [StudyCase(c.index, c.seed, c.config, c.values, c.matrix, c.row) for c in plan.cases]
    db_path = tmp_path / "plan-check.sqlite"
    with RunDB(db_path) as db:
        study_id = db.record_study(
            spec=plan.spec, method=plan.method, seed=plan.seed, cases=cases, git="study-git"
        )
        changed = copy.deepcopy(cases[0].config)
        changed["vehicle"]["launch_speed"] = 999.0
        invalid_cases = [StudyCase(0, cases[0].seed, changed, cases[0].values), *cases[1:]]
        with pytest.raises(ValueError, match="materialized study cases"):
            db.resume_study(
                study_id,
                spec=plan.spec,
                method=plan.method,
                seed=plan.seed,
                cases=invalid_cases,
                git="study-git",
            )
        assert db.load_study(study_id)[0].config == cases[0].config
        with pytest.raises(ValueError, match="Git provenance"):
            db.resume_study(
                study_id,
                spec=plan.spec,
                method=plan.method,
                seed=plan.seed,
                cases=cases,
                git="different-revision",
            )


def test_missing_output_cannot_complete_study_case() -> None:
    plan = load_and_expand_sweep(FIXTURE)
    with RunDB(":memory:") as db:
        cases = [
            StudyCase(c.index, c.seed, c.config, c.values, c.matrix, c.row) for c in plan.cases
        ]
        study_id = db.record_study(spec=plan.spec, method=plan.method, seed=plan.seed, cases=cases)
        with pytest.raises(ValueError, match="require output"):
            db.complete_study_case(  # type: ignore[arg-type]
                study_id, 0, None, claim_token="token", claim_generation=1
            )
        assert db.load_study(study_id)[0].status == "pending"
        assert db.get_study(study_id).status == "running"


def test_completion_rejects_mismatched_nonfinite_and_header_only_output(
    tmp_path: Path,
) -> None:
    plan = load_and_expand_sweep(FIXTURE)
    cases = [StudyCase(c.index, c.seed, c.config, c.values, c.matrix, c.row) for c in plan.cases]
    with RunDB(":memory:") as db:
        study_id = db.record_study(spec=plan.spec, method=plan.method, seed=plan.seed, cases=cases)
        claim = db.claim_next_study_case(study_id, owner="worker")
        assert claim is not None and claim.claim_token is not None

        output, artifacts = _completion(tmp_path, 0)
        artifacts_by_kind = {item["kind"]: item for item in artifacts}
        manifest_path = Path(artifacts_by_kind["manifest"]["path"])
        original_manifest = json.loads(manifest_path.read_text())
        original_manifest["miss_distance"] = 9.0
        manifest_path.write_text(json.dumps(original_manifest))
        with pytest.raises(ValueError, match="does not match manifest"):
            db.complete_study_case(
                study_id,
                0,
                output,
                claim_token=claim.claim_token,
                claim_generation=claim.claim_generation,
                artifacts=artifacts,
            )

        original_manifest["miss_distance"] = float("nan")
        manifest_path.write_text(json.dumps(original_manifest))
        output["miss_distance"] = float("nan")
        with pytest.raises(ValueError, match="must be finite"):
            db.complete_study_case(
                study_id,
                0,
                output,
                claim_token=claim.claim_token,
                claim_generation=claim.claim_generation,
                artifacts=artifacts,
            )

        output, artifacts = _completion(tmp_path, 1)
        Path(next(item["path"] for item in artifacts if item["kind"] == "result")).write_text(
            "t,x,y,z\n"
        )
        with pytest.raises(ValueError, match="at least one data row"):
            db.complete_study_case(
                study_id,
                0,
                output,
                claim_token=claim.claim_token,
                claim_generation=claim.claim_generation,
                artifacts=artifacts,
            )
        assert db.load_study(study_id)[0].status == "claimed"


def test_completion_rejects_corrupt_nonfirst_csv_row(tmp_path: Path) -> None:
    plan = load_and_expand_sweep(FIXTURE)
    cases = [StudyCase(c.index, c.seed, c.config, c.values, c.matrix, c.row) for c in plan.cases]
    with RunDB(":memory:") as db:
        study_id = db.record_study(spec=plan.spec, method=plan.method, seed=plan.seed, cases=cases)
        claim = db.claim_next_study_case(study_id, owner="worker")
        assert claim is not None and claim.claim_token is not None
        output, artifacts = _completion(tmp_path, 0)
        result_path = Path(next(item["path"] for item in artifacts if item["kind"] == "result"))
        result_path.write_text("t,x,y,z\n0,1,2,3\n1,4,nan,6\n")
        with pytest.raises(ValueError, match="field y must be finite"):
            db.complete_study_case(
                study_id,
                0,
                output,
                claim_token=claim.claim_token,
                claim_generation=claim.claim_generation,
                artifacts=artifacts,
            )
        assert db.load_study(study_id)[0].status == "claimed"


def test_completion_requires_manifest_and_result_artifacts(tmp_path: Path) -> None:
    plan = load_and_expand_sweep(FIXTURE)
    cases = [StudyCase(c.index, c.seed, c.config, c.values, c.matrix, c.row) for c in plan.cases]
    with RunDB(":memory:") as db:
        study_id = db.record_study(spec=plan.spec, method=plan.method, seed=plan.seed, cases=cases)
        claim = db.claim_next_study_case(study_id, owner="worker")
        assert claim is not None and claim.claim_token is not None
        output = {"schema_version": 2, "miss_distance": 1.25, "intercept": True}
        with pytest.raises(ValueError, match="missing manifest, result artifacts"):
            db.complete_study_case(
                study_id,
                0,
                output,
                claim_token=claim.claim_token,
                claim_generation=claim.claim_generation,
                artifacts=[],
            )
        assert db.load_study(study_id)[0].status == "claimed"


def test_cross_connection_claims_never_select_same_case(tmp_path: Path) -> None:
    plan = load_and_expand_sweep(FIXTURE)
    cases = [StudyCase(c.index, c.seed, c.config, c.values, c.matrix, c.row) for c in plan.cases]
    db_path = tmp_path / "claims.sqlite"
    with RunDB(db_path) as db:
        study_id = db.record_study(spec=plan.spec, method=plan.method, seed=plan.seed, cases=cases)
    barrier = Barrier(2)

    def claim(owner: str) -> int | None:
        with RunDB(db_path) as db:
            barrier.wait()
            case = db.claim_next_study_case(study_id, owner=owner)
            return case.case_index if case is not None else None

    with ThreadPoolExecutor(max_workers=2) as pool:
        indexes = list(pool.map(claim, ("worker-a", "worker-b")))
    assert set(indexes) == {0, 1}


def test_study_case_claims_are_fenced_and_stale_claims_recover(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    import gncpost.rundb as rundb_module

    plan = load_and_expand_sweep(FIXTURE)
    cases = [StudyCase(c.index, c.seed, c.config, c.values, c.matrix, c.row) for c in plan.cases]
    with RunDB(":memory:") as db:
        study_id = db.record_study(spec=plan.spec, method=plan.method, seed=plan.seed, cases=cases)
        now = [1000.0]
        monkeypatch.setattr(rundb_module.time, "time", lambda: now[0])

        first = db.claim_next_study_case(study_id, owner="worker-a", lease_seconds=10)
        second = db.claim_next_study_case(study_id, owner="worker-b", lease_seconds=10)
        assert first is not None and first.case_index == 0
        assert second is not None and second.case_index == 1
        with pytest.raises(ValueError, match="claim is missing, stale"):
            db.complete_study_case(
                study_id,
                0,
                {"schema_version": 2, "miss_distance": 1.0, "intercept": True},
                claim_token=second.claim_token or "",
                claim_generation=second.claim_generation,
                artifacts=[],
            )

        now[0] = 1011.0
        assert db.recover_stale_study_claims(study_id) == 2
        reclaimed = db.claim_next_study_case(study_id, owner="worker-a", lease_seconds=10)
        assert reclaimed is not None and reclaimed.case_index == 0
        with pytest.raises(ValueError, match="claim is missing, stale"):
            db.complete_study_case(
                study_id,
                0,
                {"schema_version": 2, "miss_distance": 1.0, "intercept": True},
                claim_token=first.claim_token or "",
                claim_generation=first.claim_generation,
                artifacts=[],
            )
        output, artifacts = _completion(tmp_path, 0, 1.0)
        db.complete_study_case(
            study_id,
            0,
            output,
            claim_token=reclaimed.claim_token or "",
            claim_generation=reclaimed.claim_generation,
            artifacts=artifacts,
        )
        assert db.load_study(study_id)[0].status == "complete"


def test_invalid_study_is_rolled_back_without_partial_records() -> None:
    plan = load_and_expand_sweep(FIXTURE)
    valid = StudyCase(0, plan.cases[0].seed, plan.cases[0].config, {}, status="pending")
    duplicate = StudyCase(0, plan.cases[1].seed, plan.cases[1].config, {}, status="pending")
    with RunDB(":memory:") as db:
        with pytest.raises(ValueError, match="unique and contiguous"):
            db.record_study(
                spec=plan.spec,
                method=plan.method,
                seed=plan.seed,
                cases=[valid, duplicate],
            )
        assert db.find_studies_by_spec_hash(plan.spec_hash) == []


def test_schema_v2_uses_entities_result_artifact(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    from types import SimpleNamespace

    from gncpost import loaders
    from gncpost.sweep import execute_sweep

    base_path = Path("configs/entity_lifecycle.json")
    base = json.loads(base_path.read_text())
    spec = SweepSpec.from_dict(
        {
            "schema_version": 1,
            "name": "entity-position-grid",
            "base_config": str(base_path),
            "method": "grid",
            "seed": 11,
            "parameters": [
                {
                    "path": "entities.0.initial.position_m.0",
                    "unit": "m",
                    "levels": [900.0, 1000.0],
                }
            ],
            "case_count": 2,
            "resource_limits": {"max_cases": 2, "max_workers": 1},
        }
    )
    plan = expand_sweep_spec(spec, base_config=base)

    def fake_run_cli(config_path: Path, out_dir: Path, **_kwargs: object) -> Path:
        config = json.loads(config_path.read_text())
        (out_dir / "manifest.json").write_text(
            json.dumps(
                {
                    "schema_version": 2,
                    "scenario": config["scenario_id"],
                    "seed": config["seed"],
                    "miss_distance": 0.0,
                    "intercept": False,
                }
            )
        )
        (out_dir / "entities.csv").write_text(
            "t,entity_id,kind,model,pos_x_m,pos_y_m,pos_z_m,vel_x_mps,vel_y_mps,"
            "vel_z_mps,terminated\n0,entity,test,test,0,0,0,0,0,0,0\n"
        )
        (out_dir / "events.csv").write_text(
            "tick,time_s,sequence,type,entity_id,payload_code,payload_reason\n"
        )
        return out_dir

    monkeypatch.setattr(loaders, "run_cli", fake_run_cli)
    monkeypatch.setattr(
        loaders,
        "load_run",
        lambda path: SimpleNamespace(manifest=json.loads((path / "manifest.json").read_text())),
    )
    db, study_id, outputs = execute_sweep(
        plan,
        tmp_path / "runs",
        db_path=tmp_path / "studies.sqlite",
        cli_path=Path("unused"),
    )
    try:
        assert len(outputs) == 2
        runs = db.list_runs(experiment_id=db.get_study(study_id).experiment_id)
        artifact_names = [{Path(artifact.path).name for artifact in run.artifacts} for run in runs]
        assert all({"entities.csv", "events.csv"} <= names for names in artifact_names)
        assert all(run.config_schema_version == 2 for run in runs)
        assert all(run.scenario == "entity_lifecycle" for run in runs)
        assert (
            len(
                db.list_runs(
                    experiment_id=db.get_study(study_id).experiment_id, scenario="entity_lifecycle"
                )
            )
            == 2
        )
    finally:
        db.close()


def test_execute_resumes_pending_cases_and_returns_complete_outputs(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    from types import SimpleNamespace

    from gncpost import loaders
    from gncpost.sweep import execute_sweep

    plan = load_and_expand_sweep(FIXTURE)
    invalid_db_path = tmp_path / "invalid.sqlite"
    with pytest.raises(SweepValidationError, match="resource_limits.max_workers"):
        execute_sweep(plan, tmp_path / "invalid", db_path=invalid_db_path, workers=3)
    assert not invalid_db_path.exists()

    db_path = tmp_path / "studies.sqlite"
    cases = [StudyCase(c.index, c.seed, c.config, c.values, c.matrix, c.row) for c in plan.cases]
    with RunDB(db_path) as seeded_db:
        study_id = seeded_db.record_study(
            spec=plan.spec,
            method=plan.method,
            seed=plan.seed,
            cases=cases,
        )
        for case in cases[:3]:
            owner = f"seed-{case.case_index}"
            claimed = seeded_db.claim_next_study_case(study_id, owner=owner)
            assert claimed is not None and claimed.case_index == case.case_index
            output, artifacts = _completion(
                tmp_path, case.case_index, float(case.values["vehicle.launch_speed"])
            )
            seeded_db.complete_study_case(
                study_id,
                case.case_index,
                output,
                claim_token=claimed.claim_token or "",
                claim_generation=claimed.claim_generation,
                artifacts=artifacts,
            )

    calls: list[int] = []

    def fake_run_cli(config_path: Path, out_dir: Path, **kwargs: object) -> Path:
        config = json.loads(config_path.read_text())
        calls.append(int(config["seed"]))
        (out_dir / "manifest.json").write_text(
            json.dumps(
                {
                    "schema_version": 1,
                    "miss_distance": float(config["vehicle"]["launch_speed"]),
                    "intercept": False,
                }
            )
        )
        (out_dir / "vehicle.csv").write_text("t,x,y,z\n0,0,0,0\n")
        return out_dir

    monkeypatch.setattr(loaders, "run_cli", fake_run_cli)
    monkeypatch.setattr(
        loaders,
        "load_run",
        lambda path: SimpleNamespace(manifest=json.loads((path / "manifest.json").read_text())),
    )

    returned_db, returned_id, outputs = execute_sweep(
        plan,
        tmp_path / "runs",
        db_path=db_path,
        cli_path=Path("unused"),
        workers=2,
        resume_study_id=study_id,
    )
    try:
        assert returned_id == study_id
        assert len(calls) == 6
        assert [case.status for case in returned_db.load_study(study_id)] == ["complete"] * 9
        assert [output["miss_distance"] for output in outputs] == [
            float(case.config["vehicle"]["launch_speed"]) for case in plan.cases
        ]
    finally:
        returned_db.close()

    monkeypatch.setattr(loaders, "run_cli", lambda *_args, **_kwargs: pytest.fail("reran case"))
    second_db, second_id, second_outputs = execute_sweep(
        plan,
        tmp_path / "runs",
        db_path=db_path,
        cli_path=Path("unused"),
        workers=1,
        resume_study_id=study_id,
    )
    second_db.close()
    assert second_id == study_id
    assert second_outputs == outputs
