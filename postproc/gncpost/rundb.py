"""SQLite registry for individual runs, experiments, and Monte-Carlo campaigns.

The original campaign tables remain the storage format for case metrics and the CSV-compatible
``summary.csv`` analysis workflow. Additive run/experiment tables index every execution by normalized
configuration, source provenance, tags, status, and external artifacts without storing telemetry
blobs or deduplicating executions. The implementation uses only stdlib ``sqlite3`` and is suitable
for native CLI batches and columnar Python SDK results.

Typical campaign use::

    from gncpost.rundb import RunDB

    db = RunDB("runs/campaigns.db")
    cid = db.record_campaign(
        config=cfg_dict, seed=12345, scenario="homing", model="3dof",
        cases=mc_rows, wall_time_s=3.4, num_workers=8,
    )
    summary = db.load_summary(cid)          # -> pandas DataFrame, same cols as summary.csv
    stats = compute_stats(summary)          # reuse the existing CEP analysis
"""

from __future__ import annotations

import argparse
import hashlib
import json
import sqlite3
import subprocess
import time
from collections.abc import Iterable, Iterator, Mapping, Sequence
from contextlib import contextmanager
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any

import pandas as pd

__all__ = [
    "ArtifactRef",
    "CaseRow",
    "CampaignMeta",
    "ExperimentMeta",
    "RunMeta",
    "RunDB",
    "artifact_hash",
    "config_hash",
    "git_version",
    "normalized_config",
    "cases_from_summary",
    "cases_from_monte_carlo",
    "record_summary_dir",
]

# Bump only if the table shape changes (a migration would key off this).
SCHEMA_VERSION = 2


@dataclass(frozen=True)
class CaseRow:
    """One Monte-Carlo case result (units in names per AGENTS.md)."""

    case_index: int
    seed: int
    miss_distance_m: float
    intercept_time_s: float
    intercept: bool


@dataclass(frozen=True)
class CampaignMeta:
    """Campaign-level metadata + provenance read back from the DB."""

    campaign_id: int
    scenario: str
    model: str
    seed: int
    num_cases: int
    num_workers: int
    config_hash: str
    git_version: str
    wall_time_s: float
    created_utc: str
    intercepts: int
    p_kill: float


@dataclass(frozen=True)
class ExperimentMeta:
    """A named group of related executions and its specification."""

    experiment_id: int
    name: str
    description: str
    spec: dict[str, Any]
    created_utc: str
    tags: tuple[str, ...]


@dataclass(frozen=True)
class ArtifactRef:
    """A content-addressed reference to an output artifact."""

    artifact_id: int = 0
    run_id: int = 0
    kind: str = "file"
    path: str = ""
    sha256: str | None = None
    size_bytes: int | None = None


@dataclass(frozen=True)
class RunMeta:
    """One execution (single run or Monte-Carlo campaign) in the registry."""

    run_id: int
    experiment_id: int | None
    kind: str
    name: str | None
    scenario: str
    model: str
    model_tier: str | None
    seed: int
    config_hash: str
    git_revision: str
    git_dirty: bool
    git_version: str
    config_schema_version: int
    status: str
    created_utc: str
    completed_utc: str | None
    campaign_id: int | None
    tags: tuple[str, ...]
    artifacts: tuple[ArtifactRef, ...]


# --------------------------------------------------------------------------------------
# Provenance helpers
# --------------------------------------------------------------------------------------


def config_hash(config: Mapping[str, Any] | str) -> str:
    """Stable SHA-256 of a config.

    A ``dict`` is canonicalized (sorted keys, compact separators) before hashing so two equal configs
    hash identically regardless of key order; a JSON ``str`` is re-parsed and canonicalized the same
    way, so the CLI's config text and the SDK's dict produce the same hash for the same content.
    """
    return hashlib.sha256(normalized_config(config).encode("utf-8")).hexdigest()


def normalized_config(config: Mapping[str, Any] | str) -> str:
    """Canonical JSON text used by registry records and content hashes."""

    obj = json.loads(config) if isinstance(config, str) else dict(config)
    return json.dumps(obj, sort_keys=True, separators=(",", ":"))


def artifact_hash(path: str | Path) -> str:
    """SHA-256 a local artifact without duplicating it in SQLite."""

    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def git_version(repo_root: Path | None = None) -> str:
    """Best-effort ``git describe`` (or short SHA) of the working tree; ``"unknown"`` if unavailable.

    Appended with ``-dirty`` when the tree has uncommitted changes, so a recorded campaign cannot
    silently claim a clean revision it did not run under.
    """
    cwd = str(repo_root) if repo_root is not None else None
    try:
        sha = subprocess.run(
            ["git", "rev-parse", "--short", "HEAD"],
            cwd=cwd,
            capture_output=True,
            text=True,
            timeout=5,
        )
        if sha.returncode != 0:
            return "unknown"
        version = sha.stdout.strip()
        dirty = subprocess.run(
            ["git", "status", "--porcelain"],
            cwd=cwd,
            capture_output=True,
            text=True,
            timeout=5,
        )
        if dirty.returncode == 0 and dirty.stdout.strip():
            version += "-dirty"
        return version
    except (OSError, subprocess.SubprocessError):
        return "unknown"


def cases_from_summary(summary: pd.DataFrame) -> list[CaseRow]:
    """Convert a ``summary.csv`` DataFrame (case,seed,miss_distance,intercept_time,intercept) to rows."""
    rows: list[CaseRow] = []
    inter = summary.get("intercept")
    for i, (_, r) in enumerate(summary.iterrows()):
        flag = False
        if inter is not None:
            v = r["intercept"]
            flag = str(v).strip().lower() in ("1", "true", "yes") if isinstance(v, str) else bool(v)
        rows.append(
            CaseRow(
                case_index=int(r.get("case", i)),
                seed=int(r["seed"]),
                miss_distance_m=float(r["miss_distance"]),
                intercept_time_s=float(r["intercept_time"]),
                intercept=flag,
            )
        )
    return rows


def cases_from_monte_carlo(result: Mapping[str, Any]) -> list[CaseRow]:
    """Convert a Python SDK ``monte_carlo`` result into registry rows."""

    columns = ("index", "seed", "miss_distance", "intercept_time", "intercept")
    missing = [name for name in columns if name not in result]
    if missing:
        raise ValueError(f"Monte-Carlo result is missing columns: {', '.join(missing)}")
    lengths = {len(result[name]) for name in columns}
    if len(lengths) != 1:
        raise ValueError("Monte-Carlo result columns must have equal lengths")
    return [
        CaseRow(
            case_index=int(result["index"][i]),
            seed=int(result["seed"][i]),
            miss_distance_m=float(result["miss_distance"][i]),
            intercept_time_s=float(result["intercept_time"][i]),
            intercept=bool(result["intercept"][i]),
        )
        for i in range(len(result["index"]))
    ]


# --------------------------------------------------------------------------------------
# The database
# --------------------------------------------------------------------------------------

_SCHEMA = """
CREATE TABLE IF NOT EXISTS campaigns (
    campaign_id  INTEGER PRIMARY KEY AUTOINCREMENT,
    scenario     TEXT    NOT NULL,
    model        TEXT    NOT NULL,
    seed         TEXT    NOT NULL,   -- uint64 master seed stored as text (exceeds signed-64 range)
    num_cases    INTEGER NOT NULL,
    num_workers  INTEGER NOT NULL,
    config_hash  TEXT    NOT NULL,
    git_version  TEXT    NOT NULL,
    config_json  TEXT    NOT NULL,
    wall_time_s  REAL    NOT NULL,
    created_utc  TEXT    NOT NULL,
    schema_version INTEGER NOT NULL
);
CREATE TABLE IF NOT EXISTS cases (
    campaign_id      INTEGER NOT NULL REFERENCES campaigns(campaign_id) ON DELETE CASCADE,
    case_index       INTEGER NOT NULL,
    seed             TEXT    NOT NULL,  -- uint64 per-case seed stored as text (full precision)
    miss_distance_m  REAL    NOT NULL,
    intercept_time_s REAL    NOT NULL,
    intercept        INTEGER NOT NULL,
    PRIMARY KEY (campaign_id, case_index)
);
CREATE INDEX IF NOT EXISTS idx_cases_campaign ON cases(campaign_id);
CREATE INDEX IF NOT EXISTS idx_campaigns_hash ON campaigns(config_hash);

CREATE TABLE IF NOT EXISTS schema_migrations (
    version      INTEGER PRIMARY KEY,
    applied_utc  TEXT NOT NULL
);
CREATE TABLE IF NOT EXISTS experiments (
    experiment_id INTEGER PRIMARY KEY AUTOINCREMENT,
    name          TEXT NOT NULL UNIQUE,
    description   TEXT NOT NULL DEFAULT '',
    spec_json     TEXT NOT NULL DEFAULT '{}',
    created_utc   TEXT NOT NULL
);
CREATE TABLE IF NOT EXISTS experiment_tags (
    experiment_id INTEGER NOT NULL REFERENCES experiments(experiment_id) ON DELETE CASCADE,
    tag           TEXT NOT NULL,
    PRIMARY KEY (experiment_id, tag)
);
CREATE TABLE IF NOT EXISTS runs (
    run_id               INTEGER PRIMARY KEY AUTOINCREMENT,
    experiment_id        INTEGER REFERENCES experiments(experiment_id) ON DELETE SET NULL,
    campaign_id          INTEGER REFERENCES campaigns(campaign_id) ON DELETE CASCADE,
    kind                 TEXT NOT NULL,
    name                 TEXT,
    scenario             TEXT NOT NULL,
    model                TEXT NOT NULL,
    model_tier           TEXT,
    seed                 TEXT NOT NULL,
    config_hash          TEXT NOT NULL,
    git_revision         TEXT NOT NULL,
    git_dirty            INTEGER NOT NULL,
    git_version          TEXT NOT NULL,
    config_json          TEXT NOT NULL,
    config_schema_version INTEGER NOT NULL,
    status               TEXT NOT NULL,
    created_utc          TEXT NOT NULL,
    completed_utc        TEXT,
    schema_version       INTEGER NOT NULL
);
CREATE TABLE IF NOT EXISTS run_tags (
    run_id INTEGER NOT NULL REFERENCES runs(run_id) ON DELETE CASCADE,
    tag    TEXT NOT NULL,
    PRIMARY KEY (run_id, tag)
);
CREATE TABLE IF NOT EXISTS artifacts (
    artifact_id INTEGER PRIMARY KEY AUTOINCREMENT,
    run_id      INTEGER NOT NULL REFERENCES runs(run_id) ON DELETE CASCADE,
    kind        TEXT NOT NULL,
    path        TEXT NOT NULL,
    sha256      TEXT,
    size_bytes  INTEGER
);
CREATE INDEX IF NOT EXISTS idx_runs_experiment ON runs(experiment_id);
CREATE INDEX IF NOT EXISTS idx_runs_hash ON runs(config_hash);
CREATE INDEX IF NOT EXISTS idx_runs_status ON runs(status);
CREATE INDEX IF NOT EXISTS idx_runs_campaign ON runs(campaign_id);
CREATE INDEX IF NOT EXISTS idx_run_tags_tag ON run_tags(tag);
CREATE INDEX IF NOT EXISTS idx_artifacts_run ON artifacts(run_id);
CREATE INDEX IF NOT EXISTS idx_artifacts_hash ON artifacts(sha256);
"""


class RunDB:
    """A SQLite-backed campaign store. Pass ``":memory:"`` for an ephemeral DB (tests)."""

    def __init__(self, path: str | Path = ":memory:") -> None:
        self.path = str(path)
        if self.path != ":memory:":
            Path(self.path).parent.mkdir(parents=True, exist_ok=True)
        # check_same_thread=False is safe here: we never share a connection across threads, but it
        # lets a caller hand the DB to a worker that wrote the campaign on another thread.
        self._conn = sqlite3.connect(self.path, check_same_thread=False)
        self._conn.row_factory = sqlite3.Row
        self._transaction_depth = 0
        self._savepoint_counter = 0
        self._conn.execute("PRAGMA foreign_keys = ON")
        self._conn.executescript(_SCHEMA)
        self._migrate()
        self._conn.commit()

    def close(self) -> None:
        self._conn.close()

    def __enter__(self) -> RunDB:
        return self

    def __exit__(self, *exc: object) -> None:
        self.close()

    def _commit(self) -> None:
        if self._transaction_depth == 0:
            self._conn.commit()

    def _rollback(self) -> None:
        if self._transaction_depth == 0:
            self._conn.rollback()

    @contextmanager
    def transaction(self) -> Iterator[RunDB]:
        """Atomically group multiple registry writes using a SQLite savepoint.

        Public write methods detect an active transaction and defer their normal commit, allowing a
        caller to register an experiment, runs, artifacts, and tags as one recoverable unit.
        """

        self._savepoint_counter += 1
        savepoint = f"rundb_{self._savepoint_counter}"
        self._conn.execute(f"SAVEPOINT {savepoint}")
        self._transaction_depth += 1
        succeeded = False
        try:
            yield self
            self._conn.execute(f"RELEASE SAVEPOINT {savepoint}")
            succeeded = True
        except BaseException:
            self._conn.execute(f"ROLLBACK TO SAVEPOINT {savepoint}")
            self._conn.execute(f"RELEASE SAVEPOINT {savepoint}")
            raise
        finally:
            self._transaction_depth -= 1
        if succeeded:
            self._commit()

    def _migrate(self) -> None:
        created = self._created_utc()
        self._conn.execute(
            "INSERT OR IGNORE INTO schema_migrations(version, applied_utc) VALUES (?, ?)",
            (SCHEMA_VERSION, created),
        )
        legacy = self._conn.execute(
            "SELECT campaign_id, scenario, model, seed, config_hash, git_version, config_json, "
            "created_utc FROM campaigns"
        ).fetchall()
        for row in legacy:
            if self._conn.execute(
                "SELECT 1 FROM runs WHERE campaign_id = ?", (row["campaign_id"],)
            ).fetchone():
                continue
            try:
                config_obj = json.loads(row["config_json"])
            except (TypeError, json.JSONDecodeError):
                config_obj = {}
            revision, dirty = self._split_git_version(str(row["git_version"]))
            tier = config_obj.get("tier") if isinstance(config_obj, dict) else None
            cfg_schema = (
                int(config_obj.get("schema_version", 1)) if isinstance(config_obj, dict) else 1
            )
            self._conn.execute(
                "INSERT INTO runs (experiment_id,campaign_id,kind,name,scenario,model,model_tier,seed,"
                "config_hash,git_revision,git_dirty,git_version,config_json,config_schema_version,status,"
                "created_utc,completed_utc,schema_version) VALUES (?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?)",
                (
                    None,
                    int(row["campaign_id"]),
                    "campaign",
                    None,
                    str(row["scenario"]),
                    str(row["model"]),
                    tier,
                    str(row["seed"]),
                    str(row["config_hash"]),
                    revision,
                    1 if dirty else 0,
                    str(row["git_version"]),
                    json.dumps(config_obj, sort_keys=True, separators=(",", ":")),
                    cfg_schema,
                    "success",
                    str(row["created_utc"]),
                    str(row["created_utc"]),
                    SCHEMA_VERSION,
                ),
            )
        self._conn.execute(f"PRAGMA user_version = {int(SCHEMA_VERSION)}")

    def _require_experiment(self, experiment_id: int) -> None:
        if not self._conn.execute(
            "SELECT 1 FROM experiments WHERE experiment_id = ?", (int(experiment_id),)
        ).fetchone():
            raise KeyError(f"no experiment with id {experiment_id}")

    @staticmethod
    def _split_git_version(git_version: str) -> tuple[str, bool]:
        return (git_version[:-6], True) if git_version.endswith("-dirty") else (git_version, False)

    @staticmethod
    def _created_utc() -> str:
        return time.strftime("%Y-%m-%dT%H:%M:%S+00:00", time.gmtime())

    @staticmethod
    def _normalize_status(status: str) -> str:
        value = str(status).strip().lower()
        if not value:
            raise ValueError("run status must not be empty")
        return value

    def _normalize_tags(self, tags: Iterable[str] | None) -> tuple[str, ...]:
        if tags is None:
            return ()
        return tuple(sorted({str(tag).strip() for tag in tags if str(tag).strip()}))

    @staticmethod
    def _normalize_sha256(sha256: Any) -> str | None:
        if sha256 is None:
            return None
        value = str(sha256).strip().lower()
        if len(value) != 64 or any(c not in "0123456789abcdef" for c in value):
            raise ValueError("artifact sha256 must be 64 hexadecimal characters")
        return value

    @staticmethod
    def _normalize_artifact_size(size_bytes: Any) -> int | None:
        if size_bytes is None:
            return None
        if isinstance(size_bytes, bool) or (
            isinstance(size_bytes, float) and not size_bytes.is_integer()
        ):
            raise ValueError("artifact size_bytes must be an integer")
        try:
            value = int(size_bytes)
        except (TypeError, ValueError) as exc:
            raise ValueError("artifact size_bytes must be an integer") from exc
        if value < 0:
            raise ValueError("artifact size_bytes must be non-negative")
        return value

    @classmethod
    def _normalize_artifact_metadata(
        cls,
        kind: Any,
        path: Any,
        sha256: Any = None,
        size_bytes: Any = None,
    ) -> tuple[str, str, str | None, int | None]:
        normalized_kind = str(kind or "file").strip()
        normalized_path = str(path or "").strip()
        if not normalized_kind:
            raise ValueError("artifact kind must not be empty")
        if not normalized_path:
            raise ValueError("artifact path must not be empty")

        normalized_sha = cls._normalize_sha256(sha256)
        normalized_size = cls._normalize_artifact_size(size_bytes)

        artifact_path = Path(normalized_path)
        if artifact_path.is_file():
            actual_sha = artifact_hash(artifact_path)
            actual_size = artifact_path.stat().st_size
            if normalized_sha is not None and normalized_sha != actual_sha:
                raise ValueError("artifact sha256 does not match existing file")
            if normalized_size is not None and normalized_size != actual_size:
                raise ValueError("artifact size_bytes does not match existing file")
            normalized_sha = actual_sha
            normalized_size = actual_size

        return normalized_kind, normalized_path, normalized_sha, normalized_size

    def _normalize_artifacts(
        self,
        run_id: int,
        artifacts: Iterable[ArtifactRef | Mapping[str, Any] | str] | None,
    ) -> None:
        if artifacts is None:
            return
        for item in artifacts:
            kind, path, sha256, size_bytes = "file", "", None, None
            if isinstance(item, ArtifactRef):
                kind, path, sha256, size_bytes = item.kind, item.path, item.sha256, item.size_bytes
            elif isinstance(item, str):
                path = item
            elif isinstance(item, Mapping):
                kind = item.get("kind", "file")
                path = item.get("path", item.get("name", ""))
                sha256 = item.get("sha256", item.get("sha", item.get("hash")))
                size_bytes = item.get("size_bytes")
            else:
                raise TypeError("artifacts must contain paths, mappings, or ArtifactRef values")
            metadata = self._normalize_artifact_metadata(kind, path, sha256, size_bytes)
            self._conn.execute(
                "INSERT INTO artifacts(run_id,kind,path,sha256,size_bytes) VALUES (?,?,?,?,?)",
                (run_id, *metadata),
            )

    def _insert_run_uncommitted(
        self,
        *,
        experiment_id: int | None,
        campaign_id: int | None,
        kind: str,
        name: str | None,
        scenario: str,
        model: str,
        model_tier: str | None,
        seed: int,
        config_obj: Mapping[str, Any],
        git_version: str,
        status: str,
        tags: Iterable[str] | None,
        artifacts: Iterable[ArtifactRef | Mapping[str, Any] | str] | None,
    ) -> int:
        if experiment_id is not None:
            self._require_experiment(experiment_id)
        status = self._normalize_status(status)
        chash = config_hash(config_obj)
        cfg_text = normalized_config(config_obj)
        revision, dirty = self._split_git_version(git_version)
        cfg_schema = int(config_obj.get("schema_version", 1))
        created = self._created_utc()
        cur = self._conn.execute(
            "INSERT INTO runs (experiment_id,campaign_id,kind,name,scenario,model,model_tier,seed,"
            "config_hash,git_revision,git_dirty,git_version,config_json,config_schema_version,status,"
            "created_utc,completed_utc,schema_version) VALUES (?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?)",
            (
                experiment_id,
                campaign_id,
                kind,
                name,
                scenario,
                model,
                model_tier,
                str(int(seed)),
                chash,
                revision,
                1 if dirty else 0,
                git_version,
                cfg_text,
                cfg_schema,
                status,
                created,
                None if status in ("pending", "queued", "running") else created,
                SCHEMA_VERSION,
            ),
        )
        run_id = int(cur.lastrowid or 0)
        for tag in self._normalize_tags(tags):
            self._conn.execute("INSERT INTO run_tags(run_id,tag) VALUES (?,?)", (run_id, tag))
        self._normalize_artifacts(run_id, artifacts)
        return run_id

    def create_experiment(
        self,
        name: str,
        *,
        description: str = "",
        spec: Mapping[str, Any] | str | None = None,
        tags: Iterable[str] | None = None,
    ) -> int:
        name = str(name).strip()
        if not name:
            raise ValueError("experiment name must not be empty")
        spec_obj = json.loads(spec) if isinstance(spec, str) else dict(spec or {})
        spec_text = normalized_config(spec_obj)
        description_text = str(description)
        normalized_tags = self._normalize_tags(tags)
        created = self._created_utc()
        with self.transaction():
            insert = self._conn.execute(
                "INSERT OR IGNORE INTO experiments(name,description,spec_json,created_utc) "
                "VALUES (?,?,?,?)",
                (name, description_text, spec_text, created),
            )
            inserted = insert.rowcount == 1
            row = self._conn.execute(
                "SELECT experiment_id, description, spec_json FROM experiments WHERE name = ?",
                (name,),
            ).fetchone()
            experiment_id = int(row["experiment_id"])
            existing_tags = tuple(
                tag_row[0]
                for tag_row in self._conn.execute(
                    "SELECT tag FROM experiment_tags WHERE experiment_id = ? ORDER BY tag",
                    (experiment_id,),
                ).fetchall()
            )
            if not inserted and (
                str(row["description"]) != description_text
                or normalized_config(json.loads(str(row["spec_json"]))) != spec_text
                or existing_tags != normalized_tags
            ):
                raise ValueError(f"experiment name {name!r} already exists with different metadata")
            self._conn.executemany(
                "INSERT OR IGNORE INTO experiment_tags(experiment_id,tag) VALUES (?,?)",
                [(experiment_id, tag) for tag in normalized_tags],
            )
            return experiment_id

    def record_run(
        self,
        *,
        config: Mapping[str, Any] | str,
        seed: int,
        scenario: str,
        model: str,
        experiment_id: int | None = None,
        kind: str = "single",
        name: str | None = None,
        tier: str | None = None,
        model_tier: str | None = None,
        git: str | None = None,
        repo_root: Path | None = None,
        status: str = "success",
        tags: Iterable[str] | None = None,
        artifacts: Iterable[ArtifactRef | Mapping[str, Any] | str] | None = None,
    ) -> int:
        config_obj = json.loads(config) if isinstance(config, str) else dict(config)
        gv = git if git is not None else git_version(repo_root)
        with self.transaction():
            return self._insert_run_uncommitted(
                experiment_id=experiment_id,
                campaign_id=None,
                kind=kind,
                name=name,
                scenario=scenario,
                model=model,
                model_tier=(model_tier if model_tier is not None else tier),
                seed=seed,
                config_obj=config_obj,
                git_version=gv,
                status=status,
                tags=tags,
                artifacts=artifacts,
            )

    register_run = record_run
    register_experiment = create_experiment

    def record_campaign(
        self,
        *,
        config: Mapping[str, Any] | str,
        seed: int,
        scenario: str,
        model: str,
        cases: Iterable[CaseRow],
        wall_time_s: float = 0.0,
        num_workers: int = 1,
        git: str | None = None,
        repo_root: Path | None = None,
        experiment_id: int | None = None,
        name: str | None = None,
        tags: Iterable[str] | None = None,
        tier: str | None = None,
        model_tier: str | None = None,
        status: str = "success",
        artifacts: Iterable[ArtifactRef | Mapping[str, Any] | str] | None = None,
    ) -> int:
        """Insert a campaign + its per-case rows; returns the new ``campaign_id``.

        ``config`` supplies both the stored canonical config text and the provenance ``config_hash``.
        ``git`` overrides the auto-detected ``git_version`` (handy for tests / deterministic records).
        """
        case_list = list(cases)
        chash = config_hash(config)
        config_obj = json.loads(config) if isinstance(config, str) else dict(config)
        cfg_text = normalized_config(config_obj)
        gv = git if git is not None else git_version(repo_root)
        created = self._created_utc()
        with self.transaction():
            if experiment_id is not None:
                self._require_experiment(experiment_id)
            cur = self._conn.execute(
                "INSERT INTO campaigns (scenario, model, seed, num_cases, num_workers, config_hash, "
                "git_version, config_json, wall_time_s, created_utc, schema_version) "
                "VALUES (?,?,?,?,?,?,?,?,?,?,?)",
                (
                    scenario,
                    model,
                    str(int(seed)),
                    len(case_list),
                    int(num_workers),
                    chash,
                    gv,
                    cfg_text,
                    float(wall_time_s),
                    created,
                    SCHEMA_VERSION,
                ),
            )
            campaign_id = int(cur.lastrowid or 0)
            cur.executemany(
                "INSERT INTO cases (campaign_id, case_index, seed, miss_distance_m, intercept_time_s, "
                "intercept) VALUES (?,?,?,?,?,?)",
                [
                    (
                        campaign_id,
                        c.case_index,
                        str(int(c.seed)),
                        float(c.miss_distance_m),
                        float(c.intercept_time_s),
                        1 if c.intercept else 0,
                    )
                    for c in case_list
                ],
            )
            self._insert_run_uncommitted(
                experiment_id=experiment_id,
                campaign_id=campaign_id,
                kind="campaign",
                name=name,
                scenario=scenario,
                model=model,
                model_tier=(model_tier if model_tier is not None else tier),
                seed=seed,
                config_obj=config_obj,
                git_version=gv,
                status=status,
                tags=tags,
                artifacts=artifacts,
            )
            return campaign_id

    def record_monte_carlo(
        self,
        *,
        result: Mapping[str, Any],
        config: Mapping[str, Any] | str,
        seed: int,
        scenario: str,
        model: str,
        wall_time_s: float = 0.0,
        num_workers: int = 1,
        **kwargs: Any,
    ) -> int:
        """Record the columnar result returned by the Python SDK's ``monte_carlo`` API."""

        return self.record_campaign(
            config=config,
            seed=seed,
            scenario=scenario,
            model=model,
            cases=cases_from_monte_carlo(result),
            wall_time_s=wall_time_s,
            num_workers=num_workers,
            **kwargs,
        )

    def get_experiment(self, experiment_id: int) -> ExperimentMeta:
        row = self._conn.execute(
            "SELECT * FROM experiments WHERE experiment_id = ?", (int(experiment_id),)
        ).fetchone()
        if row is None:
            raise KeyError(f"no experiment with id {experiment_id}")
        tags = tuple(
            r[0]
            for r in self._conn.execute(
                "SELECT tag FROM experiment_tags WHERE experiment_id = ? ORDER BY tag",
                (int(experiment_id),),
            ).fetchall()
        )
        return ExperimentMeta(
            experiment_id=int(row["experiment_id"]),
            name=str(row["name"]),
            description=str(row["description"]),
            spec=json.loads(row["spec_json"]),
            created_utc=str(row["created_utc"]),
            tags=tags,
        )

    def list_experiments(
        self,
        *,
        tags: Iterable[str] | None = None,
        name: str | None = None,
    ) -> list[ExperimentMeta]:
        clauses: list[str] = []
        params: list[Any] = []
        if name is not None:
            clauses.append("experiments.name = ?")
            params.append(str(name))
        wanted = self._normalize_tags(tags)
        if wanted:
            placeholders = ",".join("?" for _ in wanted)
            clauses.append(
                "experiments.experiment_id IN (SELECT et.experiment_id FROM experiment_tags et "
                "WHERE et.tag IN (" + placeholders + ") GROUP BY et.experiment_id "
                "HAVING COUNT(DISTINCT et.tag) = ?)"
            )
            params.extend(wanted)
            params.append(len(wanted))
        where = " WHERE " + " AND ".join(clauses) if clauses else ""
        rows = self._conn.execute(
            "SELECT experiment_id FROM experiments" + where + " ORDER BY experiment_id DESC",
            tuple(params),
        ).fetchall()
        return [self.get_experiment(int(row["experiment_id"])) for row in rows]

    def get_run(self, run_id: int) -> RunMeta:
        row = self._conn.execute("SELECT * FROM runs WHERE run_id = ?", (int(run_id),)).fetchone()
        if row is None:
            raise KeyError(f"no run with id {run_id}")
        tags = tuple(
            r[0]
            for r in self._conn.execute(
                "SELECT tag FROM run_tags WHERE run_id = ? ORDER BY tag", (int(run_id),)
            ).fetchall()
        )
        artifacts = tuple(
            ArtifactRef(
                artifact_id=int(a["artifact_id"]),
                run_id=int(a["run_id"]),
                kind=str(a["kind"]),
                path=str(a["path"]),
                sha256=a["sha256"],
                size_bytes=int(a["size_bytes"]) if a["size_bytes"] is not None else None,
            )
            for a in self._conn.execute(
                "SELECT * FROM artifacts WHERE run_id = ? ORDER BY artifact_id", (int(run_id),)
            ).fetchall()
        )
        return RunMeta(
            run_id=int(row["run_id"]),
            experiment_id=int(row["experiment_id"]) if row["experiment_id"] is not None else None,
            kind=str(row["kind"]),
            name=row["name"],
            scenario=str(row["scenario"]),
            model=str(row["model"]),
            model_tier=row["model_tier"],
            seed=int(row["seed"]),
            config_hash=str(row["config_hash"]),
            git_revision=str(row["git_revision"]),
            git_dirty=bool(row["git_dirty"]),
            git_version=str(row["git_version"]),
            config_schema_version=int(row["config_schema_version"]),
            status=str(row["status"]),
            created_utc=str(row["created_utc"]),
            completed_utc=row["completed_utc"],
            campaign_id=int(row["campaign_id"]) if row["campaign_id"] is not None else None,
            tags=tags,
            artifacts=artifacts,
        )

    def list_runs(
        self,
        *,
        experiment_id: int | None = None,
        tags: Iterable[str] | None = None,
        config_hash: str | None = None,
        status: str | None = None,
        scenario: str | None = None,
        model: str | None = None,
        kind: str | None = None,
        model_tier: str | None = None,
        git_dirty: bool | None = None,
    ) -> list[RunMeta]:
        clauses: list[str] = []
        params: list[Any] = []
        if experiment_id is not None:
            clauses.append("runs.experiment_id = ?")
            params.append(int(experiment_id))
        if config_hash is not None:
            clauses.append("runs.config_hash = ?")
            params.append(str(config_hash))
        if status is not None:
            clauses.append("runs.status = ?")
            params.append(self._normalize_status(status))
        for column, value in (
            ("scenario", scenario),
            ("model", model),
            ("kind", kind),
            ("model_tier", model_tier),
        ):
            if value is not None:
                clauses.append(f"runs.{column} = ?")
                params.append(str(value))
        if git_dirty is not None:
            clauses.append("runs.git_dirty = ?")
            params.append(1 if git_dirty else 0)
        wanted = self._normalize_tags(tags)
        if wanted:
            placeholders = ",".join("?" for _ in wanted)
            clauses.append(
                "runs.run_id IN (SELECT rt.run_id FROM run_tags rt WHERE rt.tag IN ("
                + placeholders
                + ") GROUP BY rt.run_id HAVING COUNT(DISTINCT rt.tag) = ?)"
            )
            params.extend(wanted)
            params.append(len(wanted))
        where = " WHERE " + " AND ".join(clauses) if clauses else ""
        rows = self._conn.execute(
            "SELECT runs.run_id FROM runs" + where + " ORDER BY runs.run_id DESC", tuple(params)
        ).fetchall()
        return [self.get_run(int(row["run_id"])) for row in rows]

    def add_artifact(
        self,
        run_id: int,
        kind: str,
        path: str,
        *,
        sha256: str | None = None,
        size_bytes: int | None = None,
    ) -> int:
        """Index an external artifact; content hashes never deduplicate executions."""

        if not self._conn.execute("SELECT 1 FROM runs WHERE run_id=?", (int(run_id),)).fetchone():
            raise KeyError(f"no run with id {run_id}")
        metadata = self._normalize_artifact_metadata(kind, path, sha256, size_bytes)
        with self.transaction():
            cur = self._conn.execute(
                "INSERT INTO artifacts(run_id,kind,path,sha256,size_bytes) VALUES (?,?,?,?,?)",
                (int(run_id), *metadata),
            )
            return int(cur.lastrowid or 0)

    record_artifact = add_artifact

    def list_artifacts(self, run_id: int) -> tuple[ArtifactRef, ...]:
        if not self._conn.execute("SELECT 1 FROM runs WHERE run_id=?", (int(run_id),)).fetchone():
            raise KeyError(f"no run with id {run_id}")
        return tuple(
            ArtifactRef(
                artifact_id=int(row["artifact_id"]),
                run_id=int(row["run_id"]),
                kind=str(row["kind"]),
                path=str(row["path"]),
                sha256=row["sha256"],
                size_bytes=int(row["size_bytes"]) if row["size_bytes"] is not None else None,
            )
            for row in self._conn.execute(
                "SELECT * FROM artifacts WHERE run_id=? ORDER BY artifact_id", (int(run_id),)
            ).fetchall()
        )

    def find_artifacts(
        self, *, sha256: str | None = None, kind: str | None = None
    ) -> tuple[ArtifactRef, ...]:
        """Query artifact references without treating content identity as run deduplication."""

        clauses: list[str] = []
        params: list[Any] = []
        if sha256 is not None:
            clauses.append("sha256 = ?")
            params.append(self._normalize_sha256(sha256))
        if kind is not None:
            clauses.append("kind = ?")
            params.append(str(kind))
        where = " WHERE " + " AND ".join(clauses) if clauses else ""
        rows = self._conn.execute(
            "SELECT * FROM artifacts" + where + " ORDER BY artifact_id", tuple(params)
        ).fetchall()
        return tuple(
            ArtifactRef(
                artifact_id=int(row["artifact_id"]),
                run_id=int(row["run_id"]),
                kind=str(row["kind"]),
                path=str(row["path"]),
                sha256=row["sha256"],
                size_bytes=int(row["size_bytes"]) if row["size_bytes"] is not None else None,
            )
            for row in rows
        )

    def add_run_tags(self, run_id: int, tags: Iterable[str]) -> RunMeta:
        if not self._conn.execute("SELECT 1 FROM runs WHERE run_id=?", (int(run_id),)).fetchone():
            raise KeyError(f"no run with id {run_id}")
        with self.transaction():
            self._conn.executemany(
                "INSERT OR IGNORE INTO run_tags(run_id,tag) VALUES (?,?)",
                [(int(run_id), tag) for tag in self._normalize_tags(tags)],
            )
            return self.get_run(run_id)

    def find_runs_by_tag(self, tag: str) -> list[RunMeta]:
        return self.list_runs(tags=[tag])

    def find_runs(self, **filters: Any) -> list[RunMeta]:
        """Alias for :meth:`list_runs` for concise query-style callers."""
        return self.list_runs(**filters)

    query_runs = list_runs

    def update_run_status(self, run_id: int, status: str) -> RunMeta:
        status = self._normalize_status(status)
        if not self._conn.execute("SELECT 1 FROM runs WHERE run_id = ?", (int(run_id),)).fetchone():
            raise KeyError(f"no run with id {run_id}")
        completed = None if status in ("pending", "queued", "running") else self._created_utc()
        with self.transaction():
            self._conn.execute(
                "UPDATE runs SET status = ?, completed_utc = ? WHERE run_id = ?",
                (status, completed, int(run_id)),
            )
            return self.get_run(run_id)

    finish_run = update_run_status

    def recover_interrupted_runs(
        self,
        *,
        statuses: Iterable[str] = ("pending", "queued", "running"),
    ) -> list[RunMeta]:
        """Mark non-terminal runs left by an interrupted writer as ``interrupted``.

        Recovery is explicit: opening a database never guesses that another process has stopped. A
        batch can call this once its own active writers are known to be gone.
        """

        active = tuple(sorted({self._normalize_status(status) for status in statuses}))
        if not active:
            return []
        placeholders = ",".join("?" for _ in active)
        rows = self._conn.execute(
            f"SELECT run_id FROM runs WHERE status IN ({placeholders}) ORDER BY run_id",
            active,
        ).fetchall()
        now = self._created_utc()
        with self.transaction():
            self._conn.execute(
                f"UPDATE runs SET status = 'interrupted', completed_utc = ? "
                f"WHERE status IN ({placeholders})",
                (now, *active),
            )
            return [self.get_run(int(row["run_id"])) for row in rows]

    def load_run_config(self, run_id: int) -> dict[str, Any]:
        row = self._conn.execute(
            "SELECT config_json FROM runs WHERE run_id = ?", (int(run_id),)
        ).fetchone()
        if row is None:
            raise KeyError(f"no run with id {run_id}")
        return json.loads(row["config_json"])

    def list_campaigns(self) -> list[CampaignMeta]:
        """All campaigns, newest first, as metadata records (with intercept count + P(kill))."""
        rows = self._conn.execute("SELECT * FROM campaigns ORDER BY campaign_id DESC").fetchall()
        return [self._meta_from_row(r) for r in rows]

    def get_campaign(self, campaign_id: int) -> CampaignMeta:
        """Metadata for one campaign (raises ``KeyError`` if absent)."""
        row = self._conn.execute(
            "SELECT * FROM campaigns WHERE campaign_id = ?", (campaign_id,)
        ).fetchone()
        if row is None:
            raise KeyError(f"no campaign with id {campaign_id}")
        return self._meta_from_row(row)

    def load_summary(self, campaign_id: int) -> pd.DataFrame:
        """Read a campaign's cases back as a ``summary.csv``-shaped DataFrame.

        Columns: ``case, seed, miss_distance, intercept_time, intercept`` — identical to what
        ``loaders.load_summary`` returns, so ``montecarlo.compute_stats`` consumes it unchanged.
        """
        df = pd.read_sql_query(
            'SELECT case_index AS "case", seed, miss_distance_m AS miss_distance, '
            "intercept_time_s AS intercept_time, intercept "
            "FROM cases WHERE campaign_id = ? ORDER BY case_index",
            self._conn,
            params=(campaign_id,),
        )
        # seed is stored as TEXT (uint64 > signed-64 range); present it as Python ints, matching the
        # values originally recorded (object dtype keeps full precision, like the CLI summary.csv).
        if "seed" in df.columns:
            df["seed"] = df["seed"].map(int)
        return df

    def load_config(self, campaign_id: int) -> dict[str, Any]:
        """The stored canonical config dict for a campaign (proves the run is reproducible)."""
        row = self._conn.execute(
            "SELECT config_json FROM campaigns WHERE campaign_id = ?", (campaign_id,)
        ).fetchone()
        if row is None:
            raise KeyError(f"no campaign with id {campaign_id}")
        return json.loads(row["config_json"])

    def find_by_config_hash(self, chash: str) -> list[CampaignMeta]:
        """Every campaign run against a given ``config_hash`` (provenance lookup)."""
        rows = self._conn.execute(
            "SELECT * FROM campaigns WHERE config_hash = ? ORDER BY campaign_id DESC",
            (chash,),
        ).fetchall()
        return [self._meta_from_row(r) for r in rows]

    # -- internals ----------------------------------------------------------------------

    def _meta_from_row(self, row: sqlite3.Row) -> CampaignMeta:
        cid = int(row["campaign_id"])
        agg = self._conn.execute(
            "SELECT COUNT(*) AS n, COALESCE(SUM(intercept), 0) AS hits FROM cases "
            "WHERE campaign_id = ?",
            (cid,),
        ).fetchone()
        n = int(agg["n"])
        hits = int(agg["hits"])
        return CampaignMeta(
            campaign_id=cid,
            scenario=str(row["scenario"]),
            model=str(row["model"]),
            seed=int(row["seed"]),
            num_cases=int(row["num_cases"]),
            num_workers=int(row["num_workers"]),
            config_hash=str(row["config_hash"]),
            git_version=str(row["git_version"]),
            wall_time_s=float(row["wall_time_s"]),
            created_utc=str(row["created_utc"]),
            intercepts=hits,
            p_kill=(hits / n) if n else 0.0,
        )


def record_summary_dir(
    db: RunDB,
    batch_dir: str | Path,
    *,
    config: Mapping[str, Any] | str,
    seed: int,
    scenario: str,
    model: str,
    num_workers: int = 1,
    wall_time_s: float = 0.0,
    git: str | None = None,
    experiment_id: int | None = None,
    name: str | None = None,
    tags: Iterable[str] | None = None,
    tier: str | None = None,
    artifacts: Iterable[ArtifactRef | Mapping[str, Any] | str] | None = None,
) -> int:
    """Convenience: read a CLI batch's ``summary.csv`` from ``batch_dir`` and record it as a campaign."""
    from .loaders import load_summary

    summary = load_summary(batch_dir)
    return db.record_campaign(
        config=config,
        seed=seed,
        scenario=scenario,
        model=model,
        cases=cases_from_summary(summary),
        num_workers=num_workers,
        wall_time_s=wall_time_s,
        git=git,
        experiment_id=experiment_id,
        name=name,
        tags=tags,
        tier=tier,
        artifacts=artifacts,
    )


def _config_arg(value: str) -> dict[str, Any]:
    path = Path(value)
    obj = json.loads(path.read_text(encoding="utf-8")) if path.is_file() else json.loads(value)
    if not isinstance(obj, dict):
        raise ValueError("config must be a JSON object")
    return obj


def _print_json(value: Any) -> None:
    def convert(item: Any) -> Any:
        if hasattr(item, "__dataclass_fields__"):
            return asdict(item)
        if isinstance(item, (tuple, list)):
            return [convert(element) for element in item]
        return item

    print(json.dumps(convert(value), sort_keys=True))


def _main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="python -m gncpost.rundb", description="SQLite run and experiment registry"
    )
    parser.add_argument("--db", default="runs/campaigns.db")
    sub = parser.add_subparsers(dest="command", required=True)

    create = sub.add_parser("experiment-create")
    create.add_argument("name")
    create.add_argument("--description", default="")
    create.add_argument("--spec", default="{}")
    create.add_argument("--tag", action="append", default=[])

    experiment_list = sub.add_parser("experiment-list")
    experiment_list.add_argument("--tag", action="append", default=[])
    experiment_list.add_argument("--name")
    show_experiment = sub.add_parser("experiment-show")
    show_experiment.add_argument("experiment_id", type=int)

    register = sub.add_parser("run-register")
    register.add_argument("--config", required=True, help="JSON object or path")
    register.add_argument("--seed", type=int, required=True)
    register.add_argument("--scenario", required=True)
    register.add_argument("--model", required=True)
    register.add_argument("--experiment-id", type=int)
    register.add_argument("--name")
    register.add_argument("--kind", default="single")
    register.add_argument("--tier")
    register.add_argument("--git")
    register.add_argument("--status", default="success")
    register.add_argument("--tag", action="append", default=[])
    register.add_argument("--artifact", action="append", default=[])

    run_list = sub.add_parser("run-list")
    run_list.add_argument("--experiment-id", type=int)
    run_list.add_argument("--tag", action="append", default=[])
    run_list.add_argument("--config-hash")
    run_list.add_argument("--status")
    run_list.add_argument("--scenario")
    run_list.add_argument("--model")
    run_list.add_argument("--kind")
    run_list.add_argument("--tier")
    dirty_group = run_list.add_mutually_exclusive_group()
    dirty_group.add_argument("--dirty", action="store_true")
    dirty_group.add_argument("--clean", action="store_true")

    show_run = sub.add_parser("run-show")
    show_run.add_argument("run_id", type=int)
    run_status = sub.add_parser("run-status")
    run_status.add_argument("run_id", type=int)
    run_status.add_argument("status")
    run_recover = sub.add_parser("run-recover")
    run_recover.add_argument("--active-status", action="append")

    artifact_add = sub.add_parser("artifact-add")
    artifact_add.add_argument("run_id", type=int)
    artifact_add.add_argument("path")
    artifact_add.add_argument("--kind", default="file")
    artifact_add.add_argument("--sha256")
    artifact_add.add_argument("--size-bytes", type=int)
    artifact_list = sub.add_parser("artifact-list")
    artifact_list.add_argument("run_id", type=int)

    campaign = sub.add_parser("campaign-register")
    campaign.add_argument("summary_dir", help="CLI batch directory containing summary.csv")
    campaign.add_argument("--config", required=True, help="JSON object or path")
    campaign.add_argument("--seed", type=int, required=True)
    campaign.add_argument("--scenario", required=True)
    campaign.add_argument("--model", required=True)
    campaign.add_argument("--workers", type=int, default=1)
    campaign.add_argument("--wall-time-s", type=float, default=0.0)
    campaign.add_argument("--experiment-id", type=int)
    campaign.add_argument("--name")
    campaign.add_argument("--tier")
    campaign.add_argument("--git")
    campaign.add_argument("--tag", action="append", default=[])
    campaign.add_argument("--artifact", action="append", default=[])

    args = parser.parse_args(argv)
    with RunDB(args.db) as db:
        if args.command == "experiment-create":
            print(
                db.create_experiment(
                    args.name, description=args.description, spec=args.spec, tags=args.tag
                )
            )
        elif args.command == "experiment-list":
            _print_json(db.list_experiments(tags=args.tag, name=args.name))
        elif args.command == "experiment-show":
            _print_json(db.get_experiment(args.experiment_id))
        elif args.command == "run-register":
            print(
                db.record_run(
                    config=_config_arg(args.config),
                    seed=args.seed,
                    scenario=args.scenario,
                    model=args.model,
                    experiment_id=args.experiment_id,
                    kind=args.kind,
                    name=args.name,
                    tier=args.tier,
                    git=args.git,
                    status=args.status,
                    tags=args.tag,
                    artifacts=args.artifact,
                )
            )
        elif args.command == "run-list":
            dirty = True if args.dirty else (False if args.clean else None)
            _print_json(
                db.list_runs(
                    experiment_id=args.experiment_id,
                    tags=args.tag,
                    config_hash=args.config_hash,
                    status=args.status,
                    scenario=args.scenario,
                    model=args.model,
                    kind=args.kind,
                    model_tier=args.tier,
                    git_dirty=dirty,
                )
            )
        elif args.command == "run-show":
            _print_json(db.get_run(args.run_id))
        elif args.command == "run-status":
            _print_json(db.update_run_status(args.run_id, args.status))
        elif args.command == "run-recover":
            statuses = args.active_status or ("pending", "queued", "running")
            _print_json(db.recover_interrupted_runs(statuses=statuses))
        elif args.command == "artifact-add":
            print(
                db.add_artifact(
                    args.run_id,
                    args.kind,
                    args.path,
                    sha256=args.sha256,
                    size_bytes=args.size_bytes,
                )
            )
        elif args.command == "artifact-list":
            _print_json(db.list_artifacts(args.run_id))
        elif args.command == "campaign-register":
            print(
                record_summary_dir(
                    db,
                    args.summary_dir,
                    config=_config_arg(args.config),
                    seed=args.seed,
                    scenario=args.scenario,
                    model=args.model,
                    num_workers=args.workers,
                    wall_time_s=args.wall_time_s,
                    git=args.git,
                    experiment_id=args.experiment_id,
                    name=args.name,
                    tags=args.tag,
                    tier=args.tier,
                    artifacts=args.artifact,
                )
            )
    return 0


if __name__ == "__main__":
    raise SystemExit(_main())
