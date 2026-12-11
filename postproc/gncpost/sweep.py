"""Declarative grid, one-at-a-time, and sensitivity study plans.

A sweep specification is validated completely before any run directory or study record is created.
Case plans are deterministic for the spec and seed, and contain fully materialized configs.
"""

from __future__ import annotations

import copy
import hashlib
import itertools
import json
import math
import time
import uuid
from collections.abc import Mapping, Sequence
from concurrent.futures import FIRST_COMPLETED, Future, ThreadPoolExecutor, wait
from dataclasses import dataclass
from pathlib import Path
from typing import TYPE_CHECKING, Any

if TYPE_CHECKING:
    from .rundb import RunDB
    from .uq import SobolResult

SCHEMA_VERSION = 1
DEFAULT_MAX_CASES = 10_000
HARD_MAX_CASES = 100_000
HARD_MAX_WORKERS = 128
MASK64 = (1 << 64) - 1


class SweepValidationError(ValueError):
    pass


@dataclass(frozen=True)
class SweepParameter:
    path: str
    unit: str | None = None
    bounds: tuple[float, float] | None = None
    levels: tuple[Any, ...] | None = None


@dataclass(frozen=True)
class SweepCase:
    index: int
    seed: int
    config: dict[str, Any]
    values: dict[str, Any]
    matrix: str | None = None
    row: int | None = None


@dataclass(frozen=True)
class SweepPlan:
    spec: dict[str, Any]
    method: str
    seed: int
    cases: tuple[SweepCase, ...]

    @property
    def spec_hash(self) -> str:
        return hashlib.sha256(
            json.dumps(self.spec, sort_keys=True, separators=(",", ":")).encode("utf-8")
        ).hexdigest()


@dataclass(frozen=True)
class SweepSpec:
    base_config: str
    method: str
    parameters: tuple[SweepParameter, ...]
    seed: int = 12345
    case_count: int | None = None
    resource_limits: dict[str, Any] | None = None
    name: str = "unnamed-study"
    base_config_ref: str | None = None
    base_config_hash: str | None = None

    @classmethod
    def from_dict(cls, spec: Mapping[str, Any], spec_dir: str | Path | None = None) -> SweepSpec:
        obj = copy.deepcopy(dict(spec))
        allowed = {
            "schema_version",
            "name",
            "base_config",
            "base_config_hash",
            "method",
            "parameters",
            "seed",
            "case_count",
            "resource_limits",
        }
        unknown = sorted(set(obj) - allowed)
        if unknown:
            raise SweepValidationError(f"unknown sweep spec fields: {', '.join(unknown)}")
        if obj.get("schema_version") != SCHEMA_VERSION:
            raise SweepValidationError(f"sweep schema_version must be {SCHEMA_VERSION}")
        name = obj.get("name", "unnamed-study")
        if not isinstance(name, str) or not name.strip():
            raise SweepValidationError("name must be a non-empty string")
        base_ref = obj.get("base_config")
        if not isinstance(base_ref, str) or not base_ref:
            raise SweepValidationError("base_config must be a non-empty string")
        declared_base_hash = obj.get("base_config_hash")
        if declared_base_hash is not None and (
            not isinstance(declared_base_hash, str) or len(declared_base_hash) != 64
        ):
            raise SweepValidationError("base_config_hash must be a SHA-256 hex digest")
        if declared_base_hash is not None:
            try:
                int(declared_base_hash, 16)
            except ValueError as exc:
                raise SweepValidationError("base_config_hash must be hexadecimal") from exc
        base = base_ref
        if spec_dir is not None:
            base_path = Path(base_ref)
            if not base_path.is_absolute():
                base = str(Path(spec_dir) / base_path)
        method = obj.get("method", "grid")
        if not isinstance(method, str) or method.lower() not in ("grid", "oat", "sobol"):
            raise SweepValidationError("method must be grid, oat, or sobol")
        raw_params = obj.get("parameters")
        if not isinstance(raw_params, list) or not raw_params:
            raise SweepValidationError("parameters must be a non-empty list")
        params: list[SweepParameter] = []
        paths: set[str] = set()
        for raw in raw_params:
            if not isinstance(raw, Mapping):
                raise SweepValidationError("each parameter must be an object")
            unknown_parameter = sorted(set(raw) - {"path", "unit", "bounds", "levels"})
            if unknown_parameter:
                raise SweepValidationError(
                    f"unknown parameter fields: {', '.join(unknown_parameter)}"
                )
            path = raw.get("path")
            if not isinstance(path, str) or not path or any(not part for part in path.split(".")):
                raise SweepValidationError("parameter path must be a non-empty dot path")
            if path in ("seed", "schema_version"):
                raise SweepValidationError(f"parameter path '{path}' is controlled by the study")
            if path in paths:
                raise SweepValidationError(f"duplicate parameter path: {path}")
            paths.add(path)
            unit = raw.get("unit")
            if unit is not None and (not isinstance(unit, str) or not unit.strip()):
                raise SweepValidationError(f"unit for {path} must be a non-empty string")
            bounds_raw = raw.get("bounds")
            bounds = None
            if bounds_raw is not None:
                if not isinstance(bounds_raw, list) or len(bounds_raw) != 2:
                    raise SweepValidationError(f"bounds for {path} must be [low, high]")
                if any(isinstance(x, bool) or not isinstance(x, (int, float)) for x in bounds_raw):
                    raise SweepValidationError(f"bounds for {path} must be numeric")
                bounds = (float(bounds_raw[0]), float(bounds_raw[1]))
                if not all(math.isfinite(x) for x in bounds):
                    raise SweepValidationError(f"bounds for {path} must be finite")
            levels_raw = raw.get("levels")
            levels = None
            if levels_raw is not None:
                if isinstance(levels_raw, int) and not isinstance(levels_raw, bool):
                    if levels_raw < 2:
                        raise SweepValidationError(f"levels for {path} must be at least 2")
                    levels = (levels_raw,)
                elif isinstance(levels_raw, list) and levels_raw:
                    levels = tuple(levels_raw)
                else:
                    raise SweepValidationError(
                        f"levels for {path} must be an integer >= 2 or non-empty list"
                    )
            params.append(SweepParameter(path, unit, bounds, levels))
        seed = obj.get("seed", 12345)
        if isinstance(seed, bool) or not isinstance(seed, int) or not 0 <= seed <= MASK64:
            raise SweepValidationError("seed must be an unsigned 64-bit integer")
        case_count = obj.get("case_count")
        if case_count is not None and (
            isinstance(case_count, bool) or not isinstance(case_count, int) or case_count < 1
        ):
            raise SweepValidationError("case_count must be a positive integer")
        resources = obj.get("resource_limits", {})
        if not isinstance(resources, Mapping):
            raise SweepValidationError("resource_limits must be an object")
        unknown_resources = sorted(set(resources) - {"max_cases", "max_workers"})
        if unknown_resources:
            raise SweepValidationError(
                f"unknown resource limit fields: {', '.join(unknown_resources)}"
            )
        normalized_resources: dict[str, int] = {}
        for key, value in resources.items():
            if isinstance(value, bool) or not isinstance(value, int) or value < 1:
                raise SweepValidationError(f"resource_limits.{key} must be a positive integer")
            hard_limit = HARD_MAX_CASES if key == "max_cases" else HARD_MAX_WORKERS
            if value > hard_limit:
                raise SweepValidationError(
                    f"resource_limits.{key} exceeds safety limit {hard_limit}"
                )
            normalized_resources[key] = value
        return cls(
            base,
            method.lower(),
            tuple(params),
            seed,
            case_count,
            normalized_resources,
            name,
            base_ref,
            declared_base_hash,
        )


def load_sweep_spec(path: str | Path) -> SweepSpec:
    p = Path(path)
    try:
        obj = json.loads(p.read_text())
    except FileNotFoundError as exc:
        raise SweepValidationError(f"sweep spec not found: {p}") from exc
    except json.JSONDecodeError as exc:
        raise SweepValidationError(f"invalid sweep JSON in {p}: {exc}") from exc
    if not isinstance(obj, Mapping):
        raise SweepValidationError("sweep spec must be a JSON object")
    return SweepSpec.from_dict(obj, p.parent)


def _resolve(obj: Mapping[str, Any], path: str) -> tuple[Any, str | None]:
    cur: Any = obj
    parts = path.split(".")
    for part in parts:
        if isinstance(cur, Mapping):
            if part not in cur:
                raise SweepValidationError(f"unknown parameter path: {path}")
            cur = cur[part]
        elif isinstance(cur, list) and part.isdigit():
            i = int(part)
            if i >= len(cur):
                raise SweepValidationError(f"unknown parameter path: {path}")
            cur = cur[i]
        else:
            raise SweepValidationError(f"unknown parameter path: {path}")
    return cur, None


def _set_path(obj: dict[str, Any], path: str, value: Any) -> None:
    cur: Any = obj
    parts = path.split(".")
    for part in parts[:-1]:
        if isinstance(cur, dict):
            if part not in cur:
                raise SweepValidationError(f"unknown parameter path: {path}")
            cur = cur[part]
        elif isinstance(cur, list) and part.isdigit():
            cur = cur[int(part)]
        else:
            raise SweepValidationError(f"unknown parameter path: {path}")
    leaf = parts[-1]
    if isinstance(cur, dict):
        if leaf not in cur:
            raise SweepValidationError(f"unknown parameter path: {path}")
        cur[leaf] = value
    elif isinstance(cur, list) and leaf.isdigit():
        cur[int(leaf)] = value
    else:
        raise SweepValidationError(f"unknown parameter path: {path}")


def _inferred_unit(path: str) -> str | None:
    leaf = next((part for part in reversed(path.split(".")) if not part.isdigit()), "")
    known = {
        "launch_speed": "mps",
        "launch_speed_mps": "mps",
        "launch_elevation_deg": "deg",
        "launch_azimuth_deg": "deg",
        "launch_elevation_sigma_deg": "deg",
        "launch_speed_sigma": "mps",
        "desired_heading_deg": "deg",
        "desired_heading_rad": "rad",
        "elevation_deg": "deg",
        "azimuth_deg": "deg",
        "maneuver_phase_deg": "deg",
        "maneuver_g": "g",
        "maneuver_freq": "hz",
        "dt": "s",
        "t_end": "s",
        "mass0": "kg",
        "propellant_mass": "kg",
        "stage_mass_drop": "kg",
        "burn_time": "s",
        "stage_time": "s",
        "thrust": "n",
        "g0": "mps2",
        "max_accel": "mps2",
        "time_constant": "s",
        "ref_area": "m2",
        "ref_length": "m",
        "range_white": "m",
        "process_psd": "mps2_sqrt_hz",
    }
    if leaf in known:
        return known[leaf]
    # ``confirm_m``/``confirm_n`` are JPDA's M-of-N integer gate, not metre-unit quantities.
    if leaf in {"confirm_m", "confirm_n"}:
        return None
    for suffix, unit in (
        ("_mps2", "mps2"),
        ("_mps", "mps"),
        ("_radps", "radps"),
        ("_deg", "deg"),
        ("_rad", "rad"),
        ("_m", "m"),
        ("_kg", "kg"),
        ("_s", "s"),
        ("_hz", "hz"),
        ("_n", "n"),
    ):
        if leaf.endswith(suffix):
            return unit
    return None


def _requires_integer_values(path: str) -> bool:
    leaf = path.rsplit(".", 1)[-1]
    return (
        leaf
        in {
            "schema_version",
            "seed",
            "count",
            "max_waves",
            "penaid_count",
            "shots_per_threat",
            "swerling",
            "num_ref_cells",
            "confirm_m",
            "confirm_n",
            "delete_misses",
        }
        or leaf.startswith("num_")
        or leaf.endswith("_count")
    )


def _next_seed(master: int, index: int) -> int:
    """Stable SplitMix64-derived case seed (independent of dict/list iteration)."""
    x = (master + 0x9E3779B97F4A7C15 * (index + 1)) & MASK64
    x = ((x ^ (x >> 30)) * 0xBF58476D1CE4E5B9) & MASK64
    x = ((x ^ (x >> 27)) * 0x94D049BB133111EB) & MASK64
    return (x ^ (x >> 31)) & MASK64


def expand_sweep_spec(spec: SweepSpec, base_config: Mapping[str, Any] | None = None) -> SweepPlan:
    if base_config is None:
        p = Path(spec.base_config)
        if not p.is_file():
            raise SweepValidationError(f"base config not found: {p}")
        try:
            base_config = json.loads(p.read_text())
        except json.JSONDecodeError as exc:
            raise SweepValidationError(f"invalid base config JSON: {exc}") from exc
    if not isinstance(base_config, Mapping):
        raise SweepValidationError("base config must be a JSON object")
    base_config = copy.deepcopy(dict(base_config))
    base_config_hash = hashlib.sha256(
        json.dumps(base_config, sort_keys=True, separators=(",", ":")).encode("utf-8")
    ).hexdigest()
    if spec.base_config_hash is not None and spec.base_config_hash != base_config_hash:
        raise SweepValidationError("base config content does not match base_config_hash")
    if spec.method == "sobol":
        base_config.pop("monte_carlo", None)

    resolved: list[tuple[SweepParameter, float | int, tuple[Any, ...]]] = []
    for param in spec.parameters:
        if spec.method == "sobol" and _requires_integer_values(param.path):
            raise SweepValidationError(
                f"Sobol parameter {param.path} is integer-valued; use a continuous parameter"
            )
        current, _ = _resolve(base_config, param.path)
        if isinstance(current, bool) or not isinstance(current, (int, float)):
            raise SweepValidationError(f"parameter {param.path} must be numeric")
        if not math.isfinite(float(current)):
            raise SweepValidationError(f"base value for {param.path} must be finite")
        inferred = _inferred_unit(param.path)
        if param.unit is not None:
            if inferred is None:
                raise SweepValidationError(f"unit for {param.path} is not declared by the contract")
            if param.unit != inferred:
                raise SweepValidationError(
                    f"unit mismatch for {param.path}: got {param.unit}, expected {inferred}"
                )

        if param.bounds is not None:
            lo, hi = param.bounds
            if not lo < hi:
                raise SweepValidationError(
                    f"invalid bounds for {param.path}: low must be less than high"
                )
            if not (lo <= float(current) <= hi):
                raise SweepValidationError(f"base value for {param.path} is outside its bounds")
        levels = param.levels
        if levels is not None and len(levels) == 1 and isinstance(levels[0], int):
            count = levels[0]
            if count < 2:
                raise SweepValidationError(f"levels for {param.path} must be at least 2")
            if param.bounds is None:
                raise SweepValidationError(f"integer levels for {param.path} require bounds")
            lo, hi = param.bounds
            vals = tuple(float(lo + (hi - lo) * i / (count - 1)) for i in range(count))
        elif levels is not None:
            vals = levels
        elif param.bounds is not None:
            vals = (param.bounds[0], param.bounds[1])
        else:
            raise SweepValidationError(f"parameter {param.path} needs levels or bounds")
        checked_values: list[float | int] = []
        for value in vals:
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                raise SweepValidationError(f"levels for {param.path} must be numeric")
            if not math.isfinite(float(value)):
                raise SweepValidationError(f"levels for {param.path} must be finite")
            if param.bounds is not None and not (
                param.bounds[0] <= float(value) <= param.bounds[1]
            ):
                raise SweepValidationError(f"level for {param.path} is outside its bounds")
            if _requires_integer_values(param.path) and not float(value).is_integer():
                raise SweepValidationError(
                    f"levels for integer parameter {param.path} must be integral"
                )
            checked_values.append(value)
        if len(set(checked_values)) != len(checked_values):
            raise SweepValidationError(f"levels for {param.path} must be unique")
        vals = tuple(checked_values)
        resolved.append((param, current, vals))

    resources = spec.resource_limits or {}
    max_cases = resources.get("max_cases", DEFAULT_MAX_CASES)
    max_workers = resources.get("max_workers", 1)
    if isinstance(max_cases, bool) or not isinstance(max_cases, int) or max_cases < 1:
        raise SweepValidationError("resource_limits.max_cases must be a positive integer")
    if isinstance(max_workers, bool) or not isinstance(max_workers, int) or max_workers < 1:
        raise SweepValidationError("resource_limits.max_workers must be a positive integer")
    if max_cases > HARD_MAX_CASES:
        raise SweepValidationError(
            f"resource_limits.max_cases exceeds safety limit {HARD_MAX_CASES}"
        )
    if max_workers > HARD_MAX_WORKERS:
        raise SweepValidationError(
            f"resource_limits.max_workers exceeds safety limit {HARD_MAX_WORKERS}"
        )

    if spec.method == "grid":
        expected_cases = math.prod(len(vals) for _, _, vals in resolved)
    elif spec.method == "oat":
        expected_cases = 1 + sum(
            sum(float(value) != float(current) for value in vals) for _, current, vals in resolved
        )
    else:
        if spec.case_count is None:
            n_base = 16
        else:
            if spec.case_count % (len(resolved) + 2) != 0:
                raise SweepValidationError("Sobol case_count must equal n_base * (parameters + 2)")
            n_base = spec.case_count // (len(resolved) + 2)
        expected_cases = n_base * (len(resolved) + 2)
    if expected_cases > max_cases:
        raise SweepValidationError(
            f"study expands to {expected_cases} cases, exceeding max_cases={max_cases}"
        )

    plan_values: list[tuple[dict[str, Any], dict[str, Any], str | None, int | None]]
    if spec.method == "grid":
        grid = list(itertools.product(*(vals for _, _, vals in resolved)))
        plan_values = [
            (
                {p.path: v for (p, _, _), v in zip(resolved, row, strict=True)},
                {p.path: v for (p, _, _), v in zip(resolved, row, strict=True)},
                None,
                None,
            )
            for row in grid
        ]
    elif spec.method == "oat":
        plan_values = [({}, {}, None, None)]
        for param, current, vals in resolved:
            for value in vals:
                if float(value) == float(current):
                    continue
                plan_values.append(({param.path: value}, {param.path: value}, None, None))
    else:
        bounds: list[tuple[float, float]] = []
        for param, _, _vals in resolved:
            if param.bounds is None:
                raise SweepValidationError(f"Sobol parameter {param.path} requires bounds")
            bounds.append(param.bounds)
        try:
            from .uq import saltelli_sample

            n_base = (spec.case_count // (len(resolved) + 2)) if spec.case_count is not None else 16
            if spec.case_count is not None and spec.case_count % (len(resolved) + 2) != 0:
                raise SweepValidationError("Sobol case_count must equal n_base * (parameters + 2)")
            a, b, ab = saltelli_sample(n_base, bounds, seed=spec.seed)
        except ImportError as exc:
            raise SweepValidationError("Sobol sampling requires NumPy/SciPy") from exc
        except Exception as exc:
            raise SweepValidationError(f"could not construct Sobol plan: {exc}") from exc
        plan_values = []
        for matrix_name, matrix_rows in (("A", a), ("B", b)):
            for row_index, row in enumerate(matrix_rows):
                values = {p.path: float(row[i]) for i, (p, _, _) in enumerate(resolved)}
                plan_values.append((values, values, matrix_name, row_index))
        for i, matrix_rows in enumerate(ab):
            for row_index, row in enumerate(matrix_rows):
                values = {p.path: float(row[j]) for j, (p, _, _) in enumerate(resolved)}
                plan_values.append((values, values, f"AB{i + 1}", row_index))

    if len(plan_values) > max_cases:
        raise SweepValidationError(
            f"study expands to {len(plan_values)} cases, exceeding max_cases={max_cases}"
        )
    if (
        spec.case_count is not None
        and spec.method != "sobol"
        and len(plan_values) != spec.case_count
    ):
        raise SweepValidationError(
            f"grid/OAT expands to {len(plan_values)} cases, not requested {spec.case_count}"
        )

    cases: list[SweepCase] = []
    for i, (values, public_values, case_matrix, case_row) in enumerate(plan_values):
        cfg = copy.deepcopy(base_config)
        for path, value in values.items():
            _set_path(cfg, path, value)
        cfg["seed"] = _next_seed(spec.seed, i)
        cases.append(
            SweepCase(i, int(cfg["seed"]), cfg, dict(public_values), case_matrix, case_row)
        )

    parameter_specs: list[dict[str, Any]] = []
    for param, _, _ in resolved:
        item: dict[str, Any] = {"path": param.path}
        if param.unit is not None:
            item["unit"] = param.unit
        if param.bounds is not None:
            item["bounds"] = list(param.bounds)
        if param.levels is not None:
            if len(param.levels) == 1 and isinstance(param.levels[0], int):
                item["levels"] = param.levels[0]
            else:
                item["levels"] = list(param.levels)
        parameter_specs.append(item)
    spec_obj: dict[str, Any] = {
        "schema_version": SCHEMA_VERSION,
        "name": spec.name,
        "base_config": spec.base_config_ref or spec.base_config,
        "base_config_hash": base_config_hash,
        "method": spec.method,
        "parameters": parameter_specs,
        "seed": spec.seed,
        "resource_limits": spec.resource_limits or {},
    }
    if spec.case_count is not None:
        spec_obj["case_count"] = spec.case_count
    return SweepPlan(spec_obj, spec.method, spec.seed, tuple(cases))


def load_and_expand_sweep(path: str | Path) -> SweepPlan:
    spec = load_sweep_spec(path)
    return expand_sweep_spec(spec)


def analyze_sobol_study(
    plan: SweepPlan,
    outputs: Sequence[Mapping[str, Any]],
    *,
    metric: str = "miss_distance",
) -> SobolResult:
    """Analyze completed Sobol sensitivity cases using the existing UQ estimators.

    Grid and OAT plans intentionally cannot be analyzed as Sobol designs: they do not contain
    the paired A/B/AB matrices required by variance-based sensitivity analysis.
    """
    from .uq import sobol_indices_from_evaluations

    if plan.method != "sobol":
        raise SweepValidationError("Sobol analysis requires a method='sobol' plan")
    if len(outputs) != len(plan.cases):
        raise SweepValidationError("Sobol outputs must contain exactly one result per case")

    by_matrix: dict[str, dict[int, float]] = {"A": {}, "B": {}}
    parameter_count = len(plan.spec["parameters"])
    for i in range(parameter_count):
        by_matrix[f"AB{i + 1}"] = {}
    try:
        for case, output in zip(plan.cases, outputs, strict=True):
            if case.matrix is None or case.row is None or case.matrix not in by_matrix:
                raise SweepValidationError("Sobol plan contains invalid matrix metadata")
            value = float(output[metric])
            if not math.isfinite(value):
                raise SweepValidationError(f"Sobol output metric {metric!r} must be finite")
            by_matrix[case.matrix][case.row] = value
    except (KeyError, TypeError, ValueError) as exc:
        raise SweepValidationError(f"Sobol outputs require numeric metric {metric!r}") from exc

    n_base = len(by_matrix["A"])
    if n_base == 0 or any(sorted(rows) != list(range(n_base)) for rows in by_matrix.values()):
        raise SweepValidationError("Sobol output matrices are incomplete")
    names = [str(parameter["path"]) for parameter in plan.spec["parameters"]]
    result: SobolResult = sobol_indices_from_evaluations(
        [by_matrix["A"][i] for i in range(n_base)],
        [by_matrix["B"][i] for i in range(n_base)],
        [
            [by_matrix[f"AB{parameter_index + 1}"][i] for i in range(n_base)]
            for parameter_index in range(parameter_count)
        ],
        names,
    )
    return result


def execute_sweep(
    plan: SweepPlan,
    out_root: str | Path,
    *,
    db_path: str | Path = ":memory:",
    cli_path: str | Path | None = None,
    workers: int | None = None,
    resume_study_id: int | None = None,
    lease_seconds: float = 3600.0,
) -> tuple[RunDB, int, list[dict[str, Any]]]:
    """Execute a validated plan through the native CLI and record it atomically in RunDB."""
    from .loaders import load_run, run_cli
    from .rundb import RunDB, StudyCase, git_version

    resource_workers = 1
    if plan.spec.get("resource_limits"):
        resource_workers = plan.spec["resource_limits"].get("max_workers", 1)
    if not isinstance(resource_workers, int) or isinstance(resource_workers, bool):
        raise SweepValidationError("resource_limits.max_workers must be an integer")
    if workers is not None and (isinstance(workers, bool) or not isinstance(workers, int)):
        raise SweepValidationError("workers must be an integer")
    worker_count = workers if workers is not None else resource_workers
    if worker_count < 1 or worker_count > resource_workers:
        raise SweepValidationError(
            f"workers must be between 1 and resource_limits.max_workers={resource_workers}"
        )

    current_git = git_version()
    db = RunDB(db_path)
    study_cases = [
        StudyCase(c.index, c.seed, c.config, c.values, c.matrix, c.row) for c in plan.cases
    ]
    if resume_study_id is None:
        study_id = db.record_study(
            spec=plan.spec,
            method=plan.method,
            seed=plan.seed,
            cases=study_cases,
            name=str(plan.spec.get("name", "sweep-study")),
            git=current_git,
        )
    else:
        study_id = db.resume_study(
            resume_study_id,
            spec=plan.spec,
            method=plan.method,
            seed=plan.seed,
            cases=study_cases,
            git=current_git,
        )
    db.recover_stale_study_claims(study_id)
    root = Path(out_root)
    root.mkdir(parents=True, exist_ok=True)

    def execute(case: StudyCase) -> dict[str, Any]:
        if case.claim_owner is None or case.claim_token is None:
            raise RuntimeError("claimed case is missing lease fencing")
        case_dir = (
            root
            / ".claims"
            / f"study_{study_id:05d}"
            / f"case_{case.case_index:05d}"
            / f"generation_{case.claim_generation:04d}_{case.claim_token}"
        )
        case_dir.mkdir(parents=True, exist_ok=False)
        config_path = case_dir / "config.json"
        config_path.write_text(json.dumps(case.config, sort_keys=True, indent=2) + "\n")
        run_cli(
            config_path,
            case_dir,
            seed=case.seed,
            cli_path=cli_path or __import__("gncpost").CLI_PATH,
        )
        artifact_dir = str(case_dir)
        manifest = dict(load_run(case_dir).manifest)
        output = {**manifest, "artifact": artifact_dir}
        schema_version = int(manifest.get("schema_version", 1))
        if schema_version not in (1, 2):
            raise RuntimeError(f"unsupported result schema_version {schema_version}")
        result_name = "entities.csv" if schema_version == 2 else "vehicle.csv"
        result_path = case_dir / result_name
        artifacts = [
            {"kind": "config", "path": str(config_path)},
            {"kind": "manifest", "path": str(case_dir / "manifest.json")},
            {"kind": "result", "path": str(result_path)},
        ]
        if schema_version == 2:
            artifacts.append({"kind": "events", "path": str(case_dir / "events.csv")})
        db.complete_study_case(
            study_id,
            case.case_index,
            output,
            claim_token=case.claim_token,
            claim_generation=case.claim_generation,
            artifacts=artifacts,
        )
        return output

    outputs: list[dict[str, Any] | None] = [case.output for case in db.load_study(study_id)]
    active: dict[Future[dict[str, Any]], StudyCase] = {}
    with ThreadPoolExecutor(max_workers=worker_count) as pool:
        while True:
            while len(active) < worker_count:
                owner = uuid.uuid4().hex
                case = db.claim_next_study_case(study_id, owner=owner, lease_seconds=lease_seconds)
                if case is None:
                    break
                active[pool.submit(execute, case)] = case
            if not active:
                snapshot = db.load_study(study_id)
                for case_snapshot in snapshot:
                    outputs[case_snapshot.case_index] = case_snapshot.output
                if all(case_snapshot.status == "complete" for case_snapshot in snapshot):
                    break
                db.recover_stale_study_claims(study_id)
                time.sleep(0.05)
                continue
            finished, _ = wait(active, return_when=FIRST_COMPLETED)
            for future in finished:
                case = active.pop(future)
                outputs[case.case_index] = future.result()
    if any(output is None for output in outputs):
        raise RuntimeError(
            "study has incomplete cases, likely because another executor still owns active claims"
        )
    return db, study_id, [output for output in outputs if output is not None]
