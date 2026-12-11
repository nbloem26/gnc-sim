# Multi-Entity Scenario and State Contract Proposal

This document is the design source for issue #128. It proposes the shape for future heterogeneous
scenarios; it does **not** change the runtime parser or serializers until issue #129 is implemented.

## 1. Compatibility decision

- Existing single-engagement JSON remains valid and requires no `entities` array.
- The legacy config shape maps to one primary interceptor entity and one target entity internally,
  but legacy config keys, CSV channel names, and result semantics remain unchanged.
- A multi-entity document uses `schema_version: 2` and an `entities` array. The version bump is
  intentional because a result gains independent entity state. Consumers of version 1 continue to
  read it as the legacy flat result.
- A result never mixes legacy columns and entity records: version 1 uses the existing top-level
  `series`; version 2 uses `entities` with per-entity series.

## 2. Shared scenario fields

```jsonc
{
  "schema_version": 2,
  "scenario_id": "mixed-demo",
  "frame": "enu-wgs84",
  "origin": { "lat0_deg": 28.4889, "lon0_deg": -80.5778, "alt0_m": 0.0 },
  "start_time_s": 0.0,
  "end_time_s": 60.0,
  "dt_s": 0.005,
  "seed": 1,
  "environment": { "atmosphere": true, "gravity": "wgs84" },
  "entities": []
}
```

- `scenario_id` is the stable scenario identity.
- `entities` order is preserved from input through replay. The order is not a lookup or update
  priority; identity is always `entity_id`.
- `start_time_s`, `end_time_s`, and `dt_s` are contract seconds. A scheduler in issue #131 converts
  them to exact integer ticks.
- `seed` is scenario-wide; issue #131 allocates independent deterministic per-entity streams.

## 3. Entity identity and initial state

Every entity has a stable non-empty unique `entity_id`, a `kind`, and a `model` type ID:

```jsonc
{
  "entity_id": "interceptor-1",
  "kind": "aircraft",
  "model": "fixed_wing_3dof",
  "initial": {
    "position_m": [0.0, 0.0, 0.0],
    "velocity_mps": [424.0, 0.0, 424.0]
  }
}
```

- Kinds in this proposal: `aircraft`, `rotorcraft`, `ground_vehicle`, `surface_vessel`, and later `spacecraft`.
- Model type IDs are registry keys, not free-form names. Unknown kinds/models are errors.
- Initial position and velocity use the shared contract frame and the unit names in this proposal.
- Future channel naming may be normalized, but existing version-1 keys remain untouched.
- `quadrotor_6dof` accepts `archetype` (`small` or `utility`) plus optional positive
  `mass_kg`, `arm_m`, `max_thrust_n`, `max_total_thrust_n`, `max_tilt_rad`, and
  `max_yaw_radps` overrides. It also accepts `desired_accel_e_mps2`,
  `desired_accel_n_mps2`, `desired_accel_up_mps2`, and optional `desired_heading_rad` commands.
  Heading presence is independent of sign, so negative wrapped headings are valid commands.

## 4. Shared frame and units

The proposal standardizes on a geodetic origin plus East-North-Up Cartesian position and velocity:

- `position_m`: metres in ENU relative to `origin`.
- `velocity_mps`: metres/second in ENU.
- `acceleration_mps2`: metres/second² in ENU.
- `heading_rad`, `flight_path_angle_rad`, `turn_rate_radps`, `roll_rad`, and `pitch_rad` use SI units.
- Altitude is WGS-84 ellipsoid altitude. The contract is not MSL unless a channel explicitly says
  `altitude_msl_m`.
- Aircraft/car/boat states may expose only domain-relevant channels. There is no requirement for
  every entity to emit every channel.
- Rotating Earth and spacecraft transforms use the rules from issue #130; the contract itself stores
  the shared geodetic origin and frame ID, not duplicate frame definitions per entity.

## 5. Result shape

```jsonc
{
  "schema_version": 2,
  "scenario_id": "mixed-demo",
  "seed": 1,
  "dt_s": 0.005,
  "frame": "enu-wgs84",
  "origin": { "lat0_deg": 28.4889, "lon0_deg": -80.5778, "alt0_m": 0.0 },
  "timestamps_s": [0.0, 0.005, 0.010],
  "entities": [
    {
      "entity_id": "interceptor-1",
      "kind": "aircraft",
      "model": "fixed_wing_3dof",
      "terminal": null,
      "channels": {
        "position_m": [[0.0, 0.0, 0.0], [2.12, 0.0, 2.12]],
        "velocity_mps": [[424.0, 0.0, 424.0], [424.0, 0.0, 424.0]],
        "health": [1.0, 1.0]
      }
    }
  ]
}

```

- `timestamps_s` is the authoritative aligned replay clock. Every entity series may have one entry
  for the same timestamps or a suffix after `terminal_sample`; missing samples are not silently
  padded with duplicate values.
- `channels` contains arrays aligned to the entity samples. Position is a two-dimensional array;
  scalar channels are one-dimensional arrays.
- Channel metadata is carried once per channel: name, units, interpolation rule, and whether it is
  continuous or discrete. The initial proposal allows `channel_units` and `channel_kinds` maps, but
  issue #129 may choose a tighter representation if it round-trips cleanly.
- Independent entity time series share the result's common timestamps when active. Entities that
  start later use a `start_index` or first timestamp and entities that terminate omit later samples.
  Issue #129 must choose one explicit representation and document it in the implemented fixture.
- Terminal state is a structured record, not a missing row: `{code, time_s, reason}`. `null` means
  not terminated by the reported horizon. Missing due to invalid state is an error, not a terminal
  state.

## 6. Ordering and missing data

- Entity array order is input order.
- Timestamp order is monotonically increasing and fixed by exact ticks.
- All entities receive an update at each shared step. Domain-specific substeps, if introduced by a
  later issue, require an explicit update-rate decision.
- A channel absent from an entity means the model does not define it. It is never synthesized as
  zero; legacy code must not assume a uniform channel set.
- A short entity series is explained by `start_index` and/or `terminal`; trailing missing samples
  are forbidden. If a value is unknown at a reported sample, emit no fabricated channel entry and
  document the terminal/missing rule in that channel's metadata.

## 7. Validation decisions

- Empty or duplicate `entity_id` values are invalid.
- Unknown entity kind/model IDs are invalid.
- Initial and result positions/velocities must match the declared frame and have finite values.
- Duplicate timestamps, decreasing timestamps, and timestamps outside `[start_time_s, end_time_s]`
  are invalid.
- Terminal time must coincide with a timestamp, and no channel may contain samples after terminal.
- Entity update ordering is deterministic and stable; issue #131 owns the exact scheduler details.

## 8. Implementation boundaries

Issue #129 owns runtime parsing and serializers, cross-surface fixture round trips, and migration of
legacy single-engagement data. It must not implement vehicle dynamics. Issue #130 owns frame and
environment adapters. Issue #131 owns exact ticks and update scheduling.

The representative fixture is [`examples/multi_entity_mixed.json`](examples/multi_entity_mixed.json).

## 9. Implemented representation decisions

Issue #129 implements the following minimal, non-dynamic migration:

- Config and result schema `2` are now supported alongside legacy schema `1`.
- `timestamps_s` is the authoritative replay clock. Each entity is aligned by `start_index`; all
  channel arrays in the implemented fixture have entries beginning at that index and omit no sample.
- `position_m` and `velocity_mps` are always emitted vectors in ENU; a terminal state is nullable.
- A schema-2 native run writes `entities.csv` instead of the legacy telemetry files. The JSON/WASM
  result contains `timestamps_s` and `entities`, and `manifest.json` contains entity metadata.
- Schema-2 parsing validates non-empty unique IDs, allowed kinds, non-empty models, 3-vectors,
  and the `enu-wgs84` frame. Duplicate IDs and unknown kinds fail explicitly.
- A shared fixed-step scheduler represents time with exact nanosecond integer ticks. The authoritative
  timestamps are derived once from `start_time_s`, `end_time_s`, and `dt_s`/`dt`; no cumulative floating-
  point time is used. Existing schema-v1 fixed-step runners remain unchanged.
- Stable update order is environment, entity dynamics, model subsystems, then events.
- Schema-v2 results include an ordered `events` array. Events use exact integer `tick`, contract
  `time_s`, monotonically increasing `sequence`, `type`, optional `entity_id`, and typed payload
  code/reason fields. Same-tick terminal events are ordered by entity input array index. A terminal
  entity emits no later samples or events and other entities continue to the shared horizon.
- Per-entity/per-subsystem random streams are split deterministically from the scenario seed,
  entity index, and subsystem index so an unrelated entity cannot perturb existing streams.
- No vehicle dynamics execute in this migration: the entity states are deterministic serialization
  fixtures with initial position/velocity preserved at every timestamp. Issue #130–#131 add frames
  and scheduled execution.

## Web scenario authoring (issue #149)

The web Author surface exposes only registry-backed fast-tier models: `fixed_wing_3dof`,
`kinematic_bicycle`, and `surface_vessel_kinematic`. Users may load the mixed aircraft/car/boat
preset, edit it through the form/globe paths, add or remove entities, and import/export a
schema-v2 JSON document. Exported JSON is passed unchanged to the C++ core; the browser does not
silently rename, substitute, or default models.

Schema-v2 authoring uses `scenario_id`, `frame: "enu-wgs84"`, stable unique `entity_id` values,
and contract unit fields (`position_m`, `velocity_mps`, `dt_s`, `end_time_s`). Unknown kinds,
unknown models, duplicate IDs, invalid vectors, and unsupported frames fail visible validation
before `runSim()` is called. In mock mode the Author can load the representative mixed fixture;
in live WASM mode fast-tier entity models execute in the pure C++ core. Heavy Cesium playback and
authoring stay lazy-mounted and the author controls wrap for narrow viewports.
