# Model credibility — per-model documentation

Every **shipped model** in gnc-sim (the set resolved by
[`core/src/model/Registry.cpp`](../core/src/model/Registry.cpp)) gets a short page here:
its assumptions, governing equations, validity limits, and references. This is the
"what does this model actually claim, and where does it stop being valid" reference.

Each model's **evidence** (the GoogleTest benchmark, the golden-run baseline entry, and/or
the analytic check in `postproc/`) is catalogued in the companion
[**V&V matrix**](VNV_MATRIX.md). The matrix is cross-checked against this set of shipped
models by a pytest (`postproc/tests/test_vnv_matrix.py`) so the two cannot silently drift.

Models are selected from the config (see [DATA_CONTRACT.md](DATA_CONTRACT.md)):

| Family | Config key | Shipped values |
|---|---|---|
| Guidance | `guidance.law` | `pronav`, `apn`, `zemzev`, `none` |
| Navigation | `nav.filter` | `alpha_beta`, `ekf`, `imm` |
| Dynamics | `vehicle.model` | `3dof`, `6dof`, `6dof_hifi` |
| Sensor | `trackers[].type` | `radar`, `ir`, `radar_pheno`, `ir_pheno` |
| Tracking | `trackers.association.mode` | `none`, `jpda` |
| Environment | `env.frame` | `flat`, `round` |
| Threat | `target.maneuver` | `constant`, `weave`, `icbm`, `hgv`, `rv_penaids` |
| Entity | `entities[].model` | `fixed_wing_3dof`, `fixed_wing_6dof`, `quadrotor_6dof`, `kinematic_bicycle`, `surface_vessel_kinematic`, `stationary_test`, `constant_velocity_test` |

> **Adding a model?** You must also add its page here **and** a row to the
> [V&V matrix](VNV_MATRIX.md) (see `AGENTS.md` → *Adding a model*). The consistency test
> fails the build if a shipped model has no matrix row, or a matrix row names a missing
> golden key.

---

## Guidance

### `pronav` — Proportional Navigation

- **Assumptions.** Point-mass kinematics; the seeker/navigator supplies the inertial
  line-of-sight (LOS) unit vector `û_LOS`, its rotation rate `Ω`, and the closing speed
  `V_c`. Command is issued perpendicular to the LOS. No lag in the guidance loop itself
  (actuator/airframe lag is modelled downstream in 6DOF).
- **Governing equation.** `a_cmd = N · V_c · (Ω × û_LOS)`, magnitude-limited to the
  vehicle's `max_accel`. `N` is the dimensionless navigation constant (`guidance.nav_constant`,
  typically 3–5).
- **Validity limits.** Optimal for a **non-maneuvering** target on a near-collision course.
  Degrades against a maneuvering target (no target-accel feedforward — use `apn`). The
  command saturates at `max_accel`; once saturated, miss distance grows. Assumes a usable
  closing geometry (`V_c > 0`); a receding target yields zero command.
- **References.** Zarchan, *Tactical and Strategic Missile Guidance*, 7th ed., ch. 2
  (PN derivation and the `N·V_c·Ω` form).

### `apn` — Augmented Proportional Navigation

- **Assumptions.** As `pronav`, plus an **estimate of target acceleration**
  `a_target_est` from the navigator (the EKF/IMM relative-state filter). The feedforward is
  applied only under the `apn` law.
- **Governing equation.** `a_cmd = N · V_c · (Ω × û_LOS) + (N/2) · a_target_est_perp`, with
  the augmentation term projected perpendicular to the LOS and the total again
  magnitude-limited.
- **Validity limits.** The augmentation only helps when the target-accel estimate is good;
  with a poor estimate it can be worse than plain PN. Same saturation and closing-geometry
  caveats as `pronav`.
- **References.** Zarchan, ch. 4 (Augmented PN); the `N/2` augmentation gain.

### `zemzev` — Optimal ZEM/ZEV (predictive) guidance

- **Assumptions.** Point-mass kinematics; the navigator supplies the relative position
  `r`, relative velocity `v` (target − vehicle), and an estimate of the target acceleration
  `a_T` (the same runner-level estimator the `apn` law uses). Time-to-go `t_go` is estimated
  as `range / V_c` (floored at `tgo_floor_s` so the `1/t_go²` term never blows up). The law is
  the closed-form solution of the linear-quadratic optimal-control intercept problem (minimum
  control energy to null the predicted miss), not a heuristic.
- **Governing equation.**
  `a_cmd = (N_zem / t_go²)·ZEM  +  w(range)·(N_zev / t_go)·ZEV`, magnitude-limited to
  `max_accel`, where
  - **ZEM** (zero-effort miss) = predicted relative position at intercept if neither side
    accelerates further: `ZEM = r + v·t_go + ½·a_T·t_go²`. With `N_zem = 3` this is the
    energy-optimal terminal law; the `½·a_T·t_go²` term folds in the target's maneuver, so a
    **constant-acceleration** target is intercepted with zero steady-state miss (the optimal
    analogue of the `apn` feedforward).
  - **ZEV** (zero-effort velocity error) = predicted relative velocity at intercept minus a
    desired closing velocity: `ZEV = (v + a_T·t_go) − v_des`. The `N_zev` term shapes the
    **midcourse** trajectory toward a desired intercept geometry (e.g. a desired closing
    speed); set `N_zev = 0` for a pure terminal-homing law.
  - **Midcourse → terminal handover.** `w(range)` is the handover weight: `1` while
    `range` is well above `handover_range_m` (midcourse, ZEV active), ramping **linearly to 0**
    across the `handover_blend_m` band just above the switch range, and `0` at/inside it (pure
    terminal ZEM). Because `w` is continuous in range, the command has **no discontinuity** at
    the switch (verified in `optimal_guidance_test::ZemZev.HandoverIsContinuous` /
    `TerminalPhaseIsPureZem`).
- **Divert / ACS actuation (`guidance.divert`).** Exo-atmospheric interceptors steer with
  reaction-control thrusters rather than aero fins. When `guidance.divert.enabled`, the
  realized guidance acceleration is the RCS divert command, **hard magnitude-limited to
  `divert_limit_mps2`** (the thruster authority) — distinct from the aero `max_accel` lift cap.
  Disabled by default; usable with any law but exercised here with `zemzev` for the
  exo-atmospheric case.
- **Validity limits.** Optimal under the linearized constant-`a_T`, known-`t_go` assumptions;
  a poor `t_go` or `a_T` estimate degrades it (the `tgo_floor_s` guard bounds the end-game
  gain). Like `pronav`/`apn` it commands only while closing (`V_c > 0`) and saturates at
  `max_accel` (or `divert_limit_mps2` under divert).
- **References.** Zarchan, *Tactical and Strategic Missile Guidance*, 7th ed., ch. 8
  (optimal guidance, the ZEM `N=3` form); Ben-Asher & Yaesh, *Advances in Missile Guidance
  Theory* (ZEM/ZEV and predictive/optimal laws).

### `none` — Unguided / ballistic

- **Assumptions.** No guidance command is ever issued (`a_cmd ≡ 0`). Used for ballistic
  rounds and projectiles whose trajectory is set purely by launch state + environment + aero.
- **Governing equation.** `a_cmd = 0`.
- **Validity limits.** Not a guidance law — a deliberate null. Trajectory accuracy is then
  entirely the dynamics/env/aero models' responsibility.
- **References.** n/a (null model).

---

## Navigation

### `alpha_beta` — Alpha-beta tracker

- **Assumptions.** A fixed-gain (α, β) filter on a **reconstructed relative position**
  measurement. No predict/innovation step; a constant-velocity target between updates.
- **Governing equation.** Position update `x̂ ← x̂ + α(z − x̂)`; velocity update
  `v̂ ← v̂ + (β/Δt)(z − x̂)`. Fixed gains, no covariance.
- **Validity limits.** Cheap and robust but **suboptimal**: fixed gains aren't tuned to the
  actual noise, and there is no statistical consistency (NIS is reported as 0). Lags a
  maneuvering target. Adequate for the default noise-free homing case; prefer `ekf`/`imm`
  with real sensor noise.
- **References.** Bar-Shalom, *Estimation with Applications to Tracking and Navigation*,
  §6 (steady-state / α-β filters).

### `ekf` — Relative-state Extended Kalman Filter

- **Assumptions.** A continuous-white-noise-acceleration (CWNA) process model; the vehicle
  acceleration is the known control input in the predict step. Measurements are the
  **nonlinear** azimuth/elevation/range triple, linearised about the current estimate.
- **Governing equations.** Predict `x̂⁻ = F x̂ + G a_vehicle`, `P⁻ = F P Fᵀ + Q(q_psd)`;
  update with measurement Jacobian `H`, gain `K = P⁻ Hᵀ S⁻¹`, `S = H P⁻ Hᵀ + R`. Reports the
  normalised innovation squared (NIS) for consistency checking.
- **Validity limits.** Single-model: assumes one motion model, so it lags a hard maneuver
  (the IMM addresses this). EKF linearisation assumes small per-step measurement nonlinearity.
  Range observability is weak for angles-only (IR) sensors.
- **References.** Bar-Shalom, §10 (EKF); the CWNA process model, §6.

### `imm` — Interacting Multiple Model filter

- **Assumptions.** A bank of two filters — a constant-velocity (CV) model and a maneuver
  (higher process-noise nearly-constant-velocity) model — mixed by mode probability with a
  Markov transition matrix (`imm_p_stay` self-transition). Same az/el/range measurement
  channel as the EKF.
- **Governing equations.** Mode mixing → per-mode EKF predict/update → likelihood-weighted
  mode-probability update → combined estimate as the probability-weighted mixture. Reports a
  mode-probability-weighted combined NIS.
- **Validity limits.** Best when the target alternates between benign and maneuvering flight
  (it picks up the maneuver mode); the extra filter costs compute. Tuning of `q_cv`, `q_man`,
  and `p_stay` matters. Two modes only.
- **References.** Bar-Shalom, §11 (IMM estimator); Blom & Bar-Shalom (1988), IMM algorithm.

---

## Kinematic entities

### `surface_vessel_kinematic` — Bounded kinematic vessel

**Assumptions.** This is a bounded geographic/kinematic boat model. Vessel speed is treated
along its heading; heading advances at a maximum turn rate; optional constant east/north current is
added to ground velocity.

**Governing equations.**

- `x_dot = v cos(heading) + current_east`, `y_dot = v sin(heading) + current_north`
- `heading_dot = clamp(delta_heading, -max_turn, max_turn)`

**Validity envelope:** constant depth/sea level, flat ENU motion, bounded speed and turn rate,
and constant east/north current. **Unsupported:** waves, wind loads, sea states, hydrodynamic or
hull forces, maneuver coupling, collision/grounding, and named-vessel replication.

**Independent benchmark and tolerance:** straight motion, 0.25 rad/s turn saturation, and
1.5/-0.5 m/s current advection in `tests/surface_vessel_test.cpp`; analytic position/heading checks
use `1e-12` absolute tolerance.

**References.** Analytic constant-heading and constant-turn kinematics in the C++ benchmark.

**Evidence:** `tests/surface_vessel_test.cpp` and the `entity_lifecycle` fast-tier fixture.

### `kinematic_bicycle` — Kinematic bicycle ground vehicle

**Assumptions.** This is a low-order, no-tire-dynamics road/path model in ENU. It advances position
using rear-axle speed and bicycle yaw rate.

**Governing equations.**

- `x_dot = v cos(heading)`
- `y_dot = v sin(heading)`
- `heading_dot = v tan(steering) / wheelbase_m`

The default parameters are 2.7 m wheelbase, 0.60 rad steering limit, 35 m/s speed limit, and
3 m/s² acceleration limit. Initial `waypoints_m` may be supplied as an ordered local 3-vector sequence;
the first version validates and preserves the route but does not perform network routing or silently
teleport around unsupported geometry. Reverse motion is supported numerically by negative speed.

**Validity envelope:** planar ENU, low-order no-slip representation, bounded steering/speed, and
constant model parameters. **Unsupported:** tire slip, suspension, roll/pitch, drivetrain dynamics,
traffic rules, collisions, road friction, network routing, and GIS ingestion.

**Independent benchmark and tolerance:** straight motion and constant-radius turning use the analytic
rear-axle equations with `1e-12` absolute tolerance; steering/speed acceleration saturation is also
checked deterministically in `tests/kinematic_bicycle_test.cpp`.

**References.** The standard kinematic bicycle model and analytic constant-radius equations.

**Evidence:** `tests/kinematic_bicycle_test.cpp` and the `entity_lifecycle` fast-tier fixture.

### `fixed_wing_3dof` — Kinematic 3DOF fixed-wing entity

**Assumptions.** This is a deliberately low-order kinematic model. It advances position in ENU using
speed, heading, and flight-path angle; it has no aerodynamic forces, stall, propulsion, or energy
model. Archetypes are illustrative parameter sets:

- `transport`: 45–260 m/s, 8 m/s² acceleration, 0.15 rad/s turn, 0.12 rad/s climb.
- `trainer`: 25–120 m/s, 5 m/s² acceleration, 0.35 rad/s turn, 0.20 rad/s climb.
- `small_uav`: 12–55 m/s, 3 m/s² acceleration, 0.60 rad/s turn, 0.35 rad/s climb.

Command inputs are speed, heading, and flight-path-angle targets; speed/turn/climb saturation is
applied. Governing kinematics are:

- `v_dot = clamp(desired_speed - speed, -accel_limit*dt, accel_limit*dt)`, advanced in fixed steps
- `heading_dot = clamp(desired_heading - heading, -turn_limit*dt, turn_limit*dt) / dt`
- `fpa_dot = clamp(desired_fpa - fpa, -climb_limit*dt, climb_limit*dt) / dt`
- `position_dot = v*[cos(fpa) cos(heading), cos(fpa) sin(heading), sin(fpa)]`

**Validity envelope:** generic transport/trainer/small-UAV archetypes, 3DOF ENU kinematics, command
saturation, fixed-step replay, and altitude above ground. Altitude ≤0 is `ground_impact`.
**Unsupported:** stall, aerodynamics, propulsion/energy, winds, takeoff/landing dynamics, attitude,
control-system transients, and named-aircraft replication.

**Independent benchmark and tolerance:** straight motion and turn/speed/FPA saturation use analytic
or bound checks in `tests/fixed_wing_test.cpp`; continuous position/heading values use `1e-9`
absolute tolerance.

**References.** Standard 3DOF local-ENU kinematic propagation.

**Evidence:** `tests/fixed_wing_test.cpp` and `configs/entity_lifecycle.json`.

### `fixed_wing_6dof` — Generic rigid-body fixed wing

- **Assumptions.** Full 6DOF translational/rotational rigid-body equations on flat ENU Earth use a
  USSA76 atmosphere sample and constant gravity. The reusable hi-fi inertia integrator supplies
  gyroscopic coupling; interceptor force/moment state and presets remain separate. Aerodynamics
  use constant-`Cd` drag, signed body-axis angle of attack, and lift perpendicular to both relative
  velocity and the banked body wing axis. Thus aileron-induced bank rotates the lift vector and
  produces lateral turn acceleration. Pitch/yaw moment components are reused from the hi-fi aero
  model. Aileron, elevator, and rudder inputs act through a first-order actuator with independent realized state,
  mechanical travel, and rate limits. No flight-control law is supplied.
- **Governing equations.** Translational force balance uses `m*d(v)/dt = F_aero + F_thrust +
  m*g`; rotational motion follows `I*d(omega)/dt = M - omega x (I*omega)`, with attitude advanced
  by a unit quaternion. First-order actuator states are integrated subject to rate and travel limits.
- **Archetypes/provenance.** `generic_transport` and `generic_trainer` are conceptual, internally
  consistent engineering archetypes authored for model V&V, not replicas or certified aircraft
  data. Values are illustrative SI mass, inertia, geometry, polar, damping, thrust, and actuator
  parameters and are fully overridable by configuration. Named-aircraft replication requires
  independently reviewed source data; no public provenance is claimed for these two sets.
- **Trim/initial state.** `levelTrim` solves vertical force balance (weight = lift + the vertical
  component of body-axis thrust) and horizontal force balance, then computes the elevator deflection
  that cancels the static pitching moment. Initial attitude is constructed from velocity heading,
  flight-path angle, and the explicit `angle_of_attack_rad`; positive AoA means nose above the
  velocity vector. The reference preset is this 1,000 m level-trim state. Supported initialization
  is positive altitude, non-vertical velocity, and speed/AoA inside the configured envelope.
- **Validity envelope:** Subsonic/low-angle operation (`|alpha| <= 0.30 rad`) and positive altitude.
  **Unsupported:** stall, compressibility, induced-drag polar, fuel burn, landing gear, high-lift
  devices, atmospheric wind, and engine dynamics/failure. Lift depends on banked alpha geometry but
  there is no sideslip-force or lateral-directional stability model beyond generic yaw damping/moment
  input. Ground altitude terminates as `ground_impact`.
- **Independent benchmark and tolerance:** `tests/aircraft_6dof_test.cpp` checks analytic level trim,
  maneuver response, actuator rate/travel limits, quaternion norm, deterministic integration,
  archetypes, and invalid inertia/configuration, plus an analytic one-axis torque/maneuver response;
  its numeric comparisons use explicit tolerances in the benchmark.
- **References.** Standard six-degree-of-freedom rigid-body equations and the conceptual archetype
  definitions in `configs/aircraft_6dof.json`; no named-aircraft source is claimed.
- **Evidence:** `tests/aircraft_6dof_test.cpp` and `configs/aircraft_6dof.json`, the native hi-fi
  golden reference.

### `quadrotor_6dof` — Bounded 6DOF quadrotor

- **Assumptions.** Flat-ENU constant gravity, rigid body, diagonal inertia, four independent
  saturated thrust actuators, and the bounded reference attitude controller.
- **Governing equations.** `v_dot = R[0,0,sum(T)]/m - [0,0,g]` and
  `J*omega_dot = tau - omega x (J*omega)`; position and attitude use fixed-step RK4.
- **Validity limits.** Small command changes and benign, moderate-rate flight within the configured
  thrust, tilt, yaw-rate, inertia, and attitude envelope; results are not a named-platform claim.
- **Unsupported regimes.** Blade flapping, induced-flow variation, ground effect, rotor wake,
  body/rotor drag, propeller gyroscopic effects, motor/ESC/drivetrain lag, battery sag, wind, and
  blade-level aerodynamics.
- **Benchmark tolerance.** Analytic hover, constant acceleration, X-layout mixing, and controller
  settling checks in `tests/quadrotor_test.cpp` use explicit numerical tolerances; reproducibility is
  exact for a fixed seed and step size.
- **References.** Standard rigid-body multirotor equations and X-layout thrust/moment allocation.

`quadrotor_6dof` is a bounded 12-state rigid-body multirotor model (ENU position/velocity, ZYX body
Euler attitude, and body angular velocity) with four independent thrust actuators. It is **not** a
conventional helicopter model and is not blade-level, drivetrain-level, rotor-CFD, or named-platform
fidelity. Two illustrative, non-replica archetypes are shipped:

- `small`: 1.20 kg, 0.125 m arm, 22 N total thrust bound, 30° tilt and 1.5 rad/s yaw commands.
- `utility`: 5.00 kg, 0.300 m arm, 100 N total thrust bound, 23° tilt and 0.8 rad/s yaw commands.

For mass `m`, body-to-ENU attitude matrix `R`, body angular velocity `ω`, diagonal inertia `J`, rotor
forces `T1..T4`, and rotor moment `τ`, the dynamics are

- `p_dot = v`
- `v_dot = R [0,0,(ΣT_i)] / m - [0,0,g]`
- `J ω_dot = τ - ω × (J ω)`
- Euler rates use the standard ZYX conversion from body `p,q,r`; controller attitude targets stay
  within the documented 0.40 to 0.52 rad tilt envelope, well away from the π/2 Euler singularity.

The test controller is deliberately separate from these vehicle equations. It rotates commanded
ENU acceleration into the commanded-yaw frame, derives roll and pitch from one common specific-force
vector, and limits tilt radially around that vector so combined-axis azimuth is preserved. Roll/pitch
are not independently clamped. The controller uses attitude PD control to request moments and yaw
rate is separately bounded. For equilibrium at zero roll/pitch, commanded hover thrust is `mg`.
For a constant east acceleration `a_e`, an aligned target has `θ = atan2(a_e,g)` and
`T = m sqrt(g²+a_e²)`; RK4
integration then reproduces `v_e=a_e t` and `p_e=½a_e t²` analytically. This controller is a stable
reference input, not a claim of closed-loop field performance.

For an X layout, rotor order is front-right, rear-right, rear-left, front-left. With arm `l`, yaw
moment coefficient `k_yaw`, and requested `(T, τx, τy, τz)`, the inverse allocation is

- `T1 = T/4 - τx√2/(4l) - τy√2/(4l) + τz/(4k_yaw)`
- `T2 = T/4 - τx√2/(4l) + τy√2/(4l) - τz/(4k_yaw)`
- `T3 = T/4 + τx√2/(4l) + τy√2/(4l) + τz/(4k_yaw)`
- `T4 = T/4 + τx√2/(4l) - τy√2/(4l) - τz/(4k_yaw)`.

Commands are first clipped to each rotor's `[0,max_thrust_n]`, then uniformly scaled if needed to
obey `max_total_thrust_n`. Vehicle moments are recomputed from the **saturated** commands. Parameters
must be positive and finite; the total bound must both support hover and not exceed four rotor
limits. Deterministic fixed-step RK4 is valid for small command changes and benign, moderate-rate
flight inside the configured limits. Omitted effects include blade flapping, induced-flow variation,
ground effect, rotor wake, body/rotor drag, propeller gyroscopic effects, motor/ESC/drivetrain
lag, battery sag, wind, and blade-level aero. No named-platform replication is implied. Hover,
constant-acceleration translation, controlled translation/yaw settling, independent X-mixing,
saturation, determinism, and invalid-configuration checks are in `tests/quadrotor_test.cpp`.

Evidence: `tests/quadrotor_test.cpp`, `docs/VNV_MATRIX.md`, and `configs/entity_lifecycle.json`.

## `two_body` spacecraft entities

**Assumptions.** `two_body` propagates spacecraft in an Earth-centred inertial (ECI) frame under a
point-mass Earth model. Time is scenario-epoch seconds, with ECI/ECEF coincident at `t=0`; this is a
deterministic replay convention, not a UTC/J2000 realization.

**Governing equations.** Central-gravity acceleration is `a = -GM r / |r|^3`, integrated by
fixed-step classical RK4. Schema-v2 configuration requires an explicit `eci_position_m` and
`eci_velocity_mps` pair and the `spacecraft` entity kind; playback telemetry is converted to ENU.
With `theta = omega_earth * t`, conversion to the rotating Earth-fixed frame uses
`v_ecef = Rz(-theta) (v_eci - omega_earth x r_eci)`.

**Validity and unsupported effects.** This is a replay-scale near-Earth orbit model, not an operational
orbit propagator. It has no J2, drag, third body, thrust, attitude, relativity, ephemeris, conjunction,
leap-second, polar-motion, or nutation model. Accuracy degrades for coarser steps, close approaches
to Earth, long durations, or scenarios requiring omitted perturbations. The governing-equation and
physical-constant reference is the standard two-body Kepler problem; the frame convention is stated
above rather than tied to an external ephemeris.

**Validation tolerance.** Tests cover a 7,000 km circular-orbit period and propagation from a
7,000 km perigee to a 9,000 km apogee at 1–10 s RK4 steps. Circular position is checked to 5 m,
elliptical apsides to 50 m, radius drift to 20 m, relative specific-energy drift to `1e-5`, and
angular-momentum drift to 0.2 m²/s. ECI↔ENU round trips and rotating-frame velocity are also covered.

**Evidence.** `tests/two_body_orbit_test.cpp`, `configs/spacecraft_two_body.json`, and
`docs/VNV_MATRIX.md`.

## Heterogeneous entity lifecycle

### `stationary_test` — Stationary lifecycle adapter

**Assumptions.** The adapter is a deterministic registry/lifecycle test double, not a vehicle model.

**Governing equation.** `position_m(t + dt_s) = position_m(t)`; only `time_s` advances.

**Validity envelope:** fixed ENU position in the `enu-wgs84` frame under the `fast` fidelity tier.
**Unsupported:** physical vehicle behavior, motion commands, and scenario-domain accuracy claims.

**Independent benchmark and tolerance:** `tests/entity_lifecycle_test.cpp` uses exact equality for
position invariance and fixed-step lifecycle behavior.

**References.** No physical reference applies; the analytic identity equation is the claim.

**Evidence:** `tests/entity_lifecycle_test.cpp` and the `entity_lifecycle` parity fixture.

### `constant_velocity_test` — Constant-velocity lifecycle adapter

**Assumptions.** The adapter is a deterministic registry/lifecycle test double with invariant
velocity, not a vehicle dynamics model.

**Governing equation.** `position_m(t + dt_s) = position_m(t) + velocity_mps × dt_s`.

**Validity envelope:** constant velocity in the `enu-wgs84` frame under the `fast` fidelity tier.
**Unsupported:** acceleration, control inputs, contacts, and physical vehicle accuracy claims.

**Independent benchmark and tolerance:** `tests/entity_lifecycle_test.cpp` verifies the update at
`1e-12` absolute tolerance and exact terminal/lifecycle state.

**References.** Analytic constant-velocity kinematics are the sole physical claim.

**Evidence:** `tests/entity_lifecycle_test.cpp` and the `entity_lifecycle` parity fixture.

## Dynamics

### `3dof` — Point-mass translational dynamics

- **Assumptions.** Three translational DOF; attitude is not modelled (the guidance accel is
  applied directly to the point mass). Fixed-step RK4 integration.
- **Governing equation.** `ẋ = v`, `v̇ = (F_world + m·g)/m`, where `F_world` carries thrust +
  aero drag + the applied guidance accel. Integrated with RK4 at fixed `dt`.
- **Validity limits.** No airframe lag, no angle-of-attack, no body rates — instantaneous
  acceleration response. Good for trajectory/guidance studies; not for fin/autopilot fidelity.
- **References.** Standard flat-/round-Earth point-mass EOM; Zarchan ch. 2.

### `6dof` — Rigid-body dynamics (scalar inertia)

- **Assumptions.** Six DOF: translation + attitude as a unit quaternion, with a **scalar**
  inertia (symmetric body). Body moment from the autopilot→fin chain drives attitude.
- **Governing equations.** Translational as 3DOF; rotational `ω̇ = M_body / I`,
  `q̇ = ½ q ⊗ ω`, with the quaternion renormalised each step. RK4.
- **Validity limits.** Scalar inertia ignores cross-axis (gyroscopic) coupling — fine for a
  roughly axisymmetric body but not for a body with distinct principal inertias. Aero moment
  tables are the autopilot's, not a full coupled tensor.
- **References.** Stevens & Lewis, *Aircraft Control and Simulation*, ch. 1–2 (rigid-body EOM);
  quaternion kinematics.

### `6dof_hifi` — High-fidelity rigid-body (full inertia tensor)

- **Assumptions.** Full **inertia tensor** with gyroscopic coupling in the rotational EOM
  (issue #35). Aero-moment tables (Cn/Cm) and actuator (fin rate/travel) dynamics are
  assembled by the Runner per step; this model owns the inertia tensor and the coupled
  integration.
- **Governing equations.** Euler's rigid-body equation
  `I ω̇ = M_body − ω × (I ω)`, integrated with RK4; quaternion attitude as in `6dof`. Conserves
  rotational energy and angular momentum in the torque-free limit (a verified benchmark).
- **Validity limits.** Highest-fidelity shipped airframe model; correspondingly the most
  config to specify (inertia tensor, Cn/Cm tables, actuator limits). Static-margin and
  actuator-rate assumptions in the moment block still apply.
- **References.** Stevens & Lewis ch. 1–2; Euler's equations for a rigid body with full
  inertia tensor.

---

## Sensors

### `radar` — Ground/track radar

- **Assumptions.** A fixed-position track sensor measuring **azimuth, elevation, range, and
  range-rate** to the target, each corrupted by independent zero-mean Gaussian noise
  (`sigma_az`, `sigma_el`, `sigma_range`, `sigma_range_rate`). Noise drawn from the run RNG
  via Box-Muller, in az,el,range,range-rate order (determinism-preserving).
- **Governing equations.** `az = atan2(Δy, Δx) + n_az`, `el = atan2(Δz, √(Δx²+Δy²)) + n_el`,
  `range = |Δ| + n_r`, `range_rate = (Δ·v)/|Δ| + n_ṙ`, with `Δ = tgt_pos − sensor_pos`.
- **Validity limits.** Full-state (range-resolved) → strong observability when fused. Gaussian
  white-noise model only — no clutter, multipath, glint, or detection dropouts. Fixed mounting.
- **References.** Skolnik, *Introduction to Radar Systems* (measurement model); Bar-Shalom §3
  (Cartesian↔polar measurement geometry).

### `ir` — Infrared (angles-only) seeker/track sensor

- **Assumptions.** As `radar` but **angles-only**: it reports azimuth + elevation, with no
  range or range-rate. Same Gaussian-noise model on the two angle channels.
- **Governing equations.** `az = atan2(Δy, Δx) + n_az`, `el = atan2(Δz, √(Δx²+Δy²)) + n_el`.
- **Validity limits.** **Weak range observability** — range is only recoverable through motion
  (fusion with a range-bearing sensor, or own-ship maneuver). Passive: no range/range-rate. The
  seeker noise model (white + range-dependent glint) is characterised separately for the homing
  seeker; this track-sensor channel is the white-noise az/el model.
- **References.** Bar-Shalom §3 (angles-only / bearings-only observability); IR seeker glint
  models.

### `radar_pheno` — Radar phenomenology (signal → detection)

- **Assumptions.** A `radar` track sensor with a *detection* front-end (issue #39): instead of
  always delivering a measurement, each look first forms a **signal-to-noise ratio** and passes
  it through a **CA-CFAR** detector. SNR comes from the monostatic range equation anchored at a
  reference (`snr_ref_db` for an `rcs_ref_m2` target at `range_ref_m`), scaling as `σ / R⁴`. The
  instantaneous RCS `σ` fluctuates per the configured **Swerling** case (0 non-fluctuating; I/II
  exponential / χ²-2dof; III/IV χ²-4dof). **Clutter** (`clutter_cnr_db`) and **barrage-noise ECM**
  (`jammer_jnr_db`) raise the effective noise floor, dividing SNR by `1 + CNR + JNR`. On a CFAR
  detection the same `[az, el, range, range_rate]` measurement as `radar` is produced and fused;
  on a miss the tracker coasts (predict-only) that step.
- **Governing equations.** RCS draw: Swerling-I/II `σ = σ̄·(−ln U)`; III/IV `σ = σ̄·½(−ln U₁−ln U₂)`.
  SNR (linear) `= 10^(snr_ref_db/10)·(σ/σ_ref)·(R_ref/R)⁴ / (1 + CNR + JNR)`. CA-CFAR threshold
  multiplier `α = N·(Pfa^(−1/N) − 1)` (Gandhi & Kassam, `N = num_ref_cells`); single-look detection
  probability `Pd = (1 + α/(N·(1+SNR)))^(−N)`, which collapses to `Pfa` at `SNR = 0` (noise only).
  A Bernoulli draw `U < Pd` from the run RNG decides the look. RNG order per step: RCS draw → CFAR
  Bernoulli → (on a hit) the az/el/range/range-rate Gaussian noise — fixed, so native↔WASM parity
  holds.
- **Validity limits.** Single-pulse, square-law, **non-coherent** detection; CA-CFAR loss only (no
  GO/SO/OS-CFAR, no multi-pulse integration). Range-Doppler/RCS/clutter/ECM are reduced to scalar
  SNR effects — there is no explicit range-Doppler matrix, multipath, or glint. The closed-form Pd
  assumes a homogeneous Rayleigh reference window. A credible, tested core of the full stack; finer
  fidelity (coherent integration, ambiguity functions, alternative CFAR variants) is follow-up work.
- **References.** Skolnik, *Introduction to Radar Systems* (range equation, Swerling cases);
  Gandhi & Kassam, "Analysis of CFAR processors in nonhomogeneous background," *IEEE T-AES* 24(4),
  1988 (CA-CFAR α and Pd/Pfa); Richards, *Fundamentals of Radar Signal Processing* (CFAR, detection).

### `ir_pheno` — IR phenomenology (NETD + atmosphere → detection)

- **Assumptions.** An angles-only `ir` track sensor with a NETD/atmosphere detection front-end
  (issue #39). The target's apparent thermal contrast falls as **inverse-square** with range and is
  attenuated by **Beer-Lambert** atmospheric transmission `exp(−β·R)`; the **NETD** (`netd_k`) sets
  the noise-equivalent contrast, so `SNR = contrast(R)/NETD`. The same CA-CFAR detector decides the
  look. On a detection the `[az, el]` measurement is produced, with the angular noise tied to the
  signal: stronger SNR → tighter centroid (`σ = θ_res/(k·√SNR)`, floored).
- **Governing equations.** `contrast(R) = ΔT_ref·(R_ref/R)²·exp(−β·(R−R_ref))`;
  `SNR = contrast(R)/NETD`; `σ_angle = θ_resolution/(centroid_gain·√SNR)`. CFAR Pd/Pfa as for
  `radar_pheno`. RNG order: (no signal draw — IR SNR is deterministic given geometry) CFAR Bernoulli
  → (on a hit) the two az/el Gaussian noise draws.
- **Validity limits.** Scalar NETD-limited contrast SNR; no focal-plane pixel grid, no spectral
  band model, no background-clutter statistics, no plume/temperature radiometry. Atmospheric
  transmission is a single exponential extinction coefficient (no band/altitude dependence). A
  credible core; richer focal-plane/radiometric fidelity is follow-up work.
- **References.** Hudson, *Infrared System Engineering* (NETD, contrast); Beer-Lambert atmospheric
  transmission; Gandhi & Kassam (CA-CFAR, as above).

---

## Tracking / data association

### `jpda` — Joint Probabilistic Data Association + lifecycle + track-to-track fusion

- **Assumptions.** A multi-object scene — one lethal target, `num_cso` closely-spaced objects
  (decoys), and Poisson clutter false alarms — observed by the fixed `trackers[].sensors`
  (issue #38). Selected by `trackers.association.mode == "jpda"`; the default `none` keeps the
  issue-#5 single-target fusion path byte-identical. Each sensor look yields a SET of detections;
  the associator must decide which (if any) belongs to the track before updating. The clutter is
  modelled non-parametrically (spatial density `λ` in measurement space) and the target detection
  with probability `P_D`. The track is a nearly-constant-velocity `TargetTrackEkf` per sensor; the
  per-sensor tracks are combined track-to-track.
- **Governing equations.**
  - *Validation gate.* A detection `j` is gated if its measurement NIS `dⱼ² = yⱼᵀ S⁻¹ yⱼ ≤ γ`
    (`gate_chi2`), where `yⱼ = zⱼ − h(x̂)` and `S = H P Hᵀ + R`.
  - *PDA / JPDA-marginal weights.* `βⱼ ∝ P_D · 𝒩(yⱼ; 0, S)` for each gated detection and
    `β₀ ∝ (1−P_D)·λ` for the no-detection / all-clutter hypothesis, normalised so
    `β₀ + Σⱼ βⱼ = 1`. (For a single confirmed track the JPDA marginals reduce to these PDA
    weights.)
  - *PDA update.* `x̂⁺ = x̂ + K ȳ` with `ȳ = Σⱼ βⱼ yⱼ`, and the consistency-preserving covariance
    `P⁺ = P − (1−β₀)KSKᵀ + K(Σⱼ βⱼ yⱼyⱼᵀ − ȳȳᵀ)Kᵀ` (Bar-Shalom; the last "spread of the
    innovations" term inflates `P` for the association uncertainty).
  - *Lifecycle.* M-of-N: a track confirms once associated on ≥ `confirm_m` of the last
    `confirm_n` looks and deletes after `delete_misses` consecutive misses.
  - *Track-to-track fusion.* Covariance Intersection: `P_f⁻¹ = w P_a⁻¹ + (1−w)P_b⁻¹`,
    `x_f = P_f(w P_a⁻¹ x_a + (1−w)P_b⁻¹ x_b)`, with `w∈(0,1)` chosen to minimise `tr(P_f)`
    (golden-section search; ties resolved to `w=0.5`). CI is consistent for any unknown
    cross-correlation.
  - *RNG order* (opt-in path only): per sensor, the target `detect()` draws, then one
    `measure()` per CSO, then a Poisson(`clutter_rate`) clutter count followed by uniform
    az/el/range offsets per false alarm. Pure project-`Rng` arithmetic + libm, fixed FP order →
    native/WASM bit-identical.
- **Validity limits.** Single confirmed track per sensor (the JPDA joint enumeration over
  multiple competing tracks — and full **MHT** with deferred hypotheses — is a noted follow-up;
  the lifecycle + PDA marginals are implemented solidly first). The associator is purely
  **kinematic** (gating on measurement geometry) — it is complementary to, not a replacement for,
  the feature-based `discrimination` path (issue #6). Clutter is a homogeneous Poisson field about
  the predicted measurement, not a terrain/range-dependent map. CI is deliberately conservative:
  it does not beat a single sensor for two *identical* inputs (the price of robustness to unknown
  correlation); the gain is from **complementary** information.
- **References.** Bar-Shalom & Fortmann, *Tracking and Data Association* (PDA/JPDA, validation
  gating, the PDA covariance update); Blackman & Popoli, *Design and Analysis of Modern Tracking
  Systems* (M-of-N lifecycle, MHT); Julier & Uhlmann, *A Non-divergent Estimation Algorithm in
  the Presence of Unknown Correlations* (Covariance Intersection).

---

## Environment

### `flat` — Flat-Earth gravity + USSA76 atmosphere

- **Assumptions.** Flat-Earth gravity (constant or inverse-square falloff with altitude per
  `GravityModel`) plus the **U.S. Standard Atmosphere 1976** for density/pressure/temperature.
- **Governing equations.** `g(h)` from `GravityModel`; `(ρ, p, T, a_sound)` from the piecewise
  USSA76 layers (the same model the Python `atmosphere.py` twin validates against).
- **Validity limits.** Local/short-range engagements where Earth curvature and rotation are
  negligible. USSA76 is valid ~0–86 km; clamps outside. No winds, no day/night variation.
- **References.** *U.S. Standard Atmosphere, 1976* (NOAA/NASA/USAF); flat-Earth point-mass
  gravity.

### `round` — Round-Earth ECI/ECEF + WGS-84

- **Assumptions.** Round, rotating Earth (issue #4): central + optional J2 gravity in an ECI
  frame, WGS-84 ellipsoid for geodetic↔ECEF, ECI↔ECEF rotation by Earth rate. Ground impact is
  the WGS-84 ellipsoid (`alt < 0`).
- **Governing equations.** `g = −μ r̂/|r|²` (+ J2 perturbation); WGS-84 geodetic↔ECEF closed
  form; ECI↔ECEF rotation `R(ω_⊕ t)`. Vacuum two-body energy is conserved (a verified benchmark),
  and the flat mode reproduces the prior trajectory (regression guard).
- **Validity limits.** For long-range / exo-atmospheric engagements where curvature and rotation
  matter. The atmosphere model on the round path is dispatched in the Runner; this entry covers the
  frame/gravity geometry. J2 only (no higher-order geopotential, no third-body).
- **References.** Vallado, *Fundamentals of Astrodynamics and Applications* (ECI/ECEF, J2, WGS-84).

### `round` (hi-fi) — EGM gravity + extended atmosphere/winds + rotating ECEF

- **Assumptions.** Opt-in fidelity layer on the round path (issue #41): truncated zonal
  spherical-harmonic gravity (J2/J3/J4), an extended atmosphere above the USSA76 ceiling plus a
  parameterized wind profile, and a full rotating-ECEF propagation option with explicit
  Coriolis/centrifugal terms.
- **Governing equations.** Zonal geopotential through J4; exponential/layered atmosphere
  extension; ECEF EOM with `-2 omega x v - omega x (omega x r)`.
- **Validity limits.** Reduced upper atmosphere (no F10.7/Ap/diurnal/seasonal terms — full
  NRLMSISE-00 is a follow-up); zonal-only geopotential (no tesseral/sectoral, no third body). The
  hi-fi round path is the unguided ballistic case, matching the base round path.
- **Evidence.** `env_fidelity_test` (J2-only reduces to central+J2 bit-for-bit; WGS-84 surface
  gravity pole>equator; vacuum energy drift 2.7e-7/orbit; atmosphere handover continuous; ECEF<->ECI
  agree <1 m / <5 cm/s). Config `configs/ballistic_round_hifi.json`.
- **References.** Vallado (geopotential, ECEF); *U.S. Standard Atmosphere 1976* (base atmosphere).

---

## Threats (target maneuver)

### `constant` — Non-maneuvering (ballistic / constant-velocity) target

- **Assumptions.** The target applies **zero** commanded lateral acceleration; its path is set
  by its launch state + environment (ballistic) only.
- **Governing equation.** `a_target = 0`.
- **Validity limits.** The benign baseline. PN is optimal against it; not representative of an
  evasive threat.
- **References.** n/a (null maneuver).

### `weave` — Sinusoidal lateral weave

- **Assumptions.** A constant-amplitude sinusoidal lateral acceleration, **horizontal and
  perpendicular** to the target's ground track. Drives the augmented-PN / IMM benchmarks.
- **Governing equation.**
  `a_target = perp · (g_man · 9.80665 · sin(2π f t + φ))`, where `perp` is the in-plane unit
  vector perpendicular to the horizontal velocity, `g_man = target.maneuver_g`,
  `f = target.maneuver_freq`, `φ = target.maneuver_phase_deg`.
- **Validity limits.** A canonical evasive maneuver for stressing guidance/estimation; a single
  sinusoid, horizontal plane only. Degenerates to no maneuver if the target's horizontal speed
  is ~0.
- **References.** Zarchan ch. 4 (weaving-target case for Augmented PN).

### `icbm` — Multi-stage boosting ICBM

- **Assumptions.** A serial stack of boosting stages (`target.icbm.stages`) plus a payload
  (`payload_mass_kg`). Each stage thrusts along the velocity vector for its `burn_time_s`, burning
  `propellant_mass_kg` linearly; at burn-out the spent stage's `dry_mass_kg` is jettisoned (the
  staging event) and the next stage ignites. After the last stage the threat coasts ballistically.
  Gravity is constant `g0` (the threat supplies its own gravity; the flat-Earth target propagation
  does not otherwise gravitate the target).
- **Governing equations.** During stage *k*'s burn,
  `a = ĝ·thrust_n_k / m(t)  +  (0,0,−g0)`, where `ĝ = v̂` (velocity direction) and the mass
  schedule is `m(t) = M0 − Σ(jettisoned dry+propellant) − (propellant burned in the active stage)`,
  `M0 = payload + Σ_k (dry_mass_kg_k + propellant_mass_kg_k)`. After the final burn-out
  `a = (0,0,−g0)` (ballistic midcourse).
- **Validity limits.** A point-mass boost model: thrust along velocity, linear burn, flat-Earth
  constant gravity, no atmospheric drag on the threat. It reproduces the characteristic lofted
  ICBM arc (apogee of order 10³ km, downrange of order 10³ km for a near-vertical loft) and the
  discrete staging mass drops, but it is not a round-Earth great-circle range model.
- **References.** Boost-phase rocket staging (Tsiolkovsky/serial staging); minimum-energy vs
  lofted ballistic trajectories (Wertz, *Orbit & Constellation Design*).

### `hgv` — Hypersonic glide vehicle (skip-glide)

- **Assumptions.** A lifting reentry body. Below `pull_up_alt_m` it develops aerodynamic lift
  perpendicular to its velocity in the vertical plane, magnitude `(L/D)·drag`, directed "up";
  drag opposes velocity. The atmosphere is a self-contained exponential profile
  (`ρ = rho0·exp(−h/scale_height_m)`) so the threat does not depend on the interceptor-side aero.
  Drag deceleration is `q/β = ½ρV²/ballistic_coeff`. Gravity is constant `g0`.
- **Governing equations.**
  `a = (0,0,−g0) − v̂·(½ρV²/β) + n̂·(L/D)·(½ρV²/β)`, where `v̂` is the velocity direction,
  `n̂` the in-plane unit vector perpendicular to `v̂` toward `+z`, `β = ballistic_coeff`, and the
  lift term is gated off above `pull_up_alt_m`.
- **Validity limits.** Reproduces the qualitative **skip-glide oscillation** (repeated altitude
  pull-ups) and the monotone L/D→downrange dependence (higher L/D glides farther). It is a
  vertical-plane point-mass model: no banking/cross-range, no thermodynamics, an exponential
  (not USSA76) atmosphere, constant flat-Earth gravity.
- **References.** Sänger–Bredt skip-glide trajectory; Eggers boost-glide analysis;
  Allen–Eggers reentry.

### `rv_penaids` — Reentry vehicle + penetration aids

- **Assumptions.** The lethal reentry vehicle (RV) is a heavy ballistic body: `accel` is gravity
  only. A dispenser releases `penaid_count` lighter penaids/decoys about the RV at `deploy_time_s`
  with a deterministic radial dispense pattern (`deploy_dv_mps`); penaids carry an extra
  atmospheric deceleration (`penaid_decel_mps2`) because their lower ballistic coefficient sheds
  speed faster than the heavy RV. That deceleration difference is the kinematic discrimination cue
  consumed by the discrimination stack (issue #6).
- **Governing equations.** RV: `a = (0,0,−g0)`. Penaid *i* (after deploy): velocity offset
  `Δv_i = (ê₁cos θ_i + ê₂ sin θ_i)·deploy_dv_mps` with `θ_i = 2πi/N` in the plane ⟂ to the RV
  velocity; propagation `a = (0,0,−g0) − v̂·penaid_decel_mps2`. Scoring: a penaid is correctly
  classified when its deceleration feature exceeds the RV's (always true for `penaid_decel_mps2 > 0`).
- **Validity limits.** Deterministic kinematic deployment (no RNG) and a single scalar
  deceleration feature; the richer noisy multi-feature signature model lives in the `decoys` block
  (issue #6). The RV itself does not maneuver. Penaids separate from the RV over tens of seconds.
- **References.** Reentry-vehicle penetration aids / decoy discrimination (ballistic-coefficient
  separation); see also the `decoys` discrimination model.
</content>
</invoke>

---

## Engagement campaigns

> **Not a Registry model.** The campaign layer is **scenario-level orchestration**
> (`core/src/scenario/ManyOnMany.cpp`), not a key resolved by `Registry.cpp`, so it adds **no**
> V&V-matrix row. Its evidence is the GoogleTest suite `tests/many_on_many_test.cpp`. The
> per-engagement physics it orchestrates is the same `runSimulation()` documented above; nothing
> here changes a single-engagement run (the default path is byte-identical).

### `many_on_many` — N interceptors vs M threats (salvo / shoot-look-shoot / raid) + WTA

- **Assumptions.** Opt-in via `many_on_many.enabled` (issue #45). The campaign scores every
  interceptor×threat pairing by running the *same* deterministic `runSimulation()` (the
  interceptor's launch spec drives `vehicle`, the threat spec drives `target`), converts the
  analytic CPA **miss distance** into a **single-shot P(kill)** with a Gaussian lethality (Carleton)
  damage function, solves a deterministic **weapon-target assignment (WTA)** that maximizes expected
  kills, and plays out a doctrine. Threats are treated as **independent** for the campaign rollup
  (per-threat kill probabilities multiply); each interceptor is a single round (expended on firing).
- **Governing equations.**
  - Single-shot kill: `Pssk = pk_max · exp(−½ (miss / pk_sigma_m)²)`.
  - Cumulative kill of `k` independent shots on one threat: `Pk = 1 − ∏ᵢ (1 − Psski)`.
  - WTA (greedy): repeatedly commit the highest-`Pssk` remaining `(weapon, threat)` pairing, one
    weapon per threat per wave; ties broken by lowest index → deterministic. The `auction` variant
    is a Bertsekas ascending-price auction over the same P(kill) matrix and reaches the same optimal
    one-to-one matching on a clean matrix.
  - Doctrines: **salvo** commits `shots_per_threat` weapons to each threat at once; **shoot-look-
    shoot** fires one weapon per surviving threat per wave, *assesses* the outcome (a threat is
    assessed killed once its cumulative `Pk ≥ 0.5`), and re-engages only survivors for up to
    `max_waves` waves; **raid** defends against `M` threats with a finite inventory, surplus weapons
    backing up the threats round-robin via repeated WTA passes.
  - Rollup: `leakers` = threats with cumulative `Pk < 0.5`; `expected_leakage = Σ(1 − Pkₜ)`;
    `P(raid annihilation) = ∏ₜ Pkₜ`. With `num_trials > 1` each committed shot's kill is a Bernoulli
    draw from a seeded project `Rng` (no `std` distribution → native↔WASM identical), giving a Monte
    Carlo `mean_leakage` and `P(annihilation)`.
- **Validity limits.** The P(kill) is a function of the deterministic CPA miss only — there is no
  fuzing/fragmentation model, no shot-to-shot correlation, and no inter-threat coupling (each
  pairing is an independent engagement; threats do not interact or shadow one another). Salvo/raid
  assignment is one weapon per threat per wave (no simultaneous multi-weapon optimization within a
  wave). Shoot-look-shoot assessment is a P(kill) threshold, not a sensed kill verdict. The campaign
  is **CLI/SDK-only** (it is not exposed through the single-engagement WASM `run_sim` entry), so
  WASM parity is unaffected.
- **References.** Hosein & Athans, *Weapon-target assignment* (preferential defense); Bertsekas,
  *Auction algorithms* for assignment; Carleton damage function / Gaussian lethality (Driels,
  *Weaponeering*); shoot-look-shoot fire doctrine (Wagner et al., *Naval Operations Analysis*).

## Battle management / C2 (sensor tasking + datalink)

> **Not a Registry model.** The battle-management layer is **scenario-level orchestration** layered
> onto the existing fused-track (issue #5) + cueing/launch-on-track (issue #8) paths, not a key
> resolved by `Registry.cpp`. Its evidence is the GoogleTest suite `tests/bmc2_test.cpp`. It is
> opt-in via `trackers.datalink.enabled`; with the datalink disabled (default) the fused picture
> feeds the cue/guidance every step exactly as before and every existing run is **byte-identical**.

### `datalink` — Fire-control C2 datalink latency + dropout

- **Assumptions.** Opt-in via `trackers.datalink.enabled` (issue #46, requires `trackers.enabled`).
  The sensor network (ground radar + space IR, fused by the `TargetTrackEkf`/JPDA stack into one
  track picture) feeds the **C2 decision** (launch-on-track) and **terminal guidance** through a
  comms link with a finite transport+processing **latency** and stochastic message **dropout**. The
  fused estimate is the *truth-ish* picture; what the interceptor actually consumes is the
  **delivered** picture: delayed and, on a lost message, **stale** (the last delivered picture is
  held). The C2 launch criterion (track-covariance trace or timeout) is unchanged — what degrades is
  the *aim*: the constant-velocity lead solution and PN/APN both steer off where the threat **was**.
- **Governing equations.** With step `dt_s` and configured `latency_s`, the delivered estimate at
  step `k` is the offered fused estimate from `n = round(latency_s / dt_s)` steps earlier:
  `x_delivered[k] = x_fused[k − n]` (a FIFO delay line). Each step a Bernoulli **dropout** is drawn
  from the seeded project `Rng`: with probability `dropout_prob` the message is lost and the held
  picture is reused, `x_delivered[k] = x_delivered_last`, ageing the picture by another `dt_s`. The
  cue and the engagement geometry `est = computeEngagement(veh, target@x_delivered)` both run on this
  delivered state; the analytic-CPA **miss** (and the Gaussian-lethality single-shot
  `Pssk = pk_max·exp(−½(miss/pk_sigma_m)²)`) are always scored against the **true** threat, so a
  stale picture shows up directly as a larger miss / lower P(kill).
- **Behaviour (representative sweep, `bmc2_datalink`-class geometry, weaving threat).** A staler
  picture monotonically degrades P(kill); the fused network beats either single sensor:

  | latency_s (no dropout) | miss [m] | P(kill) | intercept |
  |---|---|---|---|
  | 0.00 | 2.56 | 0.834 | ✓ |
  | 0.10 | 15.94 | 0.006 | ✗ |
  | 0.20 | 31.05 | 0.000 | ✗ |
  | 0.40 | 60.32 | 0.000 | ✗ |
  | 0.80 | 118.80 | 0.000 | ✗ |
  | 1.50 | 215.11 | 0.000 | ✗ |

  Dropout (latency_s = 0.10, mean over 40 seeds): mean miss 15.22 → 15.58 → 16.30 → 20.89 m as
  `dropout_prob` rises 0.0 → 0.3 → 0.6 → 0.9. Network vs single sensor (fresh link): radar-only miss
  3.67 m (P(kill) 0.725, no intercept), IR-only (angles-only, no range) 470.7 m, **fused network
  2.56 m (P(kill) 0.834, intercept)**.
- **Validity limits.** The latency is a fixed transport+processing delay rounded to whole steps (no
  jitter distribution, no bandwidth/queueing model); dropout is an i.i.d. per-step Bernoulli (no
  burst-loss correlation). A held message coasts the *last delivered estimate*, not a model-based
  extrapolation of it. The link carries the already-fused picture (it does not re-task or schedule
  individual sensors mid-engagement). Determinism/parity: the single dropout draw lives entirely
  inside the opt-in branch (default RNG order untouched), uses the project `Rng` only (no `std`
  distribution), and `round()`/`floor()` (libm) is used only on this new opt-in path → native↔WASM
  identical.
- **References.** Stale-track / latency effects on fire-control quality (Blackman & Popoli,
  *Design and Analysis of Modern Tracking Systems*, track-to-track + network-level chapters);
  Carleton/Gaussian lethality (Driels, *Weaponeering*).
