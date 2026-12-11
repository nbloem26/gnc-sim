/**
 * Scenario-authoring helpers (issue #120).
 *
 * Pure, framework-free functions that turn entities placed on the Cesium globe
 * into a runnable SimConfig. The geometry is the exact INVERSE of the web-map
 * ENU->geodetic projection in `enuToGeodetic.ts` (DATA_CONTRACT §6 small-area
 * equirectangular approximation), so a position authored on the globe and then
 * replayed by the globe round-trips to the same lat/lon.
 *
 *   forward (enuToGeodetic):  dLat = north / 111320
 *                             dLon = east  / (111320 * cos(lat0))
 *   inverse (here):           north = dLat * 111320
 *                             east  = dLon * 111320 * cos(lat0)
 *
 * ENU axes: x = East, y = North, z = Up (metres). The origin is the launch
 * site's geodetic {lat0_deg, lon0_deg, alt0_m}; the threat's pos0 is ENU metres
 * relative to that origin.
 */

import type {
  EntityConfig,
  EntitySimConfig,
  LegacySimConfig,
  SimConfig,
  OriginConfig,
} from './types';
import { enuToLatLonAlt } from './enuToGeodetic';

const M_PER_DEG = 111320; // metres per degree of latitude (mean) — matches enuToGeodetic

/** A geodetic point picked on the globe. */
export interface GeodeticPoint {
  lat_deg: number;
  lon_deg: number;
  alt_m: number;
}

/**
 * Inverse of `enuToLatLonAlt`: project a geodetic point to local-tangent-plane
 * ENU metres about a geodetic origin. Returns [east, north, up].
 */
export function geodeticToEnu(
  p: GeodeticPoint,
  origin: OriginConfig,
): [number, number, number] {
  const cosLat0 = Math.cos((origin.lat0_deg * Math.PI) / 180);
  const safeCos = Math.abs(cosLat0) < 1e-9 ? 1e-9 : cosLat0;
  const north = (p.lat_deg - origin.lat0_deg) * M_PER_DEG;
  const east = (p.lon_deg - origin.lon0_deg) * M_PER_DEG * safeCos;
  const up = p.alt_m - origin.alt0_m;
  return [east, north, up];
}

/** The visually-authorable knobs collected from the globe UI. */
export interface AuthoredScenario {
  /** Launch site -> geodetic origin. */
  launch: GeodeticPoint;
  /** Threat geodetic position -> target.pos0 (ENU about origin). */
  threat: GeodeticPoint;
  /** Optional sensor position with a coverage dome (visual only; not in core). */
  sensor?: GeodeticPoint;
  /** Sensor coverage range [m] (dome radius) — visual only. */
  sensorRange_m?: number;
  // Inline-editable numbers:
  launch_speed_m_s: number;
  launch_elevation_deg: number;
  launch_azimuth_deg: number;
  /** Threat speed [m/s] along a horizontal heading (bearing from North, CW). */
  threat_speed_m_s: number;
  /** Threat ground heading [deg], clockwise from North. */
  threat_heading_deg: number;
  /** Threat vertical velocity [m/s], +up. */
  threat_climb_m_s: number;
  /** Threat maneuver kind passed through to target.maneuver. */
  threat_maneuver: string;
}

/**
 * Convert an authored-threat horizontal speed/heading + climb rate into an ENU
 * velocity triple [vx_east, vy_north, vz_up], in m/s.
 */
export function threatVelocityEnu(
  speed_m_s: number,
  heading_deg: number,
  climb_m_s: number,
): [number, number, number] {
  const hdg = (heading_deg * Math.PI) / 180;
  // Heading is clockwise from North: East = sin, North = cos.
  const vx_east = speed_m_s * Math.sin(hdg);
  const vy_north = speed_m_s * Math.cos(hdg);
  return [vx_east, vy_north, climb_m_s];
}

/**
 * Build a runnable SimConfig from an authored scenario. `base` is an optional
 * preset SimConfig whose non-authored blocks (env/aero/guidance.law/sensors/
 * nav/trackers/... and other contract fields) pass through verbatim — exactly
 * like ParamForm.buildConfig. When `base` is null a minimal homing config is
 * synthesized so authoring works offline / in mock mode.
 */
export function buildAuthoredConfig(
  s: AuthoredScenario,
  base: LegacySimConfig | null,
): LegacySimConfig {
  const origin: OriginConfig = {
    lat0_deg: s.launch.lat_deg,
    lon0_deg: s.launch.lon_deg,
    alt0_m: s.launch.alt_m,
  };
  const pos0 = geodeticToEnu(s.threat, origin);
  const vel0 = threatVelocityEnu(
    s.threat_speed_m_s,
    s.threat_heading_deg,
    s.threat_climb_m_s,
  );

  const src: LegacySimConfig = base ?? {
    scenario: 'homing',
    model: '3dof',
    seed: 1,
    dt: 0.005,
    t_end: 40.0,
    integrator: 'rk4',
    origin,
    env: { g0: 9.80665, altitude_dependent_g: false, atmosphere: true },
    vehicle: {
      pos0: [0, 0, 0],
      launch_speed: 900,
      launch_elevation_deg: 42,
      launch_azimuth_deg: 0,
      mass0: 22.0,
    },
    guidance: { law: 'pronav', nav_constant: 4.0, max_accel: 400.0 },
    sensors: { enable: false },
    target: { pos0, vel0, maneuver: 'constant' },
  };

  return {
    ...src,
    origin,
    vehicle: {
      ...src.vehicle,
      // The interceptor always launches from the origin.
      pos0: [0, 0, 0],
      launch_speed: s.launch_speed_m_s,
      launch_elevation_deg: s.launch_elevation_deg,
      launch_azimuth_deg: s.launch_azimuth_deg,
    },
    target: {
      ...src.target,
      pos0,
      vel0,
      maneuver: s.threat_maneuver,
    },
  };
}

/** Derive an AuthoredScenario seeded from a preset SimConfig (round-trip start). */
export type DomainArchetype = 'fixed_wing' | 'ground_vehicle' | 'surface_vessel';

export const ENTITY_MODEL_OPTIONS: Record<
  DomainArchetype,
  { label: string; kind: EntityConfig['kind']; model: string }
> = {
  fixed_wing: { label: 'Fixed-wing aircraft', kind: 'aircraft', model: 'fixed_wing_3dof' },
  ground_vehicle: { label: 'Ground vehicle', kind: 'ground_vehicle', model: 'kinematic_bicycle' },
  surface_vessel: { label: 'Surface vessel', kind: 'surface_vessel', model: 'surface_vessel_kinematic' },
};

export const FAST_ENTITY_MODELS: Record<string, string> = {
  aircraft: 'fixed_wing_3dof',
  ground_vehicle: 'kinematic_bicycle',
  surface_vessel: 'surface_vessel_kinematic',
};

export const FIXED_WING_ARCHETYPES = ['transport', 'trainer', 'small_uav'] as const;

export function createDefaultEntity(domain: DomainArchetype, entityNumber = 1): EntityConfig {
  const option = ENTITY_MODEL_OPTIONS[domain];
  const shared = { entity_id: `${domain}-${entityNumber}`, kind: option.kind, model: option.model };
  if (domain === 'fixed_wing') {
    return { ...shared, initial: { archetype: 'transport', position_m: [0, 0, 1000], velocity_mps: [100, 0, 0], heading_rad: 0, desired_speed_mps: 100, desired_heading_rad: 0, desired_fpa_rad: 0 } };
  }
  if (domain === 'ground_vehicle') {
    return { ...shared, initial: { position_m: [0, 0, 0], velocity_mps: [12, 0, 0], heading_rad: 0, wheelbase_m: 2.7, max_steering_rad: 0.6, max_speed_mps: 55, max_accel_mps2: 6 } };
  }
  return { ...shared, initial: { position_m: [0, 0, 0], velocity_mps: [8, 0, 0], heading_rad: 0, desired_speed_mps: 8, desired_heading_rad: 0, max_speed_mps: 25, max_turn_radps: 0.25, current_east_mps: 0, current_north_mps: 0 } };
}

/** Schema-v2 mixed aircraft/car/boat preset. IDs are stable and survive export/import. */
export function buildMixedDomainPreset(
  origin: OriginConfig = { lat0_deg: 28.4889, lon0_deg: -80.5778, alt0_m: 0 },
): EntitySimConfig {
  const aircraft = createDefaultEntity('fixed_wing');
  aircraft.entity_id = 'aircraft-1';
  aircraft.initial = { ...aircraft.initial, position_m: [1000, 500, 3000], velocity_mps: [100, 20, 5], heading_rad: 0.1974, desired_heading_rad: 0.1974, desired_fpa_rad: 0.049 };
  const car = createDefaultEntity('ground_vehicle');
  car.entity_id = 'ground-1';
  const boat = createDefaultEntity('surface_vessel');
  boat.entity_id = 'vessel-1';
  boat.initial = { ...boat.initial, current_east_mps: 0.5 };
  return { schema_version: 2, scenario_id: 'mixed-aircraft-car-boat', frame: 'enu-wgs84', origin, start_time_s: 0, end_time_s: 60, dt_s: 0.01, seed: 42, entities: [aircraft, car, boat] };
}

const finite = (value: unknown): value is number =>
  typeof value === 'number' && Number.isFinite(value);

/** Validate schema-v2 values using the same public invariants as the C++ parser/models. */
export function validateScenarioConfig(config: unknown): string[] {
  const errors: string[] = [];
  if (!config || typeof config !== 'object') return ['scenario must be a JSON object'];
  const c = config as Record<string, unknown>;
  const schemaVersion = c.schema_version ?? 1;
  if (schemaVersion !== 1 && schemaVersion !== 2) {
    errors.push(`unsupported config schema_version ${String(schemaVersion)}; supported versions are 1 and 2`);
  }
  if (schemaVersion !== 2) {
    const dt = finite(c.dt) ? c.dt : NaN;
    const end = finite(c.t_end) ? c.t_end : NaN;
    if (!(dt > 0)) errors.push('dt must be positive');
    if (!(end >= 0)) errors.push('t_end must be non-negative');
    const origin = c.origin as Record<string, unknown> | undefined;
    if (!origin || !finite(origin.lat0_deg) || !finite(origin.lon0_deg) || !finite(origin.alt0_m)) {
      errors.push('origin requires finite lat0_deg, lon0_deg, and alt0_m values');
    }
    const vehicle = c.vehicle as Record<string, unknown> | undefined;
    const target = c.target as Record<string, unknown> | undefined;
    if (!vehicle || !Array.isArray(vehicle.pos0) || vehicle.pos0.length !== 3) errors.push('vehicle.pos0 must be a 3-vector');
    if (!target || !Array.isArray(target.pos0) || target.pos0.length !== 3 || !Array.isArray(target.vel0) || target.vel0.length !== 3) {
      errors.push('target requires pos0 and vel0 3-vectors');
    }
    return errors;
  }

  if (typeof c.scenario_id !== 'string' || c.scenario_id.trim() === '') errors.push('scenario_id must be a non-empty string');
  if (c.frame !== 'enu-wgs84') errors.push("frame must be 'enu-wgs84'");
  const origin = c.origin as Record<string, unknown> | undefined;
  if (!origin || !finite(origin.lat0_deg) || !finite(origin.lon0_deg) || !finite(origin.alt0_m)) {
    errors.push('origin requires finite lat0_deg, lon0_deg, and alt0_m values');
  } else {
    if (origin.lat0_deg < -90 || origin.lat0_deg > 90) errors.push('origin lat0_deg must be within [-90, 90]');
    if (origin.lon0_deg < -180 || origin.lon0_deg > 180) errors.push('origin lon0_deg must be within [-180, 180]');
  }
  const rawSeed = c.seed;
  const seedIsValid =
    (typeof rawSeed === 'number' && Number.isSafeInteger(rawSeed) && rawSeed >= 0) ||
    (typeof rawSeed === 'string' &&
      /^\d+$/.test(rawSeed) &&
      (() => {
        try {
          return BigInt(rawSeed) <= 18446744073709551615n;
        } catch {
          return false;
        }
      })());
  if (!seedIsValid) errors.push('seed must be an unsigned 64-bit integer');
  const start = finite(c.start_time_s) ? c.start_time_s : 0;
  const end = finite(c.end_time_s) ? c.end_time_s : NaN;
  const dt = finite(c.dt_s) ? c.dt_s : NaN;
  if (!finite(c.start_time_s) || start < 0) errors.push('start_time_s must be finite and non-negative');
  if (!(dt > 0)) errors.push('dt_s must be finite and positive');
  if (!(end >= start)) errors.push('end_time_s must be finite and at least start_time_s');
  if (!Array.isArray(c.entities) || c.entities.length === 0) errors.push('entities must be a non-empty array');

  const ids = new Set<string>();
  if (Array.isArray(c.entities)) {
    c.entities.forEach((raw, index) => {
      if (!raw || typeof raw !== 'object') {
        errors.push(`entity ${index + 1} must be an object`);
        return;
      }
      const entity = raw as Record<string, unknown>;
      const id = typeof entity.entity_id === 'string' ? entity.entity_id.trim() : '';
      if (!id) errors.push(`entity ${index + 1} entity_id must be non-empty`);
      if (id && ids.has(id)) errors.push(`duplicate entity_id '${id}'`);
      if (id) ids.add(id);

      const kind = String(entity.kind);
      const model = typeof entity.model === 'string' ? entity.model : '';
      if (!['aircraft', 'ground_vehicle', 'surface_vessel', 'spacecraft', 'test'].includes(kind)) errors.push(`entity '${id}' has unknown kind '${kind}'`);
      if (!model) {
        errors.push(`entity '${id}' model must be non-empty`);
      } else {
        const modelForKind = FAST_ENTITY_MODELS[kind];
        if (modelForKind !== model) errors.push(`entity '${id}' model '${model}' is unavailable for kind '${kind}' in the authoring fast tier`);
      }
      const initial = entity.initial as Record<string, unknown> | undefined;
      if (!initial || typeof initial !== 'object') {
        errors.push(`entity '${id}' requires an initial object`);
        return;
      }
      for (const key of ['position_m', 'velocity_mps']) {
        const vector = initial[key];
        if (!Array.isArray(vector) || vector.length !== 3 || !vector.every(finite)) errors.push(`entity '${id}' initial ${key} must be a finite 3-vector`);
      }
      if (kind === 'aircraft' && initial.archetype !== undefined &&
          !FIXED_WING_ARCHETYPES.includes(String(initial.archetype) as typeof FIXED_WING_ARCHETYPES[number])) {
        errors.push(`entity '${id}' has unknown fixed-wing archetype '${String(initial.archetype)}'`);
      }
      for (const key of [
        'heading_rad', 'flight_path_angle_rad', 'desired_speed_mps',
        'desired_heading_rad', 'desired_fpa_rad', 'wheelbase_m',
        'max_steering_rad', 'max_speed_mps', 'max_accel_mps2',
        'max_turn_radps', 'current_east_mps', 'current_north_mps',
      ]) {
        if (key in initial && !finite(initial[key])) {
          errors.push(`entity '${id}' initial ${key} must be finite when provided`);
        }
      }
      if (initial.waypoints_m !== undefined &&
          (!Array.isArray(initial.waypoints_m) ||
           !initial.waypoints_m.every((waypoint) =>
             Array.isArray(waypoint) && waypoint.length === 3 && waypoint.every(finite)))) {
        errors.push(`entity '${id}' initial waypoints_m entries must be finite 3-vectors`);
      }
    });
  }
  return errors;
}

export function validateMixedScenario(config: unknown): string[] {
  return validateScenarioConfig(config);
}

export function parseScenarioJson(json: string): SimConfig {
  let parsed: unknown;
  try { parsed = JSON.parse(json); }
  catch (error) { throw new Error(`Invalid scenario JSON: ${error instanceof Error ? error.message : String(error)}`); }
  const errors = validateScenarioConfig(parsed);
  if (errors.length) throw new Error(errors.join('; '));
  return parsed as SimConfig;
}

export function importScenarioJson(json: string): SimConfig {
  return parseScenarioJson(json);
}

export function exportScenarioJson(config: SimConfig): string {
  const errors = validateScenarioConfig(config);
  if (errors.length) throw new Error(errors.join('; '));
  return JSON.stringify(config, null, 2);
}

export function cloneScenarioConfig<T extends SimConfig>(config: T): T {
  return JSON.parse(JSON.stringify(config)) as T;
}

export function authoredFromConfig(cfg: LegacySimConfig): AuthoredScenario {
  const origin = cfg.origin;
  const velocity = cfg.target.vel0;
  const speed = Math.hypot(velocity[0], velocity[1]);
  const headingDeg = speed > 1e-6 ? (Math.atan2(velocity[0], velocity[1]) * 180) / Math.PI : 0;
  const threat = enuToLatLonAlt(
    cfg.target.pos0[0],
    cfg.target.pos0[1],
    cfg.target.pos0[2],
    origin.lat0_deg,
    origin.lon0_deg,
    origin.alt0_m,
  );
  return {
    launch: { lat_deg: origin.lat0_deg, lon_deg: origin.lon0_deg, alt_m: origin.alt0_m },
    threat,
    launch_speed_m_s: cfg.vehicle.launch_speed,
    launch_elevation_deg: cfg.vehicle.launch_elevation_deg,
    launch_azimuth_deg: cfg.vehicle.launch_azimuth_deg,
    threat_speed_m_s: speed,
    threat_heading_deg: (headingDeg + 360) % 360,
    threat_climb_m_s: velocity[2] ?? 0,
    threat_maneuver: cfg.target?.maneuver ?? 'constant',
  };
}
