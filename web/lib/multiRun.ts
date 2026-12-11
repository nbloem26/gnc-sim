import type { SimResult, SimSeed } from './types';

export const OVERLAY_LIMIT = 4;

export interface RunRegistryArtifactProvenance {
  artifact_id: number;
  run_id: number;
  kind: string;
  path: string;
  sha256: string | null;
  size_bytes: number | null;
}

export interface RunProvenance {
  imported_at?: string;
  file_name?: string;
  source: 'file' | 'local-registry' | 'current-run' | 'mock';
  git_sha?: string;
  config_hash?: string;
  schema_version?: number;
  run_id?: number;
  experiment_id?: number | null;
  campaign_id?: number | null;
  kind?: string;
  name?: string | null;
  scenario?: string;
  model?: string;
  model_tier?: string | null;
  seed?: SimSeed;
  git_revision?: string;
  git_dirty?: boolean;
  git_version?: string;
  config_schema_version?: number;
  status?: string;
  created_utc?: string;
  completed_utc?: string | null;
  tags?: string[];
  artifacts?: RunRegistryArtifactProvenance[];
  notes?: string;
}

export interface ReplayRun {
  id: string;
  label: string;
  color: string;
  result: SimResult;
  provenance: RunProvenance;
}

export interface ReplayUrlState {
  runIds: string[];
  visibleRunIds: string[];
  selectedRunId: string;
  time_s: number;
}

export interface ReplayChannel {
  name: string;
  unit: string;
  value: unknown;
}

const CHANNEL_UNITS: Record<string, string> = {
  t: 's',
  veh_x: 'm', veh_y: 'm', veh_z: 'm',
  veh_vx: 'm/s', veh_vy: 'm/s', veh_vz: 'm/s',
  tgt_x: 'm', tgt_y: 'm', tgt_z: 'm',
  tgt_vx: 'm/s', tgt_vy: 'm/s', tgt_vz: 'm/s',
  nav_x: 'm', nav_y: 'm', nav_z: 'm',
  track_x: 'm', track_y: 'm', track_z: 'm',
  accel_cmd_x: 'm/s²', accel_cmd_y: 'm/s²', accel_cmd_z: 'm/s²',
  imu_accel_true_x: 'm/s²', imu_accel_meas_x: 'm/s²',
  imu_gyro_true_x: 'rad/s', imu_gyro_meas_x: 'rad/s',
  roll: 'rad', pitch: 'rad', yaw: 'rad', los_angle: 'rad', seeker_los_true: 'rad', seeker_los_meas: 'rad',
  los_rate: 'rad/s',
  mass: 'kg', thrust: 'N', v_closing: 'm/s', range: 'm', miss_distance: 'm', intercept_time: 's',
  mach: '1', nav_nis: '1', track_nis: '1', selected_obj: '1', discrim_correct: '1', discrim_margin: '1',
  position_m: 'm', velocity_mps: 'm/s', timestamps_s: 's',
};

const ANGLE_CHANNELS = new Set([
  'roll', 'pitch', 'yaw', 'los_angle', 'seeker_los_true', 'seeker_los_meas',
]);
const DISCRETE_CHANNELS = new Set(['selected_obj', 'discrim_correct']);

export function unitForChannel(name: string): string {
  return CHANNEL_UNITS[name] ?? '1';
}

function isRecord(value: unknown): value is Record<string, unknown> {
  return typeof value === 'object' && value !== null;
}

function finiteNumber(value: unknown, name: string): number {
  if (typeof value !== 'number' || !Number.isFinite(value)) {
    throw new Error(`Invalid result: ${name} must be a finite number.`);
  }
  return value;
}

function finiteArray(value: unknown, name: string): number[] {
  if (!Array.isArray(value) || !value.every((entry) => typeof entry === 'number' && Number.isFinite(entry))) {
    throw new Error(`Invalid result: ${name} must be a finite-number array.`);
  }
  return value as number[];
}

function validateOrigin(value: unknown): void {
  if (!isRecord(value)) throw new Error('Invalid result: origin is missing.');
  finiteNumber(value.lat0_deg, 'origin.lat0_deg');
  finiteNumber(value.lon0_deg, 'origin.lon0_deg');
  finiteNumber(value.alt0_m, 'origin.alt0_m');
}

function validateTimes(times_s: number[], name: string): void {
  if (times_s.some((time_s, index) => index > 0 && time_s <= times_s[index - 1])) {
    throw new Error(`Invalid result: ${name} must be strictly increasing.`);
  }
}

export function validateResult(value: unknown): SimResult {
  if (!isRecord(value)) throw new Error('Invalid result: expected a JSON object.');
  if (value.schema_version !== undefined && value.schema_version !== 1 && value.schema_version !== 2) {
    throw new Error(`Unsupported result schema version: ${String(value.schema_version)}`);
  }
  validateOrigin(value.origin);
  if (value.schema_version === 2) {
    const timestamps = finiteArray(value.timestamps_s, 'timestamps_s');
    if (timestamps.length === 0) throw new Error('Invalid result: timestamps_s is empty.');
    validateTimes(timestamps, 'timestamps_s');
    if (!Array.isArray(value.entities) || value.entities.length === 0) {
      throw new Error('Invalid result: entities is empty.');
    }
    for (const [entityIndex, entity] of value.entities.entries()) {
      if (!isRecord(entity) || !isRecord(entity.channels)) {
        throw new Error(`Invalid result: entities[${entityIndex}] is malformed.`);
      }
      if (typeof entity.entity_id !== 'string' || !entity.entity_id) {
        throw new Error(`Invalid result: entities[${entityIndex}].entity_id is missing.`);
      }
      if (!Number.isInteger(entity.start_index) || Number(entity.start_index) < 0) {
        throw new Error(`Invalid result: entities[${entityIndex}].start_index is invalid.`);
      }
      for (const channel of ['position_m', 'velocity_mps']) {
        const values = entity.channels[channel];
        if (!Array.isArray(values) || !values.every((vector) =>
          Array.isArray(vector) && vector.length === 3
          && vector.every((entry) => typeof entry === 'number' && Number.isFinite(entry)))) {
          throw new Error(`Invalid result: entities[${entityIndex}].channels.${channel} is malformed.`);
        }
      }
      const sampleCount = (entity.channels.position_m as unknown[]).length;
      if ((entity.channels.velocity_mps as unknown[]).length !== sampleCount
        || Number(entity.start_index) + sampleCount > timestamps.length) {
        throw new Error(`Invalid result: entities[${entityIndex}] channel samples are not aligned with timestamps_s.`);
      }
    }
    finiteNumber(value.dt, 'dt');
    finiteNumber(value.t_end, 't_end');
  } else if (value.schema_version === undefined || value.schema_version === 1) {
    if (!isRecord(value.series)) throw new Error('Invalid result: series is missing.');
    const timestamps = finiteArray(value.series.t, 'series.t');
    if (timestamps.length < 2) throw new Error('Invalid result: series.t needs at least two samples.');
    validateTimes(timestamps, 'series.t');
    for (const channel of ['veh_x', 'veh_y', 'veh_z', 'tgt_x', 'tgt_y', 'tgt_z']) {
      const values = finiteArray(value.series[channel], `series.${channel}`);
      if (values.length !== timestamps.length) {
        throw new Error(`Invalid result: series.${channel} length does not match series.t.`);
      }
    }
    finiteNumber(value.dt, 'dt');
  } else {
    throw new Error(`Unsupported result schema version: ${String(value.schema_version)}`);
  }
  return value as unknown as SimResult;
}

export function resultStart_s(result: SimResult): number {
  return result.schema_version === 2 ? result.timestamps_s[0] : result.series.t[0];
}

export function resultEnd_s(result: SimResult): number {
  return result.schema_version === 2 ? result.timestamps_s.at(-1) ?? 0 : result.series.t.at(-1) ?? 0;
}

export function boundedRunIds(ids: string[]): string[] {
  return Array.from(new Set(ids.filter(Boolean))).slice(0, OVERLAY_LIMIT);
}

export function addRun(runs: ReplayRun[], run: ReplayRun): ReplayRun[] {
  if (runs.some((entry) => entry.id === run.id)) return runs;
  if (runs.length >= OVERLAY_LIMIT) {
    throw new Error(`Overlay limit reached (${OVERLAY_LIMIT}). Remove a run before adding another.`);
  }
  return [...runs, run];
}

export interface OverlayAdmission {
  runs: ReplayRun[];
  visibleRunIds: Set<string>;
  admitted: boolean;
  error: string | null;
}

export function admitOverlayRun(
  runs: ReplayRun[],
  visibleRunIds: Set<string>,
  run: ReplayRun,
): OverlayAdmission {
  if (runs.some((entry) => entry.id === run.id)) {
    return { runs, visibleRunIds, admitted: false, error: null };
  }
  if (runs.length >= OVERLAY_LIMIT) {
    return {
      runs,
      visibleRunIds,
      admitted: false,
      error: `Overlay limit reached (${OVERLAY_LIMIT}). Remove a run before adding another.`,
    };
  }
  return {
    runs: [...runs, run],
    visibleRunIds: new Set([...visibleRunIds, run.id]),
    admitted: true,
    error: null,
  };
}

export function stableRunColor(id: string): string {
  let hash = 2166136261;
  for (let index = 0; index < id.length; index += 1) {
    hash ^= id.charCodeAt(index);
    hash = Math.imul(hash, 16777619);
  }
  const hue = Math.abs(hash) % 360;
  return `hsl(${hue} 72% 62%)`;
}

export function stableRunId(input: string): string {
  let hash = 2166136261;
  for (let index = 0; index < input.length; index += 1) {
    hash ^= input.charCodeAt(index);
    hash = Math.imul(hash, 16777619);
  }
  return `run-${(hash >>> 0).toString(16).padStart(8, '0')}`;
}

export function makeReplayRun(
  id: string,
  label: string,
  resultValue: unknown,
  provenance: RunProvenance,
): ReplayRun {
  return { id, label, color: stableRunColor(id), result: validateResult(resultValue), provenance };
}

export function parseReplayUrl(value: string): ReplayUrlState {
  const url = new URL(value, 'http://localhost');
  const runIds = boundedRunIds((url.searchParams.get('runs') ?? '').split(','));
  const rawVisible = (url.searchParams.get('layers') ?? '').split(',').filter(Boolean);
  const visibleRunIds = boundedRunIds(url.searchParams.has('layers') ? rawVisible : runIds);
  const rawTime = Number(url.searchParams.get('time'));
  return {
    runIds,
    visibleRunIds,
    selectedRunId: url.searchParams.get('selected') ?? 'all',
    time_s: Number.isFinite(rawTime) ? rawTime : 0,
  };
}

export function replayUrl(baseUrl: string, state: ReplayUrlState): string {
  const url = new URL(baseUrl, 'http://localhost');
  url.searchParams.set('tab', 'multirun');
  url.searchParams.set('runs', boundedRunIds(state.runIds).join(','));
  url.searchParams.set('layers', boundedRunIds(state.visibleRunIds).join(','));
  url.searchParams.set('selected', state.selectedRunId);
  url.searchParams.set('time', state.time_s.toFixed(6));
  return url.pathname + (url.search ? url.search : '') + url.hash;
}

export interface OriginDiagnostic {
  run_id: string;
  label: string;
  compatible: boolean;
  frame: string;
  origin: SimResult['origin'];
  diagnostic: string;
}

export function resultFrame(result: SimResult): string {
  return result.schema_version === 2 ? result.frame : 'enu-wgs84';
}

export function overlayOriginDiagnostics(runs: ReplayRun[]): OriginDiagnostic[] {
  const reference = runs[0];
  if (!reference) return [];
  return runs.map((run) => {
    const compatible = resultFrame(run.result) === resultFrame(reference.result)
      && Math.abs(run.result.origin.lat0_deg - reference.result.origin.lat0_deg) <= 1e-9
      && Math.abs(run.result.origin.lon0_deg - reference.result.origin.lon0_deg) <= 1e-9
      && Math.abs(run.result.origin.alt0_m - reference.result.origin.alt0_m) <= 1e-9;
    return {
      run_id: run.id,
      label: run.label,
      compatible,
      frame: resultFrame(run.result),
      origin: run.result.origin,
      diagnostic: compatible
        ? ''
        : `Cartesian overlay unavailable: origin/frame differs from reference run ${reference.id}; geodetic replay remains valid.`,
    };
  });
}

export function availableChannels(runs: ReplayRun[]): string[] {
  if (!runs.length) return [];
  const perRun = runs.map((run) => {
    if (run.result.schema_version === 2) return new Set(['position_m', 'velocity_mps']);
    return new Set(Object.entries(run.result.series)
      .filter(([name, values]) => name !== 't' && Array.isArray(values) && values.every((entry) => typeof entry === 'number'))
      .map(([name]) => name));
  });
  return Array.from(perRun[0]).filter((name) => perRun.every((values) => values.has(name))).sort();
}

export function sampleChannelAt(
  run: ReplayRun,
  channel: string,
  time_s: number,
): ReplayChannel[] {
  if (run.result.schema_version === 2) {
    if (channel !== 'position_m' && channel !== 'velocity_mps') return [];
    return run.result.entities.flatMap((entity) => {
      const start = entity.start_index;
      const values = entity.channels[channel];
      const entityTimes = run.result.schema_version === 2
        ? run.result.timestamps_s.slice(start, start + values.length)
        : [];
      const value = interpolateVector(entityTimes, values, time_s);
      return value ? [{
        name: `${entity.entity_id}.${channel}`,
        unit: unitForChannel(channel),
        value,
      }] : [];
    });
  }
  const values = run.result.series[channel as keyof typeof run.result.series];
  if (!Array.isArray(values) || !values.every((entry) => typeof entry === 'number')) return [];
  const value = interpolateScalar(run.result.series.t, values as number[], time_s, {
    angular: ANGLE_CHANNELS.has(channel),
    discrete: DISCRETE_CHANNELS.has(channel),
  });
  return value === null ? [] : [{ name: channel, unit: unitForChannel(channel), value }];
}

function bracket(times_s: number[], time_s: number): [number, number, number] | null {
  if (!times_s.length || time_s < times_s[0] || time_s > times_s[times_s.length - 1]) return null;
  if (times_s.length === 1 || time_s === times_s[0]) return [0, 0, 0];
  let low = 0;
  let high = times_s.length - 1;
  while (low + 1 < high) {
    const mid = Math.floor((low + high) / 2);
    if (times_s[mid] <= time_s) low = mid;
    else high = mid;
  }
  const denominator = times_s[high] - times_s[low];
  return [low, high, denominator === 0 ? 0 : (time_s - times_s[low]) / denominator];
}

export function interpolateScalar(
  times_s: number[],
  values: number[],
  time_s: number,
  options: { angular?: boolean; discrete?: boolean } = {},
): number | null {
  const range = bracket(times_s, time_s);
  if (!range || values.length < times_s.length) return null;
  const [low, high, fraction] = range;
  if (options.discrete || low === high) return values[low];
  if (options.angular) {
    const rawDifference = values[high] - values[low];
    const difference = ((rawDifference + Math.PI) % (2 * Math.PI) + (2 * Math.PI)) % (2 * Math.PI) - Math.PI;
    return values[low] + difference * fraction;
  }
  return values[low] + (values[high] - values[low]) * fraction;
}

export function interpolateVector(
  times_s: number[],
  values: number[][],
  time_s: number,
): [number, number, number] | null {
  const range = bracket(times_s, time_s);
  if (!range || values.length < times_s.length) return null;
  const [low, high, fraction] = range;
  const a = values[low];
  const b = values[high];
  if (!a || !b || a.length !== 3 || b.length !== 3) return null;
  return [0, 1, 2].map((axis) => a[axis] + (b[axis] - a[axis]) * fraction) as [number, number, number];
}

export interface ReplayExportRecord {
  entity_id: string | null;
  channel: string;
  unit: string;
  value: unknown | null;
  availability: 'available' | 'unavailable';
  diagnostic: string;
}

export function replayExportRecords(
  run: ReplayRun,
  channels: string[],
  time_s: number,
): ReplayExportRecord[] {
  const records: ReplayExportRecord[] = [];
  for (const channel of channels) {
    if (run.result.schema_version === 2
      && (channel === 'position_m' || channel === 'velocity_mps')) {
      for (const entity of run.result.entities) {
        const values = entity.channels[channel];
        const entityTimes_s = run.result.timestamps_s.slice(
          entity.start_index,
          entity.start_index + values.length,
        );
        const value = interpolateVector(entityTimes_s, values, time_s);
        records.push({
          entity_id: entity.entity_id,
          channel,
          unit: unitForChannel(channel),
          value,
          availability: value === null ? 'unavailable' : 'available',
          diagnostic: value === null
            ? `selected time ${time_s}s is outside entity ${entity.entity_id}'s sample interval`
            : '',
        });
      }
      continue;
    }
    const samples = sampleChannelAt(run, channel, time_s);
    if (!samples.length) {
      records.push({
        entity_id: null,
        channel,
        unit: unitForChannel(channel),
        value: null,
        availability: 'unavailable',
        diagnostic: `selected time ${time_s}s is outside the run sample interval`,
      });
      continue;
    }
    for (const sample of samples) records.push({
      entity_id: null,
      channel: sample.name,
      unit: sample.unit,
      value: sample.value,
      availability: 'available',
      diagnostic: '',
    });
  }
  return records;
}

export function replayCsvRows(
  runs: ReplayRun[],
  channels: string[],
  time_s: number,
): Array<Array<string | number>> {
  const rows: Array<Array<string | number>> = [];
  const originDiagnostics = new Map(overlayOriginDiagnostics(runs).map((entry) => [entry.run_id, entry]));
  for (const run of runs) {
    const summary = runSummary(run);
    const originDiagnostic = originDiagnostics.get(run.id);
    const base = [
      run.id, run.label, run.provenance.source, run.provenance.file_name ?? '',
      run.provenance.git_sha ?? run.result.git_sha ?? '', run.provenance.config_hash ?? '',
      run.provenance.imported_at ?? '', run.result.schema_version ?? 1,
      String(summary.scenario ?? ''), String(summary.model ?? ''), Number(summary.seed ?? 0),
      String(summary.intercept ?? ''), String(summary.miss_distance_m ?? ''),
      String(summary.intercept_time_s ?? ''), time_s,
      resultFrame(run.result), run.result.origin.lat0_deg, run.result.origin.lon0_deg,
      run.result.origin.alt0_m, originDiagnostic?.compatible ? 'compatible' : 'incompatible',
      originDiagnostic?.diagnostic ?? '',
    ];
    for (const record of replayExportRecords(run, channels, time_s)) {
      rows.push([
        ...base,
        record.entity_id ?? '',
        record.channel,
        record.unit,
        record.value === null ? '' : JSON.stringify(record.value),
        record.availability,
        record.diagnostic,
        JSON.stringify(run.provenance),
      ]);
    }
  }
  return rows;
}

export function runSummary(run: ReplayRun): Record<string, unknown> {
  const common = {
    schema_version: run.result.schema_version ?? 1,
    seed: run.result.seed,
    git_sha: run.result.git_sha,
    time_start_s: resultStart_s(run.result),
    time_end_s: resultEnd_s(run.result),
    frame: run.result.schema_version === 2 ? run.result.frame : 'enu-wgs84',
    origin: run.result.origin,
  };
  return run.result.schema_version === 2
    ? { ...common, scenario: run.result.scenario_id, entities: run.result.entities.length, frame: run.result.frame }
    : {
      ...common,
      scenario: run.result.scenario,
      model: run.result.model,
      intercept: run.result.intercept,
      miss_distance_m: run.result.miss_distance,
      intercept_time_s: run.result.intercept_time,
    };
}
