import type { SimResult } from './types';

export function replayStartTime_s(result: SimResult): number {
  return result.schema_version === 2 ? result.timestamps_s[0] ?? 0 : result.series.t[0] ?? 0;
}

export function replayEndTime_s(result: SimResult): number {
  return result.schema_version === 2
    ? result.timestamps_s.at(-1) ?? 0
    : result.series.t.at(-1) ?? 0;
}

export function visibleEntityIds(result: SimResult): Set<string> {
  return new Set(result.schema_version === 2
    ? result.entities.map((entity) => entity.entity_id)
    : []);
}

export function clampReplayTime_s(result: SimResult, time_s: number): number {
  const startTime_s = replayStartTime_s(result);
  const endTime_s = replayEndTime_s(result);
  return Math.max(startTime_s, Math.min(endTime_s, time_s));
}
