import type { EntityResult, SimulationEvent } from './types';
import { interpolateVector } from './multiRun';

export interface ReplayEntityState {
  entity: EntityResult;
  position_m: [number, number, number] | null;
  velocity_mps: [number, number, number] | null;
  active: boolean;
}

export function replayEntityState(
  entity: EntityResult,
  timestamps_s: number[],
  time_s: number,
): ReplayEntityState {
  const start = entity.start_index;
  const sampleCount = Math.min(
    entity.channels.position_m.length,
    entity.channels.velocity_mps.length,
  );
  const entityTimes_s = timestamps_s.slice(start, start + sampleCount);
  const position_m = interpolateVector(
    entityTimes_s,
    entity.channels.position_m.slice(0, sampleCount),
    time_s,
  );
  const velocity_mps = interpolateVector(
    entityTimes_s,
    entity.channels.velocity_mps.slice(0, sampleCount),
    time_s,
  );
  const terminalAt_s = entity.terminal?.time_s;
  return {
    entity,
    position_m,
    velocity_mps,
    active: position_m !== null && (terminalAt_s === undefined || time_s < terminalAt_s),
  };
}

export function replayStates(
  entities: EntityResult[],
  timestamps_s: number[],
  time_s: number,
): ReplayEntityState[] {
  return entities.map((entity) => replayEntityState(entity, timestamps_s, time_s));
}

export function eventAtOrBefore(events: SimulationEvent[], time_s: number): SimulationEvent | null {
  let found: SimulationEvent | null = null;
  for (const event of events) {
    if (event.time_s > time_s) break;
    found = event;
  }
  return found;
}
