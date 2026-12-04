import type { EntityResult, SimulationEvent } from '@/lib/types';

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
  const end = start + entity.channels.position_m.length - 1;
  const clampedTime = Math.max(timestamps_s[0] ?? 0, Math.min(timestamps_s.at(-1) ?? 0, time_s));

  let lastIndex = 0;
  for (let i = 0; i < timestamps_s.length; i++) {
    if (timestamps_s[i] <= clampedTime) lastIndex = i;
  }
  if (lastIndex < start || lastIndex > end) {
    return { entity, position_m: null, velocity_mps: null, active: false };
  }

  const sourceIndex = lastIndex - start;
  const position = entity.channels.position_m[sourceIndex];
  const velocity = entity.channels.velocity_mps[sourceIndex];
  const terminalAt = entity.terminal?.time_s;
  const active = terminalAt === undefined || clampedTime < terminalAt;
  return {
    entity,
    position_m: position ? [position[0], position[1], position[2]] : null,
    velocity_mps: velocity ? [velocity[0], velocity[1], velocity[2]] : null,
    active,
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
