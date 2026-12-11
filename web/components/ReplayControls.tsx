'use client';

import { useCallback, useEffect, useMemo } from 'react';
import type { EntityResult, SimResult } from '@/lib/types';
import { replayStates } from '@/lib/replay';

const EMPTY_TIMESTAMPS: number[] = [];
const EMPTY_ENTITIES: EntityResult[] = [];

interface Props {
  result: SimResult;
  time_s: number;
  playing: boolean;
  visibleIds: Set<string>;
  onTimeChange: (time_s: number) => void;
  onPlayingChange: (playing: boolean) => void;
  onVisibleIdsChange: (visibleIds: Set<string>) => void;
}

export default function ReplayControls({
  result,
  time_s,
  playing,
  visibleIds,
  onTimeChange,
  onPlayingChange,
  onVisibleIdsChange,
}: Props) {
  const timestamps = result.schema_version === 2 ? result.timestamps_s : EMPTY_TIMESTAMPS;
  const entities = result.schema_version === 2 ? result.entities : EMPTY_ENTITIES;
  const start = timestamps[0] ?? 0;
  const end = timestamps.at(-1) ?? 0;
  const setTimeS = useCallback((value: number) => onTimeChange(value), [onTimeChange]);

  useEffect(() => {
    if (!playing) return;
    const timer = window.setInterval(() => {
      if (time_s >= end) {
        onPlayingChange(false);
        setTimeS(start);
      } else {
        setTimeS(Math.min(end, time_s + (result.dt || 0.1)));
      }
    }, 50);
    return () => window.clearInterval(timer);
  }, [playing, end, start, result.dt, time_s, setTimeS, onPlayingChange]);

  const states = useMemo(
    () => replayStates(entities, timestamps, time_s),
    [entities, timestamps, time_s],
  );

  function toggle(entityId: string) {
    const next = new Set(visibleIds);
    if (next.has(entityId)) next.delete(entityId);
    else next.add(entityId);
    onVisibleIdsChange(next);
  }

  return (
    <section className="panel replayControls">
      <div className="row" style={{ alignItems: 'center', gap: 12 }}>
        <button
          type="button"
          onClick={() => onPlayingChange(!playing)}
          disabled={!timestamps.length}
        >
          {playing ? 'Pause' : 'Play'}
        </button>
        <strong>{time_s.toFixed(3)} s</strong>
        <input
          aria-label="Simulation time"
          type="range"
          min={start}
          max={end}
          step={result.dt || 0.01}
          value={time_s}
          onChange={(event) => {
            onPlayingChange(false);
            setTimeS(Number(event.target.value));
          }}
          style={{ flex: 1 }}
        />
      </div>
      <div className="row" style={{ flexWrap: 'wrap', gap: 10, marginTop: 8 }}>
        {states.map((state) => (
          <label
            key={state.entity.entity_id}
            style={{ display: 'flex', gap: 6, alignItems: 'center' }}
          >
            <input
              type="checkbox"
              checked={visibleIds.has(state.entity.entity_id)}
              onChange={() => toggle(state.entity.entity_id)}
            />
            {state.entity.entity_id}
            {state.position_m
              ? ` · [${state.position_m.map((value) => value.toFixed(1)).join(', ')}]`
              : ' · inactive'}
          </label>
        ))}
      </div>
    </section>
  );
}
