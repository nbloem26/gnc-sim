'use client';

import { useEffect, useMemo, useState } from 'react';
import type { SimResult } from '@/lib/types';
import { replayStates } from '@/lib/replay';

interface Props {
  result: SimResult;
  time_s?: number;
  onTimeChange?: (time_s: number) => void;
}

export default function ReplayControls({ result, time_s: controlledTime, onTimeChange }: Props) {
  const timestamps = result.timestamps_s ?? [];
  const entities = result.entities ?? [];
  const [internalTime, setInternalTime] = useState(0);
  const time_s = controlledTime ?? internalTime;
  const setTimeS = (value: number) => {
    if (onTimeChange) onTimeChange(value);
    else setInternalTime(value);
  };
  const [playing, setPlaying] = useState(false);
  const [visible, setVisible] = useState<Set<string>>(new Set(entities.map((e) => e.entity_id)));

  const start = timestamps[0] ?? 0;
  const end = timestamps.at(-1) ?? 0;
  useEffect(() => {
    if (!playing) return;
    const timer = window.setInterval(() => {
      if (time_s >= end) {
        setPlaying(false);
        setTimeS(start);
      } else {
        setTimeS(Math.min(end, time_s + (result.dt || 0.1)));
      }
    }, 50);
    return () => window.clearInterval(timer);
  }, [playing, end, start, result.dt, time_s]);

  const states = useMemo(() => replayStates(entities, timestamps, time_s), [entities, timestamps, time_s]);

  function toggle(entityId: string) {
    setVisible((previous) => {
      const next = new Set(previous);
      if (next.has(entityId)) next.delete(entityId);
      else next.add(entityId);
      return next;
    });
  }

  return (
    <section className="panel replayControls">
      <div className="row" style={{ alignItems: 'center', gap: 12 }}>
        <button type="button" onClick={() => setPlaying((value) => !value)} disabled={!timestamps.length}>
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
          onChange={(event) => setTimeS(Number(event.target.value))}
          style={{ flex: 1 }}
        />
      </div>
      <div className="row" style={{ flexWrap: 'wrap', gap: 10, marginTop: 8 }}>
        {states.map((state) => (
          <label key={state.entity.entity_id} style={{ display: 'flex', gap: 6, alignItems: 'center' }}>
            <input
              type="checkbox"
              checked={visible.has(state.entity.entity_id)}
              onChange={() => toggle(state.entity.entity_id)}
            />
            {state.entity.entity_id}
            {state.position_m ? ` · [${state.position_m.map((v) => v.toFixed(1)).join(', ')}]` : ' · inactive'}
          </label>
        ))}
      </div>
    </section>
  );
}
