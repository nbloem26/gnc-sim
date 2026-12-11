'use client';

import { useEffect, useRef, useState } from 'react';

const SPEEDS = [0.25, 0.5, 1, 2, 4] as const;

interface Props {
  start_s: number;
  end_s: number;
  time_s: number;
  playing: boolean;
  step_s?: number;
  onTimeChange: (time_s: number) => void;
  onPlayingChange: (playing: boolean) => void;
}

export default function ReplayClockControls({
  start_s,
  end_s,
  time_s,
  playing,
  step_s = 0.1,
  onTimeChange,
  onPlayingChange,
}: Props) {
  const [speed, setSpeed] = useState(1);
  const previousTickRef = useRef<number | null>(null);

  useEffect(() => {
    if (!playing) {
      previousTickRef.current = null;
      return;
    }
    const timer = window.setInterval(() => {
      const now_ms = performance.now();
      const previous_ms = previousTickRef.current ?? now_ms - 50;
      previousTickRef.current = now_ms;
      const elapsed_s = Math.max(0, (now_ms - previous_ms) / 1000) * speed;
      if (time_s >= end_s) {
        onPlayingChange(false);
      } else {
        onTimeChange(Math.min(end_s, time_s + elapsed_s));
      }
    }, 50);
    return () => window.clearInterval(timer);
  }, [playing, speed, end_s, time_s, onPlayingChange, onTimeChange]);

  const seek = (nextTime_s: number) => {
    onPlayingChange(false);
    onTimeChange(Math.max(start_s, Math.min(end_s, nextTime_s)));
  };

  return (
    <div className="replayClock row" style={{ alignItems: 'center', gap: 8 }}>
      <button type="button" onClick={() => seek(start_s)} aria-label="Replay to start">⏮</button>
      <button type="button" onClick={() => seek(time_s - step_s)} aria-label="Step backward">‹</button>
      <button type="button" onClick={() => onPlayingChange(!playing)} disabled={end_s <= start_s}>
        {playing ? 'Pause' : 'Play'}
      </button>
      <button type="button" onClick={() => seek(time_s + step_s)} aria-label="Step forward">›</button>
      <button type="button" onClick={() => seek(end_s)} aria-label="Replay to end">⏭</button>
      <strong style={{ minWidth: 82 }}>{time_s.toFixed(3)} s</strong>
      <input
        aria-label="Simulation time"
        type="range"
        min={start_s}
        max={end_s}
        step={Math.max(0.001, step_s)}
        value={Math.max(start_s, Math.min(end_s, time_s))}
        onChange={(event) => seek(Number(event.target.value))}
        style={{ flex: 1, minWidth: 140 }}
      />
      <label className="muted" style={{ display: 'flex', alignItems: 'center', gap: 4 }}>
        speed
        <select
          aria-label="Playback speed"
          value={speed}
          onChange={(event) => setSpeed(Number(event.target.value))}
          style={{ width: 70 }}
        >
          {SPEEDS.map((value) => <option key={value} value={value}>{value}×</option>)}
        </select>
      </label>
    </div>
  );
}
