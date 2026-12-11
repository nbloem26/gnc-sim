'use client';

import { useCallback, useEffect, useMemo, useRef, useState } from 'react';
import dynamic from 'next/dynamic';
import type { Data } from 'plotly.js-dist-min';
import type { SimResult } from '@/lib/types';
import {
  OVERLAY_LIMIT,
  admitOverlayRun,
  availableChannels,
  boundedRunIds,
  interpolateVector,
  makeReplayRun,
  parseReplayUrl,
  replayUrl,
  replayCsvRows,
  replayExportRecords,
  overlayOriginDiagnostics,
  resultEnd_s,
  resultStart_s,
  runSummary,
  stableRunId,
  unitForChannel,
  type ReplayRun,
} from '@/lib/multiRun';
import {
  isRegistryExport,
  localRunRegistry,
  replayRunFromEntry,
  resolveRegistryExport,
  type LocalRegistryEntry,
} from '@/lib/runRegistry';
import { reconcilePrimaryRun } from '@/lib/replayRuntime';
import Plot from './Plot';
import ReplayClockControls from './ReplayClockControls';

const CesiumGlobe = dynamic(() => import('./CesiumGlobe'), {
  ssr: false,
  loading: () => <div className="placeholder">Loading 3D overlay…</div>,
});

interface Issue {
  name: string;
  message: string;
}

interface Props {
  primaryResult: SimResult;
  mock: boolean;
}

function resultLabel(result: SimResult): string {
  if (result.schema_version === 2) return `${result.scenario_id} · seed ${result.seed}`;
  return `${result.scenario} · ${result.model} · seed ${result.seed}`;
}

function quoted(value: unknown): string {
  return `"${String(value ?? '').replace(/"/g, '""')}"`;
}

function download(filename: string, content: string, type: string) {
  const url = URL.createObjectURL(new Blob([content], { type }));
  const anchor = document.createElement('a');
  anchor.href = url;
  anchor.download = filename;
  anchor.click();
  URL.revokeObjectURL(url);
}

export default function MultiRunReplay({ primaryResult, mock }: Props) {
  const initialPrimary = useMemo(() => {
    const text = JSON.stringify(primaryResult);
    return makeReplayRun(stableRunId(text), resultLabel(primaryResult), primaryResult, {
      source: mock ? 'mock' : 'current-run',
      imported_at: new Date().toISOString(),
      git_sha: primaryResult.git_sha,
      schema_version: primaryResult.schema_version ?? 1,
    });
  }, [primaryResult, mock]);
  const [runs, setRuns] = useState<ReplayRun[]>([initialPrimary]);
  const [registryEntries, setRegistryEntries] = useState<LocalRegistryEntry[]>([]);
  const [registrySelection, setRegistrySelection] = useState('');
  const [issues, setIssues] = useState<Issue[]>([]);
  const [visibleRunIds, setVisibleRunIds] = useState<Set<string>>(new Set([initialPrimary.id]));
  const [selectedRunId, setSelectedRunId] = useState('all');
  const [time_s, setTime_s] = useState(resultStart_s(primaryResult));
  const [playing, setPlaying] = useState(false);
  const [selectedChannels, setSelectedChannels] = useState<Set<string>>(new Set());
  const [urlReady, setUrlReady] = useState(false);
  const initializedUrl = useRef(false);
  const primaryIdRef = useRef(initialPrimary.id);
  const runsRef = useRef(runs);
  const visibleRunIdsRef = useRef(visibleRunIds);
  runsRef.current = runs;
  visibleRunIdsRef.current = visibleRunIds;

  const reportIssue = useCallback((name: string, error: unknown) => {
    setIssues((previous) => [...previous, {
      name,
      message: error instanceof Error ? error.message : String(error),
    }]);
  }, []);

  const refreshRegistry = useCallback(async () => {
    const entries = await localRunRegistry.list();
    setRegistryEntries(entries);
    setRegistrySelection((current) => current || entries[0]?.id || '');
  }, []);

  const installRun = useCallback((run: ReplayRun): boolean => {
    const admission = admitOverlayRun(runsRef.current, visibleRunIdsRef.current, run);
    if (!admission.admitted) {
      if (admission.error) reportIssue(run.label, new Error(admission.error));
      return false;
    }
    runsRef.current = admission.runs;
    visibleRunIdsRef.current = admission.visibleRunIds;
    setRuns(admission.runs);
    setVisibleRunIds(admission.visibleRunIds);
    void localRunRegistry.put(run).then(refreshRegistry);
    return true;
  }, [refreshRegistry, reportIssue]);

  useEffect(() => {
    if (primaryIdRef.current === initialPrimary.id) return;
    const reconciled = reconcilePrimaryRun(
      runsRef.current,
      primaryIdRef.current,
      initialPrimary,
    );
    primaryIdRef.current = reconciled.primaryId;
    runsRef.current = reconciled.runs;
    visibleRunIdsRef.current = reconciled.visibleRunIds;
    setRuns(reconciled.runs);
    setVisibleRunIds(reconciled.visibleRunIds);
    setSelectedRunId('all');
    setTime_s(reconciled.time_s);
    setPlaying(false);
    void localRunRegistry.put(initialPrimary).then(refreshRegistry);
  }, [initialPrimary, refreshRegistry]);

  useEffect(() => {
    if (initializedUrl.current) return;
    initializedUrl.current = true;
    void (async () => {
      await localRunRegistry.put(initialPrimary);
      const entries = await localRunRegistry.list();
      setRegistryEntries(entries);
      setRegistrySelection(entries[0]?.id ?? '');
      const urlState = parseReplayUrl(window.location.href);
      if (primaryIdRef.current !== initialPrimary.id || urlState.runIds.length === 0) {
        setUrlReady(true);
        return;
      }
      const restored: ReplayRun[] = [];
      for (const id of urlState.runIds) {
        const entry = entries.find((candidate) => candidate.id === id) ?? await localRunRegistry.resolve(id);
        if (!entry) {
          reportIssue(id, new Error('Run is not available in this browser’s local registry.'));
          continue;
        }
        try {
          restored.push(replayRunFromEntry(entry));
        } catch (error) {
          reportIssue(entry.label, error);
        }
      }
      if (restored.length && primaryIdRef.current === initialPrimary.id) {
        primaryIdRef.current = initialPrimary.id;
        runsRef.current = restored;
        setRuns(restored);
        const restoredIds = new Set(restored.map((run) => run.id));
        const visible = urlState.visibleRunIds.filter((id) => restoredIds.has(id));
        const restoredVisibleIds = new Set(visible);
        visibleRunIdsRef.current = restoredVisibleIds;
        setVisibleRunIds(restoredVisibleIds);
        setSelectedRunId(
          urlState.selectedRunId === 'all' || restoredIds.has(urlState.selectedRunId)
            ? urlState.selectedRunId
            : 'all',
        );
        const start = Math.min(...restored.map((run) => resultStart_s(run.result)));
        const end = Math.max(...restored.map((run) => resultEnd_s(run.result)));
        setTime_s(Math.max(start, Math.min(end, urlState.time_s)));
      }
      setUrlReady(true);
    })();
  }, [initialPrimary, reportIssue]);

  const start_s = useMemo(() => runs.length ? Math.min(...runs.map((run) => resultStart_s(run.result))) : 0, [runs]);
  const end_s = useMemo(() => runs.length ? Math.max(...runs.map((run) => resultEnd_s(run.result))) : 0, [runs]);
  const step_s = useMemo(() => runs.length
    ? Math.min(...runs.map((run) => run.result.dt || 0.1))
    : 0.1, [runs]);
  const channels = useMemo(() => availableChannels(runs), [runs]);

  useEffect(() => {
    setTime_s((previous) => Math.max(start_s, Math.min(end_s, previous)));
  }, [start_s, end_s]);

  useEffect(() => {
    setSelectedChannels((previous) => {
      const stillAvailable = new Set(Array.from(previous).filter((name) => channels.includes(name)));
      if (stillAvailable.size) return stillAvailable;
      const defaults = channels.some((name) => name === 'position_m')
        ? ['position_m', 'velocity_mps']
        : ['veh_x', 'veh_y', 'veh_z'];
      return new Set(defaults.filter((name) => channels.includes(name)));
    });
  }, [channels]);

  useEffect(() => {
    if (!urlReady || runs.length === 0) return;
    const nextUrl = replayUrl(window.location.href, {
      runIds: runs.map((run) => run.id),
      visibleRunIds: boundedRunIds(Array.from(visibleRunIds)),
      selectedRunId,
      time_s,
    });
    window.history.replaceState(null, '', nextUrl);
  }, [runs, visibleRunIds, selectedRunId, time_s, urlReady]);

  const selectedRuns = useMemo(() => runs.filter((run) =>
    visibleRunIds.has(run.id) && (selectedRunId === 'all' || run.id === selectedRunId)), [runs, visibleRunIds, selectedRunId]);
  const originDiagnostics = useMemo(() => overlayOriginDiagnostics(selectedRuns), [selectedRuns]);
  const cartesianRuns = useMemo(() => {
    const compatibleIds = new Set(originDiagnostics.filter((entry) => entry.compatible).map((entry) => entry.run_id));
    return selectedRuns.filter((run) => compatibleIds.has(run.id));
  }, [selectedRuns, originDiagnostics]);

  async function importFiles(files: FileList | null) {
    if (!files) return;
    for (const file of Array.from(files)) {
      try {
        const text = await file.text();
        const parsed: unknown = JSON.parse(text);
        if (isRegistryExport(parsed)) {
          const resolution = resolveRegistryExport(parsed);
          resolution.diagnostics.forEach((diagnostic) => reportIssue(
            `${file.name} · run ${diagnostic.run_id}`,
            new Error(`${diagnostic.label}: ${diagnostic.message}`),
          ));
          resolution.runs.forEach(installRun);
        } else {
          installRun(makeReplayRun(stableRunId(text), file.name.replace(/\.json$/i, ''), parsed, {
            source: 'file',
            file_name: file.name,
            imported_at: new Date().toISOString(),
          }));
        }
      } catch (error) {
        reportIssue(file.name, error);
      }
    }
  }

  async function loadRegistryRun() {
    try {
      const entry = registryEntries.find((candidate) => candidate.id === registrySelection)
        ?? await localRunRegistry.resolve(registrySelection);
      if (!entry) throw new Error('Choose a run from the local registry.');
      installRun(replayRunFromEntry(entry));
    } catch (error) {
      reportIssue(registrySelection || 'Local registry', error);
    }
  }

  async function loadDemoPair() {
    for (const path of ['/fixtures/multirun_coarse.json', '/fixtures/multirun_fine.json']) {
      try {
        const response = await fetch(path);
        if (!response.ok) throw new Error(`HTTP ${response.status}`);
        const text = await response.text();
        installRun(makeReplayRun(stableRunId(text), path.split('/').at(-1) ?? path, JSON.parse(text), {
          source: 'mock',
          file_name: path,
          notes: 'Bundled interpolation fixture',
        }));
      } catch (error) {
        reportIssue(path, error);
      }
    }
  }

  function removeRun(id: string) {
    setPlaying(false);
    const nextRuns = runsRef.current.filter((run) => run.id !== id);
    runsRef.current = nextRuns;
    setRuns(nextRuns);
    const nextVisibleIds = new Set(visibleRunIdsRef.current);
    nextVisibleIds.delete(id);
    visibleRunIdsRef.current = nextVisibleIds;
    setVisibleRunIds(nextVisibleIds);
    if (selectedRunId === id) setSelectedRunId('all');
  }

  function toggleRun(id: string) {
    const next = new Set(visibleRunIdsRef.current);
    if (next.has(id)) next.delete(id);
    else next.add(id);
    visibleRunIdsRef.current = next;
    setVisibleRunIds(next);
  }

  function toggleChannel(name: string) {
    setSelectedChannels((previous) => {
      const next = new Set(previous);
      if (next.has(name)) next.delete(name);
      else next.add(name);
      return next;
    });
  }

  function exportPayload() {
    return {
      export_schema_version: 1,
      generated_at: new Date().toISOString(),
      selection: {
        time_s,
        run_ids: selectedRuns.map((run) => run.id),
        selected_run_id: selectedRunId,
        channels: Array.from(selectedChannels).map((name) => ({ name, unit: unitForChannel(name) })),
      },
      units: Object.fromEntries(Array.from(selectedChannels).map((name) => [name, unitForChannel(name)])),
      origin_diagnostics: originDiagnostics,
      runs: selectedRuns.map((run) => ({
        id: run.id,
        label: run.label,
        color: run.color,
        provenance: run.provenance,
        summary: runSummary(run),
        origin: run.result.origin,
        frame: run.result.schema_version === 2 ? run.result.frame : 'enu-wgs84',
        channels: replayExportRecords(run, Array.from(selectedChannels), time_s),
      })),
    };
  }

  function exportJson() {
    download('gncsim-replay-selection.json', `${JSON.stringify(exportPayload(), null, 2)}\n`, 'application/json');
  }

  function exportCsv() {
    const header = [
      'run_id', 'label', 'source', 'file_name', 'git_sha', 'config_hash', 'imported_at',
      'schema_version', 'scenario', 'model', 'seed', 'intercept', 'miss_distance_m',
      'intercept_time_s', 'selected_time_s', 'frame', 'origin_lat_deg', 'origin_lon_deg',
      'origin_alt_m', 'origin_compatibility', 'origin_diagnostic', 'entity_id',
      'channel', 'unit', 'value', 'availability',
      'diagnostic', 'provenance_json',
    ];
    const rows = replayCsvRows(selectedRuns, Array.from(selectedChannels), time_s);
    download('gncsim-replay-selection.csv', [header, ...rows].map((row) => row.map(quoted).join(',')).join('\n') + '\n', 'text/csv');
  }

  const plotData = useMemo<Data[]>(() => buildOverlayPlot(cartesianRuns, time_s), [cartesianRuns, time_s]);

  return (
    <div className="multiRunReplay">
      <section className="panel">
        <div className="multiRunHeader">
          <div>
            <h2>Multi-run replay</h2>
            <p className="muted">Explicit local files or this browser’s IndexedDB registry · maximum {OVERLAY_LIMIT} overlays</p>
          </div>
          <span className="badge real">{runs.length}/{OVERLAY_LIMIT} runs</span>
        </div>
        <div className="actions" style={{ flexWrap: 'wrap', alignItems: 'end' }}>
          <label className="field" style={{ minWidth: 210, margin: 0 }}>
            <span>Load result JSON files</span>
            <input type="file" accept="application/json,.json" multiple onChange={(event) => {
              void importFiles(event.target.files);
              event.target.value = '';
            }} />
          </label>
          <label className="field" style={{ minWidth: 220, margin: 0 }}>
            <span>Local registry</span>
            <select value={registrySelection} onChange={(event) => setRegistrySelection(event.target.value)}>
              <option value="">Choose a completed local run</option>
              {registryEntries.map((entry) => <option key={entry.id} value={entry.id}>{entry.label}</option>)}
            </select>
          </label>
          <button type="button" onClick={() => void loadRegistryRun()} disabled={!registrySelection}>Add registry run</button>
          <button type="button" onClick={() => void loadDemoPair()}>Load demo pair</button>
          <button type="button" onClick={exportJson} disabled={!selectedRuns.length || !selectedChannels.size}>Export JSON</button>
          <button type="button" onClick={exportCsv} disabled={!selectedRuns.length || !selectedChannels.size}>Export CSV</button>
        </div>
        {issues.length ? (
          <div className="multiRunIssues" role="alert">
            <strong>Runs needing attention</strong>
            {issues.map((issue, index) => <div key={`${issue.name}-${index}`}><code>{issue.name}</code>: {issue.message}</div>)}
            <button type="button" onClick={() => setIssues([])}>Dismiss</button>
          </div>
        ) : null}
        <div className="runLayers">
          {runs.map((run) => (
            <div className="runLayer" key={run.id}>
              <input type="checkbox" checked={visibleRunIds.has(run.id)} onChange={() => toggleRun(run.id)} />
              <span className="runSwatch" style={{ background: run.color }} />
              <div style={{ flex: 1 }}>
                <strong>{run.label}</strong>
                <div className="muted">{run.id} · {run.provenance.source}</div>
              </div>
              <button type="button" onClick={() => removeRun(run.id)} aria-label={`Remove ${run.label}`}>×</button>
            </div>
          ))}
        </div>
      </section>

      <section className="panel">
        <ReplayClockControls
          start_s={start_s}
          end_s={end_s}
          time_s={time_s}
          playing={playing}
          step_s={step_s}
          onTimeChange={setTime_s}
          onPlayingChange={setPlaying}
        />
        <div className="row" style={{ marginTop: 10, alignItems: 'center', gap: 12 }}>
          <label style={{ display: 'flex', gap: 6, alignItems: 'center' }}>
            Show
            <select value={selectedRunId} onChange={(event) => setSelectedRunId(event.target.value)}>
              <option value="all">All visible layers</option>
              {runs.map((run) => <option key={run.id} value={run.id}>{run.label}</option>)}
            </select>
          </label>
          <span className="muted">Interpolation: linear position/scalars; shortest path for angles; hold for discrete channels; no extrapolation.</span>
        </div>
      </section>

      <section className="panel">
        <h3>Trajectory overlays · selected time cursor</h3>
        {originDiagnostics.some((entry) => !entry.compatible) ? (
          <div className="multiRunIssues" role="alert">
            <strong>Cartesian origin mismatch</strong>
            {originDiagnostics.filter((entry) => !entry.compatible).map((entry) => (
              <div key={entry.run_id}><code>{entry.label}</code>: {entry.diagnostic}</div>
            ))}
          </div>
        ) : null}
        <Plot data={plotData} layout={{ xaxis: { title: { text: 'East [m]' } }, yaxis: { title: { text: 'Up [m]' }, scaleanchor: 'x', scaleratio: 1 } }} />
      </section>

      <CesiumGlobe
        result={primaryResult}
        time_s={time_s}
        playing={false}
        overlays={selectedRuns}
        visibleOverlayIds={new Set(selectedRuns.map((run) => run.id))}
      />

      <section className="panel">
        <h3>Export channels</h3>
        <div className="channelChecks">
          {channels.map((name) => (
            <label key={name}>
              <input type="checkbox" checked={selectedChannels.has(name)} onChange={() => toggleChannel(name)} />
              <code>{name}</code> <span className="muted">[{unitForChannel(name)}]</span>
            </label>
          ))}
        </div>
        {!channels.length ? <p className="muted">Load runs with a common schema and channel set to select export channels.</p> : null}
        <p className="muted">JSON and CSV include the sampled selection time, units, run source, git revision, schema version, and provenance metadata.</p>
      </section>
    </div>
  );
}

function buildOverlayPlot(runs: ReplayRun[], time_s: number): Data[] {
  const traces: Data[] = [];
  for (const run of runs) {
    if (run.result.schema_version === 2) {
      for (const entity of run.result.entities) {
        traces.push({
          x: entity.channels.position_m.map((position) => position[0]),
          y: entity.channels.position_m.map((position) => position[2]),
          type: 'scatter', mode: 'lines', name: `${run.label} · ${entity.entity_id}`,
          line: { color: run.color, width: 2 },
        });
        const values = interpolateVector(
          run.result.timestamps_s.slice(entity.start_index, entity.start_index + entity.channels.position_m.length),
          entity.channels.position_m,
          time_s,
        );
        if (values) traces.push({
          x: [values[0]], y: [values[2]], type: 'scatter', mode: 'markers', showlegend: false,
          name: `${run.label} · ${entity.entity_id} cursor`, marker: { color: run.color, size: 10, symbol: 'circle' },
        });
      }
    } else {
      const series = run.result.series;
      traces.push({ x: series.veh_x, y: series.veh_z, type: 'scatter', mode: 'lines', name: `${run.label} · vehicle`, line: { color: run.color, width: 2 } });
      traces.push({ x: series.tgt_x, y: series.tgt_z, type: 'scatter', mode: 'lines', name: `${run.label} · target`, line: { color: run.color, width: 2, dash: 'dot' }, opacity: 0.65 });
      const cursorX = sampleScalar(series.t, series.veh_x, time_s);
      const cursorZ = sampleScalar(series.t, series.veh_z, time_s);
      if (cursorX !== null && cursorZ !== null) traces.push({
        x: [cursorX], y: [cursorZ], type: 'scatter', mode: 'markers', showlegend: false,
        name: `${run.label} cursor`, marker: { color: run.color, size: 11, symbol: 'circle' },
      });
    }
  }
  return traces;
}

function sampleScalar(times_s: number[], values: number[], time_s: number): number | null {
  const point = interpolateVector(times_s, values.map((value) => [value, 0, 0]), time_s);
  return point ? point[0] : null;
}
