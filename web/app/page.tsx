'use client';

import { useEffect, useMemo, useState } from 'react';
import dynamic from 'next/dynamic';
import type { LegacySimConfig, SimConfig, SimResult } from '@/lib/types';
import { runSim, isMockMode, isResolved, warmUp } from '@/lib/wasmRunner';
import { replayStartTime_s, visibleEntityIds } from '@/lib/replayState';
import ParamForm from '@/components/ParamForm';
import Tabs, { type TabDef } from '@/components/Tabs';
import TrajectoryPlot from '@/components/TrajectoryPlot';
import GuidancePanel from '@/components/GuidancePanel';
import NavigationPanel from '@/components/NavigationPanel';
import SensorsPanel from '@/components/SensorsPanel';
import EnvironmentPanel from '@/components/EnvironmentPanel';
import MonteCarloPanel from '@/components/MonteCarloPanel';
import ValidationFigures from '@/components/ValidationFigures';
import ReplayControls from '@/components/ReplayControls';

// Ground track pulls in Leaflet (window-bound) — load client-only, no SSR.
// It is composed inside the merged "Trajectory & Ground Track" tab, whose
// render() is invoked lazily by <Tabs> only while that tab is active — so the
// Leaflet map never instantiates on first load or under any other tab.
const GroundTrack = dynamic(() => import('@/components/GroundTrack'), {
  ssr: false,
  loading: () => <div className="placeholder">Loading map…</div>,
});

// Telemetry Explorer instantiates Plotly imperatively per pane — load client-only
// and only when its tab actually mounts (lazy via <Tabs>), so first load stays light.
const TelemetryExplorer = dynamic(() => import('@/components/TelemetryExplorer'), {
  ssr: false,
  loading: () => <div className="placeholder">Loading explorer…</div>,
});

// 3D Globe pulls in CesiumJS — a heavy, window-bound bundle. Load client-only and
// only when its tab actually mounts (lazy via <Tabs>): the Cesium chunk must never
// land in the first-load JS or under any other tab.
const CesiumGlobe = dynamic(() => import('@/components/CesiumGlobe'), {
  ssr: false,
  loading: () => <div className="placeholder">Loading 3D globe…</div>,
});

// Studios area: the reusable studio framework (issue #104). It pulls in the
// studio registry + the Plotly-backed <StudioShell>. Load client-only and only
// when the "Studios" mode is active, so the registry, every studio, and Plotly
// stay out of the first-load chunk.
const StudiosArea = dynamic(() => import('@/components/studio/StudiosArea'), {
  ssr: false,
  loading: () => <div className="placeholder">Loading studios…</div>,
});

// Scenario authoring (issue #120): a Cesium-globe authoring surface that emits a
// runnable SimConfig. It pulls in the same heavy CesiumJS bundle as the 3D Globe
// tab. Load client-only and only when the "Author" surface is active, so Cesium
// (already its own code-split chunk) never lands in the first-load JS.
const ScenarioAuthor = dynamic(() => import('@/components/ScenarioAuthor'), {
  ssr: false,
  loading: () => <div className="placeholder">Loading scenario author…</div>,
});

const MultiRunReplay = dynamic(() => import('@/components/MultiRunReplay'), {
  ssr: false,
  loading: () => <div className="placeholder">Loading multi-run replay…</div>,
});

export default function Home() {
  const [result, setResult] = useState<SimResult | null>(null);
  const [lastConfig, setLastConfig] = useState<LegacySimConfig | null>(null);
  const [running, setRunning] = useState(false);
  const [error, setError] = useState<string | null>(null);
  const [mock, setMock] = useState(false);
  const [modeKnown, setModeKnown] = useState(false);
  const [activeTab, setActiveTab] = useState('trajectory');
  const [replayTime_s, setReplayTime_s] = useState(0);
  const [replayPlaying, setReplayPlaying] = useState(false);
  const [replayVisibleIds, setReplayVisibleIds] = useState<Set<string>>(new Set());
  // Top-level surface: the engagement Simulator, interactive Studios, or the
  // globe-based scenario Author (issue #120).
  const [area, setArea] = useState<'simulator' | 'studios' | 'author'>(
    'simulator',
  );

  // Warm the WASM module and resolve real-vs-mock on mount.
  useEffect(() => {
    const requestedTab = new URL(window.location.href).searchParams.get('tab');
    if (requestedTab === 'multirun') setActiveTab('multirun');
    warmUp().then(() => {
      setMock(isMockMode());
      setModeKnown(isResolved());
    });
  }, []);

  // Run a config authored on the globe: switch to the Simulator surface so the
  // results/tabs render, then fire the normal run flow.
  async function handleRunAuthored(config: SimConfig) {
    setArea('simulator');
    setReplayPlaying(false);
    setReplayTime_s(0);
    await handleRun(config);
    setActiveTab('replay');
  }

  async function handleRun(config: SimConfig) {
    setRunning(true);
    setError(null);
    try {
      const r = config.schema_version === 2
        ? await runSim(config)
        : await runSim(config);
      setResult(r);
      setLastConfig(config.schema_version === 2 ? null : config);
      setReplayTime_s(replayStartTime_s(r));
      setReplayPlaying(false);
      setReplayVisibleIds(visibleEntityIds(r));
      setMock(isMockMode());
      setModeKnown(true);
    } catch (e) {
      setError(e instanceof Error ? e.message : String(e));
    } finally {
      setRunning(false);
    }
  }

  // Tab definitions. Each `render()` is invoked lazily by <Tabs> — only the
  // active tab's Plotly/Leaflet components ever mount. This keeps the page from
  // instantiating every chart at once on load (which triggered the Canvas2D
  // readback storm + setTimeout-handler violation).
  const tabs = useMemo<TabDef[]>(() => {
    if (!result) return [];
    const replayTab: TabDef = {
      id: 'replay',
      label: 'Heterogeneous Replay',
      render: () => (
        <div>
          <ReplayControls
            result={result}
            time_s={replayTime_s}
            playing={replayPlaying}
            visibleIds={replayVisibleIds}
            onTimeChange={setReplayTime_s}
            onPlayingChange={setReplayPlaying}
            onVisibleIdsChange={setReplayVisibleIds}
          />
          <CesiumGlobe
            result={result}
            time_s={replayTime_s}
            playing={replayPlaying}
            visibleIds={replayVisibleIds}
          />
        </div>
      ),
    };
    const multiRunTab: TabDef = {
      id: 'multirun',
      label: 'Multi-run Replay',
      render: () => <MultiRunReplay primaryResult={result} mock={mock} />,
    };
    if (result.schema_version === 2) return [replayTab, multiRunTab];
    return [
      replayTab,
      multiRunTab,
      {
        id: 'trajectory',
        label: 'Trajectory & Ground Track',
        // Stack the trajectory plot above the Leaflet ground track. Because
        // this render() runs only while the tab is active, the lazy
        // <GroundTrack> (and its Leaflet map) still mounts only on activation.
        render: () => (
          <div className="trajGroundStack">
            <TrajectoryPlot result={result} />
            <GroundTrack result={result} />
          </div>
        ),
      },
      {
        id: 'guidance',
        label: 'Guidance',
        render: () => <GuidancePanel result={result} />,
      },
      {
        id: 'navigation',
        label: 'Navigation',
        render: () => <NavigationPanel result={result} />,
      },
      {
        id: 'sensors',
        label: 'Sensors',
        render: () => <SensorsPanel result={result} />,
      },
      {
        id: 'environment',
        label: 'Environment / Aero',
        render: () => <EnvironmentPanel result={result} />,
      },
      {
        id: 'montecarlo',
        label: 'Monte Carlo',
        render: () => <MonteCarloPanel baseConfig={lastConfig} mock={mock} />,
      },
      {
        id: 'globe',
        label: '3D Globe',
        render: () => <CesiumGlobe result={result} />,
      },
      {
        id: 'explorer',
        label: 'Telemetry Explorer',
        render: () => <TelemetryExplorer result={result} />,
      },
      {
        id: 'validation',
        label: 'Validation',
        render: () => <ValidationFigures />,
      },
    ];
  }, [result, lastConfig, mock, replayTime_s, replayPlaying, replayVisibleIds]);

  return (
    <>
      <div className="intro">
        <div
          style={{ display: 'flex', alignItems: 'center', gap: 12, flexWrap: 'wrap' }}
        >
          <h1 style={{ marginBottom: 0 }}>Interactive GNC engagement simulator</h1>
          {modeKnown ? (
            <span
              className={`badge ${mock ? 'mock' : 'real'}`}
              title={
                mock
                  ? 'WASM unavailable — showing a committed contract fixture; Monte Carlo is not live'
                  : 'Running the C++ core compiled to WebAssembly in your browser'
              }
            >
              {mock ? 'MOCK · sample data' : 'LIVE · WASM'}
            </span>
          ) : null}
          <div
            className="seg"
            role="tablist"
            aria-label="Surface"
            style={{ marginLeft: 'auto' }}
          >
            <button
              type="button"
              role="tab"
              aria-selected={area === 'simulator'}
              className={area === 'simulator' ? 'segActive' : ''}
              onClick={() => setArea('simulator')}
            >
              Simulator
            </button>
            <button
              type="button"
              role="tab"
              aria-selected={area === 'studios'}
              className={area === 'studios' ? 'segActive' : ''}
              onClick={() => setArea('studios')}
            >
              Studios
            </button>
            <button
              type="button"
              role="tab"
              aria-selected={area === 'author'}
              className={area === 'author' ? 'segActive' : ''}
              onClick={() => setArea('author')}
            >
              Author
            </button>
          </div>
        </div>
        <p className="muted">
          Pick a scenario on the left and run a real engagement — the deterministic C++
          guidance, navigation &amp; control core executes entirely in your browser via
          WebAssembly. Models span 3/6-DOF flight dynamics, EKF / IMM / JPDA estimation,
          radar &amp; IR fusion, PN / APN / optimal (ZEM-ZEV) guidance, ballistic &amp; hypersonic
          threats, and many-on-many campaigns.
        </p>
      </div>

      {area === 'studios' ? (
        // Lazy-mounted: the Studios chunk (registry + studios + Plotly shell)
        // is only fetched/instantiated once this branch renders.
        <StudiosArea />
      ) : area === 'author' ? (
        // Lazy-mounted: the Cesium authoring chunk is only fetched/instantiated
        // once this branch renders, keeping Cesium out of the first-load JS.
        <div className="card">
          <ScenarioAuthor onRun={handleRunAuthored} running={running} />
        </div>
      ) : (
      <div className="shell">
        <ParamForm onRun={handleRun} running={running} />

        <div className="results">
          {error ? (
            <div className="card" style={{ borderColor: 'var(--err)' }}>
              <strong style={{ color: 'var(--err)' }}>Simulation error:</strong>{' '}
              {error}
            </div>
          ) : null}

          {!result ? (
            <div className="card placeholder">Run a simulation to see results.</div>
          ) : (
            <>
              <div className="card">
                {result.schema_version === 2 ? (
                  <div className="headline">
                    <div className="hstat"><span className="k">Status</span><span className="v">COMPLETE</span></div>
                    <div className="hstat"><span className="k">Entities</span><span className="v">{result.entities.length}</span></div>
                    <div className="hstat"><span className="k">Scenario</span><span className="v">{result.scenario_id}</span></div>
                    <div className="hstat"><span className="k">Seed</span><span className="v">{result.seed}</span></div>
                  </div>
                ) : (
                  <div className="headline">
                    <div className="hstat">
                      <span className="k">Status</span>
                      <span className={`v ${result.intercept ? 'hit' : 'nohit'}`}>
                        {result.intercept ? 'INTERCEPT' : 'MISS'}
                      </span>
                    </div>
                    <div className="hstat"><span className="k">Miss distance</span><span className="v">{result.miss_distance.toFixed(2)} m</span></div>
                    <div className="hstat"><span className="k">Intercept time</span><span className="v">{Number.isFinite(result.intercept_time) ? `${result.intercept_time.toFixed(2)} s` : '—'}</span></div>
                    <div className="hstat"><span className="k">Model · seed</span><span className="v">{result.model} · {result.seed}</span></div>
                  </div>
                )}
              </div>

              <div className="card">
                <Tabs tabs={tabs} active={activeTab} onChange={setActiveTab} />
              </div>
            </>
          )}
        </div>
      </div>
      )}
    </>
  );
}
