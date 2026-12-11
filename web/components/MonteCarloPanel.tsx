"use client";

/** Monte Carlo panel: runs the core-owned batch in WASM and reports core outcomes. */

import { useMemo, useState } from 'react';
import type { Data } from 'plotly.js-dist-min';
import type {
  LegacySimConfig,
  MonteCarloBatchResult,
  MonteCarloCaseResult,
} from '@/lib/types';
import { isMockMode, runMonteCarloBatch } from '@/lib/wasmRunner';
import { cep, mean } from '@/lib/stats';
import Plot from './Plot';

const MAX_CASES = 200;
const CEP_FIGURE = "/figures/montecarlo_cep.png";

export default function MonteCarloPanel({
  baseConfig,
  mock,
}: {
  baseConfig: LegacySimConfig | null;
  mock: boolean;
}) {
  const [numCases, setNumCases] = useState(50);
  const [running, setRunning] = useState(false);
  const [results, setResults] = useState<MonteCarloCaseResult[]>([]);
  const [batchStatus, setBatchStatus] = useState<MonteCarloBatchResult | null>(
    null,
  );
  const [batchError, setBatchError] = useState<string | null>(null);
  const [figureOk, setFigureOk] = useState(true);

  async function runBatch() {
    if (!baseConfig) return;
    const n = Number.isFinite(numCases)
      ? Math.max(0, Math.min(MAX_CASES, Math.floor(numCases)))
      : 0;
    setRunning(true);
    setResults([]);
    setBatchStatus(null);
    setBatchError(null);

    // Give React one paint opportunity before the bounded, synchronous WASM call starts.
    await new Promise((resolve) => setTimeout(resolve, 0));

    try {
      const cfg: LegacySimConfig = {
        ...baseConfig,
        monte_carlo: {
          launch_speed_sigma: 0,
          launch_elevation_sigma_deg: 0,
          target_pos_sigma: 0,
          ...baseConfig.monte_carlo,
          num_cases: n,
        },
      };
      const batch = await runMonteCarloBatch(cfg);
      setBatchStatus(batch);
      setResults(batch.cases);
      if (batch.error) {
        setBatchError(batch.error);
      } else if (batch.failed > 0 || batch.completed !== batch.requested) {
        const failed =
          batch.failed > 0 ? batch.failed : batch.requested - batch.completed;
        setBatchError(
          `Batch incomplete: ${failed} of ${batch.requested} cases failed`,
        );
      }
    } catch (error) {
      setBatchStatus({
        requested: n,
        completed: 0,
        failed: n,
        limit: MAX_CASES,
        cases: [],
      });
      setBatchError(
        error instanceof Error
          ? error.message
          : 'Unknown Monte Carlo batch error',
      );
    } finally {
      setRunning(false);
    }
  }

  const stats = useMemo(() => {
    if (results.length === 0) return null;
    const missDistancesM = results.map((result) => result.miss_distance);
    return {
      n: results.length,
      cepM: cep(missDistancesM),
      meanM: mean(missDistancesM),
      pHit:
        results.filter((result) => result.intercept).length / results.length,
    };
  }, [results]);

  const histData = useMemo<Data[]>(() => {
    if (results.length === 0) return [];
    return [
      {
        x: results.map((result) => result.miss_distance),
        type: "histogram",
        name: "Radial miss distance",
        marker: { color: "#90cdf4" },
        nbinsx: 24,
      },
    ];
  }, [results]);

  if (mock || isMockMode()) {
    return (
      <div>
        <h3 style={{ margin: "0 0 4px" }}>Monte Carlo</h3>
        <p className="muted">
          Mock mode: live native-equivalent Monte Carlo is unavailable because
          the WASM batch could not be loaded. The figure below is an
          illustrative native baseline, not a live result for this config or
          seed.
        </p>
        {figureOk ? (
          <img
            src={CEP_FIGURE}
            alt="Illustrative native Monte Carlo CEP baseline"
            style={{
              width: "100%",
              borderRadius: 8,
              border: "1px solid #1f2a36",
            }}
            onError={() => setFigureOk(false)}
          />
        ) : (
          <div className="placeholder">montecarlo_cep.png not built yet</div>
        )}
      </div>
    );
  }

  return (
    <div>
      <h3 style={{ margin: "0 0 4px" }}>Monte Carlo</h3>
      {!baseConfig ? (
        <p className="muted" role="status">
          Run a legacy guidance engagement to configure its core Monte Carlo
          batch. Schema-v2 entity campaigns do not define the legacy
          `monte_carlo` dispersion block.
        </p>
      ) : null}

      <div className="mcControls">
        <label className="field inline">
          <span>Cases (0–{MAX_CASES})</span>
          <input
            type="number"
            min={0}
            max={MAX_CASES}
            value={numCases}
            onChange={(event) => {
              const requestedCases = Number(event.target.value);
              setNumCases(
                Number.isFinite(requestedCases)
                  ? Math.max(0, Math.min(MAX_CASES, Math.floor(requestedCases)))
                  : 0,
              );
            }}
            disabled={running}
          />
        </label>
        <button
          type="button"
          className="primary"
          onClick={runBatch}
          disabled={running || !baseConfig}
        >
          {running ? "Running core batch…" : "Run batch"}
        </button>
      </div>

      <p className="muted" style={{ margin: "8px 0" }}>
        Browser batches are capped at {MAX_CASES} cases. Dispersion and per-case
        seeds are planned and executed by the C++ core in WASM; CEP50 is the
        median analytic radial miss distance.
      </p>

      {batchStatus ? (
        <div className="statsRow" aria-live="polite">
          <div className="stat">
            <span className="k">Requested</span>
            <span className="v">{batchStatus.requested}</span>
          </div>
          <div className="stat">
            <span className="k">Completed</span>
            <span className="v">{batchStatus.completed}</span>
          </div>
          <div className="stat">
            <span className="k">Failed</span>
            <span className="v">{batchStatus.failed}</span>
          </div>
        </div>
      ) : null}

      {batchError ? (
        <p className="muted" role="alert" style={{ color: "#fc8181" }}>
          {batchError}
        </p>
      ) : null}

      {stats ? (
        <div className="statsRow">
          <div className="stat">
            <span className="k">N (completed)</span>
            <span className="v">{stats.n}</span>
          </div>
          <div className="stat">
            <span className="k">CEP50</span>
            <span className="v">{stats.cepM.toFixed(2)} m</span>
          </div>
          <div className="stat">
            <span className="k">Mean radial miss</span>
            <span className="v">{stats.meanM.toFixed(2)} m</span>
          </div>
          <div className="stat">
            <span className="k">Hit fraction</span>
            <span className="v">{(stats.pHit * 100).toFixed(0)}%</span>
          </div>
        </div>
      ) : null}

      {results.length > 0 ? (
        <Plot
          data={histData}
          layout={{
            title: {
              text: "Radial miss-distance distribution",
              font: { size: 13 },
            },
            xaxis: { title: { text: "Analytic CPA miss distance [m]" } },
            yaxis: { title: { text: "Count" } },
          }}
        />
      ) : (
        <p className="muted">
          {batchStatus?.requested === 0 && !batchError
            ? 'N=0 completed with no cases.'
            : 'Run a batch to see completed core outcomes.'}
        </p>
      )}
    </div>
  );
}
