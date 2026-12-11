# GNC Studio — Web App

**GNC Studio** is an interactive guided-interceptor guidance, navigation & control
simulator. The deterministic C++ core is cross-compiled to WebAssembly and runs
**entirely in the browser** — no backend. It spans 3/6-DOF flight dynamics, EKF/IMM/JPDA
estimation, radar/IR fusion & phenomenology, PN/APN/optimal guidance, ballistic & hypersonic
threats, and many-on-many engagement campaigns, with a 3D Cesium globe and Monte-Carlo UQ.
Built with Next.js (App Router, TypeScript), Plotly.js, Leaflet, and CesiumJS.

## Develop

```bash
npm install
npm run dev      # http://localhost:3000
```

Locally the WASM artifact is usually absent, so the app runs in **mock mode**: it
loads `public/sample_result.json` (a real native-build result, identical in shape
to WASM output). A `MOCK · sample data` badge shows in the header. Everything
renders — only the seed/config inputs are inert because the same sample is
returned each run, and live Monte Carlo is replaced by the committed
`montecarlo_cep.png`.

## Build

```bash
npm run build    # static export to ./out (also the build gate used in CI)
npm run lint
```

`next.config.js` sets `output: 'export'`, so the app is a static SPA that drops
straight onto Vercel or any static host.

## Real WASM mode

CI (`scripts/build-wasm.sh`) cross-compiles the C++ core with Emscripten to:

- `public/wasm/gncsim.js`  — ES-module factory `createGncSim`
- `public/wasm/gncsim.wasm`

The factory yields a module exposing `run_sim(configJsonString) -> resultJsonString`.
When those files are present, `lib/wasmRunner.ts` loads and instantiates the
module on first run, the header flips to `LIVE · WASM`, and the form inputs,
seed sweeps, and live Monte Carlo all drive the actual simulation. If the
artifact is missing or fails to load, it transparently falls back to mock mode.

## Layout

| Path | Purpose |
|---|---|
| `app/page.tsx` | Main simulator (param form + results) |
| `app/validation/page.tsx` | Engineering validation figures |
| `lib/wasmRunner.ts` | WASM load + mock fallback, `runSim()` |
| `lib/enuToGeodetic.ts` | ENU → lat/lon for the ground track (DATA_CONTRACT §6) |
| `lib/types.ts` | Config + result types (DATA_CONTRACT §1/§2) |
| `components/` | Plotly trajectory/state plots, Leaflet ground track, Monte Carlo |

Plotly and Leaflet are dynamically imported client-side (`ssr: false`) to avoid
SSR `window` errors during static export.

## Multi-run replay

The **Multi-run Replay** tab compares up to four completed result JSON files. Runs can be
loaded from explicit file inputs or from this browser's IndexedDB-backed local registry; this is
not a hosted/shared registry. Current runs and imported files are cached locally with their source,
git revision, schema version, and file provenance. A missing URL run is reported rather than
silently ignored. The tab includes two bundled fixtures with different sample grids, and works in
mock mode without a WASM build.

All overlays use one simulation clock. Position, velocity, and scalar channels are linearly
interpolated; angles use shortest-path interpolation; discrete channels hold the preceding sample;
the selected time is clamped to the combined replay interval and channels are never extrapolated.
Run IDs determine stable colors. URL parameters `runs`, `time`, `layers`, `selected`, and
`tab=multirun` restore a locally resolvable selection.

### Registry adapter assumptions (#155)

The browser never opens the Python/SQLite database directly. The local adapter deliberately mirrors
issue #155's run identity/provenance (`run_id`, name, scenario/model, seed, `config_hash`,
`git_revision`/dirty state, schema version, status, and artifact references), but materializes a
resolved result in IndexedDB. A future SQLite bridge should therefore implement
`list()/resolve(id)`, preserve newest-`run_id` ordering, and return a success-run plus readable
`result`/manifest artifacts; raw SQLite paths remain outside the web contract. Registry-level transport accepts the named `{schema_version: 2, runs: [...]}` form and the exact
bare `RunMeta` array/object emitted by #155 CLI list/show. Browser transport may supplement an artifact with
optional `payload`; that field is transport-only and must not become a RunDB field. Path-only or
later-missing artifacts are reported per run as `missing`, malformed inline payloads as `corrupt`,
and a corrupt registry document fails as a whole. Artifacts remain external file references in
RunDB, and telemetry is not duplicated in its SQLite index. The current in-browser cache preserves
the same isolation while #155 is unmerged.

JSON and CSV exports include the selected time, channel names and units, source provenance, git
revision, schema version, result metrics, and interpolated channel values. `npm run test:multirun`
checks interpolation across the bundled grids, the four-run bound, corruption handling, stable
identity, and URL round-trips. Cesium and Plotly remain behind the active, dynamically loaded tab.
