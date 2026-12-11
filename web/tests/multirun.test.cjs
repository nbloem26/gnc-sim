const assert = require('node:assert/strict');
const { readFileSync } = require('node:fs');
const path = require('node:path');
const test = require('node:test');

const {
  OVERLAY_LIMIT,
  addRun,
  admitOverlayRun,
  interpolateScalar,
  interpolateVector,
  makeReplayRun,
  parseReplayUrl,
  replayUrl,
  replayCsvRows,
  replayExportRecords,
  overlayOriginDiagnostics,
  sampleChannelAt,
  stableRunColor,
} = require('../.test-build/lib/multiRun.js');
const { isRegistryExport, resolveRegistryExport } = require('../.test-build/lib/runRegistry.js');
const { reconcilePrimaryRun, zoomTimelineIfPresent } = require('../.test-build/lib/replayRuntime.js');

const fixture = (name) => JSON.parse(readFileSync(path.join(__dirname, '..', 'public', 'fixtures', name), 'utf8'));
const coarse = fixture('multirun_coarse.json');
const fine = fixture('multirun_fine.json');
const run = (id, value) => makeReplayRun(id, id, value, { source: 'mock' });

test('different sample grids interpolate at one shared time without extrapolation', () => {
  assert.equal(interpolateScalar(coarse.series.t, coarse.series.veh_x, 0.75), 75);
  assert.equal(interpolateScalar(fine.series.t, fine.series.veh_x, 0.75), 95);
  assert.deepEqual(interpolateVector(fine.series.t, fine.series.t.map((_, index) => [fine.series.veh_x[index], fine.series.veh_y[index], fine.series.veh_z[index]]), 0.75), [95, 20, 47.5]);
  assert.equal(interpolateScalar(fine.series.t, fine.series.veh_x, 3), null);
});

test('angle interpolation takes the shortest path and discrete samples hold', () => {
  const deg = (value) => value * Math.PI / 180;
  assert.ok(Math.abs(interpolateScalar([0, 1], [deg(170), deg(-170)], 0.5, { angular: true }) - Math.PI) < 1e-12);
  assert.equal(interpolateScalar([0, 1], [2, 9], 0.8, { discrete: true }), 2);
});

test('overlay limit is enforced and rejected admission is atomic', () => {
  const runs = [];
  for (let index = 0; index < OVERLAY_LIMIT; index += 1) runs.push(run(`run-${index}`, index % 2 ? coarse : fine));
  assert.throws(() => addRun(runs, run('too-many', coarse)), /Overlay limit reached/);
  const visible = new Set(runs.slice(0, 2).map((entry) => entry.id));
  const rejected = admitOverlayRun(runs, visible, run('too-many', coarse));
  assert.equal(rejected.admitted, false);
  assert.equal(rejected.runs, runs);
  assert.equal(rejected.visibleRunIds, visible);
  assert.match(rejected.error, /Overlay limit reached/);
  assert.throws(() => makeReplayRun('bad', 'bad', { schema_version: 99 }, { source: 'file' }), /Unsupported/);
});

test('URL round trip restores bounded run IDs, time, and layers', () => {
  const state = { runIds: ['one', 'two', 'three', 'four', 'five'], visibleRunIds: ['two', 'four'], selectedRunId: 'two', time_s: 1.25 };
  const path = replayUrl('https://example.test/app?keep=yes', state);
  const restored = parseReplayUrl(`https://example.test${path}`);
  assert.deepEqual(restored.runIds, ['one', 'two', 'three', 'four']);
  assert.deepEqual(restored.visibleRunIds, ['two', 'four']);
  assert.equal(restored.selectedRunId, 'two');
  assert.equal(restored.time_s, 1.25);
  assert.match(path, /keep=yes/);
  assert.deepEqual(parseReplayUrl('https://example.test/?runs=one&layers=').visibleRunIds, []);
});

test('stable labels/colors and units survive sampled export', () => {
  const first = run('stable-id', coarse);
  assert.equal(first.color, stableRunColor('stable-id'));
  assert.equal(first.label, 'stable-id');
  assert.deepEqual(sampleChannelAt(first, 'veh_x', 0.5), [{ name: 'veh_x', unit: 'm', value: 50 }]);
});

test('RunDB-shaped transport resolves inline payloads and retains diagnostics', () => {
  const metadata = (runId, overrides = {}) => ({
    run_id: runId,
    experiment_id: null,
    campaign_id: null,
    kind: 'single',
    name: `run ${runId}`,
    scenario: 'fixture',
    model: '3dof',
    model_tier: 'fast',
    seed: runId,
    config_hash: `hash-${runId}`,
    git_revision: 'abc123',
    git_dirty: false,
    git_version: 'abc123',
    config_schema_version: 1,
    status: 'success',
    created_utc: '2026-01-01T00:00:00Z',
    completed_utc: '2026-01-01T00:00:01Z',
    tags: [],
    artifacts: [{ artifact_id: runId, run_id: runId, kind: 'result', path: `run-${runId}.json`, sha256: null, size_bytes: null, payload: coarse }],
    ...overrides,
  });
  const document = {
    schema_version: 2,
    runs: [
      metadata(3, { seed: '9007199254740993' }),
      metadata(2, { artifacts: [{ artifact_id: 2, run_id: 2, kind: 'result', path: 'missing.json', sha256: null, size_bytes: null }] }),
      metadata(1, { artifacts: [{ artifact_id: 1, run_id: 1, kind: 'result', path: 'bad.json', sha256: null, size_bytes: null, payload: { schema_version: 99 } }] }),
    ],
  };
  assert.equal(isRegistryExport(document), true);
  const importTime = '2026-12-11T10:00:00.000Z';
  const resolved = resolveRegistryExport(document, importTime);
  assert.equal(resolved.runs.length, 1);
  assert.match(resolved.runs[0].id, /^registry-3-/);
  assert.equal(resolved.diagnostics.length, 2);
  assert.deepEqual(resolved.diagnostics.map((entry) => entry.availability), ['missing', 'corrupt']);
  assert.equal(resolved.runs[0].provenance.run_id, 3);
  assert.equal(resolved.runs[0].provenance.seed, '9007199254740993');
  assert.equal(resolved.runs[0].provenance.imported_at, importTime);
  assert.notEqual(resolved.runs[0].provenance.imported_at, resolved.runs[0].provenance.completed_utc);
  assert.equal(resolved.runs[0].provenance.experiment_id, null);
  assert.equal(resolved.runs[0].provenance.git_version, 'abc123');
  assert.deepEqual(resolved.runs[0].provenance.artifacts.map((artifact) => artifact.path), ['run-3.json']);
  assert.equal(resolveRegistryExport(document.runs).runs.length, 1);
  assert.equal(resolveRegistryExport(document.runs[0]).runs.length, 1);
  assert.throws(() => resolveRegistryExport([{ run_id: 1 }]), /malformed/);
});

test('CSV emits unavailable rows and full provenance outside a shared interval', () => {
  const shiftedResult = structuredClone(coarse);
  shiftedResult.series.t = coarse.series.t.map((time_s) => time_s + 10);
  const shifted = makeReplayRun('shifted', 'shifted', shiftedResult, {
    source: 'local-registry',
    run_id: 17,
    experiment_id: 4,
    git_revision: 'abcdef',
    git_dirty: true,
    tags: ['nightly'],
  });
  const rows = replayCsvRows([shifted], ['veh_x'], 0.5);
  assert.equal(rows.length, 1);
  assert.equal(rows[0][21], '');
  assert.equal(rows[0][25], 'unavailable');
  assert.match(rows[0][26], /outside/);
  const provenance = JSON.parse(rows[0][27]);
  assert.equal(provenance.run_id, 17);
  assert.equal(provenance.git_dirty, true);
  assert.deepEqual(provenance.tags, ['nightly']);
});

test('CSV emits one row per schema-v2 entity across mixed lifecycle intervals', () => {
  const lifecycleResult = {
    schema_version: 2,
    scenario_id: 'mixed-lifecycle',
    frame: 'enu-wgs84',
    timestamps_s: [0, 1, 2, 3],
    entities: [
      {
        entity_id: 'early', kind: 'aircraft', model: 'fixed_wing_3dof', start_index: 0,
        terminal: null,
        channels: {
          position_m: [[0, 0, 0], [1, 0, 0]],
          velocity_mps: [[1, 0, 0], [1, 0, 0]],
        },
      },
      {
        entity_id: 'late', kind: 'ground_vehicle', model: 'kinematic_bicycle', start_index: 2,
        terminal: null,
        channels: {
          position_m: [[20, 0, 0], [30, 0, 0]],
          velocity_mps: [[10, 0, 0], [10, 0, 0]],
        },
      },
    ],
    events: [], seed: 7, git_sha: 'lifecycle', origin: coarse.origin, dt: 1, t_end: 3,
  };
  const lifecycle = makeReplayRun('lifecycle', 'lifecycle', lifecycleResult, { source: 'mock' });
  const rows = replayCsvRows([lifecycle], ['position_m'], 2.5);
  assert.equal(rows.length, 2);
  const early = rows.find((row) => row[21] === 'early');
  const late = rows.find((row) => row[21] === 'late');
  assert.equal(early[25], 'unavailable');
  assert.match(early[26], /early.*sample interval/);
  assert.equal(late[25], 'available');
  assert.deepEqual(JSON.parse(late[24]), [25, 0, 0]);

  const jsonRecords = replayExportRecords(lifecycle, ['position_m'], 2.5);
  assert.deepEqual(jsonRecords.map((record) => record.entity_id), ['early', 'late']);
  assert.deepEqual(jsonRecords.map((record) => record.availability), ['unavailable', 'available']);
  assert.match(jsonRecords[0].diagnostic, /early.*sample interval/);
});

test('controlled Cesium mode safely skips missing timeline widgets', () => {
  assert.equal(zoomTimelineIfPresent({}, 'start', 'stop'), false);
  const calls = [];
  assert.equal(zoomTimelineIfPresent({ timeline: { zoomTo: (start, stop) => calls.push([start, stop]) } }, 'start', 'stop'), true);
  assert.deepEqual(calls, [['start', 'stop']]);
});

test('primary result replacement preserves overlays and resets replay selection', () => {
  const oldPrimary = run('old-primary', coarse);
  const overlay = run('overlay', fine);
  const newPrimaryResult = structuredClone(fine);
  newPrimaryResult.series.t = fine.series.t.map((time_s) => time_s + 5);
  const newPrimary = run('new-primary', newPrimaryResult);
  const reconciled = reconcilePrimaryRun([oldPrimary, overlay], oldPrimary.id, newPrimary);
  assert.deepEqual(reconciled.runs.map((entry) => entry.id), ['new-primary', 'overlay']);
  assert.deepEqual([...reconciled.visibleRunIds], ['new-primary', 'overlay']);
  assert.equal(reconciled.time_s, 5);
  assert.equal(reconciled.primaryId, 'new-primary');
});

test('Cartesian overlays reject mismatched local origins with export diagnostics', () => {
  const base = run('base-origin', coarse);
  const shiftedResult = structuredClone(coarse);
  shiftedResult.origin = { ...shiftedResult.origin, lat0_deg: shiftedResult.origin.lat0_deg + 1 };
  const shifted = run('shifted-origin', shiftedResult);
  const diagnostics = overlayOriginDiagnostics([base, shifted]);
  assert.deepEqual(diagnostics.map((entry) => entry.compatible), [true, false]);
  assert.match(diagnostics[1].diagnostic, /origin\/frame differs/);
  const rows = replayCsvRows([base, shifted], ['veh_x'], 0.5);
  const shiftedRow = rows.find((row) => row[0] === 'shifted-origin');
  assert.equal(shiftedRow[15], 'enu-wgs84');
  assert.equal(shiftedRow[16], shiftedResult.origin.lat0_deg);
  assert.equal(shiftedRow[19], 'incompatible');
  assert.match(shiftedRow[20], /Cartesian overlay unavailable/);
});
