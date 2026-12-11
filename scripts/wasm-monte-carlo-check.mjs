// Native/WASM Monte Carlo batch parity and bounded edge-case checks.
import { execFileSync } from 'node:child_process';
import { mkdirSync, readFileSync, rmSync, writeFileSync } from 'node:fs';
import { dirname, join } from 'node:path';
import { fileURLToPath } from 'node:url';
import { configToWasmJson } from '../web/lib/wasmConfig.mjs';

const REPO_ROOT = join(dirname(fileURLToPath(import.meta.url)), '..');
const CASE_LIMIT = 200;
const outDir = join(REPO_ROOT, 'runs', '.gncsim-monte-carlo-check');

function assert(condition, message) {
  if (!condition) throw new Error(message);
}

function assertEmptyStatus(result, requested) {
  assert(result.requested === requested, `requested mismatch: ${JSON.stringify(result)}`);
  assert(result.completed === 0, `completed must be zero: ${JSON.stringify(result)}`);
  assert(result.cases.length === 0, `cases must be empty: ${JSON.stringify(result)}`);
  assert(result.limit === CASE_LIMIT, `limit mismatch: ${JSON.stringify(result)}`);
}

const wasmBinary = new Uint8Array(
  readFileSync(join(REPO_ROOT, 'web', 'public', 'wasm', 'gncsim.wasm')),
);
const { default: createGncSim } = await import(
  join(REPO_ROOT, 'web', 'public', 'wasm', 'gncsim.js')
);
const mod = await createGncSim({ wasmBinary });
assert(typeof mod.run_monte_carlo === 'function', 'WASM does not export run_monte_carlo');

const cfg = JSON.parse(
  readFileSync(join(REPO_ROOT, 'configs', 'homing_3dof.json'), 'utf8'),
);
// Keep this above JS's safe-integer limit: it is the browser config boundary regression.
cfg.seed = '9007199254740993';
let rejectedUnsafeNumber = false;
try {
  configToWasmJson({ ...cfg, seed: 9007199254740992 });
} catch {
  rejectedUnsafeNumber = true;
}
assert(rejectedUnsafeNumber, 'browser serializer accepted an unsafe numeric master seed');
cfg.monte_carlo = {
  launch_speed_sigma: 15,
  launch_elevation_sigma_deg: 0.5,
  target_pos_sigma: 50,
  ...cfg.monte_carlo,
  num_cases: 3,
};

rmSync(outDir, { recursive: true, force: true });
mkdirSync(outDir, { recursive: true });
try {
  const configText = configToWasmJson(cfg);
  assert(
    JSON.parse(configText).seed === '9007199254740993',
    `browser boundary rounded master seed: ${configText}`,
  );
  const configPath = join(outDir, 'config.json');
  writeFileSync(configPath, configText);
  execFileSync(
    join(REPO_ROOT, 'build-native', 'apps', 'cli', 'gncsim'),
    ['--config', configPath, '--out', outDir],
    { cwd: REPO_ROOT, stdio: 'pipe' },
  );

  const nativeRows = readFileSync(join(outDir, 'summary.csv'), 'utf8')
    .trim()
    .split('\n')
    .slice(1)
    .map((line) => {
      const [index, seed, missDistanceM, interceptTimeS, intercept] = line.split(',');
      return {
        index: Number(index),
        seed,
        miss_distance: Number(missDistanceM),
        intercept_time: Number(interceptTimeS),
        intercept: intercept === '1',
      };
    });

  const batch = JSON.parse(mod.run_monte_carlo(configText));
  assert(!batch.error, `3-case WASM error: ${batch.error}`);
  assert(
    batch.requested === 3 &&
      batch.completed === 3 &&
      batch.failed === 0 &&
      batch.cases.length === 3 &&
      batch.limit === CASE_LIMIT,
    `unexpected 3-case result: ${JSON.stringify(batch)}`,
  );
  assert(nativeRows.length === batch.cases.length, 'native/WASM case counts differ');
  for (let i = 0; i < nativeRows.length; i += 1) {
    const native = nativeRows[i];
    const wasm = batch.cases[i];
    assert(
      native.index === wasm.index &&
        native.seed === wasm.seed &&
        native.miss_distance === wasm.miss_distance &&
        native.intercept_time === wasm.intercept_time &&
        native.intercept === wasm.intercept,
      `case ${i} differs native=${JSON.stringify(native)} wasm=${JSON.stringify(wasm)}`,
    );
  }

  cfg.monte_carlo.num_cases = 0;
  const zero = JSON.parse(mod.run_monte_carlo(configToWasmJson(cfg)));
  assertEmptyStatus(zero, 0);
  assert(!zero.error && zero.failed === 0, `N=0 behavior incorrect: ${JSON.stringify(zero)}`);

  cfg.monte_carlo.num_cases = CASE_LIMIT;
  const maximumStartS = performance.now() / 1000;
  const maximum = JSON.parse(mod.run_monte_carlo(configToWasmJson(cfg)));
  const maximumElapsedS = performance.now() / 1000 - maximumStartS;
  assert(
    !maximum.error &&
      maximum.requested === CASE_LIMIT &&
      maximum.completed === CASE_LIMIT &&
      maximum.failed === 0 &&
      maximum.cases.length === CASE_LIMIT,
    `maximum behavior incorrect: ${JSON.stringify(maximum)}`,
  );

  cfg.monte_carlo.num_cases = CASE_LIMIT + 1;
  const tooMany = JSON.parse(mod.run_monte_carlo(configToWasmJson(cfg)));
  assertEmptyStatus(tooMany, CASE_LIMIT + 1);
  assert(tooMany.failed === CASE_LIMIT + 1 && typeof tooMany.error === 'string',
    `limit behavior incorrect: ${JSON.stringify(tooMany)}`);

  cfg.monte_carlo.num_cases = -1;
  for (const numCases of [-1, 4294967296, -4294967295, -4294967096]) {
    cfg.monte_carlo.num_cases = numCases;
    const invalidCount = JSON.parse(mod.run_monte_carlo(configToWasmJson(cfg)));
    assertEmptyStatus(invalidCount, 0);
    assert(typeof invalidCount.error === 'string',
      `invalid case count ${numCases} was not rejected: ${JSON.stringify(invalidCount)}`);
  }
  cfg.monte_carlo.num_cases = -1;

  const invalid = JSON.parse(mod.run_monte_carlo('{'));
  assertEmptyStatus(invalid, 0);
  assert(invalid.failed === 0 && typeof invalid.error === 'string',
    `invalid-config behavior incorrect: ${JSON.stringify(invalid)}`);

  console.log(
    `WASM Monte Carlo check OK: exact native ordering/outcomes, N=0, ` +
      `N=${CASE_LIMIT}, invalid count/config, and WASM error status ` +
      `(maximum batch ${maximumElapsedS.toFixed(3)} s).`,
  );
} finally {
  rmSync(outDir, { recursive: true, force: true });
}
