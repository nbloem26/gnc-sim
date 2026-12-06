// gnc-sim — determinism guard (issue #50).
//
// Enforces the tiered-fidelity guarantee documented in docs/ARCHITECTURE.md §"Tiered model fidelity":
//
//   * FAST tier (WASM-safe, interactive): native<->WASM parity is GUARANTEED. This guard runs every
//     config in `fast_tier_configs` (configs/tiers.json) through the same native vs WASM comparison
//     as scripts/parity-check.mjs and asserts |Δ| within the parity tolerance for all of them.
//   * Coverage: every model the registry classifies as `fast` (configs/tiers.json `models`) must be
//     exercised by at least one fast-tier config (via `config_models`). Adding a fast-tier model to
//     the registry WITHOUT a parity-checked config that exercises it FAILS this guard — so parity
//     coverage always tracks the fast-tier model set.
//   * HIFI tier (high-fidelity native): asserted to be covered by the golden harness instead — each
//     `hifi_configs` entry must be a `configs/<name>.json` that exists (golden coverage is checked in
//     depth by postproc/gncpost/golden.py + the test_tiers.py / vnv leg).
//
// Usage (after scripts/build-native.sh + scripts/build-wasm.sh):
//   node scripts/determinism-guard.mjs
//
// Exit 0 = all fast-tier configs parity-clean and every fast-tier model covered; non-zero otherwise.
import { execFileSync } from 'node:child_process';
import { existsSync, mkdirSync, readFileSync, rmSync, writeFileSync } from 'node:fs';
import { join, dirname } from 'node:path';
import { fileURLToPath } from 'node:url';

const REPO_ROOT = join(dirname(fileURLToPath(import.meta.url)), '..');
const TIERS_PATH = join(REPO_ROOT, 'configs', 'tiers.json');
const CLI = join(REPO_ROOT, 'build-native', 'apps', 'cli', 'gncsim');
const WASM_JS = join(REPO_ROOT, 'web', 'public', 'wasm', 'gncsim.js');
const WASM_BIN = join(REPO_ROOT, 'web', 'public', 'wasm', 'gncsim.wasm');
// Same tolerance as scripts/parity-check.mjs: the established native<->WASM parity guarantee.
const TOL = 1e-6;

const tiers = JSON.parse(readFileSync(TIERS_PATH, 'utf8'));

// ---- Load the WASM module once (reused across configs). ----
const wasmBinary = new Uint8Array(readFileSync(WASM_BIN));
const { default: createGncSim } = await import(WASM_JS);
const mod = await createGncSim({ wasmBinary });

function compareValue(native, wasm, path, errors, stats) {
  if (typeof native === 'number' && typeof wasm === 'number') {
    const delta = Math.abs(native - wasm);
    stats.maxDelta = Math.max(stats.maxDelta, delta);
    if (!Number.isFinite(delta) || delta > TOL) {
      errors.push(`${path}: ${native} != ${wasm} (|Δ|=${delta})`);
    }
    return;
  }
  if (Array.isArray(native) && Array.isArray(wasm)) {
    if (native.length !== wasm.length) {
      errors.push(`${path}: length ${native.length} != ${wasm.length}`);
      return;
    }
    for (let i = 0; i < native.length; i += 1) {
      compareValue(native[i], wasm[i], `${path}[${i}]`, errors, stats);
    }
    return;
  }
  if (native && wasm && typeof native === 'object' && typeof wasm === 'object') {
    const keys = new Set([...Object.keys(native), ...Object.keys(wasm)]);
    for (const key of keys) compareValue(native[key], wasm[key], `${path}.${key}`, errors, stats);
    return;
  }
  if (native !== wasm) errors.push(`${path}: ${String(native)} != ${String(wasm)}`);
}

function compareSchemaV2(native, wasm) {
  const errors = [];
  const stats = { maxDelta: 0 };
  // Compare the complete serialized result. There are no intentionally non-semantic excluded
  // fields: origin, model/seed metadata, timestamps, entities, terminal state, events, and any
  // future top-level schema-v2 fields must all remain native/WASM-equivalent.
  compareValue(native, wasm, 'result', errors, stats);
  return { errors, maxDelta: stats.maxDelta };
}

function assertSchemaV2ComparatorCoversResult() {
  const baseline = { schema_version: 2, origin: { lat0_deg: 1, lon0_deg: 2, alt0_m: 3 } };
  if (compareSchemaV2(baseline, structuredClone(baseline)).errors.length !== 0) {
    throw new Error('schema-v2 comparator self-check failed for identical results');
  }
  const changed = structuredClone(baseline);
  changed.origin.lat0_deg += 1;
  if (compareSchemaV2(baseline, changed).errors.length === 0) {
    throw new Error('schema-v2 comparator self-check omitted a top-level result field');
  }
}

assertSchemaV2ComparatorCoversResult();

function runParity(name) {
  const configPath = join(REPO_ROOT, 'configs', `${name}.json`);
  const cfg = JSON.parse(readFileSync(configPath, 'utf8'));
  // Parity compares ONE deterministic run on both targets; neutralize any Monte-Carlo batch so the
  // native CLI runs the same single engagement WASM does (mirrors scripts/parity-check.mjs).
  if (cfg.monte_carlo) cfg.monte_carlo.num_cases = 0;
  const configText = JSON.stringify(cfg);

  const outDir = join(REPO_ROOT, 'build-native', 'determinism-guard', name);
  rmSync(outDir, { recursive: true, force: true });
  mkdirSync(outDir, { recursive: true });
  const normConfig = join(outDir, 'config.json');
  const nativeJson = join(outDir, 'result.json');
  writeFileSync(normConfig, configText);
  execFileSync(CLI, ['--config', normConfig, '--out', outDir, '--json', nativeJson], { stdio: 'pipe' });
  const nativeManifest = JSON.parse(readFileSync(join(outDir, 'manifest.json'), 'utf8'));
  const nativeResult = JSON.parse(readFileSync(nativeJson, 'utf8'));

  const wasmResult = JSON.parse(mod.run_sim(configText));
  if (wasmResult.error) throw new Error(`WASM run_sim error: ${wasmResult.error}`);

  let dMiss = 0;
  let nNative;
  let nWasm;
  let ok;
  let errors = [];
  if (cfg.schema_version === 2) {
    nNative = nativeResult.timestamps_s?.length ?? 0;
    nWasm = wasmResult.timestamps_s?.length ?? 0;
    const comparison = compareSchemaV2(nativeResult, wasmResult);
    dMiss = comparison.maxDelta;
    errors = comparison.errors;
    ok = errors.length === 0 && nNative === nWasm;
  } else {
    dMiss = Math.abs(nativeManifest.miss_distance - wasmResult.miss_distance);
    nNative = nativeManifest.num_frames;
    nWasm = wasmResult.series.t.length;
    ok = dMiss <= TOL && nNative === nWasm;
  }
  return { dMiss, nNative, nWasm, ok, errors };
}

let failures = 0;

// ---- (1) Fast-tier model coverage: every `fast` model must appear in some fast-tier config. ----
const fastModels = new Set();
for (const family of Object.values(tiers.models)) {
  for (const [key, tier] of Object.entries(family)) {
    if (tier === 'fast') fastModels.add(key);
  }
}
const covered = new Set();
for (const name of tiers.fast_tier_configs) {
  for (const m of tiers.config_models[name] ?? []) covered.add(m);
}
const uncovered = [...fastModels].filter((m) => !covered.has(m));
if (uncovered.length) {
  failures += uncovered.length;
  for (const m of uncovered) {
    console.error(
      `FAIL: fast-tier model '${m}' is in no fast_tier_configs entry (config_models) — ` +
        `add a parity-checked config that exercises it.`,
    );
  }
}
// Guard against a config claiming a model that isn't fast-tier (stale manifest).
for (const [name, models] of Object.entries(tiers.config_models)) {
  for (const m of models) {
    if (!fastModels.has(m)) {
      failures++;
      console.error(`FAIL: config_models['${name}'] lists '${m}', not a fast-tier model.`);
    }
  }
}
// For schema-v2 scenarios, verify the Entity coverage annotation matches the IDs actually present.
// This prevents a parity-clean fixture from falsely claiming support for an omitted vehicle model.
const entityModels = new Set(Object.keys(tiers.models.Entity ?? {}));
for (const name of tiers.fast_tier_configs) {
  const cfg = JSON.parse(readFileSync(join(REPO_ROOT, 'configs', `${name}.json`), 'utf8'));
  if (cfg.schema_version !== 2) continue;
  const actual = new Set((cfg.entities ?? []).map((entity) => entity.model));
  const claimed = new Set((tiers.config_models[name] ?? []).filter((m) => entityModels.has(m)));
  const missingClaims = [...actual].filter((m) => !claimed.has(m));
  const missingEntities = [...claimed].filter((m) => !actual.has(m));
  for (const m of missingClaims) {
    failures++;
    console.error(`FAIL: schema-v2 config '${name}' exercises Entity model '${m}' without claiming it.`);
  }
  for (const m of missingEntities) {
    failures++;
    console.error(`FAIL: schema-v2 config '${name}' claims Entity model '${m}' but does not use it.`);
  }
}

// ---- (2) Run parity on every fast-tier config. ----
console.log(`\nDeterminism guard — ${tiers.fast_tier_configs.length} fast-tier configs`);
console.log('='.repeat(78));
for (const name of tiers.fast_tier_configs) {
  const r = runParity(name);
  const tag = r.ok ? 'PARITY |Δ|=0 ' : 'FAIL        ';
  console.log(
    `  ${tag} ${name.padEnd(22)} |Δ|=${r.dMiss.toExponential(3)}  frames ${r.nNative}/${r.nWasm}`,
  );
  if (!r.ok) {
    failures++;
    for (const error of r.errors.slice(0, 10)) console.error(`    ${error}`);
    if (r.errors.length > 10) console.error(`    ... and ${r.errors.length - 10} more differences`);
    if (r.dMiss > TOL && r.errors.length === 0) {
      console.error(`    numeric channel differs by ${r.dMiss} (> ${TOL})`);
    }
    if (r.nNative !== r.nWasm) console.error(`    frame count differs (${r.nNative} vs ${r.nWasm})`);
  }
}

// ---- (3) Hi-fi configs must exist (golden-checked, not parity-guaranteed). ----
console.log('-'.repeat(78));
for (const name of tiers.hifi_configs ?? []) {
  const p = join(REPO_ROOT, 'configs', `${name}.json`);
  if (existsSync(p)) {
    console.log(`  GOLDEN-tier ${name.padEnd(22)} (config present; covered by golden harness)`);
  } else {
    failures++;
    console.error(`FAIL: hifi config '${name}' has no configs/${name}.json`);
  }
}

console.log('='.repeat(78));
if (failures) {
  console.error(`\nDETERMINISM GUARD FAILED — ${failures} problem(s).`);
  process.exit(1);
}
console.log('\nDETERMINISM GUARD OK — every fast-tier config is native↔WASM parity-clean,');
console.log('every fast-tier model is parity-covered, and hi-fi configs are golden-tier.\n');
