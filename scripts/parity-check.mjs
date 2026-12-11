// gnc-sim — native <-> WASM determinism parity check (run in CI after build-wasm.sh + build-native.sh).
// Same config + seed must produce the same outcome from the C++ binary and the WASM module,
// proving the browser sim matches the validated native build. Usage:
//   node scripts/parity-check.mjs configs/homing_3dof.json
import { execFileSync } from 'node:child_process';
import { mkdirSync, readFileSync, rmSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';
import { configToWasmJson } from '../web/lib/wasmConfig.mjs';

const configPath = process.argv[2] ?? 'configs/homing_3dof.json';
const TOL = 1e-6;

// Parity compares a SINGLE deterministic run on both targets. If given a Monte Carlo config,
// neutralize the batch (num_cases=0) so the native CLI runs the same single engagement as WASM.
const cfg = JSON.parse(readFileSync(configPath, 'utf8'));
if (cfg.monte_carlo) cfg.monte_carlo.num_cases = 0;
// Exact uint64 regression: JS receives the web boundary as a decimal string, not a rounded number.
cfg.seed = '9007199254740993';
const configText = configToWasmJson(cfg);
if (JSON.parse(configText).seed !== '9007199254740993') {
  throw new Error('browser config serializer did not preserve the exact master seed');
}

// --- Native: run the CLI, read miss_distance from manifest.json ---
const outDir = join(process.cwd(), 'runs', '.gncsim-parity');
rmSync(outDir, { recursive: true, force: true });
mkdirSync(outDir, { recursive: true });
const normConfig = join(outDir, 'config.json');
writeFileSync(normConfig, configText);
execFileSync('./build-native/apps/cli/gncsim', ['--config', normConfig, '--out', outDir], {
  stdio: 'inherit',
});
const nativeManifest = JSON.parse(readFileSync(join(outDir, 'manifest.json'), 'utf8'));
if (nativeManifest.seed !== '9007199254740993') {
  throw new Error(`native manifest lost exact master seed: ${String(nativeManifest.seed)}`);
}

// --- WASM: load the Emscripten module, call run_sim with the same config ---
// Pass the .wasm bytes directly so this works under Node's file:// loader (no fetch needed).
const wasmBinary = new Uint8Array(readFileSync(new URL('../web/public/wasm/gncsim.wasm', import.meta.url)));
const { default: createGncSim } = await import('../web/public/wasm/gncsim.js');
const mod = await createGncSim({ wasmBinary });
const wasmResult = JSON.parse(mod.run_sim(configText));
if (wasmResult.error) throw new Error('WASM run_sim error: ' + wasmResult.error);
if (wasmResult.seed !== '9007199254740993') {
  throw new Error(`WASM result lost exact master seed: ${String(wasmResult.seed)}`);
}

// --- Compare ---
let maxDelta = 0;
let nNative;
let nWasm;
if (cfg.schema_version === 2) {
  nNative = nativeManifest.timestamps_s?.length ?? 0;
  nWasm = wasmResult.timestamps_s?.length ?? 0;
  const compareNumbers = (nativeValue, wasmValue) => {
    if (typeof nativeValue !== 'number' || typeof wasmValue !== 'number') return false;
    maxDelta = Math.max(maxDelta, Math.abs(nativeValue - wasmValue));
    return true;
  };
  const compareVector = (nativeVector, wasmVector) => nativeVector?.length === 3 &&
    wasmVector?.length === 3 &&
    compareNumbers(nativeVector[0], wasmVector[0]) &&
    compareNumbers(nativeVector[1], wasmVector[1]) &&
    compareNumbers(nativeVector[2], wasmVector[2]);

  let structurallyEqual = nativeManifest.entities?.length === wasmResult.entities?.length;
  if (structurallyEqual && nativeManifest.timestamps_s.length === wasmResult.timestamps_s.length) {
    for (let i = 0; i < nativeManifest.timestamps_s.length; ++i) {
      structurallyEqual = compareNumbers(nativeManifest.timestamps_s[i], wasmResult.timestamps_s[i]) && structurallyEqual;
    }
    for (let entityIndex = 0; entityIndex < nativeManifest.entities.length; ++entityIndex) {
      const nativeEntity = nativeManifest.entities[entityIndex];
      const wasmEntity = wasmResult.entities[entityIndex];
      const nativePosition = nativeEntity.channels?.position_m;
      const wasmPosition = wasmEntity.channels?.position_m;
      const nativeVelocity = nativeEntity.channels?.velocity_mps;
      const wasmVelocity = wasmEntity.channels?.velocity_mps;
      const nativeTerminal = nativeEntity.terminal;
      const wasmTerminal = wasmEntity.terminal;
      structurallyEqual = nativeEntity.entity_id === wasmEntity.entity_id &&
        nativeEntity.kind === wasmEntity.kind && nativeEntity.model === wasmEntity.model &&
        nativeEntity.start_index === wasmEntity.start_index &&
        nativeTerminal?.code === wasmTerminal?.code &&
        nativeTerminal?.reason === wasmTerminal?.reason &&
        (nativeTerminal === null || compareNumbers(nativeTerminal?.time_s, wasmTerminal?.time_s)) &&
        nativePosition?.length === wasmPosition?.length &&
        nativeVelocity?.length === wasmVelocity?.length && structurallyEqual;
      for (let i = 0; structurallyEqual && i < nativePosition.length; ++i) {
        structurallyEqual = compareVector(nativePosition[i], wasmPosition[i]) &&
          compareVector(nativeVelocity[i], wasmVelocity[i]) && structurallyEqual;
      }
    }
  } else {
    structurallyEqual = false;
  }
  if (!structurallyEqual) maxDelta = Number.POSITIVE_INFINITY;
} else {
  maxDelta = Math.abs(nativeManifest.miss_distance - wasmResult.miss_distance);
  nNative = nativeManifest.num_frames;
  nWasm = wasmResult.series.t.length;
}

console.log(`native frames=${nNative}  wasm frames=${nWasm}  |Δ|=${maxDelta}`);

let ok = true;
if (maxDelta > TOL) {
  console.error(`FAIL: deterministic outputs differ by ${maxDelta} (> ${TOL})`);
  ok = false;
}
if (nNative !== nWasm) {
  console.error(`FAIL: frame count differs (${nNative} vs ${nWasm})`);
  ok = false;
}
if (!ok) process.exit(1);
console.log('PARITY OK: native and WASM agree.');
rmSync(outDir, { recursive: true, force: true });
