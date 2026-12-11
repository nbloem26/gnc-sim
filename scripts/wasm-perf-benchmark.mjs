// Time the same Emscripten run_sim entry point used by the web app. Correctness remains owned by
// parity-check.mjs; this script only emits normalized timing samples and metadata.
import { readFileSync } from 'node:fs';

function compilerIdentity() {
  if (process.env.GNCSIM_WASM_COMPILER) {
    return { compiler: process.env.GNCSIM_WASM_COMPILER, authoritative: true };
  }
  try {
    const metadata = JSON.parse(readFileSync('web/public/wasm/gncsim-metadata.json', 'utf8'));
    if (typeof metadata.compiler === 'string' && metadata.compiler.trim() && metadata.authoritative === true) {
      return { compiler: metadata.compiler, authoritative: true };
    }
  } catch {
    // Missing metadata is preserved as non-authoritative so trend analysis cannot match fallbacks.
  }
  return { compiler: 'Emscripten (artifact metadata unavailable)', authoritative: false };
}

function argument(name, fallback) {
  const index = process.argv.indexOf(name);
  return index >= 0 && process.argv[index + 1] ? process.argv[index + 1] : fallback;
}

const configPath = argument('--config', 'configs/homing_3dof.json');
const label = argument('--label', 'homing_3dof');
const iters = Number.parseInt(argument('--iters', '30'), 10);
const warmup = Number.parseInt(argument('--warmup', '5'), 10);
if (!(iters > 0) || warmup < 0) throw new Error('--iters must be positive and --warmup non-negative');

const config = readFileSync(configPath, 'utf8');
const parsedConfig = JSON.parse(config);
if (parsedConfig.monte_carlo) parsedConfig.monte_carlo.num_cases = 0;
const configText = JSON.stringify(parsedConfig);
const wasmBinary = new Uint8Array(readFileSync('web/public/wasm/gncsim.wasm'));
const { default: createGncSim } = await import('../web/public/wasm/gncsim.js');
const mod = await createGncSim({ wasmBinary });
const execute = () => {
  const resultText = mod.run_sim(configText);
  const result = JSON.parse(resultText);
  if (result.error) throw new Error(`WASM run_sim error: ${result.error}`);
  return result;
};

for (let index = 0; index < warmup; ++index) execute();
const samplesNs = [];
let steps = 0;
for (let index = 0; index < iters; ++index) {
  const start = process.hrtime.bigint();
  const result = execute();
  const elapsed = Number(process.hrtime.bigint() - start);
  samplesNs.push(elapsed);
  steps = parsedConfig.schema_version === 2
    ? result.timestamps_s.length
    : result.series.t.length;
}
if (steps <= 0) throw new Error('WASM workload produced no simulation steps');
const totalNs = samplesNs.reduce((sum, value) => sum + value, 0);
const compilerMetadata = compilerIdentity();
const output = {
  benchmark_version: '2',
  label,
  runner_class: 'wasm-node-web-entry',
  mode: 'single',
  config: configPath,
  build_type: 'Release',
  compiler: compilerMetadata.compiler,
  compiler_metadata_authoritative: compilerMetadata.authoritative,
  node_version: process.versions.node ?? '',
  v8_version: process.versions.v8 ?? '',
  warmup_iterations: warmup,
  measured_iterations: iters,
  workers: 1,
  cases: 1,
  steps_per_run: steps,
  work: steps,
  work_unit: 'step',
  sample_ns: samplesNs,
  mean_ns_per_work: (totalNs / iters) / steps,
  best_ns_per_work: Math.min(...samplesNs) / steps,
  output_bytes: new TextEncoder().encode(mod.run_sim(configText)).length,
};
console.log(JSON.stringify(output));
