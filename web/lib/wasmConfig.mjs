const MAX_UINT64_SEED = 18446744073709551615n;

/** Serialize the exact uint64 master seed as a decimal string before crossing into WASM. */
export function configToWasmJson(config) {
  const rawSeed = config.seed;
  if (
    typeof rawSeed === 'number' &&
    (!Number.isSafeInteger(rawSeed) || rawSeed < 0)
  ) {
    throw new Error(
      'seed numbers must be non-negative safe integers; use a decimal string for uint64 seeds above 2^53',
    );
  }
  if (typeof rawSeed !== 'number' && !/^\d+$/.test(rawSeed)) {
    throw new Error('seed strings must contain an unsigned decimal uint64 integer');
  }
  const seed = BigInt(rawSeed);
  if (seed > MAX_UINT64_SEED) {
    throw new Error('seed exceeds the uint64 range');
  }
  return JSON.stringify({ ...config, seed: seed.toString(10) });
}
