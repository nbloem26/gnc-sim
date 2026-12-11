#!/usr/bin/env bash
# Run the repository CI pipeline locally, in the same major stages as .github/workflows/ci.yml.
set -euo pipefail

ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
cd "$ROOT"

if [[ -n "${PYTHON:-}" ]]; then
  :
elif [[ -x "$ROOT/.venv/bin/python" ]]; then
  PYTHON="$ROOT/.venv/bin/python"
else
  PYTHON="python3"
fi

if [[ "$PYTHON" == "python3" ]]; then
  if [[ ! -x "$ROOT/.venv/bin/python" ]]; then
    printf '\n==> Set up local Python environment\n'
    python3 -m venv "$ROOT/.venv"
  fi
  PYTHON="$ROOT/.venv/bin/python"
fi

export PYTHON
"$PYTHON" -m pip install -q -r postproc/requirements.txt pybind11 pytest

run_step() {
  printf '\n==> %s\n' "$1"
}

run_step "Lint: Python"
ruff check .
ruff format --check .
mypy

run_step "Lint: C++ formatting"
mapfile -t cpp_files < <(find core apps bindings \
  \( -name '*.cpp' -o -name '*.hpp' -o -name '*.h' \) -not -path '*/build*/*')
clang-format --dry-run --Werror "${cpp_files[@]}"

run_step "Lint: web"
cd web
npm ci
npm run lint
npx tsc --noEmit
cd "$ROOT"

run_step "Native build and C++ tests"
./scripts/build-native.sh

run_step "Python rigor"
"$PYTHON" sensors/generate_imu_data.py
"$PYTHON" sensors/fit_noise_params.py
"$PYTHON" -m pytest postproc/tests -q

run_step "Python SDK"
./scripts/build-python.sh
export PYTHONPATH="$ROOT/bindings:${PYTHONPATH:-}"
GNCSIM_CLI="$ROOT/build-native/apps/cli/gncsim" "$PYTHON" -m pytest bindings/test_sdk.py -q

run_step "WASM, parity, determinism guard, and web build"
if [[ -z "${EMSDK:-}" ]]; then
  EMSDK_HOME="${EMSDK_HOME:-$HOME/emsdk}"
  if [[ -f "$EMSDK_HOME/emsdk_env.sh" ]]; then
    # shellcheck disable=SC1091
    source "$EMSDK_HOME/emsdk_env.sh"
  fi
fi
if ! command -v emcc >/dev/null 2>&1; then
  echo "Emscripten/emcc is required; set EMSDK or install emsdk at ~/emsdk." >&2
  exit 1
fi
./scripts/build-wasm.sh
node scripts/parity-check.mjs configs/homing_3dof.json
node scripts/wasm-monte-carlo-check.mjs
node scripts/determinism-guard.mjs
cd web
npm ci
npm run build
cd "$ROOT"

run_step "Perf budget"
cmake -S . -B build-perf -DCMAKE_BUILD_TYPE=Release
cmake --build build-perf -j"$(nproc)" --target gncsim-bench
for label in homing_3dof homing_6dof_hifi ballistic_round entity_lifecycle; do
  ./build-perf/apps/bench/gncsim-bench \
    --config "configs/${label}.json" \
    --budget configs/perf_budget.json \
    --label "${label}" \
    --iters 300 --warmup 30
done

run_step "Sanitizers"
cmake -S . -B build-asan -DCMAKE_BUILD_TYPE=Debug \
  -DGNCSIM_SANITIZE=address,undefined
cmake --build build-asan -j"$(nproc)"
ASAN_OPTIONS=detect_leaks=1:abort_on_error=1 \
UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1 \
ctest --test-dir build-asan --output-on-failure

printf '\n==> Local CI pipeline passed.\n'
