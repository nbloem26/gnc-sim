# Per-step cost micro-benchmark + perf-budget gate (issue #53). Native-only offline tooling,
# linked against the same pure core as the CLI; never built under Emscripten.
add_executable(gncsim-bench bench_main.cpp)
target_link_libraries(gncsim-bench PRIVATE gncsim_core)
target_compile_definitions(gncsim-bench PRIVATE GNCSIM_BENCH_BUILD_TYPE="${CMAKE_BUILD_TYPE}")

# Smoke correctness/output tests for the benchmark remain in CTest. Timing thresholds are
# intentionally informational; repeated-run trend analysis lives in scripts/run-perf-benchmarks.py.
if(GNCSIM_BUILD_TESTS AND NOT EMSCRIPTEN AND CMAKE_BUILD_TYPE STREQUAL "Release"
   AND NOT GNCSIM_COVERAGE AND NOT GNCSIM_SANITIZE)
  enable_testing()
  add_test(
    NAME perf_budget_homing_3dof
    COMMAND gncsim-bench
      --config "${CMAKE_SOURCE_DIR}/configs/homing_3dof.json"
      --label homing_3dof --iters 3 --warmup 1 --json)
  add_test(
    NAME perf_budget_entity_lifecycle
    COMMAND gncsim-bench
      --config "${CMAKE_SOURCE_DIR}/configs/entity_lifecycle.json"
      --budget "${CMAKE_SOURCE_DIR}/configs/perf_budget.json"
      --label entity_lifecycle --iters 3 --warmup 1 --json)
  add_test(
    NAME perf_monte_carlo_smoke
    COMMAND gncsim-bench
      --config "${CMAKE_SOURCE_DIR}/configs/montecarlo.json"
      --label montecarlo --mode monte-carlo --cases 2 --workers 1
      --iters 1 --warmup 0 --json)
  add_test(
    NAME perf_budget_rejects_output_regression
    COMMAND gncsim-bench
      --config "${CMAKE_SOURCE_DIR}/configs/entity_lifecycle.json"
      --budget "${CMAKE_SOURCE_DIR}/tests/fixtures/perf_budget_output_failure.json"
      --label entity_lifecycle --iters 1 --warmup 0 --json)
  set_tests_properties(perf_budget_rejects_output_regression PROPERTIES WILL_FAIL TRUE)
  add_test(
    NAME perf_budget_opt_in_rejects_runtime_regression
    COMMAND gncsim-bench
      --config "${CMAKE_SOURCE_DIR}/configs/entity_lifecycle.json"
      --budget "${CMAKE_SOURCE_DIR}/tests/fixtures/perf_budget_runtime_failure.json"
      --label entity_lifecycle --iters 1 --warmup 0 --json --enforce-budget)
  set_tests_properties(perf_budget_opt_in_rejects_runtime_regression PROPERTIES WILL_FAIL TRUE)
endif()
