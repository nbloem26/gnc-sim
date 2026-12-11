// gnc-sim — reproducible native workload benchmark (issues #53/#160).
//
// Times the pure core without changing it. The JSON mode is consumed by
// scripts/run-perf-benchmarks.py; human-readable output remains compatible with the original #150
// per-step budget tooling.
#include <chrono>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <limits>
#include <nlohmann/json.hpp>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "gncsim/core/Config.hpp"
#include "gncsim/core/Serialize.hpp"
#include "gncsim/scenario/Runner.hpp"

#ifndef GNCSIM_BENCH_BUILD_TYPE
#define GNCSIM_BENCH_BUILD_TYPE "unknown"
#endif

namespace {
constexpr const char* kBenchmarkVersion = "2";

std::string readFile(const std::string& path) {
  std::ifstream in(path);
  if (!in) throw std::runtime_error("cannot open: " + path);
  std::ostringstream ss;
  ss << in.rdbuf();
  return ss.str();
}

std::string arg(int argc, char** argv, const std::string& key, const std::string& fallback) {
  for (int i = 1; i + 1 < argc; ++i) {
    if (key == argv[i]) return argv[i + 1];
  }
  return fallback;
}

bool hasArg(int argc, char** argv, const std::string& key) {
  for (int i = 1; i < argc; ++i) {
    if (key == argv[i]) return true;
  }
  return false;
}

struct Budget {
  double ns_per_step = 0.0;
  double headroom = 0.5;
  std::size_t max_output_bytes = 0;
};

Budget readBudget(const std::string& path, const std::string& label) {
  const nlohmann::json root = nlohmann::json::parse(readFile(path));
  const auto budgets = root.find("budgets_ns_per_step");
  if (budgets == root.end() || !budgets->contains(label)) {
    throw std::runtime_error("no committed runtime budget for label '" + label + "'");
  }
  Budget budget;
  budget.ns_per_step = budgets->at(label).get<double>();
  budget.headroom = root.value("headroom", 0.5);
  const auto workloads = root.find("replay_workloads");
  if (workloads != root.end() && workloads->contains(label)) {
    budget.max_output_bytes = workloads->at(label).value("max_output_bytes", 0);
  }
  return budget;
}

std::string compilerIdentity() {
#if defined(__clang__)
  return std::string("clang-") + __clang_version__;
#elif defined(__GNUC__)
  return "gcc-" + std::to_string(__GNUC__) + "." + std::to_string(__GNUC_MINOR__) + "." +
         std::to_string(__GNUC_PATCHLEVEL__);
#elif defined(_MSC_VER)
  return "msvc-" + std::to_string(_MSC_VER);
#else
  return "unknown";
#endif
}

}  // namespace

int main(int argc, char** argv) {
  try {
    const std::string config_path = arg(argc, argv, "--config", "configs/homing_3dof.json");
    const std::string budget_path = arg(argc, argv, "--budget", "");
    const std::string label = arg(argc, argv, "--label", config_path);
    const std::string mode = arg(argc, argv, "--mode", "single");
    const int iters = std::stoi(arg(argc, argv, "--iters", "200"));
    const int warmup = std::stoi(arg(argc, argv, "--warmup", "20"));
    const int workers = std::stoi(arg(argc, argv, "--workers", "1"));
    const int cases_override = std::stoi(arg(argc, argv, "--cases", "0"));
    const bool json_output = hasArg(argc, argv, "--json");
    const bool enforce_budget = hasArg(argc, argv, "--enforce-budget");
    if (iters <= 0 || warmup < 0 || workers <= 0 || cases_override < 0) {
      throw std::runtime_error(
          "--iters and --workers must be positive; --warmup and --cases must be non-negative");
    }
    if (mode != "single" && mode != "monte-carlo") {
      throw std::runtime_error("--mode must be 'single' or 'monte-carlo'");
    }

    gncsim::SimConfig cfg = gncsim::loadConfigFromString(readFile(config_path));
    std::size_t steps = 0;
    std::size_t cases = 1;
    std::size_t output_bytes = 0;
    if (mode == "single") {
      cfg.monte_carlo.num_cases = 0;
      const gncsim::SimResult probe = gncsim::runSimulation(cfg);
      steps = probe.schema_version == 2 ? probe.timestamps_s.size() : probe.frames.size();
      if (steps == 0) throw std::runtime_error("scenario produced no frames");
      output_bytes = gncsim::toJsonString(probe).size();
    } else {
      if (cases_override > 0) cfg.monte_carlo.num_cases = cases_override;
      if (cfg.monte_carlo.num_cases <= 0) {
        throw std::runtime_error("Monte Carlo workload requires monte_carlo.num_cases");
      }
      cases = static_cast<std::size_t>(cfg.monte_carlo.num_cases);
    }

    using clock = std::chrono::steady_clock;
    volatile double sink = 0.0;
    gncsim::MonteCarloRunOptions mc_options;
    mc_options.num_workers = workers;
    auto run_workload = [&]() -> double {
      if (mode == "single") return gncsim::runSimulation(cfg).miss_distance;
      const auto results = gncsim::runMonteCarloParallel(cfg, mc_options);
      double checksum = 0.0;
      for (const auto& result : results) checksum += result.miss_distance;
      return checksum;
    };
    for (int i = 0; i < warmup; ++i) sink += run_workload();

    std::vector<std::int64_t> sample_ns;
    sample_ns.reserve(static_cast<std::size_t>(iters));
    std::int64_t best_ns = std::numeric_limits<std::int64_t>::max();
    for (int i = 0; i < iters; ++i) {
      const auto t0 = clock::now();
      sink += run_workload();
      const auto t1 = clock::now();
      const std::int64_t ns = std::chrono::duration_cast<std::chrono::nanoseconds>(t1 - t0).count();
      sample_ns.push_back(ns);
      if (ns < best_ns) best_ns = ns;
    }
    (void)sink;

    double total_ns = 0.0;
    for (const std::int64_t value : sample_ns) total_ns += static_cast<double>(value);
    const double mean_ns = total_ns / static_cast<double>(iters);
    const std::size_t work = mode == "single" ? steps : cases;
    const std::string work_unit = mode == "single" ? "step" : "case";
    const double best_ns_per_work = static_cast<double>(best_ns) / static_cast<double>(work);
    const double mean_ns_per_work = mean_ns / static_cast<double>(work);

    if (json_output) {
      nlohmann::json output = {
          {"benchmark_version", kBenchmarkVersion},
          {"label", label},
          {"runner_class", mode == "single" ? "native-core" : "native-monte-carlo"},
          {"mode", mode},
          {"config", config_path},
          {"build_type", GNCSIM_BENCH_BUILD_TYPE},
          {"compiler", compilerIdentity()},
          {"compiler_metadata_authoritative", true},
          {"node_version", ""},
          {"v8_version", ""},
          {"warmup_iterations", warmup},
          {"measured_iterations", iters},
          {"workers", mode == "single" ? 1 : workers},
          {"cases", cases},
          {"steps_per_run", steps},
          {"work", work},
          {"work_unit", work_unit},
          {"sample_ns", sample_ns},
          {"mean_ns_per_work", mean_ns_per_work},
          {"best_ns_per_work", best_ns_per_work},
          {"output_bytes", output_bytes}};
      std::cout << output.dump() << "\n";
    } else {
      std::cout.precision(2);
      std::cout << std::fixed;
      std::cout << "scenario   : " << label << "\n";
      std::cout << "work       : " << work << " " << work_unit << "/iteration\n";
      std::cout << "iters      : " << iters << " (warmup " << warmup << ")\n";
      std::cout << "ns/" << work_unit << " : " << best_ns_per_work << " (best)   "
                << mean_ns_per_work << " (mean)\n";
      if (mode == "single") {
        std::cout << "output     : " << output_bytes << " bytes (compact JSON)\n";
      }
    }

    if (!budget_path.empty()) {
      const Budget budget = readBudget(budget_path, label);
      const double ceiling = budget.ns_per_step * (1.0 + budget.headroom);
      const bool runtime_over = mode == "single" && best_ns_per_work > ceiling;
      if (!json_output) {
        std::cout << "budget     : " << budget.ns_per_step << " ns/step  (ceiling " << ceiling
                  << " ns/step, +" << (budget.headroom * 100.0) << "% headroom)\n";
      }
      if (runtime_over) {
        std::cerr << "WARNING: timing regression candidate — " << best_ns_per_work
                  << " ns/step exceeds informational ceiling " << ceiling << " ns/step\n";
        if (enforce_budget) return 1;
      }
      if (budget.max_output_bytes > 0 && output_bytes > budget.max_output_bytes) {
        std::cerr << "FAIL: replay output regression — " << output_bytes << " bytes exceeds cap "
                  << budget.max_output_bytes << " bytes\n";
        return 1;
      }
      if (!json_output) std::cout << "PERF INFO: budget checked; trend analysis is non-gating.\n";
    }
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "bench error: " << e.what() << "\n";
    return 2;
  }
}
