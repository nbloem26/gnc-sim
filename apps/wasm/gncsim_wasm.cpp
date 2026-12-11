// gnc-sim — WebAssembly entry point (Emscripten). Exposes run_sim(configJson) -> resultJson to JS.
// The Next.js app calls this client-side; same pure core as the native CLI, so results are
// bit-for-bit comparable (see the native<->WASM parity test).
#include "gncsim_wasm.hpp"

#include <emscripten/bind.h>

#include <exception>
#include <nlohmann/json.hpp>
#include <string>
#include <utility>
#include <vector>

#include "gncsim/core/Config.hpp"
#include "gncsim/core/Serialize.hpp"
#include "gncsim/scenario/Runner.hpp"

namespace {

nlohmann::json make_batch_result(int requested, int completed, int failed,
                                 nlohmann::json cases = nlohmann::json::array()) {
  return {{"requested", requested},
          {"completed", completed},
          {"failed", failed},
          {"limit", gncsim::wasm::kMaxMonteCarloCases},
          {"cases", std::move(cases)}};
}

nlohmann::json make_batch_error(int requested, int failed, const std::string& message) {
  nlohmann::json result = make_batch_result(requested, 0, failed);
  result["error"] = message;
  return result;
}

}  // namespace

// Takes a JSON config string, returns a JSON result string (columnar series + metadata).
// On error returns {"error": "..."} so the frontend can surface it.
std::string run_sim(const std::string& config_json) {
  try {
    const gncsim::SimConfig cfg = gncsim::loadConfigFromString(config_json);
    const gncsim::SimResult result = gncsim::runSimulation(cfg);
    return gncsim::toJsonString(result);
  } catch (const std::exception& e) {
    return nlohmann::json{{"error", e.what()}}.dump();
  }
}

// Runs a bounded core Monte Carlo batch and returns ordered summary outcomes.
// The binding does not disperse cases or redraw RNG streams; runMonteCarlo owns the plan.
std::string run_monte_carlo(const std::string& config_json) {
  int requested = 0;
  try {
    const gncsim::SimConfig cfg = gncsim::loadConfigFromString(config_json);
    requested = cfg.monte_carlo.num_cases;

    if (requested > gncsim::wasm::kMaxMonteCarloCases) {
      return make_batch_error(requested, requested,
                              "Monte Carlo num_cases exceeds the WASM limit of " +
                                  std::to_string(gncsim::wasm::kMaxMonteCarloCases))
          .dump();
    }

    if (requested == 0) return make_batch_result(0, 0, 0).dump();

    const std::vector<gncsim::MonteCarloCase> cases = gncsim::runMonteCarlo(cfg);
    const int completed = static_cast<int>(cases.size());
    nlohmann::json rows = nlohmann::json::array();
    for (const gncsim::MonteCarloCase& mc : cases) {
      rows.push_back({{"index", mc.index},
                      {"seed", std::to_string(mc.seed)},
                      {"miss_distance", mc.miss_distance},
                      {"intercept_time", mc.intercept_time},
                      {"intercept", mc.intercept}});
    }
    return make_batch_result(requested, completed, requested - completed, std::move(rows)).dump();
  } catch (const std::exception& e) {
    return make_batch_error(requested, requested > 0 ? requested : 0, e.what()).dump();
  }
}

EMSCRIPTEN_BINDINGS(gncsim_module) {
  emscripten::function("run_sim", &run_sim);
  emscripten::function("run_monte_carlo", &run_monte_carlo);
}
