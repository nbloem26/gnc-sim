#include <gtest/gtest.h>

#include <vector>

#include "../../apps/wasm/gncsim_wasm.hpp"
#include "gncsim/scenario/Runner.hpp"

namespace {

gncsim::SimConfig homingConfigForTest() {
  gncsim::SimConfig cfg;
  cfg.seed = 12345;
  cfg.scenario = "homing";
  cfg.model = "3dof";
  cfg.dt = 0.1;
  cfg.t_end = 0.1;
  cfg.integrator = gncsim::Integrator::RK4;
  cfg.vehicle.launch_speed = 800.0;
  cfg.target.pos0 = {5000.0, 0.0, 2000.0};
  cfg.monte_carlo.num_cases = 0;
  return cfg;
}

}  // namespace

TEST(WasmMonteCarlo, CaseLimitIsExplicitAndBounded) {
  EXPECT_FALSE(gncsim::wasm::isValidMonteCarloCaseCount(-1));
  EXPECT_TRUE(gncsim::wasm::isValidMonteCarloCaseCount(0));
  EXPECT_TRUE(gncsim::wasm::isValidMonteCarloCaseCount(200));
  EXPECT_FALSE(gncsim::wasm::isValidMonteCarloCaseCount(201));
}

TEST(WasmMonteCarlo, ZeroCasesReturnsEmpty) {
  gncsim::SimConfig cfg = homingConfigForTest();
  cfg.monte_carlo.num_cases = 0;
  EXPECT_TRUE(gncsim::runMonteCarlo(cfg).empty());
}

TEST(WasmMonteCarlo, MaximumIsAcceptedByCore) {
  gncsim::SimConfig cfg = homingConfigForTest();
  cfg.monte_carlo.num_cases = gncsim::wasm::kMaxMonteCarloCases;
  cfg.monte_carlo.launch_speed_sigma = 1.0;
  cfg.monte_carlo.launch_elevation_sigma_deg = 0.1;
  cfg.monte_carlo.target_pos_sigma = 10.0;
  const std::vector<gncsim::MonteCarloCase> cases = gncsim::runMonteCarlo(cfg);
  ASSERT_EQ(cases.size(), 200u);
  EXPECT_EQ(cases.front().index, 0);
  EXPECT_EQ(cases.back().index, 199);
}
