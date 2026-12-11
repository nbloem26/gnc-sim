#pragma once

namespace gncsim {
namespace wasm {

// Keep browser work bounded: the synchronous binding must return within an interactive campaign
// budget, and the batch payload must remain small enough for the web UI and WASM heap.
inline constexpr int kMaxMonteCarloCases = 200;

inline constexpr bool isValidMonteCarloCaseCount(int num_cases) {
  return num_cases >= 0 && num_cases <= kMaxMonteCarloCases;
}

}  // namespace wasm
}  // namespace gncsim
