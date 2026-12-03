#include "gncsim/env/EntityAdapters.hpp"

#include "gncsim/env/Frames.hpp"

namespace gncsim {

Vector3 entityPositionEnuToEci(const Vector3& position_m, const GeodeticOrigin& origin,
                               double time_s) {
  const Vector3 ecef_m = enuToEcef(position_m, origin);
  return ecefToEci(ecef_m, time_s);
}

Vector3 entityPositionEciToEnu(const Vector3& position_eci_m, const GeodeticOrigin& origin,
                               double time_s) {
  const Vector3 ecef_m = eciToEcef(position_eci_m, time_s);
  return ecefToEnu(ecef_m, origin);
}

Vector3 entityVelocityEnuToEci(const Vector3& position_m, const Vector3& velocity_mps,
                               const GeodeticOrigin& origin, double time_s) {
  const Vector3 ecef_m = enuToEcef(position_m, origin);
  const Vector3 v_ecef_mps = enuVecToEcef(velocity_mps, origin);
  return ecefVelToEci(ecef_m, v_ecef_mps, time_s);
}

Vector3 entityVelocityEciToEnu(const Vector3& position_eci_m, const Vector3& velocity_eci_mps,
                               const GeodeticOrigin& origin, double time_s) {
  const Vector3 v_ecef_mps = eciVelToEcef(position_eci_m, velocity_eci_mps, time_s);
  const Vector3 r_ecef_m = eciToEcef(position_eci_m, time_s);
  return ecefVecToEnu(v_ecef_mps, origin);
}

DomainEnvironment domainEnvironment(const std::string& kind) {
  DomainEnvironment env;
  if (kind == "aircraft") {
    env.atmosphere_enabled = true;
  } else if (kind == "surface_vessel") {
    env.current_mps = {0.0, 0.0, 0.0};
  } else if (kind == "ground_vehicle") {
    env.wind_mps = {0.0, 0.0, 0.0};
  }
  return env;
}

}  // namespace gncsim
