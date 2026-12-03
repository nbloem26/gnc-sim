// gnc-sim — shared frame and environment adapters for heterogeneous entities.
// This module reuses EnvFidelity/Frames; it does not provide a second geodesy implementation.
#pragma once

#include <string>

#include "gncsim/core/Types.hpp"
#include "gncsim/math/Vector3.hpp"

namespace gncsim {

struct DomainEnvironment {
  bool atmosphere_enabled = false;
  Vector3 current_mps;
  Vector3 wind_mps;
};

// Convert contract-space ENU state to ECI for inertial spacecraft propagation.
// Local Earth entities (aircraft, ground_vehicle, surface_vessel) remain in ENU.
Vector3 entityPositionEnuToEci(const Vector3& position_m, const GeodeticOrigin& origin,
                               double time_s);
Vector3 entityPositionEciToEnu(const Vector3& position_eci_m, const GeodeticOrigin& origin,
                               double time_s);

// Velocity conversion includes Earth rotation and the rotating-frame transport term.
Vector3 entityVelocityEnuToEci(const Vector3& position_m, const Vector3& velocity_mps,
                               const GeodeticOrigin& origin, double time_s);
Vector3 entityVelocityEciToEnu(const Vector3& position_eci_m, const Vector3& velocity_eci_mps,
                               const GeodeticOrigin& origin, double time_s);

// Minimal environment seam selected by entity kind.
DomainEnvironment domainEnvironment(const std::string& kind);

}  // namespace gncsim
