#pragma once

#include <array>
#include <string>

#include "gncsim/model/EntityLifecycle.hpp"

namespace gncsim {

struct QuadrotorArchetype {
  std::string name;
  double mass_kg = 0.0;
  double arm_m = 0.0;
  double inertia_xx_kgm2 = 0.0;
  double inertia_yy_kgm2 = 0.0;
  double inertia_zz_kgm2 = 0.0;
  double rotor_yaw_moment_coefficient_m = 0.0;
  double max_thrust_n = 0.0;
  double max_total_thrust_n = 0.0;
  double max_tilt_rad = 0.0;
  double max_yaw_radps = 0.0;
  double max_accel_mps2 = 0.0;
};

struct QuadrotorControllerCommand {
  std::array<double, 4> rotor_thrust_n = {};
  Vector3 realized_moment_nm;
  double target_roll_rad = 0.0;
  double target_pitch_rad = 0.0;
  double target_yaw_rate_radps = 0.0;
  double commanded_total_thrust_n = 0.0;
};

const QuadrotorArchetype& quadrotorArchetype(const std::string& name);
std::array<double, 4> quadrotorMixThrust(const QuadrotorArchetype& archetype, double total_thrust_n,
                                         const Vector3& moment_nm);
Vector3 quadrotorRotorMoment(const QuadrotorArchetype& archetype,
                             const std::array<double, 4>& rotor_thrust_n);

class QuadrotorController {
 public:
  static QuadrotorControllerCommand command(const QuadrotorArchetype& archetype,
                                            const EntityRuntimeState& state);
};

class QuadrotorEntityModel final : public IEntityModel {
 public:
  explicit QuadrotorEntityModel(const std::string& archetype);
  explicit QuadrotorEntityModel(const QuadrotorArchetype& archetype);

  EntityModelMetadata metadata() const override;
  EntityRuntimeState initialize(const EntityConfig& entity) const override;
  EntityRuntimeState update(const EntityRuntimeState& state, double dt_s) const override;
  EntityTelemetry telemetry(const EntityRuntimeState& state) const override;
  EntityModelTerminalState terminal(const EntityRuntimeState& state,
                                    double end_time_s) const override;

 private:
  QuadrotorArchetype archetype_;
};

}  // namespace gncsim
