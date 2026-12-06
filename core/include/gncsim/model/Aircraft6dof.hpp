#pragma once

#include <string>

#include "gncsim/model/EntityLifecycle.hpp"

namespace gncsim {

struct Aircraft6dofParameters {
  std::string name;
  double min_speed_mps = 25.0;
  double max_speed_mps = 180.0;
  double mass_kg = 1200.0;
  double ixx_kgm2 = 900.0;
  double iyy_kgm2 = 1500.0;
  double izz_kgm2 = 2200.0;
  double ixy_kgm2 = 0.0;
  double ixz_kgm2 = 0.0;
  double iyz_kgm2 = 0.0;
  double ref_area_m2 = 16.0;
  double ref_length_m = 2.5;
  double cd0 = 0.025;
  double cl_alpha_1rad = 5.2;
  double cm_alpha_1rad = -1.0;
  double cm_q_1rad = -12.0;
  double cl_p_1rad = -0.8;
  double thrust_n = 8000.0;
  double actuator_time_constant_s = 0.1;
  double actuator_deflection_limit_rad = 0.35;
  double actuator_rate_limit_radps = 2.0;
  double control_effectiveness_nm_per_rad = 12000.0;
};

const Aircraft6dofParameters& aircraft6dofArchetype(const std::string& name);

struct AircraftTrimState {
  double angle_of_attack_rad = 0.0;
  double elevator_deflection_rad = 0.0;
  double thrust_n = 0.0;
};

class Aircraft6dofEntityModel final : public IEntityModel {
 public:
  explicit Aircraft6dofEntityModel(std::string archetype);
  Aircraft6dofEntityModel(std::string archetype, Aircraft6dofParameters overrides);

  EntityModelMetadata metadata() const override;
  EntityRuntimeState initialize(const EntityConfig& entity) const override;
  EntityRuntimeState update(const EntityRuntimeState& state, double dt_s) const override;
  EntityTelemetry telemetry(const EntityRuntimeState& state) const override;
  EntityModelTerminalState terminal(const EntityRuntimeState& state,
                                    double end_time_s) const override;

  AircraftTrimState levelTrim(double speed_mps, double altitude_m) const;

 private:
  Aircraft6dofParameters parameters_;
};

}  // namespace gncsim
