#pragma once

#include "sixsim/math/vector3.hpp"
#include "sixsim/sim/models/propulsion.hpp"

namespace sixsim::sim {

struct HardcodedTwoStagePropulsionConfig {
  math::Vector3 booster_thrust_direction_body{};
  math::Vector3 upper_stage_thrust_direction_body{};
};

class HardcodedTwoStagePropulsion final : public PropulsionModel {
 public:
  explicit HardcodedTwoStagePropulsion(
      const HardcodedTwoStagePropulsionConfig& config);

  void verify_config(const VehicleContext& vehicle) const override;

  std::optional<double> booster_burnout_time_s() const override;

  void ignite_sustainer(const SimTime& time) override;

  ForceMoment evaluate(const SimTime& time,
                       const RigidBodyState& state,
                       VehicleContext& vehicle,
                       const SimulationEvents& events) const override;

 private:
  void validate_params() const;

  HardcodedTwoStagePropulsionConfig config_{};
  bool sustainer_ignited_{};
  double sustainer_ignition_time_s_{};
};

}  // namespace sixsim::sim
