#pragma once

#include "sixsim/math/vector3.hpp"
#include "sixsim/sim/models/propulsion.hpp"

namespace sixsim::sim {

class HardcodedThrustCurvePropulsion final : public PropulsionModel {
 public:
  explicit HardcodedThrustCurvePropulsion(
      const math::Vector3& thrust_direction_body);

  void verify_config(const VehicleContext& vehicle) const override;

  std::optional<double> booster_burnout_time_s() const override;

  ForceMoment evaluate(const SimTime& time,
                       const RigidBodyState& state,
                       VehicleContext& vehicle,
                       const SimulationEvents& events) const override;

 private:
  math::Vector3 thrust_direction_body_{};
};

}  // namespace sixsim::sim
