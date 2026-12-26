#pragma once

#include "sixsim/sim/models/propulsion.hpp"

namespace sixsim::sim {

class ZeroPropulsion final : public PropulsionModel {
 public:
  std::optional<double> booster_burnout_time_s() const override;

  ForceMoment evaluate(const SimTime& time,
                       const RigidBodyState& state,
                       VehicleContext& vehicle,
                       const SimulationEvents& events) const override;
};

}  // namespace sixsim::sim
