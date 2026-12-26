#include "sim/models/propulsion/zero_propulsion.hpp"

namespace sixsim::sim {

std::optional<double> ZeroPropulsion::booster_burnout_time_s() const {
  return std::nullopt;
}

ForceMoment ZeroPropulsion::evaluate(const SimTime& time,
                                     const RigidBodyState& state,
                                     VehicleContext& vehicle,
                                     const SimulationEvents& events) const {
  (void)events;
  (void)time;
  (void)state;
  (void)vehicle;
  return {};
}

}  // namespace sixsim::sim
