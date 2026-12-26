#pragma once

#include "sixsim/sim/sim_general.hpp"

#include "sim/models/dynamics/rigid_body.hpp"

#include <optional>

namespace sixsim::sim {

struct SimulationEvents;

class PropulsionModel {
 public:
  virtual ~PropulsionModel() = default;

  virtual void verify_config(const VehicleContext&) const {}

  // Absolute simulation time, if a booster burn is defined.
  virtual std::optional<double> booster_burnout_time_s() const = 0;

  virtual void ignite_sustainer(const SimTime&) {}

  virtual ForceMoment evaluate(const SimTime& time,
                               const RigidBodyState& state,
                               VehicleContext& vehicle,
                               const SimulationEvents& events) const = 0;
};

}  // namespace sixsim::sim
