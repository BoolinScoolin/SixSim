#pragma once

#include "scenario_config.hpp"
#include "sixsim/sim/scenario.hpp"
#include "sixsim/sim/sim_general.hpp"
#include "sixsim/sim/simulation_event.hpp"

#include <filesystem>
#include <vector>

namespace sixsim::sim {

class SimulationLogger;

class Simulation {
 public:
  explicit Simulation(std::filesystem::path output_directory = {});

 void run();

 private:
  ForceMoment evaluate_vehicle_force_moment(
      ConfiguredVehicle& vehicle,
      const RigidBodyState& state,
      const SimTime& time,
      SimulationLogger* log = nullptr);
  void update_vehicle_state(ConfiguredVehicle& vehicle);

  std::filesystem::path output_directory_;
  Scenario scenario_;
  std::vector<ConfiguredVehicle> vehicles_;
  SimTime time_{};
  SimulationEvents events_;
  SimulationEventFlag stop_simulation_{};
};

}  // namespace sixsim::sim
