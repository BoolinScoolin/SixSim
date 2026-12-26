#pragma once

#include "sixsim/sim/actuators.hpp"
#include "sixsim/sim/models/aerodynamics.hpp"
#include "sixsim/sim/models/atmosphere.hpp"
#include "sixsim/sim/models/gravity.hpp"
#include "sixsim/sim/models/propulsion.hpp"
#include "sixsim/sim/models/wind.hpp"
#include "sixsim/sim/sim_general.hpp"

#include "sim/models/dynamics/rigid_body.hpp"

#include <filesystem>
#include <memory>
#include <string>
#include <string_view>
#include <tuple>
#include <utility>
#include <vector>

namespace sixsim::sim {

struct Environment {
  double origin_altitude_msl_m{};
  std::unique_ptr<AtmosphereModel> atmosphere;
  std::unique_ptr<WindModel> wind;
  std::unique_ptr<GravityModel> gravity;
};

struct Scenario {
  SimulationConfig simulation{};
  double logging_rate_hz{};
  std::filesystem::path source_scenario_path;
  std::vector<std::filesystem::path> fcu_config_paths;
  std::filesystem::path default_run_directory;
  Environment environment;
};

template <typename Fcu>
bool update_fcu(Fcu& fcu, const SensorTruthInputs& inputs) {
  fcu.hal().update_sensors(inputs);
  return fcu.check_cycle().due;
}

template <typename Fcu>
void advance_fcu(Fcu& fcu, double dt_s) {
  const auto ticks =
      static_cast<uint64_t>(dt_s * fcu.base_tick_hz());
  fcu.hal().advance_ticks(ticks);
}

template <typename Fcus>
struct Vehicle {
  explicit Vehicle(Fcus configured_fcus)
      : fcus(std::move(configured_fcus)) {}

  std::string name{"vehicle_0"};
  bool is_two_stage{};
  bool dynamics_enabled{true};
  Fcus fcus;
  RigidBodyState state{};
  RigidBodyDerivative derivative{};
  ForceMoment force_moment{};
  Actuators actuators;
  std::unique_ptr<AerodynamicsModel> aerodynamics;
  std::unique_ptr<PropulsionModel> propulsion;

  /*
   * On two-stage vehicles, sustainer_mass_properties is used to store
   * the post separation unloaded properties of the second stage. It
   * should be left default-initialized for single-stage vehicles.
   */
  MassProperties mass_properties{};
  MassProperties sustainer_mass_properties{};


  void update_fcus(const SimTime& time, const Scenario& scenario) {
    const SensorTruthInputs inputs{time, state, derivative,
                                   scenario.environment};
    const auto update_runtime = [&](auto& runtime) {
      auto& fcu = runtime->fcu();
      if (update_fcu(fcu, inputs)) {
        runtime->run_cycle();
      }
      advance_fcu(fcu, scenario.simulation.dt_s);
    };
    std::apply(
        [&](auto&... fcu) {
          (update_runtime(fcu), ...);
        },
        fcus);
  }
};

template <typename VehicleType>
inline const VehicleType* find_vehicle(
    const std::vector<VehicleType>& vehicles,
    std::string_view name) {
  for (const VehicleType& vehicle : vehicles) {
    if (vehicle.name == name) {
      return &vehicle;
    }
  }
  return nullptr;
}

}  // namespace sixsim::sim
