#pragma once

#include "sixsim/sim/sim_general.hpp"

#include <filesystem>
#include <map>
#include <span>
#include <string>
#include <vector>

namespace sixsim::sim {

struct AerodynamicState;
struct AtmosphereState;
struct GravityState;
struct RigidBodyDerivative;
struct RigidBodyState;
struct WindState;

struct LogField {
  std::string name;
  double value{};
};

class LogSink {
 public:
  explicit LogSink(std::filesystem::path run_directory);

  void log_sample(const char* stream,
                  const SimTime& time,
                  std::span<const LogField> fields);

 private:
  std::filesystem::path raw_directory_;
  std::map<std::string, std::vector<std::string>> stream_fields_;
};

class SimulationLogger {
 public:
  SimulationLogger(std::filesystem::path run_directory,
                   double logging_rate_hz);

  void record(const char* stream, const char* name, double value);
  void write(const SimTime& time);

 private:
  LogSink log_;
  std::map<std::string, std::vector<LogField>> pending_;
  double logging_period_s_{};
  double next_log_time_s_{};
};

// Truth recording helpers

void record_rigid_body_state(SimulationLogger& log,
                             const RigidBodyState& state);

void record_rigid_body_derivative(SimulationLogger& log,
                                  const RigidBodyDerivative& derivative);

void record_aerodynamic_state(SimulationLogger& log,
                              const AerodynamicState& state);

void record_atmosphere_state(SimulationLogger& log,
                             const AtmosphereState& state);

void record_wind_state(SimulationLogger& log, const WindState& state);

void record_gravity_state(SimulationLogger& log, const GravityState& state);

void record_mass_properties(SimulationLogger& log,
                            const MassProperties& properties);

void record_force_moment(SimulationLogger& log,
                         const ForceMoment& value,
                         const std::string& prefix = {});

void record_truth(SimulationLogger& log,
                  const RigidBodyState& state,
                  const AerodynamicState& aerodynamic_state,
                  const AtmosphereState& atmosphere,
                  const WindState& wind,
                  const GravityState& gravity,
                  const MassProperties& mass,
                  const ForceMoment& total,
                  const ForceMoment& propulsion_force_moment,
                  const ForceMoment& aerodynamics_force_moment,
                  const ForceMoment& gravity_force_moment);

}  // namespace sixsim::sim
