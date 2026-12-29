#include "sixsim/sim/logging.hpp"

#include "sixsim/sim/models/aerodynamics.hpp"
#include "sixsim/sim/models/atmosphere.hpp"
#include "sixsim/sim/models/gravity.hpp"
#include "sixsim/sim/models/wind.hpp"
#include "sim/models/dynamics/rigid_body.hpp"

#include <fstream>
#include <iomanip>
#include <stdexcept>
#include <string>
#include <utility>

namespace sixsim::sim {

namespace {

std::filesystem::path stream_path(const std::filesystem::path& raw_directory,
                                  const char* stream) {
  return raw_directory / (std::string(stream) + ".csv");
}

void validate_stream_name(const char* stream) {
  if (stream == nullptr || stream[0] == '\0') {
    throw std::runtime_error("log stream name must not be empty");
  }
}

void validate_field(const LogField& field) {
  if (field.name.empty()) {
    throw std::runtime_error("log field name must not be empty");
  }
}

void write_header(const std::filesystem::path& path,
                  const std::vector<std::string>& field_names) {
  std::ofstream output(path);
  if (!output) {
    throw std::runtime_error("failed to open log stream: " + path.string());
  }

  output << "time_s";
  for (const std::string& field_name : field_names) {
    output << ',' << field_name;
  }
  output << '\n';
}

void write_row(const std::filesystem::path& path,
               const SimTime& time,
               std::span<const LogField> fields) {
  std::ofstream output(path, std::ios::app);
  if (!output) {
    throw std::runtime_error("failed to open log stream: " + path.string());
  }

  output << std::setprecision(17) << time.simtime_s;
  for (const LogField& field : fields) {
    output << ',' << std::setprecision(17) << field.value;
  }
  output << '\n';
}

void validate_field_names(const char* stream,
                          const std::vector<std::string>& expected,
                          std::span<const LogField> actual) {
  if (expected.size() != actual.size()) {
    throw std::runtime_error("log stream changed field count: " +
                             std::string(stream));
  }

  for (std::size_t i = 0; i < expected.size(); ++i) {
    if (expected[i] != actual[i].name) {
      throw std::runtime_error("log stream changed field name: " +
                               std::string(stream));
    }
  }
}

}  // namespace

LogSink::LogSink(std::filesystem::path run_directory)
    : raw_directory_(std::move(run_directory) / "raw") {
  std::filesystem::create_directories(raw_directory_);
}

void LogSink::log_sample(const char* stream,
                         const SimTime& time,
                         std::span<const LogField> fields) {
  validate_stream_name(stream);
  if (fields.empty()) {
    throw std::runtime_error("log sample must contain at least one field");
  }

  for (const LogField& field : fields) {
    validate_field(field);
  }

  const std::filesystem::path path = stream_path(raw_directory_, stream);
  std::vector<std::string>& field_names = stream_fields_[std::string(stream)];
  if (field_names.empty()) {
    for (const LogField& field : fields) {
      field_names.emplace_back(field.name);
    }
    write_header(path, field_names);
  } else {
    validate_field_names(stream, field_names, fields);
  }

  write_row(path, time, fields);
}

SimulationLogger::SimulationLogger(std::filesystem::path run_directory,
                                   double logging_rate_hz)
    : log_(std::move(run_directory)),
      logging_period_s_(1.0 / logging_rate_hz) {}

void SimulationLogger::record(const char* stream, const char* name, double value) {
  validate_stream_name(stream);
  if (name == nullptr || name[0] == '\0') {
    throw std::runtime_error("log field name must not be empty");
  }

  auto& fields = pending_[stream];
  for (LogField& field : fields) {
    if (field.name == name) {
      field.value = value;
      return;
    }
  }
  fields.push_back({name, value});
}

void SimulationLogger::write(const SimTime& time) {
  const bool due = time.simtime_s >= next_log_time_s_;
  for (auto& [stream, fields] : pending_) {
    if (due && !fields.empty()) {
      log_.log_sample(stream.c_str(), time, fields);
    }
    fields.clear();
  }

  if (due) {
    do {
      next_log_time_s_ += logging_period_s_;
    } while (next_log_time_s_ <= time.simtime_s);
  }
}

// Truth recording helpers

void record_rigid_body_state(SimulationLogger& log,
                             const RigidBodyState& state) {
  log.record("truth", "position_ned_m.x", state.position_ned_m.x);
  log.record("truth", "position_ned_m.y", state.position_ned_m.y);
  log.record("truth", "position_ned_m.z", state.position_ned_m.z);
  log.record("truth", "velocity_body_mps.x", state.velocity_body_mps.x);
  log.record("truth", "velocity_body_mps.y", state.velocity_body_mps.y);
  log.record("truth", "velocity_body_mps.z", state.velocity_body_mps.z);
  log.record("truth", "q_body2ned.w", state.q_body2ned.w);
  log.record("truth", "q_body2ned.x", state.q_body2ned.x);
  log.record("truth", "q_body2ned.y", state.q_body2ned.y);
  log.record("truth", "q_body2ned.z", state.q_body2ned.z);
  log.record("truth", "omega_body_rps.x", state.omega_body_rps.x);
  log.record("truth", "omega_body_rps.y", state.omega_body_rps.y);
  log.record("truth", "omega_body_rps.z", state.omega_body_rps.z);
}

void record_rigid_body_derivative(SimulationLogger& log,
                                  const RigidBodyDerivative& derivative) {
  log.record("truth", "position_ned_derivative_mps.x",
             derivative.position_ned_derivative_mps.x);
  log.record("truth", "position_ned_derivative_mps.y",
             derivative.position_ned_derivative_mps.y);
  log.record("truth", "position_ned_derivative_mps.z",
             derivative.position_ned_derivative_mps.z);
  log.record("truth", "velocity_body_derivative_mps2.x",
             derivative.velocity_body_derivative_mps2.x);
  log.record("truth", "velocity_body_derivative_mps2.y",
             derivative.velocity_body_derivative_mps2.y);
  log.record("truth", "velocity_body_derivative_mps2.z",
             derivative.velocity_body_derivative_mps2.z);
  log.record("truth", "q_body2ned_derivative.w",
             derivative.q_body2ned_derivative.w);
  log.record("truth", "q_body2ned_derivative.x",
             derivative.q_body2ned_derivative.x);
  log.record("truth", "q_body2ned_derivative.y",
             derivative.q_body2ned_derivative.y);
  log.record("truth", "q_body2ned_derivative.z",
             derivative.q_body2ned_derivative.z);
  log.record("truth", "omega_body_derivative_rps2.x",
             derivative.omega_body_derivative_rps2.x);
  log.record("truth", "omega_body_derivative_rps2.y",
             derivative.omega_body_derivative_rps2.y);
  log.record("truth", "omega_body_derivative_rps2.z",
             derivative.omega_body_derivative_rps2.z);
}

void record_aerodynamic_state(SimulationLogger& log,
                              const AerodynamicState& state) {
  const auto& velocity = state.air_relative_velocity_body_mps;
  log.record("truth", "air_relative_velocity_body_mps.x", velocity.x);
  log.record("truth", "air_relative_velocity_body_mps.y", velocity.y);
  log.record("truth", "air_relative_velocity_body_mps.z", velocity.z);
  log.record("truth", "airspeed_mps", state.airspeed_mps);
  log.record("truth", "angle_of_attack_rad", state.angle_of_attack_rad);
  log.record("truth", "sideslip_rad", state.sideslip_rad);
  log.record("truth", "dynamic_pressure_pa", state.dynamic_pressure_pa);
  log.record("truth", "mach", state.mach);
}

void record_atmosphere_state(SimulationLogger& log,
                             const AtmosphereState& state) {
  log.record("truth", "density_kg_per_m3", state.density_kg_per_m3);
  log.record("truth", "pressure_pa", state.pressure_pa);
  log.record("truth", "temperature_k", state.temperature_k);
  log.record("truth", "speed_of_sound_m_per_s", state.speed_of_sound_m_per_s);
}

void record_wind_state(SimulationLogger& log, const WindState& state) {
  log.record("truth", "wind_ned_mps.x", state.wind_ned_mps.x);
  log.record("truth", "wind_ned_mps.y", state.wind_ned_mps.y);
  log.record("truth", "wind_ned_mps.z", state.wind_ned_mps.z);
}

void record_gravity_state(SimulationLogger& log, const GravityState& state) {
  const auto& gravity = state.acceleration_ned_mps2;
  log.record("truth", "gravity_ned_mps2.x", gravity.x);
  log.record("truth", "gravity_ned_mps2.y", gravity.y);
  log.record("truth", "gravity_ned_mps2.z", gravity.z);
}

void record_mass_properties(SimulationLogger& log,
                            const MassProperties& properties) {
  log.record("truth", "unloaded_mass_kg", properties.unloaded_mass_kg);
  log.record("truth", "mass_kg", properties.mass_kg);
  log.record("truth", "inertia_body_kgm2.x", properties.inertia_body_kgm2.x);
  log.record("truth", "inertia_body_kgm2.y", properties.inertia_body_kgm2.y);
  log.record("truth", "inertia_body_kgm2.z", properties.inertia_body_kgm2.z);
}

void record_force_moment(SimulationLogger& log,
                         const ForceMoment& value,
                         const std::string& prefix) {
  const auto record = [&](const char* name, double component) {
    if (prefix.empty()) {
      log.record("truth", name, component);
    } else {
      log.record("truth", (prefix + "." + name).c_str(), component);
    }
  };
  record("force_body_n.x", value.force_body_n.x);
  record("force_body_n.y", value.force_body_n.y);
  record("force_body_n.z", value.force_body_n.z);
  record("moment_body_nm.x", value.moment_body_nm.x);
  record("moment_body_nm.y", value.moment_body_nm.y);
  record("moment_body_nm.z", value.moment_body_nm.z);
}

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
                  const ForceMoment& gravity_force_moment) {
  record_rigid_body_state(log, state);
  record_aerodynamic_state(log, aerodynamic_state);
  record_atmosphere_state(log, atmosphere);
  record_wind_state(log, wind);
  record_gravity_state(log, gravity);
  record_mass_properties(log, mass);
  record_force_moment(log, total);
  record_force_moment(log, propulsion_force_moment, "propulsion");
  record_force_moment(log, aerodynamics_force_moment, "aerodynamics");
  record_force_moment(log, gravity_force_moment, "gravity");
}

}  // namespace sixsim::sim
