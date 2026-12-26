#include "sim/models/propulsion/hardcoded_two_stage_propulsion.hpp"

#include "sim/events/StageSeparationEvent.hpp"

#include <array>
#include <cmath>
#include <stdexcept>

namespace sixsim::sim {
namespace {

struct ThrustCurveSample {
  double time_s{};
  double thrust_n{};
  double mass_kg{};
};

constexpr std::array<ThrustCurveSample, 4> booster_thrust_curve{{
    // Time (s), Thrust (N), Total mass (kg)
    {0.0, 0.0, 19.885},
    {0.02, 4090.1, 19.865489156627},
    {8.3, 4090.1, 3.710510843373},
    {8.32, 0.0, 3.691},
}};

constexpr std::array<ThrustCurveSample, 4> sustainer_thrust_curve{{
    // Time (s), Thrust (N), Total mass (kg)
    {0.0, 0.0, 7.273},
    {0.02, 980.9, 7.266275903614},
    {8.3, 980.9, 1.698724096386},
    {8.32, 0.0, 1.692},
}};

double interpolate_thrust(const std::array<ThrustCurveSample, 4>& curve,
                          double time_s) {
  if (time_s < curve.front().time_s || time_s > curve.back().time_s) {
    return 0.0;
  }

  for (std::size_t i = 1; i < curve.size(); ++i) {
    const ThrustCurveSample& previous = curve[i - 1];
    const ThrustCurveSample& next = curve[i];
    if (time_s <= next.time_s) {
      const double segment_duration_s = next.time_s - previous.time_s;
      const double fraction = (time_s - previous.time_s) / segment_duration_s;
      return previous.thrust_n +
             fraction * (next.thrust_n - previous.thrust_n);
    }
  }

  return 0.0;
}

double interpolate_mass(const std::array<ThrustCurveSample, 4>& curve,
                        double time_s) {
  if (time_s < curve.front().time_s) {
    return curve.front().mass_kg;
  }
  if (time_s > curve.back().time_s) {
    return curve.back().mass_kg;
  }

  for (std::size_t i = 1; i < curve.size(); ++i) {
    const ThrustCurveSample& previous = curve[i - 1];
    const ThrustCurveSample& next = curve[i];
    if (time_s <= next.time_s) {
      const double segment_duration_s = next.time_s - previous.time_s;
      const double fraction = (time_s - previous.time_s) / segment_duration_s;
      return previous.mass_kg + fraction * (next.mass_kg - previous.mass_kg);
    }
  }

  return curve.back().mass_kg;
}

}  // namespace

HardcodedTwoStagePropulsion::HardcodedTwoStagePropulsion(
    const HardcodedTwoStagePropulsionConfig& config)
    : config_(config) {
  validate_params();

  config_.booster_thrust_direction_body /=
      math::norm(config_.booster_thrust_direction_body);
  config_.upper_stage_thrust_direction_body /=
      math::norm(config_.upper_stage_thrust_direction_body);
}

void HardcodedTwoStagePropulsion::verify_config(
    const VehicleContext& vehicle) const {
  if (!vehicle.is_two_stage) {
    throw std::invalid_argument(
        "HardcodedTwoStagePropulsion requires a two-stage vehicle");
  }
}

std::optional<double> HardcodedTwoStagePropulsion::booster_burnout_time_s() const {
  return booster_thrust_curve.back().time_s;
}

void HardcodedTwoStagePropulsion::ignite_sustainer(const SimTime& time) {
  if (sustainer_ignited_) {
    return;
  }
  sustainer_ignited_ = true;
  sustainer_ignition_time_s_ = time.simtime_s;
}

ForceMoment HardcodedTwoStagePropulsion::evaluate(
    const SimTime& time,
    const RigidBodyState& state,
    VehicleContext& vehicle,
    const SimulationEvents& events) const {
  (void)state;

  const auto* separation_event = events.find<StageSeparationEvent>();
  const bool separated = separation_event && separation_event->flag().triggered;
  const double sustainer_burn_time_s =
      time.simtime_s - sustainer_ignition_time_s_;
  const double booster_mass_kg = separated
      ? 0.0
      : interpolate_mass(booster_thrust_curve, time.simtime_s);
  const double sustainer_mass_kg = sustainer_ignited_
      ? interpolate_mass(sustainer_thrust_curve, sustainer_burn_time_s)
      : sustainer_thrust_curve.front().mass_kg;

  vehicle.mass_properties.mass_kg = vehicle.mass_properties.unloaded_mass_kg +
                                   booster_mass_kg + sustainer_mass_kg;

  ForceMoment force_moment{};
  if (!separated) {
    force_moment.force_body_n += config_.booster_thrust_direction_body *
        interpolate_thrust(booster_thrust_curve, time.simtime_s);
  }
  if (sustainer_ignited_) {
    force_moment.force_body_n += config_.upper_stage_thrust_direction_body *
        interpolate_thrust(sustainer_thrust_curve, sustainer_burn_time_s);
  }
  return force_moment;
}

void HardcodedTwoStagePropulsion::validate_params() const {
  const double booster_direction_norm =
      math::norm(config_.booster_thrust_direction_body);
  if (!std::isfinite(booster_direction_norm) || booster_direction_norm == 0.0) {
    throw std::invalid_argument(
        "booster thrust direction must have a finite, nonzero norm");
  }

  const double upper_stage_direction_norm =
      math::norm(config_.upper_stage_thrust_direction_body);
  if (!std::isfinite(upper_stage_direction_norm) ||
      upper_stage_direction_norm == 0.0) {
    throw std::invalid_argument(
        "upper-stage thrust direction must have a finite, nonzero norm");
  }
}

}  // namespace sixsim::sim
