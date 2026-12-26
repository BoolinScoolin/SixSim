#pragma once

#include "sixsim/math/comparison.hpp"
#include "sixsim/sim/simulation_event.hpp"

#include <cmath>
#include <stdexcept>

namespace sixsim::sim {

struct StageSeparationEventConfig {
  double separation_delay_s{};  // Delay measured from booster burnout.
};

class StageSeparationEvent final : public SimulationEvent {
 public:
  explicit StageSeparationEvent(const StageSeparationEventConfig& config)
      : config_(config) {}

  bool allows_multiple_instances() const override { return false; }

  void verify_config(const EventContext& context) const override {
    if (!context.is_two_stage) {
      throw std::invalid_argument("StageSeparationEvent requires a two-stage vehicle");
    }
    if (!std::isfinite(config_.separation_delay_s) ||
        config_.separation_delay_s < 0.0) {
      throw std::invalid_argument(
          "StageSeparationEvent.config.separation_delay_s must be finite and nonnegative");
    }
    const double unloaded_mass_kg =
        context.sustainer_mass_properties.unloaded_mass_kg;
    if (!std::isfinite(unloaded_mass_kg) || unloaded_mass_kg < 0.0) {
      throw std::invalid_argument(
          "sustainer unloaded mass must be finite and nonnegative");
    }
    const auto& inertia = context.sustainer_mass_properties.inertia_body_kgm2;
    if (!std::isfinite(inertia.x) || !std::isfinite(inertia.y) ||
        !std::isfinite(inertia.z) || inertia.x <= 0.0 || inertia.y <= 0.0 ||
        inertia.z <= 0.0) {
      throw std::invalid_argument(
          "sustainer inertia must contain finite, strictly positive components");
    }
  }

 protected:
  bool condition(const EventContext& context) const override {
    const auto burnout_time_s = context.propulsion_model.booster_burnout_time_s();

    // booster_burnout_time_s() may return a std::nullopt, so check if it contains a value.
    return burnout_time_s &&
           math::compare_geq(context.time.simtime_s,
                             *burnout_time_s + config_.separation_delay_s);
  }
  void action(EventContext& context) override {
    context.mass_properties.unloaded_mass_kg =
        context.sustainer_mass_properties.unloaded_mass_kg;
    context.mass_properties.inertia_body_kgm2 =
        context.sustainer_mass_properties.inertia_body_kgm2;
  }

 private:
  StageSeparationEventConfig config_{};
};

}  // namespace sixsim::sim
