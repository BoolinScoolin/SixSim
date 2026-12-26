#pragma once

#include "sixsim/gnc/constants.hpp"
#include "sixsim/math/comparison.hpp"
#include "sixsim/math/quaternion.hpp"
#include "sixsim/sim/simulation_event.hpp"

#include <cmath>
#include <optional>
#include <stdexcept>

namespace sixsim::sim {

struct SustainerIgnitionEventConfig {
  double ignition_delay_s{};  // Delay measured from booster burnout.
  // Sustainer ignition tilt-lockout value. Angle between body +x and local vertical.
  std::optional<double> max_tilt_rad{};
};

class SustainerIgnitionEvent final : public SimulationEvent {
 public:
  explicit SustainerIgnitionEvent(const SustainerIgnitionEventConfig& config)
      : config_(config) {}

  bool allows_multiple_instances() const override { return false; }

  void verify_config(const EventContext& context) const override {
    if (!context.is_two_stage) {
      throw std::invalid_argument("SustainerIgnitionEvent requires a two-stage vehicle");
    }
    if (!std::isfinite(config_.ignition_delay_s) || config_.ignition_delay_s < 0.0) {
      throw std::invalid_argument(
          "SustainerIgnitionEvent.config.ignition_delay_s must be finite and nonnegative");
    }
    if (!config_.max_tilt_rad.has_value()) {
      throw std::invalid_argument("SustainerIgnitionEvent.config.max_tilt_rad is required");
    }
    if (!std::isfinite(*config_.max_tilt_rad) || *config_.max_tilt_rad < 0.0 ||
        *config_.max_tilt_rad > SIXSIM_PI) {
      throw std::invalid_argument(
          "SustainerIgnitionEvent.config.max_tilt_rad must be finite and between 0 and pi radians");
    }
  }

 protected:
  bool condition(const EventContext& context) const override {
    const auto burnout_time_s = context.propulsion_model.booster_burnout_time_s();

    // booster_burnout_time_s() may return a std::nullopt, so check if it contains a value.
    return burnout_time_s &&
           math::compare_geq(context.time.simtime_s,
                             *burnout_time_s + config_.ignition_delay_s);
  }
  void action(EventContext& context) override {
    const math::Vector3 body_x_ned = math::rotate(
        context.vehicle_state.q_body2ned, math::Vector3{1.0, 0.0, 0.0});
    // Local up is (0, 0, -1) in NED. Its dot product with the unit
    // body +X vector is -body_x_ned.z = cos(tilt). Cosine decreases
    // on [0, pi], so tilt <= max_tilt means cos(tilt) >= cos(max_tilt).
    // Comparing cosines avoids computing acos.
    if (math::compare_geq(-body_x_ned.z, std::cos(config_.max_tilt_rad.value()))) {
      context.propulsion_model.ignite_sustainer(context.time);
    }
  }

 private:
  SustainerIgnitionEventConfig config_{};
};

}  // namespace sixsim::sim
