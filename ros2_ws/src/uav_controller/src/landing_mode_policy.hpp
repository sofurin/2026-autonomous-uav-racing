#pragma once

namespace uav_controller {

enum class LandingModeLossAction
{
  ReleaseControl,
  RetryLand,
};

constexpr LandingModeLossAction landing_mode_loss_action(
  bool landing_phase,
  bool armed,
  bool land_detector_fresh,
  bool ground_contact,
  bool maybe_landed,
  bool landed)
{
  const bool contact_observed = ground_contact || maybe_landed || landed;
  return landing_phase && armed && land_detector_fresh && contact_observed ?
         LandingModeLossAction::RetryLand :
         LandingModeLossAction::ReleaseControl;
}

}  // namespace uav_controller
