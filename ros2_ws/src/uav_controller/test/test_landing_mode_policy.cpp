#include "landing_mode_policy.hpp"

#include <iostream>

namespace {

int expect_action(
  const char * name,
  uav_controller::LandingModeLossAction actual,
  uav_controller::LandingModeLossAction expected)
{
  if (actual == expected) {
    return 0;
  }
  std::cerr << name << " chose the wrong landing mode-loss action\n";
  return 1;
}

}  // namespace

int main()
{
  using uav_controller::LandingModeLossAction;
  using uav_controller::landing_mode_loss_action;

  int failures = 0;
  failures += expect_action(
    "fresh ground contact while landing",
    landing_mode_loss_action(true, true, true, true, false, false),
    LandingModeLossAction::RetryLand);
  failures += expect_action(
    "fresh maybe-landed while landing",
    landing_mode_loss_action(true, true, true, false, true, false),
    LandingModeLossAction::RetryLand);
  failures += expect_action(
    "fresh landed state while landing",
    landing_mode_loss_action(true, true, true, false, false, true),
    LandingModeLossAction::RetryLand);
  failures += expect_action(
    "airborne manual takeover",
    landing_mode_loss_action(true, true, true, false, false, false),
    LandingModeLossAction::ReleaseControl);
  failures += expect_action(
    "stale land detector",
    landing_mode_loss_action(true, true, false, true, false, false),
    LandingModeLossAction::ReleaseControl);
  failures += expect_action(
    "non-landing phase",
    landing_mode_loss_action(false, true, true, true, false, false),
    LandingModeLossAction::ReleaseControl);
  failures += expect_action(
    "disarmed vehicle",
    landing_mode_loss_action(true, false, true, true, false, false),
    LandingModeLossAction::ReleaseControl);
  return failures == 0 ? 0 : 1;
}
