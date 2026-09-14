#pragma once
#include "racing_px4_control/first_gate_crossing.hpp"
namespace racing_px4_control {
// A bounded, stopping approach to an unconfirmed first gate. Experimental
// controller trial only: this does not authorize crossing an unknown aperture.
PlannerCrossingResult prepare_first_gate_approach(const FirstGateCrossingRequest& request);
}
