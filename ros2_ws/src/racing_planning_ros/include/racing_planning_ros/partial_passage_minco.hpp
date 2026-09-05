#pragma once
#include "racing_planning_ros/partial_passage_continuity.hpp"
#include <racing_interfaces/msg/partial_passage_minco_shadow.hpp>
#include <racing_planning/rolling_minco_shadow_request.hpp>

namespace racing_planning_ros {
// A separate conditional request into the same global MINCO backend. This
// cannot fabricate a sealed complete-gate prefix or update the old controller.
racing_interfaces::msg::PartialPassageMincoShadow build_partial_passage_minco(
    const racing_interfaces::msg::PartialPassageAssessment & assessment,
    const PartialPassageContinuityResult & continuity,
    const SealedOpenVinsEventState & state,
    const racing_planning::RollingMincoShadowPolicy & policy);
}
