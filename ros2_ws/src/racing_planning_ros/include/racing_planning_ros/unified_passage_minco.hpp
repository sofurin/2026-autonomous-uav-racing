#pragma once
#include "racing_planning_ros/unified_passage_observation.hpp"
#include <racing_interfaces/msg/unified_passage_shadow.hpp>
#include <racing_planning/rolling_minco_shadow_request.hpp>
namespace racing_planning_ros {
racing_interfaces::msg::UnifiedPassageShadow build_unified_passage_minco(
    const racing_interfaces::msg::PartialPassageAssessment & assessment,
    const PassageStoreResult & records,const SealedOpenVinsEventState & state,
    const racing_planning::RollingMincoShadowPolicy & policy);
} // namespace racing_planning_ros
