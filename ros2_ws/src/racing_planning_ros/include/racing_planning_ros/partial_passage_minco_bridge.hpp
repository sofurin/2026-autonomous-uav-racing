#pragma once
#include "racing_planning_ros/partial_passage_minco.hpp"
#include "racing_planning_ros/gate_observation_adapter.hpp"
#include <rclcpp/rclcpp.hpp>

namespace racing_planning_ros {
// Optional component owned by RollingMincoShadowNode. Own parser state prevents
// the two streams for one image from consuming each other's source identity.
class PartialPassageMincoBridge {
public:
  PartialPassageMincoBridge(rclcpp::Node & node, OpenVinsEventStateParserConfig config,
      racing_planning::RollingMincoShadowPolicy policy);
  ~PartialPassageMincoBridge();
  void ingest(const nav_msgs::msg::Odometry & odometry);
  // Diagnostic comparison only; never updates either planner or its evidence.
  void inspect_full(const GateObservationBatchConversionResult & conversion,
      const SealedOpenVinsEventState & state);
private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}
