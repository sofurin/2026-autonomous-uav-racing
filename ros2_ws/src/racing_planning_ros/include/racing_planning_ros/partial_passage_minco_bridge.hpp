#pragma once
#include "racing_planning_ros/partial_passage_minco.hpp"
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
private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}
