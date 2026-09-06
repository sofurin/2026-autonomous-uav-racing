#pragma once

#include "racing_planning_ros/conditional_region_overlap.hpp"
#include <std_msgs/msg/header.hpp>
#include <Eigen/Geometry>
#include <vector>

namespace racing_planning_ros {

// Common nominal geometry for full and partial observations. Completeness is
// an observation attribute, not a different target/planner type. Polygons have
// already had caller-declared body/model margins removed. These fields alone
// carry no identity, freshness or error-coverage authority.
struct WorldPassageRegion {
  std_msgs::msg::Header header;
  Eigen::Vector3d center=Eigen::Vector3d::Zero(), target=Eigen::Vector3d::Zero();
  Eigen::Quaterniond orientation=Eigen::Quaterniond::Identity();
  std::vector<Eigen::Vector3d> polygon;
  bool complete_frame=false;
};

// Nominal intersection expressed in reference plane XY. The other plane is
// mapped along reference +Z crossing lines, not snapped onto its plane. A shared
// rigid coordinate change leaves this geometry invariant; this does NOT cancel
// independent inter-frame VIO, detector, extrinsic or swept-body uncertainty.
// Caller still owns source association/age/mission/calibration and error checks.
ConditionalRegionOverlap common_nominal_passage_region(
    const WorldPassageRegion & reference, const WorldPassageRegion & other);

} // namespace racing_planning_ros
