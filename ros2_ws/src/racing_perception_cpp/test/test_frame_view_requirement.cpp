#include "racing_perception_cpp/frame_view_requirement.hpp"
#include <gtest/gtest.h>

namespace racing_perception_cpp {
namespace {
FrameViewAssessment view(unsigned supported, unsigned contact=0) {
  BoundaryTrackBatch batch;BoundaryTrackCandidate c;
  c.optical.supported_side_mask=supported;c.optical.image_contact_mask=contact;
  batch.candidates.push_back(c);
  return assess_frame_view(batch,{BoundaryTrackStatus::Observed,1,0});
}
TEST(FrameViewRequirement, MissingLeftWithBothBeamsRequiresHorizontalCoverage) {
  const auto a=view(FrameRight|FrameTop|FrameBottom,FrameBottom);
  EXPECT_EQ(a.requirement,FrameViewRequirement::Horizontal);
  EXPECT_EQ(a.unknown,FrameLeft);EXPECT_EQ(a.image_contact,FrameBottom);
}
TEST(FrameViewRequirement, MissingRightHasTheSameAxisRequirementWithoutInferringMotion) {
  EXPECT_EQ(view(FrameLeft|FrameTop|FrameBottom).requirement,FrameViewRequirement::Horizontal);
}
TEST(FrameViewRequirement, MissingEitherBeamRequiresVerticalCoverage) {
  for(unsigned beam:{FrameTop,FrameBottom}) {
    const auto a=view(FrameLeft|FrameRight|beam);
    EXPECT_EQ(a.requirement,FrameViewRequirement::Vertical);
    EXPECT_EQ(a.unknown,(FrameTop|FrameBottom)^beam);
  }
}
TEST(FrameViewRequirement, ACornerRequestsBothAxesAndKeepsContactIndependent) {
  const auto a=view(FrameRight|FrameBottom,FrameTop);
  EXPECT_EQ(a.requirement,FrameViewRequirement::Both);
  EXPECT_EQ(a.unknown,FrameLeft|FrameTop);
  EXPECT_EQ(a.image_contact,FrameTop);
}
TEST(FrameViewRequirement, CompleteBoundaryDoesNotClaimClearance) {
  const auto a=view(15);
  EXPECT_EQ(a.requirement,FrameViewRequirement::CompleteBoundary);EXPECT_EQ(a.unknown,0u);
}
TEST(FrameViewRequirement, EveryUnconfirmedStatusClearsAllObservationFields) {
  BoundaryTrackBatch batch;batch.candidates.resize(1);batch.candidates[0].optical.supported_side_mask=15;
  for(auto s:{BoundaryTrackStatus::Rejected,BoundaryTrackStatus::Missing,BoundaryTrackStatus::Tentative,
             BoundaryTrackStatus::Unmatched,BoundaryTrackStatus::Ambiguous,BoundaryTrackStatus::Expired}) {
    const auto a=assess_frame_view(batch,{s,1,0});
    EXPECT_EQ(a.requirement,FrameViewRequirement::Unavailable);
    EXPECT_EQ(a.supported|a.unknown|a.image_contact,0u);
  }
}
TEST(FrameViewRequirement, InvalidIndexIdentityAndMasksCannotBecomeDirections) {
  BoundaryTrackBatch batch;batch.candidates.resize(1);batch.candidates[0].optical.supported_side_mask=15;
  EXPECT_EQ(assess_frame_view(batch,{BoundaryTrackStatus::Observed,1,2}).requirement,FrameViewRequirement::Unavailable);
  EXPECT_EQ(assess_frame_view(batch,{BoundaryTrackStatus::Observed,0,0}).requirement,FrameViewRequirement::Unavailable);
  EXPECT_EQ(view(255).requirement,FrameViewRequirement::Unavailable);
  EXPECT_EQ(view(FrameRight).requirement,FrameViewRequirement::Unavailable);
  EXPECT_EQ(view(15,255).requirement,FrameViewRequirement::Unavailable);
}
} // namespace
} // namespace racing_perception_cpp
