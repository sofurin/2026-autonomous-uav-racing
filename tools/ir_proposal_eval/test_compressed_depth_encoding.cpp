#include <gtest/gtest.h>
#include "compressed_depth_encoding.hpp"

TEST(CompressedDepthEncoding, AcceptsExplicitPngAndObservedHumbleFormat) {
  EXPECT_TRUE(ir_roi_adapter::is_supported_compressed_depth_format("16UC1; compressedDepth png"));
  EXPECT_TRUE(ir_roi_adapter::is_supported_compressed_depth_format("16UC1; compressedDepth"));
}
TEST(CompressedDepthEncoding, RejectsOtherTypesAndCodecs) {
  for (const auto* format : {"32FC1; compressedDepth", "16UC1; compressedDepth rvl",
       "16UC1; compressedDepth png junk", "16UC1", "", "mono8; jpeg compressed mono8"}) {
    EXPECT_FALSE(ir_roi_adapter::is_supported_compressed_depth_format(format)) << format;
  }
}
