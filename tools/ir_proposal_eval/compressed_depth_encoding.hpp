#pragma once
#include <string>

namespace ir_roi_adapter {
// Humble compressed_depth_image_transport can omit the codec suffix.
// The caller must still verify the PNG signature and decoded 16-bit grid.
inline bool is_supported_compressed_depth_format(const std::string& format) {
  return format == "16UC1; compressedDepth png" || format == "16UC1; compressedDepth";
}
}  // namespace ir_roi_adapter
