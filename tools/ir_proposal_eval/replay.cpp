// Offline replay of the explicitly documented Sep 10 source-paired sample.
#include "ir_roi_adapter.hpp"
#include "supplemental_geometry.hpp"
#include <opencv2/imgcodecs.hpp>
#include <chrono>
#include <fstream>
#include <iostream>
#include <sstream>

using Clock = std::chrono::steady_clock;
namespace rp = racing_perception_cpp;

void write_obstacle(cv::FileStorage& out, const rp::Obstacle& o,
                    const std::vector<rp::Obstacle>* baseline = nullptr) {
  out << "{" << "kind" << (o.kind == rp::ObstacleKind::SquareFrame ? "square" : "circle")
      << "center" << "[" << o.center.x() << o.center.y() << o.center.z() << "]"
      << "normal" << "[" << o.normal.x() << o.normal.y() << o.normal.z() << "]"
      << "width" << o.width << "height" << o.height << "radius" << o.radius
      << "partial" << static_cast<int>(o.partial) << "quality" << o.quality
      << "has_consistent_angular_radius" << static_cast<int>(o.has_consistent_angular_radius);
  if (baseline) {
    out << "baseline_associations" << "[";
    for (double radius : {.15,.25,.35}) {
      const auto result = supplemental_geometry::classify(o,*baseline,radius);
      out << "{" << "radius_m" << radius << "status" << supplemental_geometry::to_string(result.status)
          << "baseline_indices" << "[";
      for (auto index : result.baseline_indices) out << static_cast<int>(index);
      out << "]" << "}";
    }
    out << "]";
  }
  out << "}";
}

int main(int argc, char** argv) {
  if ((argc != 4 && argc != 5) || (std::string(argv[3]) != "verified-only" &&
                    std::string(argv[3]) != "assume-equal-pixel-grid") ||
      (argc == 5 && std::string(argv[4]) != "--arbitrate-shapes")) {
    std::cerr << "usage: replay FRAME_DIR OUTPUT.json verified-only|assume-equal-pixel-grid [--arbitrate-shapes]\n";
    return 2;
  }
  try {
    cv::setNumThreads(1);
    const std::string dir = argv[1];
    std::ifstream manifest(dir + "/pairs.tsv");
    if (!manifest) throw std::runtime_error("missing pairs.tsv; run replay.py");
    const bool conditional = std::string(argv[3]) == "assume-equal-pixel-grid";
    ir_roi_adapter::AdapterConfig cfg;
    cfg.allow_geometry_shape_arbitration = argc == 5;
    // Documented offline common configuration, based on the archived full-frame
    // settings. Both shapes enabled here; this is not a replay of ROS node state.
    cfg.depth.max_depth_m = 4.5;
    cfg.depth.pixel_stride = 6;
    cfg.depth.min_cluster_points = 25;
    cfg.depth.min_frame_score = .18;
    cfg.depth.expected_opening_width_m = 1.2;
    cfg.depth.expected_opening_height_m = .7;
    cfg.depth.max_aspect_ratio_log_error = .25;
    cfg.depth.min_outer_opening_scale = 1.1;
    cv::FileStorage out(argv[2], cv::FileStorage::WRITE | cv::FileStorage::FORMAT_JSON);
    if (!out.isOpened()) throw std::runtime_error("cannot open output");
    out << "geometry_shape_arbitration" << static_cast<int>(cfg.allow_geometry_shape_arbitration)
        << "offline_only" << 1 << "registration_verified" << 0
        << "conditional_equal_pixel_grid_assumption" << static_cast<int>(conditional)
        << "timing_scope" << "single-thread WSL detector calls; excludes decoding; not NUC flight load"
        << "frames" << "[";
    std::string line;
    int processing_ordinal = 0;
    while (std::getline(manifest, line)) {
      std::istringstream row(line);
      ir_roi_adapter::AdapterInput in;
      std::string ir_name, depth_name;
      int sample_id;
      if (!(row >> sample_id >> ir_name >> depth_name >> in.ir_stamp_s >> in.depth_stamp_s))
        throw std::runtime_error("malformed pairs.tsv row");
      in.frame_id = processing_ordinal++;
      in.ir = cv::imread(dir + "/" + ir_name, cv::IMREAD_GRAYSCALE);
      in.depth = cv::imread(dir + "/" + depth_name, cv::IMREAD_UNCHANGED);
      if (in.ir.size() != cv::Size(848,480) || in.depth.size() != cv::Size(848,480) ||
          in.depth.type() != CV_16UC1) throw std::runtime_error("unexpected recorded image grid/type");
      in.intrinsics = {425.87762451171875,425.87762451171875,
                       424.7430114746094,248.15628051757812};
      in.source_frame_id = "camera_infra1_optical_frame";
      // This explicit exploratory bypass is never represented as verified evidence.
      in.registration_verified = conditional;
      auto start = Clock::now();
      const auto adapted = ir_roi_adapter::adapt_ir_gate_to_rois(in,cfg);
      const double adapter_ms = std::chrono::duration<double,std::milli>(Clock::now()-start).count();
      start = Clock::now();
      const auto depth = ir_roi_adapter::to_depth_matrix(in.depth);
      const auto baseline = rp::detect_obstacles(depth,in.intrinsics,cfg.depth);
      const double baseline_ms = std::chrono::duration<double,std::milli>(Clock::now()-start).count();
      out << "{" << "source_sample_index" << sample_id << "processing_ordinal" << static_cast<int>(in.frame_id)
          << "ir_relative_source_s" << in.ir_stamp_s << "depth_relative_source_s" << in.depth_stamp_s
          << "reject" << ir_roi_adapter::to_string(adapted.reject)
          << "proposals" << adapted.proposal_count << "attempted_rois" << static_cast<int>(adapted.rois.size())
          << "adapter_ms" << adapter_ms << "baseline_ms" << baseline_ms
          << "baseline_obstacles" << "[";
      for (const auto& o : baseline) write_obstacle(out,o);
      out << "]" << "roi_results" << "[";
      for (const auto& a : adapted.rois) {
        out << "{" << "candidate_index" << a.candidate_index
            << "roi" << "[" << a.roi.x0 << a.roi.y0 << a.roi.x1 << a.roi.y1 << "]"
            << "exploration" << static_cast<int>(a.exploration_slot) << "obstacles" << "[";
        for (const auto& o : a.obstacles) write_obstacle(out,o,&baseline);
        out << "]" << "}";
      }
      out << "]" << "}";
    }
    out << "]";
  } catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
  return 0;
}
