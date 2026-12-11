#pragma once

#include <cstddef>
#include <vector>

#include "sentinel/camera_model.hpp"

namespace sentinel {

// Single 2D scan sample from RPLIDAR A1 in the LiDAR sensor frame.
struct LidarScanPoint {
  double angle_rad = 0.0;
  double range_m = 0.0;
  int quality = 0;
};

// Axis-aligned 2D image bounding box in pixels.
struct BoundingBox2D {
  double u_min = 0.0;
  double v_min = 0.0;
  double u_max = 0.0;
  double v_max = 0.0;

  [[nodiscard]] bool contains(Vec2 px) const {
    return px.x >= u_min && px.x <= u_max && px.y >= v_min && px.y <= v_max;
  }
};

// Configuration for 1D RANSAC depth consensus inside a target bounding box (TEK5030 W06).
struct RansacDepthConfig {
  double inlier_threshold_m = 0.15;
  std::size_t max_iterations = 50;
  std::size_t min_inliers = 3;
};

struct DepthEstimate {
  bool valid = false;
  double depth_m = 0.0;
  std::size_t inlier_count = 0;
  std::size_t total_candidates = 0;
};

// Human-owned core sensor-fusion interface (TEK5030 W06 & W08, EXP-004).
// Co-authored step-by-step in Phase 2:
//   1. Transform LiDAR polar sample (r, phi) -> 3D point p_L -> p_C = T_cam_lidar * p_L
//   2. Project p_C into image via CameraModel::project_point
//   3. Collect depth candidates Z inside target BoundingBox2D
//   4. Reject foreground/background outliers via 1D RANSAC consensus
class LidarCameraFusion {
 public:
  LidarCameraFusion(const CameraModel& camera, const PoseSE3& t_cam_lidar,
                    const RansacDepthConfig& cfg = {})
      : camera_(camera), t_cam_lidar_(t_cam_lidar), cfg_(cfg) {}

  [[nodiscard]] const PoseSE3& extrinsic_cam_lidar() const { return t_cam_lidar_; }
  [[nodiscard]] const RansacDepthConfig& config() const { return cfg_; }

  [[nodiscard]] DepthEstimate estimate_target_depth(
      const std::vector<LidarScanPoint>& scan, const BoundingBox2D& target_bbox) const;

 private:
  CameraModel camera_;
  PoseSE3 t_cam_lidar_;
  RansacDepthConfig cfg_;
};

// Default rigid transform from RPLIDAR A1 frame (+X fwd, +Y left, +Z up) to
// optical base frame (+X right, +Y down, +Z fwd) when camera sits height_m above LiDAR.
[[nodiscard]] PoseSE3 make_default_base_from_lidar(double cam_height_above_lidar_m = 0.12,
                                                   double cam_forward_offset_m = 0.0);

// SE(3) frame chaining (TEK5030 W08): compose T_cam_lidar(pan, tilt) = T_cam_base(pan, tilt) * T_base_lidar.
// Positive pan_rad turns camera right; positive tilt_rad pitches camera down.
[[nodiscard]] PoseSE3 compose_turret_extrinsic(const PoseSE3& t_base_lidar, double pan_rad,
                                               double tilt_rad, Vec3 t_cam_pivot = {});

}  // namespace sentinel
