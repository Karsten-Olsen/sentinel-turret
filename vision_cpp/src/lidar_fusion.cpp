#include "sentinel/lidar_fusion.hpp"

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>

namespace sentinel {

namespace {

Eigen::Matrix3d to_eigen_rot(const std::array<double, 9>& r) {
  Eigen::Matrix3d R;
  R << r[0], r[1], r[2], r[3], r[4], r[5], r[6], r[7], r[8];
  return R;
}

std::array<double, 9> from_eigen_rot(const Eigen::Matrix3d& R) {
  return {R(0, 0), R(0, 1), R(0, 2), R(1, 0), R(1, 1), R(1, 2), R(2, 0), R(2, 1), R(2, 2)};
}

}  // namespace

PoseSE3 make_default_base_from_lidar(double cam_height_above_lidar_m, double cam_forward_offset_m) {
  // LiDAR frame: +X forward, +Y left, +Z up
  // Base optical frame: +X right (-Y_L), +Y down (-Z_L), +Z forward (+X_L)
  PoseSE3 pose{};
  pose.R = {0.0, -1.0, 0.0,
            0.0,  0.0, -1.0,
            1.0,  0.0, 0.0};
  // LiDAR origin expressed in camera-home base frame: below (+Y) and behind (-Z).
  pose.t = Vec3{0.0, cam_height_above_lidar_m, -cam_forward_offset_m};
  return pose;
}

PoseSE3 compose_turret_extrinsic(const PoseSE3& t_base_lidar, double pan_rad, double tilt_rad,
                                 Vec3 t_cam_pivot) {
  // Rotating camera right (+pan) rotates world points left (-pan around +Y down).
  // Pitching camera down (+tilt) rotates world points up (+tilt around +X right).
  const Eigen::Matrix3d R_pan =
      Eigen::AngleAxisd(-pan_rad, Eigen::Vector3d::UnitY()).toRotationMatrix();
  const Eigen::Matrix3d R_tilt =
      Eigen::AngleAxisd(tilt_rad, Eigen::Vector3d::UnitX()).toRotationMatrix();
  const Eigen::Matrix3d R_cb = R_tilt * R_pan;

  const Eigen::Matrix3d R_bl = to_eigen_rot(t_base_lidar.R);
  const Eigen::Vector3d t_bl(t_base_lidar.t.x, t_base_lidar.t.y, t_base_lidar.t.z);
  const Eigen::Vector3d t_cp(t_cam_pivot.x, t_cam_pivot.y, t_cam_pivot.z);

  const Eigen::Matrix3d R_cl = R_cb * R_bl;
  const Eigen::Vector3d t_cl = R_cb * t_bl + t_cp;

  PoseSE3 out{};
  out.R = from_eigen_rot(R_cl);
  out.t = Vec3{t_cl.x(), t_cl.y(), t_cl.z()};
  return out;
}

DepthEstimate LidarCameraFusion::estimate_target_depth(
    const std::vector<LidarScanPoint>& scan, const BoundingBox2D& target_bbox) const {
  const Eigen::Matrix3d R_cl = to_eigen_rot(t_cam_lidar_.R);
  const Eigen::Vector3d t_cl(t_cam_lidar_.t.x, t_cam_lidar_.t.y, t_cam_lidar_.t.z);

  std::vector<double> candidates;
  candidates.reserve(scan.size());

  for (const auto& pt : scan) {
    if (pt.quality <= 0 || pt.range_m < 0.15 || pt.range_m > 12.0) {
      continue;
    }
    const Eigen::Vector3d p_lidar(pt.range_m * std::cos(pt.angle_rad),
                                  pt.range_m * std::sin(pt.angle_rad), 0.0);
    const Eigen::Vector3d p_cam = R_cl * p_lidar + t_cl;

    Vec2 px{};
    if (!camera_.project_point(Vec3{p_cam.x(), p_cam.y(), p_cam.z()}, px)) {
      continue;
    }
    if (target_bbox.contains(px)) {
      candidates.push_back(p_cam.z());
    }
  }

  DepthEstimate est{};
  est.total_candidates = candidates.size();
  if (candidates.size() < cfg_.min_inliers) {
    return est;
  }

  // Deterministic 1D RANSAC consensus (TEK5030 W06):
  // Evaluate up to max_iterations hypotheses evenly strided across sorted depths.
  std::sort(candidates.begin(), candidates.end());
  const std::size_t n = candidates.size();
  const std::size_t iters = std::min(n, std::max<std::size_t>(1, cfg_.max_iterations));

  std::size_t best_count = 0;
  double best_mean = 0.0;

  for (std::size_t k = 0; k < iters; ++k) {
    const std::size_t idx = (k * n) / iters;
    const double hyp = candidates[idx];
    std::size_t count = 0;
    double sum = 0.0;
    for (double d : candidates) {
      if (std::abs(d - hyp) <= cfg_.inlier_threshold_m) {
        sum += d;
        ++count;
      }
    }
    if (count == 0) continue;
    const double mean = sum / static_cast<double>(count);
    // Prefer strictly larger consensus; break exact ties toward the closer foreground target.
    if (count > best_count || (count == best_count && mean < best_mean)) {
      best_count = count;
      best_mean = mean;
    }
  }

  if (best_count < cfg_.min_inliers) {
    return est;
  }

  est.valid = true;
  est.depth_m = best_mean;
  est.inlier_count = best_count;
  return est;
}

}  // namespace sentinel
