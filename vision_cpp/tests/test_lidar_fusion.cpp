#include <Eigen/Dense>
#include <cassert>
#include <cmath>
#include <iostream>
#include <vector>

#include "sentinel/lidar_fusion.hpp"

namespace {

constexpr double kPi = 3.14159265358979323846;

}  // namespace

int main() {
  // Real calibrated Logitech C922 intrinsics (config/camera_c922.json)
  const sentinel::CameraIntrinsics K{702.5824, 702.1490, 310.6547, 236.8805, 640, 480};
  const sentinel::CameraModel cam(K);
  const sentinel::PoseSE3 t_bl = sentinel::make_default_base_from_lidar(/*height=*/0.12);

  // 1. Verify SO(3) orthogonality and det(R) = +1 for non-zero pan/tilt
  const sentinel::PoseSE3 t_pan =
      sentinel::compose_turret_extrinsic(t_bl, 15.0 * kPi / 180.0, 5.0 * kPi / 180.0);
  Eigen::Matrix3d R;
  R << t_pan.R[0], t_pan.R[1], t_pan.R[2], t_pan.R[3], t_pan.R[4], t_pan.R[5], t_pan.R[6],
      t_pan.R[7], t_pan.R[8];
  assert((R.transpose() * R - Eigen::Matrix3d::Identity()).norm() < 1e-9);
  assert(std::abs(R.determinant() - 1.0) < 1e-9);

  // 2. 1D RANSAC rejects 33% background wall outliers (3.90 m) vs. 6 person hits (1.80 m)
  const sentinel::LidarCameraFusion fusion(cam, t_bl);
  std::vector<sentinel::LidarScanPoint> scan;
  // 6 target hits centered near angle 0 deg at 1.80 m
  for (int i = -2; i <= 3; ++i) {
    scan.push_back({i * 0.015, 1.80 + 0.005 * i, 45});
  }
  // 3 background wall leaks inside the same bbox at 3.90 m
  scan.push_back({-0.06, 3.90, 40});
  scan.push_back({0.06, 3.92, 40});
  scan.push_back({0.07, 3.88, 40});
  // 1 invalid low-quality point
  scan.push_back({0.0, 0.40, 0});

  const sentinel::BoundingBox2D bbox{220.0, 200.0, 400.0, 360.0};
  const auto est = fusion.estimate_target_depth(scan, bbox);
  assert(est.valid);
  assert(est.inlier_count == 6);
  assert(est.total_candidates == 9);
  assert(std::abs(est.depth_m - 1.80) < 0.02);

  // 3. Panning +15 deg right centers a point located at -15 deg in LiDAR (+X fwd, +Y left)
  const sentinel::PoseSE3 t_right15 =
      sentinel::compose_turret_extrinsic(t_bl, 15.0 * kPi / 180.0, 0.0);
  const sentinel::LidarCameraFusion fusion_pan(cam, t_right15);
  std::vector<sentinel::LidarScanPoint> scan_right;
  for (int i = -1; i <= 1; ++i) {
    scan_right.push_back({(-15.0 + 0.5 * i) * kPi / 180.0, 2.00, 45});
  }
  const sentinel::BoundingBox2D center_box{280.0, 220.0, 345.0, 320.0};
  const auto est_pan = fusion_pan.estimate_target_depth(scan_right, center_box);
  assert(est_pan.valid);
  assert(std::abs(est_pan.depth_m - 2.00) < 0.03);

  // 4. Too few inliers returns valid = false
  const auto est_empty = fusion.estimate_target_depth({{0.0, 1.80, 45}}, bbox);
  assert(!est_empty.valid);

  std::cout << "test_lidar_fusion passed (depth=" << est.depth_m << "m, inliers=" << est.inlier_count
            << "/" << est.total_candidates << ").\n";
  return 0;
}
