#include <cassert>
#include <cmath>
#include <iostream>

#include "sentinel/camera_model.hpp"

namespace {

sentinel::Vec2 apply_brown_conrady(sentinel::Vec2 undist_px, const sentinel::CameraIntrinsics& K,
                                   const sentinel::DistortionCoeffs& d) {
  const double x = (undist_px.x - K.cx) / K.fx;
  const double y = (undist_px.y - K.cy) / K.fy;
  const double r2 = x * x + y * y;
  const double r4 = r2 * r2;
  const double r6 = r4 * r2;
  const double k_rad = 1.0 + d.k1 * r2 + d.k2 * r4 + d.k3 * r6;
  const double xd = x * k_rad + 2.0 * d.p1 * x * y + d.p2 * (r2 + 2.0 * x * x);
  const double yd = y * k_rad + d.p1 * (r2 + 2.0 * y * y) + 2.0 * d.p2 * x * y;
  return sentinel::Vec2{xd * K.fx + K.cx, yd * K.fy + K.cy};
}

}  // namespace

int main() {
  // Real calibrated Logitech C922 parameters (config/camera_c922.json, 0.1567 px RMS)
  const sentinel::CameraIntrinsics K{702.5824, 702.1490, 310.6547, 236.8805, 640, 480};
  const sentinel::DistortionCoeffs D{0.065156, 0.196697, -0.004220, -0.004567, -0.747656};
  const sentinel::CameraModel cam(K, D);

  // 1. Optical center maps to zero bearing
  const auto b0 = cam.pixel_to_bearing({K.cx, K.cy});
  assert(std::abs(b0.pan_rad) < 1e-6);
  assert(std::abs(b0.tilt_rad) < 1e-6);

  // 2. Forward Brown-Conrady distortion -> undistort_pixel round-trip (< 1e-4 px)
  const sentinel::Vec2 orig{510.0, 120.0};
  const sentinel::Vec2 distorted = apply_brown_conrady(orig, K, D);
  const sentinel::Vec2 recovered = cam.undistort_pixel(distorted);
  assert(std::abs(recovered.x - orig.x) < 1e-4);
  assert(std::abs(recovered.y - orig.y) < 1e-4);

  // 3. 3D projection -> bearing round-trip (zero-distortion model)
  const sentinel::CameraModel pinhole(K);
  sentinel::Vec2 px{};
  assert(pinhole.project_point({0.30, -0.15, 1.50}, px));
  const auto b = pinhole.pixel_to_bearing(px);
  assert(std::abs(b.pan_rad - std::atan2(0.30, 1.50)) < 1e-6);
  assert(std::abs(b.tilt_rad - std::atan2(-0.15, 1.50)) < 1e-6);

  // 4. Reject points behind camera (z <= 0)
  assert(!pinhole.project_point({0.0, 0.0, 0.0}, px));
  assert(!pinhole.project_point({0.0, 0.0, -1.0}, px));

  std::cout << "test_camera_model passed.\n";
  return 0;
}
