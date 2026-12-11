#include "sentinel/camera_model.hpp"

#include <cmath>

namespace sentinel {

Vec2 CameraModel::undistort_pixel(Vec2 distorted_px) const {
  if (!intrinsics_.is_valid()) {
    return distorted_px;
  }

  const double xd = (distorted_px.x - intrinsics_.cx) / intrinsics_.fx;
  const double yd = (distorted_px.y - intrinsics_.cy) / intrinsics_.fy;

  // Iterative fixed-point inversion of the Brown-Conrady radial + tangential distortion model
  // (TEK5030 W09, matches OpenCV cv::undistortPoints).
  double x = xd;
  double y = yd;
  constexpr int kIterations = 8;
  for (int i = 0; i < kIterations; ++i) {
    const double r2 = x * x + y * y;
    const double r4 = r2 * r2;
    const double r6 = r4 * r2;
    const double k_rad = 1.0 + distortion_.k1 * r2 + distortion_.k2 * r4 + distortion_.k3 * r6;
    const double dx =
        2.0 * distortion_.p1 * x * y + distortion_.p2 * (r2 + 2.0 * x * x);
    const double dy =
        distortion_.p1 * (r2 + 2.0 * y * y) + 2.0 * distortion_.p2 * x * y;
    x = (xd - dx) / k_rad;
    y = (yd - dy) / k_rad;
  }

  return Vec2{x * intrinsics_.fx + intrinsics_.cx, y * intrinsics_.fy + intrinsics_.cy};
}

BearingError CameraModel::pixel_to_bearing(Vec2 pixel) const {
  if (!intrinsics_.is_valid()) {
    return BearingError{};
  }
  const Vec2 undist = undistort_pixel(pixel);
  const double xn = (undist.x - intrinsics_.cx) / intrinsics_.fx;
  const double yn = (undist.y - intrinsics_.cy) / intrinsics_.fy;
  return BearingError{std::atan2(xn, 1.0), std::atan2(yn, 1.0)};
}

bool CameraModel::project_point(Vec3 point_cam, Vec2& out_pixel) const {
  if (!intrinsics_.is_valid() || point_cam.z <= 1e-9) {
    return false;
  }
  const double xn = point_cam.x / point_cam.z;
  const double yn = point_cam.y / point_cam.z;
  out_pixel = Vec2{intrinsics_.fx * xn + intrinsics_.cx, intrinsics_.fy * yn + intrinsics_.cy};
  return true;
}

}  // namespace sentinel
