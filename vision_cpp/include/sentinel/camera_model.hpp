#pragma once

#include <array>

namespace sentinel {

// Pinhole camera intrinsics calibrated via chessboard (TEK5030 W02 & W09).
// K = [[fx,  0, cx],
//      [ 0, fy, cy],
//      [ 0,  0,  1]]
struct CameraIntrinsics {
  double fx = 0.0;
  double fy = 0.0;
  double cx = 0.0;
  double cy = 0.0;
  int width = 0;
  int height = 0;

  [[nodiscard]] bool is_valid() const {
    return fx > 0.0 && fy > 0.0 && width > 0 && height > 0;
  }
};

// Brown-Conrady radial (k1, k2, k3) and tangential (p1, p2) distortion coefficients.
struct DistortionCoeffs {
  double k1 = 0.0;
  double k2 = 0.0;
  double p1 = 0.0;
  double p2 = 0.0;
  double k3 = 0.0;
};

struct Vec2 {
  double x = 0.0;
  double y = 0.0;
};

struct Vec3 {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
};

// Rigid 3D transform T_ab in SE(3) mapping a point from frame b to frame a:
//   p_a = R_ab * p_b + t_ab
// Row-major 3x3 rotation matrix R; upgradeable to Eigen::Isometry3d in Phase 2 (TEK5030 W08).
struct PoseSE3 {
  std::array<double, 9> R = {1.0, 0.0, 0.0,
                             0.0, 1.0, 0.0,
                             0.0, 0.0, 1.0};
  Vec3 t{};
};

// Calibrated angular bearing error sent to estimator / MCU controller (radians).
// Decouples PID gains from image resolution and focal length.
struct BearingError {
  double pan_rad = 0.0;   // horizontal angle from optical axis (+right)
  double tilt_rad = 0.0;  // vertical angle from optical axis (+down)
};

// Human-owned core geometry interface (TEK5030 W02/W08/W09).
// Co-authored step-by-step in Phase 2:
//   1. undistort_pixel: invert Brown-Conrady distortion model
//   2. pixel_to_bearing: compute atan2((u - cx)/fx, 1), atan2((v - cy)/fy, 1)
//   3. project_point: map 3D point in camera frame p_c -> image pixel (u, v)
class CameraModel {
 public:
  CameraModel(const CameraIntrinsics& intrinsics, const DistortionCoeffs& distortion = {})
      : intrinsics_(intrinsics), distortion_(distortion) {}

  [[nodiscard]] const CameraIntrinsics& intrinsics() const { return intrinsics_; }
  [[nodiscard]] const DistortionCoeffs& distortion() const { return distortion_; }

  // TODO (Human Core - TEK5030 W09): Implement iterative undistortion.
  [[nodiscard]] Vec2 undistort_pixel(Vec2 distorted_px) const;

  // TODO (Human Core - TEK5030 W02): Convert undistorted pixel to bearing angles (rad).
  [[nodiscard]] BearingError pixel_to_bearing(Vec2 pixel) const;

  // TODO (Human Core - TEK5030 W02/W08): Project camera-frame 3D point to pixel (returns false if z <= 0).
  [[nodiscard]] bool project_point(Vec3 point_cam, Vec2& out_pixel) const;

 private:
  CameraIntrinsics intrinsics_;
  DistortionCoeffs distortion_;
};

}  // namespace sentinel
