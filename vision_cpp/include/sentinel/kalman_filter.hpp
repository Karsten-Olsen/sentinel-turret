#pragma once

#include <Eigen/Dense>

namespace sentinel {

// Constant-velocity 2D target state: [x, y, vx, vy]
// Human-owned core algorithm (FYS4240 L11, EXP-002).
struct State2D {
  double x = 0.0;
  double y = 0.0;
  double vx = 0.0;
  double vy = 0.0;
};

class KalmanFilter2D {
 public:
  explicit KalmanFilter2D(double process_noise = 10.0, double measurement_noise = 0.05);

  void reset(double x, double y);
  void predict(double dt_sec);
  void update(double meas_x, double meas_y);

  [[nodiscard]] State2D state() const;
  [[nodiscard]] double position_variance() const { return P_(0, 0) + P_(1, 1); }

 private:
  Eigen::Vector4d x_ = Eigen::Vector4d::Zero();
  Eigen::Matrix4d P_ = Eigen::Matrix4d::Identity();
  double q_;  // white-noise acceleration variance
  double r_;  // 2D measurement noise variance
  bool initialized_ = false;
};

}  // namespace sentinel
