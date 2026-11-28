#include "sentinel/kalman_filter.hpp"

namespace sentinel {

KalmanFilter2D::KalmanFilter2D(double process_noise, double measurement_noise)
    : q_(process_noise), r_(measurement_noise) {}

void KalmanFilter2D::reset(double x, double y) {
  state_ = State2D{x, y, 0.0, 0.0};
  initialized_ = true;
}

void KalmanFilter2D::predict(double dt_sec) {
  if (!initialized_ || dt_sec <= 0.0) return;
  // TODO (Dec 8 - Human Core): Upgrade to full Eigen 4x4 covariance P = F P F^T + Q.
  state_.x += state_.vx * dt_sec;
  state_.y += state_.vy * dt_sec;
}

void KalmanFilter2D::update(double meas_x, double meas_y) {
  if (!initialized_) {
    reset(meas_x, meas_y);
    return;
  }
  // TODO (Dec 8 - Human Core): Compute optimal Kalman gain K = P H^T (H P H^T + R)^-1.
  const double alpha = q_ / (q_ + r_);
  state_.x += alpha * (meas_x - state_.x);
  state_.y += alpha * (meas_y - state_.y);
}

}  // namespace sentinel
