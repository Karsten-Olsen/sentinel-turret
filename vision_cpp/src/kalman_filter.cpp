#include "sentinel/kalman_filter.hpp"

namespace sentinel {

KalmanFilter2D::KalmanFilter2D(double process_noise, double measurement_noise)
    : q_(process_noise), r_(measurement_noise) {}

void KalmanFilter2D::reset(double x, double y) {
  x_ << x, y, 0.0, 0.0;
  P_.setZero();
  // Trust initial position up to measurement noise r_; velocity starts uncertain.
  P_(0, 0) = r_;
  P_(1, 1) = r_;
  P_(2, 2) = 10.0 * r_ + 1.0;
  P_(3, 3) = 10.0 * r_ + 1.0;
  initialized_ = true;
}

void KalmanFilter2D::predict(double dt_sec) {
  if (!initialized_ || dt_sec <= 0.0) return;

  // Constant-velocity transition matrix F
  Eigen::Matrix4d F = Eigen::Matrix4d::Identity();
  F(0, 2) = dt_sec;
  F(1, 3) = dt_sec;

  // Discrete white-noise acceleration process covariance Q(dt)
  const double dt2 = dt_sec * dt_sec;
  const double dt3 = dt2 * dt_sec;
  const double dt4 = dt2 * dt2;
  Eigen::Matrix4d Q = Eigen::Matrix4d::Zero();
  Q(0, 0) = 0.25 * dt4 * q_;
  Q(0, 2) = 0.5 * dt3 * q_;
  Q(1, 1) = 0.25 * dt4 * q_;
  Q(1, 3) = 0.5 * dt3 * q_;
  Q(2, 0) = 0.5 * dt3 * q_;
  Q(2, 2) = dt2 * q_;
  Q(3, 1) = 0.5 * dt3 * q_;
  Q(3, 3) = dt2 * q_;

  x_ = F * x_;
  P_ = F * P_ * F.transpose() + Q;
}

void KalmanFilter2D::update(double meas_x, double meas_y) {
  if (!initialized_) {
    reset(meas_x, meas_y);
    return;
  }

  Eigen::Matrix<double, 2, 4> H = Eigen::Matrix<double, 2, 4>::Zero();
  H(0, 0) = 1.0;
  H(1, 1) = 1.0;

  const Eigen::Matrix2d R = Eigen::Matrix2d::Identity() * r_;
  const Eigen::Vector2d z(meas_x, meas_y);
  const Eigen::Vector2d y = z - H * x_;
  const Eigen::Matrix2d S = H * P_ * H.transpose() + R;
  const Eigen::Matrix<double, 4, 2> K = P_ * H.transpose() * S.inverse();

  x_ = x_ + K * y;

  // Joseph-form covariance update preserves symmetry and positive-definiteness.
  const Eigen::Matrix4d I = Eigen::Matrix4d::Identity();
  const Eigen::Matrix4d I_KH = I - K * H;
  P_ = I_KH * P_ * I_KH.transpose() + K * R * K.transpose();
}

State2D KalmanFilter2D::state() const {
  return State2D{x_(0), x_(1), x_(2), x_(3)};
}

}  // namespace sentinel
