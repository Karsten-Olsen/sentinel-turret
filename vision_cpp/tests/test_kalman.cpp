#include <cassert>
#include <cmath>
#include <iostream>

#include "sentinel/kalman_filter.hpp"

int main() {
  // 1. Constant-velocity tracking: true vx = 10.0, vy = -4.0 at 30 Hz
  sentinel::KalmanFilter2D kf(/*process_noise=*/25.0, /*measurement_noise=*/0.05);
  const double dt = 1.0 / 30.0;
  kf.reset(0.0, 0.0);
  for (int i = 1; i <= 40; ++i) {
    kf.predict(dt);
    kf.update(10.0 * i * dt, -4.0 * i * dt);
  }
  const auto s_track = kf.state();
  assert(std::abs(s_track.vx - 10.0) < 0.35);
  assert(std::abs(s_track.vy - (-4.0)) < 0.35);

  // 2. Occlusion coasting: 5 predict-only steps advance along estimated velocity & grow covariance
  const double var_before = kf.position_variance();
  const double x_before = s_track.x;
  for (int i = 0; i < 5; ++i) {
    kf.predict(dt);
  }
  const auto s_coast = kf.state();
  assert(std::abs((s_coast.x - x_before) - 10.0 * 5 * dt) < 0.1);
  assert(kf.position_variance() > var_before);

  std::cout << "test_kalman passed (vx=" << s_track.vx << ", vy=" << s_track.vy << ").\n";
  return 0;
}
