#include <cassert>
#include <cmath>
#include <iostream>

#include "sentinel/kalman_filter.hpp"

int main() {
  sentinel::KalmanFilter2D kf(0.5, 0.5);
  kf.reset(10.0, 20.0);
  kf.predict(0.033);
  kf.update(12.0, 20.0);

  const auto s = kf.state();
  assert(std::abs(s.x - 11.0) < 1e-6);
  assert(std::abs(s.y - 20.0) < 1e-6);
  std::cout << "test_kalman passed.\n";
  return 0;
}
