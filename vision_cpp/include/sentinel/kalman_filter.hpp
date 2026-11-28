#pragma once

#include <array>

namespace sentinel {

// Constant-velocity 2D target state: [x, y, vx, vy]
// Human-owned core algorithm (co-authored in Phase 2, Dec 8-9).
struct State2D {
  double x = 0.0;
  double y = 0.0;
  double vx = 0.0;
  double vy = 0.0;
};

class KalmanFilter2D {
 public:
  explicit KalmanFilter2D(double process_noise = 1e-2, double measurement_noise = 1.0);

  void reset(double x, double y);
  void predict(double dt_sec);
  void update(double meas_x, double meas_y);

  [[nodiscard]] State2D state() const { return state_; }

 private:
  State2D state_{};
  double q_;
  double r_;
  bool initialized_ = false;
};

}  // namespace sentinel
