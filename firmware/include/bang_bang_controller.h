#pragma once

// Bang-Bang controller with Schmitt-trigger hysteresis (FYS4240 L12, EXP-001 baseline).
// Triggers at |error| > on_threshold and holds constant slew_rate until |error| < off_threshold.
struct BangBangConfig {
  float on_threshold;     // outer deadband to start moving (rad)
  float off_threshold;    // inner deadband to stop moving (rad), must be <= on_threshold
  float slew_rate_deg_s;  // constant angular speed while active (deg/s)
};

class BangBangController {
 public:
  explicit BangBangController(const BangBangConfig& cfg) : cfg_(cfg) {}

  void reset() { dir_ = 0; }

  float step(float error) {
    if (dir_ == 0) {
      if (error > cfg_.on_threshold) {
        dir_ = 1;
      } else if (error < -cfg_.on_threshold) {
        dir_ = -1;
      }
    } else if (dir_ > 0) {
      if (error < -cfg_.on_threshold) {
        dir_ = -1;
      } else if (error < cfg_.off_threshold) {
        dir_ = 0;
      }
    } else {
      if (error > cfg_.on_threshold) {
        dir_ = 1;
      } else if (error > -cfg_.off_threshold) {
        dir_ = 0;
      }
    }
    return static_cast<float>(dir_) * cfg_.slew_rate_deg_s;
  }

  int direction() const { return dir_; }

 private:
  BangBangConfig cfg_;
  int dir_ = 0;
};
