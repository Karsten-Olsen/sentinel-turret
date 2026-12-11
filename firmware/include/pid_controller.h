#pragma once

// Discrete-time PID controller with anti-windup and hard output clamping.
// Human-owned core algorithm (co-authored in Phase 2, Dec 6-7).
struct PidConfig {
  float kp;
  float ki;
  float kd;
  float out_min;
  float out_max;
};

class DiscretePid {
 public:
  explicit DiscretePid(const PidConfig& cfg) : cfg_(cfg) {}

  void reset() {
    integral_ = 0.0f;
    prev_error_ = 0.0f;
    has_prev_ = false;
  }

  void set_gains(float kp, float ki, float kd) {
    cfg_.kp = kp;
    cfg_.ki = ki;
    cfg_.kd = kd;
    reset();
  }

  float step(float error, float dt_sec) {
    if (dt_sec <= 0.0f) return 0.0f;
    const float p = cfg_.kp * error;
    const float d = has_prev_ ? cfg_.kd * ((error - prev_error_) / dt_sec) : 0.0f;

    const float candidate_integral = integral_ + error * dt_sec;
    const float raw_out = p + cfg_.ki * candidate_integral + d;

    // Conditional integration anti-windup + hard safety clamp
    float clamped = raw_out;
    if (clamped > cfg_.out_max) clamped = cfg_.out_max;
    if (clamped < cfg_.out_min) clamped = cfg_.out_min;
    if (clamped == raw_out) {
      integral_ = candidate_integral;
    }

    prev_error_ = error;
    has_prev_ = true;
    return clamped;
  }

 private:
  PidConfig cfg_;
  float integral_ = 0.0f;
  float prev_error_ = 0.0f;
  bool has_prev_ = false;
};
