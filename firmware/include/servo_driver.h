#pragma once

#include <Arduino.h>
#include <stdint.h>

#ifndef ARDUINO_ARCH_ESP32
#include <Servo.h>
#endif

// Hardware-abstracted 50 Hz servo driver with mandatory mechanical angle clamping
// (AGENTS.md Rule 4). Uses native 14-bit LEDC hardware PWM on ESP32-S3 and
// Servo.h on Arduino Uno.
class SafeServo {
 public:
  SafeServo(uint8_t pin, float min_deg, float max_deg, float home_deg = 90.0f,
            uint16_t min_pulse_us = 500, uint16_t max_pulse_us = 2500)
      : pin_(pin),
        min_deg_(min_deg),
        max_deg_(max_deg),
        home_deg_(clamp_angle(home_deg)),
        min_pulse_us_(min_pulse_us),
        max_pulse_us_(max_pulse_us) {}

  bool begin() {
#ifdef ARDUINO_ARCH_ESP32
    attached_ = ledcAttach(pin_, PWM_FREQ_HZ, PWM_RES_BITS);
#else
    servo_.attach(pin_, min_pulse_us_, max_pulse_us_);
    attached_ = servo_.attached();
#endif
    if (attached_) {
      write_deg(home_deg_);
    }
    return attached_;
  }

  // Clamps target angle to [min_deg_, max_deg_] before updating PWM.
  // Returns true if clamping was triggered.
  bool write_deg(float target_deg) {
    const float clamped = clamp_angle(target_deg);
    const bool was_clamped = (clamped != target_deg);
    current_deg_ = clamped;
    last_pulse_us_ = deg_to_pulse_us(clamped);

    if (attached_) {
#ifdef ARDUINO_ARCH_ESP32
      const uint32_t duty =
          static_cast<uint32_t>((static_cast<uint64_t>(last_pulse_us_) * PWM_MAX_DUTY +
                                 (PWM_PERIOD_US / 2)) /
                                PWM_PERIOD_US);
      ledcWrite(pin_, duty);
#else
      servo_.writeMicroseconds(last_pulse_us_);
#endif
    }
    return was_clamped;
  }

  void home() { write_deg(home_deg_); }

  float angle_deg() const { return current_deg_; }
  uint16_t pulse_us() const { return last_pulse_us_; }
  float min_deg() const { return min_deg_; }
  float max_deg() const { return max_deg_; }
  bool is_attached() const { return attached_; }

 private:
  static constexpr uint32_t PWM_FREQ_HZ = 50;
  static constexpr uint32_t PWM_PERIOD_US = 20000;
  static constexpr uint8_t PWM_RES_BITS = 14;
  static constexpr uint32_t PWM_MAX_DUTY = (1u << PWM_RES_BITS) - 1u;  // 16383

  float clamp_angle(float deg) const {
    if (deg < min_deg_) return min_deg_;
    if (deg > max_deg_) return max_deg_;
    return deg;
  }

  uint16_t deg_to_pulse_us(float deg) const {
    const float frac = deg / 180.0f;
    const float us =
        static_cast<float>(min_pulse_us_) + frac * static_cast<float>(max_pulse_us_ - min_pulse_us_);
    return static_cast<uint16_t>(us + 0.5f);
  }

  uint8_t pin_;
  float min_deg_;
  float max_deg_;
  float home_deg_;
  uint16_t min_pulse_us_;
  uint16_t max_pulse_us_;
  float current_deg_ = 90.0f;
  uint16_t last_pulse_us_ = 1500;
  bool attached_ = false;
#ifndef ARDUINO_ARCH_ESP32
  Servo servo_;
#endif
};
