#include <Arduino.h>
#include <stdlib.h>
#include <string.h>

#include "pid_controller.h"
#include "servo_driver.h"

// Hardware pin assignment:
//   ESP32-S3: GPIO 12 (Pan) and GPIO 13 (Tilt) — LEDC-capable, non-strapping, non-USB.
//   Arduino Uno: D9 (Pan) and D10 (Tilt) — Timer1 PWM pins.
#ifdef ARDUINO_ARCH_ESP32
constexpr uint8_t PAN_SERVO_PIN = 12;
constexpr uint8_t TILT_SERVO_PIN = 13;
#else
constexpr uint8_t PAN_SERVO_PIN = 9;
constexpr uint8_t TILT_SERVO_PIN = 10;
#endif

// Hardware safety limits (degrees) for MG90S pan-tilt turret (AGENTS.md Rule 4)
constexpr float PAN_MIN_DEG = 20.0f;
constexpr float PAN_MAX_DEG = 160.0f;
constexpr float TILT_MIN_DEG = 40.0f;
constexpr float TILT_MAX_DEG = 140.0f;
constexpr float HOME_PAN_DEG = 90.0f;
constexpr float HOME_TILT_DEG = 90.0f;
constexpr unsigned long LOOP_PERIOD_US = 10000;  // 100 Hz deterministic loop

static SafeServo pan_servo(PAN_SERVO_PIN, PAN_MIN_DEG, PAN_MAX_DEG, HOME_PAN_DEG);
static SafeServo tilt_servo(TILT_SERVO_PIN, TILT_MIN_DEG, TILT_MAX_DEG, HOME_TILT_DEG);

static unsigned long last_tick_us = 0;
static char rx_buf[64];
static size_t rx_len = 0;

static void print_status() {
  Serial.print("STATUS,pan_deg=");
  Serial.print(pan_servo.angle_deg(), 1);
  Serial.print(",pan_us=");
  Serial.print(pan_servo.pulse_us());
  Serial.print(",tilt_deg=");
  Serial.print(tilt_servo.angle_deg(), 1);
  Serial.print(",tilt_us=");
  Serial.println(tilt_servo.pulse_us());
}

// Calibration CLI commands (newline-terminated, 115200 baud):
//   HOME             -> center both servos to (90, 90)
//   STATUS           -> print current clamped angles & pulse widths (us)
//   P<deg>,T<deg>    -> set pan & tilt angles with hard mechanical clamps (e.g. P90,T90)
static void handle_line(const char* line) {
  if (strcmp(line, "HOME") == 0) {
    pan_servo.home();
    tilt_servo.home();
    Serial.println("OK,HOME");
    print_status();
    return;
  }

  if (strcmp(line, "STATUS") == 0) {
    print_status();
    return;
  }

  if (line[0] == 'P' || line[0] == 'p') {
    const char* comma = strchr(line, ',');
    if (comma != nullptr && (comma[1] == 'T' || comma[1] == 't')) {
      const float req_pan = static_cast<float>(atof(line + 1));
      const float req_tilt = static_cast<float>(atof(comma + 2));
      const bool pan_clamped = pan_servo.write_deg(req_pan);
      const bool tilt_clamped = tilt_servo.write_deg(req_tilt);
      Serial.print("OK,SET,clamped=");
      Serial.print((pan_clamped || tilt_clamped) ? 1 : 0);
      Serial.print(",");
      print_status();
      return;
    }
  }

  Serial.println("ERR,USAGE: HOME | STATUS | P<deg>,T<deg>");
}

static void poll_serial() {
  while (Serial.available() > 0) {
    const char c = static_cast<char>(Serial.read());
    if (c == '\r') continue;
    if (c == '\n') {
      if (rx_len > 0) {
        rx_buf[rx_len] = '\0';
        handle_line(rx_buf);
        rx_len = 0;
      }
    } else if (rx_len + 1 < sizeof(rx_buf)) {
      rx_buf[rx_len++] = c;
    } else {
      rx_len = 0;  // overflow guard: discard oversized line
    }
  }
}

void setup() {
  Serial.begin(115200);
  pan_servo.begin();
  tilt_servo.begin();
  last_tick_us = micros();
  Serial.println("SENTINEL_MCU_READY");
  print_status();
}

void loop() {
  poll_serial();

  const unsigned long now = micros();
  if (now - last_tick_us < LOOP_PERIOD_US) {
    return;
  }
  last_tick_us = now;

  // Next phase: switch to binary/ASCII serial_protocol.h closed-loop PID + Bang-Bang
  // + 500 ms watchdog once physical horn centers and [MIN, MAX] limits are verified.
}
