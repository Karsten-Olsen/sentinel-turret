#include <Arduino.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "bang_bang_controller.h"
#include "pid_controller.h"
#include "serial_protocol.h"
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

// Verified mechanical safety limits & control sign conventions (Dec 10 hardware test):
//   Pan 90 -> 110 points left  => target right (+pan_err_rad) decreases pan angle (-1.0f)
//   Tilt 90 -> 110 looks down  => target down (+tilt_err_rad) increases tilt angle (+1.0f)
constexpr float PAN_MIN_DEG = 20.0f;
constexpr float PAN_MAX_DEG = 160.0f;
constexpr float TILT_MIN_DEG = 40.0f;
constexpr float TILT_MAX_DEG = 140.0f;
constexpr float PAN_SIGN = -1.0f;
constexpr float TILT_SIGN = 1.0f;

constexpr unsigned long LOOP_PERIOD_US = 10000;  // 100 Hz deterministic loop
constexpr float DT_SEC = 0.01f;
constexpr float WATCHDOG_HOME_STEP_DEG = 0.6f;   // smooth 60 deg/s return to HOME
constexpr uint8_t MODE_MANUAL = 3;               // local-only manual angle calibration mode

static SafeServo pan_servo(PAN_SERVO_PIN, PAN_MIN_DEG, PAN_MAX_DEG, sentinel_proto::HOME_PAN_DEG);
static SafeServo tilt_servo(TILT_SERVO_PIN, TILT_MIN_DEG, TILT_MAX_DEG,
                            sentinel_proto::HOME_TILT_DEG);

// Default PID gains (output = angular slew rate in deg/s, input = bearing error in rad).
static DiscretePid pan_pid({140.0f, 15.0f, 8.0f, -180.0f, 180.0f});
static DiscretePid tilt_pid({140.0f, 15.0f, 8.0f, -180.0f, 180.0f});

// Bang-Bang with Schmitt-trigger hysteresis (EXP-001 baseline, FYS4240 L12).
static BangBangController pan_bb({0.035f, 0.015f, 90.0f});
static BangBangController tilt_bb({0.035f, 0.015f, 90.0f});

// Runtime state
static uint8_t active_mode = sentinel_proto::MODE_SAFE_HOME;
static float target_pan_err_rad = 0.0f;
static float target_tilt_err_rad = 0.0f;
static unsigned long last_cmd_ms = 0;
static unsigned long last_tick_us = 0;
static bool use_binary_telemetry = true;
static bool watchdog_tripped = false;

// Dual-protocol RX parser buffers (Option 1: Binary 0xAA 0x55 + ASCII CLI)
static uint8_t bin_buf[sentinel_proto::COMMAND_FRAME_SIZE];
static size_t bin_len = 0;
static bool in_binary_frame = false;

static char ascii_buf[96];
static size_t ascii_len = 0;

static void reset_controllers() {
  pan_pid.reset();
  tilt_pid.reset();
  pan_bb.reset();
  tilt_bb.reset();
}

static void print_status() {
  Serial.print("STATUS,mode=");
  Serial.print(active_mode);
  Serial.print(",pan_deg=");
  Serial.print(pan_servo.angle_deg(), 1);
  Serial.print(",pan_us=");
  Serial.print(pan_servo.pulse_us());
  Serial.print(",tilt_deg=");
  Serial.print(tilt_servo.angle_deg(), 1);
  Serial.print(",tilt_us=");
  Serial.print(tilt_servo.pulse_us());
  Serial.print(",wd=");
  Serial.println(watchdog_tripped ? 1 : 0);
}

static void apply_closed_loop_command(const sentinel_proto::CommandPacket& cmd, bool binary_reply) {
  if (cmd.mode != active_mode) {
    reset_controllers();
  }
  active_mode = cmd.mode;
  target_pan_err_rad = cmd.pan_err_rad;
  target_tilt_err_rad = cmd.tilt_err_rad;
  last_cmd_ms = millis();
  use_binary_telemetry = binary_reply;
  watchdog_tripped = false;

  if (active_mode == sentinel_proto::MODE_SAFE_HOME) {
    pan_servo.home();
    tilt_servo.home();
  }
}

static void emit_telemetry(uint32_t ts_us, bool pan_clamped, bool tilt_clamped) {
  uint8_t flags = 0;
  if (watchdog_tripped) flags |= sentinel_proto::STATUS_WATCHDOG_TRIPPED;
  if (pan_clamped) flags |= sentinel_proto::STATUS_PAN_CLAMPED;
  if (tilt_clamped) flags |= sentinel_proto::STATUS_TILT_CLAMPED;

  if (use_binary_telemetry) {
    sentinel_proto::TelemetryPacket tlm{};
    tlm.mcu_timestamp_us = ts_us;
    tlm.pan_deg = pan_servo.angle_deg();
    tlm.tilt_deg = tilt_servo.angle_deg();
    tlm.pan_err_rad = target_pan_err_rad;
    tlm.tilt_err_rad = target_tilt_err_rad;
    tlm.status_flags = flags;

    uint8_t frame[sentinel_proto::TELEMETRY_FRAME_SIZE];
    const size_t n =
        sentinel_proto::encode_telemetry_binary(tlm, frame, sentinel_proto::TELEMETRY_FRAME_SIZE);
    if (n > 0) {
      Serial.write(frame, n);
    }
  } else {
    // Fixed-point centidegrees / milliradians for AVR-GCC compatibility (FYS4240 L6).
    const long pan_cdeg = static_cast<long>(pan_servo.angle_deg() * 100.0f);
    const long tilt_cdeg = static_cast<long>(tilt_servo.angle_deg() * 100.0f);
    const long pan_mrad = static_cast<long>(target_pan_err_rad * 1000.0f);
    const long tilt_mrad = static_cast<long>(target_tilt_err_rad * 1000.0f);
    char line[80];
    snprintf(line, sizeof(line), "T,%lu,%ld,%ld,%ld,%ld,%u\n", static_cast<unsigned long>(ts_us),
             pan_cdeg, tilt_cdeg, pan_mrad, tilt_mrad, static_cast<unsigned>(flags));
    Serial.print(line);
  }
}

// ASCII CLI commands (newline-terminated, 115200 baud):
//   HOME                             -> return to (90, 90) and enter SAFE_HOME
//   STATUS                           -> print current angles, pulse widths, mode, watchdog
//   P<deg>,T<deg>                    -> manual angle override (clamped) for live_preview.py
//   GAINS,<kp>,<ki>,<kd>             -> live-update PID gains for EXP-001 tuning
//   C,<seq>,<pan_mrad>,<tilt_mrad>,<mode> -> ASCII closed-loop command (EXP-005 baseline)
static void handle_ascii_line(const char* line) {
  if (strcmp(line, "HOME") == 0) {
    active_mode = sentinel_proto::MODE_SAFE_HOME;
    watchdog_tripped = false;
    reset_controllers();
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

  if (strncmp(line, "GAINS,", 6) == 0) {
    const char* p1 = line + 6;
    const char* c1 = strchr(p1, ',');
    const char* c2 = (c1 != nullptr) ? strchr(c1 + 1, ',') : nullptr;
    if (c1 != nullptr && c2 != nullptr) {
      const float kp = static_cast<float>(atof(p1));
      const float ki = static_cast<float>(atof(c1 + 1));
      const float kd = static_cast<float>(atof(c2 + 1));
      pan_pid.set_gains(kp, ki, kd);
      tilt_pid.set_gains(kp, ki, kd);
      Serial.print("OK,GAINS,");
      Serial.print(kp, 2);
      Serial.print(",");
      Serial.print(ki, 2);
      Serial.print(",");
      Serial.println(kd, 2);
      return;
    }
  }

  if (strncmp(line, "C,", 2) == 0) {
    const char* p_seq = line + 2;
    const char* c1 = strchr(p_seq, ',');
    const char* c2 = (c1 != nullptr) ? strchr(c1 + 1, ',') : nullptr;
    const char* c3 = (c2 != nullptr) ? strchr(c2 + 1, ',') : nullptr;
    if (c1 != nullptr && c2 != nullptr && c3 != nullptr) {
      sentinel_proto::CommandPacket cmd{};
      cmd.seq = static_cast<uint32_t>(strtoul(p_seq, nullptr, 10));
      cmd.pan_err_rad = static_cast<float>(atof(c1 + 1)) * 0.001f;
      cmd.tilt_err_rad = static_cast<float>(atof(c2 + 1)) * 0.001f;
      cmd.mode = static_cast<uint8_t>(atoi(c3 + 1));
      apply_closed_loop_command(cmd, /*binary_reply=*/false);
      return;
    }
  }

  if (line[0] == 'P' || line[0] == 'p') {
    const char* comma = strchr(line, ',');
    if (comma != nullptr && (comma[1] == 'T' || comma[1] == 't')) {
      active_mode = MODE_MANUAL;
      watchdog_tripped = false;
      reset_controllers();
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

  Serial.println("ERR,USAGE: HOME | STATUS | P<deg>,T<deg> | GAINS,kp,ki,kd | C,seq,pm,tm,mode");
}

static void poll_serial() {
  while (Serial.available() > 0) {
    const uint8_t b = static_cast<uint8_t>(Serial.read());

    if (in_binary_frame) {
      if (bin_len == 1 && b != sentinel_proto::SYNC_BYTE_1) {
        in_binary_frame = false;
        bin_len = 0;
        if (b == sentinel_proto::SYNC_BYTE_0) {
          in_binary_frame = true;
          bin_buf[bin_len++] = b;
        }
        continue;
      }
      bin_buf[bin_len++] = b;
      if (bin_len == sentinel_proto::COMMAND_FRAME_SIZE) {
        sentinel_proto::CommandPacket cmd{};
        if (sentinel_proto::decode_command_binary(bin_buf, bin_len, cmd)) {
          apply_closed_loop_command(cmd, /*binary_reply=*/true);
        }
        in_binary_frame = false;
        bin_len = 0;
      }
      continue;
    }

    if (ascii_len == 0 && b == sentinel_proto::SYNC_BYTE_0) {
      in_binary_frame = true;
      bin_len = 0;
      bin_buf[bin_len++] = b;
      continue;
    }

    const char c = static_cast<char>(b);
    if (c == '\r') continue;
    if (c == '\n') {
      if (ascii_len > 0) {
        ascii_buf[ascii_len] = '\0';
        handle_ascii_line(ascii_buf);
        ascii_len = 0;
      }
    } else if (ascii_len + 1 < sizeof(ascii_buf)) {
      ascii_buf[ascii_len++] = c;
    } else {
      ascii_len = 0;  // overflow guard
    }
  }
}

static float slew_toward(float current, float target, float max_step) {
  const float diff = target - current;
  if (diff > max_step) return current + max_step;
  if (diff < -max_step) return current - max_step;
  return target;
}

void setup() {
  Serial.begin(115200);
  pan_servo.begin();
  tilt_servo.begin();
  last_tick_us = micros();
  last_cmd_ms = millis();
  Serial.println("SENTINEL_MCU_READY");
  print_status();
}

void loop() {
  poll_serial();

  const unsigned long now_us = micros();
  if (now_us - last_tick_us < LOOP_PERIOD_US) {
    return;
  }
  last_tick_us = now_us;

  const bool is_closed_loop =
      (active_mode == sentinel_proto::MODE_PID || active_mode == sentinel_proto::MODE_BANG_BANG);
  if (!is_closed_loop) {
    return;
  }

  // 500 ms serial-loss safety watchdog (AGENTS.md Rule 4 & ADR 002)
  if (millis() - last_cmd_ms > sentinel_proto::WATCHDOG_TIMEOUT_MS) {
    if (!watchdog_tripped) {
      watchdog_tripped = true;
      reset_controllers();
    }
    const float next_pan =
        slew_toward(pan_servo.angle_deg(), sentinel_proto::HOME_PAN_DEG, WATCHDOG_HOME_STEP_DEG);
    const float next_tilt =
        slew_toward(tilt_servo.angle_deg(), sentinel_proto::HOME_TILT_DEG, WATCHDOG_HOME_STEP_DEG);
    const bool pan_clamped = pan_servo.write_deg(next_pan);
    const bool tilt_clamped = tilt_servo.write_deg(next_tilt);
    emit_telemetry(static_cast<uint32_t>(now_us), pan_clamped, tilt_clamped);
    if (next_pan == sentinel_proto::HOME_PAN_DEG && next_tilt == sentinel_proto::HOME_TILT_DEG) {
      active_mode = sentinel_proto::MODE_SAFE_HOME;
    }
    return;
  }

  float w_pan = 0.0f;
  float w_tilt = 0.0f;
  if (active_mode == sentinel_proto::MODE_PID) {
    w_pan = pan_pid.step(target_pan_err_rad, DT_SEC);
    w_tilt = tilt_pid.step(target_tilt_err_rad, DT_SEC);
  } else {
    w_pan = pan_bb.step(target_pan_err_rad);
    w_tilt = tilt_bb.step(target_tilt_err_rad);
  }

  const float next_pan = pan_servo.angle_deg() + PAN_SIGN * w_pan * DT_SEC;
  const float next_tilt = tilt_servo.angle_deg() + TILT_SIGN * w_tilt * DT_SEC;
  const bool pan_clamped = pan_servo.write_deg(next_pan);
  const bool tilt_clamped = tilt_servo.write_deg(next_tilt);

  emit_telemetry(static_cast<uint32_t>(now_us), pan_clamped, tilt_clamped);
}
