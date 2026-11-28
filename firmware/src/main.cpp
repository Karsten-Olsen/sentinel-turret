#include <Arduino.h>
#include "pid_controller.h"

// Hardware safety limits (degrees) for MG90S pan-tilt turret
constexpr float PAN_MIN_DEG = 20.0f;
constexpr float PAN_MAX_DEG = 160.0f;
constexpr float TILT_MIN_DEG = 40.0f;
constexpr float TILT_MAX_DEG = 140.0f;
constexpr unsigned long LOOP_PERIOD_US = 10000;  // 100 Hz deterministic loop

static unsigned long last_tick_us = 0;

void setup() {
  Serial.begin(115200);
  // TODO (Dec 5-6): Attach pan/tilt servos, home to (90, 90), and init 0.91" OLED.
  last_tick_us = micros();
  Serial.println("SENTINEL_MCU_READY");
}

void loop() {
  const unsigned long now = micros();
  if (now - last_tick_us < LOOP_PERIOD_US) {
    return;
  }
  last_tick_us = now;

  // TODO (Dec 6-7): Read serial error packet (ex, ey), run DiscretePid,
  // clamp to [PAN_MIN_DEG, PAN_MAX_DEG], write servos, and emit CSV DAQ telemetry.
}
