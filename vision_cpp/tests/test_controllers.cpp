#include <cassert>
#include <cmath>
#include <iostream>

#include "bang_bang_controller.h"
#include "pid_controller.h"

namespace {

void test_pid_proportional_clamping_and_anti_windup() {
  DiscretePid pid({140.0f, 50.0f, 0.0f, -180.0f, 180.0f});

  // Large error saturates output to +180 deg/s and freezes integrator (anti-windup).
  for (int i = 0; i < 50; ++i) {
    const float out = pid.step(2.0f, 0.01f);
    assert(std::fabs(out - 180.0f) < 1e-4f);
  }

  // Immediately after error drops to 0, output must drop to ~0 (no integral windup spike).
  const float after_zero = pid.step(0.0f, 0.01f);
  assert(std::fabs(after_zero) < 1e-4f);
}

void test_pid_derivative_braking_and_set_gains() {
  DiscretePid pid({100.0f, 0.0f, 10.0f, -180.0f, 180.0f});
  const float out1 = pid.step(0.5f, 0.01f);  // first step: no D kick -> 50.0
  assert(std::fabs(out1 - 50.0f) < 1e-4f);

  // Error drops rapidly from 0.5 to 0.4 in 0.01s -> de/dt = -10 -> D = -100, P = +40 -> -60
  const float out2 = pid.step(0.4f, 0.01f);
  assert(out2 < 0.0f);

  pid.set_gains(20.0f, 0.0f, 0.0f);
  assert(std::fabs(pid.step(0.5f, 0.01f) - 10.0f) < 1e-4f);
}

void test_bang_bang_hysteresis() {
  BangBangController bb({0.035f, 0.015f, 90.0f});

  // Inside outer threshold: stays OFF.
  assert(bb.step(0.02f) == 0.0f);
  assert(bb.direction() == 0);

  // Crosses outer threshold: turns ON (+90 deg/s).
  assert(std::fabs(bb.step(0.04f) - 90.0f) < 1e-4f);
  assert(bb.direction() == 1);

  // Drops between off and on thresholds: STAYS ON (hysteresis!).
  assert(std::fabs(bb.step(0.02f) - 90.0f) < 1e-4f);
  assert(bb.direction() == 1);

  // Drops below inner off threshold: turns OFF.
  assert(bb.step(0.01f) == 0.0f);
  assert(bb.direction() == 0);

  // Negative side check.
  assert(std::fabs(bb.step(-0.04f) + 90.0f) < 1e-4f);
  assert(bb.direction() == -1);
}

}  // namespace

int main() {
  test_pid_proportional_clamping_and_anti_windup();
  test_pid_derivative_braking_and_set_gains();
  test_bang_bang_hysteresis();
  std::cout << "All controller unit tests passed.\n";
  return 0;
}
