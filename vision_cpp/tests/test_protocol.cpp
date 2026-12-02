#include <cassert>
#include <cmath>
#include <cstdint>
#include <iostream>

#include "sentinel/camera_model.hpp"
#include "sentinel/lidar_fusion.hpp"
#include "serial_protocol.h"

namespace {

void test_command_roundtrip() {
  sentinel_proto::CommandPacket tx{};
  tx.seq = 42;
  tx.pan_err_rad = -0.125f;
  tx.tilt_err_rad = 0.075f;
  tx.mode = sentinel_proto::MODE_PID;

  uint8_t buf[sentinel_proto::COMMAND_FRAME_SIZE]{};
  const size_t n = sentinel_proto::encode_command_binary(tx, buf, sizeof(buf));
  assert(n == sentinel_proto::COMMAND_FRAME_SIZE);

  sentinel_proto::CommandPacket rx{};
  assert(sentinel_proto::decode_command_binary(buf, n, rx));
  assert(rx.seq == tx.seq);
  assert(std::abs(rx.pan_err_rad - tx.pan_err_rad) < 1e-6f);
  assert(std::abs(rx.tilt_err_rad - tx.tilt_err_rad) < 1e-6f);
  assert(rx.mode == tx.mode);

  // Corrupt one payload byte -> CRC must reject.
  buf[6] ^= 0x01u;
  assert(!sentinel_proto::decode_command_binary(buf, n, rx));

  // Truncated frame must be rejected.
  assert(!sentinel_proto::decode_command_binary(buf, n - 1, rx));
}

void test_telemetry_roundtrip() {
  sentinel_proto::TelemetryPacket tx{};
  tx.mcu_timestamp_us = 1234567u;
  tx.pan_deg = 95.5f;
  tx.tilt_deg = 82.25f;
  tx.pan_err_rad = 0.03f;
  tx.tilt_err_rad = -0.02f;
  tx.status_flags = sentinel_proto::STATUS_PAN_CLAMPED;

  uint8_t buf[sentinel_proto::TELEMETRY_FRAME_SIZE]{};
  const size_t n = sentinel_proto::encode_telemetry_binary(tx, buf, sizeof(buf));
  assert(n == sentinel_proto::TELEMETRY_FRAME_SIZE);

  sentinel_proto::TelemetryPacket rx{};
  assert(sentinel_proto::decode_telemetry_binary(buf, n, rx));
  assert(rx.mcu_timestamp_us == tx.mcu_timestamp_us);
  assert(std::abs(rx.pan_deg - tx.pan_deg) < 1e-6f);
  assert(std::abs(rx.tilt_deg - tx.tilt_deg) < 1e-6f);
  assert(std::abs(rx.pan_err_rad - tx.pan_err_rad) < 1e-6f);
  assert(std::abs(rx.tilt_err_rad - tx.tilt_err_rad) < 1e-6f);
  assert(rx.status_flags == tx.status_flags);

  // Corrupt CRC byte -> must reject.
  buf[n - 1] ^= 0xFFu;
  assert(!sentinel_proto::decode_telemetry_binary(buf, n, rx));
}

void test_interfaces_and_safety_constants() {
  static_assert(sentinel_proto::WATCHDOG_TIMEOUT_MS == 500, "ADR-002 watchdog contract");

  sentinel::CameraIntrinsics intr{600.0, 600.0, 320.0, 240.0, 640, 480};
  assert(intr.is_valid());

  sentinel::BoundingBox2D bbox{100.0, 100.0, 200.0, 200.0};
  assert(bbox.contains({150.0, 150.0}));
  assert(!bbox.contains({50.0, 150.0}));
}

}  // namespace

int main() {
  test_command_roundtrip();
  test_telemetry_roundtrip();
  test_interfaces_and_safety_constants();
  std::cout << "test_protocol passed.\n";
  return 0;
}
