#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

// Portable C++17 / Arduino AVR / ESP32-S3 serial framing protocol (FYS4240 L3-2 & L6, EXP-005).
// Supports both fixed-size packed binary packets (low overhead, CRC-8 protected) and
// ASCII CSV packets (human-readable debugging, fixed-point milliradians/centidegrees to avoid
// AVR-GCC snprintf %f omission).

namespace sentinel_proto {

// Hardware safety constants (AGENTS.md Rule 4 & ADR-002).
constexpr uint32_t WATCHDOG_TIMEOUT_MS = 500;
constexpr float HOME_PAN_DEG = 90.0f;
constexpr float HOME_TILT_DEG = 90.0f;

// Binary framing header bytes and message type IDs.
constexpr uint8_t SYNC_BYTE_0 = 0xAA;
constexpr uint8_t SYNC_BYTE_1 = 0x55;
constexpr uint8_t MSG_TYPE_COMMAND = 0x01;
constexpr uint8_t MSG_TYPE_TELEMETRY = 0x02;

// Controller modes for EXP-001 ablations.
constexpr uint8_t MODE_SAFE_HOME = 0;
constexpr uint8_t MODE_PID = 1;
constexpr uint8_t MODE_BANG_BANG = 2;

// Telemetry status bitmask.
constexpr uint8_t STATUS_WATCHDOG_TRIPPED = 1u << 0;
constexpr uint8_t STATUS_PAN_CLAMPED = 1u << 1;
constexpr uint8_t STATUS_TILT_CLAMPED = 1u << 2;

// Fixed binary frame sizes: [SYNC0, SYNC1, TYPE, LEN, PAYLOAD..., CRC8]
constexpr size_t HEADER_SIZE = 4;
constexpr size_t CRC_SIZE = 1;
constexpr size_t COMMAND_PAYLOAD_SIZE = 13;    // u32 seq + f32 pan_err + f32 tilt_err + u8 mode
constexpr size_t TELEMETRY_PAYLOAD_SIZE = 21;  // u32 ts_us + 4x f32 + u8 flags
constexpr size_t COMMAND_FRAME_SIZE = HEADER_SIZE + COMMAND_PAYLOAD_SIZE + CRC_SIZE;      // 18 B
constexpr size_t TELEMETRY_FRAME_SIZE = HEADER_SIZE + TELEMETRY_PAYLOAD_SIZE + CRC_SIZE;  // 26 B

struct CommandPacket {
  uint32_t seq = 0;
  float pan_err_rad = 0.0f;
  float tilt_err_rad = 0.0f;
  uint8_t mode = MODE_SAFE_HOME;
};

struct TelemetryPacket {
  uint32_t mcu_timestamp_us = 0;
  float pan_deg = HOME_PAN_DEG;
  float tilt_deg = HOME_TILT_DEG;
  float pan_err_rad = 0.0f;
  float tilt_err_rad = 0.0f;
  uint8_t status_flags = 0;
};

// CRC-8 (polynomial 0x07, init 0x00) computed over [TYPE, LEN, PAYLOAD...].
inline uint8_t crc8(const uint8_t* data, size_t len) {
  uint8_t crc = 0x00;
  for (size_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (uint8_t bit = 0; bit < 8; ++bit) {
      if (crc & 0x80u) {
        crc = static_cast<uint8_t>((crc << 1) ^ 0x07u);
      } else {
        crc = static_cast<uint8_t>(crc << 1);
      }
    }
  }
  return crc;
}

namespace detail {

inline void write_u32_le(uint8_t* dst, uint32_t v) {
  dst[0] = static_cast<uint8_t>(v & 0xFFu);
  dst[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
  dst[2] = static_cast<uint8_t>((v >> 16) & 0xFFu);
  dst[3] = static_cast<uint8_t>((v >> 24) & 0xFFu);
}

inline uint32_t read_u32_le(const uint8_t* src) {
  return static_cast<uint32_t>(src[0]) | (static_cast<uint32_t>(src[1]) << 8) |
         (static_cast<uint32_t>(src[2]) << 16) | (static_cast<uint32_t>(src[3]) << 24);
}

inline void write_f32_le(uint8_t* dst, float v) {
  uint32_t bits = 0;
  static_assert(sizeof(float) == sizeof(uint32_t), "IEEE-754 32-bit float required");
  memcpy(&bits, &v, sizeof(bits));
  write_u32_le(dst, bits);
}

inline float read_f32_le(const uint8_t* src) {
  const uint32_t bits = read_u32_le(src);
  float v = 0.0f;
  memcpy(&v, &bits, sizeof(v));
  return v;
}

}  // namespace detail

// Encode CommandPacket into binary frame. Returns bytes written (18), or 0 if buf too small.
inline size_t encode_command_binary(const CommandPacket& cmd, uint8_t* out_buf, size_t buf_cap) {
  if (out_buf == nullptr || buf_cap < COMMAND_FRAME_SIZE) return 0;
  out_buf[0] = SYNC_BYTE_0;
  out_buf[1] = SYNC_BYTE_1;
  out_buf[2] = MSG_TYPE_COMMAND;
  out_buf[3] = static_cast<uint8_t>(COMMAND_PAYLOAD_SIZE);

  uint8_t* p = out_buf + HEADER_SIZE;
  detail::write_u32_le(p + 0, cmd.seq);
  detail::write_f32_le(p + 4, cmd.pan_err_rad);
  detail::write_f32_le(p + 8, cmd.tilt_err_rad);
  p[12] = cmd.mode;

  out_buf[HEADER_SIZE + COMMAND_PAYLOAD_SIZE] = crc8(out_buf + 2, 2 + COMMAND_PAYLOAD_SIZE);
  return COMMAND_FRAME_SIZE;
}

// Decode binary frame into CommandPacket. Returns true iff sync, type, length, and CRC match.
inline bool decode_command_binary(const uint8_t* buf, size_t len, CommandPacket& out_cmd) {
  if (buf == nullptr || len < COMMAND_FRAME_SIZE) return false;
  if (buf[0] != SYNC_BYTE_0 || buf[1] != SYNC_BYTE_1) return false;
  if (buf[2] != MSG_TYPE_COMMAND || buf[3] != COMMAND_PAYLOAD_SIZE) return false;

  const uint8_t expected_crc = crc8(buf + 2, 2 + COMMAND_PAYLOAD_SIZE);
  if (buf[HEADER_SIZE + COMMAND_PAYLOAD_SIZE] != expected_crc) return false;

  const uint8_t* p = buf + HEADER_SIZE;
  out_cmd.seq = detail::read_u32_le(p + 0);
  out_cmd.pan_err_rad = detail::read_f32_le(p + 4);
  out_cmd.tilt_err_rad = detail::read_f32_le(p + 8);
  out_cmd.mode = p[12];
  return true;
}

// Encode TelemetryPacket into binary frame. Returns bytes written (26), or 0 if buf too small.
inline size_t encode_telemetry_binary(const TelemetryPacket& tlm, uint8_t* out_buf,
                                      size_t buf_cap) {
  if (out_buf == nullptr || buf_cap < TELEMETRY_FRAME_SIZE) return 0;
  out_buf[0] = SYNC_BYTE_0;
  out_buf[1] = SYNC_BYTE_1;
  out_buf[2] = MSG_TYPE_TELEMETRY;
  out_buf[3] = static_cast<uint8_t>(TELEMETRY_PAYLOAD_SIZE);

  uint8_t* p = out_buf + HEADER_SIZE;
  detail::write_u32_le(p + 0, tlm.mcu_timestamp_us);
  detail::write_f32_le(p + 4, tlm.pan_deg);
  detail::write_f32_le(p + 8, tlm.tilt_deg);
  detail::write_f32_le(p + 12, tlm.pan_err_rad);
  detail::write_f32_le(p + 16, tlm.tilt_err_rad);
  p[20] = tlm.status_flags;

  out_buf[HEADER_SIZE + TELEMETRY_PAYLOAD_SIZE] = crc8(out_buf + 2, 2 + TELEMETRY_PAYLOAD_SIZE);
  return TELEMETRY_FRAME_SIZE;
}

// Decode binary frame into TelemetryPacket. Returns true iff sync, type, length, and CRC match.
inline bool decode_telemetry_binary(const uint8_t* buf, size_t len, TelemetryPacket& out_tlm) {
  if (buf == nullptr || len < TELEMETRY_FRAME_SIZE) return false;
  if (buf[0] != SYNC_BYTE_0 || buf[1] != SYNC_BYTE_1) return false;
  if (buf[2] != MSG_TYPE_TELEMETRY || buf[3] != TELEMETRY_PAYLOAD_SIZE) return false;

  const uint8_t expected_crc = crc8(buf + 2, 2 + TELEMETRY_PAYLOAD_SIZE);
  if (buf[HEADER_SIZE + TELEMETRY_PAYLOAD_SIZE] != expected_crc) return false;

  const uint8_t* p = buf + HEADER_SIZE;
  out_tlm.mcu_timestamp_us = detail::read_u32_le(p + 0);
  out_tlm.pan_deg = detail::read_f32_le(p + 4);
  out_tlm.tilt_deg = detail::read_f32_le(p + 8);
  out_tlm.pan_err_rad = detail::read_f32_le(p + 12);
  out_tlm.tilt_err_rad = detail::read_f32_le(p + 16);
  out_tlm.status_flags = p[20];
  return true;
}

}  // namespace sentinel_proto
