#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace esphome {
namespace spacepi_x4 {

// Creality SpacePi X4 HMI <-> MCU protocol (USART1, 115200 8N1).
//
// Frame layout (all multi-byte integers are big-endian unless noted):
//   5A A5 LEN CMD DATA[LEN-3] CRC16_LO CRC16_HI
//   * LEN counts CMD + DATA + CRC (not the 3-byte header), so total size = LEN + 3.
//   * CRC is CRC-16/MODBUS (init 0xFFFF, poly 0xA001) over all bytes before the CRC,
//     stored little-endian.
//   * Command 0x81: payload = [target_left_c, target_right_c], 0 = chamber off.
//   * Command 0x01: status query. Reply payload (8 bytes):
//       [0] target L, [1] chamber L temp, [2] target R, [3] chamber R temp,
//       [4] humidity L %RH, [5] humidity R %RH, [6..7] status/fault bits (BE).
//   * Command 0x80: stop all (no payload).
//   * Command 0x06: clear status bits, payload = 16-bit mask (big-endian).
//
// Verified against the Creality v0.2.9 MCU firmware (also used by Pi-Xfourge 3.0.1_0):
//   query status  = 5A A5 03 01 C3 EF
//   set targets   = 5A A5 05 81 <L> <R> <CRC_LO> <CRC_HI>
// The firmware handler for 0x81 stores the values (`0` or 45..90 C, clamped again
// on the MCU) and immediately starts/stops the corresponding heating channel.

static constexpr uint8_t FRAME_HEADER_0 = 0x5A;
static constexpr uint8_t FRAME_HEADER_1 = 0xA5;
static constexpr size_t FRAME_MAX_SIZE = 32;

static constexpr uint8_t CMD_STATUS = 0x01;
static constexpr uint8_t CMD_LED_STATUS = 0x03;
static constexpr uint8_t CMD_STOP_ALL = 0x80;
static constexpr uint8_t CMD_SET_TARGETS = 0x81;
static constexpr uint8_t CMD_SET_LEDS = 0x83;
static constexpr uint8_t CMD_ACK_FAULTS = 0x06;

inline uint16_t crc16_modbus(const uint8_t *data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (uint8_t bit = 0; bit < 8; bit++) {
      if (crc & 0x0001) {
        crc = static_cast<uint16_t>((crc >> 1) ^ 0xA001);
      } else {
        crc >>= 1;
      }
    }
  }
  return crc;
}

struct Frame {
  uint8_t bytes[FRAME_MAX_SIZE]{};
  uint8_t size{0};

  bool valid() const { return size >= 6; }
  uint8_t len_field() const { return valid() ? bytes[2] : 0; }
  uint8_t cmd() const { return valid() ? bytes[3] : 0; }
  const uint8_t *payload() const { return bytes + 4; }
  uint8_t payload_len() const { return valid() ? static_cast<uint8_t>(size - 6) : 0; }
};

// Builds a complete frame. Returns total size, or 0 if it does not fit / payload too long.
inline size_t build_frame(uint8_t cmd, const uint8_t *payload, uint8_t payload_len, uint8_t *out, size_t out_size) {
  if (payload_len > 250)
    return 0;
  const size_t total = static_cast<size_t>(payload_len) + 6;
  if (out_size < total)
    return 0;
  out[0] = FRAME_HEADER_0;
  out[1] = FRAME_HEADER_1;
  out[2] = static_cast<uint8_t>(payload_len + 3);
  out[3] = cmd;
  if (payload_len > 0 && payload != nullptr)
    std::memcpy(out + 4, payload, payload_len);
  const uint16_t crc = crc16_modbus(out, total - 2);
  out[total - 2] = static_cast<uint8_t>(crc & 0xFF);
  out[total - 1] = static_cast<uint8_t>((crc >> 8) & 0xFF);
  return total;
}

inline bool build_frame(uint8_t cmd, const uint8_t *payload, uint8_t payload_len, Frame &out) {
  const size_t n = build_frame(cmd, payload, payload_len, out.bytes, FRAME_MAX_SIZE);
  out.size = static_cast<uint8_t>(n);
  return n > 0;
}

// Byte-stream frame parser. Bytes belonging to broken/oversized frames are dropped;
// it resynchronises on the next 5A A5 header.
class FrameParser {
 public:
  template<typename Callback> void feed(uint8_t b, Callback &&on_frame) {
    if (len_ == 0) {
      if (b == FRAME_HEADER_0) {
        buf_[len_++] = b;
      }
      return;
    }
    if (len_ == 1) {
      if (b == FRAME_HEADER_1) {
        buf_[len_++] = b;
      } else if (b == FRAME_HEADER_0) {
        buf_[0] = b;
        len_ = 1;
      } else {
        len_ = 0;
      }
      return;
    }

    if (len_ >= FRAME_MAX_SIZE) {
      reset();
      return;
    }
    buf_[len_++] = b;

    if (len_ == 3) {
      const uint8_t frame_len = buf_[2];
      if (frame_len < 3 || static_cast<size_t>(frame_len) + 3 > FRAME_MAX_SIZE) {
        reset();
        return;
      }
      expected_ = static_cast<uint8_t>(frame_len + 3);
    }

    if (expected_ != 0 && len_ == expected_) {
      const uint8_t total = expected_;
      const uint16_t received = static_cast<uint16_t>(buf_[total - 2]) |
                                (static_cast<uint16_t>(buf_[total - 1]) << 8);
      if (crc16_modbus(buf_, total - 2) == received) {
        Frame frame;
        frame.size = total;
        std::memcpy(frame.bytes, buf_, total);
        on_frame(frame);
      }
      reset();
    }
  }

  void reset() {
    len_ = 0;
    expected_ = 0;
  }

 private:
  uint8_t buf_[FRAME_MAX_SIZE]{};
  uint8_t len_{0};
  uint8_t expected_{0};
};

}  // namespace spacepi_x4
}  // namespace esphome
