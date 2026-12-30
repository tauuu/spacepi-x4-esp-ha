#include "spacepi_x4.h"

#include <cmath>
#include <cstdio>
#include <cstring>

#include "esphome/core/log.h"

namespace esphome {
namespace spacepi_x4 {

static const char *const TAG = "spacepi_x4";

void SpacePiX4::setup() {
  ESP_LOGI(TAG, "SpacePi X4 UART bridge starting (max target %u C, relay MCU->HMI: %s)", this->max_temp_,
           this->relay_mcu_to_hmi_ ? "yes" : "no");
  if (this->hmi_uart_ == nullptr || this->mcu_uart_ == nullptr) {
    ESP_LOGE(TAG, "Both UARTs must be configured");
    this->mark_failed();
  }
}

void SpacePiX4::dump_config() {
  ESP_LOGCONFIG(TAG, "SpacePi X4 UART bridge:");
  ESP_LOGCONFIG(TAG, "  Max target temperature: %u C", this->max_temp_);
  ESP_LOGCONFIG(TAG, "  Relay MCU TX -> HMI RX: %s", this->relay_mcu_to_hmi_ ? "yes" : "no");
  ESP_LOGCONFIG(TAG, "  Status polling fallback: every %u ms", STATUS_POLL_INTERVAL_MS);
  ESP_LOGCONFIG(TAG, "  Online timeout: %u ms", STATUS_TIMEOUT_MS);

  // The UARTs themselves dump their pins/baud rates.
}

bool SpacePiX4::is_online() const {
  if (!this->have_status_)
    return false;
  return (millis() - this->last_status_rx_ms_) <= STATUS_TIMEOUT_MS;
}

void SpacePiX4::loop() {
  if (this->hmi_uart_ == nullptr || this->mcu_uart_ == nullptr)
    return;

  const uint32_t now = millis();

  // HMI -> MCU: buffer complete frames so stale HMI setpoint frames can be dropped,
  // then forward them to the MCU.
  while (this->hmi_uart_->available() > 0) {
    uint8_t byte = 0;
    if (!this->hmi_uart_->read_byte(&byte))
      break;
    this->last_hmi_rx_ms_ = now;
    this->handle_hmi_byte_(byte);
  }

  // MCU -> HMI: tap MCU TX. In the default 3-wire wiring the original MCU TX -> HMI RX
  // wire stays intact, so relay_mcu_to_hmi_ must stay false (otherwise both drivers
  // would fight on HMI RX). Enable it only when that wire is cut and routed through ESP32.
  while (this->mcu_uart_->available() > 0) {
    uint8_t byte = 0;
    if (!this->mcu_uart_->read_byte(&byte))
      break;
    if (this->relay_mcu_to_hmi_) {
      this->hmi_uart_->write_array(&byte, 1);
    }
    this->mcu_parser_.feed(byte, [this](const Frame &frame) { this->on_mcu_frame_(frame); });
  }

  this->maybe_inject_(now);
}

void SpacePiX4::handle_hmi_byte_(uint8_t byte) {
  if (this->hmi_relay_len_ == 0) {
    if (byte == FRAME_HEADER_0) {
      this->hmi_relay_buf_[this->hmi_relay_len_++] = byte;
    } else {
      this->mcu_uart_->write_array(&byte, 1);
    }
    return;
  }

  if (this->hmi_relay_len_ == 1) {
    if (byte == FRAME_HEADER_1) {
      this->hmi_relay_buf_[this->hmi_relay_len_++] = byte;
    } else if (byte == FRAME_HEADER_0) {
      this->mcu_uart_->write_array(this->hmi_relay_buf_, 1);
      this->hmi_relay_buf_[0] = byte;
    } else {
      this->mcu_uart_->write_array(this->hmi_relay_buf_, 1);
      this->mcu_uart_->write_array(&byte, 1);
      this->hmi_relay_len_ = 0;
    }
    return;
  }

  if (this->hmi_relay_len_ == 2) {
    this->hmi_relay_buf_[this->hmi_relay_len_++] = byte;
    if (byte < 3 || static_cast<size_t>(byte) + 3 > FRAME_MAX_SIZE) {
      this->mcu_uart_->write_array(this->hmi_relay_buf_, this->hmi_relay_len_);
      this->hmi_relay_len_ = 0;
      this->hmi_relay_expected_ = 0;
      return;
    }
    this->hmi_relay_expected_ = static_cast<uint8_t>(byte + 3);
    return;
  }

  this->hmi_relay_buf_[this->hmi_relay_len_++] = byte;
  if (this->hmi_relay_len_ < this->hmi_relay_expected_)
    return;

  const uint8_t total = this->hmi_relay_expected_;
  this->hmi_relay_len_ = 0;
  this->hmi_relay_expected_ = 0;

  Frame frame;
  frame.size = total;
  std::memcpy(frame.bytes, this->hmi_relay_buf_, total);
  const uint16_t received_crc =
      static_cast<uint16_t>(frame.bytes[total - 2]) | (static_cast<uint16_t>(frame.bytes[total - 1]) << 8);
  if (crc16_modbus(frame.bytes, total - 2) != received_crc) {
    this->mcu_uart_->write_array(frame.bytes, total);
    return;
  }

  if (this->should_drop_hmi_frame_(frame)) {
    if (frame.cmd() == CMD_SET_LEDS) {
      ESP_LOGD(TAG, "Dropped stale HMI 0x83 frame: L=%u/%u/%u R=%u/%u/%u", frame.payload()[0], frame.payload()[1],
               frame.payload()[2], frame.payload()[3], frame.payload()[4], frame.payload()[5]);
    } else {
      ESP_LOGD(TAG, "Dropped stale HMI 0x81 frame: L=%u R=%u (keeping L=%u R=%u)", frame.payload()[0],
               frame.payload()[1], this->override_targets_[0], this->override_targets_[1]);
    }
    return;
  }

  this->mcu_uart_->write_array(frame.bytes, total);
  this->on_hmi_frame_(frame);
}

bool SpacePiX4::should_drop_hmi_frame_(const Frame &frame) {
  const uint8_t *payload = frame.payload();

  if (frame.cmd() == CMD_SET_LEDS && frame.payload_len() >= 6) {
    if (!this->led_override_active_)
      return false;
    bool matches_override = true;
    for (uint8_t ch = 0; ch < 2; ch++)
      for (uint8_t i = 0; i < 3; i++)
        if (payload[ch * 3 + i] != this->led_override_[ch][i])
          matches_override = false;
    if (matches_override)
      return false;
    bool matches_mirror = true;
    for (uint8_t ch = 0; ch < 2; ch++)
      for (uint8_t i = 0; i < 3; i++)
        if (payload[ch * 3 + i] != this->led_mirror_[ch][i])
          matches_mirror = false;
    if (matches_mirror)
      return true;
    return false;
  }

  if (frame.cmd() != CMD_SET_TARGETS || frame.payload_len() < 2)
    return false;
  if (!this->override_active_)
    return false;

  if (payload[0] == this->override_targets_[0] && payload[1] == this->override_targets_[1]) {
    // Display agrees with the requested values (or user set the same on screen).
    return false;
  }
  if (payload[0] == this->hmi_mirror_targets_[0] && payload[1] == this->hmi_mirror_targets_[1]) {
    // Display is re-sending its old local setpoint; ignore it while the HA
    // override is active.
    return true;
  }
  // Values changed to something else: the user is operating the touchscreen,
  // so let the display take over again.
  return false;
}

void SpacePiX4::on_hmi_frame_(const Frame &frame) {
  this->hmi_frames_++;
  const uint8_t cmd = frame.cmd();
  const uint8_t *payload = frame.payload();
  const uint8_t payload_len = frame.payload_len();

  if (cmd == CMD_SET_TARGETS && payload_len >= 2) {
    // Keep our cache in sync when somebody changes the setpoint on the touchscreen.
    for (uint8_t ch = 0; ch < 2; ch++) {
      const uint8_t value = payload[ch];
      this->targets_[ch] = value;
      this->hmi_mirror_targets_[ch] = value;
      if (value >= 45 && value <= this->max_temp_) {
        this->last_target_[ch] = value;
      }
    }
    this->override_active_ = false;
    ESP_LOGD(TAG, "HMI set targets: L=%u R=%u", this->targets_[0], this->targets_[1]);
  } else if (cmd == CMD_SET_LEDS && payload_len >= 6) {
    for (uint8_t ch = 0; ch < 2; ch++) {
      for (uint8_t i = 0; i < 3; i++) {
        this->leds_[ch][i] = payload[ch * 3 + i];
        this->led_mirror_[ch][i] = payload[ch * 3 + i];
      }
    }
    this->have_led_state_ = true;
    this->led_override_active_ = false;
    ESP_LOGD(TAG, "HMI set LEDs: L=%u/%u/%u R=%u/%u/%u", this->leds_[0][0], this->leds_[0][1], this->leds_[0][2],
             this->leds_[1][0], this->leds_[1][1], this->leds_[1][2]);
  } else if (cmd == CMD_STOP_ALL) {
    this->targets_[0] = 0;
    this->targets_[1] = 0;
    this->hmi_mirror_targets_[0] = 0;
    this->hmi_mirror_targets_[1] = 0;
    this->override_active_ = false;
    ESP_LOGD(TAG, "HMI stopped all chambers");
  }
}

void SpacePiX4::on_mcu_frame_(const Frame &frame) {
  this->mcu_frames_++;
  const uint8_t cmd = frame.cmd();
  const uint8_t *payload = frame.payload();
  const uint8_t payload_len = frame.payload_len();

  if (cmd == CMD_STATUS && payload_len >= 8) {
    this->targets_[0] = payload[0];
    this->current_temp_[0] = static_cast<float>(payload[1]);
    this->targets_[1] = payload[2];
    this->current_temp_[1] = static_cast<float>(payload[3]);
    this->humidity_[0] = static_cast<float>(payload[4]);
    this->humidity_[1] = static_cast<float>(payload[5]);
    this->status_bits_ = static_cast<uint16_t>((static_cast<uint16_t>(payload[6]) << 8) | payload[7]);

    for (uint8_t ch = 0; ch < 2; ch++) {
      const uint8_t value = this->targets_[ch];
      if (value >= 45 && value <= this->max_temp_) {
        this->last_target_[ch] = value;
      }
    }

    this->have_status_ = true;
    this->last_status_rx_ms_ = millis();

    if (!this->logged_first_status_) {
      this->logged_first_status_ = true;
      ESP_LOGI(TAG, "Received first status from MCU: L %u C / target %u C / %u%%RH, R %u C / target %u C / %u%%RH, flags 0x%04X",
               payload[1], payload[0], payload[4], payload[3], payload[2], payload[5], this->status_bits_);
    } else {
      ESP_LOGV(TAG, "Status: L %u/%u C %u%%, R %u/%u C %u%%, flags 0x%04X", payload[1], payload[0], payload[4],
               payload[3], payload[2], payload[5], this->status_bits_);
    }
  } else if (cmd == CMD_LED_STATUS && payload_len >= 6) {
    for (uint8_t ch = 0; ch < 2; ch++)
      for (uint8_t i = 0; i < 3; i++)
        this->leds_[ch][i] = payload[ch * 3 + i];
    this->have_led_state_ = true;
  }
}

bool SpacePiX4::enqueue_(uint8_t cmd, const uint8_t *payload, uint8_t payload_len) {
  Frame frame;
  if (!build_frame(cmd, payload, payload_len, frame))
    return false;

  if (this->queue_count_ >= QUEUE_SIZE) {
    // Drop the oldest queued frame. Control commands carry the newest full state, so
    // the newest command supersedes older ones if HA fires many changes at once.
    this->queue_head_ = static_cast<uint8_t>((this->queue_head_ + 1) % QUEUE_SIZE);
    this->queue_count_--;
  }
  this->queue_[this->queue_tail_] = frame;
  this->queue_tail_ = static_cast<uint8_t>((this->queue_tail_ + 1) % QUEUE_SIZE);
  this->queue_count_++;
  return true;
}

void SpacePiX4::schedule_forced_poll_(uint32_t now) {
  this->forced_poll_at_ms_ = now + FORCED_POLL_DELAY_MS;
  this->forced_poll_pending_ = true;
}

void SpacePiX4::maybe_inject_(uint32_t now) {
  // A status poll right after a control command also refreshes the touchscreen UI:
  // the MCU reply goes to both ESP32 and HMI (the HMI updates its cached values).
  if (this->forced_poll_pending_ && static_cast<int32_t>(now - this->forced_poll_at_ms_) >= 0) {
    this->forced_poll_pending_ = false;
    if (this->queue_count_ < QUEUE_SIZE) {
      // Only enqueue if there is not already a status query queued.
      bool has_query = false;
      for (uint8_t i = 0; i < this->queue_count_; i++) {
        const uint8_t idx = static_cast<uint8_t>((this->queue_head_ + i) % QUEUE_SIZE);
        if (this->queue_[idx].cmd() == CMD_STATUS) {
          has_query = true;
          break;
        }
      }
      if (!has_query)
        this->enqueue_(CMD_STATUS);
    }
  }

  // Fallback poll if the HMI itself is not polling the MCU (e.g. during boot or when
  // the display is in a menu). If the HMI already polls, its replies keep
  // last_status_rx_ms_ fresh and this does nothing.
  if (this->queue_count_ == 0 && (now - this->last_status_rx_ms_) >= STATUS_POLL_INTERVAL_MS &&
      (now - this->last_status_query_ms_) >= STATUS_POLL_INTERVAL_MS) {
    this->enqueue_(CMD_STATUS);
  }

  if (this->queue_count_ == 0)
    return;

  // Only inject between HMI frames. HMI TX is relayed byte-by-byte; waiting for a
  // quiet gap guarantees that our frame cannot collide with an HMI frame on MCU RX.
  if ((now - this->last_hmi_rx_ms_) < INJECTION_GAP_MS || (now - this->last_inject_ms_) < INJECTION_GAP_MS)
    return;

  const Frame &frame = this->queue_[this->queue_head_];
  this->mcu_uart_->write_array(frame.bytes, frame.size);
  this->last_inject_ms_ = now;
  this->injected_frames_++;
  if (frame.cmd() == CMD_STATUS) {
    this->last_status_query_ms_ = now;
  } else {
    ESP_LOGD(TAG, "Injected frame cmd=0x%02X size=%u", frame.cmd(), frame.size);
  }
  this->queue_head_ = static_cast<uint8_t>((this->queue_head_ + 1) % QUEUE_SIZE);
  this->queue_count_--;
}

void SpacePiX4::set_target(uint8_t channel, uint8_t temp_c) {
  if (channel > 1)
    return;

  if (!this->override_active_) {
    // Remember the display's local values before the first HA override.
    this->hmi_mirror_targets_[0] = this->targets_[0];
    this->hmi_mirror_targets_[1] = this->targets_[1];
  }

  if (temp_c == 0) {
    this->targets_[channel] = 0;
  } else {
    if (temp_c < 45)
      temp_c = 45;
    if (temp_c > this->max_temp_)
      temp_c = this->max_temp_;
    this->targets_[channel] = temp_c;
    this->last_target_[channel] = temp_c;
  }

  // Command 0x81 always carries both chamber setpoints. Sending the cached value of
  // the other chamber keeps it unchanged.
  const uint8_t payload[2] = {this->targets_[0], this->targets_[1]};
  if (this->enqueue_(CMD_SET_TARGETS, payload, 2)) {
    this->override_targets_[0] = this->targets_[0];
    this->override_targets_[1] = this->targets_[1];
    this->override_active_ = true;
    this->schedule_forced_poll_(millis());
    ESP_LOGD(TAG, "Requested targets: L=%u R=%u", this->targets_[0], this->targets_[1]);
  }
}

void SpacePiX4::set_power(uint8_t channel, bool on) {
  if (channel > 1)
    return;
  if (on) {
    // If the chamber is off, restore its last setpoint (60 C on a fresh boot).
    uint8_t temp = this->targets_[channel] != 0 ? this->targets_[channel] : this->last_target_[channel];
    if (temp < 45)
      temp = 45;
    if (temp > this->max_temp_)
      temp = this->max_temp_;
    this->set_target(channel, temp);
  } else {
    this->set_target(channel, 0);
  }
}

void SpacePiX4::set_light(uint8_t channel, bool on) {
  if (channel > 1)
    return;
  if (!this->led_override_active_) {
    // Remember the display's local light state before the first HA override.
    for (uint8_t ch = 0; ch < 2; ch++)
      for (uint8_t i = 0; i < 3; i++)
        this->led_mirror_[ch][i] = this->leds_[ch][i];
  }
  const uint8_t value = on ? 0xFF : 0x00;
  for (uint8_t i = 0; i < 3; i++)
    this->leds_[channel][i] = value;
  this->have_led_state_ = true;

  uint8_t payload[6];
  for (uint8_t ch = 0; ch < 2; ch++) {
    for (uint8_t i = 0; i < 3; i++) {
      payload[ch * 3 + i] = this->leds_[ch][i];
      this->led_override_[ch][i] = this->leds_[ch][i];
    }
  }
  this->led_override_active_ = true;
  if (this->enqueue_(CMD_SET_LEDS, payload, 6)) {
    ESP_LOGD(TAG, "Requested light: L=%u R=%u", this->light_on(0), this->light_on(1));
  }
}

void SpacePiX4::stop_all() {
  if (!this->override_active_) {
    this->hmi_mirror_targets_[0] = this->targets_[0];
    this->hmi_mirror_targets_[1] = this->targets_[1];
  }
  this->targets_[0] = 0;
  this->targets_[1] = 0;
  if (this->enqueue_(CMD_STOP_ALL)) {
    this->override_targets_[0] = 0;
    this->override_targets_[1] = 0;
    this->override_active_ = true;
    this->schedule_forced_poll_(millis());
    ESP_LOGD(TAG, "Requested stop of all chambers");
  }
}

void SpacePiX4::clear_faults() {
  const uint8_t payload[2] = {0x00, 0xFF};  // clear status bits 0..7
  if (this->enqueue_(CMD_ACK_FAULTS, payload, 2)) {
    this->schedule_forced_poll_(millis());
    ESP_LOGD(TAG, "Requested fault acknowledge");
  }
}

void SpacePiX4::request_status() {
  // Manual refresh: enqueue immediately and cancel any pending delayed poll.
  this->forced_poll_pending_ = false;
  this->enqueue_(CMD_STATUS);
}

std::string SpacePiX4::link_text() const {
  if (this->is_online()) {
    return "online";
  }
  if (this->have_status_) {
    return "stale";
  }
  return "no data";
}

std::string SpacePiX4::status_text() const {
  if (!this->have_status_)
    return "no data";

  char buf[32];
  std::snprintf(buf, sizeof(buf), "0x%04X", this->status_bits_);
  std::string out(buf);

  if (this->status_bits_ == 0) {
    out += " OK";
    return out;
  }

  struct FaultBit {
    uint16_t mask;
    const char *label;
  };
  // Bit assignments reconstructed from the MCU status handler / debug telemetry.
  static constexpr FaultBit FAULTS[] = {
      {0x0001, "L NTC over-temp"},
      {0x0002, "R NTC over-temp"},
      {0x0004, "L PTC/heater fault"},
      {0x0008, "R PTC/heater fault"},
      {0x0010, "L lid open"},
      {0x0020, "R lid open"},
      {0x0040, "L fault (bit 6)"},
      {0x0080, "R fault (bit 7)"},
      {0x0400, "L NTC open/short"},
      {0x0800, "R NTC open/short"},
  };

  uint16_t known_mask = 0;
  for (const auto &fault : FAULTS) {
    known_mask |= fault.mask;
    if (this->status_bits_ & fault.mask) {
      out += " | ";
      out += fault.label;
    }
  }
  const uint16_t unknown = static_cast<uint16_t>(this->status_bits_ & ~known_mask);
  if (unknown != 0) {
    char extra[24];
    std::snprintf(extra, sizeof(extra), " | other 0x%04X", unknown);
    out += extra;
  }
  return out;
}

}  // namespace spacepi_x4
}  // namespace esphome
