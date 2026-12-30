#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <string>

#include "esphome/components/uart/uart_component.h"
#include "esphome/core/component.h"
#include "esphome/core/hal.h"
#include "protocol.h"

namespace esphome {
namespace spacepi_x4 {

class SpacePiX4 : public Component {
 public:
  void set_uarts(uart::UARTComponent *hmi_uart, uart::UARTComponent *mcu_uart) {
    this->hmi_uart_ = hmi_uart;
    this->mcu_uart_ = mcu_uart;
  }
  void set_relay_mcu_to_hmi(bool relay) { this->relay_mcu_to_hmi_ = relay; }
  void set_max_temp(uint8_t max_temp) { this->max_temp_ = max_temp; }

  void setup() override;
  void loop() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::DATA; }

  // ---- State for Home Assistant template entities -------------------------
  bool has_data() const { return this->have_status_; }
  bool is_online() const;
  uint8_t target(uint8_t channel) const { return channel < 2 ? this->targets_[channel] : 0; }
  float current_temp(uint8_t channel) const { return channel < 2 ? this->current_temp_[channel] : NAN; }
  float humidity(uint8_t channel) const { return channel < 2 ? this->humidity_[channel] : NAN; }
  uint16_t status_bits() const { return this->status_bits_; }
  uint8_t max_temp() const { return this->max_temp_; }

  // Chamber LED lighting (command 0x83: 3 bytes per chamber, 0xFF on / 0x00 off).
  bool has_led_state() const { return this->have_led_state_; }
  bool light_on(uint8_t channel) const {
    return channel < 2 && (this->leds_[channel][0] != 0 || this->leds_[channel][1] != 0 || this->leds_[channel][2] != 0);
  }

  // Human-readable link / fault state.
  std::string link_text() const;
  std::string status_text() const;

  // Diagnostics (frame counters).
  uint32_t hmi_frames() const { return this->hmi_frames_; }
  uint32_t mcu_frames() const { return this->mcu_frames_; }
  uint32_t injected_frames() const { return this->injected_frames_; }

  // ---- Actions callable from YAML lambdas ---------------------------------
  // channel: 0 = left, 1 = right. temp_c == 0 switches the chamber off.
  void set_target(uint8_t channel, uint8_t temp_c);
  void set_power(uint8_t channel, bool on);
  void set_light(uint8_t channel, bool on);
  void stop_all();
  void clear_faults();
  void request_status();

 protected:
  static constexpr uint32_t STATUS_POLL_INTERVAL_MS = 1000;
  static constexpr uint32_t STATUS_TIMEOUT_MS = 5000;
  static constexpr uint32_t INJECTION_GAP_MS = 4;
  static constexpr uint32_t FORCED_POLL_DELAY_MS = 120;
  static constexpr uint8_t QUEUE_SIZE = 8;

  bool enqueue_(uint8_t cmd, const uint8_t *payload = nullptr, uint8_t payload_len = 0);
  void schedule_forced_poll_(uint32_t now);
  void on_hmi_frame_(const Frame &frame);
  void on_mcu_frame_(const Frame &frame);
  void maybe_inject_(uint32_t now);
  void handle_hmi_byte_(uint8_t byte);
  bool should_drop_hmi_frame_(const Frame &frame);

  uart::UARTComponent *hmi_uart_{nullptr};
  uart::UARTComponent *mcu_uart_{nullptr};
  bool relay_mcu_to_hmi_{false};
  uint8_t max_temp_{90};

  FrameParser mcu_parser_;

  // Frame-level HMI->MCU relay buffer (lets us drop stale HMI 0x81 frames).
  uint8_t hmi_relay_buf_[FRAME_MAX_SIZE]{};
  uint8_t hmi_relay_len_{0};
  uint8_t hmi_relay_expected_{0};

  // Mirror of the display's local setpoint values (last HMI 0x81 that was
  // accepted/forwarded). While an override from Home Assistant is active, the
  // display keeps re-sending these old values; those stale frames are dropped.
  bool override_active_{false};
  uint8_t override_targets_[2]{0, 0};
  uint8_t hmi_mirror_targets_[2]{0, 0};

  // Last known LED channels (0..2 = left, 3..5 = right) from MCU cmd 0x03 / HMI cmd 0x83.
  uint8_t leds_[2][3]{{0, 0, 0}, {0, 0, 0}};
  bool have_led_state_{false};
  bool led_override_active_{false};
  uint8_t led_override_[2][3]{{0, 0, 0}, {0, 0, 0}};
  uint8_t led_mirror_[2][3]{{0, 0, 0}, {0, 0, 0}};

  std::array<Frame, QUEUE_SIZE> queue_{};
  uint8_t queue_head_{0};
  uint8_t queue_tail_{0};
  uint8_t queue_count_{0};

  bool have_status_{false};
  uint8_t targets_[2]{0, 0};         // last known setpoints, 0 = off
  uint8_t last_target_[2]{60, 60};   // last non-zero setpoint, used by set_power(true)
  float current_temp_[2]{NAN, NAN};
  float humidity_[2]{NAN, NAN};
  uint16_t status_bits_{0};

  uint32_t last_hmi_rx_ms_{0};
  uint32_t last_inject_ms_{0};
  uint32_t last_status_rx_ms_{0};
  uint32_t last_status_query_ms_{0};
  uint32_t forced_poll_at_ms_{0};
  bool forced_poll_pending_{false};

  uint32_t hmi_frames_{0};
  uint32_t mcu_frames_{0};
  uint32_t injected_frames_{0};
  bool logged_first_status_{false};
};

}  // namespace spacepi_x4
}  // namespace esphome
