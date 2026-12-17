#pragma once

#include "esphome/core/component.h"
#include "esphome/components/uart/uart.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/binary_sensor/binary_sensor.h"
#include "esphome/components/text_sensor/text_sensor.h"
#include "esphome/components/switch/switch.h"
#include "esphome/components/button/button.h"
#include <cstddef>
#include <atomic>
#include <memory>

#include "radar_entities.h"
#include "ld2410_handler.h"
#include "ld2450_handler.h"
#include "radar_tuner_server.h"

namespace esphome {
namespace satellite1_radar {

enum class RadarType : uint8_t {
  UNKNOWN = 0,
  NONE,
  LD2410,
  LD2450,
};

static const uint32_t DETECT_TIMEOUT_MS = 3000;

class Satellite1Radar : public Component, public uart::UARTDevice {
 public:
  float get_setup_priority() const override { return setup_priority::DATA; }
  void setup() override;
  void loop() override;
  void dump_config() override;
  bool can_proceed() override { return this->detection_complete_ || this->is_failed(); }

  RadarType get_detected_type() const { return detected_type_; }
  bool is_detection_complete() const { return detection_complete_; }
  void set_radar_type_text_sensor(text_sensor::TextSensor *sensor) { this->radar_type_text_sensor_ = sensor; }

  // --- Radar tuner server ---
  RadarTunerServer &get_tuner_server() { return tuner_server_; }
  void start_tuner();
  void stop_tuner();
  void set_ld2410_html(const uint8_t *data, size_t len) {
    ld2410_html_gz_ = data;
    ld2410_html_gz_len_ = len;
  }
  void set_ld2450_html(const uint8_t *data, size_t len) {
    ld2450_html_gz_ = data;
    ld2450_html_gz_len_ = len;
  }

  // Built-in entities, created at code generation (see __init__.py)
  void set_presence_binary_sensor(binary_sensor::BinarySensor *s) { this->entities_.presence = s; }
  void set_firmware_text_sensor(text_sensor::TextSensor *s) { this->entities_.firmware = s; }
  void set_target_state_text_sensor(text_sensor::TextSensor *s) { this->entities_.target_state = s; }
  void set_zone_1_text_sensor(text_sensor::TextSensor *s) { this->entities_.zone_state[0] = s; }
  void set_zone_2_text_sensor(text_sensor::TextSensor *s) { this->entities_.zone_state[1] = s; }
  void set_zone_3_text_sensor(text_sensor::TextSensor *s) { this->entities_.zone_state[2] = s; }
  void set_moving_distance_sensor(sensor::Sensor *s) { this->entities_.moving_distance = s; }
  void set_still_distance_sensor(sensor::Sensor *s) { this->entities_.still_distance = s; }
  void set_moving_energy_sensor(sensor::Sensor *s) { this->entities_.moving_energy = s; }
  void set_still_energy_sensor(sensor::Sensor *s) { this->entities_.still_energy = s; }
  void set_detection_distance_sensor(sensor::Sensor *s) { this->entities_.detection_distance = s; }
  void set_illuminance_sensor(sensor::Sensor *s) { this->entities_.illuminance = s; }
  void set_target_count_sensor(sensor::Sensor *s) { this->entities_.target_count = s; }
  void set_still_target_count_sensor(sensor::Sensor *s) { this->entities_.still_target_count = s; }
  void set_moving_target_count_sensor(sensor::Sensor *s) { this->entities_.moving_target_count = s; }
  void set_factory_reset_button(button::Button *b) { this->entities_.factory_reset = b; }
  void set_restart_button(button::Button *b) { this->entities_.restart = b; }
  void set_query_params_button(button::Button *b) { this->entities_.query_params = b; }
  void set_tuner_switch(Satellite1RadarTunerSwitch *s) { this->tuner_switch_ = s; }

 protected:
  void process_detection_();
  void finalize_detection_(RadarType type);
  void hide_all_entities_();
  void setup_common_entities_();

  RadarType detected_type_{RadarType::UNKNOWN};
  bool detection_started_{false};
  bool detection_complete_{false};
  bool pre_detect_recovery_pending_{false};
  uint32_t pre_detect_recovery_sent_ms_{0};
  uint32_t detect_start_ms_{0};
  static const uint32_t PRE_DETECT_RECOVERY_SETTLE_MS = 20;
  uint8_t detect_ring_buf_[4]{};
  size_t detect_ring_pos_{0};

  text_sensor::TextSensor *radar_type_text_sensor_{nullptr};

  RadarEntities entities_{};
  Satellite1RadarTunerSwitch *tuner_switch_{nullptr};

  // Protocol handlers (allocated only for detected radar type)
  std::unique_ptr<LD2410Handler> ld2410_{};
  std::unique_ptr<LD2450Handler> ld2450_{};

  RadarTunerServer tuner_server_{};
  std::atomic_bool write_config_pending_{false};
  const uint8_t *ld2410_html_gz_{nullptr};
  size_t ld2410_html_gz_len_{0};
  const uint8_t *ld2450_html_gz_{nullptr};
  size_t ld2450_html_gz_len_{0};
};

}  // namespace satellite1_radar
}  // namespace esphome
