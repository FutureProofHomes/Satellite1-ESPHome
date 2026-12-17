#pragma once

#include "esphome/components/binary_sensor/binary_sensor.h"
#include "esphome/components/button/button.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/switch/switch.h"
#include "esphome/components/text_sensor/text_sensor.h"
#include <functional>

namespace esphome {
namespace satellite1_radar {

/// Entities of both radar models, created at code generation.
/// The parent hides all of them once detection completes; each handler then shows the ones it uses.
struct RadarEntities {
  static constexpr size_t NUM_ZONES = 3;

  // Common
  binary_sensor::BinarySensor *presence{nullptr};
  text_sensor::TextSensor *firmware{nullptr};
  text_sensor::TextSensor *target_state{nullptr};
  button::Button *factory_reset{nullptr};
  button::Button *restart{nullptr};

  // LD2410
  sensor::Sensor *moving_distance{nullptr};
  sensor::Sensor *still_distance{nullptr};
  sensor::Sensor *moving_energy{nullptr};
  sensor::Sensor *still_energy{nullptr};
  sensor::Sensor *detection_distance{nullptr};
  sensor::Sensor *illuminance{nullptr};
  button::Button *query_params{nullptr};

  // LD2450
  sensor::Sensor *target_count{nullptr};
  sensor::Sensor *still_target_count{nullptr};
  sensor::Sensor *moving_target_count{nullptr};
  text_sensor::TextSensor *zone_state[NUM_ZONES]{};
};

/// Shows a built-in entity and returns it, or returns nullptr when it was not created.
template<typename T> T *use_radar_entity(T *entity) {
  if (entity != nullptr)
    entity->set_internal(false);
  return entity;
}

/// Hides a built-in entity the detected radar does not use. Must run before setup completes.
inline void hide_radar_entity(EntityBase *entity) {
  if (entity != nullptr)
    entity->set_internal(true);
}

class Satellite1RadarTunerSwitch : public switch_::Switch {
 public:
  void set_write_callback(std::function<void(bool)> callback) { write_callback_ = std::move(callback); }

 protected:
  void write_state(bool state) override;
  std::function<void(bool)> write_callback_{};
};

class Satellite1RadarButton : public button::Button {
 protected:
  void press_action() override {}
};

}  // namespace satellite1_radar
}  // namespace esphome
