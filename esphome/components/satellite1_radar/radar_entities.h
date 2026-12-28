#pragma once

#include "esphome/components/binary_sensor/binary_sensor.h"
#include "esphome/components/button/button.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/switch/switch.h"
#include "esphome/components/text_sensor/text_sensor.h"
#include "esphome/core/helpers.h"
#include <algorithm>
#include <functional>

namespace esphome {
namespace satellite1_radar {

/// Entities of both radar models, created at code generation.
/// Each handler marks the ones it uses; the parent hides the rest once detection completes.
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

  /// Marks an entity as used by the detected radar and returns it (nullptr when it was not created).
  template<typename T> T *use(T *entity) {
    if (entity != nullptr)
      this->used_.push_back(entity);
    return entity;
  }

  /// Hides an entity the detected radar does not use. Used ones keep the `internal` value from YAML.
  /// Must run before setup completes.
  void hide_if_unused(EntityBase *entity) const {
    if (entity != nullptr && std::find(this->used_.begin(), this->used_.end(), entity) == this->used_.end())
      entity->set_internal(true);
  }

 protected:
  static constexpr size_t MAX_ENTITIES = 16 + NUM_ZONES;  // all entities above plus the tuner switch
  StaticVector<const EntityBase *, MAX_ENTITIES> used_;
};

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
