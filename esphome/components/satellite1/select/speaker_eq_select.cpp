#include "speaker_eq_select.h"

#include "esphome/core/controller_registry.h"

namespace esphome::satellite1 {

void SpeakerEqSelect::setup() {
  this->speaker_eq_->add_on_confirmed_profile_callback([this](Profile profile) { this->publish_profile_(profile); });
  this->publish_profile_(this->speaker_eq_->confirmed_profile());
}

void SpeakerEqSelect::control(size_t index) { this->speaker_eq_->select_option(index); }

void SpeakerEqSelect::publish_profile_(Profile profile) {
  if (const auto index = this->speaker_eq_->option_index(profile)) {
    this->publish_state(*index);
    return;
  }
  if (this->has_state()) {
    this->set_has_state(false);
#ifdef USE_CONTROLLER_REGISTRY
    ControllerRegistry::notify_select_update(this);
#endif
  }
}

}  // namespace esphome::satellite1
