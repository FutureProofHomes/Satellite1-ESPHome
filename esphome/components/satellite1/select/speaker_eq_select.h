#pragma once

#include "../speaker_eq.h"
#include "esphome/components/select/select.h"
#include "esphome/core/component.h"

#include <cstddef>

namespace esphome::satellite1 {

class SpeakerEqSelect : public select::Select, public Component {
 public:
  void set_speaker_eq(SpeakerEq *speaker_eq) { this->speaker_eq_ = speaker_eq; }
  void setup() override;

 protected:
  void control(size_t index) override;
  void publish_profile_(Profile profile);

  SpeakerEq *speaker_eq_{nullptr};
};

}  // namespace esphome::satellite1
