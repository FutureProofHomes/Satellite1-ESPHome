#pragma once

#include "esphome/core/defines.h"
#ifdef USE_SATELLITE1_SPEAKER_EQ

#include "esphome/core/component.h"
#include "esphome/core/preferences.h"
#include "speaker_eq_protocol.h"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string_view>
#include <utility>

namespace esphome::satellite1 {

class Satellite1;

enum class EqAvailability : uint8_t { OFFLINE, UNKNOWN, UNAVAILABLE, AVAILABLE };
// In-memory only: values after BYPASS refer to the current YAML list order.
enum class Profile : size_t { NONE = 0, BYPASS = 1 };

struct EqFilter {
  uint8_t type;
  float frequency;
  float gain;
  float q;
};

struct EqProfile {
  const char *id;
  float preamp_db;
  float limiter_db;
  float attack_ms;
  float release_ms;
  const EqFilter *filters;
  uint8_t filter_count;
};

// Main-loop only: the native API action records intent; loop() owns SPI.
class SpeakerEq {
 public:
  explicit SpeakerEq(Satellite1 *satellite) : satellite_(satellite) {}
  void set_profiles(const EqProfile *profiles, size_t count) {
    this->profiles_ = profiles;
    this->profile_count_ = count;
  }
  void setup();
  void loop();

  // The native API explicitly targets the speaker; the select targets the committed output.
  bool select_profile(std::string_view profile_id);
  void set_active_outputs(bool speaker, bool line_out);
  void select_option(size_t index);
  std::optional<size_t> option_index(Profile profile) const;
  EqAvailability availability() const;
  Profile confirmed_profile() const;

  template<typename F> void add_on_confirmed_profile_callback(F &&callback) {
    this->confirmed_profile_callback_.add(std::forward<F>(callback));
  }

 protected:
  struct OutputProfile {
    ESPPreferenceObject preference;
    Profile saved{Profile::BYPASS};
    Profile requested{Profile::BYPASS};
    Profile resident{Profile::NONE};
    bool rewrite_saved{false};
    bool awaiting_fresh_result{false};
    uint8_t write_attempts{0};
    bool stopped{false};
  };
  OutputProfile &output_(uint8_t slot) { return this->outputs_[slot - 1]; }
  bool select_profile_(uint8_t slot, Profile profile);
  Profile find_profile_id_(std::string_view id) const;
  const EqProfile *find_profile_(Profile profile) const;
  const char *profile_id_(Profile profile) const;
  bool read_info_(eq::Info &info);
  bool reconcile_slot_(uint8_t slot, const eq::Info &info);
  bool read_slot_(eq::Slot &readback);
  void write_routing_(uint8_t slot, bool enabled, uint32_t bank_sequence);
  void write_command_(uint8_t slot, uint8_t command, uint8_t *payload, uint8_t length, const char *operation);
  void save_profile_(OutputProfile &output);
  void confirm_(uint8_t slot);
  void set_confirmed_profile_(Profile profile);
  void retry_(const char *operation, bool clear_selection = true);
  void unavailable_();
  void reset_connection_();

  Satellite1 *satellite_;
  const EqProfile *profiles_{nullptr};
  size_t profile_count_{0};
  EqAvailability availability_{EqAvailability::UNKNOWN};
  std::array<OutputProfile, 2> outputs_;
  // Configurations without a DAC proxy retain the speaker-only behavior.
  uint8_t active_slot_{eq::SPEAKER_SLOT};
  uint8_t writing_slot_{0};
  uint8_t readback_slot_{0};
  Profile confirmed_{Profile::NONE};
  CallbackManager<void(Profile)> confirmed_profile_callback_;
  struct PendingRouting {
    uint32_t previous_bank_sequence;
    uint8_t slot;
    bool enabled;
  };
  std::optional<PendingRouting> pending_routing_;
  bool audio_was_available_{false};
  bool retrying_{false};
  uint32_t last_poll_{0};
  uint32_t poll_delay_{0};
};

}  // namespace esphome::satellite1

#endif  // USE_SATELLITE1_SPEAKER_EQ
