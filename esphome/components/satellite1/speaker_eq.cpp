#include "speaker_eq.h"

#ifdef USE_SATELLITE1_SPEAKER_EQ

#include "satellite1.h"
#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"

#include <array>
#include <cmath>
#include <cstring>
#include <limits>

namespace esphome::satellite1 {

static const char *const TAG = "satellite1.speaker_eq";
static constexpr uint32_t RECONCILE_MS = 500;
static constexpr uint32_t RETRY_MS = 1000;
static constexpr uint32_t HEARTBEAT_MS = 10000;
static constexpr uint8_t MAX_SLOT_WRITE_ATTEMPTS = 3;
// Includes the terminator; speaker_eq.py enforces the corresponding YAML limit.
using SavedProfileId = std::array<char, 64>;
static constexpr size_t FIRST_PRESET = static_cast<size_t>(Profile::BYPASS) + 1;

// Only the fixed IDs can be recovered unambiguously from the old numeric formats.
static const char *legacy_profile_id(uint32_t key) {
  switch (key) {
    case 1:
      return "bypass";
    case 2:
      return "sat1_2_smart_speaker";
    case 3:
      return "sat1_1_smart_speaker";
    default:
      return "";
  }
}

const EqProfile *SpeakerEq::find_profile_(Profile profile) const {
  const auto value = static_cast<size_t>(profile);
  if (value < FIRST_PRESET || value - FIRST_PRESET >= this->profile_count_)
    return nullptr;
  return &this->profiles_[value - FIRST_PRESET];
}

Profile SpeakerEq::find_profile_id_(std::string_view id) const {
  if (id == "bypass")
    return Profile::BYPASS;
  for (size_t i = 0; i < this->profile_count_; ++i) {
    if (id == this->profiles_[i].id)
      return static_cast<Profile>(FIRST_PRESET + i);
  }
  return Profile::NONE;
}

const char *SpeakerEq::profile_id_(Profile profile) const {
  if (profile == Profile::BYPASS)
    return "bypass";
  const auto *definition = this->find_profile_(profile);
  return definition != nullptr ? definition->id : nullptr;
}

std::optional<size_t> SpeakerEq::option_index(Profile profile) const {
  if (profile == Profile::BYPASS)
    return 0;
  const auto *definition = this->find_profile_(profile);
  if (definition == nullptr)
    return {};
  return static_cast<size_t>(definition - this->profiles_) + 1;
}

void SpeakerEq::select_option(size_t index) {
  if (this->active_slot_ == 0)
    return;
  if (index == 0)
    this->select_profile_(this->active_slot_, Profile::BYPASS);
  else if (index <= this->profile_count_)
    this->select_profile_(this->active_slot_, static_cast<Profile>(FIRST_PRESET + index - 1));
}

void SpeakerEq::set_active_outputs(bool speaker, bool line_out) {
  const uint8_t slot = speaker ? eq::SPEAKER_SLOT : (line_out ? eq::LINE_OUT_SLOT : 0);
  if (slot == this->active_slot_)
    return;
  this->active_slot_ = slot;
  this->poll_delay_ = 0;
  this->set_confirmed_profile_(Profile::NONE);
}

static uint32_t read_u32(const uint8_t *bytes) {
  return uint32_t{bytes[0]} | (uint32_t{bytes[1]} << 8) | (uint32_t{bytes[2]} << 16) | (uint32_t{bytes[3]} << 24);
}

static float read_float(const uint8_t *bytes) {
  const uint32_t bits = read_u32(bytes);
  float value;
  memcpy(&value, &bits, sizeof(value));
  return value;
}

static void put_float(uint8_t *bytes, float value) {
  static_assert(sizeof(float) == sizeof(uint32_t) && std::numeric_limits<float>::is_iec559);
  uint32_t bits;
  memcpy(&bits, &value, sizeof(bits));
  for (uint8_t i = 0; i < sizeof(bits); ++i)
    bytes[i] = static_cast<uint8_t>(bits >> (8 * i));
}

static eq::Slot make_slot(uint8_t output_slot, const EqProfile &profile) {
  eq::Slot slot{};
  slot[0] = output_slot;
  put_float(&slot[1], profile.preamp_db);
  put_float(&slot[5], profile.limiter_db);
  put_float(&slot[9], profile.attack_ms);
  put_float(&slot[13], profile.release_ms);
  slot[17] = profile.filter_count;
  for (size_t i = 0; i < profile.filter_count; ++i) {
    uint8_t *record = &slot[eq::SLOT_HEADER_BYTES + i * eq::FILTER_RECORD_BYTES];
    const auto &filter = profile.filters[i];
    record[0] = filter.type;
    record[1] = 1;  // Enabled.
    put_float(&record[2], filter.frequency);
    put_float(&record[6], filter.gain);
    put_float(&record[10], filter.q);
  }
  return slot;
}

void SpeakerEq::setup() {
  if (this->profile_count_ == 0)
    return;
  auto &speaker = this->output_(eq::SPEAKER_SLOT);
  auto &line_out = this->output_(eq::LINE_OUT_SLOT);
  // The original stable-ID preference already represents the speaker selection.
  speaker.preference =
      global_preferences->make_preference<SavedProfileId>(fnv1_hash("satellite1.speaker_eq.profile.v3"));
  line_out.preference =
      global_preferences->make_preference<SavedProfileId>(fnv1_hash("satellite1.speaker_eq.line_out.v1"));
  const auto decode_id = [this](const SavedProfileId &id) {
    const auto *end = static_cast<const char *>(memchr(id.data(), '\0', id.size()));
    return end != nullptr ? this->find_profile_id_(std::string_view(id.data(), end - id.data())) : Profile::NONE;
  };
  SavedProfileId saved_id{};
  Profile stored = Profile::NONE;
  if (speaker.preference.load(&saved_id)) {
    stored = decode_id(saved_id);
    speaker.rewrite_saved = stored == Profile::NONE;
  } else {
    auto legacy_v2 = global_preferences->make_preference<uint32_t>(fnv1_hash("satellite1.speaker_eq.profile.v2"));
    auto legacy_v1 = global_preferences->make_preference<uint8_t>(fnv1_hash("satellite1.speaker_eq.profile.v1"));
    uint32_t key;
    uint8_t old_key;
    if (legacy_v2.load(&key)) {
      stored = this->find_profile_id_(legacy_profile_id(key));
      speaker.rewrite_saved = true;
    } else if (legacy_v1.load(&old_key)) {
      stored = this->find_profile_id_(legacy_profile_id(old_key));
      speaker.rewrite_saved = true;
    }
  }
  if (stored != Profile::NONE)
    speaker.saved = speaker.requested = stored;
  saved_id = {};
  if (line_out.preference.load(&saved_id)) {
    stored = decode_id(saved_id);
    if (stored != Profile::NONE)
      line_out.saved = line_out.requested = stored;
    else
      line_out.rewrite_saved = true;
  }
  this->audio_was_available_ = this->satellite_->audio_available();
  this->satellite_->add_on_audio_availability_callback([this]() { this->reset_connection_(); });
}

EqAvailability SpeakerEq::availability() const {
  return this->satellite_->audio_available() ? this->availability_ : EqAvailability::OFFLINE;
}

Profile SpeakerEq::confirmed_profile() const {
  return this->availability() == EqAvailability::AVAILABLE ? this->confirmed_ : Profile::NONE;
}

bool SpeakerEq::select_profile(std::string_view id) {
  const auto profile = this->find_profile_id_(id);
  if (profile != Profile::NONE)
    return this->select_profile_(eq::SPEAKER_SLOT, profile);
  ESP_LOGW(TAG, "Unknown speaker EQ profile ID");
  return false;
}

bool SpeakerEq::select_profile_(uint8_t slot, Profile profile) {
  if (this->availability() == EqAvailability::UNAVAILABLE) {
    ESP_LOGW(TAG, "Speaker EQ is unavailable on this XMOS firmware");
    return false;
  }
  auto &output = this->output_(slot);
  if (output.requested == profile && !output.stopped)
    return true;
  if (this->confirmed_ != Profile::NONE || output.stopped)
    this->poll_delay_ = 0;
  output.requested = profile;
  output.awaiting_fresh_result = false;
  output.write_attempts = 0;
  output.stopped = false;
  if (slot == this->active_slot_)
    this->set_confirmed_profile_(Profile::NONE);
  return true;
}

void SpeakerEq::reset_connection_() {
  const bool audio_available = this->satellite_->audio_available();
  if (audio_available == this->audio_was_available_)
    return;
  this->audio_was_available_ = audio_available;
  for (auto &output : this->outputs_) {
    if (!audio_available)
      output.requested = output.saved;
    output.resident = Profile::NONE;
    output.awaiting_fresh_result = false;
    output.write_attempts = 0;
    output.stopped = false;
  }
  this->availability_ = EqAvailability::UNKNOWN;
  this->pending_routing_.reset();
  this->writing_slot_ = 0;
  this->readback_slot_ = 0;
  this->retrying_ = false;
  this->poll_delay_ = 0;
  this->set_confirmed_profile_(Profile::NONE);
}

void SpeakerEq::unavailable_() {
  ESP_LOGI(TAG, "Speaker EQ API 1.0 is unavailable on this XMOS firmware");
  this->availability_ = EqAvailability::UNAVAILABLE;
  this->set_confirmed_profile_(Profile::NONE);
}

void SpeakerEq::retry_(const char *operation, bool clear_selection) {
  if (!this->retrying_)
    ESP_LOGW(TAG, "Speaker EQ %s unconfirmed; retrying", operation);
  this->retrying_ = true;
  this->poll_delay_ = RETRY_MS;
  if (clear_selection)
    this->set_confirmed_profile_(Profile::NONE);
}

bool SpeakerEq::read_info_(eq::Info &info) {
  uint8_t bytes[eq::INFO_BYTES]{};
  const auto result =
      this->satellite_->transfer_result(eq::RESID, eq::CMD_GET_INFO | CONTROL_CMD_READ_BIT, bytes, sizeof(bytes));
  if (!result.ok()) {
    using namespace satellite1::DC_RET_STATUS;
    if (result.controller_status == BAD_COMMAND || result.controller_status == BAD_RESOURCE ||
        result.controller_status == WRONG_COMMAND)
      this->unavailable_();
    else
      this->retry_("capability/routing read");
    return false;
  }

  if (bytes[0] != 1 || bytes[1] != 0 || bytes[2] != eq::MAX_FILTERS || bytes[3] < eq::MAX_SECTIONS ||
      read_u32(&bytes[4]) != 48000) {
    this->unavailable_();
    return false;
  }
  if (bytes[8] > 1 || bytes[9] > eq::LINE_OUT_SLOT || bytes[10] > eq::BYPASS_OVERLOAD || bytes[11] > 1 ||
      bytes[12] > eq::SLOT_PENDING || bytes[13] > eq::SLOT_PENDING || bytes[14] > eq::MAX_SECTIONS ||
      bytes[15] > eq::MAX_SECTIONS || !std::isfinite(read_float(&bytes[16])) ||
      !std::isfinite(read_float(&bytes[20])) || !std::isfinite(read_float(&bytes[24])) ||
      !std::isfinite(read_float(&bytes[28]))) {
    this->retry_("info read");
    return false;
  }
  if (this->availability_ != EqAvailability::AVAILABLE) {
    ESP_LOGI(TAG, "XMOS speaker EQ API 1.0 available");
    this->retrying_ = false;
  }
  this->availability_ = EqAvailability::AVAILABLE;
  info = {bytes[8] != 0, bytes[9], bytes[10], bytes[11] != 0, {bytes[12], bytes[13]}, read_u32(&bytes[36])};
  return true;
}

void SpeakerEq::write_routing_(uint8_t slot, bool enabled, uint32_t bank_sequence) {
  // An unacknowledged write can still have reached XMOS.
  this->pending_routing_ = PendingRouting{bank_sequence, slot, enabled};
  uint8_t routing[] = {static_cast<uint8_t>(enabled), slot};
  this->write_command_(this->active_slot_, eq::CMD_SET_ROUTING, routing, sizeof(routing), "routing write");
}

void SpeakerEq::write_command_(uint8_t slot, uint8_t command, uint8_t *payload, uint8_t length, const char *operation) {
  const auto result = this->satellite_->write_with_status(eq::RESID, command, payload, length);
  if (!this->retrying_ && result.last_command_status)
    ESP_LOGD(TAG, "XMOS global status after speaker EQ %s: %u", operation, *result.last_command_status);
  if (result.last_command_status != DC_RET_STATUS::CMD_SUCCESS)
    this->retry_(operation, slot == this->active_slot_);
}

void SpeakerEq::save_profile_(OutputProfile &output) {
  if (output.requested != output.saved || output.rewrite_saved) {
    const std::string_view id(this->profile_id_(output.requested));
    SavedProfileId stored{};
    id.copy(stored.data(), stored.size() - 1);
    if (id.size() < stored.size() && output.preference.save(&stored)) {
      output.saved = output.requested;
      output.rewrite_saved = false;
    } else {
      ESP_LOGW(TAG, "Could not save confirmed speaker EQ profile");
    }
  }
}

void SpeakerEq::confirm_(uint8_t slot) {
  auto &output = this->output_(slot);
  if (this->confirmed_ != output.requested)
    ESP_LOGI(TAG, "XMOS EQ slot %u profile confirmed: %s", slot, this->profile_id_(output.requested));
  this->save_profile_(output);
  this->set_confirmed_profile_(output.requested);
}

void SpeakerEq::set_confirmed_profile_(Profile profile) {
  if (this->confirmed_ == profile)
    return;
  this->confirmed_ = profile;
  this->confirmed_profile_callback_.call(profile);
}

bool SpeakerEq::read_slot_(eq::Slot &readback) {
  const auto result = this->satellite_->transfer_result(eq::RESID, eq::CMD_GET_SLOT | CONTROL_CMD_READ_BIT,
                                                        readback.data(), readback.size());
  if (result.ok())
    this->readback_slot_ = readback[0] <= eq::LINE_OUT_SLOT ? readback[0] : 0;
  return result.ok();
}

bool SpeakerEq::reconcile_slot_(uint8_t slot, const eq::Info &info) {
  auto &output = this->output_(slot);
  const bool active = slot == this->active_slot_;
  const auto status = info.slot_status[slot - 1];
  if (status == eq::SLOT_PENDING) {
    if (output.write_attempts != 0)
      output.awaiting_fresh_result = true;
    if (active)
      this->set_confirmed_profile_(Profile::NONE);
    return false;
  }

  const bool writing = this->writing_slot_ == slot;
  const auto profile = output.requested;
  const auto *definition = this->find_profile_(profile);
  // A verified bank remains usable after a write to the other slot replaces GET_SLOT's view.
  if (!writing && status == eq::SLOT_OK && output.resident == profile && this->readback_slot_ != 0 &&
      this->readback_slot_ != slot)
    return true;

  eq::Slot readback{};
  if ((writing || status != eq::SLOT_EMPTY) && !this->read_slot_(readback)) {
    this->retry_("slot readback", active);
    return false;
  }
  this->writing_slot_ = 0;
  if (definition == nullptr)
    return true;  // A Bypass request superseded the outstanding write.

  auto expected = make_slot(slot, *definition);
  if (readback == expected && status == eq::SLOT_OK) {
    output.resident = profile;
    output.awaiting_fresh_result = false;
    output.write_attempts = 0;
    return true;
  }

  output.resident = Profile::NONE;
  if (active)
    this->set_confirmed_profile_(Profile::NONE);
  const bool matching_rejection = readback == expected && status == eq::SLOT_REJECTED_HEADROOM;
  // Global status and design counts cannot distinguish a dropped write from an old rejection.
  if (matching_rejection && output.awaiting_fresh_result) {
    output.stopped = true;
    ESP_LOGW(TAG, "XMOS rejected slot %u profile %s on headroom; select it again to retry", slot, definition->id);
    return false;
  }
  if (output.write_attempts >= MAX_SLOT_WRITE_ATTEMPTS) {
    output.stopped = true;
    ESP_LOGW(TAG, "XMOS slot %u write for %s unconfirmed after %u attempts; select it again to retry", slot,
             definition->id, output.write_attempts);
    return false;
  }
  // Do not replace a routed slot or play the previous output's EQ while preparing the active one.
  if (info.enabled && (info.slot == slot || active)) {
    this->write_routing_(slot, false, info.bank_sequence);
    return false;
  }
  ++output.write_attempts;
  output.awaiting_fresh_result = !matching_rejection;
  this->writing_slot_ = slot;
  this->readback_slot_ = 0;
  this->write_command_(slot, eq::CMD_SET_SLOT, expected.data(), expected.size(), "slot write");
  return false;
}

void SpeakerEq::loop() {
  if (this->profile_count_ == 0 || !this->satellite_->audio_available() ||
      this->availability_ == EqAvailability::UNAVAILABLE)
    return;
  const uint8_t active = this->active_slot_;
  const uint8_t inactive = active == eq::SPEAKER_SLOT ? eq::LINE_OUT_SLOT : eq::SPEAKER_SLOT;
  auto &background = this->output_(inactive);
  const auto needs_restore = [](const OutputProfile &output) {
    return !output.stopped && (output.requested != output.saved || output.rewrite_saved ||
                               (output.requested != Profile::BYPASS && output.requested != output.resident));
  };
  if (active != 0 && this->output_(active).stopped && this->poll_delay_ != 0 && !needs_restore(background) &&
      this->writing_slot_ == 0 && !this->pending_routing_)
    return;
  const uint32_t now = millis();
  if (now - this->last_poll_ < this->poll_delay_)
    return;
  this->last_poll_ = now;
  this->poll_delay_ = RECONCILE_MS;

  eq::Info info{};
  if (!this->read_info_(info))
    return;
  if (this->pending_routing_) {
    // GET_INFO can see the new routing before the design task publishes its bank.
    // The audio-frame bypass reason can lag publication indefinitely while idle.
    const auto &pending = *this->pending_routing_;
    const bool routing_visible = info.enabled == pending.enabled && info.slot == pending.slot;
    if (routing_visible && info.bank_sequence == pending.previous_bank_sequence)
      return;
    // If the route is not visible, reconcile the observed state and retry if needed.
    this->pending_routing_.reset();
  }
  for (uint8_t slot : {eq::SPEAKER_SLOT, eq::LINE_OUT_SLOT}) {
    if (info.slot_status[slot - 1] != eq::SLOT_OK)
      this->output_(slot).resident = Profile::NONE;
  }

  // GET_SLOT cannot address a slot: finish the outstanding readback before another SET_SLOT.
  const uint8_t writing = this->writing_slot_;
  if (writing != 0) {
    if (info.enabled && info.slot != active) {
      // The DAC changed while a slot was being designed. Don't keep playing the old route.
      this->write_routing_(active != 0 ? active : info.slot, false, info.bank_sequence);
      return;
    }
    if (!this->reconcile_slot_(writing, info))
      return;
    if (writing != active)
      this->save_profile_(this->output_(writing));
  }

  auto *output = active != 0 ? &this->output_(active) : nullptr;
  if (output == nullptr || output->requested == Profile::BYPASS || output->stopped) {
    if (info.enabled) {
      this->set_confirmed_profile_(Profile::NONE);
      this->write_routing_(active != 0 ? active : info.slot, false, info.bank_sequence);
      return;
    }
    if (output != nullptr && !output->stopped)
      this->confirm_(active);
  } else {
    if (writing != active && !this->reconcile_slot_(active, info))
      return;
    if (!info.enabled || info.slot != active) {
      this->set_confirmed_profile_(Profile::NONE);
      this->write_routing_(active, true, info.bank_sequence);
      return;
    }
    if (info.bypass == eq::BYPASS_OVERLOAD) {
      this->retry_("active routing");
      return;
    }
    if (info.limiter_required && this->confirmed_ != output->requested)
      ESP_LOGW(TAG, "XMOS reports %s requires limiting", this->profile_id_(output->requested));
    this->confirm_(active);
  }

  // An inactive preset can be restored without routing it through the shared stream.
  for (uint8_t slot : {eq::SPEAKER_SLOT, eq::LINE_OUT_SLOT}) {
    auto &profile = this->output_(slot);
    if (slot != active && needs_restore(profile)) {
      if (profile.requested != Profile::BYPASS && !this->reconcile_slot_(slot, info))
        return;
      this->save_profile_(profile);
    }
  }
  this->retrying_ = false;
  this->poll_delay_ = HEARTBEAT_MS;
}

}  // namespace esphome::satellite1

#endif  // USE_SATELLITE1_SPEAKER_EQ
