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
  if (index == 0)
    this->select_profile_(Profile::BYPASS);
  else if (index <= this->profile_count_)
    this->select_profile_(static_cast<Profile>(FIRST_PRESET + index - 1));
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

static eq::Slot make_speaker_slot(const EqProfile &profile) {
  eq::Slot slot{};
  slot[0] = eq::SPEAKER_SLOT;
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
  this->profile_pref_ =
      global_preferences->make_preference<SavedProfileId>(fnv1_hash("satellite1.speaker_eq.profile.v3"));
  Profile stored = Profile::NONE;
  SavedProfileId stored_id{};
  if (this->profile_pref_.load(&stored_id)) {
    const auto *end = static_cast<const char *>(memchr(stored_id.data(), '\0', stored_id.size()));
    if (end != nullptr)
      stored = this->find_profile_id_(std::string_view(stored_id.data(), end - stored_id.data()));
    this->rewrite_saved_profile_ = stored == Profile::NONE;
  } else {
    auto legacy_v2 = global_preferences->make_preference<uint32_t>(fnv1_hash("satellite1.speaker_eq.profile.v2"));
    auto legacy_v1 = global_preferences->make_preference<uint8_t>(fnv1_hash("satellite1.speaker_eq.profile.v1"));
    uint32_t key;
    uint8_t old_key;
    if (legacy_v2.load(&key)) {
      stored = this->find_profile_id_(legacy_profile_id(key));
      this->rewrite_saved_profile_ = true;
    } else if (legacy_v1.load(&old_key)) {
      stored = this->find_profile_id_(legacy_profile_id(old_key));
      this->rewrite_saved_profile_ = true;
    }
  }
  if (stored != Profile::NONE) {
    this->saved_profile_ = stored;
    this->requested_ = stored;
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
    return this->select_profile_(profile);
  ESP_LOGW(TAG, "Unknown speaker EQ profile ID");
  return false;
}

bool SpeakerEq::select_profile_(Profile profile) {
  if (this->availability() == EqAvailability::UNAVAILABLE) {
    ESP_LOGW(TAG, "Speaker EQ is unavailable on this XMOS firmware");
    return false;
  }
  if (this->requested_ == profile && !this->slot_apply_stopped_)
    return true;
  if (this->confirmed_ != Profile::NONE || this->slot_apply_stopped_)
    this->poll_delay_ = 0;
  this->requested_ = profile;
  this->awaiting_fresh_slot_result_ = false;
  this->slot_write_attempts_ = 0;
  this->slot_apply_stopped_ = false;
  this->set_confirmed_profile_(Profile::NONE);
  return true;
}

void SpeakerEq::reset_connection_() {
  const bool audio_available = this->satellite_->audio_available();
  if (audio_available == this->audio_was_available_)
    return;
  this->audio_was_available_ = audio_available;
  if (!audio_available)
    this->requested_ = this->saved_profile_;
  this->availability_ = EqAvailability::UNKNOWN;
  this->pending_routing_.reset();
  this->awaiting_fresh_slot_result_ = false;
  this->slot_write_attempts_ = 0;
  this->slot_apply_stopped_ = false;
  this->retrying_ = false;
  this->poll_delay_ = 0;
  this->set_confirmed_profile_(Profile::NONE);
}

void SpeakerEq::unavailable_() {
  ESP_LOGI(TAG, "Speaker EQ API 1.0 is unavailable on this XMOS firmware");
  this->availability_ = EqAvailability::UNAVAILABLE;
  this->set_confirmed_profile_(Profile::NONE);
}

void SpeakerEq::retry_(const char *operation) {
  if (!this->retrying_)
    ESP_LOGW(TAG, "Speaker EQ %s unconfirmed; retrying", operation);
  this->retrying_ = true;
  this->poll_delay_ = RETRY_MS;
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
  info = {bytes[8] != 0, bytes[9], bytes[10], bytes[11] != 0, bytes[12], read_u32(&bytes[36])};
  return true;
}

void SpeakerEq::write_routing_(bool enabled, uint32_t bank_sequence) {
  // An unacknowledged write can still have reached XMOS.
  this->pending_routing_ = PendingRouting{bank_sequence, enabled};
  uint8_t routing[] = {static_cast<uint8_t>(enabled), eq::SPEAKER_SLOT};
  this->write_command_(eq::CMD_SET_ROUTING, routing, sizeof(routing), "routing write");
}

void SpeakerEq::write_command_(uint8_t command, uint8_t *payload, uint8_t length, const char *operation) {
  const auto result = this->satellite_->write_with_status(eq::RESID, command, payload, length);
  if (!this->retrying_ && result.last_command_status)
    ESP_LOGD(TAG, "XMOS global status after speaker EQ %s: %u", operation, *result.last_command_status);
  if (result.last_command_status != DC_RET_STATUS::CMD_SUCCESS)
    this->retry_(operation);
}

void SpeakerEq::confirm_(Profile profile) {
  if (this->confirmed_ != profile)
    ESP_LOGI(TAG, "XMOS speaker EQ profile confirmed: %s", this->profile_id_(profile));
  this->retrying_ = false;
  this->poll_delay_ = HEARTBEAT_MS;
  this->awaiting_fresh_slot_result_ = false;
  this->slot_write_attempts_ = 0;
  if (profile != this->saved_profile_ || this->rewrite_saved_profile_) {
    const std::string_view id(this->profile_id_(profile));
    SavedProfileId stored{};
    id.copy(stored.data(), stored.size() - 1);
    if (id.size() < stored.size() && this->profile_pref_.save(&stored)) {
      this->saved_profile_ = profile;
      this->rewrite_saved_profile_ = false;
    } else {
      ESP_LOGW(TAG, "Could not save confirmed speaker EQ profile");
    }
  }
  this->set_confirmed_profile_(profile);
}

void SpeakerEq::set_confirmed_profile_(Profile profile) {
  if (this->confirmed_ == profile)
    return;
  this->confirmed_ = profile;
  this->confirmed_profile_callback_.call(profile);
}

void SpeakerEq::reconcile_speaker_profile_(const eq::Info &info) {
  if (info.speaker_status == eq::SLOT_PENDING) {
    if (this->slot_write_attempts_ != 0)
      this->awaiting_fresh_slot_result_ = true;
    this->set_confirmed_profile_(Profile::NONE);
    return;
  }

  const Profile profile = this->requested_;
  const auto &definition = *this->find_profile_(profile);
  auto speaker_slot = make_speaker_slot(definition);
  bool matching_rejection = false;
  if (info.speaker_status != eq::SLOT_EMPTY) {
    eq::Slot readback{};
    // GET_SLOT returns the most recently written slot, including its slot ID.
    const auto result = this->satellite_->transfer_result(eq::RESID, eq::CMD_GET_SLOT | CONTROL_CMD_READ_BIT,
                                                          readback.data(), readback.size());
    if (!result.ok()) {
      this->retry_("slot readback");
      return;
    }
    if (readback == speaker_slot && info.speaker_status == eq::SLOT_OK) {
      this->awaiting_fresh_slot_result_ = false;
      if (!info.enabled || info.slot != eq::SPEAKER_SLOT) {
        this->set_confirmed_profile_(Profile::NONE);
        this->write_routing_(true, info.bank_sequence);
        return;
      }
      if (info.bypass == eq::BYPASS_OVERLOAD) {
        this->retry_("speaker routing");
        return;
      }
      if (info.limiter_required && this->confirmed_ != profile)
        ESP_LOGW(TAG, "XMOS reports %s requires limiting", definition.id);
      this->confirm_(profile);
      return;
    }
    matching_rejection = readback == speaker_slot && info.speaker_status == eq::SLOT_REJECTED_HEADROOM;
    // Neither the global command status nor the global design count can
    // distinguish a dropped retry from the same old rejection.
    if (matching_rejection && this->awaiting_fresh_slot_result_) {
      this->slot_apply_stopped_ = true;
      this->set_confirmed_profile_(Profile::NONE);
      ESP_LOGW(TAG, "XMOS rejected %s on headroom; select a profile again to retry", definition.id);
      return;
    }
    ESP_LOGD(TAG, "Unexpected speaker EQ slot readback (slot %u, design status %u)", readback[0], info.speaker_status);
  }

  this->set_confirmed_profile_(Profile::NONE);
  if (this->slot_write_attempts_ >= MAX_SLOT_WRITE_ATTEMPTS) {
    this->slot_apply_stopped_ = true;
    ESP_LOGW(TAG, "XMOS slot write for %s unconfirmed after %u attempts; select a profile again to retry",
             definition.id, this->slot_write_attempts_);
    return;
  }
  // Do not update the slot XMOS is currently routing through. First confirm bypass.
  if (info.enabled && info.slot == eq::SPEAKER_SLOT) {
    this->write_routing_(false, info.bank_sequence);
    return;
  }
  ++this->slot_write_attempts_;
  this->awaiting_fresh_slot_result_ = !matching_rejection;
  this->write_command_(eq::CMD_SET_SLOT, speaker_slot.data(), speaker_slot.size(), "slot write");
}

void SpeakerEq::loop() {
  if (this->profile_count_ == 0 || !this->satellite_->audio_available() ||
      this->availability_ == EqAvailability::UNAVAILABLE || this->slot_apply_stopped_)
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
    const bool routing_visible = info.enabled == pending.enabled && info.slot == eq::SPEAKER_SLOT;
    if (routing_visible && info.bank_sequence == pending.previous_bank_sequence)
      return;
    // If the route is not visible, reconcile the observed state and retry if needed.
    this->pending_routing_.reset();
  }
  if (this->requested_ == Profile::BYPASS) {
    if (info.enabled) {
      this->set_confirmed_profile_(Profile::NONE);
      this->write_routing_(false, info.bank_sequence);
    } else {
      this->confirm_(Profile::BYPASS);
    }
  } else {
    this->reconcile_speaker_profile_(info);
  }
}

}  // namespace esphome::satellite1

#endif  // USE_SATELLITE1_SPEAKER_EQ
