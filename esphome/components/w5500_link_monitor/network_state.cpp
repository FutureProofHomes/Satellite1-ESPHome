#include "network_state.h"

#include "esphome/core/log.h"
#include <esp_system.h>

namespace esphome::network_switching {

static const char *const TAG = "network_switching";
static constexpr const char *STATE_KEY = "sat1_network";

void NetworkState::setup() {
  // Use ESPHome's namespace so factory reset removes the selection too. Direct
  // NVS access distinguishes a missing record from a read error, and avoids
  // leaving failed transition intents in the framework's deferred-save queue.
  if (nvs_open("esphome", NVS_READWRITE, &this->nvs_handle_) != ESP_OK) {
    this->storage_failed_ = true;
    this->status_set_error(LOG_STR("Cannot open network state storage"));
    return;
  }
  uint32_t value;
  const auto result = nvs_get_u32(this->nvs_handle_, STATE_KEY, &value);
  if (result != ESP_ERR_NVS_NOT_FOUND && (result != ESP_OK || !Record::decode(value, this->record_))) {
    this->record_ = {Phase::PHASE_WIFI_BLOCKED};
    this->storage_failed_ = true;
    this->status_set_error(LOG_STR("Invalid network state record"));
  }
}

bool NetworkState::store_(Record record) {
  if (this->storage_failed_)
    return false;
  const uint32_t encoded = record.encode();
  if (nvs_set_u32(this->nvs_handle_, STATE_KEY, encoded) != ESP_OK || nvs_commit(this->nvs_handle_) != ESP_OK) {
    this->storage_failed_ = true;
    this->status_set_error(LOG_STR("Network state write failed; automatic switching inhibited"));
    return false;
  }
  this->record_ = record;
  return true;
}

bool NetworkState::boot() {
  const auto reset = esp_reset_reason();
  const auto reason = reset == ESP_RST_POWERON ? BootReason::BOOT_REASON_POWER_ON
                      : reset == ESP_RST_SW    ? BootReason::BOOT_REASON_SOFTWARE
                      : reset == ESP_RST_USB   ? BootReason::BOOT_REASON_USB
                                               : BootReason::BOOT_REASON_OTHER;
  const Record next = this->record_.boot(reason);
  this->retry_armed_ = next.phase == Phase::PHASE_WIFI_READY || next.phase == Phase::PHASE_WIFI_REARMED;
  // Write the in-progress marker before enabling Ethernet so a crash cannot
  // replay the same requested attempt indefinitely.
  return this->store_(next);
}

bool NetworkState::request_ethernet() { return this->store_({Phase::PHASE_ETHERNET_REQUESTED}); }

bool NetworkState::block_ethernet(bool cable_removed) {
  this->retry_armed_ = cable_removed;
  return this->store_({cable_removed ? Phase::PHASE_WIFI_REARMED : Phase::PHASE_WIFI_BLOCKED});
}

bool NetworkState::arm_retry() {
  if (this->storage_failed_)
    return false;
  if (this->record_.phase == Phase::PHASE_WIFI_BLOCKED && !this->store_({Phase::PHASE_WIFI_REARMED}))
    return false;
  this->retry_armed_ = true;
  return true;
}

bool NetworkState::ethernet_connected() {
  if (this->storage_failed_)
    return false;
  if (this->record_.phase == Phase::PHASE_ETHERNET_CONNECTED)
    return true;
  // Late IP events must not overwrite an already committed fallback.
  return this->record_.phase == Phase::PHASE_ETHERNET_CONNECTING && this->store_({Phase::PHASE_ETHERNET_CONNECTED});
}

const char *NetworkState::status() const {
  if (this->storage_failed_)
    return "Persistence error; automatic switching inhibited";
  switch (this->record_.phase) {
    case Phase::PHASE_ETHERNET_REQUESTED:
      return "Ethernet requested";
    case Phase::PHASE_ETHERNET_CONNECTING:
      return "Ethernet connecting";
    case Phase::PHASE_ETHERNET_CONNECTED:
      return "Ethernet connected";
    case Phase::PHASE_WIFI_BLOCKED:
      return "Wi-Fi fallback; retry latched";
    case Phase::PHASE_WIFI_REARMED:
      return "Wi-Fi fallback; cable removed, retry armed";
    default:
      return "Wi-Fi; automatic Ethernet detection";
  }
}

void NetworkState::dump_config() { ESP_LOGCONFIG(TAG, "Network selection: %s", this->status()); }

void NetworkState::on_shutdown() {
  if (this->nvs_handle_ != 0) {
    nvs_close(this->nvs_handle_);
    this->nvs_handle_ = 0;
  }
}

}  // namespace esphome::network_switching
