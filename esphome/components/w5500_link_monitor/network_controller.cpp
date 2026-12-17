#include "network_controller.h"

#include "esphome/components/esp32_ble/ble.h"
#include "esphome/components/wifi/wifi_component.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"
#include <esp_bt.h>
#include <esp_bt_main.h>

namespace esphome::network_switching {

static const char *const TAG = "network_switching";
static constexpr uint32_t WIFI_PROVISIONING_GRACE_MS = 90000;

void NetworkController::boot(void (*on_ready)(), void (*on_disconnected)(), void (*on_ble_disabled)(),
                             void (*restart)(), void (*on_wifi_recovery)()) {
  this->on_ready_ = on_ready;
  this->on_disconnected_ = on_disconnected;
  this->on_ble_disabled_ = on_ble_disabled;
  this->restart_ = restart;
  this->on_wifi_recovery_ = on_wifi_recovery;
  this->monitor_->add_on_link_up_callback([this]() { this->link_up_(); });
  this->monitor_->add_on_link_down_callback([this]() { this->link_down_(); });
  this->ethernet_boot_ = this->state_->boot() && this->state_->ethernet_boot();
  this->booted_ = true;

  if (this->ethernet_boot_) {
    if (!this->monitor_->watch_ethernet()) {
      this->fallback_(false);
      return;
    }
    this->ethernet_->enable();
    this->check_ethernet_();
    return;
  }

  this->start_wifi_();
  if (!this->state_->storage_failed())
    this->monitor_->start();
}

void NetworkController::start_wifi_() {
  auto *wifi = wifi::global_wifi_component;
  wifi->enable();
  if (!wifi->has_sta())
    esp32_ble::global_ble->enable();
  else if (!wifi->is_connected())
    this->schedule_wifi_(WifiPhase::PROVISIONING_GRACE, WIFI_PROVISIONING_GRACE_MS);
}

void NetworkController::loop() {
  if (!this->booted_ || this->transition_pending_)
    return;
  const uint32_t now = millis();
  if (now - this->last_network_check_ >= 1000) {
    this->last_network_check_ = now;
    if (this->ethernet_boot_) {
      this->check_ethernet_();
    } else if (this->auto_retry_pending_ && this->state_->retry_allowed() && this->monitor_->link_up()) {
      this->try_ethernet_();
    }
  }
  if (this->wifi_phase_ == WifiPhase::BLE_STOPPING) {
    if (esp32_ble::global_ble->is_failed()) {
      this->wifi_phase_ = WifiPhase::IDLE;
      this->status_set_error(LOG_STR("BLE shutdown failed; Wi-Fi readiness withheld"));
    } else if (!esp32_ble::global_ble->is_active() &&
               esp_bluedroid_get_status() == ESP_BLUEDROID_STATUS_UNINITIALIZED &&
               esp_bt_controller_get_status() == ESP_BT_CONTROLLER_STATUS_IDLE) {
      this->on_ble_disabled_();
      this->schedule_wifi_(WifiPhase::BLE_SETTLING, 1000);
    }
  }
}

void NetworkController::schedule_wifi_(WifiPhase phase, uint32_t delay) {
  this->wifi_phase_ = phase;
  this->set_timeout("wifi", delay, [this]() { this->check_wifi_(); });
}

void NetworkController::check_wifi_() {
  const auto phase = this->wifi_phase_;
  this->wifi_phase_ = WifiPhase::IDLE;
  if (this->transition_pending_)
    return;
  const bool connected = wifi::global_wifi_component->is_connected();
  if (phase == WifiPhase::PROVISIONING_GRACE && !connected) {
    esp32_ble::global_ble->enable();
  } else if (phase == WifiPhase::IMPROV_RESULT && connected) {
    esp32_ble::global_ble->disable();
    this->wifi_phase_ = WifiPhase::BLE_STOPPING;
  } else if (phase == WifiPhase::BLE_SETTLING && connected) {
    this->set_ready_();
  }
}

void NetworkController::wifi_connected() {
  if (this->booted_ && !this->ethernet_boot_ && !this->transition_pending_)
    this->schedule_wifi_(WifiPhase::IMPROV_RESULT, 5000);
}

void NetworkController::wifi_disconnected() {
  if (!this->booted_ || this->ethernet_boot_)
    return;
  this->cancel_timeout("wifi");
  this->wifi_phase_ = WifiPhase::IDLE;
  this->clear_ready_();
  if (!this->transition_pending_)
    this->schedule_wifi_(WifiPhase::PROVISIONING_GRACE, WIFI_PROVISIONING_GRACE_MS);
}

void NetworkController::ethernet_connected() {
  if (!this->ethernet_boot_ || this->transition_pending_ || !this->ethernet_->is_connected() ||
      !this->monitor_->ethernet_has_ip())
    return;
  this->cancel_timeout("ethernet");
  this->ethernet_deadline_pending_ = false;
  this->state_->ethernet_connected();
  this->set_ready_();
}

void NetworkController::ethernet_disconnected() {
  if (!this->ethernet_boot_ || this->transition_pending_)
    return;
  this->clear_ready_();
  this->check_ethernet_();
}

void NetworkController::check_ethernet_() {
  if (this->ethernet_->is_failed() || !this->ethernet_->is_enabled()) {
    this->fallback_(false);
  } else if (this->ethernet_->is_connected() && this->monitor_->ethernet_has_ip()) {
    if (!this->ready_)
      this->ethernet_connected();
  } else {
    this->clear_ready_();
    if (!this->ethernet_deadline_pending_) {
      this->ethernet_deadline_pending_ = true;
      this->set_timeout("ethernet", this->ethernet_timeout_, [this]() {
        this->ethernet_deadline_pending_ = false;
        if (this->transition_pending_)
          return;
        if (this->ethernet_->is_connected() && this->monitor_->ethernet_has_ip()) {
          this->ethernet_connected();
        } else {
          ESP_LOGW(TAG, "Ethernet IP connection timed out; falling back to Wi-Fi");
          this->fallback_(false);
        }
      });
    }
  }
}

void NetworkController::set_ready_() {
  if (!this->ready_) {
    this->ready_ = true;
    this->on_ready_();
  }
}

void NetworkController::clear_ready_() {
  if (this->ready_) {
    this->ready_ = false;
    this->on_disconnected_();
  }
}

void NetworkController::link_up_() {
  if (!this->ethernet_boot_ && this->state_->retry_allowed())
    this->auto_retry_pending_ = true;
}

void NetworkController::link_down_() {
  this->auto_retry_pending_ = false;
  if (this->transition_pending_) {
    if (this->fallback_pending_)
      this->state_->arm_retry();
    return;
  }
  if (this->ethernet_boot_) {
    ESP_LOGI(TAG, "Ethernet physical link lost; falling back to Wi-Fi");
    this->fallback_(true);
  } else {
    this->state_->arm_retry();
  }
}

void NetworkController::fallback_(bool cable_removed) {
  if (this->transition_pending_)
    return;
  if (this->state_->block_ethernet(cable_removed)) {
    this->fallback_pending_ = true;
    this->request_restart_();
    return;
  }
  // Recover access without trusting an uncommitted boot record.
  this->cancel_timeout("ethernet");
  this->ethernet_deadline_pending_ = false;
  this->ethernet_boot_ = false;
  this->clear_ready_();
  this->ethernet_->disable();
  this->monitor_->stop();
  ESP_LOGW(TAG, "Cannot persist Ethernet fallback; starting Wi-Fi without restarting");
  this->start_wifi_();
  if (this->on_wifi_recovery_ != nullptr)
    this->on_wifi_recovery_();
}

void NetworkController::retry_ethernet() {
  if (!this->try_ethernet_())
    ESP_LOGI(TAG, "Ethernet retry unavailable");
}

bool NetworkController::try_ethernet_() {
  if (!this->booted_ || this->ethernet_boot_ || this->transition_pending_ || this->state_->storage_failed() ||
      !this->monitor_->verify_link_up() || !this->monitor_->stop() || !this->state_->request_ethernet())
    return false;
  this->auto_retry_pending_ = false;
  this->request_restart_();
  return true;
}

void NetworkController::request_restart_() {
  this->transition_pending_ = true;
  this->cancel_timeout("wifi");
  this->cancel_timeout("ethernet");
  this->set_timeout("restart", 200, [this]() { this->restart_(); });
}

}  // namespace esphome::network_switching
