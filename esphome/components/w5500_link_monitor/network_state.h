#pragma once

#include "network_policy.h"
#include "esphome/core/component.h"
#include <nvs.h>

namespace esphome::network_switching {

// Checked durable storage for network transitions.
class NetworkState final : public Component {
 public:
  void setup() override;
  void dump_config() override;
  void on_shutdown() override;
  float get_setup_priority() const override { return setup_priority::HARDWARE; }
  bool boot();
  bool request_ethernet();
  bool block_ethernet(bool cable_removed = false);
  bool ethernet_connected();
  bool ethernet_boot() const { return this->record_.phase == Phase::PHASE_ETHERNET_CONNECTING; }
  bool retry_allowed() const { return this->retry_armed_ && !this->storage_failed_; }
  bool arm_retry();
  bool storage_failed() const { return this->storage_failed_; }
  const char *status() const;

 protected:
  bool store_(Record record);
  Record record_{};
  nvs_handle_t nvs_handle_{0};
  bool retry_armed_{false};
  bool storage_failed_{false};
};

}  // namespace esphome::network_switching
