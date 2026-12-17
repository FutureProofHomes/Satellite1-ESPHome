#pragma once

#include "network_state.h"
#include "w5500_link_monitor.h"

namespace esphome::network_switching {

class NetworkController final : public Component {
 public:
  void set_monitor(w5500_link_monitor::W5500LinkMonitor *monitor) { this->monitor_ = monitor; }
  void set_state(NetworkState *state) { this->state_ = state; }
  void set_ethernet(ethernet::EthernetComponent *ethernet) { this->ethernet_ = ethernet; }
  void set_ethernet_timeout(uint32_t timeout) { this->ethernet_timeout_ = timeout; }

  void boot(void (*on_ready)(), void (*on_disconnected)(), void (*on_ble_disabled)(), void (*restart)(),
            void (*on_wifi_recovery)() = nullptr);
  void loop() override;
  void wifi_connected();
  void wifi_disconnected();
  void ethernet_connected();
  void ethernet_disconnected();
  void retry_ethernet();
  bool ready() const { return this->ready_; }
  bool ethernet_boot() const { return this->ethernet_boot_; }

 private:
  enum class WifiPhase : uint8_t { IDLE, PROVISIONING_GRACE, IMPROV_RESULT, BLE_STOPPING, BLE_SETTLING };

  void link_up_();
  void link_down_();
  void start_wifi_();
  bool try_ethernet_();
  void fallback_(bool cable_removed);
  void request_restart_();
  void check_ethernet_();
  void check_wifi_();
  void schedule_wifi_(WifiPhase phase, uint32_t delay);
  void set_ready_();
  void clear_ready_();

  w5500_link_monitor::W5500LinkMonitor *monitor_{nullptr};
  NetworkState *state_{nullptr};
  ethernet::EthernetComponent *ethernet_{nullptr};
  void (*on_ready_)(){nullptr};
  void (*on_disconnected_)(){nullptr};
  void (*on_ble_disabled_)(){nullptr};
  void (*restart_)(){nullptr};
  void (*on_wifi_recovery_)(){nullptr};
  uint32_t ethernet_timeout_{30000};
  uint32_t last_network_check_{0};
  WifiPhase wifi_phase_{WifiPhase::IDLE};
  bool booted_{false};
  bool ethernet_boot_{false};
  bool transition_pending_{false};
  bool fallback_pending_{false};
  bool auto_retry_pending_{false};
  bool ethernet_deadline_pending_{false};
  bool ready_{false};
};

}  // namespace esphome::network_switching
