#pragma once

#include "network_policy.h"
#include "network_state.h"
#include "esphome/components/ethernet/ethernet_component.h"
#include "esphome/components/spi/spi.h"
#include "esphome/core/component.h"
#include "esphome/core/helpers.h"

#include <atomic>
#include <driver/spi_master.h>
#include <esp_event.h>

namespace esphome::w5500_link_monitor {

class W5500LinkMonitor final : public PollingComponent {
 public:
  void setup() override;
  void update() override;
  void dump_config() override;
  void on_shutdown() override;
  // SPI's BUS setup must finish first, but deselect W5500 before XMOS's IO setup.
  float get_setup_priority() const override { return setup_priority::IO + 1.0f; }
  bool probe_chip();
  bool start();
  bool stop();
  bool watch_ethernet();
  bool ethernet_has_ip() const;
  bool verify_link_up();
  bool link_up() const { return this->link_.is_up(); }
  bool polling_spi() const { return this->handle_ != nullptr; }
  void set_ethernet(ethernet::EthernetComponent *ethernet) { this->ethernet_ = ethernet; }
  void set_spi_parent(spi::SPIComponent *parent) { this->spi_parent_ = parent; }
  void set_cs_pin(uint8_t pin) { this->cs_pin_ = pin; }
  void set_spi_mode(uint8_t mode) { this->spi_mode_ = mode; }
  template<typename F> void add_on_link_up_callback(F &&callback) {
    this->link_up_callback_.add(std::forward<F>(callback));
  }
  template<typename F> void add_on_link_down_callback(F &&callback) {
    this->link_down_callback_.add(std::forward<F>(callback));
  }

 protected:
  bool read_register_(uint16_t address, uint8_t &value);
  static void eth_event_(void *arg, esp_event_base_t base, int32_t event, void *data);
  ethernet::EthernetComponent *ethernet_{nullptr};
  spi::SPIComponent *spi_parent_{nullptr};
  spi_device_handle_t handle_{nullptr};
  esp_event_handler_instance_t event_instance_{nullptr};
  std::atomic<int> physical_link_{-1};
  network_switching::LinkDebouncer link_{};
  LazyCallbackManager<void()> link_up_callback_;
  LazyCallbackManager<void()> link_down_callback_;
  uint8_t cs_pin_{0};
  uint8_t spi_mode_{3};
};

}  // namespace esphome::w5500_link_monitor
