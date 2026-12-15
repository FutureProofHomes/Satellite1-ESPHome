#include "w5500_link_monitor.h"

#include "esphome/core/log.h"
#include <driver/gpio.h>
#include <esp_netif.h>

namespace esphome::w5500_link_monitor {

static const char *const TAG = "w5500_link_monitor";
static constexpr uint16_t VERSIONR = 0x0039;
static constexpr uint8_t W5500_VERSION = 0x04;
static constexpr uint16_t PHYCFGR = 0x002E;

void W5500LinkMonitor::setup() {
  this->stop_poller();
  // Keep the inactive chip deselected before other clients start using the bus.
  // Set the output latch first so configuring the direction does not pulse CS low.
  gpio_config_t config{};
  config.pin_bit_mask = 1ULL << this->cs_pin_;
  config.mode = GPIO_MODE_OUTPUT;
  if (gpio_set_level(static_cast<gpio_num_t>(this->cs_pin_), 1) != ESP_OK || gpio_config(&config) != ESP_OK)
    this->mark_failed(LOG_STR("Could not deassert W5500 chip select"));
}

bool W5500LinkMonitor::probe_chip() {
  if (!this->start())
    return false;
  uint8_t version;
  const bool detected = this->read_register_(VERSIONR, version) && version == W5500_VERSION;
  const bool detached = this->stop();
  return detected && detached;
}

bool W5500LinkMonitor::start() {
  if (this->is_failed())
    return false;
  if (this->ethernet_->is_enabled() || this->event_instance_ != nullptr) {
    this->status_set_warning("Cannot poll SPI while Ethernet owns the device");
    return false;
  }
  if (this->handle_ != nullptr)
    return true;
  if (this->spi_parent_->is_failed()) {
    this->status_set_warning("Shared SPI bus unavailable");
    return false;
  }
  spi_device_interface_config_t config{};
  config.command_bits = 16;
  config.address_bits = 8;
  config.mode = this->spi_mode_;
  config.clock_speed_hz = 1000000;
  config.spics_io_num = this->cs_pin_;
  config.queue_size = 1;
  // Only the SPI component owns the bus. Never initialize or free its host.
  const auto err = spi_bus_add_device(this->spi_parent_->get_interface(), &config, &this->handle_);
  if (err != ESP_OK) {
    this->handle_ = nullptr;
    this->status_set_warning("Could not attach W5500 monitor to shared bus");
    return false;
  }
  this->link_ = {};
  this->start_poller();
  return true;
}

bool W5500LinkMonitor::stop() {
  if (this->handle_ != nullptr) {
    if (spi_bus_remove_device(this->handle_) != ESP_OK) {
      this->status_set_warning("Could not detach W5500 monitor");
      return false;
    }
    this->handle_ = nullptr;
  }
  this->stop_poller();
  return true;
}

bool W5500LinkMonitor::verify_link_up() {
  if (!this->polling_spi() || !this->link_up())
    return false;
  this->update();
  return this->polling_spi() && this->link_up();
}

bool W5500LinkMonitor::ethernet_has_ip() const {
  auto *netif = this->ethernet_->get_esp_netif();
  esp_netif_ip_info_t info{};
  return this->ethernet_->is_enabled() && netif != nullptr && esp_netif_is_netif_up(netif) &&
         esp_netif_get_ip_info(netif, &info) == ESP_OK && info.ip.addr != 0;
}

bool W5500LinkMonitor::watch_ethernet() {
  if (this->is_failed())
    return false;
  if (!this->stop())
    return false;
  if (this->event_instance_ == nullptr &&
      esp_event_handler_instance_register(ETH_EVENT, ESP_EVENT_ANY_ID, &W5500LinkMonitor::eth_event_, this,
                                          &this->event_instance_) != ESP_OK) {
    this->status_set_warning("Could not observe Ethernet link events");
    return false;
  }
  this->link_ = {};
  this->physical_link_.store(-1);
  this->start_poller();
  return true;
}

void W5500LinkMonitor::eth_event_(void *arg, esp_event_base_t base, int32_t event, void *data) {
  auto *self = static_cast<W5500LinkMonitor *>(arg);
  if (data == nullptr || *static_cast<esp_eth_handle_t *>(data) != self->ethernet_->get_eth_handle())
    return;
  if (event == ETHERNET_EVENT_CONNECTED)
    self->physical_link_.store(1);
  else if (event == ETHERNET_EVENT_DISCONNECTED)
    self->physical_link_.store(0);
  else if (event == ETHERNET_EVENT_STOP)
    self->physical_link_.store(-1);
}

bool W5500LinkMonitor::read_register_(uint16_t address, uint8_t &value) {
  spi_transaction_t transaction{};
  transaction.flags = SPI_TRANS_USE_RXDATA;
  transaction.cmd = address;
  transaction.addr = 0;  // Common-register read, variable-length data mode.
  transaction.length = 8;
  if (spi_device_polling_transmit(this->handle_, &transaction) != ESP_OK)
    return false;
  value = transaction.rx_data[0];
  return true;
}

void W5500LinkMonitor::update() {
  using network_switching::LinkState;
  LinkState sample = LinkState::LINK_STATE_UNKNOWN;
  bool transport_ok = true;
  if (this->handle_ != nullptr) {
    if (this->ethernet_->is_enabled()) {
      this->link_.observe(sample);
      this->status_set_warning("Ethernet unexpectedly enabled while monitor attached");
      this->stop();
      return;
    }
    uint8_t version;
    uint8_t phy;
    transport_ok = this->read_register_(VERSIONR, version);
    if (transport_ok && version == W5500_VERSION) {
      transport_ok = this->read_register_(PHYCFGR, phy);
      // 0xFF is valid: PHY out of reset, all-capable mode, and 100 Mbps full-duplex link up.
      if (transport_ok && (phy & 0x80) != 0)
        sample = (phy & 1) != 0 ? LinkState::LINK_STATE_UP : LinkState::LINK_STATE_DOWN;
    }
  } else if (this->event_instance_ != nullptr) {
    const int link = this->physical_link_.load();
    if (link >= 0)
      sample = link == 1 ? LinkState::LINK_STATE_UP : LinkState::LINK_STATE_DOWN;
  } else {
    return;
  }
  const bool changed = this->link_.observe(sample);
  if (!transport_ok) {
    this->status_set_warning("W5500 SPI read failed");
    return;
  }
  this->status_clear_warning();
  if (changed) {
    if (sample == LinkState::LINK_STATE_UP)
      this->link_up_callback_.call();
    else
      this->link_down_callback_.call();
  }
}

void W5500LinkMonitor::on_shutdown() {
  this->stop();
  if (this->event_instance_ != nullptr) {
    esp_event_handler_instance_unregister(ETH_EVENT, ESP_EVENT_ANY_ID, this->event_instance_);
    this->event_instance_ = nullptr;
  }
}

void W5500LinkMonitor::dump_config() {
  ESP_LOGCONFIG(TAG, "W5500 link monitor: shared SPI, CS GPIO%u, mode %u", this->cs_pin_, this->spi_mode_);
  LOG_UPDATE_INTERVAL(this);
}

}  // namespace esphome::w5500_link_monitor
