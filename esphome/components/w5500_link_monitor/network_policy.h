#pragma once

#include <cstdint>

namespace esphome::network_switching {

enum class BootReason : uint8_t { BOOT_REASON_POWER_ON, BOOT_REASON_SOFTWARE, BOOT_REASON_USB, BOOT_REASON_OTHER };
enum class Phase : uint8_t {
  PHASE_WIFI_READY,
  PHASE_ETHERNET_REQUESTED,
  PHASE_ETHERNET_CONNECTING,
  PHASE_ETHERNET_CONNECTED,
  PHASE_WIFI_BLOCKED,
  PHASE_WIFI_REARMED,
};

// A single versioned NVS value stores the network transition phase.
struct Record {
  static constexpr uint32_t SIGNATURE = 0x534E0100;
  static constexpr uint32_t LEGACY_WIFI_ONLY = 0x10U;
  Phase phase{Phase::PHASE_WIFI_READY};

  uint32_t encode() const { return SIGNATURE | static_cast<uint8_t>(this->phase); }
  static bool decode(uint32_t value, Record &out) {
    if ((value & ~(LEGACY_WIFI_ONLY | 7U)) != SIGNATURE ||
        (value & 7U) > static_cast<uint8_t>(Phase::PHASE_WIFI_REARMED))
      return false;
    // A saved Wi-Fi-only override resumes automatic detection from Wi-Fi.
    out.phase = (value & LEGACY_WIFI_ONLY) != 0 ? Phase::PHASE_WIFI_READY : static_cast<Phase>(value & 7U);
    return true;
  }

  Record boot(BootReason reason) const {
    if (reason == BootReason::BOOT_REASON_POWER_ON) {
      if (this->phase == Phase::PHASE_ETHERNET_CONNECTED || this->phase == Phase::PHASE_ETHERNET_REQUESTED)
        return {Phase::PHASE_ETHERNET_CONNECTING};
      return {Phase::PHASE_WIFI_READY};
    }
    // USB resets can restore a verified connection, but cannot replay a
    // pending transition or release a Wi-Fi fallback latch.
    if ((this->phase == Phase::PHASE_ETHERNET_CONNECTED &&
         (reason == BootReason::BOOT_REASON_SOFTWARE || reason == BootReason::BOOT_REASON_USB)) ||
        (this->phase == Phase::PHASE_ETHERNET_REQUESTED && reason == BootReason::BOOT_REASON_SOFTWARE))
      return {Phase::PHASE_ETHERNET_CONNECTING};
    if (this->phase != Phase::PHASE_WIFI_READY && this->phase != Phase::PHASE_WIFI_REARMED)
      return {Phase::PHASE_WIFI_BLOCKED};
    return *this;
  }
};

enum class LinkState : uint8_t { LINK_STATE_UNKNOWN, LINK_STATE_DOWN, LINK_STATE_UP };

class LinkDebouncer {
 public:
  bool observe(LinkState value) {
    this->current_ = value;
    if (value == LinkState::LINK_STATE_UNKNOWN) {
      this->count_ = 0;
      return false;
    }
    if (value != this->candidate_ || this->count_ == 0) {
      this->candidate_ = value;
      this->count_ = 1;
      return false;
    }
    this->count_ = 2;
    if (value == this->stable_)
      return false;
    this->stable_ = value;
    return true;
  }
  bool is_up() const {
    return this->count_ >= 2 && this->current_ == LinkState::LINK_STATE_UP && this->stable_ == this->current_;
  }
  LinkState stable() const { return this->stable_; }

 protected:
  LinkState current_{LinkState::LINK_STATE_UNKNOWN};
  LinkState candidate_{LinkState::LINK_STATE_UNKNOWN};
  LinkState stable_{LinkState::LINK_STATE_UNKNOWN};
  uint8_t count_{0};
};

}  // namespace esphome::network_switching
