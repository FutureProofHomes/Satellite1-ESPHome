#pragma once

#include <array>
#include <cstdint>

namespace esphome::satellite1::eq {

// XMOS speaker EQ device-control protocol 1.0; multi-byte fields are little endian.
static constexpr uint8_t RESID = 231;
static constexpr uint8_t CMD_GET_INFO = 0;
static constexpr uint8_t CMD_SET_ROUTING = 2;
static constexpr uint8_t CMD_SET_SLOT = 3;
static constexpr uint8_t CMD_GET_SLOT = 4;
static constexpr uint8_t INFO_BYTES = 40;
static constexpr uint8_t MAX_FILTERS = 14;
static constexpr uint8_t MAX_SECTIONS = 16;
static constexpr uint8_t SLOT_HEADER_BYTES = 18;
static constexpr uint8_t FILTER_RECORD_BYTES = 14;
static constexpr uint8_t SLOT_BYTES = SLOT_HEADER_BYTES + MAX_FILTERS * FILTER_RECORD_BYTES;
static constexpr uint8_t SPEAKER_SLOT = 1;
static constexpr uint8_t LINE_OUT_SLOT = 2;

enum SlotStatus : uint8_t { SLOT_EMPTY = 0, SLOT_OK = 1, SLOT_REJECTED_HEADROOM = 2, SLOT_PENDING = 3 };
static constexpr uint8_t BYPASS_OVERLOAD = 4;

struct Info {
  bool enabled;
  uint8_t slot;
  uint8_t bypass;
  bool limiter_required;
  std::array<uint8_t, 2> slot_status;
  uint32_t bank_sequence;
};

using Slot = std::array<uint8_t, SLOT_BYTES>;

}  // namespace esphome::satellite1::eq
