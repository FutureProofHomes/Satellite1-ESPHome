#pragma once

#include "esphome/components/spi/spi.h"
#include "esphome/core/component.h"
#include "esphome/core/gpio.h"
#include <atomic>
#include <optional>
#include "microphone_mute.h"
#include "speaker_eq.h"

namespace esphome {
namespace satellite1 {

static const uint8_t CONTROL_RESOURCE_CNTRL_ID = 1;
static const uint8_t CONTROL_CMD_READ_BIT = 0x80;
static const uint8_t CONTROL_SPECIAL_RESID = 0;
static const uint8_t CONTROL_GET_VERSION = (0 | CONTROL_CMD_READ_BIT);
static const uint8_t CONTROL_GET_LAST_COMMAND_STATUS = (1 | CONTROL_CMD_READ_BIT);
static const uint8_t CONTROL_PROTOCOL_VERSION = 0x11;
static const uint8_t DEVICE_STATUS_READY_REGISTER_IDX = 0;
static const uint8_t DEVICE_STATUS_READY_VALUE = 1;

static const uint8_t CONTROL_COMMAND_IGNORED_IN_DEVICE = 7;

static const uint8_t GPIO_SERVICER_RESID_PORT_IN_A = 211;
static const uint8_t GPIO_SERVICER_RESID_PORT_IN_B = 212;
static const uint8_t GPIO_SERVICER_RESID_PORT_OUT_A = 221;

static const uint8_t DFU_CONTROLLER_SERVICER_RESID = 240;

static const uint8_t MAX_CONNECTION_ATTEMPTS = 3;
static const uint32_t STATUS_REFRESH_INTERVAL_MS = 20;
static const uint32_t XMOS_BOOT_SETTLE_TIME_MS = 4000;

namespace DC_RESOURCE {
enum dc_resource_enum {
  CNTRL_ID = 1,
  DFU_CONTROLLER = DFU_CONTROLLER_SERVICER_RESID,
  GPIO_PORT_IN_A = GPIO_SERVICER_RESID_PORT_IN_A,
  GPIO_PORT_IN_B = GPIO_SERVICER_RESID_PORT_IN_B,
  GPIO_PORT_OUT_A = GPIO_SERVICER_RESID_PORT_OUT_A
};
}

namespace DC_RET_STATUS {
enum dc_ret_status_enum {
  CMD_SUCCESS = 0,
  BAD_COMMAND = 2,
  BAD_RESOURCE = 5,
  DEVICE_BUSY = 7,
  PAYLOAD_AVAILABLE = 23,
  WRONG_COMMAND = 65,
};
}

namespace DC_STATUS_REGISTER {
enum register_id {
  DEVICE_STATUS = 0,
  GPIO_PORT_IN_A = 1,
  GPIO_PORT_IN_B = 2,
  GPIO_PORT_OUT_A = 3,

  REGISTER_LEN = 10
};
}

enum class TransferOutcome : uint8_t {
  SUCCESS,
  SUBMITTED,
  CONTROLLER_REJECTED,
  REQUEST_DROPPED,
  NO_REPLY,
  INVALID_REPLY,
  BLOCKED,
  INVALID_REQUEST,
};

struct TransferResult {
  TransferOutcome outcome;
  std::optional<uint8_t> controller_status{};
  bool status_report_received{false};
  // Global diagnostic only; not attributable to a particular write.
  std::optional<uint8_t> last_command_status{};

  bool ok() const { return this->outcome == TransferOutcome::SUCCESS; }
};

namespace DC_DFU_CMD {
enum dc_dfu_cmd_id {
  GET_VERSION = (88 | CONTROL_CMD_READ_BIT),
  GET_FLASH_SERIAL = (90 | CONTROL_CMD_READ_BIT),
  GET_IMAGE_STATUS = (91 | CONTROL_CMD_READ_BIT),
};
}

enum Satellite1State : uint8_t {
  SAT_DETACHED_STATE,
  SAT_XMOS_CONNECTED_STATE,
  SAT_FLASH_CONNECTED_STATE,
};

// Independent lifecycle owners release only their own inhibition. Main-loop only.
enum class AudioInhibit : uint8_t { STARTUP_CHECK = 1, MAINTENANCE = 2, FLASHING = 4 };
enum class AudioAvailability : uint8_t {
  AVAILABLE,
  NOT_CONNECTED,
  BOOT_SETTLING,
  BOOT_RECOVERY,
  DIRECT_FLASH,
  STARTUP_CHECK,
  MAINTENANCE,
  FLASHING,
};

class Satellite1 : public Component,
                   public spi::SPIDevice<spi::BIT_ORDER_MSB_FIRST, spi::CLOCK_POLARITY_HIGH, spi::CLOCK_PHASE_TRAILING,
                                         spi::DATA_RATE_8MHZ> {
 public:
  Satellite1State state{SAT_DETACHED_STATE};
  uint8_t xmos_fw_version[5];
  std::string status_string();
  uint8_t connection_attempts{0};

  void setup() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::IO; }
  void loop() override;

  /**
   * @brief Communicates with the XMOS device controller for resource-specific operations.
   *
   * This function facilitates communication with the XMOS device controller, which exposes
   * various resources that can be accessed via SPI commands. The function supports both
   * write and read operations:
   * - **Write Commands:** Data in the `payload` buffer is sent to the specified resource.
   * - **Read Commands:** The function expects a response from the resource, which is written
   *   back into the `payload` buffer.
   *
   * The behavior is determined by the `command` parameter:
   * - Commands with the highest bit set (`0x80`) indicate a **read operation**, and the
   *   device's response will overwrite the `payload` buffer.
   * - Commands without the `0x80` bit perform a **write operation**, sending the `payload`
   *   data to the device without expecting a response in the `payload` buffer.
   *
   * The function also processes status reports from the device and updates the internal
   * status register if applicable.
   *
   * @param resource_id  Identifier for the target resource within the XMOS device controller.
   * @param command      Command specifying the operation (read or write) to be executed. The
   *                     highest bit (`0x80`) determines whether a response is expected.
   * @param payload      Pointer to the buffer containing the data to be sent. For read commands,
   *                     this buffer is updated with the response from the device.
   * @param payload_len  Length of the payload buffer in bytes.
   * @param status_report_received Optional output set when this transfer copied a controller
   *                                status-register report.
   * @param retry        Whether ignored commands should be retried.
   *
   * @return             A boolean value indicating the success or failure of the operation:
   *                     - `true`: The operation was successful. The payload buffer and/or status
   *                       register have been updated as needed.
   *                     - `false`: The operation failed, possibly due to ignored commands, lack
   *                       of response from the device, or disabled SPI communication.
   *
   * @details
   * - The XMOS device may return status reports during communication. If the response indicates
   *   a status report (resource ID matches `DC_RESOURCE::CNTRL_ID`), the internal status register
   *   is updated.
   */
  bool transfer(uint8_t resource_id, uint8_t command, uint8_t *payload, uint8_t payload_len,
                bool *status_report_received = nullptr, bool retry = true);

  // The request exchange returns the previous staged response. SUBMITTED
  // therefore does not imply controller acceptance of a write.
  TransferResult transfer_result(uint8_t resource_id, uint8_t command, uint8_t *payload, size_t payload_len,
                                 bool retry = true);

  // Main-loop only. Read the global status immediately after submission.
  // A submitted write stays unconfirmed even if this lookup succeeds.
  TransferResult write_with_status(uint8_t resource_id, uint8_t command, uint8_t *payload, size_t payload_len);

  /**
   * @brief Requests an update to the XMOS device controller's status registers.
   *
   * This function sends a zero-byte command to the XMOS device controller to trigger
   * a status register update. The device responds by sending its current status
   * registers.
   *
   * @return             A boolean value indicating the success or failure of the operation:
   *                     - `true`: The status registers were successfully updated.
   *                     - `false`: The update request failed, potentially due to communication
   *                       issues or ignored commands.
   */
  bool request_status_register_update(bool retry = true);

  /// Returns false until a controller status-register report has been cached.
  /// @param value Non-null output pointer for the cached register value.
  bool get_cached_dc_status(DC_STATUS_REGISTER::register_id reg, uint8_t *value);
  std::string get_hat_serial();

  void set_spi_flash_direct_access_mode(bool enable);
  void set_boot_recovery_pending(bool pending);
  bool is_xmos_connected() const { return this->state == SAT_XMOS_CONNECTED_STATE; }
  void set_audio_startup_check(bool enabled);
  void set_audio_inhibited(AudioInhibit reason, bool inhibited);
  // Coherent published snapshot: safe for worker-side I2S admission guards.
  AudioAvailability audio_availability() const {
    return this->published_audio_availability_.load(std::memory_order_acquire);
  }
  bool audio_available() const { return this->audio_availability() == AudioAvailability::AVAILABLE; }
#ifdef USE_SATELLITE1_SPEAKER_EQ
  SpeakerEq *get_speaker_eq() { return &this->speaker_eq_; }
  void set_speaker_eq_profiles(const EqProfile *profiles, size_t count) {
    this->speaker_eq_.set_profiles(profiles, count);
  }
#endif
  MicrophoneMuteState &microphone_mute() { return this->microphone_mute_; }
  template<typename F> void add_on_audio_availability_callback(F &&callback) {
    this->audio_availability_callback_.add(std::forward<F>(callback));
  }

  void set_xmos_rst_pin(GPIOPin *xmos_rst_pin) { this->xmos_rst_pin_ = xmos_rst_pin; }
#ifdef USE_ESP32
  void set_spi_drive_strength(uint8_t clk_pin, uint8_t mosi_pin, uint8_t strength) {
    this->spi_clk_pin_ = clk_pin;
    this->spi_mosi_pin_ = mosi_pin;
    this->spi_drive_strength_ = strength;
  }
#endif
  template<typename F> void add_on_state_callback(F &&callback) {
    this->state_callback_.add(std::forward<F>(callback));
  }

  void xmos_hardware_reset();

 protected:
#ifdef USE_ESP32
  void apply_spi_drive_strength_();
  uint8_t spi_clk_pin_{0};
  uint8_t spi_mosi_pin_{0};
  int8_t spi_drive_strength_{-1};
#endif
  TransferResult transfer_result_(uint8_t resource_id, uint8_t command, uint8_t *payload, size_t payload_len,
                                  bool retry, bool require_staged_status);
  void notify_audio_availability_();
  AudioAvailability calculate_audio_availability_() const;
  void start_xmos_boot_();
  bool is_xmos_boot_settling_(uint32_t now);
  bool dfu_get_fw_version_();
  bool dfu_get_flash_serial_();
  bool dfu_get_image_status_();
  bool read_control_version_(uint8_t *version);
  bool is_device_ready_(bool quiet = false);
  bool check_for_xmos_(bool quiet = false);
  CallbackManager<void()> state_callback_{};
  CallbackManager<void()> audio_availability_callback_{};
  std::atomic<AudioAvailability> published_audio_availability_{AudioAvailability::NOT_CONNECTED};
  uint8_t audio_inhibits_{0};
  bool audio_startup_check_{false};

  uint32_t last_attempt_timestamp_{0};
  uint32_t status_refresh_timestamp_{0};
  uint32_t xmos_boot_ready_timestamp_{0};

  uint8_t dc_status_register_[DC_STATUS_REGISTER::REGISTER_LEN];
  bool status_register_valid_{false};
  MicrophoneMuteState microphone_mute_;
#ifdef USE_SATELLITE1_SPEAKER_EQ
  SpeakerEq speaker_eq_{this};
#endif
  bool status_refresh_attempted_{false};
  bool spi_flash_direct_access_enabled_{false};
  bool boot_recovery_pending_{false};
  bool xmos_boot_settle_pending_{false};
  bool xmos_booting_{false};
  uint8_t control_version_{0};
  std::string hat_serial_{};

  GPIOPin *xmos_rst_pin_{nullptr};
};

class Satellite1SPIService : public Parented<Satellite1> {
 public:
  virtual bool handle_response(uint8_t status, uint8_t res_id, uint8_t cmd, uint8_t *payload, uint8_t payload_len) {
    return false;
  }

 protected:
  uint8_t transfer_byte(uint8_t byte) { return this->parent_->transfer_byte(byte); }
  void enable() { this->parent_->enable(); }
  void disable() { this->parent_->disable(); }
  uint8_t servicer_id_;
};

}  // namespace satellite1
}  // namespace esphome
