#include "omote_ft6336.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"

namespace esphome::omote_ft6336 {

static const char *const TAG = "omote_ft6336";

static constexpr uint8_t FT6336_REG_DEVICE_MODE = 0x00;
static constexpr uint8_t FT6336_REG_TD_STATUS = 0x02;
static constexpr uint8_t FT6336_REG_THRESHOLD = 0x80;
static constexpr uint8_t FT6336_REG_CHIP_ID = 0xA3;

void OmoteFT6336Touchscreen::setup() {
  if (this->x_raw_max_ == this->x_raw_min_ && this->display_ != nullptr) {
    this->x_raw_max_ = this->display_->get_native_width();
  }
  if (this->y_raw_max_ == this->y_raw_min_ && this->display_ != nullptr) {
    this->y_raw_max_ = this->display_->get_native_height();
  }
  this->last_init_attempt_ms_ = millis();
  if (!this->try_init_()) {
    ESP_LOGW(TAG, "FT6336U not ready at setup(); will retry lazily in background");
  }
}

bool OmoteFT6336Touchscreen::try_init_() {
  uint8_t chip_id = 0;
  if (!this->read_byte(FT6336_REG_CHIP_ID, &chip_id) || chip_id == 0 || chip_id == 0xFF) {
    return false;
  }
  this->write_byte(FT6336_REG_DEVICE_MODE, 0x00);
  this->write_byte(FT6336_REG_THRESHOLD, this->threshold_);
  this->touch_ready_ = true;
  ESP_LOGI(TAG, "FT6336U touch initialized (chip_id=%u, threshold=%u)", chip_id, this->threshold_);
  return true;
}

void OmoteFT6336Touchscreen::dump_config() {
  ESP_LOGCONFIG(TAG, "OMOTE FT6336U Touchscreen:");
  LOG_I2C_DEVICE(this);
  ESP_LOGCONFIG(TAG,
                "  Ready: %s\n"
                "  Threshold: %u\n"
                "  X Calibration: [%d, %d]\n"
                "  Y Calibration: [%d, %d]",
                YESNO(this->touch_ready_), this->threshold_,
                this->x_raw_min_, this->x_raw_max_,
                this->y_raw_min_, this->y_raw_max_);
  LOG_UPDATE_INTERVAL(this);
}

void OmoteFT6336Touchscreen::update_touches() {
  if (!this->touch_ready_) {
    const uint32_t now = millis();
    // Match official OMOTE-Firmware: probe at 500ms while booting, then back off
    // to 5s if a unit has no touch controller connected so I2C stays quiet.
    const uint32_t interval_ms = (this->init_attempts_ < 10) ? 500U : 5000U;
    if (now - this->last_init_attempt_ms_ >= interval_ms) {
      this->last_init_attempt_ms_ = now;
      if (this->init_attempts_ < 250) {
        this->init_attempts_++;
      }
      this->try_init_();
    }
    return;
  }

  // Single 5-byte burst read (0x02..0x06: TD_STATUS, P1_XH, P1_XL, P1_YH, P1_YL)
  // instead of stock ft63x6's 8..91 single-byte transactions per poll.
  uint8_t buf[5];
  if (!this->read_bytes(FT6336_REG_TD_STATUS, buf, sizeof(buf))) {
    // Keep previous touch state across up to 2 transient I2C hiccups so active
    // drags don't drop, and never synthesize fake (0, 0) touches on failed reads.
    if (++this->consecutive_errors_ <= 2) {
      this->skip_update_ = true;
    }
    return;
  }
  this->consecutive_errors_ = 0;

  const uint8_t touches = buf[0] & 0x0F;
  // FT6336U supports 1-2 points; after power-on it answers 0xFF (low nibble = 15)
  // until first physical touch. Reject >2 so we never parse uninitialized 0xFF data.
  if (touches == 0 || touches > 2) {
    return;
  }

  // Event flag (bits 7:6 of P1_XH): 0 = Press Down, 1 = Lift Up, 2 = Contact, 3 = No Event
  const uint8_t event = (buf[1] >> 6) & 0x03;
  if (event != 0 && event != 2) {
    return;
  }

  const uint16_t x = static_cast<uint16_t>(((buf[1] & 0x0F) << 8) | buf[2]);
  const uint16_t y = static_cast<uint16_t>(((buf[3] & 0x0F) << 8) | buf[4]);
  const uint8_t touch_id = (buf[3] >> 4) & 0x0F;

  // Drop out-of-panel readings (e.g. 0xFFF/0xFFF power-on state)
  if (x >= 320 || y >= 400 || touch_id > 1) {
    return;
  }

  if (this->first_touch_) {
    ESP_LOGD(TAG, "Touch down: raw=(%u, %u) id=%u", x, y, touch_id);
  }
  this->add_raw_touch_position_(touch_id, static_cast<int16_t>(x), static_cast<int16_t>(y));
}

}  // namespace esphome::omote_ft6336
