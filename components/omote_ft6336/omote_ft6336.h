#pragma once

#include "esphome/components/i2c/i2c.h"
#include "esphome/components/touchscreen/touchscreen.h"
#include "esphome/core/component.h"

namespace esphome::omote_ft6336 {

class OmoteFT6336Touchscreen final : public touchscreen::Touchscreen, public i2c::I2CDevice {
 public:
  void setup() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::DATA - 10.0f; }

  void set_threshold(uint8_t threshold) { this->threshold_ = threshold; }

 protected:
  void update_touches() override;
  bool try_init_();

  uint8_t threshold_{22};
  bool touch_ready_{false};
  uint8_t init_attempts_{0};
  uint8_t consecutive_errors_{0};
  uint32_t last_init_attempt_ms_{0};
};

}  // namespace esphome::omote_ft6336
