// hw_encoder.cpp

#include "hw_encoder.h"

#include "driver/gpio.h"

using control::EncoderMode;

bool PCNTCounter::init(int pin_a, int pin_b, uint32_t glitch_ns) {
  pin_a_ = pin_a;
  pin_b_ = pin_b;

  // A "unit" is one counter. Same limits as the robot (16-bit hardware counter).
  // I clear it every 10 ms, and even in x4 at full speed that's ~110 counts, far
  // from the limit.
  pcnt_unit_config_t unit_cfg = {};
  unit_cfg.low_limit = -32768;
  unit_cfg.high_limit = 32767;
  if (pcnt_new_unit(&unit_cfg, &unit_) != ESP_OK) return false;

  // Ignore pulses shorter than glitch_ns (noise on the cable).
  pcnt_glitch_filter_config_t filter = {};
  filter.max_glitch_ns = glitch_ns;
  pcnt_unit_set_glitch_filter(unit_, &filter);

  // Channel 0: edges of A. Its "level" input is B (only used in x4).
  pcnt_chan_config_t cfg_a = {};
  cfg_a.edge_gpio_num = pin_a_;
  cfg_a.level_gpio_num = pin_b_;   // -1 if there's no B
  if (pcnt_new_channel(unit_, &cfg_a, &channel_a_) != ESP_OK) return false;

  // Channel 1: edges of B, level of A. Only if B is wired.
  if (pin_b_ >= 0) {
    pcnt_chan_config_t cfg_b = {};
    cfg_b.edge_gpio_num = pin_b_;
    cfg_b.level_gpio_num = pin_a_;
    if (pcnt_new_channel(unit_, &cfg_b, &channel_b_) != ESP_OK) return false;
  }

  setMode(EncoderMode::X1);
  pcnt_unit_enable(unit_);
  pcnt_unit_clear_count(unit_);
  pcnt_unit_start(unit_);
  return true;
}

bool PCNTCounter::setMode(EncoderMode mode) {
  if (unit_ == nullptr) return false;
  if (mode == EncoderMode::X2D) return false;   // x2d is for the Arduino Mega (no PCNT there)
  if (mode == EncoderMode::X4 && channel_b_ == nullptr) return false;

  switch (mode) {
    case EncoderMode::X1:
      // Rising edge: +1. Falling edge: nothing. That's what Encoder.hpp does.
      pcnt_channel_set_edge_action(channel_a_, PCNT_CHANNEL_EDGE_ACTION_INCREASE,
                                   PCNT_CHANNEL_EDGE_ACTION_HOLD);
      pcnt_channel_set_level_action(channel_a_, PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                    PCNT_CHANNEL_LEVEL_ACTION_KEEP);
      break;
    case EncoderMode::X2:
      // Both edges of A: twice the pulses, same wire.
      pcnt_channel_set_edge_action(channel_a_, PCNT_CHANNEL_EDGE_ACTION_INCREASE,
                                   PCNT_CHANNEL_EDGE_ACTION_INCREASE);
      pcnt_channel_set_level_action(channel_a_, PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                    PCNT_CHANNEL_LEVEL_ACTION_KEEP);
      break;
    case EncoderMode::X2D:
      return false;   // already rejected above; only the Mega has x2d
    case EncoderMode::X4:
      // The classic quadrature decoder (same as ESP-IDF's rotary encoder example).
      // When B is low the count direction of channel 0 flips, and vice versa.
      pcnt_channel_set_edge_action(channel_a_, PCNT_CHANNEL_EDGE_ACTION_DECREASE,
                                   PCNT_CHANNEL_EDGE_ACTION_INCREASE);
      pcnt_channel_set_level_action(channel_a_, PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                    PCNT_CHANNEL_LEVEL_ACTION_INVERSE);
      break;
  }

  if (channel_b_ != nullptr) {
    if (mode == EncoderMode::X4) {
      pcnt_channel_set_edge_action(channel_b_, PCNT_CHANNEL_EDGE_ACTION_INCREASE,
                                   PCNT_CHANNEL_EDGE_ACTION_DECREASE);
      pcnt_channel_set_level_action(channel_b_, PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                    PCNT_CHANNEL_LEVEL_ACTION_INVERSE);
    } else {
      // In x1/x2 channel B stays quiet.
      pcnt_channel_set_edge_action(channel_b_, PCNT_CHANNEL_EDGE_ACTION_HOLD,
                                   PCNT_CHANNEL_EDGE_ACTION_HOLD);
      pcnt_channel_set_level_action(channel_b_, PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                    PCNT_CHANNEL_LEVEL_ACTION_KEEP);
    }
  }
  pcnt_unit_clear_count(unit_);
  return true;
}

int32_t PCNTCounter::readAndClear() {
  if (unit_ == nullptr) return 0;
  int count = 0;
  pcnt_unit_get_count(unit_, &count);
  pcnt_unit_clear_count(unit_);
  return count;
}

void PCNTCounter::clear() {
  if (unit_ != nullptr) pcnt_unit_clear_count(unit_);
}
