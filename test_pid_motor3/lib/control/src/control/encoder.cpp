// encoder.cpp

#include "control/encoder.h"

namespace control {

const char* modeName(EncoderMode m) {
  switch (m) {
    case EncoderMode::X2: return "x2";
    case EncoderMode::X2D: return "x2d";
    case EncoderMode::X4: return "x4";
    default:              return "x1";
  }
}

float pulsesToRps(int32_t counts, float ppr_x1, EncoderMode mode, float dt_s) {
  if (!(dt_s > 0.0f) || !(ppr_x1 > 0.0f)) return 0.0f;
  const float counts_per_rev = ppr_x1 * static_cast<float>(modeFactor(mode));
  return static_cast<float>(counts) / (counts_per_rev * dt_s);
}

void Encoder::init(PulseCounter* hw, float ppr_x1, float alpha) {
  hw_ = hw;
  setPPR(ppr_x1);
  setAlpha(alpha);
  mode_ = EncoderMode::X1;
  if (hw_) hw_->setMode(mode_);
  restart();
}

bool Encoder::setMode(EncoderMode mode) {
  if (hw_ && !hw_->setMode(mode)) return false;
  mode_ = mode;
  restart();
  return true;
}

void Encoder::setPWMDirection(int pwm) {
  if (pwm > 0) {
    direction_ = 1;
  } else if (pwm < 0) {
    direction_ = -1;
  } else if (!keep_sign_) {
    direction_ = 1;   // like set_direction(0) in the robot
  }
}

int32_t Encoder::update(float dt_s) {
  // Same guard as Encoder::update(): no time, no reading.
  if (!(dt_s > 0.0f) || hw_ == nullptr) return 0;

  int32_t counts = hw_->readAndClear();
  int32_t signed_rps;
  if (ownDirection()) {
    if (inverted_) counts = -counts;
    signed_rps = counts;
  } else {
    signed_rps = counts * direction_;
  }

  raw_rps_ = pulsesToRps(signed_rps, ppr_, mode_, dt_s);
  // Exponential filter: alpha of the new value, (1 - alpha) of the old one.
  rps_ = alpha_ * raw_rps_ + (1.0f - alpha_) * rps_;
  return counts;
}

void Encoder::restart() {
  if (hw_) hw_->clear();
  rps_ = 0.0f;
  raw_rps_ = 0.0f;
}

void Encoder::setAlpha(float alpha) {
  if (alpha > 0.0f && alpha <= 1.0f) alpha_ = alpha;
}

void Encoder::setPPR(float ppr_x1) {
  if (ppr_x1 > 0.0f) ppr_ = ppr_x1;
}

}  // namespace control
