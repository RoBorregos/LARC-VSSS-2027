// encoder.cpp

#include "control/encoder.h"

#include <math.h>
#include <cmath>

namespace control {

const char* modeName(EncoderMode m) {
  switch (m) {
    case EncoderMode::X2: return "x2";
    case EncoderMode::X2D: return "x2d";
    case EncoderMode::X4: return "x4";
    default:              return "x1";
  }
}

const char* speedMethodName(SpeedMethod m) {
  switch (m) {
    case SpeedMethod::Window: return "ventana";
    case SpeedMethod::Time:   return "tiempo";
    default:                  return "conteo";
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

SpeedMethod Encoder::activeMethod() const {
  if (method_ == SpeedMethod::Time && (hw_ == nullptr || !hw_->hasTimestamps())) {
    return SpeedMethod::Window;
  }
  return method_;
}

void Encoder::setSpeedMethod(SpeedMethod m, uint32_t window_ms) {
  method_ = m;
  if (window_ms >= 1) window_ms_ = window_ms;
  if (hw_) hw_->setTimestamps(m == SpeedMethod::Time);
  restart();
}

void Encoder::setSamplePeriod(float dt_s) {
  if (dt_s > 0.0f) sample_dt_s_ = dt_s;
  refreshAlpha();
}

void Encoder::refreshAlpha() {
  const float ratio = sample_dt_s_ / REFERENCE_DT_S;
  if (std::fabs(ratio - 1.0f) < 1e-4f || alpha_ >= 1.0f) {
    alpha_eff_ = alpha_;
  } else {
    alpha_eff_ = 1.0f - powf(1.0f - alpha_, ratio);
  }
}

float Encoder::countRps(int32_t signed_counts, float dt_s) const {
  return pulsesToRps(signed_counts, ppr_, mode_, dt_s);
}

// Sliding window: the readings of the last window_ms (at least one) added up.
float Encoder::windowRps(int32_t signed_counts, float dt_s) {
  const int32_t c = signed_counts > 32767 ? 32767 : (signed_counts < -32768 ? -32768 : signed_counts);
  const float d = dt_s * 1e5f + 0.5f;
  win_counts_[win_head_] = static_cast<int16_t>(c);
  win_dt_[win_head_] = static_cast<uint16_t>(d > 65535.0f ? 65535.0f : d);
  win_head_ = static_cast<uint8_t>((win_head_ + 1) % WINDOW_SLOTS);
  if (win_n_ < WINDOW_SLOTS) ++win_n_;

  const float want_s = static_cast<float>(window_ms_) * 1e-3f;
  float sum_dt = 0.0f;
  int32_t sum_counts = 0;
  uint8_t idx = win_head_;
  for (uint8_t k = 0; k < win_n_; ++k) {
    idx = static_cast<uint8_t>((idx + WINDOW_SLOTS - 1) % WINDOW_SLOTS);
    sum_dt += static_cast<float>(win_dt_[idx]) * 1e-5f;
    sum_counts += win_counts_[idx];
    if (sum_dt >= want_s - 1e-6f) break;
  }
  return countRps(sum_counts, sum_dt);
}

// Time between pulses. The counts between two stamped edges over the time between them:
// the interval ends exactly at an edge, so a window with 1 pulse is as good as one with 10.
float Encoder::timeRps(const EdgeWindow& w, int32_t signed_counts, float dt_s) {
  const float cpr = ppr_ * static_cast<float>(modeFactor(mode_));
  if (w.edges > 0) {
    const uint32_t interval_us = w.last_edge_us - prev_edge_us_;   // wraps correctly
    float raw;
    if (have_edge_ && interval_us > 0 && interval_us < MAX_GAP_US) {
      raw = static_cast<float>(signed_counts) / (cpr * static_cast<float>(interval_us) * 1e-6f);
    } else {
      // The first edge after a stop: there is no earlier edge to measure from.
      raw = countRps(signed_counts, dt_s);
    }
    prev_edge_us_ = w.last_edge_us;
    have_edge_ = true;
    last_mag_ = std::fabs(raw);
    if (signed_counts != 0) last_sign_ = (raw < 0.0f) ? -1 : 1;
    return raw;
  }
  // No edge in this window. The speed can't be above one count per (time since the last
  // edge), so the estimate holds until that bound goes below it, then it falls like 1/t.
  if (!have_edge_) return 0.0f;
  const uint32_t since_us = w.now_us - prev_edge_us_;
  if (since_us >= MAX_GAP_US) {
    have_edge_ = false;
    last_mag_ = 0.0f;
    return 0.0f;
  }
  const float bound = 1.0f / (cpr * static_cast<float>(since_us ? since_us : 1) * 1e-6f);
  if (last_mag_ > bound) last_mag_ = bound;
  return last_mag_ * static_cast<float>(last_sign_);
}

int32_t Encoder::update(float dt_s) {
  // Same guard as Encoder::update(): no time, no reading.
  if (!(dt_s > 0.0f) || hw_ == nullptr) return 0;

  EdgeWindow w;
  hw_->readWindow(w);
  int32_t counts = w.counts;
  int32_t signed_counts;
  if (ownDirection()) {
    if (inverted_) counts = -counts;
    signed_counts = counts;
  } else {
    signed_counts = counts * direction_;
  }

  switch (activeMethod()) {
    case SpeedMethod::Window: raw_rps_ = windowRps(signed_counts, dt_s); break;
    case SpeedMethod::Time: {
      raw_rps_ = timeRps(w, signed_counts, dt_s);
      // x1 and x2 can't tell the direction: the sign comes from the PWM, like always.
      if (!ownDirection()) raw_rps_ = std::fabs(raw_rps_) * static_cast<float>(direction_);
      break;
    }
    default: raw_rps_ = countRps(signed_counts, dt_s); break;
  }
  // Exponential filter: alpha of the new value, (1 - alpha) of the old one.
  rps_ = alpha_eff_ * raw_rps_ + (1.0f - alpha_eff_) * rps_;
  return counts;
}

void Encoder::restart() {
  if (hw_) hw_->clear();
  rps_ = 0.0f;
  raw_rps_ = 0.0f;
  win_head_ = 0;
  win_n_ = 0;
  have_edge_ = false;
  last_mag_ = 0.0f;
  last_sign_ = 1;
}

void Encoder::setAlpha(float alpha) {
  if (alpha > 0.0f && alpha <= 1.0f) {
    alpha_ = alpha;
    refreshAlpha();
  }
}

void Encoder::setPPR(float ppr_x1) {
  if (ppr_x1 > 0.0f) ppr_ = ppr_x1;
}

}  // namespace control
