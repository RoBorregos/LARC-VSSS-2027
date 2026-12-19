// telemetria_formato.cpp
// The text side of telemetria.h: the CSV headers and how an Output becomes a line.
// No FreeRTOS, no Arduino: the board and the simulator (lib/sim) share this file,
// so the CSV a simulated run prints is byte for byte what the board prints.

#include <cstdio>

#include "telemetria.h"

namespace telemetry {

const char* singleHeader() {
  return "tiempo_ms,modo,target_rps,pulsos,rps_medida,pwm,p,i,d,vbat,banderas\n";
}

const char* omniHeader() {
  return "tiempo_ms,modo,paso,vx_ref,vy_ref,w_ref,factor_sat,"
         "target0,medida0,pwm0,p0,i0,target1,medida1,pwm1,p1,i1,"
         "target2,medida2,pwm2,p2,i2,vbat,vx_med,vy_med,w_med,"
         "banderas0,banderas1,banderas2\n";
}

namespace {
size_t clampLength(int length, size_t n) {
  if (length < 0) return 0;
  return (static_cast<size_t>(length) < n) ? static_cast<size_t>(length) : n - 1;
}
}  // namespace

size_t formatSingle(const SingleRow& f, char* buf, size_t n) {
  // The first nine columns are exactly the old ones (analisis.py reads them by name).
  const int length = snprintf(buf, n, "%lu,%s,%.3f,%ld,%.4f,%d,%.2f,%.2f,%.2f,%.2f,%u\n",
                              static_cast<unsigned long>(f.t_ms), f.mode,
                              static_cast<double>(f.r.target), static_cast<long>(f.r.pulses),
                              static_cast<double>(f.r.measured), f.r.pwm,
                              static_cast<double>(f.r.p), static_cast<double>(f.r.i),
                              static_cast<double>(f.r.d), static_cast<double>(f.vbat),
                              static_cast<unsigned>(f.r.flags));
  return clampLength(length, n);
}

size_t formatOmniPart(const OmniRow& f, uint8_t part, char* buf, size_t n) {
  int length = 0;
  if (part == 0) {
    length = snprintf(buf, n, "%lu,%s,%u,%.3f,%.3f,%.3f,%.4f,",
                      static_cast<unsigned long>(f.t_ms), f.mode, static_cast<unsigned>(f.step),
                      static_cast<double>(f.ref[0]), static_cast<double>(f.ref[1]),
                      static_cast<double>(f.ref[2]), static_cast<double>(f.factor));
  } else if (part >= 1 && part <= 3) {
    const control::WheelTelemetry& r = f.r[part - 1];
    length = snprintf(buf, n, "%.3f,%.4f,%d,%.2f,%.2f,",
                      static_cast<double>(r.target), static_cast<double>(r.measured), r.pwm,
                      static_cast<double>(r.p), static_cast<double>(r.i));
  } else {
    length = snprintf(buf, n, "%.2f,%.4f,%.4f,%.4f,%u,%u,%u\n",
                      static_cast<double>(f.vbat), static_cast<double>(f.measured_vel[0]),
                      static_cast<double>(f.measured_vel[1]), static_cast<double>(f.measured_vel[2]),
                      static_cast<unsigned>(f.r[0].flags),
                      static_cast<unsigned>(f.r[1].flags),
                      static_cast<unsigned>(f.r[2].flags));
  }
  return clampLength(length, n);
}

size_t formatOmni(const OmniRow& f, char* buf, size_t n) {
  size_t total = 0;
  for (uint8_t part = 0; part < OMNI_PARTS && total + 1 < n; ++part) {
    total += formatOmniPart(f, part, buf + total, n - total);
  }
  return total;
}

size_t formatOutput(const Output& s, char* buf, size_t n) {
  switch (s.type) {
    case OutputType::Text:
      return clampLength(snprintf(buf, n, "%s", s.text), n);
    case OutputType::SingleRow:
      return formatSingle(s.single, buf, n);
    case OutputType::OmniRow:
      return formatOmni(s.omni, buf, n);
  }
  return 0;
}

}  // namespace telemetry
