// autonomo_avr.cpp
// See autonomo_avr.h.
//
// How it decides "there is a computer":
//   * The reset cause. Opening the serial port from a computer toggles DTR and resets the
//     Mega: an EXTERNAL reset (also the reset button). A power-on reset (batteries, or USB
//     power without a program opening the port) is not one. The flag is saved in .init3,
//     before the bootloader's leftovers are lost. If the bootloader cleared it already
//     (value 0), this check says nothing and the next one decides.
//   * Anything received on the serial port during the 5 s wait cancels the start.
// It can't know about a charger-only USB cable, or the USB power with no program open: the
// user's rule is "USB and batteries never together".

#include <Arduino.h>
#include <avr/eeprom.h>
#include <avr/io.h>
#include <avr/wdt.h>

#include "autonomo.h"
#include "autonomo_avr.h"
#include "config.h"
#include "nucleos.h"
#include "pruebas.h"
#include "telemetria.h"

// Saved before main(): the reset flags (MCUSR), which Arduino's init() would not keep.
uint8_t mcusr_at_boot __attribute__((section(".noinit")));
void saveResetFlags() __attribute__((naked)) __attribute__((section(".init3"))) __attribute__((used));
void saveResetFlags() {
  mcusr_at_boot = MCUSR;
  MCUSR = 0;
  wdt_disable();   // a watchdog reset must not loop
}

namespace autonomo {

namespace {
class EepromStore : public ByteStore {
 public:
  uint16_t size() const override { return logrec::EEPROM_SIZE; }
  uint8_t read(uint16_t addr) override { return eeprom_read_byte(reinterpret_cast<const uint8_t*>(addr)); }
  bool ready() override { return eeprom_is_ready(); }
  // "update": it reads first and only writes if the byte changes (less wear, less waiting).
  void write(uint16_t addr, uint8_t value) override {
    eeprom_update_byte(reinterpret_cast<uint8_t*>(addr), value);
  }
};
}  // namespace

ByteStore& defaultStore() {
  static EepromStore store;
  return store;
}

}  // namespace autonomo

namespace autorun {

namespace {

enum class State : uint8_t { Idle, Waiting, Running, Done };

constexpr uint32_t SLOW_BLINK_MS = 500;   // waiting
constexpr uint32_t FAST_BLINK_MS = 100;   // finished or failed

TestRunner* tests = nullptr;
autonomo::LogRecorder recorder;
State state = State::Idle;
uint32_t wait_start_ms = 0;

void led(bool on) { digitalWrite(PIN_STATUS_LED, on ? HIGH : LOW); }

bool blink(uint32_t half_period_ms) { return ((millis() / half_period_ms) & 1) != 0; }

void startRun() {
  // The test prints nothing on its own: nobody is reading, and formatting costs time.
  telemetry::setMuted(true);
  const autonomo::StartResult r = autonomo::start(*tests, autonomo::defaultStore(), recorder);
  if (r == autonomo::StartResult::Started) {
    state = State::Running;
    return;
  }
  telemetry::setMuted(false);
  state = State::Done;   // fast blink = failure
  if (r == autonomo::StartResult::NotRunning) {
    TELEMETRY_TEXT("# AVISO la prueba autonoma no arranco (revisa 'auto estado')\n");
  } else {
    TELEMETRY_TEXT("# AVISO no pude leer la prueba guardada en la EEPROM\n");
  }
}

}  // namespace

void begin(TestRunner& t) {
  tests = &t;
  pinMode(PIN_STATUS_LED, OUTPUT);
  led(false);

  autonomo::AutoConfig cfg;
  if (!autonomo::loadConfig(autonomo::defaultStore(), cfg) || !cfg.enabled) return;

  if ((mcusr_at_boot & _BV(EXTRF)) != 0) {
    TELEMETRY_TEXT("# AUTO hay una prueba armada ('%s') pero este arranque fue un reset externo "
                      "(computadora o boton): no la corro. Enciende con las baterias, o 'auto off'\n",
                      cfg.test);
    return;
  }
  TELEMETRY_TEXT("# AUTO prueba armada: '%s' en %lu s. Cualquier cosa que llegue por serie la "
                    "cancela\n", cfg.test, static_cast<unsigned long>(AUTO_WAIT_MS / 1000));
  state = State::Waiting;
  wait_start_ms = millis();
}

void poll() {
  switch (state) {
    case State::Idle:
      led(tests != nullptr && tests->running());
      break;

    case State::Waiting:
      led(blink(SLOW_BLINK_MS));
      if (cores::rxCount() > 0) {
        state = State::Idle;
        TELEMETRY_TEXT("# AUTO cancelada: llego algo por serie (hay computadora). Sigue armada; "
                          "'auto off' la quita\n");
      } else if (millis() - wait_start_ms >= AUTO_WAIT_MS) {
        startRun();
      }
      break;

    case State::Running:
      led(true);
      recorder.service();
      if (!tests->running()) {
        autonomo::finish(*tests, recorder);
        telemetry::setMuted(false);
        state = State::Done;
        TELEMETRY_TEXT("# AUTO termino: %s, %u filas guardadas. Apaga, conecta el USB y manda 'volcar'\n",
                          tests->lastSummary().reason, recorder.rows());
      }
      break;

    case State::Done:
      led(blink(FAST_BLINK_MS));
      break;
  }
}

}  // namespace autorun
