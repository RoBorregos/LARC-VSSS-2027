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
#include "autonomo_placa.h"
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
  uint32_t size() const override { return logrec::EEPROM_SIZE; }
  uint8_t read(uint32_t addr) override {
    return eeprom_read_byte(reinterpret_cast<const uint8_t*>(static_cast<uint16_t>(addr)));
  }
  bool ready() override { return eeprom_is_ready(); }
  // "update": it reads first and only writes if the byte changes (less wear, less waiting).
  void write(uint32_t addr, uint8_t value) override {
    eeprom_update_byte(reinterpret_cast<uint8_t*>(static_cast<uint16_t>(addr)), value);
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

TestRunner* tests = nullptr;

void led(bool on) { digitalWrite(PIN_STATUS_LED, on ? HIGH : LOW); }

}  // namespace

void begin(TestRunner& t) {
  tests = &t;
  pinMode(PIN_STATUS_LED, OUTPUT);
  led(false);
  const autonomo::Why why =
      (mcusr_at_boot & _BV(EXTRF)) != 0 ? autonomo::Why::ExternalReset : autonomo::Why::None;
  autonomo::boot().begin(autonomo::defaultStore(), why, millis());
}

void poll() {
  if (tests == nullptr) return;
  autonomo::Boot& b = autonomo::boot();
  const uint32_t now = millis();
  switch (b.poll(now, cores::rxCount(), tests->running())) {
    case autonomo::Boot::Todo::Start: b.startTest(*tests); break;
    case autonomo::Boot::Todo::Finish: b.finishTest(*tests); break;
    default: break;
  }
  led(b.led(now, tests->running()));
}

}  // namespace autorun
