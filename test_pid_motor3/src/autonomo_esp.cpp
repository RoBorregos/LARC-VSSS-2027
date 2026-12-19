// autonomo_esp.cpp
// See autonomo_placa.h. The ESP32 boards' side of the autonomous mode:
//   * The store: ONE file in LittleFS ("/littlefs/auto.bin") with the same map as the Mega's
//     EEPROM (config 0..127, snapshot 128..255, log header 256..287, rows from 288), so
//     "volcar" and tools/ "leer-eeprom" read both boards the same way. It is bigger
//     (AUTO_LOG_BYTES) and it is written in chunks, so the log keeps every control cycle.
//   * How it notices a computer: any byte on the serial port during the 5 s wait cancels the
//     start (like the Mega). The S3's native USB also tells when a host has the port open.
//   * The LED.
//
// Which task does what (the TestRunner belongs to the control task alone):
//   loop() task : the wait, the LED and the log writes (flash). Priority 1: the control task
//                 (priority 10) preempts it, so a slow flash write never delays a control cycle
//                 by itself... except while the flash is busy erasing a block (the cache is off
//                 for ~20-50 ms at most); that is why rows wait in a 16 KB RAM ring and go out
//                 in 4 KB chunks.
//   control task: starts and closes the test (start() / finish() touch the TestRunner): loop()
//                 asks with the internal commands "_auto_arrancar" / "_auto_fin".

#include <Arduino.h>
#include <LittleFS.h>
#include <stdio.h>
#include <unistd.h>

#include "autonomo.h"
#include "autonomo_placa.h"
#include "config.h"
#include "nucleos.h"
#include "pruebas.h"
#include "telemetria.h"

namespace autonomo {

namespace {

constexpr const char* PATH = "/littlefs/auto.bin";
constexpr uint32_t MARGIN_BYTES = 32768;   // free space LittleFS needs for its own work

class FlashStore : public ByteStore {
 public:
  // Mounts LittleFS (formatting it the first time) and works out how big the log may be.
  void init() {
    if (inited_) return;
    inited_ = true;
    if (!LittleFS.begin(true)) {
      size_ = 0;
      return;
    }
    open();
    const uint32_t have = length();
    const uint32_t total = LittleFS.totalBytes();
    const uint32_t used = LittleFS.usedBytes();
    const uint32_t free_bytes = (total > used ? total - used : 0) + have;
    uint32_t size = AUTO_LOG_BYTES;
    if (free_bytes < size + MARGIN_BYTES) size = free_bytes > MARGIN_BYTES ? free_bytes - MARGIN_BYTES : 0;
    size_ = (f_ != nullptr && size > logrec::DATA_ADDR) ? size : 0;
  }

  uint32_t size() const override { return size_; }

  uint8_t read(uint32_t addr) override {
    uint8_t v = 0xFF;
    readBytes(addr, &v, 1);
    return v;
  }
  void readBytes(uint32_t addr, void* out, size_t n) override {
    uint8_t* p = static_cast<uint8_t*>(out);
    size_t got = 0;
    if (f_ != nullptr && fseek(f_, static_cast<long>(addr), SEEK_SET) == 0) got = fread(p, 1, n, f_);
    for (size_t i = got; i < n; ++i) p[i] = 0xFF;   // past the end of the file = erased
  }

  bool ready() override { return f_ != nullptr; }
  void write(uint32_t addr, uint8_t value) override { writeBytes(addr, &value, 1); }
  void writeBytes(uint32_t addr, const uint8_t* in, size_t n) override {
    if (f_ == nullptr) return;
    if (fseek(f_, static_cast<long>(addr), SEEK_SET) != 0) return;
    fwrite(in, 1, n, f_);
    fflush(f_);
    fsync(fileno(f_));   // LittleFS keeps the data in its cache until this: a power cut loses it
  }

  bool bulk() const override { return true; }
  uint32_t msPerByte() const override { return 0; }
  uint16_t ringBytes() const override { return 16384; }
  uint16_t chunkBytes() const override { return 4096; }

  uint32_t length() override {
    if (f_ == nullptr) return 0;
    fflush(f_);
    if (fseek(f_, 0, SEEK_END) != 0) return 0;
    const long n = ftell(f_);
    return n < 0 ? 0 : static_cast<uint32_t>(n);
  }

  // Cuts the file to n bytes (n is the start of the rows: a few hundred): read what stays,
  // recreate the file, write it back.
  void truncate(uint32_t n) override {
    if (f_ == nullptr || n > 512 || length() <= n) return;
    uint8_t keep[512];
    readBytes(0, keep, n);
    fclose(f_);
    f_ = fopen(PATH, "w+b");
    if (f_ == nullptr) return;
    fwrite(keep, 1, n, f_);
    fflush(f_);
    fsync(fileno(f_));
  }

 private:
  void open() {
    f_ = fopen(PATH, "r+b");
    if (f_ == nullptr) f_ = fopen(PATH, "w+b");   // first time: it does not exist yet
  }

  FILE* f_ = nullptr;
  uint32_t size_ = 0;
  bool inited_ = false;
};

FlashStore flash;

}  // namespace

ByteStore& defaultStore() {
  flash.init();
  return flash;
}

}  // namespace autonomo

namespace autorun {

namespace {

TestRunner* tests = nullptr;
int last_led = -1;

void led(bool on) {
  if (static_cast<int>(on) == last_led) return;   // an RGB LED takes a pulse train per write
  last_led = static_cast<int>(on);
  if (STATUS_LED_RGB) {
#ifdef BOARD_ESP32S3
    rgbLedWrite(PIN_STATUS_LED, 0, on ? 24 : 0, 0);   // dim green
#endif
  } else {
    digitalWrite(PIN_STATUS_LED, on ? HIGH : LOW);
  }
}

// Bytes that say "there is a computer": what came in on the serial port, plus (S3, native USB)
// a host that has the port open.
uint32_t computerSigns() {
  uint32_t n = cores::rxCount();
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
  if (Serial) ++n;
#endif
  return n;
}

}  // namespace

void begin(TestRunner& t) {
  tests = &t;
  if (!STATUS_LED_RGB) pinMode(PIN_STATUS_LED, OUTPUT);
  led(false);
  autonomo::Why why = autonomo::Why::None;
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
  if (Serial) why = autonomo::Why::UsbOpen;
#endif
  autonomo::boot().begin(autonomo::defaultStore(), why, millis());
}

void poll() {
  if (tests == nullptr) return;
  autonomo::Boot& b = autonomo::boot();
  const uint32_t now = millis();
  b.poll(now, computerSigns(), tests->running());
  // Until the control task has done it (and if its queue was full), ask again: the commands do
  // nothing unless the boot sequence is waiting for them.
  if (b.state() == autonomo::Boot::State::Starting) cores::submit("_auto_arrancar");
  if (b.state() == autonomo::Boot::State::Finishing) cores::submit("_auto_fin");
  led(b.led(now, tests->running()));
}

}  // namespace autorun
