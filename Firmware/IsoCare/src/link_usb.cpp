// USB transport: the protocol runs over UART0, i.e. over the board's USB cable.
// Compiled only in the "usb" environment (-DLINK_USB).
#ifdef LINK_USB

#include <Arduino.h>

#include "config.h"
#include "link.h"

namespace {

class UsbLink : public Link {
 public:
  void begin() override {
    // The receive buffer must be enlarged BEFORE begin().
    Serial.setRxBufferSize(cfg::UART_RX_BUFFER_BYTES);
    Serial.begin(cfg::UART_BAUD);
  }

  void service() override {}

  // A USB cable has no "connected" state we can see; the drive watchdog covers a dead host.
  bool connected() override { return true; }

  size_t read(uint8_t* buf, size_t cap) override {
    size_t n = static_cast<size_t>(Serial.available());
    if (n > cap) n = cap;
    if (n == 0) return 0;
    return Serial.readBytes(buf, n);  // n <= available(), so this never waits
  }

  size_t write(const uint8_t* buf, size_t len) override { return Serial.write(buf, len); }
};

UsbLink g_link;

}  // namespace

Link& transport() { return g_link; }

#endif  // LINK_USB
