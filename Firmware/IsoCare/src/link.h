// link.h - the seam between the protocol and the wire.
//
// The comms task only ever talks to a Link: it reads bytes, writes bytes and asks
// whether the other end is there. Which Link exists is chosen at BUILD time:
//   pio run -e usb   -> link_usb.cpp   (UART0 through the board's USB bridge)
//   pio run -e wifi  -> link_wifi.cpp  (a TCP server; ROS connects out to it)
//
// Everything above this line (parser, dispatcher, controller) is identical in both.
#pragma once
#include <stddef.h>
#include <stdint.h>

class Link {
 public:
  virtual ~Link() {}

  virtual void begin() = 0;      // start the hardware (called once, from setup())
  virtual void service() = 0;    // housekeeping: reconnect, accept a new client (called often)
  virtual bool connected() = 0;  // is anyone on the other end?

  // Non-blocking: returns the number of bytes copied into buf (0 if nothing waiting).
  virtual size_t read(uint8_t* buf, size_t cap) = 0;
  virtual size_t write(const uint8_t* buf, size_t len) = 0;
};

// The one transport this build was configured with.
Link& transport();
