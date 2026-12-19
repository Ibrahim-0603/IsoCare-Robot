// ultrasonic.h - three HC-SR04 sensors, measured one at a time without ever blocking.
//
// How it works:
//   * Every ULTRASONIC_SLOT_MS one sensor gets a 10 us trigger pulse (front, left, right, ...).
//     One at a time, so one sensor never hears another one's ping.
//   * The echo pin has an interrupt on both edges. The interrupt only stores the time of the
//     rising edge and works out the pulse width on the falling edge; nothing else.
//   * poll() is called every millisecond or so by the sensors task. It starts the next slot
//     when it is due and picks up the finished echo (or notices the timeout).
//
// The distances are in millimetres; ctl::kRangeInvalid (0xFFFF) means "no echo".
#pragma once
#include <stdint.h>

#include "obstacle.h"

namespace ultra {

// Set up the pins and attach the echo interrupts. Call it from the task that will call poll().
void begin();

// Call often (about every millisecond). Returns true when one sensor has just finished
// (an echo arrived or it timed out); `out` then holds the newest distance of all three.
bool poll(uint32_t now_us, ctl::Ranges& out);

}  // namespace ultra
