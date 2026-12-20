// dispatcher.h - decides what a received frame means (comms side of the firmware).
//
// The comms task parses bytes into frames, then asks dispatch() what to do:
//   * hand an Event to the control task (a drive command, a system command), and/or
//   * send an immediate ACK that needs no controller state (bad payload, unknown type).
//
// ACKs that depend on controller state (for example "Busy" while the gyro calibrates)
// are NOT made here: the controller makes them when it applies the event.
//
// Pure logic, no Arduino headers. An Event is a plain struct so it can travel through
// a FreeRTOS queue by copy.
#pragma once
#include <stdint.h>

#include "frame.h"
#include "message.h"

namespace ctl {

struct Event {
  enum class Kind : uint8_t {
    None = 0,
    Drive,     // a valid DRIVE_CMD arrived
    System,    // a valid SYSTEM_CMD arrived
    Measure,   // a valid MEASURE_CMD arrived
    LinkLost,  // the transport dropped (made by the comms task, never by a frame)
  };
  Kind kind;
  proto::DriveCmd drive;
  proto::SystemCmd system;
  proto::MeasureCmd measure;
};

struct Dispatch {
  Event event;       // event.kind == None means nothing for the controller
  bool reply;        // true: send `ack` right away
  proto::Ack ack;
};

// Rules (protocol.md):
//  * DRIVE_CMD is never ACKed. A malformed one is dropped and does NOT refresh the watchdog.
//  * SYSTEM_CMD and MEASURE_CMD with a bad payload get ACK BadPayload.
//  * Any other TYPE with a valid checksum gets ACK UnknownType, including DRAWER_CMD (0x02),
//    which is not implemented yet (message layer slice 2b).
Dispatch dispatch(const proto::Frame& frame);

}  // namespace ctl
