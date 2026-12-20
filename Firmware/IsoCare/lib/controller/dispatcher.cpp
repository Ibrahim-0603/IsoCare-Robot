#include "dispatcher.h"

namespace ctl {

Dispatch dispatch(const proto::Frame& frame) {
  Dispatch d{};
  d.event.kind = Event::Kind::None;
  d.reply = false;

  switch (frame.type) {
    case static_cast<uint8_t>(proto::MsgType::DriveCmd): {
      proto::DriveCmd cmd{};
      if (proto::decode(frame.payload, frame.len, cmd) == proto::AckStatus::Ok) {
        d.event.kind = Event::Kind::Drive;
        d.event.drive = cmd;
      }
      // Malformed DRIVE_CMD: dropped silently (it is never ACKed).
      break;
    }

    case static_cast<uint8_t>(proto::MsgType::SystemCmd): {
      proto::SystemCmd cmd{};
      if (proto::decode(frame.payload, frame.len, cmd) == proto::AckStatus::Ok) {
        d.event.kind = Event::Kind::System;
        d.event.system = cmd;
      } else {
        d.reply = true;
        d.ack = proto::Ack{frame.type, proto::AckStatus::BadPayload};
      }
      break;
    }

    case static_cast<uint8_t>(proto::MsgType::MeasureCmd): {
      proto::MeasureCmd cmd{};
      if (proto::decode(frame.payload, frame.len, cmd) == proto::AckStatus::Ok) {
        d.event.kind = Event::Kind::Measure;
        d.event.measure = cmd;
      } else {
        d.reply = true;
        d.ack = proto::Ack{frame.type, proto::AckStatus::BadPayload};
      }
      break;
    }

    default:
      d.reply = true;
      d.ack = proto::Ack{frame.type, proto::AckStatus::UnknownType};
      break;
  }
  return d;
}

}  // namespace ctl
