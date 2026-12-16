// Gnimu - GNSS+IMU streaming telemetry
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "../core/BondStatus.h"
#include "../core/BondWindow.h"
#include "../core/ConfirmWindow.h"
#include "../core/ConsoleEntry.h"
#include "../core/ConsoleReply.h"
#include "../peripherals/ble/BleTransport.h"
#include "../platform/Board.h"
#include "Console.h"
#include "Diagnostics.h"
#include "SystemConfig.h"
#include "protocol/Protocol.h"

namespace gnimu {

// The BLE Console and Control (Gnimu protocol, docs/frame.md, Console and
// Control). Console: commands any client writes, the report-only ones
// answered and those that change the device refused, with the replies and
// live status lines sent back a notification at a time. Control: commands
// that change the device, from a bonded client, carried out by App and
// answered ok, confirm, busy or error. Each does nothing for a protocol
// without it.
// The S command's facts, for the USB console or (`forClient`) a BLE client,
// whose own bond it adds.
inline BondStatus bondStatus(const BleTransport& ble, const BondWindow& window, bool forClient, uint32_t nowMs) {
  BondStatus s;
  if (forClient) s.client = ble.clientBonded() ? BondStatus::Client::Bonded : BondStatus::Client::NotBonded;
  s.windowLeftS = window.secondsLeft(nowMs);
  s.bonds = ble.bondCount();
  s.maxBonds = window.maxBonds();
  return s;
}

class BleConsole {
 public:
  BleConsole(BleTransport& ble, Console& console, Diagnostics& diagnostics, const BondWindow& bondWindow)
      : ble_(ble), console_(console), diagnostics_(diagnostics), bondWindow_(bondWindow) {}

  // Every BLE job. One notification of a reply per run, Control's first,
  // keeps the frames, notified as each epoch arrives, ahead of them. A client
  // that leaves takes its replies, owed "busy"s, confirm and status lines
  // with it. True, once, when an action App put off (controlResult) is due:
  // its reply has gone out, or the client has left, and kControlActDelayMs
  // have passed.
  bool update(uint32_t nowMs);
  // Every console job. Console commands are answered here; a Control
  // command that has passed every check is returned for App to carry out
  // (kind None for none), and App answers it with controlResult().
  ConsoleCommand poll(uint32_t nowMs);
  // App's result for the Control command poll() returned: `error` nullptr
  // for ok, else the reason. `later`: App acts once the reply is out, when
  // update() says so (R, O and G, which end the connection).
  void controlResult(const char* error, bool later);
  // A status line for the client, unless a Console reply is still going out.
  void statusLine(const char* line, size_t n);

 private:
  static constexpr bool kHasConsole = Protocol::kConsoleChar != kBleNoChar;
  static constexpr bool kHasControl = Protocol::kControlChar != kBleNoChar;

  // One command collected from a characteristic's writes, up to the '\n'
  // the transport ends each with. Past what an echo shows it's unrecognised
  // anyway, so the rest is dropped.
  struct Written {
    char text[kConsoleEchoMax + 1] = {};
    size_t len = 0;
    // True when `c` ends a command, now in `text`.
    bool feed(uint8_t c) {
      if (c == '\n') {
        text[len] = '\0';
        len = 0;
        return true;
      }
      // A NUL would end the text early; the echo shows it as '?' instead.
      if (len < kConsoleEchoMax) text[len++] = c ? static_cast<char>(c) : '\x01';
      return false;
    }
  };

  void command(const char* written, uint32_t nowMs);
  ConsoleCommand control(const char* written, uint32_t nowMs);
  // Parses one written command as the USB console would; a write needs no
  // line ending.
  EntryResult parse(const char* written);
  // A Control reply, also logged: the echo line, the result, the line's end.
  void controlReply(const char* echo, const char* result, const char* reason = "");

  BleTransport& ble_;
  Console& console_;
  Diagnostics& diagnostics_;
  const BondWindow& bondWindow_;
  ConsoleEntry<config::kStatusMaxCount> entry_;

  // A build without a Console or Control never fills its reply.
  ConsoleReply<kHasConsole ? config::kBleReplyBytes : 1> reply_;
  ConsoleGate gate_{config::kBleCommandGapMs};
  Written consoleIn_;

  ConsoleReply<kHasControl ? config::kControlReplyBytes : 1> controlReply_;
  ConsoleGate controlGate_{config::kBleCommandGapMs};
  ConfirmWindow confirm_{config::kConfirmWindowMs};
  Written controlIn_;
  char controlEcho_[kConsoleEchoBytes + 1] = {};  // the command poll() returned
  bool answering_ = false;                        // ... and App hasn't answered yet
  bool actPending_ = false;                       // App acts once the reply is out
  bool actTimed_ = false;                         // ... at actAtMs_
  uint32_t actAtMs_ = 0;
};

}  // namespace gnimu
