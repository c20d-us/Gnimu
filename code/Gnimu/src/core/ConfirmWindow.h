// Gnimu - GNSS+IMU streaming telemetry
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

#pragma once

#include <stdint.h>
#include <string.h>

#include "ConsoleReply.h"

namespace gnimu {

// A command that erases something takes two writes (Gnimu protocol,
// Control, Confirming), over Control and on the USB console alike: the first
// is answered "confirm", and the same command again within `windowMs` goes
// ahead. Any other command in between, or the time running out, cancels it.
// Commands are told apart by a line naming the command and its argument:
// Control's echo line, or the USB console's own. Pure logic.
class ConfirmWindow {
 public:
  explicit ConfirmWindow(uint32_t windowMs) : windowMs_(windowMs) {}

  // Every command that runs, by its line. True: go ahead. False: ask for
  // the second write (`needsConfirm` and not yet confirmed).
  bool check(const char (&echo)[kConsoleEchoBytes + 1], bool needsConfirm, uint32_t nowMs) {
    const bool confirmed = armed_ && nowMs - armedMs_ < windowMs_ && strcmp(echo, echo_) == 0;
    armed_ = needsConfirm && !confirmed;
    if (armed_) {
      memcpy(echo_, echo, sizeof(echo_));
      armedMs_ = nowMs;
    }
    return !needsConfirm || confirmed;
  }

  // The client left: what it asked for goes with it.
  void cancel() { armed_ = false; }

 private:
  uint32_t windowMs_;
  bool armed_ = false;
  uint32_t armedMs_ = 0;
  char echo_[kConsoleEchoBytes + 1] = {};
};

}  // namespace gnimu
