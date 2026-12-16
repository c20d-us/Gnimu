// Gnimu - GNSS+IMU streaming telemetry
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "../core/ConsoleEntry.h"
#include "../core/EventLog.h"
#include "../core/Report.h"
#include "../core/StatusLine.h"
#include "SystemConfig.h"

namespace gnimu {

static_assert(config::kConsoleTxBufferBytes >= 2 * kReportMaxBytes,
              "the ESP32 console buffer must hold a whole report plus its per-write overhead");

// One poll() result: a command letter, a status count, or neither.
struct ConsoleCommand {
  CommandKind kind = CommandKind::None;
  bool hasCount = false;
  uint32_t count = 0;    // valid only when hasCount
  bool hasArg = false;   // "E 20"
  uint32_t arg = 0;      // valid only when hasArg
};

// Serial commands in, diagnostics report out. Nothing prints unless asked.
class Console {
 public:
  void begin();
  // Reads waiting input as entries ended by Enter: 'D' report, 'C' clear,
  // 'V' version, 'L' toggles status reporting (at most kStatusMaxCount
  // lines), 'T' re-trims the IMU, 'R' restarts, 'G' resets the GNSS (asked
  // twice), 'O' enters System OFF, 'E' prints the event log ('E n' its last
  // n lines), 'P' the protocol setup, 'S', 'B' and 'U' manage BLE bonds, or a
  // number 0..kStatusMaxCount arms exactly that many status reports. Anything else is rejected whole, with
  // a message. Each call
  // handles at most one entry and reads at most the longest valid entry's
  // bytes, so a paste can't hold up the loop; the rest waits for later calls.
  ConsoleCommand poll();
  void printReport(const JobTable& jobs, const DeviceStatus& status);
  // Text of several '\n'-separated lines, sent a line at a time like a report.
  // `keep` also adds them to the event log, as log() does.
  void print(const char* text, size_t n, bool keep = false);
  // Boot-time and exception messages; one line each, kept in the event log.
  void log(const char* fmt, ...) __attribute__((format(printf, 2, 3)));
  // The E command: the event log, or its last `lastN` lines when non-zero.
  // Printed straight from the log, never added to it.
  void printEvents(size_t lastN);
  // The same text for `buf`, lines ended by '\n'; truncated, never overrun.
  size_t formatEvents(char* buf, size_t cap, size_t lastN) const;
  // Lets queued output reach the host before a reset or System OFF.
  void flush();
  // Bytes thrown away because the host stopped reading; C clears.
  uint32_t dropped() const { return dropped_; }
  void clearDropped() { dropped_ = 0; }

 private:
  void emit(const char* text, size_t n);
  void sendLine(const char* line, size_t len);
  void keep(const char* line, size_t len);

  ConsoleEntry<config::kStatusMaxCount> entry_;
  EventLog<config::kBootLogBytes, config::kEventLogBytes> events_;
  uint32_t dropped_ = 0;
};

}  // namespace gnimu
