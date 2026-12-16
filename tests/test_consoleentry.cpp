// Gnimu - GNSS+IMU streaming telemetry
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

#include <assert.h>
#include <stdio.h>
#include <string.h>

#include <initializer_list>

#include "../code/Gnimu/src/core/ConsoleEntry.h"

using namespace gnimu;

using Entry = ConsoleEntry<3600>;
static_assert(Entry::kCapacity == 6, "\"E \" and 3600's four digits");
static_assert(ConsoleEntry<300>::kCapacity == 5, "capacity follows the cap");
static_assert(ConsoleEntry<99999>::kCapacity == 7, "capacity follows the cap");

// Feeds every byte; returns the last non-None result (None if there was none).
static EntryResult feedAll(Entry& e, const char* s) {
  EntryResult last;
  for (; *s; s++) {
    const EntryResult r = e.feed(*s);
    if (r.kind != EntryKind::None) last = r;
  }
  return last;
}

static void testCommands() {
  Entry e;
  struct Case {
    const char* text;
    CommandKind kind;
  };
  const Case cases[] = {{"D\n", CommandKind::Report},
                        {"C\r", CommandKind::Clear},
                        {"V\r\n", CommandKind::Version},
                        {"L\n", CommandKind::ToggleStatus},
                        {"T\n", CommandKind::Retrim},
                        {"R\r", CommandKind::Restart},
                        {"O\r\n", CommandKind::SystemOff},
                        {"G\n", CommandKind::GnssReset},
                        {"S\n", CommandKind::BondStatus},
                        {"B\r", CommandKind::BondWindow},
                        {"U\n", CommandKind::ForgetBonds},
                        {"E\n", CommandKind::Events},
                        {"P\n", CommandKind::Protocol}};
  for (const Case& c : cases) {
    const EntryResult r = feedAll(e, c.text);
    assert(r.kind == EntryKind::Command && r.cmd == c.kind);
  }
}

static void testCounts() {
  Entry e;
  EntryResult r = feedAll(e, "3600\r\n");
  assert(r.kind == EntryKind::Count && r.count == 3600);
  r = feedAll(e, "0\n");
  assert(r.kind == EntryKind::Count && r.count == 0);
  r = feedAll(e, "007\n");
  assert(r.kind == EntryKind::Count && r.count == 7);
}

static void testTooLarge() {
  Entry e;
  assert(feedAll(e, "3601\n").kind == EntryKind::TooLarge);
  // More digits than fit is also just too large, not unrecognised.
  assert(feedAll(e, "123456789012\n").kind == EntryKind::TooLarge);
}

static void testLastEvents() {
  Entry e;
  EntryResult r = feedAll(e, "E 20\n");
  assert(r.kind == EntryKind::Command && r.cmd == CommandKind::Events && r.hasArg && r.arg == 20);
  r = feedAll(e, "E\n");
  assert(r.cmd == CommandKind::Events && !r.hasArg);
  assert(feedAll(e, "E 0\n").kind == EntryKind::TooLarge);
  assert(feedAll(e, "E 3601\n").kind == EntryKind::TooLarge);
  assert(feedAll(e, "E 12345\n").kind == EntryKind::TooLarge);
  assert(feedAll(e, "E 2x\n").kind == EntryKind::Unrecognised);
  assert(feedAll(e, "E \n").kind == EntryKind::Unrecognised);
  assert(feedAll(e, "D 20\n").kind == EntryKind::Unrecognised);
}

static void testUnrecognisedIsRejectedWhole() {
  Entry e;
  for (const char* s : {"Love\n", "DVL\n", "1g6\n", "1g6t\n", "d\n", " D\n"}) {
    assert(feedAll(e, s).kind == EntryKind::Unrecognised);
  }
  feedAll(e, "1g6\n");
  assert(strcmp(e.text(), "1g6") == 0 && !e.truncated());
}

static void testLongEntryEchoesWhatFit() {
  Entry e;
  assert(feedAll(e, "Lovely day\n").kind == EntryKind::Unrecognised);
  assert(strcmp(e.text(), "Lovely") == 0 && e.truncated());
}

static void testNonPrintableShownAsQuestionMark() {
  Entry e;
  assert(feedAll(e, "\x1b[A\n").kind == EntryKind::Unrecognised);
  assert(strcmp(e.text(), "?[A") == 0);
}

// CR+LF ends one entry, then an empty one; empty entries are None.
static void testEmptyEntriesAreNone() {
  Entry e;
  assert(e.feed('\r').kind == EntryKind::None);
  assert(e.feed('\n').kind == EntryKind::None);
  assert(e.feed('D').kind == EntryKind::None);  // not ended yet
  assert(e.feed('\r').kind == EntryKind::Command);
  assert(e.feed('\n').kind == EntryKind::None);
}

static void testResetAbandonsEntry() {
  Entry e;
  feedAll(e, "12");
  e.reset();
  const EntryResult r = feedAll(e, "3\n");
  assert(r.kind == EntryKind::Count && r.count == 3);
}

// Every command has one place over BLE, the same for both characteristics.
static void testBleRoutes() {
  const CommandKind report[] = {CommandKind::Report, CommandKind::Version, CommandKind::Protocol,
                                CommandKind::Events, CommandKind::BondStatus};
  const CommandKind control[] = {CommandKind::Clear, CommandKind::Retrim, CommandKind::Restart,
                                 CommandKind::GnssReset, CommandKind::BondWindow, CommandKind::ForgetBonds};
  for (CommandKind k : report) {
    assert(bleRoute(k, true) == BleRoute::Report && bleRoute(k, false) == BleRoute::Report);
  }
  for (CommandKind k : control) {
    assert(bleRoute(k, true) == BleRoute::Control && bleRoute(k, false) == BleRoute::Control);
  }
  assert(bleRoute(CommandKind::SystemOff, true) == BleRoute::Control);
  assert(bleRoute(CommandKind::SystemOff, false) == BleRoute::UsbOnly);
  assert(bleRoute(CommandKind::ToggleStatus, true) == BleRoute::UsbOnly);
  assert(bleRoute(CommandKind::None, true) == BleRoute::UsbOnly);
  // Only U and G erase; only R, O and G end the connection.
  for (uint8_t i = 0; i <= static_cast<uint8_t>(CommandKind::Protocol); i++) {
    const CommandKind k = static_cast<CommandKind>(i);
    assert(needsConfirm(k) == (k == CommandKind::ForgetBonds || k == CommandKind::GnssReset));
    assert(endsConnection(k) ==
           (k == CommandKind::Restart || k == CommandKind::SystemOff || k == CommandKind::GnssReset));
    // Whatever erases or ends the connection changes the device.
    if (needsConfirm(k) || endsConnection(k)) assert(bleRoute(k, true) == BleRoute::Control);
  }
}

int main() {
  testBleRoutes();
  testCommands();
  testCounts();
  testTooLarge();
  testLastEvents();
  testUnrecognisedIsRejectedWhole();
  testLongEntryEchoesWhatFit();
  testNonPrintableShownAsQuestionMark();
  testEmptyEntriesAreNone();
  testResetAbandonsEntry();
  printf("consoleentry: all tests passed\n");
  return 0;
}
