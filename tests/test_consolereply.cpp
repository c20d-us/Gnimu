// Gnimu - GNSS+IMU streaming telemetry
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

// A BLE Console reply: text then the end byte 0x04, in chunks of at most
// MTU - 3 bytes, resent when the stack was busy, and dropped on disconnect.

#include <assert.h>
#include <stdio.h>
#include <string.h>

#include <string>

#include "../code/Gnimu/src/core/ConsoleReply.h"

using namespace gnimu;

static std::string drain(ConsoleReply<1024>& r, uint16_t mtu) {
  std::string out;
  while (r.sending()) {
    const char* data = nullptr;
    const size_t n = r.chunk(mtu, data);
    assert(n > 0 && n <= static_cast<size_t>(mtu - 3));
    out.append(data, n);
    r.sent(n);
  }
  return out;
}

static void testChunksAndEnd() {
  ConsoleReply<1024> r;
  std::string text(500, 'a');
  r.begin();
  r.append(text.c_str(), text.size());
  assert(!r.sending());  // not until finished
  r.finish();
  const std::string out = drain(r, 247);
  assert(out.size() == 501 && out.back() == 0x04 && out.compare(0, 500, text) == 0);
}

static void testDefaultMtu() {
  ConsoleReply<1024> r;
  r.begin();
  r.append("hello world, this is longer than twenty bytes", 45);
  r.finish();
  int chunks = 0;
  while (r.sending()) {
    const char* data = nullptr;
    const size_t n = r.chunk(23, data);
    assert(n <= 20);
    r.sent(n);
    chunks++;
  }
  assert(chunks == 3);  // 46 bytes in 20-byte notifications
}

// Busy: the same chunk until it's sent.
static void testResendAfterBusy() {
  ConsoleReply<1024> r;
  r.begin();
  r.append("abcdef", 6);
  r.finish();
  const char* first = nullptr;
  const size_t n = r.chunk(8, first);  // 5 bytes
  const char* again = nullptr;
  assert(r.chunk(8, again) == n && again == first);  // not sent yet: the same
  r.sent(n);
  const char* next = nullptr;
  assert(r.chunk(8, next) == 2 && next[0] == 'f' && next[1] == 0x04);
}

static void testCancelAndFull() {
  ConsoleReply<16> r;
  r.begin();
  r.append("0123456789abcdefghij", 20);  // more than fits: cut, the end byte kept
  r.finish();
  ConsoleReply<16> copy = r;
  (void)copy;
  const char* data = nullptr;
  assert(r.chunk(247, data) == 16 && data[15] == 0x04);
  r.cancel();
  assert(!r.sending());
  // space/commit: text written in place.
  r.begin();
  const int n = snprintf(r.space(), r.room() + 1, "%s", "hi");
  r.commit(static_cast<size_t>(n));
  r.finish();
  assert(r.chunk(247, data) == 3 && memcmp(data, "hi\x04", 3) == 0);
}

static void testEcho() {
  char echo[kConsoleEchoBytes + 1];
  assert(consoleEcho(echo, "e 10\r\n") == 7 && strcmp(echo, "> E 10\n") == 0);
  // Only CR and LF: nothing to answer.
  assert(consoleEcho(echo, "\r\n") == 0 && echo[0] == '\0');
  // Not printable ASCII shows as '?'; cut to kConsoleEchoMax.
  assert(consoleEcho(echo, "d\x01\xC3") == 6 && strcmp(echo, "> D??\n") == 0);
  char longer[64];
  memset(longer, 'x', sizeof(longer) - 1);
  longer[sizeof(longer) - 1] = '\0';
  assert(consoleEcho(echo, longer) == kConsoleEchoBytes);
}

static void testGate() {
  ConsoleGate g(500);
  char echo[kConsoleEchoBytes + 1];
  assert(g.command("\n", 0, false, echo) == ConsoleGate::Action::Ignore);
  assert(g.command("D", 1000, false, echo) == ConsoleGate::Action::Run);
  // Sooner than half a second after the last: busy now.
  assert(g.command("V", 1400, false, echo) == ConsoleGate::Action::BusyNow && strcmp(echo, "> V\n") == 0);
  assert(g.command("V", 1500, false, echo) == ConsoleGate::Action::Run);
  // While a reply goes out, the last command is owed busy once it's done.
  assert(g.command("D", 3000, true, echo) == ConsoleGate::Action::BusyLater);
  assert(g.command("E", 3001, true, echo) == ConsoleGate::Action::BusyLater);
  assert(g.takeBusy(echo) && strcmp(echo, "> E\n") == 0);
  assert(!g.takeBusy(echo));
  // A client that leaves is owed nothing.
  g.command("P", 4000, true, echo);
  g.cancel();
  assert(!g.takeBusy(echo));
}

int main() {
  testEcho();
  testGate();
  testChunksAndEnd();
  testDefaultMtu();
  testResendAfterBusy();
  testCancelAndFull();
  puts("consolereply: all tests passed");
  return 0;
}
