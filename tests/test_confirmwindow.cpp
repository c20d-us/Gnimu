// Gnimu - GNSS+IMU streaming telemetry
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

// Two writes for a command that erases something (Gnimu protocol,
// Confirming): the same command again within the window goes ahead; another
// command in between, or the window running out, cancels it.

#include <assert.h>
#include <stdint.h>
#include <stdio.h>

#include "../code/Gnimu/src/core/ConfirmWindow.h"

using namespace gnimu;

typedef char Echo[kConsoleEchoBytes + 1];

constexpr uint32_t kWindow = 10000;

static void testSecondWriteConfirms() {
  ConfirmWindow c(kWindow);
  Echo u, r, p;
  consoleEcho(u, "U");
  consoleEcho(r, "R");
  consoleEcho(p, "PROFILE BMW-F87");
  // A command that needs none goes at once.
  assert(c.check(r, false, 0));
  // The first U asks; the same again within the window goes, lower case and CR LF too.
  assert(!c.check(u, true, 1000));
  Echo u2;
  consoleEcho(u2, "u\r\n");
  assert(c.check(u2, true, 10999));
  // Once done, the next U starts over.
  assert(!c.check(u, true, 12000));
  // Too late: it asks again.
  assert(!c.check(u, true, 22000));
  // Another command in between cancels it.
  assert(c.check(r, false, 22500));
  assert(!c.check(u, true, 23000));
  // So does a different command that needs confirming: each asks for itself.
  assert(!c.check(p, true, 23500));
  assert(!c.check(u, true, 24000));
  assert(c.check(u, true, 24500));
  // Leaving cancels it.
  assert(!c.check(p, true, 40000));
  c.cancel();
  assert(!c.check(p, true, 40500));
}

// The argument counts: the same command with another argument asks again.
static void testArgumentCounts() {
  ConfirmWindow c(kWindow);
  Echo a, b;
  consoleEcho(a, "PROFILE A");
  consoleEcho(b, "PROFILE B");
  assert(!c.check(a, true, 0));
  assert(!c.check(b, true, 100));
  assert(c.check(b, true, 200));
}

static void testWindowEdges() {
  ConfirmWindow c(kWindow);
  Echo u;
  consoleEcho(u, "U");
  c.check(u, true, 0);
  assert(c.check(u, true, kWindow - 1));
  c.check(u, true, 0);
  assert(!c.check(u, true, kWindow));  // at the window's end: too late, and it re-arms
  assert(c.check(u, true, kWindow + 1));
}

// The millisecond count wraps after 49 days.
static void testClockWrap() {
  ConfirmWindow c(kWindow);
  Echo u;
  consoleEcho(u, "U");
  const uint32_t t = 0xFFFFFFFFu - 2000;
  c.check(u, true, t);
  assert(c.check(u, true, t + 5000));
  c.check(u, true, t);
  assert(!c.check(u, true, t + 20000));
}

int main() {
  testSecondWriteConfirms();
  testArgumentCounts();
  testWindowEdges();
  testClockWrap();
  printf("test_confirmwindow: ok\n");
  return 0;
}
