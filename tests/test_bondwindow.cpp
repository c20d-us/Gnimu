// Gnimu - GNSS+IMU streaming telemetry
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "../code/Gnimu/src/core/BondWindow.h"

using namespace gnimu;

static void testOpensForItsLength() {
  BondWindow w(120000, 3);
  assert(!w.isOpen() && w.secondsLeft(0) == 0);
  assert(w.open(0, 1000));
  assert(w.isOpen() && w.secondsLeft(1000) == 120);
  // Rounded up: an open window never reads 0 s.
  assert(w.secondsLeft(120999) == 1);
  assert(!w.expire(120999));
  assert(w.expire(121000) && !w.isOpen());
  // Only the first call after the time is up reports it.
  assert(!w.expire(121001));
}

static void testFullNeverOpens() {
  BondWindow w(120000, 3);
  assert(w.open(2, 0));
  w.close();
  assert(!w.open(3, 0) && !w.isOpen());
  assert(!w.open(4, 0));
}

static void testReopeningRestartsTheTime() {
  BondWindow w(120000, 3);
  w.open(0, 0);
  w.open(1, 100000);
  assert(w.secondsLeft(100000) == 120 && !w.expire(150000));
}

static void testCloseEndsIt() {
  BondWindow w(120000, 3);
  w.open(0, 0);
  w.close();
  assert(!w.isOpen() && w.secondsLeft(10) == 0 && !w.expire(200000));
}

static void testWrapsWithTheClock() {
  BondWindow w(120000, 3);
  const uint32_t start = 0xFFFFFFFFu - 1000;
  w.open(0, start);
  assert(w.secondsLeft(start + 61000) == 59 && !w.expire(start + 61000));
  assert(w.expire(start + 120000));
}

static void testStatusLine() {
  BondWindow w(120000, 3);
  char buf[96];
  w.open(1, 0);
  size_t n = w.formatStatus(buf, sizeof(buf), 1, 33000);
  assert(strcmp(buf, "bonding window open for 87 s, 1 of 3 bonds kept") == 0 && n == strlen(buf));
  w.close();
  w.formatStatus(buf, sizeof(buf), 3, 33000);
  assert(strcmp(buf, "bonding window closed, 3 of 3 bonds kept") == 0);
  // Past its time but not yet expired: still reads closed, never "0 s".
  w.open(0, 0);
  w.formatStatus(buf, sizeof(buf), 0, 200000);
  assert(strcmp(buf, "bonding window closed, 0 of 3 bonds kept") == 0);
  // Cut off, never overrun.
  char tiny[8];
  assert(w.formatStatus(tiny, sizeof(tiny), 0, 0) == 7 && tiny[7] == '\0');
}

int main() {
  testOpensForItsLength();
  testFullNeverOpens();
  testReopeningRestartsTheTime();
  testCloseEndsIt();
  testWrapsWithTheClock();
  testStatusLine();
  puts("bondwindow: all tests passed");
  return 0;
}
