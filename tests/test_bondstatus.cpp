// Gnimu - GNSS+IMU streaming telemetry
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "../code/Gnimu/src/core/BondStatus.h"

using namespace gnimu;

// S: each case an app tells apart, and the USB form without a client.
static void testBondStatus() {
  char buf[96];
  BondStatus s;
  s.maxBonds = 3;
  s.client = BondStatus::Client::NotBonded;
  s.windowLeftS = 87;
  s.bonds = 1;
  formatBondStatus(buf, sizeof(buf), s);
  assert(strcmp(buf, "not bonded - bonding window open for 87 s, 1 of 3 bonds kept\n") == 0);
  s.client = BondStatus::Client::Bonded;
  s.windowLeftS = 0;
  s.bonds = 2;
  formatBondStatus(buf, sizeof(buf), s);
  assert(strcmp(buf, "bonded - bonding window closed, 2 of 3 bonds kept\n") == 0);
  s.client = BondStatus::Client::None;
  s.bonds = 3;
  const size_t n = formatBondStatus(buf, sizeof(buf), s);
  assert(strcmp(buf, "bonding window closed, 3 of 3 bonds kept\n") == 0 && n == strlen(buf));
  // Cut short, never overrun.
  char small[12];
  assert(formatBondStatus(small, sizeof(small), s) < sizeof(small) && strlen(small) < sizeof(small));
}

int main() {
  testBondStatus();
  puts("bondstatus: all tests passed");
  return 0;
}
