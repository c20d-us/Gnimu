// Gnimu - GNSS+IMU streaming telemetry
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

#include <assert.h>
#include <stdio.h>
#include <string.h>

#include <initializer_list>

#include "../code/Gnimu/src/core/ConsoleHelp.h"

using namespace gnimu;

// Columns of a UTF-8 line: one per character.
static size_t columns(const char* s, size_t n) {
  size_t c = 0;
  for (size_t i = 0; i < n; i++)
    if ((static_cast<unsigned char>(s[i]) & 0xC0) != 0x80) c++;
  return c;
}

// Every line within the D report's 73 columns.
static void checkWidth(const char* buf, size_t n) {
  assert(n > 0 && buf[n - 1] == '\n');
  size_t start = 0;
  for (size_t i = 0; i < n; i++) {
    if (buf[i] != '\n') continue;
    assert(columns(buf + start, i - start) <= 73);
    start = i + 1;
  }
}

static void testWithControl() {
  char buf[640];
  for (bool off : {false, true}) {
    const size_t n = formatConsoleHelp(buf, sizeof(buf), 3600, off, true);
    assert(n + 1 < sizeof(buf));
    checkWidth(buf, n);
    for (const char* want : {"D report", "E event log", "E n", "V version", "P protocol", "S BLE bonding",
                             "A number 0-3600", "0 stops", "USB or BLE Control: C clear counters",
                             "T re-trim IMU", "R restart", "G reset GNSS", "B bonding window",
                             "U forget bonds", "G and U go ahead when sent twice within 10 s",
                             "USB only: L status on/off (up to 3600 lines)"})
      assert(strstr(buf, want) != nullptr);
    assert((strstr(buf, "O System OFF") != nullptr) == off);
  }
}

// A protocol without Control: no bonding, and every change is USB only.
static void testWithoutControl() {
  char buf[640];
  for (bool off : {false, true}) {
    const size_t n = formatConsoleHelp(buf, sizeof(buf), 3600, off, false);
    checkWidth(buf, n);
    assert(strstr(buf, "USB only: C clear counters") != nullptr);
    assert(strstr(buf, "L status on/off (up to 3600 lines)") != nullptr);
    assert(strstr(buf, "G goes ahead when sent twice within 10 s") != nullptr);
    for (const char* absent : {"BLE Control", "S BLE", "B bonding", "U forget"}) assert(strstr(buf, absent) == nullptr);
    assert((strstr(buf, "O System OFF") != nullptr) == off);
  }
}

static void testTruncates() {
  char buf[16];
  const size_t n = formatConsoleHelp(buf, sizeof(buf), 3600, true, true);
  assert(n == sizeof(buf) - 1 && buf[n] == '\0');
  assert(formatConsoleHelp(buf, 0, 3600, true, true) == 0);
}

int main() {
  testWithControl();
  testWithoutControl();
  testTruncates();
  printf("consolehelp: all tests passed\n");
  return 0;
}
