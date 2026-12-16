// Gnimu - GNSS+IMU streaming telemetry
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

#pragma once

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

namespace gnimu {

// When the device accepts a new BLE bond (Gnimu protocol, Bonding): for a
// fixed time after it opens, and only while a bond slot is free. A new bond
// closes it, so each opening lets in one phone. The bond count comes from the
// BLE stack on every call, so nothing here can drift from what's stored.
class BondWindow {
 public:
  BondWindow(uint32_t lengthMs, uint8_t maxBonds) : lengthMs_(lengthMs), maxBonds_(maxBonds) {}

  // Opens it for the full length from now, unless every slot is taken. True
  // if it's open afterwards.
  bool open(uint8_t bonds, uint32_t nowMs) {
    if (bonds >= maxBonds_) return false;
    open_ = true;
    endMs_ = nowMs + lengthMs_;
    return true;
  }

  void close() { open_ = false; }

  // True once, on the call that finds its time has run out.
  bool expire(uint32_t nowMs) {
    if (!open_ || static_cast<int32_t>(nowMs - endMs_) < 0) return false;
    open_ = false;
    return true;
  }

  bool isOpen() const { return open_; }
  uint8_t maxBonds() const { return maxBonds_; }
  uint32_t lengthS() const { return lengthMs_ / 1000; }

  // Rounded up, so an open window never reads 0 s; 0 once it's closed or its
  // time is up.
  uint32_t secondsLeft(uint32_t nowMs) const {
    const int32_t leftMs = static_cast<int32_t>(endMs_ - nowMs);
    return open_ && leftMs > 0 ? (static_cast<uint32_t>(leftMs) + 999) / 1000 : 0;
  }

  // The USB console's S line, such as "bonding window open for 87 s, 1 of 3
  // bonds kept". Truncated, never overrun; returns the length.
  size_t formatStatus(char* buf, size_t cap, uint8_t bonds, uint32_t nowMs) const {
    const uint32_t left = secondsLeft(nowMs);
    char window[40];
    if (left) {
      snprintf(window, sizeof(window), "bonding window open for %lu s", static_cast<unsigned long>(left));
    } else {
      snprintf(window, sizeof(window), "bonding window closed");
    }
    const int n = snprintf(buf, cap, "%s, %u of %u bonds kept", window, static_cast<unsigned>(bonds),
                           static_cast<unsigned>(maxBonds_));
    if (n < 0 || cap == 0) return 0;
    return static_cast<size_t>(n) < cap ? static_cast<size_t>(n) : cap - 1;
  }

 private:
  uint32_t lengthMs_;
  uint32_t endMs_ = 0;
  uint8_t maxBonds_;
  bool open_ = false;
};

}  // namespace gnimu
