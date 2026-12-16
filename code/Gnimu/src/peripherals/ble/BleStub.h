// Gnimu - GNSS+IMU streaming telemetry
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "../../app/Console.h"
#include "../../core/BleProfile.h"
#include "../../core/BleStats.h"

namespace gnimu {

// Stand-in for a board with no BLE transport. It never connects, so nothing
// is ever sent, and the boot log says so plainly.
class BleStub {
 public:
  // True: there's no stack to fail, and a board without BLE still runs.
  bool begin(const BleProfile&, const char*, const char*, Console& log) {
    log.log("BLE: not implemented on this board yet - no telemetry will be sent");
    return true;
  }
  void end() {}
  void update() {}
  bool connected() const { return false; }
  bool send(uint8_t, const uint8_t*, size_t) { return false; }
  size_t read(uint8_t, uint8_t*, size_t) { return 0; }
  BleSend sendText(uint8_t, const char*, size_t) { return BleSend::NotListening; }
  uint16_t mtu() const { return 23; }
  void setBatteryPercent(uint8_t) {}
  BleStats stats() const { return {}; }
  void clearStats() {}
  void setPairingAllowed(bool) {}
  bool takeBondAdded() { return false; }
  bool takePairingRefused() { return false; }
  uint8_t bondCount() const { return 0; }
  bool clientBonded() const { return false; }
  void clearBonds() {}
  bool forgetOtherBonds() { return false; }
};

}  // namespace gnimu
