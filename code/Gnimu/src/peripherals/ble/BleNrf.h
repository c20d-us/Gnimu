// Gnimu - GNSS+IMU streaming telemetry
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "../../app/Console.h"
#include "../../core/BleProfile.h"
#include "../../core/BleStats.h"
#include "BleLink.h"

namespace gnimu {

// Protocol-agnostic BLE peripheral on the nRF52's Bluefruit stack, laid out
// from a BleProfile exactly like BleEsp32: the services and characteristics it
// lists, plus Device Information and Battery. Same contract too -
// a frame the peer's MTU can't carry whole is refused, never split. Bluefruit
// runs its callbacks in its own tasks, so they only update atomics and queue
// inbound bytes; logging happens on the loop.
class BleNrf {
 public:
  // Starts advertising as `name`. The first call brings up the stack and GATT
  // table; a call after end() just resumes advertising. Idempotent.
  // True once advertising; false if the stack or advertising failed to
  // start, which leaves nothing for a client to connect to.
  bool begin(const BleProfile& profile, const char* name, const char* serial, Console& log);
  // Stops advertising and drops any connection; begin() can follow. Idempotent.
  void end();
  // Loop housekeeping: logs connection edges. Bluefruit restarts advertising
  // after a disconnect on its own.
  void update();
  bool connected() const;
  // Notifies one frame on characteristic `index` of the profile. False (not
  // sent) when there's no connection, the peer hasn't enabled notifications,
  // its MTU can't carry the whole frame, or the send queue stayed full for
  // 100 ms.
  bool send(uint8_t index, const uint8_t* data, size_t len);
  // Bytes the peer wrote to characteristic `index`, in arrival order, each
  // write ended by '\n' on a Commands characteristic. Always 0 for a
  // characteristic that isn't writable, or kBleNoChar.
  size_t read(uint8_t index, uint8_t* out, size_t max);
  // Notifies one piece of a text reply on characteristic `index`, at most
  // MTU - 3 bytes (the caller splits replies to fit). Busy, without waiting,
  // while the stack's queue has no room to spare for the next frame. Not
  // counted in stats(), which are the telemetry's.
  BleSend sendText(uint8_t index, const char* data, size_t len);
  // The peer's ATT MTU; 23, the default, until the client raises it.
  uint16_t mtu() const;

  // The standard Battery Service (0x180F).
  // Updated, and notified to a subscribed client, only when the value changes.
  void setBatteryPercent(uint8_t percent);
  BleStats stats() const;
  // Console C: every counter in stats() starts again from zero.
  void clearStats();

  // Bonding, only for a profile with an encrypted characteristic. App owns the
  // window; this keeps the stack's side of it.
  // Whether a client may pair and bond now. Otherwise a client that starts
  // pairing is disconnected before it can finish.
  void setPairingAllowed(bool allowed);
  // True once after a client paired and its bond was kept.
  bool takeBondAdded();
  // True once after a pairing attempt was refused.
  bool takePairingRefused();
  // The bonds kept in the internal file system.
  uint8_t bondCount() const;
  // Whether the connected client is one a bond is kept for: its link is
  // encrypted, which needs a bond here, or its address (a private one
  // resolved with each bond's identity key) names a bond file.
  bool clientBonded() const;
  // Forgets every bond and drops the connection, which no longer has one.
  // The files go on Bluefruit's own task, so bondCount() can lag a moment.
  void clearBonds();
  // Forgets every bond but the connected client's, which keeps its link. False,
  // forgetting nothing, when that client's own bond can't be found.
  bool forgetOtherBonds();

 private:
  BleLink link_;  // MTU refusal, send counters, connection-edge logging
  // The inbound totals at the last clearStats(). The queues' own counters are
  // written by the stack's task, so they're never reset, only measured from.
  uint32_t rxBytesBase_ = 0;
  uint32_t rxDroppedBase_ = 0;
  bool built_ = false;
  bool started_ = false;
  uint8_t batteryPercent_ = 0xFF;  // forces the first write
};

}  // namespace gnimu
