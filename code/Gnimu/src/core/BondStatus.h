// Gnimu - GNSS+IMU streaming telemetry
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "TextOut.h"

namespace gnimu {

// The S command's line (Gnimu protocol, Console): whether the client asking
// is bonded, the bonding window, and the bonds kept, so an app knows what to
// offer: nothing, pairing now, or B or U from a bonded phone first.
struct BondStatus {
  enum class Client : uint8_t { None, Bonded, NotBonded };
  Client client = Client::None;  // None: asked over USB, no client
  uint32_t windowLeftS = 0;      // 0: the window is closed
  int bonds = 0;
  int maxBonds = 0;
};

// One line, ended by '\n', such as "not bonded - bonding window open for
// 87 s, 1 of 3 bonds kept". Over USB the client part is left out.
// Truncated, never overrun; returns the length.
inline size_t formatBondStatus(char* buf, size_t cap, const BondStatus& s) {
  detail::Out o{buf, cap, 0};
  if (cap) buf[0] = '\0';
  if (s.client != BondStatus::Client::None)
    o.put("%s - ", s.client == BondStatus::Client::Bonded ? "bonded" : "not bonded");
  if (s.windowLeftS) {
    o.put("bonding window open for %lu s", static_cast<unsigned long>(s.windowLeftS));
  } else {
    o.put("bonding window closed");
  }
  o.put(", %d of %d bonds kept\n", s.bonds, s.maxBonds);
  return o.len;
}

}  // namespace gnimu
