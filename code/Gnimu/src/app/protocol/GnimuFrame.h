// Gnimu - GNSS+IMU streaming telemetry
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

#pragma once

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "../../core/BatteryMonitor.h"
#include "../../core/BleProfile.h"
#include "../../core/GnssEpoch.h"
#include "../../core/ImuSample.h"
#include "../../core/TextOut.h"
#include "../../core/vendor/gnimu_frame/frame_v1.h"
#include "../SystemConfig.h"

namespace gnimu {

// The Gnimu family's BLE layout, the same on every Gnimu device. The model and
// manufacturer are left empty for App to fill from Config.h, and the DIS
// revisions null for App to fill with this build's own.
constexpr char kGnimuFamilyServiceUuid[] = "9074beb4-2f1a-4b5f-9818-fe2d2277ef05";
// The service's characteristics that a build of another protocol carries too,
// without Frame and Schema.
constexpr BleCharacteristic kGnimuDeviceInfoChar = {
    kGnimuFamilyServiceUuid, "6d0adfef-8218-488a-a5f9-1ba05f422c22", kBleRead, BleText::DeviceInfo, nullptr};
constexpr BleCharacteristic kGnimuConsoleChar = {kGnimuFamilyServiceUuid,
                                                 "10c6ca42-2889-4c3e-aa00-25211918ec8f",
                                                 kBleWrite | kBleNotify | kBleCommands, BleText::None, nullptr};
constexpr BleCharacteristic kGnimuControlChar = {
    kGnimuFamilyServiceUuid, "4a645ea2-aa0c-4854-9c5d-e8c60b38a3b1",
    kBleWrite | kBleNotify | kBleEncrypted | kBleCommands, BleText::None, nullptr};
// Characteristic i of `p` is `c`.
constexpr bool bleIsChar(const BleProfile& p, uint8_t i, const BleCharacteristic& c) {
  return i < p.charCount && ble_check::sameUuid(p.chars[i].uuid, c.uuid);
}

constexpr BleProfile kGnimuFrameProfile = {
    "",
    "",
    nullptr,
    nullptr,
    kGnimuFamilyServiceUuid,
    5,
    {
        {kGnimuFamilyServiceUuid, "0752d3c3-ceaf-462f-a944-bcc06c57284b", kBleNotify | kBleRead,
         BleText::None, nullptr},
        {kGnimuFamilyServiceUuid, "1c9b3945-10eb-4fd0-a5a4-b9d80842380d", kBleRead, BleText::Schema,
         nullptr},
        kGnimuDeviceInfoChar,
        kGnimuConsoleChar,
        kGnimuControlChar,
    },
};

// The Gnimu protocol frame, v1 (Gnimu-protocol, docs/frame.md): one 115-byte
// frame per GNSS epoch, filling the GNSS, IMU and power blocks. This class
// converts Gnimu's units and decides which fields are sent as 0; the vendored
// reference encoder does the layout, scaling, rounding and saturation. Pure -
// no hardware - so it's host-testable; App hands the encoded frame to BLE.
class GnimuFrameProtocol {
 public:
  static constexpr bool kUsesImu = true;
  static constexpr size_t kPacketBytes = gnimu_frame::v1::kFrameBytes;
  using Packet = uint8_t[kPacketBytes];

  // Positions in kGnimuFrameProfile's list.
  enum : uint8_t { kFrame, kSchema, kDeviceInfo, kConsole, kControl, kCharCount };
  static constexpr uint8_t kDataChar = kFrame;
  // The frame takes no bytes from a client: its writes are console commands.
  static constexpr uint8_t kRxChar = kBleNoChar;
  // Report-only text commands, open to any client.
  static constexpr uint8_t kConsoleChar = kConsole;
  // Commands that change the device, from bonded clients only.
  static constexpr uint8_t kControlChar = kControl;

  // The fields each block fills, as the Schema reports them: every field of
  // the GNSS and IMU blocks, and of the power block on a board with a battery.
  static constexpr uint16_t kGnssFill = 0x3FFF;
  static constexpr uint8_t kImuFill = 0x3F;
  static constexpr uint8_t kPowerFill = 0x07;

  static const BleProfile& profile() { return kGnimuFrameProfile; }
  static const char* name() { return "Gnimu"; }

  // The Schema characteristic's JSON. `r` is the nav rate, since a frame goes
  // out with each epoch. Returns the length; truncated, never overrun.
  static size_t formatSchema(char* buf, size_t cap, bool hasBattery) {
    char power[16] = "";
    if (hasBattery) snprintf(power, sizeof(power), ",\"power\":%u", static_cast<unsigned>(kPowerFill));
    const int n = snprintf(buf, cap, "{\"v\":1,\"d\":\"%s\",\"r\":%u,\"fill\":{\"gnss\":%u,\"imu\":%u%s}}",
                           name(), static_cast<unsigned>(config::kGnssNavRateHz),
                           static_cast<unsigned>(kGnssFill), static_cast<unsigned>(kImuFill), power);
    if (n < 0 || cap == 0) return 0;
    return static_cast<size_t>(n) < cap ? static_cast<size_t>(n) : cap - 1;
  }

  // The console's P: what an app with a fixed layout needs to read the frame,
  // in the form such apps ask for it. One row for each field the Schema says
  // is filled, in frame order. Returns the length; truncated, never overrun.
  static size_t formatSetup(char* buf, size_t cap, bool hasBattery) {
    using namespace gnimu_frame::v1;
    size_t wName = 16;  // "Device time (ms)"
    for (uint8_t i = 0; i < kFieldCount; i++) {
      const Field f = static_cast<Field>(i);
      if (filled(f, hasBattery) && detail::displayWidth(fieldLabel(f)) > wName)
        wName = detail::displayWidth(fieldLabel(f));
    }
    detail::Out o{buf, cap, 0};
    o.put("%s Protocol\n", name());
    o.put("  Service         %s\n", kGnimuFamilyServiceUuid);
    o.put("  Notify          %s\n", kGnimuFrameProfile.chars[kFrame].uuid);
    o.put("  Packet length   %u\n\n", static_cast<unsigned>(kPacketBytes));
    o.put("  ");
    o.left("Name", wName + 2);
    o.put("Type     Offset  Scale\n");
    o.put("  ");
    o.left("Device time (ms)", wName + 2);
    o.put("int32         0      1\n");
    for (uint8_t i = 0; i < kFieldCount; i++) {
      const Field f = static_cast<Field>(i);
      if (!filled(f, hasBattery)) continue;
      const FieldInfo& fi = kFields[i];
      o.put("  ");
      o.left(fieldLabel(f), wName + 2);
      o.left(typeName(fi.type), 8);
      o.right(static_cast<unsigned long>(fi.offset), 7);
      o.right(static_cast<unsigned long>(fi.scale), 7);
      o.put("\n");
    }
    return o.len;
  }

  // Whether this build fills field `f`, as the Schema's fill masks say.
  static bool filled(gnimu_frame::v1::Field f, bool hasBattery) {
    using namespace gnimu_frame::v1;
    const FieldInfo& fi = kFields[static_cast<uint8_t>(f)];
    switch (fi.block) {
      case Block::Gnss:
        return (kGnssFill >> fi.bit) & 1;
      case Block::Imu:
        return (kImuFill >> fi.bit) & 1;
      case Block::Power:
        return hasBattery && ((kPowerFill >> fi.bit) & 1);
      case Block::Vehicle:
        break;
    }
    return false;
  }

  // The P table's name for a field Gnimu fills, with its unit; nullptr for
  // the vehicle block, which it never does.
  static const char* fieldLabel(gnimu_frame::v1::Field f) {
    using gnimu_frame::v1::Field;
    switch (f) {
      case Field::Latitude: return "Latitude (\xC2\xB0)";
      case Field::Longitude: return "Longitude (\xC2\xB0)";
      case Field::AltitudeMsl: return "Altitude MSL (m)";
      case Field::GroundSpeed: return "Speed (km/h)";
      case Field::Heading: return "Heading (\xC2\xB0)";
      case Field::HorizontalAccuracy: return "Horizontal accuracy (m)";
      case Field::VerticalAccuracy: return "Vertical accuracy (m)";
      case Field::SpeedAccuracy: return "Speed accuracy (km/h)";
      case Field::Pdop: return "PDOP";
      case Field::FixType: return "Fix type";
      case Field::Satellites: return "Satellites";
      case Field::UtcTimestamp: return "UTC time (ms)";
      case Field::TimeAccuracy: return "Time accuracy (ns)";
      case Field::GnssTimeOfWeek: return "GPS time of week (ms)";
      case Field::AccelX: return "Accel X (g)";
      case Field::AccelY: return "Accel Y (g)";
      case Field::AccelZ: return "Accel Z (g)";
      case Field::RollRate: return "Roll rate (\xC2\xB0/s)";
      case Field::PitchRate: return "Pitch rate (\xC2\xB0/s)";
      case Field::YawRate: return "Yaw rate (\xC2\xB0/s)";
      case Field::SupplyVoltage: return "Battery (V)";
      case Field::BatteryCharge: return "Battery (%)";
      case Field::Charging: return "Charging";
      default: return nullptr;
    }
  }

  // The frame takes no client bytes (see kRxChar).
  void onRx(const uint8_t*, size_t) {}

  // `battery` is nullptr on boards without one, which leaves the power block
  // empty. `nowUs` is the platform clock at sending.
  void encode(const GnssEpoch& e, const ImuSample& imu, const BatteryStatus* battery, bool usbPresent,
              uint64_t nowUs, Packet& out) {
    using namespace gnimu_frame::v1;
    Encoder f;
    // Device time wraps at 2^31 ms, as the spec says; the cast is that wrap.
    // BLE only runs in the Running state, so every frame says so.
    f.begin(static_cast<int32_t>(static_cast<uint32_t>(nowUs / 1000)), sequence_++, kStateRunning);

    // A solution, fix or not: these describe it either way.
    f.set(Field::HorizontalAccuracy, e.hAccMm / 1000.0);
    f.set(Field::VerticalAccuracy, e.vAccMm / 1000.0);
    f.set(Field::Pdop, e.pDop / 100.0);
    f.set(Field::FixType, e.fixType);
    f.set(Field::Satellites, e.numSv);

    // GPS time is known before the leap seconds are, so this comes ahead of
    // UTC. Before it, the receiver's iTOW counts from an arbitrary start.
    if (e.validTime) f.set(Field::GnssTimeOfWeek, e.iTowMs);

    // gnssFixOK is a separate bit from the fix type, and both must agree.
    if (e.fixType >= 2 && e.fixType <= 4 && e.gnssFixOk) {
      // Divided, not multiplied by 1e-7: division gives the nearest double.
      f.set(Field::Latitude, e.latDeg1e7 / 1e7);
      f.set(Field::Longitude, e.lonDeg1e7 / 1e7);
      f.set(Field::AltitudeMsl, e.hMslMm / 1000.0);
      const double speedKmh = e.gSpeedMmPerS * kMmPerSToKmh;
      f.set(Field::GroundSpeed, speedKmh);
      f.set(Field::SpeedAccuracy, e.sAccMmPerS * kMmPerSToKmh);
      // The receiver's own heading-valid flag is only set in sensor-fusion
      // mode, so a speed gate stands in for it.
      if (speedKmh >= config::kGnssHeadingMinKmh) f.set(Field::Heading, e.headMotDeg1e5 / 1e5);
    }

    if (e.validDate && e.validTime && e.fullyResolved) {
      f.set(Field::UtcTimestamp, utcMs(e));
      f.set(Field::TimeAccuracy, e.tAccNs);
    }

    // A down IMU reads all zeros, which is never a real measurement.
    if (!isZeroAccel(imu)) {
      f.set(Field::AccelX, imu.accel[0] / kStandardGravity);
      f.set(Field::AccelY, imu.accel[1] / kStandardGravity);
      f.set(Field::AccelZ, imu.accel[2] / kStandardGravity);
      f.set(Field::RollRate, imu.gyro[0] * kRadToDeg);
      f.set(Field::PitchRate, imu.gyro[1] * kRadToDeg);
      f.set(Field::YawRate, imu.gyro[2] * kRadToDeg);
    }

    if (battery && battery->valid) {
      f.set(Field::SupplyVoltage, battery->voltage);
      f.set(Field::BatteryCharge, battery->percent);
      f.set(Field::Charging, isCharging(*battery, usbPresent) ? 1 : 0);
    }

    memcpy(out, f.finish(), kPacketBytes);
  }

  // The epoch's UTC time as ms since the Unix epoch, nano included (it can be
  // negative, borrowing from the second).
  static double utcMs(const GnssEpoch& e) {
    const int64_t days = daysFromCivil(e.year, e.month, e.day);
    const int64_t secs = days * 86400 + e.hour * 3600 + e.min * 60 + e.sec;
    return static_cast<double>(secs) * 1000.0 + e.nanoNs / 1e6;
  }

 private:
  static constexpr double kMmPerSToKmh = 0.0036;
  static constexpr double kStandardGravity = 9.80665;
  static constexpr double kRadToDeg = 57.29577951308232;

  // Days since 1970-01-01 for a proleptic Gregorian date (Howard Hinnant's
  // days_from_civil). The receiver's years are all well after 1970.
  static int64_t daysFromCivil(int64_t y, unsigned m, unsigned d) {
    y -= m <= 2;
    const int64_t era = y / 400;
    const unsigned yoe = static_cast<unsigned>(y - era * 400);
    const unsigned doy = (153 * (m > 2 ? m - 3 : m + 9) + 2) / 5 + d - 1;
    const unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return era * 146097 + doe - 719468;
  }

  static const char* typeName(gnimu_frame::v1::Type t) {
    using gnimu_frame::v1::Type;
    switch (t) {
      case Type::U8: return "uint8";
      case Type::I16: return "int16";
      case Type::U16: return "uint16";
      case Type::I32: return "int32";
      case Type::F64: return "float64";
    }
    return "";
  }

  uint8_t sequence_ = 0;  // wraps at 255, as the spec's sequence does
};

static_assert(bleProfileValid(kGnimuFrameProfile), "Gnimu BLE profile is malformed");
static_assert(kGnimuFrameProfile.charCount == GnimuFrameProtocol::kCharCount,
              "Gnimu's characteristic names don't match its list");
static_assert(bleNotifies(kGnimuFrameProfile, GnimuFrameProtocol::kDataChar),
              "frames go on a notify characteristic");
static_assert(bleWritableOrNone(kGnimuFrameProfile, GnimuFrameProtocol::kRxChar),
              "Gnimu reads from a writable characteristic, or none");
static_assert(bleWritableOrNone(kGnimuFrameProfile, GnimuFrameProtocol::kControlChar) &&
                  (kGnimuFrameProfile.chars[GnimuFrameProtocol::kControlChar].props & kBleEncrypted),
              "Control is written to, and only over an encrypted link");
static_assert(bleNotifies(kGnimuFrameProfile, GnimuFrameProtocol::kControlChar) &&
                  (kGnimuFrameProfile.chars[GnimuFrameProtocol::kControlChar].props & kBleCommands),
              "Control replies by notification, one command a write");
static_assert(bleWritableOrNone(kGnimuFrameProfile, GnimuFrameProtocol::kConsoleChar) &&
                  bleNotifies(kGnimuFrameProfile, GnimuFrameProtocol::kConsoleChar) &&
                  (kGnimuFrameProfile.chars[GnimuFrameProtocol::kConsoleChar].props &
                   (kBleCommands | kBleEncrypted)) == kBleCommands,
              "the Console is written to and notifies, one command a write, over any link");

}  // namespace gnimu
