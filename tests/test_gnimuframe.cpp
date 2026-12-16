// Gnimu - GNSS+IMU streaming telemetry
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

#include <assert.h>
#include <stdio.h>
#include <string.h>

#include <initializer_list>

#include "../code/Gnimu/src/app/protocol/GnimuFrame.h"

using namespace gnimu;
using gnimu_frame::v1::Block;
using gnimu_frame::v1::Decoder;
using gnimu_frame::v1::Field;
using gnimu_frame::v1::FieldInfo;

// Gnimu-protocol's vectors/v1.json, "gnimu-parked".
static const char kParkedHex[] =
    "32ef0000110222bb1cc06ccf4740d88e988f5a965ec0d5dd0000000000009c01"
    "dd02030c031100c0e5dcc7187a421500acb0221c00000000e803000000000000"
    "0000000000000000000000000000000000000000000000000000000000000000"
    "00000000000000000000000000000092015700";

static void fromHex(const char* hex, uint8_t* out, size_t n) {
  for (size_t i = 0; i < n; i++) {
    unsigned v;
    sscanf(hex + 2 * i, "%2x", &v);
    out[i] = static_cast<uint8_t>(v);
  }
}

// Whether a field went out as anything but 0, judged on its bytes so it holds
// for every type.
static bool sent(const uint8_t* frame, const FieldInfo& fi) {
  for (size_t i = 0; i < gnimu_frame::v1::detail::width(fi.type); i++)
    if (frame[fi.offset + i] != 0) return true;
  return false;
}

static bool sent(const uint8_t* frame, Field f) { return sent(frame, gnimu_frame::v1::info(f)); }

// Every field of the block went out as 0.
static bool blockZero(const uint8_t* frame, Block b) {
  for (size_t i = 0; i < gnimu_frame::v1::kFieldCount; i++) {
    const FieldInfo& fi = gnimu_frame::v1::kFields[i];
    if (fi.block == b && sent(frame, fi)) return false;
  }
  return true;
}

// The parked vector's situation, in the receiver's own units. Frames are sent
// at 61.234 s.
constexpr uint64_t kNowUs = 61234000;

static GnssEpoch parkedEpoch() {
  GnssEpoch e;
  e.iTowMs = 472035500;  // the UTC time below, plus 18 leap seconds
  e.latDeg1e7 = 476205063;
  e.lonDeg1e7 = -1223492774;
  e.hMslMm = 56789;
  e.hAccMm = 412;
  e.vAccMm = 733;
  e.sAccMmPerS = 70;  // 0.252 km/h, sent as 0.3
  e.pDop = 121;
  e.fixType = 3;
  e.gnssFixOk = true;
  e.numSv = 17;
  e.year = 2026;
  e.month = 10;
  e.day = 30;
  e.hour = 11;
  e.min = 6;
  e.sec = 57;
  e.nanoNs = 500000000;
  e.validDate = e.validTime = e.fullyResolved = true;
  e.tAccNs = 21;
  return e;
}

static ImuSample parkedImu() {
  ImuSample s;
  s.accel[2] = 9.80665f;
  return s;
}

static BatteryStatus parkedBattery() {
  BatteryStatus b;
  b.valid = true;
  b.voltage = 4.02f;
  b.percent = 87;
  return b;
}

// Encodes with a fresh protocol whose sequence is advanced to `sequence`.
static void encodeAt(uint8_t sequence, const GnssEpoch& e, const ImuSample& imu, const BatteryStatus* b,
                     bool usb, GnimuFrameProtocol::Packet& out) {
  GnimuFrameProtocol p;
  for (unsigned i = 0; i < sequence; i++) p.encode(e, imu, b, usb, kNowUs, out);
  p.encode(e, imu, b, usb, kNowUs, out);
}

static void testParkedMatchesTheVector() {
  const GnssEpoch e = parkedEpoch();
  const BatteryStatus b = parkedBattery();
  GnimuFrameProtocol::Packet frame;
  encodeAt(17, e, parkedImu(), &b, true, frame);
  uint8_t expected[GnimuFrameProtocol::kPacketBytes];
  fromHex(kParkedHex, expected, sizeof(expected));
  assert(memcmp(frame, expected, sizeof(expected)) == 0);
}

static void testFillMasksMatchWhatIsSent() {
  // Moving with a fix and UTC time, every IMU axis non-zero, battery charging:
  // every field the Schema promises is sent, and nothing else is.
  GnssEpoch e = parkedEpoch();
  e.gSpeedMmPerS = 20000;
  e.headMotDeg1e5 = 9000000;
  ImuSample imu;
  for (int i = 0; i < 3; i++) {
    imu.accel[i] = 1.0f + i;
    imu.gyro[i] = 0.1f + i;
  }
  BatteryStatus b = parkedBattery();
  b.chargerActive = true;
  GnimuFrameProtocol::Packet frame;
  encodeAt(0, e, imu, &b, true, frame);
  for (size_t i = 0; i < gnimu_frame::v1::kFieldCount; i++) {
    const FieldInfo& fi = gnimu_frame::v1::kFields[i];
    uint32_t fill = 0;
    switch (fi.block) {
      case Block::Gnss: fill = GnimuFrameProtocol::kGnssFill; break;
      case Block::Imu: fill = GnimuFrameProtocol::kImuFill; break;
      case Block::Power: fill = GnimuFrameProtocol::kPowerFill; break;
      case Block::Vehicle: break;
    }
    assert(sent(frame, fi) == (((fill >> fi.bit) & 1u) != 0));
  }
}

static void testNoFix() {
  GnssEpoch e = parkedEpoch();
  e.fixType = 0;
  e.gnssFixOk = false;
  GnimuFrameProtocol::Packet frame;
  encodeAt(0, e, parkedImu(), nullptr, false, frame);
  // No position, but the solution itself is described.
  assert(!sent(frame, Field::Latitude) && !sent(frame, Field::Longitude) && !sent(frame, Field::AltitudeMsl));
  assert(!sent(frame, Field::GroundSpeed) && !sent(frame, Field::SpeedAccuracy) && !sent(frame, Field::Heading));
  assert(sent(frame, Field::HorizontalAccuracy) && sent(frame, Field::VerticalAccuracy) && sent(frame, Field::Pdop));
  assert(sent(frame, Field::Satellites) && Decoder(frame).value(Field::FixType) == 0);
  // The receiver's time doesn't depend on a fix.
  assert(sent(frame, Field::GnssTimeOfWeek) && sent(frame, Field::UtcTimestamp));
}

static void testFixTypeNeedsGnssFixOk() {
  GnssEpoch e = parkedEpoch();
  e.gnssFixOk = false;
  GnimuFrameProtocol::Packet frame;
  encodeAt(0, e, parkedImu(), nullptr, false, frame);
  assert(!sent(frame, Field::Latitude));

  e.gnssFixOk = true;
  e.fixType = 5;  // time only
  encodeAt(0, e, parkedImu(), nullptr, false, frame);
  assert(!sent(frame, Field::Latitude));
}

static void testHeadingSpeedGate() {
  GnssEpoch e = parkedEpoch();
  e.headMotDeg1e5 = 27150000;
  // 5 km/h is 1388.9 mm/s.
  e.gSpeedMmPerS = 1388;
  GnimuFrameProtocol::Packet frame;
  encodeAt(0, e, parkedImu(), nullptr, false, frame);
  assert(!sent(frame, Field::Heading));

  e.gSpeedMmPerS = 1389;
  encodeAt(0, e, parkedImu(), nullptr, false, frame);
  const Decoder d(frame);
  assert(d.value(Field::Heading) == 271.5);
  assert(d.value(Field::GroundSpeed) == 5.0);
}

static void testTimeFlags() {
  // Time of week needs only the time; UTC needs the date and the leap
  // seconds as well.
  struct Case {
    bool validDate, validTime, fullyResolved;
    bool timeOfWeek;
  };
  const Case cases[] = {
      {true, false, true, false},
      {false, true, true, true},
      {true, true, false, true},
  };
  for (const Case& c : cases) {
    GnssEpoch e = parkedEpoch();
    e.validDate = c.validDate;
    e.validTime = c.validTime;
    e.fullyResolved = c.fullyResolved;
    GnimuFrameProtocol::Packet frame;
    encodeAt(0, e, parkedImu(), nullptr, false, frame);
    assert(sent(frame, Field::GnssTimeOfWeek) == c.timeOfWeek);
    if (c.timeOfWeek) assert(Decoder(frame).value(Field::GnssTimeOfWeek) == 472035500);
    assert(!sent(frame, Field::UtcTimestamp) && !sent(frame, Field::TimeAccuracy));
    assert(sent(frame, Field::Latitude));
  }
}

static void testNegativeNanoBorrows() {
  GnssEpoch e = parkedEpoch();
  e.sec = 58;
  e.nanoNs = -250000000;
  assert(GnimuFrameProtocol::utcMs(e) == 1793358417750.0);
}

static void testPower() {
  const GnssEpoch e = parkedEpoch();
  GnimuFrameProtocol::Packet frame;
  // No battery on the board: an empty block.
  encodeAt(0, e, parkedImu(), nullptr, true, frame);
  assert(blockZero(frame, Block::Power));

  // A battery with no reading yet: still empty.
  BatteryStatus b;
  encodeAt(0, e, parkedImu(), &b, true, frame);
  assert(blockZero(frame, Block::Power));

  // Charging needs USB as well as the charger pin.
  b = parkedBattery();
  b.chargerActive = true;
  encodeAt(0, e, parkedImu(), &b, false, frame);
  assert(Decoder(frame).value(Field::Charging) == 0);
  encodeAt(0, e, parkedImu(), &b, true, frame);
  assert(Decoder(frame).value(Field::Charging) == 1);
}

static void testImu() {
  const GnssEpoch e = parkedEpoch();
  GnimuFrameProtocol::Packet frame;
  // Down: all zeros, so the block is empty.
  encodeAt(0, e, ImuSample{}, nullptr, false, frame);
  assert(blockZero(frame, Block::Imu));

  // A left turn: the signs pass straight through, in g and deg/s.
  ImuSample s;
  s.accel[1] = 0.85f * 9.80665f;
  s.accel[2] = 9.80665f;
  s.gyro[0] = -0.0366519f;  // -2.1 deg/s
  s.gyro[2] = 0.4415683f;   // 25.3 deg/s
  encodeAt(0, e, s, nullptr, false, frame);
  const Decoder d(frame);
  assert(d.value(Field::AccelY) == 0.85 && d.value(Field::AccelZ) == 1.0);
  assert(d.value(Field::RollRate) == -2.1 && d.value(Field::YawRate) == 25.3);
}

static void testSequenceWraps() {
  const GnssEpoch e = parkedEpoch();
  GnimuFrameProtocol::Packet frame;
  encodeAt(255, e, parkedImu(), nullptr, false, frame);
  assert(Decoder(frame).sequence() == 255);
  GnimuFrameProtocol p;
  for (int i = 0; i < 257; i++) p.encode(e, parkedImu(), nullptr, false, kNowUs, frame);
  assert(Decoder(frame).sequence() == 0);
}

static void testSchema() {
  char buf[kBleTextMaxBytes];
  const size_t n = GnimuFrameProtocol::formatSchema(buf, sizeof(buf), true);
  char expected[96];
  snprintf(expected, sizeof(expected), "{\"v\":1,\"d\":\"Gnimu\",\"r\":%u,\"fill\":{\"gnss\":16383,\"imu\":63,\"power\":7}}",
           static_cast<unsigned>(config::kGnssNavRateHz));
  assert(strcmp(buf, expected) == 0 && n == strlen(expected));

  GnimuFrameProtocol::formatSchema(buf, sizeof(buf), false);
  snprintf(expected, sizeof(expected), "{\"v\":1,\"d\":\"Gnimu\",\"r\":%u,\"fill\":{\"gnss\":16383,\"imu\":63}}",
           static_cast<unsigned>(config::kGnssNavRateHz));
  assert(strcmp(buf, expected) == 0);

  // Cut off, never overrun.
  char tiny[8];
  assert(GnimuFrameProtocol::formatSchema(tiny, sizeof(tiny), true) == 7 && tiny[7] == '\0');
}

static void testProfile() {
  // The family UUIDs from the spec, the same on every Gnimu device.
  const BleProfile& p = GnimuFrameProtocol::profile();
  assert(p.charCount == 5);
  assert(strcmp(p.advertisedServiceUuid, "9074beb4-2f1a-4b5f-9818-fe2d2277ef05") == 0);
  const BleCharacteristic& f = p.chars[GnimuFrameProtocol::kFrame];
  assert(strcmp(f.uuid, "0752d3c3-ceaf-462f-a944-bcc06c57284b") == 0 && f.props == (kBleNotify | kBleRead));
  const BleCharacteristic& s = p.chars[GnimuFrameProtocol::kSchema];
  assert(strcmp(s.uuid, "1c9b3945-10eb-4fd0-a5a4-b9d80842380d") == 0 && s.text == BleText::Schema);
  const BleCharacteristic& d = p.chars[GnimuFrameProtocol::kDeviceInfo];
  assert(strcmp(d.uuid, "6d0adfef-8218-488a-a5f9-1ba05f422c22") == 0 && d.text == BleText::DeviceInfo);
  // The DIS revisions are the build's own, filled in by App.
  assert(p.firmwareRevision == nullptr && p.hardwareRevision == nullptr);
  const BleCharacteristic& c = p.chars[GnimuFrameProtocol::kControl];
  assert(strcmp(c.uuid, "4a645ea2-aa0c-4854-9c5d-e8c60b38a3b1") == 0);
  assert(c.props == (kBleWrite | kBleNotify | kBleEncrypted | kBleCommands) && bleHasEncrypted(p));
  assert(GnimuFrameProtocol::kRxChar == kBleNoChar && GnimuFrameProtocol::kControlChar == GnimuFrameProtocol::kControl);
  const BleCharacteristic& k = p.chars[GnimuFrameProtocol::kConsole];
  assert(strcmp(k.uuid, "10c6ca42-2889-4c3e-aa00-25211918ec8f") == 0);
  assert(k.props == (kBleWrite | kBleNotify | kBleCommands));
  assert(GnimuFrameProtocol::kConsoleChar == GnimuFrameProtocol::kConsole);
}

// P lists exactly the fields the Schema says are filled, each with a name and
// the layout's own offset, type and scale.
static void testSetup() {
  for (bool battery : {false, true}) {
    char buf[2048];
    const size_t n = GnimuFrameProtocol::formatSetup(buf, sizeof(buf), battery);
    assert(n > 0 && n + 1 < sizeof(buf) && strlen(buf) == n);
    assert(strstr(buf, "Service         9074beb4-2f1a-4b5f-9818-fe2d2277ef05\n"));
    assert(strstr(buf, "Notify          0752d3c3-ceaf-462f-a944-bcc06c57284b\n"));
    assert(strstr(buf, "Packet length   115\n"));
    size_t rows = 0;
    for (size_t i = 0; i < gnimu_frame::v1::kFieldCount; i++) {
      const Field f = static_cast<Field>(i);
      const bool filled = GnimuFrameProtocol::filled(f, battery);
      const char* label = GnimuFrameProtocol::fieldLabel(f);
      if (filled) {
        assert(label != nullptr);
        rows++;
      }
      if (!label) continue;
      // Each row: the name, padded, then type, offset and scale.
      const char* at = strstr(buf, label);
      assert((at != nullptr) == filled);
      if (!filled) continue;
      const FieldInfo& fi = gnimu_frame::v1::kFields[i];
      unsigned offset = 0, scale = 0;
      char type[16];
      const char* rest = at + strlen(label);
      assert(sscanf(rest, " %15s %u %u", type, &offset, &scale) == 3);
      assert(offset == fi.offset && scale == fi.scale);
    }
    assert(rows == (battery ? 23u : 20u));
    // One line per row, plus the four header lines, a blank and the column
    // names and device time.
    size_t lines = 0;
    for (size_t i = 0; i < n; i++) lines += buf[i] == '\n';
    assert(lines == rows + 7);
  }
}

int main() {
  testParkedMatchesTheVector();
  testFillMasksMatchWhatIsSent();
  testSchema();
  testProfile();
  testSetup();
  testNoFix();
  testFixTypeNeedsGnssFixOk();
  testHeadingSpeedGate();
  testTimeFlags();
  testNegativeNanoBorrows();
  testPower();
  testImu();
  testSequenceWraps();
  puts("gnimuframe: all tests passed");
  return 0;
}
