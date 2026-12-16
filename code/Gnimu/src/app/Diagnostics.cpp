// Gnimu - GNSS+IMU streaming telemetry
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

#include "Diagnostics.h"

#include <string.h>

#include "../core/GnssNames.h"
#include "../core/TextOut.h"
#include "../platform/BatteryPort.h"
#include "../platform/Board.h"
#include "../platform/Clock.h"
#include "BuildInfo.h"
#include "SystemConfig.h"
#include "protocol/Protocol.h"

namespace gnimu {

namespace {

// The next whole multiple of the status period in uptime. Lines land on the
// grid plus at most one console tick, so RT steps by exactly one per line
// instead of occasionally skipping or repeating a second.
uint64_t nextStatusGridUs(uint64_t nowUs) {
  return (nowUs / config::kStatusPeriodUs + 1) * config::kStatusPeriodUs;
}

// The first line after arming lands on the first grid point a full period
// away, so the first measurement window is 1-2 s long. Landing on the very
// next grid point could leave a window of a few milliseconds, where a single
// epoch more or less reads as tens of Hz.
uint64_t firstStatusGridUs(uint64_t nowUs) {
  return nextStatusGridUs(nowUs + config::kStatusPeriodUs - 1);
}

}  // namespace

void Diagnostics::handle(const ConsoleCommand& cmd) {
  switch (cmd.kind) {
    case CommandKind::None:
      break;
    case CommandKind::Report:
      printReport();
      break;
    case CommandKind::Clear:
      // The counters were just cleared, so the old baselines would read as a
      // backwards jump; measure the next line from now instead.
      if (statusRemaining_ != 0 || bleStatusRemaining_ != 0) {
        const uint64_t now = PlatformClock::nowUs();
        gnssRate_.reset(feed_.epochs().epochs(), now);
        bleRate_.reset(ble_.stats().sent, now);
      }
      break;
    case CommandKind::Version:
      printVersion();
      break;
    case CommandKind::Protocol:
      printProtocol();
      break;
    case CommandKind::Events:
      console_.printEvents(cmd.hasArg ? cmd.arg : 0);
      break;
    case CommandKind::Retrim:
    case CommandKind::Restart:
    case CommandKind::SystemOff:
    case CommandKind::GnssReset:
    case CommandKind::BondStatus:
    case CommandKind::BondWindow:
    case CommandKind::ForgetBonds:
      break;  // App acts on these
    case CommandKind::ToggleStatus:
      // A second 'L' stops whatever's running; otherwise it starts the
      // longest run a typed count allows, so reporting left on by a host that
      // went away still ends by itself.
      armStatus(statusRemaining_ != 0 ? 0 : config::kStatusMaxCount);
      break;
  }
  if (cmd.hasCount) {
    // Typing a number always (re)arms to exactly that count, overriding
    // whatever was running before; 0 stops reporting, same as a second 'L'.
    armStatus(cmd.count);
  }
}

size_t Diagnostics::tick(uint64_t nowUs, char* bleLine, size_t cap) {
  if ((statusRemaining_ == 0 && bleStatusRemaining_ == 0) || nowUs < nextStatusDueUs_) return 0;
  // Formatted once for whichever side asked: the rate trackers measure from
  // one line to the next.
  const StatusRates rates = {bleRate_.sampleCentiHz(ble_.stats().sent, nowUs),
                             gnssRate_.sampleCentiHz(feed_.epochs().epochs(), nowUs)};
  char line[kStatusLineMaxBytes];
  const size_t n = formatStatus(line, sizeof(line), snapshot(nowUs), rates);
  size_t bleLen = 0;
  if (statusRemaining_ != 0) {
    console_.print(line, n);
    statusRemaining_--;
  }
  if (bleStatusRemaining_ != 0) {
    bleLen = n < cap ? n : cap - 1;
    memcpy(bleLine, line, bleLen);
    bleStatusRemaining_--;
  }
  // Fixed grid, not "now + period": scheduling from now would let every
  // line land up to a console tick later than the last, slipping a whole
  // second of RT every ~100 lines. After a long stall, resync to the next
  // grid point rather than firing a burst of catch-up lines.
  nextStatusDueUs_ += config::kStatusPeriodUs;
  if (nextStatusDueUs_ <= nowUs) nextStatusDueUs_ = nextStatusGridUs(nowUs);
  return bleLen;
}

void Diagnostics::startStatusGrid() {
  const uint64_t now = PlatformClock::nowUs();
  gnssRate_.reset(feed_.epochs().epochs(), now);
  bleRate_.reset(ble_.stats().sent, now);
  nextStatusDueUs_ = firstStatusGridUs(now);
}

// Either side starting its lines starts the grid, unless the other side's
// are already running on it.
void Diagnostics::armStatus(uint32_t count) {
  const bool wasOff = statusRemaining_ == 0 && bleStatusRemaining_ == 0;
  statusRemaining_ = count;
  if (count != 0 && wasOff) startStatusGrid();
}

void Diagnostics::armBleStatus(uint32_t count) {
  const bool wasOff = statusRemaining_ == 0 && bleStatusRemaining_ == 0;
  bleStatusRemaining_ = count;
  if (count != 0 && wasOff) startStatusGrid();
}

size_t Diagnostics::formatReply(const ConsoleCommand& cmd, char* buf, size_t cap) {
  switch (cmd.kind) {
    case CommandKind::Report: {
      const JobTable jobs = {jobs_, stats_, jobCount_, loops_};
      return formatReport(buf, cap, jobs, snapshot(PlatformClock::nowUs()));
    }
    case CommandKind::Version:
      return formatVersion(buf, cap);
    case CommandKind::Protocol:
      return Protocol::formatSetup(buf, cap, board::kHasBattery);
    case CommandKind::Events:
      return console_.formatEvents(buf, cap, cmd.hasArg ? cmd.arg : 0);
    case CommandKind::None:
    case CommandKind::Clear:
    case CommandKind::ToggleStatus:
    case CommandKind::Retrim:
    case CommandKind::Restart:
    case CommandKind::SystemOff:
    case CommandKind::GnssReset:
    case CommandKind::BondStatus:
    case CommandKind::BondWindow:
    case CommandKind::ForgetBonds:
      break;
  }
  return 0;
}

DeviceStatus Diagnostics::snapshot(uint64_t nowUs) const {
  DeviceStatus s = {};
  s.uptimeUs = nowUs;
  s.reset = reset_;
  s.gnss.epochs = &feed_.epochs();
  s.gnss.latest = feed_.latest();
  s.imu.up = imu_.up();
  s.imu.sample = imu_.read();
  s.imu.trimLocked = imu_.trimConverged();
  s.imu.tiltDegrees = imu_.trimTiltDegrees();
  s.ble.connected = ble_.connected();
  s.ble.stats = ble_.stats();
  s.power.battery = battery_;
  s.power.usbPresent = BatteryPort::usbPresent();
  s.power.switchNoise = machine_.switchNoise();
  s.consoleDropped = console_.dropped();
  return s;
}

void Diagnostics::printReport() {
  const JobTable jobs = {jobs_, stats_, jobCount_, loops_};
  console_.printReport(jobs, snapshot(PlatformClock::nowUs()));
}

void Diagnostics::printProtocol() {
  // Static, not on the loop's few-KB stack.
  static char text[kReportMaxBytes];
  console_.print(text, Protocol::formatSetup(text, sizeof(text), board::kHasBattery));
}

void Diagnostics::printVersion(bool keep) {
  // Static, not on the loop's few-KB stack.
  static char text[kBleTextMaxBytes];
  console_.print(text, formatVersion(text, sizeof(text)), keep);
}

size_t Diagnostics::formatVersion(char* buf, size_t cap) const {
  detail::Out o{buf, cap, 0};
  char line[192];
  formatBuildLine(line, sizeof(line), buildInfo());
  o.put("%s\n", line);
  o.put("Device ID: %s\n", deviceId_);
  // Absent at the top of the boot log, which prints before the receiver is read.
  if (gnss_.clockState() != GnssClockState::Unchecked)
    o.put("GNSS clock: %s\n", gnssClockText(gnss_.clockState()));
  putConfig(o);
  return o.len;
}

namespace {

// Hundredths, rounded: the settings below are all two-decimal values, and the
// console prints integers only.
unsigned centi(float v) { return static_cast<unsigned>(v * 100.0f + 0.5f); }

}  // namespace

void Diagnostics::putConfig(detail::Out& o) const {
  o.put("Config: board %s, hardware %s\n", buildInfo().target, board::kHardwareName);

  char gnss[64];
  detail::Out g{gnss, sizeof(gnss), 0};
  for (unsigned i = 0; i < config::kConstellationCount; i++)
    g.put("%s%s", i ? "+" : "", config::gnssSystemName(config::kConstellationPriority[i]));
  o.put("Config: GNSS %s, %u Hz, %s, min elevation %u\xC2\xB0\n", gnss,
        static_cast<unsigned>(config::kGnssNavRateHz), dynamicModelName(config::kGnssDynamicModel),
        static_cast<unsigned>(config::kGnssMinElevDeg));

  char axes[24];
  formatAxisMap(axes, sizeof(axes), ImuDevice::axisMap());
  const unsigned accel = centi(config::kImuAccelAlpha), gyro = centi(config::kImuGyroAlpha);
  o.put("Config: IMU axes %s, smoothing accel %u.%02u gyro %u.%02u\n", axes, accel / 100,
        accel % 100, gyro / 100, gyro % 100);

  o.put("Config: BLE %s, name \"%s %s\", TX power %d dBm\n", Protocol::name(),
        config::kBleNamePrefix, deviceId_, config::kBleTxPowerDbm);

  if (board::kHasBattery) {
    const unsigned cutoff = centi(config::kBatteryCutoffV), critical = centi(config::kBatteryCriticalV),
                   warning = centi(config::kBatteryWarningV), scale = centi(config::kBatteryFullScaleV),
                   full = centi(config::kBatteryChargeFullV);
    o.put("Config: battery cutoff %u.%02uV, critical %u.%02uV, warning %u.%02uV, "
          "100%% at %u.%02uV, charged at %u.%02uV\n",
          cutoff / 100, cutoff % 100, critical / 100, critical % 100, warning / 100,
          warning % 100, scale / 100, scale % 100, full / 100, full % 100);
  }
}

size_t Diagnostics::formatDeviceInfo(char* buf, size_t cap) const {
  detail::Out o{buf, cap, 0};
  const BuildInfo& b = buildInfo();
  o.put("{\"v\":1,\"build\":{\"rev\":\"%s\",\"utc\":\"%s\",\"target\":\"%s\"},", b.revision, b.buildUtc,
        b.target);

  char gnss[64];
  detail::Out g{gnss, sizeof(gnss), 0};
  for (unsigned i = 0; i < config::kConstellationCount; i++)
    g.put("%s%s", i ? "+" : "", config::gnssSystemName(config::kConstellationPriority[i]));
  o.put("\"cfg\":{\"hardware\":\"%s\",\"gnss\":\"%s\",\"nav_hz\":%u,\"dyn_model\":\"%s\",\"min_elev\":%u,",
        board::kHardwareName, gnss, static_cast<unsigned>(config::kGnssNavRateHz),
        dynamicModelName(config::kGnssDynamicModel), static_cast<unsigned>(config::kGnssMinElevDeg));

  char axes[24];
  formatAxisMap(axes, sizeof(axes), ImuDevice::axisMap());
  const unsigned accel = centi(config::kImuAccelAlpha), gyro = centi(config::kImuGyroAlpha);
  o.put("\"imu_axes\":\"%s\",\"accel_alpha\":%u.%02u,\"gyro_alpha\":%u.%02u,\"tx_dbm\":%d", axes,
        accel / 100, accel % 100, gyro / 100, gyro % 100, config::kBleTxPowerDbm);

  if (board::kHasBattery) {
    const unsigned cutoff = centi(config::kBatteryCutoffV), critical = centi(config::kBatteryCriticalV),
                   warning = centi(config::kBatteryWarningV), scale = centi(config::kBatteryFullScaleV),
                   full = centi(config::kBatteryChargeFullV);
    o.put(",\"batt_cutoff_v\":%u.%02u,\"batt_critical_v\":%u.%02u,\"batt_warn_v\":%u.%02u,"
          "\"batt_full_v\":%u.%02u,\"batt_charged_v\":%u.%02u",
          cutoff / 100, cutoff % 100, critical / 100, critical % 100, warning / 100, warning % 100,
          scale / 100, scale % 100, full / 100, full % 100);
  }
  o.put("}");
  // The BLE Console's commands, as a client may write them. S only with
  // Control, whose bonds it reports.
  if (Protocol::kConsoleChar != kBleNoChar) {
    o.put(",\"console\":[\"D\",\"E\",\"E 10\",\"V\",\"P\",%s\"20\"]",
          Protocol::kControlChar != kBleNoChar ? "\"S\"," : "");
  }
  // Control's commands; O only where System OFF exists.
  if (Protocol::kControlChar != kBleNoChar) {
    o.put(",\"control\":[\"R\",%s\"C\",\"B\",\"U\",\"T\",\"G\"]", board::kHasBattery ? "\"O\"," : "");
  }
  o.put("}");
  return o.len;
}

}  // namespace gnimu
