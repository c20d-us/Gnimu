// Gnimu - GNSS+IMU streaming telemetry
// Copyright (C) 2026 Chris Halstead
// SPDX-License-Identifier: GPL-3.0-or-later

#include "App.h"

#include <Arduino.h>
#include <stdio.h>

#include "../core/DeviceId.h"
#include "../platform/BatteryPort.h"
#include "../platform/Board.h"
#include "../platform/HardwareId.h"
#include "../platform/PeripheralPower.h"
#include "../platform/ResetInfo.h"
#include "../platform/StatusLedPort.h"
#include "../platform/Watchdog.h"
#include "BuildInfo.h"

namespace gnimu {

// C++11 needs a definition for a static constexpr array that's indexed at runtime.
constexpr JobSpec<App> App::kJobSpecs[App::kJobs];

namespace {

uint32_t nowMs() { return static_cast<uint32_t>(PlatformClock::nowUs() / 1000); }

// What this board and protocol can do, for the state machine and its job sets.
constexpr RunConfig kRunConfig = {board::kHasBattery, Protocol::kUsesImu,
                                  {config::kSwitchDebounceMs}};

}  // namespace

App::App()
    : jobs_(this, kJobSpecs),
      scheduler_(jobs_.table()),
      feed_(1000 / config::kGnssNavRateHz, config::kImuTrimPvtStaleMs * 1000ULL,
            config::kGnssSilenceMs * 1000ULL),
      statusLed_({config::kLedBlinkHalfMs, config::kLedFaultHalfMs, config::kLedBatteryWaitHalfMs}),
      battery_({config::kBatterySamplesPerRun, config::kBatteryRunIntervalMs, config::kBatteryEmaAlpha,
                config::kBatteryCutoffV, config::kBatteryCriticalV, config::kBatteryWarningV,
                config::kBatteryFullScaleV, config::kBatteryCutoffDebounceMs,
                config::kBatteryChargeFullV, config::kBatteryChargeFullDebounceMs}),
      machine_(kRunConfig),
      diagnostics_(console_, scheduler_.jobs(), scheduler_.allStats(), kJobs, loops_, feed_, gnss_, imu_,
                   ble_, board::kHasBattery ? &battery_.status() : nullptr, machine_, deviceId_,
                   reset_),
      bleConsole_(ble_, console_, diagnostics_, bondWindow_) {
  // Here, not in the class: GCC only evaluates it once App is complete.
  static_assert(jobSpecsValid(kJobSpecs), "job specs out of id order, unnamed, or with a zero period");
}

void App::begin() {
  // Before anything else, the console included: every switched peripheral
  // stays off until a state decides otherwise (the nRF's console can wait
  // seconds for USB, and nothing should draw power meanwhile).
  PeripheralPower::holdAllOff();
  // Next, so boot is covered too: a hang anywhere from here on resets the
  // chip. Each boot step below feeds it.
  const bool watchdog = Watchdog::start();
  reset_ = makeResetRecord(ResetInfo::cause(), ResetInfo::takeRestartCode());
  // Before the console: its write wait is timed with nowUs(), which on the
  // nRF stands still until this runs - a host that stops reading would hold
  // that wait forever.
  PlatformClock::begin();
  StatusLedPort::begin();
  console_.begin();
  Watchdog::feed();
  decimalDeviceId(hardwareId(), deviceId_);
  diagnostics_.printVersion(true);
  console_.log("Gnimu starting");
  char reset[64];
  formatReset(reset, sizeof(reset), reset_);
  console_.log("Reset: %s", reset);
  if (watchdog) {
    console_.log("Watchdog: %lu ms \xE2\x9C\x85", static_cast<unsigned long>(config::kWatchdogMs));
  } else {
    console_.log("Watchdog: not started \xE2\x9D\x8C");
  }
  if (board::kHasSwitchedPower) console_.log("Power: GNSS rail, IMU and LED held off \xE2\x9C\x85");
  console_.log("Clock started");

  // The state machine decides before anything starts: a switched-off or
  // flat-battery boot never powers the GNSS at all.
  Transition first = Transition::stay();
  if (board::kHasBattery) {
    Watchdog::feed();
    BatteryPort::begin();
    primeBattery();
    const bool usb = BatteryPort::usbPresent();
    // An OFF reading on USB must hold for the switch debounce, as it must at
    // runtime: one ghost OFF would park a switched-on device in BATTERY_WAIT,
    // and the switch-on that follows would take it to CHARGE_ONLY. Without USB
    // an OFF reading counts as ON anyway (see PowerPolicy).
    bool switchOn = BatteryPort::switchOn();
    for (uint32_t waitedMs = 0; !switchOn && usb && waitedMs < config::kSwitchDebounceMs;
         waitedMs += config::kPowerPeriodUs / 1000) {
      delay(config::kPowerPeriodUs / 1000);
      switchOn = BatteryPort::switchOn();
    }
    const BatteryStatus& b = battery_.status();
    console_.log("Power: switch %s, USB %s", switchOn ? "on" : "off", usb ? "present" : "absent");
    first = machine_.boot(switchOn, usb, b.valid && b.freshVoltage < config::kBatteryCutoffV);
  } else {
    first = machine_.boot(true, true, false);
  }
  apply(first);

  for (size_t i = 0; i < kJobs; i++) {
    if (scheduler_.enabled(i)) {
      console_.log("Job %s: every %lu us, budget %lu us", kJobSpecs[i].name,
                   static_cast<unsigned long>(kJobSpecs[i].periodUs),
                   static_cast<unsigned long>(kJobSpecs[i].budgetUs));
    } else {
      console_.log("Job %s: disabled", kJobSpecs[i].name);
    }
  }
  scheduler_.start();
  // Separate lines: together they'd pass Console::log's 160-character limit.
  console_.log("%s.", stateName(machine_.state()));
  // O only where System OFF exists: elsewhere it just says it isn't available.
  console_.log("Commands end with Enter: D = report, C = clear statistics counters, V = version, "
               "T = re-trim IMU, R = restart, G = reset GNSS%s.",
               board::kHasBattery ? ", O = System OFF" : "");
  console_.log("L = 1s status on/off (up to %lu lines), N = N status reports (0-%lu).",
               static_cast<unsigned long>(config::kStatusMaxCount),
               static_cast<unsigned long>(config::kStatusMaxCount));
  console_.log("E = event log (E n = its last n lines), P = protocol setup for an app.");
  if (kBonding) console_.log("S = BLE bond status, B = open the bonding window, U = forget every bond.");
}

const BatteryStatus* App::batteryStatus() const {
  return board::kHasBattery ? &battery_.status() : nullptr;
}

void App::primeBattery() {
  // Nothing time-critical runs yet, so a short blocking run is fine; it gives
  // the first telemetry and the boot-time state decisions a real reading.
  while (battery_.sampling(nowMs())) {
    battery_.addSample(BatteryPort::readCellMv(), nowMs());
    delayMicroseconds(config::kBatteryPeriodUs);
  }
  battery_.updateCharger(BatteryPort::chargerActive(), nowMs());
  const BatteryStatus& b = battery_.status();
  const CentiVolts v = centiVolts(b.voltage);
  console_.log("Battery: %lu.%02luV %u%%%s \xE2\x9C\x85", v.whole, v.hundredths,
               static_cast<unsigned>(b.percent),
               isCharging(b, BatteryPort::usbPresent()) ? " \xE2\x9A\xA1" : "");
}

void App::apply(Transition t) {
  // Only Starting produces a follow-up, so this runs at most twice.
  while (t.kind == Transition::Kind::Enter) {
    // Entering a state can be a boot step: Starting brings up every
    // peripheral.
    Watchdog::feed();
    setJobs(jobsFor(t.to, kRunConfig));
    t = enter(t.to);
  }
  if (t.kind == Transition::Kind::Restart) restart(t.why);
  if (t.kind == Transition::Kind::SystemOff) enterSystemOff(t.requested);
}

Transition App::enter(RunState s) {
  switch (s) {
    case RunState::Starting: {
      // Peripherals start only once a run is decided (the nRF holds them off
      // until then), and all of them start here: Running is only ever
      // entered from this boot-time bring-up. The first failure picks Fault.
      PeripheralPower::gnssRailOn();
      if (board::kHasSwitchedPower) console_.log("Power: GNSS rail on");
      if (!gnss_.begin(console_)) return machine_.started(FaultReason::GnssMissing);
      if (!gnss_.configured()) return machine_.started(FaultReason::GnssConfigFailed);
      Watchdog::feed();
      if (Protocol::kUsesImu) imu_.begin(console_);
      Watchdog::feed();
      // Last: advertise only once there's something to stream.
      const bool advertising = startBle();
      // After BLE: once the nRF's SoftDevice runs, the clock request has to
      // go through it. Boot until here runs on whatever clock is up.
      console_.log("Clock: crystal %s",
                   PlatformClock::useCrystal() ? "\xE2\x9C\x85" : "\xE2\x9D\x8C");
      return machine_.started(advertising ? FaultReason::None : FaultReason::BleFailed);
    }
    case RunState::Running:
      break;
    case RunState::Fault:
      // Fatal: log it and start nothing else. The console job stays up so
      // the device still answers D/V. The switch works as in RUNNING: on USB,
      // off/on leads to CHARGE_ONLY, and a second off/on restarts and retries.
      console_.log("%s", faultMessage(machine_.fault()));
      stopPeripherals();
      if (board::kHasSwitchedPower) console_.log("Power: GNSS rail off");
      break;
    case RunState::BatteryWait:
    case RunState::ChargeOnly:
      stopPeripherals();
      console_.log("%s", entryMessage(s));
      break;
  }
  return Transition::stay();
}

bool App::startBle() {
  BleProfile profile = Protocol::profile();
  profile.model = config::kBleNamePrefix;
  profile.manufacturer = config::kBleManufacturer;
  // The transport copies every string, so static locals the begin() call
  // outlives are enough; static to keep them off the loop's few-KB stack.
  static char hardware[48];
  if (!profile.firmwareRevision) profile.firmwareRevision = buildInfo().version;
  if (!profile.hardwareRevision) {
    snprintf(hardware, sizeof(hardware), "%s, %s", buildInfo().target, board::kHardwareName);
    profile.hardwareRevision = hardware;
  }
  static char schema[kBleTextMaxBytes];
  static char deviceInfo[kBleTextMaxBytes];
  for (uint8_t i = 0; i < profile.charCount; i++) {
    BleCharacteristic& c = profile.chars[i];
    size_t len = 0;
    switch (c.text) {
      case BleText::Schema:
        len = GnimuFrameProtocol::formatSchema(schema, sizeof(schema), board::kHasBattery);
        c.value = schema;
        break;
      case BleText::DeviceInfo:
        len = diagnostics_.formatDeviceInfo(deviceInfo, sizeof(deviceInfo));
        c.value = deviceInfo;
        break;
      case BleText::None:
        break;
    }
    // A full buffer means the text didn't fit and a client reads it cut off.
    if (len + 1 >= kBleTextMaxBytes) {
      console_.log("BLE: text for characteristic %u cut off at %u bytes \xE2\x9D\x8C",
                   static_cast<unsigned>(i), static_cast<unsigned>(len));
    }
  }
  char name[32];
  snprintf(name, sizeof(name), "%s %s", profile.model, deviceId_);
  const bool advertising = ble_.begin(profile, name, deviceId_, console_);
  // Every power-up opens the window once BLE is there to use it: a device
  // only powers up in its owner's hands, or at a bonded phone's R.
  if (kBonding && advertising && !bondWindowOpenedAtBoot_) {
    bondWindowOpenedAtBoot_ = true;
    openBondWindow();
  }
  return advertising;
}

void App::setJobs(const JobSet& j) {
  scheduler_.setEnabled(kGnssJob, j.gnss);
  scheduler_.setEnabled(kImuJob, j.imu);
  scheduler_.setEnabled(kBatteryJob, j.battery);
  scheduler_.setEnabled(kPowerJob, j.power);
  scheduler_.setEnabled(kBleJob, j.ble);
  scheduler_.setEnabled(kLedJob, j.led);
  scheduler_.setEnabled(kConsoleJob, j.console);
}

void App::stopPeripherals() {
  ble_.end();
  gnss_.end();                     // the UART closes first...
  PeripheralPower::gnssRailOff();  // ...so TX can idle low as the rail goes off
  imu_.end();
}

void App::restart(RestartReason why) {
  console_.log("%s - restarting into RUNNING", restartReasonText(why));
  ResetInfo::storeRestartCode(restartCode(why));
  console_.flush();
  PeripheralPower::reset();
}

void App::enterSystemOff(bool requested) {
  console_.log("Power: %s - System OFF (cycle the switch or USB to restart)",
               requested ? "requested" : "battery below cutoff");
  stopPeripherals();
  StatusLedPort::write(false, LedColor::Blue);
  BatteryPort::disableVoltageSense();
  console_.flush();
  PeripheralPower::systemOff();
}

void App::tick() {
  // Every pass, in every state: a job that never returns stops the feeding.
  Watchdog::feed();
  loops_++;
  PlatformClock::sleepUntilUs(scheduler_.tick());
}

void App::gnssJob() {
  gnss_.poll();
  GnssEpoch epoch;
  if (gnss_.consumeEpoch(epoch)) {
    feed_.add(epoch);
    // One packet per epoch, in the same pass that completed it.
    if (ble_.connected()) {
      Protocol::Packet packet;
      protocol_.encode(epoch, imu_.read(), batteryStatus(), BatteryPort::usbPresent(), PlatformClock::nowUs(),
                       packet);
      ble_.send(Protocol::kDataChar, packet, sizeof(packet));
    }
  }
  apply(machine_.gnssLiveness(feed_.liveness(PlatformClock::nowUs())));
}

// Runs in every state, Fault included: the low-voltage cutoff has to keep
// watching even when nothing else is allowed to start.
void App::batteryJob() {
  const uint32_t now = nowMs();
  if (battery_.sampling(now)) battery_.addSample(BatteryPort::readCellMv(), now);
  battery_.updateCharger(BatteryPort::chargerActive(), now);
  ble_.setBatteryPercent(battery_.status().percent);
}

// Every 50 ms on battery boards: reads the switch and applies whatever the
// state machine decides. Runs in every state.
void App::powerJob() {
  apply(machine_.power(nowMs(), BatteryPort::switchOn(), BatteryPort::usbPresent(),
                       battery_.status().cutoffRequested));
}

void App::imuJob() {
  imu_.poll(feed_.speedMps(), feed_.speedValid(PlatformClock::nowUs()));
}

void App::bleJob() {
  ble_.update();
  if (kBonding) updateBonding();
  if (bleConsole_.update(nowMs()) && actAfterReply_ != CommandKind::None) endConnection(actAfterReply_, false);
  // Bytes written to the protocol's RX arrive here, already off the BLE
  // stack's task, and go to the protocol. The D report counts what arrived.
  uint8_t buf[32];
  size_t n;
  while ((n = ble_.read(Protocol::kRxChar, buf, sizeof(buf))) > 0) protocol_.onRx(buf, n);
}

void App::ledJob() {
  const BatteryStatus* b = batteryStatus();
  const bool known = b && b->valid;
  const LedInputs in = {known && b->critical, known && b->warning, known && b->chargeFull,
                        ble_.connected()};
  const LedOutput out = statusLed_.update(ledStateFor(machine_.state(), in), nowMs());
  StatusLedPort::write(out.on, out.color);
}

void App::consoleJob() {
  const ConsoleCommand cmd = console_.poll();
  // A second press only counts as the very next command.
  if ((cmd.kind != CommandKind::None || cmd.hasCount) && !needsConfirm(cmd.kind)) confirm_.cancel();
  // Every command is routed here, to whoever owns it. App owns the counters
  // Clear resets; Diagnostics sees every command too and resets only its own
  // state, after App's.
  switch (cmd.kind) {
    case CommandKind::Clear:
    case CommandKind::Retrim:
    case CommandKind::Restart:
    case CommandKind::SystemOff:
    case CommandKind::BondStatus:
    case CommandKind::BondWindow:
      change(cmd.kind, false);
      break;
    case CommandKind::GnssReset:
    case CommandKind::ForgetBonds:
      if (!refusal(cmd.kind) && confirmedOnUsb(cmd.kind)) change(cmd.kind, false);
      break;
    case CommandKind::None:
    case CommandKind::Report:
    case CommandKind::Version:
    case CommandKind::Protocol:
    case CommandKind::Events:
    case CommandKind::ToggleStatus:
      break;
  }
  diagnostics_.handle(cmd);
  const ConsoleCommand control = bleConsole_.poll(nowMs());
  if (control.kind != CommandKind::None) {
    const char* error = change(control.kind, true);
    bleConsole_.controlResult(error, actAfterReply_ != CommandKind::None);
    diagnostics_.handle(control);  // C re-baselines the status line's rates
  }
  char line[kStatusLineMaxBytes];
  bleConsole_.statusLine(line, diagnostics_.tick(PlatformClock::nowUs(), line, sizeof(line)));
}

const char* App::refusal(CommandKind k) {
  switch (k) {
    case CommandKind::GnssReset:
      if (machine_.state() != RunState::Running) {
        console_.log("GNSS: not running - reset ignored");
        return "not running";
      }
      break;
    case CommandKind::BondStatus:
    case CommandKind::BondWindow:
    case CommandKind::ForgetBonds:
      if (!kBonding) {
        console_.log("BLE: the %s protocol has no bonding", Protocol::name());
        return "not available";
      }
      if (machine_.state() != RunState::Running) {
        console_.log("BLE: not running - bonds can't be read or changed");
        return "not running";
      }
      break;
    default:
      break;
  }
  return nullptr;
}

bool App::confirmedOnUsb(CommandKind k) {
  // The USB console's line for the command: there's no echo line here, and
  // neither command takes an argument.
  char line[kConsoleEchoBytes + 1];
  snprintf(line, sizeof(line), "%d", static_cast<int>(k));
  if (confirm_.check(line, true, nowMs())) return true;
  const unsigned long s = static_cast<unsigned long>(config::kConfirmWindowMs / 1000);
  if (k == CommandKind::GnssReset) {
    console_.log("GNSS: send G again within %lu s to erase the receiver's saved settings and "
                 "satellite data, then restart",
                 s);
  } else {
    console_.log("BLE: send U again within %lu s to forget every bond; each phone then has to pair again", s);
  }
  return false;
}

const char* App::change(CommandKind k, bool fromControl) {
  if (const char* why = refusal(k)) return why;
  switch (k) {
    case CommandKind::Clear:
      clearStats();
      return nullptr;
    case CommandKind::Retrim:
      if (!imu_.up()) {
        console_.log("IMU: not running - re-trim ignored");
        return "imu not running";
      }
      if (imu_.retrim()) {
        console_.log("IMU: trim cleared - re-qualifying at the next stop");
        return nullptr;
      }
      if (imu_.relocking()) {
        console_.log("IMU: re-trim already in progress");
        return "re-trim already in progress";
      }
      console_.log("IMU: no trim locked yet - nothing to redo");
      return "no trim locked yet";
    case CommandKind::SystemOff:
      if (machine_.systemOffRequested().kind == Transition::Kind::Stay) {
        console_.log("Power: System OFF is not available on this board");
        return "not available";
      }
      return endConnection(k, fromControl);
    case CommandKind::Restart:
    case CommandKind::GnssReset:
      return endConnection(k, fromControl);
    case CommandKind::BondStatus: {
      char line[96];
      const size_t n = formatBondStatus(line, sizeof(line), bondStatus(ble_, bondWindow_, false, nowMs()));
      console_.log("BLE: %.*s", static_cast<int>(n ? n - 1 : 0), line);  // log() ends the line
      return nullptr;
    }
    case CommandKind::BondWindow:
      return openBondWindow() ? nullptr : "no room for another bond";
    case CommandKind::ForgetBonds:
      if (!fromControl) {
        ble_.clearBonds();
        console_.log("BLE: every bond forgotten");
        return nullptr;
      }
      // Over Control the phone sending it keeps its bond (Gnimu protocol,
      // Control); one whose own bond can't be found forgets nothing.
      if (!ble_.forgetOtherBonds()) {
        console_.log("BLE: this phone's bond not found - no bonds forgotten");
        return "this phone's bond not found";
      }
      console_.log("BLE: every bond but this phone's forgotten");
      return nullptr;
    case CommandKind::None:
    case CommandKind::Report:
    case CommandKind::Version:
    case CommandKind::ToggleStatus:
    case CommandKind::Events:
    case CommandKind::Protocol:
      break;
  }
  return "not available";
}

bool App::openBondWindow() {
  const uint8_t bonds = ble_.bondCount();
  const bool opened = bondWindow_.open(bonds, nowMs());
  if (opened) {
    console_.log("BLE: bonding window open for %lu s", static_cast<unsigned long>(bondWindow_.lengthS()));
  } else {
    console_.log("BLE: bonding window not opened - %u of %u bonds kept, U forgets them all",
                 static_cast<unsigned>(bonds), static_cast<unsigned>(bondWindow_.maxBonds()));
  }
  ble_.setPairingAllowed(bondWindow_.isOpen());
  return opened;
}

void App::updateBonding() {
  if (ble_.takeBondAdded()) {
    bondWindow_.close();
    console_.log("BLE: new bond kept - bonding window closed");
  }
  if (ble_.takePairingRefused()) console_.log("BLE: pairing refused - the bonding window is closed");
  if (bondWindow_.expire(nowMs())) console_.log("BLE: bonding window closed");
  ble_.setPairingAllowed(bondWindow_.isOpen());
}

const char* App::endConnection(CommandKind k, bool fromControl) {
  if (fromControl) {
    actAfterReply_ = k;
    return nullptr;
  }
  if (k == CommandKind::SystemOff) {
    apply(machine_.systemOffRequested());
  } else {
    if (k == CommandKind::GnssReset) gnss_.factoryReset();
    apply(machine_.restartRequested());
  }
  return nullptr;
}

void App::clearStats() {
  scheduler_.clearStats();
  feed_.clear();
  loops_ = 0;
  ble_.clearStats();
  machine_.clearSwitchNoise();
  console_.clearDropped();
}

}  // namespace gnimu
